#include "ramanuj/anim_physics/ragdoll.h"

#include <math.h>
#include <string.h>

#define RMJ_RAGDOLL_WEIGHT_EPS 1e-3f

struct rmj_ragdoll {
    const rmj_allocator*         alloc;
    const rmj_skeleton_registry* skel_reg;
    rmj_skeleton_h               skeleton;
    rmj_physics_world*           phys_world;
    rmj_u32                      bone_count;
    rmj_u32                      binding_count;
    rmj_u32                      root_binding_idx; /* UINT32_MAX if none */

    rmj_ragdoll_mode             mode;
    rmj_f32                      blend_timer;
    rmj_f32                      blend_duration;

    rmj_ragdoll_bone_binding*    bindings;
    rmj_transform*               inv_offsets;
    rmj_u32*                     bind_map;         /* [bone_count] -> binding idx or UINT32_MAX */

    rmj_transform*               world_tr;         /* [bone_count] scratch */
    rmj_transform*               snapshot_local;   /* [bone_count] blend source snapshot */

    rmj_vec3*                    prev_body_pos;    /* [binding_count] */
    rmj_quat*                    prev_body_rot;    /* [binding_count] */
    rmj_vec3*                    last_lin_vel;     /* [binding_count] */
    rmj_vec3*                    last_ang_vel;     /* [binding_count] */
    bool*                        has_prev_body;    /* [binding_count] */
    rmj_phys_body_type*          prev_types;       /* [binding_count] rollback scratch */
    rmj_phys_body_h*             ignore_bodies;    /* [binding_count] raycast ignore scratch */
};

static bool v3_finite(rmj_vec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static bool quat_finite_nz(rmj_quat q) {
    if (!isfinite(q.x) || !isfinite(q.y) || !isfinite(q.z) || !isfinite(q.w)) return false;
    return rmj_quat_dot(q, q) > 1e-12f;
}

static rmj_quat safe_quat_norm(rmj_quat q) {
    return quat_finite_nz(q) ? rmj_quat_norm(q) : rmj_quat_id();
}

static bool tr_finite_valid(rmj_transform tr) {
    return v3_finite(tr.pos) && quat_finite_nz(tr.rot) && v3_finite(tr.scale);
}

static rmj_transform rigid_only(rmj_transform tr) {
    return (rmj_transform){ tr.pos, safe_quat_norm(tr.rot), { 1.0f, 1.0f, 1.0f } };
}

static rmj_transform rigid_world_to_local(rmj_transform parent_world,
                                          rmj_transform target_world,
                                          rmj_vec3 keep_scale) {
    rmj_transform inv_p;
    rmj_transform out;
    if (rmj_transform_inverse(parent_world, &inv_p)) {
        out = rmj_transform_mul(inv_p, target_world);
        out.rot = safe_quat_norm(out.rot);
        out.scale = keep_scale;
        return out;
    }
    rmj_quat inv_r = rmj_quat_conj(safe_quat_norm(parent_world.rot));
    rmj_vec3 inv_s = {
        (fabsf(parent_world.scale.x) > 1e-6f) ? (1.0f / parent_world.scale.x) : 0.0f,
        (fabsf(parent_world.scale.y) > 1e-6f) ? (1.0f / parent_world.scale.y) : 0.0f,
        (fabsf(parent_world.scale.z) > 1e-6f) ? (1.0f / parent_world.scale.z) : 0.0f
    };
    out.pos = rmj_v3_mul(inv_s, rmj_quat_rotate_v3(inv_r, rmj_v3_sub(target_world.pos, parent_world.pos)));
    out.rot = safe_quat_norm(rmj_quat_mul(inv_r, target_world.rot));
    out.scale = keep_scale;
    return out;
}

static rmj_transform tr_blend(rmj_transform a, rmj_transform b, rmj_f32 t) {
    if (t <= 0.0f) return a;
    if (t >= 1.0f) return b;
    rmj_transform out;
    out.pos = rmj_v3_lerp(a.pos, b.pos, t);
    out.rot = safe_quat_norm(rmj_quat_slerp(safe_quat_norm(a.rot), safe_quat_norm(b.rot), t));
    out.scale = rmj_v3_lerp(a.scale, b.scale, t);
    return out;
}

static rmj_vec3 quat_delta_ang_vel(rmj_quat prev_q, rmj_quat curr_q, rmj_f32 dt) {
    rmj_quat dq = rmj_quat_norm(rmj_quat_mul(safe_quat_norm(curr_q), rmj_quat_conj(safe_quat_norm(prev_q))));
    if (dq.w < 0.0f) {
        dq = (rmj_quat){ -dq.x, -dq.y, -dq.z, -dq.w };
    }
    rmj_vec3 qv = rmj_v3(dq.x, dq.y, dq.z);
    rmj_f32 s = rmj_v3_len(qv);
    if (s <= 1e-6f) return rmj_v3(0.0f, 0.0f, 0.0f);
    rmj_f32 angle = 2.0f * atan2f(s, dq.w);
    return rmj_v3_scale(qv, angle / (s * dt));
}

static rmj_mat4 mat4_from_basis(rmj_vec3 c0, rmj_vec3 c1, rmj_vec3 c2) {
    rmj_mat4 m = rmj_mat4_id();
    m.m[0] = c0.x; m.m[1] = c0.y; m.m[2] = c0.z;
    m.m[4] = c1.x; m.m[5] = c1.y; m.m[6] = c1.z;
    m.m[8] = c2.x; m.m[9] = c2.y; m.m[10] = c2.z;
    return m;
}

static rmj_quat compute_upright_rot_from_forward(rmj_quat body_rot,
                                                 rmj_vec3 up_u,
                                                 rmj_vec3 fwd_local,
                                                 rmj_quat fallback_rot) {
    rmj_vec3 f_loc = rmj_v3_sub(fwd_local, rmj_v3_scale(up_u, rmj_v3_dot(fwd_local, up_u)));
    if (rmj_v3_len_sq(f_loc) < 1e-8f) {
        f_loc = rmj_v3(0.0f, 0.0f, -1.0f);
        f_loc = rmj_v3_sub(f_loc, rmj_v3_scale(up_u, rmj_v3_dot(f_loc, up_u)));
        if (rmj_v3_len_sq(f_loc) < 1e-8f) f_loc = rmj_v3(1.0f, 0.0f, 0.0f);
    }
    f_loc = rmj_v3_norm(f_loc);
    rmj_vec3 r_loc = rmj_v3_norm(rmj_v3_cross(f_loc, up_u));

    rmj_vec3 fwd_w = rmj_quat_rotate_v3(safe_quat_norm(body_rot), f_loc);
    rmj_vec3 f_flat = rmj_v3_sub(fwd_w, rmj_v3_scale(up_u, rmj_v3_dot(fwd_w, up_u)));
    if (rmj_v3_len_sq(f_flat) < 1e-6f) {
        return safe_quat_norm(fallback_rot);
    }
    f_flat = rmj_v3_norm(f_flat);
    rmj_vec3 r_flat = rmj_v3_norm(rmj_v3_cross(f_flat, up_u));

    rmj_mat4 m_local = mat4_from_basis(r_loc, up_u, rmj_v3_cross(r_loc, up_u));
    rmj_mat4 m_world = mat4_from_basis(r_flat, up_u, rmj_v3_cross(r_flat, up_u));
    rmj_mat4 rot_m = rmj_mat4_mul(m_world, rmj_mat4_transpose(m_local));
    return safe_quat_norm(rmj_mat4_to_quat(rot_m));
}

static rmj_result validate_ragdoll_live(const rmj_ragdoll* rd,
                                        const rmj_u32** out_topo,
                                        rmj_u32* out_topo_count) {
    if (!rd || !rd->skel_reg || !rd->phys_world) return RMJ_ERR_INVALID_ARG;
    const rmj_u32* topo = NULL;
    rmj_u32 topo_cnt = 0U;
    rmj_result r = rmj_skeleton_get_topo_order(rd->skel_reg, rd->skeleton, &topo, &topo_cnt);
    if (!rmj_result_is_ok(r) || !topo || topo_cnt != rd->bone_count) {
        return RMJ_ERR_STALE_HANDLE;
    }
    for (rmj_u32 i = 0U; i < rd->binding_count; ++i) {
        if (!rmj_result_is_ok(rmj_physics_body_validate(rd->phys_world, rd->bindings[i].body))) {
            return RMJ_ERR_STALE_HANDLE;
        }
    }
    if (out_topo) *out_topo = topo;
    if (out_topo_count) *out_topo_count = topo_cnt;
    return RMJ_OK;
}

static void free_ragdoll_buffers(rmj_ragdoll* rd) {
    if (!rd) return;
    const rmj_allocator* a = rd->alloc;
    rmj_usize bc = (rmj_usize)rd->bone_count;
    rmj_usize nc = (rmj_usize)rd->binding_count;
    if (rd->bindings)       rmj_free_aligned(a, rd->bindings,       sizeof(*rd->bindings) * nc,       RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (rd->inv_offsets)    rmj_free_aligned(a, rd->inv_offsets,    sizeof(*rd->inv_offsets) * nc,    RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (rd->bind_map)       rmj_free_aligned(a, rd->bind_map,       sizeof(*rd->bind_map) * bc,       RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (rd->world_tr)       rmj_free_aligned(a, rd->world_tr,       sizeof(*rd->world_tr) * bc,       RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (rd->snapshot_local) rmj_free_aligned(a, rd->snapshot_local, sizeof(*rd->snapshot_local) * bc, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (rd->prev_body_pos)  rmj_free_aligned(a, rd->prev_body_pos,  sizeof(*rd->prev_body_pos) * nc,  RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (rd->prev_body_rot)  rmj_free_aligned(a, rd->prev_body_rot,  sizeof(*rd->prev_body_rot) * nc,  RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (rd->last_lin_vel)   rmj_free_aligned(a, rd->last_lin_vel,   sizeof(*rd->last_lin_vel) * nc,   RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (rd->last_ang_vel)   rmj_free_aligned(a, rd->last_ang_vel,   sizeof(*rd->last_ang_vel) * nc,   RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (rd->has_prev_body)  rmj_free_aligned(a, rd->has_prev_body,  sizeof(*rd->has_prev_body) * nc,  RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (rd->prev_types)     rmj_free_aligned(a, rd->prev_types,     sizeof(*rd->prev_types) * nc,     RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (rd->ignore_bodies)  rmj_free_aligned(a, rd->ignore_bodies,  sizeof(*rd->ignore_bodies) * nc,  RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    rmj_free_aligned(a, rd, sizeof(*rd), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
}

static rmj_result eval_world_from_pose(rmj_ragdoll* rd,
                                       const rmj_u32* topo,
                                       rmj_transform char_world_tr,
                                       const rmj_anim_pose* pose) {
    for (rmj_u32 ti = 0U; ti < rd->bone_count; ++ti) {
        rmj_u32 b = topo[ti];
        rmj_u32 parent = rmj_skeleton_get_bone_parent(rd->skel_reg, rd->skeleton, b);
        rmj_transform p_tr = (parent == RMJ_BONE_NO_PARENT) ? char_world_tr : rd->world_tr[parent];
        rmj_transform loc = pose->local_transforms[b];
        loc.rot = safe_quat_norm(loc.rot);
        rd->world_tr[b] = rmj_transform_mul(p_tr, loc);
    }
    return RMJ_OK;
}

static rmj_result eval_world_from_physics(rmj_ragdoll* rd,
                                          const rmj_u32* topo,
                                          rmj_transform char_world_tr,
                                          const rmj_anim_pose* fallback_pose) {
    for (rmj_u32 ti = 0U; ti < rd->bone_count; ++ti) {
        rmj_u32 b = topo[ti];
        rmj_u32 parent = rmj_skeleton_get_bone_parent(rd->skel_reg, rd->skeleton, b);
        rmj_transform p_tr = (parent == RMJ_BONE_NO_PARENT) ? char_world_tr : rd->world_tr[parent];
        rmj_u32 bi = rd->bind_map[b];
        if (bi != UINT32_MAX) {
            bool is_dyn = (rd->mode == RMJ_RAGDOLL_SIMULATED) ||
                          (rd->mode == RMJ_RAGDOLL_BLENDING_TO_RAGDOLL) ||
                          (rd->mode == RMJ_RAGDOLL_PARTIAL && rd->bindings[bi].weight > RMJ_RAGDOLL_WEIGHT_EPS);
            if (is_dyn) {
                rmj_phys_body_state st;
                rmj_result sr = rmj_physics_body_get_state(rd->phys_world, rd->bindings[bi].body, &st);
                if (!rmj_result_is_ok(sr)) return sr;
                rmj_transform body_w = { st.position, safe_quat_norm(st.rotation), { 1.0f, 1.0f, 1.0f } };
                rmj_transform bone_w = rmj_transform_mul(body_w, rd->inv_offsets[bi]);
                bone_w.scale = fallback_pose->local_transforms[b].scale;
                rd->world_tr[b] = bone_w;
                continue;
            }
        }
        rmj_transform loc = fallback_pose->local_transforms[b];
        loc.rot = safe_quat_norm(loc.rot);
        rd->world_tr[b] = rmj_transform_mul(p_tr, loc);
    }
    return RMJ_OK;
}

rmj_result rmj_ragdoll_create(const rmj_ragdoll_desc* desc, rmj_ragdoll** out_ragdoll) {
    if (!desc || !out_ragdoll || desc->struct_size < sizeof(rmj_ragdoll_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_ragdoll = NULL;
    if (!desc->skel_reg || !desc->phys_world || !desc->bindings || desc->binding_count == 0U) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!rmj_skeleton_is_valid(desc->skel_reg, desc->skeleton)) {
        return RMJ_ERR_STALE_HANDLE;
    }
    rmj_u32 bc = rmj_skeleton_bone_count(desc->skel_reg, desc->skeleton);
    if (bc == 0U || desc->binding_count > bc) {
        return RMJ_ERR_INVALID_ARG;
    }

    const rmj_allocator* alloc = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_ragdoll* rd = (rmj_ragdoll*)rmj_alloc_aligned(alloc, sizeof(*rd), _Alignof(rmj_ragdoll),
                                                      RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!rd) return RMJ_ERR_OUT_OF_MEMORY;
    memset(rd, 0, sizeof(*rd));
    rd->alloc = alloc;
    rd->skel_reg = desc->skel_reg;
    rd->skeleton = desc->skeleton;
    rd->phys_world = desc->phys_world;
    rd->bone_count = bc;
    rd->binding_count = desc->binding_count;
    rd->root_binding_idx = UINT32_MAX;
    rd->mode = RMJ_RAGDOLL_ANIMATED;

    rmj_usize nc = (rmj_usize)desc->binding_count;
    rmj_usize bu = (rmj_usize)bc;
    rd->bindings       = (rmj_ragdoll_bone_binding*)rmj_alloc_aligned(alloc, sizeof(*rd->bindings) * nc, _Alignof(rmj_ragdoll_bone_binding), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    rd->inv_offsets    = (rmj_transform*)rmj_alloc_aligned(alloc, sizeof(*rd->inv_offsets) * nc, _Alignof(rmj_transform), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    rd->bind_map       = (rmj_u32*)rmj_alloc_aligned(alloc, sizeof(*rd->bind_map) * bu, _Alignof(rmj_u32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    rd->world_tr       = (rmj_transform*)rmj_alloc_aligned(alloc, sizeof(*rd->world_tr) * bu, _Alignof(rmj_transform), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    rd->snapshot_local = (rmj_transform*)rmj_alloc_aligned(alloc, sizeof(*rd->snapshot_local) * bu, _Alignof(rmj_transform), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    rd->prev_body_pos  = (rmj_vec3*)rmj_alloc_aligned(alloc, sizeof(*rd->prev_body_pos) * nc, _Alignof(rmj_vec3), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    rd->prev_body_rot  = (rmj_quat*)rmj_alloc_aligned(alloc, sizeof(*rd->prev_body_rot) * nc, _Alignof(rmj_quat), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    rd->last_lin_vel   = (rmj_vec3*)rmj_alloc_aligned(alloc, sizeof(*rd->last_lin_vel) * nc, _Alignof(rmj_vec3), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    rd->last_ang_vel   = (rmj_vec3*)rmj_alloc_aligned(alloc, sizeof(*rd->last_ang_vel) * nc, _Alignof(rmj_vec3), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    rd->has_prev_body  = (bool*)rmj_alloc_aligned(alloc, sizeof(*rd->has_prev_body) * nc, _Alignof(bool), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    rd->prev_types     = (rmj_phys_body_type*)rmj_alloc_aligned(alloc, sizeof(*rd->prev_types) * nc, _Alignof(rmj_phys_body_type), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    rd->ignore_bodies  = (rmj_phys_body_h*)rmj_alloc_aligned(alloc, sizeof(*rd->ignore_bodies) * nc, _Alignof(rmj_phys_body_h), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);

    if (!rd->bindings || !rd->inv_offsets || !rd->bind_map || !rd->world_tr ||
        !rd->snapshot_local || !rd->prev_body_pos || !rd->prev_body_rot ||
        !rd->last_lin_vel || !rd->last_ang_vel || !rd->has_prev_body ||
        !rd->prev_types || !rd->ignore_bodies) {
        free_ragdoll_buffers(rd);
        return RMJ_ERR_OUT_OF_MEMORY;
    }

    for (rmj_u32 i = 0U; i < bc; ++i) {
        rd->bind_map[i] = UINT32_MAX;
        rd->world_tr[i] = rmj_transform_id();
        rd->snapshot_local[i] = rmj_transform_id();
    }
    memset(rd->prev_body_pos, 0, sizeof(*rd->prev_body_pos) * nc);
    memset(rd->prev_body_rot, 0, sizeof(*rd->prev_body_rot) * nc);
    memset(rd->last_lin_vel,  0, sizeof(*rd->last_lin_vel) * nc);
    memset(rd->last_ang_vel,  0, sizeof(*rd->last_ang_vel) * nc);
    memset(rd->has_prev_body, 0, sizeof(*rd->has_prev_body) * nc);
    memset(rd->prev_types,    0, sizeof(*rd->prev_types) * nc);
    memset(rd->ignore_bodies, 0, sizeof(*rd->ignore_bodies) * nc);

    for (rmj_u32 i = 0U; i < desc->binding_count; ++i) {
        const rmj_ragdoll_bone_binding* b = &desc->bindings[i];
        if (b->bone_index >= bc || rd->bind_map[b->bone_index] != UINT32_MAX) {
            free_ragdoll_buffers(rd);
            return RMJ_ERR_INVALID_ARG;
        }
        if (!rmj_result_is_ok(rmj_physics_body_get_type(desc->phys_world, b->body, &rd->prev_types[i]))) {
            free_ragdoll_buffers(rd);
            return RMJ_ERR_STALE_HANDLE;
        }
        for (rmj_u32 j = 0U; j < i; ++j) {
            if (rmj_handle_eq(rd->bindings[j].body.handle, b->body.handle)) {
                free_ragdoll_buffers(rd);
                return RMJ_ERR_INVALID_ARG;
            }
        }
        if (!isfinite(b->weight) || b->weight < 0.0f || b->weight > 1.0f ||
            !tr_finite_valid(b->body_offset)) {
            free_ragdoll_buffers(rd);
            return RMJ_ERR_INVALID_ARG;
        }
        if (b->is_root_body) {
            if (rd->root_binding_idx != UINT32_MAX) {
                free_ragdoll_buffers(rd);
                return RMJ_ERR_INVALID_ARG;
            }
            rd->root_binding_idx = i;
        }
        rmj_transform off_rigid = rigid_only(b->body_offset);
        rmj_transform inv_off;
        if (!rmj_transform_inverse(off_rigid, &inv_off)) {
            free_ragdoll_buffers(rd);
            return RMJ_ERR_INVALID_ARG;
        }
        rd->bindings[i] = *b;
        rd->bindings[i].body_offset = off_rigid;
        rd->inv_offsets[i] = inv_off;
        rd->bind_map[b->bone_index] = i;
        rd->ignore_bodies[i] = b->body;
    }

    for (rmj_u32 i = 0U; i < desc->binding_count; ++i) {
        rmj_result sr = rmj_physics_body_set_type(desc->phys_world, rd->bindings[i].body,
                                                  RMJ_PHYS_BODY_KINEMATIC, 0.0f);
        if (!rmj_result_is_ok(sr)) {
            for (rmj_u32 k = 0U; k < i; ++k) {
                (void)rmj_physics_body_set_type(desc->phys_world, rd->bindings[k].body, rd->prev_types[k], 0.0f);
            }
            free_ragdoll_buffers(rd);
            return sr;
        }
    }

    *out_ragdoll = rd;
    return RMJ_OK;
}

void rmj_ragdoll_destroy(rmj_ragdoll* ragdoll) {
    free_ragdoll_buffers(ragdoll);
}

rmj_ragdoll_mode rmj_ragdoll_get_mode(const rmj_ragdoll* ragdoll) {
    return ragdoll ? ragdoll->mode : RMJ_RAGDOLL_ANIMATED;
}

rmj_u32 rmj_ragdoll_get_binding_count(const rmj_ragdoll* ragdoll) {
    return ragdoll ? ragdoll->binding_count : 0U;
}

rmj_f32 rmj_ragdoll_get_blend_alpha(const rmj_ragdoll* ragdoll) {
    if (!ragdoll) return 0.0f;
    if (ragdoll->mode == RMJ_RAGDOLL_SIMULATED) return 1.0f;
    if (ragdoll->mode == RMJ_RAGDOLL_ANIMATED)  return 0.0f;
    if (ragdoll->blend_duration <= 1e-6f)       return 1.0f;
    rmj_f32 u = ragdoll->blend_timer / ragdoll->blend_duration;
    if (u < 0.0f) u = 0.0f;
    if (u > 1.0f) u = 1.0f;
    return rmj_smoothstepf(0.0f, 1.0f, u);
}

rmj_result rmj_ragdoll_sync_to_physics(rmj_ragdoll* rd,
                                       const rmj_transform* character_world_tr,
                                       const rmj_anim_pose* pose,
                                       rmj_f32 dt) {
    if (!rd || !character_world_tr || !pose || !pose->local_transforms ||
        !tr_finite_valid(*character_world_tr) || !isfinite(dt) || dt < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (pose->bone_count != rd->bone_count) return RMJ_ERR_INVALID_ARG;
    const rmj_u32* topo = NULL;
    rmj_result vr = validate_ragdoll_live(rd, &topo, NULL);
    if (!rmj_result_is_ok(vr)) return vr;

    if (rd->mode == RMJ_RAGDOLL_SIMULATED || rd->mode == RMJ_RAGDOLL_BLENDING_TO_RAGDOLL) {
        /* Dynamic physics owns every bound body during simulation */
        return RMJ_OK;
    }

    (void)eval_world_from_pose(rd, topo, *character_world_tr, pose);

    for (rmj_u32 i = 0U; i < rd->binding_count; ++i) {
        if (rd->mode == RMJ_RAGDOLL_PARTIAL && rd->bindings[i].weight > RMJ_RAGDOLL_WEIGHT_EPS) {
            continue; /* Never overwrite dynamic limb bodies */
        }
        rmj_u32 bone = rd->bindings[i].bone_index;
        rmj_transform bone_rigid = rigid_only(rd->world_tr[bone]);
        rmj_transform body_w = rmj_transform_mul(bone_rigid, rd->bindings[i].body_offset);

        if (rd->has_prev_body[i] && dt > 1e-5f) {
            rmj_vec3 delta_p = rmj_v3_sub(body_w.pos, rd->prev_body_pos[i]);
            if (rmj_v3_len_sq(delta_p) > 25.0f) {
                /* Teleport jump (>5m/step): reset velocity instead of launching ragdoll */
                rd->last_lin_vel[i] = rmj_v3(0.0f, 0.0f, 0.0f);
                rd->last_ang_vel[i] = rmj_v3(0.0f, 0.0f, 0.0f);
            } else {
                rmj_vec3 lv = rmj_v3_scale(delta_p, 1.0f / dt);
                rmj_vec3 av = quat_delta_ang_vel(rd->prev_body_rot[i], body_w.rot, dt);
                rmj_f32 lmag = rmj_v3_len(lv);
                rmj_f32 amag = rmj_v3_len(av);
                if (!isfinite(lmag)) lv = rmj_v3(0.0f, 0.0f, 0.0f);
                else if (lmag > 50.0f) lv = rmj_v3_scale(lv, 50.0f / lmag);
                if (!isfinite(amag)) av = rmj_v3(0.0f, 0.0f, 0.0f);
                else if (amag > 30.0f) av = rmj_v3_scale(av, 30.0f / amag);
                rd->last_lin_vel[i] = lv;
                rd->last_ang_vel[i] = av;
            }
        } else {
            rd->last_lin_vel[i] = rmj_v3(0.0f, 0.0f, 0.0f);
            rd->last_ang_vel[i] = rmj_v3(0.0f, 0.0f, 0.0f);
        }
        rd->prev_body_pos[i] = body_w.pos;
        rd->prev_body_rot[i] = body_w.rot;
        rd->has_prev_body[i] = true;

        rmj_result sr = rmj_physics_body_set_pose(rd->phys_world, rd->bindings[i].body, body_w.pos, body_w.rot);
        if (!rmj_result_is_ok(sr)) return sr;
        sr = rmj_physics_body_set_velocity(rd->phys_world, rd->bindings[i].body,
                                           rd->last_lin_vel[i], rd->last_ang_vel[i]);
        if (!rmj_result_is_ok(sr)) return sr;
    }
    return RMJ_OK;
}

rmj_result rmj_ragdoll_trigger_ragdoll(rmj_ragdoll* rd,
                                       const rmj_transform* character_world_tr,
                                       const rmj_anim_pose* current_pose,
                                       rmj_f32 blend_in_sec,
                                       rmj_f32 velocity_scale) {
    if (!rd || !character_world_tr || !current_pose || !current_pose->local_transforms ||
        !tr_finite_valid(*character_world_tr) ||
        !isfinite(blend_in_sec) || blend_in_sec < 0.0f ||
        !isfinite(velocity_scale) || velocity_scale < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (current_pose->bone_count != rd->bone_count) return RMJ_ERR_INVALID_ARG;
    const rmj_u32* topo = NULL;
    rmj_result vr = validate_ragdoll_live(rd, &topo, NULL);
    if (!rmj_result_is_ok(vr)) return vr;

    rmj_phys_body_state saved_states[64];
    rmj_phys_body_state* heap_states = NULL;
    rmj_phys_body_state* prev_states = saved_states;
    if (rd->binding_count > 64U) {
        heap_states = (rmj_phys_body_state*)rmj_alloc_aligned(
            rd->alloc, sizeof(rmj_phys_body_state) * (rmj_usize)rd->binding_count,
            _Alignof(rmj_phys_body_state), RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
        if (!heap_states) return RMJ_ERR_OUT_OF_MEMORY;
        prev_states = heap_states;
    }
    for (rmj_u32 i = 0U; i < rd->binding_count; ++i) {
        rmj_result tr = rmj_physics_body_get_type(rd->phys_world, rd->bindings[i].body, &rd->prev_types[i]);
        if (rmj_result_is_ok(tr)) tr = rmj_physics_body_get_state(rd->phys_world, rd->bindings[i].body, &prev_states[i]);
        if (!rmj_result_is_ok(tr)) {
            if (heap_states) {
                rmj_free_aligned(rd->alloc, heap_states, sizeof(rmj_phys_body_state) * (rmj_usize)rd->binding_count,
                                 RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
            }
            return tr;
        }
    }

    rmj_ragdoll_mode prev_mode = rd->mode;
    memcpy(rd->snapshot_local, current_pose->local_transforms,
           sizeof(rmj_transform) * (rmj_usize)rd->bone_count);
    (void)eval_world_from_pose(rd, topo, *character_world_tr, current_pose);

    rmj_result fail_r = RMJ_OK;
    rmj_u32 mutated = 0U;
    for (rmj_u32 i = 0U; i < rd->binding_count; ++i) {
        bool already_dynamic = (prev_mode == RMJ_RAGDOLL_SIMULATED) ||
                               (prev_mode == RMJ_RAGDOLL_BLENDING_TO_RAGDOLL) ||
                               (prev_mode == RMJ_RAGDOLL_PARTIAL && rd->bindings[i].weight > RMJ_RAGDOLL_WEIGHT_EPS);
        if (already_dynamic) {
            (void)rmj_physics_body_wake(rd->phys_world, rd->bindings[i].body);
            continue;
        }
        rmj_u32 bone = rd->bindings[i].bone_index;
        rmj_transform bone_rigid = rigid_only(rd->world_tr[bone]);
        rmj_transform body_w = rmj_transform_mul(bone_rigid, rd->bindings[i].body_offset);
        mutated = i + 1U;
        rmj_result sr = rmj_physics_body_set_type(rd->phys_world, rd->bindings[i].body, RMJ_PHYS_BODY_DYNAMIC, 0.0f);
        if (!rmj_result_is_ok(sr)) { fail_r = sr; break; }
        sr = rmj_physics_body_set_pose(rd->phys_world, rd->bindings[i].body, body_w.pos, body_w.rot);
        if (!rmj_result_is_ok(sr)) { fail_r = sr; break; }
        rmj_vec3 lv = rd->has_prev_body[i] ? rmj_v3_scale(rd->last_lin_vel[i], velocity_scale)
                                           : rmj_v3(0.0f, 0.0f, 0.0f);
        rmj_vec3 av = rd->has_prev_body[i] ? rmj_v3_scale(rd->last_ang_vel[i], velocity_scale)
                                           : rmj_v3(0.0f, 0.0f, 0.0f);
        sr = rmj_physics_body_set_velocity(rd->phys_world, rd->bindings[i].body, lv, av);
        if (!rmj_result_is_ok(sr)) { fail_r = sr; break; }
        (void)rmj_physics_body_wake(rd->phys_world, rd->bindings[i].body);
    }

    if (!rmj_result_is_ok(fail_r)) {
        for (rmj_u32 k = 0U; k < mutated; ++k) {
            (void)rmj_physics_body_set_type(rd->phys_world, rd->bindings[k].body, rd->prev_types[k], 0.0f);
            (void)rmj_physics_body_set_pose(rd->phys_world, rd->bindings[k].body,
                                            prev_states[k].position, prev_states[k].rotation);
            (void)rmj_physics_body_set_velocity(rd->phys_world, rd->bindings[k].body,
                                                prev_states[k].linear_velocity, prev_states[k].angular_velocity);
        }
        if (heap_states) {
            rmj_free_aligned(rd->alloc, heap_states, sizeof(rmj_phys_body_state) * (rmj_usize)rd->binding_count,
                             RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
        }
        return fail_r;
    }

    if (heap_states) {
        rmj_free_aligned(rd->alloc, heap_states, sizeof(rmj_phys_body_state) * (rmj_usize)rd->binding_count,
                         RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    }

    if (blend_in_sec > 1e-6f) {
        rd->mode = RMJ_RAGDOLL_BLENDING_TO_RAGDOLL;
        rd->blend_timer = 0.0f;
        rd->blend_duration = blend_in_sec;
    } else {
        rd->mode = RMJ_RAGDOLL_SIMULATED;
        rd->blend_timer = 0.0f;
        rd->blend_duration = 0.0f;
    }
    return RMJ_OK;
}

rmj_result rmj_ragdoll_set_partial_mode(rmj_ragdoll* rd) {
    rmj_result vr = validate_ragdoll_live(rd, NULL, NULL);
    if (!rmj_result_is_ok(vr)) return vr;

    for (rmj_u32 i = 0U; i < rd->binding_count; ++i) {
        rmj_result tr = rmj_physics_body_get_type(rd->phys_world, rd->bindings[i].body, &rd->prev_types[i]);
        if (!rmj_result_is_ok(tr)) return tr;
    }

    for (rmj_u32 i = 0U; i < rd->binding_count; ++i) {
        bool dyn = (rd->bindings[i].weight > RMJ_RAGDOLL_WEIGHT_EPS);
        rmj_phys_body_type target_t = dyn ? RMJ_PHYS_BODY_DYNAMIC : RMJ_PHYS_BODY_KINEMATIC;
        rmj_result sr = rmj_physics_body_set_type(rd->phys_world, rd->bindings[i].body, target_t, 0.0f);
        if (!rmj_result_is_ok(sr)) {
            for (rmj_u32 k = 0U; k < i; ++k) {
                (void)rmj_physics_body_set_type(rd->phys_world, rd->bindings[k].body, rd->prev_types[k], 0.0f);
            }
            return sr;
        }
        if (rd->prev_types[i] != target_t) {
            (void)rmj_physics_body_set_velocity(rd->phys_world, rd->bindings[i].body,
                                                rmj_v3(0.0f, 0.0f, 0.0f), rmj_v3(0.0f, 0.0f, 0.0f));
        }
        if (dyn) {
            (void)rmj_physics_body_wake(rd->phys_world, rd->bindings[i].body);
        }
    }
    for (rmj_u32 i = 0U; i < rd->binding_count; ++i) {
        if (rd->bindings[i].weight <= RMJ_RAGDOLL_WEIGHT_EPS) {
            rd->has_prev_body[i] = false;
        }
    }
    rd->mode = RMJ_RAGDOLL_PARTIAL;
    rd->blend_timer = 0.0f;
    rd->blend_duration = 0.0f;
    return RMJ_OK;
}

rmj_result rmj_ragdoll_set_bone_weight(rmj_ragdoll* rd, rmj_u32 bone_index, rmj_f32 weight) {
    if (!rd || !isfinite(weight) || weight < 0.0f || weight > 1.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (bone_index >= rd->bone_count) return RMJ_ERR_INVALID_ARG;
    rmj_u32 bi = rd->bind_map[bone_index];
    if (bi == UINT32_MAX) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = validate_ragdoll_live(rd, NULL, NULL);
    if (!rmj_result_is_ok(vr)) return vr;

    if (rd->mode == RMJ_RAGDOLL_PARTIAL) {
        rmj_phys_body_type old_t = RMJ_PHYS_BODY_KINEMATIC;
        rmj_result tr = rmj_physics_body_get_type(rd->phys_world, rd->bindings[bi].body, &old_t);
        if (!rmj_result_is_ok(tr)) return tr;
        bool dyn = (weight > RMJ_RAGDOLL_WEIGHT_EPS);
        rmj_phys_body_type new_t = dyn ? RMJ_PHYS_BODY_DYNAMIC : RMJ_PHYS_BODY_KINEMATIC;
        rmj_result sr = rmj_physics_body_set_type(rd->phys_world, rd->bindings[bi].body, new_t, 0.0f);
        if (!rmj_result_is_ok(sr)) return sr;
        if (old_t != new_t) {
            (void)rmj_physics_body_set_velocity(rd->phys_world, rd->bindings[bi].body,
                                                rmj_v3(0.0f, 0.0f, 0.0f), rmj_v3(0.0f, 0.0f, 0.0f));
        }
        if (dyn) {
            (void)rmj_physics_body_wake(rd->phys_world, rd->bindings[bi].body);
        } else {
            rd->has_prev_body[bi] = false;
        }
    }
    rd->bindings[bi].weight = weight;
    return RMJ_OK;
}

rmj_result rmj_ragdoll_recover(rmj_ragdoll* rd,
                               const rmj_ragdoll_recover_desc* cfg,
                               rmj_transform* io_character_tr,
                               const rmj_anim_pose* current_pose) {
    if (!rd || !io_character_tr || !current_pose || !current_pose->local_transforms ||
        !tr_finite_valid(*io_character_tr)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (current_pose->bone_count != rd->bone_count) return RMJ_ERR_INVALID_ARG;
    const rmj_u32* topo = NULL;
    rmj_result vr = validate_ragdoll_live(rd, &topo, NULL);
    if (!rmj_result_is_ok(vr)) return vr;

    if (cfg) {
        if (!isfinite(cfg->blend_duration) || cfg->blend_duration < 0.0f ||
            !v3_finite(cfg->up_axis) || !v3_finite(cfg->forward_axis_local) ||
            !isfinite(cfg->ray_up_offset) || !isfinite(cfg->ray_max_dist) ||
            !isfinite(cfg->foot_height_offset)) {
            return RMJ_ERR_INVALID_ARG;
        }
    }

    for (rmj_u32 i = 0U; i < rd->binding_count; ++i) {
        rmj_result tr = rmj_physics_body_get_type(rd->phys_world, rd->bindings[i].body, &rd->prev_types[i]);
        if (!rmj_result_is_ok(tr)) return tr;
    }

    rmj_transform new_char_tr = *io_character_tr;
    if (cfg) {
        rmj_result er = eval_world_from_physics(rd, topo, *io_character_tr, current_pose);
        if (!rmj_result_is_ok(er)) return er;

        if (cfg->align_root_to_phys && rd->root_binding_idx != UINT32_MAX) {
            rmj_u32 rbi = rd->root_binding_idx;
            rmj_phys_body_state rst;
            rmj_result sr = rmj_physics_body_get_state(rd->phys_world, rd->bindings[rbi].body, &rst);
            if (!rmj_result_is_ok(sr)) return sr;

            rmj_transform root_body_w = { rst.position, safe_quat_norm(rst.rotation), { 1.0f, 1.0f, 1.0f } };
            rmj_transform root_bone_w = rmj_transform_mul(root_body_w, rd->inv_offsets[rbi]);

            rmj_vec3 up_u = (rmj_v3_len_sq(cfg->up_axis) > 1e-8f)
                ? rmj_v3_norm(cfg->up_axis) : rmj_v3(0.0f, 1.0f, 0.0f);
            rmj_vec3 fwd_l = (rmj_v3_len_sq(cfg->forward_axis_local) > 1e-8f)
                ? rmj_v3_norm(cfg->forward_axis_local) : rmj_v3(0.0f, 0.0f, -1.0f);

            rmj_vec3 new_pos = root_bone_w.pos;
            if (cfg->raycast_ground) {
                rmj_f32 up_off = (cfg->ray_up_offset > 0.0f) ? cfg->ray_up_offset : 0.5f;
                rmj_f32 max_d  = (cfg->ray_max_dist  > 0.0f) ? cfg->ray_max_dist  : 3.0f;
                rmj_u32 mask   = cfg->ground_layer_mask ? cfg->ground_layer_mask : RMJ_PHYS_LAYER_DEFAULT;
                rmj_vec3 ray_o = rmj_v3_add(root_bone_w.pos, rmj_v3_scale(up_u, up_off));
                rmj_phys_ray_hit hit;
                rmj_result rr = rmj_physics_raycast_ignore_list(rd->phys_world, ray_o, rmj_v3_neg(up_u),
                                                                max_d, mask, rd->ignore_bodies,
                                                                rd->binding_count, &hit);
                if (rmj_result_is_ok(rr) && hit.hit) {
                    new_pos = rmj_v3_add(hit.point, rmj_v3_scale(up_u, cfg->foot_height_offset));
                }
            }
            new_char_tr.pos = new_pos;
            new_char_tr.rot = compute_upright_rot_from_forward(
                root_bone_w.rot, up_u, fwd_l, new_char_tr.rot);
        }

        /* Capture snapshot_local relative to new_char_tr so recovery frame 0 has zero pop */
        for (rmj_u32 ti = 0U; ti < rd->bone_count; ++ti) {
            rmj_u32 b = topo[ti];
            rmj_u32 parent = rmj_skeleton_get_bone_parent(rd->skel_reg, rd->skeleton, b);
            rmj_transform p_tr = (parent == RMJ_BONE_NO_PARENT) ? new_char_tr : rd->world_tr[parent];
            rd->snapshot_local[b] = rigid_world_to_local(p_tr, rd->world_tr[b],
                                                         current_pose->local_transforms[b].scale);
        }
    }

    for (rmj_u32 i = 0U; i < rd->binding_count; ++i) {
        rmj_result sr = rmj_physics_body_set_type(rd->phys_world, rd->bindings[i].body,
                                                  RMJ_PHYS_BODY_KINEMATIC, 0.0f);
        if (!rmj_result_is_ok(sr)) {
            for (rmj_u32 k = 0U; k < i; ++k) {
                (void)rmj_physics_body_set_type(rd->phys_world, rd->bindings[k].body, rd->prev_types[k], 0.0f);
            }
            return sr;
        }
    }
    for (rmj_u32 i = 0U; i < rd->binding_count; ++i) {
        (void)rmj_physics_body_set_velocity(rd->phys_world, rd->bindings[i].body,
                                            rmj_v3(0.0f, 0.0f, 0.0f), rmj_v3(0.0f, 0.0f, 0.0f));
        rd->has_prev_body[i] = false;
        rd->last_lin_vel[i] = rmj_v3(0.0f, 0.0f, 0.0f);
        rd->last_ang_vel[i] = rmj_v3(0.0f, 0.0f, 0.0f);
    }

    *io_character_tr = new_char_tr;
    if (cfg && cfg->blend_duration > 1e-6f) {
        rd->mode = RMJ_RAGDOLL_RECOVERING;
        rd->blend_timer = 0.0f;
        rd->blend_duration = cfg->blend_duration;
    } else {
        rd->mode = RMJ_RAGDOLL_ANIMATED;
        rd->blend_timer = 0.0f;
        rd->blend_duration = 0.0f;
    }
    return RMJ_OK;
}

static rmj_vec3 clamp_vec3_mag(rmj_vec3 v, rmj_f32 max_mag) {
    if (max_mag <= 0.0f) return v;
    rmj_f32 lsq = rmj_v3_len_sq(v);
    if (lsq <= max_mag * max_mag) return v;
    return rmj_v3_scale(v, max_mag / sqrtf(lsq));
}

rmj_result rmj_ragdoll_apply_pd_drive(rmj_ragdoll* rd,
                                      const rmj_transform* character_world_tr,
                                      const rmj_anim_pose* target_pose,
                                      const rmj_ragdoll_pd_config* cfg) {
    if (!rd || !character_world_tr || !target_pose || !target_pose->local_transforms || !cfg ||
        !tr_finite_valid(*character_world_tr)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (target_pose->bone_count != rd->bone_count) return RMJ_ERR_INVALID_ARG;
    if (!isfinite(cfg->linear_kp) || cfg->linear_kp < 0.0f ||
        !isfinite(cfg->linear_kd) || cfg->linear_kd < 0.0f ||
        !isfinite(cfg->angular_kp) || cfg->angular_kp < 0.0f ||
        !isfinite(cfg->angular_kd) || cfg->angular_kd < 0.0f ||
        !isfinite(cfg->max_force) || cfg->max_force < 0.0f ||
        !isfinite(cfg->max_torque) || cfg->max_torque < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    const rmj_u32* topo = NULL;
    rmj_result vr = validate_ragdoll_live(rd, &topo, NULL);
    if (!rmj_result_is_ok(vr)) return vr;

    if (rd->mode == RMJ_RAGDOLL_ANIMATED || rd->mode == RMJ_RAGDOLL_RECOVERING) {
        return RMJ_OK;
    }

    (void)eval_world_from_pose(rd, topo, *character_world_tr, target_pose);
    for (rmj_u32 i = 0U; i < rd->binding_count; ++i) {
        rmj_f32 w = (rd->mode == RMJ_RAGDOLL_PARTIAL) ? rd->bindings[i].weight : 1.0f;
        if (rd->mode == RMJ_RAGDOLL_PARTIAL && w <= RMJ_RAGDOLL_WEIGHT_EPS) continue;

        rmj_phys_body_state st;
        rmj_result sr = rmj_physics_body_get_state(rd->phys_world, rd->bindings[i].body, &st);
        if (!rmj_result_is_ok(sr)) return sr;

        rmj_u32 bone = rd->bindings[i].bone_index;
        rmj_transform bone_rigid = rigid_only(rd->world_tr[bone]);
        rmj_transform tgt_body = rmj_transform_mul(bone_rigid, rd->bindings[i].body_offset);

        if (cfg->linear_kp > 0.0f || cfg->linear_kd > 0.0f) {
            rmj_vec3 pos_err = rmj_v3_sub(tgt_body.pos, st.position);
            rmj_vec3 force = rmj_v3_sub(
                rmj_v3_scale(pos_err, cfg->linear_kp * w),
                rmj_v3_scale(st.linear_velocity, cfg->linear_kd * w));
            force = clamp_vec3_mag(force, cfg->max_force);
            sr = rmj_physics_body_add_force(rd->phys_world, rd->bindings[i].body, force);
            if (!rmj_result_is_ok(sr)) return sr;
        }
        if (cfg->angular_kp > 0.0f || cfg->angular_kd > 0.0f) {
            rmj_quat q_cur = safe_quat_norm(st.rotation);
            rmj_quat q_err = rmj_quat_norm(rmj_quat_mul(tgt_body.rot, rmj_quat_conj(q_cur)));
            if (q_err.w < 0.0f) {
                q_err = (rmj_quat){ -q_err.x, -q_err.y, -q_err.z, -q_err.w };
            }
            rmj_vec3 qv = rmj_v3(q_err.x, q_err.y, q_err.z);
            rmj_f32 s = rmj_v3_len(qv);
            rmj_vec3 rot_err = (s > 1e-6f) ? rmj_v3_scale(qv, (2.0f * atan2f(s, q_err.w)) / s)
                                           : rmj_v3(0.0f, 0.0f, 0.0f);
            rmj_vec3 torque = rmj_v3_sub(
                rmj_v3_scale(rot_err, cfg->angular_kp * w),
                rmj_v3_scale(st.angular_velocity, cfg->angular_kd * w));
            torque = clamp_vec3_mag(torque, cfg->max_torque);
            sr = rmj_physics_body_add_torque(rd->phys_world, rd->bindings[i].body, torque);
            if (!rmj_result_is_ok(sr)) return sr;
        }
    }
    return RMJ_OK;
}

rmj_result rmj_ragdoll_sync_from_physics(rmj_ragdoll* rd,
                                         rmj_f32 dt,
                                         rmj_transform* io_character_tr,
                                         bool sync_root_transform,
                                         rmj_anim_pose* io_pose) {
    if (!rd || !io_character_tr || !io_pose || !io_pose->local_transforms ||
        !tr_finite_valid(*io_character_tr) || !isfinite(dt) || dt < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (io_pose->bone_count != rd->bone_count) return RMJ_ERR_INVALID_ARG;
    const rmj_u32* topo = NULL;
    rmj_result vr = validate_ragdoll_live(rd, &topo, NULL);
    if (!rmj_result_is_ok(vr)) return vr;

    if (rd->mode == RMJ_RAGDOLL_ANIMATED) {
        return RMJ_OK;
    }

    if (rd->mode == RMJ_RAGDOLL_BLENDING_TO_RAGDOLL || rd->mode == RMJ_RAGDOLL_RECOVERING) {
        rd->blend_timer += dt;
        if (rd->blend_timer > rd->blend_duration) rd->blend_timer = rd->blend_duration;
    }
    rmj_f32 alpha = rmj_ragdoll_get_blend_alpha(rd);

    if (rd->mode == RMJ_RAGDOLL_RECOVERING) {
        for (rmj_u32 b = 0U; b < rd->bone_count; ++b) {
            io_pose->local_transforms[b] = tr_blend(rd->snapshot_local[b],
                                                    io_pose->local_transforms[b], alpha);
        }
        if (rd->blend_timer >= rd->blend_duration) {
            rd->mode = RMJ_RAGDOLL_ANIMATED;
            rd->blend_timer = 0.0f;
            rd->blend_duration = 0.0f;
        }
        io_pose->globals_valid = false;
        io_pose->skin_valid = false;
        return RMJ_OK;
    }

    /* SIMULATED, BLENDING_TO_RAGDOLL, or PARTIAL */
    rmj_transform char_tr = *io_character_tr;
    for (rmj_u32 ti = 0U; ti < rd->bone_count; ++ti) {
        rmj_u32 b = topo[ti];
        rmj_u32 parent = rmj_skeleton_get_bone_parent(rd->skel_reg, rd->skeleton, b);
        rmj_transform p_tr = (parent == RMJ_BONE_NO_PARENT) ? char_tr : rd->world_tr[parent];
        rmj_transform anim_loc = io_pose->local_transforms[b];
        anim_loc.rot = safe_quat_norm(anim_loc.rot);
        rmj_u32 bi = rd->bind_map[b];

        rmj_transform out_loc = anim_loc;
        if (bi != UINT32_MAX) {
            rmj_f32 bw = rd->bindings[bi].weight;
            bool read_phys = (rd->mode != RMJ_RAGDOLL_PARTIAL) || (bw > RMJ_RAGDOLL_WEIGHT_EPS);
            if (read_phys) {
                rmj_phys_body_state st;
                rmj_result sr = rmj_physics_body_get_state(rd->phys_world, rd->bindings[bi].body, &st);
                if (!rmj_result_is_ok(sr)) return sr;
                rmj_transform body_w = { st.position, safe_quat_norm(st.rotation), { 1.0f, 1.0f, 1.0f } };
                rmj_transform bone_w = rmj_transform_mul(body_w, rd->inv_offsets[bi]);
                rmj_transform phys_loc = rigid_world_to_local(p_tr, bone_w, anim_loc.scale);
                rmj_transform target_loc = (rd->mode == RMJ_RAGDOLL_SIMULATED)
                    ? phys_loc : tr_blend(anim_loc, phys_loc, bw);
                out_loc = (rd->mode == RMJ_RAGDOLL_BLENDING_TO_RAGDOLL)
                    ? tr_blend(rd->snapshot_local[b], target_loc, alpha)
                    : target_loc;
            }
        } else if (rd->mode == RMJ_RAGDOLL_BLENDING_TO_RAGDOLL) {
            out_loc = tr_blend(rd->snapshot_local[b], anim_loc, alpha);
        }

        io_pose->local_transforms[b] = out_loc;
        rd->world_tr[b] = rmj_transform_mul(p_tr, out_loc);
    }

    if (rd->mode == RMJ_RAGDOLL_BLENDING_TO_RAGDOLL && rd->blend_timer >= rd->blend_duration) {
        rd->mode = RMJ_RAGDOLL_SIMULATED;
        rd->blend_timer = 0.0f;
        rd->blend_duration = 0.0f;
    }

    if (sync_root_transform && rd->mode == RMJ_RAGDOLL_SIMULATED && rd->root_binding_idx != UINT32_MAX) {
        rmj_u32 rbi = rd->root_binding_idx;
        rmj_transform root_bone_w = rigid_only(rd->world_tr[rd->bindings[rbi].bone_index]);
        rmj_transform new_char_tr = { root_bone_w.pos, root_bone_w.rot, io_character_tr->scale };
        for (rmj_u32 ti = 0U; ti < rd->bone_count; ++ti) {
            rmj_u32 b = topo[ti];
            if (rmj_skeleton_get_bone_parent(rd->skel_reg, rd->skeleton, b) == RMJ_BONE_NO_PARENT) {
                io_pose->local_transforms[b] = rigid_world_to_local(
                    new_char_tr, rd->world_tr[b], io_pose->local_transforms[b].scale);
            }
        }
        *io_character_tr = new_char_tr;
    }

    io_pose->globals_valid = false;
    io_pose->skin_valid = false;
    return RMJ_OK;
}
