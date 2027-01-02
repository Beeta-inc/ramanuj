#include "physics_internal.h"

#include <float.h>
#include <math.h>
#include <string.h>

#define RMJ_PHYS_COMP_NAME "rmj_comp_physics_body"

static inline rmj_f32 clampf(rmj_f32 v, rmj_f32 lo, rmj_f32 hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline bool v3_finite(rmj_vec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static inline bool quat_finite(rmj_quat q) {
    return isfinite(q.x) && isfinite(q.y) && isfinite(q.z) && isfinite(q.w);
}

static inline bool layers_collide(const rmj_phys_body* a, const rmj_phys_body* b) {
    return ((a->layer & b->mask) != 0U) && ((b->layer & a->mask) != 0U);
}

static void build_tangent_basis(rmj_vec3 n, rmj_vec3* out_t0, rmj_vec3* out_t1) {
    rmj_vec3 un = rmj_v3_norm_fallback(n, rmj_v3(0.0f, 1.0f, 0.0f));
    rmj_f32 sign = (un.z >= 0.0f) ? 1.0f : -1.0f;
    rmj_f32 a = -1.0f / (sign + un.z);
    rmj_f32 b = un.x * un.y * a;
    *out_t0 = rmj_v3(1.0f + sign * un.x * un.x * a, sign * b, -sign * un.x);
    *out_t1 = rmj_v3(b, sign + un.y * un.y * a, -un.y);
}

static rmj_result grow_array(const rmj_allocator* a, void** ptr, rmj_u32* cap,
                             rmj_usize elem_sz, rmj_usize elem_align, rmj_u32 need) {
    if (need <= *cap) return RMJ_OK;
    if (*cap > UINT32_MAX / 2U) return RMJ_ERR_CAPACITY;
    rmj_u32 nc = (*cap == 0U) ? 256U : (*cap * 2U);
    while (nc < need) {
        if (nc > UINT32_MAX / 2U) { nc = need; break; }
        nc *= 2U;
    }
    rmj_usize ob = 0U, nb = 0U;
    if (!rmj_mul_size_checked((rmj_usize)(*cap), elem_sz, &ob) ||
        !rmj_mul_size_checked((rmj_usize)nc, elem_sz, &nb)) {
        return RMJ_ERR_CAPACITY;
    }
    void* np = rmj_realloc_aligned(a, *ptr, ob, nb, elem_align,
                                   RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    if (!np) return RMJ_ERR_OUT_OF_MEMORY;
    *ptr = np;
    *cap = nc;
    return RMJ_OK;
}

typedef struct wake_ov_ctx {
    rmj_physics_world* w;
    rmj_aabb box;
    rmj_u32 ignore_idx;
} wake_ov_ctx;

static void wake_ov_visit(rmj_u32 body_idx, void* vctx) {
    wake_ov_ctx* c = (wake_ov_ctx*)vctx;
    if (body_idx == c->ignore_idx) return;
    rmj_phys_body* o = &c->w->bodies[body_idx];
    if (!o->active || o->type != RMJ_PHYS_BODY_DYNAMIC || !o->sleeping) return;
    if (rmj_aabb_intersects(c->box, o->world_aabb)) {
        o->sleeping = false;
        o->sleep_timer = 0.0f;
    }
}

static void wake_overlapping_bodies(rmj_physics_world* w, rmj_aabb box, bool unbounded, rmj_u32 ignore_idx) {
    if (unbounded) {
        for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
            if (i == ignore_idx) continue;
            rmj_phys_body* o = &w->bodies[i];
            if (!o->active || o->type != RMJ_PHYS_BODY_DYNAMIC || !o->sleeping) continue;
            o->sleeping = false;
            o->sleep_timer = 0.0f;
        }
        return;
    }
    wake_ov_ctx ctx = { w, box, ignore_idx };
    if (!rmj_dbvt_query_aabb_ex(&w->dynamic_bvh, box, wake_ov_visit, &ctx)) {
        w->overflow_bvh++;
    }
}

static void clear_joint_warm_state(rmj_phys_joint* j) {
    j->lambda_dist = 0.0f;
    j->lambda_lin = rmj_v3(0.0f, 0.0f, 0.0f);
    j->lambda_ang = rmj_v3(0.0f, 0.0f, 0.0f);
    j->lambda_ang_align = rmj_v3(0.0f, 0.0f, 0.0f);
    j->lambda_ang_fixed = rmj_v3(0.0f, 0.0f, 0.0f);
    j->lambda_limit_min = 0.0f;
    j->lambda_limit_max = 0.0f;
    j->lambda_swing = 0.0f;
    j->lambda_twist_min = 0.0f;
    j->lambda_twist_max = 0.0f;
    j->lambda_motor = 0.0f;
    j->last_limit_min_active = false;
    j->last_limit_max_active = false;
    j->last_swing_active = false;
    j->last_twist_min_active = false;
    j->last_twist_max_active = false;
}

static void clear_body_joint_warm(rmj_physics_world* w, rmj_phys_body_h body) {
    for (rmj_u32 ji = 0U; ji < w->max_joints; ++ji) {
        rmj_phys_joint* j = &w->joints[ji];
        if (!j->active) continue;
        if (rmj_handle_eq(j->body_a.handle, body.handle) ||
            rmj_handle_eq(j->body_b.handle, body.handle)) {
            clear_joint_warm_state(j);
            if (rmj_result_is_ok(rmj_handle_pool_validate(&w->body_handles, j->body_a.handle))) {
                j->prev_rot_a = w->bodies[j->body_a.handle.index].rotation;
            }
        }
    }
}

static inline rmj_u64 pair_key_u64(rmj_u32 a, rmj_u32 b) {
    if (a > b) { rmj_u32 t = a; a = b; b = t; }
    return ((rmj_u64)a << 32U) | (rmj_u64)b;
}

static inline rmj_u32 hash_u64_mix(rmj_u64 k) {
    k ^= k >> 33U;
    k *= 0xFF51AFD7ED558CCDULL;
    k ^= k >> 33U;
    k *= 0xC4CEB9FE1A85EC53ULL;
    k ^= k >> 33U;
    return (rmj_u32)(k & 0xFFFFFFFFU);
}

static void free_leaf_owned(const rmj_allocator* a, rmj_phys_shape_owned* leaf) {
    if (leaf->hf_heights) {
        rmj_usize sz = sizeof(rmj_f32) * (rmj_usize)leaf->hf_width * (rmj_usize)leaf->hf_depth;
        rmj_free_aligned(a, leaf->hf_heights, sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (leaf->tri_verts) {
        rmj_usize sz = sizeof(rmj_vec3) * (rmj_usize)leaf->tri_vert_count;
        rmj_free_aligned(a, leaf->tri_verts, sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (leaf->tri_indices) {
        rmj_usize sz = sizeof(rmj_u32) * (rmj_usize)leaf->tri_index_count;
        rmj_free_aligned(a, leaf->tri_indices, sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    rmj_tri_bvh_destroy(&leaf->tri_bvh);
    if (leaf->convex_pts) {
        rmj_usize sz = sizeof(rmj_vec3) * (rmj_usize)leaf->convex_count;
        rmj_free_aligned(a, leaf->convex_pts, sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    memset(leaf, 0, sizeof(*leaf));
}

static void free_body_shapes(const rmj_allocator* a, rmj_phys_body* b) {
    if (!b->leaves) return;
    for (rmj_u32 i = 0U; i < b->leaf_count; ++i) {
        free_leaf_owned(a, &b->leaves[i]);
    }
    rmj_free_aligned(a, b->leaves, sizeof(rmj_phys_shape_owned) * (rmj_usize)b->leaf_count,
                     RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    b->leaves = NULL;
    b->leaf_count = 0U;
}

static rmj_result copy_leaf(const rmj_allocator* a, const rmj_phys_shape_leaf* src,
                            rmj_phys_shape_owned* dst, rmj_f32* out_min_ext) {
    memset(dst, 0, sizeof(*dst));
    if (!v3_finite(src->local_pos) || !quat_finite(src->local_rot)) return RMJ_ERR_INVALID_ARG;
    dst->type = src->type;
    dst->local_pos = src->local_pos;
    rmj_f32 qlen = src->local_rot.x * src->local_rot.x + src->local_rot.y * src->local_rot.y +
                   src->local_rot.z * src->local_rot.z + src->local_rot.w * src->local_rot.w;
    dst->local_rot = (qlen > 1e-8f) ? rmj_quat_norm(src->local_rot) : rmj_quat_id();

    switch (src->type) {
        case RMJ_PHYS_SHAPE_SPHERE:
            if (!isfinite(src->data.sphere.radius) || src->data.sphere.radius <= 0.0f) return RMJ_ERR_INVALID_ARG;
            dst->radius = src->data.sphere.radius;
            if (dst->radius < *out_min_ext) *out_min_ext = dst->radius;
            return RMJ_OK;

        case RMJ_PHYS_SHAPE_BOX:
            if (!v3_finite(src->data.box.half_extents) ||
                src->data.box.half_extents.x <= 0.0f ||
                src->data.box.half_extents.y <= 0.0f ||
                src->data.box.half_extents.z <= 0.0f) return RMJ_ERR_INVALID_ARG;
            dst->half_extents = src->data.box.half_extents;
            if (dst->half_extents.x < *out_min_ext) *out_min_ext = dst->half_extents.x;
            if (dst->half_extents.y < *out_min_ext) *out_min_ext = dst->half_extents.y;
            if (dst->half_extents.z < *out_min_ext) *out_min_ext = dst->half_extents.z;
            return RMJ_OK;

        case RMJ_PHYS_SHAPE_CAPSULE:
            if (!isfinite(src->data.capsule.radius) || src->data.capsule.radius <= 0.0f ||
                !isfinite(src->data.capsule.half_height) || src->data.capsule.half_height < 0.0f) {
                return RMJ_ERR_INVALID_ARG;
            }
            dst->radius = src->data.capsule.radius;
            dst->half_height = src->data.capsule.half_height;
            if (dst->radius < *out_min_ext) *out_min_ext = dst->radius;
            return RMJ_OK;

        case RMJ_PHYS_SHAPE_PLANE: {
            if (!v3_finite(src->data.plane.normal) || !isfinite(src->data.plane.distance)) {
                return RMJ_ERR_INVALID_ARG;
            }
            rmj_f32 len = rmj_v3_len(src->data.plane.normal);
            if (!isfinite(len) || len <= 1e-6f) return RMJ_ERR_INVALID_ARG;
            dst->plane_normal = rmj_v3_scale(src->data.plane.normal, 1.0f / len);
            dst->plane_distance = src->data.plane.distance;
            return RMJ_OK;
        }

        case RMJ_PHYS_SHAPE_HEIGHTFIELD: {
            const rmj_phys_heightfield_desc* hf = &src->data.heightfield;
            if (!hf->heights || hf->width < 2U || hf->depth < 2U ||
                !isfinite(hf->cell_size_x) || hf->cell_size_x <= 0.0f ||
                !isfinite(hf->cell_size_z) || hf->cell_size_z <= 0.0f ||
                !isfinite(hf->height_scale)) {
                return RMJ_ERR_INVALID_ARG;
            }
            rmj_usize count = 0U, bytes = 0U;
            if (!rmj_mul_size_checked((rmj_usize)hf->width, (rmj_usize)hf->depth, &count) ||
                count > (64U * 1024U * 1024U) ||
                !rmj_mul_size_checked(count, sizeof(rmj_f32), &bytes)) {
                return RMJ_ERR_INVALID_ARG;
            }
            rmj_f32 scale = (hf->height_scale == 0.0f) ? 1.0f : hf->height_scale;
            rmj_f32 min_h = FLT_MAX, max_h = -FLT_MAX;
            for (rmj_usize i = 0U; i < count; ++i) {
                rmj_f32 hv = hf->heights[i] * scale;
                if (!isfinite(hv)) return RMJ_ERR_INVALID_ARG;
                if (hv < min_h) min_h = hv;
                if (hv > max_h) max_h = hv;
            }
            rmj_f32* copy = (rmj_f32*)rmj_alloc_aligned(a, bytes, _Alignof(rmj_f32),
                                                        RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
            if (!copy) return RMJ_ERR_OUT_OF_MEMORY;
            memcpy(copy, hf->heights, bytes);
            dst->hf_heights = copy;
            dst->hf_width = hf->width;
            dst->hf_depth = hf->depth;
            dst->hf_cell_x = hf->cell_size_x;
            dst->hf_cell_z = hf->cell_size_z;
            dst->hf_scale = scale;
            dst->local_bounds.min = rmj_v3(0.0f, min_h, 0.0f);
            dst->local_bounds.max = rmj_v3((rmj_f32)(hf->width - 1U) * hf->cell_size_x,
                                           max_h,
                                           (rmj_f32)(hf->depth - 1U) * hf->cell_size_z);
            return RMJ_OK;
        }

        case RMJ_PHYS_SHAPE_TRI_MESH: {
            const rmj_phys_trimesh_desc* tm = &src->data.trimesh;
            if (!tm->vertices || tm->vertex_count == 0U || tm->vertex_count > 1048576U ||
                !tm->indices || tm->index_count == 0U || tm->index_count > 3145728U ||
                (tm->index_count % 3U) != 0U) {
                return RMJ_ERR_INVALID_ARG;
            }
            for (rmj_u32 i = 0U; i < tm->vertex_count; ++i) {
                if (!v3_finite(tm->vertices[i])) return RMJ_ERR_INVALID_ARG;
            }
            for (rmj_u32 i = 0U; i < tm->index_count; ++i) {
                if (tm->indices[i] >= tm->vertex_count) return RMJ_ERR_INVALID_ARG;
            }
            rmj_usize vb = 0U, ib = 0U;
            if (!rmj_mul_size_checked((rmj_usize)tm->vertex_count, sizeof(rmj_vec3), &vb) ||
                !rmj_mul_size_checked((rmj_usize)tm->index_count, sizeof(rmj_u32), &ib)) {
                return RMJ_ERR_CAPACITY;
            }
            rmj_vec3* vs = (rmj_vec3*)rmj_alloc_aligned(a, vb, _Alignof(rmj_vec3),
                                                        RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
            rmj_u32* is = (rmj_u32*)rmj_alloc_aligned(a, ib, _Alignof(rmj_u32),
                                                      RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
            if (!vs || !is) {
                if (vs) rmj_free_aligned(a, vs, vb, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
                if (is) rmj_free_aligned(a, is, ib, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
                return RMJ_ERR_OUT_OF_MEMORY;
            }
            memcpy(vs, tm->vertices, vb);
            memcpy(is, tm->indices, ib);
            rmj_aabb b = rmj_aabb_empty();
            for (rmj_u32 i = 0U; i < tm->vertex_count; ++i) b = rmj_aabb_expand_point(b, vs[i]);
            rmj_result br = rmj_tri_bvh_build(&dst->tri_bvh, a, vs, is, tm->index_count);
            if (!rmj_result_is_ok(br)) {
                rmj_free_aligned(a, vs, vb, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
                rmj_free_aligned(a, is, ib, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
                return br;
            }
            dst->tri_verts = vs;
            dst->tri_vert_count = tm->vertex_count;
            dst->tri_indices = is;
            dst->tri_index_count = tm->index_count;
            dst->local_bounds = b;
            return RMJ_OK;
        }

        case RMJ_PHYS_SHAPE_CONVEX_HULL: {
            const rmj_phys_convex_desc* cv = &src->data.convex;
            if (!cv->points || cv->point_count < 4U || cv->point_count > RMJ_PHYS_MAX_CONVEX_PTS) {
                return RMJ_ERR_INVALID_ARG;
            }
            for (rmj_u32 i = 0U; i < cv->point_count; ++i) {
                if (!v3_finite(cv->points[i])) return RMJ_ERR_INVALID_ARG;
            }
            rmj_usize pb = 0U;
            if (!rmj_mul_size_checked((rmj_usize)cv->point_count, sizeof(rmj_vec3), &pb)) {
                return RMJ_ERR_CAPACITY;
            }
            rmj_vec3* pts = (rmj_vec3*)rmj_alloc_aligned(a, pb, _Alignof(rmj_vec3),
                                                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
            if (!pts) return RMJ_ERR_OUT_OF_MEMORY;
            memcpy(pts, cv->points, pb);
            rmj_aabb b = rmj_aabb_empty();
            for (rmj_u32 i = 0U; i < cv->point_count; ++i) b = rmj_aabb_expand_point(b, pts[i]);
            rmj_vec3 ext = rmj_aabb_extents(b);
            rmj_f32 mn = ext.x < ext.y ? ext.x : ext.y;
            if (ext.z < mn) mn = ext.z;
            if (mn * 0.5f > 0.0f && mn * 0.5f < *out_min_ext) *out_min_ext = mn * 0.5f;
            dst->convex_pts = pts;
            dst->convex_count = cv->point_count;
            dst->local_bounds = b;
            return RMJ_OK;
        }

        case RMJ_PHYS_SHAPE_COMPOUND:
            break;
    }
    return RMJ_ERR_INVALID_ARG;
}

static rmj_f32 leaf_approx_volume(const rmj_phys_shape_owned* s) {
    switch (s->type) {
        case RMJ_PHYS_SHAPE_SPHERE:
            return (4.0f / 3.0f) * RMJ_PI * s->radius * s->radius * s->radius;
        case RMJ_PHYS_SHAPE_BOX:
            return 8.0f * s->half_extents.x * s->half_extents.y * s->half_extents.z;
        case RMJ_PHYS_SHAPE_CAPSULE: {
            rmj_f32 r = s->radius, h = s->half_height * 2.0f;
            return RMJ_PI * r * r * (h + (4.0f / 3.0f) * r);
        }
        case RMJ_PHYS_SHAPE_CONVEX_HULL: {
            rmj_vec3 ext = rmj_aabb_extents(s->local_bounds);
            rmj_f32 v = ext.x * ext.y * ext.z;
            return v > 1e-6f ? v : 1.0f;
        }
        default:
            return 1.0f;
    }
}

/* Compound diagonal inertia using parallel-axis theorem across ALL leaves */
static rmj_vec3 compute_inv_inertia(const rmj_phys_body* b) {
    if (b->type != RMJ_PHYS_BODY_DYNAMIC || b->lock_rotation || b->inv_mass <= 0.0f) {
        return rmj_v3(0.0f, 0.0f, 0.0f);
    }
    rmj_f32 total_vol = 0.0f;
    for (rmj_u32 i = 0U; i < b->leaf_count; ++i) {
        rmj_f32 v = leaf_approx_volume(&b->leaves[i]);
        total_vol += (v > 1e-6f ? v : 1e-6f);
    }
    if (total_vol <= 0.0f) total_vol = 1.0f;

    rmj_f32 ix = 0.0f, iy = 0.0f, iz = 0.0f;
    for (rmj_u32 i = 0U; i < b->leaf_count; ++i) {
        const rmj_phys_shape_owned* s = &b->leaves[i];
        rmj_f32 v = leaf_approx_volume(s);
        rmj_f32 m = b->mass * ((v > 1e-6f ? v : 1e-6f) / total_vol);
        rmj_f32 lix = 0.0f, liy = 0.0f, liz = 0.0f;

        if (s->type == RMJ_PHYS_SHAPE_SPHERE) {
            rmj_f32 I = 0.4f * m * s->radius * s->radius;
            lix = liy = liz = I;
        } else if (s->type == RMJ_PHYS_SHAPE_BOX) {
            rmj_f32 w = s->half_extents.x * 2.0f;
            rmj_f32 h = s->half_extents.y * 2.0f;
            rmj_f32 d = s->half_extents.z * 2.0f;
            lix = (1.0f / 12.0f) * m * (h * h + d * d);
            liy = (1.0f / 12.0f) * m * (w * w + d * d);
            liz = (1.0f / 12.0f) * m * (w * w + h * h);
        } else if (s->type == RMJ_PHYS_SHAPE_CAPSULE) {
            rmj_f32 r = s->radius, h = s->half_height * 2.0f;
            liy = 0.5f * m * r * r;
            lix = liz = (1.0f / 12.0f) * m * (3.0f * r * r + h * h);
        } else {
            rmj_vec3 ext = rmj_aabb_extents(s->local_bounds);
            lix = (1.0f / 12.0f) * m * (ext.y * ext.y + ext.z * ext.z + 0.05f);
            liy = (1.0f / 12.0f) * m * (ext.x * ext.x + ext.z * ext.z + 0.05f);
            liz = (1.0f / 12.0f) * m * (ext.x * ext.x + ext.y * ext.y + 0.05f);
        }
        /* Parallel-axis offset contribution: m * (|r|^2 - r_axis^2) */
        rmj_vec3 r = s->local_pos;
        rmj_f32 rsq = rmj_v3_len_sq(r);
        ix += lix + m * (rsq - r.x * r.x);
        iy += liy + m * (rsq - r.y * r.y);
        iz += liz + m * (rsq - r.z * r.z);
    }

    return rmj_v3(ix > 1e-12f ? 1.0f / ix : 0.0f,
                  iy > 1e-12f ? 1.0f / iy : 0.0f,
                  iz > 1e-12f ? 1.0f / iz : 0.0f);
}

static rmj_vec3 apply_inv_inertia_world(const rmj_phys_body* b, rmj_vec3 v) {
    if (b->type != RMJ_PHYS_BODY_DYNAMIC || b->lock_rotation) return rmj_v3(0.0f, 0.0f, 0.0f);
    rmj_quat inv_q = rmj_quat_conj(b->rotation);
    rmj_vec3 lv = rmj_quat_rotate_v3(inv_q, v);
    lv = rmj_v3(lv.x * b->inv_inertia_local.x,
                lv.y * b->inv_inertia_local.y,
                lv.z * b->inv_inertia_local.z);
    return rmj_quat_rotate_v3(b->rotation, lv);
}

rmj_result rmj_physics_create(const rmj_physics_world_desc* desc, rmj_physics_world** out_world) {
    if (!desc || !out_world || desc->struct_size < sizeof(rmj_physics_world_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!v3_finite(desc->gravity) ||
        !isfinite(desc->sleep_linear_eps) || desc->sleep_linear_eps < 0.0f ||
        !isfinite(desc->sleep_angular_eps) || desc->sleep_angular_eps < 0.0f ||
        !isfinite(desc->sleep_time_sec) || desc->sleep_time_sec < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_world = NULL;
    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_u32 max_b = desc->max_bodies ? desc->max_bodies : 1024U;
    rmj_u32 max_v = desc->max_vehicles ? desc->max_vehicles : 64U;
    rmj_u32 max_j = desc->max_joints ? desc->max_joints : 512U;
    rmj_usize bodies_b = 0U, veh_b = 0U, joint_b = 0U;
    if (!rmj_mul_size_checked((rmj_usize)max_b, sizeof(rmj_phys_body), &bodies_b) ||
        !rmj_mul_size_checked((rmj_usize)max_v, sizeof(rmj_phys_vehicle), &veh_b) ||
        !rmj_mul_size_checked((rmj_usize)max_j, sizeof(rmj_phys_joint), &joint_b)) {
        return RMJ_ERR_CAPACITY;
    }

    rmj_physics_world* w = (rmj_physics_world*)rmj_alloc_aligned(
        a, sizeof(rmj_physics_world), _Alignof(rmj_physics_world),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS
    );
    if (!w) return RMJ_ERR_OUT_OF_MEMORY;
    memset(w, 0, sizeof(*w));
    w->alloc = a;
    w->max_bodies = max_b;
    w->max_vehicles = max_v;
    w->max_joints = max_j;
    w->solver_iterations = desc->solver_iterations ? desc->solver_iterations : 10U;
    w->substeps = desc->substeps ? (desc->substeps > 16U ? 16U : desc->substeps) : 1U;
    w->sleep_linear_eps = desc->sleep_linear_eps > 0.0f ? desc->sleep_linear_eps : 0.05f;
    w->sleep_angular_eps = desc->sleep_angular_eps > 0.0f ? desc->sleep_angular_eps : 0.05f;
    w->sleep_time_sec = desc->sleep_time_sec > 0.0f ? desc->sleep_time_sec : 0.5f;
    if (desc->zero_gravity) w->gravity = rmj_v3(0.0f, 0.0f, 0.0f);
    else if (rmj_v3_len_sq(desc->gravity) > 1e-8f) w->gravity = desc->gravity;
    else w->gravity = rmj_v3(0.0f, -9.81f, 0.0f);

    rmj_handle_pool_desc bp = RMJ_DESC_INIT(rmj_handle_pool_desc);
    bp.alloc = a; bp.initial_capacity = max_b; bp.tag = RMJ_MEM_PHYSICS;
    rmj_handle_pool_desc vp = RMJ_DESC_INIT(rmj_handle_pool_desc);
    vp.alloc = a; vp.initial_capacity = max_v; vp.tag = RMJ_MEM_PHYSICS;
    rmj_handle_pool_desc jp = RMJ_DESC_INIT(rmj_handle_pool_desc);
    jp.alloc = a; jp.initial_capacity = max_j; jp.tag = RMJ_MEM_PHYSICS;

    rmj_result r = rmj_handle_pool_init(&w->body_handles, &bp);
    if (!rmj_result_is_ok(r)) { rmj_physics_destroy(w); return r; }
    r = rmj_handle_pool_init(&w->vehicle_handles, &vp);
    if (!rmj_result_is_ok(r)) { rmj_physics_destroy(w); return r; }
    r = rmj_handle_pool_init(&w->joint_handles, &jp);
    if (!rmj_result_is_ok(r)) { rmj_physics_destroy(w); return r; }

    rmj_u32 init_dbvt = (max_b > 128U) ? ((max_b <= UINT32_MAX / 2U) ? (max_b * 2U) : max_b) : 256U;
    r = rmj_dbvt_init(&w->dynamic_bvh, a, init_dbvt);
    if (!rmj_result_is_ok(r)) { rmj_physics_destroy(w); return r; }
    r = rmj_dbvt_init(&w->static_bvh, a, init_dbvt);
    if (!rmj_result_is_ok(r)) { rmj_physics_destroy(w); return r; }

    w->contact_cap = RMJ_PHYS_INITIAL_CONTACTS_CAP;
    w->pair_cap = RMJ_PHYS_INITIAL_CONTACTS_CAP;
    w->event_cap = RMJ_PHYS_INITIAL_EVENTS_CAP;
    w->destruct_cap = 256U;

    w->bodies = (rmj_phys_body*)rmj_alloc_aligned(a, bodies_b, _Alignof(rmj_phys_body),
                                                  RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    w->vehicles = (rmj_phys_vehicle*)rmj_alloc_aligned(a, veh_b, _Alignof(rmj_phys_vehicle),
                                                       RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    w->joints = (rmj_phys_joint*)rmj_alloc_aligned(a, joint_b, _Alignof(rmj_phys_joint),
                                                   RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    w->contacts = (rmj_phys_contact*)rmj_alloc_aligned(a, sizeof(rmj_phys_contact) * (rmj_usize)w->contact_cap,
                                                       _Alignof(rmj_phys_contact), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    w->prev_pairs = (rmj_phys_pair_prev*)rmj_alloc_aligned(a, sizeof(rmj_phys_pair_prev) * (rmj_usize)w->pair_cap,
                                                           _Alignof(rmj_phys_pair_prev), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    w->next_pairs = (rmj_phys_pair_prev*)rmj_alloc_aligned(a, sizeof(rmj_phys_pair_prev) * (rmj_usize)w->pair_cap,
                                                           _Alignof(rmj_phys_pair_prev), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    w->events = (rmj_phys_contact_event*)rmj_alloc_aligned(a, sizeof(rmj_phys_contact_event) * (rmj_usize)w->event_cap,
                                                           _Alignof(rmj_phys_contact_event), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    w->destruct_events = (rmj_phys_destruction_event*)rmj_alloc_aligned(
        a, sizeof(rmj_phys_destruction_event) * (rmj_usize)w->destruct_cap,
        _Alignof(rmj_phys_destruction_event), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);

    if (!w->bodies || !w->vehicles || !w->joints || !w->contacts ||
        !w->prev_pairs || !w->next_pairs || !w->events || !w->destruct_events) {
        rmj_physics_destroy(w);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(w->bodies, 0, bodies_b);
    memset(w->vehicles, 0, veh_b);
    memset(w->joints, 0, joint_b);
    *out_world = w;
    return RMJ_OK;
}

void rmj_physics_destroy(rmj_physics_world* w) {
    if (!w) return;
    const rmj_allocator* a = w->alloc;
    if (w->bodies) {
        for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
            if (w->bodies[i].active) free_body_shapes(a, &w->bodies[i]);
        }
        rmj_free_aligned(a, w->bodies, sizeof(rmj_phys_body) * (rmj_usize)w->max_bodies,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->vehicles) {
        rmj_free_aligned(a, w->vehicles, sizeof(rmj_phys_vehicle) * (rmj_usize)w->max_vehicles,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->joints) {
        rmj_free_aligned(a, w->joints, sizeof(rmj_phys_joint) * (rmj_usize)w->max_joints,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->active_joints_buf) {
        rmj_free_aligned(a, w->active_joints_buf, sizeof(rmj_phys_active_joint_ref) * (rmj_usize)w->active_joints_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->contacts) {
        rmj_free_aligned(a, w->contacts, sizeof(rmj_phys_contact) * (rmj_usize)w->contact_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->prev_pairs) {
        rmj_free_aligned(a, w->prev_pairs, sizeof(rmj_phys_pair_prev) * (rmj_usize)w->pair_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->next_pairs) {
        rmj_free_aligned(a, w->next_pairs, sizeof(rmj_phys_pair_prev) * (rmj_usize)w->pair_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->pair_hash_prev) {
        rmj_free_aligned(a, w->pair_hash_prev, sizeof(rmj_phys_pair_hash_slot) * (rmj_usize)w->pair_hash_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->ignore_hash) {
        rmj_free_aligned(a, w->ignore_hash, sizeof(rmj_u64) * (rmj_usize)w->ignore_hash_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->events) {
        rmj_free_aligned(a, w->events, sizeof(rmj_phys_contact_event) * (rmj_usize)w->event_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->destruct_events) {
        rmj_free_aligned(a, w->destruct_events, sizeof(rmj_phys_destruction_event) * (rmj_usize)w->destruct_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->uf_parent) {
        rmj_free_aligned(a, w->uf_parent, sizeof(rmj_u32) * (rmj_usize)w->isl_body_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->uf_rank) {
        rmj_free_aligned(a, w->uf_rank, sizeof(rmj_u32) * (rmj_usize)w->isl_body_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->isl_id) {
        rmj_free_aligned(a, w->isl_id, sizeof(rmj_u32) * (rmj_usize)w->isl_body_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->isl_body_order) {
        rmj_free_aligned(a, w->isl_body_order, sizeof(rmj_u32) * (rmj_usize)w->isl_body_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->isl_disp) {
        rmj_free_aligned(a, w->isl_disp, sizeof(rmj_vec3) * (rmj_usize)w->isl_body_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->isl_contact_order) {
        rmj_free_aligned(a, w->isl_contact_order, sizeof(rmj_u32) * (rmj_usize)w->isl_contact_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->isl_joint_order) {
        rmj_free_aligned(a, w->isl_joint_order, sizeof(rmj_u32) * (rmj_usize)w->isl_joint_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->islands) {
        rmj_free_aligned(a, w->islands, sizeof(rmj_phys_island) * (rmj_usize)w->isl_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    rmj_dbvt_destroy(&w->static_bvh);
    rmj_dbvt_destroy(&w->dynamic_bvh);
    rmj_handle_pool_destroy(&w->joint_handles);
    rmj_handle_pool_destroy(&w->vehicle_handles);
    rmj_handle_pool_destroy(&w->body_handles);
    rmj_free_aligned(a, w, sizeof(*w), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
}

static rmj_phys_body* get_body_mut(rmj_physics_world* w, rmj_phys_body_h h) {
    if (!w || !rmj_result_is_ok(rmj_handle_pool_validate(&w->body_handles, h.handle))) return NULL;
    return &w->bodies[h.handle.index];
}

static const rmj_phys_body* get_body_const(const rmj_physics_world* w, rmj_phys_body_h h) {
    if (!w || !rmj_result_is_ok(rmj_handle_pool_validate(&w->body_handles, h.handle))) return NULL;
    return &w->bodies[h.handle.index];
}

static inline void body_sync_bvh(rmj_physics_world* w, rmj_phys_body* b, rmj_vec3 disp) {
    if (b->unbounded || b->bvh_proxy == RMJ_PHYS_DBVT_NULL) return;
    rmj_dbvt* tree = (b->type == RMJ_PHYS_BODY_DYNAMIC) ? &w->dynamic_bvh : &w->static_bvh;
    rmj_dbvt_update(tree, b->bvh_proxy, b->world_aabb, disp);
}

static inline bool leaf_is_static_only(rmj_phys_shape_type t) {
    return t == RMJ_PHYS_SHAPE_PLANE ||
           t == RMJ_PHYS_SHAPE_HEIGHTFIELD ||
           t == RMJ_PHYS_SHAPE_TRI_MESH;
}

rmj_result rmj_physics_body_create(rmj_physics_world* w, const rmj_phys_body_desc* desc,
                                   rmj_phys_body_h* out_body) {
    if (!w || !desc || !out_body || desc->struct_size < sizeof(rmj_phys_body_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_body = RMJ_PHYS_BODY_INVALID;
    if (!v3_finite(desc->position) || !quat_finite(desc->rotation) ||
        !v3_finite(desc->linear_velocity) || !v3_finite(desc->angular_velocity) ||
        !isfinite(desc->mass) || desc->mass < 0.0f ||
        !isfinite(desc->friction) || desc->friction < 0.0f ||
        !isfinite(desc->restitution) ||
        !isfinite(desc->linear_damping) || desc->linear_damping < 0.0f ||
        !isfinite(desc->angular_damping) || desc->angular_damping < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (rmj_handle_pool_live_count(&w->body_handles) >= w->max_bodies) return RMJ_ERR_CAPACITY;

    rmj_u32 leaf_count = (desc->shape.type == RMJ_PHYS_SHAPE_COMPOUND) ? desc->shape.child_count : 1U;
    if (leaf_count == 0U || leaf_count > RMJ_PHYS_MAX_COMPOUND) return RMJ_ERR_INVALID_ARG;
    if (desc->shape.type == RMJ_PHYS_SHAPE_COMPOUND && !desc->shape.children) return RMJ_ERR_INVALID_ARG;
    if (desc->type == RMJ_PHYS_BODY_DYNAMIC) {
        if (desc->shape.type == RMJ_PHYS_SHAPE_COMPOUND) {
            for (rmj_u32 i = 0U; i < leaf_count; ++i) {
                if (leaf_is_static_only(desc->shape.children[i].type)) return RMJ_ERR_INVALID_ARG;
            }
        } else if (leaf_is_static_only(desc->shape.type)) {
            return RMJ_ERR_INVALID_ARG;
        }
    }

    rmj_phys_shape_owned* leaves = (rmj_phys_shape_owned*)rmj_alloc_aligned(
        w->alloc, sizeof(rmj_phys_shape_owned) * (rmj_usize)leaf_count,
        _Alignof(rmj_phys_shape_owned), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS
    );
    if (!leaves) return RMJ_ERR_OUT_OF_MEMORY;
    memset(leaves, 0, sizeof(rmj_phys_shape_owned) * (rmj_usize)leaf_count);

    rmj_f32 min_ext = FLT_MAX;
    rmj_result res = RMJ_OK;
    if (desc->shape.type == RMJ_PHYS_SHAPE_COMPOUND) {
        for (rmj_u32 i = 0U; i < leaf_count; ++i) {
            if (desc->shape.children[i].type == RMJ_PHYS_SHAPE_COMPOUND) {
                res = RMJ_ERR_INVALID_ARG; break;
            }
            res = copy_leaf(w->alloc, &desc->shape.children[i], &leaves[i], &min_ext);
            if (!rmj_result_is_ok(res)) break;
        }
    } else {
        rmj_phys_shape_leaf single = desc->shape.leaf;
        single.type = desc->shape.type;
        res = copy_leaf(w->alloc, &single, &leaves[0], &min_ext);
    }

    if (!rmj_result_is_ok(res)) {
        for (rmj_u32 i = 0U; i < leaf_count; ++i) free_leaf_owned(w->alloc, &leaves[i]);
        rmj_free_aligned(w->alloc, leaves, sizeof(rmj_phys_shape_owned) * (rmj_usize)leaf_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
        return res;
    }

    rmj_handle h;
    res = rmj_handle_pool_alloc(&w->body_handles, &h);
    if (!rmj_result_is_ok(res) || h.index >= w->max_bodies) {
        if (rmj_result_is_ok(res)) (void)rmj_handle_pool_free(&w->body_handles, h);
        for (rmj_u32 i = 0U; i < leaf_count; ++i) free_leaf_owned(w->alloc, &leaves[i]);
        rmj_free_aligned(w->alloc, leaves, sizeof(rmj_phys_shape_owned) * (rmj_usize)leaf_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
        return rmj_result_is_ok(res) ? RMJ_ERR_CAPACITY : res;
    }

    rmj_phys_body* b = &w->bodies[h.index];
    memset(b, 0, sizeof(*b));
    b->active = true;
    b->handle.handle = h;
    b->entity = desc->entity;
    b->type = desc->type;
    b->root_shape_type = desc->shape.type;
    b->leaves = leaves;
    b->leaf_count = leaf_count;
    b->position = desc->position;
    rmj_f32 qlen = desc->rotation.x * desc->rotation.x + desc->rotation.y * desc->rotation.y +
                   desc->rotation.z * desc->rotation.z + desc->rotation.w * desc->rotation.w;
    b->rotation = (qlen > 1e-8f) ? rmj_quat_norm(desc->rotation) : rmj_quat_id();
    b->prev_position = b->position;
    b->prev_rotation = b->rotation;
    b->linear_vel = desc->linear_velocity;
    b->angular_vel = desc->angular_velocity;
    b->base_mass = (desc->mass > 0.0f) ? desc->mass : 1.0f;
    b->mass = (desc->type == RMJ_PHYS_BODY_DYNAMIC) ? b->base_mass : 0.0f;
    b->inv_mass = (desc->type == RMJ_PHYS_BODY_DYNAMIC) ? (1.0f / b->mass) : 0.0f;
    b->friction = desc->friction >= 0.0f ? desc->friction : 0.5f;
    b->restitution = clampf(desc->restitution, 0.0f, 1.0f);
    b->linear_damping = desc->linear_damping >= 0.0f ? desc->linear_damping : 0.02f;
    b->angular_damping = desc->angular_damping >= 0.0f ? desc->angular_damping : 0.05f;
    b->layer = desc->layer ? desc->layer : RMJ_PHYS_LAYER_DEFAULT;
    b->mask = desc->mask ? desc->mask : RMJ_PHYS_LAYER_ALL;
    b->is_trigger = desc->is_trigger;
    b->enable_ccd = desc->enable_ccd;
    b->allow_sleep = desc->allow_sleep;
    b->lock_rotation = desc->lock_rotation;
    b->sleeping = (desc->type == RMJ_PHYS_BODY_DYNAMIC) && desc->start_sleeping;
    b->break_impulse = (isfinite(desc->break_impulse) && desc->break_impulse > 0.0f) ? desc->break_impulse : 0.0f;
    b->min_extent = (min_ext < FLT_MAX && min_ext > 1e-5f) ? min_ext : 0.1f;

    b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded);
    b->inv_inertia_local = compute_inv_inertia(b);
    b->bvh_proxy = RMJ_PHYS_DBVT_NULL;
    if (!b->unbounded) {
        rmj_dbvt* tree = (b->type == RMJ_PHYS_BODY_DYNAMIC) ? &w->dynamic_bvh : &w->static_bvh;
        b->bvh_proxy = rmj_dbvt_insert(tree, b->world_aabb, h.index);
        if (b->bvh_proxy == RMJ_PHYS_DBVT_NULL) {
            for (rmj_u32 i = 0U; i < leaf_count; ++i) free_leaf_owned(w->alloc, &leaves[i]);
            rmj_free_aligned(w->alloc, leaves, sizeof(rmj_phys_shape_owned) * (rmj_usize)leaf_count,
                             RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
            memset(b, 0, sizeof(*b));
            (void)rmj_handle_pool_free(&w->body_handles, h);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
    }

    out_body->handle = h;
    return RMJ_OK;
}

rmj_result rmj_physics_body_destroy(rmj_physics_world* w, rmj_phys_body_h body) {
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;

    /* Detach any vehicles bound to this chassis body */
    for (rmj_u32 vi = 0U; vi < w->max_vehicles; ++vi) {
        rmj_phys_vehicle* v = &w->vehicles[vi];
        if (v->active && rmj_handle_eq(v->chassis.handle, body.handle)) {
            rmj_phys_vehicle_h vh = v->handle;
            v->active = false;
            (void)rmj_handle_pool_free(&w->vehicle_handles, vh.handle);
        }
    }

    /* Detach any active or broken joints referencing this body and wake surviving partner */
    for (rmj_u32 ji = 0U; ji < w->max_joints; ++ji) {
        rmj_phys_joint* j = &w->joints[ji];
        bool match_a = rmj_handle_eq(j->body_a.handle, body.handle);
        bool match_b = rmj_handle_eq(j->body_b.handle, body.handle);
        if ((j->active || j->broken) && (match_a || match_b)) {
            rmj_phys_body* other = get_body_mut(w, match_a ? j->body_b : j->body_a);
            if (j->active && !j->collide_connected && other && other->ignore_joint_count > 0U) {
                other->ignore_joint_count--;
                w->ignore_hash_valid = false;
            }
            if (other && other->type == RMJ_PHYS_BODY_DYNAMIC) {
                other->sleeping = false;
                other->sleep_timer = 0.0f;
            }
            rmj_phys_joint_h jh = j->handle;
            j->active = false;
            j->broken = false;
            (void)rmj_handle_pool_free(&w->joint_handles, jh.handle);
        }
    }

    if (!b->unbounded && b->bvh_proxy != RMJ_PHYS_DBVT_NULL) {
        rmj_dbvt* tree = (b->type == RMJ_PHYS_BODY_DYNAMIC) ? &w->dynamic_bvh : &w->static_bvh;
        rmj_dbvt_remove(tree, b->bvh_proxy);
        b->bvh_proxy = RMJ_PHYS_DBVT_NULL;
    }

    wake_overlapping_bodies(w, b->world_aabb, b->unbounded, body.handle.index);
    free_body_shapes(w->alloc, b);
    b->active = false;
    return rmj_handle_pool_free(&w->body_handles, body.handle);
}

rmj_result rmj_physics_body_validate(const rmj_physics_world* w, rmj_phys_body_h body) {
    if (!w) return RMJ_ERR_INVALID_ARG;
    return rmj_handle_pool_validate(&w->body_handles, body.handle);
}

rmj_result rmj_physics_body_get_state(const rmj_physics_world* w, rmj_phys_body_h body,
                                      rmj_phys_body_state* out_state) {
    if (!out_state) return RMJ_ERR_INVALID_ARG;
    const rmj_phys_body* b = get_body_const(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    out_state->position = b->position;
    out_state->rotation = b->rotation;
    out_state->linear_velocity = b->linear_vel;
    out_state->angular_velocity = b->angular_vel;
    out_state->sleeping = b->sleeping;
    out_state->active = b->active;
    return RMJ_OK;
}

rmj_result rmj_physics_body_set_pose(rmj_physics_world* w, rmj_phys_body_h body,
                                     rmj_vec3 position, rmj_quat rotation) {
    if (!v3_finite(position) || !quat_finite(rotation)) return RMJ_ERR_INVALID_ARG;
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    rmj_aabb old_box = b->world_aabb;
    bool old_unb = b->unbounded;
    rmj_vec3 disp = rmj_v3_sub(position, b->position);
    b->position = position;
    rmj_f32 qlen = rotation.x * rotation.x + rotation.y * rotation.y +
                   rotation.z * rotation.z + rotation.w * rotation.w;
    b->rotation = (qlen > 1e-8f) ? rmj_quat_norm(rotation) : rmj_quat_id();
    b->prev_position = b->position;
    b->prev_rotation = b->rotation;
    b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded);
    body_sync_bvh(w, b, disp);
    clear_body_joint_warm(w, body);
    b->sleeping = false;
    b->sleep_timer = 0.0f;
    wake_overlapping_bodies(w, old_box, old_unb, body.handle.index);
    wake_overlapping_bodies(w, b->world_aabb, b->unbounded, body.handle.index);
    return RMJ_OK;
}

rmj_result rmj_physics_body_set_velocity(rmj_physics_world* w, rmj_phys_body_h body,
                                         rmj_vec3 linear_vel, rmj_vec3 angular_vel) {
    if (!v3_finite(linear_vel) || !v3_finite(angular_vel)) return RMJ_ERR_INVALID_ARG;
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    b->linear_vel = linear_vel;
    b->angular_vel = b->lock_rotation ? rmj_v3(0.0f, 0.0f, 0.0f) : angular_vel;
    b->sleeping = false;
    b->sleep_timer = 0.0f;
    return RMJ_OK;
}

rmj_result rmj_physics_body_add_force(rmj_physics_world* w, rmj_phys_body_h body, rmj_vec3 force) {
    if (!v3_finite(force)) return RMJ_ERR_INVALID_ARG;
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    if (b->type != RMJ_PHYS_BODY_DYNAMIC) return RMJ_OK;
    b->force_accum = rmj_v3_add(b->force_accum, force);
    if (rmj_v3_len_sq(force) > 1e-10f) { b->sleeping = false; b->sleep_timer = 0.0f; }
    return RMJ_OK;
}

static rmj_result body_add_force_at_point_ex(rmj_physics_world* w, rmj_phys_body_h body,
                                             rmj_vec3 force, rmj_vec3 world_point, bool is_veh) {
    if (!v3_finite(force) || !v3_finite(world_point)) return RMJ_ERR_INVALID_ARG;
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    if (b->type != RMJ_PHYS_BODY_DYNAMIC) return RMJ_OK;
    if (is_veh) {
        b->veh_force_accum = rmj_v3_add(b->veh_force_accum, force);
        if (!b->lock_rotation) {
            rmj_vec3 r = rmj_v3_sub(world_point, b->position);
            b->veh_torque_accum = rmj_v3_add(b->veh_torque_accum, rmj_v3_cross(r, force));
        }
    } else {
        b->force_accum = rmj_v3_add(b->force_accum, force);
        if (!b->lock_rotation) {
            rmj_vec3 r = rmj_v3_sub(world_point, b->position);
            b->torque_accum = rmj_v3_add(b->torque_accum, rmj_v3_cross(r, force));
        }
    }
    if (rmj_v3_len_sq(force) > 1e-10f) { b->sleeping = false; b->sleep_timer = 0.0f; }
    return RMJ_OK;
}

rmj_result rmj_physics_body_add_force_at_point(rmj_physics_world* w, rmj_phys_body_h body,
                                               rmj_vec3 force, rmj_vec3 world_point) {
    return body_add_force_at_point_ex(w, body, force, world_point, false);
}

rmj_result rmj_physics_body_add_torque(rmj_physics_world* w, rmj_phys_body_h body, rmj_vec3 torque) {
    if (!v3_finite(torque)) return RMJ_ERR_INVALID_ARG;
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    if (b->type != RMJ_PHYS_BODY_DYNAMIC || b->lock_rotation) return RMJ_OK;
    b->torque_accum = rmj_v3_add(b->torque_accum, torque);
    if (rmj_v3_len_sq(torque) > 1e-10f) { b->sleeping = false; b->sleep_timer = 0.0f; }
    return RMJ_OK;
}

rmj_result rmj_physics_body_add_impulse(rmj_physics_world* w, rmj_phys_body_h body, rmj_vec3 impulse) {
    if (!v3_finite(impulse)) return RMJ_ERR_INVALID_ARG;
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    if (b->type != RMJ_PHYS_BODY_DYNAMIC) return RMJ_OK;
    b->linear_vel = rmj_v3_add(b->linear_vel, rmj_v3_scale(impulse, b->inv_mass));
    if (rmj_v3_len_sq(impulse) > 1e-10f) { b->sleeping = false; b->sleep_timer = 0.0f; }
    return RMJ_OK;
}

rmj_result rmj_physics_body_wake(rmj_physics_world* w, rmj_phys_body_h body) {
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    b->sleeping = false;
    b->sleep_timer = 0.0f;
    return RMJ_OK;
}

rmj_result rmj_physics_body_get_type(const rmj_physics_world* w, rmj_phys_body_h body,
                                     rmj_phys_body_type* out_type) {
    if (!out_type) return RMJ_ERR_INVALID_ARG;
    const rmj_phys_body* b = get_body_const(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    *out_type = b->type;
    return RMJ_OK;
}

rmj_result rmj_physics_body_set_type(rmj_physics_world* w, rmj_phys_body_h body,
                                     rmj_phys_body_type type, rmj_f32 dynamic_mass) {
    if ((rmj_u32)type > (rmj_u32)RMJ_PHYS_BODY_DYNAMIC ||
        !isfinite(dynamic_mass) || dynamic_mass < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    if (type == RMJ_PHYS_BODY_DYNAMIC) {
        if (b->unbounded) return RMJ_ERR_INVALID_ARG;
        for (rmj_u32 i = 0U; i < b->leaf_count; ++i) {
            if (leaf_is_static_only(b->leaves[i].type)) return RMJ_ERR_INVALID_ARG;
        }
    }

    bool old_dyn = (b->type == RMJ_PHYS_BODY_DYNAMIC);
    bool new_dyn = (type == RMJ_PHYS_BODY_DYNAMIC);
    if (old_dyn != new_dyn && !b->unbounded && b->bvh_proxy != RMJ_PHYS_DBVT_NULL) {
        rmj_dbvt* old_tree = old_dyn ? &w->dynamic_bvh : &w->static_bvh;
        rmj_dbvt* new_tree = new_dyn ? &w->dynamic_bvh : &w->static_bvh;
        rmj_u32 new_proxy = rmj_dbvt_insert(new_tree, b->world_aabb, body.handle.index);
        if (new_proxy == RMJ_PHYS_DBVT_NULL) {
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        rmj_dbvt_remove(old_tree, b->bvh_proxy);
        b->bvh_proxy = new_proxy;
    }

    b->type = type;
    b->force_accum = rmj_v3(0.0f, 0.0f, 0.0f);
    b->torque_accum = rmj_v3(0.0f, 0.0f, 0.0f);
    b->veh_force_accum = rmj_v3(0.0f, 0.0f, 0.0f);
    b->veh_torque_accum = rmj_v3(0.0f, 0.0f, 0.0f);
    if (new_dyn) {
        if (dynamic_mass > 0.0f) b->base_mass = dynamic_mass;
        b->mass = (b->base_mass > 0.0f) ? b->base_mass : 1.0f;
        b->inv_mass = 1.0f / b->mass;
        b->inv_inertia_local = compute_inv_inertia(b);
    } else {
        if (dynamic_mass > 0.0f) b->base_mass = dynamic_mass;
        b->mass = 0.0f;
        b->inv_mass = 0.0f;
        b->inv_inertia_local = rmj_v3(0.0f, 0.0f, 0.0f);
        if (type == RMJ_PHYS_BODY_STATIC) {
            b->linear_vel = rmj_v3(0.0f, 0.0f, 0.0f);
            b->angular_vel = rmj_v3(0.0f, 0.0f, 0.0f);
        }
    }
    clear_body_joint_warm(w, body);
    b->sleeping = false;
    b->sleep_timer = 0.0f;
    wake_overlapping_bodies(w, b->world_aabb, b->unbounded, body.handle.index);
    return RMJ_OK;
}

rmj_result rmj_physics_body_set_filter(rmj_physics_world* w, rmj_phys_body_h body,
                                       rmj_u32 layer, rmj_u32 mask) {
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    b->layer = layer;
    b->mask = mask;
    b->sleeping = false;
    b->sleep_timer = 0.0f;
    wake_overlapping_bodies(w, b->world_aabb, b->unbounded, body.handle.index);
    return RMJ_OK;
}

/* ---- Vehicles ---- */

rmj_result rmj_physics_vehicle_create(rmj_physics_world* w, const rmj_phys_vehicle_desc* desc,
                                      rmj_phys_vehicle_h* out_vehicle) {
    if (!w || !desc || !out_vehicle || desc->struct_size < sizeof(rmj_phys_vehicle_desc) ||
        desc->wheel_count == 0U || desc->wheel_count > RMJ_PHYS_MAX_WHEELS) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!isfinite(desc->anti_roll_stiffness) || desc->anti_roll_stiffness < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (desc->drivetrain.enabled) {
        const rmj_phys_drivetrain_desc* d = &desc->drivetrain;
        if (!isfinite(d->idle_rpm) || d->idle_rpm < 0.0f ||
            !isfinite(d->redline_rpm) || d->redline_rpm < 0.0f ||
            !isfinite(d->peak_torque_nm) || d->peak_torque_nm < 0.0f ||
            !isfinite(d->final_drive_ratio) || d->final_drive_ratio < 0.0f ||
            !isfinite(d->reverse_ratio) || d->reverse_ratio < 0.0f ||
            d->gear_count > RMJ_PHYS_MAX_GEARS ||
            !isfinite(d->shift_up_rpm) || d->shift_up_rpm < 0.0f ||
            !isfinite(d->shift_down_rpm) || d->shift_down_rpm < 0.0f ||
            !isfinite(d->shift_time_sec) || d->shift_time_sec < 0.0f ||
            !isfinite(d->engine_braking_torque) || d->engine_braking_torque < 0.0f ||
            !isfinite(d->drivetrain_efficiency) || d->drivetrain_efficiency < 0.0f || d->drivetrain_efficiency > 1.0f) {
            return RMJ_ERR_INVALID_ARG;
        }
        for (rmj_u32 g = 0U; g < d->gear_count; ++g) {
            if (!isfinite(d->gear_ratios[g]) || d->gear_ratios[g] <= 0.0f) return RMJ_ERR_INVALID_ARG;
        }
    }
    *out_vehicle = RMJ_PHYS_VEHICLE_INVALID;
    rmj_phys_body* ch = get_body_mut(w, desc->chassis);
    if (!ch || ch->type != RMJ_PHYS_BODY_DYNAMIC) return RMJ_ERR_INVALID_ARG;
    for (rmj_u32 i = 0U; i < desc->wheel_count; ++i) {
        const rmj_phys_wheel_desc* wd = &desc->wheels[i];
        if (!v3_finite(wd->hardpoint_local) ||
            !isfinite(wd->rest_length) || wd->rest_length <= 0.0f ||
            !isfinite(wd->wheel_radius) || wd->wheel_radius <= 0.0f ||
            !isfinite(wd->suspension_stiffness) || wd->suspension_stiffness < 0.0f ||
            !isfinite(wd->suspension_damping) || wd->suspension_damping < 0.0f ||
            !isfinite(wd->tire_grip) || wd->tire_grip < 0.0f ||
            !isfinite(wd->max_force) || wd->max_force < 0.0f) {
            return RMJ_ERR_INVALID_ARG;
        }
    }
    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&w->vehicle_handles, &h);
    if (!rmj_result_is_ok(r)) return r;
    if (h.index >= w->max_vehicles) {
        (void)rmj_handle_pool_free(&w->vehicle_handles, h);
        return RMJ_ERR_CAPACITY;
    }
    rmj_phys_vehicle* v = &w->vehicles[h.index];
    memset(v, 0, sizeof(*v));
    v->active = true;
    v->handle.handle = h;
    v->chassis = desc->chassis;
    v->wheel_count = desc->wheel_count;
    v->enable_ackermann = desc->enable_ackermann;
    v->anti_roll_stiffness = desc->anti_roll_stiffness;
    for (rmj_u32 i = 0U; i < desc->wheel_count; ++i) v->wheels[i] = desc->wheels[i];

    /* Compute wheelbase and steerable track width automatically from wheel hardpoints */
    rmj_f32 fz_sum = 0.0f, rz_sum = 0.0f;
    rmj_f32 sx_min = FLT_MAX, sx_max = -FLT_MAX;
    rmj_u32 fc = 0U, rc = 0U;
    for (rmj_u32 i = 0U; i < desc->wheel_count; ++i) {
        const rmj_phys_wheel_desc* wd = &desc->wheels[i];
        if (wd->steerable) {
            fz_sum += wd->hardpoint_local.z;
            if (wd->hardpoint_local.x < sx_min) sx_min = wd->hardpoint_local.x;
            if (wd->hardpoint_local.x > sx_max) sx_max = wd->hardpoint_local.x;
            fc++;
        } else {
            rz_sum += wd->hardpoint_local.z;
            rc++;
        }
    }
    if (fc >= 2U && rc >= 1U) {
        v->wheelbase = fabsf((fz_sum / (rmj_f32)fc) - (rz_sum / (rmj_f32)rc));
        v->track_width = (sx_max > sx_min) ? (sx_max - sx_min) : 0.0f;
    } else if (fc >= 2U) {
        rmj_f32 z_min = FLT_MAX, z_max = -FLT_MAX;
        for (rmj_u32 i = 0U; i < desc->wheel_count; ++i) {
            if (desc->wheels[i].hardpoint_local.z < z_min) z_min = desc->wheels[i].hardpoint_local.z;
            if (desc->wheels[i].hardpoint_local.z > z_max) z_max = desc->wheels[i].hardpoint_local.z;
        }
        v->wheelbase = (z_max > z_min) ? (z_max - z_min) : 0.0f;
        v->track_width = (sx_max > sx_min) ? (sx_max - sx_min) : 0.0f;
    }

    if (desc->drivetrain.enabled) {
        rmj_phys_drivetrain_desc dt = desc->drivetrain;
        if (dt.idle_rpm <= 0.0f) dt.idle_rpm = 800.0f;
        if (dt.redline_rpm <= dt.idle_rpm + 100.0f) dt.redline_rpm = dt.idle_rpm + 5700.0f;
        if (dt.peak_torque_nm <= 0.0f) dt.peak_torque_nm = 320.0f;
        if (dt.final_drive_ratio <= 0.0f) dt.final_drive_ratio = 3.7f;
        if (dt.reverse_ratio <= 0.0f) dt.reverse_ratio = 3.2f;
        if (dt.gear_count == 0U) {
            static const rmj_f32 k_def_gears[5] = { 3.5f, 2.1f, 1.4f, 1.0f, 0.78f };
            dt.gear_count = 5U;
            for (rmj_u32 g = 0U; g < 5U; ++g) dt.gear_ratios[g] = k_def_gears[g];
        }
        rmj_f32 max_shift_up = dt.redline_rpm * 0.99f;
        if (dt.shift_up_rpm <= 0.0f) dt.shift_up_rpm = dt.redline_rpm * 0.85f;
        if (dt.shift_up_rpm > max_shift_up) dt.shift_up_rpm = max_shift_up;
        if (dt.shift_down_rpm <= 0.0f) dt.shift_down_rpm = dt.redline_rpm * 0.38f;
        if (dt.shift_down_rpm >= dt.shift_up_rpm) dt.shift_down_rpm = fmaxf(dt.idle_rpm, dt.shift_up_rpm * 0.6f);
        if (dt.shift_time_sec <= 0.0f) dt.shift_time_sec = 0.18f;
        if (dt.engine_braking_torque <= 0.0f) dt.engine_braking_torque = 40.0f;
        if (dt.drivetrain_efficiency <= 0.0f) dt.drivetrain_efficiency = 0.88f;
        v->drivetrain = dt;
        v->dt_state.current_gear = 1;
        v->dt_state.engine_rpm = dt.idle_rpm;
    }

    out_vehicle->handle = h;
    return RMJ_OK;
}

rmj_result rmj_physics_vehicle_destroy(rmj_physics_world* w, rmj_phys_vehicle_h vehicle) {
    if (!w || !rmj_result_is_ok(rmj_handle_pool_validate(&w->vehicle_handles, vehicle.handle))) {
        return RMJ_ERR_STALE_HANDLE;
    }
    w->vehicles[vehicle.handle.index].active = false;
    return rmj_handle_pool_free(&w->vehicle_handles, vehicle.handle);
}

rmj_result rmj_physics_vehicle_set_input(rmj_physics_world* w, rmj_phys_vehicle_h vehicle,
                                         const rmj_phys_vehicle_input* input) {
    if (!w || !input || !rmj_result_is_ok(rmj_handle_pool_validate(&w->vehicle_handles, vehicle.handle))) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!isfinite(input->throttle) || !isfinite(input->brake) || input->brake < 0.0f ||
        !isfinite(input->steer_rad) ||
        !isfinite(input->engine_force) || input->engine_force < 0.0f ||
        !isfinite(input->brake_force) || input->brake_force < 0.0f ||
        input->gear_override < -1 || input->gear_override > (rmj_i32)RMJ_PHYS_MAX_GEARS) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_phys_vehicle* v = &w->vehicles[vehicle.handle.index];
    v->input = *input;
    bool has_actuation = (fabsf(input->throttle) > 1e-4f) || (input->brake > 1e-4f) || (fabsf(input->steer_rad) > 1e-4f);
    if (has_actuation) {
        rmj_phys_body* ch = get_body_mut(w, v->chassis);
        if (ch) { ch->sleeping = false; ch->sleep_timer = 0.0f; }
    }
    return RMJ_OK;
}

rmj_result rmj_physics_vehicle_get_wheel_state(const rmj_physics_world* w, rmj_phys_vehicle_h vehicle,
                                               rmj_u32 wheel_idx, rmj_phys_wheel_state* out_state) {
    if (!w || !out_state || !rmj_result_is_ok(rmj_handle_pool_validate(&w->vehicle_handles, vehicle.handle))) {
        return RMJ_ERR_INVALID_ARG;
    }
    const rmj_phys_vehicle* v = &w->vehicles[vehicle.handle.index];
    if (wheel_idx >= v->wheel_count) return RMJ_ERR_INVALID_ARG;
    *out_state = v->states[wheel_idx];
    return RMJ_OK;
}

rmj_result rmj_physics_vehicle_get_drivetrain_state(const rmj_physics_world* w,
                                                    rmj_phys_vehicle_h vehicle,
                                                    rmj_phys_drivetrain_state* out_state) {
    if (!w || !out_state || !rmj_result_is_ok(rmj_handle_pool_validate(&w->vehicle_handles, vehicle.handle))) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_state = w->vehicles[vehicle.handle.index].dt_state;
    return RMJ_OK;
}

typedef struct body_ray_ctx {
    const rmj_physics_world* w;
    const rmj_phys_body* src;
    rmj_vec3 origin;
    rmj_vec3 ndir;
    rmj_f32 best_t;
    bool front_face_only;
    bool found;
    rmj_phys_ray_hit* out_hit;
} body_ray_ctx;

static void body_ray_visit(rmj_u32 body_idx, void* vctx) {
    body_ray_ctx* c = (body_ray_ctx*)vctx;
    const rmj_phys_body* b = &c->w->bodies[body_idx];
    if (!b->active || b->is_trigger || b == c->src) return;
    if (!layers_collide(c->src, b)) return;
    rmj_f32 t = 0.0f;
    rmj_vec3 n = rmj_v3(0.0f, 1.0f, 0.0f);
    if (!rmj_phys_raycast_body(b, c->origin, c->ndir, c->best_t, &t, &n) || t > c->best_t) return;
    if (c->front_face_only && rmj_v3_dot(n, c->ndir) >= 0.0f) return;
    c->best_t = t;
    c->found = true;
    c->out_hit->hit = true;
    c->out_hit->body = b->handle;
    c->out_hit->entity = b->entity;
    c->out_hit->distance = t;
    c->out_hit->point = rmj_v3_add(c->origin, rmj_v3_scale(c->ndir, t));
    c->out_hit->normal = n;
}

static bool raycast_for_body(const rmj_physics_world* w, const rmj_phys_body* src,
                             rmj_vec3 origin, rmj_vec3 dir, rmj_f32 max_dist,
                             bool front_face_only, rmj_phys_ray_hit* out_hit,
                             bool* out_bvh_overflow) {
    memset(out_hit, 0, sizeof(*out_hit));
    if (out_bvh_overflow) *out_bvh_overflow = false;
    if (!w || !src || !v3_finite(origin) || !v3_finite(dir) || !isfinite(max_dist) || max_dist <= 0.0f) {
        return false;
    }
    rmj_f32 dlen = rmj_v3_len(dir);
    if (!isfinite(dlen) || dlen <= 1e-6f) return false;
    rmj_vec3 ndir = rmj_v3_scale(dir, 1.0f / dlen);
    body_ray_ctx ctx = { w, src, origin, ndir, max_dist, front_face_only, false, out_hit };
    rmj_ray r = { origin, ndir };
    bool ok_d = rmj_dbvt_query_ray_ex(&w->dynamic_bvh, r, max_dist, body_ray_visit, &ctx);
    bool ok_s = rmj_dbvt_query_ray_ex(&w->static_bvh, r, max_dist, body_ray_visit, &ctx);
    if ((!ok_d || !ok_s) && out_bvh_overflow) *out_bvh_overflow = true;
    for (rmj_u32 j = 0U; j < w->max_bodies; ++j) {
        if (w->bodies[j].active && w->bodies[j].unbounded) body_ray_visit(j, &ctx);
    }
    return ctx.found;
}

static bool bodies_joint_disabled(const rmj_physics_world* w, const rmj_phys_body* a, const rmj_phys_body* b);

static rmj_f32 engine_torque_curve(const rmj_phys_drivetrain_desc* dt, rmj_f32 rpm) {
    rmj_f32 span = dt->redline_rpm - dt->idle_rpm;
    if (span <= 1.0f) return dt->peak_torque_nm;
    rmj_f32 u = clampf((rpm - dt->idle_rpm) / span, 0.0f, 1.0f);
    /* Smooth parabolic curve: ~0.51 peak at idle, 1.0 peak at 0.65 redline, ~0.86 at redline */
    rmj_f32 d = u - 0.65f;
    rmj_f32 factor = clampf(1.0f - d * d * 1.15f, 0.35f, 1.0f);
    return dt->peak_torque_nm * factor;
}

static void stage_vehicles(rmj_physics_world* w, rmj_f32 dt) {
    for (rmj_u32 vi = 0U; vi < w->max_vehicles; ++vi) {
        rmj_phys_vehicle* v = &w->vehicles[vi];
        if (!v->active) continue;
        rmj_phys_body* ch = get_body_mut(w, v->chassis);
        if (!ch || ch->type != RMJ_PHYS_BODY_DYNAMIC || ch->sleeping) continue;

        rmj_u32 driven_count = 0U;
        rmj_f32 avg_driven_rad = 0.0f;
        for (rmj_u32 i = 0U; i < v->wheel_count; ++i) {
            if (v->wheels[i].driven) {
                driven_count++;
                avg_driven_rad += v->wheels[i].wheel_radius;
            }
        }
        if (driven_count > 0U) avg_driven_rad /= (rmj_f32)driven_count;

        rmj_vec3 up = rmj_quat_rotate_v3(ch->rotation, rmj_v3(0.0f, 1.0f, 0.0f));
        rmj_vec3 down = rmj_v3_neg(up);
        rmj_vec3 right = rmj_quat_rotate_v3(ch->rotation, rmj_v3(1.0f, 0.0f, 0.0f));
        rmj_vec3 fwd = rmj_quat_rotate_v3(ch->rotation, rmj_v3(0.0f, 0.0f, -1.0f));
        rmj_f32 mass_share = ch->mass / (rmj_f32)v->wheel_count;
        rmj_f32 speed_ms = rmj_v3_dot(ch->linear_vel, fwd);
        rmj_f32 throttle_in = clampf(v->input.throttle, -1.0f, 1.0f);

        /* Precompute per-wheel longitudinal force from drivetrain or flat engine_force */
        rmj_f32 dt_long_force_total = 0.0f;
        if (v->drivetrain.enabled && driven_count > 0U && avg_driven_rad > 1e-4f) {
            const rmj_phys_drivetrain_desc* drv = &v->drivetrain;
            bool any_driven_grounded = false;
            for (rmj_u32 i = 0U; i < v->wheel_count; ++i) {
                if (v->wheels[i].driven && v->prev_grounded[i]) { any_driven_grounded = true; break; }
            }
            rmj_f32 wheel_rpm = any_driven_grounded
                ? ((fabsf(speed_ms) / (RMJ_TAU * avg_driven_rad)) * 60.0f)
                : v->dt_state.wheel_rpm;

            /* Gear selection: manual override vs automatic hysteresis with shift cut */
            rmj_i32 gear = v->dt_state.current_gear;
            if (v->input.gear_override != 0) {
                gear = v->input.gear_override;
                if (gear > (rmj_i32)drv->gear_count) gear = (rmj_i32)drv->gear_count;
                if (gear < -1) gear = -1;
                v->shift_timer = 0.0f;
            } else if (v->shift_timer > 0.0f) {
                v->shift_timer -= dt;
                if (v->shift_timer <= 0.0f) {
                    v->shift_timer = 0.0f;
                    gear = v->target_gear;
                }
            } else {
                if (throttle_in < -0.05f && speed_ms < 0.5f && gear != -1) {
                    if (speed_ms > 0.25f) {
                        v->target_gear = -1;
                        v->shift_timer = drv->shift_time_sec;
                    } else {
                        gear = -1;
                    }
                } else if (throttle_in > 0.05f && gear < 1) {
                    if (speed_ms < -1.0f) {
                        v->target_gear = 1;
                        v->shift_timer = drv->shift_time_sec;
                    } else {
                        gear = 1;
                    }
                } else if (gear >= 1) {
                    rmj_f32 ratio = drv->gear_ratios[gear - 1] * drv->final_drive_ratio;
                    rmj_f32 est_rpm = wheel_rpm * ratio;
                    if (est_rpm >= drv->shift_up_rpm && gear < (rmj_i32)drv->gear_count && throttle_in > 0.1f) {
                        v->target_gear = gear + 1;
                        v->shift_timer = drv->shift_time_sec;
                    } else if (est_rpm <= drv->shift_down_rpm && gear > 1) {
                        v->target_gear = gear - 1;
                        v->shift_timer = drv->shift_time_sec;
                    }
                }
            }
            v->dt_state.current_gear = gear;
            v->dt_state.shifting = (v->shift_timer > 0.0f);

            rmj_f32 gear_ratio = 0.0f;
            if (gear == -1) gear_ratio = -drv->reverse_ratio * drv->final_drive_ratio;
            else if (gear >= 1 && gear <= (rmj_i32)drv->gear_count) {
                gear_ratio = drv->gear_ratios[gear - 1] * drv->final_drive_ratio;
            }

            rmj_f32 target_rpm = drv->idle_rpm;
            if (any_driven_grounded && fabsf(gear_ratio) > 1e-4f) {
                target_rpm = clampf(wheel_rpm * fabsf(gear_ratio), drv->idle_rpm, drv->redline_rpm);
            } else {
                /* Airborne / clutched: engine revs freely with throttle without exploding */
                rmj_f32 free_tgt = drv->idle_rpm + fabsf(throttle_in) * (drv->redline_rpm - drv->idle_rpm);
                target_rpm = v->dt_state.engine_rpm + (free_tgt - v->dt_state.engine_rpm) * clampf(dt * 4.5f, 0.0f, 1.0f);
                wheel_rpm *= (1.0f - clampf(dt * 0.5f, 0.0f, 1.0f));
            }
            v->dt_state.engine_rpm = clampf(target_rpm, drv->idle_rpm, drv->redline_rpm);
            v->dt_state.wheel_rpm = wheel_rpm;
            v->dt_state.vehicle_speed_ms = speed_ms;

            rmj_f32 eff_throttle = (gear == -1) ? fabsf(throttle_in) : clampf(throttle_in, 0.0f, 1.0f);
            rmj_f32 wheel_torque = 0.0f;
            if (!v->dt_state.shifting && fabsf(gear_ratio) > 1e-4f) {
                if (eff_throttle > 1e-3f && v->dt_state.engine_rpm < drv->redline_rpm * 0.995f) {
                    rmj_f32 eng_t = engine_torque_curve(drv, v->dt_state.engine_rpm) * eff_throttle;
                    wheel_torque = eng_t * gear_ratio * drv->drivetrain_efficiency;
                } else if (eff_throttle <= 1e-3f && any_driven_grounded) {
                    rmj_f32 rpm_u = (v->dt_state.engine_rpm - drv->idle_rpm) / fmaxf(1.0f, drv->redline_rpm - drv->idle_rpm);
                    rmj_f32 brake_dir = (speed_ms >= 0.0f) ? -1.0f : 1.0f;
                    wheel_torque = brake_dir * drv->engine_braking_torque * rpm_u * fabsf(gear_ratio);
                }
            }
            v->dt_state.drive_torque_nm = wheel_torque;
            dt_long_force_total = wheel_torque / avg_driven_rad;
        } else {
            dt_long_force_total = v->input.engine_force * throttle_in;
            v->dt_state.vehicle_speed_ms = speed_ms;
            v->dt_state.drive_torque_nm = 0.0f;
            v->dt_state.shifting = false;
        }

        for (rmj_u32 i = 0U; i < v->wheel_count; ++i) {
            const rmj_phys_wheel_desc* wd = &v->wheels[i];
            rmj_phys_wheel_state* ws = &v->states[i];
            memset(ws, 0, sizeof(*ws));

            /* Compute wheel steering angle (Ackermann inner/outer geometry when enabled) */
            rmj_f32 wheel_steer = 0.0f;
            if (wd->steerable) {
                rmj_f32 delta = v->input.steer_rad;
                if (v->enable_ackermann && v->wheelbase > 0.1f && v->track_width > 0.1f && fabsf(delta) > 1e-4f) {
                    rmj_f32 sgn = (delta >= 0.0f) ? 1.0f : -1.0f;
                    rmj_f32 ad = clampf(fabsf(delta), 1e-4f, 1.3f);
                    rmj_f32 R = v->wheelbase / tanf(ad);
                    rmj_f32 half_t = 0.5f * v->track_width;
                    /* +steer turns LEFT (-X), so left wheel (x < 0) is inner when delta > 0 */
                    bool is_inner = (delta > 0.0f) ? (wd->hardpoint_local.x < 0.0f) : (wd->hardpoint_local.x > 0.0f);
                    rmj_f32 denom = is_inner ? fmaxf(R - half_t, 0.1f) : (R + half_t);
                    wheel_steer = sgn * atanf(v->wheelbase / denom);
                } else {
                    wheel_steer = delta;
                }
            }
            ws->steer_angle_rad = wheel_steer;

            rmj_vec3 hp_world = rmj_v3_add(ch->position, rmj_quat_rotate_v3(ch->rotation, wd->hardpoint_local));
            rmj_f32 ray_len = wd->rest_length + wd->wheel_radius;
            rmj_phys_ray_hit hit;
            bool bvh_ov = false;
            bool has_hit = raycast_for_body(w, ch, hp_world, down, ray_len, true, &hit, &bvh_ov);
            if (bvh_ov) w->overflow_bvh++;
            if (!has_hit) {
                v->prev_comp[i] = 0.0f;
                v->prev_grounded[i] = false;
                if (v->drivetrain.enabled && wd->driven && fabsf(throttle_in) > 0.05f &&
                    !v->dt_state.shifting && v->dt_state.current_gear != 0) {
                    rmj_f32 spin_dir = (v->dt_state.current_gear < 0) ? -1.0f : 1.0f;
                    rmj_f32 eff_thr = (v->dt_state.current_gear < 0) ? fabsf(throttle_in) : clampf(throttle_in, 0.0f, 1.0f);
                    v->wheel_omega[i] += spin_dir * eff_thr * 20.0f * dt;
                    v->wheel_omega[i] = clampf(v->wheel_omega[i], -150.0f, 150.0f);
                } else {
                    v->wheel_omega[i] *= 1.0f / (1.0f + 1.5f * dt);
                }
                v->wheel_spin[i] = fmodf(v->wheel_spin[i] + v->wheel_omega[i] * dt, RMJ_TAU);
                ws->spin_angle_rad = v->wheel_spin[i];
                ws->angular_vel_rad_s = v->wheel_omega[i];
                continue;
            }
            rmj_f32 comp = clampf(ray_len - hit.distance, 0.0f, wd->rest_length);
            rmj_f32 comp_vel = v->prev_grounded[i] ? ((comp - v->prev_comp[i]) / dt) : 0.0f;
            v->prev_comp[i] = comp;
            v->prev_grounded[i] = true;

            ws->grounded = true;
            ws->compression = comp;
            ws->contact_point = hit.point;
            ws->contact_normal = hit.normal;

            rmj_vec3 r_pt = rmj_v3_sub(hit.point, ch->position);
            rmj_vec3 vel_at_pt = rmj_v3_add(ch->linear_vel, rmj_v3_cross(ch->angular_vel, r_pt));
            rmj_phys_body* ground_b = get_body_mut(w, hit.body);
            if (ground_b && ground_b->type == RMJ_PHYS_BODY_DYNAMIC) {
                rmj_vec3 r_g = rmj_v3_sub(hit.point, ground_b->position);
                rmj_vec3 vel_g = rmj_v3_add(ground_b->linear_vel, rmj_v3_cross(ground_b->angular_vel, r_g));
                vel_at_pt = rmj_v3_sub(vel_at_pt, vel_g);
            }
            /* Smooth quadratic bump stop past 85% compression + compression-rate damping */
            rmj_f32 norm_comp = (wd->rest_length > 1e-5f) ? (comp / wd->rest_length) : 0.0f;
            rmj_f32 bump_mul = 1.0f;
            if (norm_comp > 0.85f) {
                rmj_f32 t_bump = (norm_comp - 0.85f) / 0.15f;
                bump_mul += t_bump * t_bump * 1.5f;
            }
            rmj_f32 susp_f = comp * wd->suspension_stiffness * bump_mul + comp_vel * wd->suspension_damping;
            if (susp_f < 0.0f) susp_f = 0.0f;
            if (wd->max_force > 0.0f && susp_f > wd->max_force) susp_f = wd->max_force;
            ws->suspension_force = susp_f;

            rmj_vec3 susp_dir = rmj_v3_norm_fallback(rmj_v3_lerp(up, hit.normal, 0.5f), up);
            rmj_vec3 susp_vec = rmj_v3_scale(susp_dir, susp_f);
            (void)body_add_force_at_point_ex(w, v->chassis, susp_vec, hp_world, true);

            rmj_quat steer_q = wd->steerable ? rmj_quat_from_axis_angle(up, wheel_steer) : rmj_quat_id();
            rmj_vec3 w_fwd = rmj_quat_rotate_v3(steer_q, fwd);
            rmj_vec3 w_right = rmj_quat_rotate_v3(steer_q, right);
            w_fwd = rmj_v3_norm_fallback(rmj_v3_sub(w_fwd, rmj_v3_scale(hit.normal, rmj_v3_dot(w_fwd, hit.normal))), fwd);
            w_right = rmj_v3_norm_fallback(rmj_v3_sub(w_right, rmj_v3_scale(hit.normal, rmj_v3_dot(w_right, hit.normal))), right);

            /* Mass & dt-aware lateral tire force + longitudinal drive/brake clamped by friction circle */
            rmj_f32 grip = wd->tire_grip > 0.0f ? wd->tire_grip : 1.0f;
            rmj_f32 max_tire_f = susp_f * grip;
            rmj_f32 v_lat = rmj_v3_dot(vel_at_pt, w_right);
            rmj_f32 vf = rmj_v3_dot(vel_at_pt, w_fwd);
            rmj_f32 lat_f = clampf(-v_lat * mass_share * 0.5f / dt, -max_tire_f, max_tire_f);

            rmj_f32 long_f = 0.0f;
            if (wd->driven && driven_count > 0U) {
                long_f += dt_long_force_total / (rmj_f32)driven_count;
            }
            if (v->input.brake > 0.0f) {
                rmj_f32 max_bf = v->input.brake_force * clampf(v->input.brake, 0.0f, 1.0f);
                rmj_f32 stop_f = -vf * mass_share / dt;
                long_f += clampf(stop_f, -max_bf, max_bf);
            }

            rmj_f32 total_f_sq = lat_f * lat_f + long_f * long_f;
            if (total_f_sq > max_tire_f * max_tire_f && total_f_sq > 1e-8f) {
                rmj_f32 s = max_tire_f / sqrtf(total_f_sq);
                lat_f *= s;
                long_f *= s;
            }

            v->wheel_omega[i] = vf / wd->wheel_radius;
            v->wheel_spin[i] = fmodf(v->wheel_spin[i] + v->wheel_omega[i] * dt, RMJ_TAU);
            ws->spin_angle_rad = v->wheel_spin[i];
            ws->angular_vel_rad_s = v->wheel_omega[i];

            rmj_vec3 tire_vec = rmj_v3_add(rmj_v3_scale(w_right, lat_f), rmj_v3_scale(w_fwd, long_f));
            (void)body_add_force_at_point_ex(w, v->chassis, tire_vec, hit.point, true);
            if (ground_b && ground_b->type == RMJ_PHYS_BODY_DYNAMIC) {
                (void)body_add_force_at_point_ex(w, hit.body, rmj_v3_neg(rmj_v3_add(susp_vec, tire_vec)), hit.point, true);
            }
        }

        /* Anti-roll bar couples left/right axle wheel compressions to resist cornering body roll */
        if (v->anti_roll_stiffness > 0.0f) {
            bool paired[RMJ_PHYS_MAX_WHEELS] = { false };
            for (rmj_u32 i = 0U; i < v->wheel_count; ++i) {
                if (paired[i]) continue;
                const rmj_phys_wheel_desc* wi = &v->wheels[i];
                rmj_i32 best_j = -1;
                rmj_f32 best_dz = 0.35f;
                for (rmj_u32 j = i + 1U; j < v->wheel_count; ++j) {
                    if (paired[j]) continue;
                    const rmj_phys_wheel_desc* wj = &v->wheels[j];
                    rmj_f32 dz = fabsf(wi->hardpoint_local.z - wj->hardpoint_local.z);
                    if (dz < best_dz && wi->hardpoint_local.x * wj->hardpoint_local.x < -1e-4f) {
                        best_dz = dz;
                        best_j = (rmj_i32)j;
                    }
                }
                if (best_j >= 0) {
                    rmj_u32 j = (rmj_u32)best_j;
                    const rmj_phys_wheel_desc* wj = &v->wheels[j];
                    paired[i] = paired[j] = true;
                    rmj_f32 roll_f = (v->states[i].compression - v->states[j].compression) * v->anti_roll_stiffness;
                    rmj_f32 cap_f = 0.0f;
                    if (wi->max_force > 0.0f && wj->max_force > 0.0f) {
                        cap_f = (wi->max_force < wj->max_force) ? wi->max_force : wj->max_force;
                    } else if (wi->max_force > 0.0f) {
                        cap_f = wi->max_force;
                    } else if (wj->max_force > 0.0f) {
                        cap_f = wj->max_force;
                    }
                    if (cap_f > 0.0f) roll_f = clampf(roll_f, -cap_f, cap_f);
                    rmj_vec3 hp_i = rmj_v3_add(ch->position, rmj_quat_rotate_v3(ch->rotation, wi->hardpoint_local));
                    rmj_vec3 hp_j = rmj_v3_add(ch->position, rmj_quat_rotate_v3(ch->rotation, wj->hardpoint_local));
                    if (v->states[i].grounded) {
                        (void)body_add_force_at_point_ex(w, v->chassis, rmj_v3_scale(up, roll_f), hp_i, true);
                    }
                    if (v->states[j].grounded) {
                        (void)body_add_force_at_point_ex(w, v->chassis, rmj_v3_scale(up, -roll_f), hp_j, true);
                    }
                }
            }
        }
    }
}

/* ---- Simulation Step Stages ---- */

static void integrate_rotation(rmj_phys_body* b, rmj_f32 dt) {
    if (b->lock_rotation || rmj_v3_len_sq(b->angular_vel) < 1e-10f) return;
    rmj_quat dq = { b->angular_vel.x, b->angular_vel.y, b->angular_vel.z, 0.0f };
    rmj_quat spin = rmj_quat_mul(dq, b->rotation);
    b->rotation.x += 0.5f * spin.x * dt;
    b->rotation.y += 0.5f * spin.y * dt;
    b->rotation.z += 0.5f * spin.z * dt;
    b->rotation.w += 0.5f * spin.w * dt;
    b->rotation = rmj_quat_norm(b->rotation);
}

static void stage_integrate(rmj_physics_world* w, rmj_f32 dt, bool clear_user_forces) {
    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        rmj_phys_body* b = &w->bodies[i];
        if (!b->active || b->type != RMJ_PHYS_BODY_DYNAMIC || b->sleeping) continue;

        if (!v3_finite(b->linear_vel)) b->linear_vel = rmj_v3(0.0f, 0.0f, 0.0f);
        if (!v3_finite(b->angular_vel)) b->angular_vel = rmj_v3(0.0f, 0.0f, 0.0f);
        if (!v3_finite(b->force_accum)) b->force_accum = rmj_v3(0.0f, 0.0f, 0.0f);
        if (!v3_finite(b->torque_accum)) b->torque_accum = rmj_v3(0.0f, 0.0f, 0.0f);
        if (!v3_finite(b->veh_force_accum)) b->veh_force_accum = rmj_v3(0.0f, 0.0f, 0.0f);
        if (!v3_finite(b->veh_torque_accum)) b->veh_torque_accum = rmj_v3(0.0f, 0.0f, 0.0f);

        b->prev_position = b->position;
        b->prev_rotation = b->rotation;

        /* Unconditionally stable rational damping */
        rmj_vec3 total_force = rmj_v3_add(b->force_accum, b->veh_force_accum);
        rmj_vec3 total_torque = rmj_v3_add(b->torque_accum, b->veh_torque_accum);
        rmj_vec3 acc = rmj_v3_add(w->gravity, rmj_v3_scale(total_force, b->inv_mass));
        b->linear_vel = rmj_v3_add(b->linear_vel, rmj_v3_scale(acc, dt));
        b->linear_vel = rmj_v3_scale(b->linear_vel, 1.0f / (1.0f + b->linear_damping * dt));

        if (!b->lock_rotation) {
            rmj_vec3 ang_acc = apply_inv_inertia_world(b, total_torque);
            b->angular_vel = rmj_v3_add(b->angular_vel, rmj_v3_scale(ang_acc, dt));
            b->angular_vel = rmj_v3_scale(b->angular_vel, 1.0f / (1.0f + b->angular_damping * dt));
        } else {
            b->angular_vel = rmj_v3(0.0f, 0.0f, 0.0f);
        }
        if (!v3_finite(b->linear_vel)) b->linear_vel = rmj_v3(0.0f, 0.0f, 0.0f);
        if (!v3_finite(b->angular_vel)) b->angular_vel = rmj_v3(0.0f, 0.0f, 0.0f);

        b->veh_force_accum = rmj_v3(0.0f, 0.0f, 0.0f);
        b->veh_torque_accum = rmj_v3(0.0f, 0.0f, 0.0f);
        if (clear_user_forces) {
            b->force_accum = rmj_v3(0.0f, 0.0f, 0.0f);
            b->torque_accum = rmj_v3(0.0f, 0.0f, 0.0f);
        }

        rmj_f32 speed = rmj_v3_len(b->linear_vel);
        rmj_f32 disp = speed * dt;
        if (b->enable_ccd && !b->is_trigger && disp > b->min_extent * 0.5f) {
            rmj_vec3 dir = rmj_v3_scale(b->linear_vel, 1.0f / speed);
            rmj_phys_ray_hit hit;
            bool bvh_ov = false;
            bool ccd_hit = raycast_for_body(w, b, b->position, dir, disp + b->min_extent, true, &hit, &bvh_ov);
            if (bvh_ov) w->overflow_bvh++;
            if (ccd_hit) {
                const rmj_phys_body* other = get_body_const(w, hit.body);
                if (other && !other->is_trigger && !bodies_joint_disabled(w, b, other)) {
                    rmj_f32 safe_dist = hit.distance - b->min_extent * 0.9f;
                    if (safe_dist < 0.0f) safe_dist = 0.0f;
                    rmj_f32 frac = (disp > 1e-6f) ? clampf(safe_dist / disp, 0.0f, 1.0f) : 1.0f;
                    b->position = rmj_v3_add(b->position, rmj_v3_scale(dir, safe_dist));
                    integrate_rotation(b, dt * frac);
                    b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded);
                    body_sync_bvh(w, b, rmj_v3_sub(b->position, b->prev_position));
                    w->stats.ccd_substeps++;
                    continue;
                }
            }
            /* Overflow-safe substep count in double */
            double raw_steps = ceil((double)disp / (double)(b->min_extent * 0.5f));
            rmj_u32 steps = (raw_steps > 16.0) ? 16U : ((raw_steps < 1.0) ? 1U : (rmj_u32)raw_steps);
            rmj_f32 sub_dt = dt / (rmj_f32)steps;
            for (rmj_u32 s = 0U; s < steps; ++s) {
                b->position = rmj_v3_add(b->position, rmj_v3_scale(b->linear_vel, sub_dt));
                integrate_rotation(b, sub_dt);
                b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded);
                w->stats.ccd_substeps++;
                bool stop = false;
                for (rmj_u32 j = 0U; j < w->max_bodies; ++j) {
                    if (j == i || !w->bodies[j].active || w->bodies[j].is_trigger) continue;
                    if (!layers_collide(b, &w->bodies[j])) continue;
                    if (bodies_joint_disabled(w, b, &w->bodies[j])) continue;
                    if (!b->unbounded && !w->bodies[j].unbounded && !rmj_aabb_intersects(b->world_aabb, w->bodies[j].world_aabb)) continue;
                    rmj_vec3 cp, cn; rmj_f32 pen = 0.0f;
                    if (rmj_phys_collide_bodies(b, &w->bodies[j], &cp, &cn, &pen)) { stop = true; break; }
                }
                if (stop) break;
            }
            body_sync_bvh(w, b, rmj_v3_sub(b->position, b->prev_position));
            continue;
        }

        b->position = rmj_v3_add(b->position, rmj_v3_scale(b->linear_vel, dt));
        integrate_rotation(b, dt);
        b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded);
        body_sync_bvh(w, b, rmj_v3_sub(b->position, b->prev_position));
    }
}

static rmj_u32 push_event(rmj_physics_world* w, const rmj_phys_contact_event* ev) {
    if (w->event_count >= w->event_cap) {
        if (!rmj_result_is_ok(grow_array(w->alloc, (void**)&w->events, &w->event_cap,
                                         sizeof(rmj_phys_contact_event), _Alignof(rmj_phys_contact_event),
                                         w->event_count + 1U))) {
            w->overflow_events++;
            return UINT32_MAX;
        }
    }
    rmj_u32 idx = w->event_count++;
    w->events[idx] = *ev;
    return idx;
}

static rmj_u32 next_pow2_min(rmj_u32 need, rmj_u32 min_cap) {
    rmj_u32 c = min_cap ? min_cap : 64U;
    while (c < need && c <= UINT32_MAX / 2U) c *= 2U;
    return c;
}

static void rebuild_prev_pair_hash(rmj_physics_world* w) {
    w->pair_hash_prev_valid = false;
    if (w->prev_pair_count == 0U) return;
    if (w->prev_pair_count > UINT32_MAX / 2U) return;
    rmj_u32 need_cap = next_pow2_min(w->prev_pair_count * 2U, 256U);
    if (need_cap > w->pair_hash_cap) {
        rmj_usize nb = 0U;
        if (!rmj_mul_size_checked((rmj_usize)need_cap, sizeof(rmj_phys_pair_hash_slot), &nb)) return;
        rmj_phys_pair_hash_slot* h = (rmj_phys_pair_hash_slot*)rmj_alloc_aligned(
            w->alloc, nb, _Alignof(rmj_phys_pair_hash_slot), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
        if (!h) return; /* graceful fallback to linear find_prev_pair */
        if (w->pair_hash_prev) {
            rmj_free_aligned(w->alloc, w->pair_hash_prev,
                             sizeof(rmj_phys_pair_hash_slot) * (rmj_usize)w->pair_hash_cap,
                             RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
        }
        w->pair_hash_prev = h;
        w->pair_hash_cap = need_cap;
    }
    rmj_u32 mask = w->pair_hash_cap - 1U;
    for (rmj_u32 i = 0U; i < w->pair_hash_cap; ++i) w->pair_hash_prev[i].key = UINT64_MAX;
    for (rmj_u32 p = 0U; p < w->prev_pair_count; ++p) {
        const rmj_phys_pair_id pid = w->prev_pairs[p].pair_id;
        rmj_u64 k = pair_key_u64(pid.a.handle.index, pid.b.handle.index);
        rmj_u32 slot = hash_u64_mix(k) & mask;
        while (w->pair_hash_prev[slot].key != UINT64_MAX) slot = (slot + 1U) & mask;
        w->pair_hash_prev[slot].key = k;
        w->pair_hash_prev[slot].pair_idx = p;
        w->pair_hash_prev[slot].pad = 0U;
    }
    w->pair_hash_prev_valid = true;
}

static void rebuild_ignore_hash(rmj_physics_world* w) {
    w->ignore_hash_valid = false;
    rmj_u32 ign_cnt = 0U;
    for (rmj_u32 ji = 0U; ji < w->max_joints; ++ji) {
        if (w->joints[ji].active && !w->joints[ji].collide_connected) ign_cnt++;
    }
    if (ign_cnt == 0U || ign_cnt > UINT32_MAX / 2U) return;
    rmj_u32 need_cap = next_pow2_min(ign_cnt * 2U, 64U);
    if (need_cap > w->ignore_hash_cap) {
        rmj_usize nb = 0U;
        if (!rmj_mul_size_checked((rmj_usize)need_cap, sizeof(rmj_u64), &nb)) return;
        rmj_u64* h = (rmj_u64*)rmj_alloc_aligned(
            w->alloc, nb, _Alignof(rmj_u64), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
        if (!h) return; /* graceful fallback to linear scan */
        if (w->ignore_hash) {
            rmj_free_aligned(w->alloc, w->ignore_hash, sizeof(rmj_u64) * (rmj_usize)w->ignore_hash_cap,
                             RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
        }
        w->ignore_hash = h;
        w->ignore_hash_cap = need_cap;
    }
    rmj_u32 mask = w->ignore_hash_cap - 1U;
    for (rmj_u32 i = 0U; i < w->ignore_hash_cap; ++i) w->ignore_hash[i] = UINT64_MAX;
    for (rmj_u32 ji = 0U; ji < w->max_joints; ++ji) {
        const rmj_phys_joint* j = &w->joints[ji];
        if (!j->active || j->collide_connected) continue;
        rmj_u64 k = pair_key_u64(j->body_a.handle.index, j->body_b.handle.index);
        rmj_u32 slot = hash_u64_mix(k) & mask;
        while (w->ignore_hash[slot] != UINT64_MAX && w->ignore_hash[slot] != k) slot = (slot + 1U) & mask;
        w->ignore_hash[slot] = k;
    }
    w->ignore_hash_valid = true;
}

static const rmj_phys_pair_prev* find_prev_pair(const rmj_physics_world* w, rmj_phys_pair_id pid, rmj_phys_pair_prev** out_mut) {
    if (w->pair_hash_prev_valid && w->pair_hash_prev && w->pair_hash_cap > 0U) {
        rmj_u32 mask = w->pair_hash_cap - 1U;
        rmj_u64 k = pair_key_u64(pid.a.handle.index, pid.b.handle.index);
        rmj_u32 slot = hash_u64_mix(k) & mask;
        for (rmj_u32 probes = 0U; probes < w->pair_hash_cap; ++probes) {
            rmj_u64 sk = w->pair_hash_prev[slot].key;
            if (sk == UINT64_MAX) return NULL;
            if (sk == k) {
                rmj_u32 pi = w->pair_hash_prev[slot].pair_idx;
                if (pi < w->prev_pair_count && rmj_phys_pair_id_eq(w->prev_pairs[pi].pair_id, pid)) {
                    if (out_mut) *out_mut = &w->prev_pairs[pi];
                    return &w->prev_pairs[pi];
                }
            }
            slot = (slot + 1U) & mask;
        }
        return NULL;
    }
    for (rmj_u32 p = 0U; p < w->prev_pair_count; ++p) {
        if (rmj_phys_pair_id_eq(w->prev_pairs[p].pair_id, pid)) {
            if (out_mut) *out_mut = &w->prev_pairs[p];
            return &w->prev_pairs[p];
        }
    }
    return NULL;
}

typedef struct bp_query_ctx {
    rmj_physics_world* w;
    rmj_u32 i;
    rmj_u32 bp_pairs;
    rmj_u32 next_pair_count;
    rmj_u8* q_state;   /* 0 = unqueued, 1 = queued, 2 = queried */
    rmj_u32* q_buf;
    rmj_u32 q_tail;
} bp_query_ctx;

static bool ensure_pair_capacity(rmj_physics_world* w, rmj_u32 need) {
    if (need <= w->pair_cap) return true;
    rmj_u32 old_cap = w->pair_cap;
    rmj_u32 new_cap = old_cap ? old_cap * 2U : 256U;
    while (new_cap < need) {
        if (new_cap > UINT32_MAX / 2U) return false;
        new_cap *= 2U;
    }
    rmj_usize ob = 0U, nb = 0U;
    if (!rmj_mul_size_checked((rmj_usize)old_cap, sizeof(rmj_phys_pair_prev), &ob) ||
        !rmj_mul_size_checked((rmj_usize)new_cap, sizeof(rmj_phys_pair_prev), &nb)) {
        return false;
    }
    rmj_phys_pair_prev* np_buf = (rmj_phys_pair_prev*)rmj_alloc_aligned(
        w->alloc, nb, _Alignof(rmj_phys_pair_prev), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    rmj_phys_pair_prev* pp_buf = (rmj_phys_pair_prev*)rmj_alloc_aligned(
        w->alloc, nb, _Alignof(rmj_phys_pair_prev), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    if (!np_buf || !pp_buf) {
        if (np_buf) rmj_free_aligned(w->alloc, np_buf, nb, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
        if (pp_buf) rmj_free_aligned(w->alloc, pp_buf, nb, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
        return false;
    }
    if (old_cap > 0U) {
        memcpy(np_buf, w->next_pairs, ob);
        memcpy(pp_buf, w->prev_pairs, ob);
        rmj_free_aligned(w->alloc, w->next_pairs, ob, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
        rmj_free_aligned(w->alloc, w->prev_pairs, ob, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    w->next_pairs = np_buf;
    w->prev_pairs = pp_buf;
    w->pair_cap = new_cap;
    return true;
}

static bool bodies_joint_disabled(const rmj_physics_world* w, const rmj_phys_body* a, const rmj_phys_body* b) {
    if (a->ignore_joint_count == 0U || b->ignore_joint_count == 0U) return false;
    if (w->ignore_hash_valid && w->ignore_hash && w->ignore_hash_cap > 0U) {
        rmj_u32 mask = w->ignore_hash_cap - 1U;
        rmj_u64 k = pair_key_u64(a->handle.handle.index, b->handle.handle.index);
        rmj_u32 slot = hash_u64_mix(k) & mask;
        for (rmj_u32 probes = 0U; probes < w->ignore_hash_cap; ++probes) {
            rmj_u64 sk = w->ignore_hash[slot];
            if (sk == UINT64_MAX) return false;
            if (sk == k) return true;
            slot = (slot + 1U) & mask;
        }
        return false;
    }
    for (rmj_u32 ji = 0U; ji < w->max_joints; ++ji) {
        const rmj_phys_joint* j = &w->joints[ji];
        if (!j->active || j->collide_connected) continue;
        if ((rmj_handle_eq(j->body_a.handle, a->handle.handle) && rmj_handle_eq(j->body_b.handle, b->handle.handle)) ||
            (rmj_handle_eq(j->body_a.handle, b->handle.handle) && rmj_handle_eq(j->body_b.handle, a->handle.handle))) {
            return true;
        }
    }
    return false;
}

static void bp_test_pair(bp_query_ctx* ctx, rmj_u32 j) {
    rmj_physics_world* w = ctx->w;
    rmj_u32 i = ctx->i;
    if (i == j) return;
    rmj_phys_body* a = &w->bodies[i];
    rmj_phys_body* b = &w->bodies[j];
    if (!a->active || !b->active) return;
    if (ctx->q_state) {
        if (ctx->q_state[j] == 2U) return;
    } else if (b->type == RMJ_PHYS_BODY_DYNAMIC && !b->sleeping && j < i) {
        return;
    }
    if (!layers_collide(a, b)) return;
    if (!a->unbounded && !b->unbounded && !rmj_aabb_intersects(a->world_aabb, b->world_aabb)) return;
    if (bodies_joint_disabled(w, a, b)) return;

    /* Ensure deterministic (min_idx, max_idx) contact ordering */
    rmj_u32 ia = i, ib = j;
    if (ia > ib) { ia = j; ib = i; a = &w->bodies[ia]; b = &w->bodies[ib]; }

    ctx->bp_pairs++;
    rmj_phys_manifold man;
    if (!rmj_phys_collide_bodies_manifold(a, b, &man) || man.count == 0U) return;

    if (a->sleeping && b->type == RMJ_PHYS_BODY_DYNAMIC && !b->sleeping) {
        a->sleeping = false;
        a->sleep_timer = 0.0f;
        if (ctx->q_state && ctx->q_state[ia] == 0U && ctx->q_tail < w->max_bodies) {
            ctx->q_state[ia] = 1U;
            ctx->q_buf[ctx->q_tail++] = ia;
        }
    }
    if (b->sleeping && a->type == RMJ_PHYS_BODY_DYNAMIC && !a->sleeping) {
        b->sleeping = false;
        b->sleep_timer = 0.0f;
        if (ctx->q_state && ctx->q_state[ib] == 0U && ctx->q_tail < w->max_bodies) {
            ctx->q_state[ib] = 1U;
            ctx->q_buf[ctx->q_tail++] = ib;
        }
    }

    rmj_phys_pair_id pid = rmj_phys_make_pair_id(a->handle, b->handle);
    bool trig = a->is_trigger || b->is_trigger;

    rmj_phys_pair_prev* prev_mut = NULL;
    const rmj_phys_pair_prev* prev = find_prev_pair(w, pid, &prev_mut);
    bool existed = (prev != NULL);
    bool entered_this_step = (!existed) || (prev->entered_this_step);
    if (prev_mut) prev_mut->seen = true;

    /* Find deepest point for event metadata */
    rmj_u32 deep_k = 0U;
    for (rmj_u32 k = 1U; k < man.count; ++k) {
        if (man.penetrations[k] > man.penetrations[deep_k]) deep_k = k;
    }
    rmj_u32 ev_idx = UINT32_MAX;
    if (prev && prev->last_event_idx < w->event_count) {
        rmj_phys_contact_event* existing_ev = &w->events[prev->last_event_idx];
        if (existing_ev->phase != RMJ_PHYS_CONTACT_EXIT &&
            rmj_handle_eq(existing_ev->body_a.handle, a->handle.handle) &&
            rmj_handle_eq(existing_ev->body_b.handle, b->handle.handle)) {
            existing_ev->point = man.points[deep_k];
            existing_ev->normal = man.normal;
            existing_ev->penetration = man.penetrations[deep_k];
            if (entered_this_step) existing_ev->phase = RMJ_PHYS_CONTACT_ENTER;
            existing_ev->is_trigger = trig;
            ev_idx = prev->last_event_idx;
        }
    }
    if (ev_idx == UINT32_MAX) {
        rmj_phys_contact_event ev;
        memset(&ev, 0, sizeof(ev));
        ev.body_a = a->handle;
        ev.body_b = b->handle;
        ev.entity_a = a->entity;
        ev.entity_b = b->entity;
        ev.point = man.points[deep_k];
        ev.normal = man.normal;
        ev.penetration = man.penetrations[deep_k];
        ev.phase = entered_this_step ? RMJ_PHYS_CONTACT_ENTER : RMJ_PHYS_CONTACT_STAY;
        ev.is_trigger = trig;
        ev_idx = push_event(w, &ev);
    }

    rmj_vec3 t0, t1;
    build_tangent_basis(man.normal, &t0, &t1);
    rmj_f32 mu = sqrtf(a->friction * b->friction);
    rmj_f32 rest = a->restitution > b->restitution ? a->restitution : b->restitution;

    for (rmj_u32 k = 0U; k < man.count; ++k) {
        if (w->contact_count >= w->contact_cap) {
            if (!rmj_result_is_ok(grow_array(w->alloc, (void**)&w->contacts, &w->contact_cap,
                                             sizeof(rmj_phys_contact), _Alignof(rmj_phys_contact),
                                             w->contact_count + 1U))) {
                w->overflow_contacts++;
                break;
            }
        }
        rmj_phys_contact* c = &w->contacts[w->contact_count++];
        c->idx_a = ia;
        c->idx_b = ib;
        c->pair_id = pid;
        c->feature_id = man.feature_ids[k];
        c->event_index = ev_idx;
        c->point = man.points[k];
        c->normal = man.normal;
        c->tangent[0] = t0;
        c->tangent[1] = t1;
        c->penetration = man.penetrations[k];
        c->normal_impulse = 0.0f;
        c->tangent_impulse[0] = 0.0f;
        c->tangent_impulse[1] = 0.0f;
        c->friction = mu;
        c->restitution = rest;
        c->bias_vel = 0.0f;
        c->is_trigger = trig;

        /* Warm-start cached impulse from previous step with spatial+normal drift guard & tangent reprojection */
        if (prev && !trig) {
            rmj_f32 best_d2 = 0.04f; /* 0.2m drift rejection threshold */
            rmj_i32 match_wk = -1;
            for (rmj_u32 wk = 0U; wk < prev->warm_count; ++wk) {
                if (prev->warm[wk].feature_id != c->feature_id) continue;
                rmj_f32 nd = rmj_v3_dot(prev->warm[wk].normal, c->normal);
                rmj_f32 d2 = rmj_v3_len_sq(rmj_v3_sub(prev->warm[wk].point, c->point));
                if (nd >= 0.85f && d2 < best_d2) {
                    best_d2 = d2;
                    match_wk = (rmj_i32)wk;
                }
            }
            if (match_wk < 0) {
                for (rmj_u32 wk = 0U; wk < prev->warm_count; ++wk) {
                    rmj_f32 nd = rmj_v3_dot(prev->warm[wk].normal, c->normal);
                    rmj_f32 d2 = rmj_v3_len_sq(rmj_v3_sub(prev->warm[wk].point, c->point));
                    if (nd >= 0.9f && d2 < 0.01f && d2 < best_d2) {
                        best_d2 = d2;
                        match_wk = (rmj_i32)wk;
                    }
                }
            }
            if (match_wk >= 0) {
                const rmj_phys_warm_point* wp = &prev->warm[match_wk];
                c->normal_impulse = wp->normal_impulse;
                rmj_vec3 old_t = rmj_v3_add(rmj_v3_scale(wp->tangent[0], wp->tangent_impulse[0]),
                                            rmj_v3_scale(wp->tangent[1], wp->tangent_impulse[1]));
                c->tangent_impulse[0] = rmj_v3_dot(old_t, c->tangent[0]);
                c->tangent_impulse[1] = rmj_v3_dot(old_t, c->tangent[1]);
            }
        }
    }

    if (ensure_pair_capacity(w, ctx->next_pair_count + 1U)) {
        rmj_phys_pair_prev* np = &w->next_pairs[ctx->next_pair_count++];
        memset(np, 0, sizeof(*np));
        np->pair_id = pid;
        np->entity_a = a->entity;
        np->entity_b = b->entity;
        np->last_event_idx = ev_idx;
        np->is_trigger = trig;
        np->seen = true;
        np->entered_this_step = entered_this_step;
    } else {
        w->overflow_pairs++;
    }
}

static void bp_dbvt_visit(rmj_u32 body_idx, void* vctx) {
    bp_test_pair((bp_query_ctx*)vctx, body_idx);
}

static void stage_broad_and_narrowphase(rmj_physics_world* w) {
    w->contact_count = 0U;
    bp_query_ctx ctx = { w, 0U, 0U, 0U, NULL, NULL, 0U };

    for (rmj_u32 p = 0U; p < w->prev_pair_count; ++p) w->prev_pairs[p].seen = false;
    rebuild_prev_pair_hash(w);
    rebuild_ignore_hash(w);

    /* Gather unbounded (infinite plane) bodies dynamically; scan directly if OOM > 64 planes */
    rmj_u32 unb_stack[64];
    rmj_u32* unb_ids = unb_stack;
    rmj_u32 unb_cnt = 0U;
    bool unb_heap = false;
    bool unb_scan_fallback = false;
    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        if (w->bodies[i].active && w->bodies[i].unbounded) unb_cnt++;
    }
    if (unb_cnt > 64U) {
        unb_ids = (rmj_u32*)rmj_alloc_aligned(
            w->alloc, sizeof(rmj_u32) * (rmj_usize)unb_cnt, _Alignof(rmj_u32),
            RMJ_ALLOC_SCRATCH, RMJ_MEM_PHYSICS);
        if (unb_ids) { unb_heap = true; }
        else { unb_ids = unb_stack; unb_scan_fallback = true; }
    }
    rmj_u32 unb_fill = 0U;
    if (!unb_scan_fallback) {
        for (rmj_u32 i = 0U; i < w->max_bodies && unb_fill < unb_cnt; ++i) {
            if (w->bodies[i].active && w->bodies[i].unbounded) {
                unb_ids[unb_fill++] = i;
            }
        }
    }

    /* Wake worklist state: 0 = unqueued, 1 = queued, 2 = queried */
    rmj_u8 q_state_stack[256];
    rmj_u32 q_buf_stack[256];
    rmj_u8* q_state = NULL;
    rmj_u32* q_buf = NULL;
    bool q_heap = false;
    if (w->max_bodies <= 256U) {
        memset(q_state_stack, 0, w->max_bodies);
        q_state = q_state_stack;
        q_buf = q_buf_stack;
    } else if (w->max_bodies > 0U) {
        q_state = (rmj_u8*)rmj_alloc_aligned(
            w->alloc, (rmj_usize)w->max_bodies, _Alignof(rmj_u8),
            RMJ_ALLOC_SCRATCH, RMJ_MEM_PHYSICS);
        q_buf = (rmj_u32*)rmj_alloc_aligned(
            w->alloc, sizeof(rmj_u32) * (rmj_usize)w->max_bodies, _Alignof(rmj_u32),
            RMJ_ALLOC_SCRATCH, RMJ_MEM_PHYSICS);
        if (q_state && q_buf) {
            memset(q_state, 0, w->max_bodies);
            q_heap = true;
        } else {
            if (q_state) rmj_free_aligned(w->alloc, q_state, (rmj_usize)w->max_bodies, RMJ_ALLOC_SCRATCH, RMJ_MEM_PHYSICS);
            if (q_buf) rmj_free_aligned(w->alloc, q_buf, sizeof(rmj_u32) * (rmj_usize)w->max_bodies, RMJ_ALLOC_SCRATCH, RMJ_MEM_PHYSICS);
            q_state = NULL;
            q_buf = NULL;
        }
    }

    /* Split DBVT broadphase: seed awake dynamic bodies and drain newly woken bodies in-place */
    if (q_state && q_buf) {
        ctx.q_state = q_state;
        ctx.q_buf = q_buf;
        for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
            const rmj_phys_body* a = &w->bodies[i];
            if (a->active && a->type == RMJ_PHYS_BODY_DYNAMIC && !a->sleeping) {
                q_state[i] = 1U;
                q_buf[ctx.q_tail++] = i;
            }
        }
        for (rmj_u32 q_head = 0U; q_head < ctx.q_tail; ++q_head) {
            rmj_u32 i = q_buf[q_head];
            const rmj_phys_body* a = &w->bodies[i];
            q_state[i] = 2U;
            ctx.i = i;
            if (!rmj_dbvt_query_aabb_ex(&w->dynamic_bvh, a->world_aabb, bp_dbvt_visit, &ctx)) {
                w->overflow_bvh++;
            }
            if (!rmj_dbvt_query_aabb_ex(&w->static_bvh, a->world_aabb, bp_dbvt_visit, &ctx)) {
                w->overflow_bvh++;
            }
            if (unb_scan_fallback) {
                for (rmj_u32 u = 0U; u < w->max_bodies; ++u) {
                    if (w->bodies[u].active && w->bodies[u].unbounded) bp_test_pair(&ctx, u);
                }
            } else {
                for (rmj_u32 u = 0U; u < unb_fill; ++u) {
                    bp_test_pair(&ctx, unb_ids[u]);
                }
            }
        }
        if (q_heap) {
            rmj_free_aligned(w->alloc, q_state, (rmj_usize)w->max_bodies, RMJ_ALLOC_SCRATCH, RMJ_MEM_PHYSICS);
            rmj_free_aligned(w->alloc, q_buf, sizeof(rmj_u32) * (rmj_usize)w->max_bodies, RMJ_ALLOC_SCRATCH, RMJ_MEM_PHYSICS);
        }
    } else {
        /* Extreme OOM fallback: direct loop */
        for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
            const rmj_phys_body* a = &w->bodies[i];
            if (!a->active || a->type != RMJ_PHYS_BODY_DYNAMIC || a->sleeping) continue;
            ctx.i = i;
            if (!rmj_dbvt_query_aabb_ex(&w->dynamic_bvh, a->world_aabb, bp_dbvt_visit, &ctx)) {
                w->overflow_bvh++;
            }
            if (!rmj_dbvt_query_aabb_ex(&w->static_bvh, a->world_aabb, bp_dbvt_visit, &ctx)) {
                w->overflow_bvh++;
            }
            if (unb_scan_fallback) {
                for (rmj_u32 u = 0U; u < w->max_bodies; ++u) {
                    if (w->bodies[u].active && w->bodies[u].unbounded) bp_test_pair(&ctx, u);
                }
            } else {
                for (rmj_u32 u = 0U; u < unb_fill; ++u) {
                    bp_test_pair(&ctx, unb_ids[u]);
                }
            }
        }
    }
    if (unb_heap) {
        rmj_free_aligned(w->alloc, unb_ids, sizeof(rmj_u32) * (rmj_usize)unb_cnt,
                         RMJ_ALLOC_SCRATCH, RMJ_MEM_PHYSICS);
    }
    rmj_u32 next_pair_count = ctx.next_pair_count;
    rmj_u32 bp_pairs = ctx.bp_pairs;

    for (rmj_u32 p = 0U; p < w->prev_pair_count; ++p) {
        if (!w->prev_pairs[p].seen) {
            const rmj_phys_body* pa = get_body_const(w, w->prev_pairs[p].pair_id.a);
            const rmj_phys_body* pb = get_body_const(w, w->prev_pairs[p].pair_id.b);
            bool still_sleeping_pair = false;
            if (pa && pb && layers_collide(pa, pb)) {
                bool a_asleep_or_static = (pa->type != RMJ_PHYS_BODY_DYNAMIC || pa->sleeping);
                bool b_asleep_or_static = (pb->type != RMJ_PHYS_BODY_DYNAMIC || pb->sleeping);
                if (a_asleep_or_static && b_asleep_or_static) {
                    if (pa->unbounded || pb->unbounded || rmj_aabb_intersects(pa->world_aabb, pb->world_aabb)) {
                        still_sleeping_pair = true;
                    }
                }
            }
            if (still_sleeping_pair) {
                if (ensure_pair_capacity(w, next_pair_count + 1U)) {
                    w->next_pairs[next_pair_count++] = w->prev_pairs[p];
                } else {
                    w->overflow_pairs++;
                }
                continue;
            }
            rmj_phys_contact_event ev;
            memset(&ev, 0, sizeof(ev));
            ev.body_a = w->prev_pairs[p].pair_id.a;
            ev.body_b = w->prev_pairs[p].pair_id.b;
            ev.entity_a = w->prev_pairs[p].entity_a;
            ev.entity_b = w->prev_pairs[p].entity_b;
            ev.phase = RMJ_PHYS_CONTACT_EXIT;
            ev.is_trigger = w->prev_pairs[p].is_trigger;
            (void)push_event(w, &ev);
        }
    }

    rmj_phys_pair_prev* tmp = w->prev_pairs;
    w->prev_pairs = w->next_pairs;
    w->next_pairs = tmp;
    w->prev_pair_count = next_pair_count;
    rebuild_prev_pair_hash(w);
    w->stats.broadphase_pairs = bp_pairs;
    w->stats.active_contacts = w->contact_count;
}

static rmj_f32 effective_mass_along(const rmj_phys_body* a, const rmj_phys_body* b,
                                    rmj_vec3 ra, rmj_vec3 rb, rmj_vec3 dir) {
    rmj_vec3 raxd = rmj_v3_cross(ra, dir);
    rmj_vec3 rbxd = rmj_v3_cross(rb, dir);
    rmj_f32 ang_a = rmj_v3_dot(rmj_v3_cross(apply_inv_inertia_world(a, raxd), ra), dir);
    rmj_f32 ang_b = rmj_v3_dot(rmj_v3_cross(apply_inv_inertia_world(b, rbxd), rb), dir);
    rmj_f32 denom = a->inv_mass + b->inv_mass + ang_a + ang_b;
    return (denom > 1e-8f) ? (1.0f / denom) : 0.0f;
}

static void apply_pair_impulse(rmj_phys_body* a, rmj_phys_body* b, rmj_vec3 ra, rmj_vec3 rb, rmj_vec3 imp) {
    if (a->type == RMJ_PHYS_BODY_DYNAMIC) {
        a->linear_vel = rmj_v3_add(a->linear_vel, rmj_v3_scale(imp, a->inv_mass));
        a->angular_vel = rmj_v3_add(a->angular_vel, apply_inv_inertia_world(a, rmj_v3_cross(ra, imp)));
    }
    if (b->type == RMJ_PHYS_BODY_DYNAMIC) {
        b->linear_vel = rmj_v3_sub(b->linear_vel, rmj_v3_scale(imp, b->inv_mass));
        b->angular_vel = rmj_v3_sub(b->angular_vel, apply_inv_inertia_world(b, rmj_v3_cross(rb, imp)));
    }
}

static void push_destruction_event(rmj_physics_world* w, const rmj_phys_destruction_event* ev) {
    if (w->destruct_count >= w->destruct_cap) {
        if (!rmj_result_is_ok(grow_array(w->alloc, (void**)&w->destruct_events, &w->destruct_cap,
                                         sizeof(rmj_phys_destruction_event),
                                         _Alignof(rmj_phys_destruction_event),
                                         w->destruct_count + 1U))) {
            w->overflow_destruct++;
            return;
        }
    }
    w->destruct_events[w->destruct_count++] = *ev;
}

static rmj_f32 effective_angular_mass(const rmj_phys_body* a, const rmj_phys_body* b, rmj_vec3 axis) {
    rmj_f32 ang_a = (a->type == RMJ_PHYS_BODY_DYNAMIC && !a->lock_rotation)
        ? rmj_v3_dot(apply_inv_inertia_world(a, axis), axis) : 0.0f;
    rmj_f32 ang_b = (b->type == RMJ_PHYS_BODY_DYNAMIC && !b->lock_rotation)
        ? rmj_v3_dot(apply_inv_inertia_world(b, axis), axis) : 0.0f;
    rmj_f32 denom = ang_a + ang_b;
    return (denom > 1e-8f) ? (1.0f / denom) : 0.0f;
}

static void apply_pair_angular_impulse(rmj_phys_body* a, rmj_phys_body* b, rmj_vec3 ang_imp) {
    if (a->type == RMJ_PHYS_BODY_DYNAMIC && !a->lock_rotation) {
        a->angular_vel = rmj_v3_add(a->angular_vel, apply_inv_inertia_world(a, ang_imp));
    }
    if (b->type == RMJ_PHYS_BODY_DYNAMIC && !b->lock_rotation) {
        b->angular_vel = rmj_v3_sub(b->angular_vel, apply_inv_inertia_world(b, ang_imp));
    }
}

static rmj_quat quat_from_two_unit_vecs(rmj_vec3 from, rmj_vec3 to) {
    rmj_f32 d = rmj_v3_dot(from, to);
    if (d >= 0.999999f) return rmj_quat_id();
    if (d <= -0.999999f) {
        rmj_vec3 ortho = (fabsf(from.x) < 0.9f) ? rmj_v3(1.0f, 0.0f, 0.0f) : rmj_v3(0.0f, 1.0f, 0.0f);
        rmj_vec3 axis = rmj_v3_norm_fallback(rmj_v3_cross(from, ortho), rmj_v3(0.0f, 0.0f, 1.0f));
        return (rmj_quat){ axis.x, axis.y, axis.z, 0.0f };
    }
    rmj_vec3 c = rmj_v3_cross(from, to);
    return rmj_quat_norm((rmj_quat){ c.x, c.y, c.z, 1.0f + d });
}

static bool solve_sym2x2_double(rmj_f64 a00, rmj_f64 a01, rmj_f64 a11,
                                rmj_f64 b0, rmj_f64 b1,
                                rmj_f64* out_x0, rmj_f64* out_x1) {
    rmj_f64 det = a00 * a11 - a01 * a01;
    if (!isfinite(det) || fabs(det) <= 1e-18) return false;
    rmj_f64 inv = 1.0 / det;
    *out_x0 = (a11 * b0 - a01 * b1) * inv;
    *out_x1 = (a00 * b1 - a01 * b0) * inv;
    return isfinite(*out_x0) && isfinite(*out_x1);
}

static bool solve_sym3x3_double(rmj_f64 m[3][3], const rmj_f64 b[3], rmj_f64 x[3]) {
    rmj_f64 c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
    rmj_f64 c01 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
    rmj_f64 c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
    rmj_f64 det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
    if (!isfinite(det) || fabs(det) <= 1e-24) return false;
    rmj_f64 c11 = m[0][0] * m[2][2] - m[0][2] * m[2][0];
    rmj_f64 c12 = m[0][1] * m[2][0] - m[0][0] * m[2][1];
    rmj_f64 c22 = m[0][0] * m[1][1] - m[0][1] * m[1][0];
    rmj_f64 inv = 1.0 / det;
    x[0] = (c00 * b[0] + c01 * b[1] + c02 * b[2]) * inv;
    x[1] = (c01 * b[0] + c11 * b[1] + c12 * b[2]) * inv;
    x[2] = (c02 * b[0] + c12 * b[1] + c22 * b[2]) * inv;
    return isfinite(x[0]) && isfinite(x[1]) && isfinite(x[2]);
}

static void build_point_lock_mass_3x3(const rmj_phys_body* a, const rmj_phys_body* b,
                                      rmj_vec3 ra, rmj_vec3 rb, rmj_f64 reg, rmj_f64 out_m[3][3]) {
    static const rmj_vec3 k_axes[3] = {
        { 1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f }
    };
    rmj_f64 inv_m = (rmj_f64)a->inv_mass + (rmj_f64)b->inv_mass;
    for (int col = 0; col < 3; ++col) {
        rmj_vec3 e = k_axes[col];
        rmj_vec3 ang_a = rmj_v3_cross(apply_inv_inertia_world(a, rmj_v3_cross(ra, e)), ra);
        rmj_vec3 ang_b = rmj_v3_cross(apply_inv_inertia_world(b, rmj_v3_cross(rb, e)), rb);
        out_m[0][col] = (rmj_f64)ang_a.x + (rmj_f64)ang_b.x;
        out_m[1][col] = (rmj_f64)ang_a.y + (rmj_f64)ang_b.y;
        out_m[2][col] = (rmj_f64)ang_a.z + (rmj_f64)ang_b.z;
        out_m[col][col] += inv_m + reg;
    }
    /* Symmetrize minor float rounding from quaternion-rotated inertia */
    out_m[0][1] = out_m[1][0] = 0.5 * (out_m[0][1] + out_m[1][0]);
    out_m[0][2] = out_m[2][0] = 0.5 * (out_m[0][2] + out_m[2][0]);
    out_m[1][2] = out_m[2][1] = 0.5 * (out_m[1][2] + out_m[2][1]);
}

static void build_angular_mass_3x3(const rmj_phys_body* a, const rmj_phys_body* b,
                                   rmj_f64 reg, rmj_f64 out_m[3][3]) {
    static const rmj_vec3 k_axes[3] = {
        { 1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f }
    };
    for (int col = 0; col < 3; ++col) {
        rmj_vec3 ia = apply_inv_inertia_world(a, k_axes[col]);
        rmj_vec3 ib = apply_inv_inertia_world(b, k_axes[col]);
        out_m[0][col] = (rmj_f64)ia.x + (rmj_f64)ib.x;
        out_m[1][col] = (rmj_f64)ia.y + (rmj_f64)ib.y;
        out_m[2][col] = (rmj_f64)ia.z + (rmj_f64)ib.z;
        out_m[col][col] += reg;
    }
    out_m[0][1] = out_m[1][0] = 0.5 * (out_m[0][1] + out_m[1][0]);
    out_m[0][2] = out_m[2][0] = 0.5 * (out_m[0][2] + out_m[2][0]);
    out_m[1][2] = out_m[2][1] = 0.5 * (out_m[1][2] + out_m[2][1]);
}

static inline rmj_f32 joint_bias_clamp(const rmj_phys_joint* j) {
    return (j->max_bias_vel > 0.0f) ? j->max_bias_vel : 10.0f;
}

static void solve_joint_point_lock(rmj_phys_joint* j, rmj_phys_body* a, rmj_phys_body* b,
                                   rmj_vec3 ra, rmj_vec3 rb, rmj_vec3 diff, rmj_f32 dt) {
    bool is_xpbd = (j->compliance > 0.0f);
    rmj_f64 alpha = is_xpbd ? ((rmj_f64)j->compliance / ((rmj_f64)dt * (rmj_f64)dt)) : 0.0;
    rmj_f64 kmat[3][3];
    build_point_lock_mass_3x3(a, b, ra, rb, alpha + 1e-12, kmat);

    rmj_vec3 va = rmj_v3_add(a->linear_vel, rmj_v3_cross(a->angular_vel, ra));
    rmj_vec3 vb = rmj_v3_add(b->linear_vel, rmj_v3_cross(b->angular_vel, rb));
    rmj_vec3 rv = rmj_v3_sub(va, vb);
    rmj_f32 bc = joint_bias_clamp(j);
    rmj_f32 erp = is_xpbd ? (1.0f / dt) : fminf(j->stiffness / dt, j->stiffness * 60.0f);
    rmj_f64 bx = is_xpbd ? ((rmj_f64)erp * (rmj_f64)diff.x) : (rmj_f64)clampf(erp * diff.x, -bc, bc);
    rmj_f64 by = is_xpbd ? ((rmj_f64)erp * (rmj_f64)diff.y) : (rmj_f64)clampf(erp * diff.y, -bc, bc);
    rmj_f64 bz = is_xpbd ? ((rmj_f64)erp * (rmj_f64)diff.z) : (rmj_f64)clampf(erp * diff.z, -bc, bc);
    rmj_f64 rhs[3] = {
        -((rmj_f64)rv.x + bx + alpha * (rmj_f64)j->lambda_lin.x),
        -((rmj_f64)rv.y + by + alpha * (rmj_f64)j->lambda_lin.y),
        -((rmj_f64)rv.z + bz + alpha * (rmj_f64)j->lambda_lin.z)
    };
    rmj_f64 dj[3];
    if (!solve_sym3x3_double(kmat, rhs, dj)) return;
    rmj_vec3 imp = rmj_v3((rmj_f32)dj[0], (rmj_f32)dj[1], (rmj_f32)dj[2]);
    j->lambda_lin = rmj_v3_add(j->lambda_lin, imp);
    apply_pair_impulse(a, b, ra, rb, imp);
}

static void solve_joint_hinge_align_2x2(rmj_phys_joint* j, rmj_phys_body* a, rmj_phys_body* b,
                                        rmj_vec3 t0, rmj_vec3 t1, rmj_vec3 align_err, rmj_f32 dt) {
    bool is_xpbd = (j->compliance > 0.0f);
    rmj_f64 alpha = is_xpbd ? ((rmj_f64)j->compliance / ((rmj_f64)dt * (rmj_f64)dt)) : 0.0;
    rmj_vec3 ia0 = apply_inv_inertia_world(a, t0);
    rmj_vec3 ib0 = apply_inv_inertia_world(b, t0);
    rmj_vec3 s0 = rmj_v3_add(ia0, ib0);
    rmj_vec3 ia1 = apply_inv_inertia_world(a, t1);
    rmj_vec3 ib1 = apply_inv_inertia_world(b, t1);
    rmj_vec3 s1 = rmj_v3_add(ia1, ib1);

    rmj_f64 a00 = (rmj_f64)rmj_v3_dot(t0, s0) + alpha + 1e-12;
    rmj_f64 a11 = (rmj_f64)rmj_v3_dot(t1, s1) + alpha + 1e-12;
    rmj_f64 a01 = 0.5 * ((rmj_f64)rmj_v3_dot(t0, s1) + (rmj_f64)rmj_v3_dot(t1, s0));

    rmj_vec3 rw = rmj_v3_sub(a->angular_vel, b->angular_vel);
    rmj_f32 bc = joint_bias_clamp(j);
    rmj_f32 erp = is_xpbd ? (1.0f / dt) : fminf(j->stiffness / dt, j->stiffness * 60.0f);
    rmj_f32 e0 = rmj_v3_dot(align_err, t0);
    rmj_f32 e1 = rmj_v3_dot(align_err, t1);
    rmj_f64 b0 = is_xpbd ? ((rmj_f64)erp * (rmj_f64)e0) : (rmj_f64)clampf(erp * e0, -bc, bc);
    rmj_f64 b1 = is_xpbd ? ((rmj_f64)erp * (rmj_f64)e1) : (rmj_f64)clampf(erp * e1, -bc, bc);
    rmj_f64 rhs0 = -((rmj_f64)rmj_v3_dot(rw, t0) + b0 + alpha * (rmj_f64)rmj_v3_dot(j->lambda_ang_align, t0));
    rmj_f64 rhs1 = -((rmj_f64)rmj_v3_dot(rw, t1) + b1 + alpha * (rmj_f64)rmj_v3_dot(j->lambda_ang_align, t1));
    rmj_f64 dj0 = 0.0, dj1 = 0.0;
    if (!solve_sym2x2_double(a00, a01, a11, rhs0, rhs1, &dj0, &dj1)) return;
    rmj_vec3 imp = rmj_v3_add(rmj_v3_scale(t0, (rmj_f32)dj0), rmj_v3_scale(t1, (rmj_f32)dj1));
    j->lambda_ang_align = rmj_v3_add(j->lambda_ang_align, imp);
    j->lambda_ang = rmj_v3_add(j->lambda_ang, imp);
    apply_pair_angular_impulse(a, b, imp);
}

static void solve_joint_fixed_angular_3x3(rmj_phys_joint* j, rmj_phys_body* a, rmj_phys_body* b,
                                          rmj_vec3 err_vec, rmj_f32 dt) {
    bool is_xpbd = (j->compliance > 0.0f);
    rmj_f64 alpha = is_xpbd ? ((rmj_f64)j->compliance / ((rmj_f64)dt * (rmj_f64)dt)) : 0.0;
    rmj_f64 kmat[3][3];
    build_angular_mass_3x3(a, b, alpha + 1e-12, kmat);

    rmj_vec3 rw = rmj_v3_sub(a->angular_vel, b->angular_vel);
    rmj_f32 bc = joint_bias_clamp(j);
    rmj_f32 erp = is_xpbd ? (1.0f / dt) : fminf(j->stiffness / dt, j->stiffness * 60.0f);
    rmj_f64 bx = is_xpbd ? ((rmj_f64)erp * (rmj_f64)err_vec.x) : (rmj_f64)clampf(erp * err_vec.x, -bc, bc);
    rmj_f64 by = is_xpbd ? ((rmj_f64)erp * (rmj_f64)err_vec.y) : (rmj_f64)clampf(erp * err_vec.y, -bc, bc);
    rmj_f64 bz = is_xpbd ? ((rmj_f64)erp * (rmj_f64)err_vec.z) : (rmj_f64)clampf(erp * err_vec.z, -bc, bc);
    rmj_f64 rhs[3] = {
        -((rmj_f64)rw.x + bx + alpha * (rmj_f64)j->lambda_ang_fixed.x),
        -((rmj_f64)rw.y + by + alpha * (rmj_f64)j->lambda_ang_fixed.y),
        -((rmj_f64)rw.z + bz + alpha * (rmj_f64)j->lambda_ang_fixed.z)
    };
    rmj_f64 dj[3];
    if (!solve_sym3x3_double(kmat, rhs, dj)) return;
    rmj_vec3 imp = rmj_v3((rmj_f32)dj[0], (rmj_f32)dj[1], (rmj_f32)dj[2]);
    j->lambda_ang_fixed = rmj_v3_add(j->lambda_ang_fixed, imp);
    j->lambda_ang = rmj_v3_add(j->lambda_ang, imp);
    apply_pair_angular_impulse(a, b, imp);
}

static void solve_single_joint(rmj_phys_joint* j, rmj_phys_body* a, rmj_phys_body* b,
                               rmj_f32 dt, bool reset_limit_flags) {
    if (reset_limit_flags) {
        j->last_limit_min_active = false;
        j->last_limit_max_active = false;
        j->last_swing_active = false;
        j->last_twist_min_active = false;
        j->last_twist_max_active = false;
    }
    rmj_vec3 ra = rmj_quat_rotate_v3(a->rotation, j->local_anchor_a);
    rmj_vec3 rb = rmj_quat_rotate_v3(b->rotation, j->local_anchor_b);
    rmj_vec3 pa = rmj_v3_add(a->position, ra);
    rmj_vec3 pb = rmj_v3_add(b->position, rb);
    rmj_vec3 diff = rmj_v3_sub(pa, pb);
    rmj_f32 bc = joint_bias_clamp(j);

    if (j->type == RMJ_PHYS_JOINT_DISTANCE) {
        rmj_f32 dist = rmj_v3_len(diff);
        rmj_vec3 axis;
        if (dist < 1e-6f) {
            if (j->distance <= 1e-6f) { j->last_pos_error = 0.0f; return; }
            axis = rmj_v3_norm_fallback(rmj_quat_rotate_v3(a->rotation, j->local_axis_a), rmj_v3(0.0f, 1.0f, 0.0f));
        } else {
            axis = rmj_v3_scale(diff, 1.0f / dist);
        }
        rmj_f32 err = dist - j->distance;
        j->last_pos_error = fabsf(err);
        bool is_xpbd = (j->compliance > 0.0f);
        rmj_f64 alpha = is_xpbd ? ((rmj_f64)j->compliance / ((rmj_f64)dt * (rmj_f64)dt)) : 0.0;
        rmj_f32 k_inv = effective_mass_along(a, b, ra, rb, axis);
        if (k_inv <= 0.0f) return;
        rmj_f64 denom = (1.0 / (rmj_f64)k_inv) + alpha;
        if (denom <= 1e-12) return;
        rmj_vec3 va = rmj_v3_add(a->linear_vel, rmj_v3_cross(a->angular_vel, ra));
        rmj_vec3 vb = rmj_v3_add(b->linear_vel, rmj_v3_cross(b->angular_vel, rb));
        rmj_f32 jv = rmj_v3_dot(rmj_v3_sub(va, vb), axis);
        rmj_f32 erp = is_xpbd ? (1.0f / dt) : fminf(j->stiffness / dt, j->stiffness * 60.0f);
        rmj_f64 bias = is_xpbd ? ((rmj_f64)err / (rmj_f64)dt) : (rmj_f64)clampf(erp * err, -bc, bc);
        rmj_f32 dj = (rmj_f32)(-((rmj_f64)jv + bias + alpha * (rmj_f64)j->lambda_dist) / denom);
        j->lambda_dist += dj;
        j->lambda_lin = rmj_v3_add(j->lambda_lin, rmj_v3_scale(axis, dj));
        apply_pair_impulse(a, b, ra, rb, rmj_v3_scale(axis, dj));
        return;
    }

    j->last_pos_error = rmj_v3_len(diff);
    /* Coupled 3x3 block solver for 3-DOF point coincidence */
    solve_joint_point_lock(j, a, b, ra, rb, diff, dt);

    if (j->type == RMJ_PHYS_JOINT_BALL_SOCKET) {
        return;
    }

    if (j->type == RMJ_PHYS_JOINT_HINGE) {
        rmj_vec3 wa = rmj_v3_norm_fallback(rmj_quat_rotate_v3(a->rotation, j->local_axis_a), rmj_v3(0.0f, 1.0f, 0.0f));
        rmj_vec3 wb = rmj_v3_norm_fallback(rmj_quat_rotate_v3(b->rotation, j->local_axis_b), wa);
        rmj_vec3 t0, t1;
        build_tangent_basis(wa, &t0, &t1);
        rmj_vec3 align_err = rmj_v3_cross(wb, wa);
        rmj_f32 dot_ab = rmj_v3_dot(wa, wb);
        if (dot_ab < -0.999f && rmj_v3_len_sq(align_err) < 1e-4f) {
            rmj_vec3 p_ax = rmj_v3_sub(j->prev_swing_axis, rmj_v3_scale(wa, rmj_v3_dot(j->prev_swing_axis, wa)));
            align_err = rmj_v3_norm_fallback(p_ax, t0);
        } else if (rmj_v3_len_sq(align_err) > 1e-4f) {
            j->prev_swing_axis = rmj_v3_norm(align_err);
        }
        solve_joint_hinge_align_2x2(j, a, b, t0, t1, align_err, dt);

        /* Compute signed hinge angle in [-pi..pi] around wa */
        rmj_vec3 ref_a = rmj_quat_rotate_v3(a->rotation, j->local_ref_a);
        ref_a = rmj_v3_norm_fallback(rmj_v3_sub(ref_a, rmj_v3_scale(wa, rmj_v3_dot(ref_a, wa))), t0);
        rmj_vec3 ref_b = rmj_quat_rotate_v3(b->rotation, j->local_ref_b);
        ref_b = rmj_v3_norm_fallback(rmj_v3_sub(ref_b, rmj_v3_scale(wa, rmj_v3_dot(ref_b, wa))), ref_a);
        rmj_f32 angle = atan2f(rmj_v3_dot(rmj_v3_cross(ref_a, ref_b), wa),
                               clampf(rmj_v3_dot(ref_a, ref_b), -1.0f, 1.0f));
        j->cur_angle_rad = angle;

        /* Angular motor around hinge pin wa */
        if (j->enable_motor && j->max_motor_torque > 0.0f) {
            rmj_f32 k = effective_angular_mass(a, b, wa);
            if (k > 0.0f) {
                rmj_f32 rel_w = rmj_v3_dot(rmj_v3_sub(a->angular_vel, b->angular_vel), wa);
                rmj_f32 dj = -(rel_w + j->motor_target_vel) * k;
                rmj_f32 max_imp = j->max_motor_torque * dt;
                rmj_f32 old_l = j->lambda_motor;
                rmj_f32 new_l = clampf(old_l + dj, -max_imp, max_imp);
                dj = new_l - old_l;
                j->lambda_motor = new_l;
                if (dj != 0.0f) {
                    j->lambda_ang = rmj_v3_add(j->lambda_ang, rmj_v3_scale(wa, dj));
                    apply_pair_angular_impulse(a, b, rmj_v3_scale(wa, dj));
                }
            }
        }

        /* Angular limits [min_angle_rad, max_angle_rad] with shortest-arc wrap check */
        if (j->enable_limits) {
            rmj_f32 k = effective_angular_mass(a, b, wa);
            if (k > 0.0f) {
                rmj_f32 mid = 0.5f * (j->min_angle_rad + j->max_angle_rad);
                rmj_f32 rel_a = angle - mid;
                while (rel_a > RMJ_PI) rel_a -= 2.0f * RMJ_PI;
                while (rel_a < -RMJ_PI) rel_a += 2.0f * RMJ_PI;
                rmj_f32 unwrapped = mid + rel_a;
                if (unwrapped < j->min_angle_rad) {
                    j->last_limit_min_active = true;
                    rmj_f32 err = j->min_angle_rad - unwrapped;
                    rmj_f32 rel_w = rmj_v3_dot(rmj_v3_sub(a->angular_vel, b->angular_vel), wa);
                    rmj_f32 bias = clampf((j->stiffness / dt) * err, 0.0f, bc);
                    rmj_f32 dj = -(rel_w + bias) * k;
                    rmj_f32 old_l = j->lambda_limit_min;
                    rmj_f32 new_l = old_l + dj;
                    if (new_l > 0.0f) new_l = 0.0f;
                    dj = new_l - old_l;
                    j->lambda_limit_min = new_l;
                    if (dj != 0.0f) {
                        j->lambda_ang = rmj_v3_add(j->lambda_ang, rmj_v3_scale(wa, dj));
                        apply_pair_angular_impulse(a, b, rmj_v3_scale(wa, dj));
                    }
                } else if (unwrapped > j->max_angle_rad) {
                    j->last_limit_max_active = true;
                    rmj_f32 err = j->max_angle_rad - unwrapped;
                    rmj_f32 rel_w = rmj_v3_dot(rmj_v3_sub(a->angular_vel, b->angular_vel), wa);
                    rmj_f32 bias = clampf((j->stiffness / dt) * err, -bc, 0.0f);
                    rmj_f32 dj = -(rel_w + bias) * k;
                    rmj_f32 old_l = j->lambda_limit_max;
                    rmj_f32 new_l = old_l + dj;
                    if (new_l < 0.0f) new_l = 0.0f;
                    dj = new_l - old_l;
                    j->lambda_limit_max = new_l;
                    if (dj != 0.0f) {
                        j->lambda_ang = rmj_v3_add(j->lambda_ang, rmj_v3_scale(wa, dj));
                        apply_pair_angular_impulse(a, b, rmj_v3_scale(wa, dj));
                    }
                }
            }
        }
        return;
    }

    if (j->type == RMJ_PHYS_JOINT_CONE_TWIST) {
        rmj_vec3 wa = rmj_v3_norm_fallback(rmj_quat_rotate_v3(a->rotation, j->local_axis_a), rmj_v3(0.0f, 1.0f, 0.0f));
        rmj_vec3 wb = rmj_v3_norm_fallback(rmj_quat_rotate_v3(b->rotation, j->local_axis_b), wa);
        rmj_f32 cos_s = clampf(rmj_v3_dot(wa, wb), -1.0f, 1.0f);
        rmj_f32 swing_ang = acosf(cos_s);
        j->cur_angle_rad = swing_ang;

        /* Singularity-stabilized swing axis near 180-deg antiparallel inversion */
        rmj_vec3 t0, t1;
        build_tangent_basis(wa, &t0, &t1);
        rmj_vec3 c_vec = rmj_v3_cross(wa, wb);
        rmj_f32 c_len = rmj_v3_len(c_vec);
        rmj_vec3 s_axis;
        bool axis_flipped = false;
        if (c_len >= 1e-3f) {
            s_axis = rmj_v3_scale(c_vec, 1.0f / c_len);
            if (cos_s < -0.95f && rmj_v3_dot(s_axis, j->prev_swing_axis) < 0.0f) {
                s_axis = rmj_v3_neg(s_axis);
                axis_flipped = true;
            }
            if (c_len >= 1e-2f) j->prev_swing_axis = s_axis;
        } else if (cos_s < 0.0f) {
            rmj_vec3 p_ax = rmj_v3_sub(j->prev_swing_axis, rmj_v3_scale(wa, rmj_v3_dot(j->prev_swing_axis, wa)));
            s_axis = rmj_v3_norm_fallback(p_ax, t0);
        } else {
            s_axis = rmj_v3_norm_fallback(j->prev_swing_axis, t0);
        }

        /* Continuous swing-twist decomposition across 180-deg poles */
        rmj_quat q_swing = (cos_s < -0.985f)
            ? rmj_quat_from_axis_angle(s_axis, axis_flipped ? (RMJ_TAU - swing_ang) : swing_ang)
            : quat_from_two_unit_vecs(wa, wb);
        rmj_vec3 ref_a_swung = rmj_quat_rotate_v3(q_swing, rmj_quat_rotate_v3(a->rotation, j->local_ref_a));
        ref_a_swung = rmj_v3_norm_fallback(rmj_v3_sub(ref_a_swung, rmj_v3_scale(wb, rmj_v3_dot(ref_a_swung, wb))),
                                           rmj_v3(1.0f, 0.0f, 0.0f));
        rmj_vec3 ref_b = rmj_quat_rotate_v3(b->rotation, j->local_ref_b);
        ref_b = rmj_v3_norm_fallback(rmj_v3_sub(ref_b, rmj_v3_scale(wb, rmj_v3_dot(ref_b, wb))), ref_a_swung);
        rmj_f32 twist_ang = atan2f(rmj_v3_dot(rmj_v3_cross(ref_a_swung, ref_b), wb),
                                   clampf(rmj_v3_dot(ref_a_swung, ref_b), -1.0f, 1.0f));
        j->cur_twist_rad = twist_ang;

        if (j->enable_limits) {
            if (j->swing_limit_rad >= 0.0f && swing_ang > j->swing_limit_rad) {
                j->last_swing_active = true;
                /* Use raw cross axis direction for positive swing restore when non-degenerate */
                rmj_vec3 limit_axis = (c_len >= 1e-3f) ? rmj_v3_scale(c_vec, 1.0f / c_len) : s_axis;
                rmj_f32 k = effective_angular_mass(a, b, limit_axis);
                if (k > 0.0f) {
                    rmj_f32 err = j->swing_limit_rad - swing_ang;
                    rmj_f32 rel_w = rmj_v3_dot(rmj_v3_sub(a->angular_vel, b->angular_vel), limit_axis);
                    rmj_f32 bias = clampf((j->stiffness / dt) * err, -bc, 0.0f);
                    rmj_f32 dj = -(rel_w + bias) * k;
                    rmj_f32 old_l = j->lambda_swing;
                    rmj_f32 new_l = old_l + dj;
                    if (new_l < 0.0f) new_l = 0.0f;
                    dj = new_l - old_l;
                    j->lambda_swing = new_l;
                    if (dj != 0.0f) {
                        j->lambda_ang = rmj_v3_add(j->lambda_ang, rmj_v3_scale(limit_axis, dj));
                        apply_pair_angular_impulse(a, b, rmj_v3_scale(limit_axis, dj));
                    }
                }
            }
            if (j->twist_limit_rad >= 0.0f && fabsf(twist_ang) > j->twist_limit_rad) {
                rmj_f32 k = effective_angular_mass(a, b, wb);
                if (k > 0.0f) {
                    rmj_f32 rel_w = rmj_v3_dot(rmj_v3_sub(a->angular_vel, b->angular_vel), wb);
                    if (twist_ang < -j->twist_limit_rad) {
                        j->last_twist_min_active = true;
                        rmj_f32 err = -j->twist_limit_rad - twist_ang;
                        rmj_f32 bias = clampf((j->stiffness / dt) * err, 0.0f, bc);
                        rmj_f32 dj = -(rel_w + bias) * k;
                        rmj_f32 old_l = j->lambda_twist_min;
                        rmj_f32 new_l = old_l + dj;
                        if (new_l > 0.0f) new_l = 0.0f;
                        dj = new_l - old_l;
                        j->lambda_twist_min = new_l;
                        if (dj != 0.0f) {
                            j->lambda_ang = rmj_v3_add(j->lambda_ang, rmj_v3_scale(wb, dj));
                            apply_pair_angular_impulse(a, b, rmj_v3_scale(wb, dj));
                        }
                    } else {
                        j->last_twist_max_active = true;
                        rmj_f32 err = j->twist_limit_rad - twist_ang;
                        rmj_f32 bias = clampf((j->stiffness / dt) * err, -bc, 0.0f);
                        rmj_f32 dj = -(rel_w + bias) * k;
                        rmj_f32 old_l = j->lambda_twist_max;
                        rmj_f32 new_l = old_l + dj;
                        if (new_l < 0.0f) new_l = 0.0f;
                        dj = new_l - old_l;
                        j->lambda_twist_max = new_l;
                        if (dj != 0.0f) {
                            j->lambda_ang = rmj_v3_add(j->lambda_ang, rmj_v3_scale(wb, dj));
                            apply_pair_angular_impulse(a, b, rmj_v3_scale(wb, dj));
                        }
                    }
                }
            }
        }
        return;
    }

    if (j->type == RMJ_PHYS_JOINT_FIXED) {
        rmj_quat q_target = rmj_quat_norm(rmj_quat_mul(a->rotation, j->rel_rot_init));
        rmj_quat q_err = rmj_quat_mul(q_target, rmj_quat_conj(b->rotation));
        if (q_err.w < 0.0f) {
            q_err.x = -q_err.x; q_err.y = -q_err.y; q_err.z = -q_err.z; q_err.w = -q_err.w;
        }
        rmj_vec3 qv = rmj_v3(q_err.x, q_err.y, q_err.z);
        rmj_f32 qv_len = rmj_v3_len(qv);
        rmj_vec3 err_vec = rmj_v3(0.0f, 0.0f, 0.0f);
        if (qv_len > 1e-6f) {
            rmj_f32 ang = 2.0f * atan2f(qv_len, clampf(q_err.w, -1.0f, 1.0f));
            err_vec = rmj_v3_scale(qv, ang / qv_len);
        }
        solve_joint_fixed_angular_3x3(j, a, b, err_vec, dt);
    }
}

static rmj_u32 gather_active_joints(rmj_physics_world* w) {
    rmj_u32 cnt = 0U;
    for (rmj_u32 ji = 0U; ji < w->max_joints; ++ji) {
        if (w->joints[ji].active) cnt++;
    }
    if (cnt == 0U) return 0U;
    if (cnt > w->active_joints_cap) {
        if (!rmj_result_is_ok(grow_array(w->alloc, (void**)&w->active_joints_buf, &w->active_joints_cap,
                                         sizeof(rmj_phys_active_joint_ref), _Alignof(rmj_phys_active_joint_ref),
                                         cnt))) {
            return UINT32_MAX; /* caller falls back to direct scan */
        }
    }
    rmj_u32 fill = 0U;
    for (rmj_u32 ji = 0U; ji < w->max_joints; ++ji) {
        const rmj_phys_joint* j = &w->joints[ji];
        if (!j->active) continue;
        const rmj_phys_body* a = get_body_const(w, j->body_a);
        const rmj_phys_body* b = get_body_const(w, j->body_b);
        if (!a || !b) continue;
        w->active_joints_buf[fill++] = (rmj_phys_active_joint_ref){ ji, a->handle.handle.index, b->handle.handle.index };
    }
    return fill;
}

static void warm_start_joint(rmj_phys_joint* j, rmj_phys_body* a, rmj_phys_body* b, rmj_f32 warm_scale) {
    if (j->disable_warm_start || warm_scale <= 0.0f) {
        clear_joint_warm_state(j);
        j->prev_rot_a = a->rotation;
        return;
    }
    if (!isfinite(j->lambda_dist)) j->lambda_dist = 0.0f;
    if (!v3_finite(j->lambda_lin)) j->lambda_lin = rmj_v3(0.0f, 0.0f, 0.0f);
    if (!v3_finite(j->lambda_ang_align)) j->lambda_ang_align = rmj_v3(0.0f, 0.0f, 0.0f);
    if (!v3_finite(j->lambda_ang_fixed)) j->lambda_ang_fixed = rmj_v3(0.0f, 0.0f, 0.0f);
    if (!isfinite(j->lambda_motor)) j->lambda_motor = 0.0f;
    if (!isfinite(j->lambda_limit_min)) j->lambda_limit_min = 0.0f;
    if (!isfinite(j->lambda_limit_max)) j->lambda_limit_max = 0.0f;
    if (!isfinite(j->lambda_swing)) j->lambda_swing = 0.0f;
    if (!isfinite(j->lambda_twist_min)) j->lambda_twist_min = 0.0f;
    if (!isfinite(j->lambda_twist_max)) j->lambda_twist_max = 0.0f;

    /* Rotate cached world-space joint impulses by body A's frame delta since previous solve */
    if (quat_finite(j->prev_rot_a)) {
        rmj_f32 pqlen = j->prev_rot_a.x * j->prev_rot_a.x + j->prev_rot_a.y * j->prev_rot_a.y +
                        j->prev_rot_a.z * j->prev_rot_a.z + j->prev_rot_a.w * j->prev_rot_a.w;
        if (pqlen > 1e-8f) {
            rmj_quat dq = rmj_quat_mul(a->rotation, rmj_quat_conj(j->prev_rot_a));
            rmj_f32 dql = dq.x * dq.x + dq.y * dq.y + dq.z * dq.z + dq.w * dq.w;
            if (dql > 1e-8f) {
                dq = rmj_quat_norm(dq);
                if (fabsf(dq.w) < 0.9999995f) {
                    j->lambda_lin = rmj_quat_rotate_v3(dq, j->lambda_lin);
                    j->lambda_ang_align = rmj_quat_rotate_v3(dq, j->lambda_ang_align);
                    j->lambda_ang_fixed = rmj_quat_rotate_v3(dq, j->lambda_ang_fixed);
                }
            }
        }
    }

    j->lambda_dist *= warm_scale;
    j->lambda_lin = rmj_v3_scale(j->lambda_lin, warm_scale);
    j->lambda_ang_align = rmj_v3_scale(j->lambda_ang_align, warm_scale);
    j->lambda_ang_fixed = rmj_v3_scale(j->lambda_ang_fixed, warm_scale);
    j->lambda_motor *= warm_scale;
    j->lambda_limit_min = j->last_limit_min_active ? (j->lambda_limit_min * warm_scale) : 0.0f;
    j->lambda_limit_max = j->last_limit_max_active ? (j->lambda_limit_max * warm_scale) : 0.0f;
    j->lambda_swing     = j->last_swing_active     ? (j->lambda_swing * warm_scale)     : 0.0f;
    j->lambda_twist_min = j->last_twist_min_active ? (j->lambda_twist_min * warm_scale) : 0.0f;
    j->lambda_twist_max = j->last_twist_max_active ? (j->lambda_twist_max * warm_scale) : 0.0f;
    j->last_limit_min_active = false;
    j->last_limit_max_active = false;
    j->last_swing_active = false;
    j->last_twist_min_active = false;
    j->last_twist_max_active = false;
    j->lambda_ang = rmj_v3(0.0f, 0.0f, 0.0f);

    if (a->inv_mass + b->inv_mass <= 0.0f) return;

    rmj_vec3 ra = rmj_quat_rotate_v3(a->rotation, j->local_anchor_a);
    rmj_vec3 rb = rmj_quat_rotate_v3(b->rotation, j->local_anchor_b);
    rmj_vec3 diff = rmj_v3_sub(rmj_v3_add(a->position, ra), rmj_v3_add(b->position, rb));

    if (j->type == RMJ_PHYS_JOINT_DISTANCE) {
        rmj_f32 dist = rmj_v3_len(diff);
        if (dist > 1e-6f && fabsf(j->lambda_dist) > 0.0f) {
            rmj_vec3 axis = rmj_v3_scale(diff, 1.0f / dist);
            rmj_vec3 imp = rmj_v3_scale(axis, j->lambda_dist);
            j->lambda_lin = imp;
            apply_pair_impulse(a, b, ra, rb, imp);
        } else {
            j->lambda_dist = 0.0f;
            j->lambda_lin = rmj_v3(0.0f, 0.0f, 0.0f);
        }
        return;
    }

    if (rmj_v3_len_sq(j->lambda_lin) > 0.0f) {
        apply_pair_impulse(a, b, ra, rb, j->lambda_lin);
    }

    rmj_vec3 wa = rmj_v3_norm_fallback(rmj_quat_rotate_v3(a->rotation, j->local_axis_a), rmj_v3(0.0f, 1.0f, 0.0f));
    if (j->type == RMJ_PHYS_JOINT_HINGE) {
        rmj_vec3 w_ang = j->lambda_ang_align;
        rmj_f32 scalar_pin = (j->enable_motor ? j->lambda_motor : 0.0f) + j->lambda_limit_min + j->lambda_limit_max;
        if (!j->enable_motor) j->lambda_motor = 0.0f;
        if (fabsf(scalar_pin) > 0.0f) w_ang = rmj_v3_add(w_ang, rmj_v3_scale(wa, scalar_pin));
        if (rmj_v3_len_sq(w_ang) > 0.0f) {
            j->lambda_ang = w_ang;
            apply_pair_angular_impulse(a, b, w_ang);
        }
    } else if (j->type == RMJ_PHYS_JOINT_CONE_TWIST) {
        rmj_vec3 wb = rmj_v3_norm_fallback(rmj_quat_rotate_v3(b->rotation, j->local_axis_b), wa);
        rmj_vec3 w_ang = rmj_v3(0.0f, 0.0f, 0.0f);
        if (fabsf(j->lambda_swing) > 0.0f) {
            rmj_vec3 c_vec = rmj_v3_cross(wa, wb);
            rmj_f32 c_len = rmj_v3_len(c_vec);
            rmj_vec3 s_ax;
            if (c_len >= 1e-3f) {
                s_ax = rmj_v3_scale(c_vec, 1.0f / c_len);
            } else {
                rmj_vec3 t0, t1;
                build_tangent_basis(wa, &t0, &t1);
                rmj_vec3 p_ax = rmj_v3_sub(j->prev_swing_axis, rmj_v3_scale(wa, rmj_v3_dot(j->prev_swing_axis, wa)));
                s_ax = rmj_v3_norm_fallback(p_ax, t0);
            }
            w_ang = rmj_v3_add(w_ang, rmj_v3_scale(s_ax, j->lambda_swing));
        }
        rmj_f32 tw = j->lambda_twist_min + j->lambda_twist_max;
        if (fabsf(tw) > 0.0f) w_ang = rmj_v3_add(w_ang, rmj_v3_scale(wb, tw));
        if (rmj_v3_len_sq(w_ang) > 0.0f) {
            j->lambda_ang = w_ang;
            apply_pair_angular_impulse(a, b, w_ang);
        }
    } else if (j->type == RMJ_PHYS_JOINT_FIXED) {
        if (rmj_v3_len_sq(j->lambda_ang_fixed) > 0.0f) {
            j->lambda_ang = j->lambda_ang_fixed;
            apply_pair_angular_impulse(a, b, j->lambda_ang_fixed);
        }
    }
}

static void ngs_project_joint(rmj_physics_world* w, rmj_phys_joint* j,
                              rmj_phys_body* a, rmj_u32 idx_a,
                              rmj_phys_body* b, rmj_u32 idx_b,
                              rmj_f32 dt, rmj_u32 ngs_iters, rmj_vec3* disp) {
    rmj_f32 inv_m_sum = a->inv_mass + b->inv_mass;
    if (j->compliance > 0.0f || inv_m_sum <= 0.0f) return;
    rmj_vec3 ra = rmj_quat_rotate_v3(a->rotation, j->local_anchor_a);
    rmj_vec3 rb = rmj_quat_rotate_v3(b->rotation, j->local_anchor_b);
    rmj_vec3 diff = rmj_v3_sub(rmj_v3_add(a->position, ra), rmj_v3_add(b->position, rb));
    const rmj_f32 slop = 0.001f;
    const rmj_f32 factor = 0.75f;
    rmj_f32 max_corr = (j->max_bias_vel > 0.0f) ? (j->max_bias_vel * dt / (rmj_f32)ngs_iters) : 0.8f;

    rmj_vec3 dp;
    if (j->type == RMJ_PHYS_JOINT_DISTANCE) {
        rmj_f32 dist = rmj_v3_len(diff);
        if (dist < 1e-6f) return;
        rmj_f32 err = dist - j->distance;
        if (fabsf(err) <= slop) return;
        rmj_f32 mag = (fabsf(err) - slop) * factor;
        if (mag > max_corr) mag = max_corr;
        if (err < 0.0f) mag = -mag;
        rmj_vec3 axis = rmj_v3_scale(diff, 1.0f / dist);
        dp = rmj_v3_scale(axis, -mag / inv_m_sum);
    } else {
        rmj_f32 err_len = rmj_v3_len(diff);
        if (err_len <= slop) return;
        rmj_f32 corr_mag = (err_len - slop) * factor;
        if (corr_mag > max_corr) corr_mag = max_corr;
        dp = rmj_v3_scale(diff, -(corr_mag / err_len) / inv_m_sum);
    }

    if (a->type == RMJ_PHYS_BODY_DYNAMIC) {
        rmj_vec3 d = rmj_v3_scale(dp, a->inv_mass);
        a->position = rmj_v3_add(a->position, d);
        if (disp) {
            disp[idx_a] = rmj_v3_add(disp[idx_a], d);
        } else {
            a->world_aabb = rmj_phys_compute_body_aabb(a, &a->unbounded);
            body_sync_bvh(w, a, d);
        }
    }
    if (b->type == RMJ_PHYS_BODY_DYNAMIC) {
        rmj_vec3 d = rmj_v3_scale(dp, -b->inv_mass);
        b->position = rmj_v3_add(b->position, d);
        if (disp) {
            disp[idx_b] = rmj_v3_add(disp[idx_b], d);
        } else {
            b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded);
            body_sync_bvh(w, b, d);
        }
    }
}

static bool ensure_island_body_cap(rmj_physics_world* w, rmj_u32 need) {
    if (need <= w->isl_body_cap) return true;
    rmj_u32 old_cap = w->isl_body_cap;
    rmj_u32 new_cap = (old_cap == 0U) ? 256U : old_cap * 2U;
    while (new_cap < need) {
        if (new_cap > UINT32_MAX / 2U) { new_cap = need; break; }
        new_cap *= 2U;
    }
    rmj_usize nu = 0U, nv = 0U;
    if (!rmj_mul_size_checked((rmj_usize)new_cap, sizeof(rmj_u32), &nu) ||
        !rmj_mul_size_checked((rmj_usize)new_cap, sizeof(rmj_vec3), &nv)) {
        return false;
    }
    rmj_u32* p_uf = (rmj_u32*)rmj_alloc_aligned(w->alloc, nu, _Alignof(rmj_u32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    rmj_u32* p_rk = (rmj_u32*)rmj_alloc_aligned(w->alloc, nu, _Alignof(rmj_u32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    rmj_u32* p_id = (rmj_u32*)rmj_alloc_aligned(w->alloc, nu, _Alignof(rmj_u32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    rmj_u32* p_bo = (rmj_u32*)rmj_alloc_aligned(w->alloc, nu, _Alignof(rmj_u32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    rmj_vec3* p_dp = (rmj_vec3*)rmj_alloc_aligned(w->alloc, nv, _Alignof(rmj_vec3), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    if (!p_uf || !p_rk || !p_id || !p_bo || !p_dp) {
        if (p_uf) rmj_free_aligned(w->alloc, p_uf, nu, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
        if (p_rk) rmj_free_aligned(w->alloc, p_rk, nu, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
        if (p_id) rmj_free_aligned(w->alloc, p_id, nu, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
        if (p_bo) rmj_free_aligned(w->alloc, p_bo, nu, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
        if (p_dp) rmj_free_aligned(w->alloc, p_dp, nv, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
        return false;
    }
    if (old_cap > 0U) {
        rmj_usize ou = (rmj_usize)old_cap * sizeof(rmj_u32);
        rmj_usize ov = (rmj_usize)old_cap * sizeof(rmj_vec3);
        rmj_free_aligned(w->alloc, w->uf_parent, ou, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
        rmj_free_aligned(w->alloc, w->uf_rank, ou, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
        rmj_free_aligned(w->alloc, w->isl_id, ou, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
        rmj_free_aligned(w->alloc, w->isl_body_order, ou, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
        rmj_free_aligned(w->alloc, w->isl_disp, ov, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    w->uf_parent = p_uf;
    w->uf_rank = p_rk;
    w->isl_id = p_id;
    w->isl_body_order = p_bo;
    w->isl_disp = p_dp;
    w->isl_body_cap = new_cap;
    return true;
}

static rmj_u32 uf_find(rmj_u32* parent, rmj_u32 x) {
    rmj_u32 r = x;
    while (parent[r] != r) r = parent[r];
    while (parent[x] != r) {
        rmj_u32 nx = parent[x];
        parent[x] = r;
        x = nx;
    }
    return r;
}

static void uf_union(rmj_u32* parent, rmj_u32* rank, rmj_u32 a, rmj_u32 b) {
    rmj_u32 ra = uf_find(parent, a);
    rmj_u32 rb = uf_find(parent, b);
    if (ra == rb) return;
    if (rank[ra] < rank[rb]) {
        parent[ra] = rb;
    } else if (rank[ra] > rank[rb]) {
        parent[rb] = ra;
    } else {
        parent[rb] = ra;
        rank[ra]++;
    }
}

static bool build_islands(rmj_physics_world* w, rmj_u32 jloop, bool use_aj) {
    w->islands_valid = false;
    w->last_island_count = 0U;
    w->last_max_island_size = 0U;

    if (w->max_bodies == 0U) {
        w->islands_valid = true;
        return true;
    }
    if (!ensure_island_body_cap(w, w->max_bodies)) return false;
    if (w->contact_count > 0U &&
        !rmj_result_is_ok(grow_array(w->alloc, (void**)&w->isl_contact_order, &w->isl_contact_cap,
                                     sizeof(rmj_u32), _Alignof(rmj_u32), w->contact_count))) {
        return false;
    }
    if (jloop > 0U &&
        !rmj_result_is_ok(grow_array(w->alloc, (void**)&w->isl_joint_order, &w->isl_joint_cap,
                                     sizeof(rmj_u32), _Alignof(rmj_u32), jloop))) {
        return false;
    }

    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        w->uf_parent[i] = i;
        w->uf_rank[i] = 0U;
        w->isl_id[i] = UINT32_MAX;
    }

    /* Union ONLY awake dynamic bodies; static/kinematic bodies never merge islands */
    for (rmj_u32 ci = 0U; ci < w->contact_count; ++ci) {
        const rmj_phys_contact* c = &w->contacts[ci];
        if (c->is_trigger) continue;
        const rmj_phys_body* a = &w->bodies[c->idx_a];
        const rmj_phys_body* b = &w->bodies[c->idx_b];
        if (a->type == RMJ_PHYS_BODY_DYNAMIC && b->type == RMJ_PHYS_BODY_DYNAMIC) {
            uf_union(w->uf_parent, w->uf_rank, c->idx_a, c->idx_b);
        }
    }
    for (rmj_u32 k = 0U; k < jloop; ++k) {
        const rmj_phys_joint* j = use_aj ? &w->joints[w->active_joints_buf[k].joint_idx] : &w->joints[k];
        if (!j->active) continue;
        rmj_u32 ia = use_aj ? w->active_joints_buf[k].idx_a : j->body_a.handle.index;
        rmj_u32 ib = use_aj ? w->active_joints_buf[k].idx_b : j->body_b.handle.index;
        const rmj_phys_body* a = use_aj ? &w->bodies[ia] : get_body_const(w, j->body_a);
        const rmj_phys_body* b = use_aj ? &w->bodies[ib] : get_body_const(w, j->body_b);
        if (!a || !b) continue;
        if (a->type == RMJ_PHYS_BODY_DYNAMIC && b->type == RMJ_PHYS_BODY_DYNAMIC &&
            (!a->sleeping || !b->sleeping)) {
            uf_union(w->uf_parent, w->uf_rank, ia, ib);
        }
    }

    /* Assign canonical island IDs in ascending body index order */
    rmj_u32 isl_count = 0U;
    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        const rmj_phys_body* b = &w->bodies[i];
        if (!b->active || b->type != RMJ_PHYS_BODY_DYNAMIC || b->sleeping) continue;
        rmj_u32 root = uf_find(w->uf_parent, i);
        if (w->isl_id[root] == UINT32_MAX) {
            w->isl_id[root] = isl_count++;
        }
        w->isl_id[i] = w->isl_id[root];
    }

    if (isl_count == 0U) {
        w->islands_valid = true;
        return true;
    }
    if (!rmj_result_is_ok(grow_array(w->alloc, (void**)&w->islands, &w->isl_cap,
                                     sizeof(rmj_phys_island), _Alignof(rmj_phys_island), isl_count))) {
        return false;
    }
    memset(w->islands, 0, sizeof(rmj_phys_island) * (rmj_usize)isl_count);

    /* Pass 1: count bodies, contacts, and joints per island */
    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        rmj_u32 id = w->isl_id[i];
        if (id != UINT32_MAX) w->islands[id].body_count++;
    }
    for (rmj_u32 ci = 0U; ci < w->contact_count; ++ci) {
        const rmj_phys_contact* c = &w->contacts[ci];
        if (c->is_trigger) continue;
        rmj_u32 id = w->isl_id[c->idx_a];
        if (id == UINT32_MAX) id = w->isl_id[c->idx_b];
        if (id != UINT32_MAX) w->islands[id].contact_count++;
    }
    for (rmj_u32 k = 0U; k < jloop; ++k) {
        const rmj_phys_joint* j = use_aj ? &w->joints[w->active_joints_buf[k].joint_idx] : &w->joints[k];
        if (!j->active) continue;
        rmj_u32 ia = use_aj ? w->active_joints_buf[k].idx_a : j->body_a.handle.index;
        rmj_u32 ib = use_aj ? w->active_joints_buf[k].idx_b : j->body_b.handle.index;
        const rmj_phys_body* a = use_aj ? &w->bodies[ia] : get_body_const(w, j->body_a);
        const rmj_phys_body* b = use_aj ? &w->bodies[ib] : get_body_const(w, j->body_b);
        if (!a || !b) continue;
        rmj_u32 id = w->isl_id[ia];
        if (id == UINT32_MAX) id = w->isl_id[ib];
        if (id != UINT32_MAX) w->islands[id].joint_count++;
    }

    /* Prefix sums; zero counts temporarily to scatter in-place */
    rmj_u32 b_off = 0U, c_off = 0U, j_off = 0U, max_sz = 0U;
    for (rmj_u32 id = 0U; id < isl_count; ++id) {
        rmj_phys_island* isl = &w->islands[id];
        if (isl->body_count > max_sz) max_sz = isl->body_count;
        isl->body_start = b_off;    b_off += isl->body_count;    isl->body_count = 0U;
        isl->contact_start = c_off; c_off += isl->contact_count; isl->contact_count = 0U;
        isl->joint_start = j_off;   j_off += isl->joint_count;   isl->joint_count = 0U;
    }

    /* Pass 2: scatter bodies in canonical ascending index order */
    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        rmj_u32 id = w->isl_id[i];
        if (id != UINT32_MAX) {
            rmj_phys_island* isl = &w->islands[id];
            w->isl_body_order[isl->body_start + isl->body_count++] = i;
        }
    }
    /* Pass 3: scatter non-trigger contacts preserving per-pair contiguity & canonical order */
    for (rmj_u32 ci = 0U; ci < w->contact_count; ++ci) {
        const rmj_phys_contact* c = &w->contacts[ci];
        if (c->is_trigger) continue;
        rmj_u32 id = w->isl_id[c->idx_a];
        if (id == UINT32_MAX) id = w->isl_id[c->idx_b];
        if (id != UINT32_MAX) {
            rmj_phys_island* isl = &w->islands[id];
            w->isl_contact_order[isl->contact_start + isl->contact_count++] = ci;
        }
    }
    /* Pass 4a: scatter static/kinematic-anchored joints FIRST inside each island */
    for (rmj_u32 k = 0U; k < jloop; ++k) {
        const rmj_phys_joint* j = use_aj ? &w->joints[w->active_joints_buf[k].joint_idx] : &w->joints[k];
        if (!j->active) continue;
        rmj_u32 ia = use_aj ? w->active_joints_buf[k].idx_a : j->body_a.handle.index;
        rmj_u32 ib = use_aj ? w->active_joints_buf[k].idx_b : j->body_b.handle.index;
        const rmj_phys_body* a = use_aj ? &w->bodies[ia] : get_body_const(w, j->body_a);
        const rmj_phys_body* b = use_aj ? &w->bodies[ib] : get_body_const(w, j->body_b);
        if (!a || !b) continue;
        if (a->type == RMJ_PHYS_BODY_DYNAMIC && b->type == RMJ_PHYS_BODY_DYNAMIC) continue;
        rmj_u32 id = w->isl_id[ia];
        if (id == UINT32_MAX) id = w->isl_id[ib];
        if (id != UINT32_MAX) {
            rmj_phys_island* isl = &w->islands[id];
            w->isl_joint_order[isl->joint_start + isl->joint_count++] = k;
        }
    }
    /* Pass 4b: scatter dynamic-dynamic joints next */
    for (rmj_u32 k = 0U; k < jloop; ++k) {
        const rmj_phys_joint* j = use_aj ? &w->joints[w->active_joints_buf[k].joint_idx] : &w->joints[k];
        if (!j->active) continue;
        rmj_u32 ia = use_aj ? w->active_joints_buf[k].idx_a : j->body_a.handle.index;
        rmj_u32 ib = use_aj ? w->active_joints_buf[k].idx_b : j->body_b.handle.index;
        const rmj_phys_body* a = use_aj ? &w->bodies[ia] : get_body_const(w, j->body_a);
        const rmj_phys_body* b = use_aj ? &w->bodies[ib] : get_body_const(w, j->body_b);
        if (!a || !b) continue;
        if (a->type != RMJ_PHYS_BODY_DYNAMIC || b->type != RMJ_PHYS_BODY_DYNAMIC) continue;
        rmj_u32 id = w->isl_id[ia];
        if (id == UINT32_MAX) id = w->isl_id[ib];
        if (id != UINT32_MAX) {
            rmj_phys_island* isl = &w->islands[id];
            w->isl_joint_order[isl->joint_start + isl->joint_count++] = k;
        }
    }

    w->last_island_count = isl_count;
    w->last_max_island_size = max_sz;
    w->islands_valid = true;
    return true;
}

typedef struct island_batch_ctx {
    rmj_physics_world* w;
    rmj_f32 dt;
    rmj_f32 warm_scale;
    bool use_aj;
} island_batch_ctx;

static void solve_island_batch(rmj_u32 start, rmj_u32 end, void* user_data, rmj_u32 worker_index) {
    (void)worker_index;
    island_batch_ctx* ctx = (island_batch_ctx*)user_data;
    rmj_physics_world* w = ctx->w;
    rmj_f32 dt = ctx->dt;
    rmj_f32 inv_dt = 1.0f / dt;
    rmj_f32 warm_scale = ctx->warm_scale;
    bool use_aj = ctx->use_aj;

    for (rmj_u32 id = start; id < end; ++id) {
        rmj_phys_island* isl = &w->islands[id];
        const rmj_u32 c_start = isl->contact_start;
        const rmj_u32 c_cnt = isl->contact_count;
        const rmj_u32 j_start = isl->joint_start;
        const rmj_u32 j_cnt = isl->joint_count;

        /* Warm-start joints in this island */
        for (rmj_u32 o = 0U; o < j_cnt; ++o) {
            rmj_u32 k = w->isl_joint_order[j_start + o];
            rmj_phys_joint* j = use_aj ? &w->joints[w->active_joints_buf[k].joint_idx] : &w->joints[k];
            rmj_u32 ia = use_aj ? w->active_joints_buf[k].idx_a : j->body_a.handle.index;
            rmj_u32 ib = use_aj ? w->active_joints_buf[k].idx_b : j->body_b.handle.index;
            warm_start_joint(j, &w->bodies[ia], &w->bodies[ib], warm_scale);
        }

        /* Compute restitution bias & apply contact warm start */
        for (rmj_u32 o = 0U; o < c_cnt; ++o) {
            rmj_phys_contact* c = &w->contacts[w->isl_contact_order[c_start + o]];
            rmj_phys_body* a = &w->bodies[c->idx_a];
            rmj_phys_body* b = &w->bodies[c->idx_b];
            if (a->inv_mass + b->inv_mass <= 0.0f) continue;

            rmj_vec3 ra = rmj_v3_sub(c->point, a->position);
            rmj_vec3 rb = rmj_v3_sub(c->point, b->position);
            rmj_vec3 va = rmj_v3_add(a->linear_vel, rmj_v3_cross(a->angular_vel, ra));
            rmj_vec3 vb = rmj_v3_add(b->linear_vel, rmj_v3_cross(b->angular_vel, rb));
            rmj_f32 vn0 = rmj_v3_dot(rmj_v3_sub(va, vb), c->normal);
            c->bias_vel = (vn0 < -1.0f && c->normal_impulse == 0.0f) ? (-c->restitution * vn0) : 0.0f;

            rmj_vec3 p_imp = rmj_v3_add(
                rmj_v3_scale(c->normal, c->normal_impulse),
                rmj_v3_add(rmj_v3_scale(c->tangent[0], c->tangent_impulse[0]),
                           rmj_v3_scale(c->tangent[1], c->tangent_impulse[1]))
            );
            if (rmj_v3_len_sq(p_imp) > 0.0f) {
                apply_pair_impulse(a, b, ra, rb, p_imp);
            }
        }

        /* Alternating PGS velocity iterations */
        for (rmj_u32 it = 0U; it < w->solver_iterations; ++it) {
            bool is_final = (it + 1U == w->solver_iterations);
            for (rmj_u32 o = 0U; o < c_cnt; ++o) {
                rmj_u32 idx = (it & 1U) ? (c_cnt - 1U - o) : o;
                rmj_phys_contact* c = &w->contacts[w->isl_contact_order[c_start + idx]];
                rmj_phys_body* a = &w->bodies[c->idx_a];
                rmj_phys_body* b = &w->bodies[c->idx_b];
                if (a->inv_mass + b->inv_mass <= 0.0f) continue;

                rmj_vec3 ra = rmj_v3_sub(c->point, a->position);
                rmj_vec3 rb = rmj_v3_sub(c->point, b->position);
                rmj_vec3 va = rmj_v3_add(a->linear_vel, rmj_v3_cross(a->angular_vel, ra));
                rmj_vec3 vb = rmj_v3_add(b->linear_vel, rmj_v3_cross(b->angular_vel, rb));
                rmj_vec3 rv = rmj_v3_sub(va, vb);
                rmj_f32 vn = rmj_v3_dot(rv, c->normal);
                rmj_f32 kn = effective_mass_along(a, b, ra, rb, c->normal);
                if (kn <= 0.0f) continue;

                rmj_f32 djn = (-vn + c->bias_vel) * kn;
                rmj_f32 old_jn = c->normal_impulse;
                rmj_f32 new_jn = old_jn + djn;
                if (new_jn < 0.0f) new_jn = 0.0f;
                djn = new_jn - old_jn;
                c->normal_impulse = new_jn;
                if (djn != 0.0f) {
                    apply_pair_impulse(a, b, ra, rb, rmj_v3_scale(c->normal, djn));
                }

                rmj_f32 max_f = c->normal_impulse * c->friction;
                for (int ti = 0; ti < 2; ++ti) {
                    va = rmj_v3_add(a->linear_vel, rmj_v3_cross(a->angular_vel, ra));
                    vb = rmj_v3_add(b->linear_vel, rmj_v3_cross(b->angular_vel, rb));
                    rv = rmj_v3_sub(va, vb);
                    rmj_f32 vt = rmj_v3_dot(rv, c->tangent[ti]);
                    rmj_f32 kt = effective_mass_along(a, b, ra, rb, c->tangent[ti]);
                    if (kt <= 0.0f) continue;
                    rmj_f32 djt = -vt * kt;
                    rmj_f32 old_jt = c->tangent_impulse[ti];
                    rmj_f32 new_jt = clampf(old_jt + djt, -max_f, max_f);
                    djt = new_jt - old_jt;
                    c->tangent_impulse[ti] = new_jt;
                    if (djt != 0.0f) {
                        apply_pair_impulse(a, b, ra, rb, rmj_v3_scale(c->tangent[ti], djt));
                    }
                }
            }

            for (rmj_u32 o = 0U; o < j_cnt; ++o) {
                rmj_u32 idx = (it & 1U) ? (j_cnt - 1U - o) : o;
                rmj_u32 k = w->isl_joint_order[j_start + idx];
                rmj_phys_joint* j = use_aj ? &w->joints[w->active_joints_buf[k].joint_idx] : &w->joints[k];
                rmj_u32 ia = use_aj ? w->active_joints_buf[k].idx_a : j->body_a.handle.index;
                rmj_u32 ib = use_aj ? w->active_joints_buf[k].idx_b : j->body_b.handle.index;
                rmj_phys_body* a = &w->bodies[ia];
                rmj_phys_body* b = &w->bodies[ib];
                if (a->inv_mass + b->inv_mass <= 0.0f) continue;
                solve_single_joint(j, a, b, dt, is_final);
            }
        }

        /* Compute reaction force/torque, clear inactive limit warm state & record prev_rot_a */
        rmj_f32 max_j_err = 0.0f;
        for (rmj_u32 o = 0U; o < j_cnt; ++o) {
            rmj_u32 k = w->isl_joint_order[j_start + o];
            rmj_phys_joint* j = use_aj ? &w->joints[w->active_joints_buf[k].joint_idx] : &w->joints[k];
            rmj_u32 ia = use_aj ? w->active_joints_buf[k].idx_a : j->body_a.handle.index;
            if (!j->last_limit_min_active) j->lambda_limit_min = 0.0f;
            if (!j->last_limit_max_active) j->lambda_limit_max = 0.0f;
            if (!j->last_swing_active)     j->lambda_swing = 0.0f;
            if (!j->last_twist_min_active) j->lambda_twist_min = 0.0f;
            if (!j->last_twist_max_active) j->lambda_twist_max = 0.0f;
            j->prev_rot_a = w->bodies[ia].rotation;
            j->last_force = rmj_v3_len(j->lambda_lin) * inv_dt;
            j->last_torque = rmj_v3_len(j->lambda_ang) * inv_dt;
            if (j->last_pos_error > max_j_err) max_j_err = j->last_pos_error;
        }

        /* 4-pass cumulative-displacement NGS contact projection (disjoint dynamic body writes) */
        if (c_cnt > 0U) {
            const rmj_f32 slop = 0.002f;
            const rmj_f32 percent = 0.7f;
            const rmj_f32 max_corr = 0.25f;
            for (rmj_u32 nit = 0U; nit < 4U; ++nit) {
                for (rmj_u32 o = 0U; o < c_cnt; ) {
                    const rmj_phys_contact* best = &w->contacts[w->isl_contact_order[c_start + o]];
                    rmj_phys_pair_id pid = best->pair_id;
                    rmj_u32 end_o = o + 1U;
                    while (end_o < c_cnt) {
                        const rmj_phys_contact* nxt = &w->contacts[w->isl_contact_order[c_start + end_o]];
                        if (!rmj_phys_pair_id_eq(nxt->pair_id, pid)) break;
                        if (nxt->penetration > best->penetration) best = nxt;
                        end_o++;
                    }
                    o = end_o;
                    rmj_phys_body* a = &w->bodies[best->idx_a];
                    rmj_phys_body* b = &w->bodies[best->idx_b];
                    rmj_f32 inv_m_sum = a->inv_mass + b->inv_mass;
                    if (inv_m_sum <= 0.0f) continue;
                    rmj_f32 pen_cur = best->penetration -
                        rmj_v3_dot(rmj_v3_sub(w->isl_disp[best->idx_a], w->isl_disp[best->idx_b]), best->normal);
                    rmj_f32 corr_mag = pen_cur - slop;
                    if (corr_mag <= 0.0f) continue;
                    corr_mag *= percent;
                    if (corr_mag > max_corr) corr_mag = max_corr;
                    rmj_vec3 corr = rmj_v3_scale(best->normal, corr_mag / inv_m_sum);
                    if (a->type == RMJ_PHYS_BODY_DYNAMIC) {
                        rmj_vec3 d = rmj_v3_scale(corr, a->inv_mass);
                        a->position = rmj_v3_add(a->position, d);
                        w->isl_disp[best->idx_a] = rmj_v3_add(w->isl_disp[best->idx_a], d);
                    }
                    if (b->type == RMJ_PHYS_BODY_DYNAMIC) {
                        rmj_vec3 d = rmj_v3_scale(corr, -b->inv_mass);
                        b->position = rmj_v3_add(b->position, d);
                        w->isl_disp[best->idx_b] = rmj_v3_add(w->isl_disp[best->idx_b], d);
                    }
                }
            }
        }

        /* 4-pass alternating NGS projection for non-breaking rigid joints */
        if (j_cnt > 0U) {
            const rmj_u32 j_ngs_iters = 4U;
            for (rmj_u32 nit = 0U; nit < j_ngs_iters; ++nit) {
                for (rmj_u32 o = 0U; o < j_cnt; ++o) {
                    rmj_u32 idx = (nit & 1U) ? (j_cnt - 1U - o) : o;
                    rmj_u32 k = w->isl_joint_order[j_start + idx];
                    rmj_phys_joint* j = use_aj ? &w->joints[w->active_joints_buf[k].joint_idx] : &w->joints[k];
                    bool will_break = (j->break_force > 0.0f && j->last_force > j->break_force) ||
                                      (j->break_torque > 0.0f && j->last_torque > j->break_torque);
                    if (will_break) continue;
                    rmj_u32 ia = use_aj ? w->active_joints_buf[k].idx_a : j->body_a.handle.index;
                    rmj_u32 ib = use_aj ? w->active_joints_buf[k].idx_b : j->body_b.handle.index;
                    ngs_project_joint(w, j, &w->bodies[ia], ia, &w->bodies[ib], ib, dt, j_ngs_iters, w->isl_disp);
                }
            }
            max_j_err = 0.0f;
            for (rmj_u32 o = 0U; o < j_cnt; ++o) {
                rmj_u32 k = w->isl_joint_order[j_start + o];
                rmj_phys_joint* j = use_aj ? &w->joints[w->active_joints_buf[k].joint_idx] : &w->joints[k];
                bool will_break = (j->break_force > 0.0f && j->last_force > j->break_force) ||
                                  (j->break_torque > 0.0f && j->last_torque > j->break_torque);
                if (will_break) continue;
                rmj_u32 ia = use_aj ? w->active_joints_buf[k].idx_a : j->body_a.handle.index;
                rmj_u32 ib = use_aj ? w->active_joints_buf[k].idx_b : j->body_b.handle.index;
                const rmj_phys_body* a = &w->bodies[ia];
                const rmj_phys_body* b = &w->bodies[ib];
                rmj_vec3 pa = rmj_v3_add(a->position, rmj_quat_rotate_v3(a->rotation, j->local_anchor_a));
                rmj_vec3 pb = rmj_v3_add(b->position, rmj_quat_rotate_v3(b->rotation, j->local_anchor_b));
                rmj_f32 dlen = rmj_v3_len(rmj_v3_sub(pa, pb));
                j->last_pos_error = (j->type == RMJ_PHYS_JOINT_DISTANCE) ? fabsf(dlen - j->distance) : dlen;
                if (j->last_pos_error > max_j_err) max_j_err = j->last_pos_error;
            }
        }
        isl->max_joint_err = max_j_err;
    }
}

static void writeback_contacts_and_fractures(rmj_physics_world* w, rmj_f32 inv_dt) {
    for (rmj_u32 ci = 0U; ci < w->contact_count; ) {
        rmj_phys_pair_id pid = w->contacts[ci].pair_id;
        rmj_u32 end = ci + 1U;
        while (end < w->contact_count && rmj_phys_pair_id_eq(w->contacts[end].pair_id, pid)) {
            end++;
        }

        rmj_f32 pair_impulse_sum = 0.0f;
        const rmj_phys_contact* best = &w->contacts[ci];
        bool is_trig = best->is_trigger;
        rmj_u32 ev_idx = best->event_index;
        for (rmj_u32 k = ci; k < end; ++k) {
            const rmj_phys_contact* c = &w->contacts[k];
            if (c->is_trigger) continue;
            pair_impulse_sum += c->normal_impulse;
            if (c->normal_impulse > best->normal_impulse) best = c;
            rmj_phys_pair_prev* pair = NULL;
            if (find_prev_pair(w, c->pair_id, &pair) && pair->warm_count < RMJ_PHYS_MAX_MANIFOLD_PTS) {
                pair->warm[pair->warm_count++] = (rmj_phys_warm_point){
                    .feature_id = c->feature_id,
                    .point = c->point,
                    .normal = c->normal,
                    .tangent = { c->tangent[0], c->tangent[1] },
                    .normal_impulse = c->normal_impulse,
                    .tangent_impulse = { c->tangent_impulse[0], c->tangent_impulse[1] }
                };
            }
        }
        if (!is_trig && ev_idx < w->event_count && pair_impulse_sum > w->events[ev_idx].normal_impulse) {
            w->events[ev_idx].normal_impulse = pair_impulse_sum;
        }
        if (!is_trig && pair_impulse_sum > 0.0f) {
            rmj_phys_body* a = &w->bodies[best->idx_a];
            rmj_phys_body* b = &w->bodies[best->idx_b];
            if (a->break_impulse > 0.0f && !a->fractured_this_step && pair_impulse_sum > a->break_impulse) {
                a->fractured_this_step = true;
                rmj_phys_destruction_event dev;
                memset(&dev, 0, sizeof(dev));
                dev.type = RMJ_PHYS_DESTRUCT_BODY_FRACTURED;
                dev.joint = RMJ_PHYS_JOINT_INVALID;
                dev.body_a = a->handle;
                dev.body_b = b->handle;
                dev.entity_a = a->entity;
                dev.entity_b = b->entity;
                dev.point = best->point;
                dev.normal = best->normal;
                dev.impulse = pair_impulse_sum;
                dev.force = pair_impulse_sum * inv_dt;
                push_destruction_event(w, &dev);
            }
            if (b->break_impulse > 0.0f && !b->fractured_this_step && pair_impulse_sum > b->break_impulse) {
                b->fractured_this_step = true;
                rmj_phys_destruction_event dev;
                memset(&dev, 0, sizeof(dev));
                dev.type = RMJ_PHYS_DESTRUCT_BODY_FRACTURED;
                dev.joint = RMJ_PHYS_JOINT_INVALID;
                dev.body_a = b->handle;
                dev.body_b = a->handle;
                dev.entity_a = b->entity;
                dev.entity_b = a->entity;
                dev.point = best->point;
                dev.normal = rmj_v3_scale(best->normal, -1.0f);
                dev.impulse = pair_impulse_sum;
                dev.force = pair_impulse_sum * inv_dt;
                push_destruction_event(w, &dev);
            }
        }
        ci = end;
    }
}

static void break_joint_if_overloaded(rmj_physics_world* w, rmj_phys_joint* j,
                                      rmj_phys_body* a, rmj_phys_body* b) {
    bool break_lin = (j->break_force > 0.0f && j->last_force > j->break_force);
    bool break_ang = (j->break_torque > 0.0f && j->last_torque > j->break_torque);
    if (!break_lin && !break_ang) return;
    rmj_vec3 pa = rmj_v3_add(a->position, rmj_quat_rotate_v3(a->rotation, j->local_anchor_a));
    if (!j->collide_connected) {
        if (a->ignore_joint_count > 0U) a->ignore_joint_count--;
        if (b->ignore_joint_count > 0U) b->ignore_joint_count--;
        w->ignore_hash_valid = false;
    }
    rmj_f32 lin_imp = rmj_v3_len(j->lambda_lin);
    clear_joint_warm_state(j);
    j->broken = true;
    j->active = false;
    if (a->type == RMJ_PHYS_BODY_DYNAMIC) { a->sleeping = false; a->sleep_timer = 0.0f; }
    if (b->type == RMJ_PHYS_BODY_DYNAMIC) { b->sleeping = false; b->sleep_timer = 0.0f; }
    rmj_phys_destruction_event dev;
    memset(&dev, 0, sizeof(dev));
    dev.type = RMJ_PHYS_DESTRUCT_JOINT_BROKEN;
    dev.joint = j->handle;
    dev.body_a = a->handle;
    dev.body_b = b->handle;
    dev.entity_a = a->entity;
    dev.entity_b = b->entity;
    dev.point = pa;
    dev.impulse = lin_imp;
    dev.force = j->last_force;
    dev.torque = j->last_torque;
    push_destruction_event(w, &dev);
}

/* Coupled 3x3/2x2 Block SI Solver with Deterministic Islands, Warm-Starting & Destruction */
static rmj_result stage_solve_contacts_parallel(rmj_physics_world* w, rmj_f32 dt,
                                                rmj_phys_parallel_for_fn parallel_for,
                                                void* parallel_ctx) {
    /* 0. Gather active joints & propagate wake across whole joint components */
    rmj_u32 aj_cnt = gather_active_joints(w);
    bool use_aj = (aj_cnt != UINT32_MAX);
    bool woke_any = true;
    while (woke_any) {
        woke_any = false;
        rmj_u32 loop_n = use_aj ? aj_cnt : w->max_joints;
        for (rmj_u32 k = 0U; k < loop_n; ++k) {
            rmj_phys_joint* j = use_aj ? &w->joints[w->active_joints_buf[k].joint_idx] : &w->joints[k];
            if (!j->active) continue;
            rmj_phys_body* a = use_aj ? &w->bodies[w->active_joints_buf[k].idx_a] : get_body_mut(w, j->body_a);
            rmj_phys_body* b = use_aj ? &w->bodies[w->active_joints_buf[k].idx_b] : get_body_mut(w, j->body_b);
            if (!a || !b) continue;
            if (a->type == RMJ_PHYS_BODY_DYNAMIC && !a->sleeping &&
                b->type == RMJ_PHYS_BODY_DYNAMIC && b->sleeping) {
                b->sleeping = false; b->sleep_timer = 0.0f;
                woke_any = true;
            } else if (b->type == RMJ_PHYS_BODY_DYNAMIC && !b->sleeping &&
                       a->type == RMJ_PHYS_BODY_DYNAMIC && a->sleeping) {
                a->sleeping = false; a->sleep_timer = 0.0f;
                woke_any = true;
            }
        }
    }

    rmj_f32 warm_scale = (w->prev_dt > 1e-6f) ? clampf(dt / w->prev_dt, 0.0f, 1.5f) : 0.0f;
    rmj_u32 jloop = use_aj ? aj_cnt : w->max_joints;
    rmj_f32 inv_dt = 1.0f / dt;

    /* Fast path: deterministic connected-component islands (supports bit-exact parallel_for) */
    if (build_islands(w, jloop, use_aj)) {
        rmj_result par_res = RMJ_OK;
        if (w->last_island_count > 0U) {
            memset(w->isl_disp, 0, sizeof(rmj_vec3) * (rmj_usize)w->max_bodies);
            island_batch_ctx ictx = { w, dt, warm_scale, use_aj };
            if (parallel_for && w->last_island_count > 1U) {
                par_res = parallel_for(parallel_ctx, w->last_island_count, 1U, solve_island_batch, &ictx);
            } else {
                solve_island_batch(0U, w->last_island_count, &ictx, 0U);
            }
        }

        if (rmj_result_is_ok(par_res)) {
            /* Sequential post-pass: joint breaks, static-kinematic errors, max_joint_error */
            rmj_f32 max_j_err = 0.0f;
            for (rmj_u32 id = 0U; id < w->last_island_count; ++id) {
                if (w->islands[id].max_joint_err > max_j_err) max_j_err = w->islands[id].max_joint_err;
            }
            for (rmj_u32 k = 0U; k < jloop; ++k) {
                rmj_phys_joint* j = use_aj ? &w->joints[w->active_joints_buf[k].joint_idx] : &w->joints[k];
                if (!j->active) continue;
                rmj_phys_body* a = use_aj ? &w->bodies[w->active_joints_buf[k].idx_a] : get_body_mut(w, j->body_a);
                rmj_phys_body* b = use_aj ? &w->bodies[w->active_joints_buf[k].idx_b] : get_body_mut(w, j->body_b);
                if (!a || !b) continue;
                if (a->inv_mass + b->inv_mass <= 0.0f) {
                    clear_joint_warm_state(j);
                    j->prev_rot_a = a->rotation;
                    j->last_force = 0.0f;
                    j->last_torque = 0.0f;
                    rmj_vec3 pa = rmj_v3_add(a->position, rmj_quat_rotate_v3(a->rotation, j->local_anchor_a));
                    rmj_vec3 pb = rmj_v3_add(b->position, rmj_quat_rotate_v3(b->rotation, j->local_anchor_b));
                    rmj_f32 dlen = rmj_v3_len(rmj_v3_sub(pa, pb));
                    j->last_pos_error = (j->type == RMJ_PHYS_JOINT_DISTANCE) ? fabsf(dlen - j->distance) : dlen;
                    if (j->last_pos_error > max_j_err) max_j_err = j->last_pos_error;
                    continue;
                }
                if (a->sleeping && b->sleeping) continue;
                break_joint_if_overloaded(w, j, a, b);
            }
            w->stats.max_joint_error = max_j_err;

            writeback_contacts_and_fractures(w, inv_dt);
        }

        /* Always sync BVH proxies for any bodies already displaced (even if parallel_for failed mid-run) */
        if (w->last_island_count > 0U) {
            for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
                if (w->isl_disp[i].x != 0.0f || w->isl_disp[i].y != 0.0f || w->isl_disp[i].z != 0.0f) {
                    rmj_phys_body* b = &w->bodies[i];
                    if (b->active && b->type == RMJ_PHYS_BODY_DYNAMIC) {
                        b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded);
                        body_sync_bvh(w, b, w->isl_disp[i]);
                    }
                }
            }
        }
        return par_res;
    }

    /* Extreme OOM fallback: direct serial solver with zero island allocation */
    for (rmj_u32 k = 0U; k < jloop; ++k) {
        rmj_phys_joint* j = use_aj ? &w->joints[w->active_joints_buf[k].joint_idx] : &w->joints[k];
        if (!j->active) continue;
        rmj_phys_body* a = use_aj ? &w->bodies[w->active_joints_buf[k].idx_a] : get_body_mut(w, j->body_a);
        rmj_phys_body* b = use_aj ? &w->bodies[w->active_joints_buf[k].idx_b] : get_body_mut(w, j->body_b);
        if (!a || !b || (a->sleeping && b->sleeping)) continue;
        warm_start_joint(j, a, b, warm_scale);
    }

    for (rmj_u32 ci = 0U; ci < w->contact_count; ++ci) {
        rmj_phys_contact* c = &w->contacts[ci];
        if (c->is_trigger) continue;
        rmj_phys_body* a = &w->bodies[c->idx_a];
        rmj_phys_body* b = &w->bodies[c->idx_b];
        if (a->inv_mass + b->inv_mass <= 0.0f) continue;

        rmj_vec3 ra = rmj_v3_sub(c->point, a->position);
        rmj_vec3 rb = rmj_v3_sub(c->point, b->position);
        rmj_vec3 va = rmj_v3_add(a->linear_vel, rmj_v3_cross(a->angular_vel, ra));
        rmj_vec3 vb = rmj_v3_add(b->linear_vel, rmj_v3_cross(b->angular_vel, rb));
        rmj_f32 vn0 = rmj_v3_dot(rmj_v3_sub(va, vb), c->normal);
        c->bias_vel = (vn0 < -1.0f && c->normal_impulse == 0.0f) ? (-c->restitution * vn0) : 0.0f;

        rmj_vec3 p_imp = rmj_v3_add(
            rmj_v3_scale(c->normal, c->normal_impulse),
            rmj_v3_add(rmj_v3_scale(c->tangent[0], c->tangent_impulse[0]),
                       rmj_v3_scale(c->tangent[1], c->tangent_impulse[1]))
        );
        if (rmj_v3_len_sq(p_imp) > 0.0f) {
            apply_pair_impulse(a, b, ra, rb, p_imp);
        }
    }

    for (rmj_u32 it = 0U; it < w->solver_iterations; ++it) {
        bool is_final = (it + 1U == w->solver_iterations);
        for (rmj_u32 ck = 0U; ck < w->contact_count; ++ck) {
            rmj_u32 ci = (it & 1U) ? (w->contact_count - 1U - ck) : ck;
            rmj_phys_contact* c = &w->contacts[ci];
            if (c->is_trigger) continue;
            rmj_phys_body* a = &w->bodies[c->idx_a];
            rmj_phys_body* b = &w->bodies[c->idx_b];
            if (a->inv_mass + b->inv_mass <= 0.0f) continue;

            rmj_vec3 ra = rmj_v3_sub(c->point, a->position);
            rmj_vec3 rb = rmj_v3_sub(c->point, b->position);
            rmj_vec3 va = rmj_v3_add(a->linear_vel, rmj_v3_cross(a->angular_vel, ra));
            rmj_vec3 vb = rmj_v3_add(b->linear_vel, rmj_v3_cross(b->angular_vel, rb));
            rmj_vec3 rv = rmj_v3_sub(va, vb);
            rmj_f32 vn = rmj_v3_dot(rv, c->normal);
            rmj_f32 kn = effective_mass_along(a, b, ra, rb, c->normal);
            if (kn <= 0.0f) continue;

            rmj_f32 djn = (-vn + c->bias_vel) * kn;
            rmj_f32 old_jn = c->normal_impulse;
            rmj_f32 new_jn = old_jn + djn;
            if (new_jn < 0.0f) new_jn = 0.0f;
            djn = new_jn - old_jn;
            c->normal_impulse = new_jn;
            if (djn != 0.0f) {
                apply_pair_impulse(a, b, ra, rb, rmj_v3_scale(c->normal, djn));
            }

            rmj_f32 max_f = c->normal_impulse * c->friction;
            for (int ti = 0; ti < 2; ++ti) {
                va = rmj_v3_add(a->linear_vel, rmj_v3_cross(a->angular_vel, ra));
                vb = rmj_v3_add(b->linear_vel, rmj_v3_cross(b->angular_vel, rb));
                rv = rmj_v3_sub(va, vb);
                rmj_f32 vt = rmj_v3_dot(rv, c->tangent[ti]);
                rmj_f32 kt = effective_mass_along(a, b, ra, rb, c->tangent[ti]);
                if (kt <= 0.0f) continue;
                rmj_f32 djt = -vt * kt;
                rmj_f32 old_jt = c->tangent_impulse[ti];
                rmj_f32 new_jt = clampf(old_jt + djt, -max_f, max_f);
                djt = new_jt - old_jt;
                c->tangent_impulse[ti] = new_jt;
                if (djt != 0.0f) {
                    apply_pair_impulse(a, b, ra, rb, rmj_v3_scale(c->tangent[ti], djt));
                }
            }
        }

        for (rmj_u32 k = 0U; k < jloop; ++k) {
            rmj_u32 jk = (it & 1U) ? (jloop - 1U - k) : k;
            rmj_phys_joint* j = use_aj ? &w->joints[w->active_joints_buf[jk].joint_idx] : &w->joints[jk];
            if (!j->active) continue;
            rmj_phys_body* a = use_aj ? &w->bodies[w->active_joints_buf[jk].idx_a] : get_body_mut(w, j->body_a);
            rmj_phys_body* b = use_aj ? &w->bodies[w->active_joints_buf[jk].idx_b] : get_body_mut(w, j->body_b);
            if (!a || !b || (a->inv_mass + b->inv_mass <= 0.0f) || (a->sleeping && b->sleeping)) continue;
            solve_single_joint(j, a, b, dt, is_final);
        }
    }

    rmj_f32 max_j_err = 0.0f;
    for (rmj_u32 k = 0U; k < jloop; ++k) {
        rmj_phys_joint* j = use_aj ? &w->joints[w->active_joints_buf[k].joint_idx] : &w->joints[k];
        if (!j->active) continue;
        rmj_phys_body* a = use_aj ? &w->bodies[w->active_joints_buf[k].idx_a] : get_body_mut(w, j->body_a);
        rmj_phys_body* b = use_aj ? &w->bodies[w->active_joints_buf[k].idx_b] : get_body_mut(w, j->body_b);
        if (!a || !b) continue;
        if (a->inv_mass + b->inv_mass <= 0.0f) {
            clear_joint_warm_state(j);
            j->prev_rot_a = a->rotation;
            j->last_force = 0.0f;
            j->last_torque = 0.0f;
            rmj_vec3 pa = rmj_v3_add(a->position, rmj_quat_rotate_v3(a->rotation, j->local_anchor_a));
            rmj_vec3 pb = rmj_v3_add(b->position, rmj_quat_rotate_v3(b->rotation, j->local_anchor_b));
            rmj_f32 dlen = rmj_v3_len(rmj_v3_sub(pa, pb));
            j->last_pos_error = (j->type == RMJ_PHYS_JOINT_DISTANCE) ? fabsf(dlen - j->distance) : dlen;
            if (j->last_pos_error > max_j_err) max_j_err = j->last_pos_error;
            continue;
        }
        if (a->sleeping && b->sleeping) continue;
        if (!j->last_limit_min_active) j->lambda_limit_min = 0.0f;
        if (!j->last_limit_max_active) j->lambda_limit_max = 0.0f;
        if (!j->last_swing_active)     j->lambda_swing = 0.0f;
        if (!j->last_twist_min_active) j->lambda_twist_min = 0.0f;
        if (!j->last_twist_max_active) j->lambda_twist_max = 0.0f;
        j->prev_rot_a = a->rotation;
        j->last_force = rmj_v3_len(j->lambda_lin) * inv_dt;
        j->last_torque = rmj_v3_len(j->lambda_ang) * inv_dt;
        if (j->last_pos_error > max_j_err) max_j_err = j->last_pos_error;
        break_joint_if_overloaded(w, j, a, b);
    }
    w->stats.max_joint_error = max_j_err;

    writeback_contacts_and_fractures(w, inv_dt);

    if (w->contact_count > 0U) {
        const rmj_f32 slop = 0.002f;
        const rmj_f32 percent = 0.7f;
        const rmj_f32 max_corr = 0.25f;
        rmj_vec3 disp_stack[256];
        rmj_vec3* disp = (w->max_bodies <= 256U) ? disp_stack : NULL;
        if (disp) memset(disp, 0, sizeof(rmj_vec3) * (rmj_usize)w->max_bodies);
        rmj_u32 c_ngs_iters = disp ? 4U : 1U;
        for (rmj_u32 nit = 0U; nit < c_ngs_iters; ++nit) {
            for (rmj_u32 ci = 0U; ci < w->contact_count; ) {
                const rmj_phys_contact* best = &w->contacts[ci];
                rmj_phys_pair_id pid = best->pair_id;
                rmj_u32 end = ci + 1U;
                while (end < w->contact_count && rmj_phys_pair_id_eq(w->contacts[end].pair_id, pid)) {
                    if (!w->contacts[end].is_trigger && w->contacts[end].penetration > best->penetration) {
                        best = &w->contacts[end];
                    }
                    end++;
                }
                ci = end;
                if (best->is_trigger) continue;
                rmj_phys_body* a = &w->bodies[best->idx_a];
                rmj_phys_body* b = &w->bodies[best->idx_b];
                rmj_f32 inv_m_sum = a->inv_mass + b->inv_mass;
                if (inv_m_sum <= 0.0f) continue;
                rmj_f32 pen_cur = best->penetration;
                if (disp) {
                    pen_cur -= rmj_v3_dot(rmj_v3_sub(disp[best->idx_a], disp[best->idx_b]), best->normal);
                }
                rmj_f32 corr_mag = pen_cur - slop;
                if (corr_mag <= 0.0f) continue;
                corr_mag *= percent;
                if (corr_mag > max_corr) corr_mag = max_corr;
                rmj_vec3 corr = rmj_v3_scale(best->normal, corr_mag / inv_m_sum);
                if (a->type == RMJ_PHYS_BODY_DYNAMIC) {
                    rmj_vec3 d = rmj_v3_scale(corr, a->inv_mass);
                    a->position = rmj_v3_add(a->position, d);
                    if (disp) { disp[best->idx_a] = rmj_v3_add(disp[best->idx_a], d); }
                    else { a->world_aabb = rmj_phys_compute_body_aabb(a, &a->unbounded); body_sync_bvh(w, a, d); }
                }
                if (b->type == RMJ_PHYS_BODY_DYNAMIC) {
                    rmj_vec3 d = rmj_v3_scale(corr, -b->inv_mass);
                    b->position = rmj_v3_add(b->position, d);
                    if (disp) { disp[best->idx_b] = rmj_v3_add(disp[best->idx_b], d); }
                    else { b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded); body_sync_bvh(w, b, d); }
                }
            }
        }
        if (disp) {
            for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
                if (disp[i].x != 0.0f || disp[i].y != 0.0f || disp[i].z != 0.0f) {
                    rmj_phys_body* b = &w->bodies[i];
                    if (b->active && b->type == RMJ_PHYS_BODY_DYNAMIC) {
                        b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded);
                        body_sync_bvh(w, b, disp[i]);
                    }
                }
            }
        }
    }

    if (jloop > 0U) {
        const rmj_u32 j_ngs_iters = 4U;
        for (rmj_u32 nit = 0U; nit < j_ngs_iters; ++nit) {
            for (rmj_u32 k = 0U; k < jloop; ++k) {
                rmj_u32 jk = (nit & 1U) ? (jloop - 1U - k) : k;
                rmj_phys_joint* j = use_aj ? &w->joints[w->active_joints_buf[jk].joint_idx] : &w->joints[jk];
                if (!j->active) continue;
                rmj_u32 ia = use_aj ? w->active_joints_buf[jk].idx_a : j->body_a.handle.index;
                rmj_u32 ib = use_aj ? w->active_joints_buf[jk].idx_b : j->body_b.handle.index;
                rmj_phys_body* a = use_aj ? &w->bodies[ia] : get_body_mut(w, j->body_a);
                rmj_phys_body* b = use_aj ? &w->bodies[ib] : get_body_mut(w, j->body_b);
                if (!a || !b) continue;
                ngs_project_joint(w, j, a, ia, b, ib, dt, j_ngs_iters, NULL);
            }
        }
        max_j_err = 0.0f;
        for (rmj_u32 k = 0U; k < jloop; ++k) {
            rmj_phys_joint* j = use_aj ? &w->joints[w->active_joints_buf[k].joint_idx] : &w->joints[k];
            if (!j->active) continue;
            rmj_phys_body* a = use_aj ? &w->bodies[w->active_joints_buf[k].idx_a] : get_body_mut(w, j->body_a);
            rmj_phys_body* b = use_aj ? &w->bodies[w->active_joints_buf[k].idx_b] : get_body_mut(w, j->body_b);
            if (!a || !b) continue;
            rmj_vec3 pa = rmj_v3_add(a->position, rmj_quat_rotate_v3(a->rotation, j->local_anchor_a));
            rmj_vec3 pb = rmj_v3_add(b->position, rmj_quat_rotate_v3(b->rotation, j->local_anchor_b));
            rmj_f32 dlen = rmj_v3_len(rmj_v3_sub(pa, pb));
            j->last_pos_error = (j->type == RMJ_PHYS_JOINT_DISTANCE) ? fabsf(dlen - j->distance) : dlen;
            if (j->last_pos_error > max_j_err) max_j_err = j->last_pos_error;
        }
        w->stats.max_joint_error = max_j_err;
    }
    return RMJ_OK;
}

static void stage_sleep_and_stats(rmj_physics_world* w, rmj_f32 dt, bool finalize_step) {
    rmj_u32 total = 0U, dyn = 0U, sleep_cnt = 0U, active_j = 0U;
    for (rmj_u32 ji = 0U; ji < w->max_joints; ++ji) {
        if (w->joints[ji].active) active_j++;
    }
    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        rmj_phys_body* b = &w->bodies[i];
        if (!b->active) continue;
        total++;
        if (b->type == RMJ_PHYS_BODY_DYNAMIC) {
            dyn++;
            if (!b->sleeping) {
                if (b->allow_sleep) {
                    rmj_f32 ls = rmj_v3_len(b->linear_vel);
                    rmj_f32 as = rmj_v3_len(b->angular_vel);
                    if (ls < w->sleep_linear_eps && as < w->sleep_angular_eps) {
                        b->sleep_timer += dt;
                    } else {
                        b->sleep_timer = 0.0f;
                    }
                } else {
                    b->sleep_timer = 0.0f;
                }
            }
        }
    }

    /* Island-level sleeping: an island sleeps ONLY when all its dynamic bodies are calm */
    if (w->islands_valid) {
        for (rmj_u32 id = 0U; id < w->last_island_count; ++id) {
            rmj_phys_island* isl = &w->islands[id];
            bool all_ok = (isl->body_count > 0U);
            for (rmj_u32 o = 0U; o < isl->body_count; ++o) {
                const rmj_phys_body* b = &w->bodies[w->isl_body_order[isl->body_start + o]];
                if (!b->active || b->type != RMJ_PHYS_BODY_DYNAMIC || !b->allow_sleep ||
                    b->sleeping || b->sleep_timer < w->sleep_time_sec) {
                    all_ok = false;
                    break;
                }
            }
            isl->all_sleep_ok = all_ok;
            if (all_ok) {
                for (rmj_u32 o = 0U; o < isl->body_count; ++o) {
                    rmj_phys_body* b = &w->bodies[w->isl_body_order[isl->body_start + o]];
                    b->sleeping = true;
                    b->linear_vel = rmj_v3(0.0f, 0.0f, 0.0f);
                    b->angular_vel = rmj_v3(0.0f, 0.0f, 0.0f);
                }
            }
        }
    } else {
        /* OOM fallback: per-body sleep */
        for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
            rmj_phys_body* b = &w->bodies[i];
            if (b->active && b->type == RMJ_PHYS_BODY_DYNAMIC && b->allow_sleep &&
                !b->sleeping && b->sleep_timer >= w->sleep_time_sec) {
                b->sleeping = true;
                b->linear_vel = rmj_v3(0.0f, 0.0f, 0.0f);
                b->angular_vel = rmj_v3(0.0f, 0.0f, 0.0f);
            }
        }
    }

    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        if (w->bodies[i].active && w->bodies[i].type == RMJ_PHYS_BODY_DYNAMIC && w->bodies[i].sleeping) {
            sleep_cnt++;
        }
    }

    if (finalize_step) {
        w->stats.body_count = total;
        w->stats.dynamic_count = dyn;
        w->stats.sleeping_count = sleep_cnt;
        w->stats.active_joints = active_j;
        w->stats.contact_events = w->event_count;
        w->stats.destruction_events = w->destruct_count;
        w->stats.overflow_contacts = w->overflow_contacts;
        w->stats.overflow_events = w->overflow_events;
        w->stats.overflow_destruct = w->overflow_destruct;
        w->stats.overflow_pairs = w->overflow_pairs;
        w->stats.overflow_bvh = w->overflow_bvh;
        w->overflow_bvh = 0U;
        w->stats.dbvt_height_dynamic = rmj_dbvt_height(&w->dynamic_bvh);
        w->stats.dbvt_height_static = rmj_dbvt_height(&w->static_bvh);
        w->stats.island_count = w->last_island_count;
        w->stats.max_island_size = w->last_max_island_size;
        w->stats.step_count++;
    }
}

rmj_result rmj_physics_step_parallel(rmj_physics_world* w, rmj_f32 fixed_dt,
                                     rmj_phys_parallel_for_fn parallel_for,
                                     void* parallel_ctx) {
    if (!w || !isfinite(fixed_dt) || fixed_dt < 1e-6f) return RMJ_ERR_INVALID_ARG;
    rmj_u32 substeps = w->substeps ? w->substeps : 1U;
    rmj_f32 sub_dt = fixed_dt / (rmj_f32)substeps;
    if (!isfinite(sub_dt) || sub_dt < 1e-6f) return RMJ_ERR_INVALID_ARG;

    w->stats.ccd_substeps = 0U;
    rmj_f32 peak_j_err = 0.0f;
    w->event_count = 0U;
    w->destruct_count = 0U;
    w->overflow_contacts = 0U;
    w->overflow_events = 0U;
    w->overflow_destruct = 0U;
    w->overflow_pairs = 0U;
    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        w->bodies[i].fractured_this_step = false;
    }
    for (rmj_u32 p = 0U; p < w->prev_pair_count; ++p) {
        w->prev_pairs[p].entered_this_step = false;
        w->prev_pairs[p].last_event_idx = UINT32_MAX;
    }

    rmj_result final_res = RMJ_OK;
    for (rmj_u32 s = 0U; s < substeps; ++s) {
        bool is_last = (s + 1U == substeps);
        stage_vehicles(w, sub_dt);
        stage_integrate(w, sub_dt, is_last);
        stage_broad_and_narrowphase(w);
        rmj_result r = stage_solve_contacts_parallel(w, sub_dt, parallel_for, parallel_ctx);
        if (!rmj_result_is_ok(r)) {
            final_res = r;
            break;
        }
        if (w->stats.max_joint_error > peak_j_err) peak_j_err = w->stats.max_joint_error;
        stage_sleep_and_stats(w, sub_dt, is_last);
        w->prev_dt = sub_dt;
    }
    w->stats.max_joint_error = peak_j_err;
    return final_res;
}

rmj_result rmj_physics_step(rmj_physics_world* w, rmj_f32 fixed_dt) {
    return rmj_physics_step_parallel(w, fixed_dt, NULL, NULL);
}

void rmj_physics_get_stats(const rmj_physics_world* w, rmj_physics_stats* out_stats) {
    if (!w || !out_stats) return;
    *out_stats = w->stats;
}

rmj_u32 rmj_physics_get_contact_events(const rmj_physics_world* w,
                                       const rmj_phys_contact_event** out_events) {
    if (!w || !out_events) return 0U;
    *out_events = w->events;
    return w->event_count;
}

rmj_result rmj_physics_body_set_break_impulse(rmj_physics_world* w, rmj_phys_body_h body,
                                              rmj_f32 break_impulse) {
    if (!w || !isfinite(break_impulse) || break_impulse < 0.0f) return RMJ_ERR_INVALID_ARG;
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    b->break_impulse = break_impulse;
    return RMJ_OK;
}

rmj_u32 rmj_physics_get_destruction_events(const rmj_physics_world* w,
                                           const rmj_phys_destruction_event** out_events) {
    if (!w || !out_events) return 0U;
    *out_events = w->destruct_events;
    return w->destruct_count;
}

/* ---- Queries (Accelerated by Split Dynamic/Static DBVTs) ---- */

typedef struct ray_q_ctx {
    const rmj_physics_world* w;
    rmj_vec3 origin;
    rmj_vec3 ndir;
    rmj_f32 best_t;
    rmj_u32 mask;
    const rmj_phys_body_h* ignore_bodies;
    rmj_u32 ignore_count;
    rmj_phys_ray_hit* out_hit;
} ray_q_ctx;

static void ray_q_visit(rmj_u32 body_idx, void* vctx) {
    ray_q_ctx* c = (ray_q_ctx*)vctx;
    const rmj_phys_body* b = &c->w->bodies[body_idx];
    if (!b->active || b->is_trigger) return;
    for (rmj_u32 i = 0U; i < c->ignore_count; ++i) {
        if (rmj_handle_is_valid(c->ignore_bodies[i].handle) &&
            rmj_handle_eq(b->handle.handle, c->ignore_bodies[i].handle)) {
            return;
        }
    }
    if ((b->layer & c->mask) == 0U) return;
    rmj_f32 t = 0.0f; rmj_vec3 n;
    if (rmj_phys_raycast_body(b, c->origin, c->ndir, c->best_t, &t, &n) && t <= c->best_t) {
        c->best_t = t;
        c->out_hit->hit = true;
        c->out_hit->body = b->handle;
        c->out_hit->entity = b->entity;
        c->out_hit->distance = t;
        c->out_hit->point = rmj_v3_add(c->origin, rmj_v3_scale(c->ndir, t));
        c->out_hit->normal = n;
    }
}

rmj_result rmj_physics_raycast_ignore_list_ex(
    const rmj_physics_world* w,
    rmj_vec3 origin,
    rmj_vec3 dir,
    rmj_f32 max_dist,
    rmj_u32 layer_mask,
    const rmj_phys_body_h* ignore_bodies,
    rmj_u32 ignore_count,
    rmj_phys_ray_hit* out_hit,
    bool* out_overflow
) {
    if (out_overflow) *out_overflow = false;
    if (!w || !out_hit || !v3_finite(origin) || !v3_finite(dir) ||
        !isfinite(max_dist) || max_dist <= 0.0f) return RMJ_ERR_INVALID_ARG;
    if (ignore_count > 0U && !ignore_bodies) return RMJ_ERR_INVALID_ARG;
    memset(out_hit, 0, sizeof(*out_hit));
    rmj_f32 dlen = rmj_v3_len(dir);
    if (!isfinite(dlen) || dlen <= 1e-6f) return RMJ_ERR_INVALID_ARG;
    rmj_vec3 ndir = rmj_v3_scale(dir, 1.0f / dlen);
    rmj_u32 mask = layer_mask ? layer_mask : RMJ_PHYS_LAYER_ALL;

    ray_q_ctx ctx = { w, origin, ndir, max_dist, mask, ignore_bodies, ignore_count, out_hit };
    rmj_ray r = { origin, ndir };
    bool ok_dyn = rmj_dbvt_query_ray_ex(&w->dynamic_bvh, r, max_dist, ray_q_visit, &ctx);
    bool ok_st  = rmj_dbvt_query_ray_ex(&w->static_bvh, r, max_dist, ray_q_visit, &ctx);
    if (out_overflow) *out_overflow = (!ok_dyn || !ok_st);
    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        if (w->bodies[i].active && w->bodies[i].unbounded) ray_q_visit(i, &ctx);
    }
    return RMJ_OK;
}

rmj_result rmj_physics_raycast_ignore_list(
    const rmj_physics_world* w,
    rmj_vec3 origin,
    rmj_vec3 dir,
    rmj_f32 max_dist,
    rmj_u32 layer_mask,
    const rmj_phys_body_h* ignore_bodies,
    rmj_u32 ignore_count,
    rmj_phys_ray_hit* out_hit
) {
    return rmj_physics_raycast_ignore_list_ex(w, origin, dir, max_dist, layer_mask,
                                              ignore_bodies, ignore_count, out_hit, NULL);
}

rmj_result rmj_physics_raycast_ex(
    const rmj_physics_world* w,
    rmj_vec3 origin,
    rmj_vec3 dir,
    rmj_f32 max_dist,
    rmj_u32 layer_mask,
    rmj_phys_body_h ignore_body,
    rmj_phys_ray_hit* out_hit,
    bool* out_overflow
) {
    rmj_u32 cnt = rmj_handle_is_valid(ignore_body.handle) ? 1U : 0U;
    return rmj_physics_raycast_ignore_list_ex(w, origin, dir, max_dist, layer_mask,
                                                 cnt ? &ignore_body : NULL, cnt, out_hit, out_overflow);
}

rmj_result rmj_physics_raycast(
    const rmj_physics_world* w,
    rmj_vec3 origin,
    rmj_vec3 dir,
    rmj_f32 max_dist,
    rmj_u32 layer_mask,
    rmj_phys_body_h ignore_body,
    rmj_phys_ray_hit* out_hit
) {
    return rmj_physics_raycast_ex(w, origin, dir, max_dist, layer_mask, ignore_body, out_hit, NULL);
}

typedef struct ov_q_ctx {
    const rmj_physics_world* w;
    rmj_vec3 center;
    rmj_f32 radius;
    rmj_u32 mask;
    rmj_aabb qbox;
    rmj_phys_body_h* out_bodies;
    rmj_u32 max_out;
    rmj_u32 found;
} ov_q_ctx;

static void ov_q_visit(rmj_u32 body_idx, void* vctx) {
    ov_q_ctx* c = (ov_q_ctx*)vctx;
    const rmj_phys_body* b = &c->w->bodies[body_idx];
    if (!b->active) return;
    if ((b->layer & c->mask) == 0U) return;
    if (!b->unbounded && !rmj_aabb_intersects(c->qbox, b->world_aabb)) return;
    if (rmj_phys_overlap_body_sphere(b, c->center, c->radius)) {
        if (c->found < c->max_out) c->out_bodies[c->found] = b->handle;
        c->found++;
    }
}

rmj_result rmj_physics_overlap_sphere_ex(
    const rmj_physics_world* w,
    rmj_vec3 center,
    rmj_f32 radius,
    rmj_u32 layer_mask,
    rmj_phys_body_h* out_bodies,
    rmj_u32 max_out,
    rmj_u32* out_count,
    bool* out_overflow
) {
    if (out_overflow) *out_overflow = false;
    if (!w || !out_count || !v3_finite(center) || !isfinite(radius) || radius <= 0.0f ||
        (max_out > 0U && !out_bodies)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_count = 0U;
    rmj_u32 mask = layer_mask ? layer_mask : RMJ_PHYS_LAYER_ALL;
    rmj_aabb qbox = rmj_aabb_from_center_extents(center, rmj_v3(radius, radius, radius));
    ov_q_ctx ctx = { w, center, radius, mask, qbox, out_bodies, max_out, 0U };
    bool ok_dyn = rmj_dbvt_query_aabb_ex(&w->dynamic_bvh, qbox, ov_q_visit, &ctx);
    bool ok_st  = rmj_dbvt_query_aabb_ex(&w->static_bvh, qbox, ov_q_visit, &ctx);
    if (out_overflow) *out_overflow = (!ok_dyn || !ok_st);
    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        if (w->bodies[i].active && w->bodies[i].unbounded) ov_q_visit(i, &ctx);
    }
    *out_count = ctx.found;
    return RMJ_OK;
}

rmj_result rmj_physics_overlap_sphere(
    const rmj_physics_world* w,
    rmj_vec3 center,
    rmj_f32 radius,
    rmj_u32 layer_mask,
    rmj_phys_body_h* out_bodies,
    rmj_u32 max_out,
    rmj_u32* out_count
) {
    return rmj_physics_overlap_sphere_ex(w, center, radius, layer_mask, out_bodies, max_out, out_count, NULL);
}

/* ---- Joints / Constraints ---- */

rmj_result rmj_physics_joint_create(rmj_physics_world* w, const rmj_phys_joint_desc* desc,
                                    rmj_phys_joint_h* out_joint) {
    if (!w || !desc || !out_joint || desc->struct_size < sizeof(rmj_phys_joint_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_joint = RMJ_PHYS_JOINT_INVALID;
    if (!v3_finite(desc->local_anchor_a) || !v3_finite(desc->local_anchor_b) ||
        !v3_finite(desc->local_axis_a) || !v3_finite(desc->local_axis_b) ||
        !v3_finite(desc->local_ref_a) || !v3_finite(desc->local_ref_b) ||
        !isfinite(desc->distance) || !isfinite(desc->stiffness) ||
        !isfinite(desc->min_angle_rad) || !isfinite(desc->max_angle_rad) ||
        !isfinite(desc->swing_limit_rad) || !isfinite(desc->twist_limit_rad) ||
        !isfinite(desc->motor_target_vel) || !isfinite(desc->max_motor_torque) ||
        !isfinite(desc->break_force) || !isfinite(desc->break_torque) ||
        !isfinite(desc->compliance) || !isfinite(desc->max_bias_vel)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (desc->break_force < 0.0f || desc->break_torque < 0.0f || desc->max_motor_torque < 0.0f ||
        desc->compliance < 0.0f || desc->max_bias_vel < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (desc->enable_limits && desc->type == RMJ_PHYS_JOINT_HINGE &&
        desc->min_angle_rad > desc->max_angle_rad) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_phys_body* a = get_body_mut(w, desc->body_a);
    rmj_phys_body* b = get_body_mut(w, desc->body_b);
    if (!a || !b || a == b) return RMJ_ERR_INVALID_ARG;
    if ((rmj_u32)desc->type > (rmj_u32)RMJ_PHYS_JOINT_FIXED) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (rmj_handle_pool_live_count(&w->joint_handles) >= w->max_joints) return RMJ_ERR_CAPACITY;

    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&w->joint_handles, &h);
    if (!rmj_result_is_ok(r)) return r;
    if (h.index >= w->max_joints) {
        (void)rmj_handle_pool_free(&w->joint_handles, h);
        return RMJ_ERR_CAPACITY;
    }
    rmj_phys_joint* j = &w->joints[h.index];
    memset(j, 0, sizeof(*j));
    j->active = true;
    j->broken = false;
    j->handle.handle = h;
    j->type = desc->type;
    j->body_a = desc->body_a;
    j->body_b = desc->body_b;
    j->local_anchor_a = desc->local_anchor_a;
    j->local_anchor_b = desc->local_anchor_b;

    rmj_vec3 ax_a = (rmj_v3_len_sq(desc->local_axis_a) > 1e-8f)
        ? rmj_v3_norm(desc->local_axis_a) : rmj_v3(0.0f, 1.0f, 0.0f);
    rmj_vec3 w_ax_a = rmj_quat_rotate_v3(a->rotation, ax_a);
    rmj_vec3 ax_b = (rmj_v3_len_sq(desc->local_axis_b) > 1e-8f)
        ? rmj_v3_norm(desc->local_axis_b)
        : rmj_v3_norm_fallback(rmj_quat_rotate_v3(rmj_quat_conj(b->rotation), w_ax_a), rmj_v3(0.0f, 1.0f, 0.0f));

    rmj_vec3 ref_a;
    if (rmj_v3_len_sq(desc->local_ref_a) > 1e-8f) {
        ref_a = rmj_v3_sub(desc->local_ref_a, rmj_v3_scale(ax_a, rmj_v3_dot(desc->local_ref_a, ax_a)));
    } else {
        rmj_vec3 t0, t1;
        build_tangent_basis(ax_a, &t0, &t1);
        ref_a = t0;
    }
    if (rmj_v3_len_sq(ref_a) > 1e-8f) {
        ref_a = rmj_v3_norm(ref_a);
    } else {
        rmj_vec3 t0, t1;
        build_tangent_basis(ax_a, &t0, &t1);
        ref_a = t0;
    }
    rmj_vec3 w_ref_a = rmj_quat_rotate_v3(a->rotation, ref_a);
    rmj_vec3 ref_b;
    if (rmj_v3_len_sq(desc->local_ref_b) > 1e-8f) {
        rmj_vec3 rb_proj = rmj_v3_sub(desc->local_ref_b, rmj_v3_scale(ax_b, rmj_v3_dot(desc->local_ref_b, ax_b)));
        if (rmj_v3_len_sq(rb_proj) > 1e-8f) {
            ref_b = rmj_v3_norm(rb_proj);
        } else {
            rmj_vec3 t0, t1;
            build_tangent_basis(ax_b, &t0, &t1);
            ref_b = t0;
        }
    } else {
        rmj_vec3 rb_w = rmj_quat_rotate_v3(rmj_quat_conj(b->rotation), w_ref_a);
        rb_w = rmj_v3_sub(rb_w, rmj_v3_scale(ax_b, rmj_v3_dot(rb_w, ax_b)));
        if (rmj_v3_len_sq(rb_w) > 1e-8f) {
            ref_b = rmj_v3_norm(rb_w);
        } else {
            rmj_vec3 t0, t1;
            build_tangent_basis(ax_b, &t0, &t1);
            ref_b = t0;
        }
    }

    j->local_axis_a = ax_a;
    j->local_axis_b = ax_b;
    j->local_ref_a = ref_a;
    j->local_ref_b = ref_b;
    j->rel_rot_init = rmj_quat_norm(rmj_quat_mul(rmj_quat_conj(a->rotation), b->rotation));

    if (desc->type == RMJ_PHYS_JOINT_DISTANCE) {
        if (desc->distance < 0.0f) {
            rmj_vec3 pa = rmj_v3_add(a->position, rmj_quat_rotate_v3(a->rotation, desc->local_anchor_a));
            rmj_vec3 pb = rmj_v3_add(b->position, rmj_quat_rotate_v3(b->rotation, desc->local_anchor_b));
            j->distance = rmj_v3_len(rmj_v3_sub(pa, pb));
        } else {
            j->distance = desc->distance;
        }
    }
    j->stiffness = (desc->stiffness > 0.0f) ? clampf(desc->stiffness, 0.01f, 1.0f) : 0.2f;
    j->compliance = desc->compliance;
    j->max_bias_vel = desc->max_bias_vel;
    j->disable_warm_start = desc->disable_warm_start;
    j->enable_limits = desc->enable_limits;
    j->min_angle_rad = clampf(desc->min_angle_rad, -3.14159265f, 3.14159265f);
    j->max_angle_rad = clampf(desc->max_angle_rad, -3.14159265f, 3.14159265f);
    j->swing_limit_rad = desc->swing_limit_rad >= 0.0f ? clampf(desc->swing_limit_rad, 0.0f, 3.14159265f) : -1.0f;
    j->twist_limit_rad = desc->twist_limit_rad >= 0.0f ? clampf(desc->twist_limit_rad, 0.0f, 3.14159265f) : -1.0f;
    j->enable_motor = desc->enable_motor;
    j->motor_target_vel = desc->motor_target_vel;
    j->max_motor_torque = desc->max_motor_torque;
    j->break_force = desc->break_force;
    j->break_torque = desc->break_torque;
    j->collide_connected = desc->collide_connected;
    j->prev_swing_axis = rmj_v3_norm_fallback(w_ref_a, rmj_v3(1.0f, 0.0f, 0.0f));
    j->prev_rot_a = a->rotation;
    if (!j->collide_connected) {
        a->ignore_joint_count++;
        b->ignore_joint_count++;
        w->ignore_hash_valid = false;
    }
    a->sleeping = false; a->sleep_timer = 0.0f;
    b->sleeping = false; b->sleep_timer = 0.0f;
    out_joint->handle = h;
    return RMJ_OK;
}

rmj_result rmj_physics_joint_destroy(rmj_physics_world* w, rmj_phys_joint_h joint) {
    if (!w || !rmj_result_is_ok(rmj_handle_pool_validate(&w->joint_handles, joint.handle))) {
        return RMJ_ERR_STALE_HANDLE;
    }
    rmj_phys_joint* j = &w->joints[joint.handle.index];
    rmj_phys_body* a = get_body_mut(w, j->body_a);
    rmj_phys_body* b = get_body_mut(w, j->body_b);
    if (j->active && !j->collide_connected) {
        if (a && a->ignore_joint_count > 0U) a->ignore_joint_count--;
        if (b && b->ignore_joint_count > 0U) b->ignore_joint_count--;
        w->ignore_hash_valid = false;
    }
    if (a && a->type == RMJ_PHYS_BODY_DYNAMIC) { a->sleeping = false; a->sleep_timer = 0.0f; }
    if (b && b->type == RMJ_PHYS_BODY_DYNAMIC) { b->sleeping = false; b->sleep_timer = 0.0f; }
    clear_joint_warm_state(j);
    j->active = false;
    j->broken = false;
    return rmj_handle_pool_free(&w->joint_handles, joint.handle);
}

rmj_result rmj_physics_joint_get_state(const rmj_physics_world* w, rmj_phys_joint_h joint,
                                       rmj_phys_joint_state* out_state) {
    if (!w || !out_state) return RMJ_ERR_INVALID_ARG;
    if (!rmj_result_is_ok(rmj_handle_pool_validate(&w->joint_handles, joint.handle))) {
        return RMJ_ERR_STALE_HANDLE;
    }
    const rmj_phys_joint* j = &w->joints[joint.handle.index];
    out_state->active = j->active;
    out_state->broken = j->broken;
    out_state->angle_rad = j->cur_angle_rad;
    out_state->twist_rad = j->cur_twist_rad;
    out_state->reaction_force = j->last_force;
    out_state->reaction_torque = j->last_torque;
    out_state->position_error = j->last_pos_error;
    return RMJ_OK;
}

rmj_result rmj_physics_joint_set_motor(rmj_physics_world* w, rmj_phys_joint_h joint,
                                       bool enable, rmj_f32 target_vel, rmj_f32 max_torque) {
    if (!w || !isfinite(target_vel) || !isfinite(max_torque) || max_torque < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!rmj_result_is_ok(rmj_handle_pool_validate(&w->joint_handles, joint.handle))) {
        return RMJ_ERR_STALE_HANDLE;
    }
    rmj_phys_joint* j = &w->joints[joint.handle.index];
    if (!j->active) return RMJ_ERR_INVALID_STATE;
    if (j->type != RMJ_PHYS_JOINT_HINGE) return RMJ_ERR_INVALID_ARG;
    j->enable_motor = enable;
    j->motor_target_vel = target_vel;
    j->max_motor_torque = max_torque;
    rmj_phys_body* a = get_body_mut(w, j->body_a);
    rmj_phys_body* b = get_body_mut(w, j->body_b);
    if (a && a->type == RMJ_PHYS_BODY_DYNAMIC) { a->sleeping = false; a->sleep_timer = 0.0f; }
    if (b && b->type == RMJ_PHYS_BODY_DYNAMIC) { b->sleeping = false; b->sleep_timer = 0.0f; }
    return RMJ_OK;
}

/* ---- Kinematic Capsule Character Controller ---- */

static bool depenetrate_char(rmj_physics_world* w, rmj_phys_body* ch, rmj_f32 min_ground_ny,
                             rmj_f32 skin, bool* out_grounded, rmj_vec3* out_gn, bool* out_wall) {
    bool moved = false;
    for (int it = 0; it < 4; ++it) {
        ch->world_aabb = rmj_phys_compute_body_aabb(ch, &ch->unbounded);
        bool any = false;
        for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
            const rmj_phys_body* other = &w->bodies[i];
            if (!other->active || other->is_trigger || other == ch) continue;
            if (!layers_collide(ch, other)) continue;
            if (!other->unbounded && !rmj_aabb_intersects(ch->world_aabb, other->world_aabb)) continue;
            rmj_vec3 pt, n; rmj_f32 pen = 0.0f;
            if (!rmj_phys_collide_bodies(ch, other, &pt, &n, &pen)) continue;
            if (pen <= 1e-4f) continue;
            any = true;
            moved = true;
            if (n.y >= min_ground_ny) {
                rmj_f32 up_corr = (pen + skin * 0.1f) / n.y;
                ch->position.y += up_corr;
                *out_grounded = true;
                *out_gn = n;
            } else {
                *out_wall = true;
                rmj_vec3 horiz = rmj_v3(n.x, 0.0f, n.z);
                if (rmj_v3_len_sq(horiz) > 1e-6f) {
                    horiz = rmj_v3_norm(horiz);
                    ch->position = rmj_v3_add(ch->position, rmj_v3_scale(horiz, pen + skin * 0.1f));
                } else {
                    ch->position = rmj_v3_add(ch->position, rmj_v3_scale(n, pen + skin * 0.1f));
                }
            }
        }
        if (!any) break;
    }
    ch->world_aabb = rmj_phys_compute_body_aabb(ch, &ch->unbounded);
    return moved;
}

rmj_result rmj_physics_character_move(
    rmj_physics_world* w,
    rmj_phys_body_h capsule_body,
    const rmj_phys_character_desc* cfg,
    rmj_vec3 desired_velocity,
    rmj_f32 dt,
    rmj_phys_character_move_result* out_result
) {
    if (!w || !out_result || !v3_finite(desired_velocity) || !isfinite(dt) || dt <= 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_phys_body* ch = get_body_mut(w, capsule_body);
    if (!ch || ch->leaves[0].type != RMJ_PHYS_SHAPE_CAPSULE) return RMJ_ERR_INVALID_ARG;

    rmj_f32 raw_slope = (cfg && isfinite(cfg->max_slope_deg) && cfg->max_slope_deg > 0.0f) ? cfg->max_slope_deg : 45.0f;
    rmj_f32 max_slope_deg = clampf(raw_slope, 0.0f, 85.0f); /* prevent 1/cos(90) singularity */
    rmj_f32 step_height = (cfg && isfinite(cfg->step_height) && cfg->step_height > 0.0f) ? cfg->step_height : 0.35f;
    rmj_f32 skin = (cfg && isfinite(cfg->skin_width) && cfg->skin_width > 0.0f) ? cfg->skin_width : 0.02f;
    rmj_f32 min_ny = cosf(max_slope_deg * RMJ_DEG2RAD);

    memset(out_result, 0, sizeof(*out_result));
    out_result->ground_normal = rmj_v3(0.0f, 1.0f, 0.0f);

    rmj_vec3 start_pos = ch->position;
    rmj_vec3 move_delta = rmj_v3_scale(desired_velocity, dt);
    rmj_vec3 horiz_delta = rmj_v3(move_delta.x, 0.0f, move_delta.z);

    ch->position = rmj_v3_add(start_pos, move_delta);
    bool grounded = false, hit_wall = false;
    rmj_vec3 gn = rmj_v3(0.0f, 1.0f, 0.0f);
    (void)depenetrate_char(w, ch, min_ny, skin, &grounded, &gn, &hit_wall);

    rmj_f32 req_h = sqrtf(horiz_delta.x * horiz_delta.x + horiz_delta.z * horiz_delta.z);
    if (hit_wall && req_h > 1e-4f) {
        rmj_vec3 flat_pos = ch->position;
        rmj_f32 flat_prog = sqrtf((flat_pos.x - start_pos.x) * (flat_pos.x - start_pos.x) +
                                  (flat_pos.z - start_pos.z) * (flat_pos.z - start_pos.z));

        rmj_f32 foot_off = ch->leaves[0].half_height + ch->leaves[0].radius;
        rmj_phys_ray_hit head_hit;
        bool headroom_blocked = rmj_result_is_ok(rmj_physics_raycast(
            w, start_pos, rmj_v3(0.0f, 1.0f, 0.0f), foot_off + step_height, ch->mask, capsule_body, &head_hit)) && head_hit.hit;

        bool step_ok = false;
        if (!headroom_blocked) {
            rmj_vec3 step_pos = rmj_v3(start_pos.x, start_pos.y + step_height, start_pos.z);
            ch->position = rmj_v3_add(step_pos, horiz_delta);
            bool sg = false, sw = false;
            rmj_vec3 sgn = rmj_v3(0.0f, 1.0f, 0.0f);
            (void)depenetrate_char(w, ch, min_ny, skin, &sg, &sgn, &sw);

            rmj_f32 probe_dist = step_height + 0.1f;
            rmj_f32 cap_rad = ch->leaves[0].radius;
            rmj_vec3 hdir = rmj_v3(horiz_delta.x / req_h, 0.0f, horiz_delta.z / req_h);
            rmj_vec3 probes[2] = {
                ch->position,
                rmj_v3_add(ch->position, rmj_v3_scale(hdir, cap_rad * 0.9f))
            };
            bool found_step_surf = false;
            rmj_f32 best_land_y = -FLT_MAX;
            rmj_vec3 best_step_n = rmj_v3(0.0f, 1.0f, 0.0f);
            if (!sw) {
                for (int pi = 0; pi < 2; ++pi) {
                    rmj_phys_ray_hit hit;
                    if (rmj_result_is_ok(rmj_physics_raycast(w, probes[pi], rmj_v3(0.0f, -1.0f, 0.0f),
                                                             foot_off + probe_dist, ch->mask, capsule_body, &hit)) &&
                        hit.hit && hit.normal.y >= min_ny) {
                        rmj_f32 ly = hit.point.y + foot_off;
                        if (ly > best_land_y) { best_land_y = ly; best_step_n = hit.normal; found_step_surf = true; }
                    }
                }
            }
            if (found_step_surf) {
                rmj_f32 rise = best_land_y - start_pos.y;
                if (rise > 0.01f && rise <= step_height + 0.02f) {
                    rmj_f32 step_prog = sqrtf((ch->position.x - start_pos.x) * (ch->position.x - start_pos.x) +
                                              (ch->position.z - start_pos.z) * (ch->position.z - start_pos.z));
                    if (step_prog > flat_prog + 1e-4f) {
                        ch->position.y = best_land_y;
                        grounded = true;
                        gn = best_step_n;
                        hit_wall = false;
                        out_result->stepped_up = true;
                        step_ok = true;
                    }
                }
            }
        }
        if (!step_ok) ch->position = flat_pos;
    }

    if (!grounded) {
        rmj_f32 foot_off = ch->leaves[0].half_height + ch->leaves[0].radius;
        rmj_phys_ray_hit hit;
        if (rmj_result_is_ok(rmj_physics_raycast(w, ch->position, rmj_v3(0.0f, -1.0f, 0.0f),
                                                 foot_off + 0.08f, ch->mask, capsule_body, &hit)) &&
            hit.hit && hit.normal.y >= min_ny) {
            grounded = true;
            gn = hit.normal;
        }
    }

    ch->prev_position = start_pos;
    ch->world_aabb = rmj_phys_compute_body_aabb(ch, &ch->unbounded);
    body_sync_bvh(w, ch, rmj_v3_sub(ch->position, start_pos));
    wake_overlapping_bodies(w, ch->world_aabb, ch->unbounded, capsule_body.handle.index);
    out_result->final_position = ch->position;
    out_result->grounded = grounded;
    out_result->ground_normal = gn;
    out_result->hit_wall = hit_wall;
    return RMJ_OK;
}

/* ---- ECS Synchronization Helpers (ADR-005) ---- */

rmj_result rmj_ecs_register_physics_component(rmj_ecs_world* ecs, rmj_comp_id* out_id) {
    if (!ecs || !out_id) return RMJ_ERR_INVALID_ARG;
    rmj_comp_id existing = rmj_ecs_find_component(ecs, RMJ_PHYS_COMP_NAME);
    if (existing != RMJ_COMP_INVALID) { *out_id = existing; return RMJ_OK; }
    rmj_comp_desc d = RMJ_DESC_INIT(rmj_comp_desc);
    d.name = RMJ_PHYS_COMP_NAME;
    d.size = sizeof(rmj_comp_physics_body);
    d.alignment = _Alignof(rmj_comp_physics_body);
    return rmj_ecs_register_component(ecs, &d, out_id);
}

rmj_comp_id rmj_ecs_physics_comp_id(const rmj_ecs_world* ecs) {
    if (!ecs) return RMJ_COMP_INVALID;
    return rmj_ecs_find_component(ecs, RMJ_PHYS_COMP_NAME);
}

static rmj_quat quat_from_mat4_basis(rmj_mat4 m) {
    /* Extract orthonormalized basis columns from column-major mat4 */
    rmj_vec3 c0 = rmj_v3_norm_fallback(rmj_v3(m.m[0], m.m[1], m.m[2]), rmj_v3(1, 0, 0));
    rmj_vec3 c1 = rmj_v3_norm_fallback(rmj_v3(m.m[4], m.m[5], m.m[6]), rmj_v3(0, 1, 0));
    rmj_vec3 c2 = rmj_v3_norm_fallback(rmj_v3(m.m[8], m.m[9], m.m[10]), rmj_v3(0, 0, 1));
    rmj_f32 trace = c0.x + c1.y + c2.z;
    rmj_quat q;
    if (trace > 0.0f) {
        rmj_f32 s = sqrtf(trace + 1.0f) * 2.0f;
        q.w = 0.25f * s;
        q.x = (c1.z - c2.y) / s;
        q.y = (c2.x - c0.z) / s;
        q.z = (c0.y - c1.x) / s;
    } else if (c0.x > c1.y && c0.x > c2.z) {
        rmj_f32 s = sqrtf(1.0f + c0.x - c1.y - c2.z) * 2.0f;
        q.w = (c1.z - c2.y) / s;
        q.x = 0.25f * s;
        q.y = (c1.x + c0.y) / s;
        q.z = (c2.x + c0.z) / s;
    } else if (c1.y > c2.z) {
        rmj_f32 s = sqrtf(1.0f + c1.y - c0.x - c2.z) * 2.0f;
        q.w = (c2.x - c0.z) / s;
        q.x = (c1.x + c0.y) / s;
        q.y = 0.25f * s;
        q.z = (c2.y + c1.z) / s;
    } else {
        rmj_f32 s = sqrtf(1.0f + c2.z - c0.x - c1.y) * 2.0f;
        q.w = (c0.y - c1.x) / s;
        q.x = (c2.x + c0.z) / s;
        q.y = (c2.y + c1.z) / s;
        q.z = 0.25f * s;
    }
    return rmj_quat_norm(q);
}

rmj_result rmj_physics_sync_static_from_ecs(rmj_physics_world* w, rmj_ecs_world* ecs) {
    if (!w || !ecs) return RMJ_ERR_INVALID_ARG;
    rmj_comp_id pid = rmj_ecs_physics_comp_id(ecs);
    rmj_comp_id tid = rmj_ecs_transform_comp_id(ecs);
    if (pid == RMJ_COMP_INVALID || tid == RMJ_COMP_INVALID) return RMJ_OK;

    rmj_comp_id reads[2] = { pid, tid };
    rmj_ecs_query_desc qd = RMJ_DESC_INIT(rmj_ecs_query_desc);
    qd.read_comps = reads;
    qd.read_count = 2U;
    rmj_result pr = rmj_ecs_propagate_transforms(ecs);
    if (!rmj_result_is_ok(pr)) return pr;

    rmj_ecs_query_iter it;
    rmj_result r = rmj_ecs_query_begin(ecs, &qd, &it);
    if (!rmj_result_is_ok(r)) return r;
    while (rmj_ecs_query_next(&it)) {
        const rmj_comp_physics_body* pb = (const rmj_comp_physics_body*)rmj_ecs_get_const(ecs, it.current, pid);
        const rmj_comp_transform* tr = (const rmj_comp_transform*)rmj_ecs_get_const(ecs, it.current, tid);
        if (!pb || !tr || pb->type == RMJ_PHYS_BODY_DYNAMIC) continue;
        const rmj_phys_body* existing = get_body_const(w, pb->body);
        if (!existing) continue;

        /* Always read propagated world transform (correct for parented static/kinematic bodies) */
        rmj_vec3 wpos = rmj_v3(tr->world.m[12], tr->world.m[13], tr->world.m[14]);
        rmj_quat wrot = quat_from_mat4_basis(tr->world);
        rmj_f32 dpos_sq = rmj_v3_len_sq(rmj_v3_sub(wpos, existing->position));
        rmj_f32 qdot = fabsf(wrot.x * existing->rotation.x + wrot.y * existing->rotation.y +
                             wrot.z * existing->rotation.z + wrot.w * existing->rotation.w);
        if (dpos_sq > 1e-10f || qdot < 0.999999f) {
            (void)rmj_physics_body_set_pose(w, pb->body, wpos, wrot);
        }
    }
    rmj_ecs_query_end(&it);
    return RMJ_OK;
}

rmj_result rmj_physics_sync_to_ecs(const rmj_physics_world* w, rmj_ecs_world* ecs) {
    if (!w || !ecs) return RMJ_ERR_INVALID_ARG;
    rmj_comp_id pid = rmj_ecs_physics_comp_id(ecs);
    rmj_comp_id tid = rmj_ecs_transform_comp_id(ecs);
    rmj_comp_id hid = rmj_ecs_hierarchy_comp_id(ecs);
    if (pid == RMJ_COMP_INVALID || tid == RMJ_COMP_INVALID) return RMJ_OK;

    rmj_comp_id reads[1] = { pid };
    rmj_comp_id writes[1] = { tid };
    rmj_ecs_query_desc qd = RMJ_DESC_INIT(rmj_ecs_query_desc);
    qd.read_comps = reads;
    qd.read_count = 1U;
    qd.write_comps = writes;
    qd.write_count = 1U;
    rmj_ecs_query_iter it;
    rmj_result r = rmj_ecs_query_begin(ecs, &qd, &it);
    if (!rmj_result_is_ok(r)) return r;
    while (rmj_ecs_query_next(&it)) {
        const rmj_comp_physics_body* pb = (const rmj_comp_physics_body*)rmj_ecs_get_const(ecs, it.current, pid);
        rmj_comp_transform* tr = (rmj_comp_transform*)rmj_ecs_get(ecs, it.current, tid);
        if (!pb || !tr || !pb->sync_to_ecs) continue;
        rmj_phys_body_state st;
        if (rmj_result_is_ok(rmj_physics_body_get_state(w, pb->body, &st))) {
            rmj_vec3 local_pos = st.position;
            rmj_quat local_rot = st.rotation;
            if (hid != RMJ_COMP_INVALID) {
                const rmj_comp_hierarchy* hi = (const rmj_comp_hierarchy*)rmj_ecs_get_const(ecs, it.current, hid);
                if (hi && rmj_handle_is_valid(hi->parent.handle)) {
                    const rmj_comp_transform* ptr = (const rmj_comp_transform*)rmj_ecs_get_const(ecs, hi->parent, tid);
                    if (ptr) {
                        rmj_mat4 p_inv;
                        if (rmj_mat4_inverse(ptr->world, &p_inv)) {
                            local_pos = rmj_mat4_transform_point(p_inv, st.position);
                            rmj_mat4 bworld = rmj_mat4_from_trs(st.position, st.rotation, rmj_v3(1.0f, 1.0f, 1.0f));
                            rmj_mat4 blocal = rmj_mat4_mul(p_inv, bworld);
                            local_rot = quat_from_mat4_basis(blocal);
                        }
                    }
                }
            }
            rmj_f32 dpos_sq = rmj_v3_len_sq(rmj_v3_sub(local_pos, tr->local.pos));
            rmj_f32 qdot = fabsf(local_rot.x * tr->local.rot.x + local_rot.y * tr->local.rot.y +
                                 local_rot.z * tr->local.rot.z + local_rot.w * tr->local.rot.w);
            if (dpos_sq > 1e-10f || qdot < 0.999999f) {
                tr->local.pos = local_pos;
                tr->local.rot = local_rot;
                (void)rmj_ecs_mark_transform_dirty(ecs, it.current);
            }
        }
    }
    rmj_ecs_query_end(&it);
    return rmj_ecs_propagate_transforms(ecs);
}

static bool dbvt_can_shift(const rmj_dbvt* tree, rmj_vec3 delta) {
    if (!tree || !tree->nodes) return true;
    for (rmj_u32 i = 0U; i < tree->cap; ++i) {
        if (tree->nodes[i].height < 0) continue;
        if (!v3_finite(rmj_v3_sub(tree->nodes[i].box.min, delta)) ||
            !v3_finite(rmj_v3_sub(tree->nodes[i].box.max, delta))) {
            return false;
        }
    }
    return true;
}

static bool body_is_standalone_plane(const rmj_phys_body* b) {
    return b->root_shape_type == RMJ_PHYS_SHAPE_PLANE &&
           b->leaf_count == 1U && b->leaves &&
           b->leaves[0].type == RMJ_PHYS_SHAPE_PLANE;
}

bool rmj_physics_can_shift_origin(const rmj_physics_world* w, rmj_vec3 delta) {
    if (!w || !v3_finite(delta)) return false;
    if (delta.x == 0.0f && delta.y == 0.0f && delta.z == 0.0f) return true;

    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        const rmj_phys_body* b = &w->bodies[i];
        if (!b->active) continue;
        if (body_is_standalone_plane(b)) {
            const rmj_phys_shape_owned* leaf = &b->leaves[0];
            rmj_vec3 wn = rmj_quat_rotate_v3(rmj_quat_mul(b->rotation, leaf->local_rot), leaf->plane_normal);
            if (!isfinite(leaf->plane_distance - rmj_v3_dot(wn, delta))) return false;
            continue;
        }
        if (!v3_finite(rmj_v3_sub(b->position, delta)) ||
            !v3_finite(rmj_v3_sub(b->prev_position, delta))) {
            return false;
        }
        if (!b->unbounded) {
            if (!v3_finite(rmj_v3_sub(b->world_aabb.min, delta)) ||
                !v3_finite(rmj_v3_sub(b->world_aabb.max, delta))) {
                return false;
            }
        }
    }
    if (!dbvt_can_shift(&w->dynamic_bvh, delta) || !dbvt_can_shift(&w->static_bvh, delta)) {
        return false;
    }
    for (rmj_u32 i = 0U; i < w->contact_count; ++i) {
        if (!v3_finite(rmj_v3_sub(w->contacts[i].point, delta))) return false;
    }
    for (rmj_u32 i = 0U; i < w->prev_pair_count; ++i) {
        const rmj_phys_pair_prev* p = &w->prev_pairs[i];
        for (rmj_u32 k = 0U; k < p->warm_count; ++k) {
            if (!v3_finite(rmj_v3_sub(p->warm[k].point, delta))) return false;
        }
    }
    for (rmj_u32 i = 0U; i < w->event_count; ++i) {
        if (w->events[i].phase != RMJ_PHYS_CONTACT_EXIT &&
            !v3_finite(rmj_v3_sub(w->events[i].point, delta))) {
            return false;
        }
    }
    for (rmj_u32 i = 0U; i < w->destruct_count; ++i) {
        if (!v3_finite(rmj_v3_sub(w->destruct_events[i].point, delta))) return false;
    }
    for (rmj_u32 i = 0U; i < w->max_vehicles; ++i) {
        const rmj_phys_vehicle* v = &w->vehicles[i];
        if (!v->active) continue;
        for (rmj_u32 k = 0U; k < v->wheel_count; ++k) {
            if (v->states[k].grounded &&
                !v3_finite(rmj_v3_sub(v->states[k].contact_point, delta))) {
                return false;
            }
        }
    }
    return true;
}

rmj_result rmj_physics_shift_origin(rmj_physics_world* w, rmj_vec3 delta) {
    if (!rmj_physics_can_shift_origin(w, delta)) return RMJ_ERR_INVALID_ARG;
    if (delta.x == 0.0f && delta.y == 0.0f && delta.z == 0.0f) return RMJ_OK;

    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        rmj_phys_body* b = &w->bodies[i];
        if (!b->active) continue;
        if (body_is_standalone_plane(b)) {
            rmj_phys_shape_owned* leaf = &b->leaves[0];
            rmj_vec3 wn = rmj_quat_rotate_v3(rmj_quat_mul(b->rotation, leaf->local_rot), leaf->plane_normal);
            leaf->plane_distance -= rmj_v3_dot(wn, delta);
            continue;
        }
        b->position = rmj_v3_sub(b->position, delta);
        b->prev_position = rmj_v3_sub(b->prev_position, delta);
        if (!b->unbounded) {
            b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded);
        }
    }
    rmj_dbvt_shift(&w->dynamic_bvh, delta);
    rmj_dbvt_shift(&w->static_bvh, delta);

    for (rmj_u32 i = 0U; i < w->contact_count; ++i) {
        w->contacts[i].point = rmj_v3_sub(w->contacts[i].point, delta);
    }
    for (rmj_u32 i = 0U; i < w->prev_pair_count; ++i) {
        rmj_phys_pair_prev* p = &w->prev_pairs[i];
        for (rmj_u32 k = 0U; k < p->warm_count; ++k) {
            p->warm[k].point = rmj_v3_sub(p->warm[k].point, delta);
        }
    }
    for (rmj_u32 i = 0U; i < w->event_count; ++i) {
        if (w->events[i].phase != RMJ_PHYS_CONTACT_EXIT) {
            w->events[i].point = rmj_v3_sub(w->events[i].point, delta);
        }
    }
    for (rmj_u32 i = 0U; i < w->destruct_count; ++i) {
        w->destruct_events[i].point = rmj_v3_sub(w->destruct_events[i].point, delta);
    }
    for (rmj_u32 i = 0U; i < w->max_vehicles; ++i) {
        rmj_phys_vehicle* v = &w->vehicles[i];
        if (!v->active) continue;
        for (rmj_u32 k = 0U; k < v->wheel_count; ++k) {
            if (v->states[k].grounded) {
                v->states[k].contact_point = rmj_v3_sub(v->states[k].contact_point, delta);
            }
        }
    }
    return RMJ_OK;
}

/* ---- Pure C11 Zero-Allocation Debug Visualization ---- */

static inline void dbg_emit_line(rmj_phys_debug_line_fn emit_fn, void* ud, rmj_u32* count,
                                 rmj_vec3 a, rmj_vec3 b, rmj_u32 color) {
    (*count)++;
    if (emit_fn) {
        rmj_phys_debug_line ln;
        ln.a = a;
        ln.b = b;
        ln.color_rgba = color;
        emit_fn(&ln, ud);
    }
}

static void dbg_emit_box_corners(rmj_phys_debug_line_fn emit_fn, void* ud, rmj_u32* count,
                                 const rmj_vec3 c[8], rmj_u32 color) {
    static const rmj_u8 edges[12][2] = {
        {0,1},{1,3},{3,2},{2,0},
        {4,5},{5,7},{7,6},{6,4},
        {0,4},{1,5},{2,6},{3,7}
    };
    for (rmj_u32 e = 0U; e < 12U; ++e) {
        dbg_emit_line(emit_fn, ud, count, c[edges[e][0]], c[edges[e][1]], color);
    }
}

static void dbg_emit_aabb(rmj_phys_debug_line_fn emit_fn, void* ud, rmj_u32* count,
                          rmj_aabb box, rmj_u32 color) {
    rmj_vec3 c[8];
    for (rmj_u32 i = 0U; i < 8U; ++i) {
        c[i] = rmj_v3((i & 1U) ? box.max.x : box.min.x,
                      (i & 2U) ? box.max.y : box.min.y,
                      (i & 4U) ? box.max.z : box.min.z);
    }
    dbg_emit_box_corners(emit_fn, ud, count, c, color);
}

static void dbg_emit_circle(rmj_phys_debug_line_fn emit_fn, void* ud, rmj_u32* count,
                            rmj_vec3 center, rmj_vec3 u, rmj_vec3 v, rmj_f32 radius,
                            rmj_u32 segs, rmj_u32 color) {
    const rmj_f32 step = 6.283185307f / (rmj_f32)segs;
    rmj_vec3 prev = rmj_v3_add(center, rmj_v3_scale(u, radius));
    for (rmj_u32 i = 1U; i <= segs; ++i) {
        rmj_f32 ang = (i == segs) ? 0.0f : (rmj_f32)i * step;
        rmj_vec3 next = rmj_v3_add(center,
            rmj_v3_add(rmj_v3_scale(u, cosf(ang) * radius),
                       rmj_v3_scale(v, sinf(ang) * radius)));
        dbg_emit_line(emit_fn, ud, count, prev, next, color);
        prev = next;
    }
}

static void dbg_emit_arc(rmj_phys_debug_line_fn emit_fn, void* ud, rmj_u32* count,
                         rmj_vec3 center, rmj_vec3 u, rmj_vec3 v, rmj_f32 radius,
                         rmj_f32 start_rad, rmj_f32 end_rad, rmj_u32 segs, rmj_u32 color) {
    const rmj_f32 step = (end_rad - start_rad) / (rmj_f32)segs;
    rmj_vec3 prev = rmj_v3_add(center,
        rmj_v3_add(rmj_v3_scale(u, cosf(start_rad) * radius),
                   rmj_v3_scale(v, sinf(start_rad) * radius)));
    for (rmj_u32 i = 1U; i <= segs; ++i) {
        rmj_f32 ang = (i == segs) ? end_rad : start_rad + (rmj_f32)i * step;
        rmj_vec3 next = rmj_v3_add(center,
            rmj_v3_add(rmj_v3_scale(u, cosf(ang) * radius),
                       rmj_v3_scale(v, sinf(ang) * radius)));
        dbg_emit_line(emit_fn, ud, count, prev, next, color);
        prev = next;
    }
}

static void dbg_emit_leaf(rmj_phys_debug_line_fn emit_fn, void* ud, rmj_u32* count,
                          const rmj_phys_body* b, const rmj_phys_shape_owned* leaf,
                          rmj_u32 color) {
    rmj_vec3 wp;
    rmj_quat wr;
    rmj_phys_leaf_world_pose(b, leaf, &wp, &wr);
    const rmj_vec3 ax = rmj_quat_rotate_v3(wr, rmj_v3(1.0f, 0.0f, 0.0f));
    const rmj_vec3 ay = rmj_quat_rotate_v3(wr, rmj_v3(0.0f, 1.0f, 0.0f));
    const rmj_vec3 az = rmj_quat_rotate_v3(wr, rmj_v3(0.0f, 0.0f, 1.0f));

    switch (leaf->type) {
    case RMJ_PHYS_SHAPE_SPHERE: {
        const rmj_u32 segs = 16U;
        dbg_emit_circle(emit_fn, ud, count, wp, ax, ay, leaf->radius, segs, color);
        dbg_emit_circle(emit_fn, ud, count, wp, ay, az, leaf->radius, segs, color);
        dbg_emit_circle(emit_fn, ud, count, wp, az, ax, leaf->radius, segs, color);
    } break;
    case RMJ_PHYS_SHAPE_BOX: {
        rmj_vec3 c[8];
        for (rmj_u32 i = 0U; i < 8U; ++i) {
            rmj_vec3 lp = rmj_v3((i & 1U) ? leaf->half_extents.x : -leaf->half_extents.x,
                                 (i & 2U) ? leaf->half_extents.y : -leaf->half_extents.y,
                                 (i & 4U) ? leaf->half_extents.z : -leaf->half_extents.z);
            c[i] = rmj_v3_add(wp, rmj_quat_rotate_v3(wr, lp));
        }
        dbg_emit_box_corners(emit_fn, ud, count, c, color);
    } break;
    case RMJ_PHYS_SHAPE_CAPSULE: {
        const rmj_u32 segs = 12U;
        const rmj_vec3 top = rmj_v3_add(wp, rmj_v3_scale(ay, leaf->half_height));
        const rmj_vec3 bot = rmj_v3_sub(wp, rmj_v3_scale(ay, leaf->half_height));
        dbg_emit_circle(emit_fn, ud, count, top, ax, az, leaf->radius, segs, color);
        dbg_emit_circle(emit_fn, ud, count, bot, ax, az, leaf->radius, segs, color);
        dbg_emit_line(emit_fn, ud, count,
            rmj_v3_add(top, rmj_v3_scale(ax, leaf->radius)),
            rmj_v3_add(bot, rmj_v3_scale(ax, leaf->radius)), color);
        dbg_emit_line(emit_fn, ud, count,
            rmj_v3_sub(top, rmj_v3_scale(ax, leaf->radius)),
            rmj_v3_sub(bot, rmj_v3_scale(ax, leaf->radius)), color);
        dbg_emit_line(emit_fn, ud, count,
            rmj_v3_add(top, rmj_v3_scale(az, leaf->radius)),
            rmj_v3_add(bot, rmj_v3_scale(az, leaf->radius)), color);
        dbg_emit_line(emit_fn, ud, count,
            rmj_v3_sub(top, rmj_v3_scale(az, leaf->radius)),
            rmj_v3_sub(bot, rmj_v3_scale(az, leaf->radius)), color);
        dbg_emit_arc(emit_fn, ud, count, top, ax, ay, leaf->radius, 0.0f, 3.14159265f, 8U, color);
        dbg_emit_arc(emit_fn, ud, count, top, az, ay, leaf->radius, 0.0f, 3.14159265f, 8U, color);
        dbg_emit_arc(emit_fn, ud, count, bot, ax, ay, leaf->radius, 3.14159265f, 6.283185307f, 8U, color);
        dbg_emit_arc(emit_fn, ud, count, bot, az, ay, leaf->radius, 3.14159265f, 6.283185307f, 8U, color);
    } break;
    case RMJ_PHYS_SHAPE_PLANE: {
        rmj_vec3 wn = rmj_v3_norm_fallback(rmj_quat_rotate_v3(wr, leaf->plane_normal), rmj_v3(0.0f, 1.0f, 0.0f));
        rmj_vec3 t0, t1;
        build_tangent_basis(wn, &t0, &t1);
        rmj_vec3 origin = rmj_v3_add(wp, rmj_v3_scale(wn, leaf->plane_distance));
        const rmj_f32 extent = 10.0f;
        const int lines = 4;
        for (int k = -lines; k <= lines; ++k) {
            rmj_f32 off = (rmj_f32)k * (extent / (rmj_f32)lines);
            rmj_vec3 p0 = rmj_v3_add(origin, rmj_v3_add(rmj_v3_scale(t0, off), rmj_v3_scale(t1, -extent)));
            rmj_vec3 p1 = rmj_v3_add(origin, rmj_v3_add(rmj_v3_scale(t0, off), rmj_v3_scale(t1, extent)));
            dbg_emit_line(emit_fn, ud, count, p0, p1, color);
            rmj_vec3 q0 = rmj_v3_add(origin, rmj_v3_add(rmj_v3_scale(t1, off), rmj_v3_scale(t0, -extent)));
            rmj_vec3 q1 = rmj_v3_add(origin, rmj_v3_add(rmj_v3_scale(t1, off), rmj_v3_scale(t0, extent)));
            dbg_emit_line(emit_fn, ud, count, q0, q1, color);
        }
        dbg_emit_line(emit_fn, ud, count, origin, rmj_v3_add(origin, rmj_v3_scale(wn, 1.0f)), color);
    } break;
    case RMJ_PHYS_SHAPE_HEIGHTFIELD: {
        if (!leaf->hf_heights || leaf->hf_width < 2U || leaf->hf_depth < 2U) break;
        const rmj_u32 stride_x = (leaf->hf_width > 32U) ? ((leaf->hf_width + 31U) / 32U) : 1U;
        const rmj_u32 stride_z = (leaf->hf_depth > 32U) ? ((leaf->hf_depth + 31U) / 32U) : 1U;
        for (rmj_u32 z = 0U; ; ) {
            for (rmj_u32 x = 0U; ; ) {
                rmj_vec3 lp = rmj_v3((rmj_f32)x * leaf->hf_cell_x,
                                     leaf->hf_heights[z * leaf->hf_width + x] * leaf->hf_scale,
                                     (rmj_f32)z * leaf->hf_cell_z);
                rmj_vec3 p = rmj_v3_add(wp, rmj_quat_rotate_v3(wr, lp));
                if (x + 1U < leaf->hf_width) {
                    rmj_u32 nx = x + stride_x;
                    if (nx >= leaf->hf_width) nx = leaf->hf_width - 1U;
                    rmj_vec3 lpx = rmj_v3((rmj_f32)nx * leaf->hf_cell_x,
                                          leaf->hf_heights[z * leaf->hf_width + nx] * leaf->hf_scale,
                                          (rmj_f32)z * leaf->hf_cell_z);
                    dbg_emit_line(emit_fn, ud, count, p, rmj_v3_add(wp, rmj_quat_rotate_v3(wr, lpx)), color);
                }
                if (z + 1U < leaf->hf_depth) {
                    rmj_u32 nz = z + stride_z;
                    if (nz >= leaf->hf_depth) nz = leaf->hf_depth - 1U;
                    rmj_vec3 lpz = rmj_v3((rmj_f32)x * leaf->hf_cell_x,
                                          leaf->hf_heights[nz * leaf->hf_width + x] * leaf->hf_scale,
                                          (rmj_f32)nz * leaf->hf_cell_z);
                    dbg_emit_line(emit_fn, ud, count, p, rmj_v3_add(wp, rmj_quat_rotate_v3(wr, lpz)), color);
                }
                if (x == leaf->hf_width - 1U) break;
                x += stride_x;
                if (x >= leaf->hf_width) x = leaf->hf_width - 1U;
            }
            if (z == leaf->hf_depth - 1U) break;
            z += stride_z;
            if (z >= leaf->hf_depth) z = leaf->hf_depth - 1U;
        }
    } break;
    case RMJ_PHYS_SHAPE_CONVEX_HULL: {
        rmj_vec3 c[8];
        for (rmj_u32 i = 0U; i < 8U; ++i) {
            rmj_vec3 lp = rmj_v3((i & 1U) ? leaf->local_bounds.max.x : leaf->local_bounds.min.x,
                                 (i & 2U) ? leaf->local_bounds.max.y : leaf->local_bounds.min.y,
                                 (i & 4U) ? leaf->local_bounds.max.z : leaf->local_bounds.min.z);
            c[i] = rmj_v3_add(wp, rmj_quat_rotate_v3(wr, lp));
        }
        dbg_emit_box_corners(emit_fn, ud, count, c, color);
        if (leaf->convex_pts && leaf->convex_count > 1U) {
            rmj_u32 step = (leaf->convex_count > 64U) ? ((leaf->convex_count + 63U) / 64U) : 1U;
            rmj_vec3 center_l = rmj_v3_scale(rmj_v3_add(leaf->local_bounds.min, leaf->local_bounds.max), 0.5f);
            rmj_vec3 center_w = rmj_v3_add(wp, rmj_quat_rotate_v3(wr, center_l));
            for (rmj_u32 i = 0U; i < leaf->convex_count; i += step) {
                rmj_vec3 pv = rmj_v3_add(wp, rmj_quat_rotate_v3(wr, leaf->convex_pts[i]));
                dbg_emit_line(emit_fn, ud, count, center_w, pv, color);
            }
        }
    } break;
    case RMJ_PHYS_SHAPE_TRI_MESH: {
        if (!leaf->tri_verts || !leaf->tri_indices || leaf->tri_index_count < 3U) break;
        const rmj_u32 tri_count = leaf->tri_index_count / 3U;
        const rmj_u32 stride = (tri_count > 256U) ? ((tri_count + 255U) / 256U) : 1U;
        for (rmj_u32 t = 0U; t < tri_count; t += stride) {
            rmj_vec3 v0 = rmj_v3_add(wp, rmj_quat_rotate_v3(wr, leaf->tri_verts[leaf->tri_indices[t * 3U + 0U]]));
            rmj_vec3 v1 = rmj_v3_add(wp, rmj_quat_rotate_v3(wr, leaf->tri_verts[leaf->tri_indices[t * 3U + 1U]]));
            rmj_vec3 v2 = rmj_v3_add(wp, rmj_quat_rotate_v3(wr, leaf->tri_verts[leaf->tri_indices[t * 3U + 2U]]));
            dbg_emit_line(emit_fn, ud, count, v0, v1, color);
            dbg_emit_line(emit_fn, ud, count, v1, v2, color);
            dbg_emit_line(emit_fn, ud, count, v2, v0, color);
        }
    } break;
    case RMJ_PHYS_SHAPE_COMPOUND:
    default:
        break;
    }
}

rmj_u32 rmj_physics_debug_draw(const rmj_physics_world* w,
                               rmj_u32 flags,
                               rmj_phys_debug_line_fn emit_fn,
                               void* user_data) {
    if (!w || flags == 0U) return 0U;
    rmj_u32 count = 0U;

    if (flags & (RMJ_PHYS_DEBUG_SHAPES | RMJ_PHYS_DEBUG_AABBS)) {
        for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
            const rmj_phys_body* b = &w->bodies[i];
            if (!b->active) continue;
            rmj_u32 color = 0x33EE66FFU; /* dynamic awake: green */
            if (b->is_trigger) {
                color = 0xFFEE33FFU; /* trigger: yellow */
            } else if (b->type == RMJ_PHYS_BODY_STATIC) {
                color = 0x8899AAFFU; /* static: slate */
            } else if (b->type == RMJ_PHYS_BODY_KINEMATIC) {
                color = 0x33CCFFFFU; /* kinematic: cyan */
            } else if (b->sleeping) {
                color = 0x557799FFU; /* sleeping: muted blue */
            }
            if (flags & RMJ_PHYS_DEBUG_SHAPES) {
                for (rmj_u32 li = 0U; li < b->leaf_count; ++li) {
                    dbg_emit_leaf(emit_fn, user_data, &count, b, &b->leaves[li], color);
                }
            }
            if ((flags & RMJ_PHYS_DEBUG_AABBS) && !b->unbounded) {
                dbg_emit_aabb(emit_fn, user_data, &count, b->world_aabb, color);
            }
        }
    }

    if (flags & RMJ_PHYS_DEBUG_CONTACTS) {
        for (rmj_u32 i = 0U; i < w->contact_count; ++i) {
            const rmj_phys_contact* c = &w->contacts[i];
            const rmj_f32 s = 0.08f;
            dbg_emit_line(emit_fn, user_data, &count,
                rmj_v3_sub(c->point, rmj_v3(s, 0.0f, 0.0f)),
                rmj_v3_add(c->point, rmj_v3(s, 0.0f, 0.0f)), 0xFF5522FFU);
            dbg_emit_line(emit_fn, user_data, &count,
                rmj_v3_sub(c->point, rmj_v3(0.0f, s, 0.0f)),
                rmj_v3_add(c->point, rmj_v3(0.0f, s, 0.0f)), 0xFF5522FFU);
            dbg_emit_line(emit_fn, user_data, &count,
                rmj_v3_sub(c->point, rmj_v3(0.0f, 0.0f, s)),
                rmj_v3_add(c->point, rmj_v3(0.0f, 0.0f, s)), 0xFF5522FFU);
            dbg_emit_line(emit_fn, user_data, &count,
                c->point, rmj_v3_add(c->point, rmj_v3_scale(c->normal, 0.35f)), 0xFFDD22FFU);
        }
    }

    if (flags & RMJ_PHYS_DEBUG_JOINTS) {
        for (rmj_u32 i = 0U; i < w->max_joints; ++i) {
            const rmj_phys_joint* j = &w->joints[i];
            if (!j->active && !j->broken) continue;
            const rmj_phys_body* a = get_body_const(w, j->body_a);
            const rmj_phys_body* b = get_body_const(w, j->body_b);
            if (!a || !b) continue;
            rmj_vec3 pa = rmj_v3_add(a->position, rmj_quat_rotate_v3(a->rotation, j->local_anchor_a));
            rmj_vec3 pb = rmj_v3_add(b->position, rmj_quat_rotate_v3(b->rotation, j->local_anchor_b));
            rmj_u32 col = j->broken ? 0xFF2222FFU : 0xCC44FFFFU;
            dbg_emit_line(emit_fn, user_data, &count, pa, pb, col);
            rmj_vec3 w_ax_a = rmj_quat_rotate_v3(a->rotation, j->local_axis_a);
            dbg_emit_line(emit_fn, user_data, &count, pa, rmj_v3_add(pa, rmj_v3_scale(w_ax_a, 0.4f)), col);
        }
    }

    if (flags & RMJ_PHYS_DEBUG_VEHICLES) {
        for (rmj_u32 i = 0U; i < w->max_vehicles; ++i) {
            const rmj_phys_vehicle* v = &w->vehicles[i];
            if (!v->active) continue;
            const rmj_phys_body* ch = get_body_const(w, v->chassis);
            if (!ch) continue;
            const rmj_vec3 up_w = rmj_quat_rotate_v3(ch->rotation, rmj_v3(0.0f, 1.0f, 0.0f));
            const rmj_vec3 down_w = rmj_v3_scale(up_w, -1.0f);
            for (rmj_u32 k = 0U; k < v->wheel_count; ++k) {
                const rmj_phys_wheel_desc* wd = &v->wheels[k];
                const rmj_phys_wheel_state* ws = &v->states[k];
                rmj_vec3 hp = rmj_v3_add(ch->position, rmj_quat_rotate_v3(ch->rotation, wd->hardpoint_local));
                rmj_vec3 end = ws->grounded
                    ? ws->contact_point
                    : rmj_v3_add(hp, rmj_v3_scale(down_w, wd->rest_length + wd->wheel_radius));
                dbg_emit_line(emit_fn, user_data, &count, hp, end, ws->grounded ? 0x22FFAAFFU : 0xFF8833FFU);
                if (ws->grounded) {
                    dbg_emit_line(emit_fn, user_data, &count,
                        ws->contact_point, rmj_v3_add(ws->contact_point, rmj_v3_scale(ws->contact_normal, 0.4f)),
                        0xFFFF44FFU);
                }
                rmj_vec3 w_fwd_local = rmj_quat_rotate_v3(
                    rmj_quat_from_axis_angle(rmj_v3(0.0f, 1.0f, 0.0f), ws->steer_angle_rad),
                    rmj_v3(0.0f, 0.0f, -1.0f));
                rmj_vec3 w_fwd = rmj_quat_rotate_v3(ch->rotation, w_fwd_local);
                rmj_vec3 hub = rmj_v3_add(hp, rmj_v3_scale(down_w, wd->rest_length - ws->compression));
                dbg_emit_line(emit_fn, user_data, &count,
                    rmj_v3_sub(hub, rmj_v3_scale(w_fwd, wd->wheel_radius)),
                    rmj_v3_add(hub, rmj_v3_scale(w_fwd, wd->wheel_radius)), 0x44AAFFFFU);
            }
        }
    }

    if (flags & RMJ_PHYS_DEBUG_BVH) {
        count += rmj_dbvt_debug_draw(&w->dynamic_bvh, 0x00FFAA88U, emit_fn, user_data);
        count += rmj_dbvt_debug_draw(&w->static_bvh,  0x6688AA88U, emit_fn, user_data);
    }

    return count;
}
