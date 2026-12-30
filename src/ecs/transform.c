#include "ramanuj/ecs/transform.h"

#include <math.h>
#include <string.h>

#define RMJ_COMP_NAME_TRANSFORM "rmj_transform"
#define RMJ_COMP_NAME_HIERARCHY "rmj_hierarchy"

#define RMJ_ECS_MAX_HIERARCHY_DEPTH 4096U

static rmj_result mark_subtree_dirty_and_depth(rmj_ecs_world* w, rmj_entity root, rmj_u32 root_depth) {
    rmj_comp_id tid = rmj_ecs_transform_comp_id(w);
    rmj_comp_id hid = rmj_ecs_hierarchy_comp_id(w);
    if (hid == RMJ_COMP_INVALID) return RMJ_OK;

    const rmj_allocator* alloc = rmj_ecs_world_allocator(w);
    rmj_u32 max_visits = rmj_ecs_entity_count(w);
    if (max_visits < UINT32_MAX) max_visits += 1U;

    rmj_entity inline_e[64];
    rmj_u32 inline_d[64];
    rmj_entity* stack_e = inline_e;
    rmj_u32* stack_d = inline_d;
    rmj_u32 cap = 64U;
    rmj_u32 top = 0U;
    bool heap = false;
    rmj_result res = RMJ_OK;

    stack_e[top] = root;
    stack_d[top] = root_depth;
    top++;

    rmj_u32 visits = 0U;
    while (top > 0U && visits < max_visits) {
        visits++;
        top--;
        rmj_entity cur = stack_e[top];
        rmj_u32 d = stack_d[top];
        rmj_comp_transform* tr = (rmj_comp_transform*)rmj_ecs_get(w, cur, tid);
        if (tr) tr->dirty = true;
        rmj_comp_hierarchy* hi = (rmj_comp_hierarchy*)rmj_ecs_get(w, cur, hid);
        if (!hi) continue;
        hi->depth = d;

        if (d >= RMJ_ECS_MAX_HIERARCHY_DEPTH && rmj_entity_is_valid(hi->first_child)) {
            res = RMJ_ERR_CAPACITY;
            continue;
        }
        rmj_u32 child_d = d + 1U;
        rmj_entity ch = hi->first_child;
        rmj_u32 sib_guard = 0U;
        while (rmj_entity_is_valid(ch) && sib_guard < max_visits) {
            sib_guard++;
            rmj_comp_hierarchy* chi = (rmj_comp_hierarchy*)rmj_ecs_get(w, ch, hid);
            if (!chi) break;
            if (top >= cap) {
                rmj_u32 new_cap = (cap <= UINT32_MAX / 2U) ? (cap * 2U) : cap;
                if (new_cap == cap) { res = RMJ_ERR_CAPACITY; break; }
                rmj_usize eb = 0U, db = 0U;
                if (!rmj_mul_size_checked((rmj_usize)new_cap, sizeof(rmj_entity), &eb) ||
                    !rmj_mul_size_checked((rmj_usize)new_cap, sizeof(rmj_u32), &db)) {
                    res = RMJ_ERR_CAPACITY;
                    break;
                }
                rmj_entity* ne = (rmj_entity*)rmj_alloc_aligned(
                    alloc, eb, _Alignof(rmj_entity), RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS
                );
                rmj_u32* nd = (rmj_u32*)rmj_alloc_aligned(
                    alloc, db, _Alignof(rmj_u32), RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS
                );
                if (!ne || !nd) {
                    if (ne) rmj_free_aligned(alloc, ne, eb, RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS);
                    if (nd) rmj_free_aligned(alloc, nd, db, RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS);
                    res = RMJ_ERR_OUT_OF_MEMORY;
                    break;
                }
                memcpy(ne, stack_e, sizeof(rmj_entity) * (rmj_usize)top);
                memcpy(nd, stack_d, sizeof(rmj_u32) * (rmj_usize)top);
                if (heap) {
                    rmj_free_aligned(alloc, stack_e, sizeof(rmj_entity) * (rmj_usize)cap,
                                     RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS);
                    rmj_free_aligned(alloc, stack_d, sizeof(rmj_u32) * (rmj_usize)cap,
                                     RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS);
                }
                stack_e = ne;
                stack_d = nd;
                cap = new_cap;
                heap = true;
            }
            stack_e[top] = ch;
            stack_d[top] = child_d;
            top++;
            ch = chi->next_sibling;
        }
    }

    if (heap) {
        rmj_free_aligned(alloc, stack_e, sizeof(rmj_entity) * (rmj_usize)cap,
                         RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS);
        rmj_free_aligned(alloc, stack_d, sizeof(rmj_u32) * (rmj_usize)cap,
                         RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS);
    }
    return res;
}

static void detach_from_parent_list(rmj_ecs_world* w, rmj_comp_id hid, rmj_entity child, rmj_comp_hierarchy* chi) {
    if (!rmj_entity_is_valid(chi->parent)) return;
    rmj_comp_hierarchy* phi = (rmj_comp_hierarchy*)rmj_ecs_get(w, chi->parent, hid);
    if (phi) {
        rmj_entity prev = RMJ_ENTITY_INVALID;
        rmj_entity cur = phi->first_child;
        rmj_u32 limit = rmj_ecs_entity_count(w);
        if (limit < UINT32_MAX) limit += 1U;
        rmj_u32 steps = 0U;
        while (rmj_entity_is_valid(cur) && steps < limit) {
            steps++;
            rmj_comp_hierarchy* cur_h = (rmj_comp_hierarchy*)rmj_ecs_get(w, cur, hid);
            if (!cur_h) break;
            if (rmj_entity_eq(cur, child)) {
                if (rmj_entity_is_valid(prev)) {
                    rmj_comp_hierarchy* prev_h = (rmj_comp_hierarchy*)rmj_ecs_get(w, prev, hid);
                    if (prev_h) prev_h->next_sibling = cur_h->next_sibling;
                } else {
                    phi->first_child = cur_h->next_sibling;
                }
                break;
            }
            prev = cur;
            cur = cur_h->next_sibling;
        }
    }
    chi->parent = RMJ_ENTITY_INVALID;
    chi->next_sibling = RMJ_ENTITY_INVALID;
}

static void on_hierarchy_destroy(void* comp_ptr, rmj_entity entity, void* user_data) {
    rmj_ecs_world* w = (rmj_ecs_world*)user_data;
    rmj_comp_hierarchy* hi = (rmj_comp_hierarchy*)comp_ptr;
    rmj_comp_id hid = rmj_ecs_hierarchy_comp_id(w);
    if (!w || !hi || hid == RMJ_COMP_INVALID) return;

    detach_from_parent_list(w, hid, entity, hi);

    /* Orphan children cleanly so no child retains a stale parent handle */
    rmj_entity ch = hi->first_child;
    rmj_u32 limit = rmj_ecs_entity_count(w);
    if (limit < UINT32_MAX) limit += 1U;
    rmj_u32 steps = 0U;
    while (rmj_entity_is_valid(ch) && steps < limit) {
        steps++;
        rmj_comp_hierarchy* chi = (rmj_comp_hierarchy*)rmj_ecs_get(w, ch, hid);
        if (!chi) break;
        rmj_entity next = chi->next_sibling;
        chi->parent = RMJ_ENTITY_INVALID;
        chi->next_sibling = RMJ_ENTITY_INVALID;
        (void)mark_subtree_dirty_and_depth(w, ch, 0U);
        ch = next;
    }
    hi->first_child = RMJ_ENTITY_INVALID;
}

rmj_result rmj_ecs_register_transform_components(
    rmj_ecs_world* w,
    rmj_comp_id* out_transform_id,
    rmj_comp_id* out_hierarchy_id
) {
    if (!w) return RMJ_ERR_INVALID_ARG;
    rmj_comp_id tid = rmj_ecs_find_component(w, RMJ_COMP_NAME_TRANSFORM);
    if (tid == RMJ_COMP_INVALID) {
        rmj_comp_desc td = RMJ_DESC_INIT(rmj_comp_desc);
        td.name = RMJ_COMP_NAME_TRANSFORM;
        td.size = sizeof(rmj_comp_transform);
        td.alignment = _Alignof(rmj_comp_transform);
        rmj_result r = rmj_ecs_register_component(w, &td, &tid);
        if (!rmj_result_is_ok(r)) return r;
    }

    rmj_comp_id hid = rmj_ecs_find_component(w, RMJ_COMP_NAME_HIERARCHY);
    if (hid == RMJ_COMP_INVALID) {
        rmj_comp_desc hd = RMJ_DESC_INIT(rmj_comp_desc);
        hd.name = RMJ_COMP_NAME_HIERARCHY;
        hd.size = sizeof(rmj_comp_hierarchy);
        hd.alignment = _Alignof(rmj_comp_hierarchy);
        hd.on_destroy = on_hierarchy_destroy;
        hd.user_data = w;
        rmj_result r = rmj_ecs_register_component(w, &hd, &hid);
        if (!rmj_result_is_ok(r)) return r;
    }

    if (out_transform_id) *out_transform_id = tid;
    if (out_hierarchy_id) *out_hierarchy_id = hid;
    return RMJ_OK;
}

rmj_comp_id rmj_ecs_transform_comp_id(const rmj_ecs_world* w) {
    return rmj_ecs_find_component(w, RMJ_COMP_NAME_TRANSFORM);
}

rmj_comp_id rmj_ecs_hierarchy_comp_id(const rmj_ecs_world* w) {
    return rmj_ecs_find_component(w, RMJ_COMP_NAME_HIERARCHY);
}

rmj_result rmj_ecs_set_local_transform(rmj_ecs_world* w, rmj_entity entity, rmj_transform local) {
    rmj_comp_id tid = rmj_ecs_transform_comp_id(w);
    if (tid == RMJ_COMP_INVALID) return RMJ_ERR_INVALID_STATE;
    if (!rmj_ecs_entity_is_alive(w, entity)) return RMJ_ERR_STALE_HANDLE;

    rmj_comp_transform* tr = (rmj_comp_transform*)rmj_ecs_get(w, entity, tid);
    if (!tr) {
        rmj_mat4 wm = rmj_transform_to_mat4(local);
        rmj_comp_transform init_t = {
            .local = local,
            .prev_local = local,
            .world = wm,
            .prev_world = wm,
            .version = 1U,
            .dirty = true
        };
        rmj_result r = rmj_ecs_add(w, entity, tid, &init_t);
        if (!rmj_result_is_ok(r)) return r;
    } else {
        tr->local = local;
        tr->dirty = true;
    }
    return rmj_ecs_mark_transform_dirty(w, entity);
}

rmj_result rmj_ecs_mark_transform_dirty(rmj_ecs_world* w, rmj_entity entity) {
    rmj_comp_id tid = rmj_ecs_transform_comp_id(w);
    rmj_comp_id hid = rmj_ecs_hierarchy_comp_id(w);
    if (tid == RMJ_COMP_INVALID) return RMJ_ERR_INVALID_STATE;
    if (!rmj_ecs_entity_is_alive(w, entity)) return RMJ_ERR_STALE_HANDLE;

    rmj_comp_transform* tr = (rmj_comp_transform*)rmj_ecs_get(w, entity, tid);
    if (tr) tr->dirty = true;

    if (hid != RMJ_COMP_INVALID) {
        const rmj_comp_hierarchy* hi = (const rmj_comp_hierarchy*)rmj_ecs_get_const(w, entity, hid);
        if (hi) {
            return mark_subtree_dirty_and_depth(w, entity, hi->depth);
        }
    }
    return RMJ_OK;
}

rmj_result rmj_ecs_set_parent(rmj_ecs_world* w, rmj_entity child, rmj_entity parent) {
    rmj_comp_id tid = rmj_ecs_transform_comp_id(w);
    rmj_comp_id hid = rmj_ecs_hierarchy_comp_id(w);
    if (tid == RMJ_COMP_INVALID || hid == RMJ_COMP_INVALID) return RMJ_ERR_INVALID_STATE;
    if (!rmj_ecs_entity_is_alive(w, child)) return RMJ_ERR_STALE_HANDLE;
    if (!rmj_entity_is_valid(parent) && !rmj_ecs_has(w, child, hid)) {
        return RMJ_OK;
    }
    if (rmj_entity_is_valid(parent)) {
        if (!rmj_ecs_entity_is_alive(w, parent)) return RMJ_ERR_STALE_HANDLE;
        if (rmj_entity_eq(child, parent)) return RMJ_ERR_INVALID_ARG;
        /* Prevent cycle: parent must not be a descendant of child (bounded walk) */
        rmj_u32 limit = rmj_ecs_entity_count(w);
        if (limit < UINT32_MAX) limit += 1U;
        rmj_u32 steps = 0U;
        rmj_entity walk = parent;
        while (rmj_entity_is_valid(walk)) {
            if (steps++ >= limit) return RMJ_ERR_CORRUPT_DATA;
            if (rmj_entity_eq(walk, child)) return RMJ_ERR_INVALID_ARG;
            const rmj_comp_hierarchy* wh = (const rmj_comp_hierarchy*)rmj_ecs_get_const(w, walk, hid);
            if (!wh) break;
            if (rmj_entity_eq(wh->parent, walk)) return RMJ_ERR_CORRUPT_DATA;
            walk = wh->parent;
        }
        const rmj_comp_hierarchy* existing_ph = (const rmj_comp_hierarchy*)rmj_ecs_get_const(w, parent, hid);
        if (existing_ph && existing_ph->depth >= RMJ_ECS_MAX_HIERARCHY_DEPTH) return RMJ_ERR_CAPACITY;
    }

    bool added_child_h = false;
    if (!rmj_ecs_has(w, child, hid)) {
        rmj_comp_hierarchy init_h = { RMJ_ENTITY_INVALID, RMJ_ENTITY_INVALID, RMJ_ENTITY_INVALID, 0U };
        rmj_result r = rmj_ecs_add(w, child, hid, &init_h);
        if (!rmj_result_is_ok(r)) return r;
        added_child_h = true;
    }
    if (rmj_entity_is_valid(parent) && !rmj_ecs_has(w, parent, hid)) {
        rmj_comp_hierarchy init_h = { RMJ_ENTITY_INVALID, RMJ_ENTITY_INVALID, RMJ_ENTITY_INVALID, 0U };
        rmj_result r = rmj_ecs_add(w, parent, hid, &init_h);
        if (!rmj_result_is_ok(r)) {
            if (added_child_h) (void)rmj_ecs_remove(w, child, hid);
            return r;
        }
    }

    rmj_comp_hierarchy* chi = (rmj_comp_hierarchy*)rmj_ecs_get(w, child, hid);
    if (!chi) return RMJ_ERR_INTERNAL;
    if (rmj_entity_eq(chi->parent, parent)) return RMJ_OK;

    rmj_entity old_parent = chi->parent;
    rmj_u32 old_depth = chi->depth;
    detach_from_parent_list(w, hid, child, chi);

    rmj_u32 new_depth = 0U;
    if (rmj_entity_is_valid(parent)) {
        rmj_comp_hierarchy* phi = (rmj_comp_hierarchy*)rmj_ecs_get(w, parent, hid);
        if (!phi) return RMJ_ERR_INTERNAL;
        if (phi->depth >= RMJ_ECS_MAX_HIERARCHY_DEPTH) return RMJ_ERR_CAPACITY;
        chi->parent = parent;
        chi->next_sibling = phi->first_child;
        phi->first_child = child;
        new_depth = phi->depth + 1U;
    }
    rmj_result mr = mark_subtree_dirty_and_depth(w, child, new_depth);
    if (!rmj_result_is_ok(mr)) {
        detach_from_parent_list(w, hid, child, chi);
        if (rmj_entity_is_valid(old_parent)) {
            rmj_comp_hierarchy* ophi = (rmj_comp_hierarchy*)rmj_ecs_get(w, old_parent, hid);
            if (ophi) {
                chi->parent = old_parent;
                chi->next_sibling = ophi->first_child;
                ophi->first_child = child;
            }
        }
        chi->depth = old_depth;
        return mr;
    }
    return RMJ_OK;
}

rmj_result rmj_ecs_propagate_transforms(rmj_ecs_world* w) {
    rmj_comp_id tid = rmj_ecs_transform_comp_id(w);
    rmj_comp_id hid = rmj_ecs_hierarchy_comp_id(w);
    if (tid == RMJ_COMP_INVALID) return RMJ_OK;

    /* Pass 0: update all roots (no hierarchy component or depth == 0) */
    rmj_u32 max_depth = 0U;
    rmj_ecs_query_desc qd = RMJ_DESC_INIT(rmj_ecs_query_desc);
    qd.write_comps = &tid;
    qd.write_count = 1U;
    rmj_ecs_query_iter it;
    rmj_result qr = rmj_ecs_query_begin(w, &qd, &it);
    if (!rmj_result_is_ok(qr)) return qr;

    while (rmj_ecs_query_next(&it)) {
        rmj_u32 d = 0U;
        if (hid != RMJ_COMP_INVALID) {
            const rmj_comp_hierarchy* hi = (const rmj_comp_hierarchy*)rmj_ecs_get_const(w, it.current, hid);
            if (hi) d = hi->depth;
        }
        if (d > RMJ_ECS_MAX_HIERARCHY_DEPTH) d = RMJ_ECS_MAX_HIERARCHY_DEPTH;
        if (d > max_depth) max_depth = d;
        if (d == 0U) {
            rmj_comp_transform* tr = (rmj_comp_transform*)rmj_ecs_get(w, it.current, tid);
            if (tr && tr->dirty) {
                tr->world = rmj_transform_to_mat4(tr->local);
                tr->dirty = false;
                tr->version++;
            }
        }
    }
    rmj_ecs_query_end(&it);

    /* Passes 1..max_depth: bounded by RMJ_ECS_MAX_HIERARCHY_DEPTH */
    if (max_depth > 0U) {
        for (rmj_u32 depth = 1U; depth <= max_depth; ++depth) {
            qr = rmj_ecs_query_begin(w, &qd, &it);
            if (!rmj_result_is_ok(qr)) return qr;
            while (rmj_ecs_query_next(&it)) {
                const rmj_comp_hierarchy* hi = (const rmj_comp_hierarchy*)rmj_ecs_get_const(w, it.current, hid);
                if (!hi || hi->depth != depth) continue;
                rmj_comp_transform* tr = (rmj_comp_transform*)rmj_ecs_get(w, it.current, tid);
                if (!tr || !tr->dirty) continue;
                const rmj_comp_transform* p_tr = NULL;
                rmj_entity anc = hi->parent;
                rmj_u32 steps = 0U;
                while (rmj_entity_is_valid(anc) && steps++ <= RMJ_ECS_MAX_HIERARCHY_DEPTH) {
                    p_tr = (const rmj_comp_transform*)rmj_ecs_get_const(w, anc, tid);
                    if (p_tr) break;
                    const rmj_comp_hierarchy* ah = (const rmj_comp_hierarchy*)rmj_ecs_get_const(w, anc, hid);
                    anc = ah ? ah->parent : RMJ_ENTITY_INVALID;
                }
                rmj_mat4 local_m = rmj_transform_to_mat4(tr->local);
                tr->world = p_tr ? rmj_mat4_mul(p_tr->world, local_m) : local_m;
                tr->dirty = false;
                tr->version++;
            }
            rmj_ecs_query_end(&it);
        }
    }
    return RMJ_OK;
}

rmj_result rmj_ecs_capture_prev_transforms(rmj_ecs_world* w) {
    rmj_comp_id tid = rmj_ecs_transform_comp_id(w);
    if (tid == RMJ_COMP_INVALID) return RMJ_OK;
    rmj_ecs_query_desc qd = RMJ_DESC_INIT(rmj_ecs_query_desc);
    qd.write_comps = &tid;
    qd.write_count = 1U;
    rmj_ecs_query_iter it;
    rmj_result qr = rmj_ecs_query_begin(w, &qd, &it);
    if (!rmj_result_is_ok(qr)) return qr;
    while (rmj_ecs_query_next(&it)) {
        rmj_comp_transform* tr = (rmj_comp_transform*)rmj_ecs_get(w, it.current, tid);
        if (tr) {
            tr->prev_local = tr->local;
            tr->prev_world = tr->world;
        }
    }
    rmj_ecs_query_end(&it);
    return RMJ_OK;
}

static bool decompose_trs_ortho(rmj_mat4 m, rmj_vec3* out_t, rmj_quat* out_r, rmj_vec3* out_s) {
    rmj_vec3 c0 = rmj_v3(m.m[0], m.m[1], m.m[2]);
    rmj_vec3 c1 = rmj_v3(m.m[4], m.m[5], m.m[6]);
    rmj_vec3 c2 = rmj_v3(m.m[8], m.m[9], m.m[10]);
    rmj_f32 sx = rmj_v3_len(c0);
    rmj_f32 sy = rmj_v3_len(c1);
    rmj_f32 sz = rmj_v3_len(c2);
    if (sx < 1e-5f || sy < 1e-5f || sz < 1e-5f) return false; /* singular */

    rmj_vec3 u0 = rmj_v3_scale(c0, 1.0f / sx);
    rmj_vec3 u1 = rmj_v3_scale(c1, 1.0f / sy);
    rmj_vec3 u2 = rmj_v3_scale(c2, 1.0f / sz);
    /* Detect shear or reflection: require right-handed orthonormal basis */
    if (fabsf(rmj_v3_dot(u0, u1)) > 1e-3f ||
        fabsf(rmj_v3_dot(u1, u2)) > 1e-3f ||
        fabsf(rmj_v3_dot(u0, u2)) > 1e-3f ||
        rmj_v3_dot(rmj_v3_cross(u0, u1), u2) < 0.0f) {
        return false;
    }
    rmj_mat4 rot_m = rmj_mat4_id();
    rot_m.m[0] = u0.x; rot_m.m[1] = u0.y; rot_m.m[2]  = u0.z;
    rot_m.m[4] = u1.x; rot_m.m[5] = u1.y; rot_m.m[6]  = u1.z;
    rot_m.m[8] = u2.x; rot_m.m[9] = u2.y; rot_m.m[10] = u2.z;
    *out_t = rmj_v3(m.m[12], m.m[13], m.m[14]);
    *out_r = rmj_quat_norm(rmj_mat4_to_quat(rot_m));
    *out_s = rmj_v3(sx, sy, sz);
    return true;
}

rmj_mat4 rmj_ecs_lerp_world_transform(const rmj_comp_transform* tr, rmj_f32 alpha) {
    if (!tr) return rmj_mat4_id();
    rmj_f32 t = RMJ_CLAMP(alpha, 0.0f, 1.0f);
    if (t <= 0.0f) return tr->prev_world;
    if (t >= 1.0f) return tr->world;

    rmj_vec3 t0, t1, s0, s1;
    rmj_quat r0, r1;
    if (decompose_trs_ortho(tr->prev_world, &t0, &r0, &s0) &&
        decompose_trs_ortho(tr->world, &t1, &r1, &s1)) {
        rmj_vec3 pos = rmj_v3_lerp(t0, t1, t);
        rmj_quat rot = rmj_quat_slerp(r0, r1, t);
        rmj_vec3 scl = rmj_v3_lerp(s0, s1, t);
        return rmj_mat4_from_trs(pos, rot, scl);
    }

    /* Fallback for sheared, reflected, or singular transforms: preserves exact matrix entries */
    rmj_f32 inv = 1.0f - t;
    rmj_mat4 out;
    for (int i = 0; i < 16; ++i) {
        out.m[i] = tr->prev_world.m[i] * inv + tr->world.m[i] * t;
    }
    return out;
}
