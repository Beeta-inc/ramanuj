#include "ramanuj/ecs/transform.h"

#include <string.h>

#define RMJ_COMP_NAME_TRANSFORM "rmj_transform"
#define RMJ_COMP_NAME_HIERARCHY "rmj_hierarchy"

static void mark_subtree_dirty_and_depth(rmj_ecs_world* w, rmj_entity root, rmj_u32 base_depth) {
    rmj_comp_id tid = rmj_ecs_transform_comp_id(w);
    rmj_comp_id hid = rmj_ecs_hierarchy_comp_id(w);
    if (tid == RMJ_COMP_INVALID || hid == RMJ_COMP_INVALID) return;

    /* Purely iterative DFS with inline fast-path and growable heap fallback (zero recursion) */
    rmj_entity inline_e[64];
    rmj_u32 inline_d[64];
    rmj_entity* stack_e = inline_e;
    rmj_u32* stack_d = inline_d;
    rmj_u32 cap = (rmj_u32)RMJ_ARRAY_COUNT(inline_e);
    bool heap = false;
    const rmj_allocator* alloc = rmj_memory_default_allocator();

    rmj_u32 top = 0U;
    stack_e[top] = root;
    stack_d[top] = base_depth;
    top++;

    rmj_u32 max_visits = rmj_ecs_entity_count(w);
    if (max_visits < UINT32_MAX) max_visits += 1U;
    rmj_u32 visited = 0U;

    while (top > 0U && visited < max_visits) {
        top--;
        visited++;
        rmj_entity cur = stack_e[top];
        rmj_u32 d = stack_d[top];
        rmj_comp_transform* tr = (rmj_comp_transform*)rmj_ecs_get(w, cur, tid);
        if (tr) tr->dirty = true;
        rmj_comp_hierarchy* hi = (rmj_comp_hierarchy*)rmj_ecs_get(w, cur, hid);
        if (!hi) continue;
        hi->depth = d;

        rmj_u32 child_d = (d < UINT32_MAX) ? (d + 1U) : UINT32_MAX;
        rmj_entity ch = hi->first_child;
        rmj_u32 sib_guard = 0U;
        while (rmj_entity_is_valid(ch) && sib_guard < max_visits) {
            sib_guard++;
            rmj_comp_hierarchy* chi = (rmj_comp_hierarchy*)rmj_ecs_get(w, ch, hid);
            if (!chi) break;
            if (top >= cap) {
                rmj_u32 new_cap = (cap <= UINT32_MAX / 2U) ? (cap * 2U) : cap;
                if (new_cap == cap) break;
                rmj_usize eb = 0U, db = 0U;
                if (!rmj_mul_size_checked((rmj_usize)new_cap, sizeof(rmj_entity), &eb) ||
                    !rmj_mul_size_checked((rmj_usize)new_cap, sizeof(rmj_u32), &db)) {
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
        mark_subtree_dirty_and_depth(w, ch, 0U);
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
            mark_subtree_dirty_and_depth(w, entity, hi->depth);
        }
    }
    return RMJ_OK;
}

rmj_result rmj_ecs_set_parent(rmj_ecs_world* w, rmj_entity child, rmj_entity parent) {
    rmj_comp_id tid = rmj_ecs_transform_comp_id(w);
    rmj_comp_id hid = rmj_ecs_hierarchy_comp_id(w);
    if (tid == RMJ_COMP_INVALID || hid == RMJ_COMP_INVALID) return RMJ_ERR_INVALID_STATE;
    if (!rmj_ecs_entity_is_alive(w, child)) return RMJ_ERR_STALE_HANDLE;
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
        if (existing_ph && existing_ph->depth == UINT32_MAX) return RMJ_ERR_CAPACITY;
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

    detach_from_parent_list(w, hid, child, chi);

    rmj_u32 new_depth = 0U;
    if (rmj_entity_is_valid(parent)) {
        rmj_comp_hierarchy* phi = (rmj_comp_hierarchy*)rmj_ecs_get(w, parent, hid);
        if (!phi) return RMJ_ERR_INTERNAL;
        if (phi->depth == UINT32_MAX) return RMJ_ERR_CAPACITY;
        chi->parent = parent;
        chi->next_sibling = phi->first_child;
        phi->first_child = child;
        new_depth = phi->depth + 1U;
    }
    mark_subtree_dirty_and_depth(w, child, new_depth);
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

    /* Passes 1..max_depth: overflow-safe even if max_depth == UINT32_MAX */
    if (max_depth > 0U) {
        for (rmj_u32 depth = 1U; ; ++depth) {
            qr = rmj_ecs_query_begin(w, &qd, &it);
            if (!rmj_result_is_ok(qr)) return qr;
            while (rmj_ecs_query_next(&it)) {
                const rmj_comp_hierarchy* hi = (const rmj_comp_hierarchy*)rmj_ecs_get_const(w, it.current, hid);
                if (!hi || hi->depth != depth) continue;
                rmj_comp_transform* tr = (rmj_comp_transform*)rmj_ecs_get(w, it.current, tid);
                if (!tr || !tr->dirty) continue;
                const rmj_comp_transform* p_tr = (const rmj_comp_transform*)rmj_ecs_get_const(w, hi->parent, tid);
                rmj_mat4 local_m = rmj_transform_to_mat4(tr->local);
                tr->world = p_tr ? rmj_mat4_mul(p_tr->world, local_m) : local_m;
                tr->dirty = false;
                tr->version++;
            }
            rmj_ecs_query_end(&it);
            if (depth == max_depth) break;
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

rmj_mat4 rmj_ecs_lerp_world_transform(const rmj_comp_transform* tr, rmj_f32 alpha) {
    if (!tr) return rmj_mat4_id();
    rmj_f32 t = RMJ_CLAMP(alpha, 0.0f, 1.0f);
    rmj_f32 inv = 1.0f - t;
    rmj_mat4 out;
    for (int i = 0; i < 16; ++i) {
        out.m[i] = tr->prev_world.m[i] * inv + tr->world.m[i] * t;
    }
    return out;
}
