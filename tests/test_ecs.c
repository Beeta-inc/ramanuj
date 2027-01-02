#include "ramanuj/core/log.h"
#include "ramanuj/ecs/ecs.h"
#include "ramanuj/ecs/transform.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

typedef struct pos_comp { rmj_f32 x, y, z; } pos_comp;
typedef struct vel_comp { rmj_f32 vx, vy, vz; } vel_comp;

static void on_pos_destroy(void* ptr, rmj_entity e, void* ud) {
    (void)ptr; (void)e;
    rmj_u32* count = (rmj_u32*)ud;
    (*count)++;
}

static int test_ecs_sparse_sets_queries_and_deferred(void) {
    rmj_ecs_world* w = NULL;
    rmj_ecs_world_desc wd = RMJ_DESC_INIT(rmj_ecs_world_desc);
    wd.initial_entities = 4U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_world_create(&wd, &w)));

    rmj_u32 destroyed_hooks = 0U;
    rmj_comp_id cid_pos = RMJ_COMP_INVALID, cid_vel = RMJ_COMP_INVALID, cid_tag = RMJ_COMP_INVALID;

    rmj_comp_desc dp = RMJ_DESC_INIT(rmj_comp_desc);
    dp.name = "pos"; dp.size = sizeof(pos_comp); dp.alignment = _Alignof(pos_comp);
    dp.on_destroy = on_pos_destroy; dp.user_data = &destroyed_hooks;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_component(w, &dp, &cid_pos)));

    rmj_comp_desc dv = RMJ_DESC_INIT(rmj_comp_desc);
    dv.name = "vel"; dv.size = sizeof(vel_comp); dv.alignment = _Alignof(vel_comp);
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_component(w, &dv, &cid_vel)));

    rmj_comp_desc dt = RMJ_DESC_INIT(rmj_comp_desc);
    dt.name = "static_tag"; dt.size = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_component(w, &dt, &cid_tag)));

    /* Spawn 10 entities (exercises dynamic sparse/dense growth) */
    rmj_entity ents[10];
    for (int i = 0; i < 10; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(w, &ents[i])));
        pos_comp p = { (rmj_f32)i, 0.0f, 0.0f };
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_add(w, ents[i], cid_pos, &p)));
        if ((i % 2) == 0) {
            vel_comp v = { 2.0f, 0.0f, 0.0f };
            ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_add(w, ents[i], cid_vel, &v)));
        } else {
            ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_add(w, ents[i], cid_tag, NULL)));
        }
    }
    ASSERT_TRUE(rmj_ecs_entity_count(w) == 10U);
    ASSERT_TRUE(rmj_ecs_pool_count(w, cid_pos) == 10U);
    ASSERT_TRUE(rmj_ecs_pool_count(w, cid_vel) == 5U);
    ASSERT_TRUE(rmj_ecs_pool_count(w, cid_tag) == 5U);

    /* Conflicting read+write query must be rejected */
    rmj_ecs_query_desc bad_q = RMJ_DESC_INIT(rmj_ecs_query_desc);
    bad_q.read_comps = &cid_pos; bad_q.read_count = 1U;
    bad_q.write_comps = &cid_pos; bad_q.write_count = 1U;
    rmj_ecs_query_iter it;
    ASSERT_TRUE(rmj_ecs_query_begin(w, &bad_q, &it) == RMJ_ERR_INVALID_ARG);

    /* Valid query: read vel, write pos + deferred command buffer mutations */
    rmj_ecs_cmd_buf* cb = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_cmd_buf_create(NULL, &cb)));

    rmj_ecs_query_desc qd = RMJ_DESC_INIT(rmj_ecs_query_desc);
    qd.read_comps = &cid_vel; qd.read_count = 1U;
    qd.write_comps = &cid_pos; qd.write_count = 1U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_query_begin(w, &qd, &it)));

    /* Immediate structural mutation rejected inside active query scope */
    ASSERT_TRUE(rmj_ecs_entity_destroy(w, ents[0]) == RMJ_ERR_INVALID_STATE);
    ASSERT_TRUE(rmj_ecs_remove(w, ents[0], cid_pos) == RMJ_ERR_INVALID_STATE);

    rmj_u32 matched = 0U;
    while (rmj_ecs_query_next(&it)) {
        pos_comp* p = (pos_comp*)rmj_ecs_get(w, it.current, cid_pos);
        const vel_comp* v = (const vel_comp*)rmj_ecs_get_const(w, it.current, cid_vel);
        ASSERT_TRUE(p && v);
        p->x += v->vx;
        matched++;
        if (rmj_entity_eq(it.current, ents[2])) {
            ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_cmd_destroy_entity(cb, ents[2])));
        }
        if (rmj_entity_eq(it.current, ents[4])) {
            ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_cmd_remove(cb, ents[4], cid_vel)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_cmd_add(cb, ents[4], cid_tag, NULL, 0U)));
        }
    }
    rmj_ecs_query_end(&it);
    ASSERT_TRUE(matched == 5U);

    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_cmd_flush(w, cb)));
    ASSERT_TRUE(!rmj_ecs_entity_is_alive(w, ents[2]));
    ASSERT_TRUE(rmj_ecs_entity_count(w) == 9U);
    ASSERT_TRUE(!rmj_ecs_has(w, ents[4], cid_vel));
    ASSERT_TRUE(rmj_ecs_has(w, ents[4], cid_tag));
    ASSERT_TRUE(destroyed_hooks == 1U);

    /* Stale entity handle fails validation */
    ASSERT_TRUE(rmj_ecs_get(w, ents[2], cid_pos) == NULL);
    ASSERT_TRUE(rmj_ecs_entity_destroy(w, ents[2]) == RMJ_ERR_STALE_HANDLE);

    /* Mismatched deferred payload size rejected safely without OOB read */
    rmj_u32 tiny_bad = 123U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_cmd_add(cb, ents[0], cid_pos, &tiny_bad, sizeof(tiny_bad))));
    ASSERT_TRUE(rmj_ecs_cmd_flush(w, cb) == RMJ_ERR_INVALID_ARG);

    rmj_ecs_cmd_buf_destroy(cb);
    rmj_ecs_world_destroy(w);
    ASSERT_TRUE(destroyed_hooks == 10U);
    return 0;
}

static int test_transform_hierarchy_and_cycles(void) {
    rmj_ecs_world* w = NULL;
    rmj_ecs_world_desc wd = RMJ_DESC_INIT(rmj_ecs_world_desc);
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_world_create(&wd, &w)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_transform_components(w, NULL, NULL)));

    rmj_comp_id tid = rmj_ecs_transform_comp_id(w);
    rmj_comp_id hid = rmj_ecs_hierarchy_comp_id(w);

    rmj_entity root, child, grand;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(w, &grand)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(w, &child)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(w, &root)));

    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(w, root, (rmj_transform){
        rmj_v3(10.0f, 0.0f, 0.0f),
        rmj_quat_from_axis_angle(rmj_v3(0.0f, 1.0f, 0.0f), RMJ_HALF_PI),
        rmj_v3(2.0f, 2.0f, 2.0f)
    })));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(w, child, (rmj_transform){
        rmj_v3(0.0f, 1.0f, -3.0f), rmj_quat_id(), rmj_v3(1.0f, 1.0f, 1.0f)
    })));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(w, grand, (rmj_transform){
        rmj_v3(0.0f, 0.0f, -1.0f), rmj_quat_id(), rmj_v3(1.0f, 1.0f, 1.0f)
    })));

    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_parent(w, child, root)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_parent(w, grand, child)));

    /* Self-parent and cycle rejected */
    ASSERT_TRUE(rmj_ecs_set_parent(w, root, root) == RMJ_ERR_INVALID_ARG);
    ASSERT_TRUE(rmj_ecs_set_parent(w, root, grand) == RMJ_ERR_INVALID_ARG);

    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_propagate_transforms(w)));
    const rmj_comp_transform* gtr = (const rmj_comp_transform*)rmj_ecs_get_const(w, grand, tid);
    /* root yaw +90 deg maps local -Z to -X, scaled by 2 => (-4*2=-8) + 10 = 2, y = 2 */
    rmj_vec3 gpos = rmj_mat4_transform_point(gtr->world, rmj_v3(0.0f, 0.0f, 0.0f));
    ASSERT_TRUE(rmj_v3_approx_eq(gpos, rmj_v3(2.0f, 2.0f, 0.0f), 1e-4f));

    /* Destroying middle parent orphans grandchild cleanly to depth 0 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_destroy(w, child)));
    const rmj_comp_hierarchy* ghi = (const rmj_comp_hierarchy*)rmj_ecs_get_const(w, grand, hid);
    ASSERT_TRUE(!rmj_entity_is_valid(ghi->parent));
    ASSERT_TRUE(ghi->depth == 0U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_propagate_transforms(w)));
    gtr = (const rmj_comp_transform*)rmj_ecs_get_const(w, grand, tid);
    ASSERT_TRUE(rmj_v3_approx_eq(rmj_mat4_transform_point(gtr->world, rmj_v3(0.0f, 0.0f, 0.0f)),
                                 rmj_v3(0.0f, 0.0f, -1.0f), 1e-4f));

    rmj_ecs_world_destroy(w);
    return 0;
}

static int test_ecs_wave1b_regressions(void) {
    rmj_ecs_world* w = NULL;
    rmj_ecs_world_desc wd = RMJ_DESC_INIT(rmj_ecs_world_desc);
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_world_create(&wd, &w)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_transform_components(w, NULL, NULL)));

    /* Reject oversized component name (>= 64B) */
    char long_name[80];
    memset(long_name, 'c', sizeof(long_name) - 1U);
    long_name[sizeof(long_name) - 1U] = '\0';
    rmj_comp_id dummy = RMJ_COMP_INVALID;
    rmj_comp_desc bad_name = RMJ_DESC_INIT(rmj_comp_desc);
    bad_name.name = long_name;
    bad_name.size = 4U;
    ASSERT_TRUE(rmj_ecs_register_component(w, &bad_name, &dummy) == RMJ_ERR_INVALID_ARG);

    /* Reject duplicate write_comps aliasing and NULL comps array */
    rmj_comp_id tid = rmj_ecs_transform_comp_id(w);
    rmj_comp_id dup_w[2] = { tid, tid };
    rmj_ecs_query_desc qd = RMJ_DESC_INIT(rmj_ecs_query_desc);
    qd.write_comps = dup_w;
    qd.write_count = 2U;
    rmj_ecs_query_iter it;
    ASSERT_TRUE(rmj_ecs_query_begin(w, &qd, &it) == RMJ_ERR_INVALID_ARG);

    qd.write_comps = NULL;
    qd.write_count = 1U;
    ASSERT_TRUE(rmj_ecs_query_begin(w, &qd, &it) == RMJ_ERR_INVALID_ARG);

    /* Deep chain (>128) exercises iterative heap-grown stack with zero recursion */
    rmj_entity prev = RMJ_ENTITY_INVALID;
    rmj_entity root = RMJ_ENTITY_INVALID;
    rmj_entity leaf = RMJ_ENTITY_INVALID;
    for (int i = 0; i < 160; ++i) {
        rmj_entity e;
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(w, &e)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(w, e, (rmj_transform){
            rmj_v3(1.0f, 0.0f, 0.0f), rmj_quat_id(), rmj_v3(1.0f, 1.0f, 1.0f)
        })));
        if (i == 0) root = e;
        else ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_parent(w, e, prev)));
        prev = e;
        leaf = e;
    }
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_propagate_transforms(w)));
    const rmj_comp_transform* ltr = (const rmj_comp_transform*)rmj_ecs_get_const(w, leaf, tid);
    ASSERT_TRUE(ltr && rmj_approx_eqf(ltr->world.m[12], 160.0f, 1e-3f));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_mark_transform_dirty(w, root)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_propagate_transforms(w)));

    /* cmd_flush propagates stale destroy error */
    rmj_ecs_cmd_buf* cb = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_cmd_buf_create(NULL, &cb)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_cmd_destroy_entity(cb, RMJ_ENTITY_INVALID)));
    ASSERT_TRUE(rmj_ecs_cmd_flush(w, cb) != RMJ_OK);
    rmj_ecs_cmd_buf_destroy(cb);

    /* Overwrite invokes on_destroy when non-aliasing */
    rmj_u32 destroy_calls = 0U;
    rmj_comp_id pid = RMJ_COMP_INVALID;
    rmj_comp_desc pd = RMJ_DESC_INIT(rmj_comp_desc);
    pd.name = "ov_pos"; pd.size = sizeof(pos_comp); pd.on_destroy = on_pos_destroy; pd.user_data = &destroy_calls;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_component(w, &pd, &pid)));
    pos_comp p1 = { 1.0f, 2.0f, 3.0f };
    pos_comp p2 = { 4.0f, 5.0f, 6.0f };
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_add(w, root, pid, &p1)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_add(w, root, pid, &p2)));
    ASSERT_TRUE(destroy_calls == 1U);
    /* Self-overwrite is safe no-op */
    pos_comp* self_p = (pos_comp*)rmj_ecs_get(w, root, pid);
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_add(w, root, pid, self_p)));
    ASSERT_TRUE(destroy_calls == 1U && rmj_approx_eqf(self_p->x, 4.0f, 1e-6f));

    /* Wave 2C: reflect_type_id binding, introspection & prev_world interpolation */
    rmj_comp_id rid = RMJ_COMP_INVALID;
    rmj_comp_desc rd = RMJ_DESC_INIT(rmj_comp_desc);
    rd.name = "refl_comp"; rd.size = sizeof(pos_comp); rd.reflect_type_id = 0xCAFEBABE1234ULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_component(w, &rd, &rid)));
    ASSERT_TRUE(rmj_ecs_component_reflect_type(w, rid) == 0xCAFEBABE1234ULL);
    ASSERT_TRUE(rmj_ecs_component_size(w, rid) == sizeof(pos_comp));
    ASSERT_TRUE(strcmp(rmj_ecs_component_name(w, rid), "refl_comp") == 0);
    ASSERT_TRUE(rmj_ecs_component_count(w) >= 4U);

    rmj_entity interp_e;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(w, &interp_e)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(w, interp_e, (rmj_transform){
        rmj_v3(0.0f, 0.0f, 0.0f), rmj_quat_id(), rmj_v3(1.0f, 1.0f, 1.0f)
    })));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_propagate_transforms(w)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_capture_prev_transforms(w)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(w, interp_e, (rmj_transform){
        rmj_v3(10.0f, 0.0f, 0.0f), rmj_quat_id(), rmj_v3(1.0f, 1.0f, 1.0f)
    })));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_propagate_transforms(w)));
    const rmj_comp_transform* itr = (const rmj_comp_transform*)rmj_ecs_get_const(w, interp_e, tid);
    rmj_mat4 mid = rmj_ecs_lerp_world_transform(itr, 0.5f);
    ASSERT_TRUE(rmj_approx_eqf(mid.m[12], 5.0f, 1e-4f));

    rmj_ecs_world_destroy(w);
    return 0;
}

static rmj_u32 g_custom_alloc_calls = 0U;
static void* counting_alloc(void* ud, rmj_usize sz, rmj_usize al, rmj_alloc_class cls, rmj_mem_tag tag) {
    (void)ud;
    g_custom_alloc_calls++;
    return rmj_alloc_aligned(rmj_memory_default_allocator(), sz, al, cls, tag);
}
static void* counting_realloc(void* ud, void* p, rmj_usize os, rmj_usize ns, rmj_usize al, rmj_alloc_class cls, rmj_mem_tag tag) {
    (void)ud;
    return rmj_realloc_aligned(rmj_memory_default_allocator(), p, os, ns, al, cls, tag);
}
static void counting_free(void* ud, void* p, rmj_usize sz, rmj_alloc_class cls, rmj_mem_tag tag) {
    (void)ud;
    rmj_free_aligned(rmj_memory_default_allocator(), p, sz, cls, tag);
}

static int test_transform_shear_slerp_and_allocator(void) {
    rmj_allocator ca = { counting_alloc, counting_realloc, counting_free, NULL };
    g_custom_alloc_calls = 0U;
    rmj_ecs_world* w = NULL;
    rmj_ecs_world_desc wd = RMJ_DESC_INIT(rmj_ecs_world_desc);
    wd.alloc = &ca;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_world_create(&wd, &w)));
    ASSERT_TRUE(rmj_ecs_world_allocator(w) == &ca);
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_transform_components(w, NULL, NULL)));
    rmj_comp_id tid = rmj_ecs_transform_comp_id(w);

    /* Non-uniform scaled parent + rotated child preserves exact shear in world matrix */
    rmj_entity p, ch;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(w, &p)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(w, &ch)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(w, p, (rmj_transform){
        rmj_v3(0.0f, 0.0f, 0.0f), rmj_quat_id(), rmj_v3(2.0f, 1.0f, 1.0f)
    })));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(w, ch, (rmj_transform){
        rmj_v3(0.0f, 0.0f, 0.0f),
        rmj_quat_from_axis_angle(rmj_v3(0.0f, 0.0f, 1.0f), RMJ_PI * 0.25f),
        rmj_v3(1.0f, 1.0f, 1.0f)
    })));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_parent(w, ch, p)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_propagate_transforms(w)));
    const rmj_comp_transform* chtr = (const rmj_comp_transform*)rmj_ecs_get_const(w, ch, tid);
    rmj_vec3 c0 = rmj_v3(chtr->world.m[0], chtr->world.m[1], chtr->world.m[2]);
    rmj_vec3 c1 = rmj_v3(chtr->world.m[4], chtr->world.m[5], chtr->world.m[6]);
    ASSERT_TRUE(fabsf(rmj_v3_dot(c0, c1)) > 0.1f); /* shear preserved */

    /* Slerp interpolation preserves unit basis length for 180-deg rotation */
    rmj_entity rot_e;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(w, &rot_e)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(w, rot_e, rmj_transform_id())));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_propagate_transforms(w)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_capture_prev_transforms(w)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(w, rot_e, (rmj_transform){
        rmj_v3(0.0f, 0.0f, 0.0f),
        rmj_quat_from_axis_angle(rmj_v3(0.0f, 1.0f, 0.0f), RMJ_PI * 0.9f),
        rmj_v3(1.0f, 1.0f, 1.0f)
    })));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_propagate_transforms(w)));
    const rmj_comp_transform* rtr = (const rmj_comp_transform*)rmj_ecs_get_const(w, rot_e, tid);
    rmj_mat4 half = rmj_ecs_lerp_world_transform(rtr, 0.5f);
    rmj_f32 len_x = rmj_v3_len(rmj_v3(half.m[0], half.m[1], half.m[2]));
    ASSERT_TRUE(rmj_approx_eqf(len_x, 1.0f, 1e-4f)); /* zero shrinkage vs naive 16-float lerp */

    /* Singular zero-scale fallback produces finite matrix without NaN */
    rmj_comp_transform sing = *rtr;
    sing.prev_world = rmj_mat4_scale(rmj_v3(0.0f, 0.0f, 0.0f));
    rmj_mat4 sm = rmj_ecs_lerp_world_transform(&sing, 0.5f);
    ASSERT_TRUE(isfinite(sm.m[0]) && isfinite(sm.m[5]) && isfinite(sm.m[10]));

    /* Fan-out (>64 direct children) exercises custom world allocator inside mark_subtree_dirty_and_depth */
    rmj_entity root = RMJ_ENTITY_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(w, &root)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(w, root, rmj_transform_id())));
    for (int i = 0; i < 80; ++i) {
        rmj_entity e;
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(w, &e)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(w, e, rmj_transform_id())));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_parent(w, e, root)));
    }
    rmj_u32 before_dirty = g_custom_alloc_calls;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_mark_transform_dirty(w, root)));
    ASSERT_TRUE(g_custom_alloc_calls > before_dirty);

    rmj_ecs_world_destroy(w);
    return 0;
}

typedef struct ecs_oom_ctx {
    const rmj_allocator* base;
    bool fail_scratch;
    rmj_u32 failed;
} ecs_oom_ctx;

static void* ecs_oom_alloc(void* ud, rmj_usize sz, rmj_usize al, rmj_alloc_class cls, rmj_mem_tag tag) {
    ecs_oom_ctx* c = (ecs_oom_ctx*)ud;
    if (c->fail_scratch && cls == RMJ_ALLOC_SCRATCH) { c->failed++; return NULL; }
    return c->base->alloc(c->base->user_data, sz, al, cls, tag);
}

static void* ecs_oom_realloc(void* ud, void* p, rmj_usize os, rmj_usize ns, rmj_usize al,
                             rmj_alloc_class cls, rmj_mem_tag tag) {
    ecs_oom_ctx* c = (ecs_oom_ctx*)ud;
    if (c->fail_scratch && cls == RMJ_ALLOC_SCRATCH) { c->failed++; return NULL; }
    return c->base->realloc(c->base->user_data, p, os, ns, al, cls, tag);
}

static void ecs_oom_free(void* ud, void* p, rmj_usize sz, rmj_alloc_class cls, rmj_mem_tag tag) {
    ecs_oom_ctx* c = (ecs_oom_ctx*)ud;
    c->base->free(c->base->user_data, p, sz, cls, tag);
}

typedef struct destroy_guard_ctx {
    rmj_ecs_world* w;
    rmj_comp_id comp;
    rmj_entity target;
    bool saw_reject;
} destroy_guard_ctx;

static void on_destroy_check_reentry(void* ptr, rmj_entity ent, void* ud) {
    (void)ptr;
    (void)ent;
    destroy_guard_ctx* dg = (destroy_guard_ctx*)ud;
    rmj_entity tmp = RMJ_ENTITY_INVALID;
    if (rmj_ecs_entity_create(dg->w, &tmp) == RMJ_ERR_INVALID_STATE &&
        rmj_ecs_remove(dg->w, dg->target, dg->comp) == RMJ_ERR_INVALID_STATE) {
        dg->saw_reject = true;
    }
}

typedef struct ecs_par_test_ctx {
    rmj_comp_id comp;
    rmj_u32* hits;
    rmj_u32 hits_cap;
    rmj_u32 total_visits;
} ecs_par_test_ctx;

static void ecs_par_test_cb(rmj_ecs_world* w, rmj_entity e, void* ud, rmj_u32 worker_index) {
    (void)worker_index;
    ecs_par_test_ctx* c = (ecs_par_test_ctx*)ud;
    rmj_u32* v = (rmj_u32*)rmj_ecs_get(w, e, c->comp);
    if (v && *v < c->hits_cap) {
        c->hits[*v]++;
        (*v)++;
    }
    c->total_visits++;
}

static rmj_result ecs_mock_par_for(void* ctx, rmj_u32 count, rmj_u32 batch_size,
                                   rmj_ecs_range_fn fn, void* user_data) {
    rmj_u32* chunks = (rmj_u32*)ctx;
    rmj_u32 widx = 0U;
    for (rmj_u32 s = 0U; s < count; s += batch_size) {
        rmj_u32 e = (s + batch_size < count) ? (s + batch_size) : count;
        fn(s, e, user_data, widx++);
        (*chunks)++;
    }
    return RMJ_OK;
}

static int test_eng008_churn_and_deep_nonuniform(void) {
    rmj_ecs_world* w = NULL;
    rmj_ecs_world_desc wd = RMJ_DESC_INIT(rmj_ecs_world_desc);
    wd.initial_entities = 64U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_world_create(&wd, &w)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_transform_components(w, NULL, NULL)));
    rmj_comp_id tid = rmj_ecs_transform_comp_id(w);
    rmj_comp_id hid = rmj_ecs_hierarchy_comp_id(w);

    rmj_comp_id tag = RMJ_COMP_INVALID;
    rmj_comp_desc td = RMJ_DESC_INIT(rmj_comp_desc);
    td.name = "churn_tag"; td.size = sizeof(rmj_u32); td.alignment = _Alignof(rmj_u32);
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_component(w, &td, &tag)));

    /* 1. Nested query structural lock stays active until outermost query_end */
    rmj_entity e0;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(w, &e0)));
    rmj_u32 tv = 1U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_add(w, e0, tag, &tv)));
    rmj_ecs_query_desc qd = RMJ_DESC_INIT(rmj_ecs_query_desc);
    qd.read_comps = &tag; qd.read_count = 1U;
    rmj_ecs_query_iter it1, it2;
    rmj_ecs_cmd_buf* cb = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_cmd_buf_create(NULL, &cb)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_query_begin(w, &qd, &it1)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_query_begin(w, &qd, &it2)));
    rmj_entity tmp = RMJ_ENTITY_INVALID;
    ASSERT_TRUE(rmj_ecs_entity_create(w, &tmp) == RMJ_ERR_INVALID_STATE);
    rmj_ecs_query_end(&it2);
    /* Still locked by outer query it1 */
    ASSERT_TRUE(rmj_ecs_entity_create(w, &tmp) == RMJ_ERR_INVALID_STATE);
    ASSERT_TRUE(rmj_ecs_cmd_flush(w, cb) == RMJ_ERR_INVALID_STATE);
    rmj_ecs_query_end(&it1);
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(w, &tmp)));
    rmj_ecs_cmd_buf_destroy(cb);

    /* 2. Deep non-uniform-scaled & rotated hierarchy + negative reflection matrix lerp */
    rmj_entity prev = RMJ_ENTITY_INVALID, leaf = RMJ_ENTITY_INVALID;
    for (int i = 0; i < 64; ++i) {
        rmj_entity e;
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(w, &e)));
        rmj_vec3 sc = (i & 1) ? rmj_v3(1.02f, 0.98f, 1.0f) : rmj_v3(0.98f, 1.02f, 1.0f);
        rmj_quat rq = rmj_quat_from_axis_angle(rmj_v3(0.0f, 0.0f, 1.0f), (i & 1) ? 0.1f : -0.1f);
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(w, e, (rmj_transform){
            rmj_v3(0.5f, 0.0f, 0.0f), rq, sc
        })));
        if (i > 0) ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_parent(w, e, prev)));
        prev = e;
        leaf = e;
    }
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_propagate_transforms(w)));
    const rmj_comp_transform* ltr = (const rmj_comp_transform*)rmj_ecs_get_const(w, leaf, tid);
    ASSERT_TRUE(ltr != NULL);
    for (int i = 0; i < 16; ++i) ASSERT_TRUE(isfinite(ltr->world.m[i]));

    /* Negative reflection parent preserves det < 0 and lerps finitely */
    rmj_entity neg_e;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(w, &neg_e)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(w, neg_e, rmj_transform_id())));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_propagate_transforms(w)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_capture_prev_transforms(w)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(w, neg_e, (rmj_transform){
        rmj_v3(2.0f, 0.0f, 0.0f), rmj_quat_id(), rmj_v3(-1.0f, 1.0f, 1.0f)
    })));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_propagate_transforms(w)));
    const rmj_comp_transform* ntr = (const rmj_comp_transform*)rmj_ecs_get_const(w, neg_e, tid);
    rmj_mat4 half_neg = rmj_ecs_lerp_world_transform(ntr, 0.5f);
    ASSERT_TRUE(rmj_approx_eqf(half_neg.m[0], 0.0f, 1e-4f) && rmj_approx_eqf(half_neg.m[12], 1.0f, 1e-4f));

    /* 3. Atomic depth-limit rejection: pushing a subtree past RMJ_ECS_MAX_HIERARCHY_DEPTH (4096)
     * must fail WITHOUT detaching child or modifying descendant depths. */
    rmj_entity deep_tip = RMJ_ENTITY_INVALID;
    for (rmj_u32 i = 0U; i < 4096U; ++i) {
        rmj_entity e;
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(w, &e)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(w, e, rmj_transform_id())));
        if (i > 0U) ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_parent(w, e, deep_tip)));
        deep_tip = e;
    }
    rmj_entity sub_parent, sub_child, sub_grand;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(w, &sub_parent)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(w, &sub_child)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(w, &sub_grand)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(w, sub_parent, rmj_transform_id())));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(w, sub_child, rmj_transform_id())));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(w, sub_grand, rmj_transform_id())));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_parent(w, sub_child, sub_parent)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_parent(w, sub_grand, sub_child)));

    /* deep_tip has depth 4095; parenting sub_child (height 1) would push sub_grand to 4097 (>4096) */
    ASSERT_TRUE(rmj_ecs_set_parent(w, sub_child, deep_tip) == RMJ_ERR_CAPACITY);
    const rmj_comp_hierarchy* chi = (const rmj_comp_hierarchy*)rmj_ecs_get_const(w, sub_child, hid);
    const rmj_comp_hierarchy* ghi = (const rmj_comp_hierarchy*)rmj_ecs_get_const(w, sub_grand, hid);
    ASSERT_TRUE(chi && rmj_entity_eq(chi->parent, sub_parent) && chi->depth == 1U);
    ASSERT_TRUE(ghi && rmj_entity_eq(ghi->parent, sub_child) && ghi->depth == 2U);

    /* Propagate 4096-deep chain via O(N + max_depth) depth-bucketed fast path */
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(w, deep_tip, (rmj_transform){
        rmj_v3(1.0f, 2.0f, 3.0f), rmj_quat_id(), rmj_v3(1.0f, 1.0f, 1.0f)
    })));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_propagate_transforms(w)));
    const rmj_comp_transform* tip_tr = (const rmj_comp_transform*)rmj_ecs_get_const(w, deep_tip, tid);
    ASSERT_TRUE(tip_tr && !tip_tr->dirty && rmj_approx_eqf(tip_tr->world.m[12], 1.0f, 1e-4f));

    /* NaN alpha & NaN matrix guard */
    rmj_comp_transform nan_tr = *tip_tr;
    nan_tr.prev_world.m[0] = NAN;
    rmj_mat4 res_nan_a = rmj_ecs_lerp_world_transform(tip_tr, NAN);
    ASSERT_TRUE(rmj_approx_eqf(res_nan_a.m[12], tip_tr->world.m[12], 1e-5f));
    rmj_mat4 res_nan_m = rmj_ecs_lerp_world_transform(&nan_tr, 0.5f);
    ASSERT_TRUE(isnan(res_nan_m.m[0]));

    rmj_ecs_world_destroy(w);

    /* 4. set_parent OOM rollback + destroy_depth hook rejection */
    {
        ecs_oom_ctx octx = { rmj_memory_default_allocator(), false, 0U };
        rmj_allocator oa = { ecs_oom_alloc, ecs_oom_realloc, ecs_oom_free, &octx };
        rmj_ecs_world_desc owd = RMJ_DESC_INIT(rmj_ecs_world_desc);
        owd.alloc = &oa;
        owd.initial_entities = 128U;
        rmj_ecs_world* ow = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_world_create(&owd, &ow)));
        rmj_comp_id otid = RMJ_COMP_INVALID, ohid = RMJ_COMP_INVALID;
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_transform_components(ow, &otid, &ohid)));

        destroy_guard_ctx dg = { ow, RMJ_COMP_INVALID, RMJ_ENTITY_INVALID, false };
        rmj_comp_desc dcd = RMJ_DESC_INIT(rmj_comp_desc);
        dcd.name = "destroy_guard"; dcd.size = sizeof(rmj_u32); dcd.alignment = _Alignof(rmj_u32);
        dcd.on_destroy = on_destroy_check_reentry; dcd.user_data = &dg;
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_component(ow, &dcd, &dg.comp)));

        rmj_entity new_p, old_p, sub_r, nested;
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(ow, &new_p)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(ow, &old_p)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(ow, &sub_r)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(ow, &nested)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(ow, new_p, rmj_transform_id())));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(ow, old_p, rmj_transform_id())));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(ow, sub_r, rmj_transform_id())));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(ow, nested, rmj_transform_id())));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_parent(ow, sub_r, old_p)));
        rmj_entity first_c = RMJ_ENTITY_INVALID;
        for (int i = 0; i < 66; ++i) {
            rmj_entity c;
            ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(ow, &c)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(ow, c, rmj_transform_id())));
            ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_parent(ow, c, sub_r)));
            if (i == 0) first_c = c;
        }
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_parent(ow, nested, first_c)));
        /* Clear dirty flags so OOM cannot occur in mark_subtree and must fail cleanly inside set_parent */
        octx.fail_scratch = true;
        octx.failed = 0U;
        ASSERT_TRUE(rmj_ecs_set_parent(ow, sub_r, new_p) == RMJ_ERR_OUT_OF_MEMORY);
        ASSERT_TRUE(octx.failed > 0U);
        const rmj_comp_hierarchy* srh = (const rmj_comp_hierarchy*)rmj_ecs_get_const(ow, sub_r, ohid);
        const rmj_comp_hierarchy* nsh = (const rmj_comp_hierarchy*)rmj_ecs_get_const(ow, nested, ohid);
        const rmj_comp_hierarchy* nph = (const rmj_comp_hierarchy*)rmj_ecs_get_const(ow, new_p, ohid);
        ASSERT_TRUE(srh && rmj_entity_eq(srh->parent, old_p) && srh->depth == 1U);
        ASSERT_TRUE(nsh && rmj_entity_eq(nsh->parent, first_c) && nsh->depth == 3U);
        ASSERT_TRUE(nph == NULL); /* new_p must NOT have had hierarchy component added on failure */
        octx.fail_scratch = false;

        /* destroy_depth rejection check */
        rmj_u32 v = 7U;
        dg.target = new_p;
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_add(ow, new_p, dg.comp, &v)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_destroy(ow, new_p)));
        ASSERT_TRUE(dg.saw_reject);

        rmj_ecs_world_destroy(ow);
    }

    /* 5. Parallel ECS query dispatch & portable hierarchy prefab capture/instantiate */
    {
        rmj_ecs_world* w1 = NULL;
        rmj_ecs_world* w2 = NULL;
        rmj_ecs_world_desc pd = RMJ_DESC_INIT(rmj_ecs_world_desc);
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_world_create(&pd, &w1)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_world_create(&pd, &w2)));
        rmj_comp_id t1 = RMJ_COMP_INVALID, h1 = RMJ_COMP_INVALID;
        rmj_comp_id t2 = RMJ_COMP_INVALID, h2 = RMJ_COMP_INVALID;
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_transform_components(w1, &t1, &h1)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_transform_components(w2, &t2, &h2)));

        rmj_comp_desc vd = RMJ_DESC_INIT(rmj_comp_desc);
        vd.name = "val_comp"; vd.size = sizeof(rmj_u32); vd.alignment = _Alignof(rmj_u32);
        rmj_comp_id vc1 = RMJ_COMP_INVALID, vc2 = RMJ_COMP_INVALID;
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_component(w1, &vd, &vc1)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_component(w2, &vd, &vc2)));

        rmj_entity pr, pc;
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(w1, &pr)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(w1, &pc)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(w1, pr, (rmj_transform){
            rmj_v3(5.0f, 0.0f, 0.0f), rmj_quat_id(), rmj_v3(1.0f, 1.0f, 1.0f)
        })));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(w1, pc, (rmj_transform){
            rmj_v3(0.0f, 2.0f, 0.0f), rmj_quat_id(), rmj_v3(1.0f, 1.0f, 1.0f)
        })));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_parent(w1, pc, pr)));
        rmj_u32 v10 = 10U, v25 = 25U;
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_add(w1, pr, vc1, &v10)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_add(w1, pc, vc1, &v25)));

        rmj_ecs_prefab* pf = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_prefab_capture(w1, pr, &pf)));
        rmj_entity spawned_root = RMJ_ENTITY_INVALID;
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_prefab_instantiate(w2, pf, RMJ_ENTITY_INVALID, &spawned_root)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_propagate_transforms(w2)));
        const rmj_comp_hierarchy* rhi = (const rmj_comp_hierarchy*)rmj_ecs_get_const(w2, spawned_root, h2);
        ASSERT_TRUE(rhi && rmj_entity_is_valid(rhi->first_child));
        const rmj_comp_transform* ctr = (const rmj_comp_transform*)rmj_ecs_get_const(w2, rhi->first_child, t2);
        const rmj_u32* cv = (const rmj_u32*)rmj_ecs_get_const(w2, rhi->first_child, vc2);
        ASSERT_TRUE(ctr && rmj_approx_eqf(ctr->world.m[12], 5.0f, 1e-4f) &&
                    rmj_approx_eqf(ctr->world.m[13], 2.0f, 1e-4f));
        ASSERT_TRUE(cv && *cv == 25U);

        /* Verify parallel query callback runs cleanly over matched entities (serial + multi-chunk) */
        rmj_ecs_query_desc pq = RMJ_DESC_INIT(rmj_ecs_query_desc);
        pq.write_comps = &vc2; pq.write_count = 1U;
        rmj_ecs_prefab_destroy(pf);
        ASSERT_TRUE(rmj_ecs_query_for_each_parallel(w2, &pq, 1U, NULL, NULL,
                                                    NULL, NULL) == RMJ_ERR_INVALID_ARG);

        for (rmj_u32 i = 0U; i < 160U; ++i) {
            rmj_entity pe;
            ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(w2, &pe)));
            rmj_u32 init_v = i + 100U;
            ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_add(w2, pe, vc2, &init_v)));
        }
        /* Total entities with vc2: 2 (from prefab) + 160 = 162 */
        rmj_u32 hit_counts[300];
        memset(hit_counts, 0, sizeof(hit_counts));
        ecs_par_test_ctx ptc = { vc2, hit_counts, RMJ_ARRAY_COUNT(hit_counts), 0U };

        /* Serial fallback (parallel_for == NULL) */
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_query_for_each_parallel(
            w2, &pq, 32U, NULL, NULL, ecs_par_test_cb, &ptc)));
        ASSERT_TRUE(ptc.total_visits == 162U);
        ASSERT_TRUE(hit_counts[10] == 1U && hit_counts[25] == 1U);
        for (rmj_u32 i = 0U; i < 160U; ++i) ASSERT_TRUE(hit_counts[100U + i] == 1U);

        /* Multi-chunk parallel_for mock (batch_size=32 -> 6 chunks across 162 entities) */
        memset(hit_counts, 0, sizeof(hit_counts));
        ptc.total_visits = 0U;
        rmj_u32 mock_chunks = 0U;
        ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_query_for_each_parallel(
            w2, &pq, 32U, ecs_mock_par_for, &mock_chunks, ecs_par_test_cb, &ptc)));
        ASSERT_TRUE(mock_chunks == 6U);
        ASSERT_TRUE(ptc.total_visits == 162U);
        ASSERT_TRUE(hit_counts[11] == 1U && hit_counts[26] == 1U); /* mutated by serial pass */
        for (rmj_u32 i = 0U; i < 160U; ++i) ASSERT_TRUE(hit_counts[101U + i] == 1U);

        rmj_ecs_world_destroy(w1);
        rmj_ecs_world_destroy(w2);
    }
    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_log_init()));
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));

    ASSERT_TRUE(test_ecs_sparse_sets_queries_and_deferred() == 0);
    printf("[PASS] sparse-set ECS, query conflict checks & deferred cmd buffer\n");

    ASSERT_TRUE(test_transform_hierarchy_and_cycles() == 0);
    printf("[PASS] transform hierarchy, cycle rejection & safe orphan detach\n");

    ASSERT_TRUE(test_ecs_wave1b_regressions() == 0);
    printf("[PASS] Wave 1B ECS/transform regressions (aliasing, >128 chain, cmd_flush errors, overwrite)\n");

    ASSERT_TRUE(test_transform_shear_slerp_and_allocator() == 0);
    printf("[PASS] transform shear preservation, TRS/slerp unit basis, singular fallback & world allocator\n");

    ASSERT_TRUE(test_eng008_churn_and_deep_nonuniform() == 0);
    printf("[PASS] ENG-008 nested query lock, non-uniform/reflected hierarchies & atomic depth-limit reject\n");

    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    ASSERT_TRUE(leaks == 0U);
    printf("All ECS tests passed!\n");
    return 0;
}
