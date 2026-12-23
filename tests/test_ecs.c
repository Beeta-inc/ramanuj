#include "ramanuj/core/log.h"
#include "ramanuj/ecs/ecs.h"
#include "ramanuj/ecs/transform.h"

#include <stdio.h>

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

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_log_init()));
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));

    ASSERT_TRUE(test_ecs_sparse_sets_queries_and_deferred() == 0);
    printf("[PASS] sparse-set ECS, query conflict checks & deferred cmd buffer\n");

    ASSERT_TRUE(test_transform_hierarchy_and_cycles() == 0);
    printf("[PASS] transform hierarchy, cycle rejection & safe orphan detach\n");

    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    ASSERT_TRUE(leaks == 0U);
    printf("All ECS tests passed!\n");
    return 0;
}
