#include "ramanuj/ai/ai_core.h"
#include "ramanuj/ai/crowd.h"
#include "ramanuj/ai/navmesh.h"
#include "ramanuj/core/alloc.h"
#include "ramanuj/core/log.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_failures = 0;

#define CHECK(cond)                                                                         \
    do {                                                                                    \
        if (!(cond)) {                                                                      \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                \
            g_failures++;                                                                   \
        }                                                                                   \
    } while (0)

#define CHECK_OK(expr) CHECK(rmj_result_is_ok((expr)))

/* ==================== 1. NavMesh, A*, Funnel, Obstacles, Links, Raycast ==================== */

static void test_navmesh_validation_and_corridors(void) {
    /* Reject concave polygon */
    rmj_vec3 concave_v[4] = {
        { 0, 0, 0 }, { 4, 0, 0 }, { 1, 0, 1 }, { 0, 0, 4 }
    };
    rmj_u32 c_idx[4] = { 0, 1, 2, 3 };
    rmj_nav_poly_desc c_poly = { c_idx, 4, 1U, 1.0f };
    rmj_navmesh_desc bad_d = RMJ_DESC_INIT(rmj_navmesh_desc);
    bad_d.vertices = concave_v; bad_d.vertex_count = 4;
    bad_d.polys = &c_poly; bad_d.poly_count = 1;
    rmj_navmesh* bad_nav = NULL;
    CHECK(rmj_navmesh_create(&bad_d, &bad_nav) == RMJ_ERR_INVALID_ARG);

    /* Reject degenerate zero-area polygon */
    rmj_vec3 col_v[3] = { { 0, 0, 0 }, { 2, 0, 0 }, { 4, 0, 0 } };
    rmj_u32 col_idx[3] = { 0, 1, 2 };
    rmj_nav_poly_desc col_poly = { col_idx, 3, 1U, 1.0f };
    bad_d.vertices = col_v; bad_d.vertex_count = 3;
    bad_d.polys = &col_poly;
    CHECK(rmj_navmesh_create(&bad_d, &bad_nav) == RMJ_ERR_INVALID_ARG);

    /* Reject duplicate vertex index inside polygon */
    rmj_u32 dup_idx[3] = { 0, 1, 0 };
    rmj_nav_poly_desc dup_poly = { dup_idx, 3, 1U, 1.0f };
    bad_d.vertices = concave_v; bad_d.vertex_count = 4;
    bad_d.polys = &dup_poly;
    CHECK(rmj_navmesh_create(&bad_d, &bad_nav) == RMJ_ERR_INVALID_ARG);

    /* U-shaped corridor (5 quads):
     * [0] (0..4, 0..4) -> [1] (0..4, 4..8) -> [2] (4..8, 4..8) -> [3] (8..12, 4..8) -> [4] (8..12, 0..4)
     * Inner corners that funnel MUST pull tightly around: (4, 0, 4) and (8, 0, 4).
     */
    rmj_vec3 u_verts[] = {
        { 0, 0, 0 }, { 4, 0, 0 }, { 4, 0, 4 }, { 0, 0, 4 },   /* 0..3 */
        { 4, 0, 8 }, { 0, 0, 8 },                             /* 4..5 */
        { 8, 0, 4 }, { 8, 0, 8 },                             /* 6..7 */
        { 12, 0, 4 }, { 12, 0, 8 },                           /* 8..9 */
        { 8, 0, 0 }, { 12, 0, 0 }                             /* 10..11 */
    };
    rmj_u32 p0[] = { 0, 1, 2, 3 };
    rmj_u32 p1[] = { 3, 2, 4, 5 };
    rmj_u32 p2[] = { 2, 6, 7, 4 };
    rmj_u32 p3[] = { 6, 8, 9, 7 };
    rmj_u32 p4[] = { 10, 11, 8, 6 };
    rmj_nav_poly_desc u_polys[] = {
        { p0, 4, 1U, 1.0f }, { p1, 4, 1U, 1.0f }, { p2, 4, 1U, 1.0f },
        { p3, 4, 1U, 1.0f }, { p4, 4, 1U, 1.0f }
    };
    rmj_navmesh_desc nd = RMJ_DESC_INIT(rmj_navmesh_desc);
    nd.vertices = u_verts; nd.vertex_count = 12;
    nd.polys = u_polys; nd.poly_count = 5;
    rmj_navmesh* nav = NULL;
    CHECK_OK(rmj_navmesh_create(&nd, &nav));
    CHECK(rmj_navmesh_poly_count(nav) == 5U);

    rmj_nav_waypoint wps[16];
    rmj_u32 cnt = 0U;
    rmj_f32 cost = 0.0f;
    CHECK_OK(rmj_navmesh_find_path(nav, rmj_v3(1, 0, 1), rmj_v3(11, 0, 1), NULL, wps, 16, &cnt, &cost));
    CHECK(cnt == 4U);
    if (cnt == 4U) {
        CHECK(rmj_v3_dist(wps[0].pos, rmj_v3(1, 0, 1)) < 1e-3f);
        CHECK(rmj_v3_dist(wps[1].pos, rmj_v3(4, 0, 4)) < 1e-3f);
        CHECK(rmj_v3_dist(wps[2].pos, rmj_v3(8, 0, 4)) < 1e-3f);
        CHECK(rmj_v3_dist(wps[3].pos, rmj_v3(11, 0, 1)) < 1e-3f);
    }

    /* Truncation check: max_waypoints = 2 returns RMJ_ERR_CAPACITY with prefix */
    rmj_u32 trunc_cnt = 0U;
    CHECK(rmj_navmesh_find_path(nav, rmj_v3(1, 0, 1), rmj_v3(11, 0, 1), NULL, wps, 2, &trunc_cnt, NULL) ==
          RMJ_ERR_CAPACITY);
    CHECK(trunc_cnt == 2U);

    /* Reachability query with max_waypoints == 0 */
    rmj_u32 q_cnt = 99U;
    rmj_f32 q_cost = 0.0f;
    CHECK_OK(rmj_navmesh_find_path(nav, rmj_v3(1, 0, 1), rmj_v3(11, 0, 1), NULL, NULL, 0, &q_cnt, &q_cost));
    CHECK(q_cnt == 0U && q_cost > 10.0f);

    /* Raycast across walkable corridor vs hitting inner wall */
    rmj_nav_ray_hit hit;
    CHECK_OK(rmj_navmesh_raycast(nav, rmj_v3(2, 0, 1), rmj_v3(2, 0, 7), NULL, &hit));
    CHECK(!hit.hit && hit.t > 0.999f);
    CHECK_OK(rmj_navmesh_raycast(nav, rmj_v3(2, 0, 2), rmj_v3(10, 0, 2), NULL, &hit));
    CHECK(hit.hit && fabsf(hit.point.x - 4.0f) < 1e-2f && hit.normal.x < -0.9f);
    /* Starting right on wall edge pointing inward must NOT bounce at t=0 */
    CHECK_OK(rmj_navmesh_raycast(nav, rmj_v3(0.0f, 0.0f, 2.0f), rmj_v3(3.0f, 0.0f, 2.0f), NULL, &hit));
    CHECK(!hit.hit);

    /* Dynamic obstacle blocking middle poly p2 cuts path until disabled/removed */
    rmj_nav_obstacle_desc obs_d = { 0 };
    obs_d.type = RMJ_NAV_OBSTACLE_BOX;
    obs_d.center = rmj_v3(6.0f, 0.0f, 6.0f);
    obs_d.half_extents = rmj_v3(0.5f, 1.0f, 0.5f);
    obs_d.blocks_fully = true;
    rmj_nav_obstacle_h obs = RMJ_NAV_OBSTACLE_INVALID;
    CHECK_OK(rmj_nav_obstacle_add(nav, &obs_d, &obs));
    CHECK(rmj_navmesh_find_path(nav, rmj_v3(1, 0, 1), rmj_v3(11, 0, 1), NULL, wps, 16, &cnt, NULL) ==
          RMJ_ERR_NOT_FOUND);
    /* Raycast stops before blocked p2 */
    CHECK_OK(rmj_navmesh_raycast(nav, rmj_v3(2, 0, 6), rmj_v3(10, 0, 6), NULL, &hit));
    CHECK(hit.hit && fabsf(hit.point.x - 4.0f) < 1e-2f);

    /* Disable -> path works again; remove -> stale handle rejected */
    CHECK_OK(rmj_nav_obstacle_set_enabled(nav, obs, false));
    CHECK_OK(rmj_navmesh_find_path(nav, rmj_v3(1, 0, 1), rmj_v3(11, 0, 1), NULL, wps, 16, &cnt, NULL));
    CHECK_OK(rmj_nav_obstacle_remove(nav, obs));
    CHECK(!rmj_result_is_ok(rmj_nav_obstacle_remove(nav, obs)));
    CHECK(!rmj_result_is_ok(rmj_nav_obstacle_set_enabled(nav, obs, true)));

    /* Exact cylinder obstacle test on diagonal triangle: AABB overlaps but circle does NOT */
    rmj_vec3 tri_v[] = { { 0, 0, 0 }, { 10, 0, 0 }, { 0, 0, 10 } };
    rmj_u32 tri_i[] = { 0, 1, 2 };
    rmj_nav_poly_desc tri_p = { tri_i, 3, 1U, 1.0f };
    rmj_navmesh_desc td = RMJ_DESC_INIT(rmj_navmesh_desc);
    td.vertices = tri_v; td.vertex_count = 3; td.polys = &tri_p; td.poly_count = 1;
    rmj_navmesh* tnav = NULL;
    CHECK_OK(rmj_navmesh_create(&td, &tnav));
    rmj_nav_obstacle_desc cyl = { 0 };
    cyl.type = RMJ_NAV_OBSTACLE_CYLINDER;
    cyl.center = rmj_v3(9.0f, 0.0f, 9.0f); /* Inside AABB [0..10]^2, far outside hypotenuse x+z=10 */
    cyl.radius = 1.0f; cyl.height = 2.0f; cyl.blocks_fully = true;
    rmj_nav_obstacle_h cyl_h = RMJ_NAV_OBSTACLE_INVALID;
    CHECK_OK(rmj_nav_obstacle_add(tnav, &cyl, &cyl_h));
    rmj_u32 found_p = RMJ_NAV_NO_POLY;
    CHECK_OK(rmj_navmesh_find_nearest_poly(tnav, rmj_v3(1, 0, 1), rmj_v3(2, 2, 2), NULL, &found_p, NULL));
    CHECK(found_p == 0U);
    rmj_navmesh_destroy(tnav);

    rmj_navmesh_destroy(nav);
}

static void test_navmesh_area_costs_and_offmesh_links(void) {
    /* Diamond graph: start [0] -> cheap-low-cost road [1] (cost 0.1) vs heavy mud [2] (cost 5.0) -> end [3].
     * Also tests A* heuristic admissibility when area_cost < 1.0f!
     */
    rmj_vec3 v[] = {
        { 0, 0, 0 }, { 4, 0, 0 }, { 4, 0, 4 }, { 0, 0, 4 },    /* 0: start (0..4, 0..4) */
        { 4, 0, 4 }, { 8, 0, 4 }, { 8, 0, 8 }, { 4, 0, 8 },    /* 1: upper detour (long, cost 0.1) */
        { 4, 0, 0 }, { 8, 0, 0 }, { 8, 0, 4 }, { 4, 0, 4 },    /* 2: direct lane (short, cost 5.0) */
        { 8, 0, 0 }, { 12, 0, 0 }, { 12, 0, 4 }, { 8, 0, 4 }   /* 3: end */
    };
    rmj_u32 i0[] = { 0, 1, 2, 3 };
    rmj_u32 i1[] = { 4, 5, 6, 7 };
    rmj_u32 i2[] = { 8, 9, 10, 11 };
    rmj_u32 i3[] = { 12, 13, 14, 15 };
    /* Connect [0] to [1] via diagonal? Make [0] tall (0..4, 0..8) and [3] tall (8..12, 0..8) */
    v[2] = rmj_v3(4, 0, 8); v[3] = rmj_v3(0, 0, 8);
    v[14] = rmj_v3(12, 0, 8); v[15] = rmj_v3(8, 0, 8);
    /* Split [0] shared edge? Simpler: 0->1 and 0->2 with welded separate vertices! */
    rmj_vec3 v2[] = {
        { 0, 0, 0 }, { 4, 0, 0 }, { 4, 0, 4 }, { 0, 0, 4 },     /* 0: left-bot */
        { 0, 0, 4 }, { 4, 0, 4 }, { 4, 0, 8 }, { 0, 0, 8 },     /* 1: left-top */
        { 4, 0, 4 }, { 8, 0, 4 }, { 8, 0, 8 }, { 4, 0, 8 },     /* 2: top-mid (area 0x2, cost 0.25) */
        { 4, 0, 0 }, { 8, 0, 0 }, { 8, 0, 4 }, { 4, 0, 4 },     /* 3: bot-mid (area 0x4, cost 8.0) */
        { 8, 0, 0 }, { 12, 0, 0 }, { 12, 0, 4 }, { 8, 0, 4 },   /* 4: right-bot */
        { 8, 0, 4 }, { 12, 0, 4 }, { 12, 0, 8 }, { 8, 0, 8 }    /* 5: right-top */
    };
    (void)v; (void)i0; (void)i1; (void)i2; (void)i3;
    rmj_u32 q0[] = { 0, 1, 2, 3 };
    rmj_u32 q1[] = { 4, 5, 6, 7 };
    rmj_u32 q2[] = { 8, 9, 10, 11 };
    rmj_u32 q3[] = { 12, 13, 14, 15 };
    rmj_u32 q4[] = { 16, 17, 18, 19 };
    rmj_u32 q5[] = { 20, 21, 22, 23 };
    rmj_nav_poly_desc ps[] = {
        { q0, 4, 1U, 1.0f }, { q1, 4, 1U, 1.0f },
        { q2, 4, 2U, 0.25f }, { q3, 4, 4U, 8.0f },
        { q4, 4, 1U, 1.0f }, { q5, 4, 1U, 1.0f }
    };
    rmj_navmesh_desc nd = RMJ_DESC_INIT(rmj_navmesh_desc);
    nd.vertices = v2; nd.vertex_count = 24;
    nd.polys = ps; nd.poly_count = 6;
    rmj_navmesh* nav = NULL;
    CHECK_OK(rmj_navmesh_create(&nd, &nav));

    rmj_nav_waypoint wps[16];
    rmj_u32 cnt = 0U;
    rmj_f32 cost = 0.0f;
    CHECK_OK(rmj_navmesh_find_path(nav, rmj_v3(2, 0, 2), rmj_v3(10, 0, 2), NULL, wps, 16, &cnt, &cost));
    bool used_top = false;
    for (rmj_u32 i = 0U; i < cnt; ++i) if (wps[i].poly_index == 2U || wps[i].pos.z >= 3.99f) used_top = true;
    CHECK(used_top);

    /* Exclude area flag 2U -> forced through bot-mid area 4U */
    rmj_nav_query_filter flt = { 0U, 2U };
    CHECK_OK(rmj_navmesh_find_path(nav, rmj_v3(2, 0, 2), rmj_v3(10, 0, 2), &flt, wps, 16, &cnt, &cost));
    CHECK(cnt == 2U && cost > 30.0f);
    rmj_navmesh_destroy(nav);

    /* Disconnected islands joined by one-way & bidirectional off-mesh links */
    rmj_vec3 iv[] = {
        { 0, 0, 0 }, { 4, 0, 0 }, { 4, 0, 4 }, { 0, 0, 4 },        /* 0: island A */
        { 20, 4, 0 }, { 24, 4, 0 }, { 24, 4, 4 }, { 20, 4, 4 },    /* 1: island B (elevated) */
        { 40, 0, 0 }, { 44, 0, 0 }, { 44, 0, 4 }, { 40, 0, 4 }     /* 2: island C */
    };
    rmj_u32 ia[] = { 0, 1, 2, 3 };
    rmj_u32 ib[] = { 4, 5, 6, 7 };
    rmj_u32 ic[] = { 8, 9, 10, 11 };
    rmj_nav_poly_desc ip[] = {
        { ia, 4, 1U, 1.0f }, { ib, 4, 1U, 1.0f }, { ic, 4, 1U, 1.0f }
    };
    rmj_nav_link_desc links[2] = {
        { { 3.5f, 0, 2 }, { 20.5f, 4, 2 }, 1.0f, 2.0f, 1U, 42U, false }, /* One-way A -> B, cheap teleport cost */
        { { 23.5f, 4, 2 }, { 40.5f, 0, 2 }, 1.0f, 0.0f, 1U, 99U, true }  /* Bidirectional B <-> C */
    };
    rmj_navmesh_desc ind = RMJ_DESC_INIT(rmj_navmesh_desc);
    ind.vertices = iv; ind.vertex_count = 12;
    ind.polys = ip; ind.poly_count = 3;
    ind.links = links; ind.link_count = 2;
    rmj_navmesh* inav = NULL;
    CHECK_OK(rmj_navmesh_create(&ind, &inav));
    CHECK(rmj_navmesh_link_count(inav) == 2U);

    CHECK_OK(rmj_navmesh_find_path(inav, rmj_v3(1, 0, 2), rmj_v3(43, 0, 2), NULL, wps, 16, &cnt, &cost));
    CHECK(cnt == 6U);
    CHECK(wps[1].is_offmesh_start && wps[1].link_user_tag == 42U);
    CHECK(wps[2].is_offmesh_end && wps[2].link_user_tag == 42U);
    CHECK(wps[3].is_offmesh_start && wps[3].link_user_tag == 99U);
    CHECK(wps[4].is_offmesh_end && wps[4].link_user_tag == 99U);

    /* Reverse C -> B works (bidirectional), B -> A fails (one-way) */
    CHECK_OK(rmj_navmesh_find_path(inav, rmj_v3(43, 0, 2), rmj_v3(21, 4, 2), NULL, wps, 16, &cnt, NULL));
    CHECK(rmj_navmesh_find_path(inav, rmj_v3(21, 4, 2), rmj_v3(1, 0, 2), NULL, wps, 16, &cnt, NULL) ==
          RMJ_ERR_NOT_FOUND);

    rmj_navmesh_destroy(inav);
}

/* ==================== 2. Blackboard, Perception/Memory, BT, Utility ==================== */

typedef struct bt_test_ctx {
    rmj_u32 action_ticks;
    rmj_u32 par_a_ticks;
    rmj_u32 par_b_ticks;
} bt_test_ctx;

static bool test_bt_cond(void* ud, rmj_ai_blackboard* bb, rmj_u32 tag) {
    (void)ud;
    if (tag == 10U) {
        bool alert = false;
        return rmj_result_is_ok(rmj_ai_bb_get_bool(bb, "alert", &alert)) && alert;
    }
    return false;
}

static rmj_ai_bt_status test_bt_action(void* ud, rmj_ai_blackboard* bb, rmj_u32 tag, rmj_f32 dt) {
    (void)bb; (void)dt;
    bt_test_ctx* ctx = (bt_test_ctx*)ud;
    if (tag == 1U) {
        ctx->action_ticks++;
        return (ctx->action_ticks >= 3U) ? RMJ_AI_BT_SUCCESS : RMJ_AI_BT_RUNNING;
    }
    if (tag == 2U) {
        ctx->par_a_ticks++;
        return (ctx->par_a_ticks >= 2U) ? RMJ_AI_BT_SUCCESS : RMJ_AI_BT_RUNNING;
    }
    if (tag == 3U) {
        ctx->par_b_ticks++;
        return (ctx->par_b_ticks >= 1U) ? RMJ_AI_BT_SUCCESS : RMJ_AI_BT_RUNNING;
    }
    return RMJ_AI_BT_FAILURE;
}

static bool test_los_wall_at_x5(void* ud, rmj_vec3 a, rmj_vec3 b) {
    (void)ud;
    if ((a.x < 5.0f && b.x > 5.0f) || (a.x > 5.0f && b.x < 5.0f)) return false;
    return true;
}

static void test_ai_core(void) {
    /* Blackboard: all types, strict type check, capacity, clear */
    rmj_ai_bb_desc bbd = RMJ_DESC_INIT(rmj_ai_bb_desc);
    bbd.max_keys = 8U;
    rmj_ai_blackboard* bb = NULL;
    CHECK_OK(rmj_ai_bb_create(&bbd, &bb));
    CHECK_OK(rmj_ai_bb_set_bool(bb, "alert", true));
    CHECK_OK(rmj_ai_bb_set_int(bb, "ammo", 12));
    CHECK_OK(rmj_ai_bb_set_float(bb, "stress", 0.75f));
    CHECK_OK(rmj_ai_bb_set_vec3(bb, "goal", rmj_v3(1, 2, 3)));
    CHECK_OK(rmj_ai_bb_set_u64(bb, "target_id", 9999999999ULL));
    CHECK(rmj_ai_bb_set_int(bb, "alert", 5) == RMJ_ERR_INVALID_ARG); /* Type mismatch */
    CHECK(rmj_ai_bb_set_float(bb, "nan_key", NAN) == RMJ_ERR_INVALID_ARG);
    rmj_u64 tid = 0;
    CHECK_OK(rmj_ai_bb_get_u64(bb, "target_id", &tid));
    CHECK(tid == 9999999999ULL);

    /* Perception: FOV cone, LOS blocking, hearing attenuation, memory decay & eviction */
    rmj_ai_perception_desc pd = RMJ_DESC_INIT(rmj_ai_perception_desc);
    pd.max_memories = 2U;
    pd.config.sight_range = 20.0f;
    pd.config.sight_half_angle_rad = RMJ_PI * 0.25f;
    pd.config.close_sense_radius = 1.5f;
    pd.config.hearing_range = 15.0f;
    pd.config.hearing_threshold = 0.25f;
    pd.config.memory_max_age = 2.0f;
    pd.config.memory_decay_rate = 0.5f;
    rmj_ai_perception* perc = NULL;
    CHECK_OK(rmj_ai_perception_create(&pd, &perc));

    rmj_ai_stimulus stims[] = {
        { 101ULL, RMJ_AI_STIM_SIGHT, { 0, 0, -10 }, { 0, 0, 0 }, 1.0f, 3.0f, 1U },  /* Visible */
        { 102ULL, RMJ_AI_STIM_SIGHT, { 0, 0, 10 },  { 0, 0, 0 }, 1.0f, 9.0f, 1U },  /* Behind FOV */
        { 103ULL, RMJ_AI_STIM_SIGHT, { 8, 0, -4 },  { 0, 0, 0 }, 1.0f, 9.0f, 1U },  /* Blocked by x=5 LOS */
        { 104ULL, RMJ_AI_STIM_SOUND, { 6, 0, 0 },   { 0, 0, 0 }, 1.0f, 1.5f, 1U }   /* Audible through wall */
    };
    CHECK_OK(rmj_ai_perception_update(perc, rmj_v3(0, 0, 0), rmj_v3(0, 0, -1),
                                      stims, 4U, test_los_wall_at_x5, NULL, 0.1f));
    CHECK(rmj_ai_perception_memory_count(perc) == 2U);
    rmj_ai_memory_entry best = { 0 };
    CHECK(rmj_ai_perception_get_best_threat(perc, &best));
    CHECK(best.entity_id == 101ULL);
    CHECK(!rmj_ai_perception_find_memory(perc, 102ULL, NULL));
    CHECK(!rmj_ai_perception_find_memory(perc, 103ULL, NULL));
    CHECK(rmj_ai_perception_find_memory(perc, 104ULL, NULL));

    /* Advance 1.0s with no stimuli -> confidence decays, then another 2.0s expires all */
    CHECK_OK(rmj_ai_perception_update(perc, rmj_v3(0, 0, 0), rmj_v3(0, 0, -1), NULL, 0U, NULL, NULL, 1.0f));
    rmj_ai_memory_entry m101 = { 0 };
    CHECK(rmj_ai_perception_find_memory(perc, 101ULL, &m101));
    CHECK(m101.confidence < 0.5f && m101.confidence > 0.0f);
    CHECK_OK(rmj_ai_perception_update(perc, rmj_v3(0, 0, 0), rmj_v3(0, 0, -1), NULL, 0U, NULL, NULL, 2.0f));
    CHECK(rmj_ai_perception_memory_count(perc) == 0U);
    rmj_ai_perception_destroy(perc);

    /* Behavior Tree: reject cycle, test SEQUENCE(COND, INVERTER(fail), PARALLEL(act2, act3), act1 RUNNING->SUCCESS) */
    rmj_ai_bt_node_desc cyc[2] = {
        { RMJ_AI_BT_INVERTER, { 1 }, 1, 0, 0, 0, 0 },
        { RMJ_AI_BT_INVERTER, { 0 }, 1, 0, 0, 0, 0 }
    };
    rmj_ai_bt_desc cycd = RMJ_DESC_INIT(rmj_ai_bt_desc);
    cycd.nodes = cyc; cycd.node_count = 2; cycd.root_index = 0;
    rmj_ai_bt_tree* bad_bt = NULL;
    CHECK(rmj_ai_bt_create(&cycd, &bad_bt) == RMJ_ERR_INVALID_ARG);

    rmj_ai_bt_node_desc nodes[8] = {
        /* 0: ROOT SEQUENCE -> [1, 2, 4, 7] */
        { RMJ_AI_BT_SEQUENCE,  { 1, 2, 4, 7 }, 4, 0,  0, 0, 0 },
        /* 1: CONDITION alert */
        { RMJ_AI_BT_CONDITION, { 0 },          0, 10, 0, 0, 0 },
        /* 2: INVERTER of always-false cond 3 */
        { RMJ_AI_BT_INVERTER,  { 3 },          1, 0,  0, 0, 0 },
        { RMJ_AI_BT_CONDITION, { 0 },          0, 99, 0, 0, 0 },
        /* 4: PARALLEL (require all) -> [5 (tag 2, 2 ticks), 6 (tag 3, 1 tick)] */
        { RMJ_AI_BT_PARALLEL,  { 5, 6 },       2, 0,  0, RMJ_AI_BT_PAR_REQUIRE_ALL, RMJ_AI_BT_PAR_REQUIRE_ONE },
        { RMJ_AI_BT_ACTION,    { 0 },          0, 2,  0, 0, 0 },
        { RMJ_AI_BT_ACTION,    { 0 },          0, 3,  0, 0, 0 },
        { RMJ_AI_BT_ACTION,    { 0 },          0, 1,  0, 0, 0 }
    };
    rmj_ai_bt_desc btd = RMJ_DESC_INIT(rmj_ai_bt_desc);
    btd.nodes = nodes; btd.node_count = 8; btd.root_index = 0;
    rmj_ai_bt_tree* tree = NULL;
    CHECK_OK(rmj_ai_bt_create(&btd, &tree));
    rmj_ai_bt_instance* bt_inst = NULL;
    CHECK_OK(rmj_ai_bt_instance_create(tree, NULL, &bt_inst));
    CHECK(rmj_ai_bt_instance_memory_bytes(bt_inst) > 0U);

    bt_test_ctx bctx = { 0 };
    rmj_ai_bt_callbacks cbs = { test_bt_cond, test_bt_action, &bctx };
    rmj_ai_bt_status st = RMJ_AI_BT_FAILURE;
    /* Tick 1: par starts running (tag 2 -> RUNNING, tag 3 -> SUCCESS) */
    CHECK_OK(rmj_ai_bt_tick(bt_inst, bb, &cbs, 0.1f, &st));
    CHECK(st == RMJ_AI_BT_RUNNING && bctx.par_a_ticks == 1U && bctx.par_b_ticks == 1U);
    /* Tick 2: tag 2 finishes (tag 3 NOT re-ticked!), par succeeds, falls through to tag 1 (tick 1 -> RUNNING) */
    CHECK_OK(rmj_ai_bt_tick(bt_inst, bb, &cbs, 0.1f, &st));
    CHECK(st == RMJ_AI_BT_RUNNING && bctx.par_a_ticks == 2U && bctx.par_b_ticks == 1U && bctx.action_ticks == 1U);
    CHECK_OK(rmj_ai_bt_tick(bt_inst, bb, &cbs, 0.1f, &st));
    CHECK(st == RMJ_AI_BT_RUNNING && bctx.action_ticks == 2U);
    CHECK_OK(rmj_ai_bt_tick(bt_inst, bb, &cbs, 0.1f, &st));
    CHECK(st == RMJ_AI_BT_SUCCESS && bctx.action_ticks == 3U);

    rmj_ai_bt_instance_destroy(bt_inst);
    rmj_ai_bt_destroy(tree);
    rmj_ai_bb_destroy(bb);

    /* Utility Scorer: response curves + invert + compensation */
    rmj_ai_consideration c_heal[] = {
        { 0.15f, 0.0f, 1.0f, RMJ_AI_CURVE_QUADRATIC, 2.0f, 0.0f, true } /* low HP -> high heal score */
    };
    rmj_ai_consideration c_attack[] = {
        { 0.9f, 0.0f, 1.0f, RMJ_AI_CURVE_LINEAR, 0.0f, 0.0f, false },
        { 0.1f, 0.0f, 1.0f, RMJ_AI_CURVE_STEP,   0.0f, 0.5f, false }    /* below threshold -> 0 */
    };
    rmj_ai_utility_action acts[] = {
        { 1U, c_attack, 2U, 1.0f },
        { 2U, c_heal,   1U, 1.0f }
    };
    rmj_f32 scores[2] = { 0 };
    rmj_u32 best_i = 99U;
    rmj_f32 best_s = 0.0f;
    CHECK_OK(rmj_ai_utility_eval(acts, 2U, scores, &best_i, &best_s));
    CHECK(best_i == 1U && scores[0] == 0.0f && best_s > 0.95f);
}

/* ==================== 3. Crowd Spatial-Hash Avoidance & 4-Tier Simulation LOD ==================== */

typedef struct crowd_cb_tracker {
    rmj_u32 calls_by_lod[RMJ_AI_LOD_COUNT];
} crowd_cb_tracker;

static void crowd_cb(void* ud, rmj_crowd_agent_h agent, rmj_ai_lod lod, rmj_f32 dt) {
    (void)agent; (void)dt;
    crowd_cb_tracker* t = (crowd_cb_tracker*)ud;
    t->calls_by_lod[lod]++;
}

static void test_crowd_avoidance_and_lod(void) {
    /* Flat open navmesh 40x40 */
    rmj_vec3 mv[] = { { -20, 0, -20 }, { 20, 0, -20 }, { 20, 0, 20 }, { -20, 0, 20 } };
    rmj_u32 mi[] = { 0, 1, 2, 3 };
    rmj_nav_poly_desc mp = { mi, 4, 1U, 1.0f };
    rmj_navmesh_desc nd = RMJ_DESC_INIT(rmj_navmesh_desc);
    nd.vertices = mv; nd.vertex_count = 4; nd.polys = &mp; nd.poly_count = 1;
    rmj_navmesh* nav = NULL;
    CHECK_OK(rmj_navmesh_create(&nd, &nav));

    crowd_cb_tracker cbt = { { 0 } };
    rmj_crowd_desc cd = RMJ_DESC_INIT(rmj_crowd_desc);
    cd.navmesh = nav;
    cd.max_agents = 32U;
    cd.spatial_cell_size = 3.0f;
    cd.decision_fn = crowd_cb;
    cd.decision_user_data = &cbt;
    rmj_crowd* crowd = NULL;
    CHECK_OK(rmj_crowd_create(&cd, &crowd));

    /* 2 agents walking directly head-on across origin: must pass without overlapping or deadlock */
    rmj_crowd_agent_desc a_desc = { 0 };
    a_desc.radius = 0.5f; a_desc.max_speed = 4.0f; a_desc.position = rmj_v3(-8, 0, 0);
    rmj_crowd_agent_h a0 = RMJ_CROWD_AGENT_INVALID, a1 = RMJ_CROWD_AGENT_INVALID;
    CHECK_OK(rmj_crowd_agent_add(crowd, &a_desc, &a0));
    a_desc.position = rmj_v3(8, 0, 0);
    CHECK_OK(rmj_crowd_agent_add(crowd, &a_desc, &a1));
    CHECK_OK(rmj_crowd_agent_set_goal(crowd, a0, rmj_v3(8, 0, 0)));
    CHECK_OK(rmj_crowd_agent_set_goal(crowd, a1, rmj_v3(-8, 0, 0)));

    rmj_f32 min_sep = 100.0f;
    for (int step = 0; step < 300; ++step) {
        CHECK_OK(rmj_crowd_update(crowd, NULL, 0U, 1.0f / 30.0f));
        rmj_crowd_agent_state s0, s1;
        CHECK_OK(rmj_crowd_agent_get_state(crowd, a0, &s0));
        CHECK_OK(rmj_crowd_agent_get_state(crowd, a1, &s1));
        rmj_f32 d = rmj_v3_dist(s0.position, s1.position);
        if (d < min_sep) min_sep = d;
    }
    rmj_crowd_agent_state f0, f1;
    CHECK_OK(rmj_crowd_agent_get_state(crowd, a0, &f0));
    CHECK_OK(rmj_crowd_agent_get_state(crowd, a1, &f1));
    CHECK(min_sep >= 0.99f); /* 2 * radius = 1.0m */
    CHECK(rmj_v3_dist(f0.position, rmj_v3(8, 0, 0)) < 0.8f);
    CHECK(rmj_v3_dist(f1.position, rmj_v3(-8, 0, 0)) < 0.8f);

    /* Traffic yield = 0 freezes speed cleanly */
    CHECK_OK(rmj_crowd_agent_set_goal(crowd, a0, rmj_v3(-8, 0, 0)));
    CHECK_OK(rmj_crowd_agent_set_traffic_yield(crowd, a0, 0.0f));
    rmj_vec3 pre_yield = f0.position;
    CHECK_OK(rmj_crowd_update(crowd, NULL, 0U, 0.5f));
    CHECK_OK(rmj_crowd_agent_get_state(crowd, a0, &f0));
    CHECK(rmj_v3_dist(f0.position, pre_yield) < 0.5f);

    rmj_crowd_destroy(crowd);
    rmj_navmesh_destroy(nav);

    /* 4-Tier Simulation LOD: FULL / REDUCED / MACRO / DORMANT + hysteresis + persistent state */
    memset(&cbt, 0, sizeof(cbt));
    rmj_crowd_desc ld = RMJ_DESC_INIT(rmj_crowd_desc);
    ld.max_agents = 8U;
    ld.lod.dist_reduced = 20.0f;
    ld.lod.dist_macro = 60.0f;
    ld.lod.dist_dormant = 150.0f;
    ld.lod.hysteresis = 5.0f;
    ld.lod.reduced_decision_interval = 0.25f;
    ld.lod.macro_update_interval = 0.5f;
    ld.decision_fn = crowd_cb;
    ld.decision_user_data = &cbt;
    CHECK_OK(rmj_crowd_create(&ld, &crowd));

    int tag_cookie = 777;
    rmj_crowd_agent_desc gd = { 0 };
    gd.max_speed = 5.0f; gd.position = rmj_v3(0, 0, 0);
    gd.group_id = 3U; gd.user_tag = 55U; gd.user_data = &tag_cookie;
    rmj_crowd_agent_h ag = RMJ_CROWD_AGENT_INVALID;
    CHECK_OK(rmj_crowd_agent_add(crowd, &gd, &ag));
    CHECK_OK(rmj_crowd_agent_set_goal(crowd, ag, rmj_v3(10, 0, 0)));

    rmj_crowd_lod_anchor anc = { rmj_v3(0, 0, 0) };
    rmj_crowd_agent_state st;
    CHECK_OK(rmj_crowd_update(crowd, &anc, 1U, 0.1f));
    CHECK_OK(rmj_crowd_agent_get_state(crowd, ag, &st));
    CHECK(st.lod == RMJ_AI_LOD_FULL);

    /* Move anchor to 25m -> REDUCED; move back to 18m (inside hysteresis [15..20]) -> stays REDUCED */
    anc.position = rmj_v3(25, 0, 0);
    CHECK_OK(rmj_crowd_update(crowd, &anc, 1U, 0.1f));
    CHECK_OK(rmj_crowd_agent_get_state(crowd, ag, &st));
    CHECK(st.lod == RMJ_AI_LOD_REDUCED);
    anc.position = rmj_v3(18, 0, 0);
    CHECK_OK(rmj_crowd_update(crowd, &anc, 1U, 0.1f));
    CHECK_OK(rmj_crowd_agent_get_state(crowd, ag, &st));
    CHECK(st.lod == RMJ_AI_LOD_REDUCED);

    /* Move anchor to 200m -> DORMANT: zero movement, zero callbacks, persistent state intact! */
    rmj_vec3 saved_pos = st.position;
    anc.position = rmj_v3(200, 0, 0);
    rmj_u32 pre_dorm_cb = cbt.calls_by_lod[RMJ_AI_LOD_DORMANT];
    for (int k = 0; k < 20; ++k) CHECK_OK(rmj_crowd_update(crowd, &anc, 1U, 0.1f));
    CHECK_OK(rmj_crowd_agent_get_state(crowd, ag, &st));
    CHECK(st.lod == RMJ_AI_LOD_DORMANT);
    CHECK(rmj_v3_dist(st.position, saved_pos) < 1e-6f);
    CHECK(cbt.calls_by_lod[RMJ_AI_LOD_DORMANT] == pre_dorm_cb);
    CHECK(st.has_goal && rmj_v3_dist(st.goal_pos, rmj_v3(10, 0, 0)) < 1e-4f);
    CHECK(st.group_id == 3U && st.user_tag == 55U && st.user_data == &tag_cookie);

    /* Bring anchor to 80m -> MACRO: abstract progress resumes toward preserved goal */
    anc.position = rmj_v3(80, 0, 0);
    for (int k = 0; k < 6; ++k) CHECK_OK(rmj_crowd_update(crowd, &anc, 1U, 0.1f));
    CHECK_OK(rmj_crowd_agent_get_state(crowd, ag, &st));
    CHECK(st.lod == RMJ_AI_LOD_MACRO && st.position.x > saved_pos.x + 1.0f);

    /* Bring anchor close -> FULL: arrives cleanly at preserved goal */
    anc.position = st.position;
    for (int k = 0; k < 80; ++k) CHECK_OK(rmj_crowd_update(crowd, &anc, 1U, 0.05f));
    CHECK_OK(rmj_crowd_agent_get_state(crowd, ag, &st));
    CHECK(st.lod == RMJ_AI_LOD_FULL && st.at_goal && rmj_v3_dist(st.position, rmj_v3(10, 0, 0)) < 0.6f);

    rmj_crowd_stats cstats;
    rmj_crowd_get_stats(crowd, &cstats);
    CHECK(cstats.live_agents == 1U && cstats.memory_bytes > 0U);

    /* Remove & reject stale agent handle */
    CHECK_OK(rmj_crowd_agent_remove(crowd, ag));
    CHECK(!rmj_result_is_ok(rmj_crowd_agent_get_state(crowd, ag, &st)));
    rmj_crowd_destroy(crowd);
}

static void test_ai_deep_edge_cases(void) {
    /* 1. 280-poly sloped L-corridor (exercises heap-allocated funnel buffer > 256 portals) */
    const rmj_u32 segs = 280U;
    const rmj_u32 v_cnt = (segs + 1U) * 2U;
    rmj_vec3* lv = (rmj_vec3*)rmj_alloc_aligned(rmj_memory_default_allocator(),
                                                sizeof(rmj_vec3) * v_cnt, _Alignof(rmj_vec3),
                                                RMJ_ALLOC_SCRATCH, RMJ_MEM_TEST);
    rmj_u32* lidx = (rmj_u32*)rmj_alloc_aligned(rmj_memory_default_allocator(),
                                                sizeof(rmj_u32) * segs * 4U, _Alignof(rmj_u32),
                                                RMJ_ALLOC_SCRATCH, RMJ_MEM_TEST);
    rmj_nav_poly_desc* lp = (rmj_nav_poly_desc*)rmj_alloc_aligned(rmj_memory_default_allocator(),
                                                sizeof(rmj_nav_poly_desc) * segs, _Alignof(rmj_nav_poly_desc),
                                                RMJ_ALLOC_SCRATCH, RMJ_MEM_TEST);
    CHECK(lv && lidx && lp);
    if (lv && lidx && lp) {
        for (rmj_u32 i = 0U; i <= segs; ++i) {
            rmj_f32 x = (rmj_f32)i * 2.0f;
            rmj_f32 y = (rmj_f32)i * 0.1f; /* Gentle continuous ramp */
            lv[i * 2U]      = rmj_v3(x, y, 0.0f);
            lv[i * 2U + 1U] = rmj_v3(x, y, 4.0f);
        }
        for (rmj_u32 i = 0U; i < segs; ++i) {
            lidx[i * 4U + 0U] = i * 2U;
            lidx[i * 4U + 1U] = (i + 1U) * 2U;
            lidx[i * 4U + 2U] = (i + 1U) * 2U + 1U;
            lidx[i * 4U + 3U] = i * 2U + 1U;
            lp[i] = (rmj_nav_poly_desc){ &lidx[i * 4U], 4U, 1U, 1.0f };
        }
        rmj_navmesh_desc lnd = RMJ_DESC_INIT(rmj_navmesh_desc);
        lnd.vertices = lv; lnd.vertex_count = v_cnt;
        lnd.polys = lp; lnd.poly_count = segs;
        rmj_navmesh* lnav = NULL;
        CHECK_OK(rmj_navmesh_create(&lnd, &lnav));
        rmj_nav_waypoint lwps[8];
        rmj_u32 lcnt = 0U;
        rmj_f32 lcost = 0.0f;
        CHECK_OK(rmj_navmesh_find_path(lnav, rmj_v3(1.0f, 0.05f, 2.0f),
                                       rmj_v3((rmj_f32)segs * 2.0f - 1.0f, (rmj_f32)segs * 0.1f - 0.05f, 2.0f),
                                       NULL, lwps, 8U, &lcnt, &lcost));
        CHECK(lcnt == 2U); /* Straight corridor pulls directly to start -> end */
        /* Verify ramp Y interpolation */
        rmj_u32 rp = RMJ_NAV_NO_POLY;
        rmj_vec3 rpt;
        CHECK_OK(rmj_navmesh_find_nearest_poly(lnav, rmj_v3(20.0f, 1.0f, 2.0f),
                                               rmj_v3(2.0f, 2.0f, 2.0f), NULL, &rp, &rpt));
        CHECK(fabsf(rpt.y - 1.0f) < 0.05f);
        rmj_navmesh_destroy(lnav);
    }
    if (lv) rmj_free_aligned(rmj_memory_default_allocator(), lv, sizeof(rmj_vec3) * v_cnt, RMJ_ALLOC_SCRATCH, RMJ_MEM_TEST);
    if (lidx) rmj_free_aligned(rmj_memory_default_allocator(), lidx, sizeof(rmj_u32) * segs * 4U, RMJ_ALLOC_SCRATCH, RMJ_MEM_TEST);
    if (lp) rmj_free_aligned(rmj_memory_default_allocator(), lp, sizeof(rmj_nav_poly_desc) * segs, RMJ_ALLOC_SCRATCH, RMJ_MEM_TEST);

    /* 2. 32-agent antipodal circle crossing (spatial hash + VO + overlap resolution) */
    rmj_crowd_desc cd = RMJ_DESC_INIT(rmj_crowd_desc);
    cd.max_agents = 32U;
    cd.spatial_cell_size = 2.5f;
    rmj_crowd* crowd = NULL;
    CHECK_OK(rmj_crowd_create(&cd, &crowd));
    rmj_crowd_agent_h agents[32];
    rmj_vec3 goals[32];
    for (rmj_u32 i = 0U; i < 32U; ++i) {
        rmj_f32 ang = (rmj_f32)i * (RMJ_TAU / 32.0f);
        rmj_crowd_agent_desc ad = { 0 };
        ad.position = rmj_v3(cosf(ang) * 10.0f, 0.0f, sinf(ang) * 10.0f);
        ad.radius = 0.4f; ad.max_speed = 3.5f; ad.neighbor_dist = 4.0f;
        goals[i] = rmj_v3(-ad.position.x, 0.0f, -ad.position.z);
        CHECK_OK(rmj_crowd_agent_add(crowd, &ad, &agents[i]));
        CHECK_OK(rmj_crowd_agent_set_goal(crowd, agents[i], goals[i]));
    }
    rmj_f32 worst_sep = 100.0f;
    for (int step = 0; step < 450; ++step) {
        CHECK_OK(rmj_crowd_update(crowd, NULL, 0U, 1.0f / 30.0f));
        rmj_vec3 pos[32];
        for (rmj_u32 i = 0U; i < 32U; ++i) {
            rmj_crowd_agent_state s;
            CHECK_OK(rmj_crowd_agent_get_state(crowd, agents[i], &s));
            CHECK(isfinite(s.position.x) && isfinite(s.position.z));
            pos[i] = s.position;
        }
        for (rmj_u32 i = 0U; i < 32U; ++i) {
            for (rmj_u32 j = i + 1U; j < 32U; ++j) {
                rmj_f32 d = rmj_v3_dist(pos[i], pos[j]);
                if (d < worst_sep) worst_sep = d;
            }
        }
    }
    rmj_u32 arrived = 0U;
    for (rmj_u32 i = 0U; i < 32U; ++i) {
        rmj_crowd_agent_state s;
        CHECK_OK(rmj_crowd_agent_get_state(crowd, agents[i], &s));
        if (rmj_v3_dist(s.position, goals[i]) < 1.5f) arrived++;
    }
    if (worst_sep < 0.68f || arrived < 30U) {
        fprintf(stderr, "32-agent crush diag: worst_sep=%.4f (min_d=0.80) arrived=%u/32\n", worst_sep, arrived);
    }
    CHECK(worst_sep >= 0.68f); /* Multi-pass symmetric resolution prevents stacking/tunneling */
    CHECK(arrived >= 30U);
    rmj_crowd_destroy(crowd);

    /* 3. Crowd off-mesh traversal + REDUCED callback throttling */
    rmj_vec3 iv[] = {
        { 0, 0, 0 }, { 4, 0, 0 }, { 4, 0, 4 }, { 0, 0, 4 },
        { 12, 3, 0 }, { 16, 3, 0 }, { 16, 3, 4 }, { 12, 3, 4 }
    };
    rmj_u32 ia[] = { 0, 1, 2, 3 }, ib[] = { 4, 5, 6, 7 };
    rmj_nav_poly_desc ip[] = { { ia, 4, 1U, 1.0f }, { ib, 4, 1U, 1.0f } };
    rmj_nav_link_desc lk = { { 3.5f, 0, 2 }, { 12.5f, 3, 2 }, 1.0f, 0.0f, 1U, 77U, true };
    rmj_navmesh_desc ind = RMJ_DESC_INIT(rmj_navmesh_desc);
    ind.vertices = iv; ind.vertex_count = 8; ind.polys = ip; ind.poly_count = 2;
    ind.links = &lk; ind.link_count = 1;
    rmj_navmesh* inav = NULL;
    CHECK_OK(rmj_navmesh_create(&ind, &inav));

    crowd_cb_tracker cbt = { { 0 } };
    rmj_crowd_desc ocd = RMJ_DESC_INIT(rmj_crowd_desc);
    ocd.navmesh = inav; ocd.max_agents = 4U;
    ocd.lod.reduced_decision_interval = 0.25f;
    ocd.decision_fn = crowd_cb; ocd.decision_user_data = &cbt;
    CHECK_OK(rmj_crowd_create(&ocd, &crowd));
    rmj_crowd_agent_desc oad = { 0 };
    oad.position = rmj_v3(1, 0, 2); oad.max_speed = 6.0f;
    rmj_crowd_agent_h oa = RMJ_CROWD_AGENT_INVALID;
    CHECK_OK(rmj_crowd_agent_add(crowd, &oad, &oa));
    CHECK_OK(rmj_crowd_agent_set_goal(crowd, oa, rmj_v3(15, 3, 2)));
    bool saw_offmesh = false;
    for (int step = 0; step < 80; ++step) {
        CHECK_OK(rmj_crowd_update(crowd, NULL, 0U, 0.05f));
        rmj_crowd_agent_state s;
        CHECK_OK(rmj_crowd_agent_get_state(crowd, oa, &s));
        if (s.offmesh_active && s.offmesh_tag == 77U) saw_offmesh = true;
    }
    rmj_crowd_agent_state os;
    CHECK_OK(rmj_crowd_agent_get_state(crowd, oa, &os));
    CHECK(saw_offmesh && os.at_goal && fabsf(os.position.y - 3.0f) < 0.2f);

    /* REDUCED throttling: 20 ticks of 0.05s (1.0s total) at 0.25s interval -> ~4 callbacks */
    CHECK_OK(rmj_crowd_agent_set_lod_override(crowd, oa, RMJ_AI_LOD_REDUCED, true));
    for (int step = 0; step < 20; ++step) {
        CHECK_OK(rmj_crowd_update(crowd, NULL, 0U, 0.05f));
    }
    CHECK(cbt.calls_by_lod[RMJ_AI_LOD_REDUCED] >= 3U && cbt.calls_by_lod[RMJ_AI_LOD_REDUCED] <= 5U);
    rmj_crowd_destroy(crowd);
    rmj_navmesh_destroy(inav);

    /* 4. Perception close-sense, channel filtering, direct stim & stronger-threat eviction */
    rmj_ai_perception_desc pd = RMJ_DESC_INIT(rmj_ai_perception_desc);
    pd.max_memories = 2U;
    pd.config.sight_range = 10.0f;
    pd.config.sight_half_angle_rad = 0.2f;
    pd.config.close_sense_radius = 2.0f;
    pd.config.channel_filter = 0x3U;
    rmj_ai_perception* perc = NULL;
    CHECK_OK(rmj_ai_perception_create(&pd, &perc));
    rmj_ai_stimulus ss[] = {
        { 1ULL, RMJ_AI_STIM_SIGHT,  { 0, 0, 1.5f },  { 0, 0, 0 }, 1.0f, 1.0f, 1U }, /* Behind, within close sense */
        { 2ULL, RMJ_AI_STIM_SIGHT,  { 0, 0, -5.0f }, { 0, 0, 0 }, 1.0f, 1.0f, 4U }, /* Filtered channel 4U */
        { 3ULL, RMJ_AI_STIM_DIRECT, { 50, 0, 50 },   { 0, 0, 0 }, 1.0f, 2.0f, 2U }, /* Direct */
        { 4ULL, RMJ_AI_STIM_DIRECT, { 30, 0, 30 },   { 0, 0, 0 }, 1.0f, 9.0f, 1U }  /* Evicts weaker id 1 */
    };
    CHECK_OK(rmj_ai_perception_update(perc, rmj_v3(0, 0, 0), rmj_v3(0, 0, -1), ss, 4U, NULL, NULL, 0.1f));
    CHECK(rmj_ai_perception_memory_count(perc) == 2U);
    CHECK(!rmj_ai_perception_find_memory(perc, 1ULL, NULL));
    CHECK(!rmj_ai_perception_find_memory(perc, 2ULL, NULL));
    CHECK(rmj_ai_perception_find_memory(perc, 3ULL, NULL));
    CHECK(rmj_ai_perception_find_memory(perc, 4ULL, NULL));
    rmj_ai_perception_destroy(perc);

    /* 5. Shared Behavior Tree: SELECTOR, SUCCEEDER, REPEAT(3) with 2 independent instances */
    rmj_ai_bt_node_desc sn[4] = {
        { RMJ_AI_BT_SELECTOR,  { 1, 2 }, 2, 0, 0, 0, 0 },
        { RMJ_AI_BT_CONDITION, { 0 },    0, 99, 0, 0, 0 }, /* Always false */
        { RMJ_AI_BT_REPEAT,    { 3 },    1, 0, 3, 0, 0 },
        { RMJ_AI_BT_SUCCEEDER, { 1 },    1, 0, 0, 0, 0 }  /* Turns false -> SUCCESS */
    };
    rmj_ai_bt_desc sbd = RMJ_DESC_INIT(rmj_ai_bt_desc);
    sbd.nodes = sn; sbd.node_count = 4; sbd.root_index = 0;
    rmj_ai_bt_tree* stree = NULL;
    CHECK_OK(rmj_ai_bt_create(&sbd, &stree));
    rmj_ai_bt_instance *bi_a = NULL, *bi_b = NULL;
    CHECK_OK(rmj_ai_bt_instance_create(stree, NULL, &bi_a));
    CHECK_OK(rmj_ai_bt_instance_create(stree, NULL, &bi_b));
    rmj_ai_bt_callbacks cbs = { test_bt_cond, test_bt_action, NULL };
    rmj_ai_bt_status s1 = RMJ_AI_BT_FAILURE, s2 = RMJ_AI_BT_FAILURE;
    CHECK_OK(rmj_ai_bt_tick(bi_a, NULL, &cbs, 0.1f, &s1));
    CHECK_OK(rmj_ai_bt_tick(bi_a, NULL, &cbs, 0.1f, &s1));
    CHECK(s1 == RMJ_AI_BT_RUNNING);
    /* Independent instance B starts at repeat 0 */
    CHECK_OK(rmj_ai_bt_tick(bi_b, NULL, &cbs, 0.1f, &s2));
    CHECK(s2 == RMJ_AI_BT_RUNNING);
    /* Instance A finishes on 3rd tick while B is still on 2nd tick */
    CHECK_OK(rmj_ai_bt_tick(bi_a, NULL, &cbs, 0.1f, &s1));
    CHECK_OK(rmj_ai_bt_tick(bi_b, NULL, &cbs, 0.1f, &s2));
    CHECK(s1 == RMJ_AI_BT_SUCCESS && s2 == RMJ_AI_BT_RUNNING);
    rmj_ai_bt_instance_destroy(bi_a);
    rmj_ai_bt_instance_destroy(bi_b);
    rmj_ai_bt_destroy(stree);
}

int main(void) {
    if (!rmj_result_is_ok(rmj_memory_init())) return 1;
    rmj_log_set_level(RMJ_LOG_WARN);

    test_navmesh_validation_and_corridors();
    test_navmesh_area_costs_and_offmesh_links();
    test_ai_core();
    test_crowd_avoidance_and_lod();
    test_ai_deep_edge_cases();

    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_u64 val_errs = rmj_memory_validation_errors();
    CHECK(leaks == 0U);
    CHECK(val_errs == 0U);
    rmj_memory_shutdown();

    if (g_failures != 0) {
        fprintf(stderr, "ai.unit FAILED (%d failures)\n", g_failures);
        return 1;
    }
    printf("ai.unit PASSED (navmesh/A*/funnel/obstacles/links/raycast/BB/perception/BT/utility/crowd/LOD, 0 leaks)\n");
    return 0;
}
