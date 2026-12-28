#include "ramanuj/ai_runtime/ai_runtime.h"
#include "ramanuj/core/alloc.h"
#include "ramanuj/core/log.h"

#include <math.h>
#include <stdio.h>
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

typedef struct npc_demo_ctx {
    const rmj_navmesh* nav;
    rmj_vec3           safe_point;
    rmj_u32            ev_count;
} npc_demo_ctx;

static bool nav_los_cb(void* ud, rmj_vec3 from_pos, rmj_vec3 to_pos) {
    const rmj_navmesh* nav = (const rmj_navmesh*)ud;
    rmj_nav_ray_hit hit;
    if (!rmj_result_is_ok(rmj_navmesh_raycast(nav, from_pos, to_pos, NULL, &hit))) return false;
    return !hit.hit;
}

static bool bt_cond_has_threat(void* ud, rmj_ai_blackboard* bb, rmj_u32 tag) {
    (void)ud;
    if (tag == 1U) {
        bool ht = false;
        return rmj_result_is_ok(rmj_ai_bb_get_bool(bb, "has_threat", &ht)) && ht;
    }
    return false;
}

static rmj_ai_bt_status bt_act_mark_mode(void* ud, rmj_ai_blackboard* bb, rmj_u32 tag, rmj_f32 dt) {
    (void)ud; (void)dt;
    (void)rmj_ai_bb_set_int(bb, "mode", (rmj_i64)tag);
    return RMJ_AI_BT_SUCCESS;
}

static rmj_u32 npc_build_utility(void* ud, rmj_npc_h npc, rmj_ai_blackboard* bb,
                                 const rmj_ai_perception* perc,
                                 rmj_ai_utility_action* out_actions, rmj_u32 max_actions,
                                 rmj_ai_consideration* scratch_cons, rmj_u32 max_cons) {
    (void)ud; (void)npc; (void)perc;
    if (max_actions < 2U || max_cons < 2U) return 0U;
    rmj_f32 conf = 0.0f;
    (void)rmj_ai_bb_get_float(bb, "threat_confidence", &conf);
    /* Action 10 = IDLE (preferred when confidence == 0); Action 20 = INVESTIGATE (preferred when threat seen) */
    scratch_cons[0] = (rmj_ai_consideration){ conf, 0.0f, 1.0f, RMJ_AI_CURVE_LINEAR, 0.0f, 0.0f, true };
    scratch_cons[1] = (rmj_ai_consideration){ conf, 0.0f, 1.0f, RMJ_AI_CURVE_LINEAR, 0.0f, 0.0f, false };
    out_actions[0] = (rmj_ai_utility_action){ 10U, &scratch_cons[0], 1U, 1.0f };
    out_actions[1] = (rmj_ai_utility_action){ 20U, &scratch_cons[1], 1U, 1.2f };
    return 2U;
}

static void npc_on_utility(void* ud, rmj_npc_h npc, rmj_ai_blackboard* bb,
                           rmj_u32 action_tag, rmj_f32 score,
                           bool* out_set_goal, rmj_vec3* out_goal_pos,
                           bool* out_set_yield, rmj_f32* out_yield_factor) {
    (void)ud; (void)npc; (void)score;
    *out_set_yield = true;
    if (action_tag == 20U) {
        rmj_vec3 tpos;
        if (rmj_result_is_ok(rmj_ai_bb_get_vec3(bb, "threat_pos", &tpos))) {
            *out_set_goal = true;
            *out_goal_pos = tpos;
            *out_yield_factor = 1.0f;
        }
    } else {
        *out_yield_factor = 0.0f;
    }
}

static void anim_evt_cb(const rmj_anim_event_fired* ev, void* ud) {
    (void)ev;
    npc_demo_ctx* ctx = (npc_demo_ctx*)ud;
    ctx->ev_count++;
}

static rmj_anim_clip_h make_simple_clip(rmj_anim_clip_registry* reg, rmj_f32 duration, rmj_f32 bob_y) {
    rmj_vec3_key pk[2] = { { 0.0f, { 0, 0, 0 } }, { duration, { 0, bob_y, 0 } } };
    rmj_anim_channel_desc ch = { 0 };
    ch.target_bone = 0U;
    ch.interp = RMJ_ANIM_INTERP_LINEAR;
    ch.pos_keys = pk;
    ch.pos_count = 2U;
    rmj_anim_clip_desc cd = RMJ_DESC_INIT(rmj_anim_clip_desc);
    cd.duration = duration; cd.channels = &ch; cd.channel_count = 1U;
    rmj_anim_clip_h h = RMJ_ANIM_CLIP_H_INVALID;
    CHECK_OK(rmj_anim_clip_create(reg, &cd, &h));
    return h;
}

static void test_autonomous_npc_integration(void) {
    /* 1. Multi-poly corridor navmesh (3 quads) */
    rmj_vec3 nv[] = {
        { 0, 0, 0 }, { 8, 0, 0 }, { 8, 0, 8 }, { 0, 0, 8 },     /* 0: [0..8, 0..8] */
        { 8, 0, 0 }, { 16, 0, 0 }, { 16, 0, 8 }, { 8, 0, 8 },   /* 1: [8..16, 0..8] */
        { 16, 0, 0 }, { 24, 0, 0 }, { 24, 0, 8 }, { 16, 0, 8 }  /* 2: [16..24, 0..8] */
    };
    rmj_u32 ni0[] = { 0, 1, 2, 3 }, ni1[] = { 4, 5, 6, 7 }, ni2[] = { 8, 9, 10, 11 };
    rmj_nav_poly_desc np[] = { { ni0, 4, 1U, 1.0f }, { ni1, 4, 1U, 1.0f }, { ni2, 4, 1U, 1.0f } };
    rmj_navmesh_desc nd = RMJ_DESC_INIT(rmj_navmesh_desc);
    nd.vertices = nv; nd.vertex_count = 12; nd.polys = np; nd.poly_count = 3;
    rmj_navmesh* nav = NULL;
    CHECK_OK(rmj_navmesh_create(&nd, &nav));

    /* 2. Job system (4 threads total) */
    rmj_job_system* js = NULL;
    rmj_job_system_desc jsd = RMJ_DESC_INIT(rmj_job_system_desc);
    jsd.worker_count = 3U;
    CHECK_OK(rmj_job_system_create(&jsd, &js));

    /* 3. Skeleton, Idle/Move clips, State Machine (state 0=Idle, state 1=Move) */
    rmj_skeleton_registry* sk_reg = NULL;
    rmj_skeleton_registry_desc srd = RMJ_DESC_INIT(rmj_skeleton_registry_desc);
    CHECK_OK(rmj_skeleton_registry_create(&srd, &sk_reg));
    rmj_bone_desc bones[2] = {
        { "root", RMJ_BONE_NO_PARENT, rmj_transform_id(), false, rmj_mat4_id() },
        { "head", 0U, { { 0, 1.6f, 0 }, rmj_quat_id(), { 1, 1, 1 } }, false, rmj_mat4_id() }
    };
    rmj_skeleton_desc sd = RMJ_DESC_INIT(rmj_skeleton_desc);
    sd.bones = bones; sd.bone_count = 2U;
    rmj_skeleton_h skel = RMJ_SKELETON_H_INVALID;
    CHECK_OK(rmj_skeleton_create(sk_reg, &sd, &skel));

    rmj_anim_clip_registry* clip_reg = NULL;
    rmj_anim_clip_registry_desc crd = RMJ_DESC_INIT(rmj_anim_clip_registry_desc);
    CHECK_OK(rmj_anim_clip_registry_create(&crd, &clip_reg));
    rmj_anim_clip_h clip_idle = make_simple_clip(clip_reg, 1.0f, 0.05f);
    rmj_anim_clip_h clip_move = make_simple_clip(clip_reg, 0.6f, 0.25f);

    rmj_anim_sm_registry* sm_reg = NULL;
    rmj_anim_sm_registry_desc smrd = RMJ_DESC_INIT(rmj_anim_sm_registry_desc);
    CHECK_OK(rmj_anim_sm_registry_create(&smrd, &sm_reg));
    rmj_anim_param_desc pdesc[2] = {
        { "speed", RMJ_ANIM_PARAM_FLOAT, 0.0f, 0, false },
        { "alert", RMJ_ANIM_PARAM_BOOL,  0.0f, 0, false }
    };
    rmj_anim_sm_state_desc sdesc[2] = {
        { "idle", clip_idle, 1.0f, true, 0U },
        { "move", clip_move, 1.0f, true, 1U }
    };
    rmj_anim_sm_cond_desc c_fast = { 0U, RMJ_ANIM_COND_GT,  0.5f, 0 };
    rmj_anim_sm_cond_desc c_slow = { 0U, RMJ_ANIM_COND_LTE, 0.5f, 0 };
    rmj_anim_sm_transition_desc tdesc[2] = {
        { 0U, 1U, 0.1f, 0, false, 0.0f, false, false, &c_fast, 1U },
        { 1U, 0U, 0.1f, 0, false, 0.0f, false, false, &c_slow, 1U }
    };
    rmj_anim_sm_def_desc smd = RMJ_DESC_INIT(rmj_anim_sm_def_desc);
    smd.clip_reg = clip_reg;
    smd.params = pdesc; smd.param_count = 2U;
    smd.states = sdesc; smd.state_count = 2U;
    smd.transitions = tdesc; smd.transition_count = 2U;
    smd.entry_state_index = 0U;
    rmj_anim_sm_h sm_h = RMJ_ANIM_SM_H_INVALID;
    CHECK_OK(rmj_anim_sm_def_create(sm_reg, &smd, &sm_h));

    npc_demo_ctx dctx = { nav, rmj_v3(2, 0, 4), 0U };
    rmj_anim_event_key ek = { 0.3f, "step", 7U, 0.0f, 0, 0ULL };
    rmj_anim_event_track_desc etd = RMJ_DESC_INIT(rmj_anim_event_track_desc);
    etd.duration = 0.6f; etd.keys = &ek; etd.key_count = 1U;
    rmj_anim_event_track ev_track;
    CHECK_OK(rmj_anim_event_track_init(&ev_track, &etd));
    rmj_anim_graph_state_binding bindings[2] = {
        { 0U, clip_idle, RMJ_BLEND_SPACE_H_INVALID, NULL, NULL, NULL,      1.0f, true, false },
        { 1U, clip_move, RMJ_BLEND_SPACE_H_INVALID, NULL, NULL, &ev_track, 1.0f, true, false }
    };
    rmj_anim_graph_desc gd = RMJ_DESC_INIT(rmj_anim_graph_desc);
    gd.skel_reg = sk_reg; gd.skeleton = skel;
    gd.clip_reg = clip_reg;
    gd.sm_reg = sm_reg; gd.sm_def = sm_h;
    gd.state_bindings = bindings; gd.state_binding_count = 2U;
    rmj_anim_graph* ag = NULL;
    CHECK_OK(rmj_anim_graph_create(&gd, &ag));

    /* 4. Shared Behavior Tree: if has_threat -> mode 2, else mode 1 */
    rmj_ai_bt_node_desc bnodes[5] = {
        { RMJ_AI_BT_SELECTOR,  { 1, 4 }, 2, 0, 0, 0, 0 },
        { RMJ_AI_BT_SEQUENCE,  { 2, 3 }, 2, 0, 0, 0, 0 },
        { RMJ_AI_BT_CONDITION, { 0 },    0, 1, 0, 0, 0 },
        { RMJ_AI_BT_ACTION,    { 0 },    0, 2, 0, 0, 0 },
        { RMJ_AI_BT_ACTION,    { 0 },    0, 1, 0, 0, 0 }
    };
    rmj_ai_bt_desc btd = RMJ_DESC_INIT(rmj_ai_bt_desc);
    btd.nodes = bnodes; btd.node_count = 5U; btd.root_index = 0U;
    rmj_ai_bt_tree* bt = NULL;
    CHECK_OK(rmj_ai_bt_create(&btd, &bt));

    /* 5. Create rmj_npc_world bridging everything */
    rmj_npc_world_desc wd = RMJ_DESC_INIT(rmj_npc_world_desc);
    wd.navmesh = nav;
    wd.job_system = js;
    wd.max_agents = 16U;
    wd.lod.dist_reduced = 30.0f;
    wd.lod.dist_macro = 80.0f;
    wd.lod.dist_dormant = 200.0f;
    wd.lod.hysteresis = 5.0f;
    wd.los_fn = nav_los_cb;
    wd.los_user_data = nav;
    wd.anim_event_cb = anim_evt_cb;
    wd.anim_event_user_data = &dctx;
    rmj_npc_world* world = NULL;
    CHECK_OK(rmj_npc_world_create(&wd, &world));

    rmj_npc_agent_desc ad = { 0 };
    ad.crowd.position = rmj_v3(2, 0, 4);
    ad.crowd.radius = 0.4f; ad.crowd.max_speed = 4.0f;
    ad.crowd.group_id = 7U; ad.crowd.user_tag = 42U; ad.crowd.user_data = &dctx;
    ad.perception.sight_range = 30.0f;
    ad.perception.sight_half_angle_rad = RMJ_PI * 0.4f;
    ad.perception.memory_max_age = 15.0f;
    ad.perception.memory_decay_rate = 0.05f;
    ad.bt_tree = bt;
    ad.bt_callbacks = (rmj_ai_bt_callbacks){ bt_cond_has_threat, bt_act_mark_mode, NULL };
    ad.utility_build_fn = npc_build_utility;
    ad.utility_chosen_fn = npc_on_utility;
    ad.anim_graph = ag;
    ad.anim_params.speed = "speed";
    ad.anim_params.has_threat = "alert";
    ad.anim_params.compute_skin = true;
    ad.initial_forward = rmj_v3(1, 0, 0);

    rmj_npc_h npc = RMJ_NPC_INVALID;
    CHECK_OK(rmj_npc_spawn(world, &ad, &npc));
    /* Safe to drop caller's BT handle immediately thanks to atomic ref-counting */
    rmj_ai_bt_destroy(bt);

    rmj_crowd_lod_anchor anc = { rmj_v3(2, 0, 4) };
    rmj_npc_agent_snapshot snap;

    /* Phase A: Idle with zero stimuli */
    CHECK_OK(rmj_npc_world_step(world, NULL, 0U, &anc, 1U, 0.05f));
    CHECK_OK(rmj_npc_get_snapshot(world, npc, &snap));
    CHECK(!snap.has_threat && snap.last_utility_tag == 10U && snap.last_anim_state == 0U);
    rmj_i64 mode = 0;
    CHECK_OK(rmj_ai_bb_get_int(rmj_npc_get_blackboard(world, npc), "mode", &mode));
    CHECK(mode == 1);

    /* Phase B: Sight stimulus across navmesh -> perceives threat -> BT mode=2 -> utility=20 -> moves -> anim=Move! */
    rmj_ai_stimulus stim = { 555ULL, RMJ_AI_STIM_SIGHT, { 20, 1.0f, 4 }, { 0, 0, 0 }, 1.0f, 5.0f, 1U };
    for (int k = 0; k < 20; ++k) {
        CHECK_OK(rmj_npc_world_step(world, &stim, 1U, &anc, 1U, 0.05f));
    }
    CHECK_OK(rmj_npc_get_snapshot(world, npc, &snap));
    CHECK(snap.has_threat && snap.best_threat.entity_id == 555ULL);
    CHECK(snap.last_utility_tag == 20U && snap.position.x > 4.0f);
    CHECK(snap.last_anim_state == 1U && snap.last_anim_lod == RMJ_ANIM_LOD_FULL);
    CHECK_OK(rmj_ai_bb_get_int(rmj_npc_get_blackboard(world, npc), "mode", &mode));
    CHECK(mode == 2);
    CHECK(dctx.ev_count > 0U);

    /* Phase C: Far anchor -> DORMANT freezes AI/Crowd/Anim completely while keeping persistent memory/goal/BB */
    rmj_vec3 frozen_pos = snap.position;
    rmj_u32 pre_ev = dctx.ev_count;
    anc.position = rmj_v3(500, 0, 500);
    for (int k = 0; k < 10; ++k) {
        CHECK_OK(rmj_npc_world_step(world, NULL, 0U, &anc, 1U, 0.1f));
    }
    rmj_npc_world_stats wstats;
    rmj_npc_world_get_stats(world, &wstats);
    CHECK(wstats.count_by_lod[RMJ_AI_LOD_DORMANT] == 1U);
    CHECK(wstats.brain_updates == 0U && wstats.anim_evals == 0U);
    CHECK_OK(rmj_npc_get_snapshot(world, npc, &snap));
    CHECK(rmj_v3_dist(snap.position, frozen_pos) < 1e-6f);
    CHECK(snap.has_threat && snap.best_threat.entity_id == 555ULL);
    CHECK(snap.group_id == 7U && snap.user_tag == 42U && snap.user_data == &dctx);
    CHECK(dctx.ev_count == pre_ev);

    /* Phase D: Anchor returns close -> resumes seamlessly and reaches threat_pos! */
    anc.position = snap.position;
    for (int k = 0; k < 140; ++k) {
        CHECK_OK(rmj_npc_world_step(world, &stim, 1U, &anc, 1U, 0.05f));
        CHECK_OK(rmj_npc_get_snapshot(world, npc, &snap));
        anc.position = snap.position;
    }
    CHECK(snap.lod == RMJ_AI_LOD_FULL && snap.at_goal && rmj_v3_dist(snap.position, rmj_v3(20, 0, 4)) < 0.8f);
    CHECK(wstats.total_memory_bytes > 0U);

    CHECK_OK(rmj_npc_despawn(world, npc));
    CHECK(!rmj_result_is_ok(rmj_npc_get_snapshot(world, npc, &snap)));

    rmj_npc_world_destroy(world);
    rmj_anim_graph_destroy(ag);
    rmj_anim_event_track_destroy(&ev_track);
    rmj_anim_sm_registry_destroy(sm_reg);
    rmj_anim_clip_registry_destroy(clip_reg);
    rmj_skeleton_registry_destroy(sk_reg);
    rmj_job_system_destroy(js);
    rmj_navmesh_destroy(nav);
}

static rmj_ai_bt_status bt_act_bb_goal_override(void* ud, rmj_ai_blackboard* bb, rmj_u32 tag, rmj_f32 dt) {
    (void)ud; (void)dt;
    if (tag == 3U) {
        bool ht = false;
        if (rmj_result_is_ok(rmj_ai_bb_get_bool(bb, "has_threat", &ht)) && ht) {
            rmj_vec3 tpos;
            if (rmj_result_is_ok(rmj_ai_bb_get_vec3(bb, "threat_pos", &tpos))) {
                (void)rmj_ai_bb_set_vec3(bb, "goal_override", tpos);
                (void)rmj_ai_bb_set_bool(bb, "goal_dirty", true);
                return RMJ_AI_BT_SUCCESS;
            }
        }
    }
    return RMJ_AI_BT_FAILURE;
}

static void test_parallel_npc_crowd_and_bb_goal_override(void) {
    rmj_vec3 nv[] = { { -20, 0, -20 }, { 20, 0, -20 }, { 20, 0, 20 }, { -20, 0, 20 } };
    rmj_u32 ni[] = { 0, 1, 2, 3 };
    rmj_nav_poly_desc np = { ni, 4, 1U, 1.0f };
    rmj_navmesh_desc nd = RMJ_DESC_INIT(rmj_navmesh_desc);
    nd.vertices = nv; nd.vertex_count = 4; nd.polys = &np; nd.poly_count = 1;
    rmj_navmesh* nav = NULL;
    CHECK_OK(rmj_navmesh_create(&nd, &nav));

    rmj_job_system* js = NULL;
    rmj_job_system_desc jsd = RMJ_DESC_INIT(rmj_job_system_desc);
    jsd.worker_count = 3U;
    CHECK_OK(rmj_job_system_create(&jsd, &js));

    rmj_ai_bt_node_desc node = { RMJ_AI_BT_ACTION, { 0 }, 0, 3U, 0, 0, 0 };
    rmj_ai_bt_desc btd = RMJ_DESC_INIT(rmj_ai_bt_desc);
    btd.nodes = &node; btd.node_count = 1U; btd.root_index = 0U;
    rmj_ai_bt_tree* bt = NULL;
    CHECK_OK(rmj_ai_bt_create(&btd, &bt));

    rmj_npc_world_desc wd = RMJ_DESC_INIT(rmj_npc_world_desc);
    wd.navmesh = nav;
    wd.job_system = js;
    wd.max_agents = 16U;
    wd.batch_size = 4U;
    wd.parallel_callbacks = true;
    wd.los_fn = nav_los_cb;
    wd.los_user_data = nav;
    rmj_npc_world* world = NULL;
    CHECK_OK(rmj_npc_world_create(&wd, &world));

    rmj_npc_h npcs[16];
    for (rmj_u32 i = 0U; i < 16U; ++i) {
        rmj_npc_agent_desc ad = { 0 };
        ad.crowd.position = rmj_v3(-12.0f + (rmj_f32)(i % 4U) * 2.5f, 0.0f, -12.0f + (rmj_f32)(i / 4U) * 2.5f);
        ad.crowd.radius = 0.4f; ad.crowd.max_speed = 4.0f;
        ad.perception.sight_range = 40.0f;
        ad.perception.sight_half_angle_rad = RMJ_PI;
        ad.bt_tree = bt;
        ad.bt_callbacks = (rmj_ai_bt_callbacks){ NULL, bt_act_bb_goal_override, NULL };
        CHECK_OK(rmj_npc_spawn(world, &ad, &npcs[i]));
    }
    rmj_ai_bt_destroy(bt);

    /* Direct stimulus visible to all 16 NPCs -> BT sets goal_override/goal_dirty -> parallel NavMesh route + crowd */
    rmj_ai_stimulus stim = { 999ULL, RMJ_AI_STIM_SIGHT, { 12, 1.0f, 12 }, { 0, 0, 0 }, 1.0f, 5.0f, 1U };
    for (int step = 0; step < 30; ++step) {
        CHECK_OK(rmj_npc_world_step(world, &stim, 1U, NULL, 0U, 0.05f));
    }
    rmj_npc_world_stats ws;
    rmj_npc_world_get_stats(world, &ws);
    CHECK(ws.live_agents == 16U && ws.brain_updates == 16U && ws.bt_ticks == 16U);
    for (rmj_u32 i = 0U; i < 16U; ++i) {
        rmj_npc_agent_snapshot s;
        CHECK_OK(rmj_npc_get_snapshot(world, npcs[i], &s));
        CHECK(s.has_threat && s.has_goal && s.position.x > -10.0f && s.position.z > -10.0f);
    }

    /* Zero-dt step resets per-tick run counters cleanly */
    CHECK_OK(rmj_npc_world_step(world, NULL, 0U, NULL, 0U, 0.0f));
    rmj_npc_world_get_stats(world, &ws);
    CHECK(ws.brain_updates == 0U && ws.bt_ticks == 0U && ws.anim_evals == 0U);

    rmj_npc_world_destroy(world);
    rmj_job_system_destroy(js);
    rmj_navmesh_destroy(nav);
}

int main(void) {
    if (!rmj_result_is_ok(rmj_memory_init())) return 1;
    rmj_log_set_level(RMJ_LOG_WARN);

    test_autonomous_npc_integration();
    test_parallel_npc_crowd_and_bb_goal_override();

    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_u64 val_errs = rmj_memory_validation_errors();
    CHECK(leaks == 0U);
    CHECK(val_errs == 0U);
    rmj_memory_shutdown();

    if (g_failures != 0) {
        fprintf(stderr, "ai_runtime.unit FAILED (%d failures)\n", g_failures);
        return 1;
    }
    printf("ai_runtime.unit PASSED (Perception->Mem->BB->BT->Utility->Nav->MT-Crowd->Anim->DORMANT->Resume, 0 leaks)\n");
    return 0;
}
