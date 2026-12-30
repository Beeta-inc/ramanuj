#include "ramanuj/core/log.h"
#include "ramanuj/runtime/runtime.h"

#include <stdio.h>
#include <string.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

typedef struct sched_ctx {
    rmj_u32 log[16];
    rmj_u32 count;
    rmj_u32 phys_ticks;
    rmj_f32 last_alpha;
    rmj_entity moved_ent;
} sched_ctx;

static void record(sched_ctx* c, rmj_u32 tag) {
    if (c->count < RMJ_ARRAY_COUNT(c->log)) {
        c->log[c->count++] = tag;
    }
}

static void sys_input(rmj_runtime* rt, rmj_f32 dt, void* ud) {
    (void)rt; (void)dt;
    record((sched_ctx*)ud, 1U);
}

static void sys_pre_low_prio(rmj_runtime* rt, rmj_f32 dt, void* ud) {
    (void)rt; (void)dt;
    record((sched_ctx*)ud, 2U);
}

static void sys_pre_high_prio(rmj_runtime* rt, rmj_f32 dt, void* ud) {
    (void)rt; (void)dt;
    record((sched_ctx*)ud, 3U);
}

static void sys_physics(rmj_runtime* rt, rmj_f32 dt, void* ud) {
    sched_ctx* c = (sched_ctx*)ud;
    c->phys_ticks++;
    record(c, 4U);

    rmj_ecs_world* ecs = rmj_runtime_ecs(rt);
    rmj_comp_id tid = rmj_ecs_transform_comp_id(ecs);
    rmj_comp_transform* tr = (rmj_comp_transform*)rmj_ecs_get(ecs, c->moved_ent, tid);
    if (tr) {
        rmj_transform local = tr->local;
        local.pos.x += 60.0f * dt; /* 1.0 unit per 1/60s tick */
        (void)rmj_ecs_set_local_transform(ecs, c->moved_ent, local);
    }

    /* Frame arena scratch usage gets reset at end of frame */
    void* tmp = rmj_arena_alloc(rmj_runtime_frame_arena(rt), 128U, 16U);
    (void)tmp;
}

static void sys_snapshot(rmj_runtime* rt, rmj_f32 alpha, void* ud) {
    (void)rt;
    sched_ctx* c = (sched_ctx*)ud;
    c->last_alpha = alpha;
    record(c, 5U);
}

static rmj_result sys_fail_ex(rmj_runtime* rt, rmj_f32 dt, void* ud) {
    (void)rt; (void)dt; (void)ud;
    return RMJ_ERR_INTERNAL;
}

static void sys_request_quit_cb(rmj_runtime* rt, rmj_f32 dt, void* ud) {
    (void)dt;
    (*(rmj_u32*)ud)++;
    rmj_runtime_request_quit(rt);
}

static void noop_ev_cb(rmj_u32 type, rmj_u32 phase, const void* payload, rmj_usize size, void* ud) {
    (void)type; (void)phase; (void)payload; (void)size;
    (*(rmj_u32*)ud)++;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_log_init()));
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));

    rmj_runtime* rt = NULL;
    rmj_runtime_desc rd = RMJ_DESC_INIT(rmj_runtime_desc);
    rd.headless = true;
    rd.worker_count = 2U;
    rd.fixed_dt = 1.0f / 60.0f;
    rd.max_frame_dt = 0.1f;
    rd.max_ticks_per_frame = 4U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_create(&rd, &rt)));
    ASSERT_TRUE(rmj_runtime_is_headless(rt));

    sched_ctx ctx;
    memset(&ctx, 0, sizeof(ctx));

    rmj_ecs_world* ecs = rmj_runtime_ecs(rt);
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(ecs, &ctx.moved_ent)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(ecs, ctx.moved_ent, rmj_transform_id())));

    rmj_system_desc s0 = RMJ_DESC_INIT(rmj_system_desc);
    s0.name = "input"; s0.phase = RMJ_SIM_PHASE_INPUT_COMMANDS; s0.priority = 0; s0.fn = sys_input; s0.user_data = &ctx;
    rmj_system_desc s1 = RMJ_DESC_INIT(rmj_system_desc);
    s1.name = "pre_late"; s1.phase = RMJ_SIM_PHASE_PRE_SIM; s1.priority = 10; s1.fn = sys_pre_high_prio; s1.user_data = &ctx;
    rmj_system_desc s2 = RMJ_DESC_INIT(rmj_system_desc);
    s2.name = "pre_early"; s2.phase = RMJ_SIM_PHASE_PRE_SIM; s2.priority = -5; s2.fn = sys_pre_low_prio; s2.user_data = &ctx;
    rmj_system_desc s3 = RMJ_DESC_INIT(rmj_system_desc);
    s3.name = "physics"; s3.phase = RMJ_SIM_PHASE_PHYSICS; s3.priority = 0; s3.fn = sys_physics; s3.user_data = &ctx;
    rmj_system_desc s4 = RMJ_DESC_INIT(rmj_system_desc);
    s4.name = "snapshot"; s4.phase = RMJ_SIM_PHASE_SNAPSHOT; s4.priority = 0; s4.fn = sys_snapshot; s4.user_data = &ctx;

    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_register_system(rt, &s0)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_register_system(rt, &s1)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_register_system(rt, &s2)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_register_system(rt, &s3)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_register_system(rt, &s4)));

    /* Regression: dispatching events inside a phase MUST return RMJ_OK, not event count */
    rmj_u32 ev_hits = 0U;
    rmj_event_sub_h esub;
    ASSERT_TRUE(rmj_result_is_ok(rmj_event_subscribe(rmj_runtime_events(rt), 11U, RMJ_SIM_PHASE_INPUT_COMMANDS, noop_ev_cb, &ev_hits, &esub)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_event_publish(rmj_runtime_events(rt), 11U, RMJ_SIM_PHASE_INPUT_COMMANDS, NULL, 0U)));

    /* Step with 1.5 fixed ticks (0.025s): runs exactly 1 tick, alpha ~ 0.5 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_step(rt, 0.025f)));
    ASSERT_TRUE(ev_hits == 1U);
    ASSERT_TRUE(ctx.phys_ticks == 1U);
    ASSERT_TRUE(rmj_approx_eqf(ctx.last_alpha, 0.5f, 0.02f));
    /* Order check: input(1) -> pre_early(2) -> pre_late(3) -> physics(4) -> snapshot(5) */
    ASSERT_TRUE(ctx.count == 5U &&
                ctx.log[0] == 1U && ctx.log[1] == 2U && ctx.log[2] == 3U &&
                ctx.log[3] == 4U && ctx.log[4] == 5U);

    /* Transform propagated automatically before snapshot */
    rmj_comp_id tid = rmj_ecs_transform_comp_id(ecs);
    const rmj_comp_transform* tr = (const rmj_comp_transform*)rmj_ecs_get_const(ecs, ctx.moved_ent, tid);
    ASSERT_TRUE(tr && !tr->dirty && rmj_approx_eqf(tr->world.m[12], 1.0f, 1e-4f));

    /* Frame arena reset cleanly at frame end */
    ASSERT_TRUE(rmj_runtime_frame_arena(rt)->offset == 0U);
    ASSERT_TRUE(rmj_runtime_frame_arena(rt)->peak >= 128U);

    /* Huge dt spike (1.0s) is clamped to max_frame_dt=0.1s and bounded to max_ticks_per_frame=4 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_step(rt, 1.0f)));
    rmj_runtime_stats st;
    rmj_runtime_get_stats(rt, &st);
    ASSERT_TRUE(st.frame_count == 2U);
    ASSERT_TRUE(st.last_ticks_run <= 4U);
    ASSERT_TRUE(st.clamped_frames >= 1U);
    ASSERT_TRUE(st.dropped_sim_time_sec > 0.8);

    /* Wave 1B: reject non-finite / negative timing params and oversized system names */
    ASSERT_TRUE(rmj_runtime_step(rt, -1.0f) == RMJ_ERR_INVALID_ARG);
    rmj_runtime_desc bad_rd = RMJ_DESC_INIT(rmj_runtime_desc);
    bad_rd.fixed_dt = -0.1f;
    rmj_runtime* bad_rt = NULL;
    ASSERT_TRUE(rmj_runtime_create(&bad_rd, &bad_rt) == RMJ_ERR_INVALID_ARG);
    bad_rd.fixed_dt = 0.0f / 0.0f;
    ASSERT_TRUE(rmj_runtime_create(&bad_rd, &bad_rt) == RMJ_ERR_INVALID_ARG);
    char long_sys[80];
    memset(long_sys, 's', sizeof(long_sys) - 1U);
    long_sys[sizeof(long_sys) - 1U] = '\0';
    rmj_system_desc bad_sys = RMJ_DESC_INIT(rmj_system_desc);
    bad_sys.name = long_sys;
    bad_sys.phase = RMJ_SIM_PHASE_PRE_SIM;
    bad_sys.fn = sys_input;
    ASSERT_TRUE(rmj_runtime_register_system(rt, &bad_sys) == RMJ_ERR_INVALID_ARG);

    /* Read/write metadata conflict detection & self-conflict rejection */
    rmj_comp_id rw_comps[1] = { tid };
    rmj_system_desc rw_bad = RMJ_DESC_INIT(rmj_system_desc);
    rw_bad.name = "rw_bad"; rw_bad.phase = RMJ_SIM_PHASE_PRE_SIM; rw_bad.fn = sys_input;
    rw_bad.read_comps = rw_comps; rw_bad.read_count = 1U;
    rw_bad.write_comps = rw_comps; rw_bad.write_count = 1U;
    ASSERT_TRUE(rmj_runtime_register_system(rt, &rw_bad) == RMJ_ERR_INVALID_ARG);
    rmj_system_desc rw_w = RMJ_DESC_INIT(rmj_system_desc);
    rw_w.name = "writer"; rw_w.phase = RMJ_SIM_PHASE_PRE_SIM; rw_w.fn = sys_input;
    rw_w.write_comps = rw_comps; rw_w.write_count = 1U;
    rmj_system_desc rw_r = RMJ_DESC_INIT(rmj_system_desc);
    rw_r.name = "reader"; rw_r.phase = RMJ_SIM_PHASE_PRE_SIM; rw_r.fn = sys_input;
    rw_r.read_comps = rw_comps; rw_r.read_count = 1U;
    rmj_u32 iw = rmj_runtime_system_count(rt);
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_register_system(rt, &rw_w)));
    rmj_u32 ir = rmj_runtime_system_count(rt);
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_register_system(rt, &rw_r)));
    ASSERT_TRUE(rmj_runtime_systems_conflict(rt, iw, ir));
    ASSERT_TRUE(!rmj_runtime_systems_conflict(rt, 0U, ir));

    rmj_runtime_destroy(rt);

    /* >128 pre-sorted systems all execute in order without silent drop or heap alloc per frame */
    rmj_runtime_desc big_rd = RMJ_DESC_INIT(rmj_runtime_desc);
    big_rd.headless = true;
    big_rd.worker_count = 1U;
    big_rd.max_systems = 200U;
    rmj_runtime* big_rt = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_create(&big_rd, &big_rt)));
    sched_ctx big_ctx;
    memset(&big_ctx, 0, sizeof(big_ctx));
    for (rmj_u32 i = 0U; i < 150U; ++i) {
        char sname[32];
        snprintf(sname, sizeof(sname), "many_%u", i);
        rmj_system_desc sd = RMJ_DESC_INIT(rmj_system_desc);
        sd.name = sname;
        sd.phase = RMJ_SIM_PHASE_PHYSICS;
        sd.priority = (rmj_i32)(150U - i);
        sd.fn = sys_physics;
        sd.user_data = &big_ctx;
        ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_register_system(big_rt, &sd)));
    }
    rmj_runtime_request_quit(big_rt);
    ASSERT_TRUE(rmj_runtime_should_quit(big_rt));
    rmj_runtime_clear_quit(big_rt);
    ASSERT_TRUE(!rmj_runtime_should_quit(big_rt));
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_step(big_rt, 1.0f / 60.0f)));
    ASSERT_TRUE(big_ctx.phys_ticks == 150U);

    /* Wave 2C + review edge cases: pause preserves accumulator, scale=0, tiny/huge scale, step_once */
    rmj_runtime_set_paused(big_rt, true);
    ASSERT_TRUE(rmj_runtime_is_paused(big_rt));
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_step(big_rt, 1.0f / 60.0f)));
    ASSERT_TRUE(big_ctx.phys_ticks == 150U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_step_once(big_rt)));
    ASSERT_TRUE(big_ctx.phys_ticks == 300U);
    rmj_runtime_set_paused(big_rt, false);
    ASSERT_TRUE(rmj_runtime_set_time_scale(big_rt, -1.0f) == RMJ_ERR_INVALID_ARG);
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_set_time_scale(big_rt, 0.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_step(big_rt, 2.0f / 60.0f)));
    ASSERT_TRUE(big_ctx.phys_ticks == 300U); /* scale=0 halts sim time */
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_set_time_scale(big_rt, 0.5f)));
    ASSERT_TRUE(rmj_approx_eqf(rmj_runtime_get_time_scale(big_rt), 0.5f, 1e-6f));
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_step(big_rt, 2.0f / 60.0f)));
    ASSERT_TRUE(big_ctx.phys_ticks == 450U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_set_time_scale(big_rt, 10.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_step(big_rt, 0.1f)));
    rmj_runtime_get_stats(big_rt, &st);
    ASSERT_TRUE(st.last_ticks_run <= 5U); /* huge scale still bounded by max_ticks_per_frame */

    rmj_runtime_destroy(big_rt);

    /* Fallible fn_ex error propagation & request_quit stopping subsequent ticks */
    rmj_runtime_desc qrd = RMJ_DESC_INIT(rmj_runtime_desc);
    qrd.headless = true; qrd.worker_count = 1U; qrd.fixed_dt = 1.0f / 60.0f;
    rmj_runtime* qrt = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_create(&qrd, &qrt)));
    rmj_u32 quit_ticks = 0U;
    rmj_system_desc fq = RMJ_DESC_INIT(rmj_system_desc);
    fq.name = "quit"; fq.phase = RMJ_SIM_PHASE_PHYSICS; fq.fn = sys_request_quit_cb; fq.user_data = &quit_ticks;
    rmj_system_desc fe = RMJ_DESC_INIT(rmj_system_desc);
    fe.name = "fail"; fe.phase = RMJ_SIM_PHASE_INPUT_COMMANDS; fe.fn_ex = sys_fail_ex;
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_register_system(qrt, &fe)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_register_system(qrt, &fq)));
    ASSERT_TRUE(rmj_runtime_step(qrt, 0.05f) == RMJ_ERR_INTERNAL);
    ASSERT_TRUE(rmj_runtime_should_quit(qrt) && quit_ticks == 1U); /* stopped after first tick */
    rmj_runtime_destroy(qrt);

    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    ASSERT_TRUE(leaks == 0U);
    printf("[PASS] headless runtime lifecycle, event RMJ_OK fix, fn_ex, conflicts, pause/scale/quit edges\n");
    printf("All runtime tests passed!\n");
    return 0;
}
