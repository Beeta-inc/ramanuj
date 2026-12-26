#include "ramanuj/animation/animation_state.h"
#include "ramanuj/core/log.h"
#include "ramanuj/jobs/jobs.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

static rmj_anim_clip_h make_const_x_clip(rmj_anim_clip_registry* creg, const char* name,
                                         rmj_f32 x_start, rmj_f32 x_end, rmj_f32 duration) {
    rmj_vec3_key pkeys[2] = {
        { 0.0f, { x_start, 0.0f, 0.0f } },
        { duration, { x_end, 0.0f, 0.0f } }
    };
    rmj_anim_channel_desc ch = { 0U, RMJ_ANIM_INTERP_LINEAR, pkeys, 2U, NULL, 0U, NULL, 0U, NULL, NULL, NULL, NULL, NULL, NULL };
    rmj_anim_clip_desc cd = RMJ_DESC_INIT(rmj_anim_clip_desc);
    cd.name = name;
    cd.duration = duration;
    cd.channels = &ch;
    cd.channel_count = 1U;
    rmj_anim_clip_h h = RMJ_ANIM_CLIP_H_INVALID;
    (void)rmj_anim_clip_create(creg, &cd, &h);
    return h;
}

static rmj_skeleton_h make_single_bone_skel(rmj_skeleton_registry* sreg) {
    rmj_bone_desc b0;
    memset(&b0, 0, sizeof(b0));
    b0.name = "root";
    b0.parent_index = RMJ_BONE_NO_PARENT;
    b0.local_bind_pose = rmj_transform_id();
    rmj_skeleton_desc sd = RMJ_DESC_INIT(rmj_skeleton_desc);
    sd.name = "test_rig";
    sd.bones = &b0;
    sd.bone_count = 1U;
    rmj_skeleton_h h = RMJ_SKELETON_H_INVALID;
    (void)rmj_skeleton_create(sreg, &sd, &h);
    return h;
}

static int test_validation_and_stale_handles(rmj_skeleton_registry* sreg,
                                             rmj_anim_clip_registry* creg,
                                             rmj_anim_sm_registry* smreg) {
    rmj_skeleton_h sk = make_single_bone_skel(sreg);
    rmj_anim_clip_h clip = make_const_x_clip(creg, "c0", 0.0f, 1.0f, 1.0f);
    ASSERT_TRUE(rmj_skeleton_is_valid(sreg, sk) && rmj_anim_clip_is_valid(creg, clip));

    rmj_anim_param_desc params[2] = {
        { "p_flt", RMJ_ANIM_PARAM_FLOAT, 0.0f, 0, false },
        { "p_trg", RMJ_ANIM_PARAM_TRIGGER, 0.0f, 0, false }
    };
    rmj_anim_sm_state_desc states[2] = {
        { "s0", clip, 1.0f, true, 10U },
        { "s1", clip, 1.0f, true, 20U }
    };
    rmj_anim_sm_cond_desc bad_op = { 0U, RMJ_ANIM_COND_TRIGGER, 0.0f, 0 };
    rmj_anim_sm_transition_desc tr = { 0U, 1U, 0.1f, 0, false, 0.0f, false, false, &bad_op, 1U };

    rmj_anim_sm_def_desc dd = RMJ_DESC_INIT(rmj_anim_sm_def_desc);
    dd.name = "invalid_sm";
    dd.clip_reg = creg;
    dd.params = params; dd.param_count = 2U;
    dd.states = states; dd.state_count = 2U;
    dd.entry_state_index = 0U;
    dd.transitions = &tr; dd.transition_count = 1U;

    rmj_anim_sm_h sm = RMJ_ANIM_SM_H_INVALID;
    /* Op mismatched to param type */
    ASSERT_TRUE(rmj_anim_sm_def_create(smreg, &dd, &sm) == RMJ_ERR_INVALID_ARG);
    /* Unconditional without exit time */
    tr.condition_count = 0U;
    ASSERT_TRUE(rmj_anim_sm_def_create(smreg, &dd, &sm) == RMJ_ERR_INVALID_ARG);
    /* Entry state out of bounds */
    tr.has_exit_time = true; tr.exit_time_norm = 1.0f;
    dd.entry_state_index = 2U;
    ASSERT_TRUE(rmj_anim_sm_def_create(smreg, &dd, &sm) == RMJ_ERR_INVALID_ARG);
    /* Duplicate state name */
    dd.entry_state_index = 0U;
    states[1].name = "s0";
    ASSERT_TRUE(rmj_anim_sm_def_create(smreg, &dd, &sm) == RMJ_ERR_INVALID_ARG);
    states[1].name = "s1";
    /* Self-transition without can_transition_to_self */
    tr.to_state = 0U;
    ASSERT_TRUE(rmj_anim_sm_def_create(smreg, &dd, &sm) == RMJ_ERR_INVALID_ARG);
    tr.to_state = 1U;
    /* NaN duration */
    tr.duration = NAN;
    ASSERT_TRUE(rmj_anim_sm_def_create(smreg, &dd, &sm) == RMJ_ERR_INVALID_ARG);
    tr.duration = 0.1f;

    /* Valid creation + destroy/recreate stale handle rejection */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_sm_def_create(smreg, &dd, &sm)));
    ASSERT_TRUE(rmj_anim_sm_def_is_valid(smreg, sm));
    ASSERT_TRUE(rmj_anim_sm_find_state(smreg, sm, "s1") == 1U);
    ASSERT_TRUE(rmj_anim_sm_find_param(smreg, sm, "p_trg") == 1U);

    rmj_anim_sm_h old_sm = sm;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_sm_def_destroy(smreg, old_sm)));
    ASSERT_TRUE(!rmj_anim_sm_def_is_valid(smreg, old_sm));
    ASSERT_TRUE(rmj_anim_sm_def_destroy(smreg, old_sm) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_sm_def_create(smreg, &dd, &sm)));
    ASSERT_TRUE(rmj_anim_sm_def_is_valid(smreg, sm) && !rmj_anim_sm_def_is_valid(smreg, old_sm));

    /* Destroy def while instance exists -> update/evaluate fail cleanly with STALE_HANDLE */
    rmj_anim_sm_instance_desc id = RMJ_DESC_INIT(rmj_anim_sm_instance_desc);
    id.skel_reg = sreg; id.skeleton = sk; id.clip_reg = creg;
    id.sm_reg = smreg; id.sm_def = sm;
    rmj_anim_sm_instance* inst = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_sm_instance_create(&id, &inst)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_sm_def_destroy(smreg, sm)));
    ASSERT_TRUE(rmj_anim_sm_update(inst, 0.016f) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(rmj_anim_sm_evaluate(inst, false) == RMJ_ERR_STALE_HANDLE);
    rmj_anim_sm_instance_destroy(inst);

    /* Destroy clip while referenced by live SM -> stale handle rejected */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_destroy(creg, clip)));
    ASSERT_TRUE(rmj_anim_sm_def_create(smreg, &dd, &sm) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_destroy(sreg, sk)));
    return 0;
}

typedef struct cb_tracker {
    rmj_anim_sm_instance* inst;
    rmj_u32               last_state;
    rmj_u32               count;
} cb_tracker;

static void sm_cb(const rmj_anim_sm_event* ev, void* user_data) {
    cb_tracker* t = (cb_tracker*)user_data;
    t->count++;
    if (ev->type == RMJ_ANIM_SM_EVENT_STATE_ENTER && t->inst) {
        t->last_state = rmj_anim_sm_get_current_state(t->inst);
    }
}

static int test_transitions_priority_triggers_and_double_interrupt(rmj_skeleton_registry* sreg,
                                                                   rmj_anim_clip_registry* creg,
                                                                   rmj_anim_sm_registry* smreg) {
    rmj_skeleton_h sk = make_single_bone_skel(sreg);
    /* Distinct constant X positions make crossfade blends mathematically exact */
    rmj_anim_clip_h c_a = make_const_x_clip(creg, "clip_a", 0.0f, 0.0f, 1.0f);
    rmj_anim_clip_h c_b = make_const_x_clip(creg, "clip_b", 10.0f, 10.0f, 1.0f);
    rmj_anim_clip_h c_c = make_const_x_clip(creg, "clip_c", 20.0f, 20.0f, 1.0f);
    rmj_anim_clip_h c_d = make_const_x_clip(creg, "clip_d", 100.0f, 100.0f, 1.0f);
    rmj_anim_clip_h c_e = make_const_x_clip(creg, "clip_e", 50.0f, 50.0f, 1.0f);

    rmj_anim_param_desc params[4] = {
        { "speed",   RMJ_ANIM_PARAM_FLOAT,   0.0f, 0, false },
        { "tier",    RMJ_ANIM_PARAM_INT,     0,    0, false },
        { "flag",    RMJ_ANIM_PARAM_BOOL,    false,0, false },
        { "impulse", RMJ_ANIM_PARAM_TRIGGER, 0.0f, 0, false }
    };
    rmj_anim_sm_state_desc states[5] = {
        { "state_0", c_a, 1.0f, true, 100U },
        { "state_1", c_b, 1.0f, true, 101U },
        { "state_2", c_c, 1.0f, true, 102U },
        { "state_3", c_d, 1.0f, true, 103U },
        { "state_4", RMJ_ANIM_CLIP_H_INVALID, 1.0f, false, 104U } /* bind-only state */
    };

    /* 0 -> 1 (pri 0, speed > 1.0, dur 1.0)
     * 0 -> 2 (pri 10, speed > 1.0, dur 1.0)  <-- wins over 0->1 when speed > 1!
     * ANY -> 3 (pri 50, impulse + flag, dur 1.0, interrupt_active=true, self=false)
     * ANY -> 4 (pri 40, tier == 7, dur 1.0, interrupt_active=true, self=false)
     * 1 -> 0 (pri 0, exit_time=0.5, dur 0.0 instant)
     */
    rmj_anim_sm_cond_desc cond_spd[] = { { 0U, RMJ_ANIM_COND_GT, 1.0f, 0 } };
    rmj_anim_sm_cond_desc cond_any3[] = {
        { 3U, RMJ_ANIM_COND_TRIGGER, 0.0f, 0 },
        { 2U, RMJ_ANIM_COND_TRUE, 0.0f, 0 }
    };
    rmj_anim_sm_cond_desc cond_any4[] = { { 1U, RMJ_ANIM_COND_EQ, 0.0f, 7 } };
    rmj_anim_sm_transition_desc trs[5] = {
        { 0U, 1U, 1.0f, 0,  false, 0.0f, false, false, cond_spd, 1U },
        { 0U, 2U, 1.0f, 10, false, 0.0f, false, false, cond_spd, 1U },
        { RMJ_ANIM_SM_ANY_STATE, 3U, 1.0f, 50, false, 0.0f, true, false, cond_any3, 2U },
        { RMJ_ANIM_SM_ANY_STATE, 4U, 1.0f, 40, false, 0.0f, true, false, cond_any4, 1U },
        { 1U, 0U, 0.0f, 0,  true,  0.5f, false, false, NULL, 0U }
    };
    /* Note: suppress unused c_e cleanly */
    ASSERT_TRUE(rmj_anim_clip_is_valid(creg, c_e));

    rmj_anim_sm_def_desc dd = RMJ_DESC_INIT(rmj_anim_sm_def_desc);
    dd.name = "test_sm";
    dd.clip_reg = creg;
    dd.params = params; dd.param_count = 4U;
    dd.states = states; dd.state_count = 5U;
    dd.entry_state_index = 0U;
    dd.transitions = trs; dd.transition_count = 5U;

    rmj_anim_sm_h sm = RMJ_ANIM_SM_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_sm_def_create(smreg, &dd, &sm)));

    cb_tracker tracker = { NULL, UINT32_MAX, 0U };
    rmj_anim_sm_instance_desc id = RMJ_DESC_INIT(rmj_anim_sm_instance_desc);
    id.skel_reg = sreg; id.skeleton = sk; id.clip_reg = creg;
    id.sm_reg = smreg; id.sm_def = sm;
    id.event_cb = sm_cb; id.event_user_data = &tracker;
    rmj_anim_sm_instance* inst = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_sm_instance_create(&id, &inst)));
    tracker.inst = inst;

    /* Initial STATE_ENTER event queued */
    rmj_anim_sm_event evs[16];
    rmj_u32 nev = rmj_anim_sm_poll_events(inst, evs, 16U);
    ASSERT_TRUE(nev == 1U && evs[0].type == RMJ_ANIM_SM_EVENT_STATE_ENTER && evs[0].state_tag == 100U);

    /* Type mismatch rejected */
    ASSERT_TRUE(rmj_anim_sm_set_int(inst, "speed", 5) == RMJ_ERR_INVALID_ARG);
    ASSERT_TRUE(rmj_anim_sm_set_float(inst, "missing", 1.0f) == RMJ_ERR_NOT_FOUND);

    /* Trigger stays armed if other AND condition fails */
    ASSERT_TRUE(rmj_anim_sm_fire_trigger(inst, "impulse") == RMJ_OK);
    ASSERT_TRUE(rmj_anim_sm_update(inst, 0.0f) == RMJ_OK);
    bool armed = false;
    ASSERT_TRUE(rmj_anim_sm_get_bool(inst, "impulse", &armed) == RMJ_OK && armed);
    ASSERT_TRUE(rmj_anim_sm_get_current_state(inst) == 0U);
    ASSERT_TRUE(rmj_anim_sm_reset_trigger(inst, "impulse") == RMJ_OK);

    /* Higher-priority transition 0 -> 2 wins over 0 -> 1 */
    ASSERT_TRUE(rmj_anim_sm_set_float(inst, "speed", 2.0f) == RMJ_OK);
    ASSERT_TRUE(rmj_anim_sm_update(inst, 0.0f) == RMJ_OK);
    ASSERT_TRUE(rmj_anim_sm_get_current_state(inst) == 2U);
    ASSERT_TRUE(rmj_anim_sm_is_transitioning(inst));
    ASSERT_TRUE(tracker.last_state == 2U);

    /* Advance half-way through 0 (x=0) -> 2 (x=20): blended pose x MUST be 10.0 */
    ASSERT_TRUE(rmj_anim_sm_update(inst, 0.5f) == RMJ_OK);
    ASSERT_TRUE(rmj_anim_sm_evaluate(inst, false) == RMJ_OK);
    ASSERT_TRUE(rmj_approx_eqf(rmj_anim_sm_get_pose_const(inst)->local_transforms[0].pos.x, 10.0f, 1e-4f));

    /* Interrupt #1: ANY -> 3 (x=100) snapshots x=10.0! */
    ASSERT_TRUE(rmj_anim_sm_fire_trigger(inst, "impulse") == RMJ_OK);
    ASSERT_TRUE(rmj_anim_sm_set_bool(inst, "flag", true) == RMJ_OK);
    ASSERT_TRUE(rmj_anim_sm_update(inst, 0.0f) == RMJ_OK);
    ASSERT_TRUE(rmj_anim_sm_get_current_state(inst) == 3U);
    ASSERT_TRUE(rmj_anim_sm_get_bool(inst, "impulse", &armed) == RMJ_OK && !armed); /* consumed! */

    /* Half-way through interrupt #1: lerp(10.0, 100.0, 0.5) == 55.0! */
    ASSERT_TRUE(rmj_anim_sm_update(inst, 0.5f) == RMJ_OK);
    ASSERT_TRUE(rmj_anim_sm_evaluate(inst, false) == RMJ_OK);
    ASSERT_TRUE(rmj_approx_eqf(rmj_anim_sm_get_pose_const(inst)->local_transforms[0].pos.x, 55.0f, 1e-4f));

    /* Interrupt #2 (chained double interruption!!): ANY -> 4 (bind x=0.0) MUST snapshot x=55.0, NOT 100.0! */
    ASSERT_TRUE(rmj_anim_sm_set_int(inst, "tier", 7) == RMJ_OK);
    ASSERT_TRUE(rmj_anim_sm_update(inst, 0.0f) == RMJ_OK);
    ASSERT_TRUE(rmj_anim_sm_get_current_state(inst) == 4U);
    ASSERT_TRUE(rmj_anim_sm_evaluate(inst, false) == RMJ_OK);
    ASSERT_TRUE(rmj_approx_eqf(rmj_anim_sm_get_pose_const(inst)->local_transforms[0].pos.x, 55.0f, 1e-4f));
    /* Half-way through interrupt #2: lerp(55.0, 0.0, 0.5) == 27.5! */
    ASSERT_TRUE(rmj_anim_sm_update(inst, 0.5f) == RMJ_OK);
    ASSERT_TRUE(rmj_anim_sm_evaluate(inst, false) == RMJ_OK);
    ASSERT_TRUE(rmj_approx_eqf(rmj_anim_sm_get_pose_const(inst)->local_transforms[0].pos.x, 27.5f, 1e-4f));

    /* Verify event queue overflow tracking works cleanly */
    ASSERT_TRUE(rmj_anim_sm_poll_events(inst, evs, 16U) > 0U);
    ASSERT_TRUE(rmj_anim_sm_set_int(inst, "tier", 0) == RMJ_OK);
    for (int i = 0; i < 20; ++i) {
        ASSERT_TRUE(rmj_anim_sm_fire_trigger(inst, "impulse") == RMJ_OK);
        ASSERT_TRUE(rmj_anim_sm_update(inst, 1.0f) == RMJ_OK);
        ASSERT_TRUE(rmj_anim_sm_set_int(inst, "tier", 7) == RMJ_OK);
        ASSERT_TRUE(rmj_anim_sm_update(inst, 1.0f) == RMJ_OK);
        ASSERT_TRUE(rmj_anim_sm_set_int(inst, "tier", 0) == RMJ_OK);
    }
    ASSERT_TRUE(rmj_anim_sm_dropped_event_count(inst) > 0ULL);

    rmj_anim_sm_instance_destroy(inst);
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_sm_def_destroy(smreg, sm)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_destroy(creg, c_a)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_destroy(creg, c_b)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_destroy(creg, c_c)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_destroy(creg, c_d)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_destroy(creg, c_e)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_destroy(sreg, sk)));
    return 0;
}

static int test_exit_time_wrap_reverse_and_parallel(rmj_skeleton_registry* sreg,
                                                    rmj_anim_clip_registry* creg,
                                                    rmj_anim_sm_registry* smreg) {
    rmj_skeleton_h sk = make_single_bone_skel(sreg);
    rmj_anim_clip_h c_loop = make_const_x_clip(creg, "loop", 0.0f, 10.0f, 1.0f);
    rmj_anim_clip_h c_rev  = make_const_x_clip(creg, "rev",  0.0f, 10.0f, 1.0f);

    rmj_anim_sm_state_desc states[2] = {
        { "fwd", c_loop, 1.0f, true, 1U },
        { "rev", c_rev, -1.0f, false, 2U }
    };
    /* Large dt looping wrap crosses exit_time 0.8 -> transitions to rev (instant) */
    rmj_anim_sm_transition_desc trs[2] = {
        { 0U, 1U, 0.0f, 0, true, 0.8f, false, false, NULL, 0U },
        { 1U, 0U, 0.0f, 0, true, 0.2f, false, false, NULL, 0U }
    };
    rmj_anim_sm_def_desc dd = RMJ_DESC_INIT(rmj_anim_sm_def_desc);
    dd.name = "exit_sm";
    dd.clip_reg = creg;
    dd.states = states; dd.state_count = 2U;
    dd.entry_state_index = 0U;
    dd.transitions = trs; dd.transition_count = 2U;
    rmj_anim_sm_h sm = RMJ_ANIM_SM_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_sm_def_create(smreg, &dd, &sm)));

    rmj_anim_sm_instance_desc id = RMJ_DESC_INIT(rmj_anim_sm_instance_desc);
    id.skel_reg = sreg; id.skeleton = sk; id.clip_reg = creg;
    id.sm_reg = smreg; id.sm_def = sm;
    rmj_anim_sm_instance* inst = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_sm_instance_create(&id, &inst)));
    /* Jump dt=1.05 wraps past 0.8 and lands at 0.05 -> exit time MUST still fire! */
    ASSERT_TRUE(rmj_anim_sm_update(inst, 1.05f) == RMJ_OK);
    ASSERT_TRUE(rmj_anim_sm_get_current_state(inst) == 1U);
    /* Reverse state enters at duration=1.0! Advance 0.5 -> time=0.5 (not yet <= 0.2) */
    ASSERT_TRUE(rmj_approx_eqf(rmj_anim_sm_get_state_time(inst), 1.0f, 1e-5f));
    ASSERT_TRUE(rmj_anim_sm_update(inst, 0.5f) == RMJ_OK);
    ASSERT_TRUE(rmj_anim_sm_get_current_state(inst) == 1U);
    ASSERT_TRUE(rmj_anim_sm_update(inst, 0.35f) == RMJ_OK); /* 0.15 <= 0.2 -> back to fwd */
    ASSERT_TRUE(rmj_anim_sm_get_current_state(inst) == 0U);
    rmj_anim_sm_instance_destroy(inst);

    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_sm_def_destroy(smreg, sm)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_destroy(creg, c_loop)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_destroy(creg, c_rev)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_destroy(sreg, sk)));
    return 0;
}

typedef struct par_sm_ctx {
    rmj_anim_sm_instance** instances;
    rmj_u32                count;
    rmj_u32                failures;
} par_sm_ctx;

static void eval_sm_range_fn(rmj_u32 start, rmj_u32 end, void* user_data, rmj_u32 worker_index) {
    (void)worker_index;
    par_sm_ctx* ctx = (par_sm_ctx*)user_data;
    for (rmj_u32 i = start; i < end && i < ctx->count; ++i) {
        rmj_f32 dt = 0.05f * (rmj_f32)(i + 1U);
        if (!rmj_result_is_ok(rmj_anim_sm_update(ctx->instances[i], dt)) ||
            !rmj_result_is_ok(rmj_anim_sm_evaluate(ctx->instances[i], true))) {
            __atomic_fetch_add(&ctx->failures, 1U, __ATOMIC_RELAXED);
        }
    }
}

static int test_parallel_shared_sm(rmj_skeleton_registry* sreg,
                                   rmj_anim_clip_registry* creg,
                                   rmj_anim_sm_registry* smreg) {
    rmj_skeleton_h sk = make_single_bone_skel(sreg);
    rmj_anim_clip_h c0 = make_const_x_clip(creg, "p0", 0.0f, 10.0f, 1.0f);
    rmj_anim_clip_h c1 = make_const_x_clip(creg, "p1", 10.0f, 20.0f, 1.0f);
    rmj_anim_sm_state_desc states[2] = {
        { "a", c0, 1.0f, true, 1U },
        { "b", c1, 1.0f, true, 2U }
    };
    rmj_anim_sm_transition_desc tr = { 0U, 1U, 0.2f, 0, true, 0.5f, false, false, NULL, 0U };
    rmj_anim_sm_def_desc dd = RMJ_DESC_INIT(rmj_anim_sm_def_desc);
    dd.name = "par_sm";
    dd.clip_reg = creg;
    dd.states = states; dd.state_count = 2U;
    dd.entry_state_index = 0U;
    dd.transitions = &tr; dd.transition_count = 1U;
    rmj_anim_sm_h sm = RMJ_ANIM_SM_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_sm_def_create(smreg, &dd, &sm)));

    enum { N = 32 };
    rmj_anim_sm_instance_desc id = RMJ_DESC_INIT(rmj_anim_sm_instance_desc);
    id.skel_reg = sreg; id.skeleton = sk; id.clip_reg = creg;
    id.sm_reg = smreg; id.sm_def = sm;
    rmj_anim_sm_instance* group[N];
    for (rmj_u32 i = 0U; i < N; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_sm_instance_create(&id, &group[i])));
    }

    rmj_job_system_desc jd = RMJ_DESC_INIT(rmj_job_system_desc);
    jd.worker_count = 4U;
    rmj_job_system* js = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_system_create(&jd, &js)));

    par_sm_ctx ctx = { group, N, 0U };
    rmj_job_fence fence;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &fence)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_dispatch_range(js, N, 4U, eval_sm_range_fn, &ctx,
                                                        RMJ_JOB_FENCE_INVALID, fence, false)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_wait(js, fence)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_release(js, fence)));
    ASSERT_TRUE(ctx.failures == 0U);
    rmj_job_system_destroy(js);

    /* i=0 (dt=0.05) stays in state 0; i=12 (dt=0.65) transitioned into state 1 */
    ASSERT_TRUE(rmj_anim_sm_get_current_state(group[0]) == 0U);
    ASSERT_TRUE(rmj_anim_sm_get_current_state(group[12]) == 1U);
    ASSERT_TRUE(rmj_anim_sm_get_pose_const(group[12])->globals_valid);
    ASSERT_TRUE(rmj_anim_sm_get_pose_const(group[12])->skin_valid);

    for (rmj_u32 i = 0U; i < N; ++i) rmj_anim_sm_instance_destroy(group[i]);
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_sm_def_destroy(smreg, sm)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_destroy(creg, c0)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_destroy(creg, c1)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_destroy(sreg, sk)));
    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_log_init()));
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));

    rmj_skeleton_registry_desc srd = RMJ_DESC_INIT(rmj_skeleton_registry_desc);
    rmj_skeleton_registry* sreg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_registry_create(&srd, &sreg)));
    rmj_anim_clip_registry_desc crd = RMJ_DESC_INIT(rmj_anim_clip_registry_desc);
    rmj_anim_clip_registry* creg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_registry_create(&crd, &creg)));
    rmj_anim_sm_registry_desc smrd = RMJ_DESC_INIT(rmj_anim_sm_registry_desc);
    rmj_anim_sm_registry* smreg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_sm_registry_create(&smrd, &smreg)));

    ASSERT_TRUE(test_validation_and_stale_handles(sreg, creg, smreg) == 0);
    printf("[PASS] state machine validation, handle generations & stale rejection\n");
    ASSERT_TRUE(test_transitions_priority_triggers_and_double_interrupt(sreg, creg, smreg) == 0);
    printf("[PASS] priority, ANY_STATE, trigger consume, double mid-crossfade interrupt & overflow\n");
    ASSERT_TRUE(test_exit_time_wrap_reverse_and_parallel(sreg, creg, smreg) == 0);
    printf("[PASS] exit-time loop wrap & reverse-speed state transitions\n");
    ASSERT_TRUE(test_parallel_shared_sm(sreg, creg, smreg) == 0);
    printf("[PASS] 32-way concurrent shared state machine evaluation\n");

    rmj_anim_sm_registry_destroy(smreg);
    rmj_anim_clip_registry_destroy(creg);
    rmj_skeleton_registry_destroy(sreg);

    rmj_u64 val_errs = rmj_memory_validation_errors();
    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    if (val_errs != 0ULL || leaks != 0ULL) {
        fprintf(stderr, "animation_state.unit FAILED: val_errs=%llu leaks=%llu\n",
                (unsigned long long)val_errs, (unsigned long long)leaks);
        return 1;
    }
    printf("animation_state.unit PASSED (0 leaks)\n");
    return 0;
}
