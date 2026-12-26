#include "ramanuj/animation/animation_root_motion.h"
#include "ramanuj/core/log.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

static int test_root_motion_forward_reverse_loops_and_strip(void) {
    rmj_skeleton_registry_desc srd = RMJ_DESC_INIT(rmj_skeleton_registry_desc);
    rmj_skeleton_registry* sreg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_registry_create(&srd, &sreg)));
    rmj_bone_desc b0;
    memset(&b0, 0, sizeof(b0));
    b0.name = "root";
    b0.parent_index = RMJ_BONE_NO_PARENT;
    b0.local_bind_pose = (rmj_transform){ { 0.0f, 1.0f, 0.0f }, rmj_quat_id(), { 1, 1, 1 } };
    rmj_skeleton_desc sd = RMJ_DESC_INIT(rmj_skeleton_desc);
    sd.bones = &b0; sd.bone_count = 1U;
    rmj_skeleton_h sk = RMJ_SKELETON_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(sreg, &sd, &sk)));

    rmj_anim_clip_registry_desc crd = RMJ_DESC_INIT(rmj_anim_clip_registry_desc);
    rmj_anim_clip_registry* creg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_registry_create(&crd, &creg)));

    /* Clip moves root from (0, 1, 0) -> (0, 1.5, -4) while rotating yaw 0 -> +90deg around +Y */
    rmj_vec3_key pkeys[2] = {
        { 0.0f, { 0.0f, 1.0f, 0.0f } },
        { 1.0f, { 0.0f, 1.5f, -4.0f } }
    };
    rmj_quat q0 = rmj_quat_id();
    rmj_quat q1 = rmj_quat_from_axis_angle(rmj_v3(0.0f, 1.0f, 0.0f), RMJ_HALF_PI);
    rmj_quat_key rkeys[2] = { { 0.0f, q0 }, { 1.0f, q1 } };
    rmj_anim_channel_desc ch = { 0U, RMJ_ANIM_INTERP_LINEAR, pkeys, 2U, rkeys, 2U, NULL, 0U };
    rmj_anim_clip_desc cd = RMJ_DESC_INIT(rmj_anim_clip_desc);
    cd.name = "motion"; cd.duration = 1.0f; cd.channels = &ch; cd.channel_count = 1U;
    rmj_anim_clip_h clip = RMJ_ANIM_CLIP_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_create(creg, &cd, &clip)));

    rmj_root_motion_desc rmd = {
        0U, RMJ_ROOT_MOTION_EXTRACT,
        RMJ_RM_FLAG_POS_XZ | RMJ_RM_FLAG_ROT_YAW,
        rmj_v3(0.0f, 1.0f, 0.0f)
    };
    rmj_root_motion_delta d;

    /* Normal forward step [0.0 -> 0.5]: dp.z = -2.0, dp.y = 0 (masked out), yaw = +45deg */
    ASSERT_TRUE(rmj_result_is_ok(rmj_root_motion_extract_clip(
        creg, clip, 0.0f, 0.5f, true, &b0.local_bind_pose, &rmd, &d)));
    ASSERT_TRUE(d.has_motion);
    ASSERT_TRUE(rmj_approx_eqf(d.delta_pos.z, -2.0f, 1e-4f));
    ASSERT_TRUE(rmj_approx_eqf(d.delta_pos.y, 0.0f, 1e-6f));
    ASSERT_TRUE(rmj_approx_eqf(d.delta_rot.w, cosf(RMJ_HALF_PI * 0.25f), 1e-4f));

    /* Multi-loop forward wrap [0.8 -> 0.8 + 2.4 = 3.2]: exact 2.4 cycles = -9.6z */
    ASSERT_TRUE(rmj_result_is_ok(rmj_root_motion_extract_clip(
        creg, clip, 0.8f, 2.4f, true, &b0.local_bind_pose, &rmd, &d)));
    ASSERT_TRUE(rmj_approx_eqf(d.delta_pos.z, -9.6f, 1e-3f));

    /* Multi-loop reverse wrap [0.2 -> 0.2 - 1.4 = -1.2]: exact -1.4 cycles = +5.6z */
    ASSERT_TRUE(rmj_result_is_ok(rmj_root_motion_extract_clip(
        creg, clip, 0.2f, -1.4f, true, &b0.local_bind_pose, &rmd, &d)));
    ASSERT_TRUE(rmj_approx_eqf(d.delta_pos.z, 5.6f, 1e-3f));

    /* Disabled mode returns zero motion */
    rmj_root_motion_desc rmd_off = rmd;
    rmd_off.mode = RMJ_ROOT_MOTION_DISABLED;
    ASSERT_TRUE(rmj_result_is_ok(rmj_root_motion_extract_clip(
        creg, clip, 0.0f, 0.5f, true, &b0.local_bind_pose, &rmd_off, &d)));
    ASSERT_TRUE(!d.has_motion && rmj_approx_eqf(d.delta_pos.z, 0.0f, 1e-6f));

    /* Heading-local extraction + world transform application */
    ASSERT_TRUE(rmj_result_is_ok(rmj_root_motion_extract_clip(
        creg, clip, 0.0f, 0.5f, false, &b0.local_bind_pose, &rmd, &d)));
    rmj_transform char_tr = rmj_transform_id();
    char_tr.rot = rmj_quat_from_axis_angle(rmj_v3(0.0f, 1.0f, 0.0f), RMJ_HALF_PI); /* facing -X */
    ASSERT_TRUE(rmj_result_is_ok(rmj_root_motion_apply_to_transform(&char_tr, &d, true, true)));
    /* Local -2.0 Z rotated +90deg Y becomes -2.0 X */
    ASSERT_TRUE(rmj_approx_eqf(char_tr.pos.x, -2.0f, 1e-4f));
    ASSERT_TRUE(rmj_approx_eqf(char_tr.pos.z, 0.0f, 1e-4f));

    /* Pose stripping removes XZ + yaw while preserving Y bob (1.5) and pitch lean! */
    rmj_anim_pose pose;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&pose, NULL, 1U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_reset_to_bind(&pose, sreg, sk)));
    rmj_quat lean = rmj_quat_from_axis_angle(rmj_v3(1.0f, 0.0f, 0.0f), 20.0f * RMJ_DEG2RAD);
    pose.local_transforms[0].pos = rmj_v3(3.0f, 1.5f, -4.0f);
    pose.local_transforms[0].rot = rmj_quat_norm(rmj_quat_mul(q1, lean));
    ASSERT_TRUE(rmj_result_is_ok(rmj_root_motion_strip_pose(&pose, &b0.local_bind_pose, &rmd)));
    ASSERT_TRUE(rmj_approx_eqf(pose.local_transforms[0].pos.x, 0.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(pose.local_transforms[0].pos.y, 1.5f, 1e-5f)); /* bob kept! */
    ASSERT_TRUE(rmj_approx_eqf(pose.local_transforms[0].pos.z, 0.0f, 1e-5f));
    ASSERT_TRUE(fabsf(rmj_quat_dot(pose.local_transforms[0].rot, lean)) > 0.999f); /* yaw removed, pitch kept! */

    /* CONSUME_ONLY leaves pose untouched */
    rmj_root_motion_desc rmd_co = rmd;
    rmd_co.mode = RMJ_ROOT_MOTION_CONSUME_ONLY;
    pose.local_transforms[0].pos = rmj_v3(7.0f, 1.5f, -9.0f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_root_motion_strip_pose(&pose, &b0.local_bind_pose, &rmd_co)));
    ASSERT_TRUE(rmj_approx_eqf(pose.local_transforms[0].pos.x, 7.0f, 1e-5f));

    rmj_anim_pose_destroy(&pose);
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_destroy(creg, clip)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_destroy(sreg, sk)));
    rmj_anim_clip_registry_destroy(creg);
    rmj_skeleton_registry_destroy(sreg);
    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_log_init()));
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));
    ASSERT_TRUE(test_root_motion_forward_reverse_loops_and_strip() == 0);
    printf("[PASS] root motion forward/reverse/multi-loop extraction, heading apply & yaw/XZ strip\n");

    rmj_u64 val_errs = rmj_memory_validation_errors();
    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    if (val_errs != 0ULL || leaks != 0ULL) {
        fprintf(stderr, "animation_root_motion.unit FAILED: val_errs=%llu leaks=%llu\n",
                (unsigned long long)val_errs, (unsigned long long)leaks);
        return 1;
    }
    printf("animation_root_motion.unit PASSED (0 leaks)\n");
    return 0;
}
