#include "ramanuj/animation/animation_ik.h"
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

static rmj_vec3 mpos(rmj_mat4 m) {
    return rmj_v3(m.m[12], m.m[13], m.m[14]);
}

static int test_two_bone_foot_and_hand(rmj_skeleton_registry* sreg) {
    /* Out-of-order 4-bone limb under rotated parent:
     *   bone 3 ("base", rotated +30deg Y at (1, 2, 0))
     *   -> bone 2 ("seg0", offset (0, 0, 0))
     *   -> bone 0 ("seg1", offset (0, -1, 0))   [index 0 < parent 2!]
     *   -> bone 1 ("seg2", offset (0, -1, 0))   [index 1 > parent 0] */
    rmj_bone_desc bones[4];
    memset(bones, 0, sizeof(bones));
    bones[0].name = "seg1"; bones[0].parent_index = 2U;                 bones[0].local_bind_pose = (rmj_transform){ { 0.0f, -1.0f, 0.0f }, rmj_quat_id(), { 1, 1, 1 } };
    bones[1].name = "seg2"; bones[1].parent_index = 0U;                 bones[1].local_bind_pose = (rmj_transform){ { 0.0f, -1.0f, 0.0f }, rmj_quat_id(), { 1, 1, 1 } };
    bones[2].name = "seg0"; bones[2].parent_index = 3U;                 bones[2].local_bind_pose = rmj_transform_id();
    bones[3].name = "base"; bones[3].parent_index = RMJ_BONE_NO_PARENT; bones[3].local_bind_pose = (rmj_transform){ { 1.0f, 2.0f, 0.0f }, rmj_quat_from_axis_angle(rmj_v3(0, 1, 0), 30.0f * RMJ_DEG2RAD), { 1, 1, 1 } };

    rmj_skeleton_desc sd = RMJ_DESC_INIT(rmj_skeleton_desc);
    sd.name = "ik_limb"; sd.bones = bones; sd.bone_count = 4U;
    rmj_skeleton_h sk = RMJ_SKELETON_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(sreg, &sd, &sk)));

    rmj_anim_pose pose;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&pose, NULL, 4U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_reset_to_bind(&pose, sreg, sk)));

    /* Reject invalid chain, NaN target, invalid max_extension */
    rmj_ik_two_bone_desc bad = { 3U, 0U, 1U, { 1, 1, 1 }, { 1, 1, 2 }, 1.0f, 0.0f };
    ASSERT_TRUE(rmj_ik_solve_two_bone(&pose, sreg, sk, &bad) == RMJ_ERR_INVALID_ARG); /* parent(0) != 3 */
    rmj_ik_two_bone_desc tb = { 2U, 0U, 1U, { 1.0f, 0.8f, 0.6f }, { 1.0f, 1.5f, 2.0f }, 1.0f, 0.9999f };
    tb.target_pos.x = NAN;
    ASSERT_TRUE(rmj_ik_solve_two_bone(&pose, sreg, sk, &tb) == RMJ_ERR_INVALID_ARG);
    tb.target_pos = rmj_v3(1.0f, 0.8f, 0.6f);
    tb.max_extension = 1.5f;
    ASSERT_TRUE(rmj_ik_solve_two_bone(&pose, sreg, sk, &tb) == RMJ_ERR_INVALID_ARG);
    tb.max_extension = 0.9999f;

    /* Reachable target with +Z pole hint */
    ASSERT_TRUE(rmj_result_is_ok(rmj_ik_solve_two_bone(&pose, sreg, sk, &tb)));
    rmj_vec3 p_root = mpos(pose.global_matrices[2]);
    rmj_vec3 p_mid  = mpos(pose.global_matrices[0]);
    rmj_vec3 p_tip  = mpos(pose.global_matrices[1]);
    ASSERT_TRUE(rmj_v3_dist(p_tip, tb.target_pos) < 1e-3f);
    ASSERT_TRUE(rmj_approx_eqf(rmj_v3_dist(p_mid, p_root), 1.0f, 1e-4f));
    ASSERT_TRUE(rmj_approx_eqf(rmj_v3_dist(p_tip, p_mid), 1.0f, 1e-4f));
    /* Knee bent strictly toward +Z pole plane */
    rmj_vec3 dir_t = rmj_v3_norm(rmj_v3_sub(p_tip, p_root));
    rmj_vec3 pole_perp = rmj_v3_sub(rmj_v3_sub(tb.pole_pos, p_root),
                                    rmj_v3_scale(dir_t, rmj_v3_dot(rmj_v3_sub(tb.pole_pos, p_root), dir_t)));
    ASSERT_TRUE(rmj_v3_dot(rmj_v3_sub(p_mid, p_root), pole_perp) > 0.0f);

    /* Unreachable far target clamps cleanly to (l1 + l2) * 0.98 = 1.96 */
    tb.target_pos = rmj_v3(1.0f, -10.0f, 0.0f);
    tb.max_extension = 0.98f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ik_solve_two_bone(&pose, sreg, sk, &tb)));
    ASSERT_TRUE(rmj_approx_eqf(rmj_v3_dist(mpos(pose.global_matrices[1]), p_root), 1.96f, 1e-3f));

    /* Foot placement on 30-degree sloped ground with sole offset 0.1 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_reset_to_bind(&pose, sreg, sk)));
    rmj_vec3 gn30 = rmj_v3_norm(rmj_v3(sinf(30.0f * RMJ_DEG2RAD), cosf(30.0f * RMJ_DEG2RAD), 0.0f));
    rmj_ik_foot_desc fd = {
        2U, 0U, 1U,
        rmj_v3(1.0f, 0.6f, 0.0f),
        gn30,
        rmj_v3(1.0f, 1.3f, 2.0f),
        rmj_v3(0.0f, 1.0f, 0.0f),
        0.1f,
        45.0f * RMJ_DEG2RAD,
        0.9999f,
        1.0f
    };
    ASSERT_TRUE(rmj_result_is_ok(rmj_ik_solve_foot_placement(&pose, sreg, sk, &fd)));
    rmj_vec3 expect_ankle = rmj_v3_add(fd.ground_pos, rmj_v3_scale(gn30, 0.1f));
    ASSERT_TRUE(rmj_v3_dist(mpos(pose.global_matrices[1]), expect_ankle) < 1e-3f);
    rmj_vec3 foot_up = rmj_v3_norm(rmj_mat4_transform_dir(pose.global_matrices[1], rmj_v3(0.0f, 1.0f, 0.0f)));
    ASSERT_TRUE(rmj_v3_dot(foot_up, gn30) > 0.999f);

    /* Steep 80-degree slope clamped to max_slope_rad = 35 deg */
    rmj_vec3 gn80 = rmj_v3_norm(rmj_v3(sinf(80.0f * RMJ_DEG2RAD), cosf(80.0f * RMJ_DEG2RAD), 0.0f));
    fd.ground_normal = gn80;
    fd.max_slope_rad = 35.0f * RMJ_DEG2RAD;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ik_solve_foot_placement(&pose, sreg, sk, &fd)));
    foot_up = rmj_v3_norm(rmj_mat4_transform_dir(pose.global_matrices[1], rmj_v3(0.0f, 1.0f, 0.0f)));
    ASSERT_TRUE(rmj_approx_eqf(rmj_v3_dot(foot_up, rmj_v3(0.0f, 1.0f, 0.0f)), cosf(35.0f * RMJ_DEG2RAD), 1e-3f));

    /* Hand target IK with target orientation quaternion */
    rmj_quat tgt_q = rmj_quat_from_axis_angle(rmj_v3(0.0f, 0.0f, 1.0f), RMJ_HALF_PI);
    rmj_ik_hand_desc hd = { 2U, 0U, 1U, rmj_v3(1.5f, 1.2f, 0.3f), rmj_v3(1.0f, 1.5f, -2.0f),
                            true, tgt_q, 0.9999f, 1.0f };
    ASSERT_TRUE(rmj_result_is_ok(rmj_ik_solve_hand_target(&pose, sreg, sk, &hd)));
    ASSERT_TRUE(rmj_v3_dist(mpos(pose.global_matrices[1]), hd.target_pos) < 1e-3f);
    rmj_vec3 hand_x = rmj_v3_norm(rmj_mat4_transform_dir(pose.global_matrices[1], rmj_v3(1.0f, 0.0f, 0.0f)));
    ASSERT_TRUE(rmj_v3_dot(hand_x, rmj_v3(0.0f, 1.0f, 0.0f)) > 0.999f);

    rmj_anim_pose_destroy(&pose);
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_destroy(sreg, sk)));
    return 0;
}

static int test_look_at_fabrik_and_multi_effector(rmj_skeleton_registry* sreg) {
    /* 5-bone chain along +Y (length 4.0 from bone 0 to bone 4) */
    rmj_bone_desc bones[5];
    memset(bones, 0, sizeof(bones));
    char names[5][16];
    for (rmj_u32 i = 0U; i < 5U; ++i) {
        snprintf(names[i], sizeof(names[i]), "j_%u", i);
        bones[i].name = names[i];
        bones[i].parent_index = (i == 0U) ? RMJ_BONE_NO_PARENT : (i - 1U);
        bones[i].local_bind_pose = (rmj_transform){
            { 0.0f, (i == 0U) ? 0.0f : 1.0f, 0.0f }, rmj_quat_id(), { 1, 1, 1 }
        };
    }
    rmj_skeleton_desc sd = RMJ_DESC_INIT(rmj_skeleton_desc);
    sd.name = "chain5"; sd.bones = bones; sd.bone_count = 5U;
    rmj_skeleton_h sk = RMJ_SKELETON_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(sreg, &sd, &sk)));

    rmj_anim_pose pose;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&pose, NULL, 5U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_reset_to_bind(&pose, sreg, sk)));

    /* Look-at cone clamp to 45 deg on target directly to the right (+X) */
    rmj_ik_look_at_desc ld = {
        0U, rmj_v3(0.0f, 0.0f, -1.0f), rmj_v3(0.0f, 1.0f, 0.0f),
        rmj_v3(10.0f, 0.0f, 0.0f), rmj_v3(0.0f, 1.0f, 0.0f),
        45.0f * RMJ_DEG2RAD, 1.0f, true
    };
    ASSERT_TRUE(rmj_result_is_ok(rmj_ik_solve_look_at(&pose, sreg, sk, &ld)));
    rmj_vec3 fwd = rmj_v3_norm(rmj_mat4_transform_dir(pose.global_matrices[0], rmj_v3(0.0f, 0.0f, -1.0f)));
    ASSERT_TRUE(rmj_approx_eqf(rmj_v3_dot(fwd, rmj_v3(0.0f, 0.0f, -1.0f)), cosf(45.0f * RMJ_DEG2RAD), 1e-3f));

    /* 180-degree antiparallel target behind bone (+Z when forward is -Z) */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_reset_to_bind(&pose, sreg, sk)));
    ld.target_pos = rmj_v3(0.0f, 0.0f, 10.0f);
    ld.max_angle_rad = 0.0f; /* unclamped */
    ASSERT_TRUE(rmj_result_is_ok(rmj_ik_solve_look_at(&pose, sreg, sk, &ld)));
    fwd = rmj_v3_norm(rmj_mat4_transform_dir(pose.global_matrices[0], rmj_v3(0.0f, 0.0f, -1.0f)));
    ASSERT_TRUE(rmj_v3_dot(fwd, rmj_v3(0.0f, 0.0f, 1.0f)) > 0.999f);

    /* 5-bone FABRIK reachable target + segment length preservation */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_reset_to_bind(&pose, sreg, sk)));
    rmj_u32 chain[5] = { 0U, 1U, 2U, 3U, 4U };
    rmj_ik_fabrik_desc fbd = { chain, 5U, { 2.0f, 2.0f, 1.0f }, 1e-3f, 32U, 1.0f };
    ASSERT_TRUE(rmj_result_is_ok(rmj_ik_solve_fabrik(&pose, sreg, sk, &fbd)));
    ASSERT_TRUE(rmj_v3_dist(mpos(pose.global_matrices[4]), fbd.target_pos) < 5e-3f);
    for (rmj_u32 i = 0U; i < 4U; ++i) {
        ASSERT_TRUE(rmj_approx_eqf(rmj_v3_dist(mpos(pose.global_matrices[i + 1U]),
                                               mpos(pose.global_matrices[i])), 1.0f, 1e-3f));
    }

    /* Multi-effector solver + atomic bad-type rejection */
    rmj_ik_effector_desc efs[2];
    memset(efs, 0, sizeof(efs));
    efs[0].type = RMJ_IK_EFFECTOR_FABRIK;
    efs[0].params.fabrik = fbd;
    efs[1].type = (rmj_ik_effector_type)99;
    ASSERT_TRUE(rmj_ik_solve_multi_effector(&pose, sreg, sk, efs, 2U, true) == RMJ_ERR_INVALID_ARG);
    efs[1].type = RMJ_IK_EFFECTOR_LOOK_AT;
    efs[1].params.look_at = (rmj_ik_look_at_desc){
        4U, { 0, 0, -1 }, { 0, 1, 0 }, { 2.0f, 2.0f, -10.0f }, { 0, 1, 0 }, 0.0f, 1.0f, true
    };
    ASSERT_TRUE(rmj_result_is_ok(rmj_ik_solve_multi_effector(&pose, sreg, sk, efs, 2U, true)));
    ASSERT_TRUE(pose.globals_valid && pose.skin_valid);

    /* Partial-weight look_at with preserve_up must rotate cleanly by exactly 45 deg (half of 90 deg) */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_reset_to_bind(&pose, sreg, sk)));
    ld.target_pos = rmj_v3(10.0f, 0.0f, 0.0f);
    ld.max_angle_rad = 0.0f;
    ld.weight = 0.5f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ik_solve_look_at(&pose, sreg, sk, &ld)));
    fwd = rmj_v3_norm(rmj_mat4_transform_dir(pose.global_matrices[0], rmj_v3(0.0f, 0.0f, -1.0f)));
    ASSERT_TRUE(rmj_approx_eqf(rmj_v3_dot(fwd, rmj_v3(0.0f, 0.0f, -1.0f)), cosf(45.0f * RMJ_DEG2RAD), 1e-3f));

    /* Collinear straight-chain FABRIK target (0, 2.0, 0) on length-4.0 chain along +Y */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_reset_to_bind(&pose, sreg, sk)));
    fbd.target_pos = rmj_v3(0.0f, 2.0f, 0.0f);
    fbd.max_iterations = 64U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ik_solve_fabrik(&pose, sreg, sk, &fbd)));
    ASSERT_TRUE(rmj_v3_dist(mpos(pose.global_matrices[4]), fbd.target_pos) < 5e-3f);
    for (rmj_u32 i = 0U; i < 4U; ++i) {
        ASSERT_TRUE(rmj_approx_eqf(rmj_v3_dist(mpos(pose.global_matrices[i + 1U]),
                                               mpos(pose.global_matrices[i])), 1.0f, 1e-3f));
    }

    rmj_anim_pose_destroy(&pose);
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_destroy(sreg, sk)));
    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_log_init()));
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));

    rmj_skeleton_registry_desc srd = RMJ_DESC_INIT(rmj_skeleton_registry_desc);
    rmj_skeleton_registry* sreg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_registry_create(&srd, &sreg)));

    ASSERT_TRUE(test_two_bone_foot_and_hand(sreg) == 0);
    printf("[PASS] two-bone IK (out-of-order, pole plane, clamp), foot slope clamp & hand rot IK\n");
    ASSERT_TRUE(test_look_at_fabrik_and_multi_effector(sreg) == 0);
    printf("[PASS] look-at IK (cone clamp, 180deg), 5-bone FABRIK & multi-effector solver\n");

    rmj_skeleton_registry_destroy(sreg);

    rmj_u64 val_errs = rmj_memory_validation_errors();
    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    if (val_errs != 0ULL || leaks != 0ULL) {
        fprintf(stderr, "animation_ik.unit FAILED: val_errs=%llu leaks=%llu\n",
                (unsigned long long)val_errs, (unsigned long long)leaks);
        return 1;
    }
    printf("animation_ik.unit PASSED (0 leaks)\n");
    return 0;
}
