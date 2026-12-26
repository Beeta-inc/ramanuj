#include "ramanuj/animation/animation_layers.h"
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

static int test_masks_and_out_of_order_branch(rmj_skeleton_registry* sreg) {
    /* Out-of-order 4-bone hierarchy: child indices < parent indices!
     *   bone 3 ("base") -> bone 1 ("branch_a") -> bone 0 ("leaf_a")
     *   bone 3 ("base") -> bone 2 ("branch_b") */
    rmj_bone_desc bones[4];
    memset(bones, 0, sizeof(bones));
    bones[0].name = "leaf_a";   bones[0].parent_index = 1U;                 bones[0].local_bind_pose = rmj_transform_id();
    bones[1].name = "branch_a"; bones[1].parent_index = 3U;                 bones[1].local_bind_pose = rmj_transform_id();
    bones[2].name = "branch_b"; bones[2].parent_index = 3U;                 bones[2].local_bind_pose = rmj_transform_id();
    bones[3].name = "base";     bones[3].parent_index = RMJ_BONE_NO_PARENT; bones[3].local_bind_pose = rmj_transform_id();

    rmj_skeleton_desc sd = RMJ_DESC_INIT(rmj_skeleton_desc);
    sd.name = "mask_rig"; sd.bones = bones; sd.bone_count = 4U;
    rmj_skeleton_h sk = RMJ_SKELETON_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(sreg, &sd, &sk)));

    rmj_bone_mask mask;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bone_mask_init(&mask, NULL, 4U, 0.0f)));
    ASSERT_TRUE(rmj_bone_mask_set_by_name(&mask, sreg, sk, "missing", 1.0f) == RMJ_ERR_NOT_FOUND);
    ASSERT_TRUE(rmj_bone_mask_set_bone(&mask, 4U, 1.0f) == RMJ_ERR_INVALID_ARG);
    ASSERT_TRUE(rmj_bone_mask_set_bone(&mask, 0U, NAN) == RMJ_ERR_INVALID_ARG);

    /* Mask branch_a including root -> bone 1 & bone 0 = 1.0, bone 2 & bone 3 = 0.0 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_bone_mask_set_branch_by_name(&mask, sreg, sk, "branch_a", 1.0f, true)));
    ASSERT_TRUE(rmj_approx_eqf(mask.weights[0], 1.0f, 1e-6f));
    ASSERT_TRUE(rmj_approx_eqf(mask.weights[1], 1.0f, 1e-6f));
    ASSERT_TRUE(rmj_approx_eqf(mask.weights[2], 0.0f, 1e-6f));
    ASSERT_TRUE(rmj_approx_eqf(mask.weights[3], 0.0f, 1e-6f));

    /* Exclude root -> only descendant bone 0 changes */
    ASSERT_TRUE(rmj_result_is_ok(rmj_bone_mask_fill(&mask, 0.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bone_mask_set_branch_by_name(&mask, sreg, sk, "branch_a", 0.75f, false)));
    ASSERT_TRUE(rmj_approx_eqf(mask.weights[0], 0.75f, 1e-6f));
    ASSERT_TRUE(rmj_approx_eqf(mask.weights[1], 0.0f, 1e-6f));

    rmj_bone_mask_destroy(&mask);
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_destroy(sreg, sk)));
    return 0;
}

static int test_override_additive_and_masked_sample(rmj_skeleton_registry* sreg,
                                                    rmj_anim_clip_registry* creg) {
    rmj_bone_desc bones[2];
    memset(bones, 0, sizeof(bones));
    bones[0].name = "b0"; bones[0].parent_index = RMJ_BONE_NO_PARENT; bones[0].local_bind_pose = rmj_transform_id();
    bones[1].name = "b1"; bones[1].parent_index = 0U;                 bones[1].local_bind_pose = rmj_transform_id();
    rmj_skeleton_desc sd = RMJ_DESC_INIT(rmj_skeleton_desc);
    sd.bones = bones; sd.bone_count = 2U;
    rmj_skeleton_h sk = RMJ_SKELETON_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(sreg, &sd, &sk)));

    /* Partial clip sampling: channel updates both bones, mask enables only bone 1 */
    rmj_vec3_key p0[1] = { { 0.0f, { 9.0f, 0.0f, 0.0f } } };
    rmj_vec3_key p1[1] = { { 0.0f, { 0.0f, 5.0f, 0.0f } } };
    rmj_anim_channel_desc chs[2] = {
        { 0U, RMJ_ANIM_INTERP_LINEAR, p0, 1U, NULL, 0U, NULL, 0U, NULL, NULL, NULL, NULL, NULL, NULL },
        { 1U, RMJ_ANIM_INTERP_LINEAR, p1, 1U, NULL, 0U, NULL, 0U, NULL, NULL, NULL, NULL, NULL, NULL }
    };
    rmj_anim_clip_desc cd = RMJ_DESC_INIT(rmj_anim_clip_desc);
    cd.channels = chs; cd.channel_count = 2U;
    rmj_anim_clip_h clip = RMJ_ANIM_CLIP_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_create(creg, &cd, &clip)));

    rmj_bone_mask mask;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bone_mask_init(&mask, NULL, 2U, 0.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bone_mask_set_bone(&mask, 1U, 1.0f)));

    rmj_anim_pose base, ov, add_p, ref_p;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&base, NULL, 2U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&ov, NULL, 2U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&add_p, NULL, 2U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&ref_p, NULL, 2U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_reset_to_bind(&base, sreg, sk)));
    base.local_transforms[0].pos = rmj_v3(1.0f, 0.0f, 0.0f);
    base.local_transforms[0].rot = rmj_quat_from_axis_angle(rmj_v3(0.0f, 1.0f, 0.0f), RMJ_HALF_PI * 0.5f);

    /* Masked sample must touch ONLY bone 1, preserving bone 0.pos.x == 1.0 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_sample_masked(creg, clip, 0.0f, false, &mask, &base)));
    ASSERT_TRUE(rmj_approx_eqf(base.local_transforms[0].pos.x, 1.0f, 1e-6f));
    ASSERT_TRUE(rmj_approx_eqf(base.local_transforms[1].pos.y, 5.0f, 1e-6f));

    /* Layer validation: ADDITIVE without ref_pose rejected loudly */
    rmj_anim_layer_desc bad_add = { RMJ_ANIM_LAYER_ADDITIVE, &add_p, NULL, NULL, 1.0f };
    ASSERT_TRUE(rmj_anim_layer_apply(&base, &bad_add) == RMJ_ERR_INVALID_ARG);

    /* Ordered stack: OVERRIDE on bone 1 (w=0.5 -> y=7.5), then ADDITIVE delta (+2x, +45deg Y, 2x scale) on bone 0 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_reset_to_bind(&ov, sreg, sk)));
    ov.local_transforms[0].pos = rmj_v3(99.0f, 0.0f, 0.0f); /* masked out! */
    ov.local_transforms[1].pos = rmj_v3(0.0f, 10.0f, 0.0f);

    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_reset_to_bind(&ref_p, sreg, sk)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_copy(&add_p, &ref_p)));
    add_p.local_transforms[0].pos = rmj_v3(4.0f, 0.0f, 0.0f);
    add_p.local_transforms[0].rot = rmj_quat_from_axis_angle(rmj_v3(0.0f, 1.0f, 0.0f), RMJ_HALF_PI);
    add_p.local_transforms[0].scale = rmj_v3(3.0f, 1.0f, 1.0f);

    /* First verify identity additive (add_p == ref_p) leaves base untouched */
    rmj_anim_layer_desc id_add = { RMJ_ANIM_LAYER_ADDITIVE, &ref_p, &ref_p, NULL, 1.0f };
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_layer_apply(&base, &id_add)));
    ASSERT_TRUE(rmj_approx_eqf(base.local_transforms[0].pos.x, 1.0f, 1e-6f));

    rmj_bone_mask mask0;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bone_mask_init(&mask0, NULL, 2U, 0.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bone_mask_set_bone(&mask0, 0U, 1.0f)));
    rmj_anim_layer_desc stack[2] = {
        { RMJ_ANIM_LAYER_OVERRIDE, &ov,    NULL,   &mask,  0.5f },
        { RMJ_ANIM_LAYER_ADDITIVE, &add_p, &ref_p, &mask0, 0.5f }
    };
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_layer_stack_eval(&base, stack, 2U, sreg, sk, true, true)));
    /* Bone 1 overridden halfway 5.0 -> 10.0 = 7.5 */
    ASSERT_TRUE(rmj_approx_eqf(base.local_transforms[1].pos.y, 7.5f, 1e-5f));
    /* Bone 0 pos: 1.0 + 0.5*4.0 = 3.0; scale.x: 1.0 * lerp(1, 3, 0.5) = 2.0; rot: 45deg + 45deg = 90deg Y */
    ASSERT_TRUE(rmj_approx_eqf(base.local_transforms[0].pos.x, 3.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(base.local_transforms[0].scale.x, 2.0f, 1e-5f));
    rmj_vec3 fwd = rmj_quat_rotate_v3(base.local_transforms[0].rot, rmj_v3(0.0f, 0.0f, -1.0f));
    ASSERT_TRUE(rmj_approx_eqf(fwd.x, -1.0f, 1e-4f));
    ASSERT_TRUE(base.globals_valid && base.skin_valid);

    rmj_bone_mask_destroy(&mask0);
    rmj_bone_mask_destroy(&mask);
    rmj_anim_pose_destroy(&ref_p);
    rmj_anim_pose_destroy(&add_p);
    rmj_anim_pose_destroy(&ov);
    rmj_anim_pose_destroy(&base);
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_destroy(creg, clip)));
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

    ASSERT_TRUE(test_masks_and_out_of_order_branch(sreg) == 0);
    printf("[PASS] non-recursive bone masks & out-of-order subtree fills\n");
    ASSERT_TRUE(test_override_additive_and_masked_sample(sreg, creg) == 0);
    printf("[PASS] partial masked clip sampling, OVERRIDE & ADDITIVE layer stacking\n");

    rmj_anim_clip_registry_destroy(creg);
    rmj_skeleton_registry_destroy(sreg);

    rmj_u64 val_errs = rmj_memory_validation_errors();
    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    if (val_errs != 0ULL || leaks != 0ULL) {
        fprintf(stderr, "animation_layers.unit FAILED: val_errs=%llu leaks=%llu\n",
                (unsigned long long)val_errs, (unsigned long long)leaks);
        return 1;
    }
    printf("animation_layers.unit PASSED (0 leaks)\n");
    return 0;
}
