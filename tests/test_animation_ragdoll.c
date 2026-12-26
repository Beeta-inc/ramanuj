#include "ramanuj/anim_physics/ragdoll.h"
#include "ramanuj/core/log.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define LAYER_GROUND (1U << 1)
#define LAYER_RAGDOLL (1U << 2)

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

static rmj_transform mat4_pos_quat(rmj_mat4 m) {
    rmj_transform tr = rmj_transform_id();
    tr.pos = rmj_v3(m.m[12], m.m[13], m.m[14]);
    tr.rot = rmj_quat_norm(rmj_mat4_to_quat(m));
    return tr;
}

static int test_ragdoll_full_lifecycle(void) {
    rmj_skeleton_registry_desc srd = RMJ_DESC_INIT(rmj_skeleton_registry_desc);
    rmj_skeleton_registry* sreg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_registry_create(&srd, &sreg)));

    /* 4-bone generic hierarchy: 0=root (unbound), 1=hip, 2=chest, 3=limb */
    rmj_bone_desc bones[4];
    memset(bones, 0, sizeof(bones));
    bones[0].name = "origin";
    bones[0].parent_index = RMJ_BONE_NO_PARENT;
    bones[0].local_bind_pose = rmj_transform_id();

    bones[1].name = "hip";
    bones[1].parent_index = 0U;
    bones[1].local_bind_pose = (rmj_transform){ { 0.0f, 1.4f, 0.0f }, rmj_quat_id(), { 1, 1, 1 } };

    bones[2].name = "chest";
    bones[2].parent_index = 1U;
    bones[2].local_bind_pose = (rmj_transform){ { 0.0f, 0.6f, 0.0f }, rmj_quat_id(), { 1, 1, 1 } };

    bones[3].name = "limb";
    bones[3].parent_index = 2U;
    bones[3].local_bind_pose = (rmj_transform){ { 0.4f, 0.1f, 0.0f }, rmj_quat_id(), { 1, 1, 1 } };

    rmj_skeleton_desc sd = RMJ_DESC_INIT(rmj_skeleton_desc);
    sd.name = "test_ragdoll_rig";
    sd.bones = bones;
    sd.bone_count = 4U;
    rmj_skeleton_h skel = RMJ_SKELETON_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(sreg, &sd, &skel)));

    rmj_physics_world_desc pwd = RMJ_DESC_INIT(rmj_physics_world_desc);
    pwd.gravity = rmj_v3(0.0f, -9.81f, 0.0f);
    pwd.solver_iterations = 12U;
    rmj_physics_world* pw = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&pwd, &pw)));

    /* Ground plane on LAYER_GROUND */
    rmj_phys_body_desc gdesc = RMJ_DESC_INIT(rmj_phys_body_desc);
    gdesc.type = RMJ_PHYS_BODY_STATIC;
    gdesc.shape.type = RMJ_PHYS_SHAPE_PLANE;
    gdesc.shape.leaf.data.plane.normal = rmj_v3(0.0f, 1.0f, 0.0f);
    gdesc.shape.leaf.data.plane.distance = 0.0f;
    gdesc.friction = 0.8f;
    gdesc.layer = LAYER_GROUND;
    gdesc.mask = RMJ_PHYS_LAYER_ALL;
    rmj_phys_body_h ground = RMJ_PHYS_BODY_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(pw, &gdesc, &ground)));

    /* Create rigid bodies as KINEMATIC initially with authored masses preserved in base_mass */
    rmj_phys_body_h bodies[3] = { RMJ_PHYS_BODY_INVALID, RMJ_PHYS_BODY_INVALID, RMJ_PHYS_BODY_INVALID };
    rmj_vec3 init_pos[3] = { { 0.0f, 1.4f, 0.0f }, { 0.0f, 2.0f, 0.0f }, { 0.55f, 2.1f, 0.0f } };
    rmj_f32  init_mass[3] = { 12.0f, 10.0f, 3.0f };
    rmj_vec3 box_half[3] = { { 0.2f, 0.2f, 0.15f }, { 0.22f, 0.28f, 0.15f }, { 0.2f, 0.08f, 0.08f } };
    for (rmj_u32 i = 0U; i < 3U; ++i) {
        rmj_phys_body_desc bd = RMJ_DESC_INIT(rmj_phys_body_desc);
        bd.type = RMJ_PHYS_BODY_KINEMATIC;
        bd.shape.type = RMJ_PHYS_SHAPE_BOX;
        bd.shape.leaf.data.box.half_extents = box_half[i];
        bd.position = init_pos[i];
        bd.rotation = rmj_quat_id();
        bd.mass = init_mass[i];
        bd.friction = 0.6f;
        bd.restitution = 0.05f;
        bd.linear_damping = 0.1f;
        bd.angular_damping = 0.2f;
        bd.layer = LAYER_RAGDOLL;
        bd.mask = LAYER_GROUND;
        bd.allow_sleep = true;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(pw, &bd, &bodies[i])));
    }

    /* CONE_TWIST hip -> chest, HINGE chest -> limb */
    rmj_phys_joint_desc j0 = RMJ_DESC_INIT(rmj_phys_joint_desc);
    j0.type = RMJ_PHYS_JOINT_CONE_TWIST;
    j0.body_a = bodies[0];
    j0.body_b = bodies[1];
    j0.local_anchor_a = rmj_v3(0.0f, 0.3f, 0.0f);
    j0.local_anchor_b = rmj_v3(0.0f, -0.3f, 0.0f);
    j0.local_axis_a = rmj_v3(0.0f, 1.0f, 0.0f);
    j0.enable_limits = true;
    j0.swing_limit_rad = 40.0f * RMJ_DEG2RAD;
    j0.twist_limit_rad = 25.0f * RMJ_DEG2RAD;
    j0.stiffness = 0.4f;
    rmj_phys_joint_h joint_spine = RMJ_PHYS_JOINT_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(pw, &j0, &joint_spine)));

    rmj_phys_joint_desc j1 = RMJ_DESC_INIT(rmj_phys_joint_desc);
    j1.type = RMJ_PHYS_JOINT_HINGE;
    j1.body_a = bodies[1];
    j1.body_b = bodies[2];
    j1.local_anchor_a = rmj_v3(0.4f, 0.1f, 0.0f);
    j1.local_anchor_b = rmj_v3(-0.15f, 0.0f, 0.0f);
    j1.local_axis_a = rmj_v3(0.0f, 0.0f, 1.0f);
    j1.enable_limits = true;
    j1.min_angle_rad = -80.0f * RMJ_DEG2RAD;
    j1.max_angle_rad = 45.0f * RMJ_DEG2RAD;
    j1.stiffness = 0.4f;
    rmj_phys_joint_h joint_arm = RMJ_PHYS_JOINT_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(pw, &j1, &joint_arm)));

    rmj_ragdoll_bone_binding binds[3];
    memset(binds, 0, sizeof(binds));
    binds[0].bone_index = 1U; binds[0].body = bodies[0]; binds[0].body_offset = rmj_transform_id(); binds[0].weight = 1.0f; binds[0].is_root_body = true;
    binds[1].bone_index = 2U; binds[1].body = bodies[1]; binds[1].body_offset = rmj_transform_id(); binds[1].weight = 1.0f;
    /* Non-trivial rigid body_offset on limb bone! */
    binds[2].bone_index = 3U; binds[2].body = bodies[2];
    binds[2].body_offset = (rmj_transform){ { 0.15f, 0.0f, 0.0f }, rmj_quat_id(), { 1, 1, 1 } };
    binds[2].weight = 1.0f;

    /* Invalid create checks */
    rmj_ragdoll* bad_rd = NULL;
    rmj_ragdoll_bone_binding bad_binds[2] = { binds[0], binds[0] };
    rmj_ragdoll_desc rdd_bad = RMJ_DESC_INIT(rmj_ragdoll_desc);
    rdd_bad.skel_reg = sreg; rdd_bad.skeleton = skel; rdd_bad.phys_world = pw;
    rdd_bad.bindings = bad_binds; rdd_bad.binding_count = 2U;
    ASSERT_TRUE(rmj_ragdoll_create(&rdd_bad, &bad_rd) == RMJ_ERR_INVALID_ARG);
    bad_binds[1] = binds[1]; bad_binds[1].is_root_body = true;
    ASSERT_TRUE(rmj_ragdoll_create(&rdd_bad, &bad_rd) == RMJ_ERR_INVALID_ARG);
    bad_binds[1] = binds[1]; bad_binds[1].body = binds[0].body;
    ASSERT_TRUE(rmj_ragdoll_create(&rdd_bad, &bad_rd) == RMJ_ERR_INVALID_ARG);
    bad_binds[1] = binds[1]; bad_binds[1].weight = 1.5f;
    ASSERT_TRUE(rmj_ragdoll_create(&rdd_bad, &bad_rd) == RMJ_ERR_INVALID_ARG);

    /* Create valid ragdoll */
    rmj_ragdoll_desc rdd = RMJ_DESC_INIT(rmj_ragdoll_desc);
    rdd.skel_reg = sreg; rdd.skeleton = skel; rdd.phys_world = pw;
    rdd.bindings = binds; rdd.binding_count = 3U;
    rmj_ragdoll* rd = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_create(&rdd, &rd)));
    ASSERT_TRUE(rmj_ragdoll_get_mode(rd) == RMJ_RAGDOLL_ANIMATED);
    ASSERT_TRUE(rmj_ragdoll_get_binding_count(rd) == 3U);

    rmj_anim_pose pose;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&pose, NULL, 4U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_reset_to_bind(&pose, sreg, skel)));

    /* Animated mode: move character forward along +X over 2 frames to build real momentum */
    rmj_f32 dt = 1.0f / 60.0f;
    rmj_transform char_tr = rmj_transform_id();
    char_tr.rot = rmj_quat_from_axis_angle(rmj_v3(0.0f, 1.0f, 0.0f), 25.0f * RMJ_DEG2RAD);
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_sync_to_physics(rd, &char_tr, &pose, dt)));
    char_tr.pos.x += 4.0f * dt; /* 4.0 m/s along +X */
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_sync_to_physics(rd, &char_tr, &pose, dt)));

    rmj_phys_body_state st;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(pw, bodies[2], &st)));
    rmj_vec3 expect_limb_body = rmj_transform_point(char_tr, rmj_v3(0.55f, 2.1f, 0.0f));
    ASSERT_TRUE(rmj_v3_approx_eq(st.position, expect_limb_body, 1e-4f));
    ASSERT_TRUE(rmj_approx_eqf(st.linear_velocity.x, 4.0f, 1e-2f));
    rmj_phys_body_type bt = RMJ_PHYS_BODY_STATIC;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_type(pw, bodies[0], &bt)));
    ASSERT_TRUE(bt == RMJ_PHYS_BODY_KINEMATIC);

    /* Trigger full ragdoll with 1.0x momentum handoff */
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_trigger_ragdoll(rd, &char_tr, &pose, 0.0f, 1.0f)));
    ASSERT_TRUE(rmj_ragdoll_get_mode(rd) == RMJ_RAGDOLL_SIMULATED);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_type(pw, bodies[0], &bt)));
    ASSERT_TRUE(bt == RMJ_PHYS_BODY_DYNAMIC);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(pw, bodies[0], &st)));
    ASSERT_TRUE(rmj_approx_eqf(st.linear_velocity.x, 4.0f, 1e-2f));

    /* sync_to_physics must NOT overwrite active dynamic bodies */
    rmj_transform fake_far = char_tr;
    fake_far.pos = rmj_v3(999.0f, 999.0f, 999.0f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_sync_to_physics(rd, &fake_far, &pose, dt)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(pw, bodies[0], &st)));
    ASSERT_TRUE(st.position.x < 10.0f);

    /* Step physics so ragdoll falls forward and lands on ground plane */
    for (int s = 0; s < 120; ++s) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(pw, dt)));
    }
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(pw, bodies[0], &st)));
    ASSERT_TRUE(st.position.y < 1.0f && st.position.y >= 0.0f);
    ASSERT_TRUE(st.position.x > 0.5f); /* Carried forward momentum! */

    /* Readback with root-body sync enabled */
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_sync_from_physics(rd, dt, &char_tr, true, &pose)));
    ASSERT_TRUE(rmj_v3_approx_eq(char_tr.pos, st.position, 1e-4f));

    /* Verify char_tr * global[bone] * body_offset == physics body pose for ALL 3 bones */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_eval(&pose, sreg, skel, false)));
    rmj_mat4 char_m = rmj_transform_to_mat4(char_tr);
    rmj_transform landed_bone_world[4];
    for (rmj_u32 b = 0U; b < 4U; ++b) {
        landed_bone_world[b] = mat4_pos_quat(rmj_mat4_mul(char_m, pose.global_matrices[b]));
    }
    for (rmj_u32 i = 0U; i < 3U; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(pw, bodies[i], &st)));
        rmj_transform check_body = rmj_transform_mul(landed_bone_world[binds[i].bone_index], binds[i].body_offset);
        ASSERT_TRUE(rmj_v3_approx_eq(check_body.pos, st.position, 1e-3f));
        ASSERT_TRUE(fabsf(rmj_quat_dot(check_body.rot, st.rotation)) > 0.999f);
    }

    /* Smooth ground-snapped recovery! */
    rmj_anim_pose standing_pose;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&standing_pose, NULL, 4U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_reset_to_bind(&standing_pose, sreg, skel)));

    rmj_ragdoll_recover_desc rcfg;
    memset(&rcfg, 0, sizeof(rcfg));
    rcfg.blend_duration = 0.4f;
    rcfg.align_root_to_phys = true;
    rcfg.raycast_ground = true;
    rcfg.ground_layer_mask = LAYER_GROUND;
    rcfg.up_axis = rmj_v3(0.0f, 1.0f, 0.0f);
    rcfg.forward_axis_local = rmj_v3(0.0f, 0.0f, -1.0f);
    rcfg.ray_up_offset = 1.0f;
    rcfg.ray_max_dist = 4.0f;
    rcfg.foot_height_offset = 0.0f;

    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_recover(rd, &rcfg, &char_tr, &pose)));
    ASSERT_TRUE(rmj_ragdoll_get_mode(rd) == RMJ_RAGDOLL_RECOVERING);
    ASSERT_TRUE(rmj_approx_eqf(char_tr.pos.y, 0.0f, 1e-3f)); /* Ground-snapped! */
    rmj_vec3 up_check = rmj_quat_rotate_v3(char_tr.rot, rmj_v3(0.0f, 1.0f, 0.0f));
    ASSERT_TRUE(rmj_v3_approx_eq(up_check, rmj_v3(0.0f, 1.0f, 0.0f), 1e-3f)); /* Upright! */
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_type(pw, bodies[0], &bt)));
    ASSERT_TRUE(bt == RMJ_PHYS_BODY_KINEMATIC);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(pw, bodies[0], &st)));
    ASSERT_TRUE(rmj_v3_approx_eq(st.linear_velocity, rmj_v3(0.0f, 0.0f, 0.0f), 1e-6f));
    ASSERT_TRUE(rmj_v3_approx_eq(st.angular_velocity, rmj_v3(0.0f, 0.0f, 0.0f), 1e-6f));

    /* Recovery frame 0 (dt=0, alpha=0): ZERO single-frame world pop! */
    rmj_anim_pose rec_pose;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&rec_pose, NULL, 4U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_copy(&rec_pose, &standing_pose)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_sync_from_physics(rd, 0.0f, &char_tr, false, &rec_pose)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_eval(&rec_pose, sreg, skel, false)));
    rmj_mat4 rec_char_m = rmj_transform_to_mat4(char_tr);
    for (rmj_u32 i = 0U; i < 3U; ++i) {
        rmj_transform bw = mat4_pos_quat(rmj_mat4_mul(rec_char_m, rec_pose.global_matrices[binds[i].bone_index]));
        ASSERT_TRUE(rmj_v3_approx_eq(bw.pos, landed_bone_world[binds[i].bone_index].pos, 1e-3f));
    }

    /* Advance halfway (dt=0.2, smoothstep=0.5) */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_copy(&rec_pose, &standing_pose)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_sync_from_physics(rd, 0.2f, &char_tr, false, &rec_pose)));
    ASSERT_TRUE(rmj_approx_eqf(rmj_ragdoll_get_blend_alpha(rd), 0.5f, 1e-3f));

    /* Advance to completion */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_copy(&rec_pose, &standing_pose)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_sync_from_physics(rd, 0.25f, &char_tr, false, &rec_pose)));
    ASSERT_TRUE(rmj_ragdoll_get_mode(rd) == RMJ_RAGDOLL_ANIMATED);
    ASSERT_TRUE(rmj_v3_approx_eq(rec_pose.local_transforms[1].pos, standing_pose.local_transforms[1].pos, 1e-4f));

    /* Partial physical animation: sync pose first while kinematic, then make arm DYNAMIC */
    char_tr = (rmj_transform){ { 0.0f, 0.5f, 0.0f }, rmj_quat_id(), { 1, 1, 1 } };
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_sync_to_physics(rd, &char_tr, &standing_pose, 0.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_set_bone_weight(rd, 1U, 0.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_set_bone_weight(rd, 2U, 0.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_set_bone_weight(rd, 3U, 1.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_set_partial_mode(rd)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_type(pw, bodies[1], &bt)));
    ASSERT_TRUE(bt == RMJ_PHYS_BODY_KINEMATIC);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_type(pw, bodies[2], &bt)));
    ASSERT_TRUE(bt == RMJ_PHYS_BODY_DYNAMIC);

    /* Ensure limb hangs/drops under gravity while chest stays anchored at y=2.5 */
    for (int s = 0; s < 60; ++s) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_sync_to_physics(rd, &char_tr, &standing_pose, dt)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(pw, dt)));
    }
    rmj_phys_body_state chest_st, limb_st;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(pw, bodies[1], &chest_st)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(pw, bodies[2], &limb_st)));
    ASSERT_TRUE(rmj_approx_eqf(chest_st.position.y, 2.5f, 1e-4f));
    ASSERT_TRUE(limb_st.position.y < 2.5f); /* Limb dropped under gravity around hinge! */

    /* Partial sync_from_physics keeps hip/chest intact and moves only limb bone */
    rmj_anim_pose partial_pose;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&partial_pose, NULL, 4U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_copy(&partial_pose, &standing_pose)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_sync_from_physics(rd, dt, &char_tr, false, &partial_pose)));
    ASSERT_TRUE(rmj_v3_approx_eq(partial_pose.local_transforms[1].pos, standing_pose.local_transforms[1].pos, 1e-5f));
    ASSERT_TRUE(rmj_v3_approx_eq(partial_pose.local_transforms[2].pos, standing_pose.local_transforms[2].pos, 1e-5f));
    ASSERT_TRUE(fabsf(rmj_quat_dot(partial_pose.local_transforms[3].rot, standing_pose.local_transforms[3].rot)) < 0.999f);

    /* Lowering weight to 0 in PARTIAL immediately switches body back to KINEMATIC */
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_set_bone_weight(rd, 3U, 0.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_type(pw, bodies[2], &bt)));
    ASSERT_TRUE(bt == RMJ_PHYS_BODY_KINEMATIC);

    /* Exercise BLENDING_TO_RAGDOLL mode (blend_in_sec = 0.2s) */
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_set_bone_weight(rd, 1U, 1.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_set_bone_weight(rd, 2U, 1.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_set_bone_weight(rd, 3U, 1.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_trigger_ragdoll(rd, &char_tr, &standing_pose, 0.2f, 0.0f)));
    ASSERT_TRUE(rmj_ragdoll_get_mode(rd) == RMJ_RAGDOLL_BLENDING_TO_RAGDOLL);
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_sync_from_physics(rd, 0.1f, &char_tr, false, &partial_pose)));
    ASSERT_TRUE(rmj_approx_eqf(rmj_ragdoll_get_blend_alpha(rd), 0.5f, 1e-3f));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_sync_from_physics(rd, 0.15f, &char_tr, false, &partial_pose)));
    ASSERT_TRUE(rmj_ragdoll_get_mode(rd) == RMJ_RAGDOLL_SIMULATED);

    /* PD spring-torque drive pulls hip body smoothly upward toward target pose without overwriting state */
    rmj_phys_body_state before_pd, after_pd;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(pw, bodies[0], &before_pd)));
    rmj_transform target_tr = char_tr;
    target_tr.pos.y += 1.0f;
    rmj_ragdoll_pd_config pd = { 500.0f, 40.0f, 120.0f, 15.0f, 2000.0f, 500.0f };
    for (int s = 0; s < 15; ++s) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_apply_pd_drive(rd, &target_tr, &standing_pose, &pd)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(pw, dt)));
    }
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(pw, bodies[0], &after_pd)));
    ASSERT_TRUE(after_pd.position.y > before_pd.position.y + 0.05f);

    /* Multi-body raycast ignore list skips ALL ragdoll bones even when sharing the same layer */
    rmj_phys_ray_hit rhit;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_raycast_ignore_list(
        pw, rmj_v3(after_pd.position.x, 5.0f, after_pd.position.z), rmj_v3(0.0f, -1.0f, 0.0f),
        10.0f, LAYER_RAGDOLL | LAYER_GROUND, bodies, 3U, &rhit)));
    ASSERT_TRUE(rhit.hit && rmj_handle_eq(rhit.body.handle, ground.handle));
    rmj_anim_pose_destroy(&partial_pose);

    /* Stale handle rejection: destroy body[2], verify atomic RMJ_ERR_STALE_HANDLE */
    rmj_anim_pose guard_pose;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&guard_pose, NULL, 4U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_copy(&guard_pose, &standing_pose)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_destroy(pw, bodies[2])));
    ASSERT_TRUE(rmj_ragdoll_sync_from_physics(rd, dt, &char_tr, false, &guard_pose) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(rmj_ragdoll_sync_to_physics(rd, &char_tr, &guard_pose, dt) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(rmj_ragdoll_trigger_ragdoll(rd, &char_tr, &guard_pose, 0.1f, 1.0f) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(rmj_ragdoll_recover(rd, NULL, &char_tr, &guard_pose) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(rmj_ragdoll_set_bone_weight(rd, 3U, 0.0f) == RMJ_ERR_STALE_HANDLE);

    /* Stale skeleton rejection */
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_destroy(sreg, skel)));
    ASSERT_TRUE(rmj_ragdoll_sync_from_physics(rd, dt, &char_tr, false, &guard_pose) == RMJ_ERR_STALE_HANDLE);

    rmj_anim_pose_destroy(&guard_pose);
    rmj_anim_pose_destroy(&rec_pose);
    rmj_anim_pose_destroy(&standing_pose);
    rmj_anim_pose_destroy(&pose);
    rmj_ragdoll_destroy(rd);
    (void)joint_spine; (void)joint_arm; (void)ground;
    rmj_physics_destroy(pw);
    rmj_skeleton_registry_destroy(sreg);
    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_log_init()));
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));
    ASSERT_TRUE(test_ragdoll_full_lifecycle() == 0);
    printf("[PASS] ragdoll lifecycle (kinematic sync, momentum handoff, physics settle, root sync, ground-snapped recovery, partial weights, stale handles)\n");

    rmj_u64 val_errs = rmj_memory_validation_errors();
    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    if (val_errs != 0ULL || leaks != 0ULL) {
        fprintf(stderr, "animation_ragdoll.unit FAILED: val_errs=%llu leaks=%llu\n",
                (unsigned long long)val_errs, (unsigned long long)leaks);
        return 1;
    }
    printf("animation_ragdoll.unit PASSED (0 leaks)\n");
    return 0;
}
