#include "ramanuj/animation/animation_clip.h"
#include "ramanuj/animation/animation_instance.h"
#include "ramanuj/assets/gltf_import.h"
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

static void write_u32_le(rmj_u8* dst, rmj_u32 v) {
    dst[0] = (rmj_u8)(v & 0xFFU);
    dst[1] = (rmj_u8)((v >> 8U) & 0xFFU);
    dst[2] = (rmj_u8)((v >> 16U) & 0xFFU);
    dst[3] = (rmj_u8)((v >> 24U) & 0xFFU);
}

static void write_f32_le(rmj_u8* dst, rmj_f32 v) {
    rmj_u32 u = 0U;
    memcpy(&u, &v, sizeof(u));
    write_u32_le(dst, u);
}

static rmj_usize build_glb(const char* json, const rmj_u8* bin, rmj_usize bin_len,
                           rmj_u8* out_glb, rmj_usize out_cap) {
    rmj_usize jlen = strlen(json);
    rmj_usize jpad = RMJ_ALIGN_UP(jlen, 4U);
    rmj_usize bpad = RMJ_ALIGN_UP(bin_len, 4U);
    rmj_usize total = 12U + 8U + jpad + 8U + bpad;
    if (total > out_cap) return 0U;
    memset(out_glb, 0, total);
    write_u32_le(out_glb + 0U, 0x46546C67U);
    write_u32_le(out_glb + 4U, 2U);
    write_u32_le(out_glb + 8U, (rmj_u32)total);
    write_u32_le(out_glb + 12U, (rmj_u32)jpad);
    write_u32_le(out_glb + 16U, 0x4E4F534AU);
    memcpy(out_glb + 20U, json, jlen);
    for (rmj_usize i = jlen; i < jpad; ++i) out_glb[20U + i] = ' ';
    rmj_usize boff = 20U + jpad;
    write_u32_le(out_glb + boff, (rmj_u32)bpad);
    write_u32_le(out_glb + boff + 4U, 0x004E4942U);
    if (bin && bin_len > 0U) memcpy(out_glb + boff + 8U, bin, bin_len);
    return total;
}

static int test_clip_validation_and_handles(void) {
    rmj_anim_clip_registry_desc rdesc = RMJ_DESC_INIT(rmj_anim_clip_registry_desc);
    rdesc.max_clips = 8U;
    rmj_anim_clip_registry* reg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_registry_create(&rdesc, &reg)));

    /* Non-monotonic timestamps rejected */
    rmj_vec3_key bad_order[2] = {
        { 1.0f, { 0.0f, 0.0f, 0.0f } },
        { 0.5f, { 1.0f, 0.0f, 0.0f } }
    };
    rmj_anim_channel_desc ch = { 0U, RMJ_ANIM_INTERP_LINEAR, bad_order, 2U, NULL, 0U, NULL, 0U, NULL, NULL, NULL, NULL, NULL, NULL };
    rmj_anim_clip_desc cd = RMJ_DESC_INIT(rmj_anim_clip_desc);
    cd.name = "bad_order";
    cd.channels = &ch;
    cd.channel_count = 1U;
    rmj_anim_clip_h h = RMJ_ANIM_CLIP_H_INVALID;
    ASSERT_TRUE(rmj_anim_clip_create(reg, &cd, &h) == RMJ_ERR_INVALID_ARG);

    /* Negative timestamp rejected */
    rmj_vec3_key neg_t[1] = { { -0.1f, { 0.0f, 0.0f, 0.0f } } };
    ch.pos_keys = neg_t;
    ch.pos_count = 1U;
    ASSERT_TRUE(rmj_anim_clip_create(reg, &cd, &h) == RMJ_ERR_INVALID_ARG);

    /* NaN value rejected */
    rmj_vec3_key nan_v[1] = { { 0.0f, { NAN, 0.0f, 0.0f } } };
    ch.pos_keys = nan_v;
    ASSERT_TRUE(rmj_anim_clip_create(reg, &cd, &h) == RMJ_ERR_INVALID_ARG);

    /* Zero quaternion rejected */
    rmj_quat_key zero_q[1] = { { 0.0f, { 0.0f, 0.0f, 0.0f, 0.0f } } };
    ch.pos_keys = NULL;
    ch.pos_count = 0U;
    ch.rot_keys = zero_q;
    ch.rot_count = 1U;
    ASSERT_TRUE(rmj_anim_clip_create(reg, &cd, &h) == RMJ_ERR_INVALID_ARG);

    /* Duration shorter than max key timestamp rejected */
    rmj_vec3_key ok_pos[2] = {
        { 0.0f, { 0.0f, 0.0f, 0.0f } },
        { 2.0f, { 2.0f, 0.0f, 0.0f } }
    };
    ch.rot_keys = NULL;
    ch.rot_count = 0U;
    ch.pos_keys = ok_pos;
    ch.pos_count = 2U;
    cd.duration = 1.0f;
    ASSERT_TRUE(rmj_anim_clip_create(reg, &cd, &h) == RMJ_ERR_INVALID_ARG);

    /* Invalid interpolation enum rejected */
    cd.duration = 0.0f;
    ch.interp = (rmj_anim_interp)99;
    ASSERT_TRUE(rmj_anim_clip_create(reg, &cd, &h) == RMJ_ERR_INVALID_ARG);

    /* Valid creation, destroy, recreation & stale handle rejection */
    ch.interp = RMJ_ANIM_INTERP_LINEAR;
    cd.name = "walk_cycle";
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_create(reg, &cd, &h)));
    ASSERT_TRUE(rmj_anim_clip_is_valid(reg, h));
    ASSERT_TRUE(strcmp(rmj_anim_clip_get_name(reg, h), "walk_cycle") == 0);
    ASSERT_TRUE(rmj_approx_eqf(rmj_anim_clip_get_duration(reg, h), 2.0f, 1e-6f));
    ASSERT_TRUE(rmj_anim_clip_get_channel_count(reg, h) == 1U);

    rmj_anim_clip_h old_h = h;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_destroy(reg, old_h)));
    ASSERT_TRUE(!rmj_anim_clip_is_valid(reg, old_h));
    ASSERT_TRUE(rmj_anim_clip_destroy(reg, old_h) == RMJ_ERR_STALE_HANDLE);

    rmj_anim_clip_h h2 = RMJ_ANIM_CLIP_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_create(reg, &cd, &h2)));
    ASSERT_TRUE(rmj_anim_clip_is_valid(reg, h2));
    ASSERT_TRUE(!rmj_anim_clip_is_valid(reg, old_h));

    rmj_anim_clip_registry_destroy(reg);
    return 0;
}

static int test_sampling_linear_step_slerp_and_missing(void) {
    rmj_skeleton_registry_desc srdesc = RMJ_DESC_INIT(rmj_skeleton_registry_desc);
    rmj_skeleton_registry* sreg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_registry_create(&srdesc, &sreg)));

    rmj_bone_desc bones[3];
    memset(bones, 0, sizeof(bones));
    bones[0].name = "root";
    bones[0].parent_index = RMJ_BONE_NO_PARENT;
    bones[0].local_bind_pose = rmj_transform_id();
    bones[1].name = "torso";
    bones[1].parent_index = 0U;
    bones[1].local_bind_pose = (rmj_transform){ { 0.0f, 1.0f, 0.0f }, rmj_quat_id(), { 1.0f, 1.0f, 1.0f } };
    bones[2].name = "untouched";
    bones[2].parent_index = 1U;
    bones[2].local_bind_pose = (rmj_transform){ { 0.5f, 2.0f, -0.25f }, rmj_quat_id(), { 2.0f, 2.0f, 2.0f } };

    rmj_skeleton_desc sd = RMJ_DESC_INIT(rmj_skeleton_desc);
    sd.name = "sampler_rig";
    sd.bones = bones;
    sd.bone_count = 3U;
    rmj_skeleton_h skel = RMJ_SKELETON_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(sreg, &sd, &skel)));

    rmj_anim_clip_registry_desc rdesc = RMJ_DESC_INIT(rmj_anim_clip_registry_desc);
    rmj_anim_clip_registry* creg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_registry_create(&rdesc, &creg)));

    /* Unnormalized quaternion inputs + antipodal shortest-arc SLERP */
    rmj_vec3_key pkeys[2] = {
        { 0.0f, { 0.0f, 0.0f, 0.0f } },
        { 1.0f, { 4.0f, 0.0f, 0.0f } }
    };
    rmj_quat q0 = rmj_quat_from_axis_angle(rmj_v3(0.0f, 1.0f, 0.0f), 0.0f);
    rmj_quat q1 = rmj_quat_from_axis_angle(rmj_v3(0.0f, 1.0f, 0.0f), RMJ_HALF_PI);
    /* Negate q1 to force shortest-arc branch & scale by 3 to verify ingest normalization */
    rmj_quat_key rkeys[2] = {
        { 0.0f, { q0.x * 2.0f, q0.y * 2.0f, q0.z * 2.0f, q0.w * 2.0f } },
        { 1.0f, { -q1.x * 3.0f, -q1.y * 3.0f, -q1.z * 3.0f, -q1.w * 3.0f } }
    };
    rmj_vec3_key step_skeys[2] = {
        { 0.0f, { 1.0f, 1.0f, 1.0f } },
        { 1.0f, { 3.0f, 3.0f, 3.0f } }
    };
    rmj_anim_channel_desc chs[2] = {
        { 0U, RMJ_ANIM_INTERP_LINEAR, pkeys, 2U, rkeys, 2U, NULL, 0U, NULL, NULL, NULL, NULL, NULL, NULL },
        { 1U, RMJ_ANIM_INTERP_STEP, NULL, 0U, NULL, 0U, step_skeys, 2U, NULL, NULL, NULL, NULL, NULL, NULL }
    };
    rmj_anim_clip_desc cd = RMJ_DESC_INIT(rmj_anim_clip_desc);
    cd.name = "test_clip";
    cd.channels = chs;
    cd.channel_count = 2U;
    rmj_anim_clip_h clip = RMJ_ANIM_CLIP_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_create(creg, &cd, &clip)));

    rmj_anim_pose pose;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&pose, NULL, 3U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_reset_to_bind(&pose, sreg, skel)));

    /* Midpoint sampling: LINEAR pos=2.0, shortest-arc rot=45 deg, STEP scale holds 1.0, bone 2 untouched */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_sample(creg, clip, 0.5f, false, &pose)));
    ASSERT_TRUE(rmj_approx_eqf(pose.local_transforms[0].pos.x, 2.0f, 1e-5f));
    rmj_vec3 fwd = rmj_quat_rotate_v3(pose.local_transforms[0].rot, rmj_v3(0.0f, 0.0f, -1.0f));
    ASSERT_TRUE(rmj_approx_eqf(rmj_quat_dot(pose.local_transforms[0].rot, pose.local_transforms[0].rot), 1.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(fwd.x, -sinf(RMJ_HALF_PI * 0.5f), 1e-4f));
    ASSERT_TRUE(rmj_approx_eqf(pose.local_transforms[1].scale.x, 1.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(pose.local_transforms[1].pos.y, 1.0f, 1e-5f)); /* unchannelled pos kept */
    ASSERT_TRUE(rmj_approx_eqf(pose.local_transforms[2].pos.x, 0.5f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(pose.local_transforms[2].scale.z, 2.0f, 1e-5f));

    /* Looping wrap + normalized time + negative loop wrap near zero */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_sample(creg, clip, 2.25f, true, &pose)));
    ASSERT_TRUE(rmj_approx_eqf(pose.local_transforms[0].pos.x, 1.0f, 1e-5f));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_sample(creg, clip, -0.25f, true, &pose)));
    ASSERT_TRUE(rmj_approx_eqf(pose.local_transforms[0].pos.x, 3.0f, 1e-5f));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_sample(creg, clip, -1e-9f, true, &pose)));
    ASSERT_TRUE(rmj_approx_eqf(pose.local_transforms[0].pos.x, 0.0f, 1e-5f));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_sample_normalized(creg, clip, 0.75f, &pose)));
    ASSERT_TRUE(rmj_approx_eqf(pose.local_transforms[0].pos.x, 3.0f, 1e-5f));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_sample_normalized(creg, clip, 1.5f, &pose)));
    ASSERT_TRUE(rmj_approx_eqf(pose.local_transforms[0].pos.x, 4.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(pose.local_transforms[1].scale.x, 3.0f, 1e-5f));

    /* Stale handle rejected on sample */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_destroy(creg, clip)));
    ASSERT_TRUE(rmj_anim_clip_sample(creg, clip, 0.25f, false, &pose) == RMJ_ERR_STALE_HANDLE);

    rmj_anim_pose_destroy(&pose);
    rmj_anim_clip_registry_destroy(creg);
    rmj_skeleton_registry_destroy(sreg);
    return 0;
}

typedef struct eval_job_ctx {
    rmj_anim_instance** instances;
    rmj_u32             count;
    rmj_f32             dt;
    rmj_u32             failures;
} eval_job_ctx;

static void eval_range_instances_job(rmj_u32 start, rmj_u32 end, void* user_data, rmj_u32 worker_index) {
    (void)worker_index;
    eval_job_ctx* ctx = (eval_job_ctx*)user_data;
    if (!ctx) return;
    for (rmj_u32 index = start; index < end && index < ctx->count; ++index) {
        rmj_anim_instance* inst = ctx->instances[index];
        if (!rmj_result_is_ok(rmj_anim_instance_advance(inst, ctx->dt)) ||
            !rmj_result_is_ok(rmj_anim_instance_evaluate(inst, true))) {
            __atomic_fetch_add(&ctx->failures, 1U, __ATOMIC_RELAXED);
        }
    }
}

static int test_instances_reverse_and_concurrent_eval(void) {
    rmj_skeleton_registry_desc srdesc = RMJ_DESC_INIT(rmj_skeleton_registry_desc);
    rmj_skeleton_registry* sreg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_registry_create(&srdesc, &sreg)));
    rmj_bone_desc bones[2];
    memset(bones, 0, sizeof(bones));
    bones[0].name = "hip";
    bones[0].parent_index = RMJ_BONE_NO_PARENT;
    bones[0].local_bind_pose = rmj_transform_id();
    bones[1].name = "knee";
    bones[1].parent_index = 0U;
    bones[1].local_bind_pose = (rmj_transform){ { 0.0f, -0.5f, 0.0f }, rmj_quat_id(), { 1.0f, 1.0f, 1.0f } };
    rmj_skeleton_desc sd = RMJ_DESC_INIT(rmj_skeleton_desc);
    sd.bones = bones;
    sd.bone_count = 2U;
    rmj_skeleton_h skel = RMJ_SKELETON_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(sreg, &sd, &skel)));

    rmj_anim_clip_registry_desc crdesc = RMJ_DESC_INIT(rmj_anim_clip_registry_desc);
    rmj_anim_clip_registry* creg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_registry_create(&crdesc, &creg)));
    rmj_vec3_key keys[2] = {
        { 0.0f, { 0.0f, 0.0f, 0.0f } },
        { 1.0f, { 10.0f, 0.0f, 0.0f } }
    };
    rmj_anim_channel_desc ch = { 0U, RMJ_ANIM_INTERP_LINEAR, keys, 2U, NULL, 0U, NULL, 0U, NULL, NULL, NULL, NULL, NULL, NULL };
    rmj_anim_clip_desc cd = RMJ_DESC_INIT(rmj_anim_clip_desc);
    cd.name = "stride";
    cd.channels = &ch;
    cd.channel_count = 1U;
    rmj_anim_clip_h clip = RMJ_ANIM_CLIP_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_create(creg, &cd, &clip)));

    /* Single instance lifecycle: play, pause, reverse, non-loop stop, prev_pose snapshot */
    rmj_anim_instance_desc idesc = RMJ_DESC_INIT(rmj_anim_instance_desc);
    idesc.skel_reg = sreg;
    idesc.skeleton = skel;
    idesc.clip_reg = creg;
    rmj_anim_instance* inst = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_create(&idesc, &inst)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_play(inst, clip, false, true)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_advance(inst, 0.2f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_evaluate(inst, true)));
    ASSERT_TRUE(rmj_approx_eqf(inst->current_pose.local_transforms[0].pos.x, 2.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(rmj_anim_instance_get_normalized_time(inst), 0.2f, 1e-5f));

    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_pause(inst, true)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_advance(inst, 0.5f)));
    ASSERT_TRUE(rmj_approx_eqf(inst->current_time, 0.2f, 1e-5f));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_pause(inst, false)));

    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_set_speed(inst, -2.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_advance(inst, 0.05f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_evaluate(inst, true)));
    ASSERT_TRUE(rmj_approx_eqf(inst->prev_pose.local_transforms[0].pos.x, 2.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(inst->current_pose.local_transforms[0].pos.x, 1.0f, 1e-5f));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_advance(inst, 0.5f)));
    ASSERT_TRUE(rmj_approx_eqf(inst->current_time, 0.0f, 1e-5f));
    ASSERT_TRUE(!inst->playing);

    /* Reverse looping wrap */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_play(inst, clip, true, true)));
    ASSERT_TRUE(rmj_approx_eqf(inst->current_time, 1.0f, 1e-5f));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_advance(inst, 0.6f))); /* 1.0 - 1.2 -> 0.8 */
    ASSERT_TRUE(rmj_approx_eqf(inst->current_time, 0.8f, 1e-5f));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_stop(inst)));
    ASSERT_TRUE(!inst->playing && rmj_approx_eqf(inst->current_time, 0.0f, 1e-6f));
    rmj_anim_instance_destroy(inst);

    /* 32 independent instances sharing one skeleton & clip evaluated concurrently via rmj_job_system */
    enum { INST_COUNT = 32 };
    rmj_anim_instance* group[INST_COUNT];
    for (rmj_u32 i = 0U; i < INST_COUNT; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_create(&idesc, &group[i])));
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_play(group[i], clip, true, true)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_set_speed(group[i], 0.5f + 0.05f * (rmj_f32)i)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_set_time(group[i], 0.02f * (rmj_f32)i)));
    }

    rmj_job_system_desc jdesc = RMJ_DESC_INIT(rmj_job_system_desc);
    jdesc.worker_count = 4U;
    rmj_job_system* js = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_system_create(&jdesc, &js)));

    eval_job_ctx jctx = { group, INST_COUNT, 0.25f, 0U };
    rmj_job_fence fence;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &fence)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_dispatch_range(js, INST_COUNT, 4U, eval_range_instances_job, &jctx,
                                                        RMJ_JOB_FENCE_INVALID, fence, false)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_wait(js, fence)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_release(js, fence)));
    ASSERT_TRUE(jctx.failures == 0U);
    rmj_job_system_destroy(js);

    for (rmj_u32 i = 0U; i < INST_COUNT; ++i) {
        rmj_f32 expected = fmodf(0.02f * (rmj_f32)i + 0.25f * (0.5f + 0.05f * (rmj_f32)i), 1.0f);
        ASSERT_TRUE(rmj_approx_eqf(group[i]->current_pose.local_transforms[0].pos.x, expected * 10.0f, 1e-4f));
        ASSERT_TRUE(group[i]->current_pose.globals_valid && group[i]->current_pose.skin_valid);
        ASSERT_TRUE(rmj_approx_eqf(group[i]->current_pose.global_matrices[1].m[12], expected * 10.0f, 1e-4f));
        ASSERT_TRUE(rmj_approx_eqf(group[i]->current_pose.global_matrices[1].m[13], -0.5f, 1e-4f));
    }

    /* Stale clip handle rejected without corrupting prev_pose / current_pose */
    rmj_f32 saved_x = group[0]->current_pose.local_transforms[0].pos.x;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_destroy(creg, clip)));
    ASSERT_TRUE(rmj_anim_instance_evaluate(group[0], true) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(rmj_approx_eqf(group[0]->current_pose.local_transforms[0].pos.x, saved_x, 1e-5f));

    for (rmj_u32 i = 0U; i < INST_COUNT; ++i) rmj_anim_instance_destroy(group[i]);
    rmj_anim_clip_registry_destroy(creg);
    rmj_skeleton_registry_destroy(sreg);
    return 0;
}

static int test_gltf_skin_and_animation_roundtrip(void) {
    /*
     * Meshless GLB with:
     *   node 0: "Armature" (non-joint root) -> child 1
     *   node 1: "pelvis" (joint 0, TRS pos=(0,1,0)) -> child 2
     *   node 2: "arm"    (joint 1, column-major matrix translate(1,0,0) + scale(1,1,1))
     *   skin 0: joints [1, 2], MAT4 inverseBindMatrices matching exact bind inverse
     *   anim 0: "wave" with channels listed BEFORE samplers (tests key-order independence):
     *           - LINEAR translation on node 1 (t=[0,1], (0,1,0)->(0,2,0))
     *           - LINEAR rotation on node 2 (t=[0,1], id->+90deg Z)
     *           - STEP   scale on node 2 (t=[0,1], (1,1,1)->(2,2,2))
     */
    const char* json =
        "{"
        "\"asset\":{\"version\":\"2.0\"},"
        "\"nodes\":["
        "{\"name\":\"Armature\",\"children\":[1]},"
        "{\"name\":\"pelvis\",\"translation\":[0,1,0],\"children\":[2]},"
        "{\"name\":\"arm\",\"matrix\":[1,0,0,0, 0,1,0,0, 0,0,1,0, 1,0,0,1]}"
        "],"
        "\"skins\":[{\"name\":\"hero_skin\",\"joints\":[1,2],\"inverseBindMatrices\":0}],"
        "\"bufferViews\":["
        "{\"buffer\":0,\"byteOffset\":0,\"byteLength\":128},"
        "{\"buffer\":0,\"byteOffset\":128,\"byteLength\":8},"
        "{\"buffer\":0,\"byteOffset\":136,\"byteLength\":24},"
        "{\"buffer\":0,\"byteOffset\":160,\"byteLength\":32},"
        "{\"buffer\":0,\"byteOffset\":192,\"byteLength\":24}"
        "],"
        "\"accessors\":["
        "{\"bufferView\":0,\"componentType\":5126,\"count\":2,\"type\":\"MAT4\"},"
        "{\"bufferView\":1,\"componentType\":5126,\"count\":2,\"type\":\"SCALAR\"},"
        "{\"bufferView\":2,\"componentType\":5126,\"count\":2,\"type\":\"VEC3\"},"
        "{\"bufferView\":3,\"componentType\":5126,\"count\":2,\"type\":\"VEC4\"},"
        "{\"bufferView\":4,\"componentType\":5126,\"count\":2,\"type\":\"VEC3\"}"
        "],"
        "\"animations\":[{"
        "\"name\":\"wave\","
        "\"channels\":["
        "{\"sampler\":0,\"target\":{\"node\":1,\"path\":\"translation\"}},"
        "{\"sampler\":1,\"target\":{\"node\":2,\"path\":\"rotation\"}},"
        "{\"sampler\":2,\"target\":{\"node\":2,\"path\":\"scale\"}}"
        "],"
        "\"samplers\":["
        "{\"input\":1,\"output\":2,\"interpolation\":\"LINEAR\"},"
        "{\"input\":1,\"output\":3,\"interpolation\":\"LINEAR\"},"
        "{\"input\":1,\"output\":4,\"interpolation\":\"STEP\"}"
        "]"
        "}]"
        "}";

    rmj_u8 bin[216];
    memset(bin, 0, sizeof(bin));
    /* IBMs: pelvis global=(0,1,0) -> inv=(0,-1,0); arm global=(1,1,0) -> inv=(-1,-1,0) */
    rmj_mat4 ibm0 = rmj_mat4_translate(rmj_v3(0.0f, -1.0f, 0.0f));
    rmj_mat4 ibm1 = rmj_mat4_translate(rmj_v3(-1.0f, -1.0f, 0.0f));
    for (int i = 0; i < 16; ++i) {
        write_f32_le(bin + 0U + (rmj_usize)i * 4U, ibm0.m[i]);
        write_f32_le(bin + 64U + (rmj_usize)i * 4U, ibm1.m[i]);
    }
    /* Times */
    write_f32_le(bin + 128U, 0.0f);
    write_f32_le(bin + 132U, 1.0f);
    /* Translations */
    write_f32_le(bin + 136U, 0.0f); write_f32_le(bin + 140U, 1.0f); write_f32_le(bin + 144U, 0.0f);
    write_f32_le(bin + 148U, 0.0f); write_f32_le(bin + 152U, 2.0f); write_f32_le(bin + 156U, 0.0f);
    /* Rotations */
    rmj_quat q0 = rmj_quat_id();
    rmj_quat q1 = rmj_quat_from_axis_angle(rmj_v3(0.0f, 0.0f, 1.0f), RMJ_HALF_PI);
    write_f32_le(bin + 160U, q0.x); write_f32_le(bin + 164U, q0.y); write_f32_le(bin + 168U, q0.z); write_f32_le(bin + 172U, q0.w);
    write_f32_le(bin + 176U, q1.x); write_f32_le(bin + 180U, q1.y); write_f32_le(bin + 184U, q1.z); write_f32_le(bin + 188U, q1.w);
    /* Scales */
    write_f32_le(bin + 192U, 1.0f); write_f32_le(bin + 196U, 1.0f); write_f32_le(bin + 200U, 1.0f);
    write_f32_le(bin + 204U, 2.0f); write_f32_le(bin + 208U, 2.0f); write_f32_le(bin + 212U, 2.0f);

    rmj_u8 glb[4096];
    rmj_usize glb_sz = build_glb(json, bin, sizeof(bin), glb, sizeof(glb));
    ASSERT_TRUE(glb_sz > 0U);

    rmj_gltf_import_result imp;
    ASSERT_TRUE(rmj_result_is_ok(rmj_gltf_import_glb_memory(glb, glb_sz, NULL, &imp)));
    ASSERT_TRUE(!imp.has_mesh);
    ASSERT_TRUE(imp.skin_count == 1U && imp.skins[0].joint_count == 2U);
    ASSERT_TRUE(strcmp(imp.skins[0].name, "hero_skin") == 0);
    ASSERT_TRUE(strcmp(imp.skins[0].joints[0].name, "pelvis") == 0);
    ASSERT_TRUE(imp.skins[0].joints[0].parent_index == RMJ_BONE_NO_PARENT);
    ASSERT_TRUE(strcmp(imp.skins[0].joints[1].name, "arm") == 0);
    ASSERT_TRUE(imp.skins[0].joints[1].parent_index == 0U);
    ASSERT_TRUE(rmj_approx_eqf(imp.skins[0].joints[1].local_bind_pose.pos.x, 1.0f, 1e-5f));
    ASSERT_TRUE(imp.skins[0].joints[0].has_inverse_bind && imp.skins[0].joints[1].has_inverse_bind);
    ASSERT_TRUE(imp.animation_count == 1U && strcmp(imp.animations[0].name, "wave") == 0);
    ASSERT_TRUE(imp.animations[0].channel_count == 3U);
    ASSERT_TRUE(rmj_approx_eqf(imp.animations[0].duration, 1.0f, 1e-5f));

    /* Feed straight into rmj_skeleton + rmj_anim_clip + rmj_anim_instance */
    rmj_skeleton_registry_desc srdesc = RMJ_DESC_INIT(rmj_skeleton_registry_desc);
    rmj_skeleton_registry* sreg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_registry_create(&srdesc, &sreg)));
    rmj_bone_desc bdescs[2];
    memset(bdescs, 0, sizeof(bdescs));
    for (rmj_u32 i = 0U; i < 2U; ++i) {
        bdescs[i].name = imp.skins[0].joints[i].name;
        bdescs[i].parent_index = imp.skins[0].joints[i].parent_index;
        bdescs[i].local_bind_pose = imp.skins[0].joints[i].local_bind_pose;
        bdescs[i].has_inverse_bind = imp.skins[0].joints[i].has_inverse_bind;
        bdescs[i].inverse_bind_matrix = imp.skins[0].joints[i].inverse_bind_matrix;
    }
    rmj_skeleton_desc sd = RMJ_DESC_INIT(rmj_skeleton_desc);
    sd.name = imp.skins[0].name;
    sd.bones = bdescs;
    sd.bone_count = 2U;
    rmj_skeleton_h skel = RMJ_SKELETON_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(sreg, &sd, &skel)));

    rmj_anim_clip_registry_desc crdesc = RMJ_DESC_INIT(rmj_anim_clip_registry_desc);
    rmj_anim_clip_registry* creg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_registry_create(&crdesc, &creg)));

    rmj_anim_channel_desc chs[3];
    memset(chs, 0, sizeof(chs));
    rmj_vec3_key pbuf[2];
    rmj_quat_key rbuf[2];
    rmj_vec3_key sbuf[2];
    for (rmj_u32 ci = 0U; ci < imp.animations[0].channel_count; ++ci) {
        const rmj_gltf_anim_channel_payload* gc = &imp.animations[0].channels[ci];
        ASSERT_TRUE(gc->target_joint != UINT32_MAX && gc->key_count == 2U);
        chs[ci].target_bone = gc->target_joint;
        chs[ci].interp = (gc->interp == RMJ_GLTF_ANIM_INTERP_STEP)
            ? RMJ_ANIM_INTERP_STEP : RMJ_ANIM_INTERP_LINEAR;
        if (gc->path == RMJ_GLTF_ANIM_PATH_TRANSLATION) {
            for (rmj_u32 k = 0U; k < 2U; ++k) {
                pbuf[k].time = gc->vec3_keys[k].time;
                pbuf[k].value = gc->vec3_keys[k].value;
            }
            chs[ci].pos_keys = pbuf;
            chs[ci].pos_count = 2U;
        } else if (gc->path == RMJ_GLTF_ANIM_PATH_ROTATION) {
            for (rmj_u32 k = 0U; k < 2U; ++k) {
                rbuf[k].time = gc->quat_keys[k].time;
                rbuf[k].value = gc->quat_keys[k].value;
            }
            chs[ci].rot_keys = rbuf;
            chs[ci].rot_count = 2U;
        } else {
            for (rmj_u32 k = 0U; k < 2U; ++k) {
                sbuf[k].time = gc->vec3_keys[k].time;
                sbuf[k].value = gc->vec3_keys[k].value;
            }
            chs[ci].scale_keys = sbuf;
            chs[ci].scale_count = 2U;
        }
    }
    rmj_anim_clip_desc cd = RMJ_DESC_INIT(rmj_anim_clip_desc);
    cd.name = imp.animations[0].name;
    cd.duration = imp.animations[0].duration;
    cd.channels = chs;
    cd.channel_count = 3U;
    rmj_anim_clip_h clip = RMJ_ANIM_CLIP_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_create(creg, &cd, &clip)));

    rmj_anim_instance_desc idesc = RMJ_DESC_INIT(rmj_anim_instance_desc);
    idesc.skel_reg = sreg;
    idesc.skeleton = skel;
    idesc.clip_reg = creg;
    rmj_anim_instance* inst = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_create(&idesc, &inst)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_play(inst, clip, false, true)));
    /* At t=0: skin matrices must equal identity! */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_evaluate(inst, true)));
    ASSERT_TRUE(rmj_approx_eqf(inst->current_pose.skin_matrices[0].m[13], 0.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(inst->current_pose.skin_matrices[1].m[12], 0.0f, 1e-5f));
    /* At t=0.5: pelvis at y=1.5, arm local pos=(1,0,0), STEP scale still 1.0 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_set_time(inst, 0.5f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_evaluate(inst, true)));
    ASSERT_TRUE(rmj_approx_eqf(inst->current_pose.global_matrices[0].m[13], 1.5f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(inst->current_pose.skin_matrices[0].m[13], 0.5f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(inst->current_pose.global_matrices[1].m[12], 1.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(inst->current_pose.local_transforms[1].scale.x, 1.0f, 1e-5f));

    rmj_anim_instance_destroy(inst);
    rmj_anim_clip_registry_destroy(creg);
    rmj_skeleton_registry_destroy(sreg);
    rmj_gltf_import_result_destroy(&imp, NULL);

    /* Reject malformed CUBICSPLINE (output.count != 3 * input.count) loudly */
    const char* cubic_bad_json =
        "{\"asset\":{\"version\":\"2.0\"},"
        "\"nodes\":[{\"name\":\"b0\"}],"
        "\"bufferViews\":[{\"buffer\":0,\"byteOffset\":0,\"byteLength\":8},{\"buffer\":0,\"byteOffset\":8,\"byteLength\":24}],"
        "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":2,\"type\":\"SCALAR\"},{\"bufferView\":1,\"componentType\":5126,\"count\":2,\"type\":\"VEC3\"}],"
        "\"animations\":[{\"samplers\":[{\"input\":0,\"output\":1,\"interpolation\":\"CUBICSPLINE\"}],\"channels\":[{\"sampler\":0,\"target\":{\"node\":0,\"path\":\"translation\"}}]}]}";
    glb_sz = build_glb(cubic_bad_json, bin, 32U, glb, sizeof(glb));
    ASSERT_TRUE(rmj_gltf_import_glb_memory(glb, glb_sz, NULL, &imp) == RMJ_ERR_CORRUPT_DATA);

    /* Positive glTF 2.0 CUBICSPLINE Hermite curve + non-joint ancestor baking */
    rmj_u8 cbin[80];
    memset(cbin, 0, sizeof(cbin));
    write_f32_le(cbin + 0U, 0.0f); write_f32_le(cbin + 4U, 1.0f); /* times [0, 1] */
    /* key0: in=(0,0,0), val=(0,0,0), out=(0,6,0) */
    write_f32_le(cbin + 8U + 24U + 4U, 6.0f);
    /* key1: in=(0,-6,0), val=(4,0,0), out=(0,0,0) */
    write_f32_le(cbin + 8U + 36U + 4U, -6.0f);
    write_f32_le(cbin + 8U + 48U + 0U, 4.0f);
    const char* cubic_ok_json =
        "{\"asset\":{\"version\":\"2.0\"},"
        "\"nodes\":[{\"name\":\"non_joint_root\",\"translation\":[0,10,0],\"children\":[1]},"
        "{\"name\":\"b0\",\"translation\":[0,1,0]}],"
        "\"skins\":[{\"joints\":[1]}],"
        "\"bufferViews\":[{\"buffer\":0,\"byteOffset\":0,\"byteLength\":8},{\"buffer\":0,\"byteOffset\":8,\"byteLength\":72}],"
        "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":2,\"type\":\"SCALAR\"},{\"bufferView\":1,\"componentType\":5126,\"count\":6,\"type\":\"VEC3\"}],"
        "\"animations\":[{\"name\":\"curve\",\"samplers\":[{\"input\":0,\"output\":1,\"interpolation\":\"CUBICSPLINE\"}],"
        "\"channels\":[{\"sampler\":0,\"target\":{\"node\":1,\"path\":\"translation\"}}]}]}";
    glb_sz = build_glb(cubic_ok_json, cbin, sizeof(cbin), glb, sizeof(glb));
    ASSERT_TRUE(rmj_result_is_ok(rmj_gltf_import_glb_memory(glb, glb_sz, NULL, &imp)));
    ASSERT_TRUE(rmj_approx_eqf(imp.skins[0].joints[0].local_bind_pose.pos.y, 11.0f, 1e-5f)); /* non-joint baked! */
    ASSERT_TRUE(imp.animations[0].channels[0].interp == RMJ_GLTF_ANIM_INTERP_CUBICSPLINE);
    {
        rmj_anim_clip_registry_desc ccrd = RMJ_DESC_INIT(rmj_anim_clip_registry_desc);
        rmj_anim_clip_registry* ccreg = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_registry_create(&ccrd, &ccreg)));
        const rmj_gltf_anim_channel_payload* gc = &imp.animations[0].channels[0];
        rmj_vec3_key pks[2] = {
            { gc->vec3_keys[0].time, gc->vec3_keys[0].value },
            { gc->vec3_keys[1].time, gc->vec3_keys[1].value }
        };
        rmj_anim_channel_desc cd_ch;
        memset(&cd_ch, 0, sizeof(cd_ch));
        cd_ch.target_bone = 0U;
        cd_ch.interp = RMJ_ANIM_INTERP_CUBICSPLINE;
        cd_ch.pos_keys = pks; cd_ch.pos_count = 2U;
        cd_ch.pos_in_tangents = gc->vec3_in_tangents;
        cd_ch.pos_out_tangents = gc->vec3_out_tangents;
        rmj_anim_clip_desc ccd = RMJ_DESC_INIT(rmj_anim_clip_desc);
        ccd.name = "curve"; ccd.duration = 1.0f; ccd.channels = &cd_ch; ccd.channel_count = 1U;
        rmj_anim_clip_h cch = RMJ_ANIM_CLIP_H_INVALID;
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_create(ccreg, &ccd, &cch)));
        rmj_anim_pose cp;
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&cp, NULL, 1U)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_sample(ccreg, cch, 0.5f, false, &cp)));
        /* Exact Hermite midpoint at s=0.5: x=2.0, y=0.125*6 + (-0.125)*(-6) = 1.5 */
        ASSERT_TRUE(rmj_approx_eqf(cp.local_transforms[0].pos.x, 2.0f, 1e-4f));
        ASSERT_TRUE(rmj_approx_eqf(cp.local_transforms[0].pos.y, 1.5f, 1e-4f));
        /* Missing tangents rejected */
        cd_ch.pos_in_tangents = NULL;
        ASSERT_TRUE(rmj_anim_clip_create(ccreg, &ccd, &cch) == RMJ_ERR_INVALID_ARG);
        rmj_anim_pose_destroy(&cp);
        rmj_anim_clip_registry_destroy(ccreg);
    }
    rmj_gltf_import_result_destroy(&imp, NULL);

    /* Reject morph weights loudly */
    const char* morph_json =
        "{\"asset\":{\"version\":\"2.0\"},"
        "\"nodes\":[{\"name\":\"b0\"}],"
        "\"bufferViews\":[{\"buffer\":0,\"byteOffset\":0,\"byteLength\":8},{\"buffer\":0,\"byteOffset\":8,\"byteLength\":24}],"
        "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":2,\"type\":\"SCALAR\"},{\"bufferView\":1,\"componentType\":5126,\"count\":2,\"type\":\"VEC3\"}],"
        "\"animations\":[{\"samplers\":[{\"input\":0,\"output\":1,\"interpolation\":\"LINEAR\"}],\"channels\":[{\"sampler\":0,\"target\":{\"node\":0,\"path\":\"weights\"}}]}]}";
    glb_sz = build_glb(morph_json, bin, 32U, glb, sizeof(glb));
    ASSERT_TRUE(rmj_gltf_import_glb_memory(glb, glb_sz, NULL, &imp) == RMJ_ERR_UNSUPPORTED_VERSION);

    /* Reject duplicate joint node in skin */
    const char* dup_joint_json =
        "{\"asset\":{\"version\":\"2.0\"},\"nodes\":[{\"name\":\"b0\"}],\"skins\":[{\"joints\":[0,0]}]}";
    glb_sz = build_glb(dup_joint_json, bin, 4U, glb, sizeof(glb));
    ASSERT_TRUE(rmj_gltf_import_glb_memory(glb, glb_sz, NULL, &imp) == RMJ_ERR_CORRUPT_DATA);

    /* Reject cycle in nodes */
    const char* cycle_json =
        "{\"asset\":{\"version\":\"2.0\"},\"nodes\":[{\"children\":[1]},{\"children\":[0]}],\"skins\":[{\"joints\":[0]}]}";
    glb_sz = build_glb(cycle_json, bin, 4U, glb, sizeof(glb));
    ASSERT_TRUE(rmj_gltf_import_glb_memory(glb, glb_sz, NULL, &imp) == RMJ_ERR_CORRUPT_DATA);

    /* Reject empty skins with no mesh */
    const char* empty_json = "{\"asset\":{\"version\":\"2.0\"},\"skins\":[]}";
    glb_sz = build_glb(empty_json, bin, 4U, glb, sizeof(glb));
    ASSERT_TRUE(rmj_gltf_import_glb_memory(glb, glb_sz, NULL, &imp) == RMJ_ERR_CORRUPT_DATA);

    /* Reject non-monotonic animation keyframe timestamps in GLB */
    rmj_u8 bad_anim_bin[32];
    memset(bad_anim_bin, 0, sizeof(bad_anim_bin));
    write_f32_le(bad_anim_bin + 0U, 1.0f);
    write_f32_le(bad_anim_bin + 4U, 0.5f);
    const char* nonmono_json =
        "{\"asset\":{\"version\":\"2.0\"},"
        "\"nodes\":[{\"name\":\"b0\"}],"
        "\"bufferViews\":[{\"buffer\":0,\"byteOffset\":0,\"byteLength\":8},{\"buffer\":0,\"byteOffset\":8,\"byteLength\":24}],"
        "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":2,\"type\":\"SCALAR\"},{\"bufferView\":1,\"componentType\":5126,\"count\":2,\"type\":\"VEC3\"}],"
        "\"animations\":[{\"samplers\":[{\"input\":0,\"output\":1,\"interpolation\":\"LINEAR\"}],\"channels\":[{\"sampler\":0,\"target\":{\"node\":0,\"path\":\"translation\"}}]}]}";
    glb_sz = build_glb(nonmono_json, bad_anim_bin, sizeof(bad_anim_bin), glb, sizeof(glb));
    ASSERT_TRUE(rmj_gltf_import_glb_memory(glb, glb_sz, NULL, &imp) == RMJ_ERR_CORRUPT_DATA);

    /* Child listed before parent in skin joints + negative-scale matrix decomposition */
    const char* ooo_neg_json =
        "{\"asset\":{\"version\":\"2.0\"},"
        "\"nodes\":["
        "{\"name\":\"child\",\"matrix\":[-1,0,0,0, 0,2,0,0, 0,0,1,0, 3,4,5,1]},"
        "{\"name\":\"parent\",\"children\":[0]}"
        "],"
        "\"skins\":[{\"joints\":[0,1]}]}";
    glb_sz = build_glb(ooo_neg_json, bin, 4U, glb, sizeof(glb));
    ASSERT_TRUE(rmj_result_is_ok(rmj_gltf_import_glb_memory(glb, glb_sz, NULL, &imp)));
    ASSERT_TRUE(imp.skin_count == 1U && imp.skins[0].joint_count == 2U);
    ASSERT_TRUE(imp.skins[0].joints[0].parent_index == 1U);
    ASSERT_TRUE(imp.skins[0].joints[1].parent_index == RMJ_BONE_NO_PARENT);
    ASSERT_TRUE(rmj_approx_eqf(imp.skins[0].joints[0].local_bind_pose.scale.x, -1.0f, 1e-4f));
    ASSERT_TRUE(rmj_approx_eqf(imp.skins[0].joints[0].local_bind_pose.scale.y, 2.0f, 1e-4f));
    ASSERT_TRUE(rmj_approx_eqf(imp.skins[0].joints[0].local_bind_pose.pos.x, 3.0f, 1e-4f));
    rmj_gltf_import_result_destroy(&imp, NULL);

    /* Reject sheared non-orthogonal node matrix */
    const char* shear_json =
        "{\"asset\":{\"version\":\"2.0\"},"
        "\"nodes\":[{\"name\":\"sheared\",\"matrix\":[1,0,0,0, 0.5,1,0,0, 0,0,1,0, 0,0,0,1]}],"
        "\"skins\":[{\"joints\":[0]}]}";
    glb_sz = build_glb(shear_json, bin, 4U, glb, sizeof(glb));
    ASSERT_TRUE(rmj_gltf_import_glb_memory(glb, glb_sz, NULL, &imp) == RMJ_ERR_CORRUPT_DATA);

    /* Reject duplicate top-level skins key */
    const char* dup_skins_json =
        "{\"asset\":{\"version\":\"2.0\"},\"nodes\":[{\"name\":\"b0\"}],"
        "\"skins\":[{\"joints\":[0]}],\"skins\":[{\"joints\":[0]}]}";
    glb_sz = build_glb(dup_skins_json, bin, 4U, glb, sizeof(glb));
    ASSERT_TRUE(rmj_gltf_import_glb_memory(glb, glb_sz, NULL, &imp) == RMJ_ERR_CORRUPT_DATA);

    /* Reject trailing non-whitespace garbage after root JSON object */
    const char* trailing_json =
        "{\"asset\":{\"version\":\"2.0\"},\"nodes\":[{\"name\":\"b0\"}],\"skins\":[{\"joints\":[0]}]} trailing";
    glb_sz = build_glb(trailing_json, bin, 4U, glb, sizeof(glb));
    ASSERT_TRUE(rmj_gltf_import_glb_memory(glb, glb_sz, NULL, &imp) == RMJ_ERR_CORRUPT_DATA);

    /* Reject duplicate inverseBindMatrices key inside skin */
    const char* dup_ibm_json =
        "{\"asset\":{\"version\":\"2.0\"},\"nodes\":[{\"name\":\"b0\"}],"
        "\"skins\":[{\"joints\":[0],\"inverseBindMatrices\":0,\"inverseBindMatrices\":0}]}";
    glb_sz = build_glb(dup_ibm_json, bin, 4U, glb, sizeof(glb));
    ASSERT_TRUE(rmj_gltf_import_glb_memory(glb, glb_sz, NULL, &imp) == RMJ_ERR_CORRUPT_DATA);

    /* Regression: switching to a shorter clip with reset_time=false clamps current_time immediately */
    {
        rmj_skeleton_registry_desc srdesc2 = RMJ_DESC_INIT(rmj_skeleton_registry_desc);
        rmj_skeleton_registry* sreg2 = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_registry_create(&srdesc2, &sreg2)));
        rmj_bone_desc b0;
        memset(&b0, 0, sizeof(b0));
        b0.name = "root";
        b0.parent_index = RMJ_BONE_NO_PARENT;
        b0.local_bind_pose = rmj_transform_id();
        rmj_skeleton_desc sd2 = RMJ_DESC_INIT(rmj_skeleton_desc);
        sd2.bones = &b0;
        sd2.bone_count = 1U;
        rmj_skeleton_h sk2 = RMJ_SKELETON_H_INVALID;
        ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(sreg2, &sd2, &sk2)));

        rmj_anim_clip_registry_desc crdesc2 = RMJ_DESC_INIT(rmj_anim_clip_registry_desc);
        rmj_anim_clip_registry* creg2 = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_registry_create(&crdesc2, &creg2)));
        rmj_vec3_key lk[2] = { { 0.0f, { 0.0f, 0.0f, 0.0f } }, { 5.0f, { 5.0f, 0.0f, 0.0f } } };
        rmj_vec3_key skk[2] = { { 0.0f, { 0.0f, 0.0f, 0.0f } }, { 1.0f, { 1.0f, 0.0f, 0.0f } } };
        rmj_anim_channel_desc ch_long = { 0U, RMJ_ANIM_INTERP_LINEAR, lk, 2U, NULL, 0U, NULL, 0U, NULL, NULL, NULL, NULL, NULL, NULL };
        rmj_anim_channel_desc ch_short = { 0U, RMJ_ANIM_INTERP_LINEAR, skk, 2U, NULL, 0U, NULL, 0U, NULL, NULL, NULL, NULL, NULL, NULL };
        rmj_anim_clip_desc cd_l = RMJ_DESC_INIT(rmj_anim_clip_desc);
        cd_l.channels = &ch_long; cd_l.channel_count = 1U;
        rmj_anim_clip_desc cd_s = RMJ_DESC_INIT(rmj_anim_clip_desc);
        cd_s.channels = &ch_short; cd_s.channel_count = 1U;
        rmj_anim_clip_h c_long = RMJ_ANIM_CLIP_H_INVALID, c_short = RMJ_ANIM_CLIP_H_INVALID;
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_create(creg2, &cd_l, &c_long)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_create(creg2, &cd_s, &c_short)));

        rmj_anim_instance_desc id2 = RMJ_DESC_INIT(rmj_anim_instance_desc);
        id2.skel_reg = sreg2; id2.skeleton = sk2; id2.clip_reg = creg2;
        rmj_anim_instance* inst2 = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_create(&id2, &inst2)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_play(inst2, c_long, false, true)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_set_time(inst2, 4.0f)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_set_speed(inst2, -1.0f)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_play(inst2, c_short, false, false)));
        ASSERT_TRUE(rmj_approx_eqf(inst2->current_time, 1.0f, 1e-5f));
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_advance(inst2, 0.25f)));
        ASSERT_TRUE(inst2->playing && rmj_approx_eqf(inst2->current_time, 0.75f, 1e-5f));

        rmj_anim_instance_destroy(inst2);
        rmj_anim_clip_registry_destroy(creg2);
        rmj_skeleton_registry_destroy(sreg2);
    }

    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_log_init()));
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));
    ASSERT_TRUE(test_clip_validation_and_handles() == 0);
    printf("[PASS] clip validation, handle generations & stale rejection\n");
    ASSERT_TRUE(test_sampling_linear_step_slerp_and_missing() == 0);
    printf("[PASS] stateless sampling: LINEAR, STEP, shortest-arc SLERP, wrap & missing channels\n");
    ASSERT_TRUE(test_instances_reverse_and_concurrent_eval() == 0);
    printf("[PASS] instances: play/pause/stop, reverse playback & 32-way parallel eval\n");
    ASSERT_TRUE(test_gltf_skin_and_animation_roundtrip() == 0);
    printf("[PASS] glTF skin/matrix/IBM/animation import round-trip & invalid rejection\n");
    rmj_u64 val_errs = rmj_memory_validation_errors();
    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    if (val_errs != 0ULL || leaks != 0ULL) {
        fprintf(stderr, "animation.unit FAILED: val_errs=%llu leaks=%llu\n",
                (unsigned long long)val_errs, (unsigned long long)leaks);
        return 1;
    }
    printf("animation.unit PASSED (0 leaks)\n");
    return 0;
}
