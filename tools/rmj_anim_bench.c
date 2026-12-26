#include "ramanuj/animation/animation_graph.h"
#include "ramanuj/core/log.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/jobs/jobs.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define BENCH_BONES 64U
#define BENCH_CHARS 256U
#define BENCH_ITERS 40U

static rmj_f64 now_ns(void) {
    return (rmj_f64)rmj_platform_time_ns();
}

typedef struct par_ctx {
    rmj_anim_graph** graphs;
    rmj_f32          dt;
    rmj_anim_lod     lod;
    rmj_u32          failures;
} par_ctx;

static void par_eval_job(rmj_u32 start, rmj_u32 end, void* user_data, rmj_u32 worker_index) {
    (void)worker_index;
    par_ctx* ctx = (par_ctx*)user_data;
    for (rmj_u32 i = start; i < end; ++i) {
        if (!rmj_result_is_ok(rmj_anim_graph_update_and_eval(
                ctx->graphs[i], ctx->dt, ctx->lod, ctx->lod == RMJ_ANIM_LOD_FULL,
                NULL, 0U, NULL, NULL, NULL))) {
            __atomic_fetch_add(&ctx->failures, 1U, __ATOMIC_RELAXED);
        }
    }
}

int main(void) {
    if (!rmj_result_is_ok(rmj_log_init()) || !rmj_result_is_ok(rmj_memory_init())) return 1;

    /* Build a 64-bone branching hierarchy */
    rmj_skeleton_registry_desc srd = RMJ_DESC_INIT(rmj_skeleton_registry_desc);
    rmj_skeleton_registry* sreg = NULL;
    if (!rmj_result_is_ok(rmj_skeleton_registry_create(&srd, &sreg))) return 1;

    rmj_bone_desc bones[BENCH_BONES];
    memset(bones, 0, sizeof(bones));
    for (rmj_u32 i = 0U; i < BENCH_BONES; ++i) {
        bones[i].parent_index = (i == 0U) ? RMJ_BONE_NO_PARENT : ((i - 1U) / 2U);
        bones[i].local_bind_pose = (rmj_transform){
            { 0.0f, (i == 0U) ? 0.0f : 0.15f, 0.0f }, rmj_quat_id(), { 1.0f, 1.0f, 1.0f }
        };
    }
    rmj_skeleton_desc sd = RMJ_DESC_INIT(rmj_skeleton_desc);
    sd.name = "bench64"; sd.bones = bones; sd.bone_count = BENCH_BONES;
    rmj_skeleton_h skel = RMJ_SKELETON_H_INVALID;
    if (!rmj_result_is_ok(rmj_skeleton_create(sreg, &sd, &skel))) return 1;

    /* Build 3 clips with 4-key rotation + translation tracks */
    rmj_anim_clip_registry_desc crd = RMJ_DESC_INIT(rmj_anim_clip_registry_desc);
    rmj_anim_clip_registry* creg = NULL;
    if (!rmj_result_is_ok(rmj_anim_clip_registry_create(&crd, &creg))) return 1;
    rmj_anim_clip_h clips[3];
    rmj_anim_channel_desc chs[BENCH_BONES];
    rmj_vec3_key pkeys[BENCH_BONES][4];
    rmj_quat_key rkeys[BENCH_BONES][4];
    for (rmj_u32 ci = 0U; ci < 3U; ++ci) {
        for (rmj_u32 b = 0U; b < BENCH_BONES; ++b) {
            rmj_f32 amp = 0.25f * (rmj_f32)(ci + 1U);
            for (rmj_u32 k = 0U; k < 4U; ++k) {
                rmj_f32 t = (rmj_f32)k / 3.0f;
                pkeys[b][k] = (rmj_vec3_key){ t, { 0.0f, (b == 0U) ? 0.0f : 0.15f, -t * (rmj_f32)(ci + 1U) } };
                rkeys[b][k] = (rmj_quat_key){ t, rmj_quat_from_axis_angle(rmj_v3(1.0f, 0.0f, 0.0f), sinf(t * RMJ_TAU) * amp) };
            }
            chs[b] = (rmj_anim_channel_desc){ b, RMJ_ANIM_INTERP_LINEAR, pkeys[b], 4U, rkeys[b], 4U, NULL, 0U, NULL, NULL, NULL, NULL, NULL, NULL };
        }
        rmj_anim_clip_desc cd = RMJ_DESC_INIT(rmj_anim_clip_desc);
        cd.duration = 1.0f; cd.channels = chs; cd.channel_count = BENCH_BONES;
        if (!rmj_result_is_ok(rmj_anim_clip_create(creg, &cd, &clips[ci]))) return 1;
    }

    rmj_blend_space_registry_desc bsrd = RMJ_DESC_INIT(rmj_blend_space_registry_desc);
    rmj_blend_space_registry* bsreg = NULL;
    if (!rmj_result_is_ok(rmj_blend_space_registry_create(&bsrd, &bsreg))) return 1;
    rmj_blend_sample_desc bs_s[3] = {
        { clips[0], 0.0f, 0.0f, 1.0f },
        { clips[1], 1.0f, 0.0f, 1.0f },
        { clips[2], 0.5f, 1.0f, 1.0f }
    };
    rmj_blend_space_desc bsd = RMJ_DESC_INIT(rmj_blend_space_desc);
    bsd.type = RMJ_BLEND_SPACE_2D; bsd.clip_reg = creg; bsd.samples = bs_s; bsd.sample_count = 3U;
    rmj_blend_space_h bs = RMJ_BLEND_SPACE_H_INVALID;
    if (!rmj_result_is_ok(rmj_blend_space_create(bsreg, &bsd, &bs))) return 1;

    rmj_anim_sm_registry_desc smrd = RMJ_DESC_INIT(rmj_anim_sm_registry_desc);
    rmj_anim_sm_registry* smreg = NULL;
    if (!rmj_result_is_ok(rmj_anim_sm_registry_create(&smrd, &smreg))) return 1;
    rmj_anim_param_desc params[2] = {
        { "px", RMJ_ANIM_PARAM_FLOAT, 0.4f, 0, false },
        { "py", RMJ_ANIM_PARAM_FLOAT, 0.3f, 0, false }
    };
    rmj_anim_sm_state_desc sts[1] = { { "loco", clips[0], 1.0f, true, 1U } };
    rmj_anim_sm_def_desc smdd = RMJ_DESC_INIT(rmj_anim_sm_def_desc);
    smdd.clip_reg = creg; smdd.params = params; smdd.param_count = 2U;
    smdd.states = sts; smdd.state_count = 1U;
    rmj_anim_sm_h sm = RMJ_ANIM_SM_H_INVALID;
    if (!rmj_result_is_ok(rmj_anim_sm_def_create(smreg, &smdd, &sm))) return 1;

    rmj_anim_pose pose, scratch;
    if (!rmj_result_is_ok(rmj_anim_pose_init(&pose, NULL, BENCH_BONES)) ||
        !rmj_result_is_ok(rmj_anim_pose_init(&scratch, NULL, BENCH_BONES))) return 1;
    (void)rmj_anim_pose_reset_to_bind(&pose, sreg, skel);

    const rmj_u32 N = 4000U;
    rmj_f64 t0 = now_ns();
    for (rmj_u32 i = 0U; i < N; ++i) (void)rmj_anim_pose_eval(&pose, sreg, skel, true);
    rmj_f64 skel_ns = (now_ns() - t0) / (rmj_f64)N;

    t0 = now_ns();
    for (rmj_u32 i = 0U; i < N; ++i) (void)rmj_anim_clip_sample(creg, clips[1], 0.37f, true, &pose);
    rmj_f64 samp_ns = (now_ns() - t0) / (rmj_f64)N;

    t0 = now_ns();
    for (rmj_u32 i = 0U; i < N; ++i) {
        (void)rmj_blend_space_evaluate(bsreg, bs, sreg, skel, creg, 0.4f, 0.3f, 0.25f, true, &scratch, &pose, false, false);
    }
    rmj_f64 bs_ns = (now_ns() - t0) / (rmj_f64)N;

    rmj_ik_two_bone_desc tb = { 0U, 1U, 3U, { 0.05f, 0.2f, 0.0f }, { 0.0f, 0.15f, 1.0f }, 1.0f, 0.9999f };
    t0 = now_ns();
    for (rmj_u32 i = 0U; i < N; ++i) (void)rmj_ik_solve_two_bone(&pose, sreg, skel, &tb);
    rmj_f64 ik2_ns = (now_ns() - t0) / (rmj_f64)N;

    rmj_u32 fchain[5] = { 0U, 1U, 3U, 7U, 15U };
    rmj_ik_fabrik_desc fb = { fchain, 5U, { 0.1f, 0.45f, 0.1f }, 1e-3f, 8U, 1.0f };
    t0 = now_ns();
    for (rmj_u32 i = 0U; i < N; ++i) (void)rmj_ik_solve_fabrik(&pose, sreg, skel, &fb);
    rmj_f64 fabrik_ns = (now_ns() - t0) / (rmj_f64)N;

    rmj_anim_sm_instance_desc smid = RMJ_DESC_INIT(rmj_anim_sm_instance_desc);
    smid.skel_reg = sreg; smid.skeleton = skel; smid.clip_reg = creg; smid.sm_reg = smreg; smid.sm_def = sm;
    rmj_anim_sm_instance* smi = NULL;
    if (!rmj_result_is_ok(rmj_anim_sm_instance_create(&smid, &smi))) return 1;
    t0 = now_ns();
    for (rmj_u32 i = 0U; i < N; ++i) {
        (void)rmj_anim_sm_update(smi, 0.016f);
        (void)rmj_anim_sm_evaluate(smi, false);
    }
    rmj_f64 sm_ns = (now_ns() - t0) / (rmj_f64)N;

    /* Create 256 graphs for LOD & parallel scaling benchmarks */
    rmj_anim_graph_state_binding sb = { 0U, clips[0], bs, "px", "py", NULL, 1.0f, true, false };
    rmj_anim_graph_layer_cfg lc = { clips[2], RMJ_ANIM_LAYER_OVERRIDE, NULL, RMJ_ANIM_CLIP_H_INVALID, 0.5f, 1.0f, true };
    rmj_ik_effector_desc eff; memset(&eff, 0, sizeof(eff));
    eff.type = RMJ_IK_EFFECTOR_TWO_BONE; eff.params.two_bone = tb;

    rmj_anim_graph* graphs[BENCH_CHARS];
    rmj_anim_graph_desc gd = RMJ_DESC_INIT(rmj_anim_graph_desc);
    gd.skel_reg = sreg; gd.skeleton = skel; gd.clip_reg = creg;
    gd.sm_reg = smreg; gd.sm_def = sm; gd.bs_reg = bsreg;
    gd.state_bindings = &sb; gd.state_binding_count = 1U;
    gd.layers = &lc; gd.layer_count = 1U;
    for (rmj_u32 i = 0U; i < BENCH_CHARS; ++i) {
        gd.instance_id = (rmj_u64)i;
        if (!rmj_result_is_ok(rmj_anim_graph_create(&gd, &graphs[i]))) return 1;
        (void)rmj_anim_graph_set_ik_effectors(graphs[i], &eff, 1U);
    }

    printf("=== Ramanuj T2.3 Animation Benchmark (64 bones, %u chars, %u iters) ===\n", BENCH_CHARS, BENCH_ITERS);
    printf("Skeleton eval (global+skin): %8.1f ns\n", skel_ns);
    printf("Clip sample (64x TRS):       %8.1f ns\n", samp_ns);
    printf("State machine update+eval:   %8.1f ns\n", sm_ns);
    printf("2D Blend space eval:         %8.1f ns\n", bs_ns);
    printf("Two-bone IK solve:           %8.1f ns\n", ik2_ns);
    printf("FABRIK (5-bone, 8 iter):     %8.1f ns\n", fabrik_ns);
    printf("Graph memory / character:    %zu bytes\n", (size_t)rmj_anim_graph_memory_bytes(graphs[0]));

    rmj_anim_lod lods[3] = { RMJ_ANIM_LOD_FULL, RMJ_ANIM_LOD_REDUCED, RMJ_ANIM_LOD_MINIMAL };
    const char* lnames[3] = { "FULL   ", "REDUCED", "MINIMAL" };
    for (int li = 0; li < 3; ++li) {
        t0 = now_ns();
        for (rmj_u32 it = 0U; it < BENCH_ITERS; ++it) {
            for (rmj_u32 i = 0U; i < BENCH_CHARS; ++i) {
                (void)rmj_anim_graph_update_and_eval(graphs[i], 0.016f, lods[li], li == 0, NULL, 0U, NULL, NULL, NULL);
            }
        }
        rmj_f64 per_char_ns = (now_ns() - t0) / (rmj_f64)(BENCH_ITERS * BENCH_CHARS);
        printf("Graph LOD %s (1T):       %8.1f ns/char\n", lnames[li], per_char_ns);
    }

    rmj_u32 wcounts[4] = { 1U, 2U, 4U, 6U };
    for (int wi = 0; wi < 4; ++wi) {
        rmj_job_system_desc jd = RMJ_DESC_INIT(rmj_job_system_desc);
        jd.worker_count = wcounts[wi];
        rmj_job_system* js = NULL;
        if (!rmj_result_is_ok(rmj_job_system_create(&jd, &js))) return 1;
        par_ctx ctx = { graphs, 0.016f, RMJ_ANIM_LOD_FULL, 0U };
        t0 = now_ns();
        for (rmj_u32 it = 0U; it < BENCH_ITERS; ++it) {
            rmj_job_fence fence = RMJ_JOB_FENCE_INVALID;
            (void)rmj_job_fence_create(js, &fence);
            (void)rmj_job_dispatch_range(js, BENCH_CHARS, 16U, par_eval_job, &ctx,
                                         RMJ_JOB_FENCE_INVALID, fence, false);
            (void)rmj_job_wait(js, fence);
            (void)rmj_job_fence_release(js, fence);
        }
        rmj_f64 frame_us = (now_ns() - t0) / (1000.0 * (rmj_f64)BENCH_ITERS);
        printf("Parallel FULL (%u workers):  %8.2f us / %u chars (failures=%u)\n",
               wcounts[wi], frame_us, BENCH_CHARS, ctx.failures);
        rmj_job_system_destroy(js);
    }

    for (rmj_u32 i = 0U; i < BENCH_CHARS; ++i) rmj_anim_graph_destroy(graphs[i]);
    rmj_anim_sm_instance_destroy(smi);
    rmj_anim_pose_destroy(&scratch);
    rmj_anim_pose_destroy(&pose);
    rmj_anim_sm_registry_destroy(smreg);
    rmj_blend_space_registry_destroy(bsreg);
    rmj_anim_clip_registry_destroy(creg);
    rmj_skeleton_registry_destroy(sreg);
    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    return leaks == 0ULL ? 0 : 1;
}
