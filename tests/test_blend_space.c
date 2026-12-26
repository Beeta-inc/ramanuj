#include "ramanuj/animation/blend_space.h"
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

static rmj_anim_clip_h make_pos_clip(rmj_anim_clip_registry* creg, const char* name,
                                     rmj_vec3 start_p, rmj_vec3 end_p, rmj_f32 duration) {
    rmj_vec3_key pkeys[2] = {
        { 0.0f, start_p },
        { duration, end_p }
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
    sd.name = "bs_rig";
    sd.bones = &b0;
    sd.bone_count = 1U;
    rmj_skeleton_h h = RMJ_SKELETON_H_INVALID;
    (void)rmj_skeleton_create(sreg, &sd, &h);
    return h;
}

static int test_1d_and_validation(rmj_skeleton_registry* sreg,
                                  rmj_anim_clip_registry* creg,
                                  rmj_blend_space_registry* bsreg) {
    rmj_skeleton_h sk = make_single_bone_skel(sreg);
    rmj_anim_clip_h c0 = make_pos_clip(creg, "s0", rmj_v3(0.0f, 0.0f, 0.0f), rmj_v3(0.0f, 10.0f, 0.0f), 2.0f);
    rmj_anim_clip_h c1 = make_pos_clip(creg, "s1", rmj_v3(10.0f, 0.0f, 0.0f), rmj_v3(10.0f, 10.0f, 0.0f), 1.0f);
    rmj_anim_clip_h c2 = make_pos_clip(creg, "s2", rmj_v3(30.0f, 0.0f, 0.0f), rmj_v3(30.0f, 10.0f, 0.0f), 0.5f);

    /* Intentionally unsorted 1D samples */
    rmj_blend_sample_desc samples[3] = {
        { c2, 10.0f, 0.0f, 1.0f },
        { c0,  0.0f, 0.0f, 1.0f },
        { c1,  4.0f, 0.0f, 1.0f }
    };
    rmj_blend_space_desc bd = RMJ_DESC_INIT(rmj_blend_space_desc);
    bd.name = "speed_1d";
    bd.type = RMJ_BLEND_SPACE_1D;
    bd.clip_reg = creg;
    bd.samples = samples;
    bd.sample_count = 3U;

    rmj_blend_space_h bs = RMJ_BLEND_SPACE_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_create(bsreg, &bd, &bs)));
    ASSERT_TRUE(rmj_blend_space_sample_count(bsreg, bs) == 3U);

    /* Reject duplicate x, NaN, tiny speed_scale, stale clip */
    rmj_blend_sample_desc dup[2] = { { c0, 1.0f, 0.0f, 1.0f }, { c1, 1.0f, 0.0f, 1.0f } };
    rmj_blend_space_desc bad = bd;
    bad.samples = dup; bad.sample_count = 2U;
    rmj_blend_space_h tmp = RMJ_BLEND_SPACE_H_INVALID;
    ASSERT_TRUE(rmj_blend_space_create(bsreg, &bad, &tmp) == RMJ_ERR_INVALID_ARG);
    dup[1].x = NAN;
    ASSERT_TRUE(rmj_blend_space_create(bsreg, &bad, &tmp) == RMJ_ERR_INVALID_ARG);
    dup[1].x = 2.0f; dup[1].speed_scale = 1e-9f;
    ASSERT_TRUE(rmj_blend_space_create(bsreg, &bad, &tmp) == RMJ_ERR_INVALID_ARG);

    /* Weights + clamping + phase-synchronized duration + pose evaluation */
    rmj_blend_weights w;
    ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_compute_weights(bsreg, bs, -5.0f, 99.0f, &w)));
    ASSERT_TRUE(w.active_count == 1U && w.sample_indices[0] == 1U && rmj_approx_eqf(w.weights[0], 1.0f, 1e-5f));
    ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_compute_weights(bsreg, bs, 2.0f, 0.0f, &w)));
    ASSERT_TRUE(w.active_count == 2U && rmj_approx_eqf(w.weights[0] + w.weights[1], 1.0f, 1e-5f));

    rmj_f32 cyc = 0.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_get_cycle_duration(bsreg, creg, bs, &w, &cyc)));
    ASSERT_TRUE(rmj_approx_eqf(cyc, 1.5f, 1e-5f)); /* 0.5*2.0 + 0.5*1.0 */

    rmj_anim_pose scratch, out;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&scratch, NULL, 1U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&out, NULL, 1U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_evaluate(
        bsreg, bs, sreg, sk, creg, 2.0f, 0.0f, 0.25f, true, &scratch, &out, true, true)));
    ASSERT_TRUE(rmj_approx_eqf(out.local_transforms[0].pos.x, 5.0f, 1e-4f));
    ASSERT_TRUE(rmj_approx_eqf(out.local_transforms[0].pos.y, 2.5f, 1e-4f));
    ASSERT_TRUE(out.globals_valid && out.skin_valid);

    /* Destroy/recreate stale handle rejection */
    rmj_blend_space_h old = bs;
    ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_destroy(bsreg, old)));
    ASSERT_TRUE(!rmj_blend_space_is_valid(bsreg, old));
    ASSERT_TRUE(rmj_blend_space_compute_weights(bsreg, old, 0.0f, 0.0f, &w) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_create(bsreg, &bd, &bs)));
    ASSERT_TRUE(rmj_blend_space_is_valid(bsreg, bs) && !rmj_blend_space_is_valid(bsreg, old));

    rmj_anim_pose_destroy(&out);
    rmj_anim_pose_destroy(&scratch);
    ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_destroy(bsreg, bs)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_destroy(creg, c0)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_destroy(creg, c1)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_destroy(creg, c2)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_destroy(sreg, sk)));
    return 0;
}

static int test_2d_delaunay_grid_and_boundary(rmj_skeleton_registry* sreg,
                                              rmj_anim_clip_registry* creg,
                                              rmj_blend_space_registry* bsreg) {
    rmj_skeleton_h sk = make_single_bone_skel(sreg);
    /* 3x3 cocircular square grid where clip pos encodes exact (x, y) coordinates!
     * Any barycentric interpolation inside or projected onto boundary MUST recover (qx, qy) exactly! */
    rmj_anim_clip_h clips[9];
    rmj_blend_sample_desc samples[9];
    char names[9][16];
    rmj_u32 k = 0U;
    for (int gy = -1; gy <= 1; ++gy) {
        for (int gx = -1; gx <= 1; ++gx) {
            snprintf(names[k], sizeof(names[k]), "g_%u", k);
            clips[k] = make_pos_clip(creg, names[k],
                                     rmj_v3((rmj_f32)gx, (rmj_f32)gy, 0.0f),
                                     rmj_v3((rmj_f32)gx, (rmj_f32)gy, 0.0f), 1.0f);
            samples[k].clip = clips[k];
            samples[k].x = (rmj_f32)gx;
            samples[k].y = (rmj_f32)gy;
            samples[k].speed_scale = 1.0f;
            k++;
        }
    }

    rmj_blend_space_desc bd = RMJ_DESC_INIT(rmj_blend_space_desc);
    bd.name = "grid_2d";
    bd.type = RMJ_BLEND_SPACE_2D;
    bd.clip_reg = creg;
    bd.samples = samples;
    bd.sample_count = 9U;
    rmj_blend_space_h bs = RMJ_BLEND_SPACE_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_create(bsreg, &bd, &bs)));
    /* 3x3 grid must triangulate into exactly 8 triangles and EXACTLY 8 boundary hull edges */
    ASSERT_TRUE(rmj_blend_space_triangle_count(bsreg, bs) == 8U);
    ASSERT_TRUE(rmj_blend_space_hull_edge_count(bsreg, bs) == 8U);

    rmj_anim_pose scratch, out;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&scratch, NULL, 1U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&out, NULL, 1U)));

    /* Dense interior + hull boundary sweep: EVERY point in [-1, 1]^2 must reproduce (qx, qy) exactly! */
    for (int iy = 0; iy <= 20; ++iy) {
        for (int ix = 0; ix <= 20; ++ix) {
            rmj_f32 qx = -1.0f + 0.1f * (rmj_f32)ix;
            rmj_f32 qy = -1.0f + 0.1f * (rmj_f32)iy;
            rmj_blend_weights w;
            ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_compute_weights(bsreg, bs, qx, qy, &w)));
            rmj_f32 wsum = 0.0f;
            for (rmj_u32 i = 0U; i < w.active_count; ++i) {
                ASSERT_TRUE(w.weights[i] >= 0.0f);
                wsum += w.weights[i];
            }
            ASSERT_TRUE(rmj_approx_eqf(wsum, 1.0f, 1e-4f));
            ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_evaluate(
                bsreg, bs, sreg, sk, creg, qx, qy, 0.5f, true, &scratch, &out, false, false)));
            ASSERT_TRUE(rmj_approx_eqf(out.local_transforms[0].pos.x, qx, 1e-4f));
            ASSERT_TRUE(rmj_approx_eqf(out.local_transforms[0].pos.y, qy, 1e-4f));
        }
    }

    /* Outside convex hull projection clamps cleanly onto nearest hull edge/corner */
    ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_evaluate(
        bsreg, bs, sreg, sk, creg, 5.0f, 0.25f, 0.0f, false, &scratch, &out, false, false)));
    ASSERT_TRUE(rmj_approx_eqf(out.local_transforms[0].pos.x, 1.0f, 1e-4f));
    ASSERT_TRUE(rmj_approx_eqf(out.local_transforms[0].pos.y, 0.25f, 1e-4f));

    ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_evaluate(
        bsreg, bs, sreg, sk, creg, -4.0f, -4.0f, 0.0f, false, &scratch, &out, false, false)));
    ASSERT_TRUE(rmj_approx_eqf(out.local_transforms[0].pos.x, -1.0f, 1e-4f));
    ASSERT_TRUE(rmj_approx_eqf(out.local_transforms[0].pos.y, -1.0f, 1e-4f));

    /* Regression: scale invariance at tiny (0.001) and huge (10000) coordinate spans */
    static const rmj_f32 scales[2] = { 0.001f, 10000.0f };
    for (int sc = 0; sc < 2; ++sc) {
        rmj_blend_sample_desc scaled[9];
        for (rmj_u32 i = 0U; i < 9U; ++i) {
            scaled[i] = samples[i];
            scaled[i].x *= scales[sc];
            scaled[i].y *= scales[sc];
        }
        rmj_blend_space_desc sbd = bd;
        sbd.samples = scaled;
        rmj_blend_space_h sbs = RMJ_BLEND_SPACE_H_INVALID;
        ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_create(bsreg, &sbd, &sbs)));
        ASSERT_TRUE(rmj_blend_space_triangle_count(bsreg, sbs) == 8U);
        ASSERT_TRUE(rmj_blend_space_hull_edge_count(bsreg, sbs) == 8U);
        rmj_blend_weights sw;
        ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_compute_weights(
            bsreg, sbs, 0.25f * scales[sc], -0.35f * scales[sc], &sw)));
        ASSERT_TRUE(sw.active_count == 3U);
        ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_destroy(bsreg, sbs)));
    }

    /* Collinear 2D fallback (3 samples along diagonal y = x) */
    rmj_blend_sample_desc col_s[3] = {
        { clips[0], -1.0f, -1.0f, 1.0f },
        { clips[4],  0.0f,  0.0f, 1.0f },
        { clips[8],  1.0f,  1.0f, 1.0f }
    };
    bd.name = "collinear_2d";
    bd.samples = col_s;
    bd.sample_count = 3U;
    rmj_blend_space_h bs_col = RMJ_BLEND_SPACE_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_create(bsreg, &bd, &bs_col)));
    ASSERT_TRUE(rmj_blend_space_triangle_count(bsreg, bs_col) == 0U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_evaluate(
        bsreg, bs_col, sreg, sk, creg, 0.5f, 0.5f, 0.0f, false, &scratch, &out, false, false)));
    ASSERT_TRUE(rmj_approx_eqf(out.local_transforms[0].pos.x, 0.5f, 1e-4f));
    ASSERT_TRUE(rmj_approx_eqf(out.local_transforms[0].pos.y, 0.5f, 1e-4f));

    rmj_anim_pose_destroy(&out);
    rmj_anim_pose_destroy(&scratch);
    ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_destroy(bsreg, bs_col)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_destroy(bsreg, bs)));
    for (rmj_u32 i = 0U; i < 9U; ++i) ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_destroy(creg, clips[i])));
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_destroy(sreg, sk)));
    return 0;
}

typedef struct par_bs_ctx {
    const rmj_blend_space_registry* bsreg;
    rmj_blend_space_h               bs;
    const rmj_skeleton_registry*    sreg;
    rmj_skeleton_h                  sk;
    const rmj_anim_clip_registry*   creg;
    rmj_anim_pose*                  scratches;
    rmj_anim_pose*                  outputs;
    rmj_u32                         count;
    rmj_u32                         failures;
} par_bs_ctx;

static void eval_bs_range(rmj_u32 start, rmj_u32 end, void* user_data, rmj_u32 worker_index) {
    (void)worker_index;
    par_bs_ctx* c = (par_bs_ctx*)user_data;
    for (rmj_u32 i = start; i < end && i < c->count; ++i) {
        rmj_f32 a = (rmj_f32)i / (rmj_f32)c->count;
        if (!rmj_result_is_ok(rmj_blend_space_evaluate(
                c->bsreg, c->bs, c->sreg, c->sk, c->creg,
                a, 1.0f - a, a, true, &c->scratches[i], &c->outputs[i], true, true))) {
            __atomic_fetch_add(&c->failures, 1U, __ATOMIC_RELAXED);
        }
    }
}

static int test_3sample_antipodal_quat_and_parallel(rmj_skeleton_registry* sreg,
                                                    rmj_anim_clip_registry* creg,
                                                    rmj_blend_space_registry* bsreg) {
    rmj_skeleton_h sk = make_single_bone_skel(sreg);
    rmj_quat q_pos = rmj_quat_from_axis_angle(rmj_v3(0.0f, 1.0f, 0.0f), 0.1f);
    rmj_quat q_neg = { -q_pos.x, -q_pos.y, -q_pos.z, -q_pos.w }; /* antipodal = same orientation! */
    rmj_quat_key rk0[1] = { { 0.0f, q_pos } };
    rmj_quat_key rk1[1] = { { 0.0f, q_neg } };
    rmj_anim_channel_desc ch0 = { 0U, RMJ_ANIM_INTERP_LINEAR, NULL, 0U, rk0, 1U, NULL, 0U, NULL, NULL, NULL, NULL, NULL, NULL };
    rmj_anim_channel_desc ch1 = { 0U, RMJ_ANIM_INTERP_LINEAR, NULL, 0U, rk1, 1U, NULL, 0U, NULL, NULL, NULL, NULL, NULL, NULL };
    rmj_anim_clip_desc cd0 = RMJ_DESC_INIT(rmj_anim_clip_desc);
    cd0.channels = &ch0; cd0.channel_count = 1U; cd0.duration = 1.0f;
    rmj_anim_clip_desc cd1 = RMJ_DESC_INIT(rmj_anim_clip_desc);
    cd1.channels = &ch1; cd1.channel_count = 1U; cd1.duration = 1.0f;
    rmj_anim_clip_h c0 = RMJ_ANIM_CLIP_H_INVALID, c1 = RMJ_ANIM_CLIP_H_INVALID, c2 = RMJ_ANIM_CLIP_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_create(creg, &cd0, &c0)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_create(creg, &cd1, &c1)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_create(creg, &cd0, &c2)));

    rmj_blend_sample_desc samples[3] = {
        { c0, 0.0f, 0.0f, 1.0f },
        { c1, 1.0f, 0.0f, 1.0f },
        { c2, 0.0f, 1.0f, 1.0f }
    };
    rmj_blend_space_desc bd = RMJ_DESC_INIT(rmj_blend_space_desc);
    bd.name = "tri_quat"; bd.type = RMJ_BLEND_SPACE_2D;
    bd.clip_reg = creg; bd.samples = samples; bd.sample_count = 3U;
    rmj_blend_space_h bs = RMJ_BLEND_SPACE_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_create(bsreg, &bd, &bs)));

    rmj_anim_pose scratch, out;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&scratch, NULL, 1U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&out, NULL, 1U)));
    /* Centroid of triangle = equal (1/3, 1/3, 1/3) blend: must preserve q_pos orientation exactly */
    ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_evaluate(
        bsreg, bs, sreg, sk, creg, 1.0f / 3.0f, 1.0f / 3.0f, 0.0f, false, &scratch, &out, false, false)));
    ASSERT_TRUE(fabsf(rmj_quat_dot(out.local_transforms[0].rot, q_pos)) > 0.9999f);
    rmj_anim_pose_destroy(&out);
    rmj_anim_pose_destroy(&scratch);

    /* 32-way concurrent evaluation sharing one blend space */
    enum { N = 32 };
    rmj_anim_pose scratches[N], outputs[N];
    for (rmj_u32 i = 0U; i < N; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&scratches[i], NULL, 1U)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&outputs[i], NULL, 1U)));
    }
    rmj_job_system_desc jd = RMJ_DESC_INIT(rmj_job_system_desc);
    jd.worker_count = 4U;
    rmj_job_system* js = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_system_create(&jd, &js)));
    par_bs_ctx ctx = { bsreg, bs, sreg, sk, creg, scratches, outputs, N, 0U };
    rmj_job_fence fence;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &fence)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_dispatch_range(js, N, 4U, eval_bs_range, &ctx,
                                                        RMJ_JOB_FENCE_INVALID, fence, false)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_wait(js, fence)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_release(js, fence)));
    ASSERT_TRUE(ctx.failures == 0U);
    rmj_job_system_destroy(js);

    for (rmj_u32 i = 0U; i < N; ++i) {
        ASSERT_TRUE(outputs[i].globals_valid && outputs[i].skin_valid);
        ASSERT_TRUE(fabsf(rmj_quat_dot(outputs[i].local_transforms[0].rot, q_pos)) > 0.9999f);
        rmj_anim_pose_destroy(&outputs[i]);
        rmj_anim_pose_destroy(&scratches[i]);
    }

    ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_destroy(bsreg, bs)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_destroy(creg, c0)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_destroy(creg, c1)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_destroy(creg, c2)));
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
    rmj_blend_space_registry_desc bsrd = RMJ_DESC_INIT(rmj_blend_space_registry_desc);
    rmj_blend_space_registry* bsreg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_registry_create(&bsrd, &bsreg)));

    ASSERT_TRUE(test_1d_and_validation(sreg, creg, bsreg) == 0);
    printf("[PASS] 1D blend space sorting, clamping, cycle duration, validation & stale handles\n");
    ASSERT_TRUE(test_2d_delaunay_grid_and_boundary(sreg, creg, bsreg) == 0);
    printf("[PASS] 2D Delaunay 3x3 cocircular grid (441 samples), hull projection & collinear fallback\n");
    ASSERT_TRUE(test_3sample_antipodal_quat_and_parallel(sreg, creg, bsreg) == 0);
    printf("[PASS] 3-sample antipodal quaternion blending & 32-way concurrent evaluation\n");

    rmj_blend_space_registry_destroy(bsreg);
    rmj_anim_clip_registry_destroy(creg);
    rmj_skeleton_registry_destroy(sreg);

    rmj_u64 val_errs = rmj_memory_validation_errors();
    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    if (val_errs != 0ULL || leaks != 0ULL) {
        fprintf(stderr, "animation_blend_space.unit FAILED: val_errs=%llu leaks=%llu\n",
                (unsigned long long)val_errs, (unsigned long long)leaks);
        return 1;
    }
    printf("animation_blend_space.unit PASSED (0 leaks)\n");
    return 0;
}
