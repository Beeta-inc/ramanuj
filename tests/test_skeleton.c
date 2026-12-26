#include "ramanuj/animation/animation_pose.h"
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

static bool mat4_near_id(rmj_mat4 m, rmj_f32 eps) {
    rmj_mat4 id = rmj_mat4_id();
    for (int i = 0; i < 16; ++i) {
        if (fabsf(m.m[i] - id.m[i]) > eps) return false;
    }
    return true;
}

static int test_single_and_invalid_skeletons(rmj_skeleton_registry* reg) {
    /* 1-bone valid skeleton */
    rmj_bone_desc b1 = {
        .name = "Root",
        .parent_index = RMJ_BONE_NO_PARENT,
        .local_bind_pose = { rmj_v3(1.0f, 2.0f, 3.0f), rmj_quat_id(), rmj_v3(1.0f, 1.0f, 1.0f) },
        .has_inverse_bind = false
    };
    rmj_skeleton_desc sd = RMJ_DESC_INIT(rmj_skeleton_desc);
    sd.name = "Single";
    sd.bones = &b1;
    sd.bone_count = 1U;
    rmj_skeleton_h sk;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(reg, &sd, &sk)));
    ASSERT_TRUE(rmj_skeleton_bone_count(reg, sk) == 1U);
    ASSERT_TRUE(rmj_skeleton_find_bone(reg, sk, "Root") == 0U);
    ASSERT_TRUE(rmj_skeleton_find_bone(reg, sk, "Missing") == RMJ_BONE_INVALID);
    ASSERT_TRUE(strcmp(rmj_skeleton_get_name(reg, sk), "Single") == 0);

    /* Destroy & stale handle rejection + recreate */
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_destroy(reg, sk)));
    ASSERT_TRUE(!rmj_skeleton_is_valid(reg, sk));
    ASSERT_TRUE(rmj_skeleton_destroy(reg, sk) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(rmj_skeleton_bone_count(reg, sk) == 0U);
    rmj_mat4 tmp;
    ASSERT_TRUE(rmj_skeleton_eval_bind_pose(reg, sk, &tmp, 1U) == RMJ_ERR_STALE_HANDLE);

    rmj_skeleton_h sk2;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(reg, &sd, &sk2)));
    ASSERT_TRUE(rmj_skeleton_is_valid(reg, sk2) && !rmj_skeleton_is_valid(reg, sk));
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_destroy(reg, sk2)));

    /* Reject 0 bones */
    sd.bone_count = 0U;
    ASSERT_TRUE(rmj_skeleton_create(reg, &sd, &sk) == RMJ_ERR_INVALID_ARG);

    /* Reject out-of-bounds parent index */
    rmj_bone_desc bad_p = b1;
    bad_p.parent_index = 5U;
    sd.bones = &bad_p;
    sd.bone_count = 1U;
    ASSERT_TRUE(rmj_skeleton_create(reg, &sd, &sk) == RMJ_ERR_INVALID_ARG);

    /* Reject self-cycle */
    bad_p.parent_index = 0U;
    ASSERT_TRUE(rmj_skeleton_create(reg, &sd, &sk) == RMJ_ERR_INVALID_ARG);

    /* Reject 3-node cycle */
    rmj_bone_desc cyc[3] = {
        { "A", 2U, rmj_transform_id(), false, rmj_mat4_id() },
        { "B", 0U, rmj_transform_id(), false, rmj_mat4_id() },
        { "C", 1U, rmj_transform_id(), false, rmj_mat4_id() }
    };
    sd.bones = cyc;
    sd.bone_count = 3U;
    ASSERT_TRUE(rmj_skeleton_create(reg, &sd, &sk) == RMJ_ERR_INVALID_ARG);

    /* Reject duplicate bone names */
    rmj_bone_desc dup[2] = {
        { "Bone", RMJ_BONE_NO_PARENT, rmj_transform_id(), false, rmj_mat4_id() },
        { "Bone", 0U, rmj_transform_id(), false, rmj_mat4_id() }
    };
    sd.bones = dup;
    sd.bone_count = 2U;
    ASSERT_TRUE(rmj_skeleton_create(reg, &sd, &sk) == RMJ_ERR_INVALID_ARG);

    /* Reject zero quaternion & singular scale (auto-IBM impossible) */
    rmj_bone_desc zq = b1;
    zq.local_bind_pose.rot = (rmj_quat){ 0, 0, 0, 0 };
    sd.bones = &zq;
    sd.bone_count = 1U;
    ASSERT_TRUE(rmj_skeleton_create(reg, &sd, &sk) == RMJ_ERR_INVALID_ARG);

    rmj_bone_desc sg = b1;
    sg.local_bind_pose.scale = rmj_v3(1.0f, 0.0f, 1.0f);
    sd.bones = &sg;
    ASSERT_TRUE(rmj_skeleton_create(reg, &sd, &sk) == RMJ_ERR_INVALID_ARG);

    return 0;
}

static int test_out_of_order_hierarchy_and_ibm(rmj_skeleton_registry* reg, const rmj_allocator* alloc) {
    /* Intentionally store child at index 0, mid at index 1, root at index 2 */
    rmj_bone_desc bones[3] = {
        { "Hand",  1U, { rmj_v3(0.0f, 1.0f, 0.0f), rmj_quat_id(), rmj_v3(1, 1, 1) }, false, rmj_mat4_id() },
        { "Elbow", 2U, { rmj_v3(0.0f, 2.0f, 0.0f), rmj_quat_from_axis_angle(rmj_v3(0, 0, 1), RMJ_HALF_PI), rmj_v3(1, 1, 1) }, false, rmj_mat4_id() },
        { "Root",  RMJ_BONE_NO_PARENT, { rmj_v3(0.0f, 1.0f, 0.0f), rmj_quat_id(), rmj_v3(1, 1, 1) }, false, rmj_mat4_id() }
    };
    rmj_skeleton_desc sd = RMJ_DESC_INIT(rmj_skeleton_desc);
    sd.name = "OutOfOrderArm";
    sd.bones = bones;
    sd.bone_count = 3U;
    rmj_skeleton_h sk;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(reg, &sd, &sk)));

    const rmj_u32* topo = NULL;
    rmj_u32 cnt = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_get_topo_order(reg, sk, &topo, &cnt)));
    ASSERT_TRUE(cnt == 3U && topo[0] == 2U && topo[1] == 1U && topo[2] == 0U);

    rmj_anim_pose pose;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&pose, alloc, 3U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_reset_to_bind(&pose, reg, sk)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_eval(&pose, reg, sk, true)));

    /* Bind pose skin matrices MUST all equal Identity! */
    for (rmj_u32 i = 0U; i < 3U; ++i) {
        ASSERT_TRUE(mat4_near_id(pose.skin_matrices[i], 1e-4f));
    }
    /* Hand world pos: Root(0,1,0) + Elbow(0,2,0) rotated +90deg Z => Hand local (0,1,0) becomes (-1,0,0) -> (-1, 3, 0) */
    rmj_vec3 hand_pos = rmj_v3(pose.global_matrices[0].m[12],
                               pose.global_matrices[0].m[13],
                               pose.global_matrices[0].m[14]);
    ASSERT_TRUE(rmj_v3_approx_eq(hand_pos, rmj_v3(-1.0f, 3.0f, 0.0f), 1e-4f));

    /* Test pose blending (0 -> bind, 1 -> rotated root +90deg Y) */
    rmj_anim_pose pose_b, pose_mix;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&pose_b, alloc, 3U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&pose_mix, alloc, 3U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_copy(&pose_b, &pose)));
    pose_b.local_transforms[2].pos = rmj_v3(10.0f, 1.0f, 0.0f);
    pose_b.local_transforms[2].rot = rmj_quat_from_axis_angle(rmj_v3(0, 1, 0), RMJ_HALF_PI);
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_blend(&pose_mix, &pose, &pose_b, 0.5f)));
    ASSERT_TRUE(fabsf(pose_mix.local_transforms[2].pos.x - 5.0f) < 1e-4f);
    ASSERT_TRUE(rmj_anim_pose_blend(&pose_mix, &pose, &pose_b, NAN) == RMJ_ERR_INVALID_ARG);

    rmj_anim_pose_destroy(&pose_mix);
    rmj_anim_pose_destroy(&pose_b);
    rmj_anim_pose_destroy(&pose);
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_destroy(reg, sk)));
    return 0;
}

typedef struct par_eval_ctx {
    const rmj_skeleton_registry* reg;
    rmj_skeleton_h skel;
    rmj_anim_pose* poses;
    rmj_u32 bone_count;
} par_eval_ctx;

static void eval_range_fn(rmj_u32 start, rmj_u32 end, void* ud, rmj_u32 worker_idx) {
    (void)worker_idx;
    par_eval_ctx* c = (par_eval_ctx*)ud;
    for (rmj_u32 i = start; i < end; ++i) {
        (void)rmj_anim_pose_eval(&c->poses[i], c->reg, c->skel, true);
    }
}

static int test_large_skeletons_and_parallel_eval(rmj_skeleton_registry* reg, const rmj_allocator* alloc) {
    /* 100-bone and 400-bone chain tests + parallel pose evaluation across worker pool */
    const rmj_u32 counts[2] = { 100U, 400U };
    char names[400][16];
    rmj_bone_desc bones[400];
    for (int ci = 0; ci < 2; ++ci) {
        rmj_u32 n = counts[ci];
        for (rmj_u32 i = 0U; i < n; ++i) {
            snprintf(names[i], sizeof(names[i]), "bone_%u", i);
            bones[i].name = names[i];
            bones[i].parent_index = (i == 0U) ? RMJ_BONE_NO_PARENT : (i - 1U);
            bones[i].local_bind_pose = (rmj_transform){ rmj_v3(0.0f, 0.1f, 0.0f), rmj_quat_id(), rmj_v3(1, 1, 1) };
            bones[i].has_inverse_bind = false;
            bones[i].inverse_bind_matrix = rmj_mat4_id();
        }
        rmj_skeleton_desc sd = RMJ_DESC_INIT(rmj_skeleton_desc);
        sd.name = (ci == 0) ? "Chain100" : "Chain400";
        sd.bones = bones;
        sd.bone_count = n;
        rmj_skeleton_h sk;
        ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(reg, &sd, &sk)));
        ASSERT_TRUE(rmj_skeleton_find_bone(reg, sk, "bone_99") == 99U);
        ASSERT_TRUE(rmj_skeleton_find_bone_by_id(reg, sk, rmj_bone_id_hash("bone_0")) == 0U);

        rmj_anim_pose pose;
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&pose, alloc, n)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_reset_to_bind(&pose, reg, sk)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_eval(&pose, reg, sk, true)));
        ASSERT_TRUE(fabsf(pose.global_matrices[n - 1U].m[13] - (rmj_f32)n * 0.1f) < 1e-2f);
        ASSERT_TRUE(mat4_near_id(pose.skin_matrices[n - 1U], 1e-3f));
        rmj_anim_pose_destroy(&pose);

        if (ci == 0) {
            /* Evaluate 32 independent poses concurrently on job system */
            rmj_job_system* js = NULL;
            rmj_job_system_desc jd = RMJ_DESC_INIT(rmj_job_system_desc);
            jd.alloc = alloc;
            jd.worker_count = 3U;
            ASSERT_TRUE(rmj_result_is_ok(rmj_job_system_create(&jd, &js)));

            rmj_anim_pose poses[32];
            for (rmj_u32 p = 0U; p < 32U; ++p) {
                ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&poses[p], alloc, n)));
                ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_reset_to_bind(&poses[p], reg, sk)));
                poses[p].local_transforms[0].pos.x = (rmj_f32)p;
            }
            par_eval_ctx pctx = { reg, sk, poses, n };
            rmj_job_fence fence;
            ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &fence)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_job_dispatch_range(js, 32U, 4U, eval_range_fn, &pctx,
                                                                RMJ_JOB_FENCE_INVALID, fence, false)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_job_wait(js, fence)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_release(js, fence)));
            for (rmj_u32 p = 0U; p < 32U; ++p) {
                ASSERT_TRUE(poses[p].globals_valid && poses[p].skin_valid);
                ASSERT_TRUE(fabsf(poses[p].global_matrices[n - 1U].m[12] - (rmj_f32)p) < 1e-3f);
                rmj_anim_pose_destroy(&poses[p]);
            }
            rmj_job_system_destroy(js);
        }

        ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_destroy(reg, sk)));
    }
    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_log_init()));
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));
    const rmj_allocator* alloc = rmj_memory_default_allocator();

    rmj_skeleton_registry* reg = NULL;
    rmj_skeleton_registry_desc rd = RMJ_DESC_INIT(rmj_skeleton_registry_desc);
    rd.alloc = alloc;
    rd.max_skeletons = 16U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_registry_create(&rd, &reg)));

    ASSERT_TRUE(test_single_and_invalid_skeletons(reg) == 0);
    printf("[PASS] skeleton 1-bone, stale handle, recreate & invalid/cycle/dup/singular rejection\n");

    ASSERT_TRUE(test_out_of_order_hierarchy_and_ibm(reg, alloc) == 0);
    printf("[PASS] out-of-order topo evaluation, auto-IBM identity & pose SLERP blending\n");

    ASSERT_TRUE(test_large_skeletons_and_parallel_eval(reg, alloc) == 0);
    printf("[PASS] 100-bone/400-bone hierarchies & concurrent multi-instance pose evaluation\n");

    rmj_skeleton_registry_destroy(reg);
    rmj_u64 val_errs = rmj_memory_validation_errors();
    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    ASSERT_TRUE(val_errs == 0ULL && leaks == 0ULL);
    printf("All skeleton tests passed!\n");
    return 0;
}
