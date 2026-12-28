#include "ramanuj/ai/ai_core.h"
#include "ramanuj/ai/crowd.h"
#include "ramanuj/ai/navmesh.h"
#include "ramanuj/core/alloc.h"
#include "ramanuj/core/log.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/jobs/jobs.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

typedef struct jobs_par_ctx {
    rmj_job_system* js;
} jobs_par_ctx;

typedef struct jobs_range_wrap {
    rmj_crowd_range_fn fn;
    void*              user_data;
} jobs_range_wrap;

static void range_trampoline(rmj_u32 start, rmj_u32 end, void* ud, rmj_u32 worker_index) {
    jobs_range_wrap* w = (jobs_range_wrap*)ud;
    w->fn(start, end, w->user_data, worker_index);
}

static rmj_result jobs_parallel_for(void* ctx, rmj_u32 count, rmj_u32 batch_size,
                                    rmj_crowd_range_fn fn, void* user_data) {
    jobs_par_ctx* jc = (jobs_par_ctx*)ctx;
    rmj_job_fence fence = RMJ_JOB_FENCE_INVALID;
    rmj_result r = rmj_job_fence_create(jc->js, &fence);
    if (!rmj_result_is_ok(r)) return r;
    jobs_range_wrap wrap = { fn, user_data };
    r = rmj_job_dispatch_range(jc->js, count, batch_size, range_trampoline, &wrap,
                               RMJ_JOB_FENCE_INVALID, fence, false);
    if (rmj_result_is_ok(r)) {
        r = rmj_job_wait(jc->js, fence);
    }
    (void)rmj_job_fence_release(jc->js, fence);
    return r;
}

static double ns_to_ms(rmj_u64 ns) { return (double)ns * 1e-6; }
static double ns_to_us(rmj_u64 ns) { return (double)ns * 1e-3; }

static rmj_navmesh* build_grid_navmesh(rmj_u32 side, rmj_u64* out_build_ns) {
    const rmj_allocator* a = rmj_memory_default_allocator();
    rmj_u32 vc = (side + 1U) * (side + 1U);
    rmj_u32 pc = side * side;
    rmj_vec3* verts = (rmj_vec3*)rmj_alloc_aligned(a, sizeof(rmj_vec3) * vc, _Alignof(rmj_vec3),
                                                   RMJ_ALLOC_SCRATCH, RMJ_MEM_TEST);
    rmj_u32* idx = (rmj_u32*)rmj_alloc_aligned(a, sizeof(rmj_u32) * pc * 4U, _Alignof(rmj_u32),
                                               RMJ_ALLOC_SCRATCH, RMJ_MEM_TEST);
    rmj_nav_poly_desc* polys = (rmj_nav_poly_desc*)rmj_alloc_aligned(
        a, sizeof(rmj_nav_poly_desc) * pc, _Alignof(rmj_nav_poly_desc),
        RMJ_ALLOC_SCRATCH, RMJ_MEM_TEST);
    if (!verts || !idx || !polys) abort();

    for (rmj_u32 z = 0U; z <= side; ++z) {
        for (rmj_u32 x = 0U; x <= side; ++x) {
            verts[z * (side + 1U) + x] = rmj_v3((rmj_f32)x * 4.0f, 0.0f, (rmj_f32)z * 4.0f);
        }
    }
    for (rmj_u32 z = 0U; z < side; ++z) {
        for (rmj_u32 x = 0U; x < side; ++x) {
            rmj_u32 pi = z * side + x;
            rmj_u32* q = &idx[pi * 4U];
            q[0] = z * (side + 1U) + x;
            q[1] = z * (side + 1U) + x + 1U;
            q[2] = (z + 1U) * (side + 1U) + x + 1U;
            q[3] = (z + 1U) * (side + 1U) + x;
            polys[pi] = (rmj_nav_poly_desc){ q, 4U, 1U, ((x + z) % 5U == 0U) ? 2.5f : 1.0f };
        }
    }
    rmj_nav_link_desc link = {
        { 2.0f, 0.0f, 2.0f },
        { (rmj_f32)side * 4.0f - 2.0f, 0.0f, (rmj_f32)side * 4.0f - 2.0f },
        1.0f, 0.0f, 1U, 1U, true
    };
    rmj_navmesh_desc nd = RMJ_DESC_INIT(rmj_navmesh_desc);
    nd.vertices = verts; nd.vertex_count = vc;
    nd.polys = polys; nd.poly_count = pc;
    nd.links = &link; nd.link_count = 1U;
    rmj_navmesh* nav = NULL;
    rmj_u64 t0 = rmj_platform_time_ns();
    if (!rmj_result_is_ok(rmj_navmesh_create(&nd, &nav))) abort();
    if (out_build_ns) *out_build_ns = rmj_platform_time_ns() - t0;

    rmj_free_aligned(a, verts, sizeof(rmj_vec3) * vc, RMJ_ALLOC_SCRATCH, RMJ_MEM_TEST);
    rmj_free_aligned(a, idx,   sizeof(rmj_u32) * pc * 4U, RMJ_ALLOC_SCRATCH, RMJ_MEM_TEST);
    rmj_free_aligned(a, polys, sizeof(rmj_nav_poly_desc) * pc, RMJ_ALLOC_SCRATCH, RMJ_MEM_TEST);
    return nav;
}

static void bench_crowd_config(const rmj_navmesh* nav, rmj_u32 agent_count,
                               rmj_ai_lod lod_mode, rmj_u32 workers, rmj_u32 iters) {
    rmj_crowd_desc cd = RMJ_DESC_INIT(rmj_crowd_desc);
    cd.navmesh = nav;
    cd.max_agents = agent_count;
    cd.spatial_cell_size = 4.0f;
    cd.max_avoid_neighbors = 16U;
    rmj_crowd* crowd = NULL;
    if (!rmj_result_is_ok(rmj_crowd_create(&cd, &crowd))) abort();

    rmj_u32 grid_side = (rmj_u32)ceil(sqrt((double)agent_count));
    for (rmj_u32 i = 0U; i < agent_count; ++i) {
        rmj_u32 gx = i % grid_side;
        rmj_u32 gz = i / grid_side;
        rmj_crowd_agent_desc ad = { 0 };
        ad.position = rmj_v3(12.0f + (rmj_f32)gx * 2.2f, 0.0f, 12.0f + (rmj_f32)gz * 2.2f);
        ad.radius = 0.4f;
        ad.max_speed = 3.5f;
        ad.neighbor_dist = 6.0f;
        rmj_crowd_agent_h h = RMJ_CROWD_AGENT_INVALID;
        if (!rmj_result_is_ok(rmj_crowd_agent_add(crowd, &ad, &h))) abort();
        (void)rmj_crowd_agent_set_lod_override(crowd, h, lod_mode, true);
        rmj_vec3 goal = rmj_v3(110.0f - (rmj_f32)gx * 1.5f, 0.0f, 110.0f - (rmj_f32)gz * 1.5f);
        (void)rmj_crowd_agent_set_goal(crowd, h, goal);
    }

    rmj_job_system* js = NULL;
    jobs_par_ctx jctx = { NULL };
    if (workers > 1U) {
        rmj_job_system_desc jsd = RMJ_DESC_INIT(rmj_job_system_desc);
        jsd.worker_count = workers - 1U; /* Calling thread helps via rmj_job_wait */
        if (!rmj_result_is_ok(rmj_job_system_create(&jsd, &js))) abort();
        jctx.js = js;
    }

    rmj_u32 bsz = (agent_count + workers * 2U - 1U) / (workers * 2U);
    if (bsz < 32U) bsz = 32U;
    if (bsz > 256U) bsz = 256U;
    rmj_u64 t0 = rmj_platform_time_ns();
    for (rmj_u32 it = 0U; it < iters; ++it) {
        rmj_result r = (workers > 1U)
            ? rmj_crowd_update_parallel(crowd, NULL, 0U, 1.0f / 60.0f, jobs_parallel_for, &jctx, bsz)
            : rmj_crowd_update(crowd, NULL, 0U, 1.0f / 60.0f);
        if (!rmj_result_is_ok(r)) abort();
    }
    rmj_u64 elapsed = rmj_platform_time_ns() - t0;
    rmj_crowd_stats st;
    rmj_crowd_get_stats(crowd, &st);
    static const char* k_lod_names[RMJ_AI_LOD_COUNT] = { "FULL", "REDUCED", "MACRO", "DORMANT" };
    printf("crowd agents=%4u lod=%-7s workers=%u: %.3f ms/tick (%.2f us/agent, checks=%llu, mem=%zu B)\n",
           agent_count, k_lod_names[lod_mode], workers,
           ns_to_ms(elapsed) / (double)iters,
           ns_to_us(elapsed) / ((double)iters * (double)agent_count),
           (unsigned long long)st.neighbor_checks, st.memory_bytes);

    if (js) rmj_job_system_destroy(js);
    rmj_crowd_destroy(crowd);
}

int main(void) {
    if (!rmj_result_is_ok(rmj_memory_init())) return 1;
    rmj_log_set_level(RMJ_LOG_WARN);

    rmj_u64 build_ns = 0U;
    rmj_navmesh* nav = build_grid_navmesh(32U, &build_ns); /* 1024 polys, 128m x 128m */
    printf("navmesh 32x32 (1024 polys, hashed adj + XZ grid + link CSR): build=%.3f ms\n", ns_to_ms(build_ns));

    rmj_nav_waypoint wps[64];
    rmj_u32 cnt = 0U;
    rmj_f32 cost = 0.0f;
    rmj_u64 t0 = rmj_platform_time_ns();
    const rmj_u32 pq = 200U;
    for (rmj_u32 i = 0U; i < pq; ++i) {
        rmj_f32 off = (rmj_f32)(i % 10U) * 2.0f;
        rmj_result r = rmj_navmesh_find_path(nav, rmj_v3(6.0f + off, 0.0f, 6.0f),
                                             rmj_v3(120.0f - off, 0.0f, 120.0f),
                                             NULL, wps, 64U, &cnt, &cost);
        if (!rmj_result_is_ok(r) && r != RMJ_ERR_CAPACITY) abort();
    }
    printf("astar+funnel (1024 polys, avg): %.2f us/query\n",
           ns_to_us(rmj_platform_time_ns() - t0) / (double)pq);

    const rmj_u32 workers_list[4] = { 1U, 2U, 4U, 6U };
    for (rmj_u32 i = 0U; i < 4U; ++i) {
        bench_crowd_config(nav, 512U, RMJ_AI_LOD_FULL, workers_list[i], 25U);
    }
    bench_crowd_config(nav, 512U, RMJ_AI_LOD_REDUCED, 4U, 25U);
    bench_crowd_config(nav, 512U, RMJ_AI_LOD_MACRO,   4U, 25U);
    bench_crowd_config(nav, 512U, RMJ_AI_LOD_DORMANT, 4U, 25U);
    bench_crowd_config(nav, 1024U, RMJ_AI_LOD_FULL,   4U, 15U);
    bench_crowd_config(nav, 1024U, RMJ_AI_LOD_FULL,   1U, 15U);

    rmj_navmesh_destroy(nav);
    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_u64 val_errs = rmj_memory_validation_errors();
    rmj_memory_shutdown();
    return (leaks == 0U && val_errs == 0U) ? 0 : 1;
}
