#include "ramanuj/core/alloc.h"
#include "ramanuj/core/log.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/jobs/jobs.h"
#include "ramanuj/physics/physics.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static double ns_to_ms(rmj_u64 ns) { return (double)ns * 1e-6; }
static double ns_to_us(rmj_u64 ns) { return (double)ns * 1e-3; }

static rmj_result jobs_parallel_for(void* ctx, rmj_u32 count, rmj_u32 batch_size,
                                    rmj_phys_range_fn fn, void* user_data) {
    rmj_job_system* js = (rmj_job_system*)ctx;
    rmj_job_fence f = RMJ_JOB_FENCE_INVALID;
    rmj_result r = rmj_job_fence_create(js, &f);
    if (!rmj_result_is_ok(r)) return r;
    r = rmj_job_dispatch_range(js, count, batch_size, fn, user_data,
                               RMJ_JOB_FENCE_INVALID, f, false);
    rmj_result wr = rmj_job_wait(js, f);
    (void)rmj_job_fence_release(js, f);
    return rmj_result_is_ok(r) ? wr : r;
}

static int cmp_u64(const void* a, const void* b) {
    rmj_u64 x = *(const rmj_u64*)a;
    rmj_u64 y = *(const rmj_u64*)b;
    return (x > y) - (x < y);
}

static rmj_u32 lcg_next(rmj_u32* state) {
    *state = (*state * 1664525U) + 1013904223U;
    return *state;
}

static rmj_f32 lcg_unit(rmj_u32* state) {
    return (rmj_f32)(lcg_next(state) >> 8) * (1.0f / 16777216.0f);
}

static void bench_body_count(rmj_u32 dynamic_count, rmj_u32 steps, rmj_u32 workers) {
    const rmj_allocator* a = rmj_memory_default_allocator();
    rmj_job_system* js = NULL;
    if (workers > 1U) {
        rmj_job_system_desc jd = RMJ_DESC_INIT(rmj_job_system_desc);
        jd.worker_count = workers;
        if (!rmj_result_is_ok(rmj_job_system_create(&jd, &js))) abort();
    }

    rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
    wd.max_bodies = dynamic_count + 32U;
    wd.max_joints = 32U;
    wd.max_vehicles = 4U;
    wd.solver_iterations = 8U;
    rmj_physics_world* w = NULL;
    if (!rmj_result_is_ok(rmj_physics_create(&wd, &w))) abort();

    /* Ground plane */
    rmj_phys_body_desc gd = RMJ_DESC_INIT(rmj_phys_body_desc);
    gd.type = RMJ_PHYS_BODY_STATIC;
    gd.shape.type = RMJ_PHYS_SHAPE_PLANE;
    gd.shape.leaf.data.plane.normal = rmj_v3(0.0f, 1.0f, 0.0f);
    gd.shape.leaf.data.plane.distance = 0.0f;
    gd.friction = 0.6f;
    rmj_phys_body_h ground;
    if (!rmj_result_is_ok(rmj_physics_body_create(w, &gd, &ground))) abort();

    /* Static heightfield patch for mixed broadphase + terrain query coverage */
    enum { HF_N = 16 };
    rmj_f32 heights[HF_N * HF_N];
    for (int z = 0; z < HF_N; ++z) {
        for (int x = 0; x < HF_N; ++x) {
            heights[z * HF_N + x] = 0.25f * sinf((rmj_f32)x * 0.4f) * cosf((rmj_f32)z * 0.4f);
        }
    }
    rmj_phys_body_desc hfd = RMJ_DESC_INIT(rmj_phys_body_desc);
    hfd.type = RMJ_PHYS_BODY_STATIC;
    hfd.position = rmj_v3(-16.0f, 0.35f, -16.0f);
    hfd.shape.type = RMJ_PHYS_SHAPE_HEIGHTFIELD;
    hfd.shape.leaf.data.heightfield.heights = heights;
    hfd.shape.leaf.data.heightfield.width = HF_N;
    hfd.shape.leaf.data.heightfield.depth = HF_N;
    hfd.shape.leaf.data.heightfield.cell_size_x = 2.0f;
    hfd.shape.leaf.data.heightfield.cell_size_z = 2.0f;
    hfd.shape.leaf.data.heightfield.height_scale = 1.0f;
    rmj_phys_body_h hf_body;
    if (!rmj_result_is_ok(rmj_physics_body_create(w, &hfd, &hf_body))) abort();

    /* Spawn mixed spheres/boxes in spaced clusters with vertical layers */
    rmj_u32 rng = 0xB3000001U ^ dynamic_count;
    rmj_u32 cols = (rmj_u32)ceil(sqrt((double)dynamic_count / 2.0));
    if (cols < 1U) cols = 1U;
    rmj_f32 spacing = 1.35f;
    rmj_f32 half_span = (rmj_f32)cols * spacing * 0.5f;

    for (rmj_u32 i = 0U; i < dynamic_count; ++i) {
        rmj_u32 layer = i / (cols * cols);
        rmj_u32 rem = i % (cols * cols);
        rmj_u32 gx = rem % cols;
        rmj_u32 gz = rem / cols;
        rmj_phys_body_desc bd = RMJ_DESC_INIT(rmj_phys_body_desc);
        bd.type = RMJ_PHYS_BODY_DYNAMIC;
        bd.position = rmj_v3(
            (rmj_f32)gx * spacing - half_span + (lcg_unit(&rng) - 0.5f) * 0.1f,
            1.0f + (rmj_f32)layer * 1.4f + lcg_unit(&rng) * 0.4f,
            (rmj_f32)gz * spacing - half_span + (lcg_unit(&rng) - 0.5f) * 0.1f);
        if ((i & 1U) == 0U) {
            bd.shape.type = RMJ_PHYS_SHAPE_SPHERE;
            bd.shape.leaf.data.sphere.radius = 0.45f;
        } else {
            bd.shape.type = RMJ_PHYS_SHAPE_BOX;
            bd.shape.leaf.data.box.half_extents = rmj_v3(0.4f, 0.4f, 0.4f);
        }
        bd.mass = 1.0f + lcg_unit(&rng) * 2.0f;
        bd.friction = 0.5f;
        bd.restitution = 0.05f;
        bd.allow_sleep = true;
        rmj_phys_body_h bh;
        if (!rmj_result_is_ok(rmj_physics_body_create(w, &bd, &bh))) abort();
    }

    /* 10-link joint chain on the perimeter */
    rmj_phys_body_desc anc_d = RMJ_DESC_INIT(rmj_phys_body_desc);
    anc_d.type = RMJ_PHYS_BODY_STATIC;
    anc_d.position = rmj_v3(half_span + 6.0f, 12.0f, 0.0f);
    anc_d.shape.type = RMJ_PHYS_SHAPE_SPHERE;
    anc_d.shape.leaf.data.sphere.radius = 0.25f;
    rmj_phys_body_h prev_b;
    if (!rmj_result_is_ok(rmj_physics_body_create(w, &anc_d, &prev_b))) abort();
    for (int k = 0; k < 10; ++k) {
        rmj_phys_body_desc ld = RMJ_DESC_INIT(rmj_phys_body_desc);
        ld.type = RMJ_PHYS_BODY_DYNAMIC;
        ld.position = rmj_v3(half_span + 6.4f + (rmj_f32)k * 0.8f, 12.0f, 0.0f);
        ld.shape.type = RMJ_PHYS_SHAPE_BOX;
        ld.shape.leaf.data.box.half_extents = rmj_v3(0.35f, 0.15f, 0.15f);
        ld.mass = (k == 9) ? 10.0f : 1.0f;
        ld.allow_sleep = false;
        rmj_phys_body_h link_b;
        if (!rmj_result_is_ok(rmj_physics_body_create(w, &ld, &link_b))) abort();
        rmj_phys_joint_desc jd = RMJ_DESC_INIT(rmj_phys_joint_desc);
        jd.type = RMJ_PHYS_JOINT_BALL_SOCKET;
        jd.body_a = prev_b;
        jd.body_b = link_b;
        jd.local_anchor_a = (k == 0) ? rmj_v3(0.0f, 0.0f, 0.0f) : rmj_v3(0.4f, 0.0f, 0.0f);
        jd.local_anchor_b = rmj_v3(-0.4f, 0.0f, 0.0f);
        jd.collide_connected = false;
        rmj_phys_joint_h jh;
        if (!rmj_result_is_ok(rmj_physics_joint_create(w, &jd, &jh))) abort();
        prev_b = link_b;
    }

    /* 1 raycast drivetrain vehicle off to the side */
    rmj_phys_body_desc cd = RMJ_DESC_INIT(rmj_phys_body_desc);
    cd.type = RMJ_PHYS_BODY_DYNAMIC;
    cd.position = rmj_v3(-half_span - 8.0f, 1.5f, 0.0f);
    cd.shape.type = RMJ_PHYS_SHAPE_BOX;
    cd.shape.leaf.data.box.half_extents = rmj_v3(0.9f, 0.4f, 2.0f);
    cd.mass = 1200.0f;
    cd.allow_sleep = false;
    rmj_phys_body_h chassis;
    if (!rmj_result_is_ok(rmj_physics_body_create(w, &cd, &chassis))) abort();
    rmj_phys_vehicle_desc vd = RMJ_DESC_INIT(rmj_phys_vehicle_desc);
    vd.chassis = chassis;
    vd.wheel_count = 4U;
    vd.enable_ackermann = true;
    vd.anti_roll_stiffness = 4000.0f;
    vd.drivetrain.enabled = true;
    const rmj_vec3 hps[4] = {
        { -0.85f, -0.25f, -1.35f }, { 0.85f, -0.25f, -1.35f },
        { -0.85f, -0.25f,  1.35f }, { 0.85f, -0.25f,  1.35f }
    };
    for (int k = 0; k < 4; ++k) {
        vd.wheels[k].hardpoint_local = hps[k];
        vd.wheels[k].rest_length = 0.5f;
        vd.wheels[k].wheel_radius = 0.35f;
        vd.wheels[k].suspension_stiffness = 28000.0f;
        vd.wheels[k].suspension_damping = 4200.0f;
        vd.wheels[k].max_force = 20000.0f;
        vd.wheels[k].tire_grip = 1.6f;
        vd.wheels[k].steerable = (k < 2);
        vd.wheels[k].driven = (k >= 2);
    }
    rmj_phys_vehicle_h vh;
    if (!rmj_result_is_ok(rmj_physics_vehicle_create(w, &vd, &vh))) abort();
    rmj_phys_vehicle_input vi = { 0 };
    vi.throttle = 0.6f;
    vi.steer_rad = 0.08f;
    (void)rmj_physics_vehicle_set_input(w, vh, &vi);

    rmj_u64* step_ns = (rmj_u64*)rmj_alloc_aligned(a, sizeof(rmj_u64) * steps, _Alignof(rmj_u64),
                                                   RMJ_ALLOC_SCRATCH, RMJ_MEM_TEST);
    if (!step_ns) abort();

    rmj_u64 sum_ns = 0U;
    rmj_f32 peak_joint_err = 0.0f;
    rmj_u64 ov_c = 0U, ov_e = 0U, ov_d = 0U, ov_p = 0U, ov_b = 0U;
    rmj_physics_stats st = { 0 };
    const rmj_f32 dt = 1.0f / 60.0f;
    for (rmj_u32 s = 0U; s < steps; ++s) {
        rmj_u64 t0 = rmj_platform_time_ns();
        rmj_result sr = (workers > 1U)
            ? rmj_physics_step_parallel(w, dt, jobs_parallel_for, js)
            : rmj_physics_step(w, dt);
        if (!rmj_result_is_ok(sr)) abort();
        rmj_u64 el = rmj_platform_time_ns() - t0;
        step_ns[s] = el;
        sum_ns += el;
        rmj_physics_get_stats(w, &st);
        if (st.max_joint_error > peak_joint_err) peak_joint_err = st.max_joint_error;
        ov_c += st.overflow_contacts;
        ov_e += st.overflow_events;
        ov_d += st.overflow_destruct;
        ov_p += st.overflow_pairs;
        ov_b += st.overflow_bvh;
    }

    qsort(step_ns, steps, sizeof(rmj_u64), cmp_u64);
    rmj_u64 p95 = step_ns[(steps * 95U) / 100U];
    rmj_u64 mx = step_ns[steps - 1U];

    /* Raycast batch */
    const rmj_u32 rq = 512U;
    rmj_u32 hits = 0U;
    rmj_u64 rt0 = rmj_platform_time_ns();
    for (rmj_u32 i = 0U; i < rq; ++i) {
        rmj_f32 rx = (lcg_unit(&rng) - 0.5f) * half_span * 2.0f;
        rmj_f32 rz = (lcg_unit(&rng) - 0.5f) * half_span * 2.0f;
        rmj_phys_ray_hit hit;
        if (rmj_result_is_ok(rmj_physics_raycast(w, rmj_v3(rx, 20.0f, rz), rmj_v3(0.0f, -1.0f, 0.0f),
                                                 40.0f, RMJ_PHYS_LAYER_ALL, RMJ_PHYS_BODY_INVALID, &hit)) &&
            hit.hit) {
            hits++;
        }
    }
    rmj_u64 ray_el = rmj_platform_time_ns() - rt0;

    rmj_f32 sleep_pct = (st.dynamic_count > 0U)
        ? (100.0f * (rmj_f32)st.sleeping_count / (rmj_f32)st.dynamic_count) : 0.0f;
    printf("drop bodies=%5u w=%u steps=%3u: avg=%.3f ms p95=%.3f ms max=%.3f ms | pairs=%u contacts=%u "
           "isl=%u(max=%u) sleep=%.1f%% dbvt_h=%u/%u jerr=%.4f ov=%llu/%llu/%llu/%llu/%llu | ray=%.2f us/q (%u/%u hits)\n",
           dynamic_count, workers, steps,
           ns_to_ms(sum_ns) / (double)steps,
           ns_to_ms(p95),
           ns_to_ms(mx),
           st.broadphase_pairs, st.active_contacts,
           st.island_count, st.max_island_size,
           (double)sleep_pct,
           st.dbvt_height_dynamic, st.dbvt_height_static,
           (double)peak_joint_err,
           (unsigned long long)ov_c, (unsigned long long)ov_e,
           (unsigned long long)ov_d, (unsigned long long)ov_p, (unsigned long long)ov_b,
           ns_to_us(ray_el) / (double)rq, hits, rq);

    rmj_free_aligned(a, step_ns, sizeof(rmj_u64) * steps, RMJ_ALLOC_SCRATCH, RMJ_MEM_TEST);
    rmj_physics_destroy(w);
    if (js) rmj_job_system_destroy(js);
}

static void bench_multi_island_parallel(rmj_u32 workers, rmj_u32 steps) {
    const rmj_u32 stack_count = 64U;
    const rmj_u32 stack_h = 5U;
    const rmj_u32 chain_count = 24U;
    const rmj_u32 chain_len = 8U;
    const rmj_allocator* a = rmj_memory_default_allocator();
    rmj_job_system* js = NULL;
    if (workers > 1U) {
        rmj_job_system_desc jd = RMJ_DESC_INIT(rmj_job_system_desc);
        jd.worker_count = workers;
        if (!rmj_result_is_ok(rmj_job_system_create(&jd, &js))) abort();
    }

    rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
    wd.max_bodies = stack_count * stack_h + chain_count * (chain_len + 1U) + 16U;
    wd.max_joints = chain_count * chain_len + 16U;
    wd.solver_iterations = 24U;
    rmj_physics_world* w = NULL;
    if (!rmj_result_is_ok(rmj_physics_create(&wd, &w))) abort();

    rmj_phys_body_desc gd = RMJ_DESC_INIT(rmj_phys_body_desc);
    gd.type = RMJ_PHYS_BODY_STATIC;
    gd.shape.type = RMJ_PHYS_SHAPE_PLANE;
    gd.shape.leaf.data.plane.normal = rmj_v3(0.0f, 1.0f, 0.0f);
    gd.friction = 0.7f;
    rmj_phys_body_h ground;
    if (!rmj_result_is_ok(rmj_physics_body_create(w, &gd, &ground))) abort();

    for (rmj_u32 si = 0U; si < stack_count; ++si) {
        rmj_f32 bx = (rmj_f32)(si % 8U) * 4.0f - 14.0f;
        rmj_f32 bz = (rmj_f32)(si / 8U) * 4.0f - 14.0f;
        for (rmj_u32 h = 0U; h < stack_h; ++h) {
            rmj_phys_body_desc bd = RMJ_DESC_INIT(rmj_phys_body_desc);
            bd.type = RMJ_PHYS_BODY_DYNAMIC;
            bd.shape.type = RMJ_PHYS_SHAPE_BOX;
            bd.shape.leaf.data.box.half_extents = rmj_v3(0.45f, 0.45f, 0.45f);
            bd.position = rmj_v3(bx, 0.46f + (rmj_f32)h * 0.91f, bz);
            bd.mass = 1.0f;
            bd.friction = 0.7f;
            bd.allow_sleep = false;
            rmj_phys_body_h bh;
            if (!rmj_result_is_ok(rmj_physics_body_create(w, &bd, &bh))) abort();
        }
    }

    for (rmj_u32 ci = 0U; ci < chain_count; ++ci) {
        rmj_f32 cx = (rmj_f32)(ci % 6U) * 10.0f - 25.0f;
        rmj_f32 cz = 22.0f + (rmj_f32)(ci / 6U) * 4.0f;
        rmj_phys_body_desc ad = RMJ_DESC_INIT(rmj_phys_body_desc);
        ad.type = RMJ_PHYS_BODY_STATIC;
        ad.position = rmj_v3(cx, 12.0f, cz);
        ad.shape.type = RMJ_PHYS_SHAPE_SPHERE;
        ad.shape.leaf.data.sphere.radius = 0.2f;
        rmj_phys_body_h prev;
        if (!rmj_result_is_ok(rmj_physics_body_create(w, &ad, &prev))) abort();
        for (rmj_u32 k = 0U; k < chain_len; ++k) {
            rmj_phys_body_desc ld = RMJ_DESC_INIT(rmj_phys_body_desc);
            ld.type = RMJ_PHYS_BODY_DYNAMIC;
            ld.position = rmj_v3(cx + 0.4f + (rmj_f32)k * 0.8f, 12.0f, cz);
            ld.shape.type = RMJ_PHYS_SHAPE_BOX;
            ld.shape.leaf.data.box.half_extents = rmj_v3(0.35f, 0.12f, 0.12f);
            ld.mass = (k + 1U == chain_len) ? 8.0f : 1.0f;
            ld.allow_sleep = false;
            rmj_phys_body_h link;
            if (!rmj_result_is_ok(rmj_physics_body_create(w, &ld, &link))) abort();
            rmj_phys_joint_desc jd = RMJ_DESC_INIT(rmj_phys_joint_desc);
            jd.type = RMJ_PHYS_JOINT_BALL_SOCKET;
            jd.body_a = prev;
            jd.body_b = link;
            jd.local_anchor_a = (k == 0U) ? rmj_v3(0, 0, 0) : rmj_v3(0.4f, 0, 0);
            jd.local_anchor_b = rmj_v3(-0.4f, 0, 0);
            jd.collide_connected = false;
            rmj_phys_joint_h jh;
            if (!rmj_result_is_ok(rmj_physics_joint_create(w, &jd, &jh))) abort();
            prev = link;
        }
    }

    rmj_u64* step_ns = (rmj_u64*)rmj_alloc_aligned(a, sizeof(rmj_u64) * steps, _Alignof(rmj_u64),
                                                   RMJ_ALLOC_SCRATCH, RMJ_MEM_TEST);
    if (!step_ns) abort();
    rmj_u64 sum_ns = 0U;
    rmj_physics_stats st = { 0 };
    rmj_f32 peak_jerr = 0.0f;
    for (rmj_u32 s = 0U; s < steps; ++s) {
        rmj_u64 t0 = rmj_platform_time_ns();
        rmj_result sr = (workers > 1U)
            ? rmj_physics_step_parallel(w, 1.0f / 60.0f, jobs_parallel_for, js)
            : rmj_physics_step(w, 1.0f / 60.0f);
        if (!rmj_result_is_ok(sr)) abort();
        rmj_u64 el = rmj_platform_time_ns() - t0;
        step_ns[s] = el;
        sum_ns += el;
        rmj_physics_get_stats(w, &st);
        if (st.max_joint_error > peak_jerr) peak_jerr = st.max_joint_error;
    }
    qsort(step_ns, steps, sizeof(rmj_u64), cmp_u64);
    printf("islands(64x5 stacks + 24x8 chains, 24it) w=%u steps=%u: avg=%.3f ms p95=%.3f ms max=%.3f ms | "
           "isl=%u(max=%u) contacts=%u jerr=%.4f ov_bvh=%u\n",
           workers, steps,
           ns_to_ms(sum_ns) / (double)steps,
           ns_to_ms(step_ns[(steps * 95U) / 100U]),
           ns_to_ms(step_ns[steps - 1U]),
           st.island_count, st.max_island_size, st.active_contacts,
           (double)peak_jerr, st.overflow_bvh);

    rmj_free_aligned(a, step_ns, sizeof(rmj_u64) * steps, RMJ_ALLOC_SCRATCH, RMJ_MEM_TEST);
    rmj_physics_destroy(w);
    if (js) rmj_job_system_destroy(js);
}

int main(void) {
    if (!rmj_result_is_ok(rmj_memory_init())) return 1;
    rmj_log_set_level(RMJ_LOG_WARN);

    bench_body_count(1000U, 120U, 1U);
    bench_body_count(4000U, 90U, 1U);
    bench_body_count(10000U, 60U, 1U);
    bench_multi_island_parallel(1U, 180U);
    bench_multi_island_parallel(4U, 180U);
    bench_multi_island_parallel(6U, 180U);

    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_u64 val_errs = rmj_memory_validation_errors();
    rmj_memory_shutdown();
    return (leaks == 0U && val_errs == 0U) ? 0 : 1;
}
