#include "ramanuj/core/alloc.h"
#include "ramanuj/core/log.h"
#include "ramanuj/jobs/jobs.h"
#include "ramanuj/physics/physics.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

static bool v3_is_finite(rmj_vec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static bool quat_is_finite(rmj_quat q) {
    return isfinite(q.x) && isfinite(q.y) && isfinite(q.z) && isfinite(q.w);
}

/* ---- Fault-injecting allocator wrapper (ENG-003) ---- */
typedef struct fail_alloc_ctx {
    const rmj_allocator* base;
    rmj_u32 calls;
    rmj_u32 fail_at; /* UINT32_MAX = disabled */
    rmj_u32 failed_count;
} fail_alloc_ctx;

static void* fail_alloc_fn(void* ud, rmj_usize size, rmj_usize align,
                           rmj_alloc_class cls, rmj_mem_tag tag) {
    fail_alloc_ctx* ctx = (fail_alloc_ctx*)ud;
    rmj_u32 id = ctx->calls++;
    if (id == ctx->fail_at) {
        ctx->failed_count++;
        return NULL;
    }
    return ctx->base->alloc(ctx->base->user_data, size, align, cls, tag);
}

static void* fail_realloc_fn(void* ud, void* ptr, rmj_usize old_size,
                             rmj_usize new_size, rmj_usize align,
                             rmj_alloc_class cls, rmj_mem_tag tag) {
    fail_alloc_ctx* ctx = (fail_alloc_ctx*)ud;
    rmj_u32 id = ctx->calls++;
    if (id == ctx->fail_at) {
        ctx->failed_count++;
        return NULL;
    }
    return ctx->base->realloc(ctx->base->user_data, ptr, old_size, new_size, align, cls, tag);
}

static void fail_free_fn(void* ud, void* ptr, rmj_usize size,
                         rmj_alloc_class cls, rmj_mem_tag tag) {
    fail_alloc_ctx* ctx = (fail_alloc_ctx*)ud;
    ctx->base->free(ctx->base->user_data, ptr, size, cls, tag);
}

/* ---- Helper: 10-link pendulum with 1:50 tip mass ratio ---- */
static int run_chain_sim(bool disable_warm, rmj_f32* out_max_err, rmj_f32* out_final_err) {
    rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
    wd.max_bodies = 32U;
    wd.max_joints = 32U;
    wd.solver_iterations = 10U;
    rmj_physics_world* w = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&wd, &w)));

    enum { N = 10 };
    rmj_phys_body_h bodies[N + 1];
    rmj_phys_joint_h joints[N];

    rmj_phys_body_desc ad = RMJ_DESC_INIT(rmj_phys_body_desc);
    ad.type = RMJ_PHYS_BODY_STATIC;
    ad.position = rmj_v3(0.0f, 15.0f, 0.0f);
    ad.shape.type = RMJ_PHYS_SHAPE_SPHERE;
    ad.shape.leaf.data.sphere.radius = 0.2f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &ad, &bodies[0])));

    const rmj_f32 link_len = 0.8f;
    for (int i = 1; i <= N; ++i) {
        rmj_phys_body_desc ld = RMJ_DESC_INIT(rmj_phys_body_desc);
        ld.type = RMJ_PHYS_BODY_DYNAMIC;
        ld.position = rmj_v3(((rmj_f32)i - 0.5f) * link_len, 15.0f, 0.0f);
        ld.shape.type = RMJ_PHYS_SHAPE_BOX;
        ld.shape.leaf.data.box.half_extents = rmj_v3(0.35f, 0.12f, 0.12f);
        ld.mass = (i == N) ? 50.0f : 1.0f;
        ld.linear_damping = 0.01f;
        ld.angular_damping = 0.02f;
        ld.allow_sleep = false;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &ld, &bodies[i])));

        rmj_phys_joint_desc jd = RMJ_DESC_INIT(rmj_phys_joint_desc);
        jd.type = RMJ_PHYS_JOINT_BALL_SOCKET;
        jd.body_a = bodies[i - 1];
        jd.body_b = bodies[i];
        jd.local_anchor_a = (i == 1) ? rmj_v3(0.0f, 0.0f, 0.0f) : rmj_v3(link_len * 0.5f, 0.0f, 0.0f);
        jd.local_anchor_b = rmj_v3(-link_len * 0.5f, 0.0f, 0.0f);
        jd.collide_connected = false;
        jd.disable_warm_start = disable_warm;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &jd, &joints[i - 1])));
    }

    rmj_f32 max_err = 0.0f;
    rmj_f32 final_err = 0.0f;
    const rmj_f32 dt = 1.0f / 60.0f;
    for (int s = 0; s < 240; ++s) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, dt)));
        rmj_f32 step_err = 0.0f;
        for (int i = 0; i < N; ++i) {
            rmj_phys_joint_state js;
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, joints[i], &js)));
            ASSERT_TRUE(isfinite(js.position_error) && isfinite(js.reaction_force));
            if (js.position_error > step_err) step_err = js.position_error;
        }
        if (step_err > max_err) max_err = step_err;
        if (s == 239) final_err = step_err;
        for (int i = 1; i <= N; ++i) {
            rmj_phys_body_state bs;
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, bodies[i], &bs)));
            ASSERT_TRUE(v3_is_finite(bs.position) && quat_is_finite(bs.rotation));
            ASSERT_TRUE(v3_is_finite(bs.linear_velocity) && v3_is_finite(bs.angular_velocity));
        }
    }

    *out_max_err = max_err;
    *out_final_err = final_err;
    rmj_physics_destroy(w);
    return 0;
}

static int test_eng001_chain_and_warm_start(void) {
    rmj_f32 warm_max = 0.0f, warm_final = 0.0f;
    rmj_f32 cold_max = 0.0f, cold_final = 0.0f;
    ASSERT_TRUE(run_chain_sim(false, &warm_max, &warm_final) == 0);
    ASSERT_TRUE(run_chain_sim(true,  &cold_max, &cold_final) == 0);
    printf("chain 1:50 (60Hz 10it): warm_max=%.4f warm_final=%.4f cold_max=%.4f cold_final=%.4f\n",
           (double)warm_max, (double)warm_final, (double)cold_max, (double)cold_final);
    /* Coupled 3x3 + warm starting + NGS keeps 1:50 chain finite, settled (<3cm), and warm beats cold on final error. */
    ASSERT_TRUE(warm_max < 0.85f);
    ASSERT_TRUE(warm_final < 0.03f);
    ASSERT_TRUE(warm_final <= cold_final + 0.005f);
    return 0;
}

/* ---- ENG-001: 100:1 heavy-on-light box stack ---- */
static int test_eng001_heavy_on_light_stack(void) {
    rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
    wd.max_bodies = 16U;
    wd.solver_iterations = 24U;
    rmj_physics_world* w = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&wd, &w)));

    rmj_phys_body_desc gd = RMJ_DESC_INIT(rmj_phys_body_desc);
    gd.type = RMJ_PHYS_BODY_STATIC;
    gd.shape.type = RMJ_PHYS_SHAPE_PLANE;
    gd.shape.leaf.data.plane.normal = rmj_v3(0.0f, 1.0f, 0.0f);
    gd.friction = 0.7f;
    rmj_phys_body_h ground;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &gd, &ground)));

    rmj_phys_body_desc b1 = RMJ_DESC_INIT(rmj_phys_body_desc);
    b1.type = RMJ_PHYS_BODY_DYNAMIC;
    b1.shape.type = RMJ_PHYS_SHAPE_BOX;
    b1.shape.leaf.data.box.half_extents = rmj_v3(0.5f, 0.5f, 0.5f);
    b1.position = rmj_v3(0.0f, 0.5f, 0.0f);
    b1.mass = 1.0f;
    b1.restitution = 0.0f;
    b1.friction = 0.7f;
    rmj_phys_body_h bot;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &b1, &bot)));

    rmj_phys_body_desc b2 = b1;
    b2.position = rmj_v3(0.0f, 1.50f, 0.0f);
    b2.mass = 100.0f;
    rmj_phys_body_h top;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &b2, &top)));

    /* 4x substeps at 240Hz for 3 seconds (standard high-mass-ratio solver schedule) */
    for (int s = 0; s < 180; ++s) {
        for (int sub = 0; sub < 4; ++sub) {
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 240.0f)));
        }
    }

    rmj_phys_body_state sb, st;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, bot, &sb)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, top, &st)));
    printf("stack 100:1 (24it 4x240Hz): bot_y=%.4f top_y=%.4f (x=%.3f z=%.3f)\n",
           (double)sb.position.y, (double)st.position.y, (double)st.position.x, (double)st.position.z);
    rmj_physics_destroy(w);
    ASSERT_TRUE(v3_is_finite(sb.position) && v3_is_finite(st.position));
    ASSERT_TRUE(sb.position.y > 0.45f && sb.position.y < 0.55f);
    ASSERT_TRUE(st.position.y > 1.40f && st.position.y < 1.60f);
    return 0;
}

/* ---- ENG-002: 180-deg antiparallel CONE_TWIST & HINGE + XPBD compliance + bias clamp ---- */
static int test_eng002_singularity_and_xpbd(void) {
    rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
    wd.zero_gravity = true;
    wd.max_bodies = 16U;
    wd.max_joints = 16U;
    rmj_physics_world* w = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&wd, &w)));

    rmj_phys_body_desc ad = RMJ_DESC_INIT(rmj_phys_body_desc);
    ad.type = RMJ_PHYS_BODY_STATIC;
    ad.shape.type = RMJ_PHYS_SHAPE_SPHERE;
    ad.shape.leaf.data.sphere.radius = 0.2f;
    rmj_phys_body_h anc;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &ad, &anc)));

    rmj_phys_body_desc bd = RMJ_DESC_INIT(rmj_phys_body_desc);
    bd.type = RMJ_PHYS_BODY_DYNAMIC;
    bd.shape.type = RMJ_PHYS_SHAPE_BOX;
    bd.shape.leaf.data.box.half_extents = rmj_v3(0.2f, 0.5f, 0.2f);
    bd.position = rmj_v3(0.0f, 1.0f, 0.0f);
    bd.mass = 2.0f;
    bd.allow_sleep = false;
    rmj_phys_body_h child;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &child)));

    rmj_phys_joint_desc jd = RMJ_DESC_INIT(rmj_phys_joint_desc);
    jd.type = RMJ_PHYS_JOINT_CONE_TWIST;
    jd.body_a = anc;
    jd.body_b = child;
    jd.local_anchor_a = rmj_v3(0.0f, 0.5f, 0.0f);
    jd.local_anchor_b = rmj_v3(0.0f, -0.5f, 0.0f);
    jd.local_axis_a = rmj_v3(0.0f, 1.0f, 0.0f);
    jd.enable_limits = true;
    jd.swing_limit_rad = 1.2f;
    jd.twist_limit_rad = 0.8f;
    jd.collide_connected = false;
    rmj_phys_joint_h ct;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &jd, &ct)));

    /* Sweep straight through 180-deg antiparallel inversion */
    rmj_f32 prev_twist = 0.0f;
    for (int i = 0; i <= 36; ++i) {
        rmj_f32 ang = 2.95f + (rmj_f32)i * (0.38f / 36.0f); /* passes pi = 3.14159 */
        rmj_quat q = rmj_quat_from_axis_angle(rmj_v3(1.0f, 0.0f, 0.0f), ang);
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_set_pose(w, child, rmj_v3(0.0f, 0.5f, 0.0f), q)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_set_velocity(w, child, rmj_v3(0, 0, 0), rmj_v3(0, 0, 0))));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        rmj_phys_joint_state js;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, ct, &js)));
        ASSERT_TRUE(isfinite(js.angle_rad) && isfinite(js.twist_rad));
        ASSERT_TRUE(isfinite(js.reaction_force) && isfinite(js.reaction_torque));
        if (i > 0) {
            ASSERT_TRUE(fabsf(js.twist_rad - prev_twist) < 1.5f);
        }
        prev_twist = js.twist_rad;
    }

    /* HINGE antiparallel stability test */
    rmj_phys_body_desc hb = bd;
    hb.position = rmj_v3(4.0f, 1.0f, 0.0f);
    hb.rotation = rmj_quat_from_axis_angle(rmj_v3(0.0f, 0.0f, 1.0f), 3.14159265f);
    rmj_phys_body_h hinge_b;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &hb, &hinge_b)));
    rmj_phys_joint_desc hd = RMJ_DESC_INIT(rmj_phys_joint_desc);
    hd.type = RMJ_PHYS_JOINT_HINGE;
    hd.body_a = anc;
    hd.body_b = hinge_b;
    hd.local_anchor_a = rmj_v3(4.0f, 1.0f, 0.0f);
    hd.local_anchor_b = rmj_v3(0.0f, 0.0f, 0.0f);
    hd.local_axis_a = rmj_v3(0.0f, 1.0f, 0.0f);
    hd.local_axis_b = rmj_v3(0.0f, 1.0f, 0.0f);
    hd.collide_connected = false;
    rmj_phys_joint_h hj;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &hd, &hj)));
    for (int s = 0; s < 30; ++s) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    }
    rmj_phys_joint_state hjs;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, hj, &hjs)));
    ASSERT_TRUE(isfinite(hjs.angle_rad) && isfinite(hjs.position_error) && hjs.position_error < 0.1f);

    /* Reject negative compliance and max_bias_vel */
    rmj_phys_joint_desc bad = hd;
    bad.compliance = -0.01f;
    rmj_phys_joint_h tmp_j;
    ASSERT_TRUE(rmj_physics_joint_create(w, &bad, &tmp_j) == RMJ_ERR_INVALID_ARG);
    bad = hd;
    bad.max_bias_vel = -1.0f;
    ASSERT_TRUE(rmj_physics_joint_create(w, &bad, &tmp_j) == RMJ_ERR_INVALID_ARG);

    rmj_physics_destroy(w);

    /* XPBD compliance: soft joint stretches significantly more than rigid joint under gravity */
    rmj_physics_world_desc gw = RMJ_DESC_INIT(rmj_physics_world_desc);
    gw.max_bodies = 16U;
    gw.max_joints = 16U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&gw, &w)));

    rmj_phys_body_h a_rig, b_rig, a_soft, b_soft;
    rmj_phys_body_desc pad = ad;
    pad.position = rmj_v3(0.0f, 5.0f, 0.0f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &pad, &a_rig)));
    pad.position = rmj_v3(3.0f, 5.0f, 0.0f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &pad, &a_soft)));

    rmj_phys_body_desc pbd = bd;
    pbd.mass = 5.0f;
    pbd.position = rmj_v3(0.0f, 4.0f, 0.0f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &pbd, &b_rig)));
    pbd.position = rmj_v3(3.0f, 4.0f, 0.0f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &pbd, &b_soft)));

    rmj_phys_joint_desc dd = RMJ_DESC_INIT(rmj_phys_joint_desc);
    dd.type = RMJ_PHYS_JOINT_DISTANCE;
    dd.distance = 1.0f;
    dd.body_a = a_rig; dd.body_b = b_rig;
    dd.compliance = 0.0f;
    dd.collide_connected = false;
    rmj_phys_joint_h j_rig, j_soft;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &dd, &j_rig)));
    dd.body_a = a_soft; dd.body_b = b_soft;
    dd.compliance = 0.02f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &dd, &j_soft)));

    for (int s = 0; s < 60; ++s) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    }
    rmj_phys_joint_state sr, ss;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, j_rig, &sr)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, j_soft, &ss)));
    ASSERT_TRUE(sr.position_error < 0.02f);
    ASSERT_TRUE(ss.position_error > sr.position_error + 0.05f);

    /* Custom max_bias_vel clamping: initially displaced distance joint recovers slower with 0.5 m/s clamp */
    rmj_phys_body_h a_fast, b_fast, a_slow, b_slow;
    pad.position = rmj_v3(6.0f, 5.0f, 0.0f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &pad, &a_fast)));
    pad.position = rmj_v3(9.0f, 5.0f, 0.0f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &pad, &a_slow)));
    pbd.position = rmj_v3(6.0f, 3.0f, 0.0f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &pbd, &b_fast)));
    pbd.position = rmj_v3(9.0f, 3.0f, 0.0f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &pbd, &b_slow)));
    dd.compliance = 0.0f;
    dd.distance = 1.0f;
    dd.body_a = a_fast; dd.body_b = b_fast; dd.max_bias_vel = 15.0f;
    rmj_phys_joint_h jf, jslow;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &dd, &jf)));
    dd.body_a = a_slow; dd.body_b = b_slow; dd.max_bias_vel = 0.5f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &dd, &jslow)));
    for (int s = 0; s < 10; ++s) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    }
    rmj_phys_joint_state sf, sl;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, jf, &sf)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, jslow, &sl)));
    ASSERT_TRUE(sf.position_error < sl.position_error);

    rmj_physics_destroy(w);
    return 0;
}

/* ---- ENG-003: OOM fault-injection & explicit overflow telemetry ---- */
static int test_eng003_oom_and_overflow(void) {
    /* 1. Sweep every allocation inside rmj_physics_create */
    for (rmj_u32 fail_at = 0U; fail_at < 32U; ++fail_at) {
        fail_alloc_ctx ctx = { rmj_memory_default_allocator(), 0U, fail_at, 0U };
        rmj_allocator fa = { fail_alloc_fn, fail_realloc_fn, fail_free_fn, &ctx };
        rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
        wd.alloc = &fa;
        wd.max_bodies = 16U;
        wd.max_joints = 8U;
        wd.max_vehicles = 4U;
        rmj_physics_world* w = NULL;
        rmj_result r = rmj_physics_create(&wd, &w);
        if (ctx.failed_count > 0U) {
            ASSERT_TRUE(r == RMJ_ERR_OUT_OF_MEMORY);
            ASSERT_TRUE(w == NULL);
        } else {
            ASSERT_TRUE(rmj_result_is_ok(r) && w != NULL);
            rmj_physics_destroy(w);
            break;
        }
    }

    /* 2. Sweep OOM during body_create (trimesh, convex, heightfield) */
    fail_alloc_ctx ctx = { rmj_memory_default_allocator(), 0U, UINT32_MAX, 0U };
    rmj_allocator fa = { fail_alloc_fn, fail_realloc_fn, fail_free_fn, &ctx };
    rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
    wd.alloc = &fa;
    wd.max_bodies = 16U;
    wd.max_joints = 8U;
    rmj_physics_world* w = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&wd, &w)));

    const rmj_vec3 tri_v[3] = { {0,0,0}, {1,0,0}, {0,0,1} };
    const rmj_u32 tri_i[3] = { 0, 1, 2 };
    const rmj_vec3 cvx_p[4] = { {0,0,0}, {1,0,0}, {0,1,0}, {0,0,1} };
    const rmj_f32 hf_h[4] = { 0, 0, 0, 0 };

    for (rmj_u32 k = 0U; k < 6U; ++k) {
        ctx.calls = 0U;
        ctx.fail_at = k;
        ctx.failed_count = 0U;
        rmj_phys_body_desc bd = RMJ_DESC_INIT(rmj_phys_body_desc);
        bd.type = RMJ_PHYS_BODY_STATIC;
        bd.shape.type = RMJ_PHYS_SHAPE_TRI_MESH;
        bd.shape.leaf.data.trimesh.vertices = tri_v;
        bd.shape.leaf.data.trimesh.vertex_count = 3U;
        bd.shape.leaf.data.trimesh.indices = tri_i;
        bd.shape.leaf.data.trimesh.index_count = 3U;
        rmj_phys_body_h bh = RMJ_PHYS_BODY_INVALID;
        rmj_result r = rmj_physics_body_create(w, &bd, &bh);
        if (ctx.failed_count > 0U) {
            ASSERT_TRUE(r == RMJ_ERR_OUT_OF_MEMORY && !rmj_handle_is_valid(bh.handle));
        } else {
            ASSERT_TRUE(rmj_result_is_ok(r));
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_destroy(w, bh)));
            break;
        }
    }

    ctx.calls = 0U; ctx.fail_at = 0U; ctx.failed_count = 0U;
    rmj_phys_body_desc cd = RMJ_DESC_INIT(rmj_phys_body_desc);
    cd.type = RMJ_PHYS_BODY_STATIC;
    cd.shape.type = RMJ_PHYS_SHAPE_CONVEX_HULL;
    cd.shape.leaf.data.convex.points = cvx_p;
    cd.shape.leaf.data.convex.point_count = 4U;
    rmj_phys_body_h bh = RMJ_PHYS_BODY_INVALID;
    ASSERT_TRUE(rmj_physics_body_create(w, &cd, &bh) == RMJ_ERR_OUT_OF_MEMORY);

    ctx.calls = 0U; ctx.fail_at = 0U; ctx.failed_count = 0U;
    rmj_phys_body_desc hfd = RMJ_DESC_INIT(rmj_phys_body_desc);
    hfd.type = RMJ_PHYS_BODY_STATIC;
    hfd.shape.type = RMJ_PHYS_SHAPE_HEIGHTFIELD;
    hfd.shape.leaf.data.heightfield.heights = hf_h;
    hfd.shape.leaf.data.heightfield.width = 2U;
    hfd.shape.leaf.data.heightfield.depth = 2U;
    hfd.shape.leaf.data.heightfield.cell_size_x = 1.0f;
    hfd.shape.leaf.data.heightfield.cell_size_z = 1.0f;
    ASSERT_TRUE(rmj_physics_body_create(w, &hfd, &bh) == RMJ_ERR_OUT_OF_MEMORY);

    /* 3. Fail every step-time dynamic allocation (hash tables, active_joints_buf) -> graceful, no crash */
    ctx.fail_at = UINT32_MAX;
    rmj_phys_body_desc sd = RMJ_DESC_INIT(rmj_phys_body_desc);
    sd.type = RMJ_PHYS_BODY_DYNAMIC;
    sd.shape.type = RMJ_PHYS_SHAPE_SPHERE;
    sd.shape.leaf.data.sphere.radius = 0.5f;
    sd.position = rmj_v3(0.0f, 0.2f, 0.0f);
    sd.mass = 1.0f;
    rmj_phys_body_h b_a, b_b;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &sd, &b_a)));
    sd.position = rmj_v3(0.4f, 0.2f, 0.0f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &sd, &b_b)));
    rmj_phys_joint_desc jd = RMJ_DESC_INIT(rmj_phys_joint_desc);
    jd.type = RMJ_PHYS_JOINT_DISTANCE;
    jd.body_a = b_a; jd.body_b = b_b; jd.distance = 0.4f;
    jd.collide_connected = false;
    rmj_phys_joint_h jh;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &jd, &jh)));

    ctx.calls = 0U; ctx.fail_at = 0U; ctx.failed_count = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    ASSERT_TRUE(ctx.failed_count > 0U);
    ctx.calls = 0U; ctx.fail_at = 1U; ctx.failed_count = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    /* Unblock and verify clean recovery */
    ctx.fail_at = UINT32_MAX;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    rmj_physics_destroy(w);

    /* 4. Overflow telemetry: force > 2048 simultaneous contact pairs with pool growth failing */
    fail_alloc_ctx octx = { rmj_memory_default_allocator(), 0U, UINT32_MAX, 0U };
    rmj_allocator ofa = { fail_alloc_fn, fail_realloc_fn, fail_free_fn, &octx };
    rmj_physics_world_desc owd = RMJ_DESC_INIT(rmj_physics_world_desc);
    owd.alloc = &ofa;
    owd.max_bodies = 128U;
    owd.zero_gravity = true;
    rmj_physics_world* ow = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&owd, &ow)));
    for (int i = 0; i < 80; ++i) {
        rmj_phys_body_desc od = RMJ_DESC_INIT(rmj_phys_body_desc);
        od.type = RMJ_PHYS_BODY_DYNAMIC;
        od.shape.type = RMJ_PHYS_SHAPE_SPHERE;
        od.shape.leaf.data.sphere.radius = 2.0f;
        od.position = rmj_v3((rmj_f32)(i % 4) * 0.05f, (rmj_f32)(i / 4) * 0.05f, 0.0f);
        od.mass = 1.0f;
        rmj_phys_body_h oh;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(ow, &od, &oh)));
    }
    /* Step through each allocation index to verify contact/event/pair overflow counters all report cleanly */
    bool saw_ov_c = false, saw_ov_e = false, saw_ov_p = false;
    for (rmj_u32 f = 0U; f < 8U; ++f) {
        octx.fail_at = f; octx.calls = 0U; octx.failed_count = 0U;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(ow, 1.0f / 60.0f)));
        rmj_physics_stats ost = { 0 };
        rmj_physics_get_stats(ow, &ost);
        if (ost.overflow_contacts > 0U) saw_ov_c = true;
        if (ost.overflow_events > 0U)   saw_ov_e = true;
        if (ost.overflow_pairs > 0U)    saw_ov_p = true;
    }
    ASSERT_TRUE(saw_ov_c || saw_ov_e || saw_ov_p);
    rmj_physics_destroy(ow);
    return 0;
}

/* ---- Vehicles: Ackermann, drivetrain, gearbox, reverse, airborne rev, anti-roll ---- */
static rmj_physics_world* make_vehicle_world(rmj_f32 anti_roll, bool enable_dt,
                                             rmj_phys_body_h* out_chassis,
                                             rmj_phys_vehicle_h* out_veh,
                                             rmj_f32 chassis_y) {
    rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
    wd.max_bodies = 16U;
    wd.max_vehicles = 4U;
    rmj_physics_world* w = NULL;
    if (!rmj_result_is_ok(rmj_physics_create(&wd, &w))) return NULL;

    rmj_phys_body_desc gd = RMJ_DESC_INIT(rmj_phys_body_desc);
    gd.type = RMJ_PHYS_BODY_STATIC;
    gd.shape.type = RMJ_PHYS_SHAPE_PLANE;
    gd.shape.leaf.data.plane.normal = rmj_v3(0.0f, 1.0f, 0.0f);
    gd.friction = 1.0f;
    rmj_phys_body_h ground;
    if (!rmj_result_is_ok(rmj_physics_body_create(w, &gd, &ground))) { rmj_physics_destroy(w); return NULL; }

    rmj_phys_body_desc cd = RMJ_DESC_INIT(rmj_phys_body_desc);
    cd.type = RMJ_PHYS_BODY_DYNAMIC;
    cd.position = rmj_v3(0.0f, chassis_y, 0.0f);
    cd.shape.type = RMJ_PHYS_SHAPE_BOX;
    cd.shape.leaf.data.box.half_extents = rmj_v3(0.9f, 0.4f, 2.0f);
    cd.mass = 1200.0f;
    cd.allow_sleep = false;
    if (!rmj_result_is_ok(rmj_physics_body_create(w, &cd, out_chassis))) { rmj_physics_destroy(w); return NULL; }

    rmj_phys_vehicle_desc vd = RMJ_DESC_INIT(rmj_phys_vehicle_desc);
    vd.chassis = *out_chassis;
    vd.wheel_count = 4U;
    vd.enable_ackermann = true;
    vd.anti_roll_stiffness = anti_roll;
    vd.drivetrain.enabled = enable_dt;
    vd.drivetrain.peak_torque_nm = 420.0f;
    const rmj_vec3 hps[4] = {
        { -0.8f, -0.2f, -1.3f }, { 0.8f, -0.2f, -1.3f },
        { -0.8f, -0.2f,  1.3f }, { 0.8f, -0.2f,  1.3f }
    };
    for (int k = 0; k < 4; ++k) {
        vd.wheels[k].hardpoint_local = hps[k];
        vd.wheels[k].rest_length = 0.5f;
        vd.wheels[k].wheel_radius = 0.35f;
        vd.wheels[k].suspension_stiffness = 22000.0f;
        vd.wheels[k].suspension_damping = 3800.0f;
        vd.wheels[k].max_force = 25000.0f;
        vd.wheels[k].tire_grip = 1.8f;
        vd.wheels[k].steerable = (k < 2);
        vd.wheels[k].driven = (k >= 2);
    }
    if (!rmj_result_is_ok(rmj_physics_vehicle_create(w, &vd, out_veh))) { rmj_physics_destroy(w); return NULL; }
    return w;
}

static int test_vehicle_ackermann_drivetrain_antiroll(void) {
    /* Validation checks */
    rmj_phys_body_h ch; rmj_phys_vehicle_h vh;
    rmj_physics_world* w = make_vehicle_world(0.0f, true, &ch, &vh, 1.0f);
    ASSERT_TRUE(w != NULL);
    rmj_phys_vehicle_input bad_in = { 0 };
    bad_in.gear_override = 99;
    ASSERT_TRUE(rmj_physics_vehicle_set_input(w, vh, &bad_in) == RMJ_ERR_INVALID_ARG);
    rmj_phys_vehicle_desc bad_vd = RMJ_DESC_INIT(rmj_phys_vehicle_desc);
    bad_vd.chassis = ch;
    bad_vd.wheel_count = 1U;
    bad_vd.wheels[0].rest_length = 0.5f;
    bad_vd.wheels[0].wheel_radius = 0.35f;
    bad_vd.anti_roll_stiffness = -10.0f;
    rmj_phys_vehicle_h tmp_v;
    ASSERT_TRUE(rmj_physics_vehicle_create(w, &bad_vd, &tmp_v) == RMJ_ERR_INVALID_ARG);

    /* Ackermann geometry check (positive steer = LEFT => wheel 0 inner, wheel 1 outer) */
    const rmj_f32 delta = 0.35f;
    rmj_phys_vehicle_input in = { 0 };
    in.steer_rad = delta;
    in.throttle = 1.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_set_input(w, vh, &in)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    rmj_phys_wheel_state ws0, ws1;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_get_wheel_state(w, vh, 0U, &ws0)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_get_wheel_state(w, vh, 1U, &ws1)));
    const rmj_f32 L = 2.6f, T = 1.6f;
    const rmj_f32 R = L / tanf(delta);
    const rmj_f32 exp_in = atanf(L / (R - 0.5f * T));
    const rmj_f32 exp_out = atanf(L / (R + 0.5f * T));
    ASSERT_TRUE(fabsf(ws0.steer_angle_rad) > fabsf(ws1.steer_angle_rad));
    ASSERT_TRUE(fabsf(ws0.steer_angle_rad - exp_in) < 0.01f);
    ASSERT_TRUE(fabsf(ws1.steer_angle_rad - exp_out) < 0.01f);

    /* Straight-line auto upshift (1 -> >= 2), wheel spin/omega */
    in.steer_rad = 0.0f;
    in.throttle = 1.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_set_input(w, vh, &in)));
    rmj_i32 max_gear = 0;
    for (int s = 0; s < 360; ++s) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        rmj_phys_drivetrain_state dts;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_get_drivetrain_state(w, vh, &dts)));
        if (dts.current_gear > max_gear) max_gear = dts.current_gear;
    }
    rmj_phys_drivetrain_state dts;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_get_drivetrain_state(w, vh, &dts)));
    rmj_phys_wheel_state wr;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_get_wheel_state(w, vh, 2U, &wr)));
    ASSERT_TRUE(max_gear >= 2);
    ASSERT_TRUE(dts.vehicle_speed_ms > 10.0f);
    ASSERT_TRUE(wr.angular_vel_rad_s > 10.0f && isfinite(wr.spin_angle_rad) && wr.spin_angle_rad != 0.0f);

    /* Manual gear override & reverse */
    in.gear_override = 3;
    in.throttle = 0.5f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_set_input(w, vh, &in)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_get_drivetrain_state(w, vh, &dts)));
    ASSERT_TRUE(dts.current_gear == 3);

    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_set_velocity(w, ch, rmj_v3(0, 0, 0), rmj_v3(0, 0, 0))));
    in.gear_override = -1;
    in.throttle = 0.8f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_set_input(w, vh, &in)));
    for (int s = 0; s < 60; ++s) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    }
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_get_drivetrain_state(w, vh, &dts)));
    ASSERT_TRUE(dts.current_gear == -1 && dts.vehicle_speed_ms < -1.0f);
    rmj_physics_destroy(w);

    /* Airborne free-revving RPM bounded in [idle, redline] */
    w = make_vehicle_world(0.0f, true, &ch, &vh, 50.0f);
    ASSERT_TRUE(w != NULL);
    in.gear_override = 0;
    in.throttle = 1.0f;
    in.steer_rad = 0.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_set_input(w, vh, &in)));
    for (int s = 0; s < 120; ++s) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    }
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_get_drivetrain_state(w, vh, &dts)));
    ASSERT_TRUE(dts.engine_rpm > 3000.0f && dts.engine_rpm <= 6500.5f);
    rmj_physics_destroy(w);

    /* Anti-roll bar reduces chassis roll angle during hard cornering */
    rmj_phys_body_h ch_no, ch_ar;
    rmj_phys_vehicle_h v_no, v_ar;
    rmj_physics_world* w_no = make_vehicle_world(0.0f, true, &ch_no, &v_no, 1.0f);
    rmj_physics_world* w_ar = make_vehicle_world(18000.0f, true, &ch_ar, &v_ar, 1.0f);
    ASSERT_TRUE(w_no && w_ar);
    rmj_phys_vehicle_input ci = { 0 };
    ci.throttle = 0.9f;
    ci.steer_rad = 0.25f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_set_input(w_no, v_no, &ci)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_set_input(w_ar, v_ar, &ci)));
    rmj_f32 max_roll_no = 0.0f, max_roll_ar = 0.0f;
    for (int s = 0; s < 120; ++s) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w_no, 1.0f / 60.0f)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w_ar, 1.0f / 60.0f)));
        rmj_phys_body_state s0, s1;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w_no, ch_no, &s0)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w_ar, ch_ar, &s1)));
        rmj_f32 r0 = fabsf(rmj_quat_rotate_v3(s0.rotation, rmj_v3(0, 1, 0)).x);
        rmj_f32 r1 = fabsf(rmj_quat_rotate_v3(s1.rotation, rmj_v3(0, 1, 0)).x);
        if (r0 > max_roll_no) max_roll_no = r0;
        if (r1 > max_roll_ar) max_roll_ar = r1;
    }
    ASSERT_TRUE(max_roll_no > 0.01f);
    ASSERT_TRUE(max_roll_ar < max_roll_no);
    rmj_physics_destroy(w_no);
    rmj_physics_destroy(w_ar);
    return 0;
}

/* ---- Debug Visualization: count == callback parity, all 8 shapes, zero allocs ---- */
typedef struct dbg_cap {
    rmj_u32 count;
    bool any_nonfinite;
} dbg_cap;

static void dbg_cb(const rmj_phys_debug_line* line, void* ud) {
    dbg_cap* cap = (dbg_cap*)ud;
    cap->count++;
    if (!v3_is_finite(line->a) || !v3_is_finite(line->b)) cap->any_nonfinite = true;
}

static int test_debug_draw_all_shapes_zero_alloc(void) {
    rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
    wd.max_bodies = 32U;
    wd.max_joints = 8U;
    wd.max_vehicles = 4U;
    rmj_physics_world* w = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&wd, &w)));

    rmj_phys_body_h bodies[8];
    /* 0: plane */
    rmj_phys_body_desc bd = RMJ_DESC_INIT(rmj_phys_body_desc);
    bd.type = RMJ_PHYS_BODY_STATIC;
    bd.shape.type = RMJ_PHYS_SHAPE_PLANE;
    bd.shape.leaf.data.plane.normal = rmj_v3(0, 1, 0);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &bodies[0])));
    /* 1: sphere */
    bd = (rmj_phys_body_desc)RMJ_DESC_INIT(rmj_phys_body_desc);
    bd.type = RMJ_PHYS_BODY_DYNAMIC; bd.position = rmj_v3(0, 0.4f, 0);
    bd.shape.type = RMJ_PHYS_SHAPE_SPHERE; bd.shape.leaf.data.sphere.radius = 0.5f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &bodies[1])));
    /* 2: box */
    bd = (rmj_phys_body_desc)RMJ_DESC_INIT(rmj_phys_body_desc);
    bd.type = RMJ_PHYS_BODY_DYNAMIC; bd.position = rmj_v3(2, 0.5f, 0);
    bd.shape.type = RMJ_PHYS_SHAPE_BOX; bd.shape.leaf.data.box.half_extents = rmj_v3(0.4f, 0.5f, 0.3f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &bodies[2])));
    /* 3: capsule */
    bd = (rmj_phys_body_desc)RMJ_DESC_INIT(rmj_phys_body_desc);
    bd.type = RMJ_PHYS_BODY_DYNAMIC; bd.position = rmj_v3(4, 1.0f, 0);
    bd.shape.type = RMJ_PHYS_SHAPE_CAPSULE;
    bd.shape.leaf.data.capsule.radius = 0.3f; bd.shape.leaf.data.capsule.half_height = 0.5f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &bodies[3])));
    /* 4: heightfield */
    rmj_f32 hf[9] = { 0, 0.1f, 0, 0.1f, 0.2f, 0.1f, 0, 0.1f, 0 };
    bd = (rmj_phys_body_desc)RMJ_DESC_INIT(rmj_phys_body_desc);
    bd.type = RMJ_PHYS_BODY_STATIC; bd.position = rmj_v3(-5, 0, -5);
    bd.shape.type = RMJ_PHYS_SHAPE_HEIGHTFIELD;
    bd.shape.leaf.data.heightfield.heights = hf;
    bd.shape.leaf.data.heightfield.width = 3U; bd.shape.leaf.data.heightfield.depth = 3U;
    bd.shape.leaf.data.heightfield.cell_size_x = 1.0f; bd.shape.leaf.data.heightfield.cell_size_z = 1.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &bodies[4])));
    /* 5: convex */
    rmj_vec3 cp[4] = { {0,0,0}, {1,0,0}, {0,1,0}, {0,0,1} };
    bd = (rmj_phys_body_desc)RMJ_DESC_INIT(rmj_phys_body_desc);
    bd.type = RMJ_PHYS_BODY_DYNAMIC; bd.position = rmj_v3(6, 1.0f, 0);
    bd.shape.type = RMJ_PHYS_SHAPE_CONVEX_HULL;
    bd.shape.leaf.data.convex.points = cp; bd.shape.leaf.data.convex.point_count = 4U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &bodies[5])));
    /* 6: trimesh */
    rmj_vec3 tv[3] = { {0,0,0}, {1,0,0}, {0,0,1} };
    rmj_u32 ti[3] = { 0, 1, 2 };
    bd = (rmj_phys_body_desc)RMJ_DESC_INIT(rmj_phys_body_desc);
    bd.type = RMJ_PHYS_BODY_STATIC; bd.position = rmj_v3(8, 0, 0);
    bd.shape.type = RMJ_PHYS_SHAPE_TRI_MESH;
    bd.shape.leaf.data.trimesh.vertices = tv; bd.shape.leaf.data.trimesh.vertex_count = 3U;
    bd.shape.leaf.data.trimesh.indices = ti; bd.shape.leaf.data.trimesh.index_count = 3U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &bodies[6])));
    /* 7: compound */
    rmj_phys_shape_leaf ch[2];
    memset(ch, 0, sizeof(ch));
    ch[0].type = RMJ_PHYS_SHAPE_SPHERE; ch[0].local_rot = rmj_quat_id(); ch[0].data.sphere.radius = 0.2f;
    ch[1].type = RMJ_PHYS_SHAPE_BOX; ch[1].local_pos = rmj_v3(0.5f, 0, 0); ch[1].local_rot = rmj_quat_id();
    ch[1].data.box.half_extents = rmj_v3(0.2f, 0.2f, 0.2f);
    bd = (rmj_phys_body_desc)RMJ_DESC_INIT(rmj_phys_body_desc);
    bd.type = RMJ_PHYS_BODY_DYNAMIC; bd.position = rmj_v3(10, 1.0f, 0);
    bd.shape.type = RMJ_PHYS_SHAPE_COMPOUND;
    bd.shape.children = ch; bd.shape.child_count = 2U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &bodies[7])));

    /* Breakable joint + active joint + vehicle */
    rmj_phys_joint_desc jd = RMJ_DESC_INIT(rmj_phys_joint_desc);
    jd.type = RMJ_PHYS_JOINT_BALL_SOCKET; jd.body_a = bodies[1]; jd.body_b = bodies[2];
    rmj_phys_joint_h jh;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &jd, &jh)));

    rmj_phys_vehicle_desc vd = RMJ_DESC_INIT(rmj_phys_vehicle_desc);
    vd.chassis = bodies[2]; vd.wheel_count = 2U;
    vd.wheels[0].hardpoint_local = rmj_v3(-0.3f, 0, 0); vd.wheels[0].rest_length = 0.4f; vd.wheels[0].wheel_radius = 0.2f;
    vd.wheels[1].hardpoint_local = rmj_v3( 0.3f, 0, 0); vd.wheels[1].rest_length = 0.4f; vd.wheels[1].wheel_radius = 0.2f;
    rmj_phys_vehicle_h vh;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_create(w, &vd, &vh)));

    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));

    rmj_mem_stats ms0, ms1;
    rmj_memory_get_stats(&ms0);
    rmj_u32 cnt = rmj_physics_debug_draw(w, RMJ_PHYS_DEBUG_ALL, NULL, NULL);
    dbg_cap cap = { 0U, false };
    rmj_u32 cnt2 = rmj_physics_debug_draw(w, RMJ_PHYS_DEBUG_ALL, dbg_cb, &cap);
    rmj_memory_get_stats(&ms1);

    ASSERT_TRUE(cnt > 100U);
    ASSERT_TRUE(cnt == cnt2 && cap.count == cnt);
    ASSERT_TRUE(!cap.any_nonfinite);
    ASSERT_TRUE(ms1.total_alloc_count == ms0.total_alloc_count);
    ASSERT_TRUE(rmj_physics_debug_draw(NULL, RMJ_PHYS_DEBUG_ALL, dbg_cb, &cap) == 0U);
    ASSERT_TRUE(rmj_physics_debug_draw(w, 0U, dbg_cb, &cap) == 0U);

    rmj_physics_destroy(w);
    return 0;
}

/* ---- 1000-body balanced DBVT & raycast accuracy ---- */
static int test_scale_1000_dbvt_and_raycast(void) {
    rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
    wd.max_bodies = 1024U;
    wd.solver_iterations = 6U;
    rmj_physics_world* w = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&wd, &w)));

    rmj_phys_body_desc gd = RMJ_DESC_INIT(rmj_phys_body_desc);
    gd.type = RMJ_PHYS_BODY_STATIC;
    gd.shape.type = RMJ_PHYS_SHAPE_PLANE;
    gd.shape.leaf.data.plane.normal = rmj_v3(0, 1, 0);
    rmj_phys_body_h ground;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &gd, &ground)));

    rmj_phys_body_h target = RMJ_PHYS_BODY_INVALID;
    for (int i = 0; i < 1000; ++i) {
        rmj_phys_body_desc bd = RMJ_DESC_INIT(rmj_phys_body_desc);
        bd.type = RMJ_PHYS_BODY_DYNAMIC;
        bd.shape.type = RMJ_PHYS_SHAPE_SPHERE;
        bd.shape.leaf.data.sphere.radius = 0.4f;
        bd.position = rmj_v3((rmj_f32)(i % 32) * 1.6f, 1.0f, (rmj_f32)(i / 32) * 1.6f);
        bd.mass = 1.0f;
        rmj_phys_body_h h;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &h)));
        if (i == 528) target = h;
    }

    for (int s = 0; s < 5; ++s) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
    }
    rmj_physics_stats st = { 0 };
    rmj_physics_get_stats(w, &st);
    ASSERT_TRUE(st.body_count == 1001U);
    ASSERT_TRUE(st.dbvt_height_dynamic > 0U && st.dbvt_height_dynamic <= 16U);

    rmj_phys_body_state ts;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, target, &ts)));
    rmj_phys_ray_hit hit;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_raycast(
        w, rmj_v3(ts.position.x, ts.position.y + 5.0f, ts.position.z),
        rmj_v3(0.0f, -1.0f, 0.0f), 10.0f, RMJ_PHYS_LAYER_ALL, RMJ_PHYS_BODY_INVALID, &hit)));
    ASSERT_TRUE(hit.hit && rmj_handle_eq(hit.body.handle, target.handle));

    rmj_physics_destroy(w);
    return 0;
}

typedef struct dbg_inspect_ctx {
    bool saw_broken_red;
    bool plane_ok;
    bool hf_rotated_ok;
    bool hf_border_ok;
    rmj_u32 plane_lines;
} dbg_inspect_ctx;

static void dbg_inspect_cb(const rmj_phys_debug_line* line, void* ud) {
    dbg_inspect_ctx* c = (dbg_inspect_ctx*)ud;
    if (line->color_rgba == 0xFF2222FFU) c->saw_broken_red = true;
    if (line->color_rgba == 0x8899AAFFU) {
        c->plane_lines++;
        if (line->a.y < 4.9f || line->b.y < 4.9f) c->plane_ok = false;
    }
    if (line->color_rgba == 0x11223344U) { /* unused */ }
    /* Heightfield at (-5,0,-5) rotated +90 deg around +Y maps local +X -> world -Z */
    if (line->a.x < -4.9f && line->a.z < -7.5f) c->hf_rotated_ok = true;
    if (line->b.x < -4.9f && line->b.z < -7.5f) c->hf_rotated_ok = true;
    /* Check far border reached for odd (width-1)=33 strided HF at (20,0,0) */
    if (line->a.x > 52.5f || line->b.x > 52.5f) c->hf_border_ok = true;
}

static int test_audit_regressions(void) {
    /* 1. Exact XPBD compliance equilibrium & dt-independence (P1 #5) */
    rmj_f32 stretches[2] = { 0.0f, 0.0f };
    const rmj_f32 dts[2] = { 1.0f / 60.0f, 1.0f / 120.0f };
    for (int k = 0; k < 2; ++k) {
        rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
        wd.max_bodies = 8U; wd.max_joints = 8U;
        rmj_physics_world* w = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&wd, &w)));
        rmj_phys_body_desc ad = RMJ_DESC_INIT(rmj_phys_body_desc);
        ad.type = RMJ_PHYS_BODY_STATIC; ad.position = rmj_v3(0, 10, 0);
        ad.shape.type = RMJ_PHYS_SHAPE_SPHERE; ad.shape.leaf.data.sphere.radius = 0.1f;
        rmj_phys_body_h anc, bob;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &ad, &anc)));
        rmj_phys_body_desc bd = RMJ_DESC_INIT(rmj_phys_body_desc);
        bd.type = RMJ_PHYS_BODY_DYNAMIC; bd.position = rmj_v3(0, 8.02f, 0);
        bd.shape.type = RMJ_PHYS_SHAPE_SPHERE; bd.shape.leaf.data.sphere.radius = 0.2f;
        bd.mass = 5.0f; bd.linear_damping = 0.9f; bd.allow_sleep = false;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &bob)));
        rmj_phys_joint_desc jd = RMJ_DESC_INIT(rmj_phys_joint_desc);
        jd.type = RMJ_PHYS_JOINT_DISTANCE; jd.body_a = anc; jd.body_b = bob;
        jd.distance = 1.0f; jd.compliance = 0.02f; jd.collide_connected = false;
        rmj_phys_joint_h jh;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &jd, &jh)));
        int steps = (k == 0) ? 360 : 720;
        for (int s = 0; s < steps; ++s) ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, dts[k])));
        rmj_phys_joint_state js;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, jh, &js)));
        stretches[k] = js.position_error;
        rmj_physics_destroy(w);
    }
    /* Theoretical equilibrium stretch: F * c = (5 * 9.81) * 0.02 = 0.981 m */
    ASSERT_TRUE(fabsf(stretches[0] - 0.981f) < 0.08f);
    ASSERT_TRUE(fabsf(stretches[1] - 0.981f) < 0.08f);
    ASSERT_TRUE(fabsf(stretches[0] - stretches[1]) < 0.03f);

    /* 2. CONE_TWIST 180-deg mirror-flip check around +Z (P1 #6) + FIXED accuracy */
    {
        rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
        wd.zero_gravity = true; wd.max_bodies = 8U; wd.max_joints = 8U;
        rmj_physics_world* w = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&wd, &w)));
        rmj_phys_body_desc ad = RMJ_DESC_INIT(rmj_phys_body_desc);
        ad.type = RMJ_PHYS_BODY_STATIC; ad.shape.type = RMJ_PHYS_SHAPE_SPHERE; ad.shape.leaf.data.sphere.radius = 0.1f;
        rmj_phys_body_h anc, cb, fb;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &ad, &anc)));
        rmj_phys_body_desc bd = RMJ_DESC_INIT(rmj_phys_body_desc);
        bd.type = RMJ_PHYS_BODY_DYNAMIC; bd.shape.type = RMJ_PHYS_SHAPE_BOX;
        bd.shape.leaf.data.box.half_extents = rmj_v3(0.2f, 0.5f, 0.2f);
        bd.mass = 2.0f; bd.allow_sleep = false;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &cb)));
        rmj_phys_joint_desc jd = RMJ_DESC_INIT(rmj_phys_joint_desc);
        jd.type = RMJ_PHYS_JOINT_CONE_TWIST; jd.body_a = anc; jd.body_b = cb;
        jd.local_axis_a = rmj_v3(0, 1, 0); jd.local_ref_a = rmj_v3(1, 0, 0);
        jd.collide_connected = false;
        rmj_phys_joint_h ct;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &jd, &ct)));
        for (int deg = 170; deg <= 190; ++deg) {
            rmj_f32 rad = (rmj_f32)deg * (3.14159265f / 180.0f);
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_set_pose(
                w, cb, rmj_v3(0, 0, 0), rmj_quat_from_axis_angle(rmj_v3(0, 0, 1), rad))));
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_set_velocity(w, cb, rmj_v3(0,0,0), rmj_v3(0,0,0))));
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
            rmj_phys_joint_state js;
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, ct, &js)));
            ASSERT_TRUE(isfinite(js.twist_rad) && fabsf(js.twist_rad) < 0.25f);
        }
        /* FIXED angular 3x3 hold test */
        bd.position = rmj_v3(2.0f, 0.0f, 0.0f); bd.mass = 20.0f;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &fb)));
        rmj_phys_joint_desc fjd = RMJ_DESC_INIT(rmj_phys_joint_desc);
        fjd.type = RMJ_PHYS_JOINT_FIXED; fjd.body_a = anc; fjd.body_b = fb;
        fjd.local_anchor_a = rmj_v3(1.5f, 0.0f, 0.0f); fjd.local_anchor_b = rmj_v3(-0.5f, 0.0f, 0.0f);
        fjd.collide_connected = false;
        rmj_phys_joint_h fj;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &fjd, &fj)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_add_torque(w, fb, rmj_v3(0, 0, 15.0f))));
        for (int s = 0; s < 30; ++s) ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        rmj_phys_joint_state fjs;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, fj, &fjs)));
        ASSERT_TRUE(fjs.position_error < 0.02f);
        rmj_phys_body_state fbs;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, fb, &fbs)));
        rmj_vec3 fup = rmj_quat_rotate_v3(fbs.rotation, rmj_v3(0, 1, 0));
        ASSERT_TRUE(fup.y > 0.99f);
        rmj_physics_destroy(w);
    }

    /* 3. 3-body mid-broadphase wake worklist (P1 #2) */
    {
        rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
        wd.max_bodies = 16U;
        rmj_physics_world* w = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&wd, &w)));
        rmj_phys_body_desc gd = RMJ_DESC_INIT(rmj_phys_body_desc);
        gd.type = RMJ_PHYS_BODY_STATIC; gd.shape.type = RMJ_PHYS_SHAPE_PLANE;
        gd.shape.leaf.data.plane.normal = rmj_v3(0, 1, 0);
        rmj_phys_body_h floor_b, s_b, a1, a2;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &gd, &floor_b)));
        rmj_phys_body_desc sd = RMJ_DESC_INIT(rmj_phys_body_desc);
        sd.type = RMJ_PHYS_BODY_DYNAMIC; sd.position = rmj_v3(0, 0.49f, 0);
        sd.shape.type = RMJ_PHYS_SHAPE_BOX; sd.shape.leaf.data.box.half_extents = rmj_v3(0.5f, 0.5f, 0.5f);
        sd.mass = 1.0f; sd.allow_sleep = true;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &sd, &s_b)));
        for (int s = 0; s < 120; ++s) ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        rmj_phys_body_state sst;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, s_b, &sst)));
        ASSERT_TRUE(sst.sleeping);
        /* Place two awake boxes overlapping s_b at indices > s_b */
        sd.position = rmj_v3(0.3f, 0.9f, 0); sd.allow_sleep = false;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &sd, &a1)));
        sd.position = rmj_v3(-0.3f, 0.9f, 0);
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &sd, &a2)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        const rmj_phys_contact_event* evs = NULL;
        rmj_u32 ec = rmj_physics_get_contact_events(w, &evs);
        bool saw_floor_exit = false, saw_s_a2 = false;
        for (rmj_u32 e = 0U; e < ec; ++e) {
            if (evs[e].phase == RMJ_PHYS_CONTACT_EXIT &&
                (rmj_handle_eq(evs[e].body_a.handle, floor_b.handle) || rmj_handle_eq(evs[e].body_b.handle, floor_b.handle))) {
                saw_floor_exit = true;
            }
            if ((rmj_handle_eq(evs[e].body_a.handle, s_b.handle) && rmj_handle_eq(evs[e].body_b.handle, a2.handle)) ||
                (rmj_handle_eq(evs[e].body_b.handle, s_b.handle) && rmj_handle_eq(evs[e].body_a.handle, a2.handle))) {
                saw_s_a2 = true;
            }
        }
        ASSERT_TRUE(!saw_floor_exit);
        ASSERT_TRUE(saw_s_a2);
        rmj_physics_destroy(w);
    }

    /* 4. ignore_hash invalidation on joint break and body_destroy+slot reuse before CCD (P1 #3) */
    {
        rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
        wd.zero_gravity = true; wd.max_bodies = 16U; wd.max_joints = 16U;
        rmj_physics_world* w = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&wd, &w)));
        rmj_phys_body_desc sd = RMJ_DESC_INIT(rmj_phys_body_desc);
        sd.type = RMJ_PHYS_BODY_DYNAMIC; sd.shape.type = RMJ_PHYS_SHAPE_SPHERE;
        sd.shape.leaf.data.sphere.radius = 0.4f; sd.mass = 1.0f; sd.enable_ccd = true; sd.allow_sleep = false;
        rmj_phys_body_h a, b, c, d;
        sd.position = rmj_v3(0, 0, 0); ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &sd, &a)));
        sd.position = rmj_v3(2, 0, 0); ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &sd, &b)));
        sd.position = rmj_v3(0, 10, 0); ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &sd, &c)));
        sd.position = rmj_v3(2, 10, 0); ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &sd, &d)));
        rmj_phys_joint_desc jd = RMJ_DESC_INIT(rmj_phys_joint_desc);
        jd.type = RMJ_PHYS_JOINT_DISTANCE; jd.collide_connected = false;
        rmj_phys_joint_h jab, jac, jbd;
        jd.body_a = a; jd.body_b = c; jd.distance = 10.0f; ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &jd, &jac)));
        jd.body_a = b; jd.body_b = d; jd.distance = 10.0f; ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &jd, &jbd)));
        jd.body_a = a; jd.body_b = b; jd.distance = 0.5f; jd.break_force = 1.0f;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &jd, &jab)));
        /* Step once so ignore_hash caches (a,b) AND jab breaks */
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        rmj_phys_joint_state jst;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, jab, &jst)));
        ASSERT_TRUE(jst.broken);
        /* Aim a fast at b: CCD must NOT skip (a,b) due to stale ignore_hash */
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_set_pose(w, a, rmj_v3(0, 0, 0), rmj_quat_id())));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_set_pose(w, b, rmj_v3(1.5f, 0, 0), rmj_quat_id())));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_set_velocity(w, a, rmj_v3(90.0f, 0, 0), rmj_v3(0, 0, 0))));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_set_velocity(w, b, rmj_v3(0, 0, 0), rmj_v3(0, 0, 0))));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        rmj_phys_body_state sb;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, b, &sb)));
        ASSERT_TRUE(sb.linear_velocity.x > 10.0f);
        rmj_physics_destroy(w);
    }

    /* 5. Progressively larger boxes keep AVL DBVT balanced (P1 #7) */
    {
        rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
        wd.max_bodies = 160U; wd.zero_gravity = true;
        rmj_physics_world* w = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&wd, &w)));
        for (int i = 1; i <= 128; ++i) {
            rmj_phys_body_desc bd = RMJ_DESC_INIT(rmj_phys_body_desc);
            bd.type = RMJ_PHYS_BODY_DYNAMIC;
            bd.shape.type = RMJ_PHYS_SHAPE_BOX;
            bd.shape.leaf.data.box.half_extents = rmj_v3((rmj_f32)i, (rmj_f32)i, (rmj_f32)i);
            rmj_phys_body_h h;
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &h)));
        }
        rmj_physics_stats st = { 0 };
        rmj_physics_get_stats(w, &st);
        ASSERT_TRUE(st.dbvt_height_dynamic <= 16U);
        rmj_physics_destroy(w);
    }

    /* 6. debug_draw translated PLANE, rotated HF, odd-border HF, and broken joint (P1 #8, #9, P2) */
    {
        rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
        wd.zero_gravity = true; wd.max_bodies = 16U; wd.max_joints = 8U;
        rmj_physics_world* w = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&wd, &w)));
        rmj_phys_body_desc pd = RMJ_DESC_INIT(rmj_phys_body_desc);
        pd.type = RMJ_PHYS_BODY_STATIC; pd.position = rmj_v3(0, 5.0f, 0);
        pd.shape.type = RMJ_PHYS_SHAPE_PLANE; pd.shape.leaf.data.plane.normal = rmj_v3(0, 1, 0);
        rmj_phys_body_h pl, hf1, hf2, b1, b2;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &pd, &pl)));
        dbg_inspect_ctx pc = { false, true, false, false, 0U };
        (void)rmj_physics_debug_draw(w, RMJ_PHYS_DEBUG_SHAPES, dbg_inspect_cb, &pc);
        ASSERT_TRUE(pc.plane_lines > 0U && pc.plane_ok);

        rmj_f32 h5[25]; memset(h5, 0, sizeof(h5));
        rmj_phys_body_desc hd = RMJ_DESC_INIT(rmj_phys_body_desc);
        hd.type = RMJ_PHYS_BODY_STATIC; hd.position = rmj_v3(-5.0f, 0.0f, -5.0f);
        hd.rotation = rmj_quat_from_axis_angle(rmj_v3(0, 1, 0), 1.5707963f);
        hd.shape.type = RMJ_PHYS_SHAPE_HEIGHTFIELD;
        hd.shape.leaf.data.heightfield.heights = h5;
        hd.shape.leaf.data.heightfield.width = 5U; hd.shape.leaf.data.heightfield.depth = 5U;
        hd.shape.leaf.data.heightfield.cell_size_x = 1.0f; hd.shape.leaf.data.heightfield.cell_size_z = 1.0f;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &hd, &hf1)));
        static rmj_f32 h34[34 * 34];
        hd.position = rmj_v3(20.0f, 0.0f, 0.0f); hd.rotation = rmj_quat_id();
        hd.shape.leaf.data.heightfield.heights = h34;
        hd.shape.leaf.data.heightfield.width = 34U; hd.shape.leaf.data.heightfield.depth = 34U;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &hd, &hf2)));
        rmj_phys_body_desc sd = RMJ_DESC_INIT(rmj_phys_body_desc);
        sd.type = RMJ_PHYS_BODY_DYNAMIC; sd.shape.type = RMJ_PHYS_SHAPE_SPHERE;
        sd.shape.leaf.data.sphere.radius = 0.2f; sd.position = rmj_v3(0, 0, 0);
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &sd, &b1)));
        sd.position = rmj_v3(3, 0, 0);
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &sd, &b2)));
        rmj_phys_joint_desc jd = RMJ_DESC_INIT(rmj_phys_joint_desc);
        jd.type = RMJ_PHYS_JOINT_DISTANCE; jd.body_a = b1; jd.body_b = b2; jd.distance = 0.5f; jd.break_force = 1.0f;
        rmj_phys_joint_h jh;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &jd, &jh)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        dbg_inspect_ctx ic = { false, true, false, false, 0U };
        (void)rmj_physics_debug_draw(w, RMJ_PHYS_DEBUG_SHAPES | RMJ_PHYS_DEBUG_JOINTS, dbg_inspect_cb, &ic);
        ASSERT_TRUE(ic.saw_broken_red);
        ASSERT_TRUE(ic.hf_rotated_ok);
        ASSERT_TRUE(ic.hf_border_ok);
        rmj_physics_destroy(w);
    }

    /* 7. Vehicle 4WS Ackermann, shift_up_rpm >= redline clamp, airborne reverse spin, shift_origin */
    {
        rmj_phys_body_h ch; rmj_phys_vehicle_h vh;
        rmj_physics_world* w = make_vehicle_world(0.0f, true, &ch, &vh, 50.0f);
        ASSERT_TRUE(w != NULL);
        rmj_phys_vehicle_input ri = { 0 }; ri.throttle = 1.0f; ri.gear_override = -1;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_set_input(w, vh, &ri)));
        for (int s = 0; s < 20; ++s) ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        rmj_phys_wheel_state rw;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_get_wheel_state(w, vh, 2U, &rw)));
        ASSERT_TRUE(rw.angular_vel_rad_s < -1.0f);
        rmj_physics_destroy(w);

        /* shift_up_rpm >= redline_rpm still upshifts + 4WS Ackermann + shift_origin */
        rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
        wd.max_bodies = 16U; wd.max_vehicles = 4U; wd.max_joints = 8U;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&wd, &w)));
        rmj_phys_body_desc gd = RMJ_DESC_INIT(rmj_phys_body_desc);
        gd.type = RMJ_PHYS_BODY_STATIC; gd.shape.type = RMJ_PHYS_SHAPE_PLANE;
        gd.shape.leaf.data.plane.normal = rmj_v3(0, 1, 0); gd.friction = 1.0f;
        rmj_phys_body_h gr, car, orb;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &gd, &gr)));
        rmj_phys_body_desc cd = RMJ_DESC_INIT(rmj_phys_body_desc);
        cd.type = RMJ_PHYS_BODY_DYNAMIC; cd.position = rmj_v3(0, 1.0f, 0);
        cd.shape.type = RMJ_PHYS_SHAPE_BOX; cd.shape.leaf.data.box.half_extents = rmj_v3(0.9f, 0.4f, 2.0f);
        cd.mass = 1200.0f; cd.allow_sleep = false;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &cd, &car)));
        rmj_phys_vehicle_desc vd = RMJ_DESC_INIT(rmj_phys_vehicle_desc);
        vd.chassis = car; vd.wheel_count = 4U; vd.enable_ackermann = true;
        vd.drivetrain.enabled = true; vd.drivetrain.peak_torque_nm = 500.0f;
        vd.drivetrain.shift_up_rpm = 9000.0f; /* above default 6500 redline */
        const rmj_vec3 hps[4] = { {-0.8f,-0.2f,-1.3f}, {0.8f,-0.2f,-1.3f}, {-0.8f,-0.2f,1.3f}, {0.8f,-0.2f,1.3f} };
        for (int k = 0; k < 4; ++k) {
            vd.wheels[k].hardpoint_local = hps[k]; vd.wheels[k].rest_length = 0.5f;
            vd.wheels[k].wheel_radius = 0.35f; vd.wheels[k].suspension_stiffness = 22000.0f;
            vd.wheels[k].suspension_damping = 3800.0f; vd.wheels[k].max_force = 25000.0f;
            vd.wheels[k].tire_grip = 1.8f; vd.wheels[k].steerable = true; vd.wheels[k].driven = (k >= 2);
        }
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_create(w, &vd, &vh)));
        rmj_phys_vehicle_input vi = { 0 }; vi.throttle = 1.0f; vi.steer_rad = 0.3f;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_set_input(w, vh, &vi)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        rmj_phys_wheel_state w0, w1;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_get_wheel_state(w, vh, 0U, &w0)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_get_wheel_state(w, vh, 1U, &w1)));
        ASSERT_TRUE(fabsf(w0.steer_angle_rad) > fabsf(w1.steer_angle_rad));
        vi.steer_rad = 0.0f;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_set_input(w, vh, &vi)));
        rmj_i32 max_g = 0;
        for (int s = 0; s < 360; ++s) {
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
            rmj_phys_drivetrain_state ds;
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_get_drivetrain_state(w, vh, &ds)));
            if (ds.current_gear > max_g) max_g = ds.current_gear;
        }
        ASSERT_TRUE(max_g >= 2);
        /* Attach a joint at car's current pose and test rmj_physics_shift_origin */
        rmj_phys_body_state cs_pre_j;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, car, &cs_pre_j)));
        rmj_phys_body_desc od = RMJ_DESC_INIT(rmj_phys_body_desc);
        od.type = RMJ_PHYS_BODY_DYNAMIC; od.shape.type = RMJ_PHYS_SHAPE_SPHERE; od.shape.leaf.data.sphere.radius = 0.2f;
        od.position = rmj_v3_add(cs_pre_j.position, rmj_quat_rotate_v3(cs_pre_j.rotation, rmj_v3(0, 1.0f, 0)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &od, &orb)));
        rmj_phys_joint_desc jd = RMJ_DESC_INIT(rmj_phys_joint_desc);
        jd.type = RMJ_PHYS_JOINT_BALL_SOCKET; jd.body_a = car; jd.body_b = orb;
        jd.local_anchor_a = rmj_v3(0, 1.0f, 0); jd.collide_connected = false;
        rmj_phys_joint_h jh;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &jd, &jh)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        rmj_phys_body_state cs_before;
        rmj_phys_wheel_state ws_before, ws_after;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, car, &cs_before)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_get_wheel_state(w, vh, 0U, &ws_before)));
        ASSERT_TRUE(rmj_physics_can_shift_origin(w, rmj_v3(1000.0f, 0.0f, -500.0f)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_shift_origin(w, rmj_v3(1000.0f, 0.0f, -500.0f))));
        rmj_phys_body_state cs_after;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, car, &cs_after)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_get_wheel_state(w, vh, 0U, &ws_after)));
        ASSERT_TRUE(fabsf(cs_after.position.x - (cs_before.position.x - 1000.0f)) < 0.01f);
        if (ws_before.grounded) {
            ASSERT_TRUE(fabsf(ws_after.contact_point.x - (ws_before.contact_point.x - 1000.0f)) < 0.01f);
            ASSERT_TRUE(fabsf(ws_after.contact_point.z - (ws_before.contact_point.z + 500.0f)) < 0.01f);
        }
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        rmj_phys_joint_state jsa;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, jh, &jsa)));
        ASSERT_TRUE(isfinite(jsa.position_error) && jsa.position_error < 0.05f);
        rmj_physics_destroy(w);
    }
    return 0;
}

static rmj_result jobs_parallel_for_b3(void* ctx, rmj_u32 count, rmj_u32 batch_size,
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

static int run_multi_island_scene(rmj_u32 workers,
                                  rmj_phys_body_state* out_bodies, rmj_u32 max_bodies, rmj_u32* out_nb,
                                  rmj_phys_joint_state* out_joints, rmj_u32 max_joints, rmj_u32* out_nj,
                                  rmj_physics_stats* out_stats) {
    rmj_job_system* js = NULL;
    if (workers > 1U) {
        rmj_job_system_desc jd = RMJ_DESC_INIT(rmj_job_system_desc);
        jd.worker_count = workers;
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_system_create(&jd, &js)));
    }
    rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
    wd.max_bodies = 256U;
    wd.max_joints = 128U;
    wd.solver_iterations = 12U;
    rmj_physics_world* w = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&wd, &w)));

    rmj_phys_body_desc gd = RMJ_DESC_INIT(rmj_phys_body_desc);
    gd.type = RMJ_PHYS_BODY_STATIC;
    gd.shape.type = RMJ_PHYS_SHAPE_PLANE;
    gd.shape.leaf.data.plane.normal = rmj_v3(0.0f, 1.0f, 0.0f);
    gd.friction = 0.7f;
    rmj_phys_body_h ground;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &gd, &ground)));

    rmj_u32 nb = 0U, nj = 0U;
    rmj_phys_body_h bh_list[256];
    rmj_phys_joint_h jh_list[128];

    /* 16 disjoint 4-box stacks */
    for (int si = 0; si < 16; ++si) {
        rmj_f32 bx = (rmj_f32)(si % 4) * 4.0f - 6.0f;
        rmj_f32 bz = (rmj_f32)(si / 4) * 4.0f - 6.0f;
        for (int h = 0; h < 4; ++h) {
            rmj_phys_body_desc bd = RMJ_DESC_INIT(rmj_phys_body_desc);
            bd.type = RMJ_PHYS_BODY_DYNAMIC;
            bd.shape.type = RMJ_PHYS_SHAPE_BOX;
            bd.shape.leaf.data.box.half_extents = rmj_v3(0.45f, 0.45f, 0.45f);
            bd.position = rmj_v3(bx + (rmj_f32)(h & 1) * 0.02f, 0.5f + (rmj_f32)h * 0.96f, bz);
            bd.mass = 1.0f + (rmj_f32)h * 0.25f;
            bd.friction = 0.7f;
            bd.allow_sleep = false;
            ASSERT_TRUE(nb < max_bodies);
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &bh_list[nb++])));
        }
    }

    /* 8 disjoint 6-link mixed hinge/ball chains */
    for (int ci = 0; ci < 8; ++ci) {
        rmj_f32 cx = (rmj_f32)ci * 8.0f - 28.0f;
        rmj_phys_body_desc ad = RMJ_DESC_INIT(rmj_phys_body_desc);
        ad.type = RMJ_PHYS_BODY_STATIC;
        ad.position = rmj_v3(cx, 12.0f, 18.0f);
        ad.shape.type = RMJ_PHYS_SHAPE_SPHERE;
        ad.shape.leaf.data.sphere.radius = 0.2f;
        rmj_phys_body_h prev;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &ad, &prev)));
        for (int k = 0; k < 6; ++k) {
            rmj_phys_body_desc ld = RMJ_DESC_INIT(rmj_phys_body_desc);
            ld.type = RMJ_PHYS_BODY_DYNAMIC;
            ld.position = rmj_v3(cx + 0.4f + (rmj_f32)k * 0.8f, 12.0f, 18.0f);
            ld.shape.type = RMJ_PHYS_SHAPE_BOX;
            ld.shape.leaf.data.box.half_extents = rmj_v3(0.35f, 0.12f, 0.12f);
            ld.mass = (k == 5) ? 6.0f : 1.0f;
            ld.allow_sleep = false;
            rmj_phys_body_h link;
            ASSERT_TRUE(nb < max_bodies);
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &ld, &link)));
            bh_list[nb++] = link;

            rmj_phys_joint_desc jd = RMJ_DESC_INIT(rmj_phys_joint_desc);
            jd.type = (ci & 1) ? RMJ_PHYS_JOINT_HINGE : RMJ_PHYS_JOINT_BALL_SOCKET;
            jd.body_a = prev;
            jd.body_b = link;
            jd.local_anchor_a = (k == 0) ? rmj_v3(0, 0, 0) : rmj_v3(0.4f, 0, 0);
            jd.local_anchor_b = rmj_v3(-0.4f, 0, 0);
            jd.local_axis_a = rmj_v3(0, 0, 1);
            jd.collide_connected = false;
            ASSERT_TRUE(nj < max_joints);
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &jd, &jh_list[nj++])));
            prev = link;
        }
    }

    for (int s = 0; s < 90; ++s) {
        rmj_result sr = (workers > 1U)
            ? rmj_physics_step_parallel(w, 1.0f / 60.0f, jobs_parallel_for_b3, js)
            : rmj_physics_step(w, 1.0f / 60.0f);
        ASSERT_TRUE(rmj_result_is_ok(sr));
    }

    for (rmj_u32 i = 0U; i < nb; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, bh_list[i], &out_bodies[i])));
    }
    for (rmj_u32 i = 0U; i < nj; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, jh_list[i], &out_joints[i])));
    }
    rmj_physics_get_stats(w, out_stats);
    *out_nb = nb;
    *out_nj = nj;

    rmj_physics_destroy(w);
    if (js) rmj_job_system_destroy(js);
    return 0;
}

static rmj_result fail_parallel_for_cb(void* ctx, rmj_u32 count, rmj_u32 batch_size,
                                       rmj_phys_range_fn fn, void* user_data) {
    (void)ctx; (void)count; (void)batch_size; (void)fn; (void)user_data;
    return RMJ_ERR_OUT_OF_MEMORY;
}

static int test_b3_plus_upgrades(void) {
    /* 1. Bit-exact determinism: 1-worker serial vs 4-worker parallel islands */
    {
        rmj_phys_body_state b1[256], b4[256];
        rmj_phys_joint_state j1[128], j4[128];
        memset(b1, 0, sizeof(b1));
        memset(b4, 0, sizeof(b4));
        memset(j1, 0, sizeof(j1));
        memset(j4, 0, sizeof(j4));
        rmj_u32 nb1 = 0U, nb4 = 0U, nj1 = 0U, nj4 = 0U;
        rmj_physics_stats s1 = { 0 }, s4 = { 0 };
        ASSERT_TRUE(run_multi_island_scene(1U, b1, 256U, &nb1, j1, 128U, &nj1, &s1) == 0);
        ASSERT_TRUE(run_multi_island_scene(4U, b4, 256U, &nb4, j4, 128U, &nj4, &s4) == 0);
        ASSERT_TRUE(nb1 == nb4 && nj1 == nj4 && nb1 > 0U && nj1 > 0U);
        ASSERT_TRUE(s1.island_count == 24U && s4.island_count == 24U);
        ASSERT_TRUE(s1.overflow_bvh == 0U && s4.overflow_bvh == 0U);
        if (memcmp(b1, b4, sizeof(rmj_phys_body_state) * (rmj_usize)nb1) != 0) {
            for (rmj_u32 i = 0U; i < nb1; ++i) {
                if (memcmp(&b1[i], &b4[i], sizeof(rmj_phys_body_state)) != 0) {
                    fprintf(stderr, "body[%u] mismatch: pos=(%.8f,%.8f,%.8f) vs (%.8f,%.8f,%.8f)\n",
                            i, (double)b1[i].position.x, (double)b1[i].position.y, (double)b1[i].position.z,
                            (double)b4[i].position.x, (double)b4[i].position.y, (double)b4[i].position.z);
                    break;
                }
            }
        }
        ASSERT_TRUE(memcmp(b1, b4, sizeof(rmj_phys_body_state) * (rmj_usize)nb1) == 0);
        ASSERT_TRUE(memcmp(j1, j4, sizeof(rmj_phys_joint_state) * (rmj_usize)nj1) == 0);
    }

    /* 2. Island-level sleeping cohesion: held-awake partner keeps connected body awake */
    {
        rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
        wd.zero_gravity = true;
        wd.max_bodies = 8U;
        wd.max_joints = 8U;
        wd.sleep_time_sec = 0.25f;
        rmj_physics_world* w = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&wd, &w)));
        rmj_phys_body_desc bd = RMJ_DESC_INIT(rmj_phys_body_desc);
        bd.type = RMJ_PHYS_BODY_DYNAMIC;
        bd.shape.type = RMJ_PHYS_SHAPE_SPHERE;
        bd.shape.leaf.data.sphere.radius = 0.3f;
        bd.mass = 1.0f;
        bd.allow_sleep = true;
        bd.position = rmj_v3(0.0f, 0.0f, 0.0f);
        rmj_phys_body_h a, b;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &a)));
        bd.position = rmj_v3(1.0f, 0.0f, 0.0f);
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &b)));
        rmj_phys_joint_desc jd = RMJ_DESC_INIT(rmj_phys_joint_desc);
        jd.type = RMJ_PHYS_JOINT_DISTANCE;
        jd.body_a = a; jd.body_b = b; jd.distance = 1.0f;
        rmj_phys_joint_h jh;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &jd, &jh)));
        /* Keep b gently moving every frame so it never reaches sleep_time_sec */
        for (int s = 0; s < 40; ++s) {
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_set_velocity(w, b, rmj_v3(0.0f, 0.2f, 0.0f), rmj_v3(0,0,0))));
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        }
        rmj_phys_body_state sa, sb;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, a, &sa)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, b, &sb)));
        ASSERT_TRUE(!sa.sleeping && !sb.sleeping);
        /* Once calm together, BOTH sleep simultaneously */
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_set_velocity(w, a, rmj_v3(0,0,0), rmj_v3(0,0,0))));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_set_velocity(w, b, rmj_v3(0,0,0), rmj_v3(0,0,0))));
        bool saw_partial = false;
        for (int s = 0; s < 40; ++s) {
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, a, &sa)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, b, &sb)));
            if (sa.sleeping != sb.sleeping) saw_partial = true;
        }
        ASSERT_TRUE(!saw_partial && sa.sleeping && sb.sleeping);
        rmj_physics_destroy(w);
    }

    /* 3. Internal substeps=4: 100:1 stack & 1:50 chain at single 60 Hz step + user force persistence + vehicle parity + ENTER preserved */
    {
        rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
        wd.max_bodies = 32U;
        wd.max_joints = 32U;
        wd.solver_iterations = 12U;
        wd.substeps = 4U;
        rmj_physics_world* w = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&wd, &w)));

        rmj_phys_body_desc gd = RMJ_DESC_INIT(rmj_phys_body_desc);
        gd.type = RMJ_PHYS_BODY_STATIC; gd.shape.type = RMJ_PHYS_SHAPE_PLANE;
        gd.shape.leaf.data.plane.normal = rmj_v3(0, 1, 0); gd.friction = 0.7f;
        rmj_phys_body_h gr;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &gd, &gr)));

        /* 100:1 stack via single 60 Hz call with substeps=4 */
        rmj_phys_body_desc b1 = RMJ_DESC_INIT(rmj_phys_body_desc);
        b1.type = RMJ_PHYS_BODY_DYNAMIC; b1.shape.type = RMJ_PHYS_SHAPE_BOX;
        b1.shape.leaf.data.box.half_extents = rmj_v3(0.5f, 0.5f, 0.5f);
        b1.position = rmj_v3(0, 0.5f, 0); b1.mass = 1.0f; b1.restitution = 0.0f; b1.friction = 0.7f;
        rmj_phys_body_h bot, top;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &b1, &bot)));
        b1.position = rmj_v3(0, 1.5f, 0); b1.mass = 100.0f;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &b1, &top)));
        for (int s = 0; s < 180; ++s) {
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        }
        rmj_phys_body_state sb, st;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, bot, &sb)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, top, &st)));
        ASSERT_TRUE(sb.position.y > 0.45f && sb.position.y < 0.55f);
        ASSERT_TRUE(st.position.y > 1.40f && st.position.y < 1.60f);
        rmj_physics_stats wst = { 0 };
        rmj_physics_get_stats(w, &wst);
        ASSERT_TRUE(wst.step_count == 180U);

        /* Falling sphere hits floor during substep 0 -> CONTACT_ENTER must survive to step output */
        rmj_phys_body_desc fd = RMJ_DESC_INIT(rmj_phys_body_desc);
        fd.type = RMJ_PHYS_BODY_DYNAMIC; fd.shape.type = RMJ_PHYS_SHAPE_SPHERE;
        fd.shape.leaf.data.sphere.radius = 0.5f;
        fd.position = rmj_v3(10.0f, 0.52f, 0.0f);
        fd.linear_velocity = rmj_v3(0.0f, -10.0f, 0.0f);
        fd.mass = 1.0f; fd.restitution = 0.0f;
        rmj_phys_body_h dropper;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &fd, &dropper)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        const rmj_phys_contact_event* evs = NULL;
        rmj_u32 ec = rmj_physics_get_contact_events(w, &evs);
        bool saw_enter = false;
        for (rmj_u32 e = 0U; e < ec; ++e) {
            if (evs[e].phase == RMJ_PHYS_CONTACT_ENTER &&
                (rmj_handle_eq(evs[e].body_a.handle, dropper.handle) ||
                 rmj_handle_eq(evs[e].body_b.handle, dropper.handle))) {
                saw_enter = true;
            }
        }
        ASSERT_TRUE(saw_enter);

        /* Lifting dropper out of contact under substeps=4 must emit CONTACT_EXIT */
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_set_pose(w, dropper, rmj_v3(10.0f, 5.0f, 0.0f), rmj_quat_id())));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        ec = rmj_physics_get_contact_events(w, &evs);
        bool saw_exit = false;
        for (rmj_u32 e = 0U; e < ec; ++e) {
            if (evs[e].phase == RMJ_PHYS_CONTACT_EXIT &&
                (rmj_handle_eq(evs[e].body_a.handle, dropper.handle) ||
                 rmj_handle_eq(evs[e].body_b.handle, dropper.handle))) {
                saw_exit = true;
            }
        }
        ASSERT_TRUE(saw_exit);

        /* Fracture deduplication across substeps=4: high-speed impact emits at most 1 BODY_FRACTURED */
        rmj_phys_body_desc frd = RMJ_DESC_INIT(rmj_phys_body_desc);
        frd.type = RMJ_PHYS_BODY_DYNAMIC; frd.shape.type = RMJ_PHYS_SHAPE_BOX;
        frd.shape.leaf.data.box.half_extents = rmj_v3(0.4f, 0.4f, 0.4f);
        frd.position = rmj_v3(-10.0f, 0.45f, 0.0f);
        frd.linear_velocity = rmj_v3(0.0f, -25.0f, 0.0f);
        frd.mass = 2.0f; frd.restitution = 0.0f; frd.break_impulse = 1.0f;
        rmj_phys_body_h fragile;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &frd, &fragile)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        const rmj_phys_destruction_event* devs = NULL;
        rmj_u32 dec = rmj_physics_get_destruction_events(w, &devs);
        rmj_u32 frag_events = 0U;
        for (rmj_u32 d = 0U; d < dec; ++d) {
            if (devs[d].type == RMJ_PHYS_DESTRUCT_BODY_FRACTURED &&
                (rmj_handle_eq(devs[d].body_a.handle, fragile.handle) ||
                 rmj_handle_eq(devs[d].body_b.handle, fragile.handle))) {
                frag_events++;
            }
        }
        ASSERT_TRUE(frag_events == 1U);

        /* 1:50 mass-ratio chain under substeps=4 at single 60 Hz step stays tightly coupled */
        rmj_phys_body_desc anc_d = RMJ_DESC_INIT(rmj_phys_body_desc);
        anc_d.type = RMJ_PHYS_BODY_STATIC; anc_d.shape.type = RMJ_PHYS_SHAPE_SPHERE;
        anc_d.shape.leaf.data.sphere.radius = 0.2f; anc_d.position = rmj_v3(20.0f, 10.0f, 0.0f);
        rmj_phys_body_h ch_anc, ch_l1, ch_l2;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &anc_d, &ch_anc)));
        rmj_phys_body_desc lkd = RMJ_DESC_INIT(rmj_phys_body_desc);
        lkd.type = RMJ_PHYS_BODY_DYNAMIC; lkd.shape.type = RMJ_PHYS_SHAPE_BOX;
        lkd.shape.leaf.data.box.half_extents = rmj_v3(0.15f, 0.4f, 0.15f);
        lkd.position = rmj_v3(20.0f, 9.5f, 0.0f); lkd.mass = 1.0f; lkd.allow_sleep = false;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &lkd, &ch_l1)));
        lkd.position = rmj_v3(20.0f, 8.5f, 0.0f); lkd.mass = 50.0f;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &lkd, &ch_l2)));
        rmj_phys_joint_desc cjd = RMJ_DESC_INIT(rmj_phys_joint_desc);
        cjd.type = RMJ_PHYS_JOINT_BALL_SOCKET; cjd.collide_connected = false;
        cjd.body_a = ch_anc; cjd.body_b = ch_l1;
        cjd.local_anchor_a = rmj_v3(0, 0, 0); cjd.local_anchor_b = rmj_v3(0, 0.5f, 0);
        rmj_phys_joint_h cj1, cj2;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &cjd, &cj1)));
        cjd.body_a = ch_l1; cjd.body_b = ch_l2;
        cjd.local_anchor_a = rmj_v3(0, -0.5f, 0); cjd.local_anchor_b = rmj_v3(0, 0.5f, 0);
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &cjd, &cj2)));
        for (int s = 0; s < 120; ++s) {
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        }
        rmj_phys_joint_state cjs1, cjs2;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, cj1, &cjs1)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, cj2, &cjs2)));
        ASSERT_TRUE(isfinite(cjs1.position_error) && cjs1.position_error < 0.01f && cjs1.reaction_force < 650.0f);
        ASSERT_TRUE(isfinite(cjs2.position_error) && cjs2.position_error < 0.01f && cjs2.reaction_force < 650.0f);

        /* Failed parallel_for aborts immediately and does NOT break joints */
        cjd.break_force = 0.01f;
        cjd.body_a = ch_anc; cjd.body_b = ch_l2;
        cjd.local_anchor_a = rmj_v3(0, 0, 0); cjd.local_anchor_b = rmj_v3(0, 0.5f, 0);
        rmj_phys_joint_h brk_j;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &cjd, &brk_j)));
        ASSERT_TRUE(rmj_physics_step_parallel(w, 1.0f / 60.0f, fail_parallel_for_cb, NULL) == RMJ_ERR_OUT_OF_MEMORY);
        rmj_phys_joint_state bjs;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, brk_j, &bjs)));
        ASSERT_TRUE(!bjs.broken);
        rmj_physics_destroy(w);

        /* User force persistence across substeps=4 matches substeps=1 */
        rmj_f32 vx[2] = { 0.0f, 0.0f };
        for (int k = 0; k < 2; ++k) {
            rmj_physics_world_desc fwd = RMJ_DESC_INIT(rmj_physics_world_desc);
            fwd.zero_gravity = true; fwd.max_bodies = 4U; fwd.substeps = (k == 0) ? 1U : 4U;
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&fwd, &w)));
            rmj_phys_body_desc ud = RMJ_DESC_INIT(rmj_phys_body_desc);
            ud.type = RMJ_PHYS_BODY_DYNAMIC; ud.shape.type = RMJ_PHYS_SHAPE_SPHERE;
            ud.shape.leaf.data.sphere.radius = 0.5f; ud.mass = 2.0f; ud.linear_damping = 0.0f;
            rmj_phys_body_h ub;
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &ud, &ub)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_add_force(w, ub, rmj_v3(120.0f, 0.0f, 0.0f))));
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
            rmj_phys_body_state us;
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(w, ub, &us)));
            vx[k] = us.linear_velocity.x;
            rmj_physics_destroy(w);
        }
        /* F/m * dt = 60 * (1/60) = 1.0 m/s for both substeps=1 and substeps=4 */
        ASSERT_TRUE(fabsf(vx[0] - 1.0f) < 1e-3f && fabsf(vx[1] - 1.0f) < 1e-3f);

        /* Vehicle with substeps=4 matches substeps=1 closely (no 4x force amplification) */
        rmj_f32 vspd[2] = { 0.0f, 0.0f };
        for (int k = 0; k < 2; ++k) {
            rmj_physics_world_desc vwd = RMJ_DESC_INIT(rmj_physics_world_desc);
            vwd.max_bodies = 8U; vwd.max_vehicles = 2U; vwd.substeps = (k == 0) ? 1U : 4U;
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&vwd, &w)));
            rmj_phys_body_desc vgd = RMJ_DESC_INIT(rmj_phys_body_desc);
            vgd.type = RMJ_PHYS_BODY_STATIC; vgd.shape.type = RMJ_PHYS_SHAPE_PLANE;
            vgd.shape.leaf.data.plane.normal = rmj_v3(0, 1, 0); vgd.friction = 1.0f;
            rmj_phys_body_h vgr, ch;
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &vgd, &vgr)));
            rmj_phys_body_desc cd = RMJ_DESC_INIT(rmj_phys_body_desc);
            cd.type = RMJ_PHYS_BODY_DYNAMIC; cd.position = rmj_v3(0, 0.7f, 0);
            cd.shape.type = RMJ_PHYS_SHAPE_BOX; cd.shape.leaf.data.box.half_extents = rmj_v3(0.9f, 0.4f, 2.0f);
            cd.mass = 1200.0f; cd.allow_sleep = false;
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &cd, &ch)));
            rmj_phys_vehicle_desc vd = RMJ_DESC_INIT(rmj_phys_vehicle_desc);
            vd.chassis = ch; vd.wheel_count = 4U;
            const rmj_vec3 hps[4] = { {-0.8f,-0.2f,-1.3f}, {0.8f,-0.2f,-1.3f}, {-0.8f,-0.2f,1.3f}, {0.8f,-0.2f,1.3f} };
            for (int wi = 0; wi < 4; ++wi) {
                vd.wheels[wi].hardpoint_local = hps[wi]; vd.wheels[wi].rest_length = 0.5f;
                vd.wheels[wi].wheel_radius = 0.35f; vd.wheels[wi].suspension_stiffness = 22000.0f;
                vd.wheels[wi].suspension_damping = 3800.0f; vd.wheels[wi].max_force = 25000.0f;
                vd.wheels[wi].tire_grip = 1.5f; vd.wheels[wi].driven = (wi >= 2);
            }
            rmj_phys_vehicle_h vh;
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_create(w, &vd, &vh)));
            rmj_phys_vehicle_input vin = { 0 };
            vin.throttle = 1.0f; vin.engine_force = 4800.0f;
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_set_input(w, vh, &vin)));
            for (int s = 0; s < 60; ++s) ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
            rmj_phys_drivetrain_state dts;
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_vehicle_get_drivetrain_state(w, vh, &dts)));
            vspd[k] = dts.vehicle_speed_ms;
            rmj_physics_destroy(w);
        }
        ASSERT_TRUE(vspd[0] > 1.0f && fabsf(vspd[1] - vspd[0]) < 1.2f);
    }

    /* 4. Body-local warm start on velocity-rotating FIXED joint + HINGE limit hysteresis clear */
    {
        rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
        wd.zero_gravity = true; wd.max_bodies = 8U; wd.max_joints = 8U;
        rmj_physics_world* w = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&wd, &w)));
        rmj_phys_body_desc bd = RMJ_DESC_INIT(rmj_phys_body_desc);
        bd.type = RMJ_PHYS_BODY_KINEMATIC; bd.shape.type = RMJ_PHYS_SHAPE_BOX;
        bd.shape.leaf.data.box.half_extents = rmj_v3(0.4f, 0.2f, 0.2f);
        rmj_phys_body_h a, b;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &a)));
        bd.type = RMJ_PHYS_BODY_DYNAMIC; bd.position = rmj_v3(1.0f, 0.0f, 0.0f); bd.mass = 2.0f; bd.allow_sleep = false;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &b)));
        rmj_phys_joint_desc jd = RMJ_DESC_INIT(rmj_phys_joint_desc);
        jd.type = RMJ_PHYS_JOINT_FIXED; jd.body_a = a; jd.body_b = b;
        jd.local_anchor_a = rmj_v3(0.5f, 0.0f, 0.0f); jd.local_anchor_b = rmj_v3(-0.5f, 0.0f, 0.0f);
        jd.collide_connected = false;
        rmj_phys_joint_h fj;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &jd, &fj)));
        /* Use angular velocity (NOT set_pose) so prev_rot_a warm-start rotation runs every frame */
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_set_velocity(w, a, rmj_v3(0, 0, 0), rmj_v3(0, 3.0f, 0))));
        for (int s = 0; s < 60; ++s) {
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        }
        rmj_phys_joint_state fjs;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, fj, &fjs)));
        ASSERT_TRUE(isfinite(fjs.position_error) && fjs.position_error < 0.05f);
        ASSERT_TRUE(isfinite(fjs.reaction_force) && isfinite(fjs.reaction_torque));

        /* HINGE limit hysteresis: push against upper limit, reverse into interior, confirm clean settle */
        rmj_phys_body_desc hbd = RMJ_DESC_INIT(rmj_phys_body_desc);
        hbd.type = RMJ_PHYS_BODY_STATIC; hbd.position = rmj_v3(6.0f, 0.0f, 0.0f);
        hbd.shape.type = RMJ_PHYS_SHAPE_SPHERE; hbd.shape.leaf.data.sphere.radius = 0.2f;
        rmj_phys_body_h hp, hd;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &hbd, &hp)));
        hbd.type = RMJ_PHYS_BODY_DYNAMIC; hbd.position = rmj_v3(7.0f, 0.0f, 0.0f);
        hbd.shape.type = RMJ_PHYS_SHAPE_BOX; hbd.shape.leaf.data.box.half_extents = rmj_v3(0.4f, 0.1f, 0.1f);
        hbd.mass = 1.0f; hbd.allow_sleep = false;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &hbd, &hd)));
        rmj_phys_joint_desc hjd = RMJ_DESC_INIT(rmj_phys_joint_desc);
        hjd.type = RMJ_PHYS_JOINT_HINGE; hjd.body_a = hp; hjd.body_b = hd;
        hjd.local_anchor_a = rmj_v3(0.5f, 0, 0); hjd.local_anchor_b = rmj_v3(-0.5f, 0, 0);
        hjd.local_axis_a = rmj_v3(0, 0, 1); hjd.enable_limits = true;
        hjd.min_angle_rad = -0.5f; hjd.max_angle_rad = 0.5f; hjd.collide_connected = false;
        rmj_phys_joint_h hj;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(w, &hjd, &hj)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_set_velocity(w, hd, rmj_v3(0, 0, 0), rmj_v3(0, 0, 6.0f))));
        for (int s = 0; s < 30; ++s) ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_set_velocity(w, hd, rmj_v3(0, 0, 0), rmj_v3(0, 0, -2.0f))));
        for (int s = 0; s < 15; ++s) ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        rmj_phys_joint_state hjs;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_get_state(w, hj, &hjs)));
        ASSERT_TRUE(isfinite(hjs.position_error) && hjs.position_error < 0.05f && isfinite(hjs.reaction_torque));
        rmj_physics_destroy(w);
    }

    /* 5. Island-buffer OOM fallback runs cleanly with zero leaks and recovers */
    {
        fail_alloc_ctx ctx = { rmj_memory_default_allocator(), 0U, UINT32_MAX, 0U };
        rmj_allocator fa = { fail_alloc_fn, fail_realloc_fn, fail_free_fn, &ctx };
        rmj_physics_world_desc wd = RMJ_DESC_INIT(rmj_physics_world_desc);
        wd.alloc = &fa; wd.max_bodies = 16U; wd.max_joints = 8U;
        rmj_physics_world* w = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&wd, &w)));
        rmj_phys_body_desc bd = RMJ_DESC_INIT(rmj_phys_body_desc);
        bd.type = RMJ_PHYS_BODY_DYNAMIC; bd.shape.type = RMJ_PHYS_SHAPE_SPHERE;
        bd.shape.leaf.data.sphere.radius = 0.5f; bd.position = rmj_v3(0, 1, 0); bd.mass = 1.0f;
        rmj_phys_body_h a, b;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &a)));
        bd.position = rmj_v3(0.4f, 1, 0);
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(w, &bd, &b)));
        for (rmj_u32 f = 0U; f < 10U; ++f) {
            ctx.calls = 0U; ctx.fail_at = f; ctx.failed_count = 0U;
            ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        }
        ctx.fail_at = UINT32_MAX;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(w, 1.0f / 60.0f)));
        rmj_physics_stats st = { 0 };
        rmj_physics_get_stats(w, &st);
        ASSERT_TRUE(st.island_count == 1U && st.max_island_size == 2U);
        rmj_phys_ray_hit rh;
        bool r_ov = true, o_ov = true;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_raycast_ex(w, rmj_v3(0, 5, 0), rmj_v3(0, -1, 0),
                                                            20.0f, 0U, RMJ_PHYS_BODY_INVALID, &rh, &r_ov)));
        rmj_phys_body_h ov_out[4];
        rmj_u32 ov_cnt = 0U;
        ASSERT_TRUE(rmj_result_is_ok(rmj_physics_overlap_sphere_ex(w, rmj_v3(0, 1, 0), 2.0f, 0U,
                                                                   ov_out, 4U, &ov_cnt, &o_ov)));
        ASSERT_TRUE(rh.hit && !r_ov && ov_cnt == 2U && !o_ov);
        rmj_physics_destroy(w);
    }
    return 0;
}

int main(void) {
    if (!rmj_result_is_ok(rmj_memory_init())) return 1;
    rmj_log_set_level(RMJ_LOG_WARN);

    int fail = 0;
    int r;
    if ((r = test_eng001_chain_and_warm_start()) != 0) { fprintf(stderr, "  -> chain failed\n"); fail |= r; }
    if ((r = test_eng001_heavy_on_light_stack()) != 0) { fprintf(stderr, "  -> stack failed\n"); fail |= r; }
    if ((r = test_eng002_singularity_and_xpbd()) != 0) { fprintf(stderr, "  -> singularity/xpbd failed\n"); fail |= r; }
    if ((r = test_eng003_oom_and_overflow()) != 0) { fprintf(stderr, "  -> oom/overflow failed\n"); fail |= r; }
    if ((r = test_vehicle_ackermann_drivetrain_antiroll()) != 0) { fprintf(stderr, "  -> vehicle failed\n"); fail |= r; }
    if ((r = test_debug_draw_all_shapes_zero_alloc()) != 0) { fprintf(stderr, "  -> debug_draw failed\n"); fail |= r; }
    if ((r = test_scale_1000_dbvt_and_raycast()) != 0) { fprintf(stderr, "  -> scale_1000 failed\n"); fail |= r; }
    if ((r = test_audit_regressions()) != 0) { fprintf(stderr, "  -> audit_regressions failed\n"); fail |= r; }
    if ((r = test_b3_plus_upgrades()) != 0) { fprintf(stderr, "  -> b3_plus_upgrades failed\n"); fail |= r; }
    if (fail) {
        rmj_memory_check_leaks(true);
        rmj_memory_shutdown();
        return fail;
    }

    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_u64 val_errs = rmj_memory_validation_errors();
    rmj_memory_shutdown();
    if (leaks != 0U || val_errs != 0U) {
        fprintf(stderr, "FAIL: leaks=%llu val_errs=%llu\n",
                (unsigned long long)leaks, (unsigned long long)val_errs);
        return 1;
    }
    printf("PASS: test_physics_b3\n");
    return 0;
}
