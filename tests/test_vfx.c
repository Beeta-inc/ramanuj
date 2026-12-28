#include "ramanuj/core/alloc.h"
#include "ramanuj/core/math.h"
#include "ramanuj/vfx/vfx.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

typedef struct custom_col_ctx {
    rmj_f32 wall_x;
    rmj_u32 hits;
    bool    kill_mode;
} custom_col_ctx;

static void custom_wall_collider(void* user_data,
                                 rmj_vec3 prev_pos,
                                 rmj_vec3 next_pos,
                                 rmj_vfx_collision_hit* out_hit) {
    custom_col_ctx* ctx = (custom_col_ctx*)user_data;
    if (prev_pos.x <= ctx->wall_x && next_pos.x > ctx->wall_x) {
        ctx->hits++;
        out_hit->hit = true;
        out_hit->kill = ctx->kill_mode;
        out_hit->point = rmj_v3(ctx->wall_x, next_pos.y, next_pos.z);
        out_hit->normal = rmj_v3(-1.0f, 0.0f, 0.0f);
        out_hit->restitution = 0.8f;
    }
}

static rmj_vfx_emitter_desc make_base_emitter(void) {
    rmj_vfx_emitter_desc e;
    memset(&e, 0, sizeof(e));
    e.renderer = RMJ_VFX_RENDER_SPRITE;
    e.sim_mode = RMJ_VFX_SIM_CPU;
    e.shape = RMJ_VFX_SHAPE_POINT;
    e.max_particles = 64U;
    e.spawn_rate = 0.0f;
    e.looping = true;
    e.base_velocity = rmj_v3(0.0f, 2.0f, 0.0f);
    e.velocity_spread = 0.0f;
    e.life_min = 1.0f;
    e.life_max = 1.0f;
    e.size_start = 1.0f;
    e.size_end = 3.0f;
    e.spin_rad_s = 2.0f;
    e.color_start = rmj_v4(1.0f, 0.0f, 0.0f, 1.0f);
    e.color_mid   = rmj_v4(0.0f, 1.0f, 0.0f, 0.5f);
    e.color_end   = rmj_v4(0.0f, 0.0f, 1.0f, 0.0f);
    e.emissive_scale = 2.0f;
    e.gravity = rmj_v3(0.0f, -9.8f, 0.0f);
    e.drag = 0.0f;
    e.seed = 12345U;
    return e;
}

static int test_validation_and_ubo(void) {
    rmj_vfx_emitter_desc em = make_base_emitter();
    rmj_vfx_system_desc sd = RMJ_DESC_INIT(rmj_vfx_system_desc);
    sd.emitters = &em;
    sd.emitter_count = 1U;
    rmj_vfx_system_def* def = NULL;

    /* Bad args */
    ASSERT_TRUE(rmj_vfx_system_create(NULL, &def) == RMJ_ERR_INVALID_ARG);
    em.max_particles = 0U;
    ASSERT_TRUE(rmj_vfx_system_create(&sd, &def) == RMJ_ERR_INVALID_ARG);
    em.max_particles = 64U;
    em.shape = RMJ_VFX_SHAPE_SPHERE;
    em.shape_extents = rmj_v3(-1.0f, 0.0f, 0.0f);
    ASSERT_TRUE(rmj_vfx_system_create(&sd, &def) == RMJ_ERR_INVALID_ARG);
    em.shape = RMJ_VFX_SHAPE_BOX;
    em.shape_extents = rmj_v3(1.0f, -0.5f, 1.0f);
    ASSERT_TRUE(rmj_vfx_system_create(&sd, &def) == RMJ_ERR_INVALID_ARG);
    em.shape = RMJ_VFX_SHAPE_CONE;
    em.shape_extents = rmj_v3(0.0f, 1.0f, 0.0f);
    em.cone_angle_rad = 4.0f;
    ASSERT_TRUE(rmj_vfx_system_create(&sd, &def) == RMJ_ERR_INVALID_ARG);
    em.cone_angle_rad = 0.4f;
    em.bounce_restitution = 1.5f;
    ASSERT_TRUE(rmj_vfx_system_create(&sd, &def) == RMJ_ERR_INVALID_ARG);
    em.bounce_restitution = 0.5f;
    em.gravity = rmj_v3(NAN, 0.0f, 0.0f);
    ASSERT_TRUE(rmj_vfx_system_create(&sd, &def) == RMJ_ERR_INVALID_ARG);

    em = make_base_emitter();
    em.shape = RMJ_VFX_SHAPE_CONE;
    em.shape_extents = rmj_v3(0.0f, 1.0f, 0.0f);
    em.cone_angle_rad = 0.35f;
    em.local_offset = rmj_v3(1.0f, 2.0f, 3.0f);
    em.ground_plane_enabled = true;
    em.ground_plane_y = -0.5f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_system_create(&sd, &def)));
    ASSERT_TRUE(rmj_vfx_system_emitter_count(def) == 1U);

    rmj_vfx_sim_ubo ubo;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_build_sim_ubo(&em, rmj_v3(10.0f, 0.0f, 0.0f), 0.016f, &ubo)));
    ASSERT_TRUE(fabsf(ubo.emitter_pos_dt.x - 11.0f) < 1e-5f);
    ASSERT_TRUE(fabsf(ubo.emitter_pos_dt.y - 2.0f) < 1e-5f);
    ASSERT_TRUE(fabsf(ubo.emitter_pos_dt.w - 0.016f) < 1e-6f);
    ASSERT_TRUE(fabsf(ubo.shape_ext_type.w - (rmj_f32)RMJ_VFX_SHAPE_CONE) < 1e-5f);
    ASSERT_TRUE(fabsf(ubo.cone_params.x - 0.35f) < 1e-6f);
    ASSERT_TRUE(fabsf(ubo.misc_flags.z - 1.0f) < 1e-5f);

    rmj_vfx_system_destroy(def);
    return 0;
}

static int test_shapes_physics_gradient_and_cone(void) {
    rmj_vfx_emitter_desc ems[4];
    ems[0] = make_base_emitter(); /* POINT: exact gravity + gradient + size + spin */
    ems[0].renderer = RMJ_VFX_RENDER_SPRITE;
    ems[0].max_particles = 4U;

    ems[1] = make_base_emitter(); /* BOX */
    ems[1].renderer = RMJ_VFX_RENDER_MESH;
    ems[1].mesh_asset_id = 99ULL;
    ems[1].shape = RMJ_VFX_SHAPE_BOX;
    ems[1].shape_extents = rmj_v3(2.0f, 1.0f, 3.0f);
    ems[1].max_particles = 32U;

    ems[2] = make_base_emitter(); /* CONE */
    ems[2].shape = RMJ_VFX_SHAPE_CONE;
    ems[2].shape_extents = rmj_v3(0.0f, 1.0f, 0.0f);
    ems[2].cone_angle_rad = 0.30f;
    ems[2].base_velocity = rmj_v3(0.0f, 10.0f, 0.0f);
    ems[2].velocity_spread = 1.0f;
    ems[2].gravity = rmj_v3(0.0f, 0.0f, 0.0f);
    ems[2].max_particles = 64U;

    ems[3] = make_base_emitter(); /* GPU_COMPUTE skipped on CPU */
    ems[3].sim_mode = RMJ_VFX_SIM_GPU_COMPUTE;
    ems[3].spawn_rate = 100.0f;
    ems[3].max_particles = 16U;

    rmj_vfx_system_desc sd = RMJ_DESC_INIT(rmj_vfx_system_desc);
    sd.emitters = ems;
    sd.emitter_count = 4U;
    rmj_vfx_system_def* def = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_system_create(&sd, &def)));

    rmj_vfx_runtime_desc rd = RMJ_DESC_INIT(rmj_vfx_runtime_desc);
    rd.max_instances = 8U;
    rd.quality_tier = RMJ_VFX_QUALITY_HIGH;
    rmj_vfx_runtime* rt = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_create(&rd, &rt)));

    rmj_vfx_instance_h ih = RMJ_VFX_INSTANCE_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_spawn(rt, def, rmj_v3(0.0f, 5.0f, 0.0f), &ih)));

    /* Ref-count safety: destroy system def BEFORE instance simulates */
    rmj_vfx_system_destroy(def);
    def = NULL;

    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_emit_burst(rt, ih, 0U, 1U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_emit_burst(rt, ih, 1U, 16U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_emit_burst(rt, ih, 2U, 64U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_emit_burst(rt, ih, 3U, 8U)));

    /* Prime bursts at dt == 0 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(rt, 0.0f)));

    /* Step by 0.5s -> midpoint of life=1.0 -> color == color_mid, size == 2.0 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(rt, 0.25f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(rt, 0.25f)));

    const rmj_vfx_particle* pts = NULL;
    rmj_u32 cap = 0U, alive = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_get_particles(rt, ih, 0U, &pts, &cap, &alive)));
    ASSERT_TRUE(cap == 4U && alive == 1U);
    ASSERT_TRUE(fabsf(pts[0].pos_age.w - 0.5f) < 1e-5f);
    ASSERT_TRUE(fabsf(pts[0].color.y - 1.0f) < 1e-4f && fabsf(pts[0].color.x) < 1e-4f);
    ASSERT_TRUE(fabsf(pts[0].size_rot_seed.x - 2.0f) < 1e-4f);
    /* Semi-implicit Euler: v1 = 2 - 9.8*0.25 = -0.45, y1 = 5 - 0.1125; v2 = -2.9, y2 = 4.1625 */
    ASSERT_TRUE(fabsf(pts[0].pos_age.y - 4.1625f) < 1e-3f);
    ASSERT_TRUE(fabsf(pts[0].vel_life.y - (-2.9f)) < 1e-3f);

    /* Box extents */
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_get_particles(rt, ih, 1U, &pts, &cap, &alive)));
    ASSERT_TRUE(alive == 16U);
    for (rmj_u32 i = 0U; i < alive; ++i) {
        ASSERT_TRUE(fabsf(pts[i].pos_age.x) <= 2.001f);
        ASSERT_TRUE(fabsf(pts[i].pos_age.z) <= 3.001f);
    }

    /* Cone angles strictly within cone_angle_rad (+Y axis) */
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_get_particles(rt, ih, 2U, &pts, &cap, &alive)));
    ASSERT_TRUE(alive == 64U);
    rmj_f32 min_cos = cosf(0.30f) - 1e-4f;
    for (rmj_u32 i = 0U; i < alive; ++i) {
        rmj_vec3 v = rmj_v3(pts[i].vel_life.x, pts[i].vel_life.y, pts[i].vel_life.z);
        rmj_f32 spd = rmj_v3_len(v);
        ASSERT_TRUE(spd > 8.9f && spd < 11.1f);
        ASSERT_TRUE((v.y / spd) >= min_cos);
    }

    /* GPU_COMPUTE emitter skipped on CPU */
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_get_particles(rt, ih, 3U, &pts, &cap, &alive)));
    ASSERT_TRUE(alive == 0U);

    /* Advance past life_max=1.0 -> all die */
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(rt, 0.6f)));
    rmj_vfx_stats st;
    rmj_vfx_runtime_get_stats(rt, &st);
    ASSERT_TRUE(st.total_alive_particles == 0U);

    /* Stale handle check after despawn + slot reuse */
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_despawn(rt, ih)));
    ASSERT_TRUE(rmj_vfx_set_position(rt, ih, rmj_v3(1, 2, 3)) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(rmj_vfx_emit_burst(rt, ih, 0U, 1U) == RMJ_ERR_STALE_HANDLE);

    rmj_vfx_runtime_destroy(rt);
    return 0;
}

static int test_collisions_ribbon_quality_and_determinism(void) {
    /* 1) Ground plane bounce + kill_on_collide */
    rmj_vfx_emitter_desc em = make_base_emitter();
    em.base_velocity = rmj_v3(0.0f, -10.0f, 0.0f);
    em.gravity = rmj_v3(0.0f, 0.0f, 0.0f);
    em.ground_plane_enabled = true;
    em.ground_plane_y = 0.0f;
    em.bounce_restitution = 0.5f;
    em.life_min = em.life_max = 2.0f;
    rmj_vfx_system_desc sd = RMJ_DESC_INIT(rmj_vfx_system_desc);
    sd.emitters = &em; sd.emitter_count = 1U;
    rmj_vfx_system_def* bounce_def = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_system_create(&sd, &bounce_def)));

    rmj_vfx_runtime_desc rd = RMJ_DESC_INIT(rmj_vfx_runtime_desc);
    rd.quality_tier = RMJ_VFX_QUALITY_HIGH;
    rmj_vfx_runtime* rt = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_create(&rd, &rt)));

    rmj_vfx_instance_h bi;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_spawn_event_burst(rt, bounce_def, rmj_v3(0.0f, 0.5f, 0.0f), 4U, &bi)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(rt, 0.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(rt, 0.1f))); /* y=0.5-1.0=-0.5 -> bounce to 0, vy=+5 */
    const rmj_vfx_particle* pts = NULL;
    rmj_u32 alive = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_get_particles(rt, bi, 0U, &pts, NULL, &alive)));
    ASSERT_TRUE(alive == 4U);
    ASSERT_TRUE(fabsf(pts[0].pos_age.y) < 1e-5f && fabsf(pts[0].vel_life.y - 5.0f) < 1e-4f);
    rmj_vfx_runtime_destroy(rt);
    rmj_vfx_system_destroy(bounce_def);

    /* 2) Custom collision callback + kill mode */
    em = make_base_emitter();
    em.base_velocity = rmj_v3(10.0f, 0.0f, 0.0f);
    em.gravity = rmj_v3(0.0f, 0.0f, 0.0f);
    em.life_min = em.life_max = 2.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_system_create(&sd, &bounce_def)));

    custom_col_ctx cctx = { .wall_x = 1.0f, .hits = 0U, .kill_mode = false };
    rd.collision_fn = custom_wall_collider;
    rd.collision_user_data = &cctx;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_create(&rd, &rt)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_spawn_event_burst(rt, bounce_def, rmj_v3(0.0f, 0.0f, 0.0f), 2U, &bi)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(rt, 0.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(rt, 0.2f))); /* crosses x=1.0 -> reflects to vx=-8 */
    ASSERT_TRUE(cctx.hits == 2U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_get_particles(rt, bi, 0U, &pts, NULL, &alive)));
    ASSERT_TRUE(alive == 2U && fabsf(pts[0].vel_life.x - (-8.0f)) < 1e-4f);
    cctx.kill_mode = true;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_set_position(rt, bi, rmj_v3(0.0f, 0.0f, 0.0f))));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_emit_burst(rt, bi, 0U, 2U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(rt, 0.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(rt, 0.2f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_get_particles(rt, bi, 0U, &pts, NULL, &alive)));
    ASSERT_TRUE(alive == 2U); /* only previous reflected particles survive */
    rmj_vfx_runtime_destroy(rt);
    rmj_vfx_system_destroy(bounce_def);

    /* 3) Ribbon ring + expiry filtering */
    rmj_vfx_emitter_desc rem = make_base_emitter();
    rem.renderer = RMJ_VFX_RENDER_RIBBON;
    rem.ribbon_width = 0.5f;
    rem.ribbon_max_points = 8U;
    rem.life_min = rem.life_max = 0.12f;
    sd.emitters = &rem;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_system_create(&sd, &bounce_def)));
    rd.collision_fn = NULL; rd.collision_user_data = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_create(&rd, &rt)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_spawn(rt, bounce_def, rmj_v3(0.0f, 0.0f, 0.0f), &bi)));
    for (int f = 0; f < 5; ++f) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_set_position(rt, bi, rmj_v3((rmj_f32)f, 0.0f, 0.0f))));
        ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(rt, 0.04f)));
    }
    rmj_vfx_ribbon_point rpts[8];
    rmj_u32 rcnt = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_get_ribbon_points(rt, bi, 0U, rpts, 8U, &rcnt)));
    /* Total time 0.20s, life 0.12s -> oldest samples expired, newest strictly ascending in x */
    ASSERT_TRUE(rcnt >= 2U && rcnt < 5U);
    for (rmj_u32 i = 1U; i < rcnt; ++i) {
        ASSERT_TRUE(rpts[i].pos.x > rpts[i - 1U].pos.x);
        ASSERT_TRUE(rpts[i].age < rpts[i].life);
    }
    rmj_vfx_runtime_destroy(rt);
    rmj_vfx_system_destroy(bounce_def);

    /* 4) Quality tier scaling + deterministic replay + overflow saturation */
    rmj_vfx_emitter_desc qem = make_base_emitter();
    qem.max_particles = 100U;
    qem.shape = RMJ_VFX_SHAPE_SPHERE;
    qem.shape_extents = rmj_v3(2.0f, 0.0f, 0.0f);
    qem.velocity_spread = 1.5f;
    qem.noise_amp = 2.0f;
    qem.noise_freq = 3.0f;
    qem.drag = 0.2f;
    sd.emitters = &qem;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_system_create(&sd, &bounce_def)));

    rmj_vfx_runtime *rt_a = NULL, *rt_b = NULL;
    rd.quality_tier = RMJ_VFX_QUALITY_LOW;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_create(&rd, &rt_a)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_create(&rd, &rt_b)));
    rmj_vfx_instance_h ha, hb;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_spawn_event_burst(rt_a, bounce_def, rmj_v3(0, 1, 0), UINT32_MAX, &ha)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_emit_burst(rt_a, ha, 0U, 50U))); /* saturates cleanly */
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_spawn_event_burst(rt_b, bounce_def, rmj_v3(0, 1, 0), 100U, &hb)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(rt_a, 0.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(rt_b, 0.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(rt_a, 0.05f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(rt_b, 0.05f)));

    const rmj_vfx_particle *pa = NULL, *pb = NULL;
    rmj_u32 aa = 0U, ab = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_get_particles(rt_a, ha, 0U, &pa, NULL, &aa)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_get_particles(rt_b, hb, 0U, &pb, NULL, &ab)));
    ASSERT_TRUE(aa == 25U && ab == 25U); /* LOW = 0.25 * 100 */
    ASSERT_TRUE(memcmp(pa, pb, sizeof(rmj_vfx_particle) * 100U) == 0);

    rmj_vfx_runtime_set_quality(rt_a, RMJ_VFX_QUALITY_MEDIUM);
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_emit_burst(rt_a, ha, 0U, 100U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(rt_a, 0.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_get_particles(rt_a, ha, 0U, &pa, NULL, &aa)));
    ASSERT_TRUE(aa == 50U);

    rmj_vfx_runtime_destroy(rt_a);
    rmj_vfx_runtime_destroy(rt_b);
    rmj_vfx_system_destroy(bounce_def);
    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));
    if (test_validation_and_ubo() != 0) return 1;
    if (test_shapes_physics_gradient_and_cone() != 0) return 1;
    if (test_collisions_ribbon_quality_and_determinism() != 0) return 1;
    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0ULL);
    rmj_memory_shutdown();
    printf("PASS: test_vfx (sprite/ribbon/mesh, cone/box/sphere, bounce/callback, quality, deterministic, 0 leaks)\n");
    return 0;
}
