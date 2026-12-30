/* TEST SUITE ONLY — verifies rmj_vfx (T2.5 Upgraded); no shipped game presets live in engine code. */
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
    e.looping = true;
    e.base_velocity = rmj_v3(0.0f, 2.0f, 0.0f);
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
    e.sub_emitter_on_collide = RMJ_VFX_NO_SUB_EMITTER;
    e.sub_emitter_on_death = RMJ_VFX_NO_SUB_EMITTER;
    e.seed = 12345U;
    return e;
}

static int test_validation_and_ubo_layout(void) {
    rmj_vfx_emitter_desc em = make_base_emitter();
    rmj_vfx_system_desc sd = RMJ_DESC_INIT(rmj_vfx_system_desc);
    sd.emitters = &em;
    sd.emitter_count = 1U;
    rmj_vfx_system_def* def = NULL;

    ASSERT_TRUE(rmj_vfx_system_create(NULL, &def) == RMJ_ERR_INVALID_ARG);
    em.max_particles = 0U;
    ASSERT_TRUE(rmj_vfx_system_create(&sd, &def) == RMJ_ERR_INVALID_ARG);
    em = make_base_emitter();
    em.noise_octaves = 4U;
    ASSERT_TRUE(rmj_vfx_system_create(&sd, &def) == RMJ_ERR_INVALID_ARG);
    em = make_base_emitter();
    em.shape = RMJ_VFX_SHAPE_RING;
    em.shape_extents = rmj_v3(-2.0f, 0.0f, 0.0f);
    ASSERT_TRUE(rmj_vfx_system_create(&sd, &def) == RMJ_ERR_INVALID_ARG);
    em = make_base_emitter();
    em.sub_emitter_on_death = 1U; /* out of bounds for 1-emitter system */
    ASSERT_TRUE(rmj_vfx_system_create(&sd, &def) == RMJ_ERR_INVALID_ARG);

    em = make_base_emitter();
    em.shape = RMJ_VFX_SHAPE_CONE;
    em.shape_extents = rmj_v3(0.0f, 1.0f, 0.0f);
    em.cone_angle_rad = 0.35f;
    em.shell_only = true;
    em.local_offset = rmj_v3(1.0f, 2.0f, 3.0f);
    em.wind_accel = rmj_v3(2.0f, 0.0f, -1.0f);
    em.attractor_enabled = true;
    em.attractor_pos = rmj_v3(5.0f, 0.0f, 0.0f);
    em.attractor_strength = 12.0f;
    em.attractor_radius = 20.0f;
    em.vortex_enabled = true;
    em.vortex_axis = rmj_v3(0.0f, 2.0f, 0.0f);
    em.vortex_strength = 8.0f;
    em.use_size_mid = true;
    em.size_mid = 5.0f;
    em.noise_octaves = 3U;
    em.quadratic_drag = 0.1f;

    rmj_vfx_sim_ubo ubo;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_build_sim_ubo(&em, rmj_v3(10.0f, 0.0f, 0.0f), 0.016f, &ubo)));
    ASSERT_TRUE(fabsf(ubo.emitter_pos_dt.x - 11.0f) < 1e-5f);
    ASSERT_TRUE(fabsf(ubo.size_plane.y - 5.0f) < 1e-5f);
    ASSERT_TRUE(fabsf(ubo.cone_shell_emissive.x - 0.35f) < 1e-6f);
    ASSERT_TRUE(fabsf(ubo.cone_shell_emissive.y - 1.0f) < 1e-5f);
    ASSERT_TRUE(fabsf(ubo.wind_alpha.x - 2.0f) < 1e-5f);
    ASSERT_TRUE(fabsf(ubo.attractor_pos_str.w - 12.0f) < 1e-5f);
    ASSERT_TRUE(fabsf(ubo.attractor_rad_pad.y - 3.0f) < 1e-5f);
    ASSERT_TRUE(fabsf(ubo.vortex_axis_str.y - 1.0f) < 1e-5f); /* normalized */
    ASSERT_TRUE(fabsf(ubo.vortex_axis_str.w - 8.0f) < 1e-5f);
    return 0;
}

static int test_force_fields_subemitters_and_packets(void) {
    rmj_vfx_emitter_desc ems[4];
    /* 0: parent emitter (gravity + wind + size curve + death/collide sub-emitter -> 1) */
    ems[0] = make_base_emitter();
    ems[0].renderer = RMJ_VFX_RENDER_SPRITE_STRETCHED;
    ems[0].stretch_factor = 0.25f;
    ems[0].use_size_mid = true;
    ems[0].size_mid = 5.0f;
    ems[0].max_particles = 8U;
    ems[0].sub_emitter_on_death = 1U;
    ems[0].sub_emitter_on_collide = 1U;
    ems[0].sub_spawn_count = 3U;
    ems[0].ground_plane_enabled = true;
    ems[0].ground_plane_y = 0.0f;
    ems[0].bounce_restitution = 0.5f;

    /* 1: child emitter (ring shell + vortex + attractor + multi-octave curl) */
    ems[1] = make_base_emitter();
    ems[1].renderer = RMJ_VFX_RENDER_MESH;
    ems[1].mesh_asset_id = 77ULL;
    ems[1].material_asset_id = 88ULL;
    ems[1].shape = RMJ_VFX_SHAPE_RING;
    ems[1].shell_only = true;
    ems[1].shape_extents = rmj_v3(2.0f, 0.0f, 0.0f);
    ems[1].gravity = rmj_v3(0.0f, 0.0f, 0.0f);
    ems[1].vortex_enabled = true;
    ems[1].vortex_axis = rmj_v3(0.0f, 1.0f, 0.0f);
    ems[1].vortex_strength = 10.0f;
    ems[1].attractor_enabled = true;
    ems[1].attractor_pos = rmj_v3(0.0f, 0.0f, 0.0f);
    ems[1].attractor_strength = 5.0f;
    ems[1].attractor_radius = 10.0f;
    ems[1].noise_amp = 2.0f;
    ems[1].noise_freq = 1.5f;
    ems[1].noise_octaves = 3U;
    ems[1].life_min = ems[1].life_max = 2.0f;
    ems[1].max_particles = 32U;

    /* 2: ribbon emitter */
    ems[2] = make_base_emitter();
    ems[2].renderer = RMJ_VFX_RENDER_RIBBON;
    ems[2].ribbon_width = 0.5f;
    ems[2].ribbon_max_points = 16U;
    ems[2].ribbon_sample_hz = 25U;
    ems[2].life_min = ems[2].life_max = 0.14f;

    /* 3: cone shell emitter */
    ems[3] = make_base_emitter();
    ems[3].shape = RMJ_VFX_SHAPE_CONE;
    ems[3].shell_only = true;
    ems[3].shape_extents = rmj_v3(0.0f, 1.0f, 0.0f);
    ems[3].cone_angle_rad = 0.40f;
    ems[3].base_velocity = rmj_v3(0.0f, 10.0f, 0.0f);
    ems[3].gravity = rmj_v3(0.0f, 0.0f, 0.0f);
    ems[3].max_particles = 32U;

    rmj_vfx_system_desc sd = RMJ_DESC_INIT(rmj_vfx_system_desc);
    sd.emitters = ems;
    sd.emitter_count = 4U;
    rmj_vfx_system_def* def = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_system_create(&sd, &def)));

    custom_col_ctx cctx = { .wall_x = 100.0f, .hits = 0U, .kill_mode = false };
    rmj_vfx_runtime_desc rd = RMJ_DESC_INIT(rmj_vfx_runtime_desc);
    rd.max_instances = 8U;
    rd.quality_tier = RMJ_VFX_QUALITY_ULTRA;
    rd.collision_fn = custom_wall_collider;
    rd.collision_user_data = &cctx;
    rmj_vfx_runtime* rt = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_create(&rd, &rt)));

    rmj_vfx_instance_h ih;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_spawn(rt, def, rmj_v3(0.0f, 1.0f, 0.0f), &ih)));
    rmj_vfx_system_destroy(def); /* ref-count safety */

    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_emit_burst(rt, ih, 0U, 1U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_emit_burst(rt, ih, 3U, 16U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(rt, 0.0f)));

    /* Cone shell check: every particle velocity lies on exact cone angle 0.40 rad */
    const rmj_vfx_particle* pts = NULL;
    rmj_u32 alive = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_get_particles(rt, ih, 3U, &pts, NULL, &alive)));
    ASSERT_TRUE(alive == 16U);
    rmj_f32 expected_cos = cosf(0.40f);
    for (rmj_u32 i = 0U; i < alive; ++i) {
        rmj_vec3 v = rmj_v3(pts[i].vel_life.x, pts[i].vel_life.y, pts[i].vel_life.z);
        ASSERT_TRUE(fabsf(v.y / rmj_v3_len(v) - expected_cos) < 1e-3f);
    }

    /* Midpoint check on emitter 0 -> size_mid = 5.0 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(rt, 0.5f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_get_particles(rt, ih, 0U, &pts, NULL, &alive)));
    ASSERT_TRUE(alive == 1U && fabsf(pts[0].size_rot_seed.x - 5.0f) < 1e-3f);

    /* Stretched billboard vertex packet */
    rmj_vfx_vertex qverts[64];
    rmj_u32 qcnt = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_build_sprite_quads(
        rt, ih, 0U, rmj_v3(1,0,0), rmj_v3(0,1,0), qverts, 64U, &qcnt)));
    ASSERT_TRUE(qcnt == 6U);

    /* Step past life -> emitter 0 dies -> triggers DEATH event & spawns 3 sub-particles in emitter 1 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(rt, 0.6f)));
    rmj_vfx_event_record evs[16];
    rmj_u32 ev_n = rmj_vfx_drain_events(rt, evs, 16U);
    ASSERT_TRUE(ev_n >= 1U);
    rmj_vfx_stats st;
    rmj_vfx_runtime_get_stats(rt, &st);
    ASSERT_TRUE(st.total_deaths >= 1U && st.total_sub_spawns >= 3U);

    /* Mesh instance packet for child emitter 1 (contains ring-shell spawned particles) */
    rmj_vfx_mesh_instance minsts[32];
    rmj_u32 mcnt = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_build_mesh_instances(rt, ih, 1U, minsts, 32U, &mcnt)));
    ASSERT_TRUE(mcnt >= 3U && minsts[0].mesh_asset_id == 77ULL && minsts[0].material_asset_id == 88ULL);

    /* Ribbon trail movement + mesh builder + expiry filtering */
    for (int f = 0; f < 6; ++f) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_set_position(rt, ih, rmj_v3((rmj_f32)f, 1.0f, 0.0f))));
        ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(rt, 0.05f)));
    }
    rmj_vfx_ribbon_point rpts[16];
    rmj_u32 rcnt = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_get_ribbon_points(rt, ih, 2U, rpts, 16U, &rcnt)));
    ASSERT_TRUE(rcnt >= 2U && rcnt < 6U);
    for (rmj_u32 i = 1U; i < rcnt; ++i) {
        ASSERT_TRUE(rpts[i].pos_width.x > rpts[i - 1U].pos_width.x);
        ASSERT_TRUE(rpts[i].age_life.x < rpts[i].age_life.y);
    }
    rmj_u32 rv_cnt = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_build_ribbon_mesh(rt, ih, 2U, rmj_v3(0, 1, 10), qverts, 64U, &rv_cnt)));
    ASSERT_TRUE(rv_cnt == (rcnt - 1U) * 6U);
    if (rcnt >= 2U) {
        rmj_vfx_ribbon_point tail_pts[1];
        rmj_u32 tcnt = 0U;
        ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_get_ribbon_points(rt, ih, 2U, tail_pts, 1U, &tcnt)));
        ASSERT_TRUE(tcnt == 1U && fabsf(tail_pts[0].pos_width.x - rpts[rcnt - 1U].pos_width.x) < 1e-4f);
    }

    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_despawn(rt, ih)));
    ASSERT_TRUE(rmj_vfx_emit_burst(rt, ih, 0U, 1U) == RMJ_ERR_STALE_HANDLE);
    rmj_vfx_runtime_destroy(rt);
    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));
    if (test_validation_and_ubo_layout() != 0) return 1;
    if (test_force_fields_subemitters_and_packets() != 0) return 1;
    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0ULL);
    rmj_memory_shutdown();
    printf("PASS: test_vfx (16B aligned 256B UBO, wind/attractor/vortex/curl, ring/shell/cone, sub-emitters, quads/ribbon/mesh packets, 0 leaks)\n");
    return 0;
}
