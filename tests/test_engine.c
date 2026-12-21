#include "ramanuj/engine.h"
#include "ramanuj/core/alloc.h"
#include "ramanuj/core/profiler.h"
#include "ramanuj/core/arena.h"
#include "ramanuj/core/log.h"
#include "ramanuj/render/bvh.h"
#include "ramanuj/render/texture.h"
#include "ramanuj/render/spirv_embed.h"
#include "ramanuj/render/shader_watch.h"
#include "ramanuj/core/math_ext.h"
#include "ramanuj/lang/rlang.h"
#include "ramanuj/world/terrain.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <zlib.h>
#include <unistd.h>

#define TEST_ASSERT(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1; \
    } \
} while (0)

static int test_core_math_and_arena(void) {
    rmj_arena a;
    TEST_ASSERT(rmj_arena_init(&a, 1024));
    u32* arr = RMJ_ARENA_PUSH_ARRAY(&a, u32, 16);
    TEST_ASSERT(arr != NULL);
    TEST_ASSERT(((uintptr_t)arr % _Alignof(u32)) == 0);
    rmj_arena_reset(&a);
    TEST_ASSERT(a.offset == 0);
    rmj_arena_destroy(&a);

    rmj_quat q = rmj_quat_from_axis_angle(rmj_v3(0, 1, 0), RMJ_PI * 0.5f);
    rmj_vec3 v = rmj_quat_rotate(q, rmj_v3(1, 0, 0));
    TEST_ASSERT(fabsf(v.x) < 1e-4f);
    TEST_ASSERT(fabsf(v.z + 1.0f) < 1e-4f);
    return 0;
}

static int test_physics_fidelity(void) {
    rmj_physics_desc desc = {
        .max_bodies = 64,
        .max_joints = 32,
        .gravity = {0, -9.81f, 0},
        .solver_iterations = 12,
        .substeps = 4,
        .fixed_dt = 1.0f / 60.0f
    };
    rmj_physics_world* w = rmj_physics_create(&desc);
    TEST_ASSERT(w != NULL);

    /* Static floor */
    rmj_rigid_body floor_b = {
        .flags = RMJ_BODY_STATIC,
        .rot = rmj_quat_identity(),
        .restitution = 0.2f,
        .friction = 0.8f,
        .collider = {.type = RMJ_SHAPE_PLANE, .data.plane = {.normal = {0, 1, 0}, .distance = 0.0f}}
    };
    TEST_ASSERT(rmj_physics_add_body(w, &floor_b) != 0);

    /* Stack of 2 dynamic boxes */
    rmj_rigid_body box1 = {
        .pos = {0, 0.55f, 0}, .rot = rmj_quat_identity(), .mass = 2.0f, .friction = 0.8f,
        .collider = {.type = RMJ_SHAPE_BOX, .data.box = {.half_extents = {0.5f, 0.5f, 0.5f}}}
    };
    rmj_rigid_body box2 = {
        .pos = {0, 1.65f, 0}, .rot = rmj_quat_identity(), .mass = 2.0f, .friction = 0.8f,
        .collider = {.type = RMJ_SHAPE_BOX, .data.box = {.half_extents = {0.5f, 0.5f, 0.5f}}}
    };
    u32 id1 = rmj_physics_add_body(w, &box1);
    u32 id2 = rmj_physics_add_body(w, &box2);

    /* Pendulum joint test */
    rmj_rigid_body anchor = {
        .pos = {5.0f, 5.0f, 0.0f}, .rot = rmj_quat_identity(), .flags = RMJ_BODY_STATIC,
        .collider = {.type = RMJ_SHAPE_SPHERE, .data.sphere.radius = 0.1f}
    };
    rmj_rigid_body bob = {
        .pos = {7.0f, 5.0f, 0.0f}, .rot = rmj_quat_identity(), .mass = 1.0f,
        .collider = {.type = RMJ_SHAPE_SPHERE, .data.sphere.radius = 0.25f}
    };
    u32 aid = rmj_physics_add_body(w, &anchor);
    u32 bid = rmj_physics_add_body(w, &bob);
    rmj_joint j = {
        .type = RMJ_JOINT_DISTANCE,
        .body_a = aid, .body_b = bid,
        .target_distance = 2.0f, .stiffness = 0.95f
    };
    TEST_ASSERT(rmj_physics_add_joint(w, &j) != 0);

    for (int i = 0; i < 120; ++i) {
        rmj_physics_step(w, 1.0f / 60.0f);
    }

    const rmj_rigid_body* b1 = rmj_physics_get_body_const(w, id1);
    const rmj_rigid_body* b2 = rmj_physics_get_body_const(w, id2);
    const rmj_rigid_body* pb = rmj_physics_get_body_const(w, bid);
    TEST_ASSERT(b1->pos.y > 0.45f && b1->pos.y < 0.60f);
    TEST_ASSERT(b2->pos.y > 1.40f && b2->pos.y < 1.70f);

    /* Distance joint must keep bob ~2.0m from anchor */
    f32 pdist = rmj_v3_len(rmj_v3_sub(pb->pos, rmj_v3(5, 5, 0)));
    TEST_ASSERT(fabsf(pdist - 2.0f) < 0.25f);

    /* Raycast against settled bottom box */
    rmj_physics_hit hit = rmj_physics_raycast(w, (rmj_ray){{-3.0f, 0.5f, 0.0f}, {1, 0, 0}, 0.0f, 20.0f}, 0xFFFFFFFFu, 0);
    TEST_ASSERT(hit.hit && hit.body_id == id1);
    TEST_ASSERT(fabsf(hit.distance - 2.5f) < 0.1f);

    rmj_physics_destroy(w);
    return 0;
}

static int test_bvh_and_pathtracer(void) {
    rmj_rt_triangle tris[2] = {
        {
            .v0 = {-2, 0, -2}, .v1 = {2, 0, -2}, .v2 = {2, 0, 2},
            .n0 = {0, 1, 0}, .n1 = {0, 1, 0}, .n2 = {0, 1, 0}, .material_id = 0
        },
        {
            .v0 = {-2, 0, -2}, .v1 = {2, 0, 2}, .v2 = {-2, 0, 2},
            .n0 = {0, 1, 0}, .n1 = {0, 1, 0}, .n2 = {0, 1, 0}, .material_id = 0
        }
    };
    rmj_bvh bvh;
    TEST_ASSERT(rmj_bvh_build(&bvh, tris, 2));
    TEST_ASSERT(bvh.node_count >= 1);

    rmj_ray_hit h = rmj_bvh_intersect(&bvh, (rmj_ray){{0, 2, 0}, {0, -1, 0}, 0.001f, 100.0f});
    TEST_ASSERT(h.hit);
    TEST_ASSERT(fabsf(h.t - 2.0f) < 1e-4f);

    rmj_pathtracer pt;
    TEST_ASSERT(rmj_pathtracer_init(&pt, 32, 24, 4));
    rmj_material mat = {.albedo = {0.8f, 0.2f, 0.2f}, .roughness = 0.5f};
    rmj_pt_light light = {.pos = {0, 3, 0}, .radius = 0.4f, .color = {1, 1, 1}, .intensity = 20.0f};
    rmj_pt_camera cam = {
        .pos = {0, 2, 4}, .forward = rmj_v3_norm(rmj_v3(0, -0.5f, -1)),
        .right = {1, 0, 0}, .up = rmj_v3_norm(rmj_v3(0, 1, -0.5f)),
        .fov_y_rad = 1.0f, .aspect = 32.0f / 24.0f
    };

    rmj_pathtracer_render_sample(&pt, &bvh, &mat, 1, &light, 1, &cam, false);
    rmj_pathtracer_render_sample(&pt, &bvh, &mat, 1, &light, 1, &cam, false);
    TEST_ASSERT(pt.sample_count == 2);

    u64 sum_rgb = 0;
    for (u32 i = 0; i < 32 * 24; ++i) {
        sum_rgb += pt.rgba8_out[i * 4 + 0] + pt.rgba8_out[i * 4 + 1] + pt.rgba8_out[i * 4 + 2];
    }
    TEST_ASSERT(sum_rgb > 1000);

    /* Verify texture sampling + dielectric transmission in Monte Carlo path tracer */
    u8* brick_alb = NULL;
    TEST_ASSERT(rmj_tex_synthesize_preset(RMJ_TEX_PRESET_RED_BRICK, RMJ_TEX_CHAN_ALBEDO, 32, 32, &brick_alb));
    rmj_texture_asset pt_tex = {
        .id = 1, .name = "pt_brick", .channel = RMJ_TEX_CHAN_ALBEDO,
        .preset = RMJ_TEX_PRESET_RED_BRICK, .width = 32, .height = 32, .rgba8 = brick_alb
    };
    rmj_rt_triangle glass_scene[4] = {
        /* Emissive green backdrop at z=-2 */
        {.v0 = {-2, -2, -2}, .v1 = {2, -2, -2}, .v2 = {2, 2, -2},
         .n0 = {0, 0, 1}, .n1 = {0, 0, 1}, .n2 = {0, 0, 1},
         .uv0 = {0, 0}, .uv1 = {1, 0}, .uv2 = {1, 1}, .material_id = 0},
        {.v0 = {-2, -2, -2}, .v1 = {2, 2, -2}, .v2 = {-2, 2, -2},
         .n0 = {0, 0, 1}, .n1 = {0, 0, 1}, .n2 = {0, 0, 1},
         .uv0 = {0, 0}, .uv1 = {1, 1}, .uv2 = {0, 1}, .material_id = 0},
        /* Clear refractive glass pane at z=0 in front of backdrop */
        {.v0 = {-2, -2, 0}, .v1 = {2, -2, 0}, .v2 = {2, 2, 0},
         .n0 = {0, 0, 1}, .n1 = {0, 0, 1}, .n2 = {0, 0, 1},
         .uv0 = {0, 0}, .uv1 = {1, 0}, .uv2 = {1, 1}, .material_id = 1},
        {.v0 = {-2, -2, 0}, .v1 = {2, 2, 0}, .v2 = {-2, 2, 0},
         .n0 = {0, 0, 1}, .n1 = {0, 0, 1}, .n2 = {0, 0, 1},
         .uv0 = {0, 0}, .uv1 = {1, 1}, .uv2 = {0, 1}, .material_id = 1}
    };
    rmj_material glass_mats[2] = {
        {.albedo = {1, 1, 1}, .roughness = 0.7f, .emission = {0.2f, 5.0f, 0.4f}, .albedo_tex_id = 1, .uv_scale = {2, 2}},
        {.albedo = {0.98f, 0.99f, 1.0f}, .roughness = 0.04f, .ior = 1.50f, .transmission = 0.96f}
    };
    rmj_bvh gbvh;
    TEST_ASSERT(rmj_bvh_build(&gbvh, glass_scene, 4));
    rmj_pt_camera gcam = {
        .pos = {0, 0, 2.5f}, .forward = {0, 0, -1}, .right = {1, 0, 0}, .up = {0, 1, 0},
        .fov_y_rad = 0.8f, .aspect = 32.0f / 24.0f
    };
    rmj_pathtracer_reset(&pt);
    rmj_pathtracer_set_textures(&pt, &pt_tex, 1);
    rmj_pathtracer_set_sun(&pt, rmj_v3(0, 1, 0), rmj_v3(1, 1, 1), 2.5f);
    for (int s = 0; s < 12; ++s) {
        rmj_pathtracer_render_sample(&pt, &gbvh, glass_mats, 2, NULL, 0, &gcam, false);
    }
    /* Center pixel looks straight through refractive glass onto green-glowing backdrop */
    size_t mid_px = ((size_t)12 * 32U + 16U) * 4U;
    TEST_ASSERT(pt.rgba8_out[mid_px + 1] > 140 && pt.rgba8_out[mid_px + 1] > pt.rgba8_out[mid_px + 0] + 40);

    rmj_bvh_destroy(&gbvh);
    rmj_free(RMJ_MEM_RENDER, brick_alb);
    rmj_pathtracer_destroy(&pt);
    rmj_bvh_destroy(&bvh);
    return 0;
}

static int test_map_roundtrip(void) {
    rmj_map* m1 = rmj_map_build_default_demo();
    TEST_ASSERT(m1 != NULL);
    const char* tmp_map = "/tmp/ramanuj_test_map.rmjmap";
    TEST_ASSERT(rmj_map_save(m1, tmp_map));

    rmj_map* m2 = rmj_map_load(tmp_map);
    TEST_ASSERT(m2 != NULL);
    TEST_ASSERT(strcmp(m1->name, m2->name) == 0);
    TEST_ASSERT(m1->entity_count == m2->entity_count);
    TEST_ASSERT(m1->material_count == m2->material_count);
    TEST_ASSERT(m1->light_count == m2->light_count);
    TEST_ASSERT(m1->npc_spawn_count == m2->npc_spawn_count);
    TEST_ASSERT(m1->terrain.grid_x == m2->terrain.grid_x);
    TEST_ASSERT(m1->terrain_vert_count == m2->terrain_vert_count);

    remove(tmp_map);
    rmj_map_destroy(m2);
    rmj_map_destroy(m1);
    return 0;
}

static int test_multilayer_npc(void) {
    rmj_physics_world* phys = rmj_physics_create(NULL);
    rmj_map* map = rmj_map_build_default_demo();
    rmj_map_populate_physics(map, phys);

    rmj_npc_world* nw = rmj_npc_world_create(32);
    TEST_ASSERT(nw != NULL);
    rmj_npc_populate_from_map(nw, map, phys);
    TEST_ASSERT(rmj_npc_count(nw) == 6);

    /* Step with viewer near origin -> checks LOD0, LOD1, LOD2 distribution */
    for (int i = 0; i < 30; ++i) {
        rmj_npc_world_update(nw, 1.0f / 60.0f, rmj_v3(0, 1.5f, 0), map, phys);
        rmj_physics_step(phys, 1.0f / 60.0f);
    }

    rmj_npc_stats st = rmj_npc_world_get_stats(nw);
    TEST_ASSERT(st.lod0_count >= 3);
    TEST_ASSERT(st.lod1_count >= 1);
    TEST_ASSERT(st.lod2_count >= 1);

    /* Sound stimulus causes nearby guard to alert */
    rmj_npc_emit_sound_event(nw, rmj_v3(-2.0f, 0.9f, 1.0f), 10.0f, 999, RMJ_FACTION_RAIDER);
    const rmj_npc* g = rmj_npc_at(nw, 0);
    TEST_ASSERT(g->alertness > 0.2f);

    /* Lethal headshot triggers ragdoll layer + joints */
    u32 joints_before = rmj_physics_get_stats(phys).joint_count;
    bool died = rmj_npc_apply_damage(nw, g->id, RMJ_BONE_HEAD, 120.0f, rmj_v3(15.0f, 4.0f, 0.0f), phys);
    TEST_ASSERT(died);
    TEST_ASSERT(!g->alive && g->ragdoll_active);
    rmj_physics_step(phys, 1.0f / 60.0f);
    TEST_ASSERT(rmj_physics_get_stats(phys).joint_count > joints_before);

    rmj_npc_world_destroy(nw);
    rmj_map_destroy(map);
    rmj_physics_destroy(phys);
    return 0;
}

static int test_engine_headless_vulkan_and_opengl(void) {
    /* 1. Embedded SPIR-V header sanity */
    TEST_ASSERT(rmj_spv_get_fullscreen_vert().words[0] == 0x07230203u);
    TEST_ASSERT(rmj_spv_get_raster_frag().words[0] == 0x07230203u);

    /* 2. Vulkan / Auto headless execution + path-tracing frame */
    rmj_engine_config cfg = {
        .title = "TestHeadless",
        .width = 64,
        .height = 48,
        .headless = true,
        .backend = RMJ_BACKEND_AUTO,
        .render_mode = RMJ_RENDER_PATHTRACE,
        .pt_max_bounces = 3
    };
    rmj_engine* eng = rmj_engine_create(&cfg);
    TEST_ASSERT(eng != NULL);
    TEST_ASSERT(rmj_engine_run(eng, 3) == 0);
    rmj_engine_stats st = rmj_engine_get_stats(eng);
    TEST_ASSERT(st.frame_index == 3);
    TEST_ASSERT(st.pt_samples == 3);
    rmj_engine_destroy(eng);

    /* 3. OpenGL fallback headless execution */
    cfg.backend = RMJ_BACKEND_OPENGL;
    cfg.render_mode = RMJ_RENDER_RASTER;
    eng = rmj_engine_create(&cfg);
    TEST_ASSERT(eng != NULL);
    TEST_ASSERT(rmj_engine_run(eng, 2) == 0);
    st = rmj_engine_get_stats(eng);
    TEST_ASSERT(st.active_backend == RMJ_BACKEND_OPENGL);
    rmj_engine_destroy(eng);

    return 0;
}

static int render_rhi_v2_test_scene(rmj_backend_type backend, u32 w, u32 h, u8* out_copy) {
    rmj_window* win = rmj_window_create(&(rmj_window_desc){
        .title = "RHIv2Conform", .width = w, .height = h, .headless = true
    });
    TEST_ASSERT(win != NULL);

    rmj_rhi* rhi = rmj_rhi_create(&(rmj_rhi_desc){
        .backend = backend, .mode = RMJ_RENDER_RASTER, .window = win, .width = w, .height = h
    });
    TEST_ASSERT(rhi != NULL);
    rmj_rhi_set_tonemap(rhi, RMJ_TONEMAP_NONE, 1.0f);

    static const rmj_vertex quad_verts[4] = {
        {.pos = {-0.75f, -0.75f, 0.0f}, .normal = {0, 0, 1}, .uv = {0, 0}, .color = {1, 1, 1, 1}},
        {.pos = { 0.75f, -0.75f, 0.0f}, .normal = {0, 0, 1}, .uv = {1, 0}, .color = {1, 1, 1, 1}},
        {.pos = { 0.75f,  0.75f, 0.0f}, .normal = {0, 0, 1}, .uv = {1, 1}, .color = {1, 1, 1, 1}},
        {.pos = {-0.75f,  0.75f, 0.0f}, .normal = {0, 0, 1}, .uv = {0, 1}, .color = {1, 1, 1, 1}}
    };
    static const u32 quad_idx[6] = {0, 1, 2, 0, 2, 3};

    rmj_rhi_buffer_h vbo = rmj_rhi_create_buffer(rhi, &(rmj_rhi_buffer_desc){
        .size = sizeof(quad_verts), .usage = RMJ_RHI_BUFFER_VERTEX, .initial_data = quad_verts
    });
    rmj_rhi_buffer_h ibo = rmj_rhi_create_buffer(rhi, &(rmj_rhi_buffer_desc){
        .size = sizeof(quad_idx), .usage = RMJ_RHI_BUFFER_INDEX, .initial_data = quad_idx
    });
    TEST_ASSERT(RMJ_RHI_HANDLE_VALID(vbo) && RMJ_RHI_HANDLE_VALID(ibo));

    /* Verify generational handle safety: destroyed buffer rejects updates */
    rmj_rhi_buffer_h tmp = rmj_rhi_create_buffer(rhi, &(rmj_rhi_buffer_desc){
        .size = 64, .usage = RMJ_RHI_BUFFER_UNIFORM
    });
    TEST_ASSERT(RMJ_RHI_HANDLE_VALID(tmp));
    rmj_rhi_destroy_buffer(rhi, tmp);
    u32 dummy = 42;
    TEST_ASSERT(!rmj_rhi_update_buffer(rhi, tmp, 0, &dummy, sizeof(dummy)));

    rmj_rhi_material_h mat = rmj_rhi_create_material(rhi, &(rmj_rhi_material_desc){
        .albedo = {0.80f, 0.25f, 0.20f}, .roughness = 0.4f
    });
    rmj_rhi_pipeline_h pip = rmj_rhi_create_pipeline(rhi, &(rmj_rhi_pipeline_desc){
        .depth_test = true, .depth_write = true, .cull_backface = true
    });
    TEST_ASSERT(RMJ_RHI_HANDLE_VALID(mat) && RMJ_RHI_HANDLE_VALID(pip));

    rmj_mat4 view = rmj_mat4_look_at(rmj_v3(0, 0, 2.5f), rmj_v3(0, 0, 0), rmj_v3(0, 1, 0));
    rmj_mat4 proj = rmj_mat4_perspective(60.0f * (RMJ_PI / 180.0f), (f32)w / (f32)h, 0.1f, 50.0f);

    TEST_ASSERT(rmj_rhi_begin_frame(rhi, rmj_v4(0.10f, 0.15f, 0.20f, 1.0f)));
    rmj_rhi_cmd_set_camera(rhi, view, proj);
    rmj_rhi_cmd_draw_indexed(rhi, &(rmj_rhi_draw_cmd){
        .pipeline = pip, .vbo = vbo, .ibo = ibo, .index_count = 6,
        .model = rmj_mat4_identity(), .material = mat, .tint = rmj_v4(1, 1, 1, 1)
    });
    TEST_ASSERT(rmj_rhi_end_frame(rhi));

    u32 fw = 0, fh = 0;
    const u8* fb = rmj_rhi_get_framebuffer_rgba8(rhi, &fw, &fh);
    TEST_ASSERT(fb != NULL && fw == w && fh == h);
    memcpy(out_copy, fb, (size_t)w * h * 4);

    rmj_rhi_destroy_pipeline(rhi, pip);
    rmj_rhi_destroy_material(rhi, mat);
    rmj_rhi_destroy_buffer(rhi, ibo);
    rmj_rhi_destroy_buffer(rhi, vbo);
    rmj_rhi_destroy(rhi);
    rmj_window_destroy(win);
    return 0;
}

static int test_rhi_v2_conformance(void) {
    const u32 w = 64, h = 64;
    u8* vk_fb = (u8*)malloc((size_t)w * h * 4);
    u8* gl_fb = (u8*)malloc((size_t)w * h * 4);
    TEST_ASSERT(vk_fb && gl_fb);

    TEST_ASSERT(render_rhi_v2_test_scene(RMJ_BACKEND_VULKAN, w, h, vk_fb) == 0);
    TEST_ASSERT(render_rhi_v2_test_scene(RMJ_BACKEND_OPENGL, w, h, gl_fb) == 0);

    /* Corner (0,0) must match clear color (26, 38, 51) */
    TEST_ASSERT(abs((int)vk_fb[0] - 26) <= 2 && abs((int)vk_fb[1] - 38) <= 2 && abs((int)vk_fb[2] - 51) <= 2);
    TEST_ASSERT(abs((int)gl_fb[0] - 26) <= 2 && abs((int)gl_fb[1] - 38) <= 2 && abs((int)gl_fb[2] - 51) <= 2);

    /* Center pixel must hit the shaded coral quad (red > blue) on both backends */
    size_t mid = ((size_t)(h / 2) * w + (w / 2)) * 4;
    TEST_ASSERT(vk_fb[mid + 0] > vk_fb[mid + 2] + 50);
    TEST_ASSERT(gl_fb[mid + 0] > gl_fb[mid + 2] + 50);

    /* Full-frame mean absolute error between Vulkan and OpenGL must be < 3.0 / 255 */
    u64 diff_sum = 0;
    size_t px = (size_t)w * h;
    for (size_t i = 0; i < px; ++i) {
        diff_sum += (u64)abs((int)vk_fb[i * 4 + 0] - (int)gl_fb[i * 4 + 0]);
        diff_sum += (u64)abs((int)vk_fb[i * 4 + 1] - (int)gl_fb[i * 4 + 1]);
        diff_sum += (u64)abs((int)vk_fb[i * 4 + 2] - (int)gl_fb[i * 4 + 2]);
    }
    f64 mean_diff = (f64)diff_sum / (f64)(px * 3);
    printf("  [INFO] RHI v2 Vulkan vs OpenGL mean pixel diff: %.3f / 255\n", mean_diff);
    TEST_ASSERT(mean_diff < 3.0);

    free(vk_fb);
    free(gl_fb);
    return 0;
}

static int write_text_file(const char* path, const char* contents) {
    FILE* f = fopen(path, "wb");
    if (!f) return -1;
    fwrite(contents, 1, strlen(contents), f);
    fclose(f);
    return 0;
}

static int verify_shader_reload_backend(rmj_backend_type backend, const char* dir, const char* frag_path) {
    const u32 w = 64, h = 64;
    static const char* k_red_frag =
        "#version 450\n"
        "layout(location = 0) in vec3 inNormal;\n"
        "layout(location = 1) in vec4 inColor;\n"
        "layout(location = 0) out vec4 outColor;\n"
        "void main() {\n"
        "    const vec3 lightDir = vec3(0.45, 0.75, 0.50);\n"
        "    float ndotl = dot(inNormal, lightDir);\n"
        "    float lit = 0.30 + (ndotl * 0.5 + 0.5);\n"
        "    outColor = vec4(inColor.rgb * vec3(1.0, 0.15, 0.15) * lit, 1.0);\n"
        "}\n";
    static const char* k_green_frag =
        "#version 450\n"
        "layout(location = 0) in vec3 inNormal;\n"
        "layout(location = 1) in vec4 inColor;\n"
        "layout(location = 0) out vec4 outColor;\n"
        "void main() {\n"
        "    const vec3 lightDir = vec3(0.45, 0.75, 0.50);\n"
        "    float ndotl = dot(inNormal, lightDir);\n"
        "    float lit = 0.30 + (ndotl * 0.5 + 0.5);\n"
        "    outColor = vec4(inColor.rgb * vec3(0.15, 1.0, 0.15) * lit, 1.0);\n"
        "}\n";

    TEST_ASSERT(write_text_file(frag_path, k_red_frag) == 0);
    rmj_shader_watch* sw = rmj_shader_watch_create(dir);
    TEST_ASSERT(sw != NULL);

    rmj_window* win = rmj_window_create(&(rmj_window_desc){
        .title = "ShaderHotReload", .width = w, .height = h, .headless = true
    });
    TEST_ASSERT(win != NULL);
    rmj_rhi* rhi = rmj_rhi_create(&(rmj_rhi_desc){
        .backend = backend, .mode = RMJ_RENDER_RASTER, .window = win, .width = w, .height = h
    });
    TEST_ASSERT(rhi != NULL);

    static const rmj_vertex qv[4] = {
        {.pos = {-0.75f, -0.75f, 0.0f}, .normal = {0, 0, 1}, .uv = {0, 0}, .color = {1, 1, 1, 1}},
        {.pos = { 0.75f, -0.75f, 0.0f}, .normal = {0, 0, 1}, .uv = {1, 0}, .color = {1, 1, 1, 1}},
        {.pos = { 0.75f,  0.75f, 0.0f}, .normal = {0, 0, 1}, .uv = {1, 1}, .color = {1, 1, 1, 1}},
        {.pos = {-0.75f,  0.75f, 0.0f}, .normal = {0, 0, 1}, .uv = {0, 1}, .color = {1, 1, 1, 1}}
    };
    static const u32 qi[6] = {0, 1, 2, 0, 2, 3};
    rmj_rhi_buffer_h vbo = rmj_rhi_create_buffer(rhi, &(rmj_rhi_buffer_desc){
        .size = sizeof(qv), .usage = RMJ_RHI_BUFFER_VERTEX, .initial_data = qv
    });
    rmj_rhi_buffer_h ibo = rmj_rhi_create_buffer(rhi, &(rmj_rhi_buffer_desc){
        .size = sizeof(qi), .usage = RMJ_RHI_BUFFER_INDEX, .initial_data = qi
    });
    rmj_rhi_material_h mat = rmj_rhi_create_material(rhi, &(rmj_rhi_material_desc){
        .albedo = {1.0f, 1.0f, 1.0f}, .roughness = 0.5f
    });
    rmj_rhi_pipeline_h pip = rmj_rhi_create_pipeline(rhi, &(rmj_rhi_pipeline_desc){
        .depth_test = true, .depth_write = true, .cull_backface = true
    });

    rmj_mat4 view = rmj_mat4_look_at(rmj_v3(0, 0, 2.5f), rmj_v3(0, 0, 0), rmj_v3(0, 1, 0));
    rmj_mat4 proj = rmj_mat4_perspective(60.0f * (RMJ_PI / 180.0f), 1.0f, 0.1f, 50.0f);
    rmj_rhi_draw_cmd dc = {
        .pipeline = pip, .vbo = vbo, .ibo = ibo, .index_count = 6,
        .model = rmj_mat4_identity(), .material = mat, .tint = rmj_v4(1, 1, 1, 1)
    };

    /* 1. Reload initial red shader & verify red-dominant center pixel */
    TEST_ASSERT(rmj_rhi_hot_reload_shaders(rhi, dir));
    TEST_ASSERT(rmj_rhi_begin_frame(rhi, rmj_v4(0.05f, 0.05f, 0.05f, 1.0f)));
    rmj_rhi_cmd_set_camera(rhi, view, proj);
    rmj_rhi_cmd_draw_indexed(rhi, &dc);
    TEST_ASSERT(rmj_rhi_end_frame(rhi));

    u32 fw = 0, fh = 0;
    const u8* fb = rmj_rhi_get_framebuffer_rgba8(rhi, &fw, &fh);
    TEST_ASSERT(fb != NULL);
    size_t mid = ((size_t)(h / 2) * w + (w / 2)) * 4;
    TEST_ASSERT(fb[mid + 0] > fb[mid + 1] + 50);

    /* 2. Edit raster.frag on disk, catch via inotify, hot-reload live without restart */
    (void)rmj_shader_watch_poll(sw); /* drain any creation event */
    TEST_ASSERT(write_text_file(frag_path, k_green_frag) == 0);
    TEST_ASSERT(rmj_shader_watch_poll(sw));
    TEST_ASSERT(rmj_rhi_hot_reload_shaders(rhi, dir));

    TEST_ASSERT(rmj_rhi_begin_frame(rhi, rmj_v4(0.05f, 0.05f, 0.05f, 1.0f)));
    rmj_rhi_cmd_set_camera(rhi, view, proj);
    rmj_rhi_cmd_draw_indexed(rhi, &dc);
    TEST_ASSERT(rmj_rhi_end_frame(rhi));

    fb = rmj_rhi_get_framebuffer_rgba8(rhi, &fw, &fh);
    TEST_ASSERT(fb != NULL);
    TEST_ASSERT(fb[mid + 1] > fb[mid + 0] + 50);

    rmj_rhi_destroy_pipeline(rhi, pip);
    rmj_rhi_destroy_material(rhi, mat);
    rmj_rhi_destroy_buffer(rhi, ibo);
    rmj_rhi_destroy_buffer(rhi, vbo);
    rmj_rhi_destroy(rhi);
    rmj_window_destroy(win);
    rmj_shader_watch_destroy(sw);
    return 0;
}

static int test_alloc_profiler_and_shader_hot_reload(void) {
    /* 1. Tagged allocator stats */
    rmj_alloc_stats s0 = rmj_alloc_get_stats();
    void* blk = rmj_alloc(RMJ_MEM_RENDER, 1024);
    TEST_ASSERT(blk != NULL);
    rmj_alloc_stats s1 = rmj_alloc_get_stats();
    TEST_ASSERT(s1.by_tag[RMJ_MEM_RENDER].live_bytes == s0.by_tag[RMJ_MEM_RENDER].live_bytes + 1024);
    TEST_ASSERT(s1.by_tag[RMJ_MEM_RENDER].alloc_count == s0.by_tag[RMJ_MEM_RENDER].alloc_count + 1);
    blk = rmj_realloc(RMJ_MEM_RENDER, blk, 2048);
    TEST_ASSERT(blk != NULL);
    rmj_alloc_stats s2 = rmj_alloc_get_stats();
    TEST_ASSERT(s2.by_tag[RMJ_MEM_RENDER].live_bytes == s0.by_tag[RMJ_MEM_RENDER].live_bytes + 2048);
    rmj_free(RMJ_MEM_RENDER, blk);
    rmj_alloc_stats s3 = rmj_alloc_get_stats();
    TEST_ASSERT(s3.by_tag[RMJ_MEM_RENDER].live_bytes == s0.by_tag[RMJ_MEM_RENDER].live_bytes);
    TEST_ASSERT(strcmp(rmj_mem_tag_name(RMJ_MEM_VULKAN), "Vulkan") == 0);

    /* 2. Profiler & budget accounting via headless engine */
    rmj_engine* eng = rmj_engine_create(&(rmj_engine_config){
        .title = "ProfTest", .width = 128, .height = 128, .headless = true,
        .backend = RMJ_BACKEND_VULKAN, .render_mode = RMJ_RENDER_RASTER
    });
    TEST_ASSERT(eng != NULL);
    rmj_engine_set_frame_budget_ms(eng, 0.001);
    TEST_ASSERT(rmj_engine_step(eng, 1.0f / 60.0f));
    rmj_engine_stats st = rmj_engine_get_stats(eng);
    TEST_ASSERT(st.profiler.over_budget);
    TEST_ASSERT(st.profiler.zone_count >= 4);
    TEST_ASSERT(st.memory.total_live_bytes > 0);
    rmj_engine_set_frame_budget_ms(eng, 500.0);
    TEST_ASSERT(rmj_engine_step(eng, 1.0f / 60.0f));
    st = rmj_engine_get_stats(eng);
    TEST_ASSERT(!st.profiler.over_budget);
    rmj_engine_destroy(eng);

    /* 3. inotify shader hot-reload on Vulkan & OpenGL */
    const char* test_dir = "/tmp/rmj_shader_watch_test";
    const char* frag_path = "/tmp/rmj_shader_watch_test/raster.frag";
    mkdir(test_dir, 0755);
    TEST_ASSERT(verify_shader_reload_backend(RMJ_BACKEND_VULKAN, test_dir, frag_path) == 0);
    TEST_ASSERT(verify_shader_reload_backend(RMJ_BACKEND_OPENGL, test_dir, frag_path) == 0);
    unlink(frag_path);
    rmdir(test_dir);
    return 0;
}

static int verify_y2_h1_backend(rmj_backend_type backend, u8* out_pbr_fb) {
    const u32 w = 64, h = 64;
    rmj_window* win = rmj_window_create(&(rmj_window_desc){
        .title = "Y2H1Test", .width = w, .height = h, .headless = true
    });
    TEST_ASSERT(win != NULL);
    rmj_rhi* rhi = rmj_rhi_create(&(rmj_rhi_desc){
        .backend = backend, .mode = RMJ_RENDER_RASTER, .window = win, .width = w, .height = h,
        .tonemap = RMJ_TONEMAP_ACES_FILMIC, .exposure = 1.0f, .shadow_res = 256
    });
    TEST_ASSERT(rhi != NULL);

    /* 1. CSM split curve monotonicity */
    rmj_map* map = rmj_map_create("y2_h1");
    rmj_vec3 cam_pos = rmj_v3(0.0f, 3.0f, 7.0f);
    rmj_vec3 cam_fwd = rmj_v3_norm(rmj_v3(0.0f, -0.25f, -1.0f));
    rmj_mat4 view = rmj_mat4_look_at(cam_pos, rmj_v3_add(cam_pos, cam_fwd), rmj_v3(0, 1, 0));
    rmj_mat4 proj = rmj_mat4_perspective(60.0f * (RMJ_PI / 180.0f), 1.0f, 0.1f, 200.0f);

    /* Build scene: floor + big occluder wall + hidden box behind wall + off-frustum cube + roof shadow caster */
    rmj_material floor_mat = {.albedo = {0.75f, 0.75f, 0.75f}, .roughness = 0.65f, .ior = 1.5f};
    rmj_material glow_mat  = {.albedo = {0.9f, 0.6f, 0.2f}, .roughness = 0.2f, .metallic = 0.8f, .emission = {10.0f, 6.0f, 2.0f}, .ior = 1.5f};
    rmj_map_add_material(map, &floor_mat);
    rmj_map_add_material(map, &glow_mat);

    rmj_map_entity e_floor = {.mesh_kind = RMJ_MESH_PLANE, .material_id = 0, .pos = {0, 0, 0}, .rot = rmj_quat_identity(), .scale = {24, 1, 24}, .is_static = true};
    rmj_map_entity e_wall  = {.mesh_kind = RMJ_MESH_CUBE,  .material_id = 0, .pos = {0, 2.5f, -2.5f}, .rot = rmj_quat_identity(), .scale = {8.0f, 5.0f, 1.0f}, .is_static = true};
    rmj_map_entity e_hid   = {.mesh_kind = RMJ_MESH_CUBE,  .material_id = 1, .pos = {0, 1.2f, -6.5f}, .rot = rmj_quat_identity(), .scale = {1.0f, 1.0f, 1.0f}};
    rmj_map_entity e_far   = {.mesh_kind = RMJ_MESH_CUBE,  .material_id = 1, .pos = {-40.0f, 1.0f, -2.0f}, .rot = rmj_quat_identity(), .scale = {1.0f, 1.0f, 1.0f}};
    rmj_map_entity e_vis   = {.mesh_kind = RMJ_MESH_CUBE,  .material_id = 1, .pos = {-2.2f, 1.2f, 1.5f}, .rot = rmj_quat_identity(), .scale = {1.0f, 1.0f, 1.0f}};
    rmj_map_add_entity(map, &e_floor);
    rmj_map_add_entity(map, &e_wall);
    rmj_map_add_entity(map, &e_hid);
    rmj_map_add_entity(map, &e_far);
    rmj_map_add_entity(map, &e_vis);

    rmj_pt_light pt1 = {.pos = {-2.0f, 2.8f, 2.5f}, .radius = 0.6f, .color = {1.0f, 0.7f, 0.3f}, .intensity = 24.0f};
    rmj_pt_light pt2 = {.pos = {2.5f, 2.8f, 2.5f}, .radius = 0.6f, .color = {0.2f, 0.6f, 1.0f}, .intensity = 24.0f};
    rmj_map_add_light(map, &pt1);
    rmj_map_add_light(map, &pt2);

    rmj_render_instance insts[16];
    u32 icount = rmj_map_collect_render_instances(map, insts, 16);
    rmj_render_scene sc = {
        .camera = {.pos = cam_pos, .forward = cam_fwd, .right = {1, 0, 0}, .up = {0, 1, 0}, .fov_y_rad = 60.0f * (RMJ_PI / 180.0f), .aspect = 1.0f},
        .view = view, .proj = proj,
        .meshes = map->builtin_meshes, .mesh_count = 5,
        .instances = insts, .instance_count = icount,
        .materials = map->materials, .material_count = map->material_count,
        .lights = map->lights, .light_count = map->light_count,
        .scene_dirty = true
    };
    rmj_rhi_set_sun(rhi, rmj_v3(0.15f, 0.98f, 0.15f), rmj_v3(1.0f, 0.96f, 0.90f), 3.2f);
    TEST_ASSERT(rmj_rhi_render_frame(rhi, &sc));

    /* Verify Frustum + Hi-Z occlusion culling counts */
    rmj_cull_stats cs = rmj_rhi_get_cull_stats(rhi);
    TEST_ASSERT(cs.total_instances == 5);
    TEST_ASSERT(cs.frustum_culled >= 1);
    TEST_ASSERT(cs.occlusion_culled >= 1);
    TEST_ASSERT(cs.visible_instances >= 2 && cs.visible_instances <= 3);

    /* Verify CSM practical split ordering */
    const rmj_csm_data* csm = rmj_rhi_get_csm(rhi);
    TEST_ASSERT(csm != NULL && csm->cascade_count == 4);
    TEST_ASSERT(csm->split_depths[0] > 0.1f &&
                csm->split_depths[0] < csm->split_depths[1] &&
                csm->split_depths[1] < csm->split_depths[2] &&
                csm->split_depths[2] < csm->split_depths[3]);

    /* Verify HDR RGBA16F preserves >1.0 bright emission before ACES tonemapping */
    rmj_hdr_stats hdr_st = rmj_rhi_get_hdr_stats(rhi);
    TEST_ASSERT(hdr_st.max_luminance > 5.0f);
    TEST_ASSERT(hdr_st.hdr_pixels_above_1 > 0);
    rmj_map_destroy(map);

    /* 2. Verify Multi-Texture PBR + Shadow Casting directly on RHI v2 */
    u8 alb_px[2 * 2 * 4] = {
        255, 200, 80, 255,   220, 170, 60, 255,
        220, 170, 60, 255,   255, 200, 80, 255
    };
    u8 nrm_px[2 * 2 * 4] = {
        128, 128, 255, 255,  140, 128, 252, 255,
        128, 140, 252, 255,  128, 128, 255, 255
    };
    u8 mr_px[2 * 2 * 4] = {
        255, 90, 200, 255,   255, 90, 200, 255,
        255, 90, 200, 255,   255, 90, 200, 255
    };
    rmj_rhi_texture_h t_alb = rmj_rhi_create_texture(rhi, &(rmj_rhi_texture_desc){.width = 2, .height = 2, .format = RMJ_RHI_TEX_RGBA8, .initial_data = alb_px});
    rmj_rhi_texture_h t_nrm = rmj_rhi_create_texture(rhi, &(rmj_rhi_texture_desc){.width = 2, .height = 2, .format = RMJ_RHI_TEX_RGBA8, .initial_data = nrm_px});
    rmj_rhi_texture_h t_mr  = rmj_rhi_create_texture(rhi, &(rmj_rhi_texture_desc){.width = 2, .height = 2, .format = RMJ_RHI_TEX_RGBA8, .initial_data = mr_px});
    TEST_ASSERT(RMJ_RHI_HANDLE_VALID(t_alb) && RMJ_RHI_HANDLE_VALID(t_nrm) && RMJ_RHI_HANDLE_VALID(t_mr));

    static const rmj_vertex floor_v[4] = {
        {.pos = {-4.0f, 0.0f,  4.0f}, .normal = {0, 1, 0}, .uv = {0, 0}, .color = {1, 1, 1, 1}},
        {.pos = { 4.0f, 0.0f,  4.0f}, .normal = {0, 1, 0}, .uv = {2, 0}, .color = {1, 1, 1, 1}},
        {.pos = { 4.0f, 0.0f, -4.0f}, .normal = {0, 1, 0}, .uv = {2, 2}, .color = {1, 1, 1, 1}},
        {.pos = {-4.0f, 0.0f, -4.0f}, .normal = {0, 1, 0}, .uv = {0, 2}, .color = {1, 1, 1, 1}}
    };
    static const rmj_vertex roof_v[4] = {
        {.pos = {-1.2f, 2.2f,  1.2f}, .normal = {0, 1, 0}, .uv = {0, 0}, .color = {1, 1, 1, 1}},
        {.pos = { 1.2f, 2.2f,  1.2f}, .normal = {0, 1, 0}, .uv = {1, 0}, .color = {1, 1, 1, 1}},
        {.pos = { 1.2f, 2.2f, -1.2f}, .normal = {0, 1, 0}, .uv = {1, 1}, .color = {1, 1, 1, 1}},
        {.pos = {-1.2f, 2.2f, -1.2f}, .normal = {0, 1, 0}, .uv = {0, 1}, .color = {1, 1, 1, 1}}
    };
    static const u32 q_idx[6] = {0, 1, 2, 0, 2, 3};

    rmj_rhi_buffer_h fv = rmj_rhi_create_buffer(rhi, &(rmj_rhi_buffer_desc){sizeof(floor_v), RMJ_RHI_BUFFER_VERTEX, floor_v});
    rmj_rhi_buffer_h rv = rmj_rhi_create_buffer(rhi, &(rmj_rhi_buffer_desc){sizeof(roof_v), RMJ_RHI_BUFFER_VERTEX, roof_v});
    rmj_rhi_buffer_h qi = rmj_rhi_create_buffer(rhi, &(rmj_rhi_buffer_desc){sizeof(q_idx), RMJ_RHI_BUFFER_INDEX, q_idx});
    rmj_rhi_material_h pbr_mat = rmj_rhi_create_material(rhi, &(rmj_rhi_material_desc){
        .albedo = {1, 1, 1}, .roughness = 0.45f, .metallic = 0.8f, .ao = 1.0f,
        .albedo_tex = t_alb, .normal_tex = t_nrm, .metallic_roughness_tex = t_mr
    });
    rmj_rhi_pipeline_h pip = rmj_rhi_create_pipeline(rhi, &(rmj_rhi_pipeline_desc){true, true, true});

    rmj_mat4 look_down = rmj_mat4_look_at(rmj_v3(0.0f, 3.6f, 5.2f), rmj_v3(0.0f, 0.0f, 0.0f), rmj_v3(0, 1, 0));
    rmj_mat4 persp = rmj_mat4_perspective(60.0f * (RMJ_PI / 180.0f), 1.0f, 0.1f, 60.0f);
    rmj_rhi_set_sun(rhi, rmj_v3(0.0f, 1.0f, 0.0f), rmj_v3(1.0f, 1.0f, 1.0f), 3.0f);

    TEST_ASSERT(rmj_rhi_begin_frame(rhi, rmj_v4(0.05f, 0.07f, 0.10f, 1.0f)));
    rmj_rhi_cmd_set_camera(rhi, look_down, persp);
    rmj_rhi_cmd_draw_indexed(rhi, &(rmj_rhi_draw_cmd){
        .pipeline = pip, .vbo = fv, .ibo = qi, .index_count = 6,
        .model = rmj_mat4_identity(), .material = pbr_mat, .tint = rmj_v4(1, 1, 1, 1)
    });
    rmj_rhi_cmd_draw_indexed(rhi, &(rmj_rhi_draw_cmd){
        .pipeline = pip, .vbo = rv, .ibo = qi, .index_count = 6,
        .model = rmj_mat4_identity(), .material = pbr_mat, .tint = rmj_v4(1, 1, 1, 1)
    });
    TEST_ASSERT(rmj_rhi_end_frame(rhi));

    u32 fw = 0, fh = 0;
    const u8* fb = rmj_rhi_get_framebuffer_rgba8(rhi, &fw, &fh);
    TEST_ASSERT(fb != NULL && fw == w && fh == h);
    memcpy(out_pbr_fb, fb, (size_t)w * h * 4);

    /* Roof at y=2.2 casts a crisp shadow onto floor origin (0,0,0) at screen center vs sunlit foreground floor */
    size_t shadow_px = ((size_t)(h / 2) * w + (w / 2)) * 4;
    size_t sunlit_px = ((size_t)(h * 82 / 100) * w + (w * 18 / 100)) * 4;
    int sh_lum = (int)fb[shadow_px + 0] + (int)fb[shadow_px + 1] + (int)fb[shadow_px + 2];
    int lt_lum = (int)fb[sunlit_px + 0] + (int)fb[sunlit_px + 1] + (int)fb[sunlit_px + 2];
    TEST_ASSERT(lt_lum > sh_lum + 30);

    rmj_rhi_destroy_pipeline(rhi, pip);
    rmj_rhi_destroy_material(rhi, pbr_mat);
    rmj_rhi_destroy_buffer(rhi, fv);
    rmj_rhi_destroy_buffer(rhi, rv);
    rmj_rhi_destroy_buffer(rhi, qi);
    rmj_rhi_destroy_texture(rhi, t_alb);
    rmj_rhi_destroy_texture(rhi, t_nrm);
    rmj_rhi_destroy_texture(rhi, t_mr);
    rmj_rhi_destroy(rhi);
    rmj_window_destroy(win);
    return 0;
}

static int test_y2_h1_hdr_csm_culling_pbr(void) {
    /* Verify Clustered light assignment directly */
    rmj_cluster_ssbo_data* cl = (rmj_cluster_ssbo_data*)rmj_calloc(RMJ_MEM_RENDER, 1, sizeof(rmj_cluster_ssbo_data));
    TEST_ASSERT(cl != NULL);
    rmj_pt_light pts[2] = {
        {.pos = {0.0f, 1.5f, -4.0f}, .radius = 0.6f, .color = {1.0f, 0.4f, 0.2f}, .intensity = 20.0f},
        {.pos = {2.0f, 1.5f, -12.0f}, .radius = 0.8f, .color = {0.2f, 0.7f, 1.0f}, .intensity = 30.0f}
    };
    rmj_mat4 v = rmj_mat4_look_at(rmj_v3(0, 2, 4), rmj_v3(0, 1, -4), rmj_v3(0, 1, 0));
    rmj_cluster_assign_lights(cl, v, 60.0f * (RMJ_PI / 180.0f), 1.0f, 0.1f, 200.0f, pts, 2);
    TEST_ASSERT(cl->light_count == 2 && cl->total_assigned_indices > 0);
    rmj_free(RMJ_MEM_RENDER, cl);

    const u32 w = 64, h = 64;
    u8* vk_fb = (u8*)malloc((size_t)w * h * 4);
    u8* gl_fb = (u8*)malloc((size_t)w * h * 4);
    TEST_ASSERT(vk_fb && gl_fb);

    TEST_ASSERT(verify_y2_h1_backend(RMJ_BACKEND_VULKAN, vk_fb) == 0);
    TEST_ASSERT(verify_y2_h1_backend(RMJ_BACKEND_OPENGL, gl_fb) == 0);

    u64 diff_sum = 0;
    size_t px = (size_t)w * h;
    for (size_t i = 0; i < px; ++i) {
        diff_sum += (u64)abs((int)vk_fb[i * 4 + 0] - (int)gl_fb[i * 4 + 0]);
        diff_sum += (u64)abs((int)vk_fb[i * 4 + 1] - (int)gl_fb[i * 4 + 1]);
        diff_sum += (u64)abs((int)vk_fb[i * 4 + 2] - (int)gl_fb[i * 4 + 2]);
    }
    f64 mean_diff = (f64)diff_sum / (f64)(px * 3);
    printf("  [INFO] Y2-H1 HDR+CSM+PBR Vulkan vs OpenGL mean diff: %.3f / 255\n", mean_diff);
    TEST_ASSERT(mean_diff < 12.0);

    free(vk_fb);
    free(gl_fb);
    return 0;
}

static int verify_pt_shadow_backend(
    rmj_backend_type kind,
    bool enable_shadows,
    u8* out_fb,
    int* out_center_lum,
    int* out_lit_lum
) {
    const u32 w = 64, h = 64;
    rmj_window_desc wdesc = {.title = "pt_shadow_test", .width = w, .height = h, .headless = true};
    rmj_window* win = rmj_window_create(&wdesc);
    TEST_ASSERT(win != NULL);
    rmj_rhi* rhi = rmj_rhi_create(&(rmj_rhi_desc){
        .backend = kind, .mode = RMJ_RENDER_RASTER, .window = win, .width = w, .height = h,
        .tonemap = RMJ_TONEMAP_ACES_FILMIC, .exposure = 1.0f, .shadow_res = 256
    });
    TEST_ASSERT(rhi != NULL);

    rmj_map* map = rmj_map_create("pt_shadow_test");
    rmj_material m_floor = {.albedo = {0.85f, 0.85f, 0.85f}, .roughness = 0.7f, .metallic = 0.0f, .ior = 1.5f};
    rmj_map_add_material(map, &m_floor);

    /* Large floor y=0, overhead blocker at y=1.6 in z=[-0.4,1.4], tilted non-uniform wall on right */
    rmj_map_entity e_floor = {.mesh_kind = RMJ_MESH_PLANE, .material_id = 0, .pos = {0, 0, 0}, .rot = rmj_quat_identity(), .scale = {14.0f, 1.0f, 14.0f}, .is_static = true};
    rmj_map_entity e_block = {.mesh_kind = RMJ_MESH_CUBE,  .material_id = 0, .pos = {0.0f, 1.6f, 0.5f}, .rot = rmj_quat_identity(), .scale = {1.5f, 0.25f, 1.8f}, .is_static = true};
    rmj_map_entity e_wall  = {
        .mesh_kind = RMJ_MESH_CUBE, .material_id = 0,
        .pos = {2.5f, 0.9f, 1.2f},
        .rot = rmj_quat_from_axis_angle(rmj_v3(0, 1, 0), -0.55f),
        .scale = {0.35f, 2.2f, 1.0f}, .is_static = true
    };
    rmj_map_add_entity(map, &e_floor);
    rmj_map_add_entity(map, &e_block);
    rmj_map_add_entity(map, &e_wall);

    rmj_pt_light pt = {
        .pos = {0.0f, 3.2f, 2.2f}, .radius = 0.8f, .color = {1.0f, 0.95f, 0.88f},
        .intensity = 65.0f, .disable_shadows = !enable_shadows
    };
    rmj_map_add_light(map, &pt);

    rmj_vec3 cam_pos = {0.0f, 3.8f, 5.2f};
    rmj_vec3 cam_tgt = {0.0f, 0.0f, 0.0f};
    rmj_mat4 view = rmj_mat4_look_at(cam_pos, cam_tgt, rmj_v3(0, 1, 0));
    rmj_mat4 proj = rmj_mat4_perspective(60.0f * (RMJ_PI / 180.0f), 1.0f, 0.1f, 60.0f);
    rmj_render_instance insts[8];
    u32 icount = rmj_map_collect_render_instances(map, insts, 8);
    rmj_render_scene sc = {
        .camera = {.pos = cam_pos, .forward = rmj_v3_norm(rmj_v3_sub(cam_tgt, cam_pos)), .right = {1, 0, 0}, .up = {0, 1, 0}, .fov_y_rad = 60.0f * (RMJ_PI / 180.0f), .aspect = 1.0f},
        .view = view, .proj = proj,
        .meshes = map->builtin_meshes, .mesh_count = 5,
        .instances = insts, .instance_count = icount,
        .materials = map->materials, .material_count = map->material_count,
        .lights = map->lights, .light_count = map->light_count,
        .scene_dirty = true
    };
    /* Sun disabled completely so only the point light illuminates the scene */
    rmj_rhi_set_sun(rhi, rmj_v3(0.0f, 1.0f, 0.0f), rmj_v3(1.0f, 1.0f, 1.0f), 0.0f);
    TEST_ASSERT(rmj_rhi_render_frame(rhi, &sc));

    u32 fw = 0, fh = 0;
    const u8* fb = rmj_rhi_get_framebuffer_rgba8(rhi, &fw, &fh);
    TEST_ASSERT(fb != NULL && fw == w && fh == h);
    if (out_fb) memcpy(out_fb, fb, (size_t)w * h * 4);

    size_t shadow_px = ((size_t)(h / 2) * w + (w / 2)) * 4;
    size_t lit_px = ((size_t)(h * 80 / 100) * w + (w * 20 / 100)) * 4;
    *out_center_lum = (int)fb[shadow_px + 0] + (int)fb[shadow_px + 1] + (int)fb[shadow_px + 2];
    *out_lit_lum = (int)fb[lit_px + 0] + (int)fb[lit_px + 1] + (int)fb[lit_px + 2];

    rmj_map_destroy(map);
    rmj_rhi_destroy(rhi);
    rmj_window_destroy(win);
    return 0;
}

static int test_point_light_shadows_and_cofactor_normals(void) {
    const u32 w = 64, h = 64;
    u8* vk_fb = (u8*)malloc((size_t)w * h * 4);
    u8* gl_fb = (u8*)malloc((size_t)w * h * 4);
    TEST_ASSERT(vk_fb && gl_fb);

    int vk_sh = 0, vk_lit = 0, vk_unsh = 0, vk_lit2 = 0;
    int gl_sh = 0, gl_lit = 0, gl_unsh = 0, gl_lit2 = 0;
    TEST_ASSERT(verify_pt_shadow_backend(RMJ_BACKEND_VULKAN, true, vk_fb, &vk_sh, &vk_lit) == 0);
    TEST_ASSERT(verify_pt_shadow_backend(RMJ_BACKEND_OPENGL, true, gl_fb, &gl_sh, &gl_lit) == 0);
    TEST_ASSERT(verify_pt_shadow_backend(RMJ_BACKEND_VULKAN, false, NULL, &vk_unsh, &vk_lit2) == 0);
    TEST_ASSERT(verify_pt_shadow_backend(RMJ_BACKEND_OPENGL, false, NULL, &gl_unsh, &gl_lit2) == 0);

    printf("  [INFO] PtShadow lum: VK(sh=%d, lit=%d, nosh=%d) GL(sh=%d, lit=%d, nosh=%d)\n",
           vk_sh, vk_lit, vk_unsh, gl_sh, gl_lit, gl_unsh);

    /* Center floor must be deeply shadowed vs lit foreground AND much darker than when shadows disabled */
    TEST_ASSERT(vk_lit > vk_sh + 35);
    TEST_ASSERT(gl_lit > gl_sh + 35);
    TEST_ASSERT(vk_unsh > vk_sh + 35);
    TEST_ASSERT(gl_unsh > gl_sh + 35);

    u64 diff_sum = 0;
    size_t px = (size_t)w * h;
    for (size_t i = 0; i < px; ++i) {
        diff_sum += (u64)abs((int)vk_fb[i * 4 + 0] - (int)gl_fb[i * 4 + 0]);
        diff_sum += (u64)abs((int)vk_fb[i * 4 + 1] - (int)gl_fb[i * 4 + 1]);
        diff_sum += (u64)abs((int)vk_fb[i * 4 + 2] - (int)gl_fb[i * 4 + 2]);
    }
    f64 mean_diff = (f64)diff_sum / (f64)(px * 3);
    printf("  [INFO] PtShadow+Cofactor Vulkan vs OpenGL mean diff: %.3f / 255\n", mean_diff);
    TEST_ASSERT(mean_diff < 12.0);

    free(vk_fb);
    free(gl_fb);
    return 0;
}

static void write_be32_buf(u8* p, u32 v) {
    p[0] = (u8)((v >> 24) & 0xFFU);
    p[1] = (u8)((v >> 16) & 0xFFU);
    p[2] = (u8)((v >> 8) & 0xFFU);
    p[3] = (u8)(v & 0xFFU);
}

static int test_textures_and_map_v2_security(void) {
    /* 1. All procedural PBR presets & channels synthesize non-uniform tileable maps */
    for (u32 pr = RMJ_TEX_PRESET_CHECKER_STUDIO; pr < RMJ_TEX_PRESET_COUNT; ++pr) {
        u8* alb = NULL;
        u8* nrm = NULL;
        u8* mr  = NULL;
        u8* ao  = NULL;
        TEST_ASSERT(rmj_tex_synthesize_preset((rmj_tex_preset)pr, RMJ_TEX_CHAN_ALBEDO, 32, 32, &alb));
        TEST_ASSERT(rmj_tex_synthesize_preset((rmj_tex_preset)pr, RMJ_TEX_CHAN_NORMAL, 32, 32, &nrm));
        TEST_ASSERT(rmj_tex_synthesize_preset((rmj_tex_preset)pr, RMJ_TEX_CHAN_MR,     32, 32, &mr));
        TEST_ASSERT(rmj_tex_synthesize_preset((rmj_tex_preset)pr, RMJ_TEX_CHAN_AO,     32, 32, &ao));

        u32 min_r = 255, max_r = 0;
        for (u32 i = 0; i < 32U * 32U; ++i) {
            u32 r = alb[i * 4 + 0];
            if (r < min_r) min_r = r;
            if (r > max_r) max_r = r;
        }
        TEST_ASSERT(max_r > min_r + 10U);
        /* Verify Sobel normal map Z points outward (+Z > 128) */
        TEST_ASSERT(nrm[2] >= 128 && mr[3] == 255 && ao[3] == 255);
        rmj_free(RMJ_MEM_RENDER, alb);
        rmj_free(RMJ_MEM_RENDER, nrm);
        rmj_free(RMJ_MEM_RENDER, mr);
        rmj_free(RMJ_MEM_RENDER, ao);
    }

    /* 2. Disk image decode tests: PPM, TGA (24-bit), BMP (24-bit), PNG (zlib RGBA8 + Sub filter) */
    const u8 ref_px[2 * 2 * 4] = {
        240,  40,  20, 255,    20, 200,  60, 255,
         30,  70, 230, 255,   220, 190,  50, 255
    };
    const char* ppm_path = "/tmp/rmj_test_tex.ppm";
    TEST_ASSERT(rmj_tex_save_ppm(ppm_path, 2, 2, ref_px));
    u32 lw = 0, lh = 0;
    u8* lpx = NULL;
    TEST_ASSERT(rmj_tex_load_file(ppm_path, &lw, &lh, &lpx) && lw == 2 && lh == 2);
    TEST_ASSERT(memcmp(lpx, ref_px, sizeof(ref_px)) == 0);
    rmj_free(RMJ_MEM_RENDER, lpx);
    remove(ppm_path);

    /* Uncompressed top-down 24-bit TGA */
    const char* tga_path = "/tmp/rmj_test_tex.tga";
    {
        u8 tga[18 + 2 * 2 * 3];
        memset(tga, 0, sizeof(tga));
        tga[2] = 2; /* uncompressed RGB */
        tga[12] = 2; tga[14] = 2; tga[16] = 24; tga[17] = 0x20; /* top-down */
        for (int i = 0; i < 4; ++i) {
            tga[18 + i * 3 + 0] = ref_px[i * 4 + 2];
            tga[18 + i * 3 + 1] = ref_px[i * 4 + 1];
            tga[18 + i * 3 + 2] = ref_px[i * 4 + 0];
        }
        FILE* f = fopen(tga_path, "wb");
        TEST_ASSERT(f != NULL && fwrite(tga, 1, sizeof(tga), f) == sizeof(tga));
        fclose(f);
        TEST_ASSERT(rmj_tex_load_file(tga_path, &lw, &lh, &lpx) && lw == 2 && lh == 2);
        TEST_ASSERT(memcmp(lpx, ref_px, sizeof(ref_px)) == 0);
        rmj_free(RMJ_MEM_RENDER, lpx);
        remove(tga_path);
    }

    /* Valid zlib-compressed PNG (2x2 RGBA8 with Sub filter row 1) */
    const char* png_path = "/tmp/rmj_test_tex.png";
    {
        u8 raw[2 * (1 + 2 * 4)];
        raw[0] = 0; /* None filter row 0 */
        memcpy(&raw[1], &ref_px[0], 8);
        raw[9] = 1; /* Sub filter row 1 */
        memcpy(&raw[10], &ref_px[8], 4);
        for (int c = 0; c < 4; ++c) raw[14 + c] = (u8)(ref_px[12 + c] - ref_px[8 + c]);

        u8 zbuf[128];
        uLongf zlen = sizeof(zbuf);
        TEST_ASSERT(compress2(zbuf, &zlen, raw, sizeof(raw), Z_BEST_SPEED) == Z_OK);

        u8 ihdr[13] = {0};
        write_be32_buf(ihdr + 0, 2);
        write_be32_buf(ihdr + 4, 2);
        ihdr[8] = 8; ihdr[9] = 6; /* 8-bit RGBA */

        FILE* f = fopen(png_path, "wb");
        TEST_ASSERT(f != NULL);
        static const u8 sig[8] = {137, 80, 78, 71, 13, 10, 26, 10};
        fwrite(sig, 1, 8, f);

        u8 len_be[4], crc_be[4];
        write_be32_buf(len_be, 13);
        fwrite(len_be, 1, 4, f); fwrite("IHDR", 1, 4, f); fwrite(ihdr, 1, 13, f);
        uLong crc1 = crc32(0, (const Bytef*)"IHDR", 4);
        crc1 = crc32(crc1, ihdr, 13);
        write_be32_buf(crc_be, (u32)crc1); fwrite(crc_be, 1, 4, f);

        write_be32_buf(len_be, (u32)zlen);
        fwrite(len_be, 1, 4, f); fwrite("IDAT", 1, 4, f); fwrite(zbuf, 1, (size_t)zlen, f);
        uLong crc2 = crc32(0, (const Bytef*)"IDAT", 4);
        crc2 = crc32(crc2, zbuf, (uInt)zlen);
        write_be32_buf(crc_be, (u32)crc2); fwrite(crc_be, 1, 4, f);

        write_be32_buf(len_be, 0);
        fwrite(len_be, 1, 4, f); fwrite("IEND", 1, 4, f);
        write_be32_buf(crc_be, (u32)crc32(0, (const Bytef*)"IEND", 4)); fwrite(crc_be, 1, 4, f);
        fclose(f);

        TEST_ASSERT(rmj_tex_load_file(png_path, &lw, &lh, &lpx) && lw == 2 && lh == 2);
        TEST_ASSERT(memcmp(lpx, ref_px, sizeof(ref_px)) == 0);
        rmj_free(RMJ_MEM_RENDER, lpx);
        remove(png_path);
    }

    /* 3. .rmjmap v2 texture roundtrip + Section P3 malicious header bounds rejection */
    rmj_map* demo = rmj_map_build_default_demo();
    TEST_ASSERT(demo != NULL && demo->texture_count >= 16);
    const char* v2_path = "/tmp/rmj_v2_roundtrip.rmjmap";
    TEST_ASSERT(rmj_map_save(demo, v2_path));
    rmj_map* loaded = rmj_map_load(v2_path);
    TEST_ASSERT(loaded != NULL);
    TEST_ASSERT(loaded->texture_count == demo->texture_count);
    TEST_ASSERT(loaded->material_count == demo->material_count);
    TEST_ASSERT(loaded->materials[0].albedo_tex_id == demo->materials[0].albedo_tex_id);
    TEST_ASSERT(fabsf(loaded->materials[0].uv_scale.x - demo->materials[0].uv_scale.x) < 1e-4f);
    const rmj_texture_asset* ta0 = rmj_map_find_texture(demo, demo->materials[0].albedo_tex_id);
    const rmj_texture_asset* tb0 = rmj_map_find_texture(loaded, loaded->materials[0].albedo_tex_id);
    TEST_ASSERT(ta0 && tb0 && ta0->width == tb0->width && ta0->height == tb0->height);
    TEST_ASSERT(memcmp(ta0->rgba8, tb0->rgba8, (size_t)ta0->width * ta0->height * 4U) == 0);
    remove(v2_path);
    rmj_map_destroy(loaded);
    rmj_map_destroy(demo);

    /* Corrupt/malicious .rmjmap with absurd terrain dimensions must return NULL cleanly */
    const char* bad_path = "/tmp/rmj_malicious.rmjmap";
    {
        FILE* f = fopen(bad_path, "wb");
        TEST_ASSERT(f != NULL);
        u32 magic = RMJ_MAP_MAGIC, ver = RMJ_MAP_VERSION;
        char nm[RMJ_MAX_MAP_NAME] = "evil";
        rmj_aabb wb = {{-10, -10, -10}, {10, 10, 10}};
        f32 tod = 12.0f;
        u32 bad_gx = 0x100000U, bad_gz = 0x100000U;
        fwrite(&magic, 4, 1, f); fwrite(&ver, 4, 1, f);
        fwrite(nm, sizeof(nm), 1, f); fwrite(&wb, sizeof(wb), 1, f); fwrite(&tod, 4, 1, f);
        fwrite(&bad_gx, 4, 1, f); fwrite(&bad_gz, 4, 1, f);
        fclose(f);
        TEST_ASSERT(rmj_map_load(bad_path) == NULL);
        remove(bad_path);
    }

    /* 4. Textured Demo World Vulkan vs OpenGL Raster Parity + Time-of-Day Sun Sync */
    const u32 w = 64, h = 64;
    u8* vk_fb = (u8*)malloc((size_t)w * h * 4);
    u8* gl_fb = (u8*)malloc((size_t)w * h * 4);
    TEST_ASSERT(vk_fb && gl_fb);
    for (int b = 0; b < 2; ++b) {
        rmj_engine_config cfg = {
            .title = "TexWorldParity",
            .width = w,
            .height = h,
            .headless = true,
            .backend = (b == 0) ? RMJ_BACKEND_VULKAN : RMJ_BACKEND_OPENGL,
            .render_mode = RMJ_RENDER_RASTER
        };
        rmj_engine* eng = rmj_engine_create(&cfg);
        TEST_ASSERT(eng != NULL);
        TEST_ASSERT(rmj_engine_step(eng, 1.0f / 60.0f));
        TEST_ASSERT(rmj_engine_step(eng, 1.0f / 60.0f));
        u32 fw = 0, fh = 0;
        const u8* fb = rmj_rhi_get_framebuffer_rgba8(rmj_engine_get_rhi(eng), &fw, &fh);
        TEST_ASSERT(fb != NULL && fw == w && fh == h);
        memcpy(b == 0 ? vk_fb : gl_fb, fb, (size_t)w * h * 4);
        rmj_engine_destroy(eng);
    }
    u64 diff_sum = 0;
    size_t px = (size_t)w * h;
    for (size_t i = 0; i < px; ++i) {
        diff_sum += (u64)abs((int)vk_fb[i * 4 + 0] - (int)gl_fb[i * 4 + 0]);
        diff_sum += (u64)abs((int)vk_fb[i * 4 + 1] - (int)gl_fb[i * 4 + 1]);
        diff_sum += (u64)abs((int)vk_fb[i * 4 + 2] - (int)gl_fb[i * 4 + 2]);
    }
    f64 mean_diff = (f64)diff_sum / (f64)(px * 3);
    printf("  [INFO] Textured PBR Demo World Vulkan vs OpenGL mean diff: %.3f / 255\n", mean_diff);
    TEST_ASSERT(mean_diff < 12.0);
    free(vk_fb);
    free(gl_fb);
    return 0;
}

static int test_y2_h2_mesh_import_and_skinning(void) {
    /* 1. Wavefront .obj quad+tri parser with negative indices, UVs, and normals */
    const char* obj_path = "/tmp/rmj_y2_h2_test.obj";
    {
        FILE* f = fopen(obj_path, "wb");
        TEST_ASSERT(f != NULL);
        fprintf(f,
            "o QuadAndTri\n"
            "v -1.0 0.0 0.0\n"
            "v  1.0 0.0 0.0\n"
            "v  1.0 2.0 0.0\n"
            "v -1.0 2.0 0.0\n"
            "vt 0.0 0.0\n"
            "vt 1.0 0.0\n"
            "vt 1.0 1.0\n"
            "vt 0.0 1.0\n"
            "vn 0.0 0.0 1.0\n"
            "f 1/1/1 2/2/1 3/3/1 4/4/1\n"
            "f -4/-4/-1 -2/-2/-1 -1/-1/-1\n");
        fclose(f);
    }
    rmj_mesh_asset obj_mesh;
    memset(&obj_mesh, 0, sizeof(obj_mesh));
    TEST_ASSERT(rmj_mesh_load_file(obj_path, &obj_mesh));
    TEST_ASSERT(obj_mesh.vertex_count >= 4U && obj_mesh.index_count == 9U);
    TEST_ASSERT(fabsf(obj_mesh.bounds.max.y - 2.0f) < 1e-4f);
    TEST_ASSERT(fabsf(obj_mesh.vertices[0].normal.z - 1.0f) < 1e-4f);
    rmj_mesh_asset_free(&obj_mesh);
    remove(obj_path);

    /* 2. Binary .glb glTF 2.0 parser including JOINTS_0 and WEIGHTS_0 skinning attributes */
    const char* glb_path = "/tmp/rmj_y2_h2_test.glb";
    {
        const f32 pos[9]  = { 0.0f, 0.0f, 0.0f,  1.0f, 0.0f, 0.0f,  0.5f, 1.0f, 0.0f };
        const f32 nrm[9]  = { 0.0f, 0.0f, 1.0f,  0.0f, 0.0f, 1.0f,  0.0f, 0.0f, 1.0f };
        const f32 uv[6]   = { 0.0f, 0.0f,  1.0f, 0.0f,  0.5f, 1.0f };
        const u8 jnt[12]  = { 0, 1, 0, 0,  1, 2, 0, 0,  2, 0, 0, 0 };
        const f32 wgt[12] = { 0.8f, 0.2f, 0.0f, 0.0f,  0.7f, 0.3f, 0.0f, 0.0f,  1.0f, 0.0f, 0.0f, 0.0f };
        const u16 idx[4]  = { 0, 1, 2, 0 }; /* padded to multiple of 4 bytes */

        /* Layout offsets in BIN chunk: pos(36) + nrm(36) + uv(24) + jnt(12) + wgt(48) + idx(8) = 164 bytes */
        const char* json_fmt =
            "{\"asset\":{\"version\":\"2.0\"},"
            "\"buffers\":[{\"byteLength\":164}],"
            "\"bufferViews\":["
            "{\"buffer\":0,\"byteOffset\":0,\"byteLength\":36},"
            "{\"buffer\":0,\"byteOffset\":36,\"byteLength\":36},"
            "{\"buffer\":0,\"byteOffset\":72,\"byteLength\":24},"
            "{\"buffer\":0,\"byteOffset\":96,\"byteLength\":12},"
            "{\"buffer\":0,\"byteOffset\":108,\"byteLength\":48},"
            "{\"buffer\":0,\"byteOffset\":156,\"byteLength\":6}"
            "],"
            "\"accessors\":["
            "{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"},"
            "{\"bufferView\":1,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"},"
            "{\"bufferView\":2,\"componentType\":5126,\"count\":3,\"type\":\"VEC2\"},"
            "{\"bufferView\":3,\"componentType\":5121,\"count\":3,\"type\":\"VEC4\"},"
            "{\"bufferView\":4,\"componentType\":5126,\"count\":3,\"type\":\"VEC4\"},"
            "{\"bufferView\":5,\"componentType\":5123,\"count\":3,\"type\":\"SCALAR\"}"
            "],"
            "\"meshes\":[{\"name\":\"TriMesh\",\"primitives\":[{\"attributes\":{"
            "\"POSITION\":0,\"NORMAL\":1,\"TEXCOORD_0\":2,\"JOINTS_0\":3,\"WEIGHTS_0\":4},\"indices\":5}]}]}";

        char json_buf[2048];
        int jlen = snprintf(json_buf, sizeof(json_buf), "%s", json_fmt);
        TEST_ASSERT(jlen > 0 && jlen < (int)sizeof(json_buf) - 8);
        u32 jpad = ((u32)jlen + 3U) & ~3U;
        while ((u32)jlen < jpad) json_buf[jlen++] = ' ';

        u32 bin_len = 164U;
        u32 total_len = 12U + 8U + jpad + 8U + bin_len;

        FILE* f = fopen(glb_path, "wb");
        TEST_ASSERT(f != NULL);
        u32 hdr[3] = { 0x46546C67U, 2U, total_len };
        fwrite(hdr, 4, 3, f);
        u32 jhdr[2] = { jpad, 0x4E4F534AU };
        fwrite(jhdr, 4, 2, f);
        fwrite(json_buf, 1, jpad, f);
        u32 bhdr[2] = { bin_len, 0x004E4942U };
        fwrite(bhdr, 4, 2, f);
        fwrite(pos, 1, sizeof(pos), f);
        fwrite(nrm, 1, sizeof(nrm), f);
        fwrite(uv, 1, sizeof(uv), f);
        fwrite(jnt, 1, sizeof(jnt), f);
        fwrite(wgt, 1, sizeof(wgt), f);
        fwrite(idx, 1, sizeof(idx), f);
        fclose(f);
    }

    rmj_mesh_asset glb_mesh;
    memset(&glb_mesh, 0, sizeof(glb_mesh));
    TEST_ASSERT(rmj_mesh_load_file(glb_path, &glb_mesh));
    TEST_ASSERT(glb_mesh.vertex_count == 3U && glb_mesh.index_count == 3U);
    TEST_ASSERT(glb_mesh.vertices[0].joints[0] == 0 && glb_mesh.vertices[0].joints[1] == 1);
    TEST_ASSERT(fabsf(glb_mesh.vertices[0].weights.x - 0.8f) < 1e-4f);
    TEST_ASSERT(glb_mesh.vertices[1].joints[0] == 1 && glb_mesh.vertices[1].joints[1] == 2);
    rmj_mesh_asset_free(&glb_mesh);

    /* 3. Articulated 7-bone biped + vertex-cache optimize + LOD decimation + .rmjmap MSH1 roundtrip */
    rmj_mesh_asset biped;
    TEST_ASSERT(rmj_mesh_build_skinned_biped(&biped));
    TEST_ASSERT(biped.vertex_count > 100U && biped.index_count > 300U);
    u32 orig_ic = biped.index_count;
    rmj_mesh_optimize_vertex_cache(&biped);
    TEST_ASSERT(biped.index_count == orig_ic);
    for (u32 i = 0; i < biped.index_count; ++i) {
        TEST_ASSERT(biped.indices[i] < biped.vertex_count);
    }

    rmj_map* cmap = rmj_map_create("CustomMeshMap");
    TEST_ASSERT(cmap != NULL);
    u32 cid = rmj_map_add_mesh_from_file(cmap, glb_path);
    TEST_ASSERT(cid >= 1U);
    u32 bid_custom = rmj_map_add_mesh(cmap, &biped);
    TEST_ASSERT(bid_custom > cid);
    u32 lod_id = rmj_map_generate_mesh_lod(cmap, bid_custom, 0.30f);
    TEST_ASSERT(lod_id > bid_custom);
    const rmj_mesh_asset* lod_ptr = rmj_map_find_mesh(cmap, lod_id);
    TEST_ASSERT(lod_ptr != NULL && lod_ptr->index_count > 0U && lod_ptr->index_count < biped.index_count);

    rmj_map_add_material(cmap, &(rmj_material){ .name = "SkinMat", .albedo = {0.85f, 0.85f, 0.90f}, .roughness = 0.5f });
    rmj_map_add_entity(cmap, &(rmj_map_entity){
        .name = "custom_actor", .mesh_kind = RMJ_MESH_CUBE, .custom_mesh_id = lod_id,
        .material_id = 0, .pos = {0, 1, 0}, .rot = rmj_quat_identity(), .scale = {1, 1, 1}
    });
    const char* cmap_path = "/tmp/rmj_y2_h2_test.rmjmap";
    TEST_ASSERT(rmj_map_save(cmap, cmap_path));
    rmj_map_destroy(cmap);

    rmj_map* reloaded = rmj_map_load(cmap_path);
    TEST_ASSERT(reloaded != NULL);
    TEST_ASSERT(reloaded->custom_mesh_count == 3U);
    TEST_ASSERT(reloaded->entity_count == 1U && reloaded->entities[0].custom_mesh_id == lod_id);
    const rmj_mesh_asset* rglb = rmj_map_find_mesh(reloaded, cid);
    TEST_ASSERT(rglb != NULL && rglb->vertex_count == 3U && rglb->vertices[0].joints[1] == 1);
    u32 rmesh_cnt = 0;
    TEST_ASSERT(rmj_map_get_render_meshes(reloaded, &rmesh_cnt) != NULL && rmesh_cnt == 6U + 3U);
    rmj_map_destroy(reloaded);
    remove(cmap_path);
    remove(glb_path);

    /* 4. 7-Bone GPU Skinning Parity (Vulkan vs OpenGL) + Deformed Pose Shadow + Raytrace BVH Skinning */
    const u32 w = 64, h = 64;
    rmj_vertex floor_v[4] = {
        { .pos = {-4.0f, -1.0f, -4.0f}, .normal = {0, 1, 0}, .uv = {0, 0}, .color = {1, 1, 1, 1} },
        { .pos = { 4.0f, -1.0f, -4.0f}, .normal = {0, 1, 0}, .uv = {1, 0}, .color = {1, 1, 1, 1} },
        { .pos = { 4.0f, -1.0f,  4.0f}, .normal = {0, 1, 0}, .uv = {1, 1}, .color = {1, 1, 1, 1} },
        { .pos = {-4.0f, -1.0f,  4.0f}, .normal = {0, 1, 0}, .uv = {0, 1}, .color = {1, 1, 1, 1} }
    };
    u32 floor_i[6] = { 0, 2, 1, 0, 3, 2 };

    rmj_render_mesh meshes[2] = {
        { .vertices = biped.vertices, .vertex_count = biped.vertex_count, .indices = biped.indices, .index_count = biped.index_count },
        { .vertices = floor_v, .vertex_count = 4, .indices = floor_i, .index_count = 6 }
    };
    rmj_material mats[2] = {
        { .name = "Biped", .albedo = {0.92f, 0.28f, 0.22f}, .roughness = 0.45f },
        { .name = "Floor", .albedo = {0.72f, 0.72f, 0.74f}, .roughness = 0.75f }
    };

    rmj_mat4 bones_bind[7];
    rmj_mat4 bones_pose[7];
    for (u32 b = 0; b < 7U; ++b) {
        bones_bind[b] = rmj_mat4_identity();
        bones_pose[b] = rmj_mat4_identity();
    }
    /* Dramatic pose deformation: bend spine & kick/extend limbs strongly sideways into empty frame region */
    bones_pose[1] = rmj_mat4_translate(rmj_v3(0.45f, 0.15f, 0.0f));
    bones_pose[2] = rmj_mat4_translate(rmj_v3(0.75f, 0.35f, 0.0f));
    bones_pose[3] = rmj_mat4_translate(rmj_v3(-0.75f, 0.45f, 0.0f));
    bones_pose[4] = rmj_mat4_translate(rmj_v3(0.85f, 0.45f, 0.0f));

    rmj_render_instance insts[2] = {
        {
            .mesh_id = 0, .material_id = 0, .transform = rmj_mat4_translate(rmj_v3(0.0f, 0.0f, 0.0f)),
            .tint = {1, 1, 1, 1}, .skin_offset = 0U, .skin_count = 7U
        },
        {
            .mesh_id = 1, .material_id = 1, .transform = rmj_mat4_identity(),
            .tint = {1, 1, 1, 1}, .skin_offset = 0U, .skin_count = 0U
        }
    };

    rmj_vec3 cam_pos = rmj_v3(0.0f, 0.9f, 3.6f);
    rmj_vec3 cam_fwd = rmj_v3_norm(rmj_v3_sub(rmj_v3(0.0f, 0.1f, 0.0f), cam_pos));
    rmj_vec3 cam_r = rmj_v3_norm(rmj_v3_cross(cam_fwd, rmj_v3(0, 1, 0)));
    rmj_vec3 cam_u = rmj_v3_cross(cam_r, cam_fwd);
    f32 fov = 55.0f * (RMJ_PI / 180.0f);

    u8* vk_bind = (u8*)malloc((size_t)w * h * 4);
    u8* vk_pose = (u8*)malloc((size_t)w * h * 4);
    u8* gl_bind = (u8*)malloc((size_t)w * h * 4);
    u8* gl_pose = (u8*)malloc((size_t)w * h * 4);
    u8* rt_bind = (u8*)malloc((size_t)w * h * 4);
    u8* rt_pose = (u8*)malloc((size_t)w * h * 4);
    TEST_ASSERT(vk_bind && vk_pose && gl_bind && gl_pose && rt_bind && rt_pose);

    for (int b = 0; b < 2; ++b) {
        rmj_backend_type bt = (b == 0) ? RMJ_BACKEND_VULKAN : RMJ_BACKEND_OPENGL;
        rmj_window* win = rmj_window_create(&(rmj_window_desc){
            .title = "SkinParity", .width = w, .height = h, .headless = true,
            .prefer_glx = (bt == RMJ_BACKEND_OPENGL)
        });
        TEST_ASSERT(win != NULL);
        rmj_rhi* rhi = rmj_rhi_create(&(rmj_rhi_desc){
            .backend = bt, .mode = RMJ_RENDER_RASTER, .window = win,
            .width = w, .height = h, .tonemap = RMJ_TONEMAP_ACES_FILMIC, .exposure = 1.0f, .shadow_res = 256U
        });
        TEST_ASSERT(rhi != NULL);
        rmj_rhi_set_sun(rhi, rmj_v3_norm(rmj_v3(0.45f, 0.85f, 0.35f)), rmj_v3(1.0f, 0.96f, 0.90f), 2.8f);

        rmj_render_scene sc = {
            .camera = { .pos = cam_pos, .forward = cam_fwd, .right = cam_r, .up = cam_u, .fov_y_rad = fov, .aspect = 1.0f },
            .view = rmj_mat4_look_at(cam_pos, rmj_v3_add(cam_pos, cam_fwd), cam_u),
            .proj = rmj_mat4_perspective(fov, 1.0f, 0.1f, 60.0f),
            .meshes = meshes, .mesh_count = 2,
            .instances = insts, .instance_count = 2,
            .skin_matrices = bones_bind, .skin_matrix_count = 7,
            .materials = mats, .material_count = 2,
            .scene_dirty = true
        };
        TEST_ASSERT(rmj_rhi_render_frame(rhi, &sc));
        const u8* fb = rmj_rhi_get_framebuffer_rgba8(rhi, NULL, NULL);
        TEST_ASSERT(fb != NULL);
        memcpy(b == 0 ? vk_bind : gl_bind, fb, (size_t)w * h * 4);

        sc.skin_matrices = bones_pose;
        sc.scene_dirty = false;
        TEST_ASSERT(rmj_rhi_render_frame(rhi, &sc));
        fb = rmj_rhi_get_framebuffer_rgba8(rhi, NULL, NULL);
        TEST_ASSERT(fb != NULL);
        memcpy(b == 0 ? vk_pose : gl_pose, fb, (size_t)w * h * 4);

        if (b == 0) {
            /* Also verify Raytracer BVH evaluates skinning accurately on bind vs pose */
            rmj_rhi_set_mode(rhi, RMJ_RENDER_RAYTRACE);
            sc.skin_matrices = bones_bind;
            sc.scene_dirty = true;
            TEST_ASSERT(rmj_rhi_render_frame(rhi, &sc));
            fb = rmj_rhi_get_framebuffer_rgba8(rhi, NULL, NULL);
            TEST_ASSERT(fb != NULL);
            memcpy(rt_bind, fb, (size_t)w * h * 4);

            sc.skin_matrices = bones_pose;
            sc.scene_dirty = true;
            TEST_ASSERT(rmj_rhi_render_frame(rhi, &sc));
            fb = rmj_rhi_get_framebuffer_rgba8(rhi, NULL, NULL);
            TEST_ASSERT(fb != NULL);
            memcpy(rt_pose, fb, (size_t)w * h * 4);
        }

        rmj_rhi_destroy(rhi);
        rmj_window_destroy(win);
    }

    size_t px = (size_t)w * h;
    u64 diff_bind_vk_gl = 0, diff_pose_vk_gl = 0, diff_vk_deform = 0, diff_rt_deform = 0;
    for (size_t i = 0; i < px; ++i) {
        for (int c = 0; c < 3; ++c) {
            diff_bind_vk_gl += (u64)abs((int)vk_bind[i * 4 + c] - (int)gl_bind[i * 4 + c]);
            diff_pose_vk_gl += (u64)abs((int)vk_pose[i * 4 + c] - (int)gl_pose[i * 4 + c]);
            diff_vk_deform  += (u64)abs((int)vk_bind[i * 4 + c] - (int)vk_pose[i * 4 + c]);
            diff_rt_deform  += (u64)abs((int)rt_bind[i * 4 + c] - (int)rt_pose[i * 4 + c]);
        }
    }
    f64 mean_bind_parity = (f64)diff_bind_vk_gl / (f64)(px * 3);
    f64 mean_pose_parity = (f64)diff_pose_vk_gl / (f64)(px * 3);
    f64 mean_vk_deform   = (f64)diff_vk_deform / (f64)(px * 3);
    f64 mean_rt_deform   = (f64)diff_rt_deform / (f64)(px * 3);

    printf("  [INFO] GPU Skinning parity VK vs GL: bind=%.3f pose=%.3f | deform raster=%.3f raytrace=%.3f / 255\n",
           mean_bind_parity, mean_pose_parity, mean_vk_deform, mean_rt_deform);
    TEST_ASSERT(mean_bind_parity < 2.0);
    TEST_ASSERT(mean_pose_parity < 2.0);
    TEST_ASSERT(mean_vk_deform > 1.0);
    TEST_ASSERT(mean_rt_deform > 1.0);

    free(vk_bind); free(vk_pose);
    free(gl_bind); free(gl_pose);
    free(rt_bind); free(rt_pose);
    rmj_mesh_asset_free(&biped);
    return 0;
}

static int test_gpu_compute_acceleration(void) {
    rmj_rhi_desc vk_d = {
        .backend = RMJ_BACKEND_VULKAN,
        .width = 64,
        .height = 64,
        .tonemap = RMJ_TONEMAP_ACES_FILMIC,
        .exposure = 1.0f,
        .pt_max_bounces = 4
    };
    rmj_rhi_desc gl_d = vk_d;
    gl_d.backend = RMJ_BACKEND_OPENGL;

    rmj_rhi* vk_rhi = rmj_rhi_create(&vk_d);
    rmj_rhi* gl_rhi = rmj_rhi_create(&gl_d);
    TEST_ASSERT(vk_rhi != NULL && gl_rhi != NULL);
    TEST_ASSERT(rmj_rhi_supports_gpu_compute(vk_rhi));
    TEST_ASSERT(rmj_rhi_supports_gpu_compute(gl_rhi));

    /* 1. GPU Compute Particles: integrate + bounce + respawn + paused-no-respawn + VK/GL parity */
    rmj_gpu_particle vk_pts[16];
    rmj_gpu_particle gl_pts[16];
    for (u32 i = 0; i < 16U; ++i) {
        vk_pts[i] = (rmj_gpu_particle){
            .px = (f32)i * 0.1f, .py = (i == 1U) ? 0.06f : 1.2f, .pz = 0.25f,
            .age = (i == 2U || i == 3U) ? 0.99f : 0.20f,
            .vx = 0.5f, .vy = (i == 1U) ? -2.0f : 0.1f, .vz = -0.3f,
            .max_age = 1.0f,
            .r = 1.0f, .g = 0.6f, .b = 0.2f, .size = 0.2f
        };
    }
    memcpy(gl_pts, vk_pts, sizeof(vk_pts));

    rmj_gpu_particle_params pp = {
        .dt = 0.02f, .sim_time = 2.5f, .gravity = -9.8f, .drag = 0.15f,
        .vortex = 1.8f, .bounce = 0.6f, .count_f = 16.0f, .floor_y = 0.05f,
        .emitter_x = 0.0f, .emitter_y = 1.5f, .emitter_z = 0.0f, .speed = 2.5f,
        .spread = 0.8f, .base_life = 1.5f, .base_size = 0.25f, .turbulence = 0.5f
    };
    TEST_ASSERT(rmj_rhi_dispatch_particles(vk_rhi, vk_pts, 16U, &pp));
    TEST_ASSERT(rmj_rhi_dispatch_particles(gl_rhi, gl_pts, 16U, &pp));

    /* Alive particle advanced, bounce clamped to floor_y with positive vy, expired particle respawned */
    TEST_ASSERT(fabsf(vk_pts[0].age - 0.22f) < 1e-4f);
    TEST_ASSERT(fabsf(vk_pts[1].py - 0.05f) < 1e-4f && vk_pts[1].vy > 0.5f);
    TEST_ASSERT(vk_pts[2].age == 0.0f && vk_pts[2].max_age >= 0.15f);

    f32 max_p_diff = 0.0f;
    for (u32 i = 0; i < 16U; ++i) {
        max_p_diff = RMJ_MAX(max_p_diff, fabsf(vk_pts[i].px - gl_pts[i].px));
        max_p_diff = RMJ_MAX(max_p_diff, fabsf(vk_pts[i].py - gl_pts[i].py));
        max_p_diff = RMJ_MAX(max_p_diff, fabsf(vk_pts[i].pz - gl_pts[i].pz));
        max_p_diff = RMJ_MAX(max_p_diff, fabsf(vk_pts[i].age - gl_pts[i].age));
    }
    TEST_ASSERT(max_p_diff < 1e-3f);

    /* Paused emitter (base_life <= 0) must clamp expired particle age to max_age without respawning */
    vk_pts[3].age = 0.99f;
    vk_pts[3].max_age = 1.0f;
    vk_pts[3].px = 7.75f;
    gl_pts[3] = vk_pts[3];
    pp.base_life = 0.0f;
    TEST_ASSERT(rmj_rhi_dispatch_particles(vk_rhi, vk_pts, 16U, &pp));
    TEST_ASSERT(rmj_rhi_dispatch_particles(gl_rhi, gl_pts, 16U, &pp));
    TEST_ASSERT(fabsf(vk_pts[3].age - vk_pts[3].max_age) < 1e-5f);
    TEST_ASSERT(fabsf(vk_pts[3].px - 7.75f) < 1e-5f);
    TEST_ASSERT(fabsf(gl_pts[3].age - gl_pts[3].max_age) < 1e-5f);

    /* 2. GPU Atmospheric Sky Composite Parity + GPU Compute SAH-BVH PathTracer Parity */
    rmj_vertex cube_v[8] = {
        { .pos = {-0.5f, -0.5f,  0.5f}, .normal = {-0.577f, -0.577f,  0.577f}, .uv = {0, 0}, .color = {1, 1, 1, 1} },
        { .pos = { 0.5f, -0.5f,  0.5f}, .normal = { 0.577f, -0.577f,  0.577f}, .uv = {1, 0}, .color = {1, 1, 1, 1} },
        { .pos = { 0.5f,  0.5f,  0.5f}, .normal = { 0.577f,  0.577f,  0.577f}, .uv = {1, 1}, .color = {1, 1, 1, 1} },
        { .pos = {-0.5f,  0.5f,  0.5f}, .normal = {-0.577f,  0.577f,  0.577f}, .uv = {0, 1}, .color = {1, 1, 1, 1} },
        { .pos = {-0.5f, -0.5f, -0.5f}, .normal = {-0.577f, -0.577f, -0.577f}, .uv = {0, 0}, .color = {1, 1, 1, 1} },
        { .pos = { 0.5f, -0.5f, -0.5f}, .normal = { 0.577f, -0.577f, -0.577f}, .uv = {1, 0}, .color = {1, 1, 1, 1} },
        { .pos = { 0.5f,  0.5f, -0.5f}, .normal = { 0.577f,  0.577f, -0.577f}, .uv = {1, 1}, .color = {1, 1, 1, 1} },
        { .pos = {-0.5f,  0.5f, -0.5f}, .normal = {-0.577f,  0.577f, -0.577f}, .uv = {0, 1}, .color = {1, 1, 1, 1} }
    };
    u32 cube_i[36] = {
        0, 1, 2,  0, 2, 3, /* +Z */
        5, 4, 7,  5, 7, 6, /* -Z */
        4, 0, 3,  4, 3, 7, /* -X */
        1, 5, 6,  1, 6, 2, /* +X */
        3, 2, 6,  3, 6, 7, /* +Y */
        4, 5, 1,  4, 1, 0  /* -Y */
    };
    rmj_vertex floor_v[4] = {
        { .pos = {-6.0f, 0.0f, -6.0f}, .normal = {0, 1, 0}, .uv = {0, 0}, .color = {1, 1, 1, 1} },
        { .pos = { 6.0f, 0.0f, -6.0f}, .normal = {0, 1, 0}, .uv = {1, 0}, .color = {1, 1, 1, 1} },
        { .pos = { 6.0f, 0.0f,  6.0f}, .normal = {0, 1, 0}, .uv = {1, 1}, .color = {1, 1, 1, 1} },
        { .pos = {-6.0f, 0.0f,  6.0f}, .normal = {0, 1, 0}, .uv = {0, 1}, .color = {1, 1, 1, 1} }
    };
    u32 floor_i[6] = { 0, 2, 1, 0, 3, 2 };
    rmj_render_mesh meshes[2] = {
        { .vertices = cube_v,  .vertex_count = 8U, .indices = cube_i,  .index_count = 36U },
        { .vertices = floor_v, .vertex_count = 4U, .indices = floor_i, .index_count = 6U  }
    };
    rmj_material mats[3];
    memset(mats, 0, sizeof(mats));
    mats[0].albedo = rmj_v3(0.55f, 0.58f, 0.62f); mats[0].roughness = 0.85f; mats[0].ior = 1.5f;
    mats[1].albedo = rmj_v3(0.92f, 0.96f, 1.0f);  mats[1].roughness = 0.08f; mats[1].ior = 1.52f; mats[1].transmission = 0.85f;
    mats[2].albedo = rmj_v3(0.95f, 0.72f, 0.28f); mats[2].roughness = 0.25f; mats[2].metallic = 0.9f; mats[2].emission = rmj_v3(0.6f, 0.35f, 0.1f); mats[2].ior = 1.5f;

    rmj_render_instance insts[3] = {
        { .mesh_id = 1, .material_id = 0, .transform = rmj_mat4_identity(), .tint = rmj_v4(1, 1, 1, 1) },
        { .mesh_id = 0, .material_id = 1, .transform = rmj_mat4_translate(rmj_v3(-0.9f, 0.55f, 0.0f)), .tint = rmj_v4(1, 1, 1, 1) },
        { .mesh_id = 0, .material_id = 2, .transform = rmj_mat4_translate(rmj_v3( 0.9f, 0.55f, 0.0f)), .tint = rmj_v4(1, 1, 1, 1) }
    };
    rmj_pt_light lgt = { .pos = rmj_v3(0.0f, 3.0f, 1.5f), .radius = 0.25f, .color = rmj_v3(1.0f, 0.95f, 0.85f), .intensity = 4.0f };
    rmj_vec3 eye = rmj_v3(0.0f, 1.7f, 4.2f);
    rmj_vec3 tgt = rmj_v3(0.0f, 0.5f, 0.0f);
    rmj_vec3 up  = rmj_v3(0.0f, 1.0f, 0.0f);
    rmj_vec3 fwd = rmj_v3_norm(rmj_v3_sub(tgt, eye));
    rmj_vec3 rgt = rmj_v3_norm(rmj_v3_cross(fwd, up));
    rmj_vec3 cup = rmj_v3_cross(rgt, fwd);
    rmj_render_scene sc;
    memset(&sc, 0, sizeof(sc));
    sc.camera = (rmj_pt_camera){ eye, fwd, rgt, cup, 55.0f * (RMJ_PI / 180.0f), 1.0f };
    sc.view = rmj_mat4_look_at(eye, tgt, up);
    sc.proj = rmj_mat4_perspective(sc.camera.fov_y_rad, 1.0f, 0.1f, 200.0f);
    sc.meshes = meshes; sc.mesh_count = 2;
    sc.instances = insts; sc.instance_count = 3;
    sc.materials = mats; sc.material_count = 3;
    sc.lights = &lgt; sc.light_count = 1;
    sc.scene_dirty = true;

    rmj_rhi_set_sky_params(vk_rhi, rmj_v3_norm(rmj_v3(0.35f, 0.55f, -0.75f)), 0.25f, 0.45f, 4.0f);
    rmj_rhi_set_sky_params(gl_rhi, rmj_v3_norm(rmj_v3(0.35f, 0.55f, -0.75f)), 0.25f, 0.45f, 4.0f);
    rmj_rhi_set_sun(vk_rhi, rmj_v3_norm(rmj_v3(0.35f, 0.55f, -0.75f)), rmj_v3(1.0f, 0.95f, 0.88f), 2.8f);
    rmj_rhi_set_sun(gl_rhi, rmj_v3_norm(rmj_v3(0.35f, 0.55f, -0.75f)), rmj_v3(1.0f, 0.95f, 0.88f), 2.8f);

    /* GPU Sky Raster parity */
    rmj_rhi_set_mode(vk_rhi, RMJ_RENDER_RASTER);
    rmj_rhi_set_mode(gl_rhi, RMJ_RENDER_RASTER);
    TEST_ASSERT(rmj_rhi_render_frame(vk_rhi, &sc));
    TEST_ASSERT(rmj_rhi_render_frame(gl_rhi, &sc));
    u8 vk_sky[64 * 64 * 4], gl_sky[64 * 64 * 4];
    const u8* vk_fb = rmj_rhi_get_framebuffer_rgba8(vk_rhi, NULL, NULL);
    const u8* gl_fb = rmj_rhi_get_framebuffer_rgba8(gl_rhi, NULL, NULL);
    TEST_ASSERT(vk_fb != NULL && gl_fb != NULL);
    memcpy(vk_sky, vk_fb, sizeof(vk_sky));
    memcpy(gl_sky, gl_fb, sizeof(gl_sky));
    double sky_diff = 0.0;
    u32 sky_nonflat = 0;
    for (u32 p = 0; p < 64U * 64U; ++p) {
        sky_diff += (abs((int)vk_sky[p * 4 + 0] - (int)gl_sky[p * 4 + 0]) +
                     abs((int)vk_sky[p * 4 + 1] - (int)gl_sky[p * 4 + 1]) +
                     abs((int)vk_sky[p * 4 + 2] - (int)gl_sky[p * 4 + 2])) / 3.0;
        if (vk_sky[p * 4 + 2] > vk_sky[p * 4 + 0] + 15) sky_nonflat++;
    }
    sky_diff /= (64.0 * 64.0);
    printf("  [INFO] GPU Sky+Tonemap Vulkan vs OpenGL mean diff: %.3f / 255 (sky_px=%u)\n", sky_diff, sky_nonflat);
    TEST_ASSERT(sky_nonflat > 300U);
    TEST_ASSERT(sky_diff < 1.0);

    /* GPU Compute Path Tracer progressive samples + VK vs GL parity */
    rmj_rhi_set_mode(vk_rhi, RMJ_RENDER_PATHTRACE);
    rmj_rhi_set_mode(gl_rhi, RMJ_RENDER_PATHTRACE);
    for (u32 s = 0; s < 4U; ++s) {
        sc.scene_dirty = (s == 0U);
        TEST_ASSERT(rmj_rhi_render_frame(vk_rhi, &sc));
        TEST_ASSERT(rmj_rhi_render_frame(gl_rhi, &sc));
    }
    TEST_ASSERT(rmj_rhi_get_pt_samples(vk_rhi) == 4U);
    TEST_ASSERT(rmj_rhi_get_pt_samples(gl_rhi) == 4U);
    u8 vk_pt[64 * 64 * 4], gl_pt[64 * 64 * 4];
    memcpy(vk_pt, rmj_rhi_get_framebuffer_rgba8(vk_rhi, NULL, NULL), sizeof(vk_pt));
    memcpy(gl_pt, rmj_rhi_get_framebuffer_rgba8(gl_rhi, NULL, NULL), sizeof(gl_pt));
    double pt_diff = 0.0;
    for (u32 p = 0; p < 64U * 64U; ++p) {
        pt_diff += (abs((int)vk_pt[p * 4 + 0] - (int)gl_pt[p * 4 + 0]) +
                    abs((int)vk_pt[p * 4 + 1] - (int)gl_pt[p * 4 + 1]) +
                    abs((int)vk_pt[p * 4 + 2] - (int)gl_pt[p * 4 + 2])) / 3.0;
    }
    pt_diff /= (64.0 * 64.0);
    printf("  [INFO] GPU Compute Particles max_diff=%.6f | PathTracer VK vs GL mean diff: %.3f / 255\n",
           max_p_diff, pt_diff);
    TEST_ASSERT(pt_diff < 1.0);

    rmj_rhi_destroy(vk_rhi);
    rmj_rhi_destroy(gl_rhi);
    return 0;
}

static int test_phase1_math_and_rlang(void) {
    /* 1. Dual3 Exact Autodiff Gradients vs Central Finite Differences */
    const f32 px = 1.73f, py = -0.84f, pz = 0.52f;
    rmj_dual3 dx = rmj_d3_var_x(px);
    rmj_dual3 dy = rmj_d3_var_y(py);
    rmj_dual3 dz = rmj_d3_var_z(pz);
    rmj_dual3 sph = rmj_sdf_sphere_d(dx, dy, dz, rmj_v3(0.2f, -0.1f, 0.3f), 0.75f);
    rmj_dual3 bx  = rmj_sdf_box_d(dx, dy, dz, rmj_v3(1.1f, 0.9f, 0.6f));
    rmj_dual3 su  = rmj_sdf_smooth_union_d(sph, bx, 0.25f);
    rmj_vec3  grd = rmj_d3_grad(su);
    TEST_ASSERT(rmj_v3_len(grd) > 0.5f && rmj_v3_len(grd) < 1.5f);

    rmj_dual3 fn_d = rmj_d3_mul(rmj_noise_ridge2_d(dx, dy, 4U), rmj_d3_smoothstep(0.1f, 0.9f, rmj_noise_fbm2_d(dx, dy, 3U)));
    const f32 eps = 1e-3f;
    f32 f_xp = rmj_noise_ridge2(px + eps, py, 4U) * rmj_d3_smoothstep(0.1f, 0.9f, rmj_d3_const(rmj_noise_fbm2(px + eps, py, 3U))).val;
    f32 f_xm = rmj_noise_ridge2(px - eps, py, 4U) * rmj_d3_smoothstep(0.1f, 0.9f, rmj_d3_const(rmj_noise_fbm2(px - eps, py, 3U))).val;
    f32 fd_x = (f_xp - f_xm) / (2.0f * eps);
    TEST_ASSERT(fabsf(fn_d.dx - fd_x) < 1e-2f);

    /* 2. Dual Quaternion Volume-Preserving Skinning + Antipodal Shortest Path */
    rmj_quat q0 = rmj_quat_from_axis_angle(rmj_v3(0.0f, 1.0f, 0.0f), 0.5f);
    rmj_quat q1 = rmj_quat_from_axis_angle(rmj_v3(0.0f, 1.0f, 0.0f), 1.0f);
    q1 = (rmj_quat){ -q1.x, -q1.y, -q1.z, -q1.w }; /* flip hemisphere cleanly */
    rmj_dquat dqs[4] = {
        rmj_dquat_from_rt(q0, rmj_v3(1.0f, 2.0f, 0.0f)),
        rmj_dquat_from_rt(q1, rmj_v3(1.0f, 2.0f, 0.0f)),
        rmj_dquat_identity(), rmj_dquat_identity()
    };
    f32 w[4] = { 0.5f, 0.5f, 0.0f, 0.0f };
    rmj_dquat blended = rmj_dquat_blend4(dqs, w);
    rmj_vec3 p_dq = rmj_dquat_transform_point(blended, rmj_v3(1.0f, 0.0f, 0.0f));
    rmj_vec3 p_rot = rmj_v3_sub(p_dq, rmj_v3(1.0f, 2.0f, 0.0f));
    TEST_ASSERT(fabsf(rmj_v3_len(p_rot) - 1.0f) < 1e-5f); /* zero volume collapse */

    /* 3. Catmull-Rom Spline + Garland-Heckbert QEM Optimal Vertex Solver */
    rmj_vec3 sp = rmj_catmull_rom_eval(rmj_v3(-1, 0, 0), rmj_v3(0, 0, 0), rmj_v3(2, 1, 0), rmj_v3(3, 1, 0), 0.0f);
    TEST_ASSERT(rmj_v3_len(rmj_v3_sub(sp, rmj_v3(0, 0, 0))) < 1e-5f);

    rmj_qem_sym4 q = rmj_qem_from_plane(1.0, 0.0, 0.0, -2.0);
    q = rmj_qem_add(q, rmj_qem_from_plane(0.0, 1.0, 0.0, -3.0));
    q = rmj_qem_add(q, rmj_qem_from_plane(0.0, 0.0, 1.0, -4.0));
    rmj_vec3 qopt = rmj_qem_solve_optimal(q, rmj_v3(0, 0, 0), rmj_v3(4, 5, 6));
    TEST_ASSERT(rmj_qem_eval(q, qopt) < 1e-8);
    TEST_ASSERT(rmj_v3_len(rmj_v3_sub(qopt, rmj_v3(2.0f, 3.0f, 4.0f))) < 1e-4f);

    /* 4. RamanujDSL Compiler + @param Reflection + Register VM vs C Parity + Loops + GLSL 430 */
    const char* src =
        "@param(min=10.0, max=250.0, group=\"Mountain\") let peak_height: f32 = 92.0;\n"
        "@param(min=0.001, max=0.025, group=\"Mountain\") let freq: f32 = 0.0055;\n"
        "@param(min=1, max=8, group=\"Detail\") let octaves: i32 = 5;\n"
        "@param(min=0.0, max=40.0, group=\"Basin\") let sea_floor: f32 = 8.0;\n"
        "fn terrace_shape(h: dual3, step_h: f32) -> dual3 {\n"
        "    let k: dual3 = smoothstep_d(0.25, 0.85, h);\n"
        "    return h * 0.72 + k * (step_h * 0.28);\n"
        "}\n"
        "kernel terrain_height(p: vec2) -> dual3 {\n"
        "    let x: dual3 = dual_x(p.x) * freq;\n"
        "    let y: dual3 = dual_y(p.y) * freq;\n"
        "    let ridge: dual3 = ridge_fbm2_d(x, y, octaves);\n"
        "    let mask: dual3 = smoothstep_d(0.18, 0.82, fbm2_d(x * 0.45, y * 0.45, 3));\n"
        "    let combined: dual3 = terrace_shape(ridge * mask, 1.0);\n"
        "    return combined * peak_height - sea_floor;\n"
        "}\n"
        "kernel sum_loop(n: i32) -> i32 {\n"
        "    let acc: i32 = 0;\n"
        "    for (let i: i32 = 1; i <= n; i += 1) {\n"
        "        if (i == 6) { break; }\n"
        "        acc += i;\n"
        "    }\n"
        "    return acc;\n"
        "}\n";

    rmj_lang_diag diags[8];
    u32 dcnt = 0U;
    rmj_lang_program* prog = rmj_lang_compile(src, "test_terrain.rmjlang", diags, 8U, &dcnt);
    TEST_ASSERT(prog != NULL && dcnt == 0U);
    TEST_ASSERT(rmj_lang_program_param_count(prog) == 4U);
    TEST_ASSERT(strcmp(rmj_lang_program_get_param(prog, 0U)->name, "peak_height") == 0);
    TEST_ASSERT(strcmp(rmj_lang_program_get_param(prog, 2U)->group, "Detail") == 0);
    TEST_ASSERT(rmj_lang_program_get_param(prog, 2U)->default_i32 == 5);

    /* VM execution parity vs C math_ext on sample (42.5, 18.0) */
    rmj_lang_val args[1] = { rmj_lang_vec2(42.5f, 18.0f) };
    rmj_lang_val ret;
    TEST_ASSERT(rmj_lang_vm_eval_kernel(prog, "terrain_height", args, 1U, NULL, &ret));
    TEST_ASSERT(ret.type == RMJ_LANG_DUAL3);

    rmj_dual3 cx = rmj_d3_mul(rmj_d3_var_x(42.5f), rmj_d3_const(0.0055f));
    rmj_dual3 cy = rmj_d3_mul(rmj_d3_var_y(18.0f), rmj_d3_const(0.0055f));
    rmj_dual3 cridge = rmj_noise_ridge2_d(cx, cy, 5U);
    rmj_dual3 cmask  = rmj_d3_smoothstep(0.18f, 0.82f, rmj_noise_fbm2_d(rmj_d3_mul(cx, rmj_d3_const(0.45f)), rmj_d3_mul(cy, rmj_d3_const(0.45f)), 3U));
    rmj_dual3 ch     = rmj_d3_mul(cridge, cmask);
    rmj_dual3 ck     = rmj_d3_smoothstep(0.25f, 0.85f, ch);
    rmj_dual3 ccomb  = rmj_d3_add(rmj_d3_mul(ch, rmj_d3_const(0.72f)), rmj_d3_mul(ck, rmj_d3_const(0.28f)));
    rmj_dual3 cref   = rmj_d3_sub(rmj_d3_mul(ccomb, rmj_d3_const(92.0f)), rmj_d3_const(8.0f));
    TEST_ASSERT(fabsf(ret.f[0] - cref.val) < 1e-5f);
    TEST_ASSERT(fabsf(ret.f[1] - cref.dx)  < 1e-5f);
    TEST_ASSERT(fabsf(ret.f[2] - cref.dy)  < 1e-5f);

    /* Loop + if + break control flow verification */
    rmj_lang_val larg[1] = { rmj_lang_i32(10) };
    rmj_lang_val lret;
    TEST_ASSERT(rmj_lang_vm_eval_kernel(prog, "sum_loop", larg, 1U, NULL, &lret));
    TEST_ASSERT(lret.i[0] == 15); /* 1+2+3+4+5 = 15 */

    /* Disasm & GLSL 430 Compute emission verification */
    char disasm_buf[8192];
    char glsl_buf[16384];
    TEST_ASSERT(rmj_lang_program_disasm(prog, disasm_buf, sizeof(disasm_buf)));
    TEST_ASSERT(strstr(disasm_buf, "kernel terrain_height") != NULL);
    TEST_ASSERT(rmj_lang_emit_glsl430(prog, "terrain_height", glsl_buf, sizeof(glsl_buf)));
    TEST_ASSERT(strstr(glsl_buf, "#version 430 core") != NULL);
    TEST_ASSERT(strstr(glsl_buf, "uniform float u_peak_height;") != NULL);
    TEST_ASSERT(strstr(glsl_buf, "vec4 fn_terrain_height(vec2 l_p)") != NULL);

    rmj_lang_program_destroy(prog);

    /* Malformed script recovery & zero-leak verification */
    const char* bad_src =
        "kernel broken(p: vec2) -> f32 {\n"
        "    let x: i32 = 1.5;\n"
        "    return unknown_sym;\n"
        "}\n";
    dcnt = 0U;
    rmj_lang_program* bad_prog = rmj_lang_compile(bad_src, "bad.rmjlang", diags, 8U, &dcnt);
    TEST_ASSERT(bad_prog == NULL && dcnt >= 2U);
    TEST_ASSERT(diags[0].is_error && diags[0].line == 2U);
    rmj_alloc_stats ast = rmj_alloc_get_stats();
    TEST_ASSERT(ast.by_tag[RMJ_MEM_SCRIPT].live_bytes == 0U);
    return 0;
}

static int test_phase2_terrain_erosion_sdf_clipmap(void) {
    /* 1. .rmjlang heightfield synthesis */
    const char* terr_src =
        "@param(min=4.0, max=40.0) let amp: f32 = 14.0;\n"
        "kernel terr(p: vec2) -> dual3 {\n"
        "    let x: dual3 = dual_x(p.x) * 0.08;\n"
        "    let y: dual3 = dual_y(p.y) * 0.08;\n"
        "    let r: dual3 = ridge_fbm2_d(x, y, 4);\n"
        "    return r * amp;\n"
        "}\n";
    rmj_lang_diag diags[8];
    u32 dcnt = 0U;
    rmj_lang_program* tprog = rmj_lang_compile(terr_src, "terr.rmjlang", diags, 8U, &dcnt);
    TEST_ASSERT(tprog != NULL && dcnt == 0U);

    rmj_map* map_vk = rmj_map_create("Phase2Terr");
    TEST_ASSERT(map_vk != NULL);
    TEST_ASSERT(rmj_map_init_terrain(map_vk, 48U, 48U, 1.0f, rmj_v3(-24.0f, 0.0f, -24.0f)));
    TEST_ASSERT(rmj_terrain_eval_lang(map_vk, tprog, "terr", NULL));
    TEST_ASSERT(map_vk->terrain_vert_count == 48U * 48U);
    TEST_ASSERT(map_vk->terrain_index_count == 47U * 47U * 6U);

    f32 min_h = 1e9f, max_h = -1e9f;
    for (u32 i = 0; i < 48U * 48U; ++i) {
        f32 h = map_vk->terrain.heights[i];
        TEST_ASSERT(isfinite(h));
        if (h < min_h) min_h = h;
        if (h > max_h) max_h = h;
    }
    TEST_ASSERT(max_h - min_h > 2.0f);

    rmj_map* map_gl  = rmj_map_clone(map_vk);
    rmj_map* map_cpu = rmj_map_clone(map_vk);
    rmj_map* map_th_vk  = rmj_map_clone(map_vk);
    rmj_map* map_th_gl  = rmj_map_clone(map_vk);
    TEST_ASSERT(map_gl && map_cpu && map_th_vk && map_th_gl);

    /* 2. Hydraulic & Thermal GPU Compute Erosion Parity (Vulkan vs OpenGL vs CPU) */
    rmj_rhi_desc rdesc = {
        .backend = RMJ_BACKEND_VULKAN,
        .mode = RMJ_RENDER_RASTER,
        .width = 64U,
        .height = 64U,
        .enable_validation = true,
        .tonemap = RMJ_TONEMAP_ACES_FILMIC,
        .exposure = 1.0f
    };
    rmj_rhi* rhi_vk = rmj_rhi_create(&rdesc);
    rdesc.backend = RMJ_BACKEND_OPENGL;
    rmj_rhi* rhi_gl = rmj_rhi_create(&rdesc);
    TEST_ASSERT(rhi_vk != NULL && rhi_gl != NULL);

    rmj_terrain_erode_params hydro = {
        .mode = RMJ_TERRAIN_ERODE_HYDRAULIC,
        .iterations = 16U,
        .rain_strength = 0.40f,
        .talus_tan = 0.65f,
        .rate = 0.45f,
        .sediment_cap = 0.85f,
        .force_cpu = false
    };
    TEST_ASSERT(rmj_terrain_erode(map_vk, rhi_vk, &hydro));
    TEST_ASSERT(rmj_terrain_erode(map_gl, rhi_gl, &hydro));
    hydro.force_cpu = true;
    TEST_ASSERT(rmj_terrain_erode(map_cpu, NULL, &hydro));

    f32 max_hy_vk_gl = 0.0f, max_hy_gpu_cpu = 0.0f;
    for (u32 i = 0; i < 48U * 48U; ++i) {
        f32 d1 = fabsf(map_vk->terrain.heights[i] - map_gl->terrain.heights[i]);
        f32 d2 = fabsf(map_vk->terrain.heights[i] - map_cpu->terrain.heights[i]);
        if (d1 > max_hy_vk_gl) max_hy_vk_gl = d1;
        if (d2 > max_hy_gpu_cpu) max_hy_gpu_cpu = d2;
    }
    TEST_ASSERT(max_hy_vk_gl < 1e-4f);
    TEST_ASSERT(max_hy_gpu_cpu < 1e-4f);

    /* Thermal talus mass conservation + VK/GL parity */
    double mass_before = 0.0, mass_after = 0.0;
    for (u32 i = 0; i < 48U * 48U; ++i) mass_before += map_th_vk->terrain.heights[i];
    rmj_terrain_erode_params therm = {
        .mode = RMJ_TERRAIN_ERODE_THERMAL,
        .iterations = 16U,
        .rain_strength = 0.30f,
        .talus_tan = 0.35f,
        .rate = 0.45f,
        .sediment_cap = 0.80f,
        .force_cpu = false
    };
    TEST_ASSERT(rmj_terrain_erode(map_th_vk, rhi_vk, &therm));
    TEST_ASSERT(rmj_terrain_erode(map_th_gl, rhi_gl, &therm));
    f32 max_th_diff = 0.0f;
    for (u32 i = 0; i < 48U * 48U; ++i) {
        f32 d = fabsf(map_th_vk->terrain.heights[i] - map_th_gl->terrain.heights[i]);
        if (d > max_th_diff) max_th_diff = d;
        mass_after += map_th_vk->terrain.heights[i];
    }
    TEST_ASSERT(max_th_diff < 1e-4f);
    TEST_ASSERT(fabs(mass_after - mass_before) < 0.25);

    /* 3. Catmull-Rom Spline Road Carving */
    rmj_vec3 road[4] = {
        rmj_v3(-18.0f, 3.25f, -10.0f),
        rmj_v3(-6.0f,  3.25f,  4.0f),
        rmj_v3( 6.0f,  3.25f, -4.0f),
        rmj_v3( 18.0f, 3.25f,  10.0f)
    };
    TEST_ASSERT(rmj_terrain_carve_spline(map_vk, road, 4U, 4.0f, 6.0f, 0.0f));
    rmj_vec3 mid_road = rmj_catmull_rom_eval(road[0], road[1], road[2], road[3], 0.5f);
    f32 road_h = rmj_map_sample_terrain_height(map_vk, mid_road.x, mid_road.z);
    TEST_ASSERT(fabsf(road_h - 3.25f) < 0.15f);

    /* 4. 3D SDF Cave/Overhang Surface Nets Mesher */
    const char* sdf_src =
        "kernel arch_sdf(x: f32, y: f32, z: f32) -> dual3 {\n"
        "    let dx: dual3 = dual_x(x);\n"
        "    let dy: dual3 = dual_y(y);\n"
        "    let dz: dual3 = dual_z(z);\n"
        "    let outer: dual3 = sdf_sphere_d(dx, dy, dz, vec3(0.0, 0.0, 0.0), 3.2);\n"
        "    let boss: dual3  = sdf_sphere_d(dx, dy, dz, vec3(2.2, 1.0, 0.0), 1.8);\n"
        "    return sdf_smooth_union_d(outer, boss, 0.65);\n"
        "}\n";
    dcnt = 0U;
    rmj_lang_program* sprog = rmj_lang_compile(sdf_src, "sdf.rmjlang", diags, 8U, &dcnt);
    TEST_ASSERT(sprog != NULL && dcnt == 0U);
    rmj_mesh_asset sdf_mesh = {0};
    rmj_aabb sbox = { rmj_v3(-5.0f, -5.0f, -5.0f), rmj_v3(5.0f, 5.0f, 5.0f) };
    TEST_ASSERT(rmj_terrain_build_sdf_mesh(sprog, "arch_sdf", NULL, sbox, 20U, 20U, 20U, &sdf_mesh));
    TEST_ASSERT(sdf_mesh.vertex_count > 100U && sdf_mesh.index_count > 300U);
    /* Verify outward triangle winding aligns with analytical vertex normals */
    u32 aligned = 0U;
    u32 tri_cnt = sdf_mesh.index_count / 3U;
    for (u32 t = 0; t < tri_cnt; ++t) {
        u32 i0 = sdf_mesh.indices[t * 3U + 0U];
        u32 i1 = sdf_mesh.indices[t * 3U + 1U];
        u32 i2 = sdf_mesh.indices[t * 3U + 2U];
        rmj_vec3 e1 = rmj_v3_sub(sdf_mesh.vertices[i1].pos, sdf_mesh.vertices[i0].pos);
        rmj_vec3 e2 = rmj_v3_sub(sdf_mesh.vertices[i2].pos, sdf_mesh.vertices[i0].pos);
        rmj_vec3 fn = rmj_v3_cross(e1, e2);
        if (rmj_v3_dot(fn, sdf_mesh.vertices[i0].normal) > 0.0f) aligned++;
    }
    TEST_ASSERT(aligned * 100U >= tri_cnt * 95U);

    /* 5. CDLOD Clipmap Multi-Ring Mesh */
    rmj_mesh_asset clip_mesh = {0};
    TEST_ASSERT(rmj_terrain_build_clipmap_mesh(&map_vk->terrain, rmj_v3(2.5f, 0.0f, -1.5f),
                                               16U, 4U, 1.0f, &clip_mesh));
    TEST_ASSERT(clip_mesh.vertex_count == 4U * 17U * 17U);
    TEST_ASSERT(clip_mesh.index_count > 0U);
    TEST_ASSERT(clip_mesh.bounds.max.x - clip_mesh.bounds.min.x >= 60.0f);

    /* 6. Geometry Inspection Debug Modes (Clay/Normals/Slope/Curvature) VK vs GL parity */
    rmj_material terr_mat = {
        .albedo = {0.45f, 0.55f, 0.40f},
        .roughness = 0.75f,
        .metallic = 0.0f,
        .uv_scale = {1.0f, 1.0f}
    };
    rmj_render_mesh rmesh = {
        .vertices = map_vk->terrain_verts,
        .vertex_count = map_vk->terrain_vert_count,
        .indices = map_vk->terrain_indices,
        .index_count = map_vk->terrain_index_count
    };
    rmj_render_instance inst = {
        .mesh_id = 0U,
        .material_id = 0U,
        .transform = rmj_mat4_identity(),
        .tint = rmj_v4(1, 1, 1, 1)
    };
    rmj_vec3 cam_p = rmj_v3(0.0f, 22.0f, 24.0f);
    rmj_vec3 cam_t = rmj_v3(0.0f, 2.0f, 0.0f);
    rmj_render_scene sc = {
        .view = rmj_mat4_look_at(cam_p, cam_t, rmj_v3(0, 1, 0)),
        .proj = rmj_mat4_perspective(1.0471975f, 1.0f, 0.2f, 200.0f),
        .meshes = &rmesh,
        .mesh_count = 1U,
        .instances = &inst,
        .instance_count = 1U,
        .materials = &terr_mat,
        .material_count = 1U,
        .scene_dirty = true
    };
    sc.camera.pos = cam_p;
    sc.camera.forward = rmj_v3_norm(rmj_v3_sub(cam_t, cam_p));
    sc.camera.right = rmj_v3(1, 0, 0);
    sc.camera.up = rmj_v3(0, 1, 0);
    sc.camera.fov_y_rad = 1.0471975f;
    sc.camera.aspect = 1.0f;

    const rmj_geo_debug_mode gmodes[4] = {
        RMJ_GEO_VIEW_CLAY, RMJ_GEO_VIEW_NORMALS, RMJ_GEO_VIEW_SLOPE, RMJ_GEO_VIEW_CURVATURE
    };
    f32 max_gmode_diff = 0.0f;
    for (u32 m = 0; m < 4U; ++m) {
        rmj_rhi_set_geo_debug_mode(rhi_vk, gmodes[m]);
        rmj_rhi_set_geo_debug_mode(rhi_gl, gmodes[m]);
        TEST_ASSERT(rmj_rhi_render_frame(rhi_vk, &sc));
        TEST_ASSERT(rmj_rhi_render_frame(rhi_gl, &sc));
        u32 vw = 0, vh = 0, gw = 0, gh = 0;
        const u8* vp = rmj_rhi_get_framebuffer_rgba8(rhi_vk, &vw, &vh);
        const u8* gp = rmj_rhi_get_framebuffer_rgba8(rhi_gl, &gw, &gh);
        TEST_ASSERT(vp && gp && vw == 64U && gw == 64U);
        f64 sum_diff = 0.0;
        for (u32 i = 0; i < 64U * 64U; ++i) {
            sum_diff += fabs((f64)vp[i * 4U + 0U] - (f64)gp[i * 4U + 0U]);
            sum_diff += fabs((f64)vp[i * 4U + 1U] - (f64)gp[i * 4U + 1U]);
            sum_diff += fabs((f64)vp[i * 4U + 2U] - (f64)gp[i * 4U + 2U]);
        }
        f32 mean_diff = (f32)(sum_diff / (64.0 * 64.0 * 3.0));
        if (mean_diff > max_gmode_diff) max_gmode_diff = mean_diff;
        TEST_ASSERT(mean_diff < 1.5f);
    }

    printf("  [INFO] Phase2 Erode VKvsGL=%g GPUvsCPU=%g | SDF=%uv/%ut | Clipmap=%uv | GeoView max_mean_diff=%.3f/255\n",
           max_hy_vk_gl, max_hy_gpu_cpu, sdf_mesh.vertex_count, tri_cnt,
           clip_mesh.vertex_count, max_gmode_diff);

    rmj_mesh_asset_free(&clip_mesh);
    rmj_mesh_asset_free(&sdf_mesh);
    rmj_rhi_destroy(rhi_vk);
    rmj_rhi_destroy(rhi_gl);
    rmj_map_destroy(map_th_gl);
    rmj_map_destroy(map_th_vk);
    rmj_map_destroy(map_cpu);
    rmj_map_destroy(map_gl);
    rmj_map_destroy(map_vk);
    rmj_lang_program_destroy(sprog);
    rmj_lang_program_destroy(tprog);
    return 0;
}

int main(void) {
    rmj_log_set_level(RMJ_LOG_INFO);
    printf("=== Ramanuj Engine C11 Test Suite ===\n");

    TEST_ASSERT(test_core_math_and_arena() == 0);
    printf("[PASS] Core math & arena\n");

    TEST_ASSERT(test_physics_fidelity() == 0);
    printf("[PASS] High-fidelity physics (boxes, joints, raycast)\n");

    TEST_ASSERT(test_bvh_and_pathtracer() == 0);
    printf("[PASS] SAH BVH & Monte Carlo path tracer\n");

    TEST_ASSERT(test_map_roundtrip() == 0);
    printf("[PASS] Map .rmjmap binary save/load roundtrip\n");

    TEST_ASSERT(test_multilayer_npc() == 0);
    printf("[PASS] Multi-layer NPC (LOD0-2, perception, ragdoll joints)\n");

    TEST_ASSERT(test_engine_headless_vulkan_and_opengl() == 0);
    printf("[PASS] Engine headless Vulkan & OpenGL backends\n");

    TEST_ASSERT(test_rhi_v2_conformance() == 0);
    printf("[PASS] RHI v2 handle lifecycle & Vulkan/OpenGL conformance\n");

    TEST_ASSERT(test_alloc_profiler_and_shader_hot_reload() == 0);
    printf("[PASS] Tagged allocator, frame profiler & inotify shader hot-reload\n");

    TEST_ASSERT(test_y2_h1_hdr_csm_culling_pbr() == 0);
    printf("[PASS] Year 2 H1: HDR ACES, CSM shadows, Frustum/Hi-Z culling & Clustered PBR\n");

    TEST_ASSERT(test_point_light_shadows_and_cofactor_normals() == 0);
    printf("[PASS] Per-point-light 6-face shadows & cofactor normal parity\n");

    TEST_ASSERT(test_textures_and_map_v2_security() == 0);
    printf("[PASS] Procedural PBR textures, PNG/TGA/PPM decode, .rmjmap v2 & world parity\n");

    TEST_ASSERT(test_y2_h2_mesh_import_and_skinning() == 0);
    printf("[PASS] Year 2 H2: OBJ/GLB import, LOD decimation, MSH1 & 7-bone GPU/RT skinning\n");

    TEST_ASSERT(test_gpu_compute_acceleration() == 0);
    printf("[PASS] GPU Compute Particles, GPU Sky/Tonemap & GPU Compute SAH-BVH PathTracer\n");

    TEST_ASSERT(test_phase1_math_and_rlang() == 0);
    printf("[PASS] Phase 1: Math Kernel (Dual3/DQS/QEM) & RamanujDSL Compiler/VM/GLSL\n");

    TEST_ASSERT(test_phase2_terrain_erosion_sdf_clipmap() == 0);
    printf("[PASS] Phase 2: GPU Erosion, Catmull-Rom Carve, 3D SDF SurfaceNets, Clipmap & GeoView\n");

    printf("All tests passed!\n");
    return 0;
}
