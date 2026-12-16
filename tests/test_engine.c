#include "ramanuj/engine.h"
#include "ramanuj/core/alloc.h"
#include "ramanuj/core/profiler.h"
#include "ramanuj/core/arena.h"
#include "ramanuj/core/log.h"
#include "ramanuj/render/bvh.h"
#include "ramanuj/render/spirv_embed.h"
#include "ramanuj/render/shader_watch.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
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
        {{-0.75f, -0.75f, 0.0f}, {0, 0, 1}, {0, 0}, {1, 1, 1, 1}},
        {{ 0.75f, -0.75f, 0.0f}, {0, 0, 1}, {1, 0}, {1, 1, 1, 1}},
        {{ 0.75f,  0.75f, 0.0f}, {0, 0, 1}, {1, 1}, {1, 1, 1, 1}},
        {{-0.75f,  0.75f, 0.0f}, {0, 0, 1}, {0, 1}, {1, 1, 1, 1}}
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
        {{-0.75f, -0.75f, 0.0f}, {0, 0, 1}, {0, 0}, {1, 1, 1, 1}},
        {{ 0.75f, -0.75f, 0.0f}, {0, 0, 1}, {1, 0}, {1, 1, 1, 1}},
        {{ 0.75f,  0.75f, 0.0f}, {0, 0, 1}, {1, 1}, {1, 1, 1, 1}},
        {{-0.75f,  0.75f, 0.0f}, {0, 0, 1}, {0, 1}, {1, 1, 1, 1}}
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
        {{-4.0f, 0.0f,  4.0f}, {0, 1, 0}, {0, 0}, {1, 1, 1, 1}},
        {{ 4.0f, 0.0f,  4.0f}, {0, 1, 0}, {2, 0}, {1, 1, 1, 1}},
        {{ 4.0f, 0.0f, -4.0f}, {0, 1, 0}, {2, 2}, {1, 1, 1, 1}},
        {{-4.0f, 0.0f, -4.0f}, {0, 1, 0}, {0, 2}, {1, 1, 1, 1}}
    };
    static const rmj_vertex roof_v[4] = {
        {{-1.2f, 2.2f,  1.2f}, {0, 1, 0}, {0, 0}, {1, 1, 1, 1}},
        {{ 1.2f, 2.2f,  1.2f}, {0, 1, 0}, {1, 0}, {1, 1, 1, 1}},
        {{ 1.2f, 2.2f, -1.2f}, {0, 1, 0}, {1, 1}, {1, 1, 1, 1}},
        {{-1.2f, 2.2f, -1.2f}, {0, 1, 0}, {0, 1}, {1, 1, 1, 1}}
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

    printf("All tests passed!\n");
    return 0;
}
