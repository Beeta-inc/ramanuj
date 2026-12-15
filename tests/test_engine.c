#include "ramanuj/engine.h"
#include "ramanuj/core/arena.h"
#include "ramanuj/core/log.h"
#include "ramanuj/render/bvh.h"
#include "ramanuj/render/spirv_embed.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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

    printf("All tests passed!\n");
    return 0;
}
