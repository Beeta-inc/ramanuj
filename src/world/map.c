#include "ramanuj/world/map.h"
#include "ramanuj/core/alloc.h"
#include "ramanuj/core/log.h"

#include <stdio.h>
#include <string.h>

/* Built-in procedural primitive mesh storage */
static rmj_vertex g_cube_verts[24];
static u32 g_cube_indices[36];
static rmj_vertex g_plane_verts[4];
static u32 g_plane_indices[6];
static rmj_vertex g_sphere_verts[20 * 12];
static u32 g_sphere_indices[19 * 11 * 6];
static rmj_vertex g_capsule_verts[16 * 12];
static u32 g_capsule_indices[15 * 11 * 6];
static bool g_primitives_built = false;

static void build_primitives(void) {
    if (g_primitives_built) return;
    g_primitives_built = true;

    /* 1. Unit Cube (-0.5..0.5) */
    static const rmj_vec3 normals[6] = {
        { 0,  0,  1}, { 0,  0, -1},
        { 1,  0,  0}, {-1,  0,  0},
        { 0,  1,  0}, { 0, -1,  0}
    };
    static const rmj_vec3 tangents[6] = {
        { 1,  0,  0}, {-1,  0,  0},
        { 0,  0, -1}, { 0,  0,  1},
        { 1,  0,  0}, { 1,  0,  0}
    };
    static const rmj_vec3 bitangents[6] = {
        { 0,  1,  0}, { 0,  1,  0},
        { 0,  1,  0}, { 0,  1,  0},
        { 0,  0, -1}, { 0,  0,  1}
    };

    for (u32 f = 0; f < 6; ++f) {
        rmj_vec3 n = normals[f];
        rmj_vec3 t = tangents[f];
        rmj_vec3 b = bitangents[f];
        rmj_vec3 c = rmj_v3_scale(n, 0.5f);
        rmj_vec3 corners[4] = {
            rmj_v3_add(c, rmj_v3_add(rmj_v3_scale(t, -0.5f), rmj_v3_scale(b, -0.5f))),
            rmj_v3_add(c, rmj_v3_add(rmj_v3_scale(t,  0.5f), rmj_v3_scale(b, -0.5f))),
            rmj_v3_add(c, rmj_v3_add(rmj_v3_scale(t,  0.5f), rmj_v3_scale(b,  0.5f))),
            rmj_v3_add(c, rmj_v3_add(rmj_v3_scale(t, -0.5f), rmj_v3_scale(b,  0.5f)))
        };
        rmj_vec2 uvs[4] = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
        for (u32 k = 0; k < 4; ++k) {
            g_cube_verts[f * 4 + k] = (rmj_vertex){corners[k], n, uvs[k], rmj_v4(1, 1, 1, 1)};
        }
        u32 base = f * 4;
        g_cube_indices[f * 6 + 0] = base + 0;
        g_cube_indices[f * 6 + 1] = base + 1;
        g_cube_indices[f * 6 + 2] = base + 2;
        g_cube_indices[f * 6 + 3] = base + 0;
        g_cube_indices[f * 6 + 4] = base + 2;
        g_cube_indices[f * 6 + 5] = base + 3;
    }

    /* 2. Unit Plane (XZ, -0.5..0.5) */
    g_plane_verts[0] = (rmj_vertex){{-0.5f, 0,  0.5f}, {0, 1, 0}, {0, 0}, {1, 1, 1, 1}};
    g_plane_verts[1] = (rmj_vertex){{ 0.5f, 0,  0.5f}, {0, 1, 0}, {1, 0}, {1, 1, 1, 1}};
    g_plane_verts[2] = (rmj_vertex){{ 0.5f, 0, -0.5f}, {0, 1, 0}, {1, 1}, {1, 1, 1, 1}};
    g_plane_verts[3] = (rmj_vertex){{-0.5f, 0, -0.5f}, {0, 1, 0}, {0, 1}, {1, 1, 1, 1}};
    g_plane_indices[0] = 0; g_plane_indices[1] = 1; g_plane_indices[2] = 2;
    g_plane_indices[3] = 0; g_plane_indices[4] = 2; g_plane_indices[5] = 3;

    /* 3. Unit Sphere (radius 0.5) */
    const u32 slices = 19, stacks = 11;
    for (u32 y = 0; y <= stacks; ++y) {
        f32 v = (f32)y / (f32)stacks;
        f32 phi = v * RMJ_PI;
        for (u32 x = 0; x <= slices; ++x) {
            f32 u = (f32)x / (f32)slices;
            f32 theta = u * 2.0f * RMJ_PI;
            rmj_vec3 n = {
                sinf(phi) * cosf(theta),
                cosf(phi),
                sinf(phi) * sinf(theta)
            };
            g_sphere_verts[y * (slices + 1) + x] = (rmj_vertex){
                rmj_v3_scale(n, 0.5f), n, {u, v}, {1, 1, 1, 1}
            };
        }
    }
    u32 si = 0;
    for (u32 y = 0; y < stacks; ++y) {
        for (u32 x = 0; x < slices; ++x) {
            u32 a = y * (slices + 1) + x;
            u32 b = a + slices + 1;
            g_sphere_indices[si++] = a;
            g_sphere_indices[si++] = a + 1;
            g_sphere_indices[si++] = b;
            g_sphere_indices[si++] = a + 1;
            g_sphere_indices[si++] = b + 1;
            g_sphere_indices[si++] = b;
        }
    }

    /* 4. Capsule (radius 0.25, total height ~1.0) */
    const u32 cslices = 15, cstacks = 11;
    for (u32 y = 0; y <= cstacks; ++y) {
        f32 v = (f32)y / (f32)cstacks;
        f32 phi = v * RMJ_PI;
        f32 y_off = (y <= cstacks / 2) ? 0.25f : -0.25f;
        for (u32 x = 0; x <= cslices; ++x) {
            f32 u = (f32)x / (f32)cslices;
            f32 theta = u * 2.0f * RMJ_PI;
            rmj_vec3 n = {
                sinf(phi) * cosf(theta),
                cosf(phi),
                sinf(phi) * sinf(theta)
            };
            rmj_vec3 p = {n.x * 0.25f, n.y * 0.25f + y_off, n.z * 0.25f};
            g_capsule_verts[y * (cslices + 1) + x] = (rmj_vertex){p, n, {u, v}, {1, 1, 1, 1}};
        }
    }
    u32 ci = 0;
    for (u32 y = 0; y < cstacks; ++y) {
        for (u32 x = 0; x < cslices; ++x) {
            u32 a = y * (cslices + 1) + x;
            u32 b = a + cslices + 1;
            g_capsule_indices[ci++] = a;
            g_capsule_indices[ci++] = a + 1;
            g_capsule_indices[ci++] = b;
            g_capsule_indices[ci++] = a + 1;
            g_capsule_indices[ci++] = b + 1;
            g_capsule_indices[ci++] = b;
        }
    }
}

static void attach_builtin_meshes(rmj_map* map) {
    build_primitives();
    map->builtin_meshes[RMJ_MESH_CUBE] = (rmj_render_mesh){g_cube_verts, 24, g_cube_indices, 36};
    map->builtin_meshes[RMJ_MESH_SPHERE] = (rmj_render_mesh){g_sphere_verts, 20 * 12, g_sphere_indices, 19 * 11 * 6};
    map->builtin_meshes[RMJ_MESH_CAPSULE] = (rmj_render_mesh){g_capsule_verts, 16 * 12, g_capsule_indices, 15 * 11 * 6};
    map->builtin_meshes[RMJ_MESH_PLANE] = (rmj_render_mesh){g_plane_verts, 4, g_plane_indices, 6};
    map->builtin_meshes[RMJ_MESH_TERRAIN] = (rmj_render_mesh){
        map->terrain_verts, map->terrain_vert_count,
        map->terrain_indices, map->terrain_index_count
    };
}

static void rebuild_terrain_mesh(rmj_map* map) {
    rmj_free(RMJ_MEM_WORLD, map->terrain_verts);
    rmj_free(RMJ_MEM_WORLD, map->terrain_indices);
    map->terrain_verts = NULL;
    map->terrain_indices = NULL;
    map->terrain_vert_count = 0;
    map->terrain_index_count = 0;

    u32 gx = map->terrain.grid_x;
    u32 gz = map->terrain.grid_z;
    if (gx < 2 || gz < 2 || !map->terrain.heights) return;

    u32 vc = gx * gz;
    u32 ic = (gx - 1) * (gz - 1) * 6;
    map->terrain_verts = (rmj_vertex*)rmj_calloc(RMJ_MEM_WORLD, vc, sizeof(rmj_vertex));
    map->terrain_indices = (u32*)rmj_calloc(RMJ_MEM_WORLD, ic, sizeof(u32));
    if (!map->terrain_verts || !map->terrain_indices) return;

    f32 cs = map->terrain.cell_size;
    rmj_vec3 org = map->terrain.origin;
    for (u32 z = 0; z < gz; ++z) {
        for (u32 x = 0; x < gx; ++x) {
            f32 h = map->terrain.heights[z * gx + x];
            f32 hl = map->terrain.heights[z * gx + (x > 0 ? x - 1 : x)];
            f32 hr = map->terrain.heights[z * gx + (x + 1 < gx ? x + 1 : x)];
            f32 hd = map->terrain.heights[(z > 0 ? z - 1 : z) * gx + x];
            f32 hu = map->terrain.heights[(z + 1 < gz ? z + 1 : z) * gx + x];
            rmj_vec3 n = rmj_v3_norm(rmj_v3(hl - hr, 2.0f * cs, hd - hu));
            map->terrain_verts[z * gx + x] = (rmj_vertex){
                {org.x + (f32)x * cs, org.y + h, org.z + (f32)z * cs},
                n,
                {(f32)x / (f32)(gx - 1), (f32)z / (f32)(gz - 1)},
                {0.42f, 0.48f, 0.40f, 1.0f}
            };
        }
    }

    u32 k = 0;
    for (u32 z = 0; z < gz - 1; ++z) {
        for (u32 x = 0; x < gx - 1; ++x) {
            u32 a = z * gx + x;
            u32 b = a + 1;
            u32 c = a + gx;
            u32 d = c + 1;
            map->terrain_indices[k++] = a;
            map->terrain_indices[k++] = c;
            map->terrain_indices[k++] = b;
            map->terrain_indices[k++] = b;
            map->terrain_indices[k++] = c;
            map->terrain_indices[k++] = d;
        }
    }
    map->terrain_vert_count = vc;
    map->terrain_index_count = ic;
    attach_builtin_meshes(map);
}

rmj_map* rmj_map_create(const char* name) {
    rmj_map* map = (rmj_map*)rmj_calloc(RMJ_MEM_WORLD, 1, sizeof(rmj_map));
    if (!map) return NULL;
    snprintf(map->name, sizeof(map->name), "%s", name ? name : "untitled_map");
    map->world_bounds = (rmj_aabb){{-100, -20, -100}, {100, 100, 100}};
    map->time_of_day_hours = 14.0f;

    map->material_capacity = 32;
    map->materials = (rmj_material*)rmj_calloc(RMJ_MEM_WORLD, map->material_capacity, sizeof(rmj_material));
    map->entity_capacity = 256;
    map->entities = (rmj_map_entity*)rmj_calloc(RMJ_MEM_WORLD, map->entity_capacity, sizeof(rmj_map_entity));
    map->light_capacity = 32;
    map->lights = (rmj_pt_light*)rmj_calloc(RMJ_MEM_WORLD, map->light_capacity, sizeof(rmj_pt_light));
    map->npc_spawn_capacity = 128;
    map->npc_spawns = (rmj_map_npc_spawn*)rmj_calloc(RMJ_MEM_WORLD, map->npc_spawn_capacity, sizeof(rmj_map_npc_spawn));

    attach_builtin_meshes(map);
    return map;
}

void rmj_map_destroy(rmj_map* map) {
    if (!map) return;
    rmj_free(RMJ_MEM_WORLD, map->terrain.heights);
    rmj_free(RMJ_MEM_WORLD, map->terrain_verts);
    rmj_free(RMJ_MEM_WORLD, map->terrain_indices);
    for (u32 i = 0; i < RMJ_MAX_NAV_LAYERS; ++i) {
        rmj_free(RMJ_MEM_WORLD, map->nav_layers[i].cost);
    }
    rmj_free(RMJ_MEM_WORLD, map->materials);
    rmj_free(RMJ_MEM_WORLD, map->entities);
    rmj_free(RMJ_MEM_WORLD, map->lights);
    rmj_free(RMJ_MEM_WORLD, map->npc_spawns);
    rmj_free(RMJ_MEM_WORLD, map);
}

u32 rmj_map_add_material(rmj_map* map, const rmj_material* mat) {
    if (!map || !mat) return 0;
    if (map->material_count >= map->material_capacity) {
        map->material_capacity *= 2;
        map->materials = (rmj_material*)rmj_realloc(RMJ_MEM_WORLD, map->materials, sizeof(rmj_material) * map->material_capacity);
    }
    u32 id = map->material_count++;
    map->materials[id] = *mat;
    return id;
}

u32 rmj_map_add_entity(rmj_map* map, const rmj_map_entity* ent) {
    if (!map || !ent) return 0;
    if (map->entity_count >= map->entity_capacity) {
        map->entity_capacity *= 2;
        map->entities = (rmj_map_entity*)rmj_realloc(RMJ_MEM_WORLD, map->entities, sizeof(rmj_map_entity) * map->entity_capacity);
    }
    u32 idx = map->entity_count++;
    map->entities[idx] = *ent;
    map->entities[idx].id = idx + 1;
    return map->entities[idx].id;
}

u32 rmj_map_add_light(rmj_map* map, const rmj_pt_light* light) {
    if (!map || !light) return 0;
    if (map->light_count >= map->light_capacity) {
        map->light_capacity *= 2;
        map->lights = (rmj_pt_light*)rmj_realloc(RMJ_MEM_WORLD, map->lights, sizeof(rmj_pt_light) * map->light_capacity);
    }
    u32 idx = map->light_count++;
    map->lights[idx] = *light;
    return idx;
}

u32 rmj_map_add_npc_spawn(rmj_map* map, const rmj_map_npc_spawn* spawn) {
    if (!map || !spawn) return 0;
    if (map->npc_spawn_count >= map->npc_spawn_capacity) {
        map->npc_spawn_capacity *= 2;
        map->npc_spawns = (rmj_map_npc_spawn*)rmj_realloc(RMJ_MEM_WORLD, map->npc_spawns, sizeof(rmj_map_npc_spawn) * map->npc_spawn_capacity);
    }
    u32 idx = map->npc_spawn_count++;
    map->npc_spawns[idx] = *spawn;
    return idx;
}

bool rmj_map_init_terrain(rmj_map* map, u32 gx, u32 gz, f32 cell_size, rmj_vec3 origin) {
    if (!map || gx < 2 || gz < 2) return false;
    rmj_free(RMJ_MEM_WORLD, map->terrain.heights);
    map->terrain.grid_x = gx;
    map->terrain.grid_z = gz;
    map->terrain.cell_size = cell_size;
    map->terrain.origin = origin;
    map->terrain.heights = (f32*)rmj_calloc(RMJ_MEM_WORLD, (size_t)gx * gz, sizeof(f32));
    if (!map->terrain.heights) return false;
    rebuild_terrain_mesh(map);
    return true;
}

f32 rmj_map_sample_terrain_height(const rmj_map* map, f32 x, f32 z) {
    if (!map || !map->terrain.heights || map->terrain.grid_x < 2 || map->terrain.grid_z < 2) {
        return 0.0f;
    }
    f32 fx = (x - map->terrain.origin.x) / map->terrain.cell_size;
    f32 fz = (z - map->terrain.origin.z) / map->terrain.cell_size;
    u32 ix = (u32)RMJ_CLAMP((int)fx, 0, (int)map->terrain.grid_x - 2);
    u32 iz = (u32)RMJ_CLAMP((int)fz, 0, (int)map->terrain.grid_z - 2);
    f32 tx = RMJ_CLAMP(fx - (f32)ix, 0.0f, 1.0f);
    f32 tz = RMJ_CLAMP(fz - (f32)iz, 0.0f, 1.0f);

    u32 gx = map->terrain.grid_x;
    f32 h00 = map->terrain.heights[iz * gx + ix];
    f32 h10 = map->terrain.heights[iz * gx + ix + 1];
    f32 h01 = map->terrain.heights[(iz + 1) * gx + ix];
    f32 h11 = map->terrain.heights[(iz + 1) * gx + ix + 1];
    f32 hx0 = h00 + (h10 - h00) * tx;
    f32 hx1 = h01 + (h11 - h01) * tx;
    return map->terrain.origin.y + hx0 + (hx1 - hx0) * tz;
}

bool rmj_map_init_nav_layers(rmj_map* map, u32 w, u32 h, f32 cell_size, rmj_vec3 origin) {
    if (!map || w == 0 || h == 0) return false;
    for (u32 i = 0; i < RMJ_MAX_NAV_LAYERS; ++i) {
        rmj_free(RMJ_MEM_WORLD, map->nav_layers[i].cost);
        map->nav_layers[i].width = w;
        map->nav_layers[i].height = h;
        map->nav_layers[i].cell_size = cell_size;
        map->nav_layers[i].origin = origin;
        map->nav_layers[i].cost = (u8*)rmj_alloc(RMJ_MEM_WORLD, (size_t)w * h);
        if (!map->nav_layers[i].cost) return false;
        memset(map->nav_layers[i].cost, (i == 0) ? 1 : 2, (size_t)w * h);
    }
    return true;
}

u8 rmj_map_sample_nav_cost(const rmj_map* map, u32 layer_idx, rmj_vec3 world_pos) {
    if (!map || layer_idx >= RMJ_MAX_NAV_LAYERS) return 0;
    const rmj_nav_layer* nl = &map->nav_layers[layer_idx];
    if (!nl->cost) return 1;
    int ix = (int)((world_pos.x - nl->origin.x) / nl->cell_size);
    int iz = (int)((world_pos.z - nl->origin.z) / nl->cell_size);
    if (ix < 0 || iz < 0 || ix >= (int)nl->width || iz >= (int)nl->height) return 0;
    return nl->cost[(u32)iz * nl->width + (u32)ix];
}

rmj_map* rmj_map_build_default_demo(void) {
    rmj_map* map = rmj_map_create("ramanuj_demo_arena");
    if (!map) return NULL;

    /* Materials */
    u32 mat_stone  = rmj_map_add_material(map, &(rmj_material){.albedo = {0.55f, 0.57f, 0.60f}, .roughness = 0.85f, .metallic = 0.0f});
    u32 mat_red    = rmj_map_add_material(map, &(rmj_material){.albedo = {0.82f, 0.16f, 0.14f}, .roughness = 0.55f, .metallic = 0.05f});
    u32 mat_teal   = rmj_map_add_material(map, &(rmj_material){.albedo = {0.14f, 0.72f, 0.68f}, .roughness = 0.35f, .metallic = 0.15f});
    u32 mat_chrome = rmj_map_add_material(map, &(rmj_material){.albedo = {0.92f, 0.94f, 0.96f}, .roughness = 0.08f, .metallic = 0.98f});
    u32 mat_gold   = rmj_map_add_material(map, &(rmj_material){.albedo = {0.95f, 0.75f, 0.25f}, .roughness = 0.22f, .metallic = 0.90f});
    u32 mat_emiss  = rmj_map_add_material(map, &(rmj_material){.albedo = {1.0f, 0.92f, 0.8f}, .roughness = 0.2f, .emission = {5.5f, 4.8f, 3.6f}});

    /* Terrain heightfield (gentle hills outside central arena) */
    rmj_map_init_terrain(map, 24, 24, 2.0f, rmj_v3(-23.0f, 0.0f, -23.0f));
    for (u32 z = 0; z < map->terrain.grid_z; ++z) {
        for (u32 x = 0; x < map->terrain.grid_x; ++x) {
            f32 wx = map->terrain.origin.x + (f32)x * map->terrain.cell_size;
            f32 wz = map->terrain.origin.z + (f32)z * map->terrain.cell_size;
            f32 r = sqrtf(wx * wx + wz * wz);
            f32 hill = (r > 9.0f) ? (0.45f * sinf(wx * 0.25f) * cosf(wz * 0.25f) * RMJ_MIN((r - 9.0f) * 0.15f, 1.0f)) : 0.0f;
            map->terrain.heights[z * map->terrain.grid_x + x] = hill;
        }
    }
    rebuild_terrain_mesh(map);
    rmj_map_init_nav_layers(map, 48, 48, 1.0f, rmj_v3(-24.0f, 0.0f, -24.0f));

    /* Ground floor slab */
    rmj_map_add_entity(map, &(rmj_map_entity){
        .name = "arena_floor", .mesh_kind = RMJ_MESH_PLANE, .material_id = mat_stone,
        .pos = {0, 0, 0}, .rot = rmj_quat_identity(), .scale = {36.0f, 1.0f, 36.0f},
        .has_physics = true, .is_static = true
    });

    /* Architectural pillars & Cornell-inspired backdrop */
    rmj_map_add_entity(map, &(rmj_map_entity){
        .name = "pillar_red", .mesh_kind = RMJ_MESH_CUBE, .material_id = mat_red,
        .pos = {-4.5f, 2.0f, -3.5f}, .rot = rmj_quat_identity(), .scale = {1.2f, 4.0f, 1.2f},
        .has_physics = true, .is_static = true
    });
    rmj_map_add_entity(map, &(rmj_map_entity){
        .name = "pillar_teal", .mesh_kind = RMJ_MESH_CUBE, .material_id = mat_teal,
        .pos = {4.5f, 2.0f, -3.5f}, .rot = rmj_quat_identity(), .scale = {1.2f, 4.0f, 1.2f},
        .has_physics = true, .is_static = true
    });
    rmj_map_add_entity(map, &(rmj_map_entity){
        .name = "emissive_beacon", .mesh_kind = RMJ_MESH_CUBE, .material_id = mat_emiss,
        .pos = {0.0f, 5.2f, -3.5f}, .rot = rmj_quat_identity(), .scale = {2.4f, 0.25f, 2.4f},
        .has_physics = false, .is_static = true
    });

    /* Mirror chrome sphere + dynamic physics stack */
    rmj_map_add_entity(map, &(rmj_map_entity){
        .name = "chrome_orb", .mesh_kind = RMJ_MESH_SPHERE, .material_id = mat_chrome,
        .pos = {-1.5f, 2.8f, -2.0f}, .rot = rmj_quat_identity(), .scale = {1.6f, 1.6f, 1.6f},
        .has_physics = true, .is_static = false, .mass = 8.0f, .restitution = 0.65f, .friction = 0.3f
    });
    rmj_map_add_entity(map, &(rmj_map_entity){
        .name = "gold_orb", .mesh_kind = RMJ_MESH_SPHERE, .material_id = mat_gold,
        .pos = {1.6f, 3.6f, -2.2f}, .rot = rmj_quat_identity(), .scale = {1.2f, 1.2f, 1.2f},
        .has_physics = true, .is_static = false, .mass = 5.0f, .restitution = 0.55f, .friction = 0.4f
    });
    for (int i = 0; i < 3; ++i) {
        rmj_map_entity box = {
            .mesh_kind = RMJ_MESH_CUBE,
            .material_id = (i % 2 == 0) ? mat_teal : mat_red,
            .pos = {0.0f, 0.6f + (f32)i * 1.15f, -3.0f},
            .rot = rmj_quat_identity(),
            .scale = {1.0f, 1.0f, 1.0f},
            .has_physics = true, .is_static = false, .mass = 2.5f, .restitution = 0.15f, .friction = 0.7f
        };
        snprintf(box.name, sizeof(box.name), "crate_%d", i);
        rmj_map_add_entity(map, &box);
    }

    /* Lights */
    rmj_map_add_light(map, &(rmj_pt_light){
        .pos = {0.0f, 4.7f, -3.5f}, .radius = 0.8f, .color = {1.0f, 0.92f, 0.82f}, .intensity = 32.0f
    });
    rmj_map_add_light(map, &(rmj_pt_light){
        .pos = {-5.0f, 4.0f, 3.0f}, .radius = 0.6f, .color = {0.55f, 0.75f, 1.0f}, .intensity = 18.0f
    });

    /* Multi-layer NPC spawns (Guards, Raiders, Civilians across LOD0..LOD2 distances) */
    rmj_map_add_npc_spawn(map, &(rmj_map_npc_spawn){
        .name = "guard_alpha", .faction = 1, .pos = {-3.0f, 0.9f, 1.0f}, .yaw_rad = 0.3f,
        .patrol_a = {-3.0f, 0.9f, 1.0f}, .patrol_b = {3.0f, 0.9f, 1.0f}, .archetype = 0
    });
    rmj_map_add_npc_spawn(map, &(rmj_map_npc_spawn){
        .name = "guard_beta", .faction = 1, .pos = {2.5f, 0.9f, -1.0f}, .yaw_rad = -1.2f,
        .patrol_a = {2.5f, 0.9f, -1.0f}, .patrol_b = {2.5f, 0.9f, 4.0f}, .archetype = 0
    });
    rmj_map_add_npc_spawn(map, &(rmj_map_npc_spawn){
        .name = "raider_scout", .faction = 2, .pos = {7.5f, 0.9f, -7.0f}, .yaw_rad = 2.4f,
        .patrol_a = {7.5f, 0.9f, -7.0f}, .patrol_b = {3.0f, 0.9f, -6.0f}, .archetype = 1
    });
    rmj_map_add_npc_spawn(map, &(rmj_map_npc_spawn){
        .name = "civilian_artisan", .faction = 3, .pos = {-6.0f, 0.9f, 3.5f}, .yaw_rad = 0.0f,
        .patrol_a = {-6.0f, 0.9f, 3.5f}, .patrol_b = {-4.0f, 0.9f, 5.5f}, .archetype = 2
    });
    rmj_map_add_npc_spawn(map, &(rmj_map_npc_spawn){
        .name = "distant_watcher", .faction = 1, .pos = {28.0f, 0.9f, -25.0f}, .yaw_rad = 0.0f,
        .patrol_a = {28.0f, 0.9f, -25.0f}, .patrol_b = {34.0f, 0.9f, -25.0f}, .archetype = 0
    });
    rmj_map_add_npc_spawn(map, &(rmj_map_npc_spawn){
        .name = "macro_caravan", .faction = 3, .pos = {-55.0f, 0.9f, 40.0f}, .yaw_rad = 0.5f,
        .patrol_a = {-55.0f, 0.9f, 40.0f}, .patrol_b = {-40.0f, 0.9f, 45.0f}, .archetype = 2
    });

    return map;
}

bool rmj_map_save(const rmj_map* map, const char* filepath) {
    if (!map || !filepath) return false;
    FILE* f = fopen(filepath, "wb");
    if (!f) return false;

    u32 magic = RMJ_MAP_MAGIC;
    u32 ver = RMJ_MAP_VERSION;
    fwrite(&magic, sizeof(magic), 1, f);
    fwrite(&ver, sizeof(ver), 1, f);
    fwrite(map->name, sizeof(map->name), 1, f);
    fwrite(&map->world_bounds, sizeof(map->world_bounds), 1, f);
    fwrite(&map->time_of_day_hours, sizeof(map->time_of_day_hours), 1, f);

    fwrite(&map->terrain.grid_x, sizeof(u32), 1, f);
    fwrite(&map->terrain.grid_z, sizeof(u32), 1, f);
    fwrite(&map->terrain.cell_size, sizeof(f32), 1, f);
    fwrite(&map->terrain.origin, sizeof(rmj_vec3), 1, f);
    u32 hcount = map->terrain.grid_x * map->terrain.grid_z;
    if (hcount > 0 && map->terrain.heights) {
        fwrite(map->terrain.heights, sizeof(f32), hcount, f);
    }

    for (u32 i = 0; i < RMJ_MAX_NAV_LAYERS; ++i) {
        const rmj_nav_layer* nl = &map->nav_layers[i];
        fwrite(&nl->width, sizeof(u32), 1, f);
        fwrite(&nl->height, sizeof(u32), 1, f);
        fwrite(&nl->cell_size, sizeof(f32), 1, f);
        fwrite(&nl->origin, sizeof(rmj_vec3), 1, f);
        u32 nc = nl->width * nl->height;
        if (nc > 0 && nl->cost) fwrite(nl->cost, 1, nc, f);
    }

    fwrite(&map->material_count, sizeof(u32), 1, f);
    if (map->material_count > 0) fwrite(map->materials, sizeof(rmj_material), map->material_count, f);

    fwrite(&map->entity_count, sizeof(u32), 1, f);
    if (map->entity_count > 0) fwrite(map->entities, sizeof(rmj_map_entity), map->entity_count, f);

    fwrite(&map->light_count, sizeof(u32), 1, f);
    if (map->light_count > 0) fwrite(map->lights, sizeof(rmj_pt_light), map->light_count, f);

    fwrite(&map->npc_spawn_count, sizeof(u32), 1, f);
    if (map->npc_spawn_count > 0) fwrite(map->npc_spawns, sizeof(rmj_map_npc_spawn), map->npc_spawn_count, f);

    fclose(f);
    return true;
}

rmj_map* rmj_map_load(const char* filepath) {
    if (!filepath) return NULL;
    FILE* f = fopen(filepath, "rb");
    if (!f) return NULL;

    u32 magic = 0, ver = 0;
    if (fread(&magic, sizeof(magic), 1, f) != 1 || magic != RMJ_MAP_MAGIC ||
        fread(&ver, sizeof(ver), 1, f) != 1 || ver != RMJ_MAP_VERSION) {
        fclose(f);
        return NULL;
    }

    rmj_map* map = rmj_map_create("loaded");
    if (!map) { fclose(f); return NULL; }

    if (fread(map->name, sizeof(map->name), 1, f) != 1 ||
        fread(&map->world_bounds, sizeof(map->world_bounds), 1, f) != 1 ||
        fread(&map->time_of_day_hours, sizeof(map->time_of_day_hours), 1, f) != 1) {
        rmj_map_destroy(map); fclose(f); return NULL;
    }

    u32 gx = 0, gz = 0;
    f32 cs = 1.0f;
    rmj_vec3 torg = {0};
    if (fread(&gx, sizeof(u32), 1, f) != 1 ||
        fread(&gz, sizeof(u32), 1, f) != 1 ||
        fread(&cs, sizeof(f32), 1, f) != 1 ||
        fread(&torg, sizeof(rmj_vec3), 1, f) != 1) {
        rmj_map_destroy(map); fclose(f); return NULL;
    }
    if (gx >= 2 && gz >= 2) {
        rmj_map_init_terrain(map, gx, gz, cs, torg);
        if (fread(map->terrain.heights, sizeof(f32), (size_t)gx * gz, f) != (size_t)gx * gz) {
            rmj_map_destroy(map); fclose(f); return NULL;
        }
        rebuild_terrain_mesh(map);
    }

    for (u32 i = 0; i < RMJ_MAX_NAV_LAYERS; ++i) {
        u32 nw = 0, nh = 0;
        f32 ncs = 1.0f;
        rmj_vec3 norg = {0};
        if (fread(&nw, sizeof(u32), 1, f) != 1 ||
            fread(&nh, sizeof(u32), 1, f) != 1 ||
            fread(&ncs, sizeof(f32), 1, f) != 1 ||
            fread(&norg, sizeof(rmj_vec3), 1, f) != 1) {
            rmj_map_destroy(map); fclose(f); return NULL;
        }
        if (nw > 0 && nh > 0) {
            map->nav_layers[i].width = nw;
            map->nav_layers[i].height = nh;
            map->nav_layers[i].cell_size = ncs;
            map->nav_layers[i].origin = norg;
            map->nav_layers[i].cost = (u8*)rmj_alloc(RMJ_MEM_WORLD, (size_t)nw * nh);
            if (!map->nav_layers[i].cost || fread(map->nav_layers[i].cost, 1, (size_t)nw * nh, f) != (size_t)nw * nh) {
                rmj_map_destroy(map); fclose(f); return NULL;
            }
        }
    }

    u32 cnt = 0;
    if (fread(&cnt, sizeof(u32), 1, f) != 1) { rmj_map_destroy(map); fclose(f); return NULL; }
    for (u32 i = 0; i < cnt; ++i) {
        rmj_material m;
        if (fread(&m, sizeof(m), 1, f) != 1) { rmj_map_destroy(map); fclose(f); return NULL; }
        rmj_map_add_material(map, &m);
    }

    if (fread(&cnt, sizeof(u32), 1, f) != 1) { rmj_map_destroy(map); fclose(f); return NULL; }
    for (u32 i = 0; i < cnt; ++i) {
        rmj_map_entity e;
        if (fread(&e, sizeof(e), 1, f) != 1) { rmj_map_destroy(map); fclose(f); return NULL; }
        e.physics_body_id = 0;
        rmj_map_add_entity(map, &e);
    }

    if (fread(&cnt, sizeof(u32), 1, f) != 1) { rmj_map_destroy(map); fclose(f); return NULL; }
    for (u32 i = 0; i < cnt; ++i) {
        rmj_pt_light l;
        if (fread(&l, sizeof(l), 1, f) != 1) { rmj_map_destroy(map); fclose(f); return NULL; }
        rmj_map_add_light(map, &l);
    }

    if (fread(&cnt, sizeof(u32), 1, f) != 1) { rmj_map_destroy(map); fclose(f); return NULL; }
    for (u32 i = 0; i < cnt; ++i) {
        rmj_map_npc_spawn s;
        if (fread(&s, sizeof(s), 1, f) != 1) { rmj_map_destroy(map); fclose(f); return NULL; }
        rmj_map_add_npc_spawn(map, &s);
    }

    fclose(f);
    return map;
}

static void configure_body_from_entity(rmj_rigid_body* rb, const rmj_map_entity* ent) {
    rb->pos = ent->pos;
    rb->rot = ent->rot;
    rb->flags = ent->is_static ? RMJ_BODY_STATIC : RMJ_BODY_DYNAMIC;
    rb->mass = ent->mass > 0.0f ? ent->mass : 1.0f;
    rb->restitution = ent->restitution;
    rb->friction = ent->friction > 0.0f ? ent->friction : 0.6f;

    if (ent->mesh_kind == RMJ_MESH_PLANE) {
        rb->collider.type = RMJ_SHAPE_PLANE;
        rb->collider.data.plane.normal = rmj_quat_rotate(ent->rot, rmj_v3(0, 1, 0));
        rb->collider.data.plane.distance = rmj_v3_dot(ent->pos, rb->collider.data.plane.normal);
    } else if (ent->mesh_kind == RMJ_MESH_SPHERE) {
        rb->collider.type = RMJ_SHAPE_SPHERE;
        rb->collider.data.sphere.radius = 0.5f * RMJ_MAX(ent->scale.x, RMJ_MAX(ent->scale.y, ent->scale.z));
    } else if (ent->mesh_kind == RMJ_MESH_CAPSULE) {
        rb->collider.type = RMJ_SHAPE_CAPSULE;
        rb->collider.data.capsule.radius = 0.25f * ent->scale.x;
        rb->collider.data.capsule.half_height = 0.25f * ent->scale.y;
    } else {
        rb->collider.type = RMJ_SHAPE_BOX;
        rb->collider.data.box.half_extents = rmj_v3_scale(ent->scale, 0.5f);
    }
}

void rmj_map_populate_physics(rmj_map* map, rmj_physics_world* phys) {
    if (!map || !phys) return;
    for (u32 i = 0; i < map->entity_count; ++i) {
        rmj_map_entity* ent = &map->entities[i];
        if (!ent->has_physics) continue;
        rmj_rigid_body rb;
        memset(&rb, 0, sizeof(rb));
        configure_body_from_entity(&rb, ent);
        ent->physics_body_id = rmj_physics_add_body(phys, &rb);
    }
}

void rmj_map_sync_entity_to_physics(rmj_map_entity* ent, rmj_physics_world* phys) {
    if (!ent || !phys) return;
    if (!ent->has_physics) {
        if (ent->physics_body_id != 0) {
            rmj_physics_remove_body(phys, ent->physics_body_id);
            ent->physics_body_id = 0;
        }
        return;
    }
    if (ent->physics_body_id == 0) {
        rmj_rigid_body rb;
        memset(&rb, 0, sizeof(rb));
        configure_body_from_entity(&rb, ent);
        ent->physics_body_id = rmj_physics_add_body(phys, &rb);
        return;
    }
    rmj_rigid_body* rb = rmj_physics_get_body(phys, ent->physics_body_id);
    if (!rb) return;
    configure_body_from_entity(rb, ent);
    rb->vel = rmj_v3(0.0f, 0.0f, 0.0f);
    rb->ang_vel = rmj_v3(0.0f, 0.0f, 0.0f);
    rmj_physics_update_body(phys, ent->physics_body_id);
}

rmj_map* rmj_map_clone(const rmj_map* src) {
    if (!src) return NULL;
    rmj_map* dst = rmj_map_create(src->name);
    if (!dst) return NULL;
    dst->time_of_day_hours = src->time_of_day_hours;
    dst->world_bounds = src->world_bounds;

    if (src->terrain.heights && src->terrain.grid_x > 0 && src->terrain.grid_z > 0) {
        rmj_map_init_terrain(dst, src->terrain.grid_x, src->terrain.grid_z,
                             src->terrain.cell_size, src->terrain.origin);
        if (dst->terrain.heights) {
            memcpy(dst->terrain.heights, src->terrain.heights,
                   (size_t)src->terrain.grid_x * src->terrain.grid_z * sizeof(f32));
            rebuild_terrain_mesh(dst);
        }
    }
    for (u32 l = 0; l < RMJ_MAX_NAV_LAYERS; ++l) {
        if (src->nav_layers[l].cost && src->nav_layers[l].width > 0 && src->nav_layers[l].height > 0) {
            dst->nav_layers[l] = src->nav_layers[l];
            size_t n = (size_t)src->nav_layers[l].width * src->nav_layers[l].height;
            dst->nav_layers[l].cost = (u8*)rmj_alloc(RMJ_MEM_WORLD, n);
            if (dst->nav_layers[l].cost) memcpy(dst->nav_layers[l].cost, src->nav_layers[l].cost, n);
        }
    }
    for (u32 i = 0; i < src->material_count; ++i) rmj_map_add_material(dst, &src->materials[i]);
    for (u32 i = 0; i < src->entity_count; ++i) rmj_map_add_entity(dst, &src->entities[i]);
    for (u32 i = 0; i < src->light_count; ++i) rmj_map_add_light(dst, &src->lights[i]);
    for (u32 i = 0; i < src->npc_spawn_count; ++i) rmj_map_add_npc_spawn(dst, &src->npc_spawns[i]);
    return dst;
}

bool rmj_map_remove_entity(rmj_map* map, u32 idx, rmj_physics_world* phys) {
    if (!map || idx >= map->entity_count) return false;
    rmj_map_entity* ent = &map->entities[idx];
    if (phys && ent->physics_body_id) {
        rmj_physics_remove_body(phys, ent->physics_body_id);
    }
    for (u32 i = idx; i + 1 < map->entity_count; ++i) {
        map->entities[i] = map->entities[i + 1];
    }
    map->entity_count--;
    return true;
}

bool rmj_map_remove_light(rmj_map* map, u32 idx) {
    if (!map || idx >= map->light_count) return false;
    for (u32 i = idx; i + 1 < map->light_count; ++i) {
        map->lights[i] = map->lights[i + 1];
    }
    map->light_count--;
    return true;
}

bool rmj_map_remove_npc_spawn(rmj_map* map, u32 idx) {
    if (!map || idx >= map->npc_spawn_count) return false;
    for (u32 i = idx; i + 1 < map->npc_spawn_count; ++i) {
        map->npc_spawns[i] = map->npc_spawns[i + 1];
    }
    map->npc_spawn_count--;
    return true;
}

void rmj_map_clear_terrain(rmj_map* map) {
    if (!map) return;
    rmj_free(RMJ_MEM_WORLD, map->terrain.heights);
    map->terrain.heights = NULL;
    map->terrain.grid_x = 0;
    map->terrain.grid_z = 0;
    rmj_free(RMJ_MEM_WORLD, map->terrain_verts);
    rmj_free(RMJ_MEM_WORLD, map->terrain_indices);
    map->terrain_verts = NULL;
    map->terrain_indices = NULL;
    map->terrain_vert_count = 0;
    map->terrain_index_count = 0;
    map->builtin_meshes[RMJ_MESH_TERRAIN] = (rmj_render_mesh){NULL, 0, NULL, 0};
}

void rmj_map_sync_from_physics(rmj_map* map, const rmj_physics_world* phys) {
    if (!map || !phys) return;
    for (u32 i = 0; i < map->entity_count; ++i) {
        rmj_map_entity* ent = &map->entities[i];
        if (!ent->has_physics || ent->is_static || ent->physics_body_id == 0) continue;
        const rmj_rigid_body* rb = rmj_physics_get_body_const(phys, ent->physics_body_id);
        if (rb) {
            ent->pos = rb->pos;
            ent->rot = rb->rot;
        }
    }
}

u32 rmj_map_collect_render_instances(const rmj_map* map, rmj_render_instance* out_instances, u32 max_instances) {
    if (!map || !out_instances || max_instances == 0) return 0;
    u32 count = 0;
    if (map->terrain_vert_count > 0 && count < max_instances) {
        out_instances[count++] = (rmj_render_instance){
            .mesh_id = RMJ_MESH_TERRAIN,
            .material_id = 0,
            .transform = rmj_mat4_translate(rmj_v3(0.0f, -0.02f, 0.0f)),
            .tint = {1, 1, 1, 1}
        };
    }
    for (u32 i = 0; i < map->entity_count && count < max_instances; ++i) {
        const rmj_map_entity* ent = &map->entities[i];
        out_instances[count++] = (rmj_render_instance){
            .mesh_id = (u32)ent->mesh_kind,
            .material_id = ent->material_id,
            .transform = rmj_mat4_trs(ent->pos, ent->rot, ent->scale),
            .tint = {1, 1, 1, 1}
        };
    }
    return count;
}
