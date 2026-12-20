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
            g_cube_verts[f * 4 + k] = (rmj_vertex){
                .pos = corners[k], .normal = n, .uv = uvs[k], .color = rmj_v4(1, 1, 1, 1)
            };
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
    g_plane_verts[0] = (rmj_vertex){.pos = {-0.5f, 0,  0.5f}, .normal = {0, 1, 0}, .uv = {0, 0}, .color = {1, 1, 1, 1}};
    g_plane_verts[1] = (rmj_vertex){.pos = { 0.5f, 0,  0.5f}, .normal = {0, 1, 0}, .uv = {1, 0}, .color = {1, 1, 1, 1}};
    g_plane_verts[2] = (rmj_vertex){.pos = { 0.5f, 0, -0.5f}, .normal = {0, 1, 0}, .uv = {1, 1}, .color = {1, 1, 1, 1}};
    g_plane_verts[3] = (rmj_vertex){.pos = {-0.5f, 0, -0.5f}, .normal = {0, 1, 0}, .uv = {0, 1}, .color = {1, 1, 1, 1}};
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
                .pos = rmj_v3_scale(n, 0.5f), .normal = n, .uv = {u, v}, .color = {1, 1, 1, 1}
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
            g_capsule_verts[y * (cslices + 1) + x] = (rmj_vertex){
                .pos = p, .normal = n, .uv = {u, v}, .color = {1, 1, 1, 1}
            };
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

static void sync_scene_meshes(rmj_map* map) {
    if (!map) return;
    u32 needed = 6u + map->custom_mesh_count;
    if (needed > map->scene_mesh_capacity) {
        u32 new_cap = needed > 16u ? needed * 2u : 16u;
        rmj_render_mesh* grown = (rmj_render_mesh*)rmj_realloc(
            RMJ_MEM_WORLD, map->scene_meshes, sizeof(rmj_render_mesh) * new_cap
        );
        if (!grown) return;
        map->scene_meshes = grown;
        map->scene_mesh_capacity = new_cap;
    }
    for (u32 i = 0; i < 6u; ++i) {
        map->scene_meshes[i] = map->builtin_meshes[i];
    }
    for (u32 i = 0; i < map->custom_mesh_count; ++i) {
        const rmj_mesh_asset* cm = &map->custom_meshes[i];
        map->scene_meshes[6u + i] = (rmj_render_mesh){
            .vertices = cm->vertices,
            .vertex_count = cm->vertex_count,
            .indices = cm->indices,
            .index_count = cm->index_count
        };
    }
    map->scene_mesh_count = needed;
}

static void attach_builtin_meshes(rmj_map* map) {
    build_primitives();
    if (map->biped_asset.vertex_count == 0U) {
        rmj_mesh_build_skinned_biped(&map->biped_asset);
    }
    map->builtin_meshes[RMJ_MESH_CUBE] = (rmj_render_mesh){g_cube_verts, 24, g_cube_indices, 36};
    map->builtin_meshes[RMJ_MESH_SPHERE] = (rmj_render_mesh){g_sphere_verts, 20 * 12, g_sphere_indices, 19 * 11 * 6};
    map->builtin_meshes[RMJ_MESH_CAPSULE] = (rmj_render_mesh){g_capsule_verts, 16 * 12, g_capsule_indices, 15 * 11 * 6};
    map->builtin_meshes[RMJ_MESH_PLANE] = (rmj_render_mesh){g_plane_verts, 4, g_plane_indices, 6};
    map->builtin_meshes[RMJ_MESH_TERRAIN] = (rmj_render_mesh){
        map->terrain_verts, map->terrain_vert_count,
        map->terrain_indices, map->terrain_index_count
    };
    map->builtin_meshes[RMJ_MESH_BIPED_SKINNED] = (rmj_render_mesh){
        map->biped_asset.vertices, map->biped_asset.vertex_count,
        map->biped_asset.indices, map->biped_asset.index_count
    };
    sync_scene_meshes(map);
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
                .pos = {org.x + (f32)x * cs, org.y + h, org.z + (f32)z * cs},
                .normal = n,
                .uv = {(f32)x / (f32)(gx - 1), (f32)z / (f32)(gz - 1)},
                .color = {0.42f, 0.48f, 0.40f, 1.0f}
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
    map->sun_intensity = -1.0f;
    map->sun_azimuth_deg = 35.0f;
    map->fog_density = 0.18f;
    map->cloud_coverage = 0.35f;
    map->auto_day_cycle = false;
    map->biome = 0u;

    map->texture_capacity = 32;
    map->textures = (rmj_texture_asset*)rmj_calloc(RMJ_MEM_WORLD, map->texture_capacity, sizeof(rmj_texture_asset));
    map->next_texture_id = 1u;

    map->custom_mesh_capacity = 16;
    map->custom_meshes = (rmj_mesh_asset*)rmj_calloc(RMJ_MEM_WORLD, map->custom_mesh_capacity, sizeof(rmj_mesh_asset));
    map->next_custom_mesh_id = 1u;

    map->material_capacity = 32;
    map->materials = (rmj_material*)rmj_calloc(RMJ_MEM_WORLD, map->material_capacity, sizeof(rmj_material));
    map->entity_capacity = 256;
    map->entities = (rmj_map_entity*)rmj_calloc(RMJ_MEM_WORLD, map->entity_capacity, sizeof(rmj_map_entity));
    map->next_entity_id = 1u;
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
    for (u32 i = 0; i < map->texture_count; ++i) {
        rmj_tex_asset_free(&map->textures[i]);
    }
    for (u32 i = 0; i < map->custom_mesh_count; ++i) {
        rmj_mesh_asset_free(&map->custom_meshes[i]);
    }
    rmj_mesh_asset_free(&map->biped_asset);
    rmj_free(RMJ_MEM_WORLD, map->custom_meshes);
    rmj_free(RMJ_MEM_WORLD, map->scene_meshes);
    rmj_free(RMJ_MEM_WORLD, map->textures);
    rmj_free(RMJ_MEM_WORLD, map->materials);
    rmj_free(RMJ_MEM_WORLD, map->entities);
    rmj_free(RMJ_MEM_WORLD, map->lights);
    rmj_free(RMJ_MEM_WORLD, map->npc_spawns);
    rmj_free(RMJ_MEM_WORLD, map);
}

u32 rmj_map_add_texture(rmj_map* map, const rmj_texture_asset* tex) {
    if (!map || !tex) return 0;
    if (map->texture_count >= map->texture_capacity) {
        u32 new_cap = map->texture_capacity ? map->texture_capacity * 2u : 32u;
        rmj_texture_asset* grown = (rmj_texture_asset*)rmj_realloc(
            RMJ_MEM_WORLD, map->textures, sizeof(rmj_texture_asset) * new_cap
        );
        if (!grown) return 0;
        map->textures = grown;
        map->texture_capacity = new_cap;
    }
    rmj_texture_asset* dst = &map->textures[map->texture_count];
    if (!rmj_tex_asset_clone(dst, tex)) return 0;
    if (dst->id == 0) {
        dst->id = map->next_texture_id ? map->next_texture_id++ : 1u;
    } else if (dst->id >= map->next_texture_id) {
        map->next_texture_id = dst->id + 1u;
    }
    map->texture_count++;
    return dst->id;
}

u32 rmj_map_add_texture_from_file(rmj_map* map, const char* name, const char* path, rmj_tex_channel_kind chan) {
    if (!map || !path || path[0] == '\0') return 0;
    u32 w = 0, h = 0;
    u8* px = NULL;
    if (!rmj_tex_load_file(path, &w, &h, &px)) return 0;

    rmj_texture_asset tmp;
    memset(&tmp, 0, sizeof(tmp));
    snprintf(tmp.name, sizeof(tmp.name), "%s", name && name[0] ? name : "file_tex");
    snprintf(tmp.source_path, sizeof(tmp.source_path), "%s", path);
    tmp.channel = chan;
    tmp.preset = RMJ_TEX_PRESET_NONE;
    tmp.width = w;
    tmp.height = h;
    tmp.rgba8 = px;

    u32 id = rmj_map_add_texture(map, &tmp);
    rmj_free(RMJ_MEM_RENDER, px);
    return id;
}

static u32 find_or_synth_preset_tex(rmj_map* map, rmj_tex_preset preset, rmj_tex_channel_kind chan, u32 res) {
    for (u32 i = 0; i < map->texture_count; ++i) {
        const rmj_texture_asset* ta = &map->textures[i];
        if (ta->preset == preset && ta->channel == chan && ta->width == res && ta->height == res && ta->rgba8) {
            return ta->id;
        }
    }
    u8* px = NULL;
    if (!rmj_tex_synthesize_preset(preset, chan, res, res, &px)) return 0;
    static const char* chan_suffix[5] = {"_alb", "_nrm", "_mr", "_ao", "_em"};
    u32 ci = ((u32)chan < 5u) ? (u32)chan : 0u;
    rmj_texture_asset tmp;
    memset(&tmp, 0, sizeof(tmp));
    snprintf(tmp.name, sizeof(tmp.name), "%s%s", rmj_tex_preset_name(preset), chan_suffix[ci]);
    tmp.channel = chan;
    tmp.preset = preset;
    tmp.width = res;
    tmp.height = res;
    tmp.rgba8 = px;
    u32 id = rmj_map_add_texture(map, &tmp);
    rmj_free(RMJ_MEM_RENDER, px);
    return id;
}

bool rmj_map_apply_pbr_preset(rmj_map* map, u32 mat_id, rmj_tex_preset preset, u32 tex_res) {
    if (!map || mat_id >= map->material_count) return false;
    u32 res = RMJ_CLAMP(tex_res ? tex_res : 128u, 16u, 512u);
    rmj_material* m = &map->materials[mat_id];
    if (preset == RMJ_TEX_PRESET_NONE) {
        m->albedo_tex_id = 0;
        m->normal_tex_id = 0;
        m->mr_tex_id = 0;
        m->ao_tex_id = 0;
        m->emissive_tex_id = 0;
        return true;
    }
    u32 alb = find_or_synth_preset_tex(map, preset, RMJ_TEX_CHAN_ALBEDO, res);
    u32 nrm = find_or_synth_preset_tex(map, preset, RMJ_TEX_CHAN_NORMAL, res);
    u32 mr  = find_or_synth_preset_tex(map, preset, RMJ_TEX_CHAN_MR, res);
    u32 ao  = find_or_synth_preset_tex(map, preset, RMJ_TEX_CHAN_AO, res);
    if (!alb || !nrm || !mr || !ao) return false;
    m->albedo_tex_id = alb;
    m->normal_tex_id = nrm;
    m->mr_tex_id = mr;
    m->ao_tex_id = ao;
    return true;
}

const rmj_texture_asset* rmj_map_find_texture(const rmj_map* map, u32 tex_id) {
    if (!map || tex_id == 0) return NULL;
    for (u32 i = 0; i < map->texture_count; ++i) {
        if (map->textures[i].id == tex_id) return &map->textures[i];
    }
    return NULL;
}

static i32 find_custom_mesh_index(const rmj_map* map, u32 custom_mesh_id) {
    if (!map || custom_mesh_id == 0U) return -1;
    for (u32 i = 0; i < map->custom_mesh_count; ++i) {
        if (map->custom_meshes[i].id == custom_mesh_id) return (i32)i;
    }
    return -1;
}

u32 rmj_map_add_mesh(rmj_map* map, const rmj_mesh_asset* mesh) {
    if (!map || !mesh || !mesh->vertices || !mesh->indices ||
        mesh->vertex_count == 0U || mesh->index_count == 0U) {
        return 0U;
    }
    if (map->custom_mesh_count >= RMJ_MAX_CUSTOM_MESHES) return 0U;
    if (map->custom_mesh_count >= map->custom_mesh_capacity) {
        u32 new_cap = map->custom_mesh_capacity ? map->custom_mesh_capacity * 2u : 16u;
        rmj_mesh_asset* grown = (rmj_mesh_asset*)rmj_realloc(
            RMJ_MEM_WORLD, map->custom_meshes, sizeof(rmj_mesh_asset) * new_cap
        );
        if (!grown) return 0U;
        map->custom_meshes = grown;
        map->custom_mesh_capacity = new_cap;
    }
    rmj_mesh_asset* dst = &map->custom_meshes[map->custom_mesh_count];
    if (!rmj_mesh_asset_clone(dst, mesh)) return 0U;
    if (dst->id == 0U) {
        dst->id = map->next_custom_mesh_id ? map->next_custom_mesh_id++ : 1u;
    } else if (dst->id >= map->next_custom_mesh_id) {
        map->next_custom_mesh_id = dst->id + 1u;
    }
    map->custom_mesh_count++;
    sync_scene_meshes(map);
    return dst->id;
}

u32 rmj_map_add_mesh_from_file(rmj_map* map, const char* path) {
    if (!map || !path || path[0] == '\0') return 0U;
    rmj_mesh_asset tmp;
    memset(&tmp, 0, sizeof(tmp));
    if (!rmj_mesh_load_file(path, &tmp)) return 0U;
    rmj_mesh_optimize_vertex_cache(&tmp);
    rmj_mesh_recompute_bounds(&tmp);
    u32 id = rmj_map_add_mesh(map, &tmp);
    rmj_mesh_asset_free(&tmp);
    return id;
}

u32 rmj_map_generate_mesh_lod(rmj_map* map, u32 custom_mesh_id, f32 target_ratio) {
    const rmj_mesh_asset* src = rmj_map_find_mesh(map, custom_mesh_id);
    if (!src) return 0U;
    rmj_mesh_asset lod;
    memset(&lod, 0, sizeof(lod));
    if (!rmj_mesh_generate_lod(src, target_ratio, &lod)) return 0U;
    u32 id = rmj_map_add_mesh(map, &lod);
    rmj_mesh_asset_free(&lod);
    return id;
}

const rmj_mesh_asset* rmj_map_find_mesh(const rmj_map* map, u32 custom_mesh_id) {
    i32 idx = find_custom_mesh_index(map, custom_mesh_id);
    return (idx >= 0) ? &map->custom_meshes[idx] : NULL;
}

const rmj_render_mesh* rmj_map_get_render_meshes(const rmj_map* map, u32* out_count) {
    if (out_count) *out_count = map ? map->scene_mesh_count : 0U;
    return map ? map->scene_meshes : NULL;
}

u32 rmj_map_add_material(rmj_map* map, const rmj_material* mat) {
    if (!map || !mat) return 0;
    if (map->material_count >= map->material_capacity) {
        u32 new_cap = map->material_capacity ? map->material_capacity * 2U : 16U;
        rmj_material* grown = (rmj_material*)rmj_realloc(RMJ_MEM_WORLD, map->materials, sizeof(rmj_material) * new_cap);
        if (!grown) return 0;
        map->materials = grown;
        map->material_capacity = new_cap;
    }
    u32 id = map->material_count++;
    map->materials[id] = *mat;
    return id;
}

u32 rmj_map_add_entity(rmj_map* map, const rmj_map_entity* ent) {
    if (!map || !ent) return 0;
    if (map->entity_count >= map->entity_capacity) {
        u32 new_cap = map->entity_capacity ? map->entity_capacity * 2U : 64U;
        rmj_map_entity* grown = (rmj_map_entity*)rmj_realloc(RMJ_MEM_WORLD, map->entities, sizeof(rmj_map_entity) * new_cap);
        if (!grown) return 0;
        map->entities = grown;
        map->entity_capacity = new_cap;
    }
    u32 idx = map->entity_count++;
    map->entities[idx] = *ent;
    u32 eid = ent->id;
    if (eid != 0U) {
        for (u32 i = 0; i < idx; ++i) {
            if (map->entities[i].id == eid) { eid = 0U; break; }
        }
    }
    if (eid == 0U) {
        eid = map->next_entity_id ? map->next_entity_id : (idx + 1U);
        for (u32 i = 0; i < idx; ++i) {
            if (map->entities[i].id >= eid) eid = map->entities[i].id + 1U;
        }
    }
    map->entities[idx].id = eid;
    if (eid >= map->next_entity_id) map->next_entity_id = eid + 1U;
    return eid;
}

u32 rmj_map_add_light(rmj_map* map, const rmj_pt_light* light) {
    if (!map || !light) return 0;
    if (map->light_count >= map->light_capacity) {
        u32 new_cap = map->light_capacity ? map->light_capacity * 2U : 16U;
        rmj_pt_light* grown = (rmj_pt_light*)rmj_realloc(RMJ_MEM_WORLD, map->lights, sizeof(rmj_pt_light) * new_cap);
        if (!grown) return 0;
        map->lights = grown;
        map->light_capacity = new_cap;
    }
    u32 idx = map->light_count++;
    map->lights[idx] = *light;
    return idx;
}

u32 rmj_map_add_npc_spawn(rmj_map* map, const rmj_map_npc_spawn* spawn) {
    if (!map || !spawn) return 0;
    if (map->npc_spawn_count >= map->npc_spawn_capacity) {
        u32 new_cap = map->npc_spawn_capacity ? map->npc_spawn_capacity * 2U : 16U;
        rmj_map_npc_spawn* grown = (rmj_map_npc_spawn*)rmj_realloc(RMJ_MEM_WORLD, map->npc_spawns, sizeof(rmj_map_npc_spawn) * new_cap);
        if (!grown) return 0;
        map->npc_spawns = grown;
        map->npc_spawn_capacity = new_cap;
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

void rmj_map_rebuild_terrain_mesh(rmj_map* map) {
    if (map) rebuild_terrain_mesh(map);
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

    /* Materials with real multi-channel procedural PBR textures */
    u32 mat_stone  = rmj_map_add_material(map, &(rmj_material){
        .name = "SlateFloor", .albedo = {0.88f, 0.90f, 0.94f}, .roughness = 0.88f, .metallic = 0.05f, .ior = 1.5f, .uv_scale = {8.0f, 8.0f}
    });
    u32 mat_red    = rmj_map_add_material(map, &(rmj_material){
        .name = "RedBrick", .albedo = {0.96f, 0.84f, 0.82f}, .roughness = 0.82f, .metallic = 0.0f, .ior = 1.5f, .uv_scale = {2.0f, 2.0f}
    });
    u32 mat_teal   = rmj_map_add_material(map, &(rmj_material){
        .name = "BrushedTeal", .albedo = {0.22f, 0.86f, 0.82f}, .roughness = 0.42f, .metallic = 0.88f, .ior = 1.5f, .uv_scale = {2.0f, 2.0f}
    });
    u32 mat_chrome = rmj_map_add_material(map, &(rmj_material){
        .name = "MirrorChrome", .albedo = {0.92f, 0.94f, 0.96f}, .roughness = 0.08f, .metallic = 0.98f, .ior = 1.5f
    });
    u32 mat_gold   = rmj_map_add_material(map, &(rmj_material){
        .name = "BrushedGold", .albedo = {0.98f, 0.80f, 0.30f}, .roughness = 0.24f, .metallic = 0.94f, .ior = 1.5f
    });
    u32 mat_emiss  = rmj_map_add_material(map, &(rmj_material){
        .name = "WarmBeacon", .albedo = {1.0f, 0.92f, 0.8f}, .roughness = 0.2f, .emission = {5.5f, 4.8f, 3.6f}, .ior = 1.5f
    });
    u32 mat_timber = rmj_map_add_material(map, &(rmj_material){
        .name = "OakTimber", .albedo = {0.95f, 0.92f, 0.88f}, .roughness = 0.72f, .metallic = 0.0f, .ior = 1.5f, .uv_scale = {1.5f, 1.5f}
    });
    u32 mat_terra  = rmj_map_add_material(map, &(rmj_material){
        .name = "TerraGrassRock", .albedo = {0.92f, 0.94f, 0.90f}, .roughness = 0.86f, .metallic = 0.0f, .ior = 1.5f, .uv_scale = {10.0f, 10.0f}
    });
    u32 mat_glass  = rmj_map_add_material(map, &(rmj_material){
        .name = "ClearGlass", .albedo = {0.94f, 0.98f, 1.0f}, .roughness = 0.05f, .metallic = 0.0f, .ior = 1.52f, .transmission = 0.90f
    });
    (void)mat_glass; (void)mat_timber;
    rmj_map_apply_pbr_preset(map, mat_stone,  RMJ_TEX_PRESET_SLATE_STONE,      128u);
    rmj_map_apply_pbr_preset(map, mat_red,    RMJ_TEX_PRESET_RED_BRICK,        128u);
    rmj_map_apply_pbr_preset(map, mat_teal,   RMJ_TEX_PRESET_BRUSHED_STEEL,    128u);
    rmj_map_apply_pbr_preset(map, mat_gold,   RMJ_TEX_PRESET_BRUSHED_STEEL,    128u);
    rmj_map_apply_pbr_preset(map, mat_timber, RMJ_TEX_PRESET_OAK_TIMBER,       128u);
    rmj_map_apply_pbr_preset(map, mat_terra,  RMJ_TEX_PRESET_TERRA_GRASS_ROCK, 128u);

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

#define RMJ_MAP_MAX_GRID      4096u
#define RMJ_MAP_MAX_TEXTURES  1024u
#define RMJ_MAP_MAX_MATERIALS 4096u
#define RMJ_MAP_MAX_ENTITIES  65536u
#define RMJ_MAP_MAX_LIGHTS    4096u
#define RMJ_MAP_MAX_NPCS      4096u

static bool map_write_all(FILE* f, const void* ptr, size_t n) {
    return n == 0 || fwrite(ptr, 1, n, f) == n;
}

static bool map_read_all(FILE* f, void* ptr, size_t n) {
    return n == 0 || fread(ptr, 1, n, f) == n;
}

static bool map_write_u32(FILE* f, u32 v) { return map_write_all(f, &v, sizeof(v)); }
static bool map_write_f32(FILE* f, f32 v) { return map_write_all(f, &v, sizeof(v)); }
static bool map_write_u8(FILE* f, u8 v)   { return map_write_all(f, &v, sizeof(v)); }
static bool map_read_u32(FILE* f, u32* v) { return map_read_all(f, v, sizeof(*v)); }
static bool map_read_f32(FILE* f, f32* v) { return map_read_all(f, v, sizeof(*v)); }
static bool map_read_u8(FILE* f, u8* v)   { return map_read_all(f, v, sizeof(*v)); }

bool rmj_map_save(const rmj_map* map, const char* filepath) {
    if (!map || !filepath) return false;
    FILE* f = fopen(filepath, "wb");
    if (!f) return false;

    bool ok = true;
    ok = ok && map_write_u32(f, RMJ_MAP_MAGIC);
    ok = ok && map_write_u32(f, RMJ_MAP_VERSION);
    ok = ok && map_write_all(f, map->name, sizeof(map->name));
    ok = ok && map_write_all(f, &map->world_bounds, sizeof(map->world_bounds));
    ok = ok && map_write_f32(f, map->time_of_day_hours);

    ok = ok && map_write_u32(f, map->terrain.grid_x);
    ok = ok && map_write_u32(f, map->terrain.grid_z);
    ok = ok && map_write_f32(f, map->terrain.cell_size);
    ok = ok && map_write_all(f, &map->terrain.origin, sizeof(rmj_vec3));
    u32 hcount = map->terrain.grid_x * map->terrain.grid_z;
    if (hcount > 0 && map->terrain.heights) {
        ok = ok && map_write_all(f, map->terrain.heights, (size_t)hcount * sizeof(f32));
    }

    for (u32 i = 0; i < RMJ_MAX_NAV_LAYERS; ++i) {
        const rmj_nav_layer* nl = &map->nav_layers[i];
        ok = ok && map_write_u32(f, nl->width);
        ok = ok && map_write_u32(f, nl->height);
        ok = ok && map_write_f32(f, nl->cell_size);
        ok = ok && map_write_all(f, &nl->origin, sizeof(rmj_vec3));
        u32 nc = nl->width * nl->height;
        if (nc > 0 && nl->cost) {
            ok = ok && map_write_all(f, nl->cost, nc);
        }
    }

    /* v2 Texture Assets */
    ok = ok && map_write_u32(f, map->texture_count);
    for (u32 i = 0; i < map->texture_count && ok; ++i) {
        const rmj_texture_asset* ta = &map->textures[i];
        ok = ok && map_write_u32(f, ta->id);
        ok = ok && map_write_all(f, ta->name, sizeof(ta->name));
        ok = ok && map_write_all(f, ta->source_path, sizeof(ta->source_path));
        ok = ok && map_write_u32(f, (u32)ta->channel);
        ok = ok && map_write_u32(f, (u32)ta->preset);
        ok = ok && map_write_u32(f, ta->width);
        ok = ok && map_write_u32(f, ta->height);
        u32 has_px = (ta->rgba8 && ta->width > 0 && ta->height > 0) ? 1u : 0u;
        ok = ok && map_write_u32(f, has_px);
        if (has_px) {
            ok = ok && map_write_all(f, ta->rgba8, (size_t)ta->width * (size_t)ta->height * 4u);
        }
    }

    /* v2 Materials (explicit fields) */
    ok = ok && map_write_u32(f, map->material_count);
    for (u32 i = 0; i < map->material_count && ok; ++i) {
        const rmj_material* m = &map->materials[i];
        ok = ok && map_write_all(f, m->name, sizeof(m->name));
        ok = ok && map_write_all(f, &m->albedo, sizeof(m->albedo));
        ok = ok && map_write_f32(f, m->roughness);
        ok = ok && map_write_all(f, &m->emission, sizeof(m->emission));
        ok = ok && map_write_f32(f, m->metallic);
        ok = ok && map_write_f32(f, m->ior);
        ok = ok && map_write_f32(f, m->transmission);
        ok = ok && map_write_u32(f, m->albedo_tex_id);
        ok = ok && map_write_u32(f, m->normal_tex_id);
        ok = ok && map_write_u32(f, m->mr_tex_id);
        ok = ok && map_write_u32(f, m->ao_tex_id);
        ok = ok && map_write_u32(f, m->emissive_tex_id);
        ok = ok && map_write_all(f, &m->uv_scale, sizeof(m->uv_scale));
    }

    /* v2 Entities (explicit fields) */
    ok = ok && map_write_u32(f, map->entity_count);
    for (u32 i = 0; i < map->entity_count && ok; ++i) {
        const rmj_map_entity* e = &map->entities[i];
        ok = ok && map_write_u32(f, e->id);
        ok = ok && map_write_all(f, e->name, sizeof(e->name));
        ok = ok && map_write_u32(f, (u32)e->mesh_kind);
        ok = ok && map_write_u32(f, e->material_id);
        ok = ok && map_write_all(f, &e->pos, sizeof(e->pos));
        ok = ok && map_write_all(f, &e->rot, sizeof(e->rot));
        ok = ok && map_write_all(f, &e->scale, sizeof(e->scale));
        ok = ok && map_write_u8(f, e->has_physics ? 1u : 0u);
        ok = ok && map_write_u8(f, e->is_static ? 1u : 0u);
        ok = ok && map_write_f32(f, e->mass);
        ok = ok && map_write_f32(f, e->restitution);
        ok = ok && map_write_f32(f, e->friction);
    }

    /* v2 Point Lights (explicit fields including disable_shadows) */
    ok = ok && map_write_u32(f, map->light_count);
    for (u32 i = 0; i < map->light_count && ok; ++i) {
        const rmj_pt_light* l = &map->lights[i];
        ok = ok && map_write_all(f, &l->pos, sizeof(l->pos));
        ok = ok && map_write_f32(f, l->radius);
        ok = ok && map_write_all(f, &l->color, sizeof(l->color));
        ok = ok && map_write_f32(f, l->intensity);
        ok = ok && map_write_u8(f, l->disable_shadows ? 1u : 0u);
    }

    /* v2 NPC Spawns */
    ok = ok && map_write_u32(f, map->npc_spawn_count);
    for (u32 i = 0; i < map->npc_spawn_count && ok; ++i) {
        const rmj_map_npc_spawn* s = &map->npc_spawns[i];
        ok = ok && map_write_all(f, s->name, sizeof(s->name));
        ok = ok && map_write_u32(f, s->faction);
        ok = ok && map_write_all(f, &s->pos, sizeof(s->pos));
        ok = ok && map_write_f32(f, s->yaw_rad);
        ok = ok && map_write_all(f, &s->patrol_a, sizeof(s->patrol_a));
        ok = ok && map_write_all(f, &s->patrol_b, sizeof(s->patrol_b));
        ok = ok && map_write_u32(f, s->archetype);
    }

    /* Optional trailing MSH1 chunk for custom imported meshes + entity custom_mesh_id mappings */
    if (ok && map->custom_mesh_count > 0u) {
        ok = ok && map_write_u32(f, 0x3148534Du);
        ok = ok && map_write_u32(f, map->custom_mesh_count);
        for (u32 i = 0; i < map->custom_mesh_count && ok; ++i) {
            const rmj_mesh_asset* cm = &map->custom_meshes[i];
            ok = ok && map_write_u32(f, cm->id);
            ok = ok && map_write_all(f, cm->name, sizeof(cm->name));
            ok = ok && map_write_all(f, cm->source_path, sizeof(cm->source_path));
            ok = ok && map_write_all(f, &cm->bounds, sizeof(cm->bounds));
            ok = ok && map_write_u32(f, cm->vertex_count);
            ok = ok && map_write_u32(f, cm->index_count);
            if (cm->vertex_count > 0u) {
                ok = ok && map_write_all(f, cm->vertices, (size_t)cm->vertex_count * sizeof(rmj_vertex));
            }
            if (cm->index_count > 0u) {
                ok = ok && map_write_all(f, cm->indices, (size_t)cm->index_count * sizeof(u32));
            }
        }
        ok = ok && map_write_u32(f, map->entity_count);
        for (u32 i = 0; i < map->entity_count && ok; ++i) {
            ok = ok && map_write_u32(f, map->entities[i].custom_mesh_id);
        }
    }

    /* Optional trailing ATM1 atmosphere + biome chunk */
    if (ok) {
        ok = ok && map_write_u32(f, 0x314D5441u);
        ok = ok && map_write_f32(f, map->sun_intensity);
        ok = ok && map_write_f32(f, map->sun_azimuth_deg);
        ok = ok && map_write_f32(f, map->fog_density);
        ok = ok && map_write_f32(f, map->cloud_coverage);
        ok = ok && map_write_u32(f, map->biome);
        ok = ok && map_write_u8(f, map->auto_day_cycle ? 1u : 0u);
    }

    /* Optional trailing HER1 hierarchy & editor visibility chunk (backward-compatible) */
    if (ok && map->entity_count > 0u) {
        ok = ok && map_write_u32(f, 0x31524548u);
        ok = ok && map_write_u32(f, map->entity_count);
        for (u32 i = 0; i < map->entity_count && ok; ++i) {
            ok = ok && map_write_u32(f, map->entities[i].parent_id);
            ok = ok && map_write_u8(f, map->entities[i].editor_hidden ? 1u : 0u);
        }
    }

    fclose(f);
    return ok;
}

rmj_map* rmj_map_load(const char* filepath) {
    if (!filepath) return NULL;
    FILE* f = fopen(filepath, "rb");
    if (!f) return NULL;

    u32 magic = 0, ver = 0;
    if (!map_read_u32(f, &magic) || magic != RMJ_MAP_MAGIC ||
        !map_read_u32(f, &ver) || (ver != RMJ_MAP_VERSION_V1 && ver != RMJ_MAP_VERSION)) {
        fclose(f);
        return NULL;
    }

    rmj_map* map = rmj_map_create("loaded");
    if (!map) { fclose(f); return NULL; }

    if (!map_read_all(f, map->name, sizeof(map->name)) ||
        !map_read_all(f, &map->world_bounds, sizeof(map->world_bounds)) ||
        !map_read_f32(f, &map->time_of_day_hours)) {
        rmj_map_destroy(map); fclose(f); return NULL;
    }
    map->name[RMJ_MAX_MAP_NAME - 1] = '\0';

    u32 gx = 0, gz = 0;
    f32 cs = 1.0f;
    rmj_vec3 torg = {0};
    if (!map_read_u32(f, &gx) || !map_read_u32(f, &gz) ||
        !map_read_f32(f, &cs) || !map_read_all(f, &torg, sizeof(rmj_vec3)) ||
        gx > RMJ_MAP_MAX_GRID || gz > RMJ_MAP_MAX_GRID ||
        (u64)gx * (u64)gz > (u64)RMJ_MAP_MAX_GRID * RMJ_MAP_MAX_GRID) {
        rmj_map_destroy(map); fclose(f); return NULL;
    }
    if (gx >= 2 && gz >= 2) {
        if (!rmj_map_init_terrain(map, gx, gz, cs > 0.01f ? cs : 1.0f, torg) ||
            !map_read_all(f, map->terrain.heights, (size_t)gx * gz * sizeof(f32))) {
            rmj_map_destroy(map); fclose(f); return NULL;
        }
        rebuild_terrain_mesh(map);
    }

    for (u32 i = 0; i < RMJ_MAX_NAV_LAYERS; ++i) {
        u32 nw = 0, nh = 0;
        f32 ncs = 1.0f;
        rmj_vec3 norg = {0};
        if (!map_read_u32(f, &nw) || !map_read_u32(f, &nh) ||
            !map_read_f32(f, &ncs) || !map_read_all(f, &norg, sizeof(rmj_vec3)) ||
            nw > RMJ_MAP_MAX_GRID || nh > RMJ_MAP_MAX_GRID ||
            (u64)nw * (u64)nh > (u64)RMJ_MAP_MAX_GRID * RMJ_MAP_MAX_GRID ||
            (nw > 0 && nh > 0 && (!isfinite(ncs) || ncs <= 0.0f))) {
            rmj_map_destroy(map); fclose(f); return NULL;
        }
        if (nw > 0 && nh > 0) {
            map->nav_layers[i].width = nw;
            map->nav_layers[i].height = nh;
            map->nav_layers[i].cell_size = ncs;
            map->nav_layers[i].origin = norg;
            map->nav_layers[i].cost = (u8*)rmj_alloc(RMJ_MEM_WORLD, (size_t)nw * nh);
            if (!map->nav_layers[i].cost || !map_read_all(f, map->nav_layers[i].cost, (size_t)nw * nh)) {
                rmj_map_destroy(map); fclose(f); return NULL;
            }
        }
    }

    if (ver >= 2u) {
        u32 tcnt = 0;
        if (!map_read_u32(f, &tcnt) || tcnt > RMJ_MAP_MAX_TEXTURES) {
            rmj_map_destroy(map); fclose(f); return NULL;
        }
        for (u32 i = 0; i < tcnt; ++i) {
            rmj_texture_asset ta;
            memset(&ta, 0, sizeof(ta));
            u32 ch = 0, pr = 0, has_px = 0;
            if (!map_read_u32(f, &ta.id) ||
                !map_read_all(f, ta.name, sizeof(ta.name)) ||
                !map_read_all(f, ta.source_path, sizeof(ta.source_path)) ||
                !map_read_u32(f, &ch) || !map_read_u32(f, &pr) ||
                !map_read_u32(f, &ta.width) || !map_read_u32(f, &ta.height) ||
                !map_read_u32(f, &has_px) ||
                ta.width > RMJ_TEX_MAX_DIM || ta.height > RMJ_TEX_MAX_DIM) {
                rmj_map_destroy(map); fclose(f); return NULL;
            }
            ta.name[RMJ_TEX_NAME_LEN - 1] = '\0';
            ta.source_path[RMJ_TEX_PATH_LEN - 1] = '\0';
            ta.channel = (ch <= (u32)RMJ_TEX_CHAN_EMISSIVE) ? (rmj_tex_channel_kind)ch : RMJ_TEX_CHAN_ALBEDO;
            ta.preset = (pr < (u32)RMJ_TEX_PRESET_COUNT) ? (rmj_tex_preset)pr : RMJ_TEX_PRESET_NONE;
            if (has_px && ta.width > 0 && ta.height > 0) {
                static const size_t MAX_TOTAL_TEX_BYTES = 512ULL * 1024ULL * 1024ULL;
                size_t total_so_far = 0;
                for (u32 ti = 0; ti < map->texture_count; ++ti) {
                    if (map->textures[ti].rgba8) {
                        total_so_far += (size_t)map->textures[ti].width * (size_t)map->textures[ti].height * 4u;
                    }
                }
                size_t bytes = (size_t)ta.width * (size_t)ta.height * 4u;
                if (bytes > MAX_TOTAL_TEX_BYTES || total_so_far > MAX_TOTAL_TEX_BYTES - bytes) {
                    rmj_map_destroy(map); fclose(f); return NULL;
                }
                ta.rgba8 = (u8*)rmj_alloc(RMJ_MEM_RENDER, bytes);
                if (!ta.rgba8 || !map_read_all(f, ta.rgba8, bytes)) {
                    rmj_tex_asset_free(&ta);
                    rmj_map_destroy(map); fclose(f); return NULL;
                }
            }
            u32 added_id = rmj_map_add_texture(map, &ta);
            rmj_tex_asset_free(&ta);
            if (added_id == 0) { rmj_map_destroy(map); fclose(f); return NULL; }
        }
    }

    u32 cnt = 0;
    if (!map_read_u32(f, &cnt) || cnt > RMJ_MAP_MAX_MATERIALS) {
        rmj_map_destroy(map); fclose(f); return NULL;
    }
    for (u32 i = 0; i < cnt; ++i) {
        rmj_material m;
        memset(&m, 0, sizeof(m));
        if (ver == RMJ_MAP_VERSION_V1) {
            if (!map_read_all(f, &m.albedo, sizeof(m.albedo)) ||
                !map_read_f32(f, &m.roughness) ||
                !map_read_all(f, &m.emission, sizeof(m.emission)) ||
                !map_read_f32(f, &m.metallic) ||
                !map_read_f32(f, &m.ior) ||
                !map_read_f32(f, &m.transmission)) {
                rmj_map_destroy(map); fclose(f); return NULL;
            }
            snprintf(m.name, sizeof(m.name), "Material_%u", i);
        } else {
            if (!map_read_all(f, m.name, sizeof(m.name)) ||
                !map_read_all(f, &m.albedo, sizeof(m.albedo)) ||
                !map_read_f32(f, &m.roughness) ||
                !map_read_all(f, &m.emission, sizeof(m.emission)) ||
                !map_read_f32(f, &m.metallic) ||
                !map_read_f32(f, &m.ior) ||
                !map_read_f32(f, &m.transmission) ||
                !map_read_u32(f, &m.albedo_tex_id) ||
                !map_read_u32(f, &m.normal_tex_id) ||
                !map_read_u32(f, &m.mr_tex_id) ||
                !map_read_u32(f, &m.ao_tex_id) ||
                !map_read_u32(f, &m.emissive_tex_id) ||
                !map_read_all(f, &m.uv_scale, sizeof(m.uv_scale))) {
                rmj_map_destroy(map); fclose(f); return NULL;
            }
            m.name[sizeof(m.name) - 1] = '\0';
        }
        rmj_map_add_material(map, &m);
    }

    if (!map_read_u32(f, &cnt) || cnt > RMJ_MAP_MAX_ENTITIES) {
        rmj_map_destroy(map); fclose(f); return NULL;
    }
    for (u32 i = 0; i < cnt; ++i) {
        rmj_map_entity e;
        memset(&e, 0, sizeof(e));
        if (ver == RMJ_MAP_VERSION_V1) {
            if (!map_read_all(f, &e, sizeof(e))) { rmj_map_destroy(map); fclose(f); return NULL; }
        } else {
            u32 mkind = 0;
            u8 hp = 0, st = 0;
            if (!map_read_u32(f, &e.id) ||
                !map_read_all(f, e.name, sizeof(e.name)) ||
                !map_read_u32(f, &mkind) ||
                !map_read_u32(f, &e.material_id) ||
                !map_read_all(f, &e.pos, sizeof(e.pos)) ||
                !map_read_all(f, &e.rot, sizeof(e.rot)) ||
                !map_read_all(f, &e.scale, sizeof(e.scale)) ||
                !map_read_u8(f, &hp) || !map_read_u8(f, &st) ||
                !map_read_f32(f, &e.mass) ||
                !map_read_f32(f, &e.restitution) ||
                !map_read_f32(f, &e.friction)) {
                rmj_map_destroy(map); fclose(f); return NULL;
            }
            e.mesh_kind = (mkind <= (u32)RMJ_MESH_BIPED_SKINNED) ? (rmj_entity_mesh_kind)mkind : RMJ_MESH_CUBE;
            e.has_physics = (hp != 0);
            e.is_static = (st != 0);
        }
        e.name[sizeof(e.name) - 1] = '\0';
        e.physics_body_id = 0;
        rmj_map_add_entity(map, &e);
    }

    if (!map_read_u32(f, &cnt) || cnt > RMJ_MAP_MAX_LIGHTS) {
        rmj_map_destroy(map); fclose(f); return NULL;
    }
    for (u32 i = 0; i < cnt; ++i) {
        rmj_pt_light l;
        memset(&l, 0, sizeof(l));
        if (ver == RMJ_MAP_VERSION_V1) {
            if (!map_read_all(f, &l.pos, sizeof(l.pos)) ||
                !map_read_f32(f, &l.radius) ||
                !map_read_all(f, &l.color, sizeof(l.color)) ||
                !map_read_f32(f, &l.intensity)) {
                rmj_map_destroy(map); fclose(f); return NULL;
            }
        } else {
            u8 dsh = 0;
            if (!map_read_all(f, &l.pos, sizeof(l.pos)) ||
                !map_read_f32(f, &l.radius) ||
                !map_read_all(f, &l.color, sizeof(l.color)) ||
                !map_read_f32(f, &l.intensity) ||
                !map_read_u8(f, &dsh)) {
                rmj_map_destroy(map); fclose(f); return NULL;
            }
            l.disable_shadows = (dsh != 0);
        }
        rmj_map_add_light(map, &l);
    }

    if (!map_read_u32(f, &cnt) || cnt > RMJ_MAP_MAX_NPCS) {
        rmj_map_destroy(map); fclose(f); return NULL;
    }
    for (u32 i = 0; i < cnt; ++i) {
        rmj_map_npc_spawn s;
        memset(&s, 0, sizeof(s));
        if (ver == RMJ_MAP_VERSION_V1) {
            if (!map_read_all(f, &s, sizeof(s))) { rmj_map_destroy(map); fclose(f); return NULL; }
        } else {
            if (!map_read_all(f, s.name, sizeof(s.name)) ||
                !map_read_u32(f, &s.faction) ||
                !map_read_all(f, &s.pos, sizeof(s.pos)) ||
                !map_read_f32(f, &s.yaw_rad) ||
                !map_read_all(f, &s.patrol_a, sizeof(s.patrol_a)) ||
                !map_read_all(f, &s.patrol_b, sizeof(s.patrol_b)) ||
                !map_read_u32(f, &s.archetype)) {
                rmj_map_destroy(map); fclose(f); return NULL;
            }
        }
        s.name[sizeof(s.name) - 1] = '\0';
        rmj_map_add_npc_spawn(map, &s);
    }

    /* Optional trailing MSH1 custom mesh chunk & ATM1 atmosphere metadata chunk */
    u32 chunk_magic = 0u;
    while (map_read_u32(f, &chunk_magic)) {
        if (chunk_magic == 0x3148534Du) {
            u32 mcnt = 0u;
            if (!map_read_u32(f, &mcnt) || mcnt > RMJ_MAX_CUSTOM_MESHES) {
                rmj_map_destroy(map); fclose(f); return NULL;
            }
            for (u32 i = 0; i < mcnt; ++i) {
                rmj_mesh_asset cm;
                memset(&cm, 0, sizeof(cm));
                if (!map_read_u32(f, &cm.id) ||
                    !map_read_all(f, cm.name, sizeof(cm.name)) ||
                    !map_read_all(f, cm.source_path, sizeof(cm.source_path)) ||
                    !map_read_all(f, &cm.bounds, sizeof(cm.bounds)) ||
                    !map_read_u32(f, &cm.vertex_count) ||
                    !map_read_u32(f, &cm.index_count) ||
                    cm.vertex_count > RMJ_MAX_MESH_VERTS ||
                    cm.index_count > RMJ_MAX_MESH_INDICES) {
                    rmj_map_destroy(map); fclose(f); return NULL;
                }
                cm.name[RMJ_MESH_NAME_LEN - 1] = '\0';
                cm.source_path[RMJ_MESH_PATH_LEN - 1] = '\0';
                if (cm.vertex_count > 0u) {
                    cm.vertices = (rmj_vertex*)rmj_alloc(RMJ_MEM_RENDER, (size_t)cm.vertex_count * sizeof(rmj_vertex));
                    if (!cm.vertices || !map_read_all(f, cm.vertices, (size_t)cm.vertex_count * sizeof(rmj_vertex))) {
                        rmj_mesh_asset_free(&cm);
                        rmj_map_destroy(map); fclose(f); return NULL;
                    }
                }
                if (cm.index_count > 0u) {
                    if ((cm.index_count % 3u) != 0u || cm.vertex_count == 0u) {
                        rmj_mesh_asset_free(&cm);
                        rmj_map_destroy(map); fclose(f); return NULL;
                    }
                    cm.indices = (u32*)rmj_alloc(RMJ_MEM_RENDER, (size_t)cm.index_count * sizeof(u32));
                    if (!cm.indices || !map_read_all(f, cm.indices, (size_t)cm.index_count * sizeof(u32))) {
                        rmj_mesh_asset_free(&cm);
                        rmj_map_destroy(map); fclose(f); return NULL;
                    }
                    for (u32 ki = 0; ki < cm.index_count; ++ki) {
                        if (cm.indices[ki] >= cm.vertex_count) {
                            rmj_mesh_asset_free(&cm);
                            rmj_map_destroy(map); fclose(f); return NULL;
                        }
                    }
                }
                u32 added_mid = rmj_map_add_mesh(map, &cm);
                rmj_mesh_asset_free(&cm);
                if (added_mid == 0u) {
                    rmj_map_destroy(map); fclose(f); return NULL;
                }
            }
            u32 ecnt = 0u;
            if (map_read_u32(f, &ecnt) && ecnt <= map->entity_count) {
                for (u32 i = 0; i < ecnt; ++i) {
                    u32 cm_id = 0u;
                    if (!map_read_u32(f, &cm_id)) {
                        rmj_map_destroy(map); fclose(f); return NULL;
                    }
                    map->entities[i].custom_mesh_id = cm_id;
                }
            }
        } else if (chunk_magic == 0x314D5441u) {
            u8 acyc = 0u;
            if (!map_read_f32(f, &map->sun_intensity) ||
                !map_read_f32(f, &map->sun_azimuth_deg) ||
                !map_read_f32(f, &map->fog_density) ||
                !map_read_f32(f, &map->cloud_coverage) ||
                !map_read_u32(f, &map->biome) ||
                !map_read_u8(f, &acyc)) {
                rmj_map_destroy(map); fclose(f); return NULL;
            }
            map->auto_day_cycle = (acyc != 0u);
        } else if (chunk_magic == 0x31524548u) {
            u32 ecnt = 0u;
            if (!map_read_u32(f, &ecnt) || ecnt != map->entity_count) {
                rmj_map_destroy(map); fclose(f); return NULL;
            }
            for (u32 i = 0; i < ecnt; ++i) {
                u32 pid = 0u;
                u8 hid = 0u;
                if (!map_read_u32(f, &pid) || !map_read_u8(f, &hid)) {
                    rmj_map_destroy(map); fclose(f); return NULL;
                }
                map->entities[i].parent_id = pid;
                map->entities[i].editor_hidden = (hid != 0u);
            }
        } else {
            break;
        }
    }

    fclose(f);
    return map;
}

static void configure_body_from_entity_with_map(const rmj_map* map, rmj_rigid_body* rb, const rmj_map_entity* ent) {
    rmj_vec3 local_center = {0.0f, 0.0f, 0.0f};
    rmj_vec3 scaled_ext = rmj_v3_scale(ent->scale, 0.5f);

    if (map && ent->custom_mesh_id > 0U) {
        const rmj_mesh_asset* cm = rmj_map_find_mesh(map, ent->custom_mesh_id);
        if (cm && cm->vertex_count > 0U) {
            local_center = rmj_v3_scale(rmj_v3_add(cm->bounds.min, cm->bounds.max), 0.5f);
            rmj_vec3 half_local = rmj_v3_scale(rmj_v3_sub(cm->bounds.max, cm->bounds.min), 0.5f);
            scaled_ext = (rmj_vec3){
                RMJ_MAX(0.05f, half_local.x * fabsf(ent->scale.x)),
                RMJ_MAX(0.05f, half_local.y * fabsf(ent->scale.y)),
                RMJ_MAX(0.05f, half_local.z * fabsf(ent->scale.z))
            };
        }
    }

    rmj_vec3 scaled_off = {
        local_center.x * ent->scale.x,
        local_center.y * ent->scale.y,
        local_center.z * ent->scale.z
    };
    rb->pos = rmj_v3_add(ent->pos, rmj_quat_rotate(ent->rot, scaled_off));
    rb->rot = ent->rot;
    rb->flags = ent->is_static ? RMJ_BODY_STATIC : RMJ_BODY_DYNAMIC;
    rb->mass = ent->mass > 0.0f ? ent->mass : 1.0f;
    rb->restitution = ent->restitution;
    rb->friction = ent->friction > 0.0f ? ent->friction : 0.6f;

    if (ent->mesh_kind == RMJ_MESH_PLANE && ent->custom_mesh_id == 0U) {
        rb->collider.type = RMJ_SHAPE_PLANE;
        rb->collider.data.plane.normal = rmj_quat_rotate(ent->rot, rmj_v3(0, 1, 0));
        rb->collider.data.plane.distance = rmj_v3_dot(rb->pos, rb->collider.data.plane.normal);
    } else if (ent->mesh_kind == RMJ_MESH_SPHERE && ent->custom_mesh_id == 0U) {
        rb->collider.type = RMJ_SHAPE_SPHERE;
        rb->collider.data.sphere.radius = 0.5f * RMJ_MAX(ent->scale.x, RMJ_MAX(ent->scale.y, ent->scale.z));
    } else if (ent->mesh_kind == RMJ_MESH_CAPSULE && ent->custom_mesh_id == 0U) {
        rb->collider.type = RMJ_SHAPE_CAPSULE;
        rb->collider.data.capsule.radius = 0.25f * ent->scale.x;
        rb->collider.data.capsule.half_height = 0.25f * ent->scale.y;
    } else if (ent->mesh_kind == RMJ_MESH_BIPED_SKINNED && ent->custom_mesh_id == 0U) {
        rb->collider.type = RMJ_SHAPE_CAPSULE;
        rb->collider.data.capsule.radius = 0.36f * RMJ_MAX(ent->scale.x, ent->scale.z);
        rb->collider.data.capsule.half_height = 0.58f * ent->scale.y;
    } else {
        rb->collider.type = RMJ_SHAPE_BOX;
        rb->collider.data.box.half_extents = scaled_ext;
    }
}

void rmj_map_populate_physics(rmj_map* map, rmj_physics_world* phys) {
    if (!map || !phys) return;
    for (u32 i = 0; i < map->entity_count; ++i) {
        rmj_map_entity* ent = &map->entities[i];
        if (!ent->has_physics) continue;
        rmj_rigid_body rb;
        memset(&rb, 0, sizeof(rb));
        configure_body_from_entity_with_map(map, &rb, ent);
        ent->physics_body_id = rmj_physics_add_body(phys, &rb);
    }
}

void rmj_map_sync_entity_to_physics_ex(const rmj_map* map, rmj_map_entity* ent, rmj_physics_world* phys) {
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
        configure_body_from_entity_with_map(map, &rb, ent);
        ent->physics_body_id = rmj_physics_add_body(phys, &rb);
        return;
    }
    rmj_rigid_body* rb = rmj_physics_get_body(phys, ent->physics_body_id);
    if (!rb) return;
    configure_body_from_entity_with_map(map, rb, ent);
    rb->vel = rmj_v3(0.0f, 0.0f, 0.0f);
    rb->ang_vel = rmj_v3(0.0f, 0.0f, 0.0f);
    rmj_physics_update_body(phys, ent->physics_body_id);
}

void rmj_map_sync_entity_to_physics(rmj_map_entity* ent, rmj_physics_world* phys) {
    rmj_map_sync_entity_to_physics_ex(NULL, ent, phys);
}

rmj_map* rmj_map_clone(const rmj_map* src) {
    if (!src) return NULL;
    rmj_map* dst = rmj_map_create(src->name);
    if (!dst) return NULL;
    dst->time_of_day_hours = src->time_of_day_hours;
    dst->sun_intensity = src->sun_intensity;
    dst->sun_azimuth_deg = src->sun_azimuth_deg;
    dst->fog_density = src->fog_density;
    dst->cloud_coverage = src->cloud_coverage;
    dst->auto_day_cycle = src->auto_day_cycle;
    dst->biome = src->biome;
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
    for (u32 i = 0; i < src->texture_count; ++i) rmj_map_add_texture(dst, &src->textures[i]);
    for (u32 i = 0; i < src->custom_mesh_count; ++i) rmj_map_add_mesh(dst, &src->custom_meshes[i]);
    for (u32 i = 0; i < src->material_count; ++i) rmj_map_add_material(dst, &src->materials[i]);
    for (u32 i = 0; i < src->entity_count; ++i) {
        rmj_map_entity copy = src->entities[i];
        copy.physics_body_id = 0;
        rmj_map_add_entity(dst, &copy);
    }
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
    sync_scene_meshes(map);
}

void rmj_map_sync_from_physics(rmj_map* map, const rmj_physics_world* phys) {
    if (!map || !phys) return;
    for (u32 i = 0; i < map->entity_count; ++i) {
        rmj_map_entity* ent = &map->entities[i];
        if (!ent->has_physics || ent->is_static || ent->physics_body_id == 0) continue;
        const rmj_rigid_body* rb = rmj_physics_get_body_const(phys, ent->physics_body_id);
        if (rb) {
            rmj_vec3 local_center = {0.0f, 0.0f, 0.0f};
            if (ent->custom_mesh_id > 0U) {
                const rmj_mesh_asset* cm = rmj_map_find_mesh(map, ent->custom_mesh_id);
                if (cm && cm->vertex_count > 0U) {
                    local_center = rmj_v3_scale(rmj_v3_add(cm->bounds.min, cm->bounds.max), 0.5f);
                }
            }
            rmj_vec3 scaled_off = {
                local_center.x * ent->scale.x,
                local_center.y * ent->scale.y,
                local_center.z * ent->scale.z
            };
            ent->pos = rmj_v3_sub(rb->pos, rmj_quat_rotate(rb->rot, scaled_off));
            ent->rot = rb->rot;
        }
    }
}

u32 rmj_map_collect_render_instances(const rmj_map* map, rmj_render_instance* out_instances, u32 max_instances) {
    if (!map || !out_instances || max_instances == 0) return 0;
    u32 count = 0;
    if (map->terrain_vert_count > 0 && count < max_instances) {
        u32 terrain_mat = 0;
        for (u32 m = 0; m < map->material_count; ++m) {
            if (strcmp(map->materials[m].name, "TerraGrassRock") == 0) {
                terrain_mat = m;
                break;
            }
        }
        out_instances[count++] = (rmj_render_instance){
            .mesh_id = RMJ_MESH_TERRAIN,
            .material_id = terrain_mat,
            .transform = rmj_mat4_translate(rmj_v3(0.0f, -0.02f, 0.0f)),
            .tint = {1, 1, 1, 1}
        };
    }
    for (u32 i = 0; i < map->entity_count && count < max_instances; ++i) {
        const rmj_map_entity* ent = &map->entities[i];
        if (ent->editor_hidden) continue;
        u32 mid = (u32)ent->mesh_kind;
        if (ent->custom_mesh_id > 0u) {
            i32 cidx = find_custom_mesh_index(map, ent->custom_mesh_id);
            if (cidx >= 0) mid = 6u + (u32)cidx;
        }
        out_instances[count++] = (rmj_render_instance){
            .mesh_id = mid,
            .material_id = ent->material_id,
            .transform = rmj_mat4_trs(ent->pos, ent->rot, ent->scale),
            .tint = {1, 1, 1, 1}
        };
    }
    return count;
}

static f32 map_hash2d(i32 x, i32 z, u32 seed) {
    u32 h = ((u32)x * 374761393u + (u32)z * 668265263u) ^ (seed * 2654435761u);
    h = (h ^ (h >> 13)) * 1274126177u;
    h ^= (h >> 16);
    return (f32)(h & 0xFFFFu) / 65535.0f;
}

static f32 map_vnoise(f32 x, f32 z, u32 seed) {
    i32 ix = (i32)floorf(x), iz = (i32)floorf(z);
    f32 fx = x - (f32)ix, fz = z - (f32)iz;
    f32 ux = fx * fx * (3.0f - 2.0f * fx);
    f32 uz = fz * fz * (3.0f - 2.0f * fz);
    f32 a = map_hash2d(ix, iz, seed);
    f32 b = map_hash2d(ix + 1, iz, seed);
    f32 c = map_hash2d(ix, iz + 1, seed);
    f32 d = map_hash2d(ix + 1, iz + 1, seed);
    return a + (b - a) * ux + (c - a) * uz + (a - b - c + d) * ux * uz;
}

static f32 map_fbm(f32 x, f32 z, u32 seed) {
    f32 sum = 0.0f, amp = 0.5f;
    for (int i = 0; i < 4; ++i) {
        sum += amp * map_vnoise(x, z, seed + (u32)i * 71u);
        x = x * 2.02f + 17.3f;
        z = z * 2.04f - 11.7f;
        amp *= 0.5f;
    }
    return sum;
}

u32 rmj_map_spawn_vehicle_prefab(
    rmj_map* map,
    rmj_physics_world* phys,
    rmj_vec3 pos,
    bool truck_mode,
    rmj_vehicle* out_veh,
    u32 out_wheel_entity_ids[4]
) {
    if (!map) return 0U;

    const char* bodyName = truck_mode ? "SM_OffroadTruck" : "SM_SportsCar";
    u32 bodyMeshId = 0U, wheelMeshId = 0U;
    for (u32 i = 0; i < map->custom_mesh_count; ++i) {
        if (strcmp(map->custom_meshes[i].name, bodyName) == 0) bodyMeshId = map->custom_meshes[i].id;
        if (strcmp(map->custom_meshes[i].name, "SM_CarWheel") == 0) wheelMeshId = map->custom_meshes[i].id;
    }
    if (bodyMeshId == 0U) {
        rmj_mesh_asset m;
        if (rmj_mesh_build_car_body(truck_mode, &m)) {
            bodyMeshId = rmj_map_add_mesh(map, &m);
            rmj_mesh_asset_free(&m);
        }
    }
    if (wheelMeshId == 0U) {
        rmj_mesh_asset wm;
        if (rmj_mesh_build_wheel(truck_mode ? 0.48f : 0.38f, truck_mode ? 0.34f : 0.28f, &wm)) {
            wheelMeshId = rmj_map_add_mesh(map, &wm);
            rmj_mesh_asset_free(&wm);
        }
    }

    u32 carMat = rmj_map_add_material(map, &(rmj_material){
        .name = "M_VehiclePaint",
        .albedo = truck_mode ? rmj_v3(0.22f, 0.48f, 0.78f) : rmj_v3(0.88f, 0.16f, 0.18f),
        .roughness = 0.22f, .metallic = 0.78f, .ior = 1.5f
    });
    u32 tireMat = rmj_map_add_material(map, &(rmj_material){
        .name = "M_VehicleTire", .albedo = {0.20f, 0.21f, 0.24f},
        .roughness = 0.78f, .metallic = 0.18f, .ior = 1.5f
    });

    f32 ty = RMJ_MAX(pos.y, rmj_map_sample_terrain_height(map, pos.x, pos.z) + (truck_mode ? 0.95f : 0.78f));
    rmj_map_entity ch = {0};
    snprintf(ch.name, sizeof(ch.name), "%s_%u", truck_mode ? "Offroad4x4" : "SportsCar", map->next_entity_id);
    ch.mesh_kind = RMJ_MESH_CUBE;
    ch.custom_mesh_id = bodyMeshId;
    ch.material_id = carMat;
    ch.pos = rmj_v3(pos.x, ty, pos.z);
    ch.rot = rmj_quat_identity();
    ch.scale = rmj_v3(1.0f, 1.0f, 1.0f);
    ch.has_physics = true;
    ch.is_static = false;
    ch.mass = truck_mode ? 1650.0f : 1180.0f;
    ch.restitution = 0.08f;
    ch.friction = 0.45f;
    u32 chId = rmj_map_add_entity(map, &ch);
    u32 chBodyId = 0U;
    if (phys) {
        for (u32 i = 0; i < map->entity_count; ++i) {
            if (map->entities[i].id == chId) {
                rmj_map_sync_entity_to_physics_ex(map, &map->entities[i], phys);
                chBodyId = map->entities[i].physics_body_id;
                break;
            }
        }
    }

    rmj_vehicle tempVeh;
    rmj_vehicle_init(&tempVeh, chBodyId, truck_mode);
    static const char* kWNames[4] = {"Wheel_FL", "Wheel_FR", "Wheel_RL", "Wheel_RR"};
    for (int w = 0; w < 4; ++w) {
        rmj_map_entity we = {0};
        snprintf(we.name, sizeof(we.name), "%s_%u", kWNames[w], chId);
        we.mesh_kind = RMJ_MESH_CUBE;
        we.custom_mesh_id = wheelMeshId;
        we.material_id = tireMat;
        we.pos = rmj_v3_add(ch.pos, tempVeh.wheels[w].local_offset);
        we.rot = rmj_quat_identity();
        we.scale = rmj_v3(1.0f, 1.0f, 1.0f);
        we.has_physics = false;
        we.is_static = false;
        we.parent_id = chId;
        u32 wid = rmj_map_add_entity(map, &we);
        if (out_wheel_entity_ids) out_wheel_entity_ids[w] = wid;
    }
    if (out_veh) *out_veh = tempVeh;
    return chId;
}

rmj_map* rmj_map_build_open_world(const char* name, u32 grid_size, f32 cell_size, u32 biome, u32 seed) {
    rmj_map* map = rmj_map_create(name && name[0] ? name : "OpenWorld_Level");
    if (!map) return NULL;
    u32 gs = (u32)RMJ_CLAMP((i32)grid_size, 24, 160);
    f32 cs = RMJ_CLAMP(cell_size, 1.5f, 12.0f);
    f32 half_span = 0.5f * (f32)(gs - 1U) * cs;

    map->biome = biome;
    map->world_bounds = (rmj_aabb){{-half_span - 40.0f, -60.0f, -half_span - 40.0f},
                                    { half_span + 40.0f, 220.0f,  half_span + 40.0f}};
    map->time_of_day_hours = (biome == 1U) ? 16.8f : (biome == 2U ? 19.6f : 14.5f);
    map->sun_azimuth_deg = (biome == 1U) ? 215.0f : 42.0f;
    map->fog_density = (biome == 2U) ? 0.34f : 0.22f;
    map->cloud_coverage = (biome == 1U) ? 0.18f : 0.42f;

    /* Biome PBR Palette */
    rmj_material mg = {
        .name = "TerraGrassRock",
        .albedo = (biome == 1U) ? rmj_v3(0.92f, 0.78f, 0.56f) : (biome == 2U ? rmj_v3(0.24f, 0.26f, 0.30f) : rmj_v3(0.88f, 0.94f, 0.86f)),
        .roughness = (biome == 2U) ? 0.72f : 0.88f, .metallic = 0.04f, .ior = 1.5f, .uv_scale = {32.0f, 32.0f}
    };
    u32 mat_ground = rmj_map_add_material(map, &mg);
    u32 mat_road = rmj_map_add_material(map, &(rmj_material){
        .name = "HighwayRoad", .albedo = {0.26f, 0.28f, 0.32f},
        .roughness = 0.76f, .metallic = 0.08f, .ior = 1.5f, .uv_scale = {14.0f, 14.0f}
    });
    u32 mat_struct = rmj_map_add_material(map, &(rmj_material){
        .name = "ArchitecturalConcrete",
        .albedo = (biome == 1U) ? rmj_v3(0.82f, 0.62f, 0.42f) : rmj_v3(0.68f, 0.72f, 0.78f),
        .roughness = 0.64f, .metallic = (biome == 2U) ? 0.45f : 0.10f, .ior = 1.5f, .uv_scale = {2.0f, 2.0f}
    });
    u32 mat_foliage = rmj_map_add_material(map, &(rmj_material){
        .name = "OrganicFoliage", .albedo = {0.82f, 0.92f, 0.82f},
        .roughness = 0.82f, .metallic = 0.0f, .ior = 1.45f
    });
    u32 mat_gold = rmj_map_add_material(map, &(rmj_material){
        .name = "BrushedMetal", .albedo = {0.92f, 0.78f, 0.34f},
        .roughness = 0.24f, .metallic = 0.92f, .ior = 2.4f
    });
    u32 mat_neon = rmj_map_add_material(map, &(rmj_material){
        .name = "NeonBeacon", .albedo = {0.35f, 0.88f, 1.0f},
        .roughness = 0.18f, .emission = {2.5f, 6.2f, 8.0f}, .ior = 1.5f
    });
    if (biome != 1U) {
        rmj_map_apply_pbr_preset(map, mat_ground, biome == 2U ? RMJ_TEX_PRESET_SLATE_STONE : RMJ_TEX_PRESET_TERRA_GRASS_ROCK, 128u);
    }
    rmj_map_apply_pbr_preset(map, mat_road, RMJ_TEX_PRESET_SLATE_STONE, 128u);
    rmj_map_apply_pbr_preset(map, mat_struct, biome == 1U ? RMJ_TEX_PRESET_RED_BRICK : RMJ_TEX_PRESET_BRUSHED_STEEL, 128u);

    /* Ensure TerraGrassRock name match for terrain instance auto-binding */
    snprintf(map->materials[mat_ground].name, sizeof(map->materials[mat_ground].name), "TerraGrassRock");

    /* Generate Vast Multi-Octave Terrain with Flattened Highway & Central Plaza */
    rmj_map_init_terrain(map, gs, gs, cs, rmj_v3(-half_span, 0.0f, -half_span));
    for (u32 z = 0; z < gs; ++z) {
        for (u32 x = 0; x < gs; ++x) {
            f32 wx = map->terrain.origin.x + (f32)x * cs;
            f32 wz = map->terrain.origin.z + (f32)z * cs;
            f32 h = 0.0f;
            if (biome == 0U) {
                /* Alpine Valley + Rolling Ridges */
                f32 ridge = map_fbm(wx * 0.015f, wz * 0.015f, seed);
                h = (ridge - 0.35f) * 26.0f + sinf(wx * 0.03f) * cosf(wz * 0.03f) * 4.5f;
            } else if (biome == 1U) {
                /* Desert Wind-Carved Dunes + Mesas */
                f32 dune = sinf(wx * 0.055f + map_fbm(wx * 0.02f, wz * 0.02f, seed) * 3.2f);
                h = dune * 4.2f + (map_fbm(wx * 0.012f, wz * 0.012f, seed + 19u) - 0.4f) * 14.0f;
            } else if (biome == 2U) {
                /* Cyber City: Flat Urban Grid with Perimeter Hills */
                f32 edge = RMJ_MAX(fabsf(wx), fabsf(wz)) / RMJ_MAX(half_span, 1.0f);
                h = (edge > 0.72f) ? (edge - 0.72f) * 35.0f * map_fbm(wx * 0.04f, wz * 0.04f, seed) : 0.0f;
            } else {
                h = 0.0f;
            }
            /* Carve smooth flat proving plaza & cross-roads around origin & main highway */
            f32 rCenter = sqrtf(wx * wx + wz * wz);
            f32 plazaMask = RMJ_CLAMP((rCenter - 22.0f) / 26.0f, 0.0f, 1.0f);
            f32 roadMask = RMJ_CLAMP((RMJ_MIN(fabsf(wx), fabsf(wz)) - 6.0f) / 14.0f, 0.0f, 1.0f);
            map->terrain.heights[z * gs + x] = h * plazaMask * (0.25f + 0.75f * roadMask);
        }
    }
    rmj_map_rebuild_terrain_mesh(map);
    rmj_map_init_nav_layers(map, 64, 64, RMJ_MAX(2.0f, (half_span * 2.0f) / 64.0f), rmj_v3(-half_span, 0.0f, -half_span));

    /* Build shared custom asset meshes */
    u32 pineId = 0U, oakId = 0U, rockId = 0U, rampId = 0U, bridgeId = 0U, towerId = 0U;
    {
        rmj_mesh_asset m;
        if (rmj_mesh_build_tree(true, 7.5f, &m))  { pineId = rmj_map_add_mesh(map, &m); rmj_mesh_asset_free(&m); }
        if (rmj_mesh_build_tree(false, 6.2f, &m)) { oakId  = rmj_map_add_mesh(map, &m); rmj_mesh_asset_free(&m); }
        if (rmj_mesh_build_boulder(2.4f, seed, &m)){ rockId = rmj_map_add_mesh(map, &m); rmj_mesh_asset_free(&m); }
        if (rmj_mesh_build_ramp(6.5f, 3.2f, 14.0f, &m)) { rampId = rmj_map_add_mesh(map, &m); rmj_mesh_asset_free(&m); }
        if (rmj_mesh_build_bridge(8.0f, 26.0f, &m))     { bridgeId = rmj_map_add_mesh(map, &m); rmj_mesh_asset_free(&m); }
        if (rmj_mesh_build_tower(10.0f, 28.0f, 4U, &m)) { towerId = rmj_map_add_mesh(map, &m); rmj_mesh_asset_free(&m); }
    }

    /* Central Proving Roadway & Overpass Bridge + Stunt Ramps */
    rmj_map_add_entity(map, &(rmj_map_entity){
        .name = "MainHighway_NS", .mesh_kind = RMJ_MESH_PLANE, .material_id = mat_road,
        .pos = {0.0f, 0.03f, 0.0f}, .rot = rmj_quat_identity(), .scale = {10.0f, 1.0f, half_span * 1.4f},
        .has_physics = true, .is_static = true
    });
    rmj_map_add_entity(map, &(rmj_map_entity){
        .name = "MainHighway_EW", .mesh_kind = RMJ_MESH_PLANE, .material_id = mat_road,
        .pos = {0.0f, 0.04f, 0.0f}, .rot = rmj_quat_identity(), .scale = {half_span * 1.4f, 1.0f, 10.0f},
        .has_physics = true, .is_static = true
    });
    if (rampId > 0U) {
        rmj_map_add_entity(map, &(rmj_map_entity){
            .name = "StuntRamp_North", .mesh_kind = RMJ_MESH_CUBE, .custom_mesh_id = rampId, .material_id = mat_road,
            .pos = {0.0f, 0.0f, -26.0f}, .rot = rmj_quat_identity(), .scale = {1, 1, 1},
            .has_physics = true, .is_static = true
        });
        rmj_map_add_entity(map, &(rmj_map_entity){
            .name = "StuntRamp_East", .mesh_kind = RMJ_MESH_CUBE, .custom_mesh_id = rampId, .material_id = mat_road,
            .pos = {26.0f, 0.0f, 0.0f}, .rot = rmj_quat_from_axis_angle(rmj_v3(0, 1, 0), RMJ_PI * 0.5f), .scale = {1, 1, 1},
            .has_physics = true, .is_static = true
        });
    }
    if (bridgeId > 0U) {
        rmj_map_add_entity(map, &(rmj_map_entity){
            .name = "HighwayOverpass", .mesh_kind = RMJ_MESH_CUBE, .custom_mesh_id = bridgeId, .material_id = mat_struct,
            .pos = {0.0f, 0.0f, -52.0f}, .rot = rmj_quat_identity(), .scale = {1, 1, 1},
            .has_physics = true, .is_static = true
        });
    }

    /* Architectural Towers / Landmarks + City Block Skyline */
    u32 towerCount = (biome == 2U) ? 14U : 5U;
    for (u32 t = 0; t < towerCount && towerId > 0U; ++t) {
        f32 ang = ((f32)t / (f32)towerCount) * 2.0f * RMJ_PI + (f32)(seed % 17U) * 0.2f;
        f32 rad = (biome == 2U) ? (30.0f + (f32)(t % 3U) * 24.0f) : RMJ_MIN(half_span * 0.55f, 45.0f + (f32)t * 14.0f);
        f32 px = cosf(ang) * rad;
        f32 pz = sinf(ang) * rad;
        if (fabsf(px) < 10.0f) px += 14.0f;
        if (fabsf(pz) < 10.0f) pz += 14.0f;
        f32 py = rmj_map_sample_terrain_height(map, px, pz);
        rmj_map_entity tw = {0};
        snprintf(tw.name, sizeof(tw.name), "LandmarkTower_%u", t);
        tw.mesh_kind = RMJ_MESH_CUBE;
        tw.custom_mesh_id = towerId;
        tw.material_id = (t % 3U == 0) ? mat_gold : mat_struct;
        tw.pos = rmj_v3(px, py, pz);
        tw.rot = rmj_quat_from_axis_angle(rmj_v3(0, 1, 0), ang);
        f32 sc = 0.8f + map_hash2d((i32)t, 7, seed) * 0.9f;
        tw.scale = rmj_v3(sc, sc * (biome == 2U ? 1.4f : 0.9f), sc);
        tw.has_physics = true;
        tw.is_static = true;
        rmj_map_add_entity(map, &tw);
    }

    /* Scatter Organic Trees & Cliff Boulders across the Open World */
    u32 propCount = (biome == 2U) ? 24U : 56U;
    for (u32 p = 0; p < propCount; ++p) {
        f32 rx = (map_hash2d((i32)p, 11, seed) * 2.0f - 1.0f) * (half_span * 0.82f);
        f32 rz = (map_hash2d((i32)p, 29, seed) * 2.0f - 1.0f) * (half_span * 0.82f);
        if (fabsf(rx) < 11.0f || fabsf(rz) < 11.0f) continue;
        f32 ry = rmj_map_sample_terrain_height(map, rx, rz);
        bool isRock = (biome == 1U) || (p % 4U == 0);
        rmj_map_entity pe = {0};
        snprintf(pe.name, sizeof(pe.name), "%s_%u", isRock ? "Boulder" : "Tree", p);
        pe.mesh_kind = RMJ_MESH_CUBE;
        pe.custom_mesh_id = isRock ? rockId : ((p % 2U == 0) ? pineId : oakId);
        pe.material_id = isRock ? mat_struct : mat_foliage;
        pe.pos = rmj_v3(rx, isRock ? (ry + 0.35f) : ry, rz);
        pe.rot = rmj_quat_from_axis_angle(rmj_v3(0, 1, 0), map_hash2d((i32)p, 43, seed) * 6.28f);
        f32 ps = 0.75f + map_hash2d((i32)p, 59, seed) * 0.85f;
        pe.scale = rmj_v3(ps, ps, ps);
        pe.has_physics = isRock;
        pe.is_static = true;
        rmj_map_add_entity(map, &pe);
    }

    /* Dynamic Physics Destructible Crates Stack + Drivable Cars */
    for (int i = 0; i < 6; ++i) {
        rmj_map_entity cr = {0};
        snprintf(cr.name, sizeof(cr.name), "TargetCrate_%d", i);
        cr.mesh_kind = RMJ_MESH_CUBE;
        cr.material_id = (i % 2 == 0) ? mat_gold : mat_struct;
        cr.pos = rmj_v3(-2.0f + (f32)(i % 3) * 1.1f, 0.6f + (f32)(i / 3) * 1.1f, -15.0f);
        cr.rot = rmj_quat_identity();
        cr.scale = rmj_v3(1.0f, 1.0f, 1.0f);
        cr.has_physics = true;
        cr.is_static = false;
        cr.mass = 2.5f;
        cr.restitution = 0.25f;
        cr.friction = 0.65f;
        rmj_map_add_entity(map, &cr);
    }

    rmj_map_spawn_vehicle_prefab(map, NULL, rmj_v3(-4.5f, 0.0f, 4.0f), false, NULL, NULL);
    rmj_map_spawn_vehicle_prefab(map, NULL, rmj_v3(5.5f, 0.0f, 6.0f), true, NULL, NULL);

    /* Lighting Beacons along Main Plaza */
    rmj_map_add_light(map, &(rmj_pt_light){.pos = {0.0f, 7.0f, 0.0f}, .radius = 1.0f, .color = {1.0f, 0.92f, 0.80f}, .intensity = 42.0f});
    rmj_map_add_light(map, &(rmj_pt_light){.pos = {-12.0f, 6.0f, -18.0f}, .radius = 0.8f, .color = {0.42f, 0.80f, 1.0f}, .intensity = 34.0f});
    (void)mat_neon;

    /* NPC Squads across Open World */
    rmj_map_add_npc_spawn(map, &(rmj_map_npc_spawn){
        .name = "plaza_guard_1", .faction = 1, .pos = {-8.0f, 0.9f, -6.0f}, .yaw_rad = 0.2f,
        .patrol_a = {-8.0f, 0.9f, -6.0f}, .patrol_b = {8.0f, 0.9f, -6.0f}, .archetype = 0
    });
    rmj_map_add_npc_spawn(map, &(rmj_map_npc_spawn){
        .name = "highway_scout", .faction = 2, .pos = {14.0f, 0.9f, -28.0f}, .yaw_rad = 1.5f,
        .patrol_a = {14.0f, 0.9f, -28.0f}, .patrol_b = {26.0f, 0.9f, -28.0f}, .archetype = 1
    });
    rmj_map_add_npc_spawn(map, &(rmj_map_npc_spawn){
        .name = "explorer_npc", .faction = 3, .pos = {9.0f, 0.9f, 10.0f}, .yaw_rad = -0.8f,
        .patrol_a = {9.0f, 0.9f, 10.0f}, .patrol_b = {-9.0f, 0.9f, 10.0f}, .archetype = 2
    });
    return map;
}

u32 rmj_map_merge_sublevel(rmj_map* dst, const rmj_map* src, rmj_vec3 offset, rmj_physics_world* phys) {
    if (!dst || !src) return 0U;

    /* Remap texture IDs */
    u32* tex_ids = src->texture_count > 0 ? (u32*)rmj_calloc(RMJ_MEM_WORLD, src->texture_count, sizeof(u32)) : NULL;
    u32* tex_old = src->texture_count > 0 ? (u32*)rmj_calloc(RMJ_MEM_WORLD, src->texture_count, sizeof(u32)) : NULL;
    for (u32 i = 0; i < src->texture_count; ++i) {
        if (tex_old) tex_old[i] = src->textures[i].id;
        if (tex_ids) tex_ids[i] = rmj_map_add_texture(dst, &src->textures[i]);
    }

    /* Remap materials */
    u32* mat_map = src->material_count > 0 ? (u32*)rmj_calloc(RMJ_MEM_WORLD, src->material_count, sizeof(u32)) : NULL;
    for (u32 i = 0; i < src->material_count; ++i) {
        rmj_material m = src->materials[i];
        u32* fields[5] = {&m.albedo_tex_id, &m.normal_tex_id, &m.mr_tex_id, &m.ao_tex_id, &m.emissive_tex_id};
        for (int f = 0; f < 5; ++f) {
            if (*fields[f] != 0U && tex_old && tex_ids) {
                for (u32 t = 0; t < src->texture_count; ++t) {
                    if (tex_old[t] == *fields[f]) { *fields[f] = tex_ids[t]; break; }
                }
            }
        }
        if (mat_map) mat_map[i] = rmj_map_add_material(dst, &m);
    }

    /* Remap custom meshes */
    u32* mesh_ids = src->custom_mesh_count > 0 ? (u32*)rmj_calloc(RMJ_MEM_WORLD, src->custom_mesh_count, sizeof(u32)) : NULL;
    u32* mesh_old = src->custom_mesh_count > 0 ? (u32*)rmj_calloc(RMJ_MEM_WORLD, src->custom_mesh_count, sizeof(u32)) : NULL;
    for (u32 i = 0; i < src->custom_mesh_count; ++i) {
        if (mesh_old) mesh_old[i] = src->custom_meshes[i].id;
        if (mesh_ids) mesh_ids[i] = rmj_map_add_mesh(dst, &src->custom_meshes[i]);
    }

    u32 merged = 0U;
    for (u32 i = 0; i < src->entity_count; ++i) {
        rmj_map_entity e = src->entities[i];
        e.id = 0U;
        e.parent_id = 0U;
        e.physics_body_id = 0U;
        e.pos = rmj_v3_add(e.pos, offset);
        if (mat_map && e.material_id < src->material_count) e.material_id = mat_map[e.material_id];
        if (e.custom_mesh_id != 0U && mesh_old && mesh_ids) {
            for (u32 c = 0; c < src->custom_mesh_count; ++c) {
                if (mesh_old[c] == e.custom_mesh_id) { e.custom_mesh_id = mesh_ids[c]; break; }
            }
        }
        u32 nid = rmj_map_add_entity(dst, &e);
        if (nid != 0U) {
            merged++;
            if (phys) rmj_map_sync_entity_to_physics_ex(dst, &dst->entities[dst->entity_count - 1], phys);
        }
    }
    for (u32 i = 0; i < src->light_count; ++i) {
        rmj_pt_light l = src->lights[i];
        l.pos = rmj_v3_add(l.pos, offset);
        rmj_map_add_light(dst, &l);
    }
    for (u32 i = 0; i < src->npc_spawn_count; ++i) {
        rmj_map_npc_spawn sp = src->npc_spawns[i];
        sp.pos = rmj_v3_add(sp.pos, offset);
        sp.patrol_a = rmj_v3_add(sp.patrol_a, offset);
        sp.patrol_b = rmj_v3_add(sp.patrol_b, offset);
        rmj_map_add_npc_spawn(dst, &sp);
    }

    rmj_free(RMJ_MEM_WORLD, tex_ids);
    rmj_free(RMJ_MEM_WORLD, tex_old);
    rmj_free(RMJ_MEM_WORLD, mat_map);
    rmj_free(RMJ_MEM_WORLD, mesh_ids);
    rmj_free(RMJ_MEM_WORLD, mesh_old);
    return merged;
}
