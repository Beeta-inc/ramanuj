#ifndef RAMANUJ_WORLD_MAP_H
#define RAMANUJ_WORLD_MAP_H

#include "../core/types.h"
#include "../render/rhi.h"
#include "../render/texture.h"
#include "../render/mesh.h"
#include "../physics/physics.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RMJ_MAP_MAGIC 0x4D4A4D52u /* "RMJM" */
#define RMJ_MAP_VERSION_V1 1u
#define RMJ_MAP_VERSION 2u
#define RMJ_MAX_MAP_NAME 64
#define RMJ_MAX_NAV_LAYERS 3

typedef enum rmj_entity_mesh_kind {
    RMJ_MESH_CUBE = 0,
    RMJ_MESH_SPHERE,
    RMJ_MESH_CAPSULE,
    RMJ_MESH_PLANE,
    RMJ_MESH_TERRAIN,
    RMJ_MESH_BIPED_SKINNED
} rmj_entity_mesh_kind;

typedef struct rmj_map_entity {
    u32 id;
    char name[32];
    rmj_entity_mesh_kind mesh_kind;
    u32 custom_mesh_id; /* 0 = use mesh_kind builtin, >0 = 1-based slot into custom_meshes */
    u32 material_id;
    rmj_vec3 pos;
    rmj_quat rot;
    rmj_vec3 scale;
    bool has_physics;
    bool is_static;
    f32 mass;
    f32 restitution;
    f32 friction;
    u32 physics_body_id; /* Runtime link into rmj_physics_world */
    u32 parent_id;       /* Optional parent entity id (0 = scene root) */
    bool editor_hidden;  /* Outliner eye visibility toggle (editor-only) */
} rmj_map_entity;

typedef struct rmj_map_npc_spawn {
    char name[32];
    u32 faction;
    rmj_vec3 pos;
    f32 yaw_rad;
    rmj_vec3 patrol_a;
    rmj_vec3 patrol_b;
    u32 archetype;
} rmj_map_npc_spawn;

typedef struct rmj_nav_layer {
    u32 width;
    u32 height;
    f32 cell_size;
    rmj_vec3 origin;
    u8* cost; /* 0 = blocked, 1..254 = traversal cost */
} rmj_nav_layer;

typedef struct rmj_terrain_data {
    u32 grid_x;
    u32 grid_z;
    f32 cell_size;
    rmj_vec3 origin;
    f32* heights; /* grid_x * grid_z */
} rmj_terrain_data;

typedef struct rmj_map {
    char name[RMJ_MAX_MAP_NAME];
    rmj_aabb world_bounds;
    f32 time_of_day_hours; /* 0..24 for lighting & NPC schedules */
    f32 sun_intensity;     /* <= 0: auto from time_of_day_hours, > 0: explicit sun intensity */
    f32 sun_azimuth_deg;   /* 0..360 sun orbital azimuth */
    f32 fog_density;       /* 0..1 horizon atmospheric scatter */
    f32 cloud_coverage;    /* 0..1 high-altitude cumulus coverage */
    bool auto_day_cycle;   /* advance sun continuously when playing */
    u32 biome;             /* 0=Alpine, 1=Desert, 2=CyberCity, 3=ProvingGrounds */

    rmj_terrain_data terrain;
    rmj_nav_layer nav_layers[RMJ_MAX_NAV_LAYERS];

    rmj_texture_asset* textures;
    u32 texture_count;
    u32 texture_capacity;
    u32 next_texture_id;

    rmj_material* materials;
    u32 material_count;
    u32 material_capacity;

    rmj_map_entity* entities;
    u32 entity_count;
    u32 entity_capacity;
    u32 next_entity_id;

    rmj_pt_light* lights;
    u32 light_count;
    u32 light_capacity;

    rmj_map_npc_spawn* npc_spawns;
    u32 npc_spawn_count;
    u32 npc_spawn_capacity;

    /* Built-in procedural primitive meshes + skinned biped + terrain + custom imported meshes */
    rmj_render_mesh builtin_meshes[6];
    rmj_mesh_asset biped_asset;
    rmj_mesh_asset* custom_meshes;
    u32 custom_mesh_count;
    u32 custom_mesh_capacity;
    u32 next_custom_mesh_id;
    rmj_render_mesh* scene_meshes;
    u32 scene_mesh_count;
    u32 scene_mesh_capacity;

    rmj_vertex* terrain_verts;
    u32 terrain_vert_count;
    u32* terrain_indices;
    u32 terrain_index_count;
} rmj_map;

rmj_map* rmj_map_create(const char* name);
void rmj_map_destroy(rmj_map* map);

/* Map Builder helpers */
u32 rmj_map_add_texture(rmj_map* map, const rmj_texture_asset* tex);
u32 rmj_map_add_texture_from_file(rmj_map* map, const char* name, const char* path, rmj_tex_channel_kind chan);
bool rmj_map_apply_pbr_preset(rmj_map* map, u32 mat_id, rmj_tex_preset preset, u32 tex_res);
const rmj_texture_asset* rmj_map_find_texture(const rmj_map* map, u32 tex_id);

u32 rmj_map_add_mesh(rmj_map* map, const rmj_mesh_asset* mesh);
u32 rmj_map_add_mesh_from_file(rmj_map* map, const char* path);
u32 rmj_map_generate_mesh_lod(rmj_map* map, u32 custom_mesh_id, f32 target_ratio);
const rmj_mesh_asset* rmj_map_find_mesh(const rmj_map* map, u32 custom_mesh_id);
const rmj_render_mesh* rmj_map_get_render_meshes(const rmj_map* map, u32* out_count);

u32 rmj_map_add_material(rmj_map* map, const rmj_material* mat);
u32 rmj_map_add_entity(rmj_map* map, const rmj_map_entity* ent);
u32 rmj_map_add_light(rmj_map* map, const rmj_pt_light* light);
u32 rmj_map_add_npc_spawn(rmj_map* map, const rmj_map_npc_spawn* spawn);
bool rmj_map_init_terrain(rmj_map* map, u32 gx, u32 gz, f32 cell_size, rmj_vec3 origin);
void rmj_map_rebuild_terrain_mesh(rmj_map* map);
f32 rmj_map_sample_terrain_height(const rmj_map* map, f32 x, f32 z);
bool rmj_map_init_nav_layers(rmj_map* map, u32 w, u32 h, f32 cell_size, rmj_vec3 origin);
u8 rmj_map_sample_nav_cost(const rmj_map* map, u32 layer_idx, rmj_vec3 world_pos);

/* Builds a rich Cornell-style + outdoor terrain + physics stack + multi-layer NPC demo world */
rmj_map* rmj_map_build_default_demo(void);

/* Procedural vast open-world generator (biome: 0=Alpine, 1=Desert, 2=CyberCity, 3=ProvingGrounds) */
rmj_map* rmj_map_build_open_world(const char* name, u32 grid_size, f32 cell_size, u32 biome, u32 seed);

/* Additive UE5 Sub-Level Streaming: merges src map actors, lights, NPCs, meshes & materials into dst at world offset */
u32 rmj_map_merge_sublevel(rmj_map* dst, const rmj_map* src, rmj_vec3 offset, rmj_physics_world* phys);

/* Spawn drivable 4-wheel Chaos vehicle + 4 visual wheel entities; returns chassis entity ID */
u32 rmj_map_spawn_vehicle_prefab(
    rmj_map* map,
    rmj_physics_world* phys,
    rmj_vec3 pos,
    bool truck_mode,
    rmj_vehicle* out_veh,
    u32 out_wheel_entity_ids[4]
);

/* Binary .rmjmap serialization (full map save/load, supports v1 & v2) */
bool rmj_map_save(const rmj_map* map, const char* filepath);
rmj_map* rmj_map_load(const char* filepath);
rmj_map* rmj_map_clone(const rmj_map* src);
bool rmj_map_remove_entity(rmj_map* map, u32 idx, rmj_physics_world* phys);
bool rmj_map_remove_light(rmj_map* map, u32 idx);
bool rmj_map_remove_npc_spawn(rmj_map* map, u32 idx);
void rmj_map_clear_terrain(rmj_map* map);

/* Populate physics world from map entities & terrain, and sync dynamic transforms back */
void rmj_map_populate_physics(rmj_map* map, rmj_physics_world* phys);
void rmj_map_sync_entity_to_physics(rmj_map_entity* ent, rmj_physics_world* phys);
void rmj_map_sync_entity_to_physics_ex(const rmj_map* map, rmj_map_entity* ent, rmj_physics_world* phys);
void rmj_map_sync_from_physics(rmj_map* map, const rmj_physics_world* phys);

/* Gather render instances for RHI */
u32 rmj_map_collect_render_instances(const rmj_map* map, rmj_render_instance* out_instances, u32 max_instances);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_WORLD_MAP_H */
