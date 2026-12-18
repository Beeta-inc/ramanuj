#ifndef RAMANUJ_RENDER_MESH_H
#define RAMANUJ_RENDER_MESH_H

#include "../core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RMJ_MESH_NAME_LEN    64
#define RMJ_MESH_PATH_LEN    256
#define RMJ_MAX_CUSTOM_MESHES 256u
#define RMJ_MAX_MESH_VERTS   262144u
#define RMJ_MAX_MESH_INDICES 786432u

typedef struct rmj_mesh_asset {
    u32 id; /* 1-based custom mesh asset ID */
    char name[RMJ_MESH_NAME_LEN];
    char source_path[RMJ_MESH_PATH_LEN];
    rmj_aabb bounds;
    rmj_vertex* vertices;
    u32 vertex_count;
    u32* indices;
    u32 index_count;
} rmj_mesh_asset;

void rmj_mesh_asset_free(rmj_mesh_asset* mesh);
bool rmj_mesh_asset_clone(rmj_mesh_asset* dst, const rmj_mesh_asset* src);
void rmj_mesh_recompute_bounds(rmj_mesh_asset* mesh);

/* Native C11 importers (zero external libraries) */
bool rmj_mesh_load_obj(const char* filepath, rmj_mesh_asset* out_mesh);
bool rmj_mesh_load_gltf(const char* filepath, rmj_mesh_asset* out_mesh);
bool rmj_mesh_load_file(const char* filepath, rmj_mesh_asset* out_mesh);

/* Post-transform vertex cache FIFO optimizer + vertex fetch compaction */
void rmj_mesh_optimize_vertex_cache(rmj_mesh_asset* mesh);

/* Spatial clustering LOD generator (target_ratio in [0.15, 0.90]) */
bool rmj_mesh_generate_lod(const rmj_mesh_asset* src, f32 target_ratio, rmj_mesh_asset* out_lod);

/* Parametric Procedural Mesh Generators (UV-mapped, smooth/flat normals, FIFO cache optimized) */
bool rmj_mesh_build_cylinder(f32 radius, f32 height, u32 segments, rmj_mesh_asset* out_mesh);
bool rmj_mesh_build_cone(f32 radius, f32 height, u32 segments, rmj_mesh_asset* out_mesh);
bool rmj_mesh_build_torus(f32 major_r, f32 minor_r, u32 major_seg, u32 minor_seg, rmj_mesh_asset* out_mesh);
bool rmj_mesh_build_stairs(f32 width, f32 height, f32 depth, u32 steps, rmj_mesh_asset* out_mesh);
bool rmj_mesh_build_arch(f32 width, f32 height, f32 thickness, u32 segments, rmj_mesh_asset* out_mesh);

/* MetaHuman / Articulated 7-Bone Humanoid Character Generator (aligned with rmj_npc_bone_id) */
typedef struct rmj_metahuman_dna {
    f32 height_scale;    /* 0.75 .. 1.30 (1.0 = ~1.80m) */
    f32 shoulder_width;  /* 0.75 .. 1.40 */
    f32 torso_bulk;      /* 0.75 .. 1.45 */
    f32 head_scale;      /* 0.80 .. 1.30 */
    f32 limb_thickness;  /* 0.75 .. 1.40 */
    u32 groom_style;     /* 0=Short, 1=Swept, 2=Crest, 3=Helmet/Visor */
    rmj_vec4 skin_color;
    rmj_vec4 jacket_color;
    rmj_vec4 trouser_color;
    rmj_vec4 hair_color;
    rmj_vec4 accent_color;
    char name[RMJ_MESH_NAME_LEN];
} rmj_metahuman_dna;

rmj_metahuman_dna rmj_metahuman_default_dna(void);
bool rmj_mesh_build_metahuman(const rmj_metahuman_dna* dna, rmj_mesh_asset* out_mesh);

/* Procedural articulated 7-bone humanoid character mesh (bind pose aligned with rmj_npc_bone_id) */
bool rmj_mesh_build_skinned_biped(rmj_mesh_asset* out_mesh);

/* Open-World & Vehicle Prefab Mesh Generators */
bool rmj_mesh_build_car_body(bool truck_mode, rmj_mesh_asset* out_mesh);
bool rmj_mesh_build_wheel(f32 radius, f32 width, rmj_mesh_asset* out_mesh);
bool rmj_mesh_build_tree(bool pine_mode, f32 height, rmj_mesh_asset* out_mesh);
bool rmj_mesh_build_boulder(f32 radius, u32 seed, rmj_mesh_asset* out_mesh);
bool rmj_mesh_build_ramp(f32 width, f32 height, f32 length, rmj_mesh_asset* out_mesh);
bool rmj_mesh_build_bridge(f32 width, f32 length, rmj_mesh_asset* out_mesh);
bool rmj_mesh_build_tower(f32 width, f32 height, u32 floors, rmj_mesh_asset* out_mesh);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_MESH_H */
