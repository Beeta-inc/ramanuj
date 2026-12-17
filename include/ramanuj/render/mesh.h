#ifndef RAMANUJ_RENDER_MESH_H
#define RAMANUJ_RENDER_MESH_H

#include "../core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RMJ_MESH_NAME_LEN    64
#define RMJ_MESH_PATH_LEN    256
#define RMJ_MAX_CUSTOM_MESHES 64u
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

/* Procedural articulated 7-bone humanoid character mesh (bind pose aligned with rmj_npc_bone_id) */
bool rmj_mesh_build_skinned_biped(rmj_mesh_asset* out_mesh);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_MESH_H */
