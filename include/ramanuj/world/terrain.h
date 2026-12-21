#ifndef RAMANUJ_WORLD_TERRAIN_H
#define RAMANUJ_WORLD_TERRAIN_H

#include "map.h"
#include "../lang/rlang.h"
#include "../render/rhi.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum rmj_terrain_erode_mode {
    RMJ_TERRAIN_ERODE_HYDRAULIC = 0,
    RMJ_TERRAIN_ERODE_THERMAL   = 1
} rmj_terrain_erode_mode;

typedef struct rmj_terrain_erode_params {
    rmj_terrain_erode_mode mode;
    u32 iterations;
    f32 rain_strength;
    f32 talus_tan;
    f32 rate;
    f32 sediment_cap;
    bool force_cpu;
} rmj_terrain_erode_params;

/* Evaluates a RamanujDSL 2D heightfield kernel (p: vec2 -> dual3|f32) onto map->terrain */
bool rmj_terrain_eval_lang(
    rmj_map* map,
    const rmj_lang_program* prog,
    const char* kernel_name,
    const rmj_lang_val* param_overrides
);

/* Runs ping-pong hydraulic or thermal erosion on GPU Compute (via RHI) or C11 fallback */
bool rmj_terrain_erode(
    rmj_map* map,
    rmj_rhi* rhi,
    const rmj_terrain_erode_params* params
);

/* Smoothly grades a Catmull-Rom road/riverbed spline with Hermite shoulder blending */
bool rmj_terrain_carve_spline(
    rmj_map* map,
    const rmj_vec3* ctrl_pts,
    u32 pt_count,
    f32 road_width,
    f32 shoulder_width,
    f32 embankment_height
);

/* 3D Surface-Nets isosurface extractor for .rmjlang 3D SDF caves, overhangs & arches */
bool rmj_terrain_build_sdf_mesh(
    const rmj_lang_program* prog,
    const char* kernel_name,
    const rmj_lang_val* param_overrides,
    rmj_aabb bounds,
    u32 nx,
    u32 ny,
    u32 nz,
    rmj_mesh_asset* out_mesh
);

/* Concentric camera-centered CDLOD clipmap ring geometry generator */
bool rmj_terrain_build_clipmap_mesh(
    const rmj_terrain_data* t,
    rmj_vec3 cam_pos,
    u32 ring_grid_n,
    u32 ring_count,
    f32 base_cell_size,
    rmj_mesh_asset* out_mesh
);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_WORLD_TERRAIN_H */
