#ifndef RAMANUJ_RENDER_SNAPSHOT_H
#define RAMANUJ_RENDER_SNAPSHOT_H

#include "../assets/assets.h"
#include "../core/alloc.h"
#include "../core/math.h"
#include "../ecs/ecs.h"
#include "../ecs/transform.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Immutable Render Snapshot (architecture/09_rendering_and_vulkan.md, ADR-003).
 *
 * Extracted once per frame at RMJ_SIM_PHASE_SNAPSHOT from ECS state using
 * interpolated world transforms (prev_world -> world). Rendering threads read
 * ONLY from the completed snapshot and never chase live ECS pointers.
 */

#define RMJ_RENDER_MAX_CSM_CASCADES 4U

typedef enum rmj_render_light_type {
    RMJ_LIGHT_DIRECTIONAL = 0,
    RMJ_LIGHT_POINT,
    RMJ_LIGHT_SPOT
} rmj_render_light_type;

typedef struct rmj_render_camera {
    rmj_vec3 position;
    rmj_quat rotation;
    rmj_f32  fov_y_rad;
    rmj_f32  aspect;
    rmj_f32  near_z;
    rmj_f32  far_z;      /* <= 0 selects infinite reverse-Z projection */
    bool     reverse_z;
    rmj_mat4 view;
    rmj_mat4 proj;
    rmj_mat4 view_proj;
    rmj_frustum frustum;
} rmj_render_camera;

typedef struct rmj_render_light {
    rmj_render_light_type type;
    rmj_vec3 position;
    rmj_vec3 direction; /* normalized, points along light travel */
    rmj_vec3 color;
    rmj_f32  intensity;
    rmj_f32  range;
    rmj_f32  inner_cone_cos;
    rmj_f32  outer_cone_cos;
    bool     cast_shadows;
} rmj_render_light;

typedef struct rmj_render_csm_cascade {
    rmj_f32  split_depth;
    rmj_mat4 light_vp;
} rmj_render_csm_cascade;

typedef struct rmj_render_draw_item {
    rmj_entity   entity;
    rmj_asset_id mesh_id;
    rmj_asset_id material_id;
    rmj_mat4     world;
    rmj_mat4     normal_mat;
    rmj_aabb     world_bounds;
    rmj_u32      sort_key;
    bool         casts_shadow;
} rmj_render_draw_item;

/* Built-in ECS renderable mesh component (config only; GPU mesh owned by renderer). */
typedef struct rmj_comp_mesh_renderer {
    rmj_asset_id mesh_id;
    rmj_asset_id material_id;
    rmj_aabb     local_bounds;
    bool         visible;
    bool         casts_shadow;
} rmj_comp_mesh_renderer;

typedef struct rmj_render_snapshot {
    rmj_u64                 frame_index;
    rmj_f32                 alpha;
    rmj_render_camera       camera;
    rmj_render_draw_item*   draws;
    rmj_u32                 draw_count;
    rmj_u32                 draw_cap;
    rmj_u32                 culled_count;
    rmj_render_light*       lights;
    rmj_u32                 light_count;
    rmj_u32                 light_cap;
    rmj_render_csm_cascade  cascades[RMJ_RENDER_MAX_CSM_CASCADES];
    rmj_u32                 cascade_count;
    rmj_asset_manager*      pinned_mgr; /* borrowed; must outlive snapshot unless reset() is called first */
    rmj_asset_h*            pinned_assets;
    rmj_u32                 pinned_count;
    rmj_u32                 pinned_cap;
    const rmj_allocator*    alloc;
} rmj_render_snapshot;

RMJ_API rmj_result  rmj_ecs_register_render_components(rmj_ecs_world* ecs, rmj_comp_id* out_mesh_id);
RMJ_API rmj_comp_id rmj_ecs_mesh_renderer_comp_id(const rmj_ecs_world* ecs);

RMJ_API rmj_result rmj_render_snapshot_init(rmj_render_snapshot* snap, const rmj_allocator* alloc,
                                            rmj_u32 draw_cap, rmj_u32 light_cap);
RMJ_API void       rmj_render_snapshot_destroy(rmj_render_snapshot* snap, const rmj_allocator* alloc);
RMJ_API void       rmj_render_snapshot_reset(rmj_render_snapshot* snap);

/* Build camera matrices & reverse-Z frustum cleanly. */
RMJ_API void rmj_render_camera_build(rmj_render_camera* cam);

/* Compute practical-split CSM cascades (lambda in [0..1]) for directional sunlight. */
RMJ_API void rmj_render_compute_csm(const rmj_render_camera* cam, rmj_vec3 sun_dir,
                                    rmj_f32 max_shadow_dist, rmj_u32 cascade_count,
                                    rmj_f32 lambda, rmj_render_csm_cascade out_cascades[RMJ_RENDER_MAX_CSM_CASCADES]);

/* Extract an immutable snapshot from ECS using interpolated prev_world->world transforms & frustum culling. */
RMJ_API rmj_result rmj_render_extract_snapshot(
    const rmj_ecs_world* ecs,
    const rmj_render_camera* camera,
    rmj_u64 frame_index,
    rmj_f32 alpha,
    rmj_render_snapshot* out_snap
);

/* Extract snapshot while acquiring refcount pins on referenced assets (released on reset/destroy). */
RMJ_API rmj_result rmj_render_extract_snapshot_pinned(
    const rmj_ecs_world* ecs,
    rmj_asset_manager* assets,
    const rmj_render_camera* camera,
    rmj_u64 frame_index,
    rmj_f32 alpha,
    rmj_render_snapshot* out_snap
);

/* Add light to snapshot (thread-safe only on caller-owned snapshot before publish). */
RMJ_API rmj_result rmj_render_snapshot_add_light(rmj_render_snapshot* snap, const rmj_render_light* light);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_SNAPSHOT_H */
