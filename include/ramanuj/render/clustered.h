#ifndef RAMANUJ_RENDER_CLUSTERED_H
#define RAMANUJ_RENDER_CLUSTERED_H

#include "../core/types.h"
#include "csm.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RMJ_CLUSTER_X 16U
#define RMJ_CLUSTER_Y 8U
#define RMJ_CLUSTER_Z 16U
#define RMJ_CLUSTER_COUNT (RMJ_CLUSTER_X * RMJ_CLUSTER_Y * RMJ_CLUSTER_Z)
#define RMJ_MAX_GPU_LIGHTS 128U
#define RMJ_CLUSTER_MAX_LIGHTS_PER_CELL 16U
#define RMJ_CLUSTER_MAX_INDICES (RMJ_CLUSTER_COUNT * 8U)

/* Forward-declared so clustered.h does not depend on full rhi.h */
struct rmj_pt_light;

typedef struct rmj_gpu_light {
    rmj_vec4 pos_radius;      /* xyz = world pos, w = radius */
    rmj_vec4 color_intensity; /* rgb = linear color, w = intensity */
} rmj_gpu_light;

typedef struct rmj_cluster_cell {
    u32 offset;
    u32 count;
} rmj_cluster_cell;

/* Matches std430 SSBO layout in Vulkan & OpenGL clustered PBR shaders */
typedef struct rmj_cluster_ssbo_data {
    u32 light_count;
    u32 cluster_x;
    u32 cluster_y;
    u32 cluster_z;
    rmj_gpu_light lights[RMJ_MAX_GPU_LIGHTS];
    rmj_cluster_cell cells[RMJ_CLUSTER_COUNT];
    u32 light_indices[RMJ_CLUSTER_MAX_INDICES];
    u32 total_assigned_indices;
    f32 near_z;
    f32 far_z;
    u32 _pad;
} rmj_cluster_ssbo_data;

typedef enum rmj_tonemap_op {
    RMJ_TONEMAP_ACES_FILMIC = 0,
    RMJ_TONEMAP_REINHARD    = 1,
    RMJ_TONEMAP_NONE        = 2
} rmj_tonemap_op;

typedef struct rmj_hdr_stats {
    f32 max_luminance;
    f32 avg_luminance;
    u64 hdr_pixels_above_1;
    rmj_tonemap_op active_op;
    f32 exposure;
} rmj_hdr_stats;

typedef struct rmj_pbr_surface {
    rmj_vec3 world_pos;
    rmj_vec3 world_normal;
    rmj_vec3 albedo;
    f32 roughness;
    f32 metallic;
    f32 ao;
    rmj_vec3 emission;
} rmj_pbr_surface;

void rmj_cluster_assign_lights(
    rmj_cluster_ssbo_data* out_grid,
    rmj_mat4 view,
    f32 fov_y_rad,
    f32 aspect,
    f32 near_z,
    f32 far_z,
    const struct rmj_pt_light* scene_lights,
    u32 scene_light_count
);

void rmj_cluster_lookup(
    const rmj_cluster_ssbo_data* grid,
    f32 norm_x,
    f32 norm_y,
    f32 view_z_pos,
    u32* out_offset,
    u32* out_count
);

/* Direct Cook-Torrance GGX PBR lighting evaluation shared with CPU/GL-SW parity path */
rmj_vec3 rmj_pbr_eval_radiance(
    const rmj_pbr_surface* surf,
    rmj_vec3 view_dir_ws,
    f32 view_z_pos,
    f32 norm_x,
    f32 norm_y,
    const rmj_csm_data* csm,
    const f32* const shadow_depths[RMJ_CSM_MAX_CASCADES],
    const rmj_pt_shadow_data* pt_shadows,
    const f32* pt_shadow_atlas,
    u32 pt_atlas_w,
    u32 pt_atlas_h,
    const rmj_cluster_ssbo_data* clusters
);

/* HDR tonemapping & sRGB encoding */
rmj_vec3 rmj_tonemap_apply(rmj_vec3 hdr_linear, rmj_tonemap_op op, f32 exposure);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_CLUSTERED_H */
