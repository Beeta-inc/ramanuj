#ifndef RAMANUJ_RENDER_CSM_H
#define RAMANUJ_RENDER_CSM_H

#include "../core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RMJ_CSM_MAX_CASCADES 4
#define RMJ_CSM_DEFAULT_RES  512

typedef struct rmj_csm_data {
    u32 cascade_count;
    u32 shadow_res;
    f32 lambda;
    f32 depth_bias;
    f32 split_depths[RMJ_CSM_MAX_CASCADES];
    rmj_mat4 light_view_proj[RMJ_CSM_MAX_CASCADES];
    rmj_vec3 sun_dir;      /* Normalized direction TOWARD sun */
    rmj_vec3 sun_color;
    f32 sun_intensity;
} rmj_csm_data;

/* Compute practical-split texel-snapped orthographic cascade matrices for directional sunlight. */
void rmj_csm_compute(
    rmj_csm_data* out,
    rmj_mat4 cam_view,
    f32 fov_y_rad,
    f32 aspect,
    f32 near_z,
    f32 far_z,
    rmj_vec3 sun_dir,
    rmj_vec3 sun_color,
    f32 sun_intensity,
    f32 lambda,
    u32 shadow_res
);

/* Software 3x3 PCF cascade shadow factor (0 = full shadow, 1 = sunlit) matching GPU shader math. */
f32 rmj_csm_sample_pcf(
    const rmj_csm_data* csm,
    const f32* const cascade_depths[RMJ_CSM_MAX_CASCADES],
    rmj_vec3 world_pos,
    rmj_vec3 world_normal,
    f32 view_depth_pos
);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_CSM_H */
