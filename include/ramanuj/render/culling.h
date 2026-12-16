#ifndef RAMANUJ_RENDER_CULLING_H
#define RAMANUJ_RENDER_CULLING_H

#include "../core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct rmj_plane {
    f32 nx;
    f32 ny;
    f32 nz;
    f32 d;
} rmj_plane;

typedef struct rmj_frustum {
    rmj_plane planes[6]; /* Left, Right, Bottom, Top, Near, Far */
} rmj_frustum;

typedef struct rmj_cull_stats {
    u32 total_instances;
    u32 frustum_culled;
    u32 occlusion_culled;
    u32 visible_instances;
} rmj_cull_stats;

#define RMJ_HIZ_MAX_MIPS 8

typedef struct rmj_hiz_buffer {
    u32 width;
    u32 height;
    u32 mip_count;
    u32 mip_w[RMJ_HIZ_MAX_MIPS];
    u32 mip_h[RMJ_HIZ_MAX_MIPS];
    f32* mips[RMJ_HIZ_MAX_MIPS];
} rmj_hiz_buffer;

rmj_frustum rmj_frustum_extract(rmj_mat4 view_proj);
rmj_aabb    rmj_aabb_transform(rmj_aabb local_aabb, rmj_mat4 model);
bool        rmj_frustum_test_aabb(const rmj_frustum* f, rmj_aabb world_aabb);

bool rmj_hiz_init(rmj_hiz_buffer* hz, u32 width, u32 height);
void rmj_hiz_destroy(rmj_hiz_buffer* hz);
void rmj_hiz_clear(rmj_hiz_buffer* hz);
void rmj_hiz_rasterize_occluder(rmj_hiz_buffer* hz, rmj_mat4 mvp);
void rmj_hiz_build_mips(rmj_hiz_buffer* hz);
bool rmj_hiz_is_visible(const rmj_hiz_buffer* hz, rmj_mat4 view_proj, rmj_aabb world_aabb);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_CULLING_H */
