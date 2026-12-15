#ifndef RAMANUJ_RENDER_BVH_H
#define RAMANUJ_RENDER_BVH_H

#include "../core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct rmj_material {
    rmj_vec3 albedo;
    f32 roughness;
    rmj_vec3 emission;
    f32 metallic;
    f32 ior;
    f32 transmission;
} rmj_material;

typedef struct rmj_rt_triangle {
    rmj_vec3 v0, v1, v2;
    rmj_vec3 n0, n1, n2;
    u32 material_id;
} rmj_rt_triangle;

typedef struct rmj_bvh_node {
    rmj_aabb bounds;
    u32 left_first; /* If tri_count > 0: first_tri index; else left child node index */
    u32 tri_count;
} rmj_bvh_node;

typedef struct rmj_bvh {
    rmj_rt_triangle* tris;
    u32* tri_indices;
    u32 tri_count;
    rmj_bvh_node* nodes;
    u32 node_count;
    u32 node_capacity;
} rmj_bvh;

typedef struct rmj_ray_hit {
    bool hit;
    f32 t;
    f32 u, v;
    u32 tri_index;
    u32 material_id;
    rmj_vec3 pos;
    rmj_vec3 normal;
} rmj_ray_hit;

typedef struct rmj_pt_camera {
    rmj_vec3 pos;
    rmj_vec3 forward;
    rmj_vec3 right;
    rmj_vec3 up;
    f32 fov_y_rad;
    f32 aspect;
} rmj_pt_camera;

typedef struct rmj_pt_light {
    rmj_vec3 pos;
    f32 radius;
    rmj_vec3 color;
    f32 intensity;
} rmj_pt_light;

typedef struct rmj_pathtracer {
    u32 width;
    u32 height;
    u32 sample_count;
    u32 max_bounces;
    rmj_vec4* accum_hdr;  /* width * height linear RGB + weight */
    u8* rgba8_out;        /* width * height * 4 sRGB display buffer */
    rmj_rng rng;
} rmj_pathtracer;

/* Build SAH BVH from triangle array (copies triangle data) */
bool rmj_bvh_build(rmj_bvh* bvh, const rmj_rt_triangle* tris, u32 tri_count);
void rmj_bvh_destroy(rmj_bvh* bvh);

/* Fast slab AABB + Moller-Trumbore BVH traversal */
rmj_ray_hit rmj_bvh_intersect(const rmj_bvh* bvh, rmj_ray ray);
bool rmj_bvh_occluded(const rmj_bvh* bvh, rmj_ray ray);

/* Progressive Monte Carlo Path Tracer */
bool rmj_pathtracer_init(rmj_pathtracer* pt, u32 width, u32 height, u32 max_bounces);
void rmj_pathtracer_resize(rmj_pathtracer* pt, u32 width, u32 height);
void rmj_pathtracer_reset(rmj_pathtracer* pt);
void rmj_pathtracer_destroy(rmj_pathtracer* pt);

/* Accumulate 1 spp (or direct RT when max_bounces <= 2 / rt_only=true) into accum_hdr and tonemap to rgba8_out */
void rmj_pathtracer_render_sample(
    rmj_pathtracer* pt,
    const rmj_bvh* bvh,
    const rmj_material* materials,
    u32 material_count,
    const rmj_pt_light* lights,
    u32 light_count,
    const rmj_pt_camera* cam,
    bool rt_direct_only
);

/* Write PPM image for headless verification / debugging */
bool rmj_pathtracer_save_ppm(const rmj_pathtracer* pt, const char* path);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_BVH_H */
