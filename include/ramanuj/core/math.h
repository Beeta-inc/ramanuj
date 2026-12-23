#ifndef RAMANUJ_CORE_MATH_H
#define RAMANUJ_CORE_MATH_H

#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Ramanuj Core Math Library
 *
 * Conventions (authoritative across simulation, physics, animation & renderer):
 *  - Right-handed world space: +X right, +Y up, -Z forward.
 *  - Matrices are column-major: m[col * 4 + row] (matches GLSL / SPIR-V / Vulkan).
 *  - Projection helpers target Vulkan NDC depth range [0, 1].
 *  - Quaternions are stored as (x, y, z, w) with identity (0, 0, 0, 1).
 *  - All functions are pure, deterministic, and perform zero heap allocations.
 */

#define RMJ_PI      3.14159265358979323846f
#define RMJ_TAU     6.28318530717958647692f
#define RMJ_HALF_PI 1.57079632679489661923f
#define RMJ_DEG2RAD (RMJ_PI / 180.0f)
#define RMJ_RAD2DEG (180.0f / RMJ_PI)
#define RMJ_EPS     1e-6f

typedef struct rmj_vec2 { rmj_f32 x, y; } rmj_vec2;
typedef struct rmj_vec3 { rmj_f32 x, y, z; } rmj_vec3;
typedef struct rmj_vec4 { rmj_f32 x, y, z, w; } rmj_vec4;
typedef struct rmj_quat { rmj_f32 x, y, z, w; } rmj_quat;
typedef struct rmj_mat4 { rmj_f32 m[16]; } rmj_mat4;

typedef struct rmj_transform {
    rmj_vec3 pos;
    rmj_quat rot;
    rmj_vec3 scale;
} rmj_transform;

typedef struct rmj_aabb {
    rmj_vec3 min;
    rmj_vec3 max;
} rmj_aabb;

typedef struct rmj_sphere {
    rmj_vec3 center;
    rmj_f32 radius;
} rmj_sphere;

typedef struct rmj_ray {
    rmj_vec3 origin;
    rmj_vec3 dir; /* Should be unit length for distance-accurate t */
} rmj_ray;

typedef struct rmj_plane {
    rmj_vec3 normal;
    rmj_f32 d; /* dot(normal, p) + d = 0 */
} rmj_plane;

typedef struct rmj_frustum {
    /* Left, Right, Bottom, Top, Near, Far (inward-facing normals) */
    rmj_plane planes[6];
} rmj_frustum;

typedef struct rmj_dquat {
    rmj_quat real;
    rmj_quat dual;
} rmj_dquat;

typedef struct rmj_qem_sym4 {
    /* Upper triangle of symmetric 4x4: a00,a01,a02,a03, a11,a12,a13, a22,a23, a33 */
    rmj_f64 m[10];
} rmj_qem_sym4;

/* ---- Constructors ---- */
static inline rmj_vec2 rmj_v2(rmj_f32 x, rmj_f32 y) { return (rmj_vec2){ x, y }; }
static inline rmj_vec3 rmj_v3(rmj_f32 x, rmj_f32 y, rmj_f32 z) { return (rmj_vec3){ x, y, z }; }
static inline rmj_vec4 rmj_v4(rmj_f32 x, rmj_f32 y, rmj_f32 z, rmj_f32 w) { return (rmj_vec4){ x, y, z, w }; }
static inline rmj_quat rmj_quat_id(void) { return (rmj_quat){ 0.0f, 0.0f, 0.0f, 1.0f }; }
static inline rmj_transform rmj_transform_id(void) {
    return (rmj_transform){ { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f, 1.0f }, { 1.0f, 1.0f, 1.0f } };
}

/* ---- Scalar helpers ---- */
RMJ_API rmj_f32 rmj_lerpf(rmj_f32 a, rmj_f32 b, rmj_f32 t);
RMJ_API rmj_f32 rmj_smoothstepf(rmj_f32 edge0, rmj_f32 edge1, rmj_f32 x);
RMJ_API bool    rmj_approx_eqf(rmj_f32 a, rmj_f32 b, rmj_f32 eps);

/* ---- Vec2 / Vec3 / Vec4 ---- */
RMJ_API rmj_vec2 rmj_v2_add(rmj_vec2 a, rmj_vec2 b);
RMJ_API rmj_vec2 rmj_v2_sub(rmj_vec2 a, rmj_vec2 b);
RMJ_API rmj_vec2 rmj_v2_scale(rmj_vec2 a, rmj_f32 s);
RMJ_API rmj_f32  rmj_v2_dot(rmj_vec2 a, rmj_vec2 b);
RMJ_API rmj_f32  rmj_v2_len_sq(rmj_vec2 a);
RMJ_API rmj_f32  rmj_v2_len(rmj_vec2 a);
RMJ_API rmj_vec2 rmj_v2_norm(rmj_vec2 a);

RMJ_API rmj_vec3 rmj_v3_add(rmj_vec3 a, rmj_vec3 b);
RMJ_API rmj_vec3 rmj_v3_sub(rmj_vec3 a, rmj_vec3 b);
RMJ_API rmj_vec3 rmj_v3_mul(rmj_vec3 a, rmj_vec3 b);
RMJ_API rmj_vec3 rmj_v3_scale(rmj_vec3 a, rmj_f32 s);
RMJ_API rmj_vec3 rmj_v3_neg(rmj_vec3 a);
RMJ_API rmj_f32  rmj_v3_dot(rmj_vec3 a, rmj_vec3 b);
RMJ_API rmj_vec3 rmj_v3_cross(rmj_vec3 a, rmj_vec3 b);
RMJ_API rmj_f32  rmj_v3_len_sq(rmj_vec3 a);
RMJ_API rmj_f32  rmj_v3_len(rmj_vec3 a);
RMJ_API rmj_f32  rmj_v3_dist(rmj_vec3 a, rmj_vec3 b);
RMJ_API rmj_vec3 rmj_v3_norm(rmj_vec3 a);
RMJ_API rmj_vec3 rmj_v3_norm_fallback(rmj_vec3 a, rmj_vec3 fallback);
RMJ_API rmj_vec3 rmj_v3_lerp(rmj_vec3 a, rmj_vec3 b, rmj_f32 t);
RMJ_API rmj_vec3 rmj_v3_min(rmj_vec3 a, rmj_vec3 b);
RMJ_API rmj_vec3 rmj_v3_max(rmj_vec3 a, rmj_vec3 b);
RMJ_API rmj_vec3 rmj_v3_reflect(rmj_vec3 incident, rmj_vec3 normal);
RMJ_API bool     rmj_v3_approx_eq(rmj_vec3 a, rmj_vec3 b, rmj_f32 eps);

RMJ_API rmj_vec4 rmj_v4_add(rmj_vec4 a, rmj_vec4 b);
RMJ_API rmj_vec4 rmj_v4_scale(rmj_vec4 a, rmj_f32 s);
RMJ_API rmj_f32  rmj_v4_dot(rmj_vec4 a, rmj_vec4 b);

/* ---- Quaternions ---- */
RMJ_API rmj_quat rmj_quat_from_axis_angle(rmj_vec3 axis, rmj_f32 angle_rad);
RMJ_API rmj_quat rmj_quat_from_euler_yxz(rmj_f32 pitch_x, rmj_f32 yaw_y, rmj_f32 roll_z);
RMJ_API rmj_quat rmj_quat_mul(rmj_quat a, rmj_quat b);
RMJ_API rmj_quat rmj_quat_conj(rmj_quat q);
RMJ_API rmj_f32  rmj_quat_dot(rmj_quat a, rmj_quat b);
RMJ_API rmj_quat rmj_quat_norm(rmj_quat q);
RMJ_API rmj_quat rmj_quat_nlerp(rmj_quat a, rmj_quat b, rmj_f32 t);
RMJ_API rmj_quat rmj_quat_slerp(rmj_quat a, rmj_quat b, rmj_f32 t);
RMJ_API rmj_vec3 rmj_quat_rotate_v3(rmj_quat q, rmj_vec3 v);
RMJ_API rmj_mat4 rmj_quat_to_mat4(rmj_quat q);
RMJ_API rmj_quat rmj_mat4_to_quat(rmj_mat4 m);

/* ---- Column-Major 4x4 Matrices (Vulkan NDC [0, 1]) ---- */
RMJ_API rmj_mat4 rmj_mat4_id(void);
RMJ_API rmj_mat4 rmj_mat4_mul(rmj_mat4 a, rmj_mat4 b);
RMJ_API rmj_mat4 rmj_mat4_transpose(rmj_mat4 m);
RMJ_API bool     rmj_mat4_inverse(rmj_mat4 m, rmj_mat4* out_inv);
RMJ_API rmj_vec4 rmj_mat4_mul_v4(rmj_mat4 m, rmj_vec4 v);
RMJ_API rmj_vec3 rmj_mat4_transform_point(rmj_mat4 m, rmj_vec3 p);
RMJ_API rmj_vec3 rmj_mat4_transform_dir(rmj_mat4 m, rmj_vec3 d);
RMJ_API rmj_mat4 rmj_mat4_translate(rmj_vec3 t);
RMJ_API rmj_mat4 rmj_mat4_scale(rmj_vec3 s);
RMJ_API rmj_mat4 rmj_mat4_from_trs(rmj_vec3 pos, rmj_quat rot, rmj_vec3 scale);
RMJ_API rmj_mat4 rmj_mat4_look_at_rh(rmj_vec3 eye, rmj_vec3 target, rmj_vec3 up);
/*
 * Standard Vulkan perspective: maps view -z in [near_z, far_z] to NDC z in [0, 1].
 * Uses Y-up clip space (m[5] = +f), paired with Vulkan 1.1+ negative viewport height.
 */
RMJ_API rmj_mat4 rmj_mat4_perspective_vk(rmj_f32 fov_y_rad, rmj_f32 aspect, rmj_f32 near_z, rmj_f32 far_z);
/*
 * Reverse-Z infinite perspective: near_z -> 1.0, infinity -> 0.0 (open-world precision).
 * Uses Y-up clip space (m[5] = +f), paired with Vulkan 1.1+ negative viewport height.
 */
RMJ_API rmj_mat4 rmj_mat4_perspective_vk_reverse_z_inf(rmj_f32 fov_y_rad, rmj_f32 aspect, rmj_f32 near_z);
/* Orthographic Vulkan projection: depth [near_z, far_z] -> [0, 1]. */
RMJ_API rmj_mat4 rmj_mat4_ortho_vk(rmj_f32 left, rmj_f32 right, rmj_f32 bottom, rmj_f32 top,
                                   rmj_f32 near_z, rmj_f32 far_z);
/* Cofactor matrix upper-left 3x3 for transforming normals under non-uniform scale. */
RMJ_API rmj_mat4 rmj_mat4_normal_cofactor(rmj_mat4 model);

/* ---- TRS Transform ---- */
RMJ_API rmj_transform rmj_transform_mul(rmj_transform parent, rmj_transform child);
RMJ_API rmj_vec3      rmj_transform_point(rmj_transform tr, rmj_vec3 p);
RMJ_API rmj_mat4      rmj_transform_to_mat4(rmj_transform tr);
RMJ_API bool          rmj_transform_inverse(rmj_transform tr, rmj_transform* out_inv);

/* ---- Bounds, Rays, Planes & Frustum ---- */
RMJ_API rmj_aabb rmj_aabb_empty(void);
RMJ_API rmj_aabb rmj_aabb_from_center_extents(rmj_vec3 center, rmj_vec3 half_extents);
RMJ_API rmj_aabb rmj_aabb_expand_point(rmj_aabb box, rmj_vec3 p);
RMJ_API rmj_aabb rmj_aabb_merge(rmj_aabb a, rmj_aabb b);
RMJ_API rmj_vec3 rmj_aabb_center(rmj_aabb box);
RMJ_API rmj_vec3 rmj_aabb_extents(rmj_aabb box);
RMJ_API bool     rmj_aabb_contains_point(rmj_aabb box, rmj_vec3 p);
RMJ_API bool     rmj_aabb_intersects(rmj_aabb a, rmj_aabb b);
RMJ_API rmj_aabb rmj_aabb_transform(rmj_aabb box, rmj_mat4 mat);

RMJ_API rmj_plane rmj_plane_from_point_normal(rmj_vec3 p, rmj_vec3 normal);
RMJ_API rmj_f32   rmj_plane_distance(rmj_plane pl, rmj_vec3 p);

RMJ_API rmj_vec3 rmj_ray_at(rmj_ray r, rmj_f32 t);
RMJ_API bool     rmj_ray_intersect_aabb(rmj_ray r, rmj_aabb box, rmj_f32 max_t, rmj_f32* out_t);
RMJ_API bool     rmj_ray_intersect_sphere(rmj_ray r, rmj_sphere s, rmj_f32 max_t, rmj_f32* out_t);
RMJ_API bool     rmj_ray_intersect_plane(rmj_ray r, rmj_plane pl, rmj_f32 max_t, rmj_f32* out_t);
RMJ_API bool     rmj_ray_intersect_triangle(rmj_ray r, rmj_vec3 v0, rmj_vec3 v1, rmj_vec3 v2,
                                            rmj_f32 max_t, rmj_f32* out_t, rmj_f32* out_u, rmj_f32* out_v);

RMJ_API rmj_frustum rmj_frustum_from_vp_vk(rmj_mat4 vp, bool reverse_z);
RMJ_API bool        rmj_frustum_test_sphere(const rmj_frustum* f, rmj_sphere s);
RMJ_API bool        rmj_frustum_test_aabb(const rmj_frustum* f, rmj_aabb box);

/* ---- Dual Quaternions (Volume-Preserving Skinning) ---- */
RMJ_API rmj_dquat rmj_dquat_id(void);
RMJ_API rmj_dquat rmj_dquat_from_rt(rmj_quat rot, rmj_vec3 trans);
RMJ_API rmj_dquat rmj_dquat_mul(rmj_dquat a, rmj_dquat b);
RMJ_API rmj_dquat rmj_dquat_norm(rmj_dquat dq);
RMJ_API rmj_dquat rmj_dquat_blend4(const rmj_dquat dqs[4], const rmj_f32 weights[4]);
RMJ_API rmj_vec3  rmj_dquat_transform_point(rmj_dquat dq, rmj_vec3 p);
RMJ_API rmj_vec3  rmj_dquat_transform_dir(rmj_dquat dq, rmj_vec3 v);

/* ---- Catmull-Rom Splines (Paths, Roads & Camera Rails) ---- */
RMJ_API rmj_vec3 rmj_catmull_rom_eval(rmj_vec3 p0, rmj_vec3 p1, rmj_vec3 p2, rmj_vec3 p3, rmj_f32 t);
RMJ_API rmj_vec3 rmj_catmull_rom_tangent(rmj_vec3 p0, rmj_vec3 p1, rmj_vec3 p2, rmj_vec3 p3, rmj_f32 t);

/* ---- Garland-Heckbert Symmetric 4x4 Quadric Error Metric ---- */
RMJ_API rmj_qem_sym4 rmj_qem_zero(void);
RMJ_API rmj_qem_sym4 rmj_qem_from_plane(rmj_f64 nx, rmj_f64 ny, rmj_f64 nz, rmj_f64 d);
RMJ_API rmj_qem_sym4 rmj_qem_add(rmj_qem_sym4 a, rmj_qem_sym4 b);
RMJ_API rmj_f64      rmj_qem_eval(rmj_qem_sym4 q, rmj_vec3 v);
RMJ_API rmj_vec3     rmj_qem_solve_optimal(rmj_qem_sym4 q, rmj_vec3 v0, rmj_vec3 v1);

/* ---- Large World Coordinates (Double-Precision World Origin Rebasing) ---- */
typedef struct rmj_dvec3 {
    rmj_f64 x, y, z;
} rmj_dvec3;

static inline rmj_dvec3 rmj_dv3(rmj_f64 x, rmj_f64 y, rmj_f64 z) {
    return (rmj_dvec3){ x, y, z };
}
static inline rmj_dvec3 rmj_dv3_add(rmj_dvec3 a, rmj_dvec3 b) {
    return (rmj_dvec3){ a.x + b.x, a.y + b.y, a.z + b.z };
}
static inline rmj_dvec3 rmj_dv3_sub(rmj_dvec3 a, rmj_dvec3 b) {
    return (rmj_dvec3){ a.x - b.x, a.y - b.y, a.z - b.z };
}
static inline rmj_vec3 rmj_dv3_to_local_f32(rmj_dvec3 world_pos, rmj_dvec3 origin) {
    return (rmj_vec3){
        (rmj_f32)(world_pos.x - origin.x),
        (rmj_f32)(world_pos.y - origin.y),
        (rmj_f32)(world_pos.z - origin.z)
    };
}
static inline rmj_dvec3 rmj_dv3_from_local_f32(rmj_vec3 local_pos, rmj_dvec3 origin) {
    return (rmj_dvec3){
        origin.x + (rmj_f64)local_pos.x,
        origin.y + (rmj_f64)local_pos.y,
        origin.z + (rmj_f64)local_pos.z
    };
}

/* ---- Oriented Bounding Box & Capsule Primitives ---- */
typedef struct rmj_obb {
    rmj_vec3 center;
    rmj_quat rotation;
    rmj_vec3 half_extents;
} rmj_obb;

typedef struct rmj_capsule {
    rmj_vec3 a;
    rmj_vec3 b;
    rmj_f32  radius;
} rmj_capsule;

/* ---- Deterministic PCG32 PRNG (Simulation, Procedural Gen & Fuzz Tests) ---- */
typedef struct rmj_pcg32 {
    rmj_u64 state;
    rmj_u64 inc;
} rmj_pcg32;

static inline void rmj_pcg32_seed(rmj_pcg32* rng, rmj_u64 initstate, rmj_u64 initseq) {
    rng->state = 0ULL;
    rng->inc = (initseq << 1U) | 1ULL;
    rng->state = rng->state * 6364136223846793005ULL + rng->inc;
    rng->state += initstate;
    rng->state = rng->state * 6364136223846793005ULL + rng->inc;
}

static inline rmj_u32 rmj_pcg32_next_u32(rmj_pcg32* rng) {
    rmj_u64 old = rng->state;
    rng->state = old * 6364136223846793005ULL + rng->inc;
    rmj_u32 xorshifted = (rmj_u32)(((old >> 18U) ^ old) >> 27U);
    rmj_u32 rot = (rmj_u32)(old >> 59U);
    return (xorshifted >> rot) | (xorshifted << ((0U - rot) & 31U));
}

static inline rmj_f32 rmj_pcg32_next_f32(rmj_pcg32* rng) {
    return (rmj_f32)(rmj_pcg32_next_u32(rng) >> 8U) * (1.0f / 16777216.0f);
}

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_CORE_MATH_H */
