#ifndef RAMANUJ_CORE_MATH_EXT_H
#define RAMANUJ_CORE_MATH_EXT_H

#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. Forward-Mode 3D Dual Numbers (Exact Value + Analytical XYZ Gradient)
 * ============================================================================ */

typedef struct rmj_dual3 {
    f32 val;
    f32 dx;
    f32 dy;
    f32 dz;
} rmj_dual3;

static inline rmj_dual3 rmj_d3_const(f32 c) {
    return (rmj_dual3){c, 0.0f, 0.0f, 0.0f};
}

static inline rmj_dual3 rmj_d3_var_x(f32 x) {
    return (rmj_dual3){x, 1.0f, 0.0f, 0.0f};
}

static inline rmj_dual3 rmj_d3_var_y(f32 y) {
    return (rmj_dual3){y, 0.0f, 1.0f, 0.0f};
}

static inline rmj_dual3 rmj_d3_var_z(f32 z) {
    return (rmj_dual3){z, 0.0f, 0.0f, 1.0f};
}

static inline rmj_vec3 rmj_d3_grad(rmj_dual3 d) {
    return (rmj_vec3){d.dx, d.dy, d.dz};
}

rmj_dual3 rmj_d3_add(rmj_dual3 a, rmj_dual3 b);
rmj_dual3 rmj_d3_sub(rmj_dual3 a, rmj_dual3 b);
rmj_dual3 rmj_d3_neg(rmj_dual3 a);
rmj_dual3 rmj_d3_mul(rmj_dual3 a, rmj_dual3 b);
rmj_dual3 rmj_d3_div(rmj_dual3 a, rmj_dual3 b);
rmj_dual3 rmj_d3_sin(rmj_dual3 a);
rmj_dual3 rmj_d3_cos(rmj_dual3 a);
rmj_dual3 rmj_d3_sqrt(rmj_dual3 a);
rmj_dual3 rmj_d3_abs(rmj_dual3 a);
rmj_dual3 rmj_d3_pow(rmj_dual3 a, f32 e);
rmj_dual3 rmj_d3_min(rmj_dual3 a, rmj_dual3 b);
rmj_dual3 rmj_d3_max(rmj_dual3 a, rmj_dual3 b);
rmj_dual3 rmj_d3_clamp(rmj_dual3 x, f32 lo, f32 hi);
rmj_dual3 rmj_d3_mix(rmj_dual3 a, rmj_dual3 b, rmj_dual3 t);
rmj_dual3 rmj_d3_smoothstep(f32 edge0, f32 edge1, rmj_dual3 x);

/* Procedural 2D/3D Gradient & Ridged FBM Noise (scalar and exact autodiff dual3) */
f32       rmj_noise_fbm2(f32 px, f32 py, u32 octaves);
f32       rmj_noise_ridge2(f32 px, f32 py, u32 octaves);
f32       rmj_noise_fbm3(f32 px, f32 py, f32 pz, u32 octaves);
rmj_dual3 rmj_noise_fbm2_d(rmj_dual3 px, rmj_dual3 py, u32 octaves);
rmj_dual3 rmj_noise_ridge2_d(rmj_dual3 px, rmj_dual3 py, u32 octaves);

/* Exact Analytical SDF Primitives with Dual3 Gradients */
rmj_dual3 rmj_sdf_sphere_d(rmj_dual3 px, rmj_dual3 py, rmj_dual3 pz, rmj_vec3 center, f32 radius);
rmj_dual3 rmj_sdf_box_d(rmj_dual3 px, rmj_dual3 py, rmj_dual3 pz, rmj_vec3 half_ext);
rmj_dual3 rmj_sdf_smooth_union_d(rmj_dual3 a, rmj_dual3 b, f32 k);

/* ============================================================================
 * 2. Dual Quaternions (Volume-Preserving Articulated Skinning)
 * ============================================================================ */

typedef struct rmj_dquat {
    rmj_quat real;
    rmj_quat dual;
} rmj_dquat;

rmj_dquat rmj_dquat_identity(void);
rmj_dquat rmj_dquat_from_rt(rmj_quat rot, rmj_vec3 trans);
rmj_dquat rmj_dquat_mul(rmj_dquat a, rmj_dquat b);
rmj_dquat rmj_dquat_norm(rmj_dquat dq);
rmj_dquat rmj_dquat_blend4(const rmj_dquat dqs[4], const f32 weights[4]);
rmj_vec3  rmj_dquat_transform_point(rmj_dquat dq, rmj_vec3 p);
rmj_vec3  rmj_dquat_transform_dir(rmj_dquat dq, rmj_vec3 v);

/* ============================================================================
 * 3. Splines (Catmull-Rom World Roads, Rivers & Animation Curves)
 * ============================================================================ */

rmj_vec3 rmj_catmull_rom_eval(rmj_vec3 p0, rmj_vec3 p1, rmj_vec3 p2, rmj_vec3 p3, f32 t);
rmj_vec3 rmj_catmull_rom_tangent(rmj_vec3 p0, rmj_vec3 p1, rmj_vec3 p2, rmj_vec3 p3, f32 t);

/* ============================================================================
 * 4. Garland-Heckbert Symmetric 4x4 Quadric Error Metric (Mesh / DAG Simplify)
 * ============================================================================ */

typedef struct rmj_qem_sym4 {
    f64 m[10]; /* a00, a01, a02, a03, a11, a12, a13, a22, a23, a33 */
} rmj_qem_sym4;

rmj_qem_sym4 rmj_qem_zero(void);
rmj_qem_sym4 rmj_qem_from_plane(f64 nx, f64 ny, f64 nz, f64 d);
rmj_qem_sym4 rmj_qem_add(rmj_qem_sym4 a, rmj_qem_sym4 b);
f64          rmj_qem_eval(rmj_qem_sym4 q, rmj_vec3 v);
rmj_vec3     rmj_qem_solve_optimal(rmj_qem_sym4 q, rmj_vec3 v0, rmj_vec3 v1);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_CORE_MATH_EXT_H */
