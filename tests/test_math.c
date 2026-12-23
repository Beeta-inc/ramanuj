#include "ramanuj/core/math.h"

#include <math.h>
#include <stdio.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

static int test_vectors_and_quats(void) {
    rmj_vec3 a = rmj_v3(1.0f, 0.0f, 0.0f);
    rmj_vec3 b = rmj_v3(0.0f, 1.0f, 0.0f);
    ASSERT_TRUE(rmj_v3_approx_eq(rmj_v3_cross(a, b), rmj_v3(0.0f, 0.0f, 1.0f), 1e-6f));
    ASSERT_TRUE(rmj_v3_approx_eq(rmj_v3_norm(rmj_v3(0.0f, 0.0f, 0.0f)), rmj_v3(0.0f, 0.0f, 0.0f), 1e-6f));
    ASSERT_TRUE(rmj_v3_approx_eq(rmj_v3_norm_fallback(rmj_v3(0.0f, 0.0f, 0.0f), b), b, 1e-6f));

    rmj_quat q90 = rmj_quat_from_axis_angle(rmj_v3(0.0f, 1.0f, 0.0f), RMJ_HALF_PI);
    rmj_vec3 rot = rmj_quat_rotate_v3(q90, rmj_v3(0.0f, 0.0f, -1.0f));
    ASSERT_TRUE(rmj_v3_approx_eq(rot, rmj_v3(-1.0f, 0.0f, 0.0f), 1e-5f));

    /* Matrix <-> Quaternion roundtrip */
    rmj_quat qe = rmj_quat_from_euler_yxz(0.35f, -0.75f, 0.22f);
    rmj_mat4 mq = rmj_quat_to_mat4(qe);
    rmj_quat qr = rmj_mat4_to_quat(mq);
    rmj_f32 qd = fabsf(rmj_quat_dot(qe, qr));
    ASSERT_TRUE(qd > 0.9999f);

    /* Slerp halfway check */
    rmj_quat qs = rmj_quat_slerp(rmj_quat_id(), q90, 0.5f);
    rmj_vec3 r45 = rmj_quat_rotate_v3(qs, rmj_v3(0.0f, 0.0f, -1.0f));
    rmj_f32 inv_sq2 = 1.0f / sqrtf(2.0f);
    ASSERT_TRUE(rmj_v3_approx_eq(r45, rmj_v3(-inv_sq2, 0.0f, -inv_sq2), 1e-5f));
    return 0;
}

static int test_matrices_projections_and_transforms(void) {
    rmj_mat4 trs = rmj_mat4_from_trs(
        rmj_v3(3.0f, -4.0f, 12.0f),
        rmj_quat_from_euler_yxz(0.2f, 0.8f, -0.15f),
        rmj_v3(2.0f, 0.5f, 3.0f)
    );
    rmj_mat4 inv;
    ASSERT_TRUE(rmj_mat4_inverse(trs, &inv));
    rmj_mat4 prod = rmj_mat4_mul(trs, inv);
    rmj_mat4 id = rmj_mat4_id();
    for (int i = 0; i < 16; ++i) {
        ASSERT_TRUE(rmj_approx_eqf(prod.m[i], id.m[i], 1e-4f));
    }

    /* Singular matrix rejected safely */
    rmj_mat4 zero = rmj_mat4_scale(rmj_v3(0.0f, 0.0f, 0.0f));
    ASSERT_TRUE(!rmj_mat4_inverse(zero, &inv));

    /* Non-uniform scale normal cofactor preserves perpendicularity */
    rmj_vec3 tangent = rmj_v3_norm(rmj_v3(1.0f, 1.0f, 0.0f));
    rmj_vec3 normal  = rmj_v3_norm(rmj_v3(-1.0f, 1.0f, 0.0f));
    rmj_vec3 t_world = rmj_mat4_transform_dir(trs, tangent);
    rmj_vec3 n_world = rmj_mat4_transform_dir(rmj_mat4_normal_cofactor(trs), normal);
    ASSERT_TRUE(rmj_approx_eqf(rmj_v3_dot(rmj_v3_norm(t_world), rmj_v3_norm(n_world)), 0.0f, 1e-4f));

    /* Vulkan standard [0, 1] perspective check */
    rmj_mat4 p_std = rmj_mat4_perspective_vk(RMJ_HALF_PI, 16.0f / 9.0f, 0.5f, 100.0f);
    rmj_vec4 cn = rmj_mat4_mul_v4(p_std, rmj_v4(0.0f, 0.0f, -0.5f, 1.0f));
    rmj_vec4 cf = rmj_mat4_mul_v4(p_std, rmj_v4(0.0f, 0.0f, -100.0f, 1.0f));
    ASSERT_TRUE(rmj_approx_eqf(cn.z / cn.w, 0.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(cf.z / cf.w, 1.0f, 1e-5f));

    /* Vulkan reverse-Z infinite perspective check: near -> 1.0, far -> ~0.0 */
    rmj_mat4 p_rev = rmj_mat4_perspective_vk_reverse_z_inf(RMJ_HALF_PI, 1.0f, 0.5f);
    rmj_vec4 rn = rmj_mat4_mul_v4(p_rev, rmj_v4(0.0f, 0.0f, -0.5f, 1.0f));
    rmj_vec4 rf = rmj_mat4_mul_v4(p_rev, rmj_v4(0.0f, 0.0f, -10000.0f, 1.0f));
    ASSERT_TRUE(rmj_approx_eqf(rn.z / rn.w, 1.0f, 1e-5f));
    ASSERT_TRUE((rf.z / rf.w) > 0.0f && (rf.z / rf.w) < 0.001f);

    /* Transform composition & inverse */
    rmj_transform parent = { rmj_v3(10.0f, 0.0f, 0.0f), rmj_quat_from_axis_angle(rmj_v3(0.0f, 1.0f, 0.0f), RMJ_HALF_PI), rmj_v3(2.0f, 2.0f, 2.0f) };
    rmj_transform child  = { rmj_v3(0.0f, 1.0f, -3.0f), rmj_quat_id(), rmj_v3(1.0f, 1.0f, 1.0f) };
    rmj_transform world  = rmj_transform_mul(parent, child);
    rmj_mat4 m_mul = rmj_mat4_mul(rmj_transform_to_mat4(parent), rmj_transform_to_mat4(child));
    rmj_vec3 pt_a = rmj_transform_point(world, rmj_v3(1.0f, 2.0f, 3.0f));
    rmj_vec3 pt_b = rmj_mat4_transform_point(m_mul, rmj_v3(1.0f, 2.0f, 3.0f));
    ASSERT_TRUE(rmj_v3_approx_eq(pt_a, pt_b, 1e-4f));

    rmj_transform winv;
    ASSERT_TRUE(rmj_transform_inverse(world, &winv));
    rmj_vec3 roundtrip = rmj_transform_point(winv, pt_a);
    ASSERT_TRUE(rmj_v3_approx_eq(roundtrip, rmj_v3(1.0f, 2.0f, 3.0f), 1e-4f));
    return 0;
}

static int test_bounds_rays_and_frustum(void) {
    rmj_aabb box = rmj_aabb_from_center_extents(rmj_v3(0.0f, 0.0f, -5.0f), rmj_v3(1.0f, 1.0f, 1.0f));
    rmj_ray ray = { rmj_v3(0.0f, 0.0f, 0.0f), rmj_v3(0.0f, 0.0f, -1.0f) };
    rmj_f32 t = 0.0f, u = 0.0f, v = 0.0f;
    ASSERT_TRUE(rmj_ray_intersect_aabb(ray, box, 50.0f, &t) && rmj_approx_eqf(t, 4.0f, 1e-5f));
    ASSERT_TRUE(rmj_ray_intersect_sphere(ray, (rmj_sphere){ rmj_v3(0.0f, 0.0f, -5.0f), 1.0f }, 50.0f, &t) && rmj_approx_eqf(t, 4.0f, 1e-5f));
    ASSERT_TRUE(rmj_ray_intersect_triangle(
        ray,
        rmj_v3(-2.0f, -2.0f, -5.0f),
        rmj_v3( 2.0f, -2.0f, -5.0f),
        rmj_v3( 0.0f,  2.0f, -5.0f),
        50.0f, &t, &u, &v
    ));
    ASSERT_TRUE(rmj_approx_eqf(t, 5.0f, 1e-5f));

    rmj_mat4 view = rmj_mat4_look_at_rh(rmj_v3(0.0f, 0.0f, 0.0f), rmj_v3(0.0f, 0.0f, -1.0f), rmj_v3(0.0f, 1.0f, 0.0f));
    rmj_mat4 proj_std = rmj_mat4_perspective_vk(RMJ_HALF_PI, 1.0f, 0.5f, 50.0f);
    rmj_frustum f_std = rmj_frustum_from_vp_vk(rmj_mat4_mul(proj_std, view), false);
    ASSERT_TRUE(rmj_frustum_test_aabb(&f_std, box));
    ASSERT_TRUE(!rmj_frustum_test_sphere(&f_std, (rmj_sphere){ rmj_v3(0.0f, 0.0f, 5.0f), 1.0f }));
    ASSERT_TRUE(!rmj_frustum_test_sphere(&f_std, (rmj_sphere){ rmj_v3(0.0f, 0.0f, -80.0f), 1.0f }));

    rmj_mat4 proj_rev = rmj_mat4_perspective_vk_reverse_z_inf(RMJ_HALF_PI, 1.0f, 0.5f);
    rmj_frustum f_rev = rmj_frustum_from_vp_vk(rmj_mat4_mul(proj_rev, view), true);
    ASSERT_TRUE(rmj_frustum_test_aabb(&f_rev, box));
    ASSERT_TRUE(rmj_frustum_test_sphere(&f_rev, (rmj_sphere){ rmj_v3(0.0f, 0.0f, -500.0f), 2.0f }));
    /* Regression (C1): infinite reverse-Z must NOT cull objects strictly below y = 0 */
    ASSERT_TRUE(rmj_frustum_test_sphere(&f_rev, (rmj_sphere){ rmj_v3(0.0f, -5.0f, -20.0f), 1.0f }));
    ASSERT_TRUE(!rmj_frustum_test_sphere(&f_rev, (rmj_sphere){ rmj_v3(0.0f, 0.0f, 5.0f), 1.0f }));
    /* Regression (C6): transform_inverse rejects non-uniform scale with rotation */
    rmj_transform nu = { rmj_v3(1.0f, 2.0f, 3.0f), rmj_quat_from_axis_angle(rmj_v3(0.0f, 1.0f, 0.0f), 0.5f), rmj_v3(1.0f, 2.0f, 3.0f) };
    rmj_transform nu_inv;
    ASSERT_TRUE(!rmj_transform_inverse(nu, &nu_inv));
    /* Regression (H9): ray_intersect_sphere rejects negative max_t and NaN radius */
    ASSERT_TRUE(!rmj_ray_intersect_sphere((rmj_ray){ rmj_v3(0.0f, 0.0f, 0.0f), rmj_v3(0.0f, 0.0f, -1.0f) },
                                          (rmj_sphere){ rmj_v3(0.0f, 0.0f, -5.0f), 1.0f }, -1.0f, NULL));
    return 0;
}

static int test_dquat_spline_and_qem(void) {
    /* Dual quaternion rigid transform composition & hemisphere blend */
    rmj_quat r1 = rmj_quat_from_axis_angle(rmj_v3(0.0f, 1.0f, 0.0f), RMJ_HALF_PI);
    rmj_dquat dq1 = rmj_dquat_from_rt(r1, rmj_v3(2.0f, 3.0f, -1.0f));
    rmj_vec3 p = rmj_v3(1.0f, 0.0f, 0.0f);
    rmj_vec3 tp = rmj_dquat_transform_point(dq1, p);
    ASSERT_TRUE(rmj_v3_approx_eq(tp, rmj_v3_add(rmj_quat_rotate_v3(r1, p), rmj_v3(2.0f, 3.0f, -1.0f)), 1e-5f));

    rmj_dquat neg_dq1 = {
        { -dq1.real.x, -dq1.real.y, -dq1.real.z, -dq1.real.w },
        { -dq1.dual.x, -dq1.dual.y, -dq1.dual.z, -dq1.dual.w }
    };
    rmj_dquat dqs[4] = { dq1, neg_dq1, dq1, dq1 };
    rmj_f32 w[4] = { 0.5f, 0.5f, 0.0f, 0.0f };
    rmj_dquat blended = rmj_dquat_blend4(dqs, w);
    ASSERT_TRUE(rmj_v3_approx_eq(rmj_dquat_transform_point(blended, p), tp, 1e-5f));

    /* Zero-weight dqs[0] must not corrupt hemisphere reference for bones 1..2 */
    rmj_dquat dqs_z[4] = { neg_dq1, dq1, neg_dq1, rmj_dquat_id() };
    rmj_f32 w_z[4] = { 0.0f, 0.5f, 0.5f, 0.0f };
    rmj_dquat blended_z = rmj_dquat_blend4(dqs_z, w_z);
    ASSERT_TRUE(rmj_v3_approx_eq(rmj_dquat_transform_point(blended_z, p), tp, 1e-5f));
    rmj_f32 w_none[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    rmj_dquat id_b = rmj_dquat_blend4(dqs_z, w_none);
    ASSERT_TRUE(rmj_approx_eqf(id_b.real.w, 1.0f, 1e-5f));

    /* Catmull-Rom endpoint interpolation & tangent matches central diff */
    rmj_vec3 p0 = rmj_v3(-2.0f, 0.0f, 0.0f);
    rmj_vec3 p1 = rmj_v3( 0.0f, 1.0f, 0.0f);
    rmj_vec3 p2 = rmj_v3( 2.0f, 2.0f, 1.0f);
    rmj_vec3 p3 = rmj_v3( 4.0f, 0.0f, 2.0f);
    ASSERT_TRUE(rmj_v3_approx_eq(rmj_catmull_rom_eval(p0, p1, p2, p3, 0.0f), p1, 1e-5f));
    ASSERT_TRUE(rmj_v3_approx_eq(rmj_catmull_rom_eval(p0, p1, p2, p3, 1.0f), p2, 1e-5f));
    rmj_vec3 fd = rmj_v3_scale(rmj_v3_sub(
        rmj_catmull_rom_eval(p0, p1, p2, p3, 0.501f),
        rmj_catmull_rom_eval(p0, p1, p2, p3, 0.499f)
    ), 500.0f);
    ASSERT_TRUE(rmj_v3_approx_eq(rmj_catmull_rom_tangent(p0, p1, p2, p3, 0.5f), fd, 1e-2f));

    /* QEM solves exact intersection corner of 3 orthogonal planes x=2, y=3, z=4 */
    rmj_qem_sym4 q = rmj_qem_zero();
    q = rmj_qem_add(q, rmj_qem_from_plane(1.0, 0.0, 0.0, -2.0));
    q = rmj_qem_add(q, rmj_qem_from_plane(0.0, 1.0, 0.0, -3.0));
    q = rmj_qem_add(q, rmj_qem_from_plane(0.0, 0.0, 1.0, -4.0));
    rmj_vec3 corner = rmj_qem_solve_optimal(q, rmj_v3(0.0f, 0.0f, 0.0f), rmj_v3(5.0f, 5.0f, 5.0f));
    ASSERT_TRUE(rmj_v3_approx_eq(corner, rmj_v3(2.0f, 3.0f, 4.0f), 1e-5f));
    ASSERT_TRUE(rmj_qem_eval(q, corner) < 1e-10);
    return 0;
}

int main(void) {
    ASSERT_TRUE(test_vectors_and_quats() == 0);
    printf("[PASS] vectors & quaternions\n");
    ASSERT_TRUE(test_matrices_projections_and_transforms() == 0);
    printf("[PASS] matrices, Vulkan/reverse-Z projections & transforms\n");
    ASSERT_TRUE(test_bounds_rays_and_frustum() == 0);
    printf("[PASS] AABB, rays, Möller-Trumbore & Vulkan frustum\n");
    ASSERT_TRUE(test_dquat_spline_and_qem() == 0);
    printf("[PASS] dual quaternions, Catmull-Rom & QEM\n");
    printf("All math tests passed!\n");
    return 0;
}
