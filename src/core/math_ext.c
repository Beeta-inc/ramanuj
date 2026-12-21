#include "ramanuj/core/math_ext.h"
#include <math.h>
#include <string.h>

/* ============================================================================
 * 1. Forward-Mode 3D Dual Numbers
 * ============================================================================ */

static inline rmj_dual3 d3_chain(f32 val, f32 deriv, rmj_dual3 a) {
    return (rmj_dual3){val, deriv * a.dx, deriv * a.dy, deriv * a.dz};
}

rmj_dual3 rmj_d3_add(rmj_dual3 a, rmj_dual3 b) {
    return (rmj_dual3){a.val + b.val, a.dx + b.dx, a.dy + b.dy, a.dz + b.dz};
}

rmj_dual3 rmj_d3_sub(rmj_dual3 a, rmj_dual3 b) {
    return (rmj_dual3){a.val - b.val, a.dx - b.dx, a.dy - b.dy, a.dz - b.dz};
}

rmj_dual3 rmj_d3_neg(rmj_dual3 a) {
    return (rmj_dual3){-a.val, -a.dx, -a.dy, -a.dz};
}

rmj_dual3 rmj_d3_mul(rmj_dual3 a, rmj_dual3 b) {
    return (rmj_dual3){
        a.val * b.val,
        a.dx * b.val + a.val * b.dx,
        a.dy * b.val + a.val * b.dy,
        a.dz * b.val + a.val * b.dz
    };
}

rmj_dual3 rmj_d3_div(rmj_dual3 a, rmj_dual3 b) {
    f32 denom = fabsf(b.val) > 1e-8f ? b.val : (b.val < 0.0f ? -1e-8f : 1e-8f);
    f32 inv = 1.0f / denom;
    f32 inv2 = inv * inv;
    return (rmj_dual3){
        a.val * inv,
        (a.dx * b.val - a.val * b.dx) * inv2,
        (a.dy * b.val - a.val * b.dy) * inv2,
        (a.dz * b.val - a.val * b.dz) * inv2
    };
}

rmj_dual3 rmj_d3_sin(rmj_dual3 a) {
    return d3_chain(sinf(a.val), cosf(a.val), a);
}

rmj_dual3 rmj_d3_cos(rmj_dual3 a) {
    return d3_chain(cosf(a.val), -sinf(a.val), a);
}

rmj_dual3 rmj_d3_sqrt(rmj_dual3 a) {
    f32 v = a.val > 1e-8f ? sqrtf(a.val) : 1e-4f;
    return d3_chain(a.val > 0.0f ? sqrtf(a.val) : 0.0f, 0.5f / v, a);
}

rmj_dual3 rmj_d3_abs(rmj_dual3 a) {
    f32 s = (a.val > 0.0f) ? 1.0f : (a.val < 0.0f ? -1.0f : 0.0f);
    return d3_chain(fabsf(a.val), s, a);
}

rmj_dual3 rmj_d3_pow(rmj_dual3 a, f32 e) {
    f32 base = a.val > 1e-6f ? a.val : 1e-6f;
    f32 v = powf(base, e);
    f32 dv = e * powf(base, e - 1.0f);
    return d3_chain(v, dv, a);
}

rmj_dual3 rmj_d3_min(rmj_dual3 a, rmj_dual3 b) {
    return (a.val <= b.val) ? a : b;
}

rmj_dual3 rmj_d3_max(rmj_dual3 a, rmj_dual3 b) {
    return (a.val >= b.val) ? a : b;
}

rmj_dual3 rmj_d3_clamp(rmj_dual3 x, f32 lo, f32 hi) {
    if (x.val <= lo) return rmj_d3_const(lo);
    if (x.val >= hi) return rmj_d3_const(hi);
    return x;
}

rmj_dual3 rmj_d3_mix(rmj_dual3 a, rmj_dual3 b, rmj_dual3 t) {
    rmj_dual3 diff = rmj_d3_sub(b, a);
    return rmj_d3_add(a, rmj_d3_mul(diff, t));
}

rmj_dual3 rmj_d3_smoothstep(f32 edge0, f32 edge1, rmj_dual3 x) {
    f32 inv = 1.0f / RMJ_MAX(edge1 - edge0, 1e-6f);
    rmj_dual3 t = rmj_d3_clamp(rmj_d3_mul(rmj_d3_sub(x, rmj_d3_const(edge0)), rmj_d3_const(inv)), 0.0f, 1.0f);
    rmj_dual3 t2 = rmj_d3_mul(t, t);
    rmj_dual3 inner = rmj_d3_sub(rmj_d3_const(3.0f), rmj_d3_mul(rmj_d3_const(2.0f), t));
    return rmj_d3_mul(t2, inner);
}

/* ============================================================================
 * Procedural 2D/3D Gradient & Ridged FBM Noise
 * ============================================================================ */

static f32 hash_2i(i32 ix, i32 iy) {
    u32 h = (u32)ix * 374761393U + (u32)iy * 668265263U;
    h = (h ^ (h >> 13U)) * 1274126177U;
    h ^= (h >> 16U);
    return (f32)(h & 0x00FFFFFFU) * (1.0f / 16777215.0f);
}

static f32 hash_3i(i32 ix, i32 iy, i32 iz) {
    u32 h = (u32)ix * 374761393U + (u32)iy * 668265263U + (u32)iz * 2147483647U;
    h = (h ^ (h >> 13U)) * 1274126177U;
    h ^= (h >> 16U);
    return (f32)(h & 0x00FFFFFFU) * (1.0f / 16777215.0f);
}

static rmj_dual3 value_noise2_d(rmj_dual3 px, rmj_dual3 py) {
    f32 fx_fl = floorf(px.val);
    f32 fy_fl = floorf(py.val);
    i32 ix = (i32)fx_fl;
    i32 iy = (i32)fy_fl;

    rmj_dual3 fx = rmj_d3_sub(px, rmj_d3_const(fx_fl));
    rmj_dual3 fy = rmj_d3_sub(py, rmj_d3_const(fy_fl));

    /* Quintic C2 Hermite curve u(t) = t^3 (10 + t(-15 + 6t)) */
    rmj_dual3 ux = rmj_d3_mul(
        rmj_d3_mul(fx, rmj_d3_mul(fx, fx)),
        rmj_d3_add(rmj_d3_const(10.0f),
                   rmj_d3_mul(fx, rmj_d3_add(rmj_d3_const(-15.0f), rmj_d3_mul(rmj_d3_const(6.0f), fx))))
    );
    rmj_dual3 uy = rmj_d3_mul(
        rmj_d3_mul(fy, rmj_d3_mul(fy, fy)),
        rmj_d3_add(rmj_d3_const(10.0f),
                   rmj_d3_mul(fy, rmj_d3_add(rmj_d3_const(-15.0f), rmj_d3_mul(rmj_d3_const(6.0f), fy))))
    );

    f32 a = hash_2i(ix, iy);
    f32 b = hash_2i(ix + 1, iy);
    f32 c = hash_2i(ix, iy + 1);
    f32 d = hash_2i(ix + 1, iy + 1);

    rmj_dual3 r0 = rmj_d3_mix(rmj_d3_const(a), rmj_d3_const(b), ux);
    rmj_dual3 r1 = rmj_d3_mix(rmj_d3_const(c), rmj_d3_const(d), ux);
    return rmj_d3_mix(r0, r1, uy);
}

static f32 value_noise3(f32 px, f32 py, f32 pz) {
    f32 fx_fl = floorf(px), fy_fl = floorf(py), fz_fl = floorf(pz);
    i32 ix = (i32)fx_fl, iy = (i32)fy_fl, iz = (i32)fz_fl;
    f32 fx = px - fx_fl, fy = py - fy_fl, fz = pz - fz_fl;
    f32 ux = fx * fx * fx * (10.0f + fx * (-15.0f + 6.0f * fx));
    f32 uy = fy * fy * fy * (10.0f + fy * (-15.0f + 6.0f * fy));
    f32 uz = fz * fz * fz * (10.0f + fz * (-15.0f + 6.0f * fz));

    f32 c000 = hash_3i(ix, iy, iz),         c100 = hash_3i(ix + 1, iy, iz);
    f32 c010 = hash_3i(ix, iy + 1, iz),     c110 = hash_3i(ix + 1, iy + 1, iz);
    f32 c001 = hash_3i(ix, iy, iz + 1),     c101 = hash_3i(ix + 1, iy, iz + 1);
    f32 c011 = hash_3i(ix, iy + 1, iz + 1), c111 = hash_3i(ix + 1, iy + 1, iz + 1);

    f32 x00 = c000 + (c100 - c000) * ux;
    f32 x10 = c010 + (c110 - c010) * ux;
    f32 x01 = c001 + (c101 - c001) * ux;
    f32 x11 = c011 + (c111 - c011) * ux;
    f32 v0 = x00 + (x10 - x00) * uy;
    f32 v1 = x01 + (x11 - x01) * uy;
    return v0 + (v1 - v0) * uz;
}

rmj_dual3 rmj_noise_fbm2_d(rmj_dual3 px, rmj_dual3 py, u32 octaves) {
    u32 oct = RMJ_CLAMP(octaves, 1U, 10U);
    rmj_dual3 sum = rmj_d3_const(0.0f);
    f32 amp = 0.5f;
    f32 norm = 0.0f;
    rmj_dual3 qx = px, qy = py;
    for (u32 i = 0; i < oct; ++i) {
        sum = rmj_d3_add(sum, rmj_d3_mul(value_noise2_d(qx, qy), rmj_d3_const(amp)));
        norm += amp;
        amp *= 0.5f;
        /* Domain rotation + lacunarity 2.02 avoids axis-aligned grid artifacts */
        rmj_dual3 nx = rmj_d3_sub(rmj_d3_mul(qx, rmj_d3_const(1.616f)), rmj_d3_mul(qy, rmj_d3_const(1.212f)));
        rmj_dual3 ny = rmj_d3_add(rmj_d3_mul(qx, rmj_d3_const(1.212f)), rmj_d3_mul(qy, rmj_d3_const(1.616f)));
        qx = rmj_d3_add(nx, rmj_d3_const(13.7f));
        qy = rmj_d3_sub(ny, rmj_d3_const(7.3f));
    }
    return rmj_d3_div(sum, rmj_d3_const(norm > 0.0f ? norm : 1.0f));
}

rmj_dual3 rmj_noise_ridge2_d(rmj_dual3 px, rmj_dual3 py, u32 octaves) {
    u32 oct = RMJ_CLAMP(octaves, 1U, 10U);
    rmj_dual3 sum = rmj_d3_const(0.0f);
    f32 amp = 0.5f;
    f32 norm = 0.0f;
    rmj_dual3 qx = px, qy = py;
    for (u32 i = 0; i < oct; ++i) {
        rmj_dual3 n = value_noise2_d(qx, qy);
        rmj_dual3 signed_n = rmj_d3_sub(rmj_d3_mul(n, rmj_d3_const(2.0f)), rmj_d3_const(1.0f));
        rmj_dual3 ridge = rmj_d3_sub(rmj_d3_const(1.0f), rmj_d3_abs(signed_n));
        ridge = rmj_d3_mul(ridge, ridge);
        sum = rmj_d3_add(sum, rmj_d3_mul(ridge, rmj_d3_const(amp)));
        norm += amp;
        amp *= 0.5f;
        rmj_dual3 nx = rmj_d3_sub(rmj_d3_mul(qx, rmj_d3_const(1.616f)), rmj_d3_mul(qy, rmj_d3_const(1.212f)));
        rmj_dual3 ny = rmj_d3_add(rmj_d3_mul(qx, rmj_d3_const(1.212f)), rmj_d3_mul(qy, rmj_d3_const(1.616f)));
        qx = rmj_d3_add(nx, rmj_d3_const(11.3f));
        qy = rmj_d3_sub(ny, rmj_d3_const(5.9f));
    }
    return rmj_d3_div(sum, rmj_d3_const(norm > 0.0f ? norm : 1.0f));
}

f32 rmj_noise_fbm2(f32 px, f32 py, u32 octaves) {
    return rmj_noise_fbm2_d(rmj_d3_const(px), rmj_d3_const(py), octaves).val;
}

f32 rmj_noise_ridge2(f32 px, f32 py, u32 octaves) {
    return rmj_noise_ridge2_d(rmj_d3_const(px), rmj_d3_const(py), octaves).val;
}

f32 rmj_noise_fbm3(f32 px, f32 py, f32 pz, u32 octaves) {
    u32 oct = RMJ_CLAMP(octaves, 1U, 10U);
    f32 sum = 0.0f, amp = 0.5f, norm = 0.0f;
    f32 qx = px, qy = py, qz = pz;
    for (u32 i = 0; i < oct; ++i) {
        sum += value_noise3(qx, qy, qz) * amp;
        norm += amp;
        amp *= 0.5f;
        qx = qx * 2.02f + 13.7f;
        qy = qy * 2.02f - 7.3f;
        qz = qz * 2.02f + 5.1f;
    }
    return sum / (norm > 0.0f ? norm : 1.0f);
}

/* ============================================================================
 * SDF Primitives with Analytical Dual3 Gradients
 * ============================================================================ */

rmj_dual3 rmj_sdf_sphere_d(rmj_dual3 px, rmj_dual3 py, rmj_dual3 pz, rmj_vec3 center, f32 radius) {
    rmj_dual3 dx = rmj_d3_sub(px, rmj_d3_const(center.x));
    rmj_dual3 dy = rmj_d3_sub(py, rmj_d3_const(center.y));
    rmj_dual3 dz = rmj_d3_sub(pz, rmj_d3_const(center.z));
    rmj_dual3 d2 = rmj_d3_add(rmj_d3_mul(dx, dx), rmj_d3_add(rmj_d3_mul(dy, dy), rmj_d3_mul(dz, dz)));
    return rmj_d3_sub(rmj_d3_sqrt(d2), rmj_d3_const(radius));
}

rmj_dual3 rmj_sdf_box_d(rmj_dual3 px, rmj_dual3 py, rmj_dual3 pz, rmj_vec3 half_ext) {
    rmj_dual3 qx = rmj_d3_sub(rmj_d3_abs(px), rmj_d3_const(half_ext.x));
    rmj_dual3 qy = rmj_d3_sub(rmj_d3_abs(py), rmj_d3_const(half_ext.y));
    rmj_dual3 qz = rmj_d3_sub(rmj_d3_abs(pz), rmj_d3_const(half_ext.z));
    rmj_dual3 ox = rmj_d3_max(qx, rmj_d3_const(0.0f));
    rmj_dual3 oy = rmj_d3_max(qy, rmj_d3_const(0.0f));
    rmj_dual3 oz = rmj_d3_max(qz, rmj_d3_const(0.0f));
    rmj_dual3 out_d = rmj_d3_sqrt(rmj_d3_add(rmj_d3_mul(ox, ox), rmj_d3_add(rmj_d3_mul(oy, oy), rmj_d3_mul(oz, oz))));
    rmj_dual3 in_d = rmj_d3_min(rmj_d3_max(qx, rmj_d3_max(qy, qz)), rmj_d3_const(0.0f));
    return rmj_d3_add(out_d, in_d);
}

rmj_dual3 rmj_sdf_smooth_union_d(rmj_dual3 a, rmj_dual3 b, f32 k) {
    if (k <= 1e-5f) return rmj_d3_min(a, b);
    rmj_dual3 diff = rmj_d3_sub(b, a);
    rmj_dual3 h = rmj_d3_clamp(
        rmj_d3_add(rmj_d3_const(0.5f), rmj_d3_mul(diff, rmj_d3_const(0.5f / k))),
        0.0f, 1.0f
    );
    rmj_dual3 m = rmj_d3_mix(b, a, h);
    rmj_dual3 k_term = rmj_d3_mul(rmj_d3_const(k), rmj_d3_mul(h, rmj_d3_sub(rmj_d3_const(1.0f), h)));
    return rmj_d3_sub(m, k_term);
}

/* ============================================================================
 * 2. Dual Quaternions
 * ============================================================================ */

rmj_dquat rmj_dquat_identity(void) {
    return (rmj_dquat){{0.0f, 0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, 0.0f, 0.0f}};
}

rmj_dquat rmj_dquat_from_rt(rmj_quat rot, rmj_vec3 trans) {
    rmj_quat r = rmj_quat_norm(rot);
    rmj_quat tq = {trans.x, trans.y, trans.z, 0.0f};
    rmj_quat pr = rmj_quat_mul(tq, r);
    rmj_quat d = {pr.x * 0.5f, pr.y * 0.5f, pr.z * 0.5f, pr.w * 0.5f};
    return (rmj_dquat){r, d};
}

rmj_dquat rmj_dquat_mul(rmj_dquat a, rmj_dquat b) {
    rmj_quat r = rmj_quat_mul(a.real, b.real);
    rmj_quat d0 = rmj_quat_mul(a.real, b.dual);
    rmj_quat d1 = rmj_quat_mul(a.dual, b.real);
    rmj_quat d = {d0.x + d1.x, d0.y + d1.y, d0.z + d1.z, d0.w + d1.w};
    return (rmj_dquat){r, d};
}

rmj_dquat rmj_dquat_norm(rmj_dquat dq) {
    f32 len2 = dq.real.x * dq.real.x + dq.real.y * dq.real.y +
               dq.real.z * dq.real.z + dq.real.w * dq.real.w;
    if (len2 < 1e-12f) return rmj_dquat_identity();
    f32 inv = 1.0f / sqrtf(len2);
    rmj_dquat out;
    out.real = (rmj_quat){dq.real.x * inv, dq.real.y * inv, dq.real.z * inv, dq.real.w * inv};
    out.dual = (rmj_quat){dq.dual.x * inv, dq.dual.y * inv, dq.dual.z * inv, dq.dual.w * inv};
    /* Re-orthogonalize dual part: dual -= dot(real, dual) * real */
    f32 rd = out.real.x * out.dual.x + out.real.y * out.dual.y +
             out.real.z * out.dual.z + out.real.w * out.dual.w;
    out.dual.x -= rd * out.real.x;
    out.dual.y -= rd * out.real.y;
    out.dual.z -= rd * out.real.z;
    out.dual.w -= rd * out.real.w;
    return out;
}

rmj_dquat rmj_dquat_blend4(const rmj_dquat dqs[4], const f32 weights[4]) {
    rmj_dquat acc = {{0, 0, 0, 0}, {0, 0, 0, 0}};
    const rmj_quat ref = dqs[0].real;
    for (u32 i = 0; i < 4U; ++i) {
        f32 w = weights[i];
        if (w <= 0.0f) continue;
        f32 dot = ref.x * dqs[i].real.x + ref.y * dqs[i].real.y +
                  ref.z * dqs[i].real.z + ref.w * dqs[i].real.w;
        if (dot < 0.0f) w = -w;
        acc.real.x += dqs[i].real.x * w;
        acc.real.y += dqs[i].real.y * w;
        acc.real.z += dqs[i].real.z * w;
        acc.real.w += dqs[i].real.w * w;
        acc.dual.x += dqs[i].dual.x * w;
        acc.dual.y += dqs[i].dual.y * w;
        acc.dual.z += dqs[i].dual.z * w;
        acc.dual.w += dqs[i].dual.w * w;
    }
    return rmj_dquat_norm(acc);
}

rmj_vec3 rmj_dquat_transform_point(rmj_dquat dq, rmj_vec3 p) {
    rmj_dquat ndq = rmj_dquat_norm(dq);
    rmj_vec3 rv = rmj_v3(ndq.real.x, ndq.real.y, ndq.real.z);
    rmj_vec3 dv = rmj_v3(ndq.dual.x, ndq.dual.y, ndq.dual.z);
    /* t = 2 * (real.w * dv - dual.w * rv + cross(rv, dv)) */
    rmj_vec3 trans = rmj_v3_scale(
        rmj_v3_add(
            rmj_v3_sub(rmj_v3_scale(dv, ndq.real.w), rmj_v3_scale(rv, ndq.dual.w)),
            rmj_v3_cross(rv, dv)
        ),
        2.0f
    );
    return rmj_v3_add(rmj_quat_rotate(ndq.real, p), trans);
}

rmj_vec3 rmj_dquat_transform_dir(rmj_dquat dq, rmj_vec3 v) {
    rmj_dquat ndq = rmj_dquat_norm(dq);
    return rmj_quat_rotate(ndq.real, v);
}

/* ============================================================================
 * 3. Catmull-Rom Splines
 * ============================================================================ */

rmj_vec3 rmj_catmull_rom_eval(rmj_vec3 p0, rmj_vec3 p1, rmj_vec3 p2, rmj_vec3 p3, f32 t) {
    f32 u = RMJ_CLAMP(t, 0.0f, 1.0f);
    f32 u2 = u * u;
    f32 u3 = u2 * u;
    rmj_vec3 res;
    res.x = 0.5f * ((2.0f * p1.x) + (-p0.x + p2.x) * u +
                    (2.0f * p0.x - 5.0f * p1.x + 4.0f * p2.x - p3.x) * u2 +
                    (-p0.x + 3.0f * p1.x - 3.0f * p2.x + p3.x) * u3);
    res.y = 0.5f * ((2.0f * p1.y) + (-p0.y + p2.y) * u +
                    (2.0f * p0.y - 5.0f * p1.y + 4.0f * p2.y - p3.y) * u2 +
                    (-p0.y + 3.0f * p1.y - 3.0f * p2.y + p3.y) * u3);
    res.z = 0.5f * ((2.0f * p1.z) + (-p0.z + p2.z) * u +
                    (2.0f * p0.z - 5.0f * p1.z + 4.0f * p2.z - p3.z) * u2 +
                    (-p0.z + 3.0f * p1.z - 3.0f * p2.z + p3.z) * u3);
    return res;
}

rmj_vec3 rmj_catmull_rom_tangent(rmj_vec3 p0, rmj_vec3 p1, rmj_vec3 p2, rmj_vec3 p3, f32 t) {
    f32 u = RMJ_CLAMP(t, 0.0f, 1.0f);
    f32 u2 = u * u;
    rmj_vec3 res;
    res.x = 0.5f * ((-p0.x + p2.x) +
                    2.0f * (2.0f * p0.x - 5.0f * p1.x + 4.0f * p2.x - p3.x) * u +
                    3.0f * (-p0.x + 3.0f * p1.x - 3.0f * p2.x + p3.x) * u2);
    res.y = 0.5f * ((-p0.y + p2.y) +
                    2.0f * (2.0f * p0.y - 5.0f * p1.y + 4.0f * p2.y - p3.y) * u +
                    3.0f * (-p0.y + 3.0f * p1.y - 3.0f * p2.y + p3.y) * u2);
    res.z = 0.5f * ((-p0.z + p2.z) +
                    2.0f * (2.0f * p0.z - 5.0f * p1.z + 4.0f * p2.z - p3.z) * u +
                    3.0f * (-p0.z + 3.0f * p1.z - 3.0f * p2.z + p3.z) * u2);
    return rmj_v3_norm(res);
}

/* ============================================================================
 * 4. Garland-Heckbert Symmetric 4x4 Quadric Error Metric
 * ============================================================================ */

rmj_qem_sym4 rmj_qem_zero(void) {
    rmj_qem_sym4 q;
    memset(&q, 0, sizeof(q));
    return q;
}

rmj_qem_sym4 rmj_qem_from_plane(f64 nx, f64 ny, f64 nz, f64 d) {
    rmj_qem_sym4 q;
    q.m[0] = nx * nx; q.m[1] = nx * ny; q.m[2] = nx * nz; q.m[3] = nx * d;
    q.m[4] = ny * ny; q.m[5] = ny * nz; q.m[6] = ny * d;
    q.m[7] = nz * nz; q.m[8] = nz * d;
    q.m[9] = d * d;
    return q;
}

rmj_qem_sym4 rmj_qem_add(rmj_qem_sym4 a, rmj_qem_sym4 b) {
    rmj_qem_sym4 r;
    for (u32 i = 0; i < 10U; ++i) r.m[i] = a.m[i] + b.m[i];
    return r;
}

f64 rmj_qem_eval(rmj_qem_sym4 q, rmj_vec3 v) {
    f64 x = (f64)v.x, y = (f64)v.y, z = (f64)v.z;
    f64 e = q.m[0] * x * x + 2.0 * q.m[1] * x * y + 2.0 * q.m[2] * x * z + 2.0 * q.m[3] * x +
            q.m[4] * y * y + 2.0 * q.m[5] * y * z + 2.0 * q.m[6] * y +
            q.m[7] * z * z + 2.0 * q.m[8] * z + q.m[9];
    return e > 0.0 ? e : 0.0;
}

rmj_vec3 rmj_qem_solve_optimal(rmj_qem_sym4 q, rmj_vec3 v0, rmj_vec3 v1) {
    /* Solve 3x3 symmetric system A * x = -b */
    f64 a00 = q.m[0], a01 = q.m[1], a02 = q.m[2];
    f64 a11 = q.m[4], a12 = q.m[5], a22 = q.m[7];
    f64 b0 = -q.m[3], b1 = -q.m[6], b2 = -q.m[8];

    f64 c00 = a11 * a22 - a12 * a12;
    f64 c01 = a02 * a12 - a01 * a22;
    f64 c02 = a01 * a12 - a02 * a11;
    f64 det = a00 * c00 + a01 * c01 + a02 * c02;

    if (fabs(det) > 1e-8) {
        f64 c11 = a00 * a22 - a02 * a02;
        f64 c12 = a02 * a01 - a00 * a12;
        f64 c22 = a00 * a11 - a01 * a01;
        f64 inv = 1.0 / det;
        rmj_vec3 opt = rmj_v3(
            (f32)((c00 * b0 + c01 * b1 + c02 * b2) * inv),
            (f32)((c01 * b0 + c11 * b1 + c12 * b2) * inv),
            (f32)((c02 * b0 + c12 * b1 + c22 * b2) * inv)
        );
        return opt;
    }

    rmj_vec3 mid = rmj_v3_scale(rmj_v3_add(v0, v1), 0.5f);
    f64 e0 = rmj_qem_eval(q, v0);
    f64 e1 = rmj_qem_eval(q, v1);
    f64 em = rmj_qem_eval(q, mid);
    if (em <= e0 && em <= e1) return mid;
    return (e0 <= e1) ? v0 : v1;
}
