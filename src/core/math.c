#include "ramanuj/core/math.h"

#include <float.h>
#include <math.h>
#include <string.h>

/* ---- Scalar ---- */
rmj_f32 rmj_lerpf(rmj_f32 a, rmj_f32 b, rmj_f32 t) {
    return a + (b - a) * t;
}

rmj_f32 rmj_smoothstepf(rmj_f32 edge0, rmj_f32 edge1, rmj_f32 x) {
    rmj_f32 denom = edge1 - edge0;
    if (fabsf(denom) < RMJ_EPS) return (x >= edge1) ? 1.0f : 0.0f;
    rmj_f32 t = RMJ_CLAMP((x - edge0) / denom, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

bool rmj_approx_eqf(rmj_f32 a, rmj_f32 b, rmj_f32 eps) {
    return fabsf(a - b) <= eps;
}

/* ---- Vec2 ---- */
rmj_vec2 rmj_v2_add(rmj_vec2 a, rmj_vec2 b) { return rmj_v2(a.x + b.x, a.y + b.y); }
rmj_vec2 rmj_v2_sub(rmj_vec2 a, rmj_vec2 b) { return rmj_v2(a.x - b.x, a.y - b.y); }
rmj_vec2 rmj_v2_scale(rmj_vec2 a, rmj_f32 s) { return rmj_v2(a.x * s, a.y * s); }
rmj_f32  rmj_v2_dot(rmj_vec2 a, rmj_vec2 b) { return a.x * b.x + a.y * b.y; }
rmj_f32  rmj_v2_len_sq(rmj_vec2 a) { return rmj_v2_dot(a, a); }
rmj_f32  rmj_v2_len(rmj_vec2 a) { return sqrtf(rmj_v2_len_sq(a)); }

rmj_vec2 rmj_v2_norm(rmj_vec2 a) {
    rmj_f32 lsq = rmj_v2_len_sq(a);
    if (lsq <= 1e-12f) return rmj_v2(0.0f, 0.0f);
    return rmj_v2_scale(a, 1.0f / sqrtf(lsq));
}

/* ---- Vec3 ---- */
rmj_vec3 rmj_v3_add(rmj_vec3 a, rmj_vec3 b) { return rmj_v3(a.x + b.x, a.y + b.y, a.z + b.z); }
rmj_vec3 rmj_v3_sub(rmj_vec3 a, rmj_vec3 b) { return rmj_v3(a.x - b.x, a.y - b.y, a.z - b.z); }
rmj_vec3 rmj_v3_mul(rmj_vec3 a, rmj_vec3 b) { return rmj_v3(a.x * b.x, a.y * b.y, a.z * b.z); }
rmj_vec3 rmj_v3_scale(rmj_vec3 a, rmj_f32 s) { return rmj_v3(a.x * s, a.y * s, a.z * s); }
rmj_vec3 rmj_v3_neg(rmj_vec3 a) { return rmj_v3(-a.x, -a.y, -a.z); }
rmj_f32  rmj_v3_dot(rmj_vec3 a, rmj_vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

rmj_vec3 rmj_v3_cross(rmj_vec3 a, rmj_vec3 b) {
    return rmj_v3(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    );
}

rmj_f32 rmj_v3_len_sq(rmj_vec3 a) { return rmj_v3_dot(a, a); }
rmj_f32 rmj_v3_len(rmj_vec3 a) { return sqrtf(rmj_v3_len_sq(a)); }
rmj_f32 rmj_v3_dist(rmj_vec3 a, rmj_vec3 b) { return rmj_v3_len(rmj_v3_sub(a, b)); }

rmj_vec3 rmj_v3_norm(rmj_vec3 a) {
    rmj_f32 lsq = rmj_v3_len_sq(a);
    if (lsq <= 1e-12f) return rmj_v3(0.0f, 0.0f, 0.0f);
    return rmj_v3_scale(a, 1.0f / sqrtf(lsq));
}

rmj_vec3 rmj_v3_norm_fallback(rmj_vec3 a, rmj_vec3 fallback) {
    rmj_f32 lsq = rmj_v3_len_sq(a);
    if (lsq <= 1e-12f) return fallback;
    return rmj_v3_scale(a, 1.0f / sqrtf(lsq));
}

rmj_vec3 rmj_v3_lerp(rmj_vec3 a, rmj_vec3 b, rmj_f32 t) {
    return rmj_v3(rmj_lerpf(a.x, b.x, t), rmj_lerpf(a.y, b.y, t), rmj_lerpf(a.z, b.z, t));
}

rmj_vec3 rmj_v3_min(rmj_vec3 a, rmj_vec3 b) {
    return rmj_v3(RMJ_MIN(a.x, b.x), RMJ_MIN(a.y, b.y), RMJ_MIN(a.z, b.z));
}

rmj_vec3 rmj_v3_max(rmj_vec3 a, rmj_vec3 b) {
    return rmj_v3(RMJ_MAX(a.x, b.x), RMJ_MAX(a.y, b.y), RMJ_MAX(a.z, b.z));
}

rmj_vec3 rmj_v3_reflect(rmj_vec3 incident, rmj_vec3 normal) {
    return rmj_v3_sub(incident, rmj_v3_scale(normal, 2.0f * rmj_v3_dot(incident, normal)));
}

bool rmj_v3_approx_eq(rmj_vec3 a, rmj_vec3 b, rmj_f32 eps) {
    return rmj_approx_eqf(a.x, b.x, eps) &&
           rmj_approx_eqf(a.y, b.y, eps) &&
           rmj_approx_eqf(a.z, b.z, eps);
}

/* ---- Vec4 ---- */
rmj_vec4 rmj_v4_add(rmj_vec4 a, rmj_vec4 b) {
    return rmj_v4(a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w);
}

rmj_vec4 rmj_v4_scale(rmj_vec4 a, rmj_f32 s) {
    return rmj_v4(a.x * s, a.y * s, a.z * s, a.w * s);
}

rmj_f32 rmj_v4_dot(rmj_vec4 a, rmj_vec4 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
}

/* ---- Quaternions ---- */
rmj_quat rmj_quat_from_axis_angle(rmj_vec3 axis, rmj_f32 angle_rad) {
    rmj_vec3 n = rmj_v3_norm_fallback(axis, rmj_v3(0.0f, 1.0f, 0.0f));
    rmj_f32 half = angle_rad * 0.5f;
    rmj_f32 s = sinf(half);
    return (rmj_quat){ n.x * s, n.y * s, n.z * s, cosf(half) };
}

rmj_quat rmj_quat_from_euler_yxz(rmj_f32 pitch_x, rmj_f32 yaw_y, rmj_f32 roll_z) {
    rmj_quat qy = rmj_quat_from_axis_angle(rmj_v3(0.0f, 1.0f, 0.0f), yaw_y);
    rmj_quat qx = rmj_quat_from_axis_angle(rmj_v3(1.0f, 0.0f, 0.0f), pitch_x);
    rmj_quat qz = rmj_quat_from_axis_angle(rmj_v3(0.0f, 0.0f, 1.0f), roll_z);
    return rmj_quat_norm(rmj_quat_mul(rmj_quat_mul(qy, qx), qz));
}

rmj_quat rmj_quat_mul(rmj_quat a, rmj_quat b) {
    return (rmj_quat){
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z
    };
}

rmj_quat rmj_quat_conj(rmj_quat q) {
    return (rmj_quat){ -q.x, -q.y, -q.z, q.w };
}

rmj_f32 rmj_quat_dot(rmj_quat a, rmj_quat b) {
    return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
}

rmj_quat rmj_quat_norm(rmj_quat q) {
    rmj_f32 lsq = rmj_quat_dot(q, q);
    if (lsq <= 1e-12f) return rmj_quat_id();
    rmj_f32 inv = 1.0f / sqrtf(lsq);
    return (rmj_quat){ q.x * inv, q.y * inv, q.z * inv, q.w * inv };
}

rmj_quat rmj_quat_nlerp(rmj_quat a, rmj_quat b, rmj_f32 t) {
    if (rmj_quat_dot(a, b) < 0.0f) {
        b = (rmj_quat){ -b.x, -b.y, -b.z, -b.w };
    }
    rmj_quat r = {
        rmj_lerpf(a.x, b.x, t),
        rmj_lerpf(a.y, b.y, t),
        rmj_lerpf(a.z, b.z, t),
        rmj_lerpf(a.w, b.w, t)
    };
    return rmj_quat_norm(r);
}

rmj_quat rmj_quat_slerp(rmj_quat a, rmj_quat b, rmj_f32 t) {
    rmj_f32 d = rmj_quat_dot(a, b);
    if (d < 0.0f) {
        b = (rmj_quat){ -b.x, -b.y, -b.z, -b.w };
        d = -d;
    }
    if (d > 0.9995f) {
        return rmj_quat_nlerp(a, b, t);
    }
    d = RMJ_CLAMP(d, -1.0f, 1.0f);
    rmj_f32 theta = acosf(d);
    rmj_f32 sin_t = sinf(theta);
    rmj_f32 wa = sinf((1.0f - t) * theta) / sin_t;
    rmj_f32 wb = sinf(t * theta) / sin_t;
    rmj_quat r = {
        a.x * wa + b.x * wb,
        a.y * wa + b.y * wb,
        a.z * wa + b.z * wb,
        a.w * wa + b.w * wb
    };
    return rmj_quat_norm(r);
}

rmj_vec3 rmj_quat_rotate_v3(rmj_quat q, rmj_vec3 v) {
    rmj_vec3 qv = rmj_v3(q.x, q.y, q.z);
    rmj_vec3 uv = rmj_v3_cross(qv, v);
    rmj_vec3 uuv = rmj_v3_cross(qv, uv);
    return rmj_v3_add(v, rmj_v3_add(rmj_v3_scale(uv, 2.0f * q.w), rmj_v3_scale(uuv, 2.0f)));
}

rmj_mat4 rmj_quat_to_mat4(rmj_quat q) {
    q = rmj_quat_norm(q);
    rmj_f32 xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    rmj_f32 xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    rmj_f32 wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    rmj_mat4 r = rmj_mat4_id();
    r.m[0]  = 1.0f - 2.0f * (yy + zz);
    r.m[1]  = 2.0f * (xy + wz);
    r.m[2]  = 2.0f * (xz - wy);
    r.m[4]  = 2.0f * (xy - wz);
    r.m[5]  = 1.0f - 2.0f * (xx + zz);
    r.m[6]  = 2.0f * (yz + wx);
    r.m[8]  = 2.0f * (xz + wy);
    r.m[9]  = 2.0f * (yz - wx);
    r.m[10] = 1.0f - 2.0f * (xx + yy);
    return r;
}

rmj_quat rmj_mat4_to_quat(rmj_mat4 mat) {
    rmj_f32 m00 = mat.m[0], m01 = mat.m[4], m02 = mat.m[8];
    rmj_f32 m10 = mat.m[1], m11 = mat.m[5], m12 = mat.m[9];
    rmj_f32 m20 = mat.m[2], m21 = mat.m[6], m22 = mat.m[10];
    rmj_f32 tr = m00 + m11 + m22;
    rmj_quat q;
    if (tr > 0.0f) {
        rmj_f32 s = sqrtf(tr + 1.0f) * 2.0f;
        q.w = 0.25f * s;
        q.x = (m21 - m12) / s;
        q.y = (m02 - m20) / s;
        q.z = (m10 - m01) / s;
    } else if (m00 > m11 && m00 > m22) {
        rmj_f32 s = sqrtf(1.0f + m00 - m11 - m22) * 2.0f;
        q.w = (m21 - m12) / s;
        q.x = 0.25f * s;
        q.y = (m01 + m10) / s;
        q.z = (m02 + m20) / s;
    } else if (m11 > m22) {
        rmj_f32 s = sqrtf(1.0f + m11 - m00 - m22) * 2.0f;
        q.w = (m02 - m20) / s;
        q.x = (m01 + m10) / s;
        q.y = 0.25f * s;
        q.z = (m12 + m21) / s;
    } else {
        rmj_f32 s = sqrtf(1.0f + m22 - m00 - m11) * 2.0f;
        q.w = (m10 - m01) / s;
        q.x = (m02 + m20) / s;
        q.y = (m12 + m21) / s;
        q.z = 0.25f * s;
    }
    return rmj_quat_norm(q);
}

/* ---- Matrices ---- */
rmj_mat4 rmj_mat4_id(void) {
    rmj_mat4 r;
    memset(&r, 0, sizeof(r));
    r.m[0] = 1.0f;
    r.m[5] = 1.0f;
    r.m[10] = 1.0f;
    r.m[15] = 1.0f;
    return r;
}

rmj_mat4 rmj_mat4_mul(rmj_mat4 a, rmj_mat4 b) {
    rmj_mat4 r;
    for (int c = 0; c < 4; ++c) {
        for (int row = 0; row < 4; ++row) {
            r.m[c * 4 + row] =
                a.m[0 * 4 + row] * b.m[c * 4 + 0] +
                a.m[1 * 4 + row] * b.m[c * 4 + 1] +
                a.m[2 * 4 + row] * b.m[c * 4 + 2] +
                a.m[3 * 4 + row] * b.m[c * 4 + 3];
        }
    }
    return r;
}

rmj_mat4 rmj_mat4_transpose(rmj_mat4 mat) {
    rmj_mat4 r;
    for (int c = 0; c < 4; ++c) {
        for (int row = 0; row < 4; ++row) {
            r.m[c * 4 + row] = mat.m[row * 4 + c];
        }
    }
    return r;
}

bool rmj_mat4_inverse(rmj_mat4 src, rmj_mat4* out_inv) {
    if (!out_inv) return false;
    const rmj_f32* m = src.m;
    rmj_f64 inv[16];

    inv[0]  =  (rmj_f64)m[5]*m[10]*m[15] - (rmj_f64)m[5]*m[11]*m[14] - (rmj_f64)m[9]*m[6]*m[15] + (rmj_f64)m[9]*m[7]*m[14] + (rmj_f64)m[13]*m[6]*m[11] - (rmj_f64)m[13]*m[7]*m[10];
    inv[4]  = -(rmj_f64)m[4]*m[10]*m[15] + (rmj_f64)m[4]*m[11]*m[14] + (rmj_f64)m[8]*m[6]*m[15] - (rmj_f64)m[8]*m[7]*m[14] - (rmj_f64)m[12]*m[6]*m[11] + (rmj_f64)m[12]*m[7]*m[10];
    inv[8]  =  (rmj_f64)m[4]*m[9]*m[15]  - (rmj_f64)m[4]*m[11]*m[13] - (rmj_f64)m[8]*m[5]*m[15] + (rmj_f64)m[8]*m[7]*m[13] + (rmj_f64)m[12]*m[5]*m[11] - (rmj_f64)m[12]*m[7]*m[9];
    inv[12] = -(rmj_f64)m[4]*m[9]*m[14]  + (rmj_f64)m[4]*m[10]*m[13] + (rmj_f64)m[8]*m[5]*m[14] - (rmj_f64)m[8]*m[6]*m[13] - (rmj_f64)m[12]*m[5]*m[10] + (rmj_f64)m[12]*m[6]*m[9];
    inv[1]  = -(rmj_f64)m[1]*m[10]*m[15] + (rmj_f64)m[1]*m[11]*m[14] + (rmj_f64)m[9]*m[2]*m[15] - (rmj_f64)m[9]*m[3]*m[14] - (rmj_f64)m[13]*m[2]*m[11] + (rmj_f64)m[13]*m[3]*m[10];
    inv[5]  =  (rmj_f64)m[0]*m[10]*m[15] - (rmj_f64)m[0]*m[11]*m[14] - (rmj_f64)m[8]*m[2]*m[15] + (rmj_f64)m[8]*m[3]*m[14] + (rmj_f64)m[12]*m[2]*m[11] - (rmj_f64)m[12]*m[3]*m[10];
    inv[9]  = -(rmj_f64)m[0]*m[9]*m[15]  + (rmj_f64)m[0]*m[11]*m[13] + (rmj_f64)m[8]*m[1]*m[15] - (rmj_f64)m[8]*m[3]*m[13] - (rmj_f64)m[12]*m[1]*m[11] + (rmj_f64)m[12]*m[3]*m[9];
    inv[13] =  (rmj_f64)m[0]*m[9]*m[14]  - (rmj_f64)m[0]*m[10]*m[13] - (rmj_f64)m[8]*m[1]*m[14] + (rmj_f64)m[8]*m[2]*m[13] + (rmj_f64)m[12]*m[1]*m[10] - (rmj_f64)m[12]*m[2]*m[9];
    inv[2]  =  (rmj_f64)m[1]*m[6]*m[15]  - (rmj_f64)m[1]*m[7]*m[14]  - (rmj_f64)m[5]*m[2]*m[15] + (rmj_f64)m[5]*m[3]*m[14] + (rmj_f64)m[13]*m[2]*m[7]  - (rmj_f64)m[13]*m[3]*m[6];
    inv[6]  = -(rmj_f64)m[0]*m[6]*m[15]  + (rmj_f64)m[0]*m[7]*m[14]  + (rmj_f64)m[4]*m[2]*m[15] - (rmj_f64)m[4]*m[3]*m[14] - (rmj_f64)m[12]*m[2]*m[7]  + (rmj_f64)m[12]*m[3]*m[6];
    inv[10] =  (rmj_f64)m[0]*m[5]*m[15]  - (rmj_f64)m[0]*m[7]*m[13]  - (rmj_f64)m[4]*m[1]*m[15] + (rmj_f64)m[4]*m[3]*m[13] + (rmj_f64)m[12]*m[1]*m[7]  - (rmj_f64)m[12]*m[3]*m[5];
    inv[14] = -(rmj_f64)m[0]*m[5]*m[14]  + (rmj_f64)m[0]*m[6]*m[13]  + (rmj_f64)m[4]*m[1]*m[14] - (rmj_f64)m[4]*m[2]*m[13] - (rmj_f64)m[12]*m[1]*m[6]  + (rmj_f64)m[12]*m[2]*m[5];
    inv[3]  = -(rmj_f64)m[1]*m[6]*m[11]  + (rmj_f64)m[1]*m[7]*m[10]  + (rmj_f64)m[5]*m[2]*m[11] - (rmj_f64)m[5]*m[3]*m[10] - (rmj_f64)m[9]*m[2]*m[7]   + (rmj_f64)m[9]*m[3]*m[6];
    inv[7]  =  (rmj_f64)m[0]*m[6]*m[11]  - (rmj_f64)m[0]*m[7]*m[10]  - (rmj_f64)m[4]*m[2]*m[11] + (rmj_f64)m[4]*m[3]*m[10] + (rmj_f64)m[8]*m[2]*m[7]   - (rmj_f64)m[8]*m[3]*m[6];
    inv[11] = -(rmj_f64)m[0]*m[5]*m[11]  + (rmj_f64)m[0]*m[7]*m[9]   + (rmj_f64)m[4]*m[1]*m[11] - (rmj_f64)m[4]*m[3]*m[9]  - (rmj_f64)m[8]*m[1]*m[7]   + (rmj_f64)m[8]*m[3]*m[5];
    inv[15] =  (rmj_f64)m[0]*m[5]*m[10]  - (rmj_f64)m[0]*m[6]*m[9]   - (rmj_f64)m[4]*m[1]*m[10] + (rmj_f64)m[4]*m[2]*m[9]  + (rmj_f64)m[8]*m[1]*m[6]   - (rmj_f64)m[8]*m[2]*m[5];

    rmj_f64 det = (rmj_f64)m[0] * inv[0] + (rmj_f64)m[1] * inv[4] +
                  (rmj_f64)m[2] * inv[8] + (rmj_f64)m[3] * inv[12];
    if (!isfinite(det) || fabs(det) < 1e-18) return false;
    rmj_f64 inv_det = 1.0 / det;
    for (int i = 0; i < 16; ++i) {
        rmj_f64 v = inv[i] * inv_det;
        if (!isfinite(v)) return false;
        out_inv->m[i] = (rmj_f32)v;
    }
    return true;
}

rmj_vec4 rmj_mat4_mul_v4(rmj_mat4 mat, rmj_vec4 v) {
    const rmj_f32* m = mat.m;
    return rmj_v4(
        m[0] * v.x + m[4] * v.y + m[8]  * v.z + m[12] * v.w,
        m[1] * v.x + m[5] * v.y + m[9]  * v.z + m[13] * v.w,
        m[2] * v.x + m[6] * v.y + m[10] * v.z + m[14] * v.w,
        m[3] * v.x + m[7] * v.y + m[11] * v.z + m[15] * v.w
    );
}

rmj_vec3 rmj_mat4_transform_point(rmj_mat4 mat, rmj_vec3 p) {
    rmj_vec4 v = rmj_mat4_mul_v4(mat, rmj_v4(p.x, p.y, p.z, 1.0f));
    return rmj_v3(v.x, v.y, v.z);
}

rmj_vec3 rmj_mat4_transform_dir(rmj_mat4 mat, rmj_vec3 d) {
    rmj_vec4 v = rmj_mat4_mul_v4(mat, rmj_v4(d.x, d.y, d.z, 0.0f));
    return rmj_v3(v.x, v.y, v.z);
}

rmj_mat4 rmj_mat4_translate(rmj_vec3 t) {
    rmj_mat4 r = rmj_mat4_id();
    r.m[12] = t.x;
    r.m[13] = t.y;
    r.m[14] = t.z;
    return r;
}

rmj_mat4 rmj_mat4_scale(rmj_vec3 s) {
    rmj_mat4 r = rmj_mat4_id();
    r.m[0] = s.x;
    r.m[5] = s.y;
    r.m[10] = s.z;
    return r;
}

rmj_mat4 rmj_mat4_from_trs(rmj_vec3 pos, rmj_quat rot, rmj_vec3 scale) {
    rmj_mat4 r = rmj_quat_to_mat4(rot);
    r.m[0] *= scale.x; r.m[1] *= scale.x; r.m[2] *= scale.x;
    r.m[4] *= scale.y; r.m[5] *= scale.y; r.m[6] *= scale.y;
    r.m[8] *= scale.z; r.m[9] *= scale.z; r.m[10] *= scale.z;
    r.m[12] = pos.x;
    r.m[13] = pos.y;
    r.m[14] = pos.z;
    return r;
}

rmj_mat4 rmj_mat4_look_at_rh(rmj_vec3 eye, rmj_vec3 target, rmj_vec3 up) {
    rmj_vec3 f = rmj_v3_norm_fallback(rmj_v3_sub(target, eye), rmj_v3(0.0f, 0.0f, -1.0f));
    rmj_vec3 s = rmj_v3_norm_fallback(rmj_v3_cross(f, up), rmj_v3(1.0f, 0.0f, 0.0f));
    rmj_vec3 u = rmj_v3_cross(s, f);

    rmj_mat4 r = rmj_mat4_id();
    r.m[0] = s.x; r.m[4] = s.y; r.m[8]  = s.z;
    r.m[1] = u.x; r.m[5] = u.y; r.m[9]  = u.z;
    r.m[2] = -f.x; r.m[6] = -f.y; r.m[10] = -f.z;
    r.m[12] = -rmj_v3_dot(s, eye);
    r.m[13] = -rmj_v3_dot(u, eye);
    r.m[14] =  rmj_v3_dot(f, eye);
    return r;
}

rmj_mat4 rmj_mat4_perspective_vk(rmj_f32 fov_y_rad, rmj_f32 aspect, rmj_f32 near_z, rmj_f32 far_z) {
    rmj_f32 clamped_fov = RMJ_CLAMP(fov_y_rad, 1e-4f, RMJ_PI - 1e-4f);
    rmj_f32 f = 1.0f / tanf(clamped_fov * 0.5f);
    rmj_f32 nf = near_z - far_z;
    if (fabsf(nf) < RMJ_EPS) nf = -1.0f;
    rmj_mat4 r;
    memset(&r, 0, sizeof(r));
    r.m[0]  = f / RMJ_MAX(aspect, RMJ_EPS);
    r.m[5]  = f;
    r.m[10] = far_z / nf;
    r.m[11] = -1.0f;
    r.m[14] = (far_z * near_z) / nf;
    return r;
}

rmj_mat4 rmj_mat4_perspective_vk_reverse_z_inf(rmj_f32 fov_y_rad, rmj_f32 aspect, rmj_f32 near_z) {
    rmj_f32 clamped_fov = RMJ_CLAMP(fov_y_rad, 1e-4f, RMJ_PI - 1e-4f);
    rmj_f32 f = 1.0f / tanf(clamped_fov * 0.5f);
    rmj_mat4 r;
    memset(&r, 0, sizeof(r));
    r.m[0]  = f / RMJ_MAX(aspect, RMJ_EPS);
    r.m[5]  = f;
    r.m[10] = 0.0f;
    r.m[11] = -1.0f;
    r.m[14] = near_z;
    return r;
}

rmj_mat4 rmj_mat4_ortho_vk(
    rmj_f32 left, rmj_f32 right, rmj_f32 bottom, rmj_f32 top,
    rmj_f32 near_z, rmj_f32 far_z
) {
    rmj_mat4 r = rmj_mat4_id();
    rmj_f32 rl = right - left;
    rmj_f32 tb = top - bottom;
    rmj_f32 fn = far_z - near_z;
    if (fabsf(rl) < RMJ_EPS || fabsf(tb) < RMJ_EPS || fabsf(fn) < RMJ_EPS) return r;
    r.m[0]  = 2.0f / rl;
    r.m[5]  = 2.0f / tb;
    r.m[10] = -1.0f / fn;
    r.m[12] = -(right + left) / rl;
    r.m[13] = -(top + bottom) / tb;
    r.m[14] = -near_z / fn;
    return r;
}

rmj_mat4 rmj_mat4_normal_cofactor(rmj_mat4 model) {
    rmj_vec3 c0 = rmj_v3(model.m[0], model.m[1], model.m[2]);
    rmj_vec3 c1 = rmj_v3(model.m[4], model.m[5], model.m[6]);
    rmj_vec3 c2 = rmj_v3(model.m[8], model.m[9], model.m[10]);

    rmj_vec3 r0 = rmj_v3_cross(c1, c2);
    rmj_vec3 r1 = rmj_v3_cross(c2, c0);
    rmj_vec3 r2 = rmj_v3_cross(c0, c1);

    rmj_mat4 out = rmj_mat4_id();
    out.m[0] = r0.x; out.m[1] = r0.y; out.m[2]  = r0.z;
    out.m[4] = r1.x; out.m[5] = r1.y; out.m[6]  = r1.z;
    out.m[8] = r2.x; out.m[9] = r2.y; out.m[10] = r2.z;
    return out;
}

/* ---- TRS Transform ---- */
rmj_transform rmj_transform_mul(rmj_transform parent, rmj_transform child) {
    rmj_transform out;
    rmj_vec3 scaled_child = rmj_v3_mul(parent.scale, child.pos);
    out.pos = rmj_v3_add(parent.pos, rmj_quat_rotate_v3(parent.rot, scaled_child));
    out.rot = rmj_quat_norm(rmj_quat_mul(parent.rot, child.rot));
    out.scale = rmj_v3_mul(parent.scale, child.scale);
    return out;
}

rmj_vec3 rmj_transform_point(rmj_transform tr, rmj_vec3 p) {
    return rmj_v3_add(tr.pos, rmj_quat_rotate_v3(tr.rot, rmj_v3_mul(tr.scale, p)));
}

rmj_mat4 rmj_transform_to_mat4(rmj_transform tr) {
    return rmj_mat4_from_trs(tr.pos, tr.rot, tr.scale);
}

bool rmj_transform_inverse(rmj_transform tr, rmj_transform* out_inv) {
    if (!out_inv) return false;
    if (!isfinite(tr.scale.x) || !isfinite(tr.scale.y) || !isfinite(tr.scale.z) ||
        fabsf(tr.scale.x) < RMJ_EPS || fabsf(tr.scale.y) < RMJ_EPS || fabsf(tr.scale.z) < RMJ_EPS) {
        return false;
    }
    rmj_quat nr = rmj_quat_norm(tr.rot);
    /* Non-uniform scale with non-identity rotation produces shear, which TRS cannot represent */
    bool uniform = rmj_approx_eqf(tr.scale.x, tr.scale.y, 1e-4f) &&
                   rmj_approx_eqf(tr.scale.y, tr.scale.z, 1e-4f);
    bool is_id_rot = (fabsf(nr.x) < 1e-5f && fabsf(nr.y) < 1e-5f && fabsf(nr.z) < 1e-5f);
    if (!uniform && !is_id_rot) {
        return false;
    }
    rmj_vec3 inv_s = rmj_v3(1.0f / tr.scale.x, 1.0f / tr.scale.y, 1.0f / tr.scale.z);
    rmj_quat inv_r = rmj_quat_conj(nr);
    rmj_vec3 inv_p = rmj_v3_mul(inv_s, rmj_quat_rotate_v3(inv_r, rmj_v3_neg(tr.pos)));
    out_inv->pos = inv_p;
    out_inv->rot = inv_r;
    out_inv->scale = inv_s;
    return true;
}

/* ---- AABB ---- */
rmj_aabb rmj_aabb_empty(void) {
    return (rmj_aabb){
        rmj_v3( FLT_MAX,  FLT_MAX,  FLT_MAX),
        rmj_v3(-FLT_MAX, -FLT_MAX, -FLT_MAX)
    };
}

rmj_aabb rmj_aabb_from_center_extents(rmj_vec3 center, rmj_vec3 half_extents) {
    return (rmj_aabb){ rmj_v3_sub(center, half_extents), rmj_v3_add(center, half_extents) };
}

rmj_aabb rmj_aabb_expand_point(rmj_aabb box, rmj_vec3 p) {
    return (rmj_aabb){ rmj_v3_min(box.min, p), rmj_v3_max(box.max, p) };
}

rmj_aabb rmj_aabb_merge(rmj_aabb a, rmj_aabb b) {
    return (rmj_aabb){ rmj_v3_min(a.min, b.min), rmj_v3_max(a.max, b.max) };
}

rmj_vec3 rmj_aabb_center(rmj_aabb box) {
    return rmj_v3_scale(rmj_v3_add(box.min, box.max), 0.5f);
}

rmj_vec3 rmj_aabb_extents(rmj_aabb box) {
    return rmj_v3_scale(rmj_v3_sub(box.max, box.min), 0.5f);
}

bool rmj_aabb_contains_point(rmj_aabb box, rmj_vec3 p) {
    return p.x >= box.min.x && p.x <= box.max.x &&
           p.y >= box.min.y && p.y <= box.max.y &&
           p.z >= box.min.z && p.z <= box.max.z;
}

bool rmj_aabb_intersects(rmj_aabb a, rmj_aabb b) {
    return a.min.x <= b.max.x && a.max.x >= b.min.x &&
           a.min.y <= b.max.y && a.max.y >= b.min.y &&
           a.min.z <= b.max.z && a.max.z >= b.min.z;
}

rmj_aabb rmj_aabb_transform(rmj_aabb box, rmj_mat4 mat) {
    rmj_vec3 c = rmj_aabb_center(box);
    rmj_vec3 e = rmj_aabb_extents(box);
    rmj_vec3 nc = rmj_mat4_transform_point(mat, c);
    rmj_vec3 ne = rmj_v3(
        fabsf(mat.m[0]) * e.x + fabsf(mat.m[4]) * e.y + fabsf(mat.m[8])  * e.z,
        fabsf(mat.m[1]) * e.x + fabsf(mat.m[5]) * e.y + fabsf(mat.m[9])  * e.z,
        fabsf(mat.m[2]) * e.x + fabsf(mat.m[6]) * e.y + fabsf(mat.m[10]) * e.z
    );
    return rmj_aabb_from_center_extents(nc, ne);
}

/* ---- Plane & Rays ---- */
rmj_plane rmj_plane_from_point_normal(rmj_vec3 p, rmj_vec3 normal) {
    rmj_vec3 n = rmj_v3_norm_fallback(normal, rmj_v3(0.0f, 1.0f, 0.0f));
    return (rmj_plane){ n, -rmj_v3_dot(n, p) };
}

rmj_f32 rmj_plane_distance(rmj_plane pl, rmj_vec3 p) {
    return rmj_v3_dot(pl.normal, p) + pl.d;
}

rmj_vec3 rmj_ray_at(rmj_ray r, rmj_f32 t) {
    return rmj_v3_add(r.origin, rmj_v3_scale(r.dir, t));
}

bool rmj_ray_intersect_aabb(rmj_ray r, rmj_aabb box, rmj_f32 max_t, rmj_f32* out_t) {
    if (!isfinite(max_t) || max_t < 0.0f) return false;
    rmj_f32 tmin = 0.0f;
    rmj_f32 tmax = max_t;
    const rmj_f32 o[3] = { r.origin.x, r.origin.y, r.origin.z };
    const rmj_f32 d[3] = { r.dir.x, r.dir.y, r.dir.z };
    const rmj_f32 bmin[3] = { box.min.x, box.min.y, box.min.z };
    const rmj_f32 bmax[3] = { box.max.x, box.max.y, box.max.z };

    for (int i = 0; i < 3; ++i) {
        if (!isfinite(o[i]) || !isfinite(d[i]) || !isfinite(bmin[i]) || !isfinite(bmax[i])) {
            return false;
        }
        if (fabsf(d[i]) < 1e-8f) {
            if (o[i] < bmin[i] || o[i] > bmax[i]) return false;
        } else {
            rmj_f32 inv = 1.0f / d[i];
            rmj_f32 t0 = (bmin[i] - o[i]) * inv;
            rmj_f32 t1 = (bmax[i] - o[i]) * inv;
            if (t0 > t1) { rmj_f32 tmp = t0; t0 = t1; t1 = tmp; }
            if (t0 > tmin) tmin = t0;
            if (t1 < tmax) tmax = t1;
            if (tmin > tmax) return false;
        }
    }
    if (!isfinite(tmin) || tmin > max_t) return false;
    if (out_t) *out_t = tmin;
    return true;
}

bool rmj_ray_intersect_sphere(rmj_ray r, rmj_sphere s, rmj_f32 max_t, rmj_f32* out_t) {
    if (!isfinite(max_t) || max_t < 0.0f || !isfinite(s.radius) || s.radius < 0.0f) return false;
    rmj_vec3 oc = rmj_v3_sub(r.origin, s.center);
    rmj_f32 a = rmj_v3_dot(r.dir, r.dir);
    rmj_f32 b = rmj_v3_dot(oc, r.dir);
    rmj_f32 c = rmj_v3_dot(oc, oc) - s.radius * s.radius;
    rmj_f32 disc = b * b - a * c;
    if (!isfinite(disc) || disc < 0.0f || !isfinite(a) || a < 1e-12f) return false;
    rmj_f32 sq = sqrtf(disc);
    rmj_f32 t = (-b - sq) / a;
    if (t < 0.0f) t = (-b + sq) / a;
    if (!isfinite(t) || t < 0.0f || t > max_t) return false;
    if (out_t) *out_t = t;
    return true;
}

bool rmj_ray_intersect_plane(rmj_ray r, rmj_plane pl, rmj_f32 max_t, rmj_f32* out_t) {
    if (!isfinite(max_t) || max_t < 0.0f) return false;
    rmj_f32 denom = rmj_v3_dot(pl.normal, r.dir);
    if (!isfinite(denom) || fabsf(denom) < 1e-7f) return false;
    rmj_f32 t = -(rmj_v3_dot(pl.normal, r.origin) + pl.d) / denom;
    if (!isfinite(t) || t < 0.0f || t > max_t) return false;
    if (out_t) *out_t = t;
    return true;
}

bool rmj_ray_intersect_triangle(
    rmj_ray r, rmj_vec3 v0, rmj_vec3 v1, rmj_vec3 v2,
    rmj_f32 max_t, rmj_f32* out_t, rmj_f32* out_u, rmj_f32* out_v
) {
    if (!isfinite(max_t) || max_t < 0.0f) return false;
    rmj_vec3 e1 = rmj_v3_sub(v1, v0);
    rmj_vec3 e2 = rmj_v3_sub(v2, v0);
    rmj_vec3 pvec = rmj_v3_cross(r.dir, e2);
    rmj_f32 det = rmj_v3_dot(e1, pvec);
    if (!isfinite(det) || fabsf(det) < 1e-8f) return false;
    rmj_f32 inv_det = 1.0f / det;

    rmj_vec3 tvec = rmj_v3_sub(r.origin, v0);
    rmj_f32 u = rmj_v3_dot(tvec, pvec) * inv_det;
    if (!isfinite(u) || u < 0.0f || u > 1.0f) return false;

    rmj_vec3 qvec = rmj_v3_cross(tvec, e1);
    rmj_f32 v = rmj_v3_dot(r.dir, qvec) * inv_det;
    if (!isfinite(v) || v < 0.0f || u + v > 1.0f) return false;

    rmj_f32 t = rmj_v3_dot(e2, qvec) * inv_det;
    if (!isfinite(t) || t < 0.0f || t > max_t) return false;

    if (out_t) *out_t = t;
    if (out_u) *out_u = u;
    if (out_v) *out_v = v;
    return true;
}

/* ---- Frustum (Vulkan [0, 1] NDC) ---- */
static rmj_plane norm_plane(rmj_f32 nx, rmj_f32 ny, rmj_f32 nz, rmj_f32 d) {
    rmj_f32 len_sq = nx * nx + ny * ny + nz * nz;
    if (!isfinite(len_sq) || len_sq <= 1e-16f) {
        /* Degenerate/infinite plane: mark disabled (zero normal, positive d = always inside). */
        return (rmj_plane){ rmj_v3(0.0f, 0.0f, 0.0f), 1.0f };
    }
    rmj_f32 inv = 1.0f / sqrtf(len_sq);
    return (rmj_plane){ rmj_v3(nx * inv, ny * inv, nz * inv), d * inv };
}

rmj_frustum rmj_frustum_from_vp_vk(rmj_mat4 vp, bool reverse_z) {
    const rmj_f32* m = vp.m;
    /* Rows of column-major VP */
    rmj_f32 r0x = m[0], r0y = m[4], r0z = m[8],  r0w = m[12];
    rmj_f32 r1x = m[1], r1y = m[5], r1z = m[9],  r1w = m[13];
    rmj_f32 r2x = m[2], r2y = m[6], r2z = m[10], r2w = m[14];
    rmj_f32 r3x = m[3], r3y = m[7], r3z = m[11], r3w = m[15];

    rmj_frustum f;
    f.planes[0] = norm_plane(r3x + r0x, r3y + r0y, r3z + r0z, r3w + r0w); /* Left */
    f.planes[1] = norm_plane(r3x - r0x, r3y - r0y, r3z - r0z, r3w - r0w); /* Right */
    f.planes[2] = norm_plane(r3x + r1x, r3y + r1y, r3z + r1z, r3w + r1w); /* Bottom */
    f.planes[3] = norm_plane(r3x - r1x, r3y - r1y, r3z - r1z, r3w - r1w); /* Top */
    if (reverse_z) {
        f.planes[4] = norm_plane(r3x - r2x, r3y - r2y, r3z - r2z, r3w - r2w); /* Near (z <= w) */
        f.planes[5] = norm_plane(r2x, r2y, r2z, r2w);                         /* Far (z >= 0; disabled for inf) */
    } else {
        f.planes[4] = norm_plane(r2x, r2y, r2z, r2w);                         /* Near (z >= 0) */
        f.planes[5] = norm_plane(r3x - r2x, r3y - r2y, r3z - r2z, r3w - r2w); /* Far (z <= w) */
    }
    return f;
}

bool rmj_frustum_test_sphere(const rmj_frustum* f, rmj_sphere s) {
    if (!f || !isfinite(s.radius) || s.radius < 0.0f) return false;
    for (int i = 0; i < 6; ++i) {
        const rmj_plane* p = &f->planes[i];
        if (rmj_v3_len_sq(p->normal) == 0.0f) continue; /* Disabled infinite far plane */
        if (rmj_plane_distance(*p, s.center) < -s.radius) return false;
    }
    return true;
}

bool rmj_frustum_test_aabb(const rmj_frustum* f, rmj_aabb box) {
    if (!f) return false;
    for (int i = 0; i < 6; ++i) {
        const rmj_plane* p = &f->planes[i];
        if (rmj_v3_len_sq(p->normal) == 0.0f) continue; /* Disabled infinite far plane */
        rmj_vec3 pv = rmj_v3(
            p->normal.x >= 0.0f ? box.max.x : box.min.x,
            p->normal.y >= 0.0f ? box.max.y : box.min.y,
            p->normal.z >= 0.0f ? box.max.z : box.min.z
        );
        if (rmj_plane_distance(*p, pv) < 0.0f) return false;
    }
    return true;
}

/* ---- Dual Quaternions ---- */
rmj_dquat rmj_dquat_id(void) {
    return (rmj_dquat){ { 0.0f, 0.0f, 0.0f, 1.0f }, { 0.0f, 0.0f, 0.0f, 0.0f } };
}

rmj_dquat rmj_dquat_from_rt(rmj_quat rot, rmj_vec3 trans) {
    rmj_quat r = rmj_quat_norm(rot);
    rmj_quat tq = { trans.x * 0.5f, trans.y * 0.5f, trans.z * 0.5f, 0.0f };
    return (rmj_dquat){ r, rmj_quat_mul(tq, r) };
}

rmj_dquat rmj_dquat_mul(rmj_dquat a, rmj_dquat b) {
    rmj_quat real = rmj_quat_mul(a.real, b.real);
    rmj_quat d1 = rmj_quat_mul(a.real, b.dual);
    rmj_quat d2 = rmj_quat_mul(a.dual, b.real);
    rmj_quat dual = { d1.x + d2.x, d1.y + d2.y, d1.z + d2.z, d1.w + d2.w };
    return (rmj_dquat){ real, dual };
}

rmj_dquat rmj_dquat_norm(rmj_dquat dq) {
    rmj_f32 lsq = rmj_quat_dot(dq.real, dq.real);
    if (!isfinite(lsq) || lsq <= 1e-12f) return rmj_dquat_id();
    rmj_f32 inv = 1.0f / sqrtf(lsq);
    rmj_quat r = { dq.real.x * inv, dq.real.y * inv, dq.real.z * inv, dq.real.w * inv };
    rmj_quat d = { dq.dual.x * inv, dq.dual.y * inv, dq.dual.z * inv, dq.dual.w * inv };
    /* Enforce orthogonality dot(r, d) == 0 */
    rmj_f32 dot_rd = rmj_quat_dot(r, d);
    d.x -= r.x * dot_rd;
    d.y -= r.y * dot_rd;
    d.z -= r.z * dot_rd;
    d.w -= r.w * dot_rd;
    return (rmj_dquat){ r, d };
}

rmj_dquat rmj_dquat_blend4(const rmj_dquat dqs[4], const rmj_f32 weights[4]) {
    if (!dqs || !weights) return rmj_dquat_id();
    rmj_dquat out = { { 0.0f, 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f, 0.0f } };
    rmj_quat ref = rmj_quat_id();
    bool has_ref = false;
    for (int i = 0; i < 4; ++i) {
        rmj_f32 w = weights[i];
        if (!isfinite(w) || w <= 0.0f) continue;
        if (!has_ref) {
            ref = dqs[i].real;
            has_ref = true;
        } else if (rmj_quat_dot(ref, dqs[i].real) < 0.0f) {
            w = -w;
        }
        out.real.x += dqs[i].real.x * w;
        out.real.y += dqs[i].real.y * w;
        out.real.z += dqs[i].real.z * w;
        out.real.w += dqs[i].real.w * w;
        out.dual.x += dqs[i].dual.x * w;
        out.dual.y += dqs[i].dual.y * w;
        out.dual.z += dqs[i].dual.z * w;
        out.dual.w += dqs[i].dual.w * w;
    }
    if (!has_ref) return rmj_dquat_id();
    return rmj_dquat_norm(out);
}

rmj_vec3 rmj_dquat_transform_point(rmj_dquat dq, rmj_vec3 p) {
    rmj_dquat n = rmj_dquat_norm(dq);
    rmj_quat tq = rmj_quat_mul(n.dual, rmj_quat_conj(n.real));
    rmj_vec3 t = rmj_v3(tq.x * 2.0f, tq.y * 2.0f, tq.z * 2.0f);
    return rmj_v3_add(rmj_quat_rotate_v3(n.real, p), t);
}

rmj_vec3 rmj_dquat_transform_dir(rmj_dquat dq, rmj_vec3 v) {
    return rmj_quat_rotate_v3(rmj_dquat_norm(dq).real, v);
}

/* ---- Catmull-Rom Splines ---- */
rmj_vec3 rmj_catmull_rom_eval(rmj_vec3 p0, rmj_vec3 p1, rmj_vec3 p2, rmj_vec3 p3, rmj_f32 t) {
    rmj_f32 t2 = t * t;
    rmj_f32 t3 = t2 * t;
    rmj_f32 c0 = -0.5f * t3 + t2 - 0.5f * t;
    rmj_f32 c1 =  1.5f * t3 - 2.5f * t2 + 1.0f;
    rmj_f32 c2 = -1.5f * t3 + 2.0f * t2 + 0.5f * t;
    rmj_f32 c3 =  0.5f * t3 - 0.5f * t2;
    return rmj_v3(
        p0.x * c0 + p1.x * c1 + p2.x * c2 + p3.x * c3,
        p0.y * c0 + p1.y * c1 + p2.y * c2 + p3.y * c3,
        p0.z * c0 + p1.z * c1 + p2.z * c2 + p3.z * c3
    );
}

rmj_vec3 rmj_catmull_rom_tangent(rmj_vec3 p0, rmj_vec3 p1, rmj_vec3 p2, rmj_vec3 p3, rmj_f32 t) {
    rmj_f32 t2 = t * t;
    rmj_f32 c0 = -1.5f * t2 + 2.0f * t - 0.5f;
    rmj_f32 c1 =  4.5f * t2 - 5.0f * t;
    rmj_f32 c2 = -4.5f * t2 + 4.0f * t + 0.5f;
    rmj_f32 c3 =  1.5f * t2 - t;
    return rmj_v3(
        p0.x * c0 + p1.x * c1 + p2.x * c2 + p3.x * c3,
        p0.y * c0 + p1.y * c1 + p2.y * c2 + p3.y * c3,
        p0.z * c0 + p1.z * c1 + p2.z * c2 + p3.z * c3
    );
}

/* ---- Quadric Error Metric ---- */
rmj_qem_sym4 rmj_qem_zero(void) {
    rmj_qem_sym4 q;
    memset(&q, 0, sizeof(q));
    return q;
}

rmj_qem_sym4 rmj_qem_from_plane(rmj_f64 nx, rmj_f64 ny, rmj_f64 nz, rmj_f64 d) {
    rmj_qem_sym4 q;
    q.m[0] = nx * nx; q.m[1] = nx * ny; q.m[2] = nx * nz; q.m[3] = nx * d;
    q.m[4] = ny * ny; q.m[5] = ny * nz; q.m[6] = ny * d;
    q.m[7] = nz * nz; q.m[8] = nz * d;
    q.m[9] = d * d;
    return q;
}

rmj_qem_sym4 rmj_qem_add(rmj_qem_sym4 a, rmj_qem_sym4 b) {
    rmj_qem_sym4 r;
    for (int i = 0; i < 10; ++i) r.m[i] = a.m[i] + b.m[i];
    return r;
}

rmj_f64 rmj_qem_eval(rmj_qem_sym4 q, rmj_vec3 v) {
    rmj_f64 x = (rmj_f64)v.x;
    rmj_f64 y = (rmj_f64)v.y;
    rmj_f64 z = (rmj_f64)v.z;
    return q.m[0]*x*x + 2.0*q.m[1]*x*y + 2.0*q.m[2]*x*z + 2.0*q.m[3]*x +
           q.m[4]*y*y + 2.0*q.m[5]*y*z + 2.0*q.m[6]*y +
           q.m[7]*z*z + 2.0*q.m[8]*z + q.m[9];
}

rmj_vec3 rmj_qem_solve_optimal(rmj_qem_sym4 q, rmj_vec3 v0, rmj_vec3 v1) {
    rmj_f64 a00 = q.m[0], a01 = q.m[1], a02 = q.m[2], b0 = -q.m[3];
    rmj_f64 a11 = q.m[4], a12 = q.m[5], b1 = -q.m[6];
    rmj_f64 a22 = q.m[7], b2 = -q.m[8];

    rmj_f64 c00 = a11 * a22 - a12 * a12;
    rmj_f64 c01 = a02 * a12 - a01 * a22;
    rmj_f64 c02 = a01 * a12 - a02 * a11;
    rmj_f64 det = a00 * c00 + a01 * c01 + a02 * c02;

    if (fabs(det) > 1e-10) {
        rmj_f64 c11 = a00 * a22 - a02 * a02;
        rmj_f64 c12 = a01 * a02 - a00 * a12;
        rmj_f64 c22 = a00 * a11 - a01 * a01;
        rmj_f64 inv = 1.0 / det;
        rmj_vec3 opt = rmj_v3(
            (rmj_f32)((c00 * b0 + c01 * b1 + c02 * b2) * inv),
            (rmj_f32)((c01 * b0 + c11 * b1 + c12 * b2) * inv),
            (rmj_f32)((c02 * b0 + c12 * b1 + c22 * b2) * inv)
        );
        return opt;
    }

    rmj_vec3 mid = rmj_v3_lerp(v0, v1, 0.5f);
    rmj_f64 e0 = rmj_qem_eval(q, v0);
    rmj_f64 e1 = rmj_qem_eval(q, v1);
    rmj_f64 em = rmj_qem_eval(q, mid);
    if (e0 <= e1 && e0 <= em) return v0;
    if (e1 <= em) return v1;
    return mid;
}
