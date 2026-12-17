#include "ramanuj/core/types.h"
#include <string.h>

rmj_quat rmj_quat_identity(void) {
    return (rmj_quat){0.0f, 0.0f, 0.0f, 1.0f};
}

rmj_quat rmj_quat_from_axis_angle(rmj_vec3 axis, f32 radians) {
    rmj_vec3 n = rmj_v3_norm(axis);
    f32 half = radians * 0.5f;
    f32 s = sinf(half);
    return (rmj_quat){n.x * s, n.y * s, n.z * s, cosf(half)};
}

rmj_quat rmj_quat_norm(rmj_quat q) {
    f32 len = sqrtf(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (len < 1e-8f) return rmj_quat_identity();
    f32 inv = 1.0f / len;
    return (rmj_quat){q.x * inv, q.y * inv, q.z * inv, q.w * inv};
}

rmj_quat rmj_quat_mul(rmj_quat a, rmj_quat b) {
    return (rmj_quat){
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z
    };
}

rmj_quat rmj_quat_slerp(rmj_quat a, rmj_quat b, f32 t) {
    f32 dot = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    if (dot < 0.0f) {
        b.x = -b.x; b.y = -b.y; b.z = -b.z; b.w = -b.w;
        dot = -dot;
    }
    if (dot > 0.9995f) {
        rmj_quat r = {
            a.x + t * (b.x - a.x),
            a.y + t * (b.y - a.y),
            a.z + t * (b.z - a.z),
            a.w + t * (b.w - a.w)
        };
        return rmj_quat_norm(r);
    }
    f32 theta0 = acosf(RMJ_CLAMP(dot, -1.0f, 1.0f));
    f32 theta = theta0 * t;
    f32 sin_theta = sinf(theta);
    f32 sin_theta0 = sinf(theta0);
    f32 s0 = cosf(theta) - dot * sin_theta / sin_theta0;
    f32 s1 = sin_theta / sin_theta0;
    return (rmj_quat){
        s0 * a.x + s1 * b.x,
        s0 * a.y + s1 * b.y,
        s0 * a.z + s1 * b.z,
        s0 * a.w + s1 * b.w
    };
}

rmj_vec3 rmj_quat_rotate(rmj_quat q, rmj_vec3 v) {
    rmj_vec3 u = {q.x, q.y, q.z};
    f32 s = q.w;
    rmj_vec3 t1 = rmj_v3_scale(u, 2.0f * rmj_v3_dot(u, v));
    rmj_vec3 t2 = rmj_v3_scale(v, s * s - rmj_v3_dot(u, u));
    rmj_vec3 t3 = rmj_v3_scale(rmj_v3_cross(u, v), 2.0f * s);
    return rmj_v3_add(rmj_v3_add(t1, t2), t3);
}

rmj_mat4 rmj_mat4_identity(void) {
    rmj_mat4 r;
    memset(&r, 0, sizeof(r));
    r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f;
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

rmj_mat4 rmj_mat4_translate(rmj_vec3 t) {
    rmj_mat4 r = rmj_mat4_identity();
    r.m[12] = t.x;
    r.m[13] = t.y;
    r.m[14] = t.z;
    return r;
}

rmj_mat4 rmj_mat4_scale(rmj_vec3 s) {
    rmj_mat4 r = rmj_mat4_identity();
    r.m[0] = s.x;
    r.m[5] = s.y;
    r.m[10] = s.z;
    return r;
}

rmj_mat4 rmj_mat4_from_quat(rmj_quat q) {
    q = rmj_quat_norm(q);
    f32 xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    f32 xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    f32 wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;

    rmj_mat4 r = rmj_mat4_identity();
    r.m[0] = 1.0f - 2.0f * (yy + zz);
    r.m[1] = 2.0f * (xy + wz);
    r.m[2] = 2.0f * (xz - wy);

    r.m[4] = 2.0f * (xy - wz);
    r.m[5] = 1.0f - 2.0f * (xx + zz);
    r.m[6] = 2.0f * (yz + wx);

    r.m[8] = 2.0f * (xz + wy);
    r.m[9] = 2.0f * (yz - wx);
    r.m[10] = 1.0f - 2.0f * (xx + yy);
    return r;
}

rmj_mat4 rmj_mat4_trs(rmj_vec3 t, rmj_quat r, rmj_vec3 s) {
    rmj_mat4 mr = rmj_mat4_from_quat(r);
    rmj_mat4 ms = rmj_mat4_scale(s);
    rmj_mat4 mt = rmj_mat4_translate(t);
    return rmj_mat4_mul(mt, rmj_mat4_mul(mr, ms));
}

rmj_mat4 rmj_mat4_perspective(f32 fov_rad, f32 aspect, f32 z_near, f32 z_far) {
    f32 f = 1.0f / tanf(fov_rad * 0.5f);
    rmj_mat4 r;
    memset(&r, 0, sizeof(r));
    r.m[0] = f / (aspect > 1e-5f ? aspect : 1.0f);
    r.m[5] = f;
    r.m[10] = -(z_far + z_near) / (z_far - z_near);
    r.m[11] = -1.0f;
    r.m[14] = -(2.0f * z_far * z_near) / (z_far - z_near);
    return r;
}

rmj_mat4 rmj_mat4_perspective_zo(f32 fov_rad, f32 aspect, f32 z_near, f32 z_far) {
    f32 f = 1.0f / tanf(fov_rad * 0.5f);
    f32 fn = (z_far - z_near);
    if (fabsf(fn) < 1e-6f) fn = 1.0f;
    rmj_mat4 r;
    memset(&r, 0, sizeof(r));
    r.m[0] = f / (aspect > 1e-5f ? aspect : 1.0f);
    r.m[5] = f;
    r.m[10] = -z_far / fn;
    r.m[11] = -1.0f;
    r.m[14] = -(z_far * z_near) / fn;
    return r;
}

rmj_mat4 rmj_mat4_look_at(rmj_vec3 eye, rmj_vec3 target, rmj_vec3 up) {
    rmj_vec3 f = rmj_v3_norm(rmj_v3_sub(target, eye));
    rmj_vec3 s = rmj_v3_norm(rmj_v3_cross(f, up));
    rmj_vec3 u = rmj_v3_cross(s, f);

    rmj_mat4 r = rmj_mat4_identity();
    r.m[0] = s.x;  r.m[4] = s.y;  r.m[8]  = s.z;
    r.m[1] = u.x;  r.m[5] = u.y;  r.m[9]  = u.z;
    r.m[2] = -f.x; r.m[6] = -f.y; r.m[10] = -f.z;
    r.m[12] = -rmj_v3_dot(s, eye);
    r.m[13] = -rmj_v3_dot(u, eye);
    r.m[14] =  rmj_v3_dot(f, eye);
    return r;
}

rmj_mat4 rmj_mat4_ortho_zo(f32 left, f32 right, f32 bottom, f32 top, f32 z_near, f32 z_far) {
    rmj_mat4 r;
    memset(&r, 0, sizeof(r));
    f32 rl = (right - left);
    f32 tb = (top - bottom);
    f32 fn = (z_far - z_near);
    if (fabsf(rl) < 1e-6f) rl = 1.0f;
    if (fabsf(tb) < 1e-6f) tb = 1.0f;
    if (fabsf(fn) < 1e-6f) fn = 1.0f;
    r.m[0]  =  2.0f / rl;
    r.m[5]  =  2.0f / tb;
    r.m[10] = -1.0f / fn;
    r.m[12] = -(right + left) / rl;
    r.m[13] = -(top + bottom) / tb;
    r.m[14] = -z_near / fn;
    r.m[15] =  1.0f;
    return r;
}

rmj_mat4 rmj_mat4_inverse(rmj_mat4 m) {
    const f32* a = m.m;
    f32 inv[16];
    inv[0]  =  a[5]*a[10]*a[15] - a[5]*a[11]*a[14] - a[9]*a[6]*a[15] + a[9]*a[7]*a[14] + a[13]*a[6]*a[11] - a[13]*a[7]*a[10];
    inv[4]  = -a[4]*a[10]*a[15] + a[4]*a[11]*a[14] + a[8]*a[6]*a[15] - a[8]*a[7]*a[14] - a[12]*a[6]*a[11] + a[12]*a[7]*a[10];
    inv[8]  =  a[4]*a[9]*a[15]  - a[4]*a[11]*a[13] - a[8]*a[5]*a[15] + a[8]*a[7]*a[13] + a[12]*a[5]*a[11] - a[12]*a[7]*a[9];
    inv[12] = -a[4]*a[9]*a[14]  + a[4]*a[10]*a[13] + a[8]*a[5]*a[14] - a[8]*a[6]*a[13] - a[12]*a[5]*a[10] + a[12]*a[6]*a[9];
    inv[1]  = -a[1]*a[10]*a[15] + a[1]*a[11]*a[14] + a[9]*a[2]*a[15] - a[9]*a[3]*a[14] - a[13]*a[2]*a[11] + a[13]*a[3]*a[10];
    inv[5]  =  a[0]*a[10]*a[15] - a[0]*a[11]*a[14] - a[8]*a[2]*a[15] + a[8]*a[3]*a[14] + a[12]*a[2]*a[11] - a[12]*a[3]*a[10];
    inv[9]  = -a[0]*a[9]*a[15]  + a[0]*a[11]*a[13] + a[8]*a[1]*a[15] - a[8]*a[3]*a[13] - a[12]*a[1]*a[11] + a[12]*a[3]*a[9];
    inv[13] =  a[0]*a[9]*a[14]  - a[0]*a[10]*a[13] - a[8]*a[1]*a[14] + a[8]*a[2]*a[13] + a[12]*a[1]*a[10] - a[12]*a[2]*a[9];
    inv[2]  =  a[1]*a[6]*a[15]  - a[1]*a[7]*a[14]  - a[5]*a[2]*a[15] + a[5]*a[3]*a[14] + a[13]*a[2]*a[7]  - a[13]*a[3]*a[6];
    inv[6]  = -a[0]*a[6]*a[15]  + a[0]*a[7]*a[14]  + a[4]*a[2]*a[15] - a[4]*a[3]*a[14] - a[12]*a[2]*a[7]  + a[12]*a[3]*a[6];
    inv[10] =  a[0]*a[5]*a[15]  - a[0]*a[7]*a[13]  - a[4]*a[1]*a[15] + a[4]*a[3]*a[13] + a[12]*a[1]*a[7]  - a[12]*a[3]*a[5];
    inv[14] = -a[0]*a[5]*a[14]  + a[0]*a[6]*a[13]  + a[4]*a[1]*a[14] - a[4]*a[2]*a[13] - a[12]*a[1]*a[6]  + a[12]*a[2]*a[5];
    inv[3]  = -a[1]*a[6]*a[11]  + a[1]*a[7]*a[10]  + a[5]*a[2]*a[11] - a[5]*a[3]*a[10] - a[9]*a[2]*a[7]   + a[9]*a[3]*a[6];
    inv[7]  =  a[0]*a[6]*a[11]  - a[0]*a[7]*a[10]  - a[4]*a[2]*a[11] + a[4]*a[3]*a[10] + a[8]*a[2]*a[7]   - a[8]*a[3]*a[6];
    inv[11] = -a[0]*a[5]*a[11]  + a[0]*a[7]*a[9]   + a[4]*a[1]*a[11] - a[4]*a[3]*a[9]  - a[8]*a[1]*a[7]   + a[8]*a[3]*a[5];
    inv[15] =  a[0]*a[5]*a[10]  - a[0]*a[6]*a[9]   - a[4]*a[1]*a[10] + a[4]*a[2]*a[9]  + a[8]*a[1]*a[6]   - a[8]*a[2]*a[5];

    f32 det = a[0]*inv[0] + a[1]*inv[4] + a[2]*inv[8] + a[3]*inv[12];
    if (fabsf(det) < 1e-12f) return rmj_mat4_identity();
    f32 inv_det = 1.0f / det;
    rmj_mat4 out;
    for (int i = 0; i < 16; ++i) out.m[i] = inv[i] * inv_det;
    return out;
}

rmj_vec4 rmj_mat4_mul_v4(rmj_mat4 m, rmj_vec4 v) {
    return (rmj_vec4){
        m.m[0] * v.x + m.m[4] * v.y + m.m[8]  * v.z + m.m[12] * v.w,
        m.m[1] * v.x + m.m[5] * v.y + m.m[9]  * v.z + m.m[13] * v.w,
        m.m[2] * v.x + m.m[6] * v.y + m.m[10] * v.z + m.m[14] * v.w,
        m.m[3] * v.x + m.m[7] * v.y + m.m[11] * v.z + m.m[15] * v.w
    };
}
