#ifndef RAMANUJ_CORE_TYPES_H
#define RAMANUJ_CORE_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef uint8_t  u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int8_t   i8;
typedef int16_t  i16;
typedef int32_t  i32;
typedef int64_t  i64;
typedef float    f32;
typedef double   f64;

#define RMJ_ARRAY_COUNT(a) (sizeof(a) / sizeof((a)[0]))
#define RMJ_MIN(a, b) ((a) < (b) ? (a) : (b))
#define RMJ_MAX(a, b) ((a) > (b) ? (a) : (b))
#define RMJ_CLAMP(x, lo, hi) (RMJ_MIN(RMJ_MAX((x), (lo)), (hi)))
#define RMJ_PI 3.14159265358979323846f
#define RMJ_EPSILON 1e-6f

typedef struct rmj_vec2 {
    f32 x, y;
} rmj_vec2;

typedef struct rmj_vec3 {
    f32 x, y, z;
} rmj_vec3;

typedef struct rmj_vec4 {
    f32 x, y, z, w;
} rmj_vec4;

typedef struct rmj_quat {
    f32 x, y, z, w;
} rmj_quat;

/* Column-major 4x4 matrix */
typedef struct rmj_mat4 {
    f32 m[16];
} rmj_mat4;

typedef struct rmj_aabb {
    rmj_vec3 min;
    rmj_vec3 max;
} rmj_aabb;

typedef struct rmj_ray {
    rmj_vec3 origin;
    rmj_vec3 dir;
    f32 t_min;
    f32 t_max;
} rmj_ray;

#ifndef RMJ_MAX_SKIN_BONES
#define RMJ_MAX_SKIN_BONES 128U
#endif

typedef struct rmj_vertex {
    rmj_vec3 pos;
    rmj_vec3 normal;
    rmj_vec2 uv;
    rmj_vec4 color;
    u8 joints[4];
    rmj_vec4 weights;
} rmj_vertex;

typedef struct rmj_render_mesh {
    const rmj_vertex* vertices;
    u32 vertex_count;
    const u32* indices;
    u32 index_count;
} rmj_render_mesh;

static inline rmj_vec3 rmj_v3(f32 x, f32 y, f32 z) {
    return (rmj_vec3){x, y, z};
}

static inline rmj_vec4 rmj_v4(f32 x, f32 y, f32 z, f32 w) {
    return (rmj_vec4){x, y, z, w};
}

static inline rmj_vec3 rmj_v3_add(rmj_vec3 a, rmj_vec3 b) {
    return (rmj_vec3){a.x + b.x, a.y + b.y, a.z + b.z};
}

static inline rmj_vec3 rmj_v3_sub(rmj_vec3 a, rmj_vec3 b) {
    return (rmj_vec3){a.x - b.x, a.y - b.y, a.z - b.z};
}

static inline rmj_vec3 rmj_v3_mul(rmj_vec3 a, rmj_vec3 b) {
    return (rmj_vec3){a.x * b.x, a.y * b.y, a.z * b.z};
}

static inline rmj_vec3 rmj_v3_scale(rmj_vec3 a, f32 s) {
    return (rmj_vec3){a.x * s, a.y * s, a.z * s};
}

static inline f32 rmj_v3_dot(rmj_vec3 a, rmj_vec3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static inline rmj_vec3 rmj_v3_cross(rmj_vec3 a, rmj_vec3 b) {
    return (rmj_vec3){
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

static inline f32 rmj_v3_len_sq(rmj_vec3 a) {
    return rmj_v3_dot(a, a);
}

static inline f32 rmj_v3_len(rmj_vec3 a) {
    return sqrtf(rmj_v3_len_sq(a));
}

static inline rmj_vec3 rmj_v3_norm(rmj_vec3 a) {
    f32 len = rmj_v3_len(a);
    if (len < 1e-8f) return (rmj_vec3){0.0f, 0.0f, 0.0f};
    f32 inv = 1.0f / len;
    return (rmj_vec3){a.x * inv, a.y * inv, a.z * inv};
}

static inline rmj_vec3 rmj_v3_lerp(rmj_vec3 a, rmj_vec3 b, f32 t) {
    return rmj_v3_add(a, rmj_v3_scale(rmj_v3_sub(b, a), t));
}

static inline rmj_vec3 rmj_v3_min(rmj_vec3 a, rmj_vec3 b) {
    return (rmj_vec3){RMJ_MIN(a.x, b.x), RMJ_MIN(a.y, b.y), RMJ_MIN(a.z, b.z)};
}

static inline rmj_vec3 rmj_v3_max(rmj_vec3 a, rmj_vec3 b) {
    return (rmj_vec3){RMJ_MAX(a.x, b.x), RMJ_MAX(a.y, b.y), RMJ_MAX(a.z, b.z)};
}

static inline rmj_aabb rmj_aabb_empty(void) {
    return (rmj_aabb){
        { 1e30f,  1e30f,  1e30f},
        {-1e30f, -1e30f, -1e30f}
    };
}

static inline rmj_aabb rmj_aabb_expand_pt(rmj_aabb b, rmj_vec3 p) {
    return (rmj_aabb){rmj_v3_min(b.min, p), rmj_v3_max(b.max, p)};
}

static inline rmj_aabb rmj_aabb_merge(rmj_aabb a, rmj_aabb b) {
    return (rmj_aabb){rmj_v3_min(a.min, b.min), rmj_v3_max(a.max, b.max)};
}

static inline rmj_vec3 rmj_aabb_center(rmj_aabb b) {
    return rmj_v3_scale(rmj_v3_add(b.min, b.max), 0.5f);
}

static inline f32 rmj_aabb_surface_area(rmj_aabb b) {
    rmj_vec3 d = rmj_v3_sub(b.max, b.min);
    if (d.x < 0.0f || d.y < 0.0f || d.z < 0.0f) return 0.0f;
    return 2.0f * (d.x * d.y + d.y * d.z + d.z * d.x);
}

rmj_quat rmj_quat_identity(void);
rmj_quat rmj_quat_from_axis_angle(rmj_vec3 axis, f32 radians);
rmj_quat rmj_quat_norm(rmj_quat q);
rmj_quat rmj_quat_mul(rmj_quat a, rmj_quat b);
rmj_quat rmj_quat_slerp(rmj_quat a, rmj_quat b, f32 t);
rmj_vec3 rmj_quat_rotate(rmj_quat q, rmj_vec3 v);

rmj_mat4 rmj_mat4_identity(void);
rmj_mat4 rmj_mat4_mul(rmj_mat4 a, rmj_mat4 b);
rmj_mat4 rmj_mat4_translate(rmj_vec3 t);
rmj_mat4 rmj_mat4_scale(rmj_vec3 s);
rmj_mat4 rmj_mat4_from_quat(rmj_quat q);
rmj_mat4 rmj_mat4_trs(rmj_vec3 t, rmj_quat r, rmj_vec3 s);
rmj_mat4 rmj_mat4_perspective(f32 fov_rad, f32 aspect, f32 z_near, f32 z_far);
rmj_mat4 rmj_mat4_perspective_zo(f32 fov_rad, f32 aspect, f32 z_near, f32 z_far);
rmj_mat4 rmj_mat4_ortho_zo(f32 left, f32 right, f32 bottom, f32 top, f32 z_near, f32 z_far);
rmj_mat4 rmj_mat4_look_at(rmj_vec3 eye, rmj_vec3 target, rmj_vec3 up);
rmj_mat4 rmj_mat4_inverse(rmj_mat4 m);
rmj_vec4 rmj_mat4_mul_v4(rmj_mat4 m, rmj_vec4 v);

/* Deterministic fast PRNG (xorshift32 / PCG-like) for path tracing & NPC variance */
typedef struct rmj_rng {
    u64 state;
} rmj_rng;

static inline void rmj_rng_seed(rmj_rng* r, u64 seed) {
    r->state = seed ? seed : 0x853c49e6748fea9bULL;
}

static inline u32 rmj_rng_u32(rmj_rng* r) {
    u64 x = r->state;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    r->state = x;
    return (u32)((x * 0x2545F4914F6CDD1DULL) >> 32);
}

static inline f32 rmj_rng_f32(rmj_rng* r) {
    return (f32)(rmj_rng_u32(r) >> 8) * (1.0f / 16777216.0f);
}

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_CORE_TYPES_H */
