#include "ramanuj/render/culling.h"
#include "ramanuj/core/alloc.h"

#include <math.h>
#include <string.h>

static rmj_plane normalize_plane(f32 a, f32 b, f32 c, f32 d) {
    f32 len = sqrtf(a * a + b * b + c * c);
    if (len < 1e-8f) return (rmj_plane){0.0f, 1.0f, 0.0f, 0.0f};
    f32 inv = 1.0f / len;
    return (rmj_plane){a * inv, b * inv, c * inv, d * inv};
}

rmj_frustum rmj_frustum_extract(rmj_mat4 vp) {
    /* Column-major clip space rows: r_k = (m[k], m[k+4], m[k+8], m[k+12]) */
    rmj_frustum f;
    f.planes[0] = normalize_plane(vp.m[3] + vp.m[0], vp.m[7] + vp.m[4], vp.m[11] + vp.m[8],  vp.m[15] + vp.m[12]); /* Left */
    f.planes[1] = normalize_plane(vp.m[3] - vp.m[0], vp.m[7] - vp.m[4], vp.m[11] - vp.m[8],  vp.m[15] - vp.m[12]); /* Right */
    f.planes[2] = normalize_plane(vp.m[3] + vp.m[1], vp.m[7] + vp.m[5], vp.m[11] + vp.m[9],  vp.m[15] + vp.m[13]); /* Bottom */
    f.planes[3] = normalize_plane(vp.m[3] - vp.m[1], vp.m[7] - vp.m[5], vp.m[11] - vp.m[9],  vp.m[15] - vp.m[13]); /* Top */
    f.planes[4] = normalize_plane(vp.m[3] + vp.m[2], vp.m[7] + vp.m[6], vp.m[11] + vp.m[10], vp.m[15] + vp.m[14]); /* Near */
    f.planes[5] = normalize_plane(vp.m[3] - vp.m[2], vp.m[7] - vp.m[6], vp.m[11] - vp.m[10], vp.m[15] - vp.m[14]); /* Far */
    return f;
}

rmj_aabb rmj_aabb_transform(rmj_aabb local_aabb, rmj_mat4 model) {
    rmj_vec3 lc = rmj_v3_scale(rmj_v3_add(local_aabb.min, local_aabb.max), 0.5f);
    rmj_vec3 le = rmj_v3_scale(rmj_v3_sub(local_aabb.max, local_aabb.min), 0.5f);

    rmj_vec4 wc4 = rmj_mat4_mul_v4(model, rmj_v4(lc.x, lc.y, lc.z, 1.0f));
    rmj_vec3 wc = rmj_v3(wc4.x, wc4.y, wc4.z);

    rmj_vec3 we = {
        fabsf(model.m[0]) * le.x + fabsf(model.m[4]) * le.y + fabsf(model.m[8])  * le.z,
        fabsf(model.m[1]) * le.x + fabsf(model.m[5]) * le.y + fabsf(model.m[9])  * le.z,
        fabsf(model.m[2]) * le.x + fabsf(model.m[6]) * le.y + fabsf(model.m[10]) * le.z
    };
    return (rmj_aabb){rmj_v3_sub(wc, we), rmj_v3_add(wc, we)};
}

bool rmj_frustum_test_aabb(const rmj_frustum* f, rmj_aabb b) {
    if (!f) return true;
    for (int i = 0; i < 6; ++i) {
        const rmj_plane* p = &f->planes[i];
        f32 px = (p->nx >= 0.0f) ? b.max.x : b.min.x;
        f32 py = (p->ny >= 0.0f) ? b.max.y : b.min.y;
        f32 pz = (p->nz >= 0.0f) ? b.max.z : b.min.z;
        if (p->nx * px + p->ny * py + p->nz * pz + p->d < 0.0f) {
            return false;
        }
    }
    return true;
}

bool rmj_hiz_init(rmj_hiz_buffer* hz, u32 width, u32 height) {
    if (!hz) return false;
    memset(hz, 0, sizeof(*hz));
    hz->width = RMJ_MAX(16U, width);
    hz->height = RMJ_MAX(16U, height);

    u32 w = hz->width;
    u32 h = hz->height;
    u32 lvl = 0;
    while (lvl < RMJ_HIZ_MAX_MIPS) {
        hz->mip_w[lvl] = w;
        hz->mip_h[lvl] = h;
        hz->mips[lvl] = (f32*)rmj_alloc(RMJ_MEM_RENDER, (size_t)w * h * sizeof(f32));
        if (!hz->mips[lvl]) {
            rmj_hiz_destroy(hz);
            return false;
        }
        lvl++;
        if (w == 1 && h == 1) break;
        w = RMJ_MAX(1U, w / 2U);
        h = RMJ_MAX(1U, h / 2U);
    }
    hz->mip_count = lvl;
    rmj_hiz_clear(hz);
    return true;
}

void rmj_hiz_destroy(rmj_hiz_buffer* hz) {
    if (!hz) return;
    for (u32 i = 0; i < RMJ_HIZ_MAX_MIPS; ++i) {
        rmj_free(RMJ_MEM_RENDER, hz->mips[i]);
        hz->mips[i] = NULL;
    }
    hz->mip_count = 0;
}

void rmj_hiz_clear(rmj_hiz_buffer* hz) {
    if (!hz || !hz->mips[0]) return;
    size_t n = (size_t)hz->mip_w[0] * hz->mip_h[0];
    for (size_t i = 0; i < n; ++i) {
        hz->mips[0][i] = 1.0f;
    }
}

static f32 hiz_edge(f32 ax, f32 ay, f32 bx, f32 by, f32 px, f32 py) {
    return (px - ax) * (by - ay) - (py - ay) * (bx - ax);
}

static void hiz_raster_tri(rmj_hiz_buffer* hz, rmj_vec4 c0, rmj_vec4 c1, rmj_vec4 c2) {
    if (c0.w <= 0.05f || c1.w <= 0.05f || c2.w <= 0.05f) return;
    f32 iw0 = 1.0f / c0.w, iw1 = 1.0f / c1.w, iw2 = 1.0f / c2.w;
    f32 w = (f32)hz->mip_w[0];
    f32 h = (f32)hz->mip_h[0];

    f32 x0 = (c0.x * iw0 * 0.5f + 0.5f) * w;
    f32 y0 = (0.5f - c0.y * iw0 * 0.5f) * h;
    f32 z0 = c0.z * iw0 * 0.5f + 0.5f;

    f32 x1 = (c1.x * iw1 * 0.5f + 0.5f) * w;
    f32 y1 = (0.5f - c1.y * iw1 * 0.5f) * h;
    f32 z1 = c1.z * iw1 * 0.5f + 0.5f;

    f32 x2 = (c2.x * iw2 * 0.5f + 0.5f) * w;
    f32 y2 = (0.5f - c2.y * iw2 * 0.5f) * h;
    f32 z2 = c2.z * iw2 * 0.5f + 0.5f;

    f32 area = hiz_edge(x0, y0, x1, y1, x2, y2);
    if (fabsf(area) <= 1e-4f) return;
    if (area < 0.0f) return; /* Front-faces only in Y-down screen space */
    f32 inv_area = 1.0f / area;

    int min_x = RMJ_MAX(0, (int)ceilf(RMJ_MIN(x0, RMJ_MIN(x1, x2))));
    int max_x = RMJ_MIN((int)hz->mip_w[0] - 1, (int)floorf(RMJ_MAX(x0, RMJ_MAX(x1, x2))));
    int min_y = RMJ_MAX(0, (int)ceilf(RMJ_MIN(y0, RMJ_MIN(y1, y2))));
    int max_y = RMJ_MIN((int)hz->mip_h[0] - 1, (int)floorf(RMJ_MAX(y0, RMJ_MAX(y1, y2))));

    for (int py = min_y; py <= max_y; ++py) {
        for (int px = min_x; px <= max_x; ++px) {
            f32 cx = (f32)px + 0.5f;
            f32 cy = (f32)py + 0.5f;
            f32 b0 = hiz_edge(x1, y1, x2, y2, cx, cy) * inv_area;
            f32 b1 = hiz_edge(x2, y2, x0, y0, cx, cy) * inv_area;
            f32 b2 = hiz_edge(x0, y0, x1, y1, cx, cy) * inv_area;
            if (b0 < 0.0f || b1 < 0.0f || b2 < 0.0f) continue;

            f32 z = b0 * z0 + b1 * z1 + b2 * z2;
            if (z < 0.0f || z > 1.0f) continue;
            size_t idx = (size_t)py * hz->mip_w[0] + (size_t)px;
            if (z < hz->mips[0][idx]) hz->mips[0][idx] = z;
        }
    }
}

void rmj_hiz_rasterize_occluder(rmj_hiz_buffer* hz, rmj_mat4 mvp) {
    if (!hz || !hz->mips[0]) return;
    /* Unit cube [-0.5, +0.5]^3 vertices and outward CCW triangles */
    static const rmj_vec3 c[8] = {
        {-0.5f, -0.5f, -0.5f}, { 0.5f, -0.5f, -0.5f}, { 0.5f,  0.5f, -0.5f}, {-0.5f,  0.5f, -0.5f},
        {-0.5f, -0.5f,  0.5f}, { 0.5f, -0.5f,  0.5f}, { 0.5f,  0.5f,  0.5f}, {-0.5f,  0.5f,  0.5f}
    };
    static const u8 idx[36] = {
        4, 5, 6,  4, 6, 7, /* +Z front */
        1, 0, 3,  1, 3, 2, /* -Z back */
        1, 5, 6,  1, 6, 2, /* +X right */
        0, 4, 7,  0, 7, 3, /* -X left */
        3, 7, 6,  3, 6, 2, /* +Y top */
        0, 1, 5,  0, 5, 4  /* -Y bottom */
    };
    rmj_vec4 clip[8];
    for (int i = 0; i < 8; ++i) {
        clip[i] = rmj_mat4_mul_v4(mvp, rmj_v4(c[i].x, c[i].y, c[i].z, 1.0f));
    }
    for (int t = 0; t < 36; t += 3) {
        hiz_raster_tri(hz, clip[idx[t]], clip[idx[t + 1]], clip[idx[t + 2]]);
    }
}

void rmj_hiz_build_mips(rmj_hiz_buffer* hz) {
    if (!hz || hz->mip_count <= 1) return;
    for (u32 m = 1; m < hz->mip_count; ++m) {
        u32 pw = hz->mip_w[m - 1];
        u32 ph = hz->mip_h[m - 1];
        u32 cw = hz->mip_w[m];
        u32 ch = hz->mip_h[m];
        const f32* src = hz->mips[m - 1];
        f32* dst = hz->mips[m];
        for (u32 y = 0; y < ch; ++y) {
            u32 sy0 = RMJ_MIN(y * 2, ph - 1);
            u32 sy1 = RMJ_MIN(y * 2 + 1, ph - 1);
            for (u32 x = 0; x < cw; ++x) {
                u32 sx0 = RMJ_MIN(x * 2, pw - 1);
                u32 sx1 = RMJ_MIN(x * 2 + 1, pw - 1);
                f32 d0 = src[(size_t)sy0 * pw + sx0];
                f32 d1 = src[(size_t)sy0 * pw + sx1];
                f32 d2 = src[(size_t)sy1 * pw + sx0];
                f32 d3 = src[(size_t)sy1 * pw + sx1];
                /* Conservative max ensures false occlusion never occurs */
                dst[(size_t)y * cw + x] = RMJ_MAX(RMJ_MAX(d0, d1), RMJ_MAX(d2, d3));
            }
        }
    }
}

bool rmj_hiz_is_visible(const rmj_hiz_buffer* hz, rmj_mat4 view_proj, rmj_aabb b) {
    if (!hz || hz->mip_count == 0) return true;

    rmj_vec3 corners[8] = {
        {b.min.x, b.min.y, b.min.z}, {b.max.x, b.min.y, b.min.z},
        {b.min.x, b.max.y, b.min.z}, {b.max.x, b.max.y, b.min.z},
        {b.min.x, b.min.y, b.max.z}, {b.max.x, b.min.y, b.max.z},
        {b.min.x, b.max.y, b.max.z}, {b.max.x, b.max.y, b.max.z}
    };

    f32 min_u = 1e9f, max_u = -1e9f, min_v = 1e9f, max_v = -1e9f;
    f32 min_z = 1.0f;
    for (int i = 0; i < 8; ++i) {
        rmj_vec4 c = rmj_mat4_mul_v4(view_proj, rmj_v4(corners[i].x, corners[i].y, corners[i].z, 1.0f));
        /* If box crosses near plane, conservatively treat as visible */
        if (c.w <= 0.1f) return true;
        f32 iw = 1.0f / c.w;
        f32 u = c.x * iw * 0.5f + 0.5f;
        f32 v = 0.5f - c.y * iw * 0.5f;
        f32 z = c.z * iw * 0.5f + 0.5f;
        if (u < min_u) min_u = u;
        if (u > max_u) max_u = u;
        if (v < min_v) min_v = v;
        if (v > max_v) max_v = v;
        if (z < min_z) min_z = z;
    }

    min_u = RMJ_CLAMP(min_u, 0.0f, 1.0f);
    max_u = RMJ_CLAMP(max_u, 0.0f, 1.0f);
    min_v = RMJ_CLAMP(min_v, 0.0f, 1.0f);
    max_v = RMJ_CLAMP(max_v, 0.0f, 1.0f);
    if (max_u <= min_u || max_v <= min_v) return false;

    f32 px_span = RMJ_MAX((max_u - min_u) * (f32)hz->mip_w[0],
                          (max_v - min_v) * (f32)hz->mip_h[0]);
    u32 mip = 0;
    if (px_span > 1.0f) {
        mip = (u32)ceilf(log2f(px_span));
        if (mip >= hz->mip_count) mip = hz->mip_count - 1;
    }

    u32 mw = hz->mip_w[mip];
    u32 mh = hz->mip_h[mip];
    int x0 = RMJ_CLAMP((int)floorf(min_u * (f32)mw), 0, (int)mw - 1);
    int x1 = RMJ_CLAMP((int)floorf(max_u * (f32)mw - 1e-4f), 0, (int)mw - 1);
    int y0 = RMJ_CLAMP((int)floorf(min_v * (f32)mh), 0, (int)mh - 1);
    int y1 = RMJ_CLAMP((int)floorf(max_v * (f32)mh - 1e-4f), 0, (int)mh - 1);

    f32 occ_max_z = 0.0f;
    for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) {
            f32 d = hz->mips[mip][(size_t)y * mw + (size_t)x];
            if (d > occ_max_z) occ_max_z = d;
        }
    }
    return min_z <= occ_max_z + 1e-4f;
}
