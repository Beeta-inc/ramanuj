#include "ramanuj/animation/blend_space.h"

#include <math.h>
#include <string.h>

typedef struct bs_sample {
    rmj_anim_clip_h clip;
    rmj_f32         x;
    rmj_f32         y;
    rmj_f32         speed_scale;
} bs_sample;

typedef struct bs_tri {
    rmj_u32 i0, i1, i2;
} bs_tri;

typedef struct bs_edge {
    rmj_u32 a, b;
} bs_edge;

typedef struct bs_def_data {
    bool                 active;
    rmj_blend_space_h    handle;
    char                 name[RMJ_BLEND_SPACE_NAME_CAP];
    rmj_blend_space_type type;

    bs_sample* samples;
    rmj_u32    sample_count;

    /* For 1D or collinear-2D projection: sample indices ordered along principal axis */
    rmj_u32*   ordered_indices;
    rmj_f32*   ordered_coords;
    bool       is_collinear_2d;
    rmj_f64    axis_ox, axis_oy;
    rmj_f64    axis_dx, axis_dy;

    /* For non-collinear 2D: Delaunay triangulation + extracted convex hull boundary edges */
    bs_tri*    tris;
    rmj_u32    tri_count;
    bs_edge*   hull_edges;
    rmj_u32    hull_edge_count;
} bs_def_data;

struct rmj_blend_space_registry {
    const rmj_allocator* alloc;
    rmj_u32              max_bs;
    rmj_handle_pool      handles;
    bs_def_data*         slots;
};

static const bs_def_data* get_bs(const rmj_blend_space_registry* reg, rmj_blend_space_h bs) {
    if (!reg || !rmj_result_is_ok(rmj_handle_pool_validate(&reg->handles, bs.handle))) {
        return NULL;
    }
    const bs_def_data* d = &reg->slots[bs.handle.index];
    return d->active ? d : NULL;
}

static void free_bs_data(const rmj_allocator* a, bs_def_data* d) {
    if (!d) return;
    if (d->samples && d->sample_count > 0U) {
        rmj_free_aligned(a, d->samples, sizeof(bs_sample) * (rmj_usize)d->sample_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (d->ordered_indices && d->sample_count > 0U) {
        rmj_free_aligned(a, d->ordered_indices, sizeof(rmj_u32) * (rmj_usize)d->sample_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (d->ordered_coords && d->sample_count > 0U) {
        rmj_free_aligned(a, d->ordered_coords, sizeof(rmj_f32) * (rmj_usize)d->sample_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (d->tris && d->tri_count > 0U) {
        rmj_free_aligned(a, d->tris, sizeof(bs_tri) * (rmj_usize)d->tri_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (d->hull_edges && d->hull_edge_count > 0U) {
        rmj_free_aligned(a, d->hull_edges, sizeof(bs_edge) * (rmj_usize)d->hull_edge_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    memset(d, 0, sizeof(*d));
}

static rmj_f64 orient2d(rmj_f64 ax, rmj_f64 ay, rmj_f64 bx, rmj_f64 by, rmj_f64 cx, rmj_f64 cy) {
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
}

static bool point_in_circumcircle(rmj_f64 px, rmj_f64 py,
                                  rmj_f64 ax, rmj_f64 ay,
                                  rmj_f64 bx, rmj_f64 by,
                                  rmj_f64 cx, rmj_f64 cy) {
    /* Ensure CCW order so determinant > 0 strictly means inside circumcircle */
    rmj_f64 o2 = orient2d(ax, ay, bx, by, cx, cy);
    if (fabs(o2) <= 1e-12) return false;
    if (o2 < 0.0) {
        rmj_f64 tx = bx, ty = by;
        bx = cx; by = cy;
        cx = tx; cy = ty;
    }
    rmj_f64 adx = ax - px, ady = ay - py;
    rmj_f64 bdx = bx - px, bdy = by - py;
    rmj_f64 cdx = cx - px, cdy = cy - py;
    rmj_f64 alift = adx * adx + ady * ady;
    rmj_f64 blift = bdx * bdx + bdy * bdy;
    rmj_f64 clift = cdx * cdx + cdy * cdy;
    rmj_f64 det = adx * (bdy * clift - blift * cdy) -
                  ady * (bdx * clift - blift * cdx) +
                  alift * (bdx * cdy - bdy * cdx);
    return det > 1e-12;
}

static bool same_undirected_edge(bs_edge e0, bs_edge e1) {
    return (e0.a == e1.a && e0.b == e1.b) || (e0.a == e1.b && e0.b == e1.a);
}

static void sort_ordered_pairs(rmj_u32* indices, rmj_f32* coords, rmj_u32 n) {
    for (rmj_u32 i = 1U; i < n; ++i) {
        rmj_u32 ki = indices[i];
        rmj_f32 kc = coords[i];
        rmj_u32 j = i;
        while (j > 0U && coords[j - 1U] > kc) {
            indices[j] = indices[j - 1U];
            coords[j] = coords[j - 1U];
            j--;
        }
        indices[j] = ki;
        coords[j] = kc;
    }
}

static rmj_result build_delaunay_2d(const rmj_allocator* a, bs_def_data* d) {
    rmj_u32 n = d->sample_count;
    rmj_f64 min_x = d->samples[0].x, max_x = min_x;
    rmj_f64 min_y = d->samples[0].y, max_y = min_y;
    for (rmj_u32 i = 1U; i < n; ++i) {
        if (d->samples[i].x < min_x) min_x = d->samples[i].x;
        if (d->samples[i].x > max_x) max_x = d->samples[i].x;
        if (d->samples[i].y < min_y) min_y = d->samples[i].y;
        if (d->samples[i].y > max_y) max_y = d->samples[i].y;
    }
    rmj_f64 dx = max_x - min_x;
    rmj_f64 dy = max_y - min_y;
    rmj_f64 dmax = (dx > dy) ? dx : dy;
    if (dmax < 1e-6) return RMJ_ERR_INVALID_ARG;

    /* Check collinearity via max perpendicular distance to farthest-axis line */
    rmj_f64 ox = d->samples[0].x, oy = d->samples[0].y;
    rmj_u32 far_idx = 1U;
    rmj_f64 far_sq = 0.0;
    for (rmj_u32 i = 1U; i < n; ++i) {
        rmj_f64 vx = (rmj_f64)d->samples[i].x - ox;
        rmj_f64 vy = (rmj_f64)d->samples[i].y - oy;
        rmj_f64 dsq = vx * vx + vy * vy;
        if (dsq > far_sq) { far_sq = dsq; far_idx = i; }
    }
    rmj_f64 inv_len = 1.0 / sqrt(far_sq);
    rmj_f64 ux = ((rmj_f64)d->samples[far_idx].x - ox) * inv_len;
    rmj_f64 uy = ((rmj_f64)d->samples[far_idx].y - oy) * inv_len;
    rmj_f64 max_perp = 0.0;
    for (rmj_u32 i = 0U; i < n; ++i) {
        rmj_f64 vx = (rmj_f64)d->samples[i].x - ox;
        rmj_f64 vy = (rmj_f64)d->samples[i].y - oy;
        rmj_f64 perp = fabs(vx * uy - vy * ux);
        if (perp > max_perp) max_perp = perp;
    }

    if (n < 3U || max_perp <= 1e-5 * dmax) {
        d->is_collinear_2d = true;
        d->axis_ox = ox; d->axis_oy = oy;
        d->axis_dx = ux; d->axis_dy = uy;
        for (rmj_u32 i = 0U; i < n; ++i) {
            d->ordered_indices[i] = i;
            d->ordered_coords[i] = (rmj_f32)(
                ((rmj_f64)d->samples[i].x - ox) * ux +
                ((rmj_f64)d->samples[i].y - oy) * uy
            );
        }
        sort_ordered_pairs(d->ordered_indices, d->ordered_coords, n);
        return RMJ_OK;
    }

    /* Scratch vertex table with 3 super-triangle vertices appended at [n, n+1, n+2] */
    rmj_u32 total_v = n + 3U;
    rmj_u32 tri_cap = n * 4U + 16U;
    rmj_u32 edge_cap = tri_cap * 3U;
    rmj_usize vx_bytes = sizeof(rmj_f64) * (rmj_usize)total_v;
    rmj_usize tr_bytes = sizeof(bs_tri) * (rmj_usize)tri_cap;
    rmj_usize bd_bytes = sizeof(bool) * (rmj_usize)tri_cap;
    rmj_usize ed_bytes = sizeof(bs_edge) * (rmj_usize)edge_cap;

    rmj_f64* px = (rmj_f64*)rmj_alloc_aligned(a, vx_bytes, _Alignof(rmj_f64), RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    rmj_f64* py = (rmj_f64*)rmj_alloc_aligned(a, vx_bytes, _Alignof(rmj_f64), RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    bs_tri* tris = (bs_tri*)rmj_alloc_aligned(a, tr_bytes, _Alignof(bs_tri), RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    bool* bad = (bool*)rmj_alloc_aligned(a, bd_bytes, _Alignof(bool), RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    bs_edge* poly = (bs_edge*)rmj_alloc_aligned(a, ed_bytes, _Alignof(bs_edge), RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    rmj_result res = RMJ_OK;
    if (!px || !py || !tris || !bad || !poly) {
        res = RMJ_ERR_OUT_OF_MEMORY;
        goto cleanup;
    }

    rmj_f64 cx = (min_x + max_x) * 0.5;
    rmj_f64 cy = (min_y + max_y) * 0.5;
    rmj_f64 inv_d = 1.0 / dmax;
    for (rmj_u32 i = 0U; i < n; ++i) {
        px[i] = ((rmj_f64)d->samples[i].x - cx) * inv_d;
        py[i] = ((rmj_f64)d->samples[i].y - cy) * inv_d;
    }
    px[n]      = -20.0; py[n]      = -1.0;
    px[n + 1U] =  20.0; py[n + 1U] = -1.0;
    px[n + 2U] =   0.0; py[n + 2U] =  20.0;

    rmj_u32 tcnt = 1U;
    tris[0] = (bs_tri){ n, n + 1U, n + 2U };

    /* Bowyer-Watson incremental insertion */
    for (rmj_u32 i = 0U; i < n; ++i) {
        rmj_u32 pcnt = 0U;
        for (rmj_u32 t = 0U; t < tcnt; ++t) {
            bad[t] = point_in_circumcircle(
                px[i], py[i],
                px[tris[t].i0], py[tris[t].i0],
                px[tris[t].i1], py[tris[t].i1],
                px[tris[t].i2], py[tris[t].i2]
            );
            if (bad[t]) {
                bs_edge te[3] = {
                    { tris[t].i0, tris[t].i1 },
                    { tris[t].i1, tris[t].i2 },
                    { tris[t].i2, tris[t].i0 }
                };
                for (int e = 0; e < 3; ++e) {
                    if (pcnt >= edge_cap) { res = RMJ_ERR_CAPACITY; goto cleanup; }
                    poly[pcnt++] = te[e];
                }
            }
        }

        /* Compact surviving triangles */
        rmj_u32 keep = 0U;
        for (rmj_u32 t = 0U; t < tcnt; ++t) {
            if (!bad[t]) tris[keep++] = tris[t];
        }
        tcnt = keep;

        /* Re-triangulate cavity using boundary edges appearing exactly once */
        for (rmj_u32 e = 0U; e < pcnt; ++e) {
            bool shared = false;
            for (rmj_u32 o = 0U; o < pcnt; ++o) {
                if (o != e && same_undirected_edge(poly[e], poly[o])) {
                    shared = true;
                    break;
                }
            }
            if (shared) continue;
            rmj_f64 area2 = orient2d(px[poly[e].a], py[poly[e].a],
                                     px[poly[e].b], py[poly[e].b],
                                     px[i], py[i]);
            if (fabs(area2) <= 1e-12) continue;
            if (tcnt >= tri_cap) { res = RMJ_ERR_CAPACITY; goto cleanup; }
            if (area2 > 0.0) {
                tris[tcnt++] = (bs_tri){ poly[e].a, poly[e].b, i };
            } else {
                tris[tcnt++] = (bs_tri){ poly[e].b, poly[e].a, i };
            }
        }
    }

    /* Strip triangles referencing super-triangle vertices and degenerate slivers */
    rmj_u32 final_t = 0U;
    for (rmj_u32 t = 0U; t < tcnt; ++t) {
        if (tris[t].i0 >= n || tris[t].i1 >= n || tris[t].i2 >= n) continue;
        rmj_f64 area2 = orient2d(px[tris[t].i0], py[tris[t].i0],
                                 px[tris[t].i1], py[tris[t].i1],
                                 px[tris[t].i2], py[tris[t].i2]);
        if (fabs(area2) <= 1e-10) continue;
        if (area2 < 0.0) {
            rmj_u32 tmp = tris[t].i1; tris[t].i1 = tris[t].i2; tris[t].i2 = tmp;
        }
        tris[final_t++] = tris[t];
    }

    if (final_t == 0U) {
        res = RMJ_ERR_INVALID_ARG;
        goto cleanup;
    }

    /* Collect boundary (convex hull) edges directly from final_t triangles (zero aliasing!) */
    rmj_u32 hcnt = 0U;
    for (rmj_u32 t = 0U; t < final_t; ++t) {
        bs_edge te[3] = {
            { tris[t].i0, tris[t].i1 },
            { tris[t].i1, tris[t].i2 },
            { tris[t].i2, tris[t].i0 }
        };
        for (int e = 0; e < 3; ++e) {
            bool shared = false;
            for (rmj_u32 t2 = 0U; t2 < final_t && !shared; ++t2) {
                if (t2 == t) continue;
                bs_edge oe[3] = {
                    { tris[t2].i0, tris[t2].i1 },
                    { tris[t2].i1, tris[t2].i2 },
                    { tris[t2].i2, tris[t2].i0 }
                };
                for (int e2 = 0; e2 < 3; ++e2) {
                    if (same_undirected_edge(te[e], oe[e2])) {
                        shared = true;
                        break;
                    }
                }
            }
            if (!shared) {
                if (hcnt >= edge_cap) { res = RMJ_ERR_CAPACITY; goto cleanup; }
                poly[hcnt++] = te[e];
            }
        }
    }

    rmj_usize ft_bytes = sizeof(bs_tri) * (rmj_usize)final_t;
    d->tris = (bs_tri*)rmj_alloc_aligned(a, ft_bytes, _Alignof(bs_tri), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!d->tris) { res = RMJ_ERR_OUT_OF_MEMORY; goto cleanup; }
    memcpy(d->tris, tris, ft_bytes);
    d->tri_count = final_t;

    if (hcnt > 0U) {
        rmj_usize fh_bytes = sizeof(bs_edge) * (rmj_usize)hcnt;
        d->hull_edges = (bs_edge*)rmj_alloc_aligned(a, fh_bytes, _Alignof(bs_edge), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        if (!d->hull_edges) { res = RMJ_ERR_OUT_OF_MEMORY; goto cleanup; }
        memcpy(d->hull_edges, poly, fh_bytes);
        d->hull_edge_count = hcnt;
    }

cleanup:
    if (px) rmj_free_aligned(a, px, vx_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    if (py) rmj_free_aligned(a, py, vx_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    if (tris) rmj_free_aligned(a, tris, tr_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    if (bad) rmj_free_aligned(a, bad, bd_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    if (poly) rmj_free_aligned(a, poly, ed_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    return res;
}

static void compute_line_weights(const bs_def_data* d, rmj_f32 coord, rmj_blend_weights* out_w) {
    rmj_u32 n = d->sample_count;
    if (n == 1U || coord <= d->ordered_coords[0]) {
        out_w->sample_indices[0] = d->ordered_indices[0];
        out_w->weights[0] = 1.0f;
        out_w->active_count = 1U;
        return;
    }
    if (coord >= d->ordered_coords[n - 1U]) {
        out_w->sample_indices[0] = d->ordered_indices[n - 1U];
        out_w->weights[0] = 1.0f;
        out_w->active_count = 1U;
        return;
    }
    rmj_u32 lo = 0U, hi = n - 1U;
    while (lo + 1U < hi) {
        rmj_u32 mid = lo + (hi - lo) / 2U;
        if (d->ordered_coords[mid] <= coord) lo = mid;
        else hi = mid;
    }
    rmj_f32 span = d->ordered_coords[hi] - d->ordered_coords[lo];
    rmj_f32 t = (span > 1e-8f) ? ((coord - d->ordered_coords[lo]) / span) : 0.0f;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    out_w->sample_indices[0] = d->ordered_indices[lo];
    out_w->sample_indices[1] = d->ordered_indices[hi];
    out_w->weights[0] = 1.0f - t;
    out_w->weights[1] = t;
    out_w->active_count = 2U;
}

rmj_result rmj_blend_space_registry_create(const rmj_blend_space_registry_desc* desc,
                                           rmj_blend_space_registry** out_reg) {
    if (!desc || !out_reg || desc->struct_size < sizeof(rmj_blend_space_registry_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_reg = NULL;
    rmj_u32 max_b = desc->max_blend_spaces ? desc->max_blend_spaces : 128U;
    rmj_usize slots_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)max_b, sizeof(bs_def_data), &slots_bytes)) {
        return RMJ_ERR_CAPACITY;
    }
    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_blend_space_registry* reg = (rmj_blend_space_registry*)rmj_alloc_aligned(
        a, sizeof(rmj_blend_space_registry), _Alignof(rmj_blend_space_registry),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!reg) return RMJ_ERR_OUT_OF_MEMORY;
    memset(reg, 0, sizeof(*reg));
    reg->alloc = a;
    reg->max_bs = max_b;

    rmj_handle_pool_desc hpd = RMJ_DESC_INIT(rmj_handle_pool_desc);
    hpd.alloc = a;
    hpd.initial_capacity = max_b;
    hpd.tag = RMJ_MEM_ANIMATION;
    rmj_result r = rmj_handle_pool_init(&reg->handles, &hpd);
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(a, reg, sizeof(*reg), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        return r;
    }
    reg->slots = (bs_def_data*)rmj_alloc_aligned(
        a, slots_bytes, _Alignof(bs_def_data), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!reg->slots) {
        rmj_handle_pool_destroy(&reg->handles);
        rmj_free_aligned(a, reg, sizeof(*reg), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(reg->slots, 0, slots_bytes);
    *out_reg = reg;
    return RMJ_OK;
}

void rmj_blend_space_registry_destroy(rmj_blend_space_registry* reg) {
    if (!reg) return;
    const rmj_allocator* a = reg->alloc;
    if (reg->slots) {
        for (rmj_u32 i = 0U; i < reg->max_bs; ++i) {
            if (reg->slots[i].active) free_bs_data(a, &reg->slots[i]);
        }
        rmj_free_aligned(a, reg->slots, sizeof(bs_def_data) * (rmj_usize)reg->max_bs,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    rmj_handle_pool_destroy(&reg->handles);
    rmj_free_aligned(a, reg, sizeof(*reg), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
}

rmj_result rmj_blend_space_create(rmj_blend_space_registry* reg,
                                  const rmj_blend_space_desc* desc,
                                  rmj_blend_space_h* out_bs) {
    if (!reg || !desc || !out_bs || desc->struct_size < sizeof(rmj_blend_space_desc) ||
        !desc->clip_reg || !desc->samples || desc->sample_count == 0U ||
        desc->sample_count > RMJ_BLEND_SPACE_MAX_SAMPLES ||
        (desc->type != RMJ_BLEND_SPACE_1D && desc->type != RMJ_BLEND_SPACE_2D)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_bs = RMJ_BLEND_SPACE_H_INVALID;
    if (rmj_handle_pool_live_count(&reg->handles) >= reg->max_bs) return RMJ_ERR_CAPACITY;

    if (desc->name && desc->name[0] != '\0' && strlen(desc->name) >= RMJ_BLEND_SPACE_NAME_CAP) {
        return RMJ_ERR_INVALID_ARG;
    }

    rmj_u32 n = desc->sample_count;
    for (rmj_u32 i = 0U; i < n; ++i) {
        const rmj_blend_sample_desc* s = &desc->samples[i];
        if (!rmj_anim_clip_is_valid(desc->clip_reg, s->clip)) return RMJ_ERR_STALE_HANDLE;
        if (!isfinite(s->x) || (desc->type == RMJ_BLEND_SPACE_2D && !isfinite(s->y)) ||
            !isfinite(s->speed_scale) || s->speed_scale < 0.0f ||
            (s->speed_scale > 0.0f && s->speed_scale < 1e-4f)) {
            return RMJ_ERR_INVALID_ARG;
        }
        for (rmj_u32 j = i + 1U; j < n; ++j) {
            const rmj_blend_sample_desc* o = &desc->samples[j];
            if (desc->type == RMJ_BLEND_SPACE_1D) {
                if (fabsf(s->x - o->x) <= 1e-6f) return RMJ_ERR_INVALID_ARG;
            } else {
                rmj_f32 ddx = s->x - o->x, ddy = s->y - o->y;
                if (ddx * ddx + ddy * ddy <= 1e-12f) return RMJ_ERR_INVALID_ARG;
            }
        }
    }

    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&reg->handles, &h);
    if (!rmj_result_is_ok(r) || h.index >= reg->max_bs) {
        if (rmj_result_is_ok(r)) (void)rmj_handle_pool_free(&reg->handles, h);
        return rmj_result_is_ok(r) ? RMJ_ERR_CAPACITY : r;
    }

    const rmj_allocator* a = reg->alloc;
    bs_def_data d;
    memset(&d, 0, sizeof(d));
    d.type = desc->type;
    d.sample_count = n;
    if (desc->name && desc->name[0] != '\0') {
        rmj_usize nl = strlen(desc->name);
        memcpy(d.name, desc->name, nl + 1U);
    }

    rmj_usize sb = sizeof(bs_sample) * (rmj_usize)n;
    rmj_usize ib = sizeof(rmj_u32) * (rmj_usize)n;
    rmj_usize cb = sizeof(rmj_f32) * (rmj_usize)n;
    d.samples = (bs_sample*)rmj_alloc_aligned(a, sb, _Alignof(bs_sample), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    d.ordered_indices = (rmj_u32*)rmj_alloc_aligned(a, ib, _Alignof(rmj_u32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    d.ordered_coords = (rmj_f32*)rmj_alloc_aligned(a, cb, _Alignof(rmj_f32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!d.samples || !d.ordered_indices || !d.ordered_coords) {
        r = RMJ_ERR_OUT_OF_MEMORY; goto fail;
    }

    for (rmj_u32 i = 0U; i < n; ++i) {
        d.samples[i].clip = desc->samples[i].clip;
        d.samples[i].x = desc->samples[i].x;
        d.samples[i].y = (desc->type == RMJ_BLEND_SPACE_2D) ? desc->samples[i].y : 0.0f;
        d.samples[i].speed_scale = (desc->samples[i].speed_scale > 0.0f) ? desc->samples[i].speed_scale : 1.0f;
        d.ordered_indices[i] = i;
        d.ordered_coords[i] = d.samples[i].x;
    }

    if (d.type == RMJ_BLEND_SPACE_1D) {
        sort_ordered_pairs(d.ordered_indices, d.ordered_coords, n);
    } else if (n == 1U) {
        d.is_collinear_2d = true;
    } else {
        r = build_delaunay_2d(a, &d);
        if (!rmj_result_is_ok(r)) goto fail;
    }

    d.active = true;
    d.handle.handle = h;
    reg->slots[h.index] = d;
    out_bs->handle = h;
    return RMJ_OK;

fail:
    free_bs_data(a, &d);
    (void)rmj_handle_pool_free(&reg->handles, h);
    return r;
}

rmj_result rmj_blend_space_destroy(rmj_blend_space_registry* reg, rmj_blend_space_h bs) {
    if (!reg) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&reg->handles, bs.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    bs_def_data* d = &reg->slots[bs.handle.index];
    if (!d->active) return RMJ_ERR_STALE_HANDLE;
    free_bs_data(reg->alloc, d);
    return rmj_handle_pool_free(&reg->handles, bs.handle);
}

bool rmj_blend_space_is_valid(const rmj_blend_space_registry* reg, rmj_blend_space_h bs) {
    return get_bs(reg, bs) != NULL;
}

rmj_u32 rmj_blend_space_sample_count(const rmj_blend_space_registry* reg, rmj_blend_space_h bs) {
    const bs_def_data* d = get_bs(reg, bs);
    return d ? d->sample_count : 0U;
}

rmj_u32 rmj_blend_space_triangle_count(const rmj_blend_space_registry* reg, rmj_blend_space_h bs) {
    const bs_def_data* d = get_bs(reg, bs);
    return d ? d->tri_count : 0U;
}

rmj_u32 rmj_blend_space_hull_edge_count(const rmj_blend_space_registry* reg, rmj_blend_space_h bs) {
    const bs_def_data* d = get_bs(reg, bs);
    return d ? d->hull_edge_count : 0U;
}

rmj_result rmj_blend_space_compute_weights(const rmj_blend_space_registry* reg,
                                           rmj_blend_space_h bs,
                                           rmj_f32 param_x,
                                           rmj_f32 param_y,
                                           rmj_blend_weights* out_weights) {
    if (!reg || !out_weights || !isfinite(param_x) || !isfinite(param_y)) {
        return RMJ_ERR_INVALID_ARG;
    }
    const bs_def_data* d = get_bs(reg, bs);
    if (!d) return RMJ_ERR_STALE_HANDLE;
    memset(out_weights, 0, sizeof(*out_weights));

    if (d->type == RMJ_BLEND_SPACE_1D || d->sample_count == 1U) {
        compute_line_weights(d, param_x, out_weights);
        return RMJ_OK;
    }
    if (d->is_collinear_2d) {
        rmj_f64 proj = ((rmj_f64)param_x - d->axis_ox) * d->axis_dx +
                       ((rmj_f64)param_y - d->axis_oy) * d->axis_dy;
        compute_line_weights(d, (rmj_f32)proj, out_weights);
        return RMJ_OK;
    }

    rmj_f64 qx = param_x, qy = param_y;
    for (rmj_u32 t = 0U; t < d->tri_count; ++t) {
        const bs_tri* tr = &d->tris[t];
        rmj_f64 x0 = d->samples[tr->i0].x, y0 = d->samples[tr->i0].y;
        rmj_f64 x1 = d->samples[tr->i1].x, y1 = d->samples[tr->i1].y;
        rmj_f64 x2 = d->samples[tr->i2].x, y2 = d->samples[tr->i2].y;
        rmj_f64 denom = orient2d(x0, y0, x1, y1, x2, y2);
        if (fabs(denom) <= 1e-18) continue;
        rmj_f64 w0 = orient2d(qx, qy, x1, y1, x2, y2) / denom;
        rmj_f64 w1 = orient2d(x0, y0, qx, qy, x2, y2) / denom;
        rmj_f64 w2 = 1.0 - w0 - w1;
        if (w0 >= -1e-5 && w1 >= -1e-5 && w2 >= -1e-5) {
            if (w0 < 0.0) w0 = 0.0;
            if (w1 < 0.0) w1 = 0.0;
            if (w2 < 0.0) w2 = 0.0;
            rmj_f64 sum = w0 + w1 + w2;
            rmj_f64 inv = (sum > 0.0) ? (1.0 / sum) : 1.0;
            out_weights->sample_indices[0] = tr->i0;
            out_weights->sample_indices[1] = tr->i1;
            out_weights->sample_indices[2] = tr->i2;
            out_weights->weights[0] = (rmj_f32)(w0 * inv);
            out_weights->weights[1] = (rmj_f32)(w1 * inv);
            out_weights->weights[2] = (rmj_f32)(w2 * inv);
            out_weights->active_count = 3U;
            return RMJ_OK;
        }
    }

    /* Outside convex hull: project continuously onto nearest boundary edge */
    rmj_f64 best_dsq = 1e300;
    rmj_u32 best_a = 0U, best_b = 0U;
    rmj_f64 best_t = 0.0;
    for (rmj_u32 e = 0U; e < d->hull_edge_count; ++e) {
        rmj_u32 ia = d->hull_edges[e].a, ib = d->hull_edges[e].b;
        rmj_f64 ax = d->samples[ia].x, ay = d->samples[ia].y;
        rmj_f64 bx = d->samples[ib].x, by = d->samples[ib].y;
        rmj_f64 ex = bx - ax, ey = by - ay;
        rmj_f64 elen_sq = ex * ex + ey * ey;
        rmj_f64 t = (elen_sq > 1e-18) ? (((qx - ax) * ex + (qy - ay) * ey) / elen_sq) : 0.0;
        if (t < 0.0) t = 0.0;
        if (t > 1.0) t = 1.0;
        rmj_f64 cx = ax + ex * t, cy = ay + ey * t;
        rmj_f64 dsq = (qx - cx) * (qx - cx) + (qy - cy) * (qy - cy);
        if (dsq < best_dsq) {
            best_dsq = dsq;
            best_a = ia; best_b = ib; best_t = t;
        }
    }
    if (best_t <= 1e-6) {
        out_weights->sample_indices[0] = best_a;
        out_weights->weights[0] = 1.0f;
        out_weights->active_count = 1U;
    } else if (best_t >= 1.0 - 1e-6) {
        out_weights->sample_indices[0] = best_b;
        out_weights->weights[0] = 1.0f;
        out_weights->active_count = 1U;
    } else {
        out_weights->sample_indices[0] = best_a;
        out_weights->sample_indices[1] = best_b;
        out_weights->weights[0] = (rmj_f32)(1.0 - best_t);
        out_weights->weights[1] = (rmj_f32)best_t;
        out_weights->active_count = 2U;
    }
    return RMJ_OK;
}

rmj_result rmj_blend_space_get_cycle_duration(const rmj_blend_space_registry* reg,
                                              const rmj_anim_clip_registry* clip_reg,
                                              rmj_blend_space_h bs,
                                              const rmj_blend_weights* weights,
                                              rmj_f32* out_duration) {
    if (!reg || !clip_reg || !weights || !out_duration || weights->active_count == 0U ||
        weights->active_count > RMJ_BLEND_SPACE_MAX_ACTIVE) {
        return RMJ_ERR_INVALID_ARG;
    }
    const bs_def_data* d = get_bs(reg, bs);
    if (!d) return RMJ_ERR_STALE_HANDLE;

    rmj_f32 dur = 0.0f;
    for (rmj_u32 i = 0U; i < weights->active_count; ++i) {
        rmj_u32 si = weights->sample_indices[i];
        if (si >= d->sample_count) return RMJ_ERR_INVALID_ARG;
        rmj_anim_clip_h ch = d->samples[si].clip;
        if (!rmj_anim_clip_is_valid(clip_reg, ch)) return RMJ_ERR_STALE_HANDLE;
        rmj_f32 cd = rmj_anim_clip_get_duration(clip_reg, ch) / d->samples[si].speed_scale;
        dur += cd * weights->weights[i];
    }
    *out_duration = dur;
    return RMJ_OK;
}

rmj_result rmj_blend_space_evaluate(const rmj_blend_space_registry* reg,
                                    rmj_blend_space_h bs,
                                    const rmj_skeleton_registry* skel_reg,
                                    rmj_skeleton_h skel,
                                    const rmj_anim_clip_registry* clip_reg,
                                    rmj_f32 param_x,
                                    rmj_f32 param_y,
                                    rmj_f32 norm_time,
                                    bool looping,
                                    rmj_anim_pose* scratch_pose,
                                    rmj_anim_pose* out_pose,
                                    bool eval_globals,
                                    bool compute_skin) {
    if (!reg || !skel_reg || !clip_reg || !scratch_pose || !out_pose ||
        scratch_pose == out_pose || !scratch_pose->local_transforms ||
        !out_pose->local_transforms || scratch_pose->bone_count != out_pose->bone_count ||
        !isfinite(param_x) || !isfinite(param_y) || !isfinite(norm_time)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!rmj_skeleton_is_valid(skel_reg, skel)) return RMJ_ERR_STALE_HANDLE;
    const bs_def_data* d = get_bs(reg, bs);
    if (!d) return RMJ_ERR_STALE_HANDLE;

    rmj_blend_weights w;
    rmj_result r = rmj_blend_space_compute_weights(reg, bs, param_x, param_y, &w);
    if (!rmj_result_is_ok(r)) return r;

    /* Validate all referenced active clip handles BEFORE mutating out_pose */
    for (rmj_u32 i = 0U; i < w.active_count; ++i) {
        if (!rmj_anim_clip_is_valid(clip_reg, d->samples[w.sample_indices[i]].clip)) {
            return RMJ_ERR_STALE_HANDLE;
        }
    }

    rmj_f32 nt = norm_time;
    if (looping) {
        nt = fmodf(nt, 1.0f);
        if (nt < 0.0f) nt += 1.0f;
        if (nt >= 1.0f) nt = 0.0f;
    } else {
        if (nt < 0.0f) nt = 0.0f;
        if (nt > 1.0f) nt = 1.0f;
    }

    /* Filter zero-weight entries cleanly */
    rmj_u32 act_idx[RMJ_BLEND_SPACE_MAX_ACTIVE];
    rmj_f32 act_w[RMJ_BLEND_SPACE_MAX_ACTIVE];
    rmj_u32 act_n = 0U;
    rmj_f32 w_sum = 0.0f;
    for (rmj_u32 i = 0U; i < w.active_count; ++i) {
        if (w.weights[i] > 1e-6f) {
            act_idx[act_n] = w.sample_indices[i];
            act_w[act_n] = w.weights[i];
            w_sum += w.weights[i];
            act_n++;
        }
    }
    if (act_n == 0U || w_sum <= 0.0f) {
        act_idx[0] = w.sample_indices[0];
        act_w[0] = 1.0f;
        act_n = 1U;
    } else {
        rmj_f32 inv = 1.0f / w_sum;
        for (rmj_u32 i = 0U; i < act_n; ++i) act_w[i] *= inv;
    }

    if (act_n == 1U) {
        r = rmj_anim_pose_reset_to_bind(out_pose, skel_reg, skel);
        if (!rmj_result_is_ok(r)) return r;
        r = rmj_anim_clip_sample_normalized(clip_reg, d->samples[act_idx[0]].clip, nt, out_pose);
        if (!rmj_result_is_ok(r)) return r;
    } else if (act_n == 2U) {
        r = rmj_anim_pose_reset_to_bind(out_pose, skel_reg, skel);
        if (!rmj_result_is_ok(r)) return r;
        r = rmj_anim_clip_sample_normalized(clip_reg, d->samples[act_idx[0]].clip, nt, out_pose);
        if (!rmj_result_is_ok(r)) return r;
        r = rmj_anim_pose_reset_to_bind(scratch_pose, skel_reg, skel);
        if (!rmj_result_is_ok(r)) return r;
        r = rmj_anim_clip_sample_normalized(clip_reg, d->samples[act_idx[1]].clip, nt, scratch_pose);
        if (!rmj_result_is_ok(r)) return r;
        r = rmj_anim_pose_blend(out_pose, out_pose, scratch_pose, act_w[1]);
        if (!rmj_result_is_ok(r)) return r;
    } else {
        /* 3-sample barycentric blend: linear TRS + hemisphere-aligned normalized quaternion sum */
        rmj_u32 bc = out_pose->bone_count;
        r = rmj_anim_pose_reset_to_bind(scratch_pose, skel_reg, skel);
        if (!rmj_result_is_ok(r)) return r;
        r = rmj_anim_clip_sample_normalized(clip_reg, d->samples[act_idx[0]].clip, nt, scratch_pose);
        if (!rmj_result_is_ok(r)) return r;
        for (rmj_u32 b = 0U; b < bc; ++b) {
            rmj_transform st = scratch_pose->local_transforms[b];
            out_pose->local_transforms[b].pos = rmj_v3_scale(st.pos, act_w[0]);
            out_pose->local_transforms[b].rot = (rmj_quat){
                st.rot.x * act_w[0], st.rot.y * act_w[0],
                st.rot.z * act_w[0], st.rot.w * act_w[0]
            };
            out_pose->local_transforms[b].scale = rmj_v3_scale(st.scale, act_w[0]);
        }
        for (rmj_u32 k = 1U; k < act_n; ++k) {
            r = rmj_anim_pose_reset_to_bind(scratch_pose, skel_reg, skel);
            if (!rmj_result_is_ok(r)) return r;
            r = rmj_anim_clip_sample_normalized(clip_reg, d->samples[act_idx[k]].clip, nt, scratch_pose);
            if (!rmj_result_is_ok(r)) return r;
            rmj_f32 wk = act_w[k];
            for (rmj_u32 b = 0U; b < bc; ++b) {
                rmj_transform st = scratch_pose->local_transforms[b];
                out_pose->local_transforms[b].pos = rmj_v3_add(
                    out_pose->local_transforms[b].pos, rmj_v3_scale(st.pos, wk));
                rmj_quat qr = out_pose->local_transforms[b].rot;
                rmj_f32 sgn = (rmj_quat_dot(qr, st.rot) < 0.0f) ? -wk : wk;
                out_pose->local_transforms[b].rot = (rmj_quat){
                    qr.x + st.rot.x * sgn, qr.y + st.rot.y * sgn,
                    qr.z + st.rot.z * sgn, qr.w + st.rot.w * sgn
                };
                out_pose->local_transforms[b].scale = rmj_v3_add(
                    out_pose->local_transforms[b].scale, rmj_v3_scale(st.scale, wk));
            }
        }
        for (rmj_u32 b = 0U; b < bc; ++b) {
            rmj_quat q = out_pose->local_transforms[b].rot;
            if (rmj_quat_dot(q, q) < 1e-12f) {
                out_pose->local_transforms[b].rot = rmj_quat_id();
            } else {
                out_pose->local_transforms[b].rot = rmj_quat_norm(q);
            }
        }
        out_pose->globals_valid = false;
        out_pose->skin_valid = false;
    }

    if (eval_globals) {
        return rmj_anim_pose_eval(out_pose, skel_reg, skel, compute_skin);
    }
    return RMJ_OK;
}

rmj_anim_clip_h rmj_blend_space_get_sample_clip(const rmj_blend_space_registry* reg,
                                                rmj_blend_space_h bs,
                                                rmj_u32 sample_index) {
    const bs_def_data* d = get_bs(reg, bs);
    if (!d || sample_index >= d->sample_count) return RMJ_ANIM_CLIP_H_INVALID;
    return d->samples[sample_index].clip;
}
