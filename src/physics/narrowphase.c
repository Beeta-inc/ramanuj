#include "physics_internal.h"

#include <float.h>
#include <math.h>
#include <string.h>

static inline rmj_f32 clampf(rmj_f32 v, rmj_f32 lo, rmj_f32 hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline rmj_f32 absf_safe(rmj_f32 v) {
    return v < 0.0f ? -v : v;
}

static void get_box_axes(rmj_quat q, rmj_vec3 axes[3]) {
    axes[0] = rmj_quat_rotate_v3(q, rmj_v3(1.0f, 0.0f, 0.0f));
    axes[1] = rmj_quat_rotate_v3(q, rmj_v3(0.0f, 1.0f, 0.0f));
    axes[2] = rmj_quat_rotate_v3(q, rmj_v3(0.0f, 0.0f, 1.0f));
}

static inline void manifold_set_single(rmj_phys_manifold* m, rmj_vec3 pt, rmj_vec3 n, rmj_f32 pen, rmj_u32 fid) {
    m->count = 1U;
    m->points[0] = pt;
    m->penetrations[0] = pen;
    m->feature_ids[0] = fid;
    m->normal = n;
}

static inline void manifold_flip(rmj_phys_manifold* m) {
    m->normal = rmj_v3_neg(m->normal);
}

void rmj_phys_leaf_world_pose(const rmj_phys_body* b, const rmj_phys_shape_owned* leaf,
                              rmj_vec3* out_pos, rmj_quat* out_rot) {
    *out_pos = rmj_v3_add(b->position, rmj_quat_rotate_v3(b->rotation, leaf->local_pos));
    *out_rot = rmj_quat_norm(rmj_quat_mul(b->rotation, leaf->local_rot));
}

/* ---- Heightfield Sampling (NaN-safe) ---- */

bool rmj_phys_sample_heightfield(
    const rmj_phys_heightfield_desc* hf,
    rmj_vec3 origin,
    rmj_f32 world_x,
    rmj_f32 world_z,
    rmj_f32* out_height,
    rmj_vec3* out_normal
) {
    if (!hf || !hf->heights || hf->width < 2U || hf->depth < 2U ||
        !isfinite(hf->cell_size_x) || hf->cell_size_x <= 0.0f ||
        !isfinite(hf->cell_size_z) || hf->cell_size_z <= 0.0f ||
        !isfinite(hf->height_scale) ||
        !isfinite(origin.x) || !isfinite(origin.y) || !isfinite(origin.z) ||
        !isfinite(world_x) || !isfinite(world_z)) {
        return false;
    }
    rmj_f32 scale = (hf->height_scale == 0.0f) ? 1.0f : hf->height_scale;
    rmj_f32 lx = (world_x - origin.x) / hf->cell_size_x;
    rmj_f32 lz = (world_z - origin.z) / hf->cell_size_z;
    if (!isfinite(lx) || !isfinite(lz)) return false;

    rmj_f32 max_x = (rmj_f32)(hf->width - 1U);
    rmj_f32 max_z = (rmj_f32)(hf->depth - 1U);
    if (lx < 0.0f || lz < 0.0f || lx > max_x || lz > max_z) return false;

    rmj_u32 ix = (rmj_u32)lx;
    rmj_u32 iz = (rmj_u32)lz;
    if (ix >= hf->width - 1U) ix = hf->width - 2U;
    if (iz >= hf->depth - 1U) iz = hf->depth - 2U;

    rmj_f32 fx = lx - (rmj_f32)ix;
    rmj_f32 fz = lz - (rmj_f32)iz;

    rmj_u32 w = hf->width;
    rmj_f32 h00 = hf->heights[(rmj_usize)iz * (rmj_usize)w + (rmj_usize)ix] * scale;
    rmj_f32 h10 = hf->heights[(rmj_usize)iz * (rmj_usize)w + (rmj_usize)(ix + 1U)] * scale;
    rmj_f32 h01 = hf->heights[(rmj_usize)(iz + 1U) * (rmj_usize)w + (rmj_usize)ix] * scale;
    rmj_f32 h11 = hf->heights[(rmj_usize)(iz + 1U) * (rmj_usize)w + (rmj_usize)(ix + 1U)] * scale;
    if (!isfinite(h00) || !isfinite(h10) || !isfinite(h01) || !isfinite(h11)) return false;

    rmj_f32 h = 0.0f;
    rmj_vec3 n;
    if (fx + fz <= 1.0f) {
        h = h00 + fx * (h10 - h00) + fz * (h01 - h00);
        rmj_vec3 e1 = rmj_v3(hf->cell_size_x, h10 - h00, 0.0f);
        rmj_vec3 e2 = rmj_v3(0.0f, h01 - h00, hf->cell_size_z);
        n = rmj_v3_cross(e2, e1);
    } else {
        rmj_f32 u = 1.0f - fx;
        rmj_f32 v = 1.0f - fz;
        h = h11 + u * (h01 - h11) + v * (h10 - h11);
        rmj_vec3 e1 = rmj_v3(-hf->cell_size_x, h01 - h11, 0.0f);
        rmj_vec3 e2 = rmj_v3(0.0f, h10 - h11, -hf->cell_size_z);
        n = rmj_v3_cross(e2, e1);
    }
    if (n.y < 0.0f) n = rmj_v3_neg(n);
    if (out_height) *out_height = origin.y + h;
    if (out_normal) *out_normal = rmj_v3_norm_fallback(n, rmj_v3(0.0f, 1.0f, 0.0f));
    return true;
}

static bool sample_hf_owned_rot(const rmj_phys_shape_owned* hf, rmj_vec3 hf_pos, rmj_quat hf_rot,
                                rmj_vec3 query_world, rmj_vec3* out_surf_world, rmj_vec3* out_n_world) {
    rmj_quat inv_q = rmj_quat_conj(hf_rot);
    rmj_vec3 local = rmj_quat_rotate_v3(inv_q, rmj_v3_sub(query_world, hf_pos));
    rmj_phys_heightfield_desc desc = {
        .heights = hf->hf_heights,
        .width = hf->hf_width,
        .depth = hf->hf_depth,
        .cell_size_x = hf->hf_cell_x,
        .cell_size_z = hf->hf_cell_z,
        .height_scale = hf->hf_scale
    };
    rmj_f32 lh = 0.0f;
    rmj_vec3 ln;
    if (!rmj_phys_sample_heightfield(&desc, rmj_v3(0.0f, 0.0f, 0.0f), local.x, local.z, &lh, &ln)) {
        return false;
    }
    if (out_surf_world) {
        *out_surf_world = rmj_v3_add(hf_pos, rmj_quat_rotate_v3(hf_rot, rmj_v3(local.x, lh, local.z)));
    }
    if (out_n_world) {
        *out_n_world = rmj_quat_rotate_v3(hf_rot, ln);
    }
    return true;
}

/* ---- AABB Computation ---- */

static rmj_aabb compute_leaf_aabb(const rmj_phys_body* b, const rmj_phys_shape_owned* leaf, bool* out_unbounded) {
    rmj_vec3 wp;
    rmj_quat wr;
    rmj_phys_leaf_world_pose(b, leaf, &wp, &wr);

    switch (leaf->type) {
        case RMJ_PHYS_SHAPE_SPHERE:
            return rmj_aabb_from_center_extents(wp, rmj_v3(leaf->radius, leaf->radius, leaf->radius));
        case RMJ_PHYS_SHAPE_BOX: {
            rmj_vec3 axes[3];
            get_box_axes(wr, axes);
            rmj_vec3 he = leaf->half_extents;
            rmj_vec3 ext = rmj_v3(
                absf_safe(axes[0].x) * he.x + absf_safe(axes[1].x) * he.y + absf_safe(axes[2].x) * he.z,
                absf_safe(axes[0].y) * he.x + absf_safe(axes[1].y) * he.y + absf_safe(axes[2].y) * he.z,
                absf_safe(axes[0].z) * he.x + absf_safe(axes[1].z) * he.y + absf_safe(axes[2].z) * he.z
            );
            return rmj_aabb_from_center_extents(wp, ext);
        }
        case RMJ_PHYS_SHAPE_CAPSULE: {
            rmj_vec3 up = rmj_quat_rotate_v3(wr, rmj_v3(0.0f, leaf->half_height, 0.0f));
            rmj_vec3 a = rmj_v3_add(wp, up);
            rmj_vec3 c = rmj_v3_sub(wp, up);
            rmj_vec3 r = rmj_v3(leaf->radius, leaf->radius, leaf->radius);
            return (rmj_aabb){ rmj_v3_sub(rmj_v3_min(a, c), r), rmj_v3_add(rmj_v3_max(a, c), r) };
        }
        case RMJ_PHYS_SHAPE_PLANE:
            *out_unbounded = true;
            return (rmj_aabb){ rmj_v3(-1e6f, -1e6f, -1e6f), rmj_v3(1e6f, 1e6f, 1e6f) };
        case RMJ_PHYS_SHAPE_HEIGHTFIELD:
        case RMJ_PHYS_SHAPE_TRI_MESH:
        case RMJ_PHYS_SHAPE_CONVEX_HULL: {
            rmj_mat4 m = rmj_mat4_from_trs(wp, wr, rmj_v3(1.0f, 1.0f, 1.0f));
            return rmj_aabb_transform(leaf->local_bounds, m);
        }
        case RMJ_PHYS_SHAPE_COMPOUND:
            break;
    }
    return rmj_aabb_from_center_extents(wp, rmj_v3(0.0f, 0.0f, 0.0f));
}

rmj_aabb rmj_phys_compute_body_aabb(const rmj_phys_body* b, bool* out_unbounded) {
    bool unb = false;
    rmj_aabb acc = rmj_aabb_empty();
    for (rmj_u32 i = 0U; i < b->leaf_count; ++i) {
        rmj_aabb la = compute_leaf_aabb(b, &b->leaves[i], &unb);
        acc = (i == 0U) ? la : rmj_aabb_merge(acc, la);
    }
    if (out_unbounded) *out_unbounded = unb;
    return acc;
}

/* ---- Degeneracy-Safe Geometry Primitives ---- */

static rmj_vec3 closest_point_on_triangle(rmj_vec3 p, rmj_vec3 a, rmj_vec3 b, rmj_vec3 c) {
    rmj_vec3 ab = rmj_v3_sub(b, a);
    rmj_vec3 ac = rmj_v3_sub(c, a);
    rmj_vec3 ap = rmj_v3_sub(p, a);
    rmj_f32 d1 = rmj_v3_dot(ab, ap);
    rmj_f32 d2 = rmj_v3_dot(ac, ap);
    if (d1 <= 0.0f && d2 <= 0.0f) return a;

    rmj_vec3 bp = rmj_v3_sub(p, b);
    rmj_f32 d3 = rmj_v3_dot(ab, bp);
    rmj_f32 d4 = rmj_v3_dot(ac, bp);
    if (d3 >= 0.0f && d4 <= d3) return b;

    rmj_f32 vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
        rmj_f32 den = d1 - d3;
        rmj_f32 v = (den > 1e-12f) ? (d1 / den) : 0.0f;
        return rmj_v3_add(a, rmj_v3_scale(ab, v));
    }

    rmj_vec3 cp = rmj_v3_sub(p, c);
    rmj_f32 d5 = rmj_v3_dot(ab, cp);
    rmj_f32 d6 = rmj_v3_dot(ac, cp);
    if (d6 >= 0.0f && d5 <= d6) return c;

    rmj_f32 vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
        rmj_f32 den = d2 - d6;
        rmj_f32 w = (den > 1e-12f) ? (d2 / den) : 0.0f;
        return rmj_v3_add(a, rmj_v3_scale(ac, w));
    }

    rmj_f32 va = d3 * d6 - d5 * d4;
    rmj_f32 d43 = d4 - d3;
    rmj_f32 d56 = d5 - d6;
    if (va <= 0.0f && d43 >= 0.0f && d56 >= 0.0f) {
        rmj_f32 den = d43 + d56;
        rmj_f32 w = (den > 1e-12f) ? (d43 / den) : 0.0f;
        return rmj_v3_add(b, rmj_v3_scale(rmj_v3_sub(c, b), w));
    }

    rmj_f32 sum = va + vb + vc;
    if (sum <= 1e-12f) return a;
    rmj_f32 inv_sum = 1.0f / sum;
    rmj_f32 v = vb * inv_sum;
    rmj_f32 w = vc * inv_sum;
    return rmj_v3_add(a, rmj_v3_add(rmj_v3_scale(ab, v), rmj_v3_scale(ac, w)));
}

static void closest_pts_segments(rmj_vec3 p1, rmj_vec3 q1, rmj_vec3 p2, rmj_vec3 q2,
                                 rmj_vec3* c1, rmj_vec3* c2) {
    rmj_vec3 d1 = rmj_v3_sub(q1, p1);
    rmj_vec3 d2 = rmj_v3_sub(q2, p2);
    rmj_vec3 r = rmj_v3_sub(p1, p2);
    rmj_f32 a = rmj_v3_dot(d1, d1);
    rmj_f32 e = rmj_v3_dot(d2, d2);
    rmj_f32 f = rmj_v3_dot(d2, r);
    rmj_f32 s = 0.0f, t = 0.0f;

    if (a <= 1e-10f && e <= 1e-10f) {
        *c1 = p1; *c2 = p2; return;
    }
    if (a <= 1e-10f) {
        t = clampf(f / e, 0.0f, 1.0f);
    } else {
        rmj_f32 c = rmj_v3_dot(d1, r);
        if (e <= 1e-10f) {
            s = clampf(-c / a, 0.0f, 1.0f);
        } else {
            rmj_f32 b = rmj_v3_dot(d1, d2);
            rmj_f32 denom = a * e - b * b;
            s = (absf_safe(denom) > 1e-12f) ? clampf((b * f - c * e) / denom, 0.0f, 1.0f) : 0.0f;
            t = (b * s + f) / e;
            if (t < 0.0f) {
                t = 0.0f;
                s = clampf(-c / a, 0.0f, 1.0f);
            } else if (t > 1.0f) {
                t = 1.0f;
                s = clampf((b - c) / a, 0.0f, 1.0f);
            }
        }
    }
    *c1 = rmj_v3_add(p1, rmj_v3_scale(d1, s));
    *c2 = rmj_v3_add(p2, rmj_v3_scale(d2, t));
}

static void capsule_endpoints(rmj_vec3 pos, rmj_quat rot, rmj_f32 hh, rmj_vec3* p0, rmj_vec3* p1) {
    rmj_vec3 up = rmj_quat_rotate_v3(rot, rmj_v3(0.0f, hh, 0.0f));
    *p0 = rmj_v3_sub(pos, up);
    *p1 = rmj_v3_add(pos, up);
}

static void get_box_corners(rmj_vec3 pos, rmj_quat rot, rmj_vec3 he, rmj_vec3 out[8]) {
    rmj_vec3 ax[3];
    get_box_axes(rot, ax);
    int idx = 0;
    for (int sx = -1; sx <= 1; sx += 2) {
        for (int sy = -1; sy <= 1; sy += 2) {
            for (int sz = -1; sz <= 1; sz += 2) {
                rmj_vec3 c = pos;
                c = rmj_v3_add(c, rmj_v3_scale(ax[0], (rmj_f32)sx * he.x));
                c = rmj_v3_add(c, rmj_v3_scale(ax[1], (rmj_f32)sy * he.y));
                c = rmj_v3_add(c, rmj_v3_scale(ax[2], (rmj_f32)sz * he.z));
                out[idx++] = c;
            }
        }
    }
}

/* ---- Core Primitive Narrowphase ---- */

static bool sphere_vs_sphere(rmj_vec3 pa, rmj_f32 ra, rmj_vec3 pb, rmj_f32 rb,
                             rmj_vec3* pt, rmj_vec3* n, rmj_f32* pen) {
    rmj_vec3 d = rmj_v3_sub(pa, pb);
    rmj_f32 dist_sq = rmj_v3_len_sq(d);
    rmj_f32 rsum = ra + rb;
    if (dist_sq >= rsum * rsum) return false;
    rmj_f32 dist = sqrtf(dist_sq);
    *n = (dist > 1e-6f) ? rmj_v3_scale(d, 1.0f / dist) : rmj_v3(0.0f, 1.0f, 0.0f);
    *pen = rsum - dist;
    *pt = rmj_v3_add(pb, rmj_v3_scale(*n, rb - (*pen) * 0.5f));
    return true;
}

static bool sphere_vs_obb(rmj_vec3 ps, rmj_f32 rs, rmj_vec3 pb, rmj_quat qb, rmj_vec3 he,
                          rmj_vec3* pt, rmj_vec3* n, rmj_f32* pen) {
    rmj_vec3 local = rmj_quat_rotate_v3(rmj_quat_conj(qb), rmj_v3_sub(ps, pb));
    rmj_vec3 cl = rmj_v3(clampf(local.x, -he.x, he.x),
                         clampf(local.y, -he.y, he.y),
                         clampf(local.z, -he.z, he.z));
    rmj_vec3 diff = rmj_v3_sub(local, cl);
    rmj_f32 dist_sq = rmj_v3_len_sq(diff);
    if (dist_sq > rs * rs) return false;

    if (dist_sq > 1e-8f) {
        rmj_f32 dist = sqrtf(dist_sq);
        rmj_vec3 ln = rmj_v3_scale(diff, 1.0f / dist);
        *n = rmj_quat_rotate_v3(qb, ln);
        *pen = rs - dist;
        *pt = rmj_v3_add(pb, rmj_quat_rotate_v3(qb, cl));
    } else {
        /* Sphere center inside OBB: pick nearest exit face */
        rmj_f32 dx = he.x - absf_safe(local.x);
        rmj_f32 dy = he.y - absf_safe(local.y);
        rmj_f32 dz = he.z - absf_safe(local.z);
        rmj_vec3 ln = rmj_v3(local.x >= 0.0f ? 1.0f : -1.0f, 0.0f, 0.0f);
        rmj_f32 min_d = dx;
        if (dy < min_d) { min_d = dy; ln = rmj_v3(0.0f, local.y >= 0.0f ? 1.0f : -1.0f, 0.0f); }
        if (dz < min_d) { min_d = dz; ln = rmj_v3(0.0f, 0.0f, local.z >= 0.0f ? 1.0f : -1.0f); }
        *n = rmj_quat_rotate_v3(qb, ln);
        *pen = rs + min_d;
        *pt = rmj_v3_add(ps, rmj_v3_scale(*n, min_d)); /* nearest surface point */
    }
    return true;
}

static bool sphere_vs_plane(rmj_vec3 ps, rmj_f32 rs, rmj_vec3 pl_n, rmj_f32 pl_d,
                            rmj_vec3* pt, rmj_vec3* n, rmj_f32* pen) {
    rmj_f32 dist = rmj_v3_dot(ps, pl_n) - pl_d;
    if (dist >= rs) return false;
    *n = pl_n;
    *pen = rs - dist;
    *pt = rmj_v3_sub(ps, rmj_v3_scale(pl_n, dist));
    return true;
}

static bool sphere_vs_hf(rmj_vec3 ps, rmj_f32 rs, const rmj_phys_shape_owned* hf,
                         rmj_vec3 hf_pos, rmj_quat hf_rot,
                         rmj_vec3* pt, rmj_vec3* n, rmj_f32* pen) {
    rmj_f32 best_pen = 0.0f;
    rmj_vec3 best_n = rmj_v3(0.0f, 1.0f, 0.0f);
    rmj_vec3 best_pt = ps;
    rmj_f32 offs[5][2] = { { 0.0f, 0.0f }, { 0.5f, 0.0f }, { -0.5f, 0.0f }, { 0.0f, 0.5f }, { 0.0f, -0.5f } };
    rmj_vec3 right = rmj_quat_rotate_v3(hf_rot, rmj_v3(1.0f, 0.0f, 0.0f));
    rmj_vec3 fwd   = rmj_quat_rotate_v3(hf_rot, rmj_v3(0.0f, 0.0f, 1.0f));
    for (int i = 0; i < 5; ++i) {
        rmj_vec3 qp = rmj_v3_add(ps, rmj_v3_add(rmj_v3_scale(right, offs[i][0] * rs),
                                                rmj_v3_scale(fwd,   offs[i][1] * rs)));
        rmj_vec3 sp, hn;
        if (!sample_hf_owned_rot(hf, hf_pos, hf_rot, qp, &sp, &hn)) continue;
        rmj_f32 d = rmj_v3_dot(rmj_v3_sub(ps, sp), hn);
        if (d < rs) {
            rmj_f32 p = rs - d;
            if (p > best_pen) {
                best_pen = p; best_n = hn; best_pt = sp;
            }
        }
    }
    if (best_pen <= 0.0f) return false;
    *pt = best_pt; *n = best_n; *pen = best_pen;
    return true;
}

typedef struct sphere_tri_ctx {
    const rmj_phys_shape_owned* tm;
    rmj_vec3 tm_pos;
    rmj_quat tm_rot;
    rmj_vec3 ps;
    rmj_f32 rs;
    rmj_aabb sa;
    rmj_f32 best_pen;
    rmj_vec3 best_n;
    rmj_vec3 best_pt;
} sphere_tri_ctx;

static void sphere_tri_visit(rmj_u32 tri_idx, void* vctx) {
    sphere_tri_ctx* c = (sphere_tri_ctx*)vctx;
    rmj_u32 i = tri_idx * 3U;
    rmj_vec3 v0 = rmj_v3_add(c->tm_pos, rmj_quat_rotate_v3(c->tm_rot, c->tm->tri_verts[c->tm->tri_indices[i]]));
    rmj_vec3 v1 = rmj_v3_add(c->tm_pos, rmj_quat_rotate_v3(c->tm_rot, c->tm->tri_verts[c->tm->tri_indices[i + 1U]]));
    rmj_vec3 v2 = rmj_v3_add(c->tm_pos, rmj_quat_rotate_v3(c->tm_rot, c->tm->tri_verts[c->tm->tri_indices[i + 2U]]));
    rmj_aabb ta = { rmj_v3_min(rmj_v3_min(v0, v1), v2), rmj_v3_max(rmj_v3_max(v0, v1), v2) };
    if (!rmj_aabb_intersects(c->sa, ta)) return;
    rmj_vec3 cp = closest_point_on_triangle(c->ps, v0, v1, v2);
    rmj_vec3 d = rmj_v3_sub(c->ps, cp);
    rmj_f32 dsq = rmj_v3_len_sq(d);
    if (dsq < c->rs * c->rs) {
        rmj_f32 dist = sqrtf(dsq);
        rmj_f32 p = c->rs - dist;
        if (p > c->best_pen) {
            rmj_vec3 tn = rmj_v3_norm_fallback(
                rmj_v3_cross(rmj_v3_sub(v1, v0), rmj_v3_sub(v2, v0)), rmj_v3(0.0f, 1.0f, 0.0f));
            c->best_pen = p;
            c->best_n = (dist > 1e-6f) ? rmj_v3_scale(d, 1.0f / dist) : tn;
            c->best_pt = cp;
        }
    }
}

static rmj_aabb world_aabb_to_local(rmj_aabb wb, rmj_vec3 tm_pos, rmj_quat tm_rot) {
    rmj_quat inv_r = rmj_quat_conj(tm_rot);
    rmj_vec3 corners[8];
    int idx = 0;
    for (int sx = 0; sx <= 1; ++sx)
        for (int sy = 0; sy <= 1; ++sy)
            for (int sz = 0; sz <= 1; ++sz) {
                rmj_vec3 p = rmj_v3(sx ? wb.max.x : wb.min.x,
                                    sy ? wb.max.y : wb.min.y,
                                    sz ? wb.max.z : wb.min.z);
                corners[idx++] = rmj_quat_rotate_v3(inv_r, rmj_v3_sub(p, tm_pos));
            }
    rmj_aabb lb = { corners[0], corners[0] };
    for (int i = 1; i < 8; ++i) lb = rmj_aabb_expand_point(lb, corners[i]);
    return lb;
}

static bool sphere_vs_trimesh(rmj_vec3 ps, rmj_f32 rs, const rmj_phys_shape_owned* tm,
                              rmj_vec3 tm_pos, rmj_quat tm_rot,
                              rmj_vec3* pt, rmj_vec3* n, rmj_f32* pen) {
    rmj_aabb sa = rmj_aabb_from_center_extents(ps, rmj_v3(rs, rs, rs));
    sphere_tri_ctx ctx = { tm, tm_pos, tm_rot, ps, rs, sa, 0.0f, rmj_v3(0.0f, 1.0f, 0.0f), ps };
    if (tm->tri_bvh.node_count > 0U) {
        rmj_aabb lb = world_aabb_to_local(sa, tm_pos, tm_rot);
        rmj_tri_bvh_query_aabb(&tm->tri_bvh, lb, sphere_tri_visit, &ctx);
    } else {
        for (rmj_u32 i = 0U; i < tm->tri_index_count / 3U; ++i) sphere_tri_visit(i, &ctx);
    }
    if (ctx.best_pen <= 0.0f) return false;
    *pt = ctx.best_pt; *n = ctx.best_n; *pen = ctx.best_pen;
    return true;
}

static bool box_vs_plane_manifold(rmj_vec3 pb, rmj_quat qb, rmj_vec3 he, rmj_vec3 pl_n, rmj_f32 pl_d,
                                  rmj_phys_manifold* out_m) {
    rmj_vec3 corners[8];
    get_box_corners(pb, qb, he, corners);
    out_m->count = 0U;
    out_m->normal = pl_n;
    rmj_vec3 pts[8];
    rmj_f32 pens[8];
    rmj_u32 fids[8];
    rmj_u32 hits = 0U;
    for (rmj_u32 i = 0U; i < 8U; ++i) {
        rmj_f32 d = rmj_v3_dot(corners[i], pl_n) - pl_d;
        if (d < 0.0f) {
            pts[hits] = rmj_v3_sub(corners[i], rmj_v3_scale(pl_n, d));
            pens[hits] = -d;
            fids[hits] = 0x100U + i;
            hits++;
        }
    }
    if (hits == 0U) return false;
    /* Sort descending by penetration and take up to 4 contacts */
    for (rmj_u32 i = 0U; i < hits; ++i) {
        for (rmj_u32 j = i + 1U; j < hits; ++j) {
            if (pens[j] > pens[i]) {
                rmj_f32 tp = pens[i]; pens[i] = pens[j]; pens[j] = tp;
                rmj_vec3 tv = pts[i]; pts[i] = pts[j]; pts[j] = tv;
                rmj_u32 tf = fids[i]; fids[i] = fids[j]; fids[j] = tf;
            }
        }
    }
    rmj_u32 take = hits > RMJ_PHYS_MAX_MANIFOLD_PTS ? RMJ_PHYS_MAX_MANIFOLD_PTS : hits;
    for (rmj_u32 i = 0U; i < take; ++i) {
        out_m->points[i] = pts[i];
        out_m->penetrations[i] = pens[i];
        out_m->feature_ids[i] = fids[i];
    }
    out_m->count = take;
    return true;
}

static bool box_vs_hf_manifold(rmj_vec3 pb, rmj_quat qb, rmj_vec3 he,
                               const rmj_phys_shape_owned* hf, rmj_vec3 hf_pos, rmj_quat hf_rot,
                               rmj_phys_manifold* out_m) {
    rmj_vec3 corners[8];
    get_box_corners(pb, qb, he, corners);
    out_m->count = 0U;
    rmj_vec3 pts[8];
    rmj_f32 pens[8];
    rmj_u32 fids[8];
    rmj_vec3 avg_n = rmj_v3(0.0f, 0.0f, 0.0f);
    rmj_u32 hits = 0U;
    for (rmj_u32 i = 0U; i < 8U; ++i) {
        rmj_vec3 sp, hn;
        if (!sample_hf_owned_rot(hf, hf_pos, hf_rot, corners[i], &sp, &hn)) continue;
        rmj_f32 d = rmj_v3_dot(rmj_v3_sub(corners[i], sp), hn);
        if (d < 0.0f) {
            pts[hits] = sp;
            pens[hits] = -d;
            fids[hits] = 0x200U + i;
            avg_n = rmj_v3_add(avg_n, hn);
            hits++;
        }
    }
    if (hits == 0U) return false;
    for (rmj_u32 i = 0U; i < hits; ++i) {
        for (rmj_u32 j = i + 1U; j < hits; ++j) {
            if (pens[j] > pens[i]) {
                rmj_f32 tp = pens[i]; pens[i] = pens[j]; pens[j] = tp;
                rmj_vec3 tv = pts[i]; pts[i] = pts[j]; pts[j] = tv;
                rmj_u32 tf = fids[i]; fids[i] = fids[j]; fids[j] = tf;
            }
        }
    }
    rmj_u32 take = hits > RMJ_PHYS_MAX_MANIFOLD_PTS ? RMJ_PHYS_MAX_MANIFOLD_PTS : hits;
    for (rmj_u32 i = 0U; i < take; ++i) {
        out_m->points[i] = pts[i];
        out_m->penetrations[i] = pens[i];
        out_m->feature_ids[i] = fids[i];
    }
    out_m->count = take;
    out_m->normal = rmj_v3_norm_fallback(avg_n, rmj_v3(0.0f, 1.0f, 0.0f));
    return true;
}

/* ---- Sutherland-Hodgman Box-vs-Box 4-Point Manifold ---- */

static rmj_f32 obb_project_radius(const rmj_vec3 ax[3], rmj_vec3 he, rmj_vec3 axis) {
    return absf_safe(rmj_v3_dot(ax[0], axis)) * he.x +
           absf_safe(rmj_v3_dot(ax[1], axis)) * he.y +
           absf_safe(rmj_v3_dot(ax[2], axis)) * he.z;
}

static void get_box_face_quad(rmj_vec3 center, const rmj_vec3 ax[3], rmj_vec3 he, int face_axis, rmj_f32 sign, rmj_vec3 out[4]) {
    rmj_f32 hes[3] = { he.x, he.y, he.z };
    int u_ax = (face_axis + 1) % 3;
    int v_ax = (face_axis + 2) % 3;
    rmj_vec3 fc = rmj_v3_add(center, rmj_v3_scale(ax[face_axis], sign * hes[face_axis]));
    rmj_vec3 u = rmj_v3_scale(ax[u_ax], hes[u_ax]);
    rmj_vec3 v = rmj_v3_scale(ax[v_ax], hes[v_ax]);
    out[0] = rmj_v3_add(fc, rmj_v3_add(rmj_v3_neg(u), rmj_v3_neg(v)));
    out[1] = rmj_v3_add(fc, rmj_v3_add(u, rmj_v3_neg(v)));
    out[2] = rmj_v3_add(fc, rmj_v3_add(u, v));
    out[3] = rmj_v3_add(fc, rmj_v3_add(rmj_v3_neg(u), v));
}

static int clip_poly_plane_ids(const rmj_vec3* in_pts, const rmj_u32* in_ids, int in_cnt,
                               rmj_vec3 n, rmj_f32 d,
                               rmj_vec3* out_pts, rmj_u32* out_ids, int max_out) {
    if (in_cnt <= 0 || max_out <= 0) return 0;
    int out_cnt = 0;
    rmj_vec3 prev = in_pts[in_cnt - 1];
    rmj_u32 prev_id = in_ids[in_cnt - 1];
    rmj_f32 prev_d = rmj_v3_dot(prev, n) - d;
    for (int i = 0; i < in_cnt; ++i) {
        rmj_vec3 cur = in_pts[i];
        rmj_u32 cur_id = in_ids[i];
        rmj_f32 cur_d = rmj_v3_dot(cur, n) - d;
        bool prev_in = (prev_d <= 0.0f);
        bool cur_in = (cur_d <= 0.0f);
        if (prev_in != cur_in) {
            rmj_f32 den = prev_d - cur_d;
            rmj_f32 t = (absf_safe(den) > 1e-8f) ? (prev_d / den) : 0.0f;
            if (out_cnt < max_out) {
                out_pts[out_cnt] = rmj_v3_lerp(prev, cur, t);
                rmj_u32 lo = prev_id < cur_id ? prev_id : cur_id;
                rmj_u32 hi = prev_id < cur_id ? cur_id : prev_id;
                out_ids[out_cnt] = 0x800U | ((lo & 0x1FU) << 5U) | (hi & 0x1FU);
                out_cnt++;
            }
        }
        if (cur_in && out_cnt < max_out) {
            out_pts[out_cnt] = cur;
            out_ids[out_cnt] = cur_id;
            out_cnt++;
        }
        prev = cur;
        prev_id = cur_id;
        prev_d = cur_d;
    }
    return out_cnt;
}

static bool box_vs_box_manifold(rmj_vec3 pa, rmj_quat qa, rmj_vec3 ha,
                                rmj_vec3 pb, rmj_quat qb, rmj_vec3 hb,
                                rmj_phys_manifold* out_m) {
    rmj_vec3 aa[3], ab[3];
    get_box_axes(qa, aa);
    get_box_axes(qb, ab);
    rmj_vec3 d = rmj_v3_sub(pa, pb); /* B -> A */

    rmj_f32 best_overlap = FLT_MAX;
    rmj_vec3 best_axis = rmj_v3(0.0f, 1.0f, 0.0f);
    int best_code = -1; /* 0..2 = face A, 3..5 = face B, 6..14 = edge-edge */

    /* Test 6 face axes first */
    for (int i = 0; i < 3; ++i) {
        rmj_vec3 ax = aa[i];
        rmj_f32 ov = obb_project_radius(aa, ha, ax) + obb_project_radius(ab, hb, ax) - absf_safe(rmj_v3_dot(d, ax));
        if (!isfinite(ov) || ov <= 0.0f) return false;
        if (ov < best_overlap) {
            best_overlap = ov;
            best_axis = (rmj_v3_dot(d, ax) >= 0.0f) ? ax : rmj_v3_neg(ax);
            best_code = i;
        }
    }
    for (int i = 0; i < 3; ++i) {
        rmj_vec3 ax = ab[i];
        rmj_f32 ov = obb_project_radius(aa, ha, ax) + obb_project_radius(ab, hb, ax) - absf_safe(rmj_v3_dot(d, ax));
        if (!isfinite(ov) || ov <= 0.0f) return false;
        if (ov < best_overlap * 0.99f) {
            best_overlap = ov;
            best_axis = (rmj_v3_dot(d, ax) >= 0.0f) ? ax : rmj_v3_neg(ax);
            best_code = 3 + i;
        }
    }

    if (best_code < 0 || best_code > 5 || !isfinite(best_overlap)) return false;

    /* Test 9 edge-cross axes with scale-relative face preference bias to avoid jitter */
    rmj_f32 min_dim = ha.x;
    if (ha.y < min_dim) min_dim = ha.y;
    if (ha.z < min_dim) min_dim = ha.z;
    if (hb.x < min_dim) min_dim = hb.x;
    if (hb.y < min_dim) min_dim = hb.y;
    if (hb.z < min_dim) min_dim = hb.z;
    rmj_f32 edge_tol = min_dim * 0.01f;
    if (edge_tol > 0.002f) edge_tol = 0.002f;

    rmj_f32 edge_best_ov = best_overlap;
    int edge_i = -1, edge_j = -1;
    rmj_vec3 edge_axis = best_axis;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            rmj_vec3 c = rmj_v3_cross(aa[i], ab[j]);
            rmj_f32 lsq = rmj_v3_len_sq(c);
            if (lsq < 1e-6f) continue;
            rmj_vec3 ax = rmj_v3_scale(c, 1.0f / sqrtf(lsq));
            rmj_f32 ov = obb_project_radius(aa, ha, ax) + obb_project_radius(ab, hb, ax) - absf_safe(rmj_v3_dot(d, ax));
            if (!isfinite(ov) || ov <= 0.0f) return false;
            if (ov < edge_best_ov * 0.95f - edge_tol) {
                edge_best_ov = ov;
                edge_axis = (rmj_v3_dot(d, ax) >= 0.0f) ? ax : rmj_v3_neg(ax);
                edge_i = i; edge_j = j;
            }
        }
    }
    if (edge_i >= 0) {
        /* Edge-edge contact: closest points between the two supporting edges */
        best_axis = edge_axis;
        best_overlap = edge_best_ov;
        rmj_f32 has[3] = { ha.x, ha.y, ha.z };
        rmj_f32 hbs[3] = { hb.x, hb.y, hb.z };
        rmj_vec3 pa0 = pa, pb0 = pb;
        for (int k = 0; k < 3; ++k) {
            if (k != edge_i) pa0 = rmj_v3_add(pa0, rmj_v3_scale(aa[k], rmj_v3_dot(aa[k], best_axis) < 0.0f ? has[k] : -has[k]));
            if (k != edge_j) pb0 = rmj_v3_add(pb0, rmj_v3_scale(ab[k], rmj_v3_dot(ab[k], best_axis) > 0.0f ? hbs[k] : -hbs[k]));
        }
        rmj_vec3 ea0 = rmj_v3_sub(pa0, rmj_v3_scale(aa[edge_i], has[edge_i]));
        rmj_vec3 ea1 = rmj_v3_add(pa0, rmj_v3_scale(aa[edge_i], has[edge_i]));
        rmj_vec3 eb0 = rmj_v3_sub(pb0, rmj_v3_scale(ab[edge_j], hbs[edge_j]));
        rmj_vec3 eb1 = rmj_v3_add(pb0, rmj_v3_scale(ab[edge_j], hbs[edge_j]));
        rmj_vec3 c1, c2;
        closest_pts_segments(ea0, ea1, eb0, eb1, &c1, &c2);
        manifold_set_single(out_m, rmj_v3_scale(rmj_v3_add(c1, c2), 0.5f), best_axis, best_overlap,
                            (rmj_u32)(0x400 + edge_i * 3 + edge_j));
        return true;
    }

    /* Face-face contact: Sutherland-Hodgman clip incident face against reference face side planes */
    bool ref_is_a = (best_code < 3);
    int ref_axis = ref_is_a ? best_code : (best_code - 3);
    rmj_vec3 ref_pos = ref_is_a ? pa : pb;
    rmj_vec3 inc_pos = ref_is_a ? pb : pa;
    const rmj_vec3* ref_ax = ref_is_a ? aa : ab;
    const rmj_vec3* inc_ax = ref_is_a ? ab : aa;
    rmj_vec3 ref_he = ref_is_a ? ha : hb;
    rmj_vec3 inc_he = ref_is_a ? hb : ha;

    /* ref_n points from reference box OUTWARD toward incident box */
    rmj_vec3 ref_n = ref_is_a ? rmj_v3_neg(best_axis) : best_axis;
    rmj_f32 ref_sign = (rmj_v3_dot(ref_ax[ref_axis], ref_n) >= 0.0f) ? 1.0f : -1.0f;
    rmj_f32 ref_hes[3] = { ref_he.x, ref_he.y, ref_he.z };
    rmj_f32 ref_face_d = rmj_v3_dot(rmj_v3_add(ref_pos, rmj_v3_scale(ref_ax[ref_axis], ref_sign * ref_hes[ref_axis])), ref_n);

    /* Find most anti-parallel face on incident box */
    int inc_axis = 0;
    rmj_f32 inc_sign = 1.0f;
    rmj_f32 min_dot = FLT_MAX;
    for (int i = 0; i < 3; ++i) {
        rmj_f32 dp = rmj_v3_dot(inc_ax[i], ref_n);
        if (dp < min_dot) { min_dot = dp; inc_axis = i; inc_sign = 1.0f; }
        if (-dp < min_dot) { min_dot = -dp; inc_axis = i; inc_sign = -1.0f; }
    }

    rmj_vec3 poly_a[16], poly_b[16];
    rmj_u32 ids_a[16], ids_b[16];
    get_box_face_quad(inc_pos, inc_ax, inc_he, inc_axis, inc_sign, poly_a);
    rmj_u32 inc_face_code = (rmj_u32)(inc_axis * 2 + (inc_sign > 0.0f ? 1 : 0));
    for (int vi = 0; vi < 4; ++vi) {
        ids_a[vi] = (inc_face_code << 2U) | (rmj_u32)vi;
    }
    int poly_cnt = 4;

    int u_ax = (ref_axis + 1) % 3;
    int v_ax = (ref_axis + 2) % 3;
    rmj_vec3 side_n[4] = { ref_ax[u_ax], rmj_v3_neg(ref_ax[u_ax]), ref_ax[v_ax], rmj_v3_neg(ref_ax[v_ax]) };
    rmj_f32 side_d[4] = {
        rmj_v3_dot(ref_pos, ref_ax[u_ax]) + ref_hes[u_ax],
        -rmj_v3_dot(ref_pos, ref_ax[u_ax]) + ref_hes[u_ax],
        rmj_v3_dot(ref_pos, ref_ax[v_ax]) + ref_hes[v_ax],
        -rmj_v3_dot(ref_pos, ref_ax[v_ax]) + ref_hes[v_ax]
    };
    for (int p = 0; p < 4 && poly_cnt > 0; ++p) {
        poly_cnt = clip_poly_plane_ids(poly_a, ids_a, poly_cnt, side_n[p], side_d[p], poly_b, ids_b, 16);
        memcpy(poly_a, poly_b, sizeof(rmj_vec3) * (rmj_usize)poly_cnt);
        memcpy(ids_a, ids_b, sizeof(rmj_u32) * (rmj_usize)poly_cnt);
    }

    rmj_vec3 c_pts[16];
    rmj_f32 c_pens[16];
    rmj_u32 c_ids[16];
    rmj_u32 c_cnt = 0U;
    for (int i = 0; i < poly_cnt; ++i) {
        rmj_f32 sep = rmj_v3_dot(poly_a[i], ref_n) - ref_face_d;
        if (sep <= 0.0f) {
            rmj_f32 pen = -sep;
            c_pts[c_cnt] = rmj_v3_sub(poly_a[i], rmj_v3_scale(ref_n, sep * 0.5f));
            c_pens[c_cnt] = pen;
            c_ids[c_cnt] = ((rmj_u32)best_code << 16U) | (ids_a[i] & 0xFFFFU);
            c_cnt++;
        }
    }

    if (c_cnt == 0U) {
        rmj_vec3 mid = rmj_v3_add(ref_pos, rmj_v3_scale(ref_n, ref_hes[ref_axis] - best_overlap * 0.5f));
        manifold_set_single(out_m, mid, best_axis, best_overlap, (rmj_u32)(0x300 + best_code));
        return true;
    }

    /* Reduce up to 4 points maximizing area/spread */
    out_m->normal = best_axis;
    if (c_cnt <= RMJ_PHYS_MAX_MANIFOLD_PTS) {
        out_m->count = c_cnt;
        for (rmj_u32 i = 0U; i < c_cnt; ++i) {
            out_m->points[i] = c_pts[i];
            out_m->penetrations[i] = c_pens[i];
            out_m->feature_ids[i] = c_ids[i];
        }
    } else {
        /* Pick deepest, farthest from 0, farthest from segment 0-1, farthest from triangle 0-1-2 */
        rmj_u32 pick[4] = { 0U, 0U, 0U, 0U };
        for (rmj_u32 i = 1U; i < c_cnt; ++i) {
            if (c_pens[i] > c_pens[pick[0]]) pick[0] = i;
        }
        rmj_f32 max_d = -1.0f;
        for (rmj_u32 i = 0U; i < c_cnt; ++i) {
            if (i == pick[0]) continue;
            rmj_f32 ds = rmj_v3_len_sq(rmj_v3_sub(c_pts[i], c_pts[pick[0]]));
            if (ds > max_d) { max_d = ds; pick[1] = i; }
        }
        max_d = -1.0f;
        rmj_vec3 seg = rmj_v3_sub(c_pts[pick[1]], c_pts[pick[0]]);
        for (rmj_u32 i = 0U; i < c_cnt; ++i) {
            if (i == pick[0] || i == pick[1]) continue;
            rmj_f32 area_sq = rmj_v3_len_sq(rmj_v3_cross(seg, rmj_v3_sub(c_pts[i], c_pts[pick[0]])));
            if (area_sq > max_d) { max_d = area_sq; pick[2] = i; }
        }
        max_d = -1.0f;
        for (rmj_u32 i = 0U; i < c_cnt; ++i) {
            if (i == pick[0] || i == pick[1] || i == pick[2]) continue;
            rmj_f32 dmin = rmj_v3_len_sq(rmj_v3_sub(c_pts[i], c_pts[pick[0]]));
            rmj_f32 d1 = rmj_v3_len_sq(rmj_v3_sub(c_pts[i], c_pts[pick[1]]));
            rmj_f32 d2 = rmj_v3_len_sq(rmj_v3_sub(c_pts[i], c_pts[pick[2]]));
            if (d1 < dmin) dmin = d1;
            if (d2 < dmin) dmin = d2;
            if (dmin > max_d) { max_d = dmin; pick[3] = i; }
        }
        out_m->count = 4U;
        for (rmj_u32 i = 0U; i < 4U; ++i) {
            out_m->points[i] = c_pts[pick[i]];
            out_m->penetrations[i] = c_pens[pick[i]];
            out_m->feature_ids[i] = c_ids[pick[i]];
        }
    }
    return true;
}

/* ---- Real Triangle-vs-OBB SAT ---- */

static bool tri_vs_obb_sat(rmj_vec3 pb, rmj_quat qb, rmj_vec3 he,
                           rmj_vec3 v0, rmj_vec3 v1, rmj_vec3 v2,
                           rmj_vec3* out_pt, rmj_vec3* out_n, rmj_f32* out_pen) {
    rmj_quat inv_q = rmj_quat_conj(qb);
    rmj_vec3 t0 = rmj_quat_rotate_v3(inv_q, rmj_v3_sub(v0, pb));
    rmj_vec3 t1 = rmj_quat_rotate_v3(inv_q, rmj_v3_sub(v1, pb));
    rmj_vec3 t2 = rmj_quat_rotate_v3(inv_q, rmj_v3_sub(v2, pb));
    rmj_vec3 edges[3] = { rmj_v3_sub(t1, t0), rmj_v3_sub(t2, t1), rmj_v3_sub(t0, t2) };
    rmj_vec3 box_ax[3] = { rmj_v3(1.0f, 0.0f, 0.0f), rmj_v3(0.0f, 1.0f, 0.0f), rmj_v3(0.0f, 0.0f, 1.0f) };

    rmj_f32 min_ov = FLT_MAX;
    rmj_vec3 best_ln = rmj_v3(0.0f, 1.0f, 0.0f);

    /* Test helper macro-like lambda via inline loop */
    rmj_vec3 test_axes[13];
    int axis_cnt = 0;
    test_axes[axis_cnt++] = box_ax[0];
    test_axes[axis_cnt++] = box_ax[1];
    test_axes[axis_cnt++] = box_ax[2];
    rmj_vec3 tn = rmj_v3_cross(edges[0], rmj_v3_sub(t2, t0));
    if (rmj_v3_len_sq(tn) > 1e-10f) test_axes[axis_cnt++] = rmj_v3_norm(tn);
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            rmj_vec3 c = rmj_v3_cross(box_ax[i], edges[j]);
            if (rmj_v3_len_sq(c) > 1e-8f) test_axes[axis_cnt++] = rmj_v3_norm(c);
        }
    }

    for (int i = 0; i < axis_cnt; ++i) {
        rmj_vec3 ax = test_axes[i];
        rmj_f32 p0 = rmj_v3_dot(t0, ax);
        rmj_f32 p1 = rmj_v3_dot(t1, ax);
        rmj_f32 p2 = rmj_v3_dot(t2, ax);
        rmj_f32 tmin = p0 < p1 ? (p0 < p2 ? p0 : p2) : (p1 < p2 ? p1 : p2);
        rmj_f32 tmax = p0 > p1 ? (p0 > p2 ? p0 : p2) : (p1 > p2 ? p1 : p2);
        rmj_f32 r = absf_safe(ax.x) * he.x + absf_safe(ax.y) * he.y + absf_safe(ax.z) * he.z;
        rmj_f32 ov1 = r - tmin;
        rmj_f32 ov2 = tmax + r;
        if (ov1 <= 0.0f || ov2 <= 0.0f) return false;
        rmj_f32 ov = ov1 < ov2 ? ov1 : ov2;
        if (ov < min_ov) {
            min_ov = ov;
            /* ov1 pushes triangle along +ax (so normal from triangle toward box is -ax); ov2 pushes triangle along -ax (+ax toward box) */
            best_ln = (ov1 <= ov2) ? rmj_v3_neg(ax) : ax;
        }
    }

    /* Contact point: triangle point closest to box center along -best_ln, clamped */
    rmj_vec3 sup_box = rmj_v3(
        best_ln.x < 0.0f ? he.x : -he.x,
        best_ln.y < 0.0f ? he.y : -he.y,
        best_ln.z < 0.0f ? he.z : -he.z
    );
    rmj_vec3 cp_tri = closest_point_on_triangle(sup_box, t0, t1, t2);
    *out_pt = rmj_v3_add(pb, rmj_quat_rotate_v3(qb, cp_tri));
    *out_n = rmj_quat_rotate_v3(qb, best_ln);
    *out_pen = min_ov;
    return true;
}

typedef struct box_tri_ctx {
    const rmj_phys_shape_owned* tm;
    rmj_vec3 tm_pos;
    rmj_quat tm_rot;
    rmj_vec3 pa;
    rmj_quat qa;
    rmj_vec3 he;
    rmj_aabb ba;
    rmj_f32 best_pen;
    rmj_vec3 best_n;
    rmj_vec3 best_pt;
} box_tri_ctx;

static void box_tri_visit(rmj_u32 tri_idx, void* vctx) {
    box_tri_ctx* c = (box_tri_ctx*)vctx;
    rmj_u32 i = tri_idx * 3U;
    rmj_vec3 v0 = rmj_v3_add(c->tm_pos, rmj_quat_rotate_v3(c->tm_rot, c->tm->tri_verts[c->tm->tri_indices[i]]));
    rmj_vec3 v1 = rmj_v3_add(c->tm_pos, rmj_quat_rotate_v3(c->tm_rot, c->tm->tri_verts[c->tm->tri_indices[i + 1U]]));
    rmj_vec3 v2 = rmj_v3_add(c->tm_pos, rmj_quat_rotate_v3(c->tm_rot, c->tm->tri_verts[c->tm->tri_indices[i + 2U]]));
    rmj_aabb ta = { rmj_v3_min(rmj_v3_min(v0, v1), v2), rmj_v3_max(rmj_v3_max(v0, v1), v2) };
    if (!rmj_aabb_intersects(c->ba, ta)) return;
    rmj_vec3 tp, tn; rmj_f32 tpen = 0.0f;
    if (tri_vs_obb_sat(c->pa, c->qa, c->he, v0, v1, v2, &tp, &tn, &tpen) && tpen > c->best_pen) {
        c->best_pen = tpen; c->best_pt = tp; c->best_n = tn;
    }
}

static bool box_vs_trimesh(rmj_vec3 pa, rmj_quat qa, rmj_vec3 he,
                           const rmj_phys_shape_owned* tm, rmj_vec3 tm_pos, rmj_quat tm_rot,
                           rmj_vec3* pt, rmj_vec3* n, rmj_f32* pen) {
    rmj_vec3 axes[3];
    get_box_axes(qa, axes);
    rmj_vec3 ext = rmj_v3(
        absf_safe(axes[0].x) * he.x + absf_safe(axes[1].x) * he.y + absf_safe(axes[2].x) * he.z,
        absf_safe(axes[0].y) * he.x + absf_safe(axes[1].y) * he.y + absf_safe(axes[2].y) * he.z,
        absf_safe(axes[0].z) * he.x + absf_safe(axes[1].z) * he.y + absf_safe(axes[2].z) * he.z
    );
    rmj_aabb ba = rmj_aabb_from_center_extents(pa, ext);

    box_tri_ctx ctx = { tm, tm_pos, tm_rot, pa, qa, he, ba, 0.0f, rmj_v3(0.0f, 1.0f, 0.0f), pa };
    if (tm->tri_bvh.node_count > 0U) {
        rmj_aabb lb = world_aabb_to_local(ba, tm_pos, tm_rot);
        rmj_tri_bvh_query_aabb(&tm->tri_bvh, lb, box_tri_visit, &ctx);
    } else {
        for (rmj_u32 i = 0U; i < tm->tri_index_count / 3U; ++i) box_tri_visit(i, &ctx);
    }
    if (ctx.best_pen <= 0.0f) return false;
    *pt = ctx.best_pt; *n = ctx.best_n; *pen = ctx.best_pen;
    return true;
}

/* ---- Exact Segment-vs-OBB & Segment-vs-Triangle for Capsules ---- */

static bool seg_vs_obb_closest(rmj_vec3 s0, rmj_vec3 s1, rmj_vec3 bp, rmj_quat bq, rmj_vec3 he,
                               rmj_vec3* out_seg_pt, rmj_vec3* out_box_pt, bool* out_inside) {
    rmj_quat inv_q = rmj_quat_conj(bq);
    rmj_vec3 a = rmj_quat_rotate_v3(inv_q, rmj_v3_sub(s0, bp));
    rmj_vec3 b = rmj_quat_rotate_v3(inv_q, rmj_v3_sub(s1, bp));
    rmj_vec3 d = rmj_v3_sub(b, a);

    /* Slab intersection check: if segment pierces box, it's inside */
    rmj_f32 tmin = 0.0f, tmax = 1.0f;
    const rmj_f32* av = &a.x;
    const rmj_f32* dv = &d.x;
    const rmj_f32* hv = &he.x;
    bool hit_slab = true;
    for (int i = 0; i < 3; ++i) {
        if (absf_safe(dv[i]) < 1e-7f) {
            if (av[i] < -hv[i] || av[i] > hv[i]) { hit_slab = false; break; }
        } else {
            rmj_f32 inv = 1.0f / dv[i];
            rmj_f32 t1 = (-hv[i] - av[i]) * inv;
            rmj_f32 t2 = ( hv[i] - av[i]) * inv;
            if (t1 > t2) { rmj_f32 tmp = t1; t1 = t2; t2 = tmp; }
            if (t1 > tmin) tmin = t1;
            if (t2 < tmax) tmax = t2;
            if (tmin > tmax) { hit_slab = false; break; }
        }
    }
    if (hit_slab && tmin <= tmax) {
        rmj_f32 tmid = 0.5f * (tmin + tmax);
        rmj_vec3 lp = rmj_v3_add(a, rmj_v3_scale(d, tmid));
        *out_seg_pt = rmj_v3_add(bp, rmj_quat_rotate_v3(bq, lp));
        *out_box_pt = *out_seg_pt;
        *out_inside = true;
        return true;
    }

    *out_inside = false;
    rmj_f32 best_dsq = FLT_MAX;
    rmj_vec3 best_s = a, best_b = a;

    /* Test endpoints */
    rmj_vec3 ends[2] = { a, b };
    for (int i = 0; i < 2; ++i) {
        rmj_vec3 cl = rmj_v3(clampf(ends[i].x, -he.x, he.x),
                             clampf(ends[i].y, -he.y, he.y),
                             clampf(ends[i].z, -he.z, he.z));
        rmj_f32 dsq = rmj_v3_len_sq(rmj_v3_sub(ends[i], cl));
        if (dsq < best_dsq) { best_dsq = dsq; best_s = ends[i]; best_b = cl; }
    }

    /* Test against all 12 OBB edges */
    static const int e_pairs[12][2] = {
        {0,1},{2,3},{4,5},{6,7},
        {0,2},{1,3},{4,6},{5,7},
        {0,4},{1,5},{2,6},{3,7}
    };
    rmj_vec3 c[8];
    int ci = 0;
    for (int sx = -1; sx <= 1; sx += 2)
        for (int sy = -1; sy <= 1; sy += 2)
            for (int sz = -1; sz <= 1; sz += 2)
                c[ci++] = rmj_v3((rmj_f32)sx * he.x, (rmj_f32)sy * he.y, (rmj_f32)sz * he.z);
    for (int ei = 0; ei < 12; ++ei) {
        rmj_vec3 ps, pe;
        closest_pts_segments(a, b, c[e_pairs[ei][0]], c[e_pairs[ei][1]], &ps, &pe);
        rmj_f32 dsq = rmj_v3_len_sq(rmj_v3_sub(ps, pe));
        if (dsq < best_dsq) { best_dsq = dsq; best_s = ps; best_b = pe; }
    }

    /* Also test face intersections where segment projects cleanly inside a face */
    for (int ax = 0; ax < 3; ++ax) {
        if (absf_safe(dv[ax]) < 1e-7f) continue;
        for (int sgn = -1; sgn <= 1; sgn += 2) {
            rmj_f32 t = ((rmj_f32)sgn * hv[ax] - av[ax]) / dv[ax];
            if (t >= 0.0f && t <= 1.0f) {
                rmj_vec3 lp = rmj_v3_add(a, rmj_v3_scale(d, t));
                rmj_vec3 cl = rmj_v3(clampf(lp.x, -he.x, he.x),
                                     clampf(lp.y, -he.y, he.y),
                                     clampf(lp.z, -he.z, he.z));
                rmj_f32 dsq = rmj_v3_len_sq(rmj_v3_sub(lp, cl));
                if (dsq < best_dsq) { best_dsq = dsq; best_s = lp; best_b = cl; }
            }
        }
    }

    *out_seg_pt = rmj_v3_add(bp, rmj_quat_rotate_v3(bq, best_s));
    *out_box_pt = rmj_v3_add(bp, rmj_quat_rotate_v3(bq, best_b));
    return true;
}

static bool capsule_vs_obb(rmj_vec3 cp, rmj_quat cq, rmj_f32 rad, rmj_f32 hh,
                           rmj_vec3 bp, rmj_quat bq, rmj_vec3 he,
                           rmj_vec3* pt, rmj_vec3* n, rmj_f32* pen) {
    rmj_vec3 p0, p1, sp, boxp;
    bool inside = false;
    capsule_endpoints(cp, cq, hh, &p0, &p1);
    (void)seg_vs_obb_closest(p0, p1, bp, bq, he, &sp, &boxp, &inside);
    if (inside) {
        return sphere_vs_obb(sp, rad, bp, bq, he, pt, n, pen);
    }
    rmj_vec3 d = rmj_v3_sub(sp, boxp);
    rmj_f32 dsq = rmj_v3_len_sq(d);
    if (dsq >= rad * rad) return false;
    rmj_f32 dist = sqrtf(dsq);
    *n = (dist > 1e-6f) ? rmj_v3_scale(d, 1.0f / dist) : rmj_v3(0.0f, 1.0f, 0.0f);
    *pen = rad - dist;
    *pt = boxp;
    return true;
}

static void closest_pts_seg_tri(rmj_vec3 s0, rmj_vec3 s1, rmj_vec3 v0, rmj_vec3 v1, rmj_vec3 v2,
                                rmj_vec3* out_s, rmj_vec3* out_t) {
    rmj_vec3 sd = rmj_v3_sub(s1, s0);
    rmj_f32 slen = rmj_v3_len(sd);
    if (slen > 1e-6f) {
        rmj_vec3 sdir = rmj_v3_scale(sd, 1.0f / slen);
        rmj_f32 t = 0.0f, u = 0.0f, v = 0.0f;
        if (rmj_ray_intersect_triangle((rmj_ray){ s0, sdir }, v0, v1, v2, slen, &t, &u, &v)) {
            rmj_vec3 hp = rmj_v3_add(s0, rmj_v3_scale(sdir, t));
            *out_s = hp; *out_t = hp;
            return;
        }
    }

    rmj_f32 best_dsq = FLT_MAX;
    rmj_vec3 bs = s0, bt = v0;

    rmj_vec3 c0 = closest_point_on_triangle(s0, v0, v1, v2);
    rmj_f32 d0 = rmj_v3_len_sq(rmj_v3_sub(s0, c0));
    if (d0 < best_dsq) { best_dsq = d0; bs = s0; bt = c0; }

    rmj_vec3 c1 = closest_point_on_triangle(s1, v0, v1, v2);
    rmj_f32 d1 = rmj_v3_len_sq(rmj_v3_sub(s1, c1));
    if (d1 < best_dsq) { best_dsq = d1; bs = s1; bt = c1; }

    rmj_vec3 te[3][2] = { { v0, v1 }, { v1, v2 }, { v2, v0 } };
    for (int i = 0; i < 3; ++i) {
        rmj_vec3 ps, pt;
        closest_pts_segments(s0, s1, te[i][0], te[i][1], &ps, &pt);
        rmj_f32 ds = rmj_v3_len_sq(rmj_v3_sub(ps, pt));
        if (ds < best_dsq) { best_dsq = ds; bs = ps; bt = pt; }
    }
    *out_s = bs; *out_t = bt;
}

typedef struct cap_tri_ctx {
    const rmj_phys_shape_owned* tm;
    rmj_vec3 tm_pos;
    rmj_quat tm_rot;
    rmj_vec3 a0;
    rmj_vec3 a1;
    rmj_f32 rad;
    rmj_aabb ca;
    rmj_f32 best_pen;
    rmj_vec3 best_n;
    rmj_vec3 best_pt;
} cap_tri_ctx;

static void cap_tri_visit(rmj_u32 tri_idx, void* vctx) {
    cap_tri_ctx* c = (cap_tri_ctx*)vctx;
    rmj_u32 i = tri_idx * 3U;
    rmj_vec3 v0 = rmj_v3_add(c->tm_pos, rmj_quat_rotate_v3(c->tm_rot, c->tm->tri_verts[c->tm->tri_indices[i]]));
    rmj_vec3 v1 = rmj_v3_add(c->tm_pos, rmj_quat_rotate_v3(c->tm_rot, c->tm->tri_verts[c->tm->tri_indices[i + 1U]]));
    rmj_vec3 v2 = rmj_v3_add(c->tm_pos, rmj_quat_rotate_v3(c->tm_rot, c->tm->tri_verts[c->tm->tri_indices[i + 2U]]));
    rmj_aabb ta = { rmj_v3_min(rmj_v3_min(v0, v1), v2), rmj_v3_max(rmj_v3_max(v0, v1), v2) };
    if (!rmj_aabb_intersects(c->ca, ta)) return;
    rmj_vec3 ps, tp;
    closest_pts_seg_tri(c->a0, c->a1, v0, v1, v2, &ps, &tp);
    rmj_vec3 d = rmj_v3_sub(ps, tp);
    rmj_f32 dsq = rmj_v3_len_sq(d);
    if (dsq < c->rad * c->rad) {
        rmj_f32 dist = sqrtf(dsq);
        rmj_f32 p = c->rad - dist;
        if (p > c->best_pen) {
            rmj_vec3 tn = rmj_v3_norm_fallback(
                rmj_v3_cross(rmj_v3_sub(v1, v0), rmj_v3_sub(v2, v0)), rmj_v3(0.0f, 1.0f, 0.0f));
            c->best_pen = p;
            c->best_n = (dist > 1e-6f) ? rmj_v3_scale(d, 1.0f / dist) : tn;
            c->best_pt = tp;
        }
    }
}

static bool capsule_vs_trimesh(rmj_vec3 cp, rmj_quat cq, rmj_f32 rad, rmj_f32 hh,
                               const rmj_phys_shape_owned* tm, rmj_vec3 tm_pos, rmj_quat tm_rot,
                               rmj_vec3* pt, rmj_vec3* n, rmj_f32* pen) {
    rmj_vec3 a0, a1;
    capsule_endpoints(cp, cq, hh, &a0, &a1);
    rmj_vec3 r = rmj_v3(rad, rad, rad);
    rmj_aabb ca = { rmj_v3_sub(rmj_v3_min(a0, a1), r), rmj_v3_add(rmj_v3_max(a0, a1), r) };

    cap_tri_ctx ctx = { tm, tm_pos, tm_rot, a0, a1, rad, ca, 0.0f, rmj_v3(0.0f, 1.0f, 0.0f), cp };
    if (tm->tri_bvh.node_count > 0U) {
        rmj_aabb lb = world_aabb_to_local(ca, tm_pos, tm_rot);
        rmj_tri_bvh_query_aabb(&tm->tri_bvh, lb, cap_tri_visit, &ctx);
    } else {
        for (rmj_u32 i = 0U; i < tm->tri_index_count / 3U; ++i) cap_tri_visit(i, &ctx);
    }
    if (ctx.best_pen <= 0.0f) return false;
    *pt = ctx.best_pt; *n = ctx.best_n; *pen = ctx.best_pen;
    return true;
}

/* ---- GJK + EPA for Exact Convex Hull Collision ---- */

typedef struct gjk_shape {
    const rmj_phys_shape_owned* leaf;
    rmj_vec3 pos;
    rmj_quat rot;
    rmj_vec3 tri[3]; /* used when leaf == NULL */
} gjk_shape;

static rmj_vec3 gjk_support_single(const gjk_shape* s, rmj_vec3 dir_w) {
    if (!s->leaf) {
        rmj_f32 d0 = rmj_v3_dot(s->tri[0], dir_w);
        rmj_f32 d1 = rmj_v3_dot(s->tri[1], dir_w);
        rmj_f32 d2 = rmj_v3_dot(s->tri[2], dir_w);
        if (d0 >= d1 && d0 >= d2) return s->tri[0];
        return (d1 >= d2) ? s->tri[1] : s->tri[2];
    }
    rmj_vec3 ld = rmj_quat_rotate_v3(rmj_quat_conj(s->rot), dir_w);
    rmj_vec3 lp = rmj_v3(0.0f, 0.0f, 0.0f);
    switch (s->leaf->type) {
        case RMJ_PHYS_SHAPE_SPHERE: {
            rmj_f32 len = rmj_v3_len(ld);
            lp = (len > 1e-7f) ? rmj_v3_scale(ld, s->leaf->radius / len) : rmj_v3(s->leaf->radius, 0.0f, 0.0f);
            break;
        }
        case RMJ_PHYS_SHAPE_BOX:
            lp = rmj_v3(ld.x >= 0.0f ? s->leaf->half_extents.x : -s->leaf->half_extents.x,
                        ld.y >= 0.0f ? s->leaf->half_extents.y : -s->leaf->half_extents.y,
                        ld.z >= 0.0f ? s->leaf->half_extents.z : -s->leaf->half_extents.z);
            break;
        case RMJ_PHYS_SHAPE_CAPSULE: {
            rmj_f32 len = rmj_v3_len(ld);
            rmj_vec3 dir = (len > 1e-7f) ? rmj_v3_scale(ld, 1.0f / len) : rmj_v3(0.0f, 1.0f, 0.0f);
            lp = rmj_v3_scale(dir, s->leaf->radius);
            lp.y += (ld.y >= 0.0f ? s->leaf->half_height : -s->leaf->half_height);
            break;
        }
        case RMJ_PHYS_SHAPE_CONVEX_HULL: {
            rmj_f32 best = -FLT_MAX;
            for (rmj_u32 i = 0U; i < s->leaf->convex_count; ++i) {
                rmj_f32 d = rmj_v3_dot(s->leaf->convex_pts[i], ld);
                if (d > best) { best = d; lp = s->leaf->convex_pts[i]; }
            }
            break;
        }
        default: break;
    }
    return rmj_v3_add(s->pos, rmj_quat_rotate_v3(s->rot, lp));
}

typedef struct gjk_vert {
    rmj_vec3 v;
    rmj_vec3 sa;
    rmj_vec3 sb;
} gjk_vert;

static gjk_vert gjk_support(const gjk_shape* a, const gjk_shape* b, rmj_vec3 dir) {
    rmj_vec3 sa = gjk_support_single(a, dir);
    rmj_vec3 sb = gjk_support_single(b, rmj_v3_neg(dir));
    return (gjk_vert){ rmj_v3_sub(sa, sb), sa, sb };
}

static bool gjk_simplex_update(gjk_vert s[4], int* n, rmj_vec3* dir) {
    if (*n == 2) {
        rmj_vec3 a = s[1].v, b = s[0].v;
        rmj_vec3 ab = rmj_v3_sub(b, a);
        rmj_vec3 ao = rmj_v3_neg(a);
        if (rmj_v3_dot(ab, ao) > 0.0f) {
            *dir = rmj_v3_cross(rmj_v3_cross(ab, ao), ab);
            if (rmj_v3_len_sq(*dir) < 1e-10f) *dir = rmj_v3(ab.y, -ab.x, 0.0f);
            if (rmj_v3_len_sq(*dir) < 1e-10f) *dir = rmj_v3(0.0f, ab.z, -ab.y);
        } else {
            s[0] = s[1]; *n = 1; *dir = ao;
        }
        return false;
    }
    if (*n == 3) {
        rmj_vec3 a = s[2].v, b = s[1].v, c = s[0].v;
        rmj_vec3 ab = rmj_v3_sub(b, a), ac = rmj_v3_sub(c, a), ao = rmj_v3_neg(a);
        rmj_vec3 abc = rmj_v3_cross(ab, ac);
        if (rmj_v3_dot(rmj_v3_cross(abc, ac), ao) > 0.0f) {
            if (rmj_v3_dot(ac, ao) > 0.0f) {
                s[1] = s[2]; *n = 2;
                *dir = rmj_v3_cross(rmj_v3_cross(ac, ao), ac);
            } else {
                s[0] = s[1]; s[1] = s[2]; *n = 2;
                return gjk_simplex_update(s, n, dir);
            }
        } else if (rmj_v3_dot(rmj_v3_cross(ab, abc), ao) > 0.0f) {
            s[0] = s[1]; s[1] = s[2]; *n = 2;
            return gjk_simplex_update(s, n, dir);
        } else {
            if (rmj_v3_dot(abc, ao) > 0.0f) {
                *dir = abc;
            } else {
                gjk_vert tmp = s[0]; s[0] = s[1]; s[1] = tmp;
                *dir = rmj_v3_neg(abc);
            }
        }
        return false;
    }
    if (*n == 4) {
        rmj_vec3 a = s[3].v, b = s[2].v, c = s[1].v, d = s[0].v;
        rmj_vec3 ab = rmj_v3_sub(b, a), ac = rmj_v3_sub(c, a), ad = rmj_v3_sub(d, a), ao = rmj_v3_neg(a);
        rmj_vec3 abc = rmj_v3_cross(ab, ac);
        rmj_vec3 acd = rmj_v3_cross(ac, ad);
        rmj_vec3 adb = rmj_v3_cross(ad, ab);
        if (rmj_v3_dot(abc, ao) > 0.0f) { s[0] = s[1]; s[1] = s[2]; s[2] = s[3]; *n = 3; *dir = abc; return false; }
        if (rmj_v3_dot(acd, ao) > 0.0f) { s[2] = s[3]; *n = 3; *dir = acd; return false; }
        if (rmj_v3_dot(adb, ao) > 0.0f) { s[1] = s[0]; s[0] = s[2]; s[2] = s[3]; *n = 3; *dir = adb; return false; }
        return true;
    }
    return false;
}

typedef struct epa_face {
    int i0, i1, i2;
    rmj_vec3 normal;
    rmj_f32 dist;
} epa_face;

static bool epa_make_face(const gjk_vert* verts, int i0, int i1, int i2, epa_face* f) {
    rmj_vec3 e1 = rmj_v3_sub(verts[i1].v, verts[i0].v);
    rmj_vec3 e2 = rmj_v3_sub(verts[i2].v, verts[i0].v);
    rmj_vec3 n = rmj_v3_cross(e1, e2);
    rmj_f32 lsq = rmj_v3_len_sq(n);
    if (lsq < 1e-12f) return false;
    n = rmj_v3_scale(n, 1.0f / sqrtf(lsq));
    rmj_f32 d = rmj_v3_dot(n, verts[i0].v);
    if (d < 0.0f) {
        n = rmj_v3_neg(n);
        d = -d;
        int tmp = i1; i1 = i2; i2 = tmp;
    }
    f->i0 = i0; f->i1 = i1; f->i2 = i2; f->normal = n; f->dist = d;
    return true;
}

static bool gjk_epa_collide(const gjk_shape* a, const gjk_shape* b,
                            rmj_vec3* out_pt, rmj_vec3* out_n, rmj_f32* out_pen) {
    gjk_vert s[4];
    int sn = 1;
    rmj_vec3 dir = rmj_v3_sub(a->pos, b->pos);
    if (rmj_v3_len_sq(dir) < 1e-8f) dir = rmj_v3(1.0f, 0.0f, 0.0f);
    s[0] = gjk_support(a, b, dir);
    dir = rmj_v3_neg(s[0].v);

    bool hit = false;
    for (int it = 0; it < 32; ++it) {
        if (rmj_v3_len_sq(dir) < 1e-10f) { hit = true; break; }
        gjk_vert p = gjk_support(a, b, dir);
        if (rmj_v3_dot(p.v, dir) < -1e-6f) return false;
        s[sn++] = p;
        if (gjk_simplex_update(s, &sn, &dir)) { hit = true; break; }
    }
    if (!hit) return false;

    /* Expand simplex into tetrahedron if < 4 verts */
    static const rmj_vec3 pad_dirs[6] = {
        { 1, 0, 0 }, { -1, 0, 0 }, { 0, 1, 0 }, { 0, -1, 0 }, { 0, 0, 1 }, { 0, 0, -1 }
    };
    for (int di = 0; sn < 4 && di < 6; ++di) {
        gjk_vert p = gjk_support(a, b, pad_dirs[di]);
        bool dup = false;
        for (int k = 0; k < sn; ++k) {
            if (rmj_v3_len_sq(rmj_v3_sub(p.v, s[k].v)) < 1e-8f) { dup = true; break; }
        }
        if (!dup) s[sn++] = p;
    }
    if (sn < 4) return false;

    /* EPA expanding polytope */
    gjk_vert verts[68];
    epa_face faces[128];
    int vcnt = 4;
    int fcnt = 0;
    for (int i = 0; i < 4; ++i) verts[i] = s[i];
    static const int tet_f[4][3] = { {0,1,2}, {0,3,1}, {0,2,3}, {1,3,2} };
    for (int i = 0; i < 4; ++i) {
        if (epa_make_face(verts, tet_f[i][0], tet_f[i][1], tet_f[i][2], &faces[fcnt])) fcnt++;
    }
    if (fcnt < 4) return false;

    int best_f = 0;
    for (int it = 0; it < 28; ++it) {
        rmj_f32 min_d = FLT_MAX;
        best_f = 0;
        for (int i = 0; i < fcnt; ++i) {
            if (faces[i].dist < min_d) { min_d = faces[i].dist; best_f = i; }
        }
        epa_face bf = faces[best_f];
        gjk_vert sup = gjk_support(a, b, bf.normal);
        rmj_f32 sd = rmj_v3_dot(sup.v, bf.normal);
        if (sd - bf.dist < 1e-4f || vcnt >= 67) {
            /* Minkowski normal points from origin toward face (A-B separation axis): B->A is -bf.normal */
            *out_n = rmj_v3_neg(bf.normal);
            *out_pen = bf.dist;
            /* Barycentric witness on closest face */
            rmj_vec3 cp_pt = rmj_v3_scale(bf.normal, bf.dist);
            rmj_vec3 v0 = verts[bf.i0].v, v1 = verts[bf.i1].v, v2 = verts[bf.i2].v;
            rmj_vec3 e0 = rmj_v3_sub(v1, v0), e1 = rmj_v3_sub(v2, v0), e2 = rmj_v3_sub(cp_pt, v0);
            rmj_f32 d00 = rmj_v3_dot(e0, e0), d01 = rmj_v3_dot(e0, e1), d11 = rmj_v3_dot(e1, e1);
            rmj_f32 d20 = rmj_v3_dot(e2, e0), d21 = rmj_v3_dot(e2, e1);
            rmj_f32 den = d00 * d11 - d01 * d01;
            rmj_f32 bv = (absf_safe(den) > 1e-12f) ? ((d11 * d20 - d01 * d21) / den) : 0.0f;
            rmj_f32 bw = (absf_safe(den) > 1e-12f) ? ((d00 * d21 - d01 * d20) / den) : 0.0f;
            rmj_f32 bu = 1.0f - bv - bw;
            if (bu < 0.0f) bu = 0.0f;
            if (bv < 0.0f) bv = 0.0f;
            if (bw < 0.0f) bw = 0.0f;
            rmj_f32 bsum = bu + bv + bw;
            if (bsum > 1e-8f) {
                bu /= bsum; bv /= bsum; bw /= bsum;
            } else {
                bu = 1.0f; bv = 0.0f; bw = 0.0f;
            }
            rmj_vec3 wa = rmj_v3_add(rmj_v3_scale(verts[bf.i0].sa, bu),
                                     rmj_v3_add(rmj_v3_scale(verts[bf.i1].sa, bv), rmj_v3_scale(verts[bf.i2].sa, bw)));
            rmj_vec3 wb = rmj_v3_add(rmj_v3_scale(verts[bf.i0].sb, bu),
                                     rmj_v3_add(rmj_v3_scale(verts[bf.i1].sb, bv), rmj_v3_scale(verts[bf.i2].sb, bw)));
            *out_pt = rmj_v3_scale(rmj_v3_add(wa, wb), 0.5f);
            return *out_pen > 0.0f;
        }

        int new_vi = vcnt++;
        verts[new_vi] = sup;

        /* Remove visible faces & collect unique directed horizon edges */
        typedef struct epa_edge { int a, b; } epa_edge;
        epa_edge edges[192];
        int ecnt = 0;
        int keep = 0;
        for (int i = 0; i < fcnt; ++i) {
            rmj_f32 vis = rmj_v3_dot(faces[i].normal, rmj_v3_sub(sup.v, verts[faces[i].i0].v));
            if (vis > 1e-6f) {
                int fe[3][2] = {
                    { faces[i].i0, faces[i].i1 },
                    { faces[i].i1, faces[i].i2 },
                    { faces[i].i2, faces[i].i0 }
                };
                for (int k = 0; k < 3; ++k) {
                    bool cancelled = false;
                    for (int ei = 0; ei < ecnt; ++ei) {
                        if (edges[ei].a == fe[k][1] && edges[ei].b == fe[k][0]) {
                            edges[ei] = edges[--ecnt];
                            cancelled = true;
                            break;
                        }
                    }
                    if (!cancelled) {
                        if (ecnt >= 192) return false;
                        edges[ecnt].a = fe[k][0]; edges[ecnt].b = fe[k][1]; ecnt++;
                    }
                }
            } else {
                faces[keep++] = faces[i];
            }
        }
        fcnt = keep;
        for (int ei = 0; ei < ecnt; ++ei) {
            if (fcnt >= 128) return false;
            if (epa_make_face(verts, edges[ei].a, edges[ei].b, new_vi, &faces[fcnt])) fcnt++;
        }
        if (fcnt == 0) return false;
    }

    epa_face bf = faces[best_f];
    *out_n = rmj_v3_neg(bf.normal);
    *out_pen = bf.dist;
    *out_pt = rmj_v3_scale(rmj_v3_add(verts[bf.i0].sa, verts[bf.i0].sb), 0.5f);
    return *out_pen > 0.0f;
}

static bool convex_vs_plane_manifold(const rmj_phys_shape_owned* cv, rmj_vec3 pos, rmj_quat rot,
                                     rmj_vec3 pl_n, rmj_f32 pl_d, rmj_phys_manifold* out_m) {
    rmj_vec3 pts[16]; rmj_f32 pens[16]; rmj_u32 fids[16];
    rmj_u32 hits = 0U;
    for (rmj_u32 i = 0U; i < cv->convex_count; ++i) {
        rmj_vec3 wp = rmj_v3_add(pos, rmj_quat_rotate_v3(rot, cv->convex_pts[i]));
        rmj_f32 d = rmj_v3_dot(wp, pl_n) - pl_d;
        if (d < 0.0f) {
            rmj_f32 p = -d;
            rmj_vec3 proj = rmj_v3_sub(wp, rmj_v3_scale(pl_n, d));
            if (hits < 16U) {
                pts[hits] = proj; pens[hits] = p; fids[hits] = 0x500U + i; hits++;
            } else {
                rmj_u32 worst = 0U;
                for (rmj_u32 k = 1U; k < 16U; ++k) if (pens[k] < pens[worst]) worst = k;
                if (p > pens[worst]) { pts[worst] = proj; pens[worst] = p; fids[worst] = 0x500U + i; }
            }
        }
    }
    if (hits == 0U) return false;
    for (rmj_u32 i = 0U; i < hits; ++i) {
        for (rmj_u32 j = i + 1U; j < hits; ++j) {
            if (pens[j] > pens[i]) {
                rmj_f32 tp = pens[i]; pens[i] = pens[j]; pens[j] = tp;
                rmj_vec3 tv = pts[i]; pts[i] = pts[j]; pts[j] = tv;
                rmj_u32 tf = fids[i]; fids[i] = fids[j]; fids[j] = tf;
            }
        }
    }
    rmj_u32 take = hits > RMJ_PHYS_MAX_MANIFOLD_PTS ? RMJ_PHYS_MAX_MANIFOLD_PTS : hits;
    out_m->count = take;
    out_m->normal = pl_n;
    for (rmj_u32 i = 0U; i < take; ++i) {
        out_m->points[i] = pts[i];
        out_m->penetrations[i] = pens[i];
        out_m->feature_ids[i] = fids[i];
    }
    return true;
}

static bool convex_vs_hf(const rmj_phys_shape_owned* cv, rmj_vec3 cpos, rmj_quat crot,
                         const rmj_phys_shape_owned* hf, rmj_vec3 hf_pos, rmj_quat hf_rot,
                         rmj_phys_manifold* out_m) {
    rmj_f32 best_pen = 0.0f;
    rmj_vec3 avg_n = rmj_v3(0.0f, 0.0f, 0.0f);
    rmj_vec3 avg_pt = rmj_v3(0.0f, 0.0f, 0.0f);
    rmj_u32 hits = 0U;
    for (rmj_u32 i = 0U; i < cv->convex_count; ++i) {
        rmj_vec3 wp = rmj_v3_add(cpos, rmj_quat_rotate_v3(crot, cv->convex_pts[i]));
        rmj_vec3 sp, hn;
        if (!sample_hf_owned_rot(hf, hf_pos, hf_rot, wp, &sp, &hn)) continue;
        rmj_f32 d = rmj_v3_dot(rmj_v3_sub(wp, sp), hn);
        if (d < 0.0f) {
            rmj_f32 p = -d;
            if (p > best_pen) best_pen = p;
            avg_pt = rmj_v3_add(avg_pt, sp);
            avg_n = rmj_v3_add(avg_n, hn);
            hits++;
        }
    }
    if (hits == 0U) return false;
    manifold_set_single(out_m, rmj_v3_scale(avg_pt, 1.0f / (rmj_f32)hits),
                        rmj_v3_norm_fallback(avg_n, rmj_v3(0.0f, 1.0f, 0.0f)), best_pen, 0x580U);
    return true;
}

typedef struct convex_tri_ctx {
    const rmj_phys_shape_owned* tm;
    rmj_vec3 tm_pos;
    rmj_quat tm_rot;
    rmj_aabb ca;
    gjk_shape sa;
    rmj_f32 best_pen;
    rmj_vec3 best_n;
    rmj_vec3 best_pt;
} convex_tri_ctx;

static void convex_tri_visit(rmj_u32 tri_idx, void* vctx) {
    convex_tri_ctx* c = (convex_tri_ctx*)vctx;
    rmj_u32 i = tri_idx * 3U;
    rmj_vec3 v0 = rmj_v3_add(c->tm_pos, rmj_quat_rotate_v3(c->tm_rot, c->tm->tri_verts[c->tm->tri_indices[i]]));
    rmj_vec3 v1 = rmj_v3_add(c->tm_pos, rmj_quat_rotate_v3(c->tm_rot, c->tm->tri_verts[c->tm->tri_indices[i + 1U]]));
    rmj_vec3 v2 = rmj_v3_add(c->tm_pos, rmj_quat_rotate_v3(c->tm_rot, c->tm->tri_verts[c->tm->tri_indices[i + 2U]]));
    rmj_aabb ta = { rmj_v3_min(rmj_v3_min(v0, v1), v2), rmj_v3_max(rmj_v3_max(v0, v1), v2) };
    if (!rmj_aabb_intersects(c->ca, ta)) return;
    gjk_shape sb = { NULL, rmj_v3_scale(rmj_v3_add(rmj_v3_add(v0, v1), v2), 1.0f / 3.0f), rmj_quat_id(), { v0, v1, v2 } };
    rmj_vec3 tp, tn; rmj_f32 tpen = 0.0f;
    if (gjk_epa_collide(&c->sa, &sb, &tp, &tn, &tpen) && tpen > c->best_pen) {
        c->best_pen = tpen; c->best_pt = tp; c->best_n = tn;
    }
}

static bool convex_vs_trimesh(const rmj_phys_shape_owned* cv, rmj_vec3 cpos, rmj_quat crot,
                              const rmj_phys_shape_owned* tm, rmj_vec3 tm_pos, rmj_quat tm_rot,
                              rmj_vec3* pt, rmj_vec3* n, rmj_f32* pen) {
    rmj_aabb ca = rmj_aabb_transform(cv->local_bounds, rmj_mat4_from_trs(cpos, crot, rmj_v3(1, 1, 1)));
    gjk_shape sa = { cv, cpos, crot, { { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f } } };
    convex_tri_ctx ctx = { tm, tm_pos, tm_rot, ca, sa, 0.0f, rmj_v3(0.0f, 1.0f, 0.0f), cpos };
    if (tm->tri_bvh.node_count > 0U) {
        rmj_aabb lb = world_aabb_to_local(ca, tm_pos, tm_rot);
        rmj_tri_bvh_query_aabb(&tm->tri_bvh, lb, convex_tri_visit, &ctx);
    } else {
        for (rmj_u32 i = 0U; i < tm->tri_index_count / 3U; ++i) convex_tri_visit(i, &ctx);
    }
    if (ctx.best_pen <= 0.0f) return false;
    *pt = ctx.best_pt; *n = ctx.best_n; *pen = ctx.best_pen;
    return true;
}

/* ---- Ordered Leaf-Pair Dispatcher (la->type <= lb->type) ---- */

static bool collide_leaf_ordered_manifold(
    const rmj_phys_shape_owned* la, rmj_vec3 pa, rmj_quat qa,
    const rmj_phys_shape_owned* lb, rmj_vec3 pb, rmj_quat qb,
    rmj_phys_manifold* out_m
) {
    rmj_vec3 pt, n;
    rmj_f32 pen = 0.0f;

    if (la->type == RMJ_PHYS_SHAPE_SPHERE) {
        if (lb->type == RMJ_PHYS_SHAPE_SPHERE) {
            if (!sphere_vs_sphere(pa, la->radius, pb, lb->radius, &pt, &n, &pen)) return false;
            manifold_set_single(out_m, pt, n, pen, 0U); return true;
        }
        if (lb->type == RMJ_PHYS_SHAPE_BOX) {
            if (!sphere_vs_obb(pa, la->radius, pb, qb, lb->half_extents, &pt, &n, &pen)) return false;
            manifold_set_single(out_m, pt, n, pen, 0U); return true;
        }
        if (lb->type == RMJ_PHYS_SHAPE_CAPSULE) {
            rmj_vec3 p0, p1;
            capsule_endpoints(pb, qb, lb->half_height, &p0, &p1);
            rmj_vec3 seg = rmj_v3_sub(p1, p0);
            rmj_f32 slen_sq = rmj_v3_len_sq(seg);
            rmj_f32 t = (slen_sq > 1e-8f) ? clampf(rmj_v3_dot(rmj_v3_sub(pa, p0), seg) / slen_sq, 0.0f, 1.0f) : 0.0f;
            if (!sphere_vs_sphere(pa, la->radius, rmj_v3_add(p0, rmj_v3_scale(seg, t)), lb->radius, &pt, &n, &pen)) return false;
            manifold_set_single(out_m, pt, n, pen, 0U); return true;
        }
        if (lb->type == RMJ_PHYS_SHAPE_PLANE) {
            rmj_vec3 wn = rmj_quat_rotate_v3(qb, lb->plane_normal);
            rmj_f32 wd = lb->plane_distance + rmj_v3_dot(wn, pb);
            if (!sphere_vs_plane(pa, la->radius, wn, wd, &pt, &n, &pen)) return false;
            manifold_set_single(out_m, pt, n, pen, 0U); return true;
        }
        if (lb->type == RMJ_PHYS_SHAPE_HEIGHTFIELD) {
            if (!sphere_vs_hf(pa, la->radius, lb, pb, qb, &pt, &n, &pen)) return false;
            manifold_set_single(out_m, pt, n, pen, 0U); return true;
        }
        if (lb->type == RMJ_PHYS_SHAPE_TRI_MESH) {
            if (!sphere_vs_trimesh(pa, la->radius, lb, pb, qb, &pt, &n, &pen)) return false;
            manifold_set_single(out_m, pt, n, pen, 0U); return true;
        }
        if (lb->type == RMJ_PHYS_SHAPE_CONVEX_HULL) {
            gjk_shape sa = { la, pa, qa, { { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f } } };
            gjk_shape sb = { lb, pb, qb, { { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f } } };
            if (!gjk_epa_collide(&sa, &sb, &pt, &n, &pen)) return false;
            manifold_set_single(out_m, pt, n, pen, 0U); return true;
        }
    }

    if (la->type == RMJ_PHYS_SHAPE_BOX) {
        if (lb->type == RMJ_PHYS_SHAPE_BOX) {
            return box_vs_box_manifold(pa, qa, la->half_extents, pb, qb, lb->half_extents, out_m);
        }
        if (lb->type == RMJ_PHYS_SHAPE_CAPSULE) {
            if (!capsule_vs_obb(pb, qb, lb->radius, lb->half_height, pa, qa, la->half_extents, &pt, &n, &pen)) return false;
            manifold_set_single(out_m, pt, rmj_v3_neg(n), pen, 0U); return true;
        }
        if (lb->type == RMJ_PHYS_SHAPE_PLANE) {
            rmj_vec3 wn = rmj_quat_rotate_v3(qb, lb->plane_normal);
            rmj_f32 wd = lb->plane_distance + rmj_v3_dot(wn, pb);
            return box_vs_plane_manifold(pa, qa, la->half_extents, wn, wd, out_m);
        }
        if (lb->type == RMJ_PHYS_SHAPE_HEIGHTFIELD) {
            return box_vs_hf_manifold(pa, qa, la->half_extents, lb, pb, qb, out_m);
        }
        if (lb->type == RMJ_PHYS_SHAPE_TRI_MESH) {
            if (!box_vs_trimesh(pa, qa, la->half_extents, lb, pb, qb, &pt, &n, &pen)) return false;
            manifold_set_single(out_m, pt, n, pen, 0U); return true;
        }
        if (lb->type == RMJ_PHYS_SHAPE_CONVEX_HULL) {
            gjk_shape sa = { la, pa, qa, { { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f } } };
            gjk_shape sb = { lb, pb, qb, { { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f } } };
            if (!gjk_epa_collide(&sa, &sb, &pt, &n, &pen)) return false;
            manifold_set_single(out_m, pt, n, pen, 0U); return true;
        }
    }

    if (la->type == RMJ_PHYS_SHAPE_CAPSULE) {
        rmj_vec3 a0, a1;
        capsule_endpoints(pa, qa, la->half_height, &a0, &a1);
        if (lb->type == RMJ_PHYS_SHAPE_CAPSULE) {
            rmj_vec3 b0, b1, c1, c2;
            capsule_endpoints(pb, qb, lb->half_height, &b0, &b1);
            closest_pts_segments(a0, a1, b0, b1, &c1, &c2);
            if (!sphere_vs_sphere(c1, la->radius, c2, lb->radius, &pt, &n, &pen)) return false;
            manifold_set_single(out_m, pt, n, pen, 0U); return true;
        }
        if (lb->type == RMJ_PHYS_SHAPE_PLANE) {
            rmj_vec3 wn = rmj_quat_rotate_v3(qb, lb->plane_normal);
            rmj_f32 wd = lb->plane_distance + rmj_v3_dot(wn, pb);
            out_m->count = 0U; out_m->normal = wn;
            rmj_vec3 ends[2] = { a0, a1 };
            for (int e = 0; e < 2; ++e) {
                rmj_f32 d = rmj_v3_dot(ends[e], wn) - wd;
                if (d < la->radius) {
                    out_m->points[out_m->count] = rmj_v3_sub(ends[e], rmj_v3_scale(wn, d));
                    out_m->penetrations[out_m->count] = la->radius - d;
                    out_m->feature_ids[out_m->count] = (rmj_u32)e;
                    out_m->count++;
                }
            }
            return out_m->count > 0U;
        }
        if (lb->type == RMJ_PHYS_SHAPE_HEIGHTFIELD) {
            bool hit = false;
            rmj_f32 best_pen = 0.0f;
            rmj_vec3 best_n = rmj_v3(0.0f, 1.0f, 0.0f);
            rmj_vec3 best_pt = pa;
            for (int s = 0; s <= 2; ++s) {
                rmj_vec3 cp = rmj_v3_lerp(a0, a1, (rmj_f32)s * 0.5f);
                rmj_vec3 sp, sn; rmj_f32 spen = 0.0f;
                if (sphere_vs_hf(cp, la->radius, lb, pb, qb, &sp, &sn, &spen) && spen > best_pen) {
                    hit = true; best_pen = spen; best_n = sn; best_pt = sp;
                }
            }
            if (!hit) return false;
            manifold_set_single(out_m, best_pt, best_n, best_pen, 0U); return true;
        }
        if (lb->type == RMJ_PHYS_SHAPE_TRI_MESH) {
            if (!capsule_vs_trimesh(pa, qa, la->radius, la->half_height, lb, pb, qb, &pt, &n, &pen)) return false;
            manifold_set_single(out_m, pt, n, pen, 0U); return true;
        }
        if (lb->type == RMJ_PHYS_SHAPE_CONVEX_HULL) {
            gjk_shape sa = { la, pa, qa, { { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f } } };
            gjk_shape sb = { lb, pb, qb, { { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f } } };
            if (!gjk_epa_collide(&sa, &sb, &pt, &n, &pen)) return false;
            manifold_set_single(out_m, pt, n, pen, 0U); return true;
        }
    }

    if (la->type == RMJ_PHYS_SHAPE_PLANE && lb->type == RMJ_PHYS_SHAPE_CONVEX_HULL) {
        rmj_vec3 wn = rmj_quat_rotate_v3(qa, la->plane_normal);
        rmj_f32 wd = la->plane_distance + rmj_v3_dot(wn, pa);
        if (!convex_vs_plane_manifold(lb, pb, qb, wn, wd, out_m)) return false;
        manifold_flip(out_m);
        return true;
    }

    if (la->type == RMJ_PHYS_SHAPE_HEIGHTFIELD && lb->type == RMJ_PHYS_SHAPE_CONVEX_HULL) {
        if (!convex_vs_hf(lb, pb, qb, la, pa, qa, out_m)) return false;
        manifold_flip(out_m);
        return true;
    }

    if (la->type == RMJ_PHYS_SHAPE_CONVEX_HULL && lb->type == RMJ_PHYS_SHAPE_TRI_MESH) {
        if (!convex_vs_trimesh(la, pa, qa, lb, pb, qb, &pt, &n, &pen)) return false;
        manifold_set_single(out_m, pt, n, pen, 0U);
        return true;
    }

    if (la->type == RMJ_PHYS_SHAPE_CONVEX_HULL && lb->type == RMJ_PHYS_SHAPE_CONVEX_HULL) {
        gjk_shape sa = { la, pa, qa, { { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f } } };
        gjk_shape sb = { lb, pb, qb, { { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f } } };
        if (!gjk_epa_collide(&sa, &sb, &pt, &n, &pen)) return false;
        manifold_set_single(out_m, pt, n, pen, 0U);
        return true;
    }

    return false;
}

bool rmj_phys_collide_bodies_manifold(const rmj_phys_body* a, const rmj_phys_body* b,
                                      rmj_phys_manifold* out_manifold) {
    memset(out_manifold, 0, sizeof(*out_manifold));
    rmj_f32 best_pen = 0.0f;
    bool hit = false;

    for (rmj_u32 i = 0U; i < a->leaf_count; ++i) {
        rmj_vec3 pa; rmj_quat qa;
        rmj_phys_leaf_world_pose(a, &a->leaves[i], &pa, &qa);
        for (rmj_u32 j = 0U; j < b->leaf_count; ++j) {
            rmj_vec3 pb; rmj_quat qb;
            rmj_phys_leaf_world_pose(b, &b->leaves[j], &pb, &qb);
            rmj_phys_manifold lm;
            memset(&lm, 0, sizeof(lm));
            bool ok = false;
            if (a->leaves[i].type <= b->leaves[j].type) {
                ok = collide_leaf_ordered_manifold(&a->leaves[i], pa, qa, &b->leaves[j], pb, qb, &lm);
            } else {
                ok = collide_leaf_ordered_manifold(&b->leaves[j], pb, qb, &a->leaves[i], pa, qa, &lm);
                if (ok) manifold_flip(&lm);
            }
            if (!ok || lm.count == 0U) continue;
            rmj_f32 lp = 0.0f;
            rmj_u32 leaf_tag = ((i & 0xFU) << 16U) | ((j & 0xFU) << 12U);
            for (rmj_u32 k = 0U; k < lm.count; ++k) {
                if (lm.penetrations[k] > lp) lp = lm.penetrations[k];
                lm.feature_ids[k] |= leaf_tag;
            }
            if (lp > best_pen) {
                best_pen = lp;
                *out_manifold = lm;
                hit = true;
            }
        }
    }
    return hit;
}

bool rmj_phys_collide_bodies(const rmj_phys_body* a, const rmj_phys_body* b,
                             rmj_vec3* out_point, rmj_vec3* out_normal,
                             rmj_f32* out_penetration) {
    rmj_phys_manifold m;
    if (!rmj_phys_collide_bodies_manifold(a, b, &m) || m.count == 0U) return false;
    rmj_u32 best = 0U;
    for (rmj_u32 i = 1U; i < m.count; ++i) {
        if (m.penetrations[i] > m.penetrations[best]) best = i;
    }
    *out_point = m.points[best];
    *out_normal = m.normal;
    *out_penetration = m.penetrations[best];
    return true;
}

/* ---- Raycasts (Including Exact 2D DDA Grid-Cell Triangle Raycast for Heightfield) ---- */

static bool raycast_obb_local(rmj_vec3 ro, rmj_vec3 rd, rmj_vec3 bmin, rmj_vec3 bmax,
                              rmj_f32 max_t, rmj_f32* out_t, rmj_vec3* out_ln) {
    rmj_f32 tmin = 0.0f, tmax = max_t;
    rmj_vec3 hit_n = rmj_v3(0.0f, 1.0f, 0.0f);
    bool hit_slab = false;
    const rmj_f32 o[3] = { ro.x, ro.y, ro.z };
    const rmj_f32 d[3] = { rd.x, rd.y, rd.z };
    const rmj_f32 mn[3] = { bmin.x, bmin.y, bmin.z };
    const rmj_f32 mx[3] = { bmax.x, bmax.y, bmax.z };

    for (int i = 0; i < 3; ++i) {
        if (absf_safe(d[i]) < 1e-7f) {
            if (o[i] < mn[i] || o[i] > mx[i]) return false;
        } else {
            rmj_f32 inv = 1.0f / d[i];
            rmj_f32 t1 = (mn[i] - o[i]) * inv;
            rmj_f32 t2 = (mx[i] - o[i]) * inv;
            rmj_f32 s = -1.0f;
            if (t1 > t2) { rmj_f32 tmp = t1; t1 = t2; t2 = tmp; s = 1.0f; }
            if (t1 > tmin) {
                tmin = t1;
                hit_n = rmj_v3(i == 0 ? s : 0.0f, i == 1 ? s : 0.0f, i == 2 ? s : 0.0f);
                hit_slab = true;
            }
            if (t2 < tmax) tmax = t2;
            if (tmin > tmax) return false;
        }
    }
    if (tmin < 0.0f || tmin > max_t) return false;
    if (!hit_slab) {
        hit_n = rmj_v3_norm_fallback(rmj_v3_neg(rd), rmj_v3(0.0f, 1.0f, 0.0f));
    }
    *out_t = tmin;
    *out_ln = hit_n;
    return true;
}

static bool raycast_hf_dda_local(const rmj_phys_shape_owned* hf, rmj_vec3 ro, rmj_vec3 rd,
                                 rmj_f32 max_t, rmj_f32* out_t, rmj_vec3* out_ln) {
    rmj_f32 t_enter = 0.0f;
    rmj_vec3 dummy_n;
    rmj_aabb b = hf->local_bounds;
    rmj_f32 tmin = 0.0f, tmax = max_t;
    const rmj_f32 o[3] = { ro.x, ro.y, ro.z };
    const rmj_f32 d[3] = { rd.x, rd.y, rd.z };
    const rmj_f32 mn[3] = { b.min.x, b.min.y, b.min.z };
    const rmj_f32 mx[3] = { b.max.x, b.max.y, b.max.z };
    for (int i = 0; i < 3; ++i) {
        if (absf_safe(d[i]) < 1e-8f) {
            if (o[i] < mn[i] || o[i] > mx[i]) return false;
        } else {
            rmj_f32 inv = 1.0f / d[i];
            rmj_f32 t1 = (mn[i] - o[i]) * inv;
            rmj_f32 t2 = (mx[i] - o[i]) * inv;
            if (t1 > t2) { rmj_f32 tmp = t1; t1 = t2; t2 = tmp; }
            if (t1 > tmin) tmin = t1;
            if (t2 < tmax) tmax = t2;
            if (tmin > tmax) return false;
        }
    }
    t_enter = tmin;
    (void)dummy_n;

    rmj_f32 cx = hf->hf_cell_x, cz = hf->hf_cell_z, sc = hf->hf_scale;
    rmj_u32 max_ix = hf->hf_width - 2U;
    rmj_u32 max_iz = hf->hf_depth - 2U;
    rmj_vec3 p_start = rmj_ray_at((rmj_ray){ ro, rd }, t_enter);
    rmj_i32 ix = (rmj_i32)floorf(p_start.x / cx);
    rmj_i32 iz = (rmj_i32)floorf(p_start.z / cz);
    if (ix < 0) ix = 0;
    if ((rmj_u32)ix > max_ix) ix = (rmj_i32)max_ix;
    if (iz < 0) iz = 0;
    if ((rmj_u32)iz > max_iz) iz = (rmj_i32)max_iz;

    rmj_i32 step_x = (rd.x > 1e-8f) ? 1 : ((rd.x < -1e-8f) ? -1 : 0);
    rmj_i32 step_z = (rd.z > 1e-8f) ? 1 : ((rd.z < -1e-8f) ? -1 : 0);
    rmj_f32 t_delta_x = (step_x != 0) ? absf_safe(cx / rd.x) : FLT_MAX;
    rmj_f32 t_delta_z = (step_z != 0) ? absf_safe(cz / rd.z) : FLT_MAX;
    rmj_f32 t_max_x = (step_x > 0) ? (((rmj_f32)(ix + 1) * cx - ro.x) / rd.x)
                    : ((step_x < 0) ? (((rmj_f32)ix * cx - ro.x) / rd.x) : FLT_MAX);
    rmj_f32 t_max_z = (step_z > 0) ? (((rmj_f32)(iz + 1) * cz - ro.z) / rd.z)
                    : ((step_z < 0) ? (((rmj_f32)iz * cz - ro.z) / rd.z) : FLT_MAX);

    rmj_ray r = { ro, rd };
    rmj_u32 w = hf->hf_width;
    rmj_u32 max_steps = hf->hf_width + hf->hf_depth + 4U;
    rmj_f32 best_t = max_t;
    bool hit = false;
    rmj_vec3 best_n = rmj_v3(0.0f, 1.0f, 0.0f);

    for (rmj_u32 s = 0U; s < max_steps; ++s) {
        if (ix < 0 || (rmj_u32)ix > max_ix || iz < 0 || (rmj_u32)iz > max_iz) break;
        rmj_f32 x0 = (rmj_f32)ix * cx, x1 = (rmj_f32)(ix + 1) * cx;
        rmj_f32 z0 = (rmj_f32)iz * cz, z1 = (rmj_f32)(iz + 1) * cz;
        rmj_f32 h00 = hf->hf_heights[(rmj_usize)iz * (rmj_usize)w + (rmj_usize)ix] * sc;
        rmj_f32 h10 = hf->hf_heights[(rmj_usize)iz * (rmj_usize)w + (rmj_usize)(ix + 1)] * sc;
        rmj_f32 h01 = hf->hf_heights[(rmj_usize)(iz + 1) * (rmj_usize)w + (rmj_usize)ix] * sc;
        rmj_f32 h11 = hf->hf_heights[(rmj_usize)(iz + 1) * (rmj_usize)w + (rmj_usize)(ix + 1)] * sc;

        rmj_vec3 v00 = rmj_v3(x0, h00, z0), v10 = rmj_v3(x1, h10, z0);
        rmj_vec3 v01 = rmj_v3(x0, h01, z1), v11 = rmj_v3(x1, h11, z1);
        rmj_f32 th = 0.0f, u = 0.0f, v = 0.0f;
        if (rmj_ray_intersect_triangle(r, v00, v01, v10, best_t, &th, &u, &v)) {
            hit = true; best_t = th;
            rmj_vec3 tn = rmj_v3_norm_fallback(rmj_v3_cross(rmj_v3_sub(v01, v00), rmj_v3_sub(v10, v00)), rmj_v3(0, 1, 0));
            best_n = (tn.y < 0.0f) ? rmj_v3_neg(tn) : tn;
        }
        if (rmj_ray_intersect_triangle(r, v11, v10, v01, best_t, &th, &u, &v)) {
            hit = true; best_t = th;
            rmj_vec3 tn = rmj_v3_norm_fallback(rmj_v3_cross(rmj_v3_sub(v10, v11), rmj_v3_sub(v01, v11)), rmj_v3(0, 1, 0));
            best_n = (tn.y < 0.0f) ? rmj_v3_neg(tn) : tn;
        }
        if (hit) break; /* First cell hit is guaranteed closest due to DDA order */

        rmj_f32 next_t = t_max_x < t_max_z ? t_max_x : t_max_z;
        if (next_t > tmax || next_t == FLT_MAX) break;
        if (t_max_x <= t_max_z) { ix += step_x; t_max_x += t_delta_x; }
        else                    { iz += step_z; t_max_z += t_delta_z; }
    }
    if (!hit) return false;
    *out_t = best_t;
    *out_ln = best_n;
    return true;
}

typedef struct ray_tri_ctx {
    const rmj_phys_shape_owned* leaf;
    rmj_ray local_ray;
    bool hit;
    rmj_f32 best_t;
    rmj_vec3 best_ln;
} ray_tri_ctx;

static void ray_tri_visit_fn(rmj_u32 tri_idx, void* vctx) {
    ray_tri_ctx* c = (ray_tri_ctx*)vctx;
    rmj_u32 i = tri_idx * 3U;
    rmj_vec3 v0 = c->leaf->tri_verts[c->leaf->tri_indices[i]];
    rmj_vec3 v1 = c->leaf->tri_verts[c->leaf->tri_indices[i + 1U]];
    rmj_vec3 v2 = c->leaf->tri_verts[c->leaf->tri_indices[i + 2U]];
    rmj_f32 t = 0.0f, u = 0.0f, v = 0.0f;
    if (rmj_ray_intersect_triangle(c->local_ray, v0, v1, v2, c->best_t, &t, &u, &v)) {
        c->hit = true;
        c->best_t = t;
        rmj_vec3 tn = rmj_v3_norm_fallback(
            rmj_v3_cross(rmj_v3_sub(v1, v0), rmj_v3_sub(v2, v0)), rmj_v3(0.0f, 1.0f, 0.0f));
        c->best_ln = (rmj_v3_dot(c->local_ray.dir, tn) <= 0.0f) ? tn : rmj_v3_neg(tn);
    }
}

static bool raycast_leaf(const rmj_phys_body* b, const rmj_phys_shape_owned* leaf,
                         rmj_vec3 origin, rmj_vec3 dir, rmj_f32 max_dist,
                         rmj_f32* out_t, rmj_vec3* out_normal) {
    rmj_vec3 wp;
    rmj_quat wr;
    rmj_phys_leaf_world_pose(b, leaf, &wp, &wr);
    rmj_quat inv_r = rmj_quat_conj(wr);
    rmj_ray r = { origin, dir };

    switch (leaf->type) {
        case RMJ_PHYS_SHAPE_SPHERE: {
            rmj_f32 t = 0.0f;
            if (!rmj_ray_intersect_sphere(r, (rmj_sphere){ wp, leaf->radius }, max_dist, &t)) return false;
            rmj_vec3 hp = rmj_ray_at(r, t);
            *out_t = t;
            *out_normal = rmj_v3_norm_fallback(rmj_v3_sub(hp, wp), rmj_v3(0.0f, 1.0f, 0.0f));
            return true;
        }
        case RMJ_PHYS_SHAPE_BOX:
        case RMJ_PHYS_SHAPE_CONVEX_HULL: {
            rmj_vec3 lo = rmj_quat_rotate_v3(inv_r, rmj_v3_sub(origin, wp));
            rmj_vec3 ld = rmj_quat_rotate_v3(inv_r, dir);
            rmj_vec3 bmin = (leaf->type == RMJ_PHYS_SHAPE_BOX)
                ? rmj_v3_neg(leaf->half_extents) : leaf->local_bounds.min;
            rmj_vec3 bmax = (leaf->type == RMJ_PHYS_SHAPE_BOX)
                ? leaf->half_extents : leaf->local_bounds.max;
            rmj_f32 t = 0.0f; rmj_vec3 ln;
            if (!raycast_obb_local(lo, ld, bmin, bmax, max_dist, &t, &ln)) return false;
            *out_t = t; *out_normal = rmj_quat_rotate_v3(wr, ln);
            return true;
        }
        case RMJ_PHYS_SHAPE_CAPSULE: {
            rmj_vec3 lo = rmj_quat_rotate_v3(inv_r, rmj_v3_sub(origin, wp));
            rmj_vec3 ld = rmj_quat_rotate_v3(inv_r, dir);
            rmj_f32 rad = leaf->radius, hh = leaf->half_height;
            bool hit = false; rmj_f32 best_t = max_dist; rmj_vec3 best_ln = rmj_v3(0, 1, 0);

            rmj_f32 a = ld.x * ld.x + ld.z * ld.z;
            rmj_f32 bq = 2.0f * (lo.x * ld.x + lo.z * ld.z);
            rmj_f32 c = lo.x * lo.x + lo.z * lo.z - rad * rad;
            if (a > 1e-8f) {
                rmj_f32 disc = bq * bq - 4.0f * a * c;
                if (disc >= 0.0f) {
                    rmj_f32 t = (-bq - sqrtf(disc)) / (2.0f * a);
                    if (t >= 0.0f && t <= best_t) {
                        rmj_f32 hy = lo.y + ld.y * t;
                        if (hy >= -hh && hy <= hh) {
                            hit = true; best_t = t;
                            best_ln = rmj_v3_norm_fallback(rmj_v3(lo.x + ld.x * t, 0.0f, lo.z + ld.z * t), rmj_v3(1, 0, 0));
                        }
                    }
                }
            }
            rmj_ray lr = { lo, ld };
            for (int e = -1; e <= 1; e += 2) {
                rmj_vec3 sc = rmj_v3(0.0f, (rmj_f32)e * hh, 0.0f);
                rmj_f32 t = 0.0f;
                if (rmj_ray_intersect_sphere(lr, (rmj_sphere){ sc, rad }, best_t, &t)) {
                    hit = true; best_t = t;
                    best_ln = rmj_v3_norm_fallback(rmj_v3_sub(rmj_ray_at(lr, t), sc), rmj_v3(0, 1, 0));
                }
            }
            if (!hit) return false;
            *out_t = best_t; *out_normal = rmj_quat_rotate_v3(wr, best_ln);
            return true;
        }
        case RMJ_PHYS_SHAPE_PLANE: {
            rmj_vec3 wn = rmj_quat_rotate_v3(wr, leaf->plane_normal);
            rmj_f32 wd = leaf->plane_distance + rmj_v3_dot(wn, wp);
            rmj_f32 t = 0.0f;
            if (!rmj_ray_intersect_plane(r, (rmj_plane){ wn, -wd }, max_dist, &t)) return false;
            *out_t = t;
            *out_normal = (rmj_v3_dot(dir, wn) <= 0.0f) ? wn : rmj_v3_neg(wn);
            return true;
        }
        case RMJ_PHYS_SHAPE_HEIGHTFIELD: {
            rmj_vec3 lo = rmj_quat_rotate_v3(inv_r, rmj_v3_sub(origin, wp));
            rmj_vec3 ld = rmj_quat_rotate_v3(inv_r, dir);
            rmj_f32 t = 0.0f; rmj_vec3 ln;
            if (!raycast_hf_dda_local(leaf, lo, ld, max_dist, &t, &ln)) return false;
            *out_t = t; *out_normal = rmj_quat_rotate_v3(wr, ln);
            return true;
        }
        case RMJ_PHYS_SHAPE_TRI_MESH: {
            rmj_vec3 lo = rmj_quat_rotate_v3(inv_r, rmj_v3_sub(origin, wp));
            rmj_vec3 ld = rmj_quat_rotate_v3(inv_r, dir);
            ray_tri_ctx ctx = { leaf, { lo, ld }, false, max_dist, rmj_v3(0.0f, 1.0f, 0.0f) };
            if (leaf->tri_bvh.node_count > 0U) {
                rmj_tri_bvh_query_ray(&leaf->tri_bvh, ctx.local_ray, max_dist, ray_tri_visit_fn, &ctx);
            } else {
                for (rmj_u32 i = 0U; i < leaf->tri_index_count / 3U; ++i) ray_tri_visit_fn(i, &ctx);
            }
            if (!ctx.hit) return false;
            *out_t = ctx.best_t;
            *out_normal = rmj_quat_rotate_v3(wr, ctx.best_ln);
            return true;
        }
        case RMJ_PHYS_SHAPE_COMPOUND:
            break;
    }
    return false;
}

bool rmj_phys_raycast_body(const rmj_phys_body* b, rmj_vec3 origin, rmj_vec3 dir,
                           rmj_f32 max_dist, rmj_f32* out_t, rmj_vec3* out_normal) {
    if (!b->unbounded) {
        rmj_f32 bt = 0.0f;
        if (!rmj_ray_intersect_aabb((rmj_ray){ origin, dir }, b->world_aabb, max_dist, &bt)) return false;
    }
    bool hit = false; rmj_f32 best_t = max_dist; rmj_vec3 best_n = rmj_v3(0, 1, 0);
    for (rmj_u32 i = 0U; i < b->leaf_count; ++i) {
        rmj_f32 t = 0.0f; rmj_vec3 n;
        if (raycast_leaf(b, &b->leaves[i], origin, dir, best_t, &t, &n)) {
            hit = true; best_t = t; best_n = n;
        }
    }
    if (hit) {
        if (out_t) *out_t = best_t;
        if (out_normal) *out_normal = best_n;
    }
    return hit;
}

bool rmj_phys_overlap_body_sphere(const rmj_phys_body* b, rmj_vec3 center, rmj_f32 radius) {
    rmj_phys_shape_owned sp;
    memset(&sp, 0, sizeof(sp));
    sp.type = RMJ_PHYS_SHAPE_SPHERE;
    sp.radius = radius;
    sp.local_rot = rmj_quat_id();
    rmj_phys_body dummy;
    memset(&dummy, 0, sizeof(dummy));
    dummy.position = center;
    dummy.rotation = rmj_quat_id();
    dummy.leaves = &sp;
    dummy.leaf_count = 1U;
    rmj_vec3 pt, n; rmj_f32 pen = 0.0f;
    return rmj_phys_collide_bodies(&dummy, b, &pt, &n, &pen);
}
