#include "physics_internal.h"

#include <float.h>
#include <math.h>
#include <string.h>

static inline rmj_f32 clampf(rmj_f32 v, rmj_f32 lo, rmj_f32 hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static rmj_f32 absf_safe(rmj_f32 v) {
    return v < 0.0f ? -v : v;
}

static void get_box_axes(rmj_quat q, rmj_vec3 axes[3]) {
    axes[0] = rmj_quat_rotate_v3(q, rmj_v3(1.0f, 0.0f, 0.0f));
    axes[1] = rmj_quat_rotate_v3(q, rmj_v3(0.0f, 1.0f, 0.0f));
    axes[2] = rmj_quat_rotate_v3(q, rmj_v3(0.0f, 0.0f, 1.0f));
}

void rmj_phys_leaf_world_pose(const rmj_phys_body* b, const rmj_phys_shape_owned* leaf,
                              rmj_vec3* out_pos, rmj_quat* out_rot) {
    *out_pos = rmj_v3_add(b->position, rmj_quat_rotate_v3(b->rotation, leaf->local_pos));
    *out_rot = rmj_quat_norm(rmj_quat_mul(b->rotation, leaf->local_rot));
}

/* Bilinear triangle-split heightfield sampler (matches standard grid mesh winding). */
bool rmj_phys_sample_heightfield(
    const rmj_phys_heightfield_desc* hf,
    rmj_vec3 origin,
    rmj_f32 world_x,
    rmj_f32 world_z,
    rmj_f32* out_height,
    rmj_vec3* out_normal
) {
    if (!hf || !hf->heights || hf->width < 2U || hf->depth < 2U ||
        hf->cell_size_x <= 0.0f || hf->cell_size_z <= 0.0f) {
        return false;
    }
    rmj_f32 scale = (hf->height_scale == 0.0f) ? 1.0f : hf->height_scale;
    rmj_f32 lx = (world_x - origin.x) / hf->cell_size_x;
    rmj_f32 lz = (world_z - origin.z) / hf->cell_size_z;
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
    rmj_f32 h00 = hf->heights[iz * w + ix] * scale;
    rmj_f32 h10 = hf->heights[iz * w + (ix + 1U)] * scale;
    rmj_f32 h01 = hf->heights[(iz + 1U) * w + ix] * scale;
    rmj_f32 h11 = hf->heights[(iz + 1U) * w + (ix + 1U)] * scale;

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

static bool sample_hf_owned(const rmj_phys_shape_owned* hf, rmj_vec3 origin,
                            rmj_f32 wx, rmj_f32 wz, rmj_f32* out_h, rmj_vec3* out_n) {
    rmj_phys_heightfield_desc desc;
    desc.heights = hf->hf_heights;
    desc.width = hf->hf_width;
    desc.depth = hf->hf_depth;
    desc.cell_size_x = hf->hf_cell_x;
    desc.cell_size_z = hf->hf_cell_z;
    desc.height_scale = hf->hf_scale;
    return rmj_phys_sample_heightfield(&desc, origin, wx, wz, out_h, out_n);
}

static rmj_aabb compute_leaf_aabb(const rmj_phys_body* b, const rmj_phys_shape_owned* leaf, bool* out_unbounded) {
    rmj_vec3 wp;
    rmj_quat wr;
    rmj_phys_leaf_world_pose(b, leaf, &wp, &wr);

    switch (leaf->type) {
        case RMJ_PHYS_SHAPE_SPHERE: {
            rmj_vec3 ext = rmj_v3(leaf->radius, leaf->radius, leaf->radius);
            return rmj_aabb_from_center_extents(wp, ext);
        }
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
            rmj_aabb box = { rmj_v3_sub(rmj_v3_min(a, c), r), rmj_v3_add(rmj_v3_max(a, c), r) };
            return box;
        }
        case RMJ_PHYS_SHAPE_PLANE:
            *out_unbounded = true;
            return (rmj_aabb){ rmj_v3(-1e6f, -1e6f, -1e6f), rmj_v3(1e6f, 1e6f, 1e6f) };
        case RMJ_PHYS_SHAPE_HEIGHTFIELD: {
            rmj_aabb lb = leaf->local_bounds;
            return (rmj_aabb){ rmj_v3_add(wp, lb.min), rmj_v3_add(wp, lb.max) };
        }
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

/* Closest point on triangle ABC to point P (Ericson, Real-Time Collision Detection). */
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
        rmj_f32 v = d1 / (d1 - d3);
        return rmj_v3_add(a, rmj_v3_scale(ab, v));
    }

    rmj_vec3 cp = rmj_v3_sub(p, c);
    rmj_f32 d5 = rmj_v3_dot(ab, cp);
    rmj_f32 d6 = rmj_v3_dot(ac, cp);
    if (d6 >= 0.0f && d5 <= d6) return c;

    rmj_f32 vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
        rmj_f32 w = d2 / (d2 - d6);
        return rmj_v3_add(a, rmj_v3_scale(ac, w));
    }

    rmj_f32 va = d3 * d6 - d5 * d4;
    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
        rmj_f32 w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return rmj_v3_add(b, rmj_v3_scale(rmj_v3_sub(c, b), w));
    }

    rmj_f32 denom = 1.0f / (va + vb + vc);
    rmj_f32 v = vb * denom;
    rmj_f32 w = vc * denom;
    return rmj_v3_add(a, rmj_v3_add(rmj_v3_scale(ab, v), rmj_v3_scale(ac, w)));
}

/* Closest points between segments P1-Q1 and P2-Q2 (Ericson). */
static void closest_pts_segments(rmj_vec3 p1, rmj_vec3 q1, rmj_vec3 p2, rmj_vec3 q2,
                                 rmj_vec3* c1, rmj_vec3* c2) {
    rmj_vec3 d1 = rmj_v3_sub(q1, p1);
    rmj_vec3 d2 = rmj_v3_sub(q2, p2);
    rmj_vec3 r = rmj_v3_sub(p1, p2);
    rmj_f32 a = rmj_v3_dot(d1, d1);
    rmj_f32 e = rmj_v3_dot(d2, d2);
    rmj_f32 f = rmj_v3_dot(d2, r);
    rmj_f32 s = 0.0f, t = 0.0f;

    if (a <= 1e-6f && e <= 1e-6f) {
        *c1 = p1; *c2 = p2; return;
    }
    if (a <= 1e-6f) {
        t = clampf(f / e, 0.0f, 1.0f);
    } else {
        rmj_f32 c = rmj_v3_dot(d1, r);
        if (e <= 1e-6f) {
            s = clampf(-c / a, 0.0f, 1.0f);
        } else {
            rmj_f32 b = rmj_v3_dot(d1, d2);
            rmj_f32 denom = a * e - b * b;
            s = (denom != 0.0f) ? clampf((b * f - c * e) / denom, 0.0f, 1.0f) : 0.0f;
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

static rmj_vec3 closest_pt_on_obb(rmj_vec3 p, rmj_vec3 box_pos, rmj_quat box_rot, rmj_vec3 he) {
    rmj_vec3 local = rmj_quat_rotate_v3(rmj_quat_conj(box_rot), rmj_v3_sub(p, box_pos));
    rmj_vec3 cl = rmj_v3(clampf(local.x, -he.x, he.x),
                         clampf(local.y, -he.y, he.y),
                         clampf(local.z, -he.z, he.z));
    return rmj_v3_add(box_pos, rmj_quat_rotate_v3(box_rot, cl));
}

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
        /* Sphere center inside OBB: pick nearest face. */
        rmj_f32 dx = he.x - absf_safe(local.x);
        rmj_f32 dy = he.y - absf_safe(local.y);
        rmj_f32 dz = he.z - absf_safe(local.z);
        rmj_vec3 ln;
        rmj_f32 min_d = dx;
        ln = rmj_v3(local.x >= 0.0f ? 1.0f : -1.0f, 0.0f, 0.0f);
        if (dy < min_d) { min_d = dy; ln = rmj_v3(0.0f, local.y >= 0.0f ? 1.0f : -1.0f, 0.0f); }
        if (dz < min_d) { min_d = dz; ln = rmj_v3(0.0f, 0.0f, local.z >= 0.0f ? 1.0f : -1.0f); }
        *n = rmj_quat_rotate_v3(qb, ln);
        *pen = rs + min_d;
        *pt = rmj_v3_sub(ps, rmj_v3_scale(*n, min_d));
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

static bool sphere_vs_hf(rmj_vec3 ps, rmj_f32 rs, const rmj_phys_shape_owned* hf, rmj_vec3 hf_pos,
                         rmj_vec3* pt, rmj_vec3* n, rmj_f32* pen) {
    rmj_f32 best_pen = 0.0f;
    rmj_vec3 best_n = rmj_v3(0.0f, 1.0f, 0.0f);
    rmj_vec3 best_pt = ps;
    /* Sample center plus 4 ring points around sphere footprint for slope fidelity */
    rmj_f32 offs[5][2] = { { 0.0f, 0.0f }, { 0.5f, 0.0f }, { -0.5f, 0.0f }, { 0.0f, 0.5f }, { 0.0f, -0.5f } };
    for (int i = 0; i < 5; ++i) {
        rmj_f32 sx = ps.x + offs[i][0] * rs;
        rmj_f32 sz = ps.z + offs[i][1] * rs;
        rmj_f32 h = 0.0f;
        rmj_vec3 hn;
        if (!sample_hf_owned(hf, hf_pos, sx, sz, &h, &hn)) continue;
        rmj_vec3 sp = rmj_v3(sx, h, sz);
        rmj_f32 d = rmj_v3_dot(rmj_v3_sub(ps, sp), hn);
        if (d < rs) {
            rmj_f32 p = rs - d;
            if (p > best_pen) {
                best_pen = p;
                best_n = hn;
                best_pt = sp;
            }
        }
    }
    if (best_pen <= 0.0f) return false;
    *pt = best_pt;
    *n = best_n;
    *pen = best_pen;
    return true;
}

static bool sphere_vs_trimesh(rmj_vec3 ps, rmj_f32 rs, const rmj_phys_shape_owned* tm,
                              rmj_vec3 tm_pos, rmj_quat tm_rot,
                              rmj_vec3* pt, rmj_vec3* n, rmj_f32* pen) {
    rmj_f32 best_pen = 0.0f;
    rmj_vec3 best_n = rmj_v3(0.0f, 1.0f, 0.0f);
    rmj_vec3 best_pt = ps;
    for (rmj_u32 i = 0U; i + 2U < tm->tri_index_count; i += 3U) {
        rmj_vec3 v0 = rmj_v3_add(tm_pos, rmj_quat_rotate_v3(tm_rot, tm->tri_verts[tm->tri_indices[i]]));
        rmj_vec3 v1 = rmj_v3_add(tm_pos, rmj_quat_rotate_v3(tm_rot, tm->tri_verts[tm->tri_indices[i + 1U]]));
        rmj_vec3 v2 = rmj_v3_add(tm_pos, rmj_quat_rotate_v3(tm_rot, tm->tri_verts[tm->tri_indices[i + 2U]]));
        rmj_vec3 cp = closest_point_on_triangle(ps, v0, v1, v2);
        rmj_vec3 d = rmj_v3_sub(ps, cp);
        rmj_f32 dsq = rmj_v3_len_sq(d);
        if (dsq < rs * rs) {
            rmj_f32 dist = sqrtf(dsq);
            rmj_f32 p = rs - dist;
            if (p > best_pen) {
                rmj_vec3 tn = rmj_v3_norm_fallback(
                    rmj_v3_cross(rmj_v3_sub(v1, v0), rmj_v3_sub(v2, v0)), rmj_v3(0.0f, 1.0f, 0.0f));
                best_pen = p;
                best_n = (dist > 1e-6f) ? rmj_v3_scale(d, 1.0f / dist) : tn;
                best_pt = cp;
            }
        }
    }
    if (best_pen <= 0.0f) return false;
    *pt = best_pt; *n = best_n; *pen = best_pen;
    return true;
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

static bool box_vs_plane(rmj_vec3 pb, rmj_quat qb, rmj_vec3 he, rmj_vec3 pl_n, rmj_f32 pl_d,
                         rmj_vec3* pt, rmj_vec3* n, rmj_f32* pen) {
    rmj_vec3 corners[8];
    get_box_corners(pb, qb, he, corners);
    rmj_f32 max_pen = 0.0f;
    rmj_vec3 avg_pt = rmj_v3(0.0f, 0.0f, 0.0f);
    int hits = 0;
    for (int i = 0; i < 8; ++i) {
        rmj_f32 d = rmj_v3_dot(corners[i], pl_n) - pl_d;
        if (d < 0.0f) {
            rmj_f32 p = -d;
            if (p > max_pen) max_pen = p;
            avg_pt = rmj_v3_add(avg_pt, rmj_v3_sub(corners[i], rmj_v3_scale(pl_n, d)));
            hits++;
        }
    }
    if (hits == 0) return false;
    *n = pl_n;
    *pen = max_pen;
    *pt = rmj_v3_scale(avg_pt, 1.0f / (rmj_f32)hits);
    return true;
}

static bool box_vs_hf(rmj_vec3 pb, rmj_quat qb, rmj_vec3 he,
                      const rmj_phys_shape_owned* hf, rmj_vec3 hf_pos,
                      rmj_vec3* pt, rmj_vec3* n, rmj_f32* pen) {
    rmj_vec3 corners[8];
    get_box_corners(pb, qb, he, corners);
    rmj_f32 max_pen = 0.0f;
    rmj_vec3 avg_pt = rmj_v3(0.0f, 0.0f, 0.0f);
    rmj_vec3 avg_n = rmj_v3(0.0f, 0.0f, 0.0f);
    int hits = 0;
    for (int i = 0; i < 8; ++i) {
        rmj_f32 h = 0.0f;
        rmj_vec3 hn;
        if (!sample_hf_owned(hf, hf_pos, corners[i].x, corners[i].z, &h, &hn)) continue;
        rmj_vec3 sp = rmj_v3(corners[i].x, h, corners[i].z);
        rmj_f32 d = rmj_v3_dot(rmj_v3_sub(corners[i], sp), hn);
        if (d < 0.0f) {
            rmj_f32 p = -d;
            if (p > max_pen) max_pen = p;
            avg_pt = rmj_v3_add(avg_pt, sp);
            avg_n = rmj_v3_add(avg_n, hn);
            hits++;
        }
    }
    if (hits == 0) return false;
    *pen = max_pen;
    *pt = rmj_v3_scale(avg_pt, 1.0f / (rmj_f32)hits);
    *n = rmj_v3_norm_fallback(avg_n, rmj_v3(0.0f, 1.0f, 0.0f));
    return true;
}

static rmj_f32 obb_project_radius(const rmj_vec3 ax[3], rmj_vec3 he, rmj_vec3 axis) {
    return absf_safe(rmj_v3_dot(ax[0], axis)) * he.x +
           absf_safe(rmj_v3_dot(ax[1], axis)) * he.y +
           absf_safe(rmj_v3_dot(ax[2], axis)) * he.z;
}

static bool box_vs_box(rmj_vec3 pa, rmj_quat qa, rmj_vec3 ha,
                       rmj_vec3 pb, rmj_quat qb, rmj_vec3 hb,
                       rmj_vec3* pt, rmj_vec3* n, rmj_f32* pen) {
    rmj_vec3 aa[3], ab[3];
    get_box_axes(qa, aa);
    get_box_axes(qb, ab);
    rmj_vec3 d = rmj_v3_sub(pa, pb); /* points B -> A */

    rmj_f32 min_overlap = FLT_MAX;
    rmj_vec3 best_axis = rmj_v3(0.0f, 1.0f, 0.0f);

    rmj_vec3 axes[15];
    int count = 0;
    for (int i = 0; i < 3; ++i) axes[count++] = aa[i];
    for (int i = 0; i < 3; ++i) axes[count++] = ab[i];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            rmj_vec3 c = rmj_v3_cross(aa[i], ab[j]);
            if (rmj_v3_len_sq(c) > 1e-6f) {
                axes[count++] = rmj_v3_norm(c);
            }
        }
    }

    for (int i = 0; i < count; ++i) {
        rmj_vec3 ax = axes[i];
        rmj_f32 ra = obb_project_radius(aa, ha, ax);
        rmj_f32 rb = obb_project_radius(ab, hb, ax);
        rmj_f32 dist = absf_safe(rmj_v3_dot(d, ax));
        rmj_f32 overlap = (ra + rb) - dist;
        if (overlap <= 0.0f) return false;
        if (overlap < min_overlap) {
            min_overlap = overlap;
            best_axis = (rmj_v3_dot(d, ax) >= 0.0f) ? ax : rmj_v3_neg(ax);
        }
    }

    /* Contact point approximation: midpoint of deepest corner penetration */
    rmj_vec3 support_a = pa;
    support_a = rmj_v3_add(support_a, rmj_v3_scale(aa[0], rmj_v3_dot(aa[0], best_axis) < 0.0f ? ha.x : -ha.x));
    support_a = rmj_v3_add(support_a, rmj_v3_scale(aa[1], rmj_v3_dot(aa[1], best_axis) < 0.0f ? ha.y : -ha.y));
    support_a = rmj_v3_add(support_a, rmj_v3_scale(aa[2], rmj_v3_dot(aa[2], best_axis) < 0.0f ? ha.z : -ha.z));
    rmj_vec3 support_b = pb;
    support_b = rmj_v3_add(support_b, rmj_v3_scale(ab[0], rmj_v3_dot(ab[0], best_axis) > 0.0f ? hb.x : -hb.x));
    support_b = rmj_v3_add(support_b, rmj_v3_scale(ab[1], rmj_v3_dot(ab[1], best_axis) > 0.0f ? hb.y : -hb.y));
    support_b = rmj_v3_add(support_b, rmj_v3_scale(ab[2], rmj_v3_dot(ab[2], best_axis) > 0.0f ? hb.z : -hb.z));

    *n = best_axis;
    *pen = min_overlap;
    *pt = rmj_v3_scale(rmj_v3_add(support_a, support_b), 0.5f);
    return true;
}

static void capsule_endpoints(rmj_vec3 pos, rmj_quat rot, rmj_f32 hh, rmj_vec3* p0, rmj_vec3* p1) {
    rmj_vec3 up = rmj_quat_rotate_v3(rot, rmj_v3(0.0f, hh, 0.0f));
    *p0 = rmj_v3_sub(pos, up);
    *p1 = rmj_v3_add(pos, up);
}

static bool convex_vs_plane(const rmj_phys_shape_owned* cv, rmj_vec3 pos, rmj_quat rot,
                            rmj_vec3 pl_n, rmj_f32 pl_d,
                            rmj_vec3* pt, rmj_vec3* n, rmj_f32* pen) {
    rmj_f32 max_pen = 0.0f;
    rmj_vec3 avg_pt = rmj_v3(0.0f, 0.0f, 0.0f);
    int hits = 0;
    for (rmj_u32 i = 0U; i < cv->convex_count; ++i) {
        rmj_vec3 wp = rmj_v3_add(pos, rmj_quat_rotate_v3(rot, cv->convex_pts[i]));
        rmj_f32 d = rmj_v3_dot(wp, pl_n) - pl_d;
        if (d < 0.0f) {
            rmj_f32 p = -d;
            if (p > max_pen) max_pen = p;
            avg_pt = rmj_v3_add(avg_pt, rmj_v3_sub(wp, rmj_v3_scale(pl_n, d)));
            hits++;
        }
    }
    if (hits == 0) return false;
    *n = pl_n;
    *pen = max_pen;
    *pt = rmj_v3_scale(avg_pt, 1.0f / (rmj_f32)hits);
    return true;
}

static bool collide_leaf_ordered(
    const rmj_phys_shape_owned* la, rmj_vec3 pa, rmj_quat qa,
    const rmj_phys_shape_owned* lb, rmj_vec3 pb, rmj_quat qb,
    rmj_vec3* pt, rmj_vec3* n, rmj_f32* pen
) {
    /* Canonical pairs where la->type <= lb->type */
    if (la->type == RMJ_PHYS_SHAPE_SPHERE) {
        if (lb->type == RMJ_PHYS_SHAPE_SPHERE) {
            return sphere_vs_sphere(pa, la->radius, pb, lb->radius, pt, n, pen);
        }
        if (lb->type == RMJ_PHYS_SHAPE_BOX) {
            return sphere_vs_obb(pa, la->radius, pb, qb, lb->half_extents, pt, n, pen);
        }
        if (lb->type == RMJ_PHYS_SHAPE_CAPSULE) {
            rmj_vec3 p0, p1;
            capsule_endpoints(pb, qb, lb->half_height, &p0, &p1);
            rmj_vec3 seg = rmj_v3_sub(p1, p0);
            rmj_f32 slen_sq = rmj_v3_len_sq(seg);
            rmj_f32 t = (slen_sq > 1e-6f) ? clampf(rmj_v3_dot(rmj_v3_sub(pa, p0), seg) / slen_sq, 0.0f, 1.0f) : 0.0f;
            rmj_vec3 cp = rmj_v3_add(p0, rmj_v3_scale(seg, t));
            return sphere_vs_sphere(pa, la->radius, cp, lb->radius, pt, n, pen);
        }
        if (lb->type == RMJ_PHYS_SHAPE_PLANE) {
            rmj_vec3 wn = rmj_quat_rotate_v3(qb, lb->plane_normal);
            rmj_f32 wd = lb->plane_distance + rmj_v3_dot(wn, pb);
            return sphere_vs_plane(pa, la->radius, wn, wd, pt, n, pen);
        }
        if (lb->type == RMJ_PHYS_SHAPE_HEIGHTFIELD) {
            return sphere_vs_hf(pa, la->radius, lb, pb, pt, n, pen);
        }
        if (lb->type == RMJ_PHYS_SHAPE_TRI_MESH) {
            return sphere_vs_trimesh(pa, la->radius, lb, pb, qb, pt, n, pen);
        }
        if (lb->type == RMJ_PHYS_SHAPE_CONVEX_HULL) {
            rmj_vec3 he = rmj_v3_scale(rmj_aabb_extents(lb->local_bounds), 0.5f);
            rmj_vec3 lc = rmj_aabb_center(lb->local_bounds);
            rmj_vec3 wc = rmj_v3_add(pb, rmj_quat_rotate_v3(qb, lc));
            return sphere_vs_obb(pa, la->radius, wc, qb, he, pt, n, pen);
        }
    }

    if (la->type == RMJ_PHYS_SHAPE_BOX) {
        if (lb->type == RMJ_PHYS_SHAPE_BOX) {
            return box_vs_box(pa, qa, la->half_extents, pb, qb, lb->half_extents, pt, n, pen);
        }
        if (lb->type == RMJ_PHYS_SHAPE_CAPSULE) {
            rmj_vec3 p0, p1;
            capsule_endpoints(pb, qb, lb->half_height, &p0, &p1);
            bool hit = false;
            rmj_f32 best_pen = 0.0f;
            rmj_vec3 best_n = rmj_v3(0.0f, 1.0f, 0.0f);
            rmj_vec3 best_pt = pa;
            for (int s = 0; s <= 4; ++s) {
                rmj_vec3 cp = rmj_v3_lerp(p0, p1, (rmj_f32)s * 0.25f);
                rmj_vec3 sp_pt, sp_n;
                rmj_f32 sp_pen = 0.0f;
                if (sphere_vs_obb(cp, lb->radius, pa, qa, la->half_extents, &sp_pt, &sp_n, &sp_pen)) {
                    if (sp_pen > best_pen) {
                        hit = true;
                        best_pen = sp_pen;
                        best_n = rmj_v3_neg(sp_n); /* flip to B -> A */
                        best_pt = sp_pt;
                    }
                }
            }
            if (hit) { *pt = best_pt; *n = best_n; *pen = best_pen; }
            return hit;
        }
        if (lb->type == RMJ_PHYS_SHAPE_PLANE) {
            rmj_vec3 wn = rmj_quat_rotate_v3(qb, lb->plane_normal);
            rmj_f32 wd = lb->plane_distance + rmj_v3_dot(wn, pb);
            return box_vs_plane(pa, qa, la->half_extents, wn, wd, pt, n, pen);
        }
        if (lb->type == RMJ_PHYS_SHAPE_HEIGHTFIELD) {
            return box_vs_hf(pa, qa, la->half_extents, lb, pb, pt, n, pen);
        }
        if (lb->type == RMJ_PHYS_SHAPE_TRI_MESH) {
            rmj_vec3 corners[8];
            get_box_corners(pa, qa, la->half_extents, corners);
            rmj_f32 best_pen = 0.0f;
            rmj_vec3 best_n = rmj_v3(0.0f, 1.0f, 0.0f);
            rmj_vec3 best_pt = pa;
            rmj_f32 probe_r = 0.02f;
            for (int c = 0; c < 8; ++c) {
                rmj_vec3 sp_pt, sp_n;
                rmj_f32 sp_pen = 0.0f;
                if (sphere_vs_trimesh(corners[c], probe_r, lb, pb, qb, &sp_pt, &sp_n, &sp_pen)) {
                    if (sp_pen > best_pen) {
                        best_pen = sp_pen;
                        best_n = sp_n;
                        best_pt = sp_pt;
                    }
                }
            }
            if (best_pen <= 0.0f) return false;
            *pt = best_pt; *n = best_n; *pen = best_pen;
            return true;
        }
        if (lb->type == RMJ_PHYS_SHAPE_CONVEX_HULL) {
            rmj_vec3 he = rmj_v3_scale(rmj_aabb_extents(lb->local_bounds), 0.5f);
            rmj_vec3 lc = rmj_aabb_center(lb->local_bounds);
            rmj_vec3 wc = rmj_v3_add(pb, rmj_quat_rotate_v3(qb, lc));
            return box_vs_box(pa, qa, la->half_extents, wc, qb, he, pt, n, pen);
        }
    }

    if (la->type == RMJ_PHYS_SHAPE_CAPSULE) {
        rmj_vec3 a0, a1;
        capsule_endpoints(pa, qa, la->half_height, &a0, &a1);
        if (lb->type == RMJ_PHYS_SHAPE_CAPSULE) {
            rmj_vec3 b0, b1, c1, c2;
            capsule_endpoints(pb, qb, lb->half_height, &b0, &b1);
            closest_pts_segments(a0, a1, b0, b1, &c1, &c2);
            return sphere_vs_sphere(c1, la->radius, c2, lb->radius, pt, n, pen);
        }
        if (lb->type == RMJ_PHYS_SHAPE_PLANE) {
            rmj_vec3 wn = rmj_quat_rotate_v3(qb, lb->plane_normal);
            rmj_f32 wd = lb->plane_distance + rmj_v3_dot(wn, pb);
            rmj_f32 d0 = rmj_v3_dot(a0, wn) - wd;
            rmj_f32 d1 = rmj_v3_dot(a1, wn) - wd;
            rmj_vec3 deep = (d0 <= d1) ? a0 : a1;
            return sphere_vs_plane(deep, la->radius, wn, wd, pt, n, pen);
        }
        if (lb->type == RMJ_PHYS_SHAPE_HEIGHTFIELD) {
            bool hit = false;
            rmj_f32 best_pen = 0.0f;
            rmj_vec3 best_n = rmj_v3(0.0f, 1.0f, 0.0f);
            rmj_vec3 best_pt = pa;
            for (int s = 0; s <= 2; ++s) {
                rmj_vec3 cp = rmj_v3_lerp(a0, a1, (rmj_f32)s * 0.5f);
                rmj_vec3 sp_pt, sp_n;
                rmj_f32 sp_pen = 0.0f;
                if (sphere_vs_hf(cp, la->radius, lb, pb, &sp_pt, &sp_n, &sp_pen) && sp_pen > best_pen) {
                    hit = true; best_pen = sp_pen; best_n = sp_n; best_pt = sp_pt;
                }
            }
            if (hit) { *pt = best_pt; *n = best_n; *pen = best_pen; }
            return hit;
        }
        if (lb->type == RMJ_PHYS_SHAPE_TRI_MESH) {
            bool hit = false;
            rmj_f32 best_pen = 0.0f;
            rmj_vec3 best_n = rmj_v3(0.0f, 1.0f, 0.0f);
            rmj_vec3 best_pt = pa;
            for (int s = 0; s <= 4; ++s) {
                rmj_vec3 cp = rmj_v3_lerp(a0, a1, (rmj_f32)s * 0.25f);
                rmj_vec3 sp_pt, sp_n;
                rmj_f32 sp_pen = 0.0f;
                if (sphere_vs_trimesh(cp, la->radius, lb, pb, qb, &sp_pt, &sp_n, &sp_pen) && sp_pen > best_pen) {
                    hit = true; best_pen = sp_pen; best_n = sp_n; best_pt = sp_pt;
                }
            }
            if (hit) { *pt = best_pt; *n = best_n; *pen = best_pen; }
            return hit;
        }
        if (lb->type == RMJ_PHYS_SHAPE_CONVEX_HULL) {
            rmj_vec3 he = rmj_v3_scale(rmj_aabb_extents(lb->local_bounds), 0.5f);
            rmj_vec3 lc = rmj_aabb_center(lb->local_bounds);
            rmj_vec3 wc = rmj_v3_add(pb, rmj_quat_rotate_v3(qb, lc));
            rmj_vec3 cp0 = closest_pt_on_obb(a0, wc, qb, he);
            rmj_vec3 cp1 = closest_pt_on_obb(a1, wc, qb, he);
            rmj_f32 d0 = rmj_v3_len_sq(rmj_v3_sub(a0, cp0));
            rmj_f32 d1 = rmj_v3_len_sq(rmj_v3_sub(a1, cp1));
            rmj_vec3 pick = (d0 <= d1) ? a0 : a1;
            return sphere_vs_obb(pick, la->radius, wc, qb, he, pt, n, pen);
        }
    }

    if (la->type == RMJ_PHYS_SHAPE_PLANE && lb->type == RMJ_PHYS_SHAPE_CONVEX_HULL) {
        rmj_vec3 wn = rmj_quat_rotate_v3(qa, la->plane_normal);
        rmj_f32 wd = la->plane_distance + rmj_v3_dot(wn, pa);
        if (convex_vs_plane(lb, pb, qb, wn, wd, pt, n, pen)) {
            *n = rmj_v3_neg(*n);
            return true;
        }
        return false;
    }

    if (la->type == RMJ_PHYS_SHAPE_HEIGHTFIELD && lb->type == RMJ_PHYS_SHAPE_CONVEX_HULL) {
        rmj_vec3 he = rmj_v3_scale(rmj_aabb_extents(lb->local_bounds), 0.5f);
        rmj_vec3 lc = rmj_aabb_center(lb->local_bounds);
        rmj_vec3 wc = rmj_v3_add(pb, rmj_quat_rotate_v3(qb, lc));
        if (box_vs_hf(wc, qb, he, la, pa, pt, n, pen)) {
            *n = rmj_v3_neg(*n);
            return true;
        }
        return false;
    }

    if (la->type == RMJ_PHYS_SHAPE_CONVEX_HULL && lb->type == RMJ_PHYS_SHAPE_CONVEX_HULL) {
        rmj_vec3 hea = rmj_v3_scale(rmj_aabb_extents(la->local_bounds), 0.5f);
        rmj_vec3 heb = rmj_v3_scale(rmj_aabb_extents(lb->local_bounds), 0.5f);
        rmj_vec3 wca = rmj_v3_add(pa, rmj_quat_rotate_v3(qa, rmj_aabb_center(la->local_bounds)));
        rmj_vec3 wcb = rmj_v3_add(pb, rmj_quat_rotate_v3(qb, rmj_aabb_center(lb->local_bounds)));
        return box_vs_box(wca, qa, hea, wcb, qb, heb, pt, n, pen);
    }

    return false;
}

bool rmj_phys_collide_bodies(const rmj_phys_body* a, const rmj_phys_body* b,
                             rmj_vec3* out_point, rmj_vec3* out_normal,
                             rmj_f32* out_penetration) {
    bool hit = false;
    rmj_f32 best_pen = 0.0f;
    rmj_vec3 best_pt = rmj_v3(0.0f, 0.0f, 0.0f);
    rmj_vec3 best_n = rmj_v3(0.0f, 1.0f, 0.0f);

    for (rmj_u32 i = 0U; i < a->leaf_count; ++i) {
        rmj_vec3 pa; rmj_quat qa;
        rmj_phys_leaf_world_pose(a, &a->leaves[i], &pa, &qa);
        for (rmj_u32 j = 0U; j < b->leaf_count; ++j) {
            rmj_vec3 pb; rmj_quat qb;
            rmj_phys_leaf_world_pose(b, &b->leaves[j], &pb, &qb);
            rmj_vec3 pt, n;
            rmj_f32 pen = 0.0f;
            bool ok = false;
            if (a->leaves[i].type <= b->leaves[j].type) {
                ok = collide_leaf_ordered(&a->leaves[i], pa, qa, &b->leaves[j], pb, qb, &pt, &n, &pen);
            } else {
                ok = collide_leaf_ordered(&b->leaves[j], pb, qb, &a->leaves[i], pa, qa, &pt, &n, &pen);
                if (ok) n = rmj_v3_neg(n);
            }
            if (ok && pen > best_pen) {
                hit = true;
                best_pen = pen;
                best_pt = pt;
                best_n = n;
            }
        }
    }
    if (hit) {
        *out_point = best_pt;
        *out_normal = best_n;
        *out_penetration = best_pen;
    }
    return hit;
}

static bool raycast_obb_local(rmj_vec3 ro, rmj_vec3 rd, rmj_vec3 bmin, rmj_vec3 bmax,
                              rmj_f32 max_t, rmj_f32* out_t, rmj_vec3* out_ln) {
    rmj_f32 tmin = 0.0f;
    rmj_f32 tmax = max_t;
    rmj_vec3 hit_n = rmj_v3(0.0f, 1.0f, 0.0f);
    const rmj_f32* o = &ro.x;
    const rmj_f32* d = &rd.x;
    const rmj_f32* mn = &bmin.x;
    const rmj_f32* mx = &bmax.x;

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
            }
            if (t2 < tmax) tmax = t2;
            if (tmin > tmax) return false;
        }
    }
    if (tmin < 0.0f || tmin > max_t) return false;
    *out_t = tmin;
    *out_ln = hit_n;
    return true;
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
            rmj_f32 t = 0.0f;
            rmj_vec3 ln;
            if (!raycast_obb_local(lo, ld, bmin, bmax, max_dist, &t, &ln)) return false;
            *out_t = t;
            *out_normal = rmj_quat_rotate_v3(wr, ln);
            return true;
        }
        case RMJ_PHYS_SHAPE_CAPSULE: {
            /* Test cylinder body + two hemisphere caps in local space (+Y axis). */
            rmj_vec3 lo = rmj_quat_rotate_v3(inv_r, rmj_v3_sub(origin, wp));
            rmj_vec3 ld = rmj_quat_rotate_v3(inv_r, dir);
            rmj_f32 rad = leaf->radius, hh = leaf->half_height;
            bool hit = false;
            rmj_f32 best_t = max_dist;
            rmj_vec3 best_ln = rmj_v3(0.0f, 1.0f, 0.0f);

            /* Cylinder wall */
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
                            best_ln = rmj_v3_norm_fallback(rmj_v3(lo.x + ld.x * t, 0.0f, lo.z + ld.z * t), rmj_v3(1.0f, 0.0f, 0.0f));
                        }
                    }
                }
            }
            /* End spheres */
            rmj_ray lr = { lo, ld };
            for (int e = -1; e <= 1; e += 2) {
                rmj_vec3 sc = rmj_v3(0.0f, (rmj_f32)e * hh, 0.0f);
                rmj_f32 t = 0.0f;
                if (rmj_ray_intersect_sphere(lr, (rmj_sphere){ sc, rad }, best_t, &t)) {
                    hit = true; best_t = t;
                    best_ln = rmj_v3_norm_fallback(rmj_v3_sub(rmj_ray_at(lr, t), sc), rmj_v3(0.0f, 1.0f, 0.0f));
                }
            }
            if (!hit) return false;
            *out_t = best_t;
            *out_normal = rmj_quat_rotate_v3(wr, best_ln);
            return true;
        }
        case RMJ_PHYS_SHAPE_PLANE: {
            rmj_vec3 wn = rmj_quat_rotate_v3(wr, leaf->plane_normal);
            rmj_f32 wd = leaf->plane_distance + rmj_v3_dot(wn, wp);
            rmj_plane pl = { wn, -wd };
            rmj_f32 t = 0.0f;
            if (!rmj_ray_intersect_plane(r, pl, max_dist, &t)) return false;
            *out_t = t;
            *out_normal = (rmj_v3_dot(dir, wn) <= 0.0f) ? wn : rmj_v3_neg(wn);
            return true;
        }
        case RMJ_PHYS_SHAPE_HEIGHTFIELD: {
            /* Adaptive march + binary refinement against bilinear terrain surface. */
            rmj_f32 step = 0.25f;
            rmj_f32 min_cell = leaf->hf_cell_x < leaf->hf_cell_z ? leaf->hf_cell_x : leaf->hf_cell_z;
            if (min_cell * 0.25f < step && min_cell > 0.05f) step = min_cell * 0.25f;
            rmj_f32 t_prev = 0.0f;
            bool had_prev = false;
            rmj_f32 prev_diff = 0.0f;
            for (rmj_f32 t = 0.0f; t <= max_dist + step; t += step) {
                rmj_f32 tc = t > max_dist ? max_dist : t;
                rmj_vec3 p = rmj_ray_at(r, tc);
                rmj_f32 h = 0.0f;
                rmj_vec3 hn;
                if (sample_hf_owned(leaf, wp, p.x, p.z, &h, &hn)) {
                    rmj_f32 diff = p.y - h;
                    if (had_prev && prev_diff > 0.0f && diff <= 0.0f) {
                        rmj_f32 lo = t_prev, hi = tc;
                        for (int it = 0; it < 8; ++it) {
                            rmj_f32 mid = 0.5f * (lo + hi);
                            rmj_vec3 mp = rmj_ray_at(r, mid);
                            rmj_f32 mh = 0.0f;
                            if (sample_hf_owned(leaf, wp, mp.x, mp.z, &mh, &hn) && mp.y - mh > 0.0f) {
                                lo = mid;
                            } else {
                                hi = mid;
                            }
                        }
                        rmj_vec3 hp = rmj_ray_at(r, 0.5f * (lo + hi));
                        (void)sample_hf_owned(leaf, wp, hp.x, hp.z, &h, &hn);
                        *out_t = 0.5f * (lo + hi);
                        *out_normal = hn;
                        return true;
                    }
                    if (!had_prev && diff <= 0.0f && tc == 0.0f) {
                        *out_t = 0.0f;
                        *out_normal = hn;
                        return true;
                    }
                    had_prev = true;
                    t_prev = tc;
                    prev_diff = diff;
                } else {
                    had_prev = false;
                }
                if (tc >= max_dist) break;
            }
            return false;
        }
        case RMJ_PHYS_SHAPE_TRI_MESH: {
            bool hit = false;
            rmj_f32 best_t = max_dist;
            rmj_vec3 best_n = rmj_v3(0.0f, 1.0f, 0.0f);
            for (rmj_u32 i = 0U; i + 2U < leaf->tri_index_count; i += 3U) {
                rmj_vec3 v0 = rmj_v3_add(wp, rmj_quat_rotate_v3(wr, leaf->tri_verts[leaf->tri_indices[i]]));
                rmj_vec3 v1 = rmj_v3_add(wp, rmj_quat_rotate_v3(wr, leaf->tri_verts[leaf->tri_indices[i + 1U]]));
                rmj_vec3 v2 = rmj_v3_add(wp, rmj_quat_rotate_v3(wr, leaf->tri_verts[leaf->tri_indices[i + 2U]]));
                rmj_f32 t = 0.0f, u = 0.0f, v = 0.0f;
                if (rmj_ray_intersect_triangle(r, v0, v1, v2, best_t, &t, &u, &v)) {
                    hit = true;
                    best_t = t;
                    rmj_vec3 tn = rmj_v3_norm_fallback(
                        rmj_v3_cross(rmj_v3_sub(v1, v0), rmj_v3_sub(v2, v0)), rmj_v3(0.0f, 1.0f, 0.0f));
                    best_n = (rmj_v3_dot(dir, tn) <= 0.0f) ? tn : rmj_v3_neg(tn);
                }
            }
            if (!hit) return false;
            *out_t = best_t;
            *out_normal = best_n;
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
        if (!rmj_ray_intersect_aabb((rmj_ray){ origin, dir }, b->world_aabb, max_dist, &bt)) {
            return false;
        }
    }
    bool hit = false;
    rmj_f32 best_t = max_dist;
    rmj_vec3 best_n = rmj_v3(0.0f, 1.0f, 0.0f);
    for (rmj_u32 i = 0U; i < b->leaf_count; ++i) {
        rmj_f32 t = 0.0f;
        rmj_vec3 n;
        if (raycast_leaf(b, &b->leaves[i], origin, dir, best_t, &t, &n)) {
            hit = true;
            best_t = t;
            best_n = n;
        }
    }
    if (hit) {
        *out_t = best_t;
        *out_normal = best_n;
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
    rmj_vec3 pt, n;
    rmj_f32 pen = 0.0f;
    return rmj_phys_collide_bodies(&dummy, b, &pt, &n, &pen);
}
