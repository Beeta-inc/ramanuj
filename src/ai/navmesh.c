#include "ramanuj/ai/navmesh.h"

#include <float.h>
#include <math.h>
#include <string.h>

typedef struct nav_poly {
    rmj_u32  vert_indices[RMJ_NAVMESH_MAX_POLY_VERTS];
    rmj_u32  neighbors[RMJ_NAVMESH_MAX_POLY_VERTS]; /* RMJ_NAV_NO_POLY for boundary edge */
    rmj_u32  vert_count;
    rmj_u32  area_flags;
    rmj_f32  area_cost;
    rmj_vec3 center;
    rmj_aabb bounds;
} nav_poly;

typedef struct nav_link_int {
    rmj_vec3 start_pos;
    rmj_vec3 end_pos;
    rmj_u32  start_poly;
    rmj_u32  end_poly;
    rmj_f32  cost;
    rmj_u32  area_flags;
    rmj_u32  user_tag;
    bool     bidirectional;
} nav_link_int;

typedef struct nav_obstacle_slot {
    bool                  active;
    bool                  enabled;
    rmj_nav_obstacle_h    handle;
    rmj_nav_obstacle_desc desc;
    rmj_aabb              bounds;
} nav_obstacle_slot;

typedef struct poly_grid_node {
    rmj_u32 poly_idx;
    rmj_i64 cx;
    rmj_i64 cz;
    rmj_u32 next;
} poly_grid_node;

struct rmj_navmesh {
    const rmj_allocator* alloc;
    rmj_vec3*            vertices;
    rmj_u32              vertex_count;
    nav_poly*            polys;
    rmj_u32              poly_count;
    nav_link_int*        links;
    rmj_u32              link_count;
    rmj_u32*             poly_link_offsets; /* [poly_count + 1] CSR offsets into poly_link_indices */
    rmj_u32*             poly_link_indices; /* [poly_link_count] */
    rmj_u32              poly_link_count;
    rmj_u32*             grid_heads;        /* Power-of-two XZ spatial hash bucket heads */
    rmj_u32              grid_cap;
    poly_grid_node*      grid_nodes;
    rmj_u32              grid_node_count;
    rmj_u32*             oversize_polys;    /* Polygons spanning > 64 grid cells */
    rmj_u32              oversize_count;
    rmj_f32              grid_cell_size;
    rmj_u32              max_obstacles;
    rmj_u32              active_obstacle_count;
    rmj_handle_pool      obs_handles;
    nav_obstacle_slot*   obstacles;
    rmj_f32              weld_eps;
    rmj_f32              heuristic_scale;   /* Min area/link cost per unit distance (consistent A*) */
};

static bool v3_finite(rmj_vec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static bool v3_safe_world(rmj_vec3 v) {
    return v3_finite(v) &&
           fabsf(v.x) <= RMJ_NAV_MAX_WORLD_COORD &&
           fabsf(v.y) <= RMJ_NAV_MAX_WORLD_COORD &&
           fabsf(v.z) <= RMJ_NAV_MAX_WORLD_COORD;
}

static rmj_u32 nav_next_pow2(rmj_u32 x) {
    rmj_u32 p = 32U;
    while (p < x && p < (1U << 30U)) p <<= 1U;
    return p;
}

static rmj_i64 nav_floor_i64(rmj_f64 v, rmj_f64 cell_size) {
    rmj_f64 q = floor(v / cell_size);
    if (q < -1.0e15) return -1000000000000000LL;
    if (q >  1.0e15) return  1000000000000000LL;
    return (rmj_i64)q;
}

static rmj_u32 nav_hash3(rmj_i64 x, rmj_i64 y, rmj_i64 z, rmj_u32 mask) {
    rmj_u64 h = ((rmj_u64)x * 73856093ULL) ^
                ((rmj_u64)y * 19349663ULL) ^
                ((rmj_u64)z * 83492791ULL);
    h ^= h >> 33;
    h *= 0xff51afd7ed558ccdULL;
    h ^= h >> 33;
    return (rmj_u32)h & mask;
}

static rmj_u32 nav_hash2(rmj_i64 x, rmj_i64 z, rmj_u32 mask) {
    rmj_u64 h = ((rmj_u64)x * 73856093ULL) ^ ((rmj_u64)z * 19349663ULL);
    h ^= h >> 33;
    h *= 0xff51afd7ed558ccdULL;
    h ^= h >> 33;
    return (rmj_u32)h & mask;
}

static bool v_eq_xz(rmj_vec3 a, rmj_vec3 b) {
    rmj_f32 dx = a.x - b.x;
    rmj_f32 dz = a.z - b.z;
    return (dx * dx + dz * dz) < 1e-8f;
}

static rmj_f32 cross2d_xz(rmj_vec3 a, rmj_vec3 b, rmj_vec3 c) {
    /* 2D signed parallelogram area in XZ: (b - a) x (c - a) */
    return (b.x - a.x) * (c.z - a.z) - (b.z - a.z) * (c.x - a.x);
}

static bool verts_match(rmj_vec3 a, rmj_vec3 b, rmj_f32 eps_sq) {
    return rmj_v3_len_sq(rmj_v3_sub(a, b)) <= eps_sq;
}

static bool point_in_poly_xz(const rmj_navmesh* nav, const nav_poly* p, rmj_vec3 pt, rmj_f32 eps) {
    bool has_pos = false, has_neg = false;
    for (rmj_u32 i = 0U; i < p->vert_count; ++i) {
        rmj_vec3 a = nav->vertices[p->vert_indices[i]];
        rmj_vec3 b = nav->vertices[p->vert_indices[(i + 1U) % p->vert_count]];
        rmj_f32 c = cross2d_xz(a, b, pt);
        if (c > eps) has_pos = true;
        if (c < -eps) has_neg = true;
        if (has_pos && has_neg) return false;
    }
    return true;
}

static rmj_vec3 closest_point_on_seg(rmj_vec3 a, rmj_vec3 b, rmj_vec3 p) {
    rmj_vec3 ab = rmj_v3_sub(b, a);
    rmj_f32 lsq = rmj_v3_len_sq(ab);
    if (lsq <= 1e-12f) return a;
    rmj_f32 t = rmj_v3_dot(rmj_v3_sub(p, a), ab) / lsq;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    return rmj_v3_add(a, rmj_v3_scale(ab, t));
}

static rmj_vec3 closest_point_on_seg_xz(rmj_vec3 a, rmj_vec3 b, rmj_vec3 p) {
    rmj_f32 abx = b.x - a.x;
    rmj_f32 abz = b.z - a.z;
    rmj_f32 lsq = abx * abx + abz * abz;
    if (lsq <= 1e-12f) return a;
    rmj_f32 t = ((p.x - a.x) * abx + (p.z - a.z) * abz) / lsq;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    return rmj_v3(a.x + abx * t, a.y + (b.y - a.y) * t, a.z + abz * t);
}

static rmj_vec3 closest_point_on_poly(const rmj_navmesh* nav, const nav_poly* p, rmj_vec3 pt) {
    if (point_in_poly_xz(nav, p, pt, 1e-4f)) {
        /* Interpolate Y using plane fit from first 3 vertices */
        rmj_vec3 v0 = nav->vertices[p->vert_indices[0]];
        rmj_vec3 v1 = nav->vertices[p->vert_indices[1]];
        rmj_vec3 v2 = nav->vertices[p->vert_indices[2]];
        rmj_vec3 n = rmj_v3_cross(rmj_v3_sub(v1, v0), rmj_v3_sub(v2, v0));
        if (fabsf(n.y) > 1e-6f) {
            rmj_f32 y = v0.y - (n.x * (pt.x - v0.x) + n.z * (pt.z - v0.z)) / n.y;
            return rmj_v3(pt.x, y, pt.z);
        }
        return rmj_v3(pt.x, p->center.y, pt.z);
    }
    rmj_vec3 best = nav->vertices[p->vert_indices[0]];
    rmj_f32 best_d2 = FLT_MAX;
    for (rmj_u32 i = 0U; i < p->vert_count; ++i) {
        rmj_vec3 a = nav->vertices[p->vert_indices[i]];
        rmj_vec3 b = nav->vertices[p->vert_indices[(i + 1U) % p->vert_count]];
        rmj_vec3 cp = closest_point_on_seg(a, b, pt);
        rmj_f32 d2 = rmj_v3_len_sq(rmj_v3_sub(cp, pt));
        if (d2 < best_d2) { best_d2 = d2; best = cp; }
    }
    return best;
}

static bool filter_allows(const rmj_nav_query_filter* filter, rmj_u32 flags) {
    rmj_u32 inc = (filter && filter->include_flags != 0U) ? filter->include_flags : RMJ_NAV_AREA_ALL;
    rmj_u32 exc = filter ? filter->exclude_flags : 0U;
    if ((flags & exc) != 0U) return false;
    return (flags & inc) != 0U;
}

static bool obstacle_affects_poly(const rmj_navmesh* nav, const nav_obstacle_slot* o, const nav_poly* p) {
    if (!rmj_aabb_intersects(o->bounds, p->bounds)) return false;
    if (o->desc.type == RMJ_NAV_OBSTACLE_CYLINDER) {
        if (point_in_poly_xz(nav, p, o->desc.center, 1e-4f)) return true;
        rmj_f32 r2 = o->desc.radius * o->desc.radius;
        for (rmj_u32 i = 0U; i < p->vert_count; ++i) {
            rmj_vec3 a = nav->vertices[p->vert_indices[i]];
            rmj_vec3 b = nav->vertices[p->vert_indices[(i + 1U) % p->vert_count]];
            rmj_vec3 cp = closest_point_on_seg_xz(a, b, o->desc.center);
            rmj_f32 dx = cp.x - o->desc.center.x;
            rmj_f32 dz = cp.z - o->desc.center.z;
            if (dx * dx + dz * dz <= r2) return true;
        }
        return false;
    }
    return true;
}

static bool eval_poly_cost(const rmj_navmesh* nav, rmj_u32 poly_idx,
                           const rmj_nav_query_filter* filter, rmj_f32* out_cost_mul) {
    const nav_poly* p = &nav->polys[poly_idx];
    if (!filter_allows(filter, p->area_flags)) return false;
    rmj_f32 mul = p->area_cost;
    if (nav->active_obstacle_count > 0U) {
        for (rmj_u32 i = 0U; i < nav->max_obstacles; ++i) {
            const nav_obstacle_slot* o = &nav->obstacles[i];
            if (!o->active || !o->enabled) continue;
            if (!obstacle_affects_poly(nav, o, p)) continue;
            if (o->desc.blocks_fully) return false;
            if (o->desc.extra_cost_mul > 1.0f) mul *= o->desc.extra_cost_mul;
        }
    }
    if (out_cost_mul) *out_cost_mul = mul;
    return true;
}

static void test_nearest_candidate(const rmj_navmesh* nav, rmj_u32 pi, rmj_vec3 pos, rmj_aabb qbox,
                                   const rmj_nav_query_filter* filter,
                                   rmj_u32* io_best_p, rmj_vec3* io_best_pt, rmj_f32* io_best_d2) {
    if (*io_best_p == pi) return;
    const nav_poly* p = &nav->polys[pi];
    if (!rmj_aabb_intersects(qbox, p->bounds)) return;
    if (!eval_poly_cost(nav, pi, filter, NULL)) return;
    rmj_vec3 cp = closest_point_on_poly(nav, p, pos);
    rmj_f32 d2 = rmj_v3_len_sq(rmj_v3_sub(cp, pos));
    if (d2 < *io_best_d2 || (d2 == *io_best_d2 && pi < *io_best_p)) {
        *io_best_d2 = d2;
        *io_best_p = pi;
        *io_best_pt = cp;
    }
}

static bool find_nearest_poly_raw(const rmj_navmesh* nav, rmj_vec3 pos,
                                  rmj_vec3 ext, const rmj_nav_query_filter* filter,
                                  rmj_u32* out_poly, rmj_vec3* out_pt) {
    rmj_aabb qbox = rmj_aabb_from_center_extents(pos, ext);
    rmj_u32 best_p = RMJ_NAV_NO_POLY;
    rmj_vec3 best_pt = pos;
    rmj_f32 best_d2 = FLT_MAX;

    if (nav->grid_heads && nav->grid_cap > 0U) {
        rmj_f64 cs = (rmj_f64)nav->grid_cell_size;
        rmj_i64 cx0 = nav_floor_i64((rmj_f64)qbox.min.x, cs);
        rmj_i64 cx1 = nav_floor_i64((rmj_f64)qbox.max.x, cs);
        rmj_i64 cz0 = nav_floor_i64((rmj_f64)qbox.min.z, cs);
        rmj_i64 cz1 = nav_floor_i64((rmj_f64)qbox.max.z, cs);
        rmj_i64 sx = cx1 - cx0 + 1;
        rmj_i64 sz = cz1 - cz0 + 1;
        if (sx > 0 && sz > 0 && sx <= 16 && sz <= 16 && (sx * sz) <= 64) {
            rmj_u32 mask = nav->grid_cap - 1U;
            for (rmj_i64 cz = cz0; cz <= cz1; ++cz) {
                for (rmj_i64 cx = cx0; cx <= cx1; ++cx) {
                    rmj_u32 bi = nav_hash2(cx, cz, mask);
                    for (rmj_u32 ni = nav->grid_heads[bi]; ni != UINT32_MAX; ni = nav->grid_nodes[ni].next) {
                        const poly_grid_node* gn = &nav->grid_nodes[ni];
                        if (gn->cx != cx || gn->cz != cz) continue;
                        test_nearest_candidate(nav, gn->poly_idx, pos, qbox, filter,
                                               &best_p, &best_pt, &best_d2);
                    }
                }
            }
            for (rmj_u32 oi = 0U; oi < nav->oversize_count; ++oi) {
                test_nearest_candidate(nav, nav->oversize_polys[oi], pos, qbox, filter,
                                       &best_p, &best_pt, &best_d2);
            }
            if (best_p == RMJ_NAV_NO_POLY) return false;
            if (out_poly) *out_poly = best_p;
            if (out_pt) *out_pt = best_pt;
            return true;
        }
    }

    for (rmj_u32 i = 0U; i < nav->poly_count; ++i) {
        test_nearest_candidate(nav, i, pos, qbox, filter, &best_p, &best_pt, &best_d2);
    }
    if (best_p == RMJ_NAV_NO_POLY) return false;
    if (out_poly) *out_poly = best_p;
    if (out_pt) *out_pt = best_pt;
    return true;
}

void rmj_navmesh_destroy(rmj_navmesh* nav) {
    if (!nav) return;
    const rmj_allocator* a = nav->alloc;
    if (nav->vertices && nav->vertex_count > 0U) {
        rmj_free_aligned(a, nav->vertices, sizeof(*nav->vertices) * (rmj_usize)nav->vertex_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    }
    if (nav->polys && nav->poly_count > 0U) {
        rmj_free_aligned(a, nav->polys, sizeof(*nav->polys) * (rmj_usize)nav->poly_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    }
    if (nav->links && nav->link_count > 0U) {
        rmj_free_aligned(a, nav->links, sizeof(*nav->links) * (rmj_usize)nav->link_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    }
    if (nav->poly_link_offsets && nav->poly_count > 0U) {
        rmj_free_aligned(a, nav->poly_link_offsets, sizeof(rmj_u32) * (rmj_usize)(nav->poly_count + 1U),
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    }
    if (nav->poly_link_indices && nav->poly_link_count > 0U) {
        rmj_free_aligned(a, nav->poly_link_indices, sizeof(rmj_u32) * (rmj_usize)nav->poly_link_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    }
    if (nav->grid_heads && nav->grid_cap > 0U) {
        rmj_free_aligned(a, nav->grid_heads, sizeof(rmj_u32) * (rmj_usize)nav->grid_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    }
    if (nav->grid_nodes && nav->grid_node_count > 0U) {
        rmj_free_aligned(a, nav->grid_nodes, sizeof(poly_grid_node) * (rmj_usize)nav->grid_node_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    }
    if (nav->oversize_polys && nav->oversize_count > 0U) {
        rmj_free_aligned(a, nav->oversize_polys, sizeof(rmj_u32) * (rmj_usize)nav->oversize_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    }
    if (nav->obstacles && nav->max_obstacles > 0U) {
        rmj_free_aligned(a, nav->obstacles, sizeof(*nav->obstacles) * (rmj_usize)nav->max_obstacles,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    }
    rmj_handle_pool_destroy(&nav->obs_handles);
    rmj_free_aligned(a, nav, sizeof(*nav), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
}

typedef struct nav_edge_rec {
    rmj_u32  poly_idx;
    rmj_u32  edge_idx;
    rmj_vec3 v0;
    rmj_vec3 v1;
    rmj_i64  cx;
    rmj_i64  cy;
    rmj_i64  cz;
    rmj_u32  next;
} nav_edge_rec;

static rmj_result build_adjacency_hashed(rmj_navmesh* nav, rmj_usize total_edges) {
    if (total_edges == 0U || total_edges > (rmj_usize)(1U << 26U)) return RMJ_ERR_CAPACITY;
    const rmj_allocator* a = nav->alloc;
    rmj_u32 ec = (rmj_u32)total_edges;
    rmj_u32 bcap = nav_next_pow2(ec * 2U);
    rmj_usize rb = 0U, hb = 0U;
    if (!rmj_mul_size_checked(total_edges, sizeof(nav_edge_rec), &rb) ||
        !rmj_mul_size_checked((rmj_usize)bcap, sizeof(rmj_u32), &hb)) {
        return RMJ_ERR_CAPACITY;
    }
    nav_edge_rec* recs = (nav_edge_rec*)rmj_alloc_aligned(a, rb, _Alignof(nav_edge_rec),
                                                          RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
    rmj_u32* heads = (rmj_u32*)rmj_alloc_aligned(a, hb, _Alignof(rmj_u32),
                                                 RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
    if (!recs || !heads) {
        if (recs)  rmj_free_aligned(a, recs,  rb, RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
        if (heads) rmj_free_aligned(a, heads, hb, RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    for (rmj_u32 i = 0U; i < bcap; ++i) heads[i] = UINT32_MAX;

    rmj_u32 mask = bcap - 1U;
    rmj_f64 cell = (rmj_f64)nav->weld_eps * 2.0;
    if (cell < 1e-6) cell = 1e-6;
    rmj_f32 eps_sq = nav->weld_eps * nav->weld_eps;
    rmj_u32 written = 0U;

    for (rmj_u32 pi = 0U; pi < nav->poly_count; ++pi) {
        nav_poly* p = &nav->polys[pi];
        for (rmj_u32 e = 0U; e < p->vert_count; ++e) {
            rmj_vec3 a0 = nav->vertices[p->vert_indices[e]];
            rmj_vec3 a1 = nav->vertices[p->vert_indices[(e + 1U) % p->vert_count]];
            rmj_f64 mx = ((rmj_f64)a0.x + (rmj_f64)a1.x) * 0.5;
            rmj_f64 my = ((rmj_f64)a0.y + (rmj_f64)a1.y) * 0.5;
            rmj_f64 mz = ((rmj_f64)a0.z + (rmj_f64)a1.z) * 0.5;
            rmj_i64 cx = nav_floor_i64(mx, cell);
            rmj_i64 cy = nav_floor_i64(my, cell);
            rmj_i64 cz = nav_floor_i64(mz, cell);

            if (p->neighbors[e] == RMJ_NAV_NO_POLY) {
                bool matched = false;
                for (rmj_i64 dz = -1; dz <= 1 && !matched; ++dz) {
                    for (rmj_i64 dy = -1; dy <= 1 && !matched; ++dy) {
                        for (rmj_i64 dx = -1; dx <= 1 && !matched; ++dx) {
                            rmj_i64 qx = cx + dx, qy = cy + dy, qz = cz + dz;
                            rmj_u32 bi = nav_hash3(qx, qy, qz, mask);
                            for (rmj_u32 ri = heads[bi]; ri != UINT32_MAX; ri = recs[ri].next) {
                                const nav_edge_rec* o = &recs[ri];
                                if (o->poly_idx == pi || o->cx != qx || o->cy != qy || o->cz != qz) continue;
                                if (nav->polys[o->poly_idx].neighbors[o->edge_idx] != RMJ_NAV_NO_POLY) continue;
                                bool ok = (verts_match(a0, o->v1, eps_sq) && verts_match(a1, o->v0, eps_sq)) ||
                                          (verts_match(a0, o->v0, eps_sq) && verts_match(a1, o->v1, eps_sq));
                                if (ok) {
                                    p->neighbors[e] = o->poly_idx;
                                    nav->polys[o->poly_idx].neighbors[o->edge_idx] = pi;
                                    matched = true;
                                    break;
                                }
                            }
                        }
                    }
                }
            }

            nav_edge_rec* rec = &recs[written];
            rec->poly_idx = pi;
            rec->edge_idx = e;
            rec->v0 = a0;
            rec->v1 = a1;
            rec->cx = cx;
            rec->cy = cy;
            rec->cz = cz;
            rmj_u32 bi = nav_hash3(cx, cy, cz, mask);
            rec->next = heads[bi];
            heads[bi] = written++;
        }
    }

    rmj_free_aligned(a, recs, rb, RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
    rmj_free_aligned(a, heads, hb, RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
    return RMJ_OK;
}

static rmj_result build_poly_spatial_grid(rmj_navmesh* nav, rmj_aabb world_bounds) {
    if (nav->poly_count < 16U) return RMJ_OK;
    const rmj_allocator* a = nav->alloc;
    rmj_f64 span_x = (rmj_f64)world_bounds.max.x - (rmj_f64)world_bounds.min.x;
    rmj_f64 span_z = (rmj_f64)world_bounds.max.z - (rmj_f64)world_bounds.min.z;
    rmj_f64 area = (span_x > 1.0 ? span_x : 1.0) * (span_z > 1.0 ? span_z : 1.0);
    rmj_f64 cs = sqrt(area / (rmj_f64)nav->poly_count) * 1.5;
    if (cs < 2.0) cs = 2.0;
    if (cs > 64.0) cs = 64.0;
    nav->grid_cell_size = (rmj_f32)cs;

    rmj_u32 total_nodes = 0U;
    rmj_u32 over_cnt = 0U;
    for (rmj_u32 pi = 0U; pi < nav->poly_count; ++pi) {
        const nav_poly* p = &nav->polys[pi];
        rmj_i64 cx0 = nav_floor_i64((rmj_f64)p->bounds.min.x, cs);
        rmj_i64 cx1 = nav_floor_i64((rmj_f64)p->bounds.max.x, cs);
        rmj_i64 cz0 = nav_floor_i64((rmj_f64)p->bounds.min.z, cs);
        rmj_i64 cz1 = nav_floor_i64((rmj_f64)p->bounds.max.z, cs);
        rmj_i64 sx = cx1 - cx0 + 1;
        rmj_i64 sz = cz1 - cz0 + 1;
        if (sx <= 0 || sz <= 0 || sx > 64 || sz > 64 || (sx * sz) > 64) {
            over_cnt++;
        } else {
            total_nodes += (rmj_u32)(sx * sz);
        }
    }

    rmj_u32 bcap = nav_next_pow2((total_nodes > 0U ? total_nodes : 16U) * 2U);
    rmj_usize hb = 0U, nb = 0U, ob = 0U;
    if (!rmj_mul_size_checked((rmj_usize)bcap, sizeof(rmj_u32), &hb) ||
        (total_nodes > 0U && !rmj_mul_size_checked((rmj_usize)total_nodes, sizeof(poly_grid_node), &nb)) ||
        (over_cnt > 0U && !rmj_mul_size_checked((rmj_usize)over_cnt, sizeof(rmj_u32), &ob))) {
        return RMJ_ERR_CAPACITY;
    }

    nav->grid_heads = (rmj_u32*)rmj_alloc_aligned(a, hb, _Alignof(rmj_u32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    if (!nav->grid_heads) return RMJ_ERR_OUT_OF_MEMORY;
    nav->grid_cap = bcap;
    for (rmj_u32 i = 0U; i < bcap; ++i) nav->grid_heads[i] = UINT32_MAX;

    if (total_nodes > 0U) {
        nav->grid_nodes = (poly_grid_node*)rmj_alloc_aligned(a, nb, _Alignof(poly_grid_node),
                                                             RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
        if (!nav->grid_nodes) return RMJ_ERR_OUT_OF_MEMORY;
        nav->grid_node_count = total_nodes;
    }
    if (over_cnt > 0U) {
        nav->oversize_polys = (rmj_u32*)rmj_alloc_aligned(a, ob, _Alignof(rmj_u32),
                                                          RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
        if (!nav->oversize_polys) return RMJ_ERR_OUT_OF_MEMORY;
        nav->oversize_count = over_cnt;
    }

    rmj_u32 mask = bcap - 1U;
    rmj_u32 n_out = 0U, o_out = 0U;
    for (rmj_u32 pi = 0U; pi < nav->poly_count; ++pi) {
        const nav_poly* p = &nav->polys[pi];
        rmj_i64 cx0 = nav_floor_i64((rmj_f64)p->bounds.min.x, cs);
        rmj_i64 cx1 = nav_floor_i64((rmj_f64)p->bounds.max.x, cs);
        rmj_i64 cz0 = nav_floor_i64((rmj_f64)p->bounds.min.z, cs);
        rmj_i64 cz1 = nav_floor_i64((rmj_f64)p->bounds.max.z, cs);
        rmj_i64 sx = cx1 - cx0 + 1;
        rmj_i64 sz = cz1 - cz0 + 1;
        if (sx <= 0 || sz <= 0 || sx > 64 || sz > 64 || (sx * sz) > 64) {
            nav->oversize_polys[o_out++] = pi;
        } else {
            for (rmj_i64 cz = cz0; cz <= cz1; ++cz) {
                for (rmj_i64 cx = cx0; cx <= cx1; ++cx) {
                    rmj_u32 bi = nav_hash2(cx, cz, mask);
                    poly_grid_node* gn = &nav->grid_nodes[n_out];
                    gn->poly_idx = pi;
                    gn->cx = cx;
                    gn->cz = cz;
                    gn->next = nav->grid_heads[bi];
                    nav->grid_heads[bi] = n_out++;
                }
            }
        }
    }
    return RMJ_OK;
}

rmj_result rmj_navmesh_create(const rmj_navmesh_desc* desc, rmj_navmesh** out_nav) {
    if (!desc || !out_nav || desc->struct_size < sizeof(rmj_navmesh_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_nav = NULL;
    if (!desc->vertices || desc->vertex_count < 3U || !desc->polys || desc->poly_count == 0U) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (desc->link_count > 0U && !desc->links) return RMJ_ERR_INVALID_ARG;
    if (!isfinite(desc->weld_eps) || desc->weld_eps < 0.0f) return RMJ_ERR_INVALID_ARG;

    for (rmj_u32 i = 0U; i < desc->vertex_count; ++i) {
        if (!v3_safe_world(desc->vertices[i])) return RMJ_ERR_INVALID_ARG;
    }
    rmj_usize total_edges = 0U;
    for (rmj_u32 pi = 0U; pi < desc->poly_count; ++pi) {
        const rmj_nav_poly_desc* pd = &desc->polys[pi];
        if (!pd->indices || pd->index_count < 3U || pd->index_count > RMJ_NAVMESH_MAX_POLY_VERTS) {
            return RMJ_ERR_INVALID_ARG;
        }
        if (!isfinite(pd->area_cost) || pd->area_cost < 0.0f) return RMJ_ERR_INVALID_ARG;
        total_edges += (rmj_usize)pd->index_count;
        for (rmj_u32 k = 0U; k < pd->index_count; ++k) {
            if (pd->indices[k] >= desc->vertex_count) return RMJ_ERR_INVALID_ARG;
            for (rmj_u32 j = k + 1U; j < pd->index_count; ++j) {
                if (pd->indices[k] == pd->indices[j]) return RMJ_ERR_INVALID_ARG;
            }
        }
        bool has_pos = false, has_neg = false;
        rmj_f32 area2_sum = 0.0f;
        rmj_vec3 p0 = desc->vertices[pd->indices[0]];
        for (rmj_u32 k = 0U; k < pd->index_count; ++k) {
            rmj_vec3 va = desc->vertices[pd->indices[k]];
            rmj_vec3 vb = desc->vertices[pd->indices[(k + 1U) % pd->index_count]];
            rmj_vec3 vc = desc->vertices[pd->indices[(k + 2U) % pd->index_count]];
            rmj_f32 len_ab = hypotf(vb.x - va.x, vb.z - va.z);
            rmj_f32 len_bc = hypotf(vc.x - vb.x, vc.z - vb.z);
            rmj_f32 tol = len_ab * len_bc * 1e-4f;
            if (tol < 1e-7f) tol = 1e-7f;
            rmj_f32 c = cross2d_xz(va, vb, vc);
            if (c > tol) has_pos = true;
            if (c < -tol) has_neg = true;
            if (k > 0U && k + 1U < pd->index_count) {
                area2_sum += cross2d_xz(p0, va, vb);
            }
        }
        if ((has_pos && has_neg) || fabsf(area2_sum) < 1e-6f) {
            return RMJ_ERR_INVALID_ARG;
        }
    }

    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_navmesh* nav = (rmj_navmesh*)rmj_alloc_aligned(a, sizeof(*nav), _Alignof(rmj_navmesh),
                                                       RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    if (!nav) return RMJ_ERR_OUT_OF_MEMORY;
    memset(nav, 0, sizeof(*nav));
    nav->alloc = a;
    nav->vertex_count = desc->vertex_count;
    nav->poly_count = desc->poly_count;
    nav->max_obstacles = desc->max_obstacles ? desc->max_obstacles : 256U;
    nav->weld_eps = (desc->weld_eps > 0.0f) ? desc->weld_eps : 1e-3f;

    rmj_usize vb = 0U, pb = 0U, ob = 0U;
    if (!rmj_mul_size_checked((rmj_usize)nav->vertex_count, sizeof(rmj_vec3), &vb) ||
        !rmj_mul_size_checked((rmj_usize)nav->poly_count, sizeof(nav_poly), &pb) ||
        !rmj_mul_size_checked((rmj_usize)nav->max_obstacles, sizeof(nav_obstacle_slot), &ob)) {
        rmj_navmesh_destroy(nav);
        return RMJ_ERR_CAPACITY;
    }

    nav->vertices = (rmj_vec3*)rmj_alloc_aligned(a, vb, _Alignof(rmj_vec3), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    nav->polys = (nav_poly*)rmj_alloc_aligned(a, pb, _Alignof(nav_poly), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    nav->obstacles = (nav_obstacle_slot*)rmj_alloc_aligned(a, ob, _Alignof(nav_obstacle_slot),
                                                           RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    if (!nav->vertices || !nav->polys || !nav->obstacles) {
        rmj_navmesh_destroy(nav);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memcpy(nav->vertices, desc->vertices, vb);
    memset(nav->polys, 0, pb);
    memset(nav->obstacles, 0, ob);

    rmj_handle_pool_desc hpd = RMJ_DESC_INIT(rmj_handle_pool_desc);
    hpd.alloc = a; hpd.initial_capacity = nav->max_obstacles; hpd.tag = RMJ_MEM_AI;
    rmj_result hr = rmj_handle_pool_init(&nav->obs_handles, &hpd);
    if (!rmj_result_is_ok(hr)) { rmj_navmesh_destroy(nav); return hr; }

    rmj_f32 min_h_scale = FLT_MAX;
    rmj_aabb world_bounds = rmj_aabb_empty();
    for (rmj_u32 pi = 0U; pi < nav->poly_count; ++pi) {
        const rmj_nav_poly_desc* src = &desc->polys[pi];
        nav_poly* dst = &nav->polys[pi];
        dst->vert_count = src->index_count;
        dst->area_flags = src->area_flags ? src->area_flags : 1U;
        dst->area_cost = (src->area_cost > 0.0f) ? (src->area_cost < 1e-3f ? 1e-3f : src->area_cost) : 1.0f;
        if (dst->area_cost < min_h_scale) min_h_scale = dst->area_cost;
        dst->bounds = rmj_aabb_empty();
        rmj_vec3 sum = rmj_v3(0.0f, 0.0f, 0.0f);
        for (rmj_u32 k = 0U; k < src->index_count; ++k) {
            dst->vert_indices[k] = src->indices[k];
            dst->neighbors[k] = RMJ_NAV_NO_POLY;
            rmj_vec3 v = nav->vertices[src->indices[k]];
            dst->bounds = rmj_aabb_expand_point(dst->bounds, v);
            sum = rmj_v3_add(sum, v);
        }
        world_bounds = rmj_aabb_merge(world_bounds, dst->bounds);
        dst->center = rmj_v3_scale(sum, 1.0f / (rmj_f32)src->index_count);
    }

    rmj_result ar = build_adjacency_hashed(nav, total_edges);
    if (!rmj_result_is_ok(ar)) { rmj_navmesh_destroy(nav); return ar; }

    rmj_result gr = build_poly_spatial_grid(nav, world_bounds);
    if (!rmj_result_is_ok(gr)) { rmj_navmesh_destroy(nav); return gr; }

    /* Bind optional off-mesh links & build per-polygon CSR adjacency list */
    if (desc->link_count > 0U) {
        rmj_usize lb = 0U, off_b = 0U;
        if (!rmj_mul_size_checked((rmj_usize)desc->link_count, sizeof(nav_link_int), &lb) ||
            !rmj_mul_size_checked((rmj_usize)(nav->poly_count + 1U), sizeof(rmj_u32), &off_b)) {
            rmj_navmesh_destroy(nav);
            return RMJ_ERR_CAPACITY;
        }
        nav->links = (nav_link_int*)rmj_alloc_aligned(a, lb, _Alignof(nav_link_int),
                                                      RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
        nav->poly_link_offsets = (rmj_u32*)rmj_alloc_aligned(a, off_b, _Alignof(rmj_u32),
                                                             RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
        if (!nav->links || !nav->poly_link_offsets) {
            rmj_navmesh_destroy(nav);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        memset(nav->poly_link_offsets, 0, off_b);
        nav->link_count = desc->link_count;

        rmj_u32 total_refs = 0U;
        for (rmj_u32 li = 0U; li < desc->link_count; ++li) {
            const rmj_nav_link_desc* src = &desc->links[li];
            if (!v3_safe_world(src->start_pos) || !v3_safe_world(src->end_pos) ||
                !isfinite(src->radius) || !isfinite(src->cost) || src->cost < 0.0f) {
                rmj_navmesh_destroy(nav);
                return RMJ_ERR_INVALID_ARG;
            }
            rmj_f32 rad = (src->radius > 0.0f) ? src->radius : 0.5f;
            rmj_vec3 ext = rmj_v3(rad + 1.0f, 3.0f, rad + 1.0f);
            rmj_u32 sp = RMJ_NAV_NO_POLY, ep = RMJ_NAV_NO_POLY;
            if (!find_nearest_poly_raw(nav, src->start_pos, ext, NULL, &sp, NULL) ||
                !find_nearest_poly_raw(nav, src->end_pos, ext, NULL, &ep, NULL)) {
                rmj_navmesh_destroy(nav);
                return RMJ_ERR_NOT_FOUND;
            }
            nav_link_int* dst = &nav->links[li];
            dst->start_pos = src->start_pos;
            dst->end_pos = src->end_pos;
            dst->start_poly = sp;
            dst->end_poly = ep;
            dst->cost = (src->cost > 0.0f) ? src->cost : rmj_v3_dist(src->start_pos, src->end_pos);
            dst->area_flags = src->area_flags ? src->area_flags : 1U;
            dst->user_tag = src->user_tag;
            dst->bidirectional = src->bidirectional;

            nav->poly_link_offsets[sp + 1U]++;
            total_refs++;
            if (dst->bidirectional && ep != sp) {
                nav->poly_link_offsets[ep + 1U]++;
                total_refs++;
            }

            rmj_f32 center_dist = rmj_v3_dist(nav->polys[sp].center, nav->polys[ep].center);
            if (center_dist > 1e-4f) {
                rmj_f32 link_ratio = dst->cost / center_dist;
                if (link_ratio < min_h_scale) min_h_scale = link_ratio;
            }
        }

        for (rmj_u32 pi = 1U; pi <= nav->poly_count; ++pi) {
            nav->poly_link_offsets[pi] += nav->poly_link_offsets[pi - 1U];
        }
        rmj_usize idx_b = 0U;
        rmj_usize cur_b = 0U;
        if (!rmj_mul_size_checked((rmj_usize)total_refs, sizeof(rmj_u32), &idx_b) ||
            !rmj_mul_size_checked((rmj_usize)nav->poly_count, sizeof(rmj_u32), &cur_b)) {
            rmj_navmesh_destroy(nav);
            return RMJ_ERR_CAPACITY;
        }
        nav->poly_link_indices = (rmj_u32*)rmj_alloc_aligned(a, idx_b, _Alignof(rmj_u32),
                                                             RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
        rmj_u32* cursor = (rmj_u32*)rmj_alloc_aligned(a, cur_b, _Alignof(rmj_u32),
                                                      RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
        if (!nav->poly_link_indices || !cursor) {
            if (cursor) rmj_free_aligned(a, cursor, cur_b, RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
            rmj_navmesh_destroy(nav);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        nav->poly_link_count = total_refs;
        memcpy(cursor, nav->poly_link_offsets, cur_b);
        for (rmj_u32 li = 0U; li < nav->link_count; ++li) {
            const nav_link_int* lk = &nav->links[li];
            nav->poly_link_indices[cursor[lk->start_poly]++] = li;
            if (lk->bidirectional && lk->end_poly != lk->start_poly) {
                nav->poly_link_indices[cursor[lk->end_poly]++] = li;
            }
        }
        rmj_free_aligned(a, cursor, cur_b, RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
    }
    nav->heuristic_scale = (min_h_scale < FLT_MAX && min_h_scale > 0.0f) ? min_h_scale : 0.0f;

    *out_nav = nav;
    return RMJ_OK;
}

rmj_u32 rmj_navmesh_poly_count(const rmj_navmesh* nav) { return nav ? nav->poly_count : 0U; }
rmj_u32 rmj_navmesh_link_count(const rmj_navmesh* nav) { return nav ? nav->link_count : 0U; }

rmj_result rmj_nav_obstacle_add(rmj_navmesh* nav, const rmj_nav_obstacle_desc* desc, rmj_nav_obstacle_h* out_obs) {
    if (!nav || !desc || !out_obs || !v3_safe_world(desc->center) ||
        !isfinite(desc->extra_cost_mul) || desc->extra_cost_mul < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_obs = RMJ_NAV_OBSTACLE_INVALID;
    rmj_aabb b;
    if (desc->type == RMJ_NAV_OBSTACLE_CYLINDER) {
        if (!isfinite(desc->radius) || desc->radius <= 0.0f || !isfinite(desc->height)) {
            return RMJ_ERR_INVALID_ARG;
        }
        rmj_f32 hh = (desc->height > 0.0f) ? (desc->height * 0.5f) : 1.0f;
        b = rmj_aabb_from_center_extents(desc->center, rmj_v3(desc->radius, hh, desc->radius));
    } else if (desc->type == RMJ_NAV_OBSTACLE_BOX) {
        if (!v3_finite(desc->half_extents) || desc->half_extents.x <= 0.0f ||
            desc->half_extents.y <= 0.0f || desc->half_extents.z <= 0.0f) {
            return RMJ_ERR_INVALID_ARG;
        }
        b = rmj_aabb_from_center_extents(desc->center, desc->half_extents);
    } else {
        return RMJ_ERR_INVALID_ARG;
    }

    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&nav->obs_handles, &h);
    if (!rmj_result_is_ok(r) || h.index >= nav->max_obstacles) {
        if (rmj_result_is_ok(r)) (void)rmj_handle_pool_free(&nav->obs_handles, h);
        return rmj_result_is_ok(r) ? RMJ_ERR_CAPACITY : r;
    }
    nav_obstacle_slot* s = &nav->obstacles[h.index];
    s->active = true;
    s->enabled = true;
    s->handle.handle = h;
    s->desc = *desc;
    s->bounds = b;
    nav->active_obstacle_count++;
    out_obs->handle = h;
    return RMJ_OK;
}

rmj_result rmj_nav_obstacle_remove(rmj_navmesh* nav, rmj_nav_obstacle_h obs) {
    if (!nav) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&nav->obs_handles, obs.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    nav_obstacle_slot* s = &nav->obstacles[obs.handle.index];
    if (s->active && s->enabled && nav->active_obstacle_count > 0U) {
        nav->active_obstacle_count--;
    }
    s->active = false;
    s->enabled = false;
    return rmj_handle_pool_free(&nav->obs_handles, obs.handle);
}

rmj_result rmj_nav_obstacle_set_enabled(rmj_navmesh* nav, rmj_nav_obstacle_h obs, bool enabled) {
    if (!nav) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&nav->obs_handles, obs.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    nav_obstacle_slot* s = &nav->obstacles[obs.handle.index];
    if (s->enabled != enabled) {
        if (enabled) nav->active_obstacle_count++;
        else if (nav->active_obstacle_count > 0U) nav->active_obstacle_count--;
        s->enabled = enabled;
    }
    return RMJ_OK;
}

rmj_result rmj_navmesh_find_nearest_poly(const rmj_navmesh* nav,
                                         rmj_vec3 query_pos,
                                         rmj_vec3 search_half_extents,
                                         const rmj_nav_query_filter* filter,
                                         rmj_u32* out_poly,
                                         rmj_vec3* out_closest_pos) {
    if (!nav || !out_poly || !v3_safe_world(query_pos) || !v3_finite(search_half_extents) ||
        search_half_extents.x < 0.0f || search_half_extents.y < 0.0f || search_half_extents.z < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    return find_nearest_poly_raw(nav, query_pos, search_half_extents, filter, out_poly, out_closest_pos)
        ? RMJ_OK : RMJ_ERR_NOT_FOUND;
}

typedef struct astar_node {
    rmj_f32 g;
    rmj_f32 f;
    rmj_u32 parent;
    rmj_u32 parent_link; /* UINT32_MAX if normal polygon edge */
    rmj_u8  state;       /* 0=unvisited, 1=open, 2=closed */
} astar_node;

static bool heap_less(const astar_node* nodes, rmj_u32 a, rmj_u32 b) {
    if (nodes[a].f != nodes[b].f) return nodes[a].f < nodes[b].f;
    return a < b;
}

static void heap_swap(rmj_u32* heap, rmj_u32* heap_pos, rmj_u32 i, rmj_u32 j) {
    rmj_u32 pa = heap[i];
    rmj_u32 pb = heap[j];
    heap[i] = pb;
    heap[j] = pa;
    heap_pos[pa] = j;
    heap_pos[pb] = i;
}

static void heap_sift_up(rmj_u32* heap, rmj_u32* heap_pos, const astar_node* nodes, rmj_u32 idx) {
    while (idx > 0U) {
        rmj_u32 par = (idx - 1U) / 2U;
        if (!heap_less(nodes, heap[idx], heap[par])) break;
        heap_swap(heap, heap_pos, idx, par);
        idx = par;
    }
}

static bool heap_push_or_update(rmj_u32* heap, rmj_u32* heap_pos, rmj_u32* sz, rmj_u32 cap,
                                const astar_node* nodes, rmj_u32 poly) {
    rmj_u32 cur_idx = heap_pos[poly];
    if (cur_idx != UINT32_MAX) {
        heap_sift_up(heap, heap_pos, nodes, cur_idx);
        return true;
    }
    if (*sz >= cap) return false;
    rmj_u32 idx = (*sz)++;
    heap[idx] = poly;
    heap_pos[poly] = idx;
    heap_sift_up(heap, heap_pos, nodes, idx);
    return true;
}

static rmj_u32 heap_pop(rmj_u32* heap, rmj_u32* heap_pos, rmj_u32* sz, const astar_node* nodes) {
    rmj_u32 out = heap[0];
    heap_pos[out] = UINT32_MAX;
    rmj_u32 n = --(*sz);
    if (n > 0U) {
        heap[0] = heap[n];
        heap_pos[heap[0]] = 0U;
        rmj_u32 idx = 0U;
        for (;;) {
            rmj_u32 l = idx * 2U + 1U, r = l + 1U, sm = idx;
            if (l < n && heap_less(nodes, heap[l], heap[sm])) sm = l;
            if (r < n && heap_less(nodes, heap[r], heap[sm])) sm = r;
            if (sm == idx) break;
            heap_swap(heap, heap_pos, idx, sm);
            idx = sm;
        }
    }
    return out;
}

static bool get_shared_portal(const rmj_navmesh* nav, rmj_u32 pa_i, rmj_u32 pb_i,
                              rmj_vec3* out_left, rmj_vec3* out_right) {
    const nav_poly* pa = &nav->polys[pa_i];
    for (rmj_u32 e = 0U; e < pa->vert_count; ++e) {
        if (pa->neighbors[e] == pb_i) {
            rmj_vec3 v0 = nav->vertices[pa->vert_indices[e]];
            rmj_vec3 v1 = nav->vertices[pa->vert_indices[(e + 1U) % pa->vert_count]];
            /* Exact orientation for any convex pa: pa->center lies strictly on the interior side */
            if (cross2d_xz(pa->center, v0, v1) > 0.0f) {
                *out_left = v0; *out_right = v1;
            } else {
                *out_left = v1; *out_right = v0;
            }
            return true;
        }
    }
    return false;
}

static void push_wp(rmj_nav_waypoint* out, rmj_u32 max_wp, rmj_u32* cnt, bool* io_overflow,
                    rmj_vec3 pos, rmj_u32 poly, bool off_s, bool off_e, rmj_u32 tag) {
    if (*cnt > 0U && !off_s && !off_e &&
        rmj_v3_len_sq(rmj_v3_sub(out[*cnt - 1U].pos, pos)) < 1e-6f) {
        return;
    }
    if (*cnt >= max_wp) {
        if (max_wp > 0U && io_overflow) *io_overflow = true;
        return;
    }
    out[(*cnt)++] = (rmj_nav_waypoint){ pos, poly, off_s, off_e, tag };
}

static rmj_result funnel_corridor(const rmj_navmesh* nav,
                                  const rmj_u32* path, rmj_u32 seg_start, rmj_u32 seg_end,
                                  rmj_vec3 start_pt, rmj_vec3 end_pt,
                                  bool emit_start, bool emit_end,
                                  rmj_nav_waypoint* out_wp, rmj_u32 max_wp,
                                  rmj_u32* io_cnt, bool* io_overflow) {
    if (emit_start) {
        push_wp(out_wp, max_wp, io_cnt, io_overflow, start_pt, path[seg_start], false, false, 0U);
    }
    if (seg_start == seg_end) {
        if (emit_end) {
            push_wp(out_wp, max_wp, io_cnt, io_overflow, end_pt, path[seg_end], false, false, 0U);
        }
        return RMJ_OK;
    }

    rmj_u32 port_n = seg_end - seg_start;
    rmj_u32 total_p = port_n + 1U;
    rmj_vec3 stack_pl[256], stack_pr[256];
    rmj_u32 stack_pp[256];
    rmj_vec3* pl = stack_pl;
    rmj_vec3* pr = stack_pr;
    rmj_u32* pp = stack_pp;
    bool heap_alloc = (total_p > 256U);
    const rmj_allocator* a = nav->alloc;
    if (heap_alloc) {
        rmj_usize vb = 0U, ib = 0U;
        if (!rmj_mul_size_checked((rmj_usize)total_p, sizeof(rmj_vec3), &vb) ||
            !rmj_mul_size_checked((rmj_usize)total_p, sizeof(rmj_u32), &ib)) {
            return RMJ_ERR_CAPACITY;
        }
        pl = (rmj_vec3*)rmj_alloc_aligned(a, vb, _Alignof(rmj_vec3), RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
        pr = (rmj_vec3*)rmj_alloc_aligned(a, vb, _Alignof(rmj_vec3), RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
        pp = (rmj_u32*)rmj_alloc_aligned(a, ib, _Alignof(rmj_u32), RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
        if (!pl || !pr || !pp) {
            if (pl) rmj_free_aligned(a, pl, vb, RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
            if (pr) rmj_free_aligned(a, pr, vb, RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
            if (pp) rmj_free_aligned(a, pp, ib, RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
    }

    for (rmj_u32 k = 0U; k < port_n; ++k) {
        if (!get_shared_portal(nav, path[seg_start + k], path[seg_start + k + 1U], &pl[k], &pr[k])) {
            pl[k] = pr[k] = nav->polys[path[seg_start + k + 1U]].center;
        }
        pp[k] = path[seg_start + k + 1U];
    }
    pl[port_n] = pr[port_n] = end_pt;
    pp[port_n] = path[seg_end];

    rmj_vec3 apex = start_pt, left = start_pt, right = start_pt;
    rmj_u32 apex_i = 0U, left_i = 0U, right_i = 0U;
    for (rmj_u32 i = 0U; i < total_p; ++i) {
        rmj_vec3 nleft = pl[i], nright = pr[i];
        if (cross2d_xz(apex, right, nright) <= 0.0f) {
            if (v_eq_xz(apex, right) || v_eq_xz(apex, left) || cross2d_xz(apex, left, nright) > 0.0f) {
                right = nright; right_i = i;
            } else {
                push_wp(out_wp, max_wp, io_cnt, io_overflow, left, pp[left_i], false, false, 0U);
                apex = left; apex_i = left_i; left = apex; right = apex;
                left_i = apex_i; right_i = apex_i; i = apex_i; continue;
            }
        }
        if (cross2d_xz(apex, left, nleft) >= 0.0f) {
            if (v_eq_xz(apex, left) || v_eq_xz(apex, right) || cross2d_xz(apex, right, nleft) < 0.0f) {
                left = nleft; left_i = i;
            } else {
                push_wp(out_wp, max_wp, io_cnt, io_overflow, right, pp[right_i], false, false, 0U);
                apex = right; apex_i = right_i; left = apex; right = apex;
                left_i = apex_i; right_i = apex_i; i = apex_i; continue;
            }
        }
    }
    if (emit_end) {
        push_wp(out_wp, max_wp, io_cnt, io_overflow, end_pt, path[seg_end], false, false, 0U);
    }

    if (heap_alloc) {
        rmj_usize vb = (rmj_usize)total_p * sizeof(rmj_vec3);
        rmj_usize ib = (rmj_usize)total_p * sizeof(rmj_u32);
        rmj_free_aligned(a, pl, vb, RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
        rmj_free_aligned(a, pr, vb, RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
        rmj_free_aligned(a, pp, ib, RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
    }
    return RMJ_OK;
}

rmj_result rmj_navmesh_find_path(const rmj_navmesh* nav,
                                 rmj_vec3 start_pos,
                                 rmj_vec3 end_pos,
                                 const rmj_nav_query_filter* filter,
                                 rmj_nav_waypoint* out_waypoints,
                                 rmj_u32 max_waypoints,
                                 rmj_u32* out_count,
                                 rmj_f32* out_total_cost) {
    if (!nav || !out_count || !v3_safe_world(start_pos) || !v3_safe_world(end_pos)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (max_waypoints > 0U && !out_waypoints) return RMJ_ERR_INVALID_ARG;
    *out_count = 0U;
    if (out_total_cost) *out_total_cost = 0.0f;

    rmj_vec3 ext = rmj_v3(5.0f, 5.0f, 5.0f);
    rmj_u32 sp = RMJ_NAV_NO_POLY, ep = RMJ_NAV_NO_POLY;
    rmj_vec3 s_pt, e_pt;
    if (!find_nearest_poly_raw(nav, start_pos, ext, filter, &sp, &s_pt) ||
        !find_nearest_poly_raw(nav, end_pos, ext, filter, &ep, &e_pt)) {
        return RMJ_ERR_NOT_FOUND;
    }
    bool overflow = false;
    if (sp == ep) {
        rmj_f32 cost_mul = nav->polys[sp].area_cost;
        (void)eval_poly_cost(nav, sp, filter, &cost_mul);
        push_wp(out_waypoints, max_waypoints, out_count, &overflow, s_pt, sp, false, false, 0U);
        push_wp(out_waypoints, max_waypoints, out_count, &overflow, e_pt, ep, false, false, 0U);
        if (out_total_cost) *out_total_cost = rmj_v3_dist(s_pt, e_pt) * cost_mul;
        return overflow ? RMJ_ERR_CAPACITY : RMJ_OK;
    }

    const rmj_allocator* a = nav->alloc;
    rmj_u32 pc = nav->poly_count;
    astar_node* nodes = (astar_node*)rmj_alloc_aligned(a, sizeof(astar_node) * (rmj_usize)pc,
                                                       _Alignof(astar_node), RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
    rmj_u32* heap = (rmj_u32*)rmj_alloc_aligned(a, sizeof(rmj_u32) * (rmj_usize)pc,
                                                _Alignof(rmj_u32), RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
    rmj_u32* heap_pos = (rmj_u32*)rmj_alloc_aligned(a, sizeof(rmj_u32) * (rmj_usize)pc,
                                                    _Alignof(rmj_u32), RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
    rmj_u32* rev_p = (rmj_u32*)rmj_alloc_aligned(a, sizeof(rmj_u32) * (rmj_usize)pc,
                                                 _Alignof(rmj_u32), RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
    rmj_u32* rev_l = (rmj_u32*)rmj_alloc_aligned(a, sizeof(rmj_u32) * (rmj_usize)pc,
                                                 _Alignof(rmj_u32), RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
    if (!nodes || !heap || !heap_pos || !rev_p || !rev_l) {
        if (nodes)    rmj_free_aligned(a, nodes,    sizeof(astar_node) * (rmj_usize)pc, RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
        if (heap)     rmj_free_aligned(a, heap,     sizeof(rmj_u32) * (rmj_usize)pc,    RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
        if (heap_pos) rmj_free_aligned(a, heap_pos, sizeof(rmj_u32) * (rmj_usize)pc,    RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
        if (rev_p)    rmj_free_aligned(a, rev_p,    sizeof(rmj_u32) * (rmj_usize)pc,    RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
        if (rev_l)    rmj_free_aligned(a, rev_l,    sizeof(rmj_u32) * (rmj_usize)pc,    RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
        return RMJ_ERR_OUT_OF_MEMORY;
    }

    for (rmj_u32 i = 0U; i < pc; ++i) {
        nodes[i].g = FLT_MAX; nodes[i].f = FLT_MAX;
        nodes[i].parent = RMJ_NAV_NO_POLY; nodes[i].parent_link = UINT32_MAX; nodes[i].state = 0U;
        heap_pos[i] = UINT32_MAX;
    }
    rmj_vec3 goal_center = nav->polys[ep].center;
    rmj_f32 h_scale = nav->heuristic_scale;
    rmj_u32 hsz = 0U;
    nodes[sp].g = 0.0f;
    nodes[sp].f = rmj_v3_dist(nav->polys[sp].center, goal_center) * h_scale;
    nodes[sp].state = 1U;
    rmj_result res = RMJ_ERR_NOT_FOUND;
    bool internal_err = !heap_push_or_update(heap, heap_pos, &hsz, pc, nodes, sp);

    bool found = false;
    while (hsz > 0U && !internal_err) {
        rmj_u32 cur = heap_pop(heap, heap_pos, &hsz, nodes);
        nodes[cur].state = 2U;
        if (cur == ep) { found = true; break; }

        const nav_poly* cp = &nav->polys[cur];
        for (rmj_u32 e = 0U; e < cp->vert_count; ++e) {
            rmj_u32 nb = cp->neighbors[e];
            if (nb == RMJ_NAV_NO_POLY || nodes[nb].state == 2U) continue;
            rmj_f32 cost_mul = 1.0f;
            if (!eval_poly_cost(nav, nb, filter, &cost_mul)) continue;
            rmj_f32 ng = nodes[cur].g + rmj_v3_dist(cp->center, nav->polys[nb].center) * cost_mul;
            if (ng < nodes[nb].g) {
                nodes[nb].g = ng;
                nodes[nb].f = ng + rmj_v3_dist(nav->polys[nb].center, goal_center) * h_scale;
                nodes[nb].parent = cur;
                nodes[nb].parent_link = UINT32_MAX;
                nodes[nb].state = 1U;
                if (!heap_push_or_update(heap, heap_pos, &hsz, pc, nodes, nb)) {
                    internal_err = true;
                    break;
                }
            }
        }
        /* Traverse ONLY off-mesh links incident to cur via CSR adjacency */
        if (!internal_err && nav->poly_link_offsets) {
            rmj_u32 l_beg = nav->poly_link_offsets[cur];
            rmj_u32 l_end = nav->poly_link_offsets[cur + 1U];
            for (rmj_u32 ri = l_beg; ri < l_end; ++ri) {
                rmj_u32 li = nav->poly_link_indices[ri];
                const nav_link_int* lk = &nav->links[li];
                if (!filter_allows(filter, lk->area_flags)) continue;
                rmj_u32 nb = RMJ_NAV_NO_POLY;
                if (lk->start_poly == cur) nb = lk->end_poly;
                else if (lk->bidirectional && lk->end_poly == cur) nb = lk->start_poly;
                if (nb == RMJ_NAV_NO_POLY || nodes[nb].state == 2U) continue;
                if (!eval_poly_cost(nav, nb, filter, NULL)) continue;
                rmj_f32 ng = nodes[cur].g + lk->cost;
                if (ng < nodes[nb].g) {
                    nodes[nb].g = ng;
                    nodes[nb].f = ng + rmj_v3_dist(nav->polys[nb].center, goal_center) * h_scale;
                    nodes[nb].parent = cur;
                    nodes[nb].parent_link = li;
                    nodes[nb].state = 1U;
                    if (!heap_push_or_update(heap, heap_pos, &hsz, pc, nodes, nb)) {
                        internal_err = true;
                        break;
                    }
                }
            }
        }
    }

    if (internal_err) {
        res = RMJ_ERR_INTERNAL;
    } else if (found) {
        rmj_u32 len = 0U;
        for (rmj_u32 p = ep; p != RMJ_NAV_NO_POLY && len < pc; p = nodes[p].parent) {
            rev_p[len] = p;
            rev_l[len] = nodes[p].parent_link;
            len++;
        }
        for (rmj_u32 i = 0U; i < len; ++i) heap[i] = rev_p[len - 1U - i];
        rmj_u32 seg_start = 0U;
        rmj_vec3 seg_s_pt = s_pt;
        bool seg_emit_start = true;
        res = RMJ_OK;
        for (rmj_u32 i = 1U; i < len; ++i) {
            rmj_u32 link_idx = rev_l[len - 1U - i];
            if (link_idx != UINT32_MAX) {
                const nav_link_int* lk = &nav->links[link_idx];
                bool fwd_lk = (lk->start_poly == heap[i - 1U]);
                rmj_vec3 ls = fwd_lk ? lk->start_pos : lk->end_pos;
                rmj_vec3 le = fwd_lk ? lk->end_pos : lk->start_pos;
                rmj_result fr = funnel_corridor(nav, heap, seg_start, i - 1U, seg_s_pt, ls,
                                                seg_emit_start, false,
                                                out_waypoints, max_waypoints, out_count, &overflow);
                if (!rmj_result_is_ok(fr)) { res = fr; break; }
                push_wp(out_waypoints, max_waypoints, out_count, &overflow, ls, heap[i - 1U], true, false, lk->user_tag);
                push_wp(out_waypoints, max_waypoints, out_count, &overflow, le, heap[i], false, true, lk->user_tag);
                seg_start = i;
                seg_s_pt = le;
                seg_emit_start = false;
            }
        }
        if (rmj_result_is_ok(res)) {
            res = funnel_corridor(nav, heap, seg_start, len - 1U, seg_s_pt, e_pt,
                                  seg_emit_start, true,
                                  out_waypoints, max_waypoints, out_count, &overflow);
        }
        if (rmj_result_is_ok(res)) {
            if (out_total_cost) *out_total_cost = nodes[ep].g;
            if (overflow) res = RMJ_ERR_CAPACITY;
        }
    }

    rmj_free_aligned(a, nodes,    sizeof(astar_node) * (rmj_usize)pc, RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
    rmj_free_aligned(a, heap,     sizeof(rmj_u32) * (rmj_usize)pc,    RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
    rmj_free_aligned(a, heap_pos, sizeof(rmj_u32) * (rmj_usize)pc,    RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
    rmj_free_aligned(a, rev_p,    sizeof(rmj_u32) * (rmj_usize)pc,    RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
    rmj_free_aligned(a, rev_l,    sizeof(rmj_u32) * (rmj_usize)pc,    RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
    return res;
}

rmj_result rmj_navmesh_raycast(const rmj_navmesh* nav,
                               rmj_vec3 start_pos,
                               rmj_vec3 end_pos,
                               const rmj_nav_query_filter* filter,
                               rmj_nav_ray_hit* out_hit) {
    if (!nav || !out_hit || !v3_safe_world(start_pos) || !v3_safe_world(end_pos)) {
        return RMJ_ERR_INVALID_ARG;
    }
    memset(out_hit, 0, sizeof(*out_hit));
    out_hit->last_poly = RMJ_NAV_NO_POLY;
    out_hit->t = 1.0f;
    out_hit->point = end_pos;

    rmj_vec3 ext = rmj_v3(2.0f, 3.0f, 2.0f);
    rmj_u32 cur = RMJ_NAV_NO_POLY;
    rmj_vec3 cur_pt;
    if (!find_nearest_poly_raw(nav, start_pos, ext, filter, &cur, &cur_pt)) {
        out_hit->hit = true;
        out_hit->t = 0.0f;
        out_hit->point = start_pos;
        return RMJ_OK;
    }

    rmj_u32 prev = RMJ_NAV_NO_POLY;
    rmj_vec3 d = rmj_v3_sub(end_pos, start_pos);
    if (d.x * d.x + d.z * d.z <= 1e-12f) {
        out_hit->last_poly = cur;
        out_hit->hit = false;
        out_hit->t = 1.0f;
        out_hit->point = end_pos;
        return RMJ_OK;
    }

    for (rmj_u32 step = 0U; step < nav->poly_count + 4U; ++step) {
        out_hit->last_poly = cur;
        if (point_in_poly_xz(nav, &nav->polys[cur], end_pos, 1e-4f)) {
            out_hit->hit = false;
            out_hit->t = 1.0f;
            out_hit->point = end_pos;
            return RMJ_OK;
        }
        const nav_poly* p = &nav->polys[cur];
        rmj_f32 best_t = FLT_MAX;
        rmj_u32 exit_edge = UINT32_MAX;
        rmj_vec3 hit_n = rmj_v3(0.0f, 1.0f, 0.0f);
        for (rmj_u32 e = 0U; e < p->vert_count; ++e) {
            if (p->neighbors[e] == prev && prev != RMJ_NAV_NO_POLY) continue;
            rmj_vec3 a = nav->vertices[p->vert_indices[e]];
            rmj_vec3 b = nav->vertices[p->vert_indices[(e + 1U) % p->vert_count]];
            rmj_vec3 s = rmj_v3_sub(b, a);
            /* Only test exit edges whose outward XZ normal aligns with ray direction d */
            rmj_vec3 out_n = rmj_v3(-s.z, 0.0f, s.x);
            rmj_vec3 mid = rmj_v3_scale(rmj_v3_add(a, b), 0.5f);
            if (out_n.x * (mid.x - p->center.x) + out_n.z * (mid.z - p->center.z) < 0.0f) {
                out_n = rmj_v3_neg(out_n);
            }
            if (out_n.x * d.x + out_n.z * d.z <= 1e-8f) continue;

            rmj_f32 denom = d.x * s.z - d.z * s.x;
            if (fabsf(denom) < 1e-8f) continue;
            rmj_vec3 q = rmj_v3_sub(a, start_pos);
            rmj_f32 t = (q.x * s.z - q.z * s.x) / denom;
            rmj_f32 u = (q.x * d.z - q.z * d.x) / denom;
            if (t >= -1e-4f && t <= 1.0001f && u >= -1e-4f && u <= 1.0001f && t < best_t) {
                best_t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
                exit_edge = e;
                rmj_vec3 inv_n = rmj_v3_neg(out_n);
                hit_n = (rmj_v3_len_sq(inv_n) > 1e-8f) ? rmj_v3_norm(inv_n) : rmj_v3(0.0f, 1.0f, 0.0f);
            }
        }
        if (exit_edge == UINT32_MAX) {
            out_hit->hit = true;
            out_hit->t = best_t < FLT_MAX ? best_t : 0.0f;
            out_hit->point = cur_pt;
            return RMJ_OK;
        }
        rmj_vec3 hit_pt = rmj_v3_add(start_pos, rmj_v3_scale(d, best_t));
        rmj_u32 nb = p->neighbors[exit_edge];
        if (nb == RMJ_NAV_NO_POLY || !eval_poly_cost(nav, nb, filter, NULL)) {
            out_hit->hit = true;
            out_hit->t = best_t;
            out_hit->point = hit_pt;
            out_hit->normal = hit_n;
            return RMJ_OK;
        }
        cur_pt = hit_pt;
        prev = cur;
        cur = nb;
    }
    out_hit->hit = true;
    out_hit->point = cur_pt;
    return RMJ_OK;
}
