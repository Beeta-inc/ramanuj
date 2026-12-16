#include "ramanuj/render/bvh.h"
#include "ramanuj/core/alloc.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/core/log.h"
#include <pthread.h>
#include <stdio.h>
#include <string.h>

static rmj_aabb tri_bounds(const rmj_rt_triangle* t) {
    rmj_aabb b = rmj_aabb_empty();
    b = rmj_aabb_expand_pt(b, t->v0);
    b = rmj_aabb_expand_pt(b, t->v1);
    b = rmj_aabb_expand_pt(b, t->v2);
    return b;
}

static rmj_vec3 tri_centroid(const rmj_rt_triangle* t) {
    return (rmj_vec3){
        (t->v0.x + t->v1.x + t->v2.x) * (1.0f / 3.0f),
        (t->v0.y + t->v1.y + t->v2.y) * (1.0f / 3.0f),
        (t->v0.z + t->v1.z + t->v2.z) * (1.0f / 3.0f)
    };
}

static inline f32 vec3_axis(rmj_vec3 v, int axis) {
    return axis == 0 ? v.x : (axis == 1 ? v.y : v.z);
}

static void update_node_bounds(rmj_bvh* bvh, u32 node_idx) {
    rmj_bvh_node* node = &bvh->nodes[node_idx];
    rmj_aabb b = rmj_aabb_empty();
    for (u32 i = 0; i < node->tri_count; ++i) {
        const rmj_rt_triangle* t = &bvh->tris[bvh->tri_indices[node->left_first + i]];
        b = rmj_aabb_expand_pt(b, t->v0);
        b = rmj_aabb_expand_pt(b, t->v1);
        b = rmj_aabb_expand_pt(b, t->v2);
    }
    node->bounds = b;
}

#define SAH_BINS 8

static f32 find_best_split(const rmj_bvh* bvh, const rmj_bvh_node* node, int* out_axis, f32* out_split_pos) {
    f32 best_cost = 1e30f;
    *out_axis = 0;
    *out_split_pos = 0.0f;

    for (int axis = 0; axis < 3; ++axis) {
        f32 cmin = 1e30f, cmax = -1e30f;
        for (u32 i = 0; i < node->tri_count; ++i) {
            rmj_vec3 c = tri_centroid(&bvh->tris[bvh->tri_indices[node->left_first + i]]);
            f32 p = vec3_axis(c, axis);
            if (p < cmin) cmin = p;
            if (p > cmax) cmax = p;
        }
        if (cmax - cmin < 1e-5f) continue;

        rmj_aabb bin_bounds[SAH_BINS];
        u32 bin_counts[SAH_BINS];
        for (int b = 0; b < SAH_BINS; ++b) {
            bin_bounds[b] = rmj_aabb_empty();
            bin_counts[b] = 0;
        }

        f32 scale = (f32)SAH_BINS / (cmax - cmin);
        for (u32 i = 0; i < node->tri_count; ++i) {
            const rmj_rt_triangle* t = &bvh->tris[bvh->tri_indices[node->left_first + i]];
            f32 p = vec3_axis(tri_centroid(t), axis);
            int bin = (int)((p - cmin) * scale);
            if (bin >= SAH_BINS) bin = SAH_BINS - 1;
            if (bin < 0) bin = 0;
            bin_counts[bin]++;
            bin_bounds[bin] = rmj_aabb_merge(bin_bounds[bin], tri_bounds(t));
        }

        rmj_aabb left_box[SAH_BINS - 1];
        rmj_aabb right_box[SAH_BINS - 1];
        u32 left_cnt[SAH_BINS - 1];
        u32 right_cnt[SAH_BINS - 1];

        rmj_aabb lb = rmj_aabb_empty(), rb = rmj_aabb_empty();
        u32 lc = 0, rc = 0;
        for (int i = 0; i < SAH_BINS - 1; ++i) {
            lc += bin_counts[i];
            lb = rmj_aabb_merge(lb, bin_bounds[i]);
            left_cnt[i] = lc;
            left_box[i] = lb;

            int ri = SAH_BINS - 1 - i;
            rc += bin_counts[ri];
            rb = rmj_aabb_merge(rb, bin_bounds[ri]);
            right_cnt[ri - 1] = rc;
            right_box[ri - 1] = rb;
        }

        f32 bin_width = (cmax - cmin) / (f32)SAH_BINS;
        for (int i = 0; i < SAH_BINS - 1; ++i) {
            if (left_cnt[i] == 0 || right_cnt[i] == 0) continue;
            f32 cost = (f32)left_cnt[i] * rmj_aabb_surface_area(left_box[i]) +
                       (f32)right_cnt[i] * rmj_aabb_surface_area(right_box[i]);
            if (cost < best_cost) {
                best_cost = cost;
                *out_axis = axis;
                *out_split_pos = cmin + bin_width * (f32)(i + 1);
            }
        }
    }
    return best_cost;
}

static void subdivide_bvh(rmj_bvh* bvh, u32 node_idx) {
    rmj_bvh_node* node = &bvh->nodes[node_idx];
    if (node->tri_count <= 2) return;

    int axis = 0;
    f32 split_pos = 0.0f;
    f32 split_cost = find_best_split(bvh, node, &axis, &split_pos);
    f32 parent_cost = (f32)node->tri_count * rmj_aabb_surface_area(node->bounds);
    if (split_cost >= parent_cost) return;

    u32 i = node->left_first;
    u32 j = i + node->tri_count - 1;
    while (i <= j) {
        rmj_vec3 c = tri_centroid(&bvh->tris[bvh->tri_indices[i]]);
        if (vec3_axis(c, axis) < split_pos) {
            i++;
        } else {
            u32 tmp = bvh->tri_indices[i];
            bvh->tri_indices[i] = bvh->tri_indices[j];
            bvh->tri_indices[j] = tmp;
            if (j == 0) break;
            j--;
        }
    }

    u32 left_count = i - node->left_first;
    if (left_count == 0 || left_count == node->tri_count) return;

    if (bvh->node_count + 2 > bvh->node_capacity) return;

    u32 left_idx = bvh->node_count++;
    u32 right_idx = bvh->node_count++;

    bvh->nodes[left_idx].left_first = node->left_first;
    bvh->nodes[left_idx].tri_count = left_count;

    bvh->nodes[right_idx].left_first = i;
    bvh->nodes[right_idx].tri_count = node->tri_count - left_count;

    node->left_first = left_idx;
    node->tri_count = 0;

    update_node_bounds(bvh, left_idx);
    update_node_bounds(bvh, right_idx);

    subdivide_bvh(bvh, left_idx);
    subdivide_bvh(bvh, right_idx);
}

bool rmj_bvh_build(rmj_bvh* bvh, const rmj_rt_triangle* tris, u32 tri_count) {
    if (!bvh) return false;
    memset(bvh, 0, sizeof(*bvh));
    if (!tris || tri_count == 0) return true;

    bvh->tris = (rmj_rt_triangle*)rmj_alloc(RMJ_MEM_BVH, sizeof(rmj_rt_triangle) * tri_count);
    bvh->tri_indices = (u32*)rmj_alloc(RMJ_MEM_BVH, sizeof(u32) * tri_count);
    bvh->node_capacity = tri_count * 2 + 1;
    bvh->nodes = (rmj_bvh_node*)rmj_calloc(RMJ_MEM_BVH, bvh->node_capacity, sizeof(rmj_bvh_node));
    if (!bvh->tris || !bvh->tri_indices || !bvh->nodes) {
        rmj_bvh_destroy(bvh);
        return false;
    }

    memcpy(bvh->tris, tris, sizeof(rmj_rt_triangle) * tri_count);
    for (u32 i = 0; i < tri_count; ++i) bvh->tri_indices[i] = i;
    bvh->tri_count = tri_count;

    bvh->node_count = 1;
    bvh->nodes[0].left_first = 0;
    bvh->nodes[0].tri_count = tri_count;
    update_node_bounds(bvh, 0);
    subdivide_bvh(bvh, 0);

    return true;
}

void rmj_bvh_destroy(rmj_bvh* bvh) {
    if (!bvh) return;
    rmj_free(RMJ_MEM_BVH, bvh->tris);
    rmj_free(RMJ_MEM_BVH, bvh->tri_indices);
    rmj_free(RMJ_MEM_BVH, bvh->nodes);
    memset(bvh, 0, sizeof(*bvh));
}

static inline f32 intersect_aabb_dist(rmj_aabb b, rmj_vec3 orig, rmj_vec3 inv_dir, f32 t_min, f32 t_max) {
    f32 tx1 = (b.min.x - orig.x) * inv_dir.x;
    f32 tx2 = (b.max.x - orig.x) * inv_dir.x;
    f32 tmin = RMJ_MAX(t_min, RMJ_MIN(tx1, tx2));
    f32 tmax = RMJ_MIN(t_max, RMJ_MAX(tx1, tx2));

    f32 ty1 = (b.min.y - orig.y) * inv_dir.y;
    f32 ty2 = (b.max.y - orig.y) * inv_dir.y;
    tmin = RMJ_MAX(tmin, RMJ_MIN(ty1, ty2));
    tmax = RMJ_MIN(tmax, RMJ_MAX(ty1, ty2));

    f32 tz1 = (b.min.z - orig.z) * inv_dir.z;
    f32 tz2 = (b.max.z - orig.z) * inv_dir.z;
    tmin = RMJ_MAX(tmin, RMJ_MIN(tz1, tz2));
    tmax = RMJ_MIN(tmax, RMJ_MAX(tz1, tz2));

    return (tmax >= tmin) ? tmin : 1e30f;
}

static inline bool intersect_tri(
    const rmj_rt_triangle* tri,
    rmj_vec3 orig,
    rmj_vec3 dir,
    f32 t_min,
    f32 t_max,
    f32* out_t,
    f32* out_u,
    f32* out_v
) {
    rmj_vec3 e1 = rmj_v3_sub(tri->v1, tri->v0);
    rmj_vec3 e2 = rmj_v3_sub(tri->v2, tri->v0);
    rmj_vec3 h = rmj_v3_cross(dir, e2);
    f32 a = rmj_v3_dot(e1, h);
    if (fabsf(a) < 1e-7f) return false;
    f32 f = 1.0f / a;
    rmj_vec3 s = rmj_v3_sub(orig, tri->v0);
    f32 u = f * rmj_v3_dot(s, h);
    if (u < 0.0f || u > 1.0f) return false;
    rmj_vec3 q = rmj_v3_cross(s, e1);
    f32 v = f * rmj_v3_dot(dir, q);
    if (v < 0.0f || u + v > 1.0f) return false;
    f32 t = f * rmj_v3_dot(e2, q);
    if (t < t_min || t > t_max) return false;
    *out_t = t;
    *out_u = u;
    *out_v = v;
    return true;
}

rmj_ray_hit rmj_bvh_intersect(const rmj_bvh* bvh, rmj_ray ray) {
    rmj_ray_hit hit;
    memset(&hit, 0, sizeof(hit));
    hit.t = ray.t_max;
    if (!bvh || bvh->node_count == 0) return hit;

    rmj_vec3 inv_dir = {
        fabsf(ray.dir.x) > 1e-8f ? 1.0f / ray.dir.x : 1e8f,
        fabsf(ray.dir.y) > 1e-8f ? 1.0f / ray.dir.y : 1e8f,
        fabsf(ray.dir.z) > 1e-8f ? 1.0f / ray.dir.z : 1e8f
    };

    u32 stack[64];
    u32 sp = 0;
    stack[sp++] = 0;

    while (sp > 0) {
        u32 idx = stack[--sp];
        const rmj_bvh_node* node = &bvh->nodes[idx];
        if (intersect_aabb_dist(node->bounds, ray.origin, inv_dir, ray.t_min, hit.t) >= 1e29f) {
            continue;
        }
        if (node->tri_count > 0) {
            for (u32 i = 0; i < node->tri_count; ++i) {
                u32 tidx = bvh->tri_indices[node->left_first + i];
                const rmj_rt_triangle* tri = &bvh->tris[tidx];
                f32 t, u, v;
                if (intersect_tri(tri, ray.origin, ray.dir, ray.t_min, hit.t, &t, &u, &v)) {
                    hit.hit = true;
                    hit.t = t;
                    hit.u = u;
                    hit.v = v;
                    hit.tri_index = tidx;
                    hit.material_id = tri->material_id;
                }
            }
        } else if (sp + 2 <= 64) {
            u32 c0 = node->left_first;
            u32 c1 = c0 + 1;
            f32 d0 = intersect_aabb_dist(bvh->nodes[c0].bounds, ray.origin, inv_dir, ray.t_min, hit.t);
            f32 d1 = intersect_aabb_dist(bvh->nodes[c1].bounds, ray.origin, inv_dir, ray.t_min, hit.t);
            if (d0 < d1) {
                if (d1 < 1e29f) stack[sp++] = c1;
                if (d0 < 1e29f) stack[sp++] = c0;
            } else {
                if (d0 < 1e29f) stack[sp++] = c0;
                if (d1 < 1e29f) stack[sp++] = c1;
            }
        }
    }

    if (hit.hit) {
        const rmj_rt_triangle* tri = &bvh->tris[hit.tri_index];
        f32 w = 1.0f - hit.u - hit.v;
        hit.pos = rmj_v3_add(ray.origin, rmj_v3_scale(ray.dir, hit.t));
        rmj_vec3 n = rmj_v3_add(
            rmj_v3_scale(tri->n0, w),
            rmj_v3_add(rmj_v3_scale(tri->n1, hit.u), rmj_v3_scale(tri->n2, hit.v))
        );
        if (rmj_v3_len_sq(n) < 1e-6f) {
            n = rmj_v3_cross(rmj_v3_sub(tri->v1, tri->v0), rmj_v3_sub(tri->v2, tri->v0));
        }
        hit.normal = rmj_v3_norm(n);
        if (rmj_v3_dot(hit.normal, ray.dir) > 0.0f) {
            hit.normal = rmj_v3_scale(hit.normal, -1.0f);
        }
    }
    return hit;
}

bool rmj_bvh_occluded(const rmj_bvh* bvh, rmj_ray ray) {
    if (!bvh || bvh->node_count == 0) return false;
    rmj_vec3 inv_dir = {
        fabsf(ray.dir.x) > 1e-8f ? 1.0f / ray.dir.x : 1e8f,
        fabsf(ray.dir.y) > 1e-8f ? 1.0f / ray.dir.y : 1e8f,
        fabsf(ray.dir.z) > 1e-8f ? 1.0f / ray.dir.z : 1e8f
    };

    u32 stack[64];
    u32 sp = 0;
    stack[sp++] = 0;

    while (sp > 0) {
        u32 idx = stack[--sp];
        const rmj_bvh_node* node = &bvh->nodes[idx];
        if (intersect_aabb_dist(node->bounds, ray.origin, inv_dir, ray.t_min, ray.t_max) >= 1e29f) {
            continue;
        }
        if (node->tri_count > 0) {
            for (u32 i = 0; i < node->tri_count; ++i) {
                const rmj_rt_triangle* tri = &bvh->tris[bvh->tri_indices[node->left_first + i]];
                f32 t, u, v;
                if (intersect_tri(tri, ray.origin, ray.dir, ray.t_min, ray.t_max, &t, &u, &v)) {
                    return true;
                }
            }
        } else if (sp + 2 <= 64) {
            stack[sp++] = node->left_first;
            stack[sp++] = node->left_first + 1;
        }
    }
    return false;
}

/* ============================================================================
 * Progressive Monte Carlo Path Tracer
 * ============================================================================ */

bool rmj_pathtracer_init(rmj_pathtracer* pt, u32 width, u32 height, u32 max_bounces) {
    if (!pt || width == 0 || height == 0) return false;
    memset(pt, 0, sizeof(*pt));
    pt->width = width;
    pt->height = height;
    pt->max_bounces = max_bounces ? max_bounces : 5;
    size_t count = (size_t)width * (size_t)height;
    pt->accum_hdr = (rmj_vec4*)rmj_calloc(RMJ_MEM_BVH, count, sizeof(rmj_vec4));
    pt->rgba8_out = (u8*)rmj_calloc(RMJ_MEM_BVH, count * 4, 1);
    if (!pt->accum_hdr || !pt->rgba8_out) {
        rmj_pathtracer_destroy(pt);
        return false;
    }
    rmj_rng_seed(&pt->rng, 0x1337BEEFCAFEBABEULL);
    return true;
}

void rmj_pathtracer_resize(rmj_pathtracer* pt, u32 width, u32 height) {
    if (!pt || width == 0 || height == 0) return;
    if (pt->width == width && pt->height == height) return;
    rmj_free(RMJ_MEM_BVH, pt->accum_hdr);
    rmj_free(RMJ_MEM_BVH, pt->rgba8_out);
    pt->width = width;
    pt->height = height;
    pt->sample_count = 0;
    size_t count = (size_t)width * (size_t)height;
    pt->accum_hdr = (rmj_vec4*)rmj_calloc(RMJ_MEM_BVH, count, sizeof(rmj_vec4));
    pt->rgba8_out = (u8*)rmj_calloc(RMJ_MEM_BVH, count * 4, 1);
}

void rmj_pathtracer_reset(rmj_pathtracer* pt) {
    if (!pt) return;
    pt->sample_count = 0;
    if (pt->accum_hdr) {
        memset(pt->accum_hdr, 0, sizeof(rmj_vec4) * (size_t)pt->width * (size_t)pt->height);
    }
}

void rmj_pathtracer_destroy(rmj_pathtracer* pt) {
    if (!pt) return;
    rmj_free(RMJ_MEM_BVH, pt->accum_hdr);
    rmj_free(RMJ_MEM_BVH, pt->rgba8_out);
    memset(pt, 0, sizeof(*pt));
}

static void make_onb(rmj_vec3 n, rmj_vec3* t, rmj_vec3* b) {
    rmj_vec3 up = fabsf(n.y) < 0.99f ? rmj_v3(0.0f, 1.0f, 0.0f) : rmj_v3(1.0f, 0.0f, 0.0f);
    *t = rmj_v3_norm(rmj_v3_cross(up, n));
    *b = rmj_v3_cross(n, *t);
}

static rmj_vec3 sample_cosine_hemisphere(rmj_vec3 n, rmj_rng* rng) {
    f32 r1 = rmj_rng_f32(rng);
    f32 r2 = rmj_rng_f32(rng);
    f32 phi = 2.0f * RMJ_PI * r1;
    f32 r = sqrtf(r2);
    f32 x = r * cosf(phi);
    f32 y = r * sinf(phi);
    f32 z = sqrtf(RMJ_MAX(0.0f, 1.0f - r2));
    rmj_vec3 t, b;
    make_onb(n, &t, &b);
    return rmj_v3_norm(rmj_v3_add(
        rmj_v3_add(rmj_v3_scale(t, x), rmj_v3_scale(b, y)),
        rmj_v3_scale(n, z)
    ));
}

static rmj_vec3 reflect_vec(rmj_vec3 v, rmj_vec3 n) {
    return rmj_v3_sub(v, rmj_v3_scale(n, 2.0f * rmj_v3_dot(v, n)));
}

static rmj_vec3 sky_radiance(rmj_vec3 dir) {
    f32 t = 0.5f * (dir.y + 1.0f);
    rmj_vec3 horizon = {0.58f, 0.72f, 0.88f};
    rmj_vec3 zenith  = {0.14f, 0.28f, 0.55f};
    rmj_vec3 c = rmj_v3_lerp(horizon, zenith, RMJ_CLAMP(t, 0.0f, 1.0f));
    /* Subtle sun disk */
    rmj_vec3 sun_dir = rmj_v3_norm(rmj_v3(0.45f, 0.72f, 0.52f));
    f32 sun_dot = RMJ_MAX(0.0f, rmj_v3_dot(dir, sun_dir));
    if (sun_dot > 0.996f) {
        c = rmj_v3_add(c, rmj_v3(12.0f, 10.5f, 8.5f));
    }
    return c;
}

static rmj_vec3 aces_tonemap(rmj_vec3 x) {
    const f32 a = 2.51f, b = 0.03f, c = 2.43f, d = 0.59f, e = 0.14f;
    rmj_vec3 r = {
        (x.x * (a * x.x + b)) / (x.x * (c * x.x + d) + e),
        (x.y * (a * x.y + b)) / (x.y * (c * x.y + d) + e),
        (x.z * (a * x.z + b)) / (x.z * (c * x.z + d) + e)
    };
    return (rmj_vec3){
        RMJ_CLAMP(r.x, 0.0f, 1.0f),
        RMJ_CLAMP(r.y, 0.0f, 1.0f),
        RMJ_CLAMP(r.z, 0.0f, 1.0f)
    };
}

static u8 linear_to_srgb_u8(f32 c) {
    c = RMJ_CLAMP(c, 0.0f, 1.0f);
    f32 s = (c <= 0.0031308f) ? (12.92f * c) : (1.055f * powf(c, 1.0f / 2.4f) - 0.055f);
    return (u8)RMJ_CLAMP((int)(s * 255.0f + 0.5f), 0, 255);
}

static rmj_vec3 trace_path(
    const rmj_bvh* bvh,
    const rmj_material* materials,
    u32 material_count,
    const rmj_pt_light* lights,
    u32 light_count,
    rmj_ray ray,
    u32 max_bounces,
    bool rt_direct_only,
    rmj_rng* rng
) {
    rmj_vec3 radiance = {0.0f, 0.0f, 0.0f};
    rmj_vec3 throughput = {1.0f, 1.0f, 1.0f};

    u32 bounces = rt_direct_only ? 2 : max_bounces;
    for (u32 depth = 0; depth < bounces; ++depth) {
        rmj_ray_hit hit = rmj_bvh_intersect(bvh, ray);
        if (!hit.hit) {
            radiance = rmj_v3_add(radiance, rmj_v3_mul(throughput, sky_radiance(ray.dir)));
            break;
        }

        rmj_material mat = {
            .albedo = {0.75f, 0.75f, 0.75f},
            .roughness = 0.6f,
            .emission = {0.0f, 0.0f, 0.0f},
            .metallic = 0.0f,
            .ior = 1.5f,
            .transmission = 0.0f
        };
        if (materials && hit.material_id < material_count) {
            mat = materials[hit.material_id];
        }

        radiance = rmj_v3_add(radiance, rmj_v3_mul(throughput, mat.emission));

        /* Direct light sampling (Next-Event Estimation) */
        if (lights && light_count > 0) {
            u32 li = (u32)(rmj_rng_f32(rng) * (f32)light_count);
            if (li >= light_count) li = light_count - 1;
            const rmj_pt_light* lgt = &lights[li];

            rmj_vec3 jitter = {
                (rmj_rng_f32(rng) - 0.5f) * lgt->radius,
                (rmj_rng_f32(rng) - 0.5f) * lgt->radius,
                (rmj_rng_f32(rng) - 0.5f) * lgt->radius
            };
            rmj_vec3 lpos = rmj_v3_add(lgt->pos, jitter);
            rmj_vec3 to_l = rmj_v3_sub(lpos, hit.pos);
            f32 dist2 = RMJ_MAX(0.01f, rmj_v3_len_sq(to_l));
            f32 dist = sqrtf(dist2);
            rmj_vec3 ldir = rmj_v3_scale(to_l, 1.0f / dist);
            f32 ndotl = rmj_v3_dot(hit.normal, ldir);
            if (ndotl > 0.0f) {
                rmj_ray sray = {
                    .origin = rmj_v3_add(hit.pos, rmj_v3_scale(hit.normal, 1e-3f)),
                    .dir = ldir,
                    .t_min = 1e-3f,
                    .t_max = dist - 1e-3f
                };
                if (!rmj_bvh_occluded(bvh, sray)) {
                    rmj_vec3 brdf = rmj_v3_scale(mat.albedo, (1.0f - mat.metallic * 0.7f) / RMJ_PI);
                    f32 atten = (lgt->intensity * (f32)light_count) / dist2;
                    rmj_vec3 dl = rmj_v3_mul(brdf, rmj_v3_scale(lgt->color, atten * ndotl));
                    radiance = rmj_v3_add(radiance, rmj_v3_mul(throughput, dl));
                }
            }
        }

        if (rt_direct_only && depth == 0 && mat.roughness > 0.35f && mat.metallic < 0.3f) {
            /* Fast RT mode stops diffuse surfaces after direct shadow pass, bounces glossy/metallic */
            break;
        }

        /* Sample next bounce direction */
        rmj_vec3 refl = reflect_vec(ray.dir, hit.normal);
        f32 spec_prob = RMJ_CLAMP(mat.metallic + (1.0f - mat.roughness) * 0.4f, 0.05f, 0.95f);
        rmj_vec3 next_dir;
        if (rmj_rng_f32(rng) < spec_prob) {
            rmj_vec3 fuzz = sample_cosine_hemisphere(hit.normal, rng);
            next_dir = rmj_v3_norm(rmj_v3_lerp(refl, fuzz, mat.roughness * mat.roughness));
            if (rmj_v3_dot(next_dir, hit.normal) <= 0.0f) {
                next_dir = sample_cosine_hemisphere(hit.normal, rng);
            }
            throughput = rmj_v3_mul(throughput, rmj_v3_lerp(rmj_v3(0.95f, 0.95f, 0.95f), mat.albedo, mat.metallic));
        } else {
            next_dir = sample_cosine_hemisphere(hit.normal, rng);
            throughput = rmj_v3_mul(throughput, mat.albedo);
        }

        /* Russian Roulette after bounce 2 */
        if (depth >= 2) {
            f32 p = RMJ_MAX(throughput.x, RMJ_MAX(throughput.y, throughput.z));
            p = RMJ_CLAMP(p, 0.05f, 0.95f);
            if (rmj_rng_f32(rng) > p) break;
            throughput = rmj_v3_scale(throughput, 1.0f / p);
        }

        ray.origin = rmj_v3_add(hit.pos, rmj_v3_scale(hit.normal, 1e-3f));
        ray.dir = next_dir;
        ray.t_min = 1e-3f;
        ray.t_max = 1e6f;
    }

    return radiance;
}

typedef struct pt_worker_ctx {
    rmj_pathtracer* pt;
    const rmj_bvh* bvh;
    const rmj_material* materials;
    u32 material_count;
    const rmj_pt_light* lights;
    u32 light_count;
    const rmj_pt_camera* cam;
    bool rt_direct_only;
    f32 half_w;
    f32 half_h;
    f32 inv_n;
    u32 y_start;
    u32 y_end;
} pt_worker_ctx;

static void* pt_worker_fn(void* arg) {
    pt_worker_ctx* c = (pt_worker_ctx*)arg;
    rmj_pathtracer* pt = c->pt;
    rmj_rng rng;
    u64 seed_base = ((u64)pt->sample_count * 0x9E3779B97F4A7C15ULL) ^ ((u64)c->y_start * 0xBF58476D1CE4E5B9ULL);
    rmj_rng_seed(&rng, seed_base ? seed_base : 1ULL);

    for (u32 y = c->y_start; y < c->y_end; ++y) {
        for (u32 x = 0; x < pt->width; ++x) {
            f32 jx = rmj_rng_f32(&rng);
            f32 jy = rmj_rng_f32(&rng);
            f32 u = (((f32)x + jx) / (f32)pt->width) * 2.0f - 1.0f;
            f32 v = 1.0f - (((f32)y + jy) / (f32)pt->height) * 2.0f;

            rmj_vec3 dir = rmj_v3_norm(rmj_v3_add(
                c->cam->forward,
                rmj_v3_add(
                    rmj_v3_scale(c->cam->right, u * c->half_w),
                    rmj_v3_scale(c->cam->up, v * c->half_h)
                )
            ));

            rmj_ray r = {c->cam->pos, dir, 1e-3f, 1e6f};
            rmj_vec3 sample_rgb = trace_path(
                c->bvh, c->materials, c->material_count, c->lights, c->light_count,
                r, pt->max_bounces, c->rt_direct_only, &rng
            );

            size_t idx = (size_t)y * pt->width + x;
            rmj_vec4 acc = pt->accum_hdr[idx];
            acc.x += (sample_rgb.x - acc.x) * c->inv_n;
            acc.y += (sample_rgb.y - acc.y) * c->inv_n;
            acc.z += (sample_rgb.z - acc.z) * c->inv_n;
            acc.w = 1.0f;
            pt->accum_hdr[idx] = acc;

            rmj_vec3 tm = aces_tonemap((rmj_vec3){acc.x, acc.y, acc.z});
            pt->rgba8_out[idx * 4 + 0] = linear_to_srgb_u8(tm.x);
            pt->rgba8_out[idx * 4 + 1] = linear_to_srgb_u8(tm.y);
            pt->rgba8_out[idx * 4 + 2] = linear_to_srgb_u8(tm.z);
            pt->rgba8_out[idx * 4 + 3] = 255;
        }
    }
    return NULL;
}

void rmj_pathtracer_render_sample(
    rmj_pathtracer* pt,
    const rmj_bvh* bvh,
    const rmj_material* materials,
    u32 material_count,
    const rmj_pt_light* lights,
    u32 light_count,
    const rmj_pt_camera* cam,
    bool rt_direct_only
) {
    if (!pt || !pt->accum_hdr || !pt->rgba8_out || !cam) return;

    f32 half_h = tanf(cam->fov_y_rad * 0.5f);
    f32 half_w = half_h * cam->aspect;
    pt->sample_count++;
    f32 inv_n = 1.0f / (f32)pt->sample_count;

    u32 nthreads = rmj_cpu_count();
    if (nthreads > 16) nthreads = 16;
    if (pt->height < 32 || nthreads <= 1) {
        pt_worker_ctx single = {
            pt, bvh, materials, material_count, lights, light_count, cam,
            rt_direct_only, half_w, half_h, inv_n, 0, pt->height
        };
        pt_worker_fn(&single);
        return;
    }

    pthread_t threads[16];
    pt_worker_ctx ctxs[16];
    u32 rows_per = pt->height / nthreads;
    u32 rem = pt->height % nthreads;
    u32 cur_y = 0;

    for (u32 t = 0; t < nthreads; ++t) {
        u32 span = rows_per + (t < rem ? 1U : 0U);
        ctxs[t] = (pt_worker_ctx){
            pt, bvh, materials, material_count, lights, light_count, cam,
            rt_direct_only, half_w, half_h, inv_n, cur_y, cur_y + span
        };
        cur_y += span;
        pthread_create(&threads[t], NULL, pt_worker_fn, &ctxs[t]);
    }
    for (u32 t = 0; t < nthreads; ++t) {
        pthread_join(threads[t], NULL);
    }
}

bool rmj_pathtracer_save_ppm(const rmj_pathtracer* pt, const char* path) {
    if (!pt || !pt->rgba8_out || !path) return false;
    FILE* f = fopen(path, "wb");
    if (!f) return false;
    fprintf(f, "P6\n%u %u\n255\n", pt->width, pt->height);
    for (u32 i = 0; i < pt->width * pt->height; ++i) {
        fwrite(&pt->rgba8_out[i * 4], 1, 3, f);
    }
    fclose(f);
    return true;
}
