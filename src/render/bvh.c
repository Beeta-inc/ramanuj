#include "ramanuj/render/bvh.h"
#include "ramanuj/render/rhi.h"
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

static void subdivide_bvh(rmj_bvh* bvh, u32 node_idx, u32 depth) {
    rmj_bvh_node* node = &bvh->nodes[node_idx];
    if (node->tri_count <= 2 || depth >= 60U) return;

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

    subdivide_bvh(bvh, left_idx, depth + 1U);
    subdivide_bvh(bvh, right_idx, depth + 1U);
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
    subdivide_bvh(bvh, 0, 0U);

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
        fabsf(ray.dir.x) > 1e-8f ? 1.0f / ray.dir.x : copysignf(1e8f, ray.dir.x),
        fabsf(ray.dir.y) > 1e-8f ? 1.0f / ray.dir.y : copysignf(1e8f, ray.dir.y),
        fabsf(ray.dir.z) > 1e-8f ? 1.0f / ray.dir.z : copysignf(1e8f, ray.dir.z)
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
        n = rmj_v3_norm(n);
        hit.front_face = rmj_v3_dot(n, ray.dir) < 0.0f;
        hit.normal = hit.front_face ? n : rmj_v3_scale(n, -1.0f);
        hit.uv = (rmj_vec2){
            tri->uv0.x * w + tri->uv1.x * hit.u + tri->uv2.x * hit.v,
            tri->uv0.y * w + tri->uv1.y * hit.u + tri->uv2.y * hit.v
        };

        rmj_vec3 e1 = rmj_v3_sub(tri->v1, tri->v0);
        rmj_vec3 e2 = rmj_v3_sub(tri->v2, tri->v0);
        f32 du1 = tri->uv1.x - tri->uv0.x;
        f32 dv1 = tri->uv1.y - tri->uv0.y;
        f32 du2 = tri->uv2.x - tri->uv0.x;
        f32 dv2 = tri->uv2.y - tri->uv0.y;
        f32 uv_det = du1 * dv2 - du2 * dv1;
        rmj_vec3 tan_v, bit_v;
        if (fabsf(uv_det) > 1e-6f) {
            f32 inv_det = 1.0f / uv_det;
            tan_v = rmj_v3_scale(rmj_v3_sub(rmj_v3_scale(e1, dv2), rmj_v3_scale(e2, dv1)), inv_det);
            /* Gram-Schmidt orthogonalize tangent against hit.normal */
            tan_v = rmj_v3_sub(tan_v, rmj_v3_scale(hit.normal, rmj_v3_dot(hit.normal, tan_v)));
            if (rmj_v3_len_sq(tan_v) > 1e-6f) {
                tan_v = rmj_v3_norm(tan_v);
                bit_v = rmj_v3_sub(rmj_v3_scale(e2, du1), rmj_v3_scale(e1, du2));
                bit_v = rmj_v3_scale(bit_v, inv_det);
                bit_v = rmj_v3_norm(rmj_v3_cross(hit.normal, tan_v));
                if (rmj_v3_dot(bit_v, rmj_v3_scale(rmj_v3_sub(rmj_v3_scale(e2, du1), rmj_v3_scale(e1, du2)), inv_det)) < 0.0f) {
                    bit_v = rmj_v3_scale(bit_v, -1.0f);
                }
            } else {
                rmj_vec3 up_v = fabsf(hit.normal.y) < 0.99f ? rmj_v3(0.0f, 1.0f, 0.0f) : rmj_v3(1.0f, 0.0f, 0.0f);
                tan_v = rmj_v3_norm(rmj_v3_cross(up_v, hit.normal));
                bit_v = rmj_v3_cross(hit.normal, tan_v);
            }
        } else {
            rmj_vec3 up_v = fabsf(hit.normal.y) < 0.99f ? rmj_v3(0.0f, 1.0f, 0.0f) : rmj_v3(1.0f, 0.0f, 0.0f);
            tan_v = rmj_v3_norm(rmj_v3_cross(up_v, hit.normal));
            bit_v = rmj_v3_cross(hit.normal, tan_v);
        }
        hit.tangent = tan_v;
        hit.bitangent = bit_v;
    }
    return hit;
}

bool rmj_bvh_occluded(const rmj_bvh* bvh, rmj_ray ray) {
    if (!bvh || bvh->node_count == 0) return false;
    rmj_vec3 inv_dir = {
        fabsf(ray.dir.x) > 1e-8f ? 1.0f / ray.dir.x : copysignf(1e8f, ray.dir.x),
        fabsf(ray.dir.y) > 1e-8f ? 1.0f / ray.dir.y : copysignf(1e8f, ray.dir.y),
        fabsf(ray.dir.z) > 1e-8f ? 1.0f / ray.dir.z : copysignf(1e8f, ray.dir.z)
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
    pt->sun_dir = rmj_v3_norm(rmj_v3(0.45f, 0.72f, 0.52f));
    pt->sun_color = rmj_v3(1.0f, 0.96f, 0.90f);
    pt->sun_intensity = 2.8f;
    pt->sky_sun_dir = pt->sun_dir;
    pt->fog_density = 0.18f;
    pt->cloud_coverage = 0.35f;
    pt->time_sec = 0.0f;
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

void rmj_pathtracer_set_sun(rmj_pathtracer* pt, rmj_vec3 dir_to_sun, rmj_vec3 color, f32 intensity) {
    if (!pt) return;
    rmj_vec3 nd = rmj_v3_len_sq(dir_to_sun) > 1e-6f ? rmj_v3_norm(dir_to_sun) : pt->sun_dir;
    f32 ni = RMJ_MAX(0.0f, intensity);
    f32 diff = fabsf(nd.x - pt->sun_dir.x) + fabsf(nd.y - pt->sun_dir.y) + fabsf(nd.z - pt->sun_dir.z) +
               fabsf(color.x - pt->sun_color.x) + fabsf(color.y - pt->sun_color.y) + fabsf(color.z - pt->sun_color.z) +
               fabsf(ni - pt->sun_intensity);
    pt->sun_dir = nd;
    pt->sun_color = color;
    pt->sun_intensity = ni;
    if (diff > 1e-3f) rmj_pathtracer_reset(pt);
}

void rmj_pathtracer_set_sky(rmj_pathtracer* pt, rmj_vec3 sky_sun_dir, f32 fog_density, f32 cloud_coverage, f32 time_sec) {
    if (!pt) return;
    rmj_vec3 sd = rmj_v3_len_sq(sky_sun_dir) > 1e-6f ? rmj_v3_norm(sky_sun_dir) : pt->sky_sun_dir;
    f32 fd = RMJ_CLAMP(fog_density, 0.0f, 1.0f);
    f32 cc = RMJ_CLAMP(cloud_coverage, 0.0f, 1.0f);
    f32 diff = fabsf(sd.x - pt->sky_sun_dir.x) + fabsf(sd.y - pt->sky_sun_dir.y) + fabsf(sd.z - pt->sky_sun_dir.z) +
               fabsf(fd - pt->fog_density) + fabsf(cc - pt->cloud_coverage);
    pt->sky_sun_dir = sd;
    pt->fog_density = fd;
    pt->cloud_coverage = cc;
    pt->time_sec = time_sec;
    if (diff > 1e-3f) rmj_pathtracer_reset(pt);
}

void rmj_pathtracer_set_textures(rmj_pathtracer* pt, const rmj_texture_asset* textures, u32 texture_count) {
    if (!pt) return;
    pt->textures = textures;
    pt->texture_count = texture_count;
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

static rmj_vec3 sample_ggx_halfvec(rmj_vec3 n, f32 rough, rmj_rng* rng) {
    f32 a = rough * rough;
    f32 u1 = RMJ_CLAMP(rmj_rng_f32(rng), 1e-4f, 0.9999f);
    f32 u2 = rmj_rng_f32(rng);
    f32 phi = 2.0f * RMJ_PI * u2;
    f32 cos_th = sqrtf((1.0f - u1) / RMJ_MAX(1e-6f, 1.0f + (a * a - 1.0f) * u1));
    f32 sin_th = sqrtf(RMJ_MAX(0.0f, 1.0f - cos_th * cos_th));
    rmj_vec3 t, b;
    make_onb(n, &t, &b);
    return rmj_v3_norm(rmj_v3_add(
        rmj_v3_add(rmj_v3_scale(t, sin_th * cosf(phi)), rmj_v3_scale(b, sin_th * sinf(phi))),
        rmj_v3_scale(n, cos_th)
    ));
}

static rmj_vec3 reflect_vec(rmj_vec3 v, rmj_vec3 n) {
    return rmj_v3_sub(v, rmj_v3_scale(n, 2.0f * rmj_v3_dot(v, n)));
}

static bool refract_vec(rmj_vec3 v_in, rmj_vec3 n, f32 eta, rmj_vec3* out_dir) {
    f32 cos_i = RMJ_CLAMP(-rmj_v3_dot(v_in, n), 0.0f, 1.0f);
    f32 sin2_t = eta * eta * (1.0f - cos_i * cos_i);
    if (sin2_t > 1.0f) return false;
    f32 cos_t = sqrtf(RMJ_MAX(0.0f, 1.0f - sin2_t));
    *out_dir = rmj_v3_norm(rmj_v3_add(
        rmj_v3_scale(v_in, eta),
        rmj_v3_scale(n, eta * cos_i - cos_t)
    ));
    return true;
}

static f32 dielectric_fresnel(f32 cos_i, f32 eta_i, f32 eta_t) {
    f32 r0 = (eta_i - eta_t) / (eta_i + eta_t);
    r0 *= r0;
    f32 omc = RMJ_CLAMP(1.0f - cos_i, 0.0f, 1.0f);
    return r0 + (1.0f - r0) * (omc * omc * omc * omc * omc);
}

static rmj_vec4 pt_sample_tex(const rmj_pathtracer* pt, u32 tex_id, f32 u, f32 v, rmj_vec4 fallback) {
    if (!pt || !pt->textures || tex_id == 0) return fallback;
    const rmj_texture_asset* ta = NULL;
    for (u32 i = 0; i < pt->texture_count; ++i) {
        if (pt->textures[i].id == tex_id) {
            ta = &pt->textures[i];
            break;
        }
    }
    if (!ta || !ta->rgba8 || ta->width == 0 || ta->height == 0) return fallback;

    f32 fu = u - floorf(u);
    f32 fv = v - floorf(v);
    f32 gx = fu * (f32)ta->width - 0.5f;
    f32 gy = fv * (f32)ta->height - 0.5f;
    i32 x0 = (i32)floorf(gx);
    i32 y0 = (i32)floorf(gy);
    f32 fx = gx - (f32)x0;
    f32 fy = gy - (f32)y0;
    i32 w = (i32)ta->width;
    i32 h = (i32)ta->height;
    i32 x0m = ((x0 % w) + w) % w;
    i32 y0m = ((y0 % h) + h) % h;
    i32 x1m = (x0m + 1) % w;
    i32 y1m = (y0m + 1) % h;

    const u8* p00 = &ta->rgba8[((size_t)y0m * (size_t)w + (size_t)x0m) * 4U];
    const u8* p10 = &ta->rgba8[((size_t)y0m * (size_t)w + (size_t)x1m) * 4U];
    const u8* p01 = &ta->rgba8[((size_t)y1m * (size_t)w + (size_t)x0m) * 4U];
    const u8* p11 = &ta->rgba8[((size_t)y1m * (size_t)w + (size_t)x1m) * 4U];

    f32 w00 = (1.0f - fx) * (1.0f - fy);
    f32 w10 = fx * (1.0f - fy);
    f32 w01 = (1.0f - fx) * fy;
    f32 w11 = fx * fy;
    const f32 inv255 = 1.0f / 255.0f;
    return rmj_v4(
        ((f32)p00[0] * w00 + (f32)p10[0] * w10 + (f32)p01[0] * w01 + (f32)p11[0] * w11) * inv255,
        ((f32)p00[1] * w00 + (f32)p10[1] * w10 + (f32)p01[1] * w01 + (f32)p11[1] * w11) * inv255,
        ((f32)p00[2] * w00 + (f32)p10[2] * w10 + (f32)p01[2] * w01 + (f32)p11[2] * w11) * inv255,
        ((f32)p00[3] * w00 + (f32)p10[3] * w10 + (f32)p01[3] * w01 + (f32)p11[3] * w11) * inv255
    );
}

static f32 pt_ggx_g1(f32 ndotv, f32 rough) {
    f32 r = rough + 1.0f;
    f32 k = (r * r) * 0.125f;
    return ndotv / RMJ_MAX(ndotv * (1.0f - k) + k, 1e-5f);
}

static rmj_vec3 pt_eval_cook_torrance(
    rmj_vec3 n,
    rmj_vec3 v,
    rmj_vec3 l,
    rmj_vec3 rad,
    rmj_vec3 albedo,
    f32 rough,
    f32 metal,
    f32 transmission
) {
    f32 ndotl = RMJ_MAX(rmj_v3_dot(n, l), 0.0f);
    if (ndotl <= 0.0f) return rmj_v3(0.0f, 0.0f, 0.0f);

    rmj_vec3 h = rmj_v3_norm(rmj_v3_add(v, l));
    f32 ndotv = RMJ_MAX(rmj_v3_dot(n, v), 1e-4f);
    f32 ndoth = RMJ_MAX(rmj_v3_dot(n, h), 0.0f);
    f32 hdotv = RMJ_MAX(rmj_v3_dot(h, v), 0.0f);

    f32 a = rough * rough;
    f32 a2 = a * a;
    f32 dt = ndoth * ndoth * (a2 - 1.0f) + 1.0f;
    f32 ndf = a2 / RMJ_MAX(RMJ_PI * dt * dt, 1e-6f);
    f32 geom = pt_ggx_g1(ndotv, rough) * pt_ggx_g1(ndotl, rough);

    rmj_vec3 f0 = rmj_v3_lerp(rmj_v3(0.04f, 0.04f, 0.04f), albedo, metal);
    f32 omh = RMJ_CLAMP(1.0f - hdotv, 0.0f, 1.0f);
    f32 omh5 = omh * omh * omh * omh * omh;
    rmj_vec3 F = rmj_v3(
        f0.x + (1.0f - f0.x) * omh5,
        f0.y + (1.0f - f0.y) * omh5,
        f0.z + (1.0f - f0.z) * omh5
    );
    rmj_vec3 spec = rmj_v3_scale(F, (ndf * geom) / RMJ_MAX(4.0f * ndotv * ndotl, 1e-4f));
    f32 diff_weight = (1.0f - metal) * (1.0f - RMJ_CLAMP(transmission, 0.0f, 1.0f));
    rmj_vec3 kD = rmj_v3(
        (1.0f - F.x) * diff_weight,
        (1.0f - F.y) * diff_weight,
        (1.0f - F.z) * diff_weight
    );
    rmj_vec3 diff = rmj_v3_scale(rmj_v3_mul(kD, albedo), 1.0f / RMJ_PI);
    return rmj_v3(
        (diff.x + spec.x) * rad.x * ndotl,
        (diff.y + spec.y) * rad.y * ndotl,
        (diff.z + spec.z) * rad.z * ndotl
    );
}

static rmj_vec3 sky_radiance(const rmj_pathtracer* pt, rmj_vec3 dir) {
    rmj_vec3 sdir = (pt && rmj_v3_len_sq(pt->sky_sun_dir) > 1e-6f)
        ? pt->sky_sun_dir
        : (pt ? pt->sun_dir : rmj_v3_norm(rmj_v3(0.45f, 0.72f, 0.52f)));
    rmj_vec3 scol = pt ? pt->sun_color : rmj_v3(1.0f, 0.96f, 0.90f);
    f32 sint = pt ? pt->sun_intensity : 2.8f;
    f32 fog = pt ? pt->fog_density : 0.18f;
    f32 clouds = pt ? pt->cloud_coverage : 0.35f;
    f32 tsec = pt ? pt->time_sec : 0.0f;
    return rmj_rhi_eval_atmosphere(dir, sdir, scol, sint, fog, clouds, tsec);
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
    const rmj_pathtracer* pt,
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
            radiance = rmj_v3_add(radiance, rmj_v3_mul(throughput, sky_radiance(pt, ray.dir)));
            break;
        }

        rmj_material mat;
        memset(&mat, 0, sizeof(mat));
        mat.albedo = rmj_v3(0.75f, 0.75f, 0.75f);
        mat.roughness = 0.6f;
        mat.ior = 1.5f;
        if (materials && hit.material_id < material_count) {
            mat = materials[hit.material_id];
        }

        f32 uv_sx = mat.uv_scale.x > 0.0f ? mat.uv_scale.x : 1.0f;
        f32 uv_sy = mat.uv_scale.y > 0.0f ? mat.uv_scale.y : 1.0f;
        f32 su = hit.uv.x * uv_sx;
        f32 sv = hit.uv.y * uv_sy;

        rmj_vec4 tex_alb = pt_sample_tex(pt, mat.albedo_tex_id, su, sv, rmj_v4(1, 1, 1, 1));
        rmj_vec4 tex_mr  = pt_sample_tex(pt, mat.mr_tex_id,     su, sv, rmj_v4(1, 1, 1, 1));
        rmj_vec4 tex_ao  = pt_sample_tex(pt, mat.ao_tex_id,     su, sv, rmj_v4(1, 1, 1, 1));
        rmj_vec4 tex_em  = pt_sample_tex(pt, mat.emissive_tex_id, su, sv, rmj_v4(1, 1, 1, 1));

        rmj_vec3 albedo = rmj_v3(mat.albedo.x * tex_alb.x, mat.albedo.y * tex_alb.y, mat.albedo.z * tex_alb.z);
        f32 rough = RMJ_CLAMP(RMJ_CLAMP(mat.roughness, 0.0f, 1.0f) * tex_mr.y, 0.045f, 1.0f);
        f32 metal = RMJ_CLAMP(mat.metallic * tex_mr.z, 0.0f, 1.0f);
        f32 ao = RMJ_CLAMP(tex_ao.x, 0.05f, 1.0f);
        f32 ior = mat.ior > 1.01f ? mat.ior : 1.5f;
        f32 trans = RMJ_CLAMP(mat.transmission, 0.0f, 1.0f);
        rmj_vec3 emission = rmj_v3(mat.emission.x * tex_em.x, mat.emission.y * tex_em.y, mat.emission.z * tex_em.z);

        rmj_vec3 n_geom = hit.normal;
        rmj_vec3 n_shade = n_geom;
        if (mat.normal_tex_id != 0) {
            rmj_vec4 nm = pt_sample_tex(pt, mat.normal_tex_id, su, sv, rmj_v4(0.5f, 0.5f, 1.0f, 1.0f));
            f32 tx = nm.x * 2.0f - 1.0f;
            f32 ty = nm.y * 2.0f - 1.0f;
            f32 tz = nm.z * 2.0f - 1.0f;
            rmj_vec3 perturbed = rmj_v3_norm(rmj_v3_add(
                rmj_v3_add(rmj_v3_scale(hit.tangent, tx), rmj_v3_scale(hit.bitangent, ty)),
                rmj_v3_scale(n_geom, tz)
            ));
            if (rmj_v3_dot(perturbed, rmj_v3_scale(ray.dir, -1.0f)) > 0.02f) {
                n_shade = perturbed;
            }
        }

        radiance = rmj_v3_add(radiance, rmj_v3_mul(throughput, emission));

        rmj_vec3 v_dir = rmj_v3_scale(ray.dir, -1.0f);

        /* Direct Sunlight Next-Event Estimation + Soft Cone Shadow Ray */
        if (pt && pt->sun_intensity > 0.0f && trans < 0.85f) {
            rmj_vec3 st, sb;
            make_onb(pt->sun_dir, &st, &sb);
            f32 jx = (rmj_rng_f32(rng) - 0.5f) * 0.02f;
            f32 jy = (rmj_rng_f32(rng) - 0.5f) * 0.02f;
            rmj_vec3 ldir_sun = rmj_v3_norm(rmj_v3_add(pt->sun_dir, rmj_v3_add(rmj_v3_scale(st, jx), rmj_v3_scale(sb, jy))));
            f32 ndotl_s = rmj_v3_dot(n_shade, ldir_sun);
            if (ndotl_s > 0.0f) {
                rmj_ray sray = {
                    .origin = rmj_v3_add(hit.pos, rmj_v3_scale(n_geom, 1.5e-3f)),
                    .dir = ldir_sun,
                    .t_min = 1e-3f,
                    .t_max = 1e5f
                };
                if (!rmj_bvh_occluded(bvh, sray)) {
                    rmj_vec3 srad = rmj_v3_scale(pt->sun_color, pt->sun_intensity * ao);
                    rmj_vec3 dl = pt_eval_cook_torrance(n_shade, v_dir, ldir_sun, srad, albedo, rough, metal, trans);
                    radiance = rmj_v3_add(radiance, rmj_v3_mul(throughput, dl));
                }
            }
        }

        /* Point-Light Next-Event Estimation + Optional Shadow Ray */
        if (lights && light_count > 0 && trans < 0.85f) {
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
            f32 ndotl = rmj_v3_dot(n_shade, ldir);
            if (ndotl > 0.0f) {
                bool occluded = false;
                if (!lgt->disable_shadows) {
                    rmj_ray sray = {
                        .origin = rmj_v3_add(hit.pos, rmj_v3_scale(n_geom, 1.5e-3f)),
                        .dir = ldir,
                        .t_min = 1e-3f,
                        .t_max = RMJ_MAX(1e-3f, dist - 2e-3f)
                    };
                    occluded = rmj_bvh_occluded(bvh, sray);
                }
                if (!occluded) {
                    f32 atten = (lgt->intensity * (f32)light_count) / (dist2 + 1.0f);
                    rmj_vec3 lrad = rmj_v3_scale(lgt->color, atten * ao);
                    rmj_vec3 dl = pt_eval_cook_torrance(n_shade, v_dir, ldir, lrad, albedo, rough, metal, trans);
                    radiance = rmj_v3_add(radiance, rmj_v3_mul(throughput, dl));
                }
            }
        }

        if (rt_direct_only && depth == 0 && rough > 0.35f && metal < 0.3f && trans < 0.1f) {
            break;
        }

        /* Indirect Bounce: Dielectric Refraction / Transmission or GGX Reflection / Cosine Diffuse */
        rmj_vec3 next_dir;
        rmj_vec3 ray_off_dir = n_geom;
        if (trans > 0.05f && rmj_rng_f32(rng) < trans) {
            f32 eta = hit.front_face ? (1.0f / ior) : ior;
            f32 cos_i = RMJ_CLAMP(rmj_v3_dot(v_dir, n_shade), 0.0f, 1.0f);
            f32 F_diel = dielectric_fresnel(cos_i, hit.front_face ? 1.0f : ior, hit.front_face ? ior : 1.0f);
            rmj_vec3 refr_dir;
            if (rmj_rng_f32(rng) < F_diel || !refract_vec(ray.dir, n_shade, eta, &refr_dir)) {
                next_dir = reflect_vec(ray.dir, n_shade);
                if (rmj_v3_dot(next_dir, n_geom) <= 0.0f) {
                    next_dir = reflect_vec(ray.dir, n_geom);
                }
            } else {
                if (rough > 0.06f) {
                    rmj_vec3 fuzz = sample_cosine_hemisphere(refr_dir, rng);
                    refr_dir = rmj_v3_norm(rmj_v3_lerp(refr_dir, fuzz, rough * rough * 0.65f));
                }
                next_dir = refr_dir;
                ray_off_dir = rmj_v3_scale(n_geom, -1.0f);
                throughput = rmj_v3_mul(throughput, albedo);
            }
        } else {
            f32 ndotv = RMJ_MAX(rmj_v3_dot(n_shade, v_dir), 1e-4f);
            rmj_vec3 f0 = rmj_v3_lerp(rmj_v3(0.04f, 0.04f, 0.04f), albedo, metal);
            f32 F_avg = (f0.x + f0.y + f0.z) * (1.0f / 3.0f);
            f32 spec_prob = RMJ_CLAMP(metal + (1.0f - rough) * (0.25f + 0.65f * F_avg), 0.05f, 0.95f);

            if (rmj_rng_f32(rng) < spec_prob) {
                rmj_vec3 hv = sample_ggx_halfvec(n_shade, rough, rng);
                next_dir = reflect_vec(ray.dir, hv);
                if (rmj_v3_dot(next_dir, n_geom) <= 0.0f) {
                    next_dir = reflect_vec(ray.dir, n_geom);
                }
                f32 ndotl_b = RMJ_MAX(rmj_v3_dot(n_shade, next_dir), 1e-4f);
                f32 ndoth_b = RMJ_MAX(rmj_v3_dot(n_shade, hv), 1e-4f);
                f32 vdoth_b = RMJ_MAX(rmj_v3_dot(v_dir, hv), 1e-4f);
                f32 omh = RMJ_CLAMP(1.0f - vdoth_b, 0.0f, 1.0f);
                f32 omh5 = omh * omh * omh * omh * omh;
                rmj_vec3 F_b = rmj_v3(
                    f0.x + (1.0f - f0.x) * omh5,
                    f0.y + (1.0f - f0.y) * omh5,
                    f0.z + (1.0f - f0.z) * omh5
                );
                f32 G_b = pt_ggx_g1(ndotv, rough) * pt_ggx_g1(ndotl_b, rough);
                f32 w_spec = RMJ_MIN((G_b * vdoth_b) / RMJ_MAX(ndotv * ndoth_b * spec_prob, 1e-4f), 8.0f);
                throughput = rmj_v3_mul(throughput, rmj_v3_scale(F_b, w_spec));
            } else {
                next_dir = sample_cosine_hemisphere(n_shade, rng);
                if (rmj_v3_dot(next_dir, n_geom) <= 0.0f) {
                    next_dir = sample_cosine_hemisphere(n_geom, rng);
                }
                f32 diff_w = (1.0f - metal) * ao / RMJ_MAX(1.0f - spec_prob, 0.05f);
                throughput = rmj_v3_mul(throughput, rmj_v3_scale(albedo, RMJ_MIN(diff_w, 4.0f)));
            }
        }

        /* Russian Roulette after bounce 2 */
        if (depth >= 2) {
            f32 p = RMJ_MAX(throughput.x, RMJ_MAX(throughput.y, throughput.z));
            p = RMJ_CLAMP(p, 0.05f, 0.95f);
            if (rmj_rng_f32(rng) > p) break;
            throughput = rmj_v3_scale(throughput, 1.0f / p);
        }

        ray.origin = rmj_v3_add(hit.pos, rmj_v3_scale(ray_off_dir, 1.5e-3f));
        ray.dir = next_dir;
        ray.t_min = 1e-3f;
        ray.t_max = 1e6f;
    }

    radiance.x = RMJ_CLAMP(radiance.x, 0.0f, 24.0f);
    radiance.y = RMJ_CLAMP(radiance.y, 0.0f, 24.0f);
    radiance.z = RMJ_CLAMP(radiance.z, 0.0f, 24.0f);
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
                pt, c->bvh, c->materials, c->material_count, c->lights, c->light_count,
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
