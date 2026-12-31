#include "physics_internal.h"

#include <float.h>
#include <math.h>
#include <string.h>

#define RMJ_PHYS_COMP_NAME "rmj_comp_physics_body"

static inline rmj_f32 clampf(rmj_f32 v, rmj_f32 lo, rmj_f32 hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline bool v3_finite(rmj_vec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static inline bool quat_finite(rmj_quat q) {
    return isfinite(q.x) && isfinite(q.y) && isfinite(q.z) && isfinite(q.w);
}

static inline bool layers_collide(const rmj_phys_body* a, const rmj_phys_body* b) {
    return ((a->layer & b->mask) != 0U) && ((b->layer & a->mask) != 0U);
}

static void build_tangent_basis(rmj_vec3 n, rmj_vec3* out_t0, rmj_vec3* out_t1) {
    rmj_vec3 un = rmj_v3_norm_fallback(n, rmj_v3(0.0f, 1.0f, 0.0f));
    rmj_f32 sign = (un.z >= 0.0f) ? 1.0f : -1.0f;
    rmj_f32 a = -1.0f / (sign + un.z);
    rmj_f32 b = un.x * un.y * a;
    *out_t0 = rmj_v3(1.0f + sign * un.x * un.x * a, sign * b, -sign * un.x);
    *out_t1 = rmj_v3(b, sign + un.y * un.y * a, -un.y);
}

static rmj_result grow_array(const rmj_allocator* a, void** ptr, rmj_u32* cap,
                             rmj_usize elem_sz, rmj_usize elem_align, rmj_u32 need) {
    if (need <= *cap) return RMJ_OK;
    if (*cap > UINT32_MAX / 2U) return RMJ_ERR_CAPACITY;
    rmj_u32 nc = (*cap == 0U) ? 256U : (*cap * 2U);
    while (nc < need) {
        if (nc > UINT32_MAX / 2U) { nc = need; break; }
        nc *= 2U;
    }
    rmj_usize ob = 0U, nb = 0U;
    if (!rmj_mul_size_checked((rmj_usize)(*cap), elem_sz, &ob) ||
        !rmj_mul_size_checked((rmj_usize)nc, elem_sz, &nb)) {
        return RMJ_ERR_CAPACITY;
    }
    void* np = rmj_realloc_aligned(a, *ptr, ob, nb, elem_align,
                                   RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    if (!np) return RMJ_ERR_OUT_OF_MEMORY;
    *ptr = np;
    *cap = nc;
    return RMJ_OK;
}

static void wake_overlapping_bodies(rmj_physics_world* w, rmj_aabb box, bool unbounded, rmj_u32 ignore_idx) {
    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        if (i == ignore_idx) continue;
        rmj_phys_body* o = &w->bodies[i];
        if (!o->active || o->type != RMJ_PHYS_BODY_DYNAMIC || !o->sleeping) continue;
        if (unbounded || o->unbounded || rmj_aabb_intersects(box, o->world_aabb)) {
            o->sleeping = false;
            o->sleep_timer = 0.0f;
        }
    }
}

static void free_leaf_owned(const rmj_allocator* a, rmj_phys_shape_owned* leaf) {
    if (leaf->hf_heights) {
        rmj_usize sz = sizeof(rmj_f32) * (rmj_usize)leaf->hf_width * (rmj_usize)leaf->hf_depth;
        rmj_free_aligned(a, leaf->hf_heights, sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (leaf->tri_verts) {
        rmj_usize sz = sizeof(rmj_vec3) * (rmj_usize)leaf->tri_vert_count;
        rmj_free_aligned(a, leaf->tri_verts, sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (leaf->tri_indices) {
        rmj_usize sz = sizeof(rmj_u32) * (rmj_usize)leaf->tri_index_count;
        rmj_free_aligned(a, leaf->tri_indices, sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    rmj_tri_bvh_destroy(&leaf->tri_bvh);
    if (leaf->convex_pts) {
        rmj_usize sz = sizeof(rmj_vec3) * (rmj_usize)leaf->convex_count;
        rmj_free_aligned(a, leaf->convex_pts, sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    memset(leaf, 0, sizeof(*leaf));
}

static void free_body_shapes(const rmj_allocator* a, rmj_phys_body* b) {
    if (!b->leaves) return;
    for (rmj_u32 i = 0U; i < b->leaf_count; ++i) {
        free_leaf_owned(a, &b->leaves[i]);
    }
    rmj_free_aligned(a, b->leaves, sizeof(rmj_phys_shape_owned) * (rmj_usize)b->leaf_count,
                     RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    b->leaves = NULL;
    b->leaf_count = 0U;
}

static rmj_result copy_leaf(const rmj_allocator* a, const rmj_phys_shape_leaf* src,
                            rmj_phys_shape_owned* dst, rmj_f32* out_min_ext) {
    memset(dst, 0, sizeof(*dst));
    if (!v3_finite(src->local_pos) || !quat_finite(src->local_rot)) return RMJ_ERR_INVALID_ARG;
    dst->type = src->type;
    dst->local_pos = src->local_pos;
    rmj_f32 qlen = src->local_rot.x * src->local_rot.x + src->local_rot.y * src->local_rot.y +
                   src->local_rot.z * src->local_rot.z + src->local_rot.w * src->local_rot.w;
    dst->local_rot = (qlen > 1e-8f) ? rmj_quat_norm(src->local_rot) : rmj_quat_id();

    switch (src->type) {
        case RMJ_PHYS_SHAPE_SPHERE:
            if (!isfinite(src->data.sphere.radius) || src->data.sphere.radius <= 0.0f) return RMJ_ERR_INVALID_ARG;
            dst->radius = src->data.sphere.radius;
            if (dst->radius < *out_min_ext) *out_min_ext = dst->radius;
            return RMJ_OK;

        case RMJ_PHYS_SHAPE_BOX:
            if (!v3_finite(src->data.box.half_extents) ||
                src->data.box.half_extents.x <= 0.0f ||
                src->data.box.half_extents.y <= 0.0f ||
                src->data.box.half_extents.z <= 0.0f) return RMJ_ERR_INVALID_ARG;
            dst->half_extents = src->data.box.half_extents;
            if (dst->half_extents.x < *out_min_ext) *out_min_ext = dst->half_extents.x;
            if (dst->half_extents.y < *out_min_ext) *out_min_ext = dst->half_extents.y;
            if (dst->half_extents.z < *out_min_ext) *out_min_ext = dst->half_extents.z;
            return RMJ_OK;

        case RMJ_PHYS_SHAPE_CAPSULE:
            if (!isfinite(src->data.capsule.radius) || src->data.capsule.radius <= 0.0f ||
                !isfinite(src->data.capsule.half_height) || src->data.capsule.half_height < 0.0f) {
                return RMJ_ERR_INVALID_ARG;
            }
            dst->radius = src->data.capsule.radius;
            dst->half_height = src->data.capsule.half_height;
            if (dst->radius < *out_min_ext) *out_min_ext = dst->radius;
            return RMJ_OK;

        case RMJ_PHYS_SHAPE_PLANE: {
            if (!v3_finite(src->data.plane.normal) || !isfinite(src->data.plane.distance)) {
                return RMJ_ERR_INVALID_ARG;
            }
            rmj_f32 len = rmj_v3_len(src->data.plane.normal);
            if (!isfinite(len) || len <= 1e-6f) return RMJ_ERR_INVALID_ARG;
            dst->plane_normal = rmj_v3_scale(src->data.plane.normal, 1.0f / len);
            dst->plane_distance = src->data.plane.distance;
            return RMJ_OK;
        }

        case RMJ_PHYS_SHAPE_HEIGHTFIELD: {
            const rmj_phys_heightfield_desc* hf = &src->data.heightfield;
            if (!hf->heights || hf->width < 2U || hf->depth < 2U ||
                !isfinite(hf->cell_size_x) || hf->cell_size_x <= 0.0f ||
                !isfinite(hf->cell_size_z) || hf->cell_size_z <= 0.0f ||
                !isfinite(hf->height_scale)) {
                return RMJ_ERR_INVALID_ARG;
            }
            rmj_usize count = 0U, bytes = 0U;
            if (!rmj_mul_size_checked((rmj_usize)hf->width, (rmj_usize)hf->depth, &count) ||
                count > (64U * 1024U * 1024U) ||
                !rmj_mul_size_checked(count, sizeof(rmj_f32), &bytes)) {
                return RMJ_ERR_INVALID_ARG;
            }
            rmj_f32 scale = (hf->height_scale == 0.0f) ? 1.0f : hf->height_scale;
            rmj_f32 min_h = FLT_MAX, max_h = -FLT_MAX;
            for (rmj_usize i = 0U; i < count; ++i) {
                rmj_f32 hv = hf->heights[i] * scale;
                if (!isfinite(hv)) return RMJ_ERR_INVALID_ARG;
                if (hv < min_h) min_h = hv;
                if (hv > max_h) max_h = hv;
            }
            rmj_f32* copy = (rmj_f32*)rmj_alloc_aligned(a, bytes, _Alignof(rmj_f32),
                                                        RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
            if (!copy) return RMJ_ERR_OUT_OF_MEMORY;
            memcpy(copy, hf->heights, bytes);
            dst->hf_heights = copy;
            dst->hf_width = hf->width;
            dst->hf_depth = hf->depth;
            dst->hf_cell_x = hf->cell_size_x;
            dst->hf_cell_z = hf->cell_size_z;
            dst->hf_scale = scale;
            dst->local_bounds.min = rmj_v3(0.0f, min_h, 0.0f);
            dst->local_bounds.max = rmj_v3((rmj_f32)(hf->width - 1U) * hf->cell_size_x,
                                           max_h,
                                           (rmj_f32)(hf->depth - 1U) * hf->cell_size_z);
            return RMJ_OK;
        }

        case RMJ_PHYS_SHAPE_TRI_MESH: {
            const rmj_phys_trimesh_desc* tm = &src->data.trimesh;
            if (!tm->vertices || tm->vertex_count == 0U || tm->vertex_count > 1048576U ||
                !tm->indices || tm->index_count == 0U || tm->index_count > 3145728U ||
                (tm->index_count % 3U) != 0U) {
                return RMJ_ERR_INVALID_ARG;
            }
            for (rmj_u32 i = 0U; i < tm->vertex_count; ++i) {
                if (!v3_finite(tm->vertices[i])) return RMJ_ERR_INVALID_ARG;
            }
            for (rmj_u32 i = 0U; i < tm->index_count; ++i) {
                if (tm->indices[i] >= tm->vertex_count) return RMJ_ERR_INVALID_ARG;
            }
            rmj_usize vb = 0U, ib = 0U;
            if (!rmj_mul_size_checked((rmj_usize)tm->vertex_count, sizeof(rmj_vec3), &vb) ||
                !rmj_mul_size_checked((rmj_usize)tm->index_count, sizeof(rmj_u32), &ib)) {
                return RMJ_ERR_CAPACITY;
            }
            rmj_vec3* vs = (rmj_vec3*)rmj_alloc_aligned(a, vb, _Alignof(rmj_vec3),
                                                        RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
            rmj_u32* is = (rmj_u32*)rmj_alloc_aligned(a, ib, _Alignof(rmj_u32),
                                                      RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
            if (!vs || !is) {
                if (vs) rmj_free_aligned(a, vs, vb, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
                if (is) rmj_free_aligned(a, is, ib, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
                return RMJ_ERR_OUT_OF_MEMORY;
            }
            memcpy(vs, tm->vertices, vb);
            memcpy(is, tm->indices, ib);
            rmj_aabb b = rmj_aabb_empty();
            for (rmj_u32 i = 0U; i < tm->vertex_count; ++i) b = rmj_aabb_expand_point(b, vs[i]);
            rmj_result br = rmj_tri_bvh_build(&dst->tri_bvh, a, vs, is, tm->index_count);
            if (!rmj_result_is_ok(br)) {
                rmj_free_aligned(a, vs, vb, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
                rmj_free_aligned(a, is, ib, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
                return br;
            }
            dst->tri_verts = vs;
            dst->tri_vert_count = tm->vertex_count;
            dst->tri_indices = is;
            dst->tri_index_count = tm->index_count;
            dst->local_bounds = b;
            return RMJ_OK;
        }

        case RMJ_PHYS_SHAPE_CONVEX_HULL: {
            const rmj_phys_convex_desc* cv = &src->data.convex;
            if (!cv->points || cv->point_count < 4U || cv->point_count > RMJ_PHYS_MAX_CONVEX_PTS) {
                return RMJ_ERR_INVALID_ARG;
            }
            for (rmj_u32 i = 0U; i < cv->point_count; ++i) {
                if (!v3_finite(cv->points[i])) return RMJ_ERR_INVALID_ARG;
            }
            rmj_usize pb = 0U;
            if (!rmj_mul_size_checked((rmj_usize)cv->point_count, sizeof(rmj_vec3), &pb)) {
                return RMJ_ERR_CAPACITY;
            }
            rmj_vec3* pts = (rmj_vec3*)rmj_alloc_aligned(a, pb, _Alignof(rmj_vec3),
                                                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
            if (!pts) return RMJ_ERR_OUT_OF_MEMORY;
            memcpy(pts, cv->points, pb);
            rmj_aabb b = rmj_aabb_empty();
            for (rmj_u32 i = 0U; i < cv->point_count; ++i) b = rmj_aabb_expand_point(b, pts[i]);
            rmj_vec3 ext = rmj_aabb_extents(b);
            rmj_f32 mn = ext.x < ext.y ? ext.x : ext.y;
            if (ext.z < mn) mn = ext.z;
            if (mn * 0.5f > 0.0f && mn * 0.5f < *out_min_ext) *out_min_ext = mn * 0.5f;
            dst->convex_pts = pts;
            dst->convex_count = cv->point_count;
            dst->local_bounds = b;
            return RMJ_OK;
        }

        case RMJ_PHYS_SHAPE_COMPOUND:
            break;
    }
    return RMJ_ERR_INVALID_ARG;
}

static rmj_f32 leaf_approx_volume(const rmj_phys_shape_owned* s) {
    switch (s->type) {
        case RMJ_PHYS_SHAPE_SPHERE:
            return (4.0f / 3.0f) * RMJ_PI * s->radius * s->radius * s->radius;
        case RMJ_PHYS_SHAPE_BOX:
            return 8.0f * s->half_extents.x * s->half_extents.y * s->half_extents.z;
        case RMJ_PHYS_SHAPE_CAPSULE: {
            rmj_f32 r = s->radius, h = s->half_height * 2.0f;
            return RMJ_PI * r * r * (h + (4.0f / 3.0f) * r);
        }
        case RMJ_PHYS_SHAPE_CONVEX_HULL: {
            rmj_vec3 ext = rmj_aabb_extents(s->local_bounds);
            rmj_f32 v = ext.x * ext.y * ext.z;
            return v > 1e-6f ? v : 1.0f;
        }
        default:
            return 1.0f;
    }
}

/* Compound diagonal inertia using parallel-axis theorem across ALL leaves */
static rmj_vec3 compute_inv_inertia(const rmj_phys_body* b) {
    if (b->type != RMJ_PHYS_BODY_DYNAMIC || b->lock_rotation || b->inv_mass <= 0.0f) {
        return rmj_v3(0.0f, 0.0f, 0.0f);
    }
    rmj_f32 total_vol = 0.0f;
    for (rmj_u32 i = 0U; i < b->leaf_count; ++i) {
        rmj_f32 v = leaf_approx_volume(&b->leaves[i]);
        total_vol += (v > 1e-6f ? v : 1e-6f);
    }
    if (total_vol <= 0.0f) total_vol = 1.0f;

    rmj_f32 ix = 0.0f, iy = 0.0f, iz = 0.0f;
    for (rmj_u32 i = 0U; i < b->leaf_count; ++i) {
        const rmj_phys_shape_owned* s = &b->leaves[i];
        rmj_f32 v = leaf_approx_volume(s);
        rmj_f32 m = b->mass * ((v > 1e-6f ? v : 1e-6f) / total_vol);
        rmj_f32 lix = 0.0f, liy = 0.0f, liz = 0.0f;

        if (s->type == RMJ_PHYS_SHAPE_SPHERE) {
            rmj_f32 I = 0.4f * m * s->radius * s->radius;
            lix = liy = liz = I;
        } else if (s->type == RMJ_PHYS_SHAPE_BOX) {
            rmj_f32 w = s->half_extents.x * 2.0f;
            rmj_f32 h = s->half_extents.y * 2.0f;
            rmj_f32 d = s->half_extents.z * 2.0f;
            lix = (1.0f / 12.0f) * m * (h * h + d * d);
            liy = (1.0f / 12.0f) * m * (w * w + d * d);
            liz = (1.0f / 12.0f) * m * (w * w + h * h);
        } else if (s->type == RMJ_PHYS_SHAPE_CAPSULE) {
            rmj_f32 r = s->radius, h = s->half_height * 2.0f;
            liy = 0.5f * m * r * r;
            lix = liz = (1.0f / 12.0f) * m * (3.0f * r * r + h * h);
        } else {
            rmj_vec3 ext = rmj_aabb_extents(s->local_bounds);
            lix = (1.0f / 12.0f) * m * (ext.y * ext.y + ext.z * ext.z + 0.05f);
            liy = (1.0f / 12.0f) * m * (ext.x * ext.x + ext.z * ext.z + 0.05f);
            liz = (1.0f / 12.0f) * m * (ext.x * ext.x + ext.y * ext.y + 0.05f);
        }
        /* Parallel-axis offset contribution: m * (|r|^2 - r_axis^2) */
        rmj_vec3 r = s->local_pos;
        rmj_f32 rsq = rmj_v3_len_sq(r);
        ix += lix + m * (rsq - r.x * r.x);
        iy += liy + m * (rsq - r.y * r.y);
        iz += liz + m * (rsq - r.z * r.z);
    }

    return rmj_v3(ix > 1e-12f ? 1.0f / ix : 0.0f,
                  iy > 1e-12f ? 1.0f / iy : 0.0f,
                  iz > 1e-12f ? 1.0f / iz : 0.0f);
}

static rmj_vec3 apply_inv_inertia_world(const rmj_phys_body* b, rmj_vec3 v) {
    if (b->type != RMJ_PHYS_BODY_DYNAMIC || b->lock_rotation) return rmj_v3(0.0f, 0.0f, 0.0f);
    rmj_quat inv_q = rmj_quat_conj(b->rotation);
    rmj_vec3 lv = rmj_quat_rotate_v3(inv_q, v);
    lv = rmj_v3(lv.x * b->inv_inertia_local.x,
                lv.y * b->inv_inertia_local.y,
                lv.z * b->inv_inertia_local.z);
    return rmj_quat_rotate_v3(b->rotation, lv);
}

rmj_result rmj_physics_create(const rmj_physics_world_desc* desc, rmj_physics_world** out_world) {
    if (!desc || !out_world || desc->struct_size < sizeof(rmj_physics_world_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!v3_finite(desc->gravity) ||
        !isfinite(desc->sleep_linear_eps) || desc->sleep_linear_eps < 0.0f ||
        !isfinite(desc->sleep_angular_eps) || desc->sleep_angular_eps < 0.0f ||
        !isfinite(desc->sleep_time_sec) || desc->sleep_time_sec < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_world = NULL;
    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_u32 max_b = desc->max_bodies ? desc->max_bodies : 1024U;
    rmj_u32 max_v = desc->max_vehicles ? desc->max_vehicles : 64U;
    rmj_u32 max_j = desc->max_joints ? desc->max_joints : 512U;
    rmj_usize bodies_b = 0U, veh_b = 0U, joint_b = 0U;
    if (!rmj_mul_size_checked((rmj_usize)max_b, sizeof(rmj_phys_body), &bodies_b) ||
        !rmj_mul_size_checked((rmj_usize)max_v, sizeof(rmj_phys_vehicle), &veh_b) ||
        !rmj_mul_size_checked((rmj_usize)max_j, sizeof(rmj_phys_joint), &joint_b)) {
        return RMJ_ERR_CAPACITY;
    }

    rmj_physics_world* w = (rmj_physics_world*)rmj_alloc_aligned(
        a, sizeof(rmj_physics_world), _Alignof(rmj_physics_world),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS
    );
    if (!w) return RMJ_ERR_OUT_OF_MEMORY;
    memset(w, 0, sizeof(*w));
    w->alloc = a;
    w->max_bodies = max_b;
    w->max_vehicles = max_v;
    w->max_joints = max_j;
    w->solver_iterations = desc->solver_iterations ? desc->solver_iterations : 10U;
    w->sleep_linear_eps = desc->sleep_linear_eps > 0.0f ? desc->sleep_linear_eps : 0.05f;
    w->sleep_angular_eps = desc->sleep_angular_eps > 0.0f ? desc->sleep_angular_eps : 0.05f;
    w->sleep_time_sec = desc->sleep_time_sec > 0.0f ? desc->sleep_time_sec : 0.5f;
    if (desc->zero_gravity) w->gravity = rmj_v3(0.0f, 0.0f, 0.0f);
    else if (rmj_v3_len_sq(desc->gravity) > 1e-8f) w->gravity = desc->gravity;
    else w->gravity = rmj_v3(0.0f, -9.81f, 0.0f);

    rmj_handle_pool_desc bp = RMJ_DESC_INIT(rmj_handle_pool_desc);
    bp.alloc = a; bp.initial_capacity = max_b; bp.tag = RMJ_MEM_PHYSICS;
    rmj_handle_pool_desc vp = RMJ_DESC_INIT(rmj_handle_pool_desc);
    vp.alloc = a; vp.initial_capacity = max_v; vp.tag = RMJ_MEM_PHYSICS;
    rmj_handle_pool_desc jp = RMJ_DESC_INIT(rmj_handle_pool_desc);
    jp.alloc = a; jp.initial_capacity = max_j; jp.tag = RMJ_MEM_PHYSICS;

    rmj_result r = rmj_handle_pool_init(&w->body_handles, &bp);
    if (!rmj_result_is_ok(r)) { rmj_physics_destroy(w); return r; }
    r = rmj_handle_pool_init(&w->vehicle_handles, &vp);
    if (!rmj_result_is_ok(r)) { rmj_physics_destroy(w); return r; }
    r = rmj_handle_pool_init(&w->joint_handles, &jp);
    if (!rmj_result_is_ok(r)) { rmj_physics_destroy(w); return r; }

    r = rmj_dbvt_init(&w->dynamic_bvh, a, max_b > 128U ? max_b * 2U : 256U);
    if (!rmj_result_is_ok(r)) { rmj_physics_destroy(w); return r; }
    r = rmj_dbvt_init(&w->static_bvh, a, max_b > 128U ? max_b * 2U : 256U);
    if (!rmj_result_is_ok(r)) { rmj_physics_destroy(w); return r; }

    w->contact_cap = RMJ_PHYS_INITIAL_CONTACTS_CAP;
    w->pair_cap = RMJ_PHYS_INITIAL_CONTACTS_CAP;
    w->event_cap = RMJ_PHYS_INITIAL_EVENTS_CAP;
    w->destruct_cap = 256U;

    w->bodies = (rmj_phys_body*)rmj_alloc_aligned(a, bodies_b, _Alignof(rmj_phys_body),
                                                  RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    w->vehicles = (rmj_phys_vehicle*)rmj_alloc_aligned(a, veh_b, _Alignof(rmj_phys_vehicle),
                                                       RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    w->joints = (rmj_phys_joint*)rmj_alloc_aligned(a, joint_b, _Alignof(rmj_phys_joint),
                                                   RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    w->contacts = (rmj_phys_contact*)rmj_alloc_aligned(a, sizeof(rmj_phys_contact) * (rmj_usize)w->contact_cap,
                                                       _Alignof(rmj_phys_contact), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    w->prev_pairs = (rmj_phys_pair_prev*)rmj_alloc_aligned(a, sizeof(rmj_phys_pair_prev) * (rmj_usize)w->pair_cap,
                                                           _Alignof(rmj_phys_pair_prev), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    w->next_pairs = (rmj_phys_pair_prev*)rmj_alloc_aligned(a, sizeof(rmj_phys_pair_prev) * (rmj_usize)w->pair_cap,
                                                           _Alignof(rmj_phys_pair_prev), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    w->events = (rmj_phys_contact_event*)rmj_alloc_aligned(a, sizeof(rmj_phys_contact_event) * (rmj_usize)w->event_cap,
                                                           _Alignof(rmj_phys_contact_event), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    w->destruct_events = (rmj_phys_destruction_event*)rmj_alloc_aligned(
        a, sizeof(rmj_phys_destruction_event) * (rmj_usize)w->destruct_cap,
        _Alignof(rmj_phys_destruction_event), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);

    if (!w->bodies || !w->vehicles || !w->joints || !w->contacts ||
        !w->prev_pairs || !w->next_pairs || !w->events || !w->destruct_events) {
        rmj_physics_destroy(w);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(w->bodies, 0, bodies_b);
    memset(w->vehicles, 0, veh_b);
    memset(w->joints, 0, joint_b);
    *out_world = w;
    return RMJ_OK;
}

void rmj_physics_destroy(rmj_physics_world* w) {
    if (!w) return;
    const rmj_allocator* a = w->alloc;
    if (w->bodies) {
        for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
            if (w->bodies[i].active) free_body_shapes(a, &w->bodies[i]);
        }
        rmj_free_aligned(a, w->bodies, sizeof(rmj_phys_body) * (rmj_usize)w->max_bodies,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->vehicles) {
        rmj_free_aligned(a, w->vehicles, sizeof(rmj_phys_vehicle) * (rmj_usize)w->max_vehicles,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->joints) {
        rmj_free_aligned(a, w->joints, sizeof(rmj_phys_joint) * (rmj_usize)w->max_joints,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->contacts) {
        rmj_free_aligned(a, w->contacts, sizeof(rmj_phys_contact) * (rmj_usize)w->contact_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->prev_pairs) {
        rmj_free_aligned(a, w->prev_pairs, sizeof(rmj_phys_pair_prev) * (rmj_usize)w->pair_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->next_pairs) {
        rmj_free_aligned(a, w->next_pairs, sizeof(rmj_phys_pair_prev) * (rmj_usize)w->pair_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->events) {
        rmj_free_aligned(a, w->events, sizeof(rmj_phys_contact_event) * (rmj_usize)w->event_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->destruct_events) {
        rmj_free_aligned(a, w->destruct_events, sizeof(rmj_phys_destruction_event) * (rmj_usize)w->destruct_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    rmj_dbvt_destroy(&w->static_bvh);
    rmj_dbvt_destroy(&w->dynamic_bvh);
    rmj_handle_pool_destroy(&w->joint_handles);
    rmj_handle_pool_destroy(&w->vehicle_handles);
    rmj_handle_pool_destroy(&w->body_handles);
    rmj_free_aligned(a, w, sizeof(*w), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
}

static rmj_phys_body* get_body_mut(rmj_physics_world* w, rmj_phys_body_h h) {
    if (!w || !rmj_result_is_ok(rmj_handle_pool_validate(&w->body_handles, h.handle))) return NULL;
    return &w->bodies[h.handle.index];
}

static const rmj_phys_body* get_body_const(const rmj_physics_world* w, rmj_phys_body_h h) {
    if (!w || !rmj_result_is_ok(rmj_handle_pool_validate(&w->body_handles, h.handle))) return NULL;
    return &w->bodies[h.handle.index];
}

static inline void body_sync_bvh(rmj_physics_world* w, rmj_phys_body* b, rmj_vec3 disp) {
    if (b->unbounded || b->bvh_proxy == RMJ_PHYS_DBVT_NULL) return;
    rmj_dbvt* tree = (b->type == RMJ_PHYS_BODY_DYNAMIC) ? &w->dynamic_bvh : &w->static_bvh;
    rmj_dbvt_update(tree, b->bvh_proxy, b->world_aabb, disp);
}

static inline bool leaf_is_static_only(rmj_phys_shape_type t) {
    return t == RMJ_PHYS_SHAPE_PLANE ||
           t == RMJ_PHYS_SHAPE_HEIGHTFIELD ||
           t == RMJ_PHYS_SHAPE_TRI_MESH;
}

rmj_result rmj_physics_body_create(rmj_physics_world* w, const rmj_phys_body_desc* desc,
                                   rmj_phys_body_h* out_body) {
    if (!w || !desc || !out_body || desc->struct_size < sizeof(rmj_phys_body_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_body = RMJ_PHYS_BODY_INVALID;
    if (!v3_finite(desc->position) || !quat_finite(desc->rotation) ||
        !v3_finite(desc->linear_velocity) || !v3_finite(desc->angular_velocity) ||
        !isfinite(desc->mass) || desc->mass < 0.0f ||
        !isfinite(desc->friction) || desc->friction < 0.0f ||
        !isfinite(desc->restitution) ||
        !isfinite(desc->linear_damping) || desc->linear_damping < 0.0f ||
        !isfinite(desc->angular_damping) || desc->angular_damping < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (rmj_handle_pool_live_count(&w->body_handles) >= w->max_bodies) return RMJ_ERR_CAPACITY;

    rmj_u32 leaf_count = (desc->shape.type == RMJ_PHYS_SHAPE_COMPOUND) ? desc->shape.child_count : 1U;
    if (leaf_count == 0U || leaf_count > RMJ_PHYS_MAX_COMPOUND) return RMJ_ERR_INVALID_ARG;
    if (desc->shape.type == RMJ_PHYS_SHAPE_COMPOUND && !desc->shape.children) return RMJ_ERR_INVALID_ARG;
    if (desc->type == RMJ_PHYS_BODY_DYNAMIC) {
        if (desc->shape.type == RMJ_PHYS_SHAPE_COMPOUND) {
            for (rmj_u32 i = 0U; i < leaf_count; ++i) {
                if (leaf_is_static_only(desc->shape.children[i].type)) return RMJ_ERR_INVALID_ARG;
            }
        } else if (leaf_is_static_only(desc->shape.type)) {
            return RMJ_ERR_INVALID_ARG;
        }
    }

    rmj_phys_shape_owned* leaves = (rmj_phys_shape_owned*)rmj_alloc_aligned(
        w->alloc, sizeof(rmj_phys_shape_owned) * (rmj_usize)leaf_count,
        _Alignof(rmj_phys_shape_owned), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS
    );
    if (!leaves) return RMJ_ERR_OUT_OF_MEMORY;
    memset(leaves, 0, sizeof(rmj_phys_shape_owned) * (rmj_usize)leaf_count);

    rmj_f32 min_ext = FLT_MAX;
    rmj_result res = RMJ_OK;
    if (desc->shape.type == RMJ_PHYS_SHAPE_COMPOUND) {
        for (rmj_u32 i = 0U; i < leaf_count; ++i) {
            if (desc->shape.children[i].type == RMJ_PHYS_SHAPE_COMPOUND) {
                res = RMJ_ERR_INVALID_ARG; break;
            }
            res = copy_leaf(w->alloc, &desc->shape.children[i], &leaves[i], &min_ext);
            if (!rmj_result_is_ok(res)) break;
        }
    } else {
        rmj_phys_shape_leaf single = desc->shape.leaf;
        single.type = desc->shape.type;
        res = copy_leaf(w->alloc, &single, &leaves[0], &min_ext);
    }

    if (!rmj_result_is_ok(res)) {
        for (rmj_u32 i = 0U; i < leaf_count; ++i) free_leaf_owned(w->alloc, &leaves[i]);
        rmj_free_aligned(w->alloc, leaves, sizeof(rmj_phys_shape_owned) * (rmj_usize)leaf_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
        return res;
    }

    rmj_handle h;
    res = rmj_handle_pool_alloc(&w->body_handles, &h);
    if (!rmj_result_is_ok(res) || h.index >= w->max_bodies) {
        if (rmj_result_is_ok(res)) (void)rmj_handle_pool_free(&w->body_handles, h);
        for (rmj_u32 i = 0U; i < leaf_count; ++i) free_leaf_owned(w->alloc, &leaves[i]);
        rmj_free_aligned(w->alloc, leaves, sizeof(rmj_phys_shape_owned) * (rmj_usize)leaf_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
        return rmj_result_is_ok(res) ? RMJ_ERR_CAPACITY : res;
    }

    rmj_phys_body* b = &w->bodies[h.index];
    memset(b, 0, sizeof(*b));
    b->active = true;
    b->handle.handle = h;
    b->entity = desc->entity;
    b->type = desc->type;
    b->root_shape_type = desc->shape.type;
    b->leaves = leaves;
    b->leaf_count = leaf_count;
    b->position = desc->position;
    rmj_f32 qlen = desc->rotation.x * desc->rotation.x + desc->rotation.y * desc->rotation.y +
                   desc->rotation.z * desc->rotation.z + desc->rotation.w * desc->rotation.w;
    b->rotation = (qlen > 1e-8f) ? rmj_quat_norm(desc->rotation) : rmj_quat_id();
    b->prev_position = b->position;
    b->prev_rotation = b->rotation;
    b->linear_vel = desc->linear_velocity;
    b->angular_vel = desc->angular_velocity;
    b->base_mass = (desc->mass > 0.0f) ? desc->mass : 1.0f;
    b->mass = (desc->type == RMJ_PHYS_BODY_DYNAMIC) ? b->base_mass : 0.0f;
    b->inv_mass = (desc->type == RMJ_PHYS_BODY_DYNAMIC) ? (1.0f / b->mass) : 0.0f;
    b->friction = desc->friction >= 0.0f ? desc->friction : 0.5f;
    b->restitution = clampf(desc->restitution, 0.0f, 1.0f);
    b->linear_damping = desc->linear_damping >= 0.0f ? desc->linear_damping : 0.02f;
    b->angular_damping = desc->angular_damping >= 0.0f ? desc->angular_damping : 0.05f;
    b->layer = desc->layer ? desc->layer : RMJ_PHYS_LAYER_DEFAULT;
    b->mask = desc->mask ? desc->mask : RMJ_PHYS_LAYER_ALL;
    b->is_trigger = desc->is_trigger;
    b->enable_ccd = desc->enable_ccd;
    b->allow_sleep = desc->allow_sleep;
    b->lock_rotation = desc->lock_rotation;
    b->sleeping = (desc->type == RMJ_PHYS_BODY_DYNAMIC) && desc->start_sleeping;
    b->break_impulse = (isfinite(desc->break_impulse) && desc->break_impulse > 0.0f) ? desc->break_impulse : 0.0f;
    b->min_extent = (min_ext < FLT_MAX && min_ext > 1e-5f) ? min_ext : 0.1f;

    b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded);
    b->inv_inertia_local = compute_inv_inertia(b);
    b->bvh_proxy = RMJ_PHYS_DBVT_NULL;
    if (!b->unbounded) {
        rmj_dbvt* tree = (b->type == RMJ_PHYS_BODY_DYNAMIC) ? &w->dynamic_bvh : &w->static_bvh;
        b->bvh_proxy = rmj_dbvt_insert(tree, b->world_aabb, h.index);
        if (b->bvh_proxy == RMJ_PHYS_DBVT_NULL) {
            for (rmj_u32 i = 0U; i < leaf_count; ++i) free_leaf_owned(w->alloc, &leaves[i]);
            rmj_free_aligned(w->alloc, leaves, sizeof(rmj_phys_shape_owned) * (rmj_usize)leaf_count,
                             RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
            memset(b, 0, sizeof(*b));
            (void)rmj_handle_pool_free(&w->body_handles, h);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
    }

    out_body->handle = h;
    return RMJ_OK;
}

rmj_result rmj_physics_body_destroy(rmj_physics_world* w, rmj_phys_body_h body) {
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;

    /* Detach any vehicles bound to this chassis body */
    for (rmj_u32 vi = 0U; vi < w->max_vehicles; ++vi) {
        rmj_phys_vehicle* v = &w->vehicles[vi];
        if (v->active && rmj_handle_eq(v->chassis.handle, body.handle)) {
            rmj_phys_vehicle_h vh = v->handle;
            v->active = false;
            (void)rmj_handle_pool_free(&w->vehicle_handles, vh.handle);
        }
    }

    /* Detach any active or broken joints referencing this body and wake surviving partner */
    for (rmj_u32 ji = 0U; ji < w->max_joints; ++ji) {
        rmj_phys_joint* j = &w->joints[ji];
        bool match_a = rmj_handle_eq(j->body_a.handle, body.handle);
        bool match_b = rmj_handle_eq(j->body_b.handle, body.handle);
        if ((j->active || j->broken) && (match_a || match_b)) {
            rmj_phys_body* other = get_body_mut(w, match_a ? j->body_b : j->body_a);
            if (other && other->type == RMJ_PHYS_BODY_DYNAMIC) {
                other->sleeping = false;
                other->sleep_timer = 0.0f;
            }
            rmj_phys_joint_h jh = j->handle;
            j->active = false;
            j->broken = false;
            (void)rmj_handle_pool_free(&w->joint_handles, jh.handle);
        }
    }

    if (!b->unbounded && b->bvh_proxy != RMJ_PHYS_DBVT_NULL) {
        rmj_dbvt* tree = (b->type == RMJ_PHYS_BODY_DYNAMIC) ? &w->dynamic_bvh : &w->static_bvh;
        rmj_dbvt_remove(tree, b->bvh_proxy);
        b->bvh_proxy = RMJ_PHYS_DBVT_NULL;
    }

    wake_overlapping_bodies(w, b->world_aabb, b->unbounded, body.handle.index);
    free_body_shapes(w->alloc, b);
    b->active = false;
    return rmj_handle_pool_free(&w->body_handles, body.handle);
}

rmj_result rmj_physics_body_validate(const rmj_physics_world* w, rmj_phys_body_h body) {
    if (!w) return RMJ_ERR_INVALID_ARG;
    return rmj_handle_pool_validate(&w->body_handles, body.handle);
}

rmj_result rmj_physics_body_get_state(const rmj_physics_world* w, rmj_phys_body_h body,
                                      rmj_phys_body_state* out_state) {
    if (!out_state) return RMJ_ERR_INVALID_ARG;
    const rmj_phys_body* b = get_body_const(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    out_state->position = b->position;
    out_state->rotation = b->rotation;
    out_state->linear_velocity = b->linear_vel;
    out_state->angular_velocity = b->angular_vel;
    out_state->sleeping = b->sleeping;
    out_state->active = b->active;
    return RMJ_OK;
}

rmj_result rmj_physics_body_set_pose(rmj_physics_world* w, rmj_phys_body_h body,
                                     rmj_vec3 position, rmj_quat rotation) {
    if (!v3_finite(position) || !quat_finite(rotation)) return RMJ_ERR_INVALID_ARG;
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    rmj_aabb old_box = b->world_aabb;
    bool old_unb = b->unbounded;
    rmj_vec3 disp = rmj_v3_sub(position, b->position);
    b->position = position;
    rmj_f32 qlen = rotation.x * rotation.x + rotation.y * rotation.y +
                   rotation.z * rotation.z + rotation.w * rotation.w;
    b->rotation = (qlen > 1e-8f) ? rmj_quat_norm(rotation) : rmj_quat_id();
    b->prev_position = b->position;
    b->prev_rotation = b->rotation;
    b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded);
    body_sync_bvh(w, b, disp);
    b->sleeping = false;
    b->sleep_timer = 0.0f;
    wake_overlapping_bodies(w, old_box, old_unb, body.handle.index);
    wake_overlapping_bodies(w, b->world_aabb, b->unbounded, body.handle.index);
    return RMJ_OK;
}

rmj_result rmj_physics_body_set_velocity(rmj_physics_world* w, rmj_phys_body_h body,
                                         rmj_vec3 linear_vel, rmj_vec3 angular_vel) {
    if (!v3_finite(linear_vel) || !v3_finite(angular_vel)) return RMJ_ERR_INVALID_ARG;
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    b->linear_vel = linear_vel;
    b->angular_vel = b->lock_rotation ? rmj_v3(0.0f, 0.0f, 0.0f) : angular_vel;
    b->sleeping = false;
    b->sleep_timer = 0.0f;
    return RMJ_OK;
}

rmj_result rmj_physics_body_add_force(rmj_physics_world* w, rmj_phys_body_h body, rmj_vec3 force) {
    if (!v3_finite(force)) return RMJ_ERR_INVALID_ARG;
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    if (b->type != RMJ_PHYS_BODY_DYNAMIC) return RMJ_OK;
    b->force_accum = rmj_v3_add(b->force_accum, force);
    if (rmj_v3_len_sq(force) > 1e-10f) { b->sleeping = false; b->sleep_timer = 0.0f; }
    return RMJ_OK;
}

rmj_result rmj_physics_body_add_force_at_point(rmj_physics_world* w, rmj_phys_body_h body,
                                               rmj_vec3 force, rmj_vec3 world_point) {
    if (!v3_finite(force) || !v3_finite(world_point)) return RMJ_ERR_INVALID_ARG;
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    if (b->type != RMJ_PHYS_BODY_DYNAMIC) return RMJ_OK;
    b->force_accum = rmj_v3_add(b->force_accum, force);
    if (!b->lock_rotation) {
        rmj_vec3 r = rmj_v3_sub(world_point, b->position);
        b->torque_accum = rmj_v3_add(b->torque_accum, rmj_v3_cross(r, force));
    }
    if (rmj_v3_len_sq(force) > 1e-10f) { b->sleeping = false; b->sleep_timer = 0.0f; }
    return RMJ_OK;
}

rmj_result rmj_physics_body_add_torque(rmj_physics_world* w, rmj_phys_body_h body, rmj_vec3 torque) {
    if (!v3_finite(torque)) return RMJ_ERR_INVALID_ARG;
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    if (b->type != RMJ_PHYS_BODY_DYNAMIC || b->lock_rotation) return RMJ_OK;
    b->torque_accum = rmj_v3_add(b->torque_accum, torque);
    if (rmj_v3_len_sq(torque) > 1e-10f) { b->sleeping = false; b->sleep_timer = 0.0f; }
    return RMJ_OK;
}

rmj_result rmj_physics_body_add_impulse(rmj_physics_world* w, rmj_phys_body_h body, rmj_vec3 impulse) {
    if (!v3_finite(impulse)) return RMJ_ERR_INVALID_ARG;
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    if (b->type != RMJ_PHYS_BODY_DYNAMIC) return RMJ_OK;
    b->linear_vel = rmj_v3_add(b->linear_vel, rmj_v3_scale(impulse, b->inv_mass));
    if (rmj_v3_len_sq(impulse) > 1e-10f) { b->sleeping = false; b->sleep_timer = 0.0f; }
    return RMJ_OK;
}

rmj_result rmj_physics_body_wake(rmj_physics_world* w, rmj_phys_body_h body) {
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    b->sleeping = false;
    b->sleep_timer = 0.0f;
    return RMJ_OK;
}

rmj_result rmj_physics_body_get_type(const rmj_physics_world* w, rmj_phys_body_h body,
                                     rmj_phys_body_type* out_type) {
    if (!out_type) return RMJ_ERR_INVALID_ARG;
    const rmj_phys_body* b = get_body_const(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    *out_type = b->type;
    return RMJ_OK;
}

rmj_result rmj_physics_body_set_type(rmj_physics_world* w, rmj_phys_body_h body,
                                     rmj_phys_body_type type, rmj_f32 dynamic_mass) {
    if ((rmj_u32)type > (rmj_u32)RMJ_PHYS_BODY_DYNAMIC ||
        !isfinite(dynamic_mass) || dynamic_mass < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    if (type == RMJ_PHYS_BODY_DYNAMIC) {
        if (b->unbounded) return RMJ_ERR_INVALID_ARG;
        for (rmj_u32 i = 0U; i < b->leaf_count; ++i) {
            if (leaf_is_static_only(b->leaves[i].type)) return RMJ_ERR_INVALID_ARG;
        }
    }

    bool old_dyn = (b->type == RMJ_PHYS_BODY_DYNAMIC);
    bool new_dyn = (type == RMJ_PHYS_BODY_DYNAMIC);
    if (old_dyn != new_dyn && !b->unbounded && b->bvh_proxy != RMJ_PHYS_DBVT_NULL) {
        rmj_dbvt* old_tree = old_dyn ? &w->dynamic_bvh : &w->static_bvh;
        rmj_dbvt* new_tree = new_dyn ? &w->dynamic_bvh : &w->static_bvh;
        rmj_u32 new_proxy = rmj_dbvt_insert(new_tree, b->world_aabb, body.handle.index);
        if (new_proxy == RMJ_PHYS_DBVT_NULL) {
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        rmj_dbvt_remove(old_tree, b->bvh_proxy);
        b->bvh_proxy = new_proxy;
    }

    b->type = type;
    b->force_accum = rmj_v3(0.0f, 0.0f, 0.0f);
    b->torque_accum = rmj_v3(0.0f, 0.0f, 0.0f);
    if (new_dyn) {
        if (dynamic_mass > 0.0f) b->base_mass = dynamic_mass;
        b->mass = (b->base_mass > 0.0f) ? b->base_mass : 1.0f;
        b->inv_mass = 1.0f / b->mass;
        b->inv_inertia_local = compute_inv_inertia(b);
    } else {
        if (dynamic_mass > 0.0f) b->base_mass = dynamic_mass;
        b->mass = 0.0f;
        b->inv_mass = 0.0f;
        b->inv_inertia_local = rmj_v3(0.0f, 0.0f, 0.0f);
        if (type == RMJ_PHYS_BODY_STATIC) {
            b->linear_vel = rmj_v3(0.0f, 0.0f, 0.0f);
            b->angular_vel = rmj_v3(0.0f, 0.0f, 0.0f);
        }
    }
    b->sleeping = false;
    b->sleep_timer = 0.0f;
    wake_overlapping_bodies(w, b->world_aabb, b->unbounded, body.handle.index);
    return RMJ_OK;
}

rmj_result rmj_physics_body_set_filter(rmj_physics_world* w, rmj_phys_body_h body,
                                       rmj_u32 layer, rmj_u32 mask) {
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    b->layer = layer;
    b->mask = mask;
    b->sleeping = false;
    b->sleep_timer = 0.0f;
    wake_overlapping_bodies(w, b->world_aabb, b->unbounded, body.handle.index);
    return RMJ_OK;
}

/* ---- Vehicles ---- */

rmj_result rmj_physics_vehicle_create(rmj_physics_world* w, const rmj_phys_vehicle_desc* desc,
                                      rmj_phys_vehicle_h* out_vehicle) {
    if (!w || !desc || !out_vehicle || desc->struct_size < sizeof(rmj_phys_vehicle_desc) ||
        desc->wheel_count == 0U || desc->wheel_count > RMJ_PHYS_MAX_WHEELS) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_vehicle = RMJ_PHYS_VEHICLE_INVALID;
    rmj_phys_body* ch = get_body_mut(w, desc->chassis);
    if (!ch || ch->type != RMJ_PHYS_BODY_DYNAMIC) return RMJ_ERR_INVALID_ARG;
    for (rmj_u32 i = 0U; i < desc->wheel_count; ++i) {
        const rmj_phys_wheel_desc* wd = &desc->wheels[i];
        if (!v3_finite(wd->hardpoint_local) ||
            !isfinite(wd->rest_length) || wd->rest_length <= 0.0f ||
            !isfinite(wd->wheel_radius) || wd->wheel_radius <= 0.0f ||
            !isfinite(wd->suspension_stiffness) || wd->suspension_stiffness < 0.0f ||
            !isfinite(wd->suspension_damping) || wd->suspension_damping < 0.0f ||
            !isfinite(wd->tire_grip) || wd->tire_grip < 0.0f ||
            !isfinite(wd->max_force) || wd->max_force < 0.0f) {
            return RMJ_ERR_INVALID_ARG;
        }
    }
    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&w->vehicle_handles, &h);
    if (!rmj_result_is_ok(r)) return r;
    if (h.index >= w->max_vehicles) {
        (void)rmj_handle_pool_free(&w->vehicle_handles, h);
        return RMJ_ERR_CAPACITY;
    }
    rmj_phys_vehicle* v = &w->vehicles[h.index];
    memset(v, 0, sizeof(*v));
    v->active = true;
    v->handle.handle = h;
    v->chassis = desc->chassis;
    v->wheel_count = desc->wheel_count;
    for (rmj_u32 i = 0U; i < desc->wheel_count; ++i) v->wheels[i] = desc->wheels[i];
    out_vehicle->handle = h;
    return RMJ_OK;
}

rmj_result rmj_physics_vehicle_destroy(rmj_physics_world* w, rmj_phys_vehicle_h vehicle) {
    if (!w || !rmj_result_is_ok(rmj_handle_pool_validate(&w->vehicle_handles, vehicle.handle))) {
        return RMJ_ERR_STALE_HANDLE;
    }
    w->vehicles[vehicle.handle.index].active = false;
    return rmj_handle_pool_free(&w->vehicle_handles, vehicle.handle);
}

rmj_result rmj_physics_vehicle_set_input(rmj_physics_world* w, rmj_phys_vehicle_h vehicle,
                                         const rmj_phys_vehicle_input* input) {
    if (!w || !input || !rmj_result_is_ok(rmj_handle_pool_validate(&w->vehicle_handles, vehicle.handle))) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!isfinite(input->throttle) || !isfinite(input->brake) || input->brake < 0.0f ||
        !isfinite(input->steer_rad) ||
        !isfinite(input->engine_force) || input->engine_force < 0.0f ||
        !isfinite(input->brake_force) || input->brake_force < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_phys_vehicle* v = &w->vehicles[vehicle.handle.index];
    v->input = *input;
    bool has_actuation = (fabsf(input->throttle) > 1e-4f) || (input->brake > 1e-4f) || (fabsf(input->steer_rad) > 1e-4f);
    if (has_actuation) {
        rmj_phys_body* ch = get_body_mut(w, v->chassis);
        if (ch) { ch->sleeping = false; ch->sleep_timer = 0.0f; }
    }
    return RMJ_OK;
}

rmj_result rmj_physics_vehicle_get_wheel_state(const rmj_physics_world* w, rmj_phys_vehicle_h vehicle,
                                               rmj_u32 wheel_idx, rmj_phys_wheel_state* out_state) {
    if (!w || !out_state || !rmj_result_is_ok(rmj_handle_pool_validate(&w->vehicle_handles, vehicle.handle))) {
        return RMJ_ERR_INVALID_ARG;
    }
    const rmj_phys_vehicle* v = &w->vehicles[vehicle.handle.index];
    if (wheel_idx >= v->wheel_count) return RMJ_ERR_INVALID_ARG;
    *out_state = v->states[wheel_idx];
    return RMJ_OK;
}

static bool raycast_for_body(const rmj_physics_world* w, const rmj_phys_body* src,
                             rmj_vec3 origin, rmj_vec3 dir, rmj_f32 max_dist,
                             bool front_face_only, rmj_phys_ray_hit* out_hit) {
    memset(out_hit, 0, sizeof(*out_hit));
    if (!w || !src || !v3_finite(origin) || !v3_finite(dir) || !isfinite(max_dist) || max_dist <= 0.0f) {
        return false;
    }
    rmj_f32 dlen = rmj_v3_len(dir);
    if (!isfinite(dlen) || dlen <= 1e-6f) return false;
    rmj_vec3 ndir = rmj_v3_scale(dir, 1.0f / dlen);
    rmj_f32 best_t = max_dist;
    bool found = false;

    for (rmj_u32 j = 0U; j < w->max_bodies; ++j) {
        const rmj_phys_body* b = &w->bodies[j];
        if (!b->active || b->is_trigger || b == src) continue;
        if (!layers_collide(src, b)) continue;
        rmj_f32 t = 0.0f;
        rmj_vec3 n = rmj_v3(0.0f, 1.0f, 0.0f);
        if (!rmj_phys_raycast_body(b, origin, ndir, best_t, &t, &n) || t > best_t) continue;
        if (front_face_only && rmj_v3_dot(n, ndir) >= 0.0f) continue;
        best_t = t;
        found = true;
        out_hit->hit = true;
        out_hit->body = b->handle;
        out_hit->entity = b->entity;
        out_hit->distance = t;
        out_hit->point = rmj_v3_add(origin, rmj_v3_scale(ndir, t));
        out_hit->normal = n;
    }
    return found;
}

static bool bodies_joint_disabled(const rmj_physics_world* w, rmj_phys_body_h a, rmj_phys_body_h b);

static void stage_vehicles(rmj_physics_world* w, rmj_f32 dt) {
    for (rmj_u32 vi = 0U; vi < w->max_vehicles; ++vi) {
        rmj_phys_vehicle* v = &w->vehicles[vi];
        if (!v->active) continue;
        rmj_phys_body* ch = get_body_mut(w, v->chassis);
        if (!ch || ch->type != RMJ_PHYS_BODY_DYNAMIC || ch->sleeping) continue;

        rmj_u32 driven_count = 0U;
        for (rmj_u32 i = 0U; i < v->wheel_count; ++i) {
            if (v->wheels[i].driven) driven_count++;
        }
        rmj_vec3 up = rmj_quat_rotate_v3(ch->rotation, rmj_v3(0.0f, 1.0f, 0.0f));
        rmj_vec3 down = rmj_v3_neg(up);
        rmj_vec3 right = rmj_quat_rotate_v3(ch->rotation, rmj_v3(1.0f, 0.0f, 0.0f));
        rmj_vec3 fwd = rmj_quat_rotate_v3(ch->rotation, rmj_v3(0.0f, 0.0f, -1.0f));
        rmj_f32 mass_share = ch->mass / (rmj_f32)v->wheel_count;

        for (rmj_u32 i = 0U; i < v->wheel_count; ++i) {
            const rmj_phys_wheel_desc* wd = &v->wheels[i];
            rmj_phys_wheel_state* ws = &v->states[i];
            memset(ws, 0, sizeof(*ws));

            rmj_vec3 hp_world = rmj_v3_add(ch->position, rmj_quat_rotate_v3(ch->rotation, wd->hardpoint_local));
            rmj_f32 ray_len = wd->rest_length + wd->wheel_radius;
            rmj_phys_ray_hit hit;
            if (!raycast_for_body(w, ch, hp_world, down, ray_len, true, &hit)) {
                v->prev_comp[i] = 0.0f;
                v->prev_grounded[i] = false;
                continue;
            }
            rmj_f32 comp = clampf(ray_len - hit.distance, 0.0f, wd->rest_length);
            rmj_f32 comp_vel = v->prev_grounded[i] ? ((comp - v->prev_comp[i]) / dt) : 0.0f;
            v->prev_comp[i] = comp;
            v->prev_grounded[i] = true;

            ws->grounded = true;
            ws->compression = comp;
            ws->contact_point = hit.point;
            ws->contact_normal = hit.normal;

            rmj_vec3 r_pt = rmj_v3_sub(hit.point, ch->position);
            rmj_vec3 vel_at_pt = rmj_v3_add(ch->linear_vel, rmj_v3_cross(ch->angular_vel, r_pt));
            rmj_phys_body* ground_b = get_body_mut(w, hit.body);
            if (ground_b && ground_b->type == RMJ_PHYS_BODY_DYNAMIC) {
                rmj_vec3 r_g = rmj_v3_sub(hit.point, ground_b->position);
                rmj_vec3 vel_g = rmj_v3_add(ground_b->linear_vel, rmj_v3_cross(ground_b->angular_vel, r_g));
                vel_at_pt = rmj_v3_sub(vel_at_pt, vel_g);
            }
            /* Smooth quadratic bump stop past 85% compression + compression-rate damping */
            rmj_f32 norm_comp = (wd->rest_length > 1e-5f) ? (comp / wd->rest_length) : 0.0f;
            rmj_f32 bump_mul = 1.0f;
            if (norm_comp > 0.85f) {
                rmj_f32 t_bump = (norm_comp - 0.85f) / 0.15f;
                bump_mul += t_bump * t_bump * 1.5f;
            }
            rmj_f32 susp_f = comp * wd->suspension_stiffness * bump_mul + comp_vel * wd->suspension_damping;
            if (susp_f < 0.0f) susp_f = 0.0f;
            if (wd->max_force > 0.0f && susp_f > wd->max_force) susp_f = wd->max_force;
            ws->suspension_force = susp_f;

            rmj_vec3 susp_dir = rmj_v3_norm_fallback(rmj_v3_lerp(up, hit.normal, 0.5f), up);
            rmj_vec3 susp_vec = rmj_v3_scale(susp_dir, susp_f);
            (void)rmj_physics_body_add_force_at_point(w, v->chassis, susp_vec, hp_world);

            rmj_quat steer_q = wd->steerable ? rmj_quat_from_axis_angle(up, v->input.steer_rad) : rmj_quat_id();
            rmj_vec3 w_fwd = rmj_quat_rotate_v3(steer_q, fwd);
            rmj_vec3 w_right = rmj_quat_rotate_v3(steer_q, right);
            w_fwd = rmj_v3_norm_fallback(rmj_v3_sub(w_fwd, rmj_v3_scale(hit.normal, rmj_v3_dot(w_fwd, hit.normal))), fwd);
            w_right = rmj_v3_norm_fallback(rmj_v3_sub(w_right, rmj_v3_scale(hit.normal, rmj_v3_dot(w_right, hit.normal))), right);

            /* Mass & dt-aware lateral tire force + longitudinal drive/brake clamped by friction circle */
            rmj_f32 grip = wd->tire_grip > 0.0f ? wd->tire_grip : 1.0f;
            rmj_f32 max_tire_f = susp_f * grip;
            rmj_f32 v_lat = rmj_v3_dot(vel_at_pt, w_right);
            rmj_f32 lat_f = clampf(-v_lat * mass_share * 0.5f / dt, -max_tire_f, max_tire_f);

            rmj_f32 long_f = 0.0f;
            if (wd->driven && driven_count > 0U) {
                long_f += (v->input.engine_force * clampf(v->input.throttle, -1.0f, 1.0f)) / (rmj_f32)driven_count;
            }
            if (v->input.brake > 0.0f) {
                rmj_f32 vf = rmj_v3_dot(vel_at_pt, w_fwd);
                rmj_f32 max_bf = v->input.brake_force * clampf(v->input.brake, 0.0f, 1.0f);
                rmj_f32 stop_f = -vf * mass_share / dt;
                long_f += clampf(stop_f, -max_bf, max_bf);
            }

            rmj_f32 total_f_sq = lat_f * lat_f + long_f * long_f;
            if (total_f_sq > max_tire_f * max_tire_f && total_f_sq > 1e-8f) {
                rmj_f32 s = max_tire_f / sqrtf(total_f_sq);
                lat_f *= s;
                long_f *= s;
            }

            rmj_vec3 tire_vec = rmj_v3_add(rmj_v3_scale(w_right, lat_f), rmj_v3_scale(w_fwd, long_f));
            (void)rmj_physics_body_add_force_at_point(w, v->chassis, tire_vec, hit.point);
            if (ground_b && ground_b->type == RMJ_PHYS_BODY_DYNAMIC) {
                (void)rmj_physics_body_add_force_at_point(w, hit.body, rmj_v3_neg(rmj_v3_add(susp_vec, tire_vec)), hit.point);
            }
        }
    }
}

/* ---- Simulation Step Stages ---- */

static void integrate_rotation(rmj_phys_body* b, rmj_f32 dt) {
    if (b->lock_rotation || rmj_v3_len_sq(b->angular_vel) < 1e-10f) return;
    rmj_quat dq = { b->angular_vel.x, b->angular_vel.y, b->angular_vel.z, 0.0f };
    rmj_quat spin = rmj_quat_mul(dq, b->rotation);
    b->rotation.x += 0.5f * spin.x * dt;
    b->rotation.y += 0.5f * spin.y * dt;
    b->rotation.z += 0.5f * spin.z * dt;
    b->rotation.w += 0.5f * spin.w * dt;
    b->rotation = rmj_quat_norm(b->rotation);
}

static void stage_integrate(rmj_physics_world* w, rmj_f32 dt) {
    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        rmj_phys_body* b = &w->bodies[i];
        if (!b->active || b->type != RMJ_PHYS_BODY_DYNAMIC || b->sleeping) continue;

        if (!v3_finite(b->linear_vel)) b->linear_vel = rmj_v3(0.0f, 0.0f, 0.0f);
        if (!v3_finite(b->angular_vel)) b->angular_vel = rmj_v3(0.0f, 0.0f, 0.0f);
        if (!v3_finite(b->force_accum)) b->force_accum = rmj_v3(0.0f, 0.0f, 0.0f);
        if (!v3_finite(b->torque_accum)) b->torque_accum = rmj_v3(0.0f, 0.0f, 0.0f);

        b->prev_position = b->position;
        b->prev_rotation = b->rotation;

        /* Unconditionally stable rational damping */
        rmj_vec3 acc = rmj_v3_add(w->gravity, rmj_v3_scale(b->force_accum, b->inv_mass));
        b->linear_vel = rmj_v3_add(b->linear_vel, rmj_v3_scale(acc, dt));
        b->linear_vel = rmj_v3_scale(b->linear_vel, 1.0f / (1.0f + b->linear_damping * dt));

        if (!b->lock_rotation) {
            rmj_vec3 ang_acc = apply_inv_inertia_world(b, b->torque_accum);
            b->angular_vel = rmj_v3_add(b->angular_vel, rmj_v3_scale(ang_acc, dt));
            b->angular_vel = rmj_v3_scale(b->angular_vel, 1.0f / (1.0f + b->angular_damping * dt));
        } else {
            b->angular_vel = rmj_v3(0.0f, 0.0f, 0.0f);
        }
        if (!v3_finite(b->linear_vel)) b->linear_vel = rmj_v3(0.0f, 0.0f, 0.0f);
        if (!v3_finite(b->angular_vel)) b->angular_vel = rmj_v3(0.0f, 0.0f, 0.0f);

        b->force_accum = rmj_v3(0.0f, 0.0f, 0.0f);
        b->torque_accum = rmj_v3(0.0f, 0.0f, 0.0f);

        rmj_f32 speed = rmj_v3_len(b->linear_vel);
        rmj_f32 disp = speed * dt;
        if (b->enable_ccd && !b->is_trigger && disp > b->min_extent * 0.5f) {
            rmj_vec3 dir = rmj_v3_scale(b->linear_vel, 1.0f / speed);
            rmj_phys_ray_hit hit;
            if (raycast_for_body(w, b, b->position, dir, disp + b->min_extent, true, &hit)) {
                const rmj_phys_body* other = get_body_const(w, hit.body);
                if (other && !other->is_trigger && !bodies_joint_disabled(w, b->handle, other->handle)) {
                    rmj_f32 safe_dist = hit.distance - b->min_extent * 0.9f;
                    if (safe_dist < 0.0f) safe_dist = 0.0f;
                    rmj_f32 frac = (disp > 1e-6f) ? clampf(safe_dist / disp, 0.0f, 1.0f) : 1.0f;
                    b->position = rmj_v3_add(b->position, rmj_v3_scale(dir, safe_dist));
                    integrate_rotation(b, dt * frac);
                    b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded);
                    body_sync_bvh(w, b, rmj_v3_sub(b->position, b->prev_position));
                    w->stats.ccd_substeps++;
                    continue;
                }
            }
            /* Overflow-safe substep count in double */
            double raw_steps = ceil((double)disp / (double)(b->min_extent * 0.5f));
            rmj_u32 steps = (raw_steps > 16.0) ? 16U : ((raw_steps < 1.0) ? 1U : (rmj_u32)raw_steps);
            rmj_f32 sub_dt = dt / (rmj_f32)steps;
            for (rmj_u32 s = 0U; s < steps; ++s) {
                b->position = rmj_v3_add(b->position, rmj_v3_scale(b->linear_vel, sub_dt));
                integrate_rotation(b, sub_dt);
                b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded);
                w->stats.ccd_substeps++;
                bool stop = false;
                for (rmj_u32 j = 0U; j < w->max_bodies; ++j) {
                    if (j == i || !w->bodies[j].active || w->bodies[j].is_trigger) continue;
                    if (!layers_collide(b, &w->bodies[j])) continue;
                    if (bodies_joint_disabled(w, b->handle, w->bodies[j].handle)) continue;
                    if (!b->unbounded && !w->bodies[j].unbounded && !rmj_aabb_intersects(b->world_aabb, w->bodies[j].world_aabb)) continue;
                    rmj_vec3 cp, cn; rmj_f32 pen = 0.0f;
                    if (rmj_phys_collide_bodies(b, &w->bodies[j], &cp, &cn, &pen)) { stop = true; break; }
                }
                if (stop) break;
            }
            body_sync_bvh(w, b, rmj_v3_sub(b->position, b->prev_position));
            continue;
        }

        b->position = rmj_v3_add(b->position, rmj_v3_scale(b->linear_vel, dt));
        integrate_rotation(b, dt);
        b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded);
        body_sync_bvh(w, b, rmj_v3_sub(b->position, b->prev_position));
    }
}

static rmj_u32 push_event(rmj_physics_world* w, const rmj_phys_contact_event* ev) {
    if (w->event_count >= w->event_cap) {
        if (!rmj_result_is_ok(grow_array(w->alloc, (void**)&w->events, &w->event_cap,
                                         sizeof(rmj_phys_contact_event), _Alignof(rmj_phys_contact_event),
                                         w->event_count + 1U))) {
            w->overflow_events++;
            return UINT32_MAX;
        }
    }
    rmj_u32 idx = w->event_count++;
    w->events[idx] = *ev;
    return idx;
}

static const rmj_phys_pair_prev* find_prev_pair(const rmj_physics_world* w, rmj_phys_pair_id pid, rmj_phys_pair_prev** out_mut) {
    for (rmj_u32 p = 0U; p < w->prev_pair_count; ++p) {
        if (rmj_phys_pair_id_eq(w->prev_pairs[p].pair_id, pid)) {
            if (out_mut) *out_mut = &w->prev_pairs[p];
            return &w->prev_pairs[p];
        }
    }
    return NULL;
}

typedef struct bp_query_ctx {
    rmj_physics_world* w;
    rmj_u32 i;
    rmj_u32 bp_pairs;
    rmj_u32 next_pair_count;
} bp_query_ctx;

static bool bodies_joint_disabled(const rmj_physics_world* w, rmj_phys_body_h a, rmj_phys_body_h b) {
    for (rmj_u32 ji = 0U; ji < w->max_joints; ++ji) {
        const rmj_phys_joint* j = &w->joints[ji];
        if (!j->active || j->collide_connected) continue;
        if ((rmj_handle_eq(j->body_a.handle, a.handle) && rmj_handle_eq(j->body_b.handle, b.handle)) ||
            (rmj_handle_eq(j->body_a.handle, b.handle) && rmj_handle_eq(j->body_b.handle, a.handle))) {
            return true;
        }
    }
    return false;
}

static void bp_test_pair(bp_query_ctx* ctx, rmj_u32 j) {
    rmj_physics_world* w = ctx->w;
    rmj_u32 i = ctx->i;
    if (i == j) return;
    rmj_phys_body* a = &w->bodies[i];
    rmj_phys_body* b = &w->bodies[j];
    if (!a->active || !b->active) return;
    /* Canonical ordering when both are awake dynamic; always test against sleeping dynamic or static */
    if (b->type == RMJ_PHYS_BODY_DYNAMIC && !b->sleeping && j < i) return;
    if (!layers_collide(a, b)) return;
    if (!a->unbounded && !b->unbounded && !rmj_aabb_intersects(a->world_aabb, b->world_aabb)) return;
    if (bodies_joint_disabled(w, a->handle, b->handle)) return;

    /* Ensure deterministic (min_idx, max_idx) contact ordering */
    rmj_u32 ia = i, ib = j;
    if (ia > ib) { ia = j; ib = i; a = &w->bodies[ia]; b = &w->bodies[ib]; }

    ctx->bp_pairs++;
    rmj_phys_manifold man;
    if (!rmj_phys_collide_bodies_manifold(a, b, &man) || man.count == 0U) return;

    if (a->sleeping && b->type == RMJ_PHYS_BODY_DYNAMIC && !b->sleeping) { a->sleeping = false; a->sleep_timer = 0.0f; }
    if (b->sleeping && a->type == RMJ_PHYS_BODY_DYNAMIC && !a->sleeping) { b->sleeping = false; b->sleep_timer = 0.0f; }

    rmj_phys_pair_id pid = rmj_phys_make_pair_id(a->handle, b->handle);
    bool trig = a->is_trigger || b->is_trigger;

    rmj_phys_pair_prev* prev_mut = NULL;
    const rmj_phys_pair_prev* prev = find_prev_pair(w, pid, &prev_mut);
    bool existed = (prev != NULL);
    if (prev_mut) prev_mut->seen = true;

    /* Find deepest point for event metadata */
    rmj_u32 deep_k = 0U;
    for (rmj_u32 k = 1U; k < man.count; ++k) {
        if (man.penetrations[k] > man.penetrations[deep_k]) deep_k = k;
    }
    rmj_phys_contact_event ev;
    memset(&ev, 0, sizeof(ev));
    ev.body_a = a->handle;
    ev.body_b = b->handle;
    ev.entity_a = a->entity;
    ev.entity_b = b->entity;
    ev.point = man.points[deep_k];
    ev.normal = man.normal;
    ev.penetration = man.penetrations[deep_k];
    ev.phase = existed ? RMJ_PHYS_CONTACT_STAY : RMJ_PHYS_CONTACT_ENTER;
    ev.is_trigger = trig;
    rmj_u32 ev_idx = push_event(w, &ev);

    rmj_vec3 t0, t1;
    build_tangent_basis(man.normal, &t0, &t1);
    rmj_f32 mu = sqrtf(a->friction * b->friction);
    rmj_f32 rest = a->restitution > b->restitution ? a->restitution : b->restitution;

    for (rmj_u32 k = 0U; k < man.count; ++k) {
        if (w->contact_count >= w->contact_cap) {
            if (!rmj_result_is_ok(grow_array(w->alloc, (void**)&w->contacts, &w->contact_cap,
                                             sizeof(rmj_phys_contact), _Alignof(rmj_phys_contact),
                                             w->contact_count + 1U))) {
                w->overflow_contacts++;
                break;
            }
        }
        rmj_phys_contact* c = &w->contacts[w->contact_count++];
        c->idx_a = ia;
        c->idx_b = ib;
        c->pair_id = pid;
        c->feature_id = man.feature_ids[k];
        c->event_index = ev_idx;
        c->point = man.points[k];
        c->normal = man.normal;
        c->tangent[0] = t0;
        c->tangent[1] = t1;
        c->penetration = man.penetrations[k];
        c->normal_impulse = 0.0f;
        c->tangent_impulse[0] = 0.0f;
        c->tangent_impulse[1] = 0.0f;
        c->friction = mu;
        c->restitution = rest;
        c->bias_vel = 0.0f;
        c->is_trigger = trig;

        /* Warm-start cached impulse from previous step with spatial+normal drift guard & tangent reprojection */
        if (prev && !trig) {
            rmj_f32 best_d2 = 0.04f; /* 0.2m drift rejection threshold */
            rmj_i32 match_wk = -1;
            for (rmj_u32 wk = 0U; wk < prev->warm_count; ++wk) {
                if (prev->warm[wk].feature_id != c->feature_id) continue;
                rmj_f32 nd = rmj_v3_dot(prev->warm[wk].normal, c->normal);
                rmj_f32 d2 = rmj_v3_len_sq(rmj_v3_sub(prev->warm[wk].point, c->point));
                if (nd >= 0.85f && d2 < best_d2) {
                    best_d2 = d2;
                    match_wk = (rmj_i32)wk;
                }
            }
            if (match_wk < 0) {
                for (rmj_u32 wk = 0U; wk < prev->warm_count; ++wk) {
                    rmj_f32 nd = rmj_v3_dot(prev->warm[wk].normal, c->normal);
                    rmj_f32 d2 = rmj_v3_len_sq(rmj_v3_sub(prev->warm[wk].point, c->point));
                    if (nd >= 0.9f && d2 < 0.01f && d2 < best_d2) {
                        best_d2 = d2;
                        match_wk = (rmj_i32)wk;
                    }
                }
            }
            if (match_wk >= 0) {
                const rmj_phys_warm_point* wp = &prev->warm[match_wk];
                c->normal_impulse = wp->normal_impulse;
                rmj_vec3 old_t = rmj_v3_add(rmj_v3_scale(wp->tangent[0], wp->tangent_impulse[0]),
                                            rmj_v3_scale(wp->tangent[1], wp->tangent_impulse[1]));
                c->tangent_impulse[0] = rmj_v3_dot(old_t, c->tangent[0]);
                c->tangent_impulse[1] = rmj_v3_dot(old_t, c->tangent[1]);
            }
        }
    }

    if (ctx->next_pair_count >= w->pair_cap) {
        if (w->pair_cap <= UINT32_MAX / 2U) {
            rmj_u32 old_cap = w->pair_cap;
            rmj_u32 new_cap = old_cap ? old_cap * 2U : 256U;
            rmj_usize ob = 0U, nb = 0U;
            if (rmj_mul_size_checked((rmj_usize)old_cap, sizeof(rmj_phys_pair_prev), &ob) &&
                rmj_mul_size_checked((rmj_usize)new_cap, sizeof(rmj_phys_pair_prev), &nb)) {
                rmj_phys_pair_prev* np_buf = (rmj_phys_pair_prev*)rmj_alloc_aligned(
                    w->alloc, nb, _Alignof(rmj_phys_pair_prev), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
                rmj_phys_pair_prev* pp_buf = (rmj_phys_pair_prev*)rmj_alloc_aligned(
                    w->alloc, nb, _Alignof(rmj_phys_pair_prev), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
                if (np_buf && pp_buf) {
                    memcpy(np_buf, w->next_pairs, ob);
                    memcpy(pp_buf, w->prev_pairs, ob);
                    rmj_free_aligned(w->alloc, w->next_pairs, ob, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
                    rmj_free_aligned(w->alloc, w->prev_pairs, ob, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
                    w->next_pairs = np_buf;
                    w->prev_pairs = pp_buf;
                    w->pair_cap = new_cap;
                } else {
                    if (np_buf) rmj_free_aligned(w->alloc, np_buf, nb, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
                    if (pp_buf) rmj_free_aligned(w->alloc, pp_buf, nb, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
                }
            }
        }
    }
    if (ctx->next_pair_count < w->pair_cap) {
        rmj_phys_pair_prev* np = &w->next_pairs[ctx->next_pair_count++];
        memset(np, 0, sizeof(*np));
        np->pair_id = pid;
        np->entity_a = a->entity;
        np->entity_b = b->entity;
        np->is_trigger = trig;
        np->seen = true;
    }
}

static void bp_dbvt_visit(rmj_u32 body_idx, void* vctx) {
    bp_test_pair((bp_query_ctx*)vctx, body_idx);
}

static void stage_broad_and_narrowphase(rmj_physics_world* w) {
    w->contact_count = 0U;
    w->event_count = 0U;
    bp_query_ctx ctx = { w, 0U, 0U, 0U };

    for (rmj_u32 p = 0U; p < w->prev_pair_count; ++p) w->prev_pairs[p].seen = false;

    /* Gather unbounded (infinite plane) bodies dynamically (no 64-plane drop cap) */
    rmj_u32 unb_stack[64];
    rmj_u32* unb_ids = unb_stack;
    rmj_u32 unb_cnt = 0U;
    bool unb_heap = false;
    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        if (w->bodies[i].active && w->bodies[i].unbounded) unb_cnt++;
    }
    if (unb_cnt > 64U) {
        unb_ids = (rmj_u32*)rmj_alloc_aligned(
            w->alloc, sizeof(rmj_u32) * (rmj_usize)unb_cnt, _Alignof(rmj_u32),
            RMJ_ALLOC_SCRATCH, RMJ_MEM_PHYSICS);
        if (unb_ids) { unb_heap = true; }
        else { unb_ids = unb_stack; unb_cnt = 64U; }
    }
    rmj_u32 unb_fill = 0U;
    for (rmj_u32 i = 0U; i < w->max_bodies && unb_fill < unb_cnt; ++i) {
        if (w->bodies[i].active && w->bodies[i].unbounded) {
            unb_ids[unb_fill++] = i;
        }
    }

    /* Split DBVT broadphase: only awake dynamic bodies initiate queries */
    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        const rmj_phys_body* a = &w->bodies[i];
        if (!a->active || a->type != RMJ_PHYS_BODY_DYNAMIC || a->sleeping) continue;
        ctx.i = i;
        rmj_dbvt_query_aabb(&w->dynamic_bvh, a->world_aabb, bp_dbvt_visit, &ctx);
        rmj_dbvt_query_aabb(&w->static_bvh, a->world_aabb, bp_dbvt_visit, &ctx);
        for (rmj_u32 u = 0U; u < unb_fill; ++u) {
            bp_test_pair(&ctx, unb_ids[u]);
        }
    }
    if (unb_heap) {
        rmj_free_aligned(w->alloc, unb_ids, sizeof(rmj_u32) * (rmj_usize)unb_cnt,
                         RMJ_ALLOC_SCRATCH, RMJ_MEM_PHYSICS);
    }
    rmj_u32 next_pair_count = ctx.next_pair_count;
    rmj_u32 bp_pairs = ctx.bp_pairs;

    for (rmj_u32 p = 0U; p < w->prev_pair_count; ++p) {
        if (!w->prev_pairs[p].seen) {
            const rmj_phys_body* pa = get_body_const(w, w->prev_pairs[p].pair_id.a);
            const rmj_phys_body* pb = get_body_const(w, w->prev_pairs[p].pair_id.b);
            bool still_sleeping_pair = false;
            if (pa && pb && layers_collide(pa, pb)) {
                bool a_asleep_or_static = (pa->type != RMJ_PHYS_BODY_DYNAMIC || pa->sleeping);
                bool b_asleep_or_static = (pb->type != RMJ_PHYS_BODY_DYNAMIC || pb->sleeping);
                if (a_asleep_or_static && b_asleep_or_static) {
                    if (pa->unbounded || pb->unbounded || rmj_aabb_intersects(pa->world_aabb, pb->world_aabb)) {
                        still_sleeping_pair = true;
                    }
                }
            }
            if (still_sleeping_pair) {
                if (next_pair_count < w->pair_cap) {
                    w->next_pairs[next_pair_count++] = w->prev_pairs[p];
                }
                continue;
            }
            rmj_phys_contact_event ev;
            memset(&ev, 0, sizeof(ev));
            ev.body_a = w->prev_pairs[p].pair_id.a;
            ev.body_b = w->prev_pairs[p].pair_id.b;
            ev.entity_a = w->prev_pairs[p].entity_a;
            ev.entity_b = w->prev_pairs[p].entity_b;
            ev.phase = RMJ_PHYS_CONTACT_EXIT;
            ev.is_trigger = w->prev_pairs[p].is_trigger;
            (void)push_event(w, &ev);
        }
    }

    rmj_phys_pair_prev* tmp = w->prev_pairs;
    w->prev_pairs = w->next_pairs;
    w->next_pairs = tmp;
    w->prev_pair_count = next_pair_count;
    w->stats.broadphase_pairs = bp_pairs;
    w->stats.active_contacts = w->contact_count;
}

static rmj_f32 effective_mass_along(const rmj_phys_body* a, const rmj_phys_body* b,
                                    rmj_vec3 ra, rmj_vec3 rb, rmj_vec3 dir) {
    rmj_vec3 raxd = rmj_v3_cross(ra, dir);
    rmj_vec3 rbxd = rmj_v3_cross(rb, dir);
    rmj_f32 ang_a = rmj_v3_dot(rmj_v3_cross(apply_inv_inertia_world(a, raxd), ra), dir);
    rmj_f32 ang_b = rmj_v3_dot(rmj_v3_cross(apply_inv_inertia_world(b, rbxd), rb), dir);
    rmj_f32 denom = a->inv_mass + b->inv_mass + ang_a + ang_b;
    return (denom > 1e-8f) ? (1.0f / denom) : 0.0f;
}

static void apply_pair_impulse(rmj_phys_body* a, rmj_phys_body* b, rmj_vec3 ra, rmj_vec3 rb, rmj_vec3 imp) {
    if (a->type == RMJ_PHYS_BODY_DYNAMIC) {
        a->linear_vel = rmj_v3_add(a->linear_vel, rmj_v3_scale(imp, a->inv_mass));
        a->angular_vel = rmj_v3_add(a->angular_vel, apply_inv_inertia_world(a, rmj_v3_cross(ra, imp)));
    }
    if (b->type == RMJ_PHYS_BODY_DYNAMIC) {
        b->linear_vel = rmj_v3_sub(b->linear_vel, rmj_v3_scale(imp, b->inv_mass));
        b->angular_vel = rmj_v3_sub(b->angular_vel, apply_inv_inertia_world(b, rmj_v3_cross(rb, imp)));
    }
}

static void push_destruction_event(rmj_physics_world* w, const rmj_phys_destruction_event* ev) {
    if (w->destruct_count >= w->destruct_cap) {
        if (!rmj_result_is_ok(grow_array(w->alloc, (void**)&w->destruct_events, &w->destruct_cap,
                                         sizeof(rmj_phys_destruction_event),
                                         _Alignof(rmj_phys_destruction_event),
                                         w->destruct_count + 1U))) {
            w->overflow_destruct++;
            return;
        }
    }
    w->destruct_events[w->destruct_count++] = *ev;
}

static rmj_f32 effective_angular_mass(const rmj_phys_body* a, const rmj_phys_body* b, rmj_vec3 axis) {
    rmj_f32 ang_a = (a->type == RMJ_PHYS_BODY_DYNAMIC && !a->lock_rotation)
        ? rmj_v3_dot(apply_inv_inertia_world(a, axis), axis) : 0.0f;
    rmj_f32 ang_b = (b->type == RMJ_PHYS_BODY_DYNAMIC && !b->lock_rotation)
        ? rmj_v3_dot(apply_inv_inertia_world(b, axis), axis) : 0.0f;
    rmj_f32 denom = ang_a + ang_b;
    return (denom > 1e-8f) ? (1.0f / denom) : 0.0f;
}

static void apply_pair_angular_impulse(rmj_phys_body* a, rmj_phys_body* b, rmj_vec3 ang_imp) {
    if (a->type == RMJ_PHYS_BODY_DYNAMIC && !a->lock_rotation) {
        a->angular_vel = rmj_v3_add(a->angular_vel, apply_inv_inertia_world(a, ang_imp));
    }
    if (b->type == RMJ_PHYS_BODY_DYNAMIC && !b->lock_rotation) {
        b->angular_vel = rmj_v3_sub(b->angular_vel, apply_inv_inertia_world(b, ang_imp));
    }
}

static rmj_quat quat_from_two_unit_vecs(rmj_vec3 from, rmj_vec3 to) {
    rmj_f32 d = rmj_v3_dot(from, to);
    if (d >= 0.999999f) return rmj_quat_id();
    if (d <= -0.999999f) {
        rmj_vec3 ortho = (fabsf(from.x) < 0.9f) ? rmj_v3(1.0f, 0.0f, 0.0f) : rmj_v3(0.0f, 1.0f, 0.0f);
        rmj_vec3 axis = rmj_v3_norm_fallback(rmj_v3_cross(from, ortho), rmj_v3(0.0f, 0.0f, 1.0f));
        return (rmj_quat){ axis.x, axis.y, axis.z, 0.0f };
    }
    rmj_vec3 c = rmj_v3_cross(from, to);
    return rmj_quat_norm((rmj_quat){ c.x, c.y, c.z, 1.0f + d });
}

static void solve_joint_point_lock(rmj_phys_joint* j, rmj_phys_body* a, rmj_phys_body* b,
                                   rmj_vec3 ra, rmj_vec3 rb, rmj_vec3 diff, rmj_f32 dt) {
    static const rmj_vec3 axes[3] = {
        { 1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f }
    };
    for (int ax = 0; ax < 3; ++ax) {
        rmj_vec3 axis = axes[ax];
        rmj_f32 err = rmj_v3_dot(diff, axis);
        rmj_f32 k = effective_mass_along(a, b, ra, rb, axis);
        if (k <= 0.0f) continue;
        rmj_vec3 va = rmj_v3_add(a->linear_vel, rmj_v3_cross(a->angular_vel, ra));
        rmj_vec3 vb = rmj_v3_add(b->linear_vel, rmj_v3_cross(b->angular_vel, rb));
        rmj_f32 jv = rmj_v3_dot(rmj_v3_sub(va, vb), axis);
        rmj_f32 bias = clampf((j->stiffness / dt) * err, -10.0f, 10.0f);
        rmj_f32 dj = -(jv + bias) * k;
        (&j->lambda_lin.x)[ax] += dj;
        apply_pair_impulse(a, b, ra, rb, rmj_v3_scale(axis, dj));
    }
}

static void solve_joint_angular_row(rmj_phys_joint* j, rmj_phys_body* a, rmj_phys_body* b,
                                    rmj_vec3 axis, rmj_f32 err, rmj_f32 dt) {
    rmj_f32 k = effective_angular_mass(a, b, axis);
    if (k <= 0.0f) return;
    rmj_f32 jv = rmj_v3_dot(rmj_v3_sub(a->angular_vel, b->angular_vel), axis);
    rmj_f32 bias = clampf((j->stiffness / dt) * err, -10.0f, 10.0f);
    rmj_f32 dj = -(jv + bias) * k;
    j->lambda_ang = rmj_v3_add(j->lambda_ang, rmj_v3_scale(axis, dj));
    apply_pair_angular_impulse(a, b, rmj_v3_scale(axis, dj));
}

static void solve_single_joint(rmj_phys_joint* j, rmj_phys_body* a, rmj_phys_body* b, rmj_f32 dt) {
    rmj_vec3 ra = rmj_quat_rotate_v3(a->rotation, j->local_anchor_a);
    rmj_vec3 rb = rmj_quat_rotate_v3(b->rotation, j->local_anchor_b);
    rmj_vec3 pa = rmj_v3_add(a->position, ra);
    rmj_vec3 pb = rmj_v3_add(b->position, rb);
    rmj_vec3 diff = rmj_v3_sub(pa, pb);

    if (j->type == RMJ_PHYS_JOINT_DISTANCE) {
        rmj_f32 dist = rmj_v3_len(diff);
        rmj_vec3 axis;
        if (dist < 1e-6f) {
            if (j->distance <= 1e-6f) return;
            axis = rmj_v3_norm_fallback(rmj_quat_rotate_v3(a->rotation, j->local_axis_a), rmj_v3(0.0f, 1.0f, 0.0f));
        } else {
            axis = rmj_v3_scale(diff, 1.0f / dist);
        }
        rmj_f32 err = dist - j->distance;
        rmj_f32 k = effective_mass_along(a, b, ra, rb, axis);
        if (k <= 0.0f) return;
        rmj_vec3 va = rmj_v3_add(a->linear_vel, rmj_v3_cross(a->angular_vel, ra));
        rmj_vec3 vb = rmj_v3_add(b->linear_vel, rmj_v3_cross(b->angular_vel, rb));
        rmj_f32 jv = rmj_v3_dot(rmj_v3_sub(va, vb), axis);
        rmj_f32 bias = clampf((j->stiffness / dt) * err, -10.0f, 10.0f);
        rmj_f32 dj = -(jv + bias) * k;
        j->lambda_dist += dj;
        j->lambda_lin = rmj_v3_add(j->lambda_lin, rmj_v3_scale(axis, dj));
        apply_pair_impulse(a, b, ra, rb, rmj_v3_scale(axis, dj));
        return;
    }

    /* All remaining joints enforce 3-DOF point coincidence */
    solve_joint_point_lock(j, a, b, ra, rb, diff, dt);

    if (j->type == RMJ_PHYS_JOINT_BALL_SOCKET) {
        return;
    }

    if (j->type == RMJ_PHYS_JOINT_HINGE) {
        rmj_vec3 wa = rmj_v3_norm_fallback(rmj_quat_rotate_v3(a->rotation, j->local_axis_a), rmj_v3(0.0f, 1.0f, 0.0f));
        rmj_vec3 wb = rmj_v3_norm_fallback(rmj_quat_rotate_v3(b->rotation, j->local_axis_b), wa);
        rmj_vec3 t0, t1;
        build_tangent_basis(wa, &t0, &t1);
        rmj_vec3 align_err = rmj_v3_cross(wb, wa);
        rmj_f32 dot_ab = rmj_v3_dot(wa, wb);
        if (dot_ab < -0.999f && rmj_v3_len_sq(align_err) < 1e-4f) {
            /* Anti-parallel singularity: pick orthogonal axis with non-zero error */
            align_err = rmj_v3_scale(t0, 1.0f);
        }
        solve_joint_angular_row(j, a, b, t0, rmj_v3_dot(align_err, t0), dt);
        solve_joint_angular_row(j, a, b, t1, rmj_v3_dot(align_err, t1), dt);

        /* Compute signed hinge angle in [-pi..pi] around wa */
        rmj_vec3 ref_a = rmj_quat_rotate_v3(a->rotation, j->local_ref_a);
        ref_a = rmj_v3_norm_fallback(rmj_v3_sub(ref_a, rmj_v3_scale(wa, rmj_v3_dot(ref_a, wa))), t0);
        rmj_vec3 ref_b = rmj_quat_rotate_v3(b->rotation, j->local_ref_b);
        ref_b = rmj_v3_norm_fallback(rmj_v3_sub(ref_b, rmj_v3_scale(wa, rmj_v3_dot(ref_b, wa))), ref_a);
        rmj_f32 angle = atan2f(rmj_v3_dot(rmj_v3_cross(ref_a, ref_b), wa),
                               clampf(rmj_v3_dot(ref_a, ref_b), -1.0f, 1.0f));
        j->cur_angle_rad = angle;

        /* Angular motor around hinge pin wa */
        if (j->enable_motor && j->max_motor_torque > 0.0f) {
            rmj_f32 k = effective_angular_mass(a, b, wa);
            if (k > 0.0f) {
                rmj_f32 rel_w = rmj_v3_dot(rmj_v3_sub(a->angular_vel, b->angular_vel), wa);
                rmj_f32 dj = -(rel_w + j->motor_target_vel) * k;
                rmj_f32 max_imp = j->max_motor_torque * dt;
                rmj_f32 old_l = j->lambda_motor;
                rmj_f32 new_l = clampf(old_l + dj, -max_imp, max_imp);
                dj = new_l - old_l;
                j->lambda_motor = new_l;
                if (dj != 0.0f) {
                    j->lambda_ang = rmj_v3_add(j->lambda_ang, rmj_v3_scale(wa, dj));
                    apply_pair_angular_impulse(a, b, rmj_v3_scale(wa, dj));
                }
            }
        }

        /* Angular limits [min_angle_rad, max_angle_rad] with shortest-arc wrap check */
        if (j->enable_limits) {
            rmj_f32 k = effective_angular_mass(a, b, wa);
            if (k > 0.0f) {
                rmj_f32 mid = 0.5f * (j->min_angle_rad + j->max_angle_rad);
                rmj_f32 rel_a = angle - mid;
                while (rel_a > RMJ_PI) rel_a -= 2.0f * RMJ_PI;
                while (rel_a < -RMJ_PI) rel_a += 2.0f * RMJ_PI;
                rmj_f32 unwrapped = mid + rel_a;
                if (unwrapped < j->min_angle_rad) {
                    rmj_f32 err = j->min_angle_rad - unwrapped;
                    rmj_f32 rel_w = rmj_v3_dot(rmj_v3_sub(a->angular_vel, b->angular_vel), wa);
                    rmj_f32 bias = clampf((j->stiffness / dt) * err, 0.0f, 10.0f);
                    rmj_f32 dj = -(rel_w + bias) * k;
                    rmj_f32 old_l = j->lambda_limit_min;
                    rmj_f32 new_l = old_l + dj;
                    if (new_l > 0.0f) new_l = 0.0f;
                    dj = new_l - old_l;
                    j->lambda_limit_min = new_l;
                    if (dj != 0.0f) {
                        j->lambda_ang = rmj_v3_add(j->lambda_ang, rmj_v3_scale(wa, dj));
                        apply_pair_angular_impulse(a, b, rmj_v3_scale(wa, dj));
                    }
                } else if (unwrapped > j->max_angle_rad) {
                    rmj_f32 err = j->max_angle_rad - unwrapped;
                    rmj_f32 rel_w = rmj_v3_dot(rmj_v3_sub(a->angular_vel, b->angular_vel), wa);
                    rmj_f32 bias = clampf((j->stiffness / dt) * err, -10.0f, 0.0f);
                    rmj_f32 dj = -(rel_w + bias) * k;
                    rmj_f32 old_l = j->lambda_limit_max;
                    rmj_f32 new_l = old_l + dj;
                    if (new_l < 0.0f) new_l = 0.0f;
                    dj = new_l - old_l;
                    j->lambda_limit_max = new_l;
                    if (dj != 0.0f) {
                        j->lambda_ang = rmj_v3_add(j->lambda_ang, rmj_v3_scale(wa, dj));
                        apply_pair_angular_impulse(a, b, rmj_v3_scale(wa, dj));
                    }
                }
            }
        }
        return;
    }

    if (j->type == RMJ_PHYS_JOINT_CONE_TWIST) {
        rmj_vec3 wa = rmj_v3_norm_fallback(rmj_quat_rotate_v3(a->rotation, j->local_axis_a), rmj_v3(0.0f, 1.0f, 0.0f));
        rmj_vec3 wb = rmj_v3_norm_fallback(rmj_quat_rotate_v3(b->rotation, j->local_axis_b), wa);
        rmj_f32 cos_s = clampf(rmj_v3_dot(wa, wb), -1.0f, 1.0f);
        rmj_f32 swing_ang = acosf(cos_s);
        j->cur_angle_rad = swing_ang;

        /* Swing-twist decomposition for twist angle around wb */
        rmj_quat q_swing = quat_from_two_unit_vecs(wa, wb);
        rmj_vec3 ref_a_swung = rmj_quat_rotate_v3(q_swing, rmj_quat_rotate_v3(a->rotation, j->local_ref_a));
        ref_a_swung = rmj_v3_norm_fallback(rmj_v3_sub(ref_a_swung, rmj_v3_scale(wb, rmj_v3_dot(ref_a_swung, wb))),
                                           rmj_v3(1.0f, 0.0f, 0.0f));
        rmj_vec3 ref_b = rmj_quat_rotate_v3(b->rotation, j->local_ref_b);
        ref_b = rmj_v3_norm_fallback(rmj_v3_sub(ref_b, rmj_v3_scale(wb, rmj_v3_dot(ref_b, wb))), ref_a_swung);
        rmj_f32 twist_ang = atan2f(rmj_v3_dot(rmj_v3_cross(ref_a_swung, ref_b), wb),
                                   clampf(rmj_v3_dot(ref_a_swung, ref_b), -1.0f, 1.0f));
        j->cur_twist_rad = twist_ang;

        if (j->enable_limits) {
            if (j->swing_limit_rad >= 0.0f && swing_ang > j->swing_limit_rad) {
                rmj_vec3 t0, t1;
                build_tangent_basis(wa, &t0, &t1);
                rmj_vec3 s_axis = rmj_v3_norm_fallback(rmj_v3_cross(wa, wb), t0);
                rmj_f32 k = effective_angular_mass(a, b, s_axis);
                if (k > 0.0f) {
                    rmj_f32 err = j->swing_limit_rad - swing_ang;
                    rmj_f32 rel_w = rmj_v3_dot(rmj_v3_sub(a->angular_vel, b->angular_vel), s_axis);
                    rmj_f32 bias = clampf((j->stiffness / dt) * err, -10.0f, 0.0f);
                    rmj_f32 dj = -(rel_w + bias) * k;
                    rmj_f32 old_l = j->lambda_swing;
                    rmj_f32 new_l = old_l + dj;
                    if (new_l < 0.0f) new_l = 0.0f;
                    dj = new_l - old_l;
                    j->lambda_swing = new_l;
                    if (dj != 0.0f) {
                        j->lambda_ang = rmj_v3_add(j->lambda_ang, rmj_v3_scale(s_axis, dj));
                        apply_pair_angular_impulse(a, b, rmj_v3_scale(s_axis, dj));
                    }
                }
            }
            if (j->twist_limit_rad >= 0.0f && fabsf(twist_ang) > j->twist_limit_rad) {
                rmj_f32 k = effective_angular_mass(a, b, wb);
                if (k > 0.0f) {
                    rmj_f32 rel_w = rmj_v3_dot(rmj_v3_sub(a->angular_vel, b->angular_vel), wb);
                    if (twist_ang < -j->twist_limit_rad) {
                        rmj_f32 err = -j->twist_limit_rad - twist_ang;
                        rmj_f32 bias = clampf((j->stiffness / dt) * err, 0.0f, 10.0f);
                        rmj_f32 dj = -(rel_w + bias) * k;
                        rmj_f32 old_l = j->lambda_twist_min;
                        rmj_f32 new_l = old_l + dj;
                        if (new_l > 0.0f) new_l = 0.0f;
                        dj = new_l - old_l;
                        j->lambda_twist_min = new_l;
                        if (dj != 0.0f) {
                            j->lambda_ang = rmj_v3_add(j->lambda_ang, rmj_v3_scale(wb, dj));
                            apply_pair_angular_impulse(a, b, rmj_v3_scale(wb, dj));
                        }
                    } else {
                        rmj_f32 err = j->twist_limit_rad - twist_ang;
                        rmj_f32 bias = clampf((j->stiffness / dt) * err, -10.0f, 0.0f);
                        rmj_f32 dj = -(rel_w + bias) * k;
                        rmj_f32 old_l = j->lambda_twist_max;
                        rmj_f32 new_l = old_l + dj;
                        if (new_l < 0.0f) new_l = 0.0f;
                        dj = new_l - old_l;
                        j->lambda_twist_max = new_l;
                        if (dj != 0.0f) {
                            j->lambda_ang = rmj_v3_add(j->lambda_ang, rmj_v3_scale(wb, dj));
                            apply_pair_angular_impulse(a, b, rmj_v3_scale(wb, dj));
                        }
                    }
                }
            }
        }
        return;
    }

    if (j->type == RMJ_PHYS_JOINT_FIXED) {
        static const rmj_vec3 axes[3] = {
            { 1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f }
        };
        rmj_quat q_target = rmj_quat_norm(rmj_quat_mul(a->rotation, j->rel_rot_init));
        rmj_quat q_err = rmj_quat_mul(q_target, rmj_quat_conj(b->rotation));
        if (q_err.w < 0.0f) {
            q_err.x = -q_err.x; q_err.y = -q_err.y; q_err.z = -q_err.z; q_err.w = -q_err.w;
        }
        rmj_vec3 qv = rmj_v3(q_err.x, q_err.y, q_err.z);
        rmj_f32 qv_len = rmj_v3_len(qv);
        rmj_vec3 err_vec = rmj_v3(0.0f, 0.0f, 0.0f);
        if (qv_len > 1e-6f) {
            rmj_f32 ang = 2.0f * atan2f(qv_len, clampf(q_err.w, -1.0f, 1.0f));
            err_vec = rmj_v3_scale(qv, ang / qv_len);
        }
        for (int ax = 0; ax < 3; ++ax) {
            solve_joint_angular_row(j, a, b, axes[ax], (&err_vec.x)[ax], dt);
        }
    }
}

/* Accumulated Sequential Impulses solver with warm-starting, 2-axis friction, v2 joints & destruction */
static void stage_solve_contacts(rmj_physics_world* w, rmj_f32 dt) {
    /* 0. Reset per-step joint accumulated impulses & propagate wake across whole joint components */
    for (rmj_u32 ji = 0U; ji < w->max_joints; ++ji) {
        rmj_phys_joint* j = &w->joints[ji];
        if (!j->active) continue;
        j->lambda_dist = 0.0f;
        j->lambda_lin = rmj_v3(0.0f, 0.0f, 0.0f);
        j->lambda_ang = rmj_v3(0.0f, 0.0f, 0.0f);
        j->lambda_limit_min = 0.0f;
        j->lambda_limit_max = 0.0f;
        j->lambda_swing = 0.0f;
        j->lambda_twist_min = 0.0f;
        j->lambda_twist_max = 0.0f;
        j->lambda_motor = 0.0f;
    }
    bool woke_any = true;
    while (woke_any) {
        woke_any = false;
        for (rmj_u32 ji = 0U; ji < w->max_joints; ++ji) {
            const rmj_phys_joint* j = &w->joints[ji];
            if (!j->active) continue;
            rmj_phys_body* a = get_body_mut(w, j->body_a);
            rmj_phys_body* b = get_body_mut(w, j->body_b);
            if (!a || !b) continue;
            if (a->type == RMJ_PHYS_BODY_DYNAMIC && !a->sleeping &&
                b->type == RMJ_PHYS_BODY_DYNAMIC && b->sleeping) {
                b->sleeping = false; b->sleep_timer = 0.0f;
                woke_any = true;
            } else if (b->type == RMJ_PHYS_BODY_DYNAMIC && !b->sleeping &&
                       a->type == RMJ_PHYS_BODY_DYNAMIC && a->sleeping) {
                a->sleeping = false; a->sleep_timer = 0.0f;
                woke_any = true;
            }
        }
    }

    /* 1. Compute restitution bias once from pre-solver relative velocity & apply warm-start */
    for (rmj_u32 ci = 0U; ci < w->contact_count; ++ci) {
        rmj_phys_contact* c = &w->contacts[ci];
        if (c->is_trigger) continue;
        rmj_phys_body* a = &w->bodies[c->idx_a];
        rmj_phys_body* b = &w->bodies[c->idx_b];
        if (a->inv_mass + b->inv_mass <= 0.0f) continue;

        rmj_vec3 ra = rmj_v3_sub(c->point, a->position);
        rmj_vec3 rb = rmj_v3_sub(c->point, b->position);
        rmj_vec3 va = rmj_v3_add(a->linear_vel, rmj_v3_cross(a->angular_vel, ra));
        rmj_vec3 vb = rmj_v3_add(b->linear_vel, rmj_v3_cross(b->angular_vel, rb));
        rmj_f32 vn0 = rmj_v3_dot(rmj_v3_sub(va, vb), c->normal);
        c->bias_vel = (vn0 < -1.0f && c->normal_impulse == 0.0f) ? (-c->restitution * vn0) : 0.0f;

        rmj_vec3 p_imp = rmj_v3_add(
            rmj_v3_scale(c->normal, c->normal_impulse),
            rmj_v3_add(rmj_v3_scale(c->tangent[0], c->tangent_impulse[0]),
                       rmj_v3_scale(c->tangent[1], c->tangent_impulse[1]))
        );
        if (rmj_v3_len_sq(p_imp) > 0.0f) {
            apply_pair_impulse(a, b, ra, rb, p_imp);
        }
    }

    /* 2. Projected Gauss-Seidel accumulated impulse iterations */
    for (rmj_u32 it = 0U; it < w->solver_iterations; ++it) {
        for (rmj_u32 ci = 0U; ci < w->contact_count; ++ci) {
            rmj_phys_contact* c = &w->contacts[ci];
            if (c->is_trigger) continue;
            rmj_phys_body* a = &w->bodies[c->idx_a];
            rmj_phys_body* b = &w->bodies[c->idx_b];
            if (a->inv_mass + b->inv_mass <= 0.0f) continue;

            rmj_vec3 ra = rmj_v3_sub(c->point, a->position);
            rmj_vec3 rb = rmj_v3_sub(c->point, b->position);

            /* Normal constraint (clamped accumulated impulse) */
            rmj_vec3 va = rmj_v3_add(a->linear_vel, rmj_v3_cross(a->angular_vel, ra));
            rmj_vec3 vb = rmj_v3_add(b->linear_vel, rmj_v3_cross(b->angular_vel, rb));
            rmj_vec3 rv = rmj_v3_sub(va, vb);
            rmj_f32 vn = rmj_v3_dot(rv, c->normal);
            rmj_f32 kn = effective_mass_along(a, b, ra, rb, c->normal);
            if (kn <= 0.0f) continue;

            rmj_f32 djn = (-vn + c->bias_vel) * kn;
            rmj_f32 old_jn = c->normal_impulse;
            rmj_f32 new_jn = old_jn + djn;
            if (new_jn < 0.0f) new_jn = 0.0f;
            djn = new_jn - old_jn;
            c->normal_impulse = new_jn;
            if (djn != 0.0f) {
                apply_pair_impulse(a, b, ra, rb, rmj_v3_scale(c->normal, djn));
            }

            /* 2-axis Coulomb friction (accumulated, proper tangent effective mass) */
            rmj_f32 max_f = c->normal_impulse * c->friction;
            for (int ti = 0; ti < 2; ++ti) {
                va = rmj_v3_add(a->linear_vel, rmj_v3_cross(a->angular_vel, ra));
                vb = rmj_v3_add(b->linear_vel, rmj_v3_cross(b->angular_vel, rb));
                rv = rmj_v3_sub(va, vb);
                rmj_f32 vt = rmj_v3_dot(rv, c->tangent[ti]);
                rmj_f32 kt = effective_mass_along(a, b, ra, rb, c->tangent[ti]);
                if (kt <= 0.0f) continue;
                rmj_f32 djt = -vt * kt;
                rmj_f32 old_jt = c->tangent_impulse[ti];
                rmj_f32 new_jt = clampf(old_jt + djt, -max_f, max_f);
                djt = new_jt - old_jt;
                c->tangent_impulse[ti] = new_jt;
                if (djt != 0.0f) {
                    apply_pair_impulse(a, b, ra, rb, rmj_v3_scale(c->tangent[ti], djt));
                }
            }
        }

        /* Solve active v2 joints (Distance, Ball-Socket, Hinge, Cone-Twist, Fixed) */
        for (rmj_u32 ji = 0U; ji < w->max_joints; ++ji) {
            rmj_phys_joint* j = &w->joints[ji];
            if (!j->active) continue;
            rmj_phys_body* a = get_body_mut(w, j->body_a);
            rmj_phys_body* b = get_body_mut(w, j->body_b);
            if (!a || !b || (a->inv_mass + b->inv_mass <= 0.0f)) continue;
            solve_single_joint(j, a, b, dt);
        }
    }

    /* 2b. Compute joint reaction forces/torques & break joints exceeding thresholds */
    rmj_f32 inv_dt = 1.0f / dt;
    for (rmj_u32 ji = 0U; ji < w->max_joints; ++ji) {
        rmj_phys_joint* j = &w->joints[ji];
        if (!j->active) continue;
        rmj_phys_body* a = get_body_mut(w, j->body_a);
        rmj_phys_body* b = get_body_mut(w, j->body_b);
        if (!a || !b) continue;
        rmj_f32 lin_imp = rmj_v3_len(j->lambda_lin);
        rmj_f32 ang_imp = rmj_v3_len(j->lambda_ang);
        j->last_force = lin_imp * inv_dt;
        j->last_torque = ang_imp * inv_dt;
        bool break_lin = (j->break_force > 0.0f && j->last_force > j->break_force);
        bool break_ang = (j->break_torque > 0.0f && j->last_torque > j->break_torque);
        if (break_lin || break_ang) {
            rmj_vec3 pa = rmj_v3_add(a->position, rmj_quat_rotate_v3(a->rotation, j->local_anchor_a));
            j->broken = true;
            j->active = false;
            if (a->type == RMJ_PHYS_BODY_DYNAMIC) { a->sleeping = false; a->sleep_timer = 0.0f; }
            if (b->type == RMJ_PHYS_BODY_DYNAMIC) { b->sleeping = false; b->sleep_timer = 0.0f; }
            rmj_phys_destruction_event dev;
            memset(&dev, 0, sizeof(dev));
            dev.type = RMJ_PHYS_DESTRUCT_JOINT_BROKEN;
            dev.joint = j->handle;
            dev.body_a = a->handle;
            dev.body_b = b->handle;
            dev.entity_a = a->entity;
            dev.entity_b = b->entity;
            dev.point = pa;
            dev.impulse = lin_imp;
            dev.force = j->last_force;
            dev.torque = j->last_torque;
            push_destruction_event(w, &dev);
        }
    }

    /* 3. Write back solved normal impulses into contact events, warm-start cache & summed-manifold fracture checks */
    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        w->bodies[i].fractured_this_step = false;
    }
    for (rmj_u32 ci = 0U; ci < w->contact_count; ) {
        rmj_phys_pair_id pid = w->contacts[ci].pair_id;
        rmj_u32 end = ci + 1U;
        while (end < w->contact_count && rmj_phys_pair_id_eq(w->contacts[end].pair_id, pid)) {
            end++;
        }

        rmj_f32 pair_impulse_sum = 0.0f;
        const rmj_phys_contact* best = &w->contacts[ci];
        bool is_trig = best->is_trigger;
        for (rmj_u32 k = ci; k < end; ++k) {
            const rmj_phys_contact* c = &w->contacts[k];
            if (c->is_trigger) continue;
            if (c->event_index < w->event_count) {
                w->events[c->event_index].normal_impulse += c->normal_impulse;
            }
            pair_impulse_sum += c->normal_impulse;
            if (c->normal_impulse > best->normal_impulse) best = c;
            rmj_phys_pair_prev* pair = NULL;
            if (find_prev_pair(w, c->pair_id, &pair) && pair->warm_count < RMJ_PHYS_MAX_MANIFOLD_PTS) {
                pair->warm[pair->warm_count++] = (rmj_phys_warm_point){
                    .feature_id = c->feature_id,
                    .point = c->point,
                    .normal = c->normal,
                    .tangent = { c->tangent[0], c->tangent[1] },
                    .normal_impulse = c->normal_impulse,
                    .tangent_impulse = { c->tangent_impulse[0], c->tangent_impulse[1] }
                };
            }
        }
        if (!is_trig && pair_impulse_sum > 0.0f) {
            rmj_phys_body* a = &w->bodies[best->idx_a];
            rmj_phys_body* b = &w->bodies[best->idx_b];
            if (a->break_impulse > 0.0f && !a->fractured_this_step && pair_impulse_sum > a->break_impulse) {
                a->fractured_this_step = true;
                rmj_phys_destruction_event dev;
                memset(&dev, 0, sizeof(dev));
                dev.type = RMJ_PHYS_DESTRUCT_BODY_FRACTURED;
                dev.joint = RMJ_PHYS_JOINT_INVALID;
                dev.body_a = a->handle;
                dev.body_b = b->handle;
                dev.entity_a = a->entity;
                dev.entity_b = b->entity;
                dev.point = best->point;
                dev.normal = best->normal;
                dev.impulse = pair_impulse_sum;
                dev.force = pair_impulse_sum * inv_dt;
                push_destruction_event(w, &dev);
            }
            if (b->break_impulse > 0.0f && !b->fractured_this_step && pair_impulse_sum > b->break_impulse) {
                b->fractured_this_step = true;
                rmj_phys_destruction_event dev;
                memset(&dev, 0, sizeof(dev));
                dev.type = RMJ_PHYS_DESTRUCT_BODY_FRACTURED;
                dev.joint = RMJ_PHYS_JOINT_INVALID;
                dev.body_a = b->handle;
                dev.body_b = a->handle;
                dev.entity_a = b->entity;
                dev.entity_b = a->entity;
                dev.point = best->point;
                dev.normal = rmj_v3_scale(best->normal, -1.0f);
                dev.impulse = pair_impulse_sum;
                dev.force = pair_impulse_sum * inv_dt;
                push_destruction_event(w, &dev);
            }
        }
        ci = end;
    }

    /* 4. Gentle NGS positional projection: once per contiguous pair manifold on its deepest point */
    const rmj_f32 slop = 0.005f;
    const rmj_f32 percent = 0.4f;
    const rmj_f32 max_corr = 0.2f;
    for (rmj_u32 ci = 0U; ci < w->contact_count; ) {
        const rmj_phys_contact* best = &w->contacts[ci];
        rmj_phys_pair_id pid = best->pair_id;
        rmj_u32 end = ci + 1U;
        while (end < w->contact_count && rmj_phys_pair_id_eq(w->contacts[end].pair_id, pid)) {
            if (!w->contacts[end].is_trigger && w->contacts[end].penetration > best->penetration) {
                best = &w->contacts[end];
            }
            end++;
        }
        ci = end;
        if (best->is_trigger) continue;
        rmj_phys_body* a = &w->bodies[best->idx_a];
        rmj_phys_body* b = &w->bodies[best->idx_b];
        rmj_f32 inv_m_sum = a->inv_mass + b->inv_mass;
        if (inv_m_sum <= 0.0f) continue;
        rmj_f32 corr_mag = best->penetration - slop;
        if (corr_mag <= 0.0f) continue;
        corr_mag = corr_mag * percent;
        if (corr_mag > max_corr) corr_mag = max_corr;
        rmj_vec3 corr = rmj_v3_scale(best->normal, corr_mag / inv_m_sum);
        if (a->type == RMJ_PHYS_BODY_DYNAMIC) {
            rmj_vec3 d = rmj_v3_scale(corr, a->inv_mass);
            a->position = rmj_v3_add(a->position, d);
            a->world_aabb = rmj_phys_compute_body_aabb(a, &a->unbounded);
            body_sync_bvh(w, a, d);
        }
        if (b->type == RMJ_PHYS_BODY_DYNAMIC) {
            rmj_vec3 d = rmj_v3_scale(corr, -b->inv_mass);
            b->position = rmj_v3_add(b->position, d);
            b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded);
            body_sync_bvh(w, b, d);
        }
    }
}

static void stage_sleep_and_stats(rmj_physics_world* w, rmj_f32 dt) {
    rmj_u32 total = 0U, dyn = 0U, sleep_cnt = 0U, active_j = 0U;
    for (rmj_u32 ji = 0U; ji < w->max_joints; ++ji) {
        if (w->joints[ji].active) active_j++;
    }
    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        rmj_phys_body* b = &w->bodies[i];
        if (!b->active) continue;
        total++;
        if (b->type == RMJ_PHYS_BODY_DYNAMIC) {
            dyn++;
            if (b->allow_sleep && !b->sleeping) {
                rmj_f32 ls = rmj_v3_len(b->linear_vel);
                rmj_f32 as = rmj_v3_len(b->angular_vel);
                if (ls < w->sleep_linear_eps && as < w->sleep_angular_eps) {
                    b->sleep_timer += dt;
                    if (b->sleep_timer >= w->sleep_time_sec) {
                        b->sleeping = true;
                        b->linear_vel = rmj_v3(0.0f, 0.0f, 0.0f);
                        b->angular_vel = rmj_v3(0.0f, 0.0f, 0.0f);
                    }
                } else {
                    b->sleep_timer = 0.0f;
                }
            }
            if (b->sleeping) sleep_cnt++;
        }
    }
    w->stats.body_count = total;
    w->stats.dynamic_count = dyn;
    w->stats.sleeping_count = sleep_cnt;
    w->stats.active_joints = active_j;
    w->stats.contact_events = w->event_count;
    w->stats.destruction_events = w->destruct_count;
    w->stats.step_count++;
}

rmj_result rmj_physics_step(rmj_physics_world* w, rmj_f32 fixed_dt) {
    if (!w || !isfinite(fixed_dt) || fixed_dt < 1e-6f) return RMJ_ERR_INVALID_ARG;
    w->stats.ccd_substeps = 0U;
    w->destruct_count = 0U;
    stage_vehicles(w, fixed_dt);
    stage_integrate(w, fixed_dt);
    stage_broad_and_narrowphase(w);
    stage_solve_contacts(w, fixed_dt);
    stage_sleep_and_stats(w, fixed_dt);
    return RMJ_OK;
}

void rmj_physics_get_stats(const rmj_physics_world* w, rmj_physics_stats* out_stats) {
    if (!w || !out_stats) return;
    *out_stats = w->stats;
}

rmj_u32 rmj_physics_get_contact_events(const rmj_physics_world* w,
                                       const rmj_phys_contact_event** out_events) {
    if (!w || !out_events) return 0U;
    *out_events = w->events;
    return w->event_count;
}

rmj_result rmj_physics_body_set_break_impulse(rmj_physics_world* w, rmj_phys_body_h body,
                                              rmj_f32 break_impulse) {
    if (!w || !isfinite(break_impulse) || break_impulse < 0.0f) return RMJ_ERR_INVALID_ARG;
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    b->break_impulse = break_impulse;
    return RMJ_OK;
}

rmj_u32 rmj_physics_get_destruction_events(const rmj_physics_world* w,
                                           const rmj_phys_destruction_event** out_events) {
    if (!w || !out_events) return 0U;
    *out_events = w->destruct_events;
    return w->destruct_count;
}

/* ---- Queries (Accelerated by Split Dynamic/Static DBVTs) ---- */

typedef struct ray_q_ctx {
    const rmj_physics_world* w;
    rmj_vec3 origin;
    rmj_vec3 ndir;
    rmj_f32 best_t;
    rmj_u32 mask;
    const rmj_phys_body_h* ignore_bodies;
    rmj_u32 ignore_count;
    rmj_phys_ray_hit* out_hit;
} ray_q_ctx;

static void ray_q_visit(rmj_u32 body_idx, void* vctx) {
    ray_q_ctx* c = (ray_q_ctx*)vctx;
    const rmj_phys_body* b = &c->w->bodies[body_idx];
    if (!b->active || b->is_trigger) return;
    for (rmj_u32 i = 0U; i < c->ignore_count; ++i) {
        if (rmj_handle_is_valid(c->ignore_bodies[i].handle) &&
            rmj_handle_eq(b->handle.handle, c->ignore_bodies[i].handle)) {
            return;
        }
    }
    if ((b->layer & c->mask) == 0U) return;
    rmj_f32 t = 0.0f; rmj_vec3 n;
    if (rmj_phys_raycast_body(b, c->origin, c->ndir, c->best_t, &t, &n) && t <= c->best_t) {
        c->best_t = t;
        c->out_hit->hit = true;
        c->out_hit->body = b->handle;
        c->out_hit->entity = b->entity;
        c->out_hit->distance = t;
        c->out_hit->point = rmj_v3_add(c->origin, rmj_v3_scale(c->ndir, t));
        c->out_hit->normal = n;
    }
}

rmj_result rmj_physics_raycast_ignore_list(
    const rmj_physics_world* w,
    rmj_vec3 origin,
    rmj_vec3 dir,
    rmj_f32 max_dist,
    rmj_u32 layer_mask,
    const rmj_phys_body_h* ignore_bodies,
    rmj_u32 ignore_count,
    rmj_phys_ray_hit* out_hit
) {
    if (!w || !out_hit || !v3_finite(origin) || !v3_finite(dir) ||
        !isfinite(max_dist) || max_dist <= 0.0f) return RMJ_ERR_INVALID_ARG;
    if (ignore_count > 0U && !ignore_bodies) return RMJ_ERR_INVALID_ARG;
    memset(out_hit, 0, sizeof(*out_hit));
    rmj_f32 dlen = rmj_v3_len(dir);
    if (!isfinite(dlen) || dlen <= 1e-6f) return RMJ_ERR_INVALID_ARG;
    rmj_vec3 ndir = rmj_v3_scale(dir, 1.0f / dlen);
    rmj_u32 mask = layer_mask ? layer_mask : RMJ_PHYS_LAYER_ALL;

    ray_q_ctx ctx = { w, origin, ndir, max_dist, mask, ignore_bodies, ignore_count, out_hit };
    rmj_ray r = { origin, ndir };
    rmj_dbvt_query_ray(&w->dynamic_bvh, r, max_dist, ray_q_visit, &ctx);
    rmj_dbvt_query_ray(&w->static_bvh, r, max_dist, ray_q_visit, &ctx);
    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        if (w->bodies[i].active && w->bodies[i].unbounded) ray_q_visit(i, &ctx);
    }
    return RMJ_OK;
}

rmj_result rmj_physics_raycast(
    const rmj_physics_world* w,
    rmj_vec3 origin,
    rmj_vec3 dir,
    rmj_f32 max_dist,
    rmj_u32 layer_mask,
    rmj_phys_body_h ignore_body,
    rmj_phys_ray_hit* out_hit
) {
    rmj_u32 cnt = rmj_handle_is_valid(ignore_body.handle) ? 1U : 0U;
    return rmj_physics_raycast_ignore_list(w, origin, dir, max_dist, layer_mask,
                                             cnt ? &ignore_body : NULL, cnt, out_hit);
}

typedef struct ov_q_ctx {
    const rmj_physics_world* w;
    rmj_vec3 center;
    rmj_f32 radius;
    rmj_u32 mask;
    rmj_aabb qbox;
    rmj_phys_body_h* out_bodies;
    rmj_u32 max_out;
    rmj_u32 found;
} ov_q_ctx;

static void ov_q_visit(rmj_u32 body_idx, void* vctx) {
    ov_q_ctx* c = (ov_q_ctx*)vctx;
    const rmj_phys_body* b = &c->w->bodies[body_idx];
    if (!b->active) return;
    if ((b->layer & c->mask) == 0U) return;
    if (!b->unbounded && !rmj_aabb_intersects(c->qbox, b->world_aabb)) return;
    if (rmj_phys_overlap_body_sphere(b, c->center, c->radius)) {
        if (c->found < c->max_out) c->out_bodies[c->found] = b->handle;
        c->found++;
    }
}

rmj_result rmj_physics_overlap_sphere(
    const rmj_physics_world* w,
    rmj_vec3 center,
    rmj_f32 radius,
    rmj_u32 layer_mask,
    rmj_phys_body_h* out_bodies,
    rmj_u32 max_out,
    rmj_u32* out_count
) {
    if (!w || !out_count || !v3_finite(center) || !isfinite(radius) || radius <= 0.0f ||
        (max_out > 0U && !out_bodies)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_count = 0U;
    rmj_u32 mask = layer_mask ? layer_mask : RMJ_PHYS_LAYER_ALL;
    rmj_aabb qbox = rmj_aabb_from_center_extents(center, rmj_v3(radius, radius, radius));
    ov_q_ctx ctx = { w, center, radius, mask, qbox, out_bodies, max_out, 0U };
    rmj_dbvt_query_aabb(&w->dynamic_bvh, qbox, ov_q_visit, &ctx);
    rmj_dbvt_query_aabb(&w->static_bvh, qbox, ov_q_visit, &ctx);
    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        if (w->bodies[i].active && w->bodies[i].unbounded) ov_q_visit(i, &ctx);
    }
    *out_count = ctx.found;
    return RMJ_OK;
}

/* ---- Joints / Constraints ---- */

rmj_result rmj_physics_joint_create(rmj_physics_world* w, const rmj_phys_joint_desc* desc,
                                    rmj_phys_joint_h* out_joint) {
    if (!w || !desc || !out_joint || desc->struct_size < sizeof(rmj_phys_joint_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_joint = RMJ_PHYS_JOINT_INVALID;
    if (!v3_finite(desc->local_anchor_a) || !v3_finite(desc->local_anchor_b) ||
        !v3_finite(desc->local_axis_a) || !v3_finite(desc->local_axis_b) ||
        !v3_finite(desc->local_ref_a) || !v3_finite(desc->local_ref_b) ||
        !isfinite(desc->distance) || !isfinite(desc->stiffness) ||
        !isfinite(desc->min_angle_rad) || !isfinite(desc->max_angle_rad) ||
        !isfinite(desc->swing_limit_rad) || !isfinite(desc->twist_limit_rad) ||
        !isfinite(desc->motor_target_vel) || !isfinite(desc->max_motor_torque) ||
        !isfinite(desc->break_force) || !isfinite(desc->break_torque)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (desc->break_force < 0.0f || desc->break_torque < 0.0f || desc->max_motor_torque < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (desc->enable_limits && desc->type == RMJ_PHYS_JOINT_HINGE &&
        desc->min_angle_rad > desc->max_angle_rad) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_phys_body* a = get_body_mut(w, desc->body_a);
    rmj_phys_body* b = get_body_mut(w, desc->body_b);
    if (!a || !b || a == b) return RMJ_ERR_INVALID_ARG;
    if ((rmj_u32)desc->type > (rmj_u32)RMJ_PHYS_JOINT_FIXED) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (rmj_handle_pool_live_count(&w->joint_handles) >= w->max_joints) return RMJ_ERR_CAPACITY;

    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&w->joint_handles, &h);
    if (!rmj_result_is_ok(r)) return r;
    if (h.index >= w->max_joints) {
        (void)rmj_handle_pool_free(&w->joint_handles, h);
        return RMJ_ERR_CAPACITY;
    }
    rmj_phys_joint* j = &w->joints[h.index];
    memset(j, 0, sizeof(*j));
    j->active = true;
    j->broken = false;
    j->handle.handle = h;
    j->type = desc->type;
    j->body_a = desc->body_a;
    j->body_b = desc->body_b;
    j->local_anchor_a = desc->local_anchor_a;
    j->local_anchor_b = desc->local_anchor_b;

    rmj_vec3 ax_a = (rmj_v3_len_sq(desc->local_axis_a) > 1e-8f)
        ? rmj_v3_norm(desc->local_axis_a) : rmj_v3(0.0f, 1.0f, 0.0f);
    rmj_vec3 w_ax_a = rmj_quat_rotate_v3(a->rotation, ax_a);
    rmj_vec3 ax_b = (rmj_v3_len_sq(desc->local_axis_b) > 1e-8f)
        ? rmj_v3_norm(desc->local_axis_b)
        : rmj_v3_norm_fallback(rmj_quat_rotate_v3(rmj_quat_conj(b->rotation), w_ax_a), rmj_v3(0.0f, 1.0f, 0.0f));

    rmj_vec3 ref_a;
    if (rmj_v3_len_sq(desc->local_ref_a) > 1e-8f) {
        ref_a = rmj_v3_sub(desc->local_ref_a, rmj_v3_scale(ax_a, rmj_v3_dot(desc->local_ref_a, ax_a)));
    } else {
        rmj_vec3 t0, t1;
        build_tangent_basis(ax_a, &t0, &t1);
        ref_a = t0;
    }
    ref_a = rmj_v3_norm_fallback(ref_a, rmj_v3(1.0f, 0.0f, 0.0f));
    rmj_vec3 w_ref_a = rmj_quat_rotate_v3(a->rotation, ref_a);
    rmj_vec3 ref_b;
    if (rmj_v3_len_sq(desc->local_ref_b) > 1e-8f) {
        rmj_vec3 rb_proj = rmj_v3_sub(desc->local_ref_b, rmj_v3_scale(ax_b, rmj_v3_dot(desc->local_ref_b, ax_b)));
        if (rmj_v3_len_sq(rb_proj) > 1e-8f) {
            ref_b = rmj_v3_norm(rb_proj);
        } else {
            rmj_vec3 t0, t1;
            build_tangent_basis(ax_b, &t0, &t1);
            ref_b = t0;
        }
    } else {
        rmj_vec3 rb_w = rmj_quat_rotate_v3(rmj_quat_conj(b->rotation), w_ref_a);
        rb_w = rmj_v3_sub(rb_w, rmj_v3_scale(ax_b, rmj_v3_dot(rb_w, ax_b)));
        if (rmj_v3_len_sq(rb_w) > 1e-8f) {
            ref_b = rmj_v3_norm(rb_w);
        } else {
            rmj_vec3 t0, t1;
            build_tangent_basis(ax_b, &t0, &t1);
            ref_b = t0;
        }
    }

    j->local_axis_a = ax_a;
    j->local_axis_b = ax_b;
    j->local_ref_a = ref_a;
    j->local_ref_b = ref_b;
    j->rel_rot_init = rmj_quat_norm(rmj_quat_mul(rmj_quat_conj(a->rotation), b->rotation));

    if (desc->type == RMJ_PHYS_JOINT_DISTANCE) {
        if (desc->distance < 0.0f) {
            rmj_vec3 pa = rmj_v3_add(a->position, rmj_quat_rotate_v3(a->rotation, desc->local_anchor_a));
            rmj_vec3 pb = rmj_v3_add(b->position, rmj_quat_rotate_v3(b->rotation, desc->local_anchor_b));
            j->distance = rmj_v3_len(rmj_v3_sub(pa, pb));
        } else {
            j->distance = desc->distance;
        }
    }
    j->stiffness = (desc->stiffness > 0.0f) ? clampf(desc->stiffness, 0.01f, 1.0f) : 0.2f;
    j->enable_limits = desc->enable_limits;
    j->min_angle_rad = clampf(desc->min_angle_rad, -3.14159265f, 3.14159265f);
    j->max_angle_rad = clampf(desc->max_angle_rad, -3.14159265f, 3.14159265f);
    j->swing_limit_rad = desc->swing_limit_rad >= 0.0f ? clampf(desc->swing_limit_rad, 0.0f, 3.14159265f) : -1.0f;
    j->twist_limit_rad = desc->twist_limit_rad >= 0.0f ? clampf(desc->twist_limit_rad, 0.0f, 3.14159265f) : -1.0f;
    j->enable_motor = desc->enable_motor;
    j->motor_target_vel = desc->motor_target_vel;
    j->max_motor_torque = desc->max_motor_torque;
    j->break_force = desc->break_force;
    j->break_torque = desc->break_torque;
    j->collide_connected = desc->collide_connected;
    a->sleeping = false; a->sleep_timer = 0.0f;
    b->sleeping = false; b->sleep_timer = 0.0f;
    out_joint->handle = h;
    return RMJ_OK;
}

rmj_result rmj_physics_joint_destroy(rmj_physics_world* w, rmj_phys_joint_h joint) {
    if (!w || !rmj_result_is_ok(rmj_handle_pool_validate(&w->joint_handles, joint.handle))) {
        return RMJ_ERR_STALE_HANDLE;
    }
    rmj_phys_joint* j = &w->joints[joint.handle.index];
    rmj_phys_body* a = get_body_mut(w, j->body_a);
    rmj_phys_body* b = get_body_mut(w, j->body_b);
    if (a && a->type == RMJ_PHYS_BODY_DYNAMIC) { a->sleeping = false; a->sleep_timer = 0.0f; }
    if (b && b->type == RMJ_PHYS_BODY_DYNAMIC) { b->sleeping = false; b->sleep_timer = 0.0f; }
    j->active = false;
    j->broken = false;
    return rmj_handle_pool_free(&w->joint_handles, joint.handle);
}

rmj_result rmj_physics_joint_get_state(const rmj_physics_world* w, rmj_phys_joint_h joint,
                                       rmj_phys_joint_state* out_state) {
    if (!w || !out_state) return RMJ_ERR_INVALID_ARG;
    if (!rmj_result_is_ok(rmj_handle_pool_validate(&w->joint_handles, joint.handle))) {
        return RMJ_ERR_STALE_HANDLE;
    }
    const rmj_phys_joint* j = &w->joints[joint.handle.index];
    out_state->active = j->active;
    out_state->broken = j->broken;
    out_state->angle_rad = j->cur_angle_rad;
    out_state->twist_rad = j->cur_twist_rad;
    out_state->reaction_force = j->last_force;
    out_state->reaction_torque = j->last_torque;
    return RMJ_OK;
}

rmj_result rmj_physics_joint_set_motor(rmj_physics_world* w, rmj_phys_joint_h joint,
                                       bool enable, rmj_f32 target_vel, rmj_f32 max_torque) {
    if (!w || !isfinite(target_vel) || !isfinite(max_torque) || max_torque < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!rmj_result_is_ok(rmj_handle_pool_validate(&w->joint_handles, joint.handle))) {
        return RMJ_ERR_STALE_HANDLE;
    }
    rmj_phys_joint* j = &w->joints[joint.handle.index];
    if (!j->active) return RMJ_ERR_INVALID_STATE;
    if (j->type != RMJ_PHYS_JOINT_HINGE) return RMJ_ERR_INVALID_ARG;
    j->enable_motor = enable;
    j->motor_target_vel = target_vel;
    j->max_motor_torque = max_torque;
    rmj_phys_body* a = get_body_mut(w, j->body_a);
    rmj_phys_body* b = get_body_mut(w, j->body_b);
    if (a && a->type == RMJ_PHYS_BODY_DYNAMIC) { a->sleeping = false; a->sleep_timer = 0.0f; }
    if (b && b->type == RMJ_PHYS_BODY_DYNAMIC) { b->sleeping = false; b->sleep_timer = 0.0f; }
    return RMJ_OK;
}

/* ---- Kinematic Capsule Character Controller ---- */

static bool depenetrate_char(rmj_physics_world* w, rmj_phys_body* ch, rmj_f32 min_ground_ny,
                             rmj_f32 skin, bool* out_grounded, rmj_vec3* out_gn, bool* out_wall) {
    bool moved = false;
    for (int it = 0; it < 4; ++it) {
        ch->world_aabb = rmj_phys_compute_body_aabb(ch, &ch->unbounded);
        bool any = false;
        for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
            const rmj_phys_body* other = &w->bodies[i];
            if (!other->active || other->is_trigger || other == ch) continue;
            if (!layers_collide(ch, other)) continue;
            if (!other->unbounded && !rmj_aabb_intersects(ch->world_aabb, other->world_aabb)) continue;
            rmj_vec3 pt, n; rmj_f32 pen = 0.0f;
            if (!rmj_phys_collide_bodies(ch, other, &pt, &n, &pen)) continue;
            if (pen <= 1e-4f) continue;
            any = true;
            moved = true;
            if (n.y >= min_ground_ny) {
                rmj_f32 up_corr = (pen + skin * 0.1f) / n.y;
                ch->position.y += up_corr;
                *out_grounded = true;
                *out_gn = n;
            } else {
                *out_wall = true;
                rmj_vec3 horiz = rmj_v3(n.x, 0.0f, n.z);
                if (rmj_v3_len_sq(horiz) > 1e-6f) {
                    horiz = rmj_v3_norm(horiz);
                    ch->position = rmj_v3_add(ch->position, rmj_v3_scale(horiz, pen + skin * 0.1f));
                } else {
                    ch->position = rmj_v3_add(ch->position, rmj_v3_scale(n, pen + skin * 0.1f));
                }
            }
        }
        if (!any) break;
    }
    ch->world_aabb = rmj_phys_compute_body_aabb(ch, &ch->unbounded);
    return moved;
}

rmj_result rmj_physics_character_move(
    rmj_physics_world* w,
    rmj_phys_body_h capsule_body,
    const rmj_phys_character_desc* cfg,
    rmj_vec3 desired_velocity,
    rmj_f32 dt,
    rmj_phys_character_move_result* out_result
) {
    if (!w || !out_result || !v3_finite(desired_velocity) || !isfinite(dt) || dt <= 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_phys_body* ch = get_body_mut(w, capsule_body);
    if (!ch || ch->leaves[0].type != RMJ_PHYS_SHAPE_CAPSULE) return RMJ_ERR_INVALID_ARG;

    rmj_f32 raw_slope = (cfg && isfinite(cfg->max_slope_deg) && cfg->max_slope_deg > 0.0f) ? cfg->max_slope_deg : 45.0f;
    rmj_f32 max_slope_deg = clampf(raw_slope, 0.0f, 85.0f); /* prevent 1/cos(90) singularity */
    rmj_f32 step_height = (cfg && isfinite(cfg->step_height) && cfg->step_height > 0.0f) ? cfg->step_height : 0.35f;
    rmj_f32 skin = (cfg && isfinite(cfg->skin_width) && cfg->skin_width > 0.0f) ? cfg->skin_width : 0.02f;
    rmj_f32 min_ny = cosf(max_slope_deg * RMJ_DEG2RAD);

    memset(out_result, 0, sizeof(*out_result));
    out_result->ground_normal = rmj_v3(0.0f, 1.0f, 0.0f);

    rmj_vec3 start_pos = ch->position;
    rmj_vec3 move_delta = rmj_v3_scale(desired_velocity, dt);
    rmj_vec3 horiz_delta = rmj_v3(move_delta.x, 0.0f, move_delta.z);

    ch->position = rmj_v3_add(start_pos, move_delta);
    bool grounded = false, hit_wall = false;
    rmj_vec3 gn = rmj_v3(0.0f, 1.0f, 0.0f);
    (void)depenetrate_char(w, ch, min_ny, skin, &grounded, &gn, &hit_wall);

    rmj_f32 req_h = sqrtf(horiz_delta.x * horiz_delta.x + horiz_delta.z * horiz_delta.z);
    if (hit_wall && req_h > 1e-4f) {
        rmj_vec3 flat_pos = ch->position;
        rmj_f32 flat_prog = sqrtf((flat_pos.x - start_pos.x) * (flat_pos.x - start_pos.x) +
                                  (flat_pos.z - start_pos.z) * (flat_pos.z - start_pos.z));

        rmj_f32 foot_off = ch->leaves[0].half_height + ch->leaves[0].radius;
        rmj_phys_ray_hit head_hit;
        bool headroom_blocked = rmj_result_is_ok(rmj_physics_raycast(
            w, start_pos, rmj_v3(0.0f, 1.0f, 0.0f), foot_off + step_height, ch->mask, capsule_body, &head_hit)) && head_hit.hit;

        bool step_ok = false;
        if (!headroom_blocked) {
            rmj_vec3 step_pos = rmj_v3(start_pos.x, start_pos.y + step_height, start_pos.z);
            ch->position = rmj_v3_add(step_pos, horiz_delta);
            bool sg = false, sw = false;
            rmj_vec3 sgn = rmj_v3(0.0f, 1.0f, 0.0f);
            (void)depenetrate_char(w, ch, min_ny, skin, &sg, &sgn, &sw);

            rmj_f32 probe_dist = step_height + 0.1f;
            rmj_f32 cap_rad = ch->leaves[0].radius;
            rmj_vec3 hdir = rmj_v3(horiz_delta.x / req_h, 0.0f, horiz_delta.z / req_h);
            rmj_vec3 probes[2] = {
                ch->position,
                rmj_v3_add(ch->position, rmj_v3_scale(hdir, cap_rad * 0.9f))
            };
            bool found_step_surf = false;
            rmj_f32 best_land_y = -FLT_MAX;
            rmj_vec3 best_step_n = rmj_v3(0.0f, 1.0f, 0.0f);
            if (!sw) {
                for (int pi = 0; pi < 2; ++pi) {
                    rmj_phys_ray_hit hit;
                    if (rmj_result_is_ok(rmj_physics_raycast(w, probes[pi], rmj_v3(0.0f, -1.0f, 0.0f),
                                                             foot_off + probe_dist, ch->mask, capsule_body, &hit)) &&
                        hit.hit && hit.normal.y >= min_ny) {
                        rmj_f32 ly = hit.point.y + foot_off;
                        if (ly > best_land_y) { best_land_y = ly; best_step_n = hit.normal; found_step_surf = true; }
                    }
                }
            }
            if (found_step_surf) {
                rmj_f32 rise = best_land_y - start_pos.y;
                if (rise > 0.01f && rise <= step_height + 0.02f) {
                    rmj_f32 step_prog = sqrtf((ch->position.x - start_pos.x) * (ch->position.x - start_pos.x) +
                                              (ch->position.z - start_pos.z) * (ch->position.z - start_pos.z));
                    if (step_prog > flat_prog + 1e-4f) {
                        ch->position.y = best_land_y;
                        grounded = true;
                        gn = best_step_n;
                        hit_wall = false;
                        out_result->stepped_up = true;
                        step_ok = true;
                    }
                }
            }
        }
        if (!step_ok) ch->position = flat_pos;
    }

    if (!grounded) {
        rmj_f32 foot_off = ch->leaves[0].half_height + ch->leaves[0].radius;
        rmj_phys_ray_hit hit;
        if (rmj_result_is_ok(rmj_physics_raycast(w, ch->position, rmj_v3(0.0f, -1.0f, 0.0f),
                                                 foot_off + 0.08f, ch->mask, capsule_body, &hit)) &&
            hit.hit && hit.normal.y >= min_ny) {
            grounded = true;
            gn = hit.normal;
        }
    }

    ch->prev_position = start_pos;
    ch->world_aabb = rmj_phys_compute_body_aabb(ch, &ch->unbounded);
    body_sync_bvh(w, ch, rmj_v3_sub(ch->position, start_pos));
    wake_overlapping_bodies(w, ch->world_aabb, ch->unbounded, capsule_body.handle.index);
    out_result->final_position = ch->position;
    out_result->grounded = grounded;
    out_result->ground_normal = gn;
    out_result->hit_wall = hit_wall;
    return RMJ_OK;
}

/* ---- ECS Synchronization Helpers (ADR-005) ---- */

rmj_result rmj_ecs_register_physics_component(rmj_ecs_world* ecs, rmj_comp_id* out_id) {
    if (!ecs || !out_id) return RMJ_ERR_INVALID_ARG;
    rmj_comp_id existing = rmj_ecs_find_component(ecs, RMJ_PHYS_COMP_NAME);
    if (existing != RMJ_COMP_INVALID) { *out_id = existing; return RMJ_OK; }
    rmj_comp_desc d = RMJ_DESC_INIT(rmj_comp_desc);
    d.name = RMJ_PHYS_COMP_NAME;
    d.size = sizeof(rmj_comp_physics_body);
    d.alignment = _Alignof(rmj_comp_physics_body);
    return rmj_ecs_register_component(ecs, &d, out_id);
}

rmj_comp_id rmj_ecs_physics_comp_id(const rmj_ecs_world* ecs) {
    if (!ecs) return RMJ_COMP_INVALID;
    return rmj_ecs_find_component(ecs, RMJ_PHYS_COMP_NAME);
}

static rmj_quat quat_from_mat4_basis(rmj_mat4 m) {
    /* Extract orthonormalized basis columns from column-major mat4 */
    rmj_vec3 c0 = rmj_v3_norm_fallback(rmj_v3(m.m[0], m.m[1], m.m[2]), rmj_v3(1, 0, 0));
    rmj_vec3 c1 = rmj_v3_norm_fallback(rmj_v3(m.m[4], m.m[5], m.m[6]), rmj_v3(0, 1, 0));
    rmj_vec3 c2 = rmj_v3_norm_fallback(rmj_v3(m.m[8], m.m[9], m.m[10]), rmj_v3(0, 0, 1));
    rmj_f32 trace = c0.x + c1.y + c2.z;
    rmj_quat q;
    if (trace > 0.0f) {
        rmj_f32 s = sqrtf(trace + 1.0f) * 2.0f;
        q.w = 0.25f * s;
        q.x = (c1.z - c2.y) / s;
        q.y = (c2.x - c0.z) / s;
        q.z = (c0.y - c1.x) / s;
    } else if (c0.x > c1.y && c0.x > c2.z) {
        rmj_f32 s = sqrtf(1.0f + c0.x - c1.y - c2.z) * 2.0f;
        q.w = (c1.z - c2.y) / s;
        q.x = 0.25f * s;
        q.y = (c1.x + c0.y) / s;
        q.z = (c2.x + c0.z) / s;
    } else if (c1.y > c2.z) {
        rmj_f32 s = sqrtf(1.0f + c1.y - c0.x - c2.z) * 2.0f;
        q.w = (c2.x - c0.z) / s;
        q.x = (c1.x + c0.y) / s;
        q.y = 0.25f * s;
        q.z = (c2.y + c1.z) / s;
    } else {
        rmj_f32 s = sqrtf(1.0f + c2.z - c0.x - c1.y) * 2.0f;
        q.w = (c0.y - c1.x) / s;
        q.x = (c2.x + c0.z) / s;
        q.y = (c2.y + c1.z) / s;
        q.z = 0.25f * s;
    }
    return rmj_quat_norm(q);
}

rmj_result rmj_physics_sync_static_from_ecs(rmj_physics_world* w, rmj_ecs_world* ecs) {
    if (!w || !ecs) return RMJ_ERR_INVALID_ARG;
    rmj_comp_id pid = rmj_ecs_physics_comp_id(ecs);
    rmj_comp_id tid = rmj_ecs_transform_comp_id(ecs);
    if (pid == RMJ_COMP_INVALID || tid == RMJ_COMP_INVALID) return RMJ_OK;

    rmj_comp_id reads[2] = { pid, tid };
    rmj_ecs_query_desc qd = RMJ_DESC_INIT(rmj_ecs_query_desc);
    qd.read_comps = reads;
    qd.read_count = 2U;
    rmj_result pr = rmj_ecs_propagate_transforms(ecs);
    if (!rmj_result_is_ok(pr)) return pr;

    rmj_ecs_query_iter it;
    rmj_result r = rmj_ecs_query_begin(ecs, &qd, &it);
    if (!rmj_result_is_ok(r)) return r;
    while (rmj_ecs_query_next(&it)) {
        const rmj_comp_physics_body* pb = (const rmj_comp_physics_body*)rmj_ecs_get_const(ecs, it.current, pid);
        const rmj_comp_transform* tr = (const rmj_comp_transform*)rmj_ecs_get_const(ecs, it.current, tid);
        if (!pb || !tr || pb->type == RMJ_PHYS_BODY_DYNAMIC) continue;
        const rmj_phys_body* existing = get_body_const(w, pb->body);
        if (!existing) continue;

        /* Always read propagated world transform (correct for parented static/kinematic bodies) */
        rmj_vec3 wpos = rmj_v3(tr->world.m[12], tr->world.m[13], tr->world.m[14]);
        rmj_quat wrot = quat_from_mat4_basis(tr->world);
        rmj_f32 dpos_sq = rmj_v3_len_sq(rmj_v3_sub(wpos, existing->position));
        rmj_f32 qdot = fabsf(wrot.x * existing->rotation.x + wrot.y * existing->rotation.y +
                             wrot.z * existing->rotation.z + wrot.w * existing->rotation.w);
        if (dpos_sq > 1e-10f || qdot < 0.999999f) {
            (void)rmj_physics_body_set_pose(w, pb->body, wpos, wrot);
        }
    }
    rmj_ecs_query_end(&it);
    return RMJ_OK;
}

rmj_result rmj_physics_sync_to_ecs(const rmj_physics_world* w, rmj_ecs_world* ecs) {
    if (!w || !ecs) return RMJ_ERR_INVALID_ARG;
    rmj_comp_id pid = rmj_ecs_physics_comp_id(ecs);
    rmj_comp_id tid = rmj_ecs_transform_comp_id(ecs);
    rmj_comp_id hid = rmj_ecs_hierarchy_comp_id(ecs);
    if (pid == RMJ_COMP_INVALID || tid == RMJ_COMP_INVALID) return RMJ_OK;

    rmj_comp_id reads[1] = { pid };
    rmj_comp_id writes[1] = { tid };
    rmj_ecs_query_desc qd = RMJ_DESC_INIT(rmj_ecs_query_desc);
    qd.read_comps = reads;
    qd.read_count = 1U;
    qd.write_comps = writes;
    qd.write_count = 1U;
    rmj_ecs_query_iter it;
    rmj_result r = rmj_ecs_query_begin(ecs, &qd, &it);
    if (!rmj_result_is_ok(r)) return r;
    while (rmj_ecs_query_next(&it)) {
        const rmj_comp_physics_body* pb = (const rmj_comp_physics_body*)rmj_ecs_get_const(ecs, it.current, pid);
        rmj_comp_transform* tr = (rmj_comp_transform*)rmj_ecs_get(ecs, it.current, tid);
        if (!pb || !tr || !pb->sync_to_ecs) continue;
        rmj_phys_body_state st;
        if (rmj_result_is_ok(rmj_physics_body_get_state(w, pb->body, &st))) {
            rmj_vec3 local_pos = st.position;
            rmj_quat local_rot = st.rotation;
            if (hid != RMJ_COMP_INVALID) {
                const rmj_comp_hierarchy* hi = (const rmj_comp_hierarchy*)rmj_ecs_get_const(ecs, it.current, hid);
                if (hi && rmj_handle_is_valid(hi->parent.handle)) {
                    const rmj_comp_transform* ptr = (const rmj_comp_transform*)rmj_ecs_get_const(ecs, hi->parent, tid);
                    if (ptr) {
                        rmj_mat4 p_inv;
                        if (rmj_mat4_inverse(ptr->world, &p_inv)) {
                            local_pos = rmj_mat4_transform_point(p_inv, st.position);
                            rmj_mat4 bworld = rmj_mat4_from_trs(st.position, st.rotation, rmj_v3(1.0f, 1.0f, 1.0f));
                            rmj_mat4 blocal = rmj_mat4_mul(p_inv, bworld);
                            local_rot = quat_from_mat4_basis(blocal);
                        }
                    }
                }
            }
            rmj_f32 dpos_sq = rmj_v3_len_sq(rmj_v3_sub(local_pos, tr->local.pos));
            rmj_f32 qdot = fabsf(local_rot.x * tr->local.rot.x + local_rot.y * tr->local.rot.y +
                                 local_rot.z * tr->local.rot.z + local_rot.w * tr->local.rot.w);
            if (dpos_sq > 1e-10f || qdot < 0.999999f) {
                tr->local.pos = local_pos;
                tr->local.rot = local_rot;
                (void)rmj_ecs_mark_transform_dirty(ecs, it.current);
            }
        }
    }
    rmj_ecs_query_end(&it);
    return rmj_ecs_propagate_transforms(ecs);
}

static bool dbvt_can_shift(const rmj_dbvt* tree, rmj_vec3 delta) {
    if (!tree || !tree->nodes) return true;
    for (rmj_u32 i = 0U; i < tree->cap; ++i) {
        if (tree->nodes[i].height < 0) continue;
        if (!v3_finite(rmj_v3_sub(tree->nodes[i].box.min, delta)) ||
            !v3_finite(rmj_v3_sub(tree->nodes[i].box.max, delta))) {
            return false;
        }
    }
    return true;
}

static bool body_is_standalone_plane(const rmj_phys_body* b) {
    return b->root_shape_type == RMJ_PHYS_SHAPE_PLANE &&
           b->leaf_count == 1U && b->leaves &&
           b->leaves[0].type == RMJ_PHYS_SHAPE_PLANE;
}

bool rmj_physics_can_shift_origin(const rmj_physics_world* w, rmj_vec3 delta) {
    if (!w || !v3_finite(delta)) return false;
    if (delta.x == 0.0f && delta.y == 0.0f && delta.z == 0.0f) return true;

    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        const rmj_phys_body* b = &w->bodies[i];
        if (!b->active) continue;
        if (body_is_standalone_plane(b)) {
            const rmj_phys_shape_owned* leaf = &b->leaves[0];
            rmj_vec3 wn = rmj_quat_rotate_v3(rmj_quat_mul(b->rotation, leaf->local_rot), leaf->plane_normal);
            if (!isfinite(leaf->plane_distance - rmj_v3_dot(wn, delta))) return false;
            continue;
        }
        if (!v3_finite(rmj_v3_sub(b->position, delta)) ||
            !v3_finite(rmj_v3_sub(b->prev_position, delta))) {
            return false;
        }
        if (!b->unbounded) {
            if (!v3_finite(rmj_v3_sub(b->world_aabb.min, delta)) ||
                !v3_finite(rmj_v3_sub(b->world_aabb.max, delta))) {
                return false;
            }
        }
    }
    if (!dbvt_can_shift(&w->dynamic_bvh, delta) || !dbvt_can_shift(&w->static_bvh, delta)) {
        return false;
    }
    for (rmj_u32 i = 0U; i < w->contact_count; ++i) {
        if (!v3_finite(rmj_v3_sub(w->contacts[i].point, delta))) return false;
    }
    for (rmj_u32 i = 0U; i < w->prev_pair_count; ++i) {
        const rmj_phys_pair_prev* p = &w->prev_pairs[i];
        for (rmj_u32 k = 0U; k < p->warm_count; ++k) {
            if (!v3_finite(rmj_v3_sub(p->warm[k].point, delta))) return false;
        }
    }
    for (rmj_u32 i = 0U; i < w->event_count; ++i) {
        if (w->events[i].phase != RMJ_PHYS_CONTACT_EXIT &&
            !v3_finite(rmj_v3_sub(w->events[i].point, delta))) {
            return false;
        }
    }
    for (rmj_u32 i = 0U; i < w->destruct_count; ++i) {
        if (!v3_finite(rmj_v3_sub(w->destruct_events[i].point, delta))) return false;
    }
    for (rmj_u32 i = 0U; i < w->max_vehicles; ++i) {
        const rmj_phys_vehicle* v = &w->vehicles[i];
        if (!v->active) continue;
        for (rmj_u32 k = 0U; k < v->wheel_count; ++k) {
            if (v->states[k].grounded &&
                !v3_finite(rmj_v3_sub(v->states[k].contact_point, delta))) {
                return false;
            }
        }
    }
    return true;
}

rmj_result rmj_physics_shift_origin(rmj_physics_world* w, rmj_vec3 delta) {
    if (!rmj_physics_can_shift_origin(w, delta)) return RMJ_ERR_INVALID_ARG;
    if (delta.x == 0.0f && delta.y == 0.0f && delta.z == 0.0f) return RMJ_OK;

    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        rmj_phys_body* b = &w->bodies[i];
        if (!b->active) continue;
        if (body_is_standalone_plane(b)) {
            rmj_phys_shape_owned* leaf = &b->leaves[0];
            rmj_vec3 wn = rmj_quat_rotate_v3(rmj_quat_mul(b->rotation, leaf->local_rot), leaf->plane_normal);
            leaf->plane_distance -= rmj_v3_dot(wn, delta);
            continue;
        }
        b->position = rmj_v3_sub(b->position, delta);
        b->prev_position = rmj_v3_sub(b->prev_position, delta);
        if (!b->unbounded) {
            b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded);
        }
    }
    rmj_dbvt_shift(&w->dynamic_bvh, delta);
    rmj_dbvt_shift(&w->static_bvh, delta);

    for (rmj_u32 i = 0U; i < w->contact_count; ++i) {
        w->contacts[i].point = rmj_v3_sub(w->contacts[i].point, delta);
    }
    for (rmj_u32 i = 0U; i < w->prev_pair_count; ++i) {
        rmj_phys_pair_prev* p = &w->prev_pairs[i];
        for (rmj_u32 k = 0U; k < p->warm_count; ++k) {
            p->warm[k].point = rmj_v3_sub(p->warm[k].point, delta);
        }
    }
    for (rmj_u32 i = 0U; i < w->event_count; ++i) {
        if (w->events[i].phase != RMJ_PHYS_CONTACT_EXIT) {
            w->events[i].point = rmj_v3_sub(w->events[i].point, delta);
        }
    }
    for (rmj_u32 i = 0U; i < w->destruct_count; ++i) {
        w->destruct_events[i].point = rmj_v3_sub(w->destruct_events[i].point, delta);
    }
    for (rmj_u32 i = 0U; i < w->max_vehicles; ++i) {
        rmj_phys_vehicle* v = &w->vehicles[i];
        if (!v->active) continue;
        for (rmj_u32 k = 0U; k < v->wheel_count; ++k) {
            if (v->states[k].grounded) {
                v->states[k].contact_point = rmj_v3_sub(v->states[k].contact_point, delta);
            }
        }
    }
    return RMJ_OK;
}
