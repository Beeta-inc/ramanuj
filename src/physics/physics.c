#include "physics_internal.h"

#include <float.h>
#include <math.h>
#include <string.h>

#define RMJ_PHYS_COMP_NAME "rmj_comp_physics_body"

static inline rmj_f32 clampf(rmj_f32 v, rmj_f32 lo, rmj_f32 hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline bool layers_collide(const rmj_phys_body* a, const rmj_phys_body* b) {
    return ((a->layer & b->mask) != 0U) && ((b->layer & a->mask) != 0U);
}

static inline rmj_u64 make_pair_key(rmj_phys_body_h a, rmj_phys_body_h b) {
    rmj_u32 ia = a.handle.index;
    rmj_u32 ib = b.handle.index;
    if (ia > ib) { rmj_u32 t = ia; ia = ib; ib = t; }
    return ((rmj_u64)ia << 32U) | (rmj_u64)ib;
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
    dst->type = src->type;
    dst->local_pos = src->local_pos;
    rmj_f32 qlen = src->local_rot.x * src->local_rot.x + src->local_rot.y * src->local_rot.y +
                   src->local_rot.z * src->local_rot.z + src->local_rot.w * src->local_rot.w;
    dst->local_rot = (qlen > 1e-8f) ? rmj_quat_norm(src->local_rot) : rmj_quat_id();

    switch (src->type) {
        case RMJ_PHYS_SHAPE_SPHERE:
            if (!isfinite(src->data.sphere.radius) || src->data.sphere.radius <= 0.0f) {
                return RMJ_ERR_INVALID_ARG;
            }
            dst->radius = src->data.sphere.radius;
            if (dst->radius < *out_min_ext) *out_min_ext = dst->radius;
            return RMJ_OK;

        case RMJ_PHYS_SHAPE_BOX:
            if (!isfinite(src->data.box.half_extents.x) || src->data.box.half_extents.x <= 0.0f ||
                !isfinite(src->data.box.half_extents.y) || src->data.box.half_extents.y <= 0.0f ||
                !isfinite(src->data.box.half_extents.z) || src->data.box.half_extents.z <= 0.0f) {
                return RMJ_ERR_INVALID_ARG;
            }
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
            rmj_f32 len = rmj_v3_len(src->data.plane.normal);
            if (!isfinite(len) || len <= 1e-6f || !isfinite(src->data.plane.distance)) {
                return RMJ_ERR_INVALID_ARG;
            }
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
            rmj_usize count = (rmj_usize)hf->width * (rmj_usize)hf->depth;
            if (count > (64U * 1024U * 1024U)) return RMJ_ERR_INVALID_ARG;
            rmj_f32* copy = (rmj_f32*)rmj_alloc_aligned(
                a, sizeof(rmj_f32) * count, _Alignof(rmj_f32),
                RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS
            );
            if (!copy) return RMJ_ERR_OUT_OF_MEMORY;
            memcpy(copy, hf->heights, sizeof(rmj_f32) * count);
            rmj_f32 scale = (hf->height_scale == 0.0f) ? 1.0f : hf->height_scale;
            rmj_f32 min_h = FLT_MAX, max_h = -FLT_MAX;
            for (rmj_usize i = 0U; i < count; ++i) {
                rmj_f32 hv = copy[i] * scale;
                if (hv < min_h) min_h = hv;
                if (hv > max_h) max_h = hv;
            }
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
            for (rmj_u32 i = 0U; i < tm->index_count; ++i) {
                if (tm->indices[i] >= tm->vertex_count) return RMJ_ERR_INVALID_ARG;
            }
            rmj_vec3* vs = (rmj_vec3*)rmj_alloc_aligned(
                a, sizeof(rmj_vec3) * (rmj_usize)tm->vertex_count, _Alignof(rmj_vec3),
                RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS
            );
            rmj_u32* is = (rmj_u32*)rmj_alloc_aligned(
                a, sizeof(rmj_u32) * (rmj_usize)tm->index_count, _Alignof(rmj_u32),
                RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS
            );
            if (!vs || !is) {
                rmj_free_aligned(a, vs, sizeof(rmj_vec3) * (rmj_usize)tm->vertex_count, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
                rmj_free_aligned(a, is, sizeof(rmj_u32) * (rmj_usize)tm->index_count, RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
                return RMJ_ERR_OUT_OF_MEMORY;
            }
            memcpy(vs, tm->vertices, sizeof(rmj_vec3) * (rmj_usize)tm->vertex_count);
            memcpy(is, tm->indices, sizeof(rmj_u32) * (rmj_usize)tm->index_count);
            rmj_aabb b = rmj_aabb_empty();
            for (rmj_u32 i = 0U; i < tm->vertex_count; ++i) b = rmj_aabb_expand_point(b, vs[i]);
            dst->tri_verts = vs;
            dst->tri_vert_count = tm->vertex_count;
            dst->tri_indices = is;
            dst->tri_index_count = tm->index_count;
            dst->local_bounds = b;
            return RMJ_OK;
        }

        case RMJ_PHYS_SHAPE_CONVEX_HULL: {
            const rmj_phys_convex_desc* cv = &src->data.convex;
            if (!cv->points || cv->point_count < 4U) return RMJ_ERR_INVALID_ARG;
            rmj_vec3* pts = (rmj_vec3*)rmj_alloc_aligned(
                a, sizeof(rmj_vec3) * (rmj_usize)cv->point_count, _Alignof(rmj_vec3),
                RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS
            );
            if (!pts) return RMJ_ERR_OUT_OF_MEMORY;
            memcpy(pts, cv->points, sizeof(rmj_vec3) * (rmj_usize)cv->point_count);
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

static rmj_vec3 compute_inv_inertia(const rmj_phys_body* b) {
    if (b->type != RMJ_PHYS_BODY_DYNAMIC || b->lock_rotation || b->inv_mass <= 0.0f) {
        return rmj_v3(0.0f, 0.0f, 0.0f);
    }
    const rmj_phys_shape_owned* s = &b->leaves[0];
    rmj_f32 m = b->mass;
    rmj_f32 ix = 1.0f, iy = 1.0f, iz = 1.0f;
    if (s->type == RMJ_PHYS_SHAPE_SPHERE) {
        rmj_f32 I = 0.4f * m * s->radius * s->radius;
        ix = iy = iz = (I > 1e-5f) ? I : 1e-5f;
    } else if (s->type == RMJ_PHYS_SHAPE_BOX) {
        rmj_f32 w = s->half_extents.x * 2.0f;
        rmj_f32 h = s->half_extents.y * 2.0f;
        rmj_f32 d = s->half_extents.z * 2.0f;
        ix = (1.0f / 12.0f) * m * (h * h + d * d);
        iy = (1.0f / 12.0f) * m * (w * w + d * d);
        iz = (1.0f / 12.0f) * m * (w * w + h * h);
    } else if (s->type == RMJ_PHYS_SHAPE_CAPSULE) {
        rmj_f32 r = s->radius;
        rmj_f32 h = s->half_height * 2.0f;
        iy = 0.5f * m * r * r;
        ix = iz = (1.0f / 12.0f) * m * (3.0f * r * r + h * h);
    } else {
        rmj_vec3 ext = rmj_aabb_extents(b->world_aabb);
        ix = (1.0f / 12.0f) * m * (ext.y * ext.y + ext.z * ext.z + 0.1f);
        iy = (1.0f / 12.0f) * m * (ext.x * ext.x + ext.z * ext.z + 0.1f);
        iz = (1.0f / 12.0f) * m * (ext.x * ext.x + ext.y * ext.y + 0.1f);
    }
    return rmj_v3(ix > 1e-5f ? 1.0f / ix : 0.0f,
                  iy > 1e-5f ? 1.0f / iy : 0.0f,
                  iz > 1e-5f ? 1.0f / iz : 0.0f);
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
    *out_world = NULL;
    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_u32 max_b = desc->max_bodies ? desc->max_bodies : 1024U;
    rmj_u32 max_v = desc->max_vehicles ? desc->max_vehicles : 64U;

    rmj_physics_world* w = (rmj_physics_world*)rmj_alloc_aligned(
        a, sizeof(rmj_physics_world), _Alignof(rmj_physics_world),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS
    );
    if (!w) return RMJ_ERR_OUT_OF_MEMORY;
    memset(w, 0, sizeof(*w));
    w->alloc = a;
    w->max_bodies = max_b;
    w->max_vehicles = max_v;
    w->solver_iterations = desc->solver_iterations ? desc->solver_iterations : 8U;
    w->sleep_linear_eps = desc->sleep_linear_eps > 0.0f ? desc->sleep_linear_eps : 0.05f;
    w->sleep_angular_eps = desc->sleep_angular_eps > 0.0f ? desc->sleep_angular_eps : 0.05f;
    w->sleep_time_sec = desc->sleep_time_sec > 0.0f ? desc->sleep_time_sec : 0.5f;
    if (desc->zero_gravity) {
        w->gravity = rmj_v3(0.0f, 0.0f, 0.0f);
    } else if (rmj_v3_len_sq(desc->gravity) > 1e-8f) {
        w->gravity = desc->gravity;
    } else {
        w->gravity = rmj_v3(0.0f, -9.81f, 0.0f);
    }

    rmj_handle_pool_desc bp = RMJ_DESC_INIT(rmj_handle_pool_desc);
    bp.alloc = a; bp.initial_capacity = max_b; bp.tag = RMJ_MEM_PHYSICS;
    rmj_handle_pool_desc vp = RMJ_DESC_INIT(rmj_handle_pool_desc);
    vp.alloc = a; vp.initial_capacity = max_v; vp.tag = RMJ_MEM_PHYSICS;

    rmj_result r = rmj_handle_pool_init(&w->body_handles, &bp);
    if (!rmj_result_is_ok(r)) { rmj_physics_destroy(w); return r; }
    r = rmj_handle_pool_init(&w->vehicle_handles, &vp);
    if (!rmj_result_is_ok(r)) { rmj_physics_destroy(w); return r; }

    w->bodies = (rmj_phys_body*)rmj_alloc_aligned(a, sizeof(rmj_phys_body) * (rmj_usize)max_b,
                                                  _Alignof(rmj_phys_body), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    w->vehicles = (rmj_phys_vehicle*)rmj_alloc_aligned(a, sizeof(rmj_phys_vehicle) * (rmj_usize)max_v,
                                                       _Alignof(rmj_phys_vehicle), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    w->contacts = (rmj_phys_contact*)rmj_alloc_aligned(a, sizeof(rmj_phys_contact) * RMJ_PHYS_MAX_CONTACTS_CAP,
                                                       _Alignof(rmj_phys_contact), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    w->prev_pairs = (rmj_phys_pair_prev*)rmj_alloc_aligned(a, sizeof(rmj_phys_pair_prev) * RMJ_PHYS_MAX_CONTACTS_CAP,
                                                           _Alignof(rmj_phys_pair_prev), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    w->next_pairs = (rmj_phys_pair_prev*)rmj_alloc_aligned(a, sizeof(rmj_phys_pair_prev) * RMJ_PHYS_MAX_CONTACTS_CAP,
                                                           _Alignof(rmj_phys_pair_prev), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    w->events = (rmj_phys_contact_event*)rmj_alloc_aligned(a, sizeof(rmj_phys_contact_event) * RMJ_PHYS_MAX_EVENTS_CAP,
                                                           _Alignof(rmj_phys_contact_event), RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);

    if (!w->bodies || !w->vehicles || !w->contacts || !w->prev_pairs || !w->next_pairs || !w->events) {
        rmj_physics_destroy(w);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(w->bodies, 0, sizeof(rmj_phys_body) * (rmj_usize)max_b);
    memset(w->vehicles, 0, sizeof(rmj_phys_vehicle) * (rmj_usize)max_v);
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
    if (w->contacts) {
        rmj_free_aligned(a, w->contacts, sizeof(rmj_phys_contact) * RMJ_PHYS_MAX_CONTACTS_CAP,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->prev_pairs) {
        rmj_free_aligned(a, w->prev_pairs, sizeof(rmj_phys_pair_prev) * RMJ_PHYS_MAX_CONTACTS_CAP,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->next_pairs) {
        rmj_free_aligned(a, w->next_pairs, sizeof(rmj_phys_pair_prev) * RMJ_PHYS_MAX_CONTACTS_CAP,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (w->events) {
        rmj_free_aligned(a, w->events, sizeof(rmj_phys_contact_event) * RMJ_PHYS_MAX_EVENTS_CAP,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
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

rmj_result rmj_physics_body_create(rmj_physics_world* w, const rmj_phys_body_desc* desc,
                                   rmj_phys_body_h* out_body) {
    if (!w || !desc || !out_body || desc->struct_size < sizeof(rmj_phys_body_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_body = RMJ_PHYS_BODY_INVALID;
    if (rmj_handle_pool_live_count(&w->body_handles) >= w->max_bodies) return RMJ_ERR_CAPACITY;

    rmj_u32 leaf_count = (desc->shape.type == RMJ_PHYS_SHAPE_COMPOUND) ? desc->shape.child_count : 1U;
    if (leaf_count == 0U || leaf_count > RMJ_PHYS_MAX_COMPOUND) return RMJ_ERR_INVALID_ARG;
    if (desc->shape.type == RMJ_PHYS_SHAPE_COMPOUND && !desc->shape.children) return RMJ_ERR_INVALID_ARG;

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
    if (!rmj_result_is_ok(res)) {
        for (rmj_u32 i = 0U; i < leaf_count; ++i) free_leaf_owned(w->alloc, &leaves[i]);
        rmj_free_aligned(w->alloc, leaves, sizeof(rmj_phys_shape_owned) * (rmj_usize)leaf_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
        return res;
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
    b->linear_vel = desc->linear_velocity;
    b->angular_vel = desc->angular_velocity;
    b->mass = (desc->type == RMJ_PHYS_BODY_DYNAMIC) ? (desc->mass > 0.0f ? desc->mass : 1.0f) : 0.0f;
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
    b->min_extent = (min_ext < FLT_MAX && min_ext > 1e-3f) ? min_ext : 0.1f;

    b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded);
    b->inv_inertia_local = compute_inv_inertia(b);

    out_body->handle = h;
    return RMJ_OK;
}

rmj_result rmj_physics_body_destroy(rmj_physics_world* w, rmj_phys_body_h body) {
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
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
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    b->position = position;
    b->rotation = rmj_quat_norm(rotation);
    b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded);
    b->sleeping = false;
    b->sleep_timer = 0.0f;
    return RMJ_OK;
}

rmj_result rmj_physics_body_set_velocity(rmj_physics_world* w, rmj_phys_body_h body,
                                         rmj_vec3 linear_vel, rmj_vec3 angular_vel) {
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    b->linear_vel = linear_vel;
    b->angular_vel = b->lock_rotation ? rmj_v3(0.0f, 0.0f, 0.0f) : angular_vel;
    b->sleeping = false;
    b->sleep_timer = 0.0f;
    return RMJ_OK;
}

rmj_result rmj_physics_body_add_force(rmj_physics_world* w, rmj_phys_body_h body, rmj_vec3 force) {
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    if (b->type != RMJ_PHYS_BODY_DYNAMIC) return RMJ_OK;
    b->force_accum = rmj_v3_add(b->force_accum, force);
    b->sleeping = false;
    b->sleep_timer = 0.0f;
    return RMJ_OK;
}

rmj_result rmj_physics_body_add_force_at_point(rmj_physics_world* w, rmj_phys_body_h body,
                                               rmj_vec3 force, rmj_vec3 world_point) {
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    if (b->type != RMJ_PHYS_BODY_DYNAMIC) return RMJ_OK;
    b->force_accum = rmj_v3_add(b->force_accum, force);
    if (!b->lock_rotation) {
        rmj_vec3 r = rmj_v3_sub(world_point, b->position);
        b->torque_accum = rmj_v3_add(b->torque_accum, rmj_v3_cross(r, force));
    }
    b->sleeping = false;
    b->sleep_timer = 0.0f;
    return RMJ_OK;
}

rmj_result rmj_physics_body_add_torque(rmj_physics_world* w, rmj_phys_body_h body, rmj_vec3 torque) {
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    if (b->type != RMJ_PHYS_BODY_DYNAMIC || b->lock_rotation) return RMJ_OK;
    b->torque_accum = rmj_v3_add(b->torque_accum, torque);
    b->sleeping = false;
    b->sleep_timer = 0.0f;
    return RMJ_OK;
}

rmj_result rmj_physics_body_add_impulse(rmj_physics_world* w, rmj_phys_body_h body, rmj_vec3 impulse) {
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    if (b->type != RMJ_PHYS_BODY_DYNAMIC) return RMJ_OK;
    b->linear_vel = rmj_v3_add(b->linear_vel, rmj_v3_scale(impulse, b->inv_mass));
    b->sleeping = false;
    b->sleep_timer = 0.0f;
    return RMJ_OK;
}

rmj_result rmj_physics_body_wake(rmj_physics_world* w, rmj_phys_body_h body) {
    rmj_phys_body* b = get_body_mut(w, body);
    if (!b) return RMJ_ERR_STALE_HANDLE;
    b->sleeping = false;
    b->sleep_timer = 0.0f;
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
    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&w->vehicle_handles, &h);
    if (!rmj_result_is_ok(r)) return r;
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
    w->vehicles[vehicle.handle.index].input = *input;
    rmj_phys_body* ch = get_body_mut(w, w->vehicles[vehicle.handle.index].chassis);
    if (ch) { ch->sleeping = false; ch->sleep_timer = 0.0f; }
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

static void stage_vehicles(rmj_physics_world* w, rmj_f32 dt) {
    (void)dt;
    for (rmj_u32 vi = 0U; vi < w->max_vehicles; ++vi) {
        rmj_phys_vehicle* v = &w->vehicles[vi];
        if (!v->active) continue;
        rmj_phys_body* ch = get_body_mut(w, v->chassis);
        if (!ch) continue;

        rmj_u32 driven_count = 0U;
        for (rmj_u32 i = 0U; i < v->wheel_count; ++i) {
            if (v->wheels[i].driven) driven_count++;
        }
        rmj_vec3 up = rmj_quat_rotate_v3(ch->rotation, rmj_v3(0.0f, 1.0f, 0.0f));
        rmj_vec3 down = rmj_v3_neg(up);
        rmj_vec3 right = rmj_quat_rotate_v3(ch->rotation, rmj_v3(1.0f, 0.0f, 0.0f));
        rmj_vec3 fwd = rmj_quat_rotate_v3(ch->rotation, rmj_v3(0.0f, 0.0f, -1.0f));

        for (rmj_u32 i = 0U; i < v->wheel_count; ++i) {
            const rmj_phys_wheel_desc* wd = &v->wheels[i];
            rmj_phys_wheel_state* ws = &v->states[i];
            memset(ws, 0, sizeof(*ws));

            rmj_vec3 hp_world = rmj_v3_add(ch->position, rmj_quat_rotate_v3(ch->rotation, wd->hardpoint_local));
            rmj_f32 ray_len = wd->rest_length + wd->wheel_radius;
            rmj_phys_ray_hit hit;
            if (!rmj_result_is_ok(rmj_physics_raycast(w, hp_world, down, ray_len, ch->mask, v->chassis, &hit)) ||
                !hit.hit) {
                continue;
            }
            rmj_f32 comp = clampf(ray_len - hit.distance, 0.0f, wd->rest_length);
            ws->grounded = true;
            ws->compression = comp;
            ws->contact_point = hit.point;
            ws->contact_normal = hit.normal;

            rmj_vec3 r = rmj_v3_sub(hp_world, ch->position);
            rmj_vec3 vel_at_hp = rmj_v3_add(ch->linear_vel, rmj_v3_cross(ch->angular_vel, r));
            rmj_f32 v_rel_n = rmj_v3_dot(vel_at_hp, up);
            rmj_f32 susp_f = comp * wd->suspension_stiffness - v_rel_n * wd->suspension_damping;
            if (susp_f < 0.0f) susp_f = 0.0f;
            if (wd->max_force > 0.0f && susp_f > wd->max_force) susp_f = wd->max_force;
            ws->suspension_force = susp_f;

            /* Apply suspension along contact normal (or chassis up blended for stability) */
            rmj_vec3 susp_dir = rmj_v3_norm_fallback(rmj_v3_lerp(up, hit.normal, 0.5f), up);
            (void)rmj_physics_body_add_force_at_point(w, v->chassis, rmj_v3_scale(susp_dir, susp_f), hp_world);

            /* Tire steering basis */
            rmj_quat steer_q = wd->steerable ? rmj_quat_from_axis_angle(up, v->input.steer_rad) : rmj_quat_id();
            rmj_vec3 w_fwd = rmj_quat_rotate_v3(steer_q, fwd);
            rmj_vec3 w_right = rmj_quat_rotate_v3(steer_q, right);

            /* Project wheel tangent directions onto ground plane */
            w_fwd = rmj_v3_norm_fallback(rmj_v3_sub(w_fwd, rmj_v3_scale(hit.normal, rmj_v3_dot(w_fwd, hit.normal))), fwd);
            w_right = rmj_v3_norm_fallback(rmj_v3_sub(w_right, rmj_v3_scale(hit.normal, rmj_v3_dot(w_right, hit.normal))), right);

            /* Lateral grip damping */
            rmj_f32 v_lat = rmj_v3_dot(vel_at_hp, w_right);
            rmj_f32 grip = wd->tire_grip > 0.0f ? wd->tire_grip : 1.0f;
            rmj_f32 lat_f = clampf(-v_lat * susp_f * grip * 0.2f, -susp_f * grip, susp_f * grip);
            (void)rmj_physics_body_add_force_at_point(w, v->chassis, rmj_v3_scale(w_right, lat_f), hit.point);

            /* Longitudinal drive / brake */
            rmj_f32 long_f = 0.0f;
            if (wd->driven && driven_count > 0U) {
                long_f += (v->input.engine_force * clampf(v->input.throttle, -1.0f, 1.0f)) / (rmj_f32)driven_count;
            }
            if (v->input.brake > 0.0f) {
                rmj_f32 vf = rmj_v3_dot(vel_at_hp, w_fwd);
                if (fabsf(vf) > 0.05f) {
                    rmj_f32 bf = v->input.brake_force * clampf(v->input.brake, 0.0f, 1.0f);
                    long_f += (vf > 0.0f ? -bf : bf);
                }
            }
            (void)rmj_physics_body_add_force_at_point(w, v->chassis, rmj_v3_scale(w_fwd, long_f), hit.point);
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

        /* Linear velocity */
        rmj_vec3 acc = rmj_v3_add(w->gravity, rmj_v3_scale(b->force_accum, b->inv_mass));
        b->linear_vel = rmj_v3_add(b->linear_vel, rmj_v3_scale(acc, dt));
        rmj_f32 ld = clampf(1.0f - b->linear_damping * dt, 0.0f, 1.0f);
        b->linear_vel = rmj_v3_scale(b->linear_vel, ld);

        /* Angular velocity */
        if (!b->lock_rotation) {
            rmj_vec3 ang_acc = apply_inv_inertia_world(b, b->torque_accum);
            b->angular_vel = rmj_v3_add(b->angular_vel, rmj_v3_scale(ang_acc, dt));
            rmj_f32 ad = clampf(1.0f - b->angular_damping * dt, 0.0f, 1.0f);
            b->angular_vel = rmj_v3_scale(b->angular_vel, ad);
        } else {
            b->angular_vel = rmj_v3(0.0f, 0.0f, 0.0f);
        }

        /* Explicit per-step force/torque lifetime */
        b->force_accum = rmj_v3(0.0f, 0.0f, 0.0f);
        b->torque_accum = rmj_v3(0.0f, 0.0f, 0.0f);

        /* Swept CCD substepping for high-speed bodies */
        rmj_f32 speed = rmj_v3_len(b->linear_vel);
        rmj_f32 disp = speed * dt;
        if (b->enable_ccd && disp > b->min_extent * 0.5f) {
            rmj_vec3 dir = rmj_v3_scale(b->linear_vel, 1.0f / speed);
            rmj_phys_ray_hit hit;
            rmj_result rr = rmj_physics_raycast(w, b->position, dir, disp + b->min_extent, b->mask, b->handle, &hit);
            if (rmj_result_is_ok(rr) && hit.hit) {
                const rmj_phys_body* other = get_body_const(w, hit.body);
                if (other && !other->is_trigger && !b->is_trigger) {
                    /* Advance up to safe contact surface, leave solver to resolve exact response */
                    rmj_f32 safe_dist = hit.distance - b->min_extent * 0.9f;
                    if (safe_dist < 0.0f) safe_dist = 0.0f;
                    b->position = rmj_v3_add(b->position, rmj_v3_scale(dir, safe_dist));
                    integrate_rotation(b, dt);
                    b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded);
                    w->stats.ccd_substeps++;
                    continue;
                }
            }
            /* Fallback: substep position if no immediate ray hit */
            rmj_u32 steps = (rmj_u32)ceilf(disp / (b->min_extent * 0.5f));
            if (steps > 16U) steps = 16U;
            rmj_f32 sub_dt = dt / (rmj_f32)steps;
            for (rmj_u32 s = 0U; s < steps; ++s) {
                b->position = rmj_v3_add(b->position, rmj_v3_scale(b->linear_vel, sub_dt));
                integrate_rotation(b, sub_dt);
                b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded);
                w->stats.ccd_substeps++;
                bool stop = false;
                for (rmj_u32 j = 0U; j < w->max_bodies; ++j) {
                    if (j == i || !w->bodies[j].active || w->bodies[j].is_trigger || b->is_trigger) continue;
                    if (!layers_collide(b, &w->bodies[j])) continue;
                    if (!b->unbounded && !w->bodies[j].unbounded && !rmj_aabb_intersects(b->world_aabb, w->bodies[j].world_aabb)) continue;
                    rmj_vec3 cp, cn; rmj_f32 pen = 0.0f;
                    if (rmj_phys_collide_bodies(b, &w->bodies[j], &cp, &cn, &pen)) { stop = true; break; }
                }
                if (stop) break;
            }
            continue;
        }

        b->position = rmj_v3_add(b->position, rmj_v3_scale(b->linear_vel, dt));
        integrate_rotation(b, dt);
        b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded);
    }
}

static void push_event(rmj_physics_world* w, const rmj_phys_contact_event* ev) {
    if (w->event_count < RMJ_PHYS_MAX_EVENTS_CAP) {
        w->events[w->event_count++] = *ev;
    }
}

static void stage_broad_and_narrowphase(rmj_physics_world* w) {
    w->contact_count = 0U;
    w->event_count = 0U;
    rmj_u32 next_pair_count = 0U;
    rmj_u32 bp_pairs = 0U;

    for (rmj_u32 p = 0U; p < w->prev_pair_count; ++p) w->prev_pairs[p].seen = false;

    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        rmj_phys_body* a = &w->bodies[i];
        if (!a->active) continue;
        for (rmj_u32 j = i + 1U; j < w->max_bodies; ++j) {
            rmj_phys_body* b = &w->bodies[j];
            if (!b->active) continue;
            if (a->type != RMJ_PHYS_BODY_DYNAMIC && b->type != RMJ_PHYS_BODY_DYNAMIC) continue;
            if ((a->type != RMJ_PHYS_BODY_DYNAMIC || a->sleeping) &&
                (b->type != RMJ_PHYS_BODY_DYNAMIC || b->sleeping)) continue;
            if (!layers_collide(a, b)) continue;
            if (!a->unbounded && !b->unbounded && !rmj_aabb_intersects(a->world_aabb, b->world_aabb)) continue;

            bp_pairs++;
            rmj_vec3 pt, n;
            rmj_f32 pen = 0.0f;
            if (!rmj_phys_collide_bodies(a, b, &pt, &n, &pen)) continue;

            /* Wake sleeping dynamic partner on contact with moving dynamic body */
            if (a->sleeping && b->type == RMJ_PHYS_BODY_DYNAMIC && !b->sleeping) { a->sleeping = false; a->sleep_timer = 0.0f; }
            if (b->sleeping && a->type == RMJ_PHYS_BODY_DYNAMIC && !a->sleeping) { b->sleeping = false; b->sleep_timer = 0.0f; }

            rmj_u64 pk = make_pair_key(a->handle, b->handle);
            bool trig = a->is_trigger || b->is_trigger;

            if (w->contact_count < RMJ_PHYS_MAX_CONTACTS_CAP) {
                rmj_phys_contact* c = &w->contacts[w->contact_count++];
                c->idx_a = i;
                c->idx_b = j;
                c->pair_key = pk;
                c->point = pt;
                c->normal = n;
                c->penetration = pen;
                c->normal_impulse = 0.0f;
                c->friction = sqrtf(a->friction * b->friction);
                c->restitution = a->restitution > b->restitution ? a->restitution : b->restitution;
                c->is_trigger = trig;
            }

            bool existed = false;
            for (rmj_u32 p = 0U; p < w->prev_pair_count; ++p) {
                if (w->prev_pairs[p].pair_key == pk) {
                    w->prev_pairs[p].seen = true;
                    existed = true;
                    break;
                }
            }
            if (next_pair_count < RMJ_PHYS_MAX_CONTACTS_CAP) {
                rmj_phys_pair_prev* np = &w->next_pairs[next_pair_count++];
                np->pair_key = pk;
                np->body_a = a->handle;
                np->body_b = b->handle;
                np->entity_a = a->entity;
                np->entity_b = b->entity;
                np->is_trigger = trig;
                np->seen = true;
            }

            rmj_phys_contact_event ev;
            memset(&ev, 0, sizeof(ev));
            ev.body_a = a->handle;
            ev.body_b = b->handle;
            ev.entity_a = a->entity;
            ev.entity_b = b->entity;
            ev.point = pt;
            ev.normal = n;
            ev.penetration = pen;
            ev.phase = existed ? RMJ_PHYS_CONTACT_STAY : RMJ_PHYS_CONTACT_ENTER;
            ev.is_trigger = trig;
            push_event(w, &ev);
        }
    }

    /* Preserve resting-sleeping pairs & emit EXIT events only for truly separated/destroyed pairs */
    for (rmj_u32 p = 0U; p < w->prev_pair_count; ++p) {
        if (!w->prev_pairs[p].seen) {
            const rmj_phys_body* pa = get_body_const(w, w->prev_pairs[p].body_a);
            const rmj_phys_body* pb = get_body_const(w, w->prev_pairs[p].body_b);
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
                if (next_pair_count < RMJ_PHYS_MAX_CONTACTS_CAP) {
                    w->next_pairs[next_pair_count++] = w->prev_pairs[p];
                }
                continue;
            }
            rmj_phys_contact_event ev;
            memset(&ev, 0, sizeof(ev));
            ev.body_a = w->prev_pairs[p].body_a;
            ev.body_b = w->prev_pairs[p].body_b;
            ev.entity_a = w->prev_pairs[p].entity_a;
            ev.entity_b = w->prev_pairs[p].entity_b;
            ev.phase = RMJ_PHYS_CONTACT_EXIT;
            ev.is_trigger = w->prev_pairs[p].is_trigger;
            push_event(w, &ev);
        }
    }

    rmj_phys_pair_prev* tmp = w->prev_pairs;
    w->prev_pairs = w->next_pairs;
    w->next_pairs = tmp;
    w->prev_pair_count = next_pair_count;
    w->stats.broadphase_pairs = bp_pairs;
    w->stats.active_contacts = w->contact_count;
}

static void stage_solve_contacts(rmj_physics_world* w) {
    for (rmj_u32 it = 0U; it < w->solver_iterations; ++it) {
        for (rmj_u32 ci = 0U; ci < w->contact_count; ++ci) {
            rmj_phys_contact* c = &w->contacts[ci];
            if (c->is_trigger) continue;
            rmj_phys_body* a = &w->bodies[c->idx_a];
            rmj_phys_body* b = &w->bodies[c->idx_b];
            rmj_f32 inv_m_sum = a->inv_mass + b->inv_mass;
            if (inv_m_sum <= 0.0f) continue;

            rmj_vec3 ra = rmj_v3_sub(c->point, a->position);
            rmj_vec3 rb = rmj_v3_sub(c->point, b->position);
            rmj_vec3 va = rmj_v3_add(a->linear_vel, rmj_v3_cross(a->angular_vel, ra));
            rmj_vec3 vb = rmj_v3_add(b->linear_vel, rmj_v3_cross(b->angular_vel, rb));
            rmj_vec3 rv = rmj_v3_sub(va, vb);
            rmj_f32 vn = rmj_v3_dot(rv, c->normal);
            if (vn > 0.0f) continue;

            rmj_vec3 raxn = rmj_v3_cross(ra, c->normal);
            rmj_vec3 rbxn = rmj_v3_cross(rb, c->normal);
            rmj_f32 ang_a = rmj_v3_dot(rmj_v3_cross(apply_inv_inertia_world(a, raxn), ra), c->normal);
            rmj_f32 ang_b = rmj_v3_dot(rmj_v3_cross(apply_inv_inertia_world(b, rbxn), rb), c->normal);
            rmj_f32 denom = inv_m_sum + ang_a + ang_b;
            if (denom <= 1e-8f) continue;

            rmj_f32 e = (fabsf(vn) > 1.0f && it == 0U) ? c->restitution : 0.0f;
            rmj_f32 j = -(1.0f + e) * vn / denom;
            if (j < 0.0f) j = 0.0f;

            rmj_vec3 imp = rmj_v3_scale(c->normal, j);
            if (a->type == RMJ_PHYS_BODY_DYNAMIC) {
                a->linear_vel = rmj_v3_add(a->linear_vel, rmj_v3_scale(imp, a->inv_mass));
                a->angular_vel = rmj_v3_add(a->angular_vel, apply_inv_inertia_world(a, rmj_v3_cross(ra, imp)));
            }
            if (b->type == RMJ_PHYS_BODY_DYNAMIC) {
                b->linear_vel = rmj_v3_sub(b->linear_vel, rmj_v3_scale(imp, b->inv_mass));
                b->angular_vel = rmj_v3_sub(b->angular_vel, apply_inv_inertia_world(b, rmj_v3_cross(rb, imp)));
            }
            c->normal_impulse += j;

            /* Coulomb friction */
            va = rmj_v3_add(a->linear_vel, rmj_v3_cross(a->angular_vel, ra));
            vb = rmj_v3_add(b->linear_vel, rmj_v3_cross(b->angular_vel, rb));
            rv = rmj_v3_sub(va, vb);
            rmj_vec3 tangent = rmj_v3_sub(rv, rmj_v3_scale(c->normal, rmj_v3_dot(rv, c->normal)));
            if (rmj_v3_len_sq(tangent) > 1e-8f) {
                tangent = rmj_v3_norm(tangent);
                rmj_f32 jt = -rmj_v3_dot(rv, tangent) / denom;
                rmj_f32 max_f = j * c->friction;
                jt = clampf(jt, -max_f, max_f);
                rmj_vec3 fimp = rmj_v3_scale(tangent, jt);
                if (a->type == RMJ_PHYS_BODY_DYNAMIC) {
                    a->linear_vel = rmj_v3_add(a->linear_vel, rmj_v3_scale(fimp, a->inv_mass));
                    a->angular_vel = rmj_v3_add(a->angular_vel, apply_inv_inertia_world(a, rmj_v3_cross(ra, fimp)));
                }
                if (b->type == RMJ_PHYS_BODY_DYNAMIC) {
                    b->linear_vel = rmj_v3_sub(b->linear_vel, rmj_v3_scale(fimp, b->inv_mass));
                    b->angular_vel = rmj_v3_sub(b->angular_vel, apply_inv_inertia_world(b, rmj_v3_cross(rb, fimp)));
                }
            }
        }
    }

    /* Positional Baumgarte projection (slop = 0.005m, percent = 0.65) */
    const rmj_f32 slop = 0.005f;
    const rmj_f32 percent = 0.65f;
    for (rmj_u32 ci = 0U; ci < w->contact_count; ++ci) {
        rmj_phys_contact* c = &w->contacts[ci];
        if (c->is_trigger) continue;
        rmj_phys_body* a = &w->bodies[c->idx_a];
        rmj_phys_body* b = &w->bodies[c->idx_b];
        rmj_f32 inv_m_sum = a->inv_mass + b->inv_mass;
        if (inv_m_sum <= 0.0f) continue;
        rmj_f32 corr_mag = (c->penetration - slop);
        if (corr_mag <= 0.0f) continue;
        rmj_vec3 corr = rmj_v3_scale(c->normal, (corr_mag / inv_m_sum) * percent);
        if (a->type == RMJ_PHYS_BODY_DYNAMIC) {
            a->position = rmj_v3_add(a->position, rmj_v3_scale(corr, a->inv_mass));
            a->world_aabb = rmj_phys_compute_body_aabb(a, &a->unbounded);
        }
        if (b->type == RMJ_PHYS_BODY_DYNAMIC) {
            b->position = rmj_v3_sub(b->position, rmj_v3_scale(corr, b->inv_mass));
            b->world_aabb = rmj_phys_compute_body_aabb(b, &b->unbounded);
        }
    }
}

static void stage_sleep_and_stats(rmj_physics_world* w, rmj_f32 dt) {
    rmj_u32 total = 0U, dyn = 0U, sleep_cnt = 0U;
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
    w->stats.contact_events = w->event_count;
    w->stats.step_count++;
}

rmj_result rmj_physics_step(rmj_physics_world* w, rmj_f32 fixed_dt) {
    if (!w || !isfinite(fixed_dt) || fixed_dt <= 0.0f) return RMJ_ERR_INVALID_ARG;
    w->stats.ccd_substeps = 0U;
    stage_vehicles(w, fixed_dt);
    stage_integrate(w, fixed_dt);
    stage_broad_and_narrowphase(w);
    stage_solve_contacts(w);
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

/* ---- Queries ---- */

rmj_result rmj_physics_raycast(
    const rmj_physics_world* w,
    rmj_vec3 origin,
    rmj_vec3 dir,
    rmj_f32 max_dist,
    rmj_u32 layer_mask,
    rmj_phys_body_h ignore_body,
    rmj_phys_ray_hit* out_hit
) {
    if (!w || !out_hit || max_dist <= 0.0f) return RMJ_ERR_INVALID_ARG;
    memset(out_hit, 0, sizeof(*out_hit));
    rmj_f32 dlen = rmj_v3_len(dir);
    if (!isfinite(dlen) || dlen <= 1e-6f) return RMJ_ERR_INVALID_ARG;
    rmj_vec3 ndir = rmj_v3_scale(dir, 1.0f / dlen);
    rmj_u32 mask = layer_mask ? layer_mask : RMJ_PHYS_LAYER_ALL;

    rmj_f32 best_t = max_dist;
    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        const rmj_phys_body* b = &w->bodies[i];
        if (!b->active || b->is_trigger) continue;
        if (rmj_handle_is_valid(ignore_body.handle) && rmj_handle_eq(b->handle.handle, ignore_body.handle)) continue;
        if ((b->layer & mask) == 0U) continue;
        rmj_f32 t = 0.0f;
        rmj_vec3 n;
        if (rmj_phys_raycast_body(b, origin, ndir, best_t, &t, &n) && t <= best_t) {
            best_t = t;
            out_hit->hit = true;
            out_hit->body = b->handle;
            out_hit->entity = b->entity;
            out_hit->distance = t;
            out_hit->point = rmj_v3_add(origin, rmj_v3_scale(ndir, t));
            out_hit->normal = n;
        }
    }
    return RMJ_OK;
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
    if (!w || !out_count || radius <= 0.0f || (max_out > 0U && !out_bodies)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_count = 0U;
    rmj_u32 mask = layer_mask ? layer_mask : RMJ_PHYS_LAYER_ALL;
    rmj_aabb qbox = rmj_aabb_from_center_extents(center, rmj_v3(radius, radius, radius));
    rmj_u32 found = 0U;
    for (rmj_u32 i = 0U; i < w->max_bodies; ++i) {
        const rmj_phys_body* b = &w->bodies[i];
        if (!b->active) continue;
        if ((b->layer & mask) == 0U) continue;
        if (!b->unbounded && !rmj_aabb_intersects(qbox, b->world_aabb)) continue;
        if (rmj_phys_overlap_body_sphere(b, center, radius)) {
            if (found < max_out) out_bodies[found] = b->handle;
            found++;
        }
    }
    *out_count = found;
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
            rmj_vec3 pt, n;
            rmj_f32 pen = 0.0f;
            if (!rmj_phys_collide_bodies(ch, other, &pt, &n, &pen)) continue;
            if (pen <= 1e-4f) continue;
            any = true;
            moved = true;
            if (n.y >= min_ground_ny) {
                /* Walkable ground contact: resolve vertically along +Y so slopes never brake/push backward */
                rmj_f32 up_corr = (pen + skin * 0.1f) / n.y;
                ch->position.y += up_corr;
                *out_grounded = true;
                *out_gn = n;
            } else {
                /* Wall or overly steep slope: push horizontally away from surface */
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
    if (!w || !out_result || !isfinite(dt) || dt <= 0.0f) return RMJ_ERR_INVALID_ARG;
    rmj_phys_body* ch = get_body_mut(w, capsule_body);
    if (!ch || ch->leaves[0].type != RMJ_PHYS_SHAPE_CAPSULE) return RMJ_ERR_INVALID_ARG;

    rmj_f32 max_slope_deg = (cfg && cfg->max_slope_deg > 0.0f) ? cfg->max_slope_deg : 45.0f;
    rmj_f32 step_height = (cfg && cfg->step_height > 0.0f) ? cfg->step_height : 0.35f;
    rmj_f32 skin = (cfg && cfg->skin_width > 0.0f) ? cfg->skin_width : 0.02f;
    rmj_f32 min_ny = cosf(max_slope_deg * RMJ_DEG2RAD);

    memset(out_result, 0, sizeof(*out_result));
    out_result->ground_normal = rmj_v3(0.0f, 1.0f, 0.0f);

    rmj_vec3 start_pos = ch->position;
    rmj_vec3 move_delta = rmj_v3_scale(desired_velocity, dt);
    rmj_vec3 horiz_delta = rmj_v3(move_delta.x, 0.0f, move_delta.z);

    /* Attempt 1: flat horizontal + vertical motion */
    ch->position = rmj_v3_add(start_pos, move_delta);
    bool grounded = false, hit_wall = false;
    rmj_vec3 gn = rmj_v3(0.0f, 1.0f, 0.0f);
    (void)depenetrate_char(w, ch, min_ny, skin, &grounded, &gn, &hit_wall);

    /* Attempt 2: step-up climbing if horizontal progress was blocked by a step <= step_height */
    rmj_f32 req_h = sqrtf(horiz_delta.x * horiz_delta.x + horiz_delta.z * horiz_delta.z);
    if (hit_wall && req_h > 1e-4f) {
        rmj_vec3 flat_pos = ch->position;
        rmj_f32 flat_prog = sqrtf((flat_pos.x - start_pos.x) * (flat_pos.x - start_pos.x) +
                                  (flat_pos.z - start_pos.z) * (flat_pos.z - start_pos.z));

        rmj_vec3 step_pos = rmj_v3(start_pos.x, start_pos.y + step_height, start_pos.z);
        ch->position = rmj_v3_add(step_pos, horiz_delta);
        bool sg = false, sw = false;
        rmj_vec3 sgn = rmj_v3(0.0f, 1.0f, 0.0f);
        (void)depenetrate_char(w, ch, min_ny, skin, &sg, &sgn, &sw);

        /* Probe down from center and leading footprint edge to detect step lip cleanly */
        rmj_f32 probe_dist = step_height + 0.1f;
        rmj_f32 foot_off = ch->leaves[0].half_height + ch->leaves[0].radius;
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
                    if (ly > best_land_y) {
                        best_land_y = ly;
                        best_step_n = hit.normal;
                        found_step_surf = true;
                    }
                }
            }
        }
        bool step_ok = false;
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
        if (!step_ok) {
            ch->position = flat_pos;
        }
    }

    /* Final downward ground snap check */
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

    ch->world_aabb = rmj_phys_compute_body_aabb(ch, &ch->unbounded);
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

rmj_result rmj_physics_sync_static_from_ecs(rmj_physics_world* w, rmj_ecs_world* ecs) {
    if (!w || !ecs) return RMJ_ERR_INVALID_ARG;
    rmj_comp_id pid = rmj_ecs_physics_comp_id(ecs);
    rmj_comp_id tid = rmj_ecs_transform_comp_id(ecs);
    if (pid == RMJ_COMP_INVALID || tid == RMJ_COMP_INVALID) return RMJ_OK;

    rmj_comp_id reads[2] = { pid, tid };
    rmj_ecs_query_desc qd = RMJ_DESC_INIT(rmj_ecs_query_desc);
    qd.read_comps = reads;
    qd.read_count = 2U;
    rmj_ecs_query_iter it;
    rmj_result r = rmj_ecs_query_begin(ecs, &qd, &it);
    if (!rmj_result_is_ok(r)) return r;
    while (rmj_ecs_query_next(&it)) {
        const rmj_comp_physics_body* pb = (const rmj_comp_physics_body*)rmj_ecs_get_const(ecs, it.current, pid);
        const rmj_comp_transform* tr = (const rmj_comp_transform*)rmj_ecs_get_const(ecs, it.current, tid);
        if (!pb || !tr) continue;
        if (pb->type != RMJ_PHYS_BODY_DYNAMIC) {
            (void)rmj_physics_body_set_pose(w, pb->body, tr->local.pos, tr->local.rot);
        }
    }
    rmj_ecs_query_end(&it);
    return RMJ_OK;
}

rmj_result rmj_physics_sync_to_ecs(const rmj_physics_world* w, rmj_ecs_world* ecs) {
    if (!w || !ecs) return RMJ_ERR_INVALID_ARG;
    rmj_comp_id pid = rmj_ecs_physics_comp_id(ecs);
    rmj_comp_id tid = rmj_ecs_transform_comp_id(ecs);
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
            tr->local.pos = st.position;
            tr->local.rot = st.rotation;
            (void)rmj_ecs_mark_transform_dirty(ecs, it.current);
        }
    }
    rmj_ecs_query_end(&it);
    return rmj_ecs_propagate_transforms(ecs);
}
