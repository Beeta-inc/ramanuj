#include "ramanuj/render/snapshot.h"

#include <float.h>
#include <math.h>
#include <string.h>

#define RMJ_COMP_NAME_MESH_RENDERER "rmj_comp_mesh_renderer"

rmj_result rmj_ecs_register_render_components(rmj_ecs_world* ecs, rmj_comp_id* out_mesh_id) {
    if (!ecs) return RMJ_ERR_INVALID_ARG;
    rmj_comp_id existing = rmj_ecs_find_component(ecs, RMJ_COMP_NAME_MESH_RENDERER);
    if (existing != RMJ_COMP_INVALID) {
        if (out_mesh_id) *out_mesh_id = existing;
        return RMJ_OK;
    }
    rmj_comp_desc md = RMJ_DESC_INIT(rmj_comp_desc);
    md.name = RMJ_COMP_NAME_MESH_RENDERER;
    md.size = sizeof(rmj_comp_mesh_renderer);
    md.alignment = _Alignof(rmj_comp_mesh_renderer);
    rmj_comp_id id = RMJ_COMP_INVALID;
    rmj_result r = rmj_ecs_register_component(ecs, &md, &id);
    if (rmj_result_is_ok(r) && out_mesh_id) *out_mesh_id = id;
    return r;
}

rmj_comp_id rmj_ecs_mesh_renderer_comp_id(const rmj_ecs_world* ecs) {
    return ecs ? rmj_ecs_find_component(ecs, RMJ_COMP_NAME_MESH_RENDERER) : RMJ_COMP_INVALID;
}

rmj_result rmj_render_snapshot_init(rmj_render_snapshot* snap, const rmj_allocator* alloc,
                                    rmj_u32 draw_cap, rmj_u32 light_cap) {
    if (!snap) return RMJ_ERR_INVALID_ARG;
    memset(snap, 0, sizeof(*snap));
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_u32 dcap = draw_cap ? draw_cap : 1024U;
    rmj_u32 lcap = light_cap ? light_cap : 64U;
    rmj_u32 pcap = dcap > UINT32_MAX / 2U ? dcap : dcap * 2U;
    rmj_usize db = 0U, lb = 0U, pb = 0U;
    if (!rmj_mul_size_checked((rmj_usize)dcap, sizeof(rmj_render_draw_item), &db) ||
        !rmj_mul_size_checked((rmj_usize)lcap, sizeof(rmj_render_light), &lb) ||
        !rmj_mul_size_checked((rmj_usize)pcap, sizeof(rmj_asset_h), &pb)) {
        return RMJ_ERR_CAPACITY;
    }
    snap->draws = (rmj_render_draw_item*)rmj_alloc_aligned(a, db, _Alignof(rmj_render_draw_item),
                                                           RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    snap->lights = (rmj_render_light*)rmj_alloc_aligned(a, lb, _Alignof(rmj_render_light),
                                                        RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    snap->pinned_assets = (rmj_asset_h*)rmj_alloc_aligned(a, pb, _Alignof(rmj_asset_h),
                                                          RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    if (!snap->draws || !snap->lights || !snap->pinned_assets) {
        rmj_render_snapshot_destroy(snap, a);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    snap->draw_cap = dcap;
    snap->light_cap = lcap;
    snap->pinned_cap = pcap;
    snap->alloc = a;
    return RMJ_OK;
}

static void release_snapshot_pins(rmj_render_snapshot* snap) {
    if (snap->pinned_mgr && snap->pinned_assets) {
        for (rmj_u32 i = 0U; i < snap->pinned_count; ++i) {
            (void)rmj_asset_release(snap->pinned_mgr, snap->pinned_assets[i]);
        }
    }
    snap->pinned_count = 0U;
    snap->pinned_mgr = NULL;
}

void rmj_render_snapshot_destroy(rmj_render_snapshot* snap, const rmj_allocator* alloc) {
    if (!snap) return;
    release_snapshot_pins(snap);
    const rmj_allocator* a = snap->alloc ? snap->alloc : (alloc ? alloc : rmj_memory_default_allocator());
    if (snap->draws && snap->draw_cap > 0U) {
        rmj_free_aligned(a, snap->draws, sizeof(rmj_render_draw_item) * (rmj_usize)snap->draw_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    }
    if (snap->lights && snap->light_cap > 0U) {
        rmj_free_aligned(a, snap->lights, sizeof(rmj_render_light) * (rmj_usize)snap->light_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    }
    if (snap->pinned_assets && snap->pinned_cap > 0U) {
        rmj_free_aligned(a, snap->pinned_assets, sizeof(rmj_asset_h) * (rmj_usize)snap->pinned_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    }
    memset(snap, 0, sizeof(*snap));
}

void rmj_render_snapshot_reset(rmj_render_snapshot* snap) {
    if (!snap) return;
    release_snapshot_pins(snap);
    snap->draw_count = 0U;
    snap->culled_count = 0U;
    snap->light_count = 0U;
    snap->cascade_count = 0U;
}

void rmj_render_camera_build(rmj_render_camera* cam) {
    if (!cam) return;
    rmj_quat q = rmj_quat_norm(cam->rotation);
    cam->rotation = q;
    rmj_vec3 fwd = rmj_quat_rotate_v3(q, rmj_v3(0.0f, 0.0f, -1.0f));
    rmj_vec3 up = rmj_quat_rotate_v3(q, rmj_v3(0.0f, 1.0f, 0.0f));
    rmj_vec3 target = rmj_v3_add(cam->position, fwd);
    rmj_f32 aspect = cam->aspect > 0.01f ? cam->aspect : (16.0f / 9.0f);
    rmj_f32 near_z = cam->near_z > 1e-4f ? cam->near_z : 0.1f;
    rmj_f32 fov = (cam->fov_y_rad > 0.05f && cam->fov_y_rad < 3.0f) ? cam->fov_y_rad : 1.04719755f;

    cam->view = rmj_mat4_look_at_rh(cam->position, target, up);
    if (cam->reverse_z || !isfinite(cam->far_z) || cam->far_z <= near_z) {
        cam->reverse_z = true;
        cam->proj = rmj_mat4_perspective_vk_reverse_z_inf(fov, aspect, near_z);
    } else {
        cam->proj = rmj_mat4_perspective_vk(fov, aspect, near_z, cam->far_z);
    }
    cam->view_proj = rmj_mat4_mul(cam->proj, cam->view);
    cam->frustum = rmj_frustum_from_vp_vk(cam->view_proj, cam->reverse_z);
}

void rmj_render_compute_csm(const rmj_render_camera* cam, rmj_vec3 sun_dir,
                            rmj_f32 max_shadow_dist, rmj_u32 cascade_count,
                            rmj_f32 lambda, rmj_render_csm_cascade out_cascades[RMJ_RENDER_MAX_CSM_CASCADES]) {
    if (!cam || !out_cascades) return;
    rmj_u32 cnt = cascade_count;
    if (cnt == 0U) cnt = 1U;
    if (cnt > RMJ_RENDER_MAX_CSM_CASCADES) cnt = RMJ_RENDER_MAX_CSM_CASCADES;
    rmj_f32 n = (isfinite(cam->near_z) && cam->near_z > 1e-4f) ? cam->near_z : 0.1f;
    rmj_f32 f = (isfinite(max_shadow_dist) && max_shadow_dist > n + 1.0f) ? max_shadow_dist : 150.0f;
    rmj_f32 lam = RMJ_CLAMP(lambda, 0.0f, 1.0f);
    rmj_f32 fov = (isfinite(cam->fov_y_rad) && cam->fov_y_rad > 0.05f && cam->fov_y_rad < 3.0f)
        ? cam->fov_y_rad : 1.04719755f;
    rmj_quat cq = rmj_quat_norm(cam->rotation);
    rmj_vec3 ldir = rmj_v3_norm_fallback(sun_dir, rmj_v3(0.3f, -1.0f, 0.2f));
    rmj_vec3 up_ref = (fabsf(ldir.y) < 0.95f) ? rmj_v3(0.0f, 1.0f, 0.0f) : rmj_v3(1.0f, 0.0f, 0.0f);
    rmj_vec3 cam_fwd = rmj_quat_rotate_v3(cq, rmj_v3(0.0f, 0.0f, -1.0f));
    rmj_vec3 cam_right = rmj_quat_rotate_v3(cq, rmj_v3(1.0f, 0.0f, 0.0f));
    rmj_vec3 cam_up = rmj_quat_rotate_v3(cq, rmj_v3(0.0f, 1.0f, 0.0f));
    rmj_f32 tan_half_fov = tanf(fov * 0.5f);
    rmj_f32 aspect = (isfinite(cam->aspect) && cam->aspect > 0.01f) ? cam->aspect : (16.0f / 9.0f);

    rmj_f32 prev_split = n;
    for (rmj_u32 c = 0U; c < cnt; ++c) {
        rmj_f32 p = (rmj_f32)(c + 1U) / (rmj_f32)cnt;
        rmj_f32 log_s = n * powf(f / n, p);
        rmj_f32 uni_s = n + (f - n) * p;
        rmj_f32 cur_split = lam * log_s + (1.0f - lam) * uni_s;

        /* 8 frustum slice corners in world space */
        rmj_f32 nh = prev_split * tan_half_fov, nw = nh * aspect;
        rmj_f32 fh = cur_split * tan_half_fov, fw = fh * aspect;
        rmj_vec3 nc = rmj_v3_add(cam->position, rmj_v3_scale(cam_fwd, prev_split));
        rmj_vec3 fc = rmj_v3_add(cam->position, rmj_v3_scale(cam_fwd, cur_split));
        rmj_vec3 corners[8] = {
            rmj_v3_add(nc, rmj_v3_add(rmj_v3_scale(cam_up,  nh), rmj_v3_scale(cam_right, -nw))),
            rmj_v3_add(nc, rmj_v3_add(rmj_v3_scale(cam_up,  nh), rmj_v3_scale(cam_right,  nw))),
            rmj_v3_add(nc, rmj_v3_add(rmj_v3_scale(cam_up, -nh), rmj_v3_scale(cam_right, -nw))),
            rmj_v3_add(nc, rmj_v3_add(rmj_v3_scale(cam_up, -nh), rmj_v3_scale(cam_right,  nw))),
            rmj_v3_add(fc, rmj_v3_add(rmj_v3_scale(cam_up,  fh), rmj_v3_scale(cam_right, -fw))),
            rmj_v3_add(fc, rmj_v3_add(rmj_v3_scale(cam_up,  fh), rmj_v3_scale(cam_right,  fw))),
            rmj_v3_add(fc, rmj_v3_add(rmj_v3_scale(cam_up, -fh), rmj_v3_scale(cam_right, -fw))),
            rmj_v3_add(fc, rmj_v3_add(rmj_v3_scale(cam_up, -fh), rmj_v3_scale(cam_right,  fw)))
        };

        rmj_vec3 center = rmj_v3(0.0f, 0.0f, 0.0f);
        for (int i = 0; i < 8; ++i) center = rmj_v3_add(center, corners[i]);
        center = rmj_v3_scale(center, 1.0f / 8.0f);

        rmj_f32 radius = 0.0f;
        for (int i = 0; i < 8; ++i) {
            rmj_f32 d = rmj_v3_len(rmj_v3_sub(corners[i], center));
            if (d > radius) radius = d;
        }
        /* Stabilize bounding-sphere radius against rotation float jitter */
        radius = ceilf(radius * 16.0f) / 16.0f;
        /* Texel-grid snapping eliminates shadow edge shimmering as camera moves */
        const rmj_f32 shadow_res = 2048.0f;
        rmj_f32 texel_size = (radius * 2.0f) / shadow_res;
        if (texel_size > 1e-5f) {
            rmj_vec3 l_origin = rmj_v3(0.0f, 0.0f, 0.0f);
            rmj_mat4 snap_view = rmj_mat4_look_at_rh(rmj_v3_neg(ldir), l_origin, up_ref);
            rmj_vec3 lc = rmj_mat4_transform_point(snap_view, center);
            lc.x = floorf(lc.x / texel_size) * texel_size;
            lc.y = floorf(lc.y / texel_size) * texel_size;
            rmj_mat4 inv_sv;
            if (rmj_mat4_inverse(snap_view, &inv_sv)) {
                center = rmj_mat4_transform_point(inv_sv, lc);
            }
        }
        /* Light view + generous orthographic pullback covering tall casters behind slice */
        rmj_vec3 eye = rmj_v3_sub(center, rmj_v3_scale(ldir, radius * 4.0f));
        rmj_mat4 lview = rmj_mat4_look_at_rh(eye, center, up_ref);
        rmj_mat4 lproj = rmj_mat4_ortho_vk(-radius, radius, -radius, radius, 0.1f, radius * 6.0f);
        out_cascades[c].split_depth = cur_split;
        out_cascades[c].light_vp = rmj_mat4_mul(lproj, lview);
        prev_split = cur_split;
    }
}

static rmj_result pin_asset_if_present(rmj_render_snapshot* snap, rmj_asset_id id) {
    if (!snap->pinned_mgr || id.value == 0ULL) return RMJ_OK;
    rmj_asset_h h = rmj_asset_find_by_id(snap->pinned_mgr, id);
    if (!rmj_handle_is_valid(h.handle)) return RMJ_OK;
    for (rmj_u32 i = 0U; i < snap->pinned_count; ++i) {
        if (rmj_handle_eq(snap->pinned_assets[i].handle, h.handle)) return RMJ_OK;
    }
    if (snap->pinned_count >= snap->pinned_cap) return RMJ_ERR_CAPACITY;
    rmj_result ar = rmj_asset_acquire(snap->pinned_mgr, h);
    if (!rmj_result_is_ok(ar)) return ar;
    snap->pinned_assets[snap->pinned_count++] = h;
    return RMJ_OK;
}

rmj_result rmj_render_extract_snapshot_pinned(
    const rmj_ecs_world* ecs,
    rmj_asset_manager* assets,
    const rmj_render_camera* camera,
    rmj_u64 frame_index,
    rmj_f32 alpha,
    rmj_render_snapshot* out_snap
) {
    if (!ecs || !camera || !out_snap || !out_snap->draws) return RMJ_ERR_INVALID_ARG;
    rmj_render_snapshot_reset(out_snap);
    out_snap->pinned_mgr = assets;
    out_snap->frame_index = frame_index;
    out_snap->alpha = RMJ_CLAMP(alpha, 0.0f, 1.0f);
    out_snap->camera = *camera;
    rmj_render_camera_build(&out_snap->camera);

    rmj_comp_id tid = rmj_ecs_transform_comp_id(ecs);
    rmj_comp_id mid = rmj_ecs_mesh_renderer_comp_id(ecs);
    if (tid == RMJ_COMP_INVALID || mid == RMJ_COMP_INVALID) return RMJ_OK;

    /* Purely const-safe iteration (zero mutation of ecs->query_depth) */
    rmj_u32 count = rmj_ecs_pool_count(ecs, mid);
    for (rmj_u32 idx = 0U; idx < count; ++idx) {
        rmj_entity e = rmj_ecs_pool_entity_at(ecs, mid, idx);
        const rmj_comp_transform* tr = (const rmj_comp_transform*)rmj_ecs_get_const(ecs, e, tid);
        const rmj_comp_mesh_renderer* mr = (const rmj_comp_mesh_renderer*)rmj_ecs_get_const(ecs, e, mid);
        if (!tr || !mr || !mr->visible || mr->mesh_id.value == 0ULL) continue;
        if (mr->local_bounds.min.x > mr->local_bounds.max.x ||
            mr->local_bounds.min.y > mr->local_bounds.max.y ||
            mr->local_bounds.min.z > mr->local_bounds.max.z) {
            out_snap->culled_count++;
            continue;
        }

        rmj_mat4 interp_w = rmj_ecs_lerp_world_transform(tr, out_snap->alpha);
        rmj_aabb wbounds = rmj_aabb_transform(mr->local_bounds, interp_w);
        if (!rmj_frustum_test_aabb(&out_snap->camera.frustum, wbounds)) {
            out_snap->culled_count++;
            continue;
        }
        if (out_snap->draw_count >= out_snap->draw_cap) {
            rmj_render_snapshot_reset(out_snap);
            return RMJ_ERR_CAPACITY;
        }
        rmj_result pr = pin_asset_if_present(out_snap, mr->mesh_id);
        if (!rmj_result_is_ok(pr)) {
            rmj_render_snapshot_reset(out_snap);
            return pr;
        }
        pr = pin_asset_if_present(out_snap, mr->material_id);
        if (!rmj_result_is_ok(pr)) {
            rmj_render_snapshot_reset(out_snap);
            return pr;
        }
        rmj_render_draw_item* di = &out_snap->draws[out_snap->draw_count++];
        di->entity = e;
        di->mesh_id = mr->mesh_id;
        di->material_id = mr->material_id;
        di->world = interp_w;
        di->normal_mat = rmj_mat4_normal_cofactor(interp_w);
        di->world_bounds = wbounds;
        di->sort_key = (rmj_u32)(mr->material_id.value & 0xFFFFU) << 16U |
                       (rmj_u32)(mr->mesh_id.value & 0xFFFFU);
        di->casts_shadow = mr->casts_shadow;
    }
    return RMJ_OK;
}

rmj_result rmj_render_extract_snapshot(
    const rmj_ecs_world* ecs,
    const rmj_render_camera* camera,
    rmj_u64 frame_index,
    rmj_f32 alpha,
    rmj_render_snapshot* out_snap
) {
    return rmj_render_extract_snapshot_pinned(ecs, NULL, camera, frame_index, alpha, out_snap);
}

rmj_result rmj_render_snapshot_add_light(rmj_render_snapshot* snap, const rmj_render_light* light) {
    if (!snap || !light || !snap->lights) return RMJ_ERR_INVALID_ARG;
    if (snap->light_count >= snap->light_cap) return RMJ_ERR_CAPACITY;
    snap->lights[snap->light_count++] = *light;
    return RMJ_OK;
}
