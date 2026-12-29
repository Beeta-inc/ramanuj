#include "ramanuj/core/log.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/render/render_graph.h"
#include "ramanuj/render/snapshot.h"
#include "ramanuj/render/vulkan_backend.h"
#include "ramanuj/render/vk_vfx.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

static int test_snapshot_interpolation_culling_and_csm(void) {
    rmj_ecs_world* ecs = NULL;
    rmj_ecs_world_desc wd = RMJ_DESC_INIT(rmj_ecs_world_desc);
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_world_create(&wd, &ecs)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_transform_components(ecs, NULL, NULL)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_render_components(ecs, NULL)));
    rmj_comp_id mid = rmj_ecs_mesh_renderer_comp_id(ecs);

    /* Visible entity moving from x=0 to x=10 (at alpha=0.5, must interpolate to x=5.0) */
    rmj_entity e_vis, e_behind, e_far;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(ecs, &e_vis)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(ecs, e_vis, (rmj_transform){
        rmj_v3(0.0f, 0.0f, -10.0f), rmj_quat_id(), rmj_v3(1.0f, 1.0f, 1.0f)
    })));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_propagate_transforms(ecs)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_capture_prev_transforms(ecs)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(ecs, e_vis, (rmj_transform){
        rmj_v3(10.0f, 0.0f, -10.0f), rmj_quat_id(), rmj_v3(1.0f, 1.0f, 1.0f)
    })));
    rmj_comp_mesh_renderer mr = {
        .mesh_id = { 42ULL }, .material_id = { 7ULL },
        .local_bounds = rmj_aabb_from_center_extents(rmj_v3(0, 0, 0), rmj_v3(1, 1, 1)),
        .visible = true, .casts_shadow = true
    };
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_add(ecs, e_vis, mid, &mr)));

    /* Behind camera -> must be culled */
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(ecs, &e_behind)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(ecs, e_behind, (rmj_transform){
        rmj_v3(0.0f, 0.0f, 50.0f), rmj_quat_id(), rmj_v3(1.0f, 1.0f, 1.0f)
    })));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_add(ecs, e_behind, mid, &mr)));

    /* Open-world distant entity at -z=5000, y=-100 -> MUST survive infinite reverse-Z frustum! */
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(ecs, &e_far)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(ecs, e_far, (rmj_transform){
        rmj_v3(0.0f, -100.0f, -5000.0f), rmj_quat_id(), rmj_v3(10.0f, 10.0f, 10.0f)
    })));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_add(ecs, e_far, mid, &mr)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_propagate_transforms(ecs)));

    rmj_render_camera cam;
    memset(&cam, 0, sizeof(cam));
    cam.position = rmj_v3(0.0f, 0.0f, 0.0f);
    cam.rotation = rmj_quat_id();
    cam.fov_y_rad = 1.04719755f;
    cam.aspect = 16.0f / 9.0f;
    cam.near_z = 0.1f;
    cam.far_z = 0.0f; /* infinite reverse-Z */
    cam.reverse_z = true;

    rmj_render_snapshot snap;
    ASSERT_TRUE(rmj_result_is_ok(rmj_render_snapshot_init(&snap, NULL, 64U, 16U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_render_extract_snapshot(ecs, &cam, 9ULL, 0.5f, &snap)));
    ASSERT_TRUE(snap.frame_index == 9ULL);
    ASSERT_TRUE(snap.draw_count == 2U);
    ASSERT_TRUE(snap.culled_count == 1U);

    bool saw_interp = false;
    for (rmj_u32 i = 0U; i < snap.draw_count; ++i) {
        if (rmj_entity_eq(snap.draws[i].entity, e_vis)) {
            ASSERT_TRUE(fabsf(snap.draws[i].world.m[12] - 5.0f) < 1e-4f);
            saw_interp = true;
        }
    }
    ASSERT_TRUE(saw_interp);

    /* CSM practical splits strictly ascending */
    rmj_render_compute_csm(&snap.camera, rmj_v3(0.3f, -1.0f, -0.2f), 200.0f, 4U, 0.65f, snap.cascades);
    for (rmj_u32 c = 1U; c < 4U; ++c) {
        ASSERT_TRUE(snap.cascades[c].split_depth > snap.cascades[c - 1U].split_depth);
    }
    ASSERT_TRUE(fabsf(snap.cascades[3].split_depth - 200.0f) < 0.01f);

    /* CSM texel-grid snapping: tiny sub-texel camera shift preserves snapped light_vp */
    rmj_render_camera cam_tiny = snap.camera;
    cam_tiny.position = rmj_v3(0.001f, 0.0f, 0.0f);
    rmj_render_camera_build(&cam_tiny);
    rmj_render_csm_cascade csm_shifted[4];
    rmj_render_compute_csm(&cam_tiny, rmj_v3(0.3f, -1.0f, -0.2f), 200.0f, 4U, 0.65f, csm_shifted);
    /* Far cascade has large texel size (~0.2m), so a 1mm shift must snap to the exact same light_vp */
    for (int k = 0; k < 16; ++k) {
        ASSERT_TRUE(fabsf(csm_shifted[3].light_vp.m[k] - snap.cascades[3].light_vp.m[k]) < 1e-4f);
    }

    rmj_asset_manager* amgr = NULL;
    rmj_asset_manager_desc amd = RMJ_DESC_INIT(rmj_asset_manager_desc);
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_manager_create(&amd, &amgr)));
    rmj_asset_h h_mesh, h_mat;
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_register(amgr, (rmj_asset_id){ 42ULL }, RMJ_ASSET_MESH, "m42", &h_mesh)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_register(amgr, (rmj_asset_id){ 7ULL }, RMJ_ASSET_MATERIAL, "mat7", &h_mat)));

    ASSERT_TRUE(rmj_result_is_ok(rmj_render_extract_snapshot_pinned(ecs, amgr, &cam, 10ULL, 0.5f, &snap)));
    ASSERT_TRUE(rmj_asset_get_ref_count(amgr, h_mesh) == 1U);
    ASSERT_TRUE(rmj_asset_get_ref_count(amgr, h_mat) == 1U);
    ASSERT_TRUE(rmj_asset_unload(amgr, h_mesh) == RMJ_ERR_INVALID_STATE); /* pinned by live snapshot */
    rmj_render_snapshot_reset(&snap);
    ASSERT_TRUE(rmj_asset_get_ref_count(amgr, h_mesh) == 0U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_unload(amgr, h_mesh)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_unload(amgr, h_mat)));
    rmj_asset_manager_destroy(amgr);

    rmj_render_snapshot_destroy(&snap, NULL);
    rmj_ecs_world_destroy(ecs);
    return 0;
}

typedef struct rg_log {
    rmj_u32 order[8];
    rmj_u32 count;
} rg_log;

static void rg_record_pass(rmj_u32 pass_idx, void* cmd_ctx, void* ud) {
    (void)pass_idx;
    rg_log* log = (rg_log*)cmd_ctx;
    rmj_u32 tag = *(rmj_u32*)ud;
    if (log->count < 8U) log->order[log->count++] = tag;
}

static int test_render_graph_compiler(void) {
    rmj_rg_graph* g = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_create(NULL, &g)));

    rmj_rg_res_h shadow, depth, hdr, backbuf, unused_tex;
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_add_image(g, &(rmj_rg_image_desc){ "shadow", 2048, 2048, 1, false, true }, &shadow)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_add_image(g, &(rmj_rg_image_desc){ "depth", 1920, 1080, 1, false, true }, &depth)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_add_image(g, &(rmj_rg_image_desc){ "hdr", 1920, 1080, 2, false, false }, &hdr)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_add_image(g, &(rmj_rg_image_desc){ "backbuf", 1920, 1080, 3, true, false }, &backbuf)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_add_image(g, &(rmj_rg_image_desc){ "unused", 256, 256, 2, false, false }, &unused_tex)));

    rmj_u32 t_shadow = 1U, t_depth = 2U, t_pbr = 3U, t_tonemap = 4U, t_dead = 99U;
    rmj_rg_pass_h p_shadow, p_depth, p_pbr, p_tonemap, p_dead;
    /* Intentionally register out-of-order to verify topological sort */
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_add_pass(g, "tonemap", rg_record_pass, &t_tonemap, &p_tonemap)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_add_pass(g, "dead",    rg_record_pass, &t_dead,    &p_dead)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_add_pass(g, "pbr",     rg_record_pass, &t_pbr,     &p_pbr)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_add_pass(g, "shadow",  rg_record_pass, &t_shadow,  &p_shadow)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_add_pass(g, "depth",   rg_record_pass, &t_depth,   &p_depth)));

    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_pass_write(g, p_shadow, shadow, RMJ_RG_USAGE_DEPTH_WRITE)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_pass_write(g, p_depth, depth, RMJ_RG_USAGE_DEPTH_WRITE)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_pass_read(g, p_pbr, shadow, RMJ_RG_USAGE_SHADER_READ)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_pass_read(g, p_pbr, depth, RMJ_RG_USAGE_DEPTH_READ)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_pass_write(g, p_pbr, hdr, RMJ_RG_USAGE_COLOR_WRITE)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_pass_read(g, p_tonemap, hdr, RMJ_RG_USAGE_SHADER_READ)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_pass_write(g, p_tonemap, backbuf, RMJ_RG_USAGE_PRESENT)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_pass_write(g, p_dead, unused_tex, RMJ_RG_USAGE_COLOR_WRITE)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_mark_output(g, backbuf)));

    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_compile(g)));
    rmj_rg_stats st;
    rmj_rg_get_stats(g, &st);
    ASSERT_TRUE(st.executed_passes == 4U && st.culled_passes == 1U && st.barrier_count > 0U);

    /* Verify cross-pass transition barrier records before_pass_order < after_pass_order */
    const rmj_rg_barrier* barriers = NULL;
    rmj_u32 bcnt = rmj_rg_get_barriers(g, &barriers);
    bool saw_hdr_transition = false;
    for (rmj_u32 i = 0U; i < bcnt; ++i) {
        if (barriers[i].resource.index == hdr.index &&
            barriers[i].before_usage == RMJ_RG_USAGE_COLOR_WRITE &&
            barriers[i].after_usage == RMJ_RG_USAGE_SHADER_READ) {
            ASSERT_TRUE(barriers[i].before_pass_order == 2U && barriers[i].after_pass_order == 3U);
            saw_hdr_transition = true;
        }
    }
    ASSERT_TRUE(saw_hdr_transition);

    rg_log log = { { 0 }, 0U };
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_execute(g, &log)));
    ASSERT_TRUE(log.count == 4U);
    ASSERT_TRUE(log.order[2] == 3U && log.order[3] == 4U); /* pbr -> tonemap last */

    rmj_rg_lifetime lt_hdr, lt_dead;
    ASSERT_TRUE(rmj_rg_get_lifetime(g, hdr, &lt_hdr) && lt_hdr.is_transient && lt_hdr.first_order == 2U && lt_hdr.last_order == 3U);
    ASSERT_TRUE(!rmj_rg_get_lifetime(g, unused_tex, &lt_dead));

    /* Multi-writer RAW / WAR / WAW hazard ordering: A(W) -> B(R) -> C(W) -> D(R, writes out) */
    rmj_rg_reset(g);
    rmj_rg_res_h rw_buf, rw_out;
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_add_image(g, &(rmj_rg_image_desc){ "rw", 64, 64, 2, false, false }, &rw_buf)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_add_image(g, &(rmj_rg_image_desc){ "out", 64, 64, 3, true, false }, &rw_out)));
    rmj_u32 tA = 10U, tB = 20U, tC = 30U, tD = 40U;
    rmj_rg_pass_h pA, pB, pC, pD;
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_add_pass(g, "A", rg_record_pass, &tA, &pA)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_add_pass(g, "B", rg_record_pass, &tB, &pB)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_add_pass(g, "C", rg_record_pass, &tC, &pC)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_add_pass(g, "D", rg_record_pass, &tD, &pD)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_pass_write(g, pA, rw_buf, RMJ_RG_USAGE_COLOR_WRITE)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_pass_read(g, pB, rw_buf, RMJ_RG_USAGE_SHADER_READ)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_pass_write(g, pC, rw_buf, RMJ_RG_USAGE_COLOR_WRITE)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_pass_read(g, pD, rw_buf, RMJ_RG_USAGE_SHADER_READ)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_pass_write(g, pD, rw_out, RMJ_RG_USAGE_PRESENT)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_mark_output(g, rw_out)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_compile(g)));
    rg_log rw_log = { { 0 }, 0U };
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_execute(g, &rw_log)));
    ASSERT_TRUE(rw_log.count == 4U &&
                rw_log.order[0] == 10U && rw_log.order[1] == 20U &&
                rw_log.order[2] == 30U && rw_log.order[3] == 40U);

    /* Self-cycle rejected */
    rmj_rg_reset(g);
    rmj_rg_res_h cyc;
    rmj_rg_pass_h cp;
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_add_image(g, &(rmj_rg_image_desc){ "c", 64, 64, 1, false, false }, &cyc)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_add_pass(g, "self", NULL, NULL, &cp)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_pass_write(g, cp, cyc, RMJ_RG_USAGE_COLOR_WRITE)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_rg_pass_read(g, cp, cyc, RMJ_RG_USAGE_SHADER_READ)));
    ASSERT_TRUE(rmj_rg_compile(g) == RMJ_ERR_INVALID_ARG);

    rmj_rg_destroy(g);
    return 0;
}

static rmj_u32 g_retired_hits = 0U;
static void on_retire_cb(void* h, void* ud) {
    (void)h;
    (*(rmj_u32*)ud)++;
}

static int test_vulkan_backend_and_retirement(void) {
    rmj_vk_desc vd = RMJ_DESC_INIT(rmj_vk_desc);
    vd.app_name = "RamanujTest";
    vd.enable_validation = true;
    rmj_vk_backend* vk = NULL;
    rmj_result r = rmj_vk_create(&vd, &vk);
    if (!rmj_result_is_ok(r)) {
        printf("[SKIP] No Vulkan ICD/GPU present in environment (result=%d)\n", (int)r);
        return 0;
    }
    rmj_vk_caps caps;
    rmj_vk_get_caps(vk, &caps);
    ASSERT_TRUE(caps.available && caps.device_name[0] != '\0');
    ASSERT_TRUE(caps.recommended_tier >= RMJ_VK_QUALITY_LOW);

    g_retired_hits = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_defer_retire(vk, 5ULL, on_retire_cb, NULL, &g_retired_hits)));
    ASSERT_TRUE(rmj_vk_collect_retired(vk, 4ULL) == 0U && g_retired_hits == 0U);
    ASSERT_TRUE(rmj_vk_collect_retired(vk, 5ULL) == 1U && g_retired_hits == 1U);

    /* Growable deferred retirement queue beyond initial 512 capacity */
    for (rmj_u32 i = 0U; i < 600U; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_vk_defer_retire(vk, 100ULL + (rmj_u64)i, on_retire_cb, NULL, &g_retired_hits)));
    }
    ASSERT_TRUE(rmj_vk_validation_errors(vk) == 0ULL);
    rmj_vk_destroy(vk);
    ASSERT_TRUE(g_retired_hits == 601U); /* shutdown drains all 600 deferred items after idle */
    printf("[INFO] Vulkan probed: %s (Vulkan %u.%u, %llu MiB VRAM, tier=%d, timeline=%d, val=%d)\n",
           caps.device_name, caps.api_version_major, caps.api_version_minor,
           (unsigned long long)(caps.device_local_bytes / (1024ULL * 1024ULL)),
           (int)caps.recommended_tier, (int)caps.has_timeline_semaphores, (int)caps.validation_enabled);
    return 0;
}

#ifdef RMJ_SHADER_SPV_DIR
static rmj_vertex make_vtx(rmj_f32 px, rmj_f32 py, rmj_f32 pz,
                           rmj_f32 nx, rmj_f32 ny, rmj_f32 nz,
                           rmj_f32 u, rmj_f32 v) {
    rmj_vertex vt;
    memset(&vt, 0, sizeof(vt));
    vt.pos = rmj_v3(px, py, pz);
    vt.normal = rmj_v3(nx, ny, nz);
    vt.tangent = rmj_v4(1.0f, 0.0f, 0.0f, 1.0f);
    vt.uv = rmj_v2(u, v);
    vt.color = rmj_v4(1.0f, 1.0f, 1.0f, 1.0f);
    return vt;
}

static bool project_px(rmj_mat4 vp, rmj_vec3 wp, rmj_u32 w, rmj_u32 h, rmj_u32* out_x, rmj_u32* out_y) {
    rmj_vec4 c = rmj_mat4_mul_v4(vp, rmj_v4(wp.x, wp.y, wp.z, 1.0f));
    if (c.w <= 1e-5f) return false;
    rmj_f32 nx = c.x / c.w;
    rmj_f32 ny = c.y / c.w;
    if (nx < -1.0f || nx > 1.0f || ny < -1.0f || ny > 1.0f) return false;
    rmj_f32 fx = (nx * 0.5f + 0.5f) * (rmj_f32)w;
    rmj_f32 fy = (1.0f - (ny * 0.5f + 0.5f)) * (rmj_f32)h;
    if (fx < 0.0f) fx = 0.0f;
    if (fy < 0.0f) fy = 0.0f;
    if (fx >= (rmj_f32)w) fx = (rmj_f32)(w - 1U);
    if (fy >= (rmj_f32)h) fy = (rmj_f32)(h - 1U);
    *out_x = (rmj_u32)fx;
    *out_y = (rmj_u32)fy;
    return true;
}

static rmj_f32 px_luma(const rmj_u8* rgba, rmj_u32 w, rmj_u32 x, rmj_u32 y) {
    const rmj_u8* p = rgba + ((rmj_usize)y * (rmj_usize)w + (rmj_usize)x) * 4U;
    return 0.2126f * (rmj_f32)p[0] + 0.7152f * (rmj_f32)p[1] + 0.0722f * (rmj_f32)p[2];
}

static int test_vulkan_offscreen_pbr_and_csm(void) {
    rmj_u8 *vert_spv = NULL, *frag_spv = NULL, *shad_spv = NULL;
    rmj_usize vert_sz = 0U, frag_sz = 0U, shad_sz = 0U;
    const rmj_allocator* alloc = rmj_memory_default_allocator();
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_read_file_all(RMJ_SHADER_SPV_DIR "/pbr.vert.spv", 16U * 1024U * 1024U, &vert_spv, &vert_sz)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_read_file_all(RMJ_SHADER_SPV_DIR "/pbr.frag.spv", 16U * 1024U * 1024U, &frag_spv, &frag_sz)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_read_file_all(RMJ_SHADER_SPV_DIR "/shadow.vert.spv", 16U * 1024U * 1024U, &shad_spv, &shad_sz)));

    rmj_vk_desc vd = RMJ_DESC_INIT(rmj_vk_desc);
    vd.app_name = "RamanujGpuPbrTest";
    vd.enable_validation = true;
    vd.frames_in_flight = 3U;
    rmj_vk_backend* vk = NULL;
    rmj_result r = rmj_vk_create(&vd, &vk);
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(alloc, vert_spv, vert_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        rmj_free_aligned(alloc, frag_spv, frag_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        rmj_free_aligned(alloc, shad_spv, shad_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        if (r == RMJ_ERR_NOT_FOUND) {
            printf("[SKIP] No Vulkan ICD/GPU present for offscreen PBR+CSM test\n");
            return 0;
        }
        return 1;
    }

    const rmj_u32 W = 256U, H = 256U;
    rmj_vk_pipeline_desc pd = RMJ_DESC_INIT(rmj_vk_pipeline_desc);
    pd.vert_spv = vert_spv; pd.vert_spv_size = vert_sz;
    pd.frag_spv = frag_spv; pd.frag_spv_size = frag_sz;
    pd.shadow_vert_spv = shad_spv; pd.shadow_vert_spv_size = shad_sz;
    pd.width = W; pd.height = H; pd.shadow_resolution = 1024U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_pipeline_init(vk, &pd)));
    rmj_free_aligned(alloc, vert_spv, vert_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    rmj_free_aligned(alloc, frag_spv, frag_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    rmj_free_aligned(alloc, shad_spv, shad_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);

    /* Upload ground quad (CCW +Y) */
    rmj_vertex g_verts[4] = {
        make_vtx(-6.0f, 0.0f,  6.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f),
        make_vtx( 6.0f, 0.0f,  6.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f),
        make_vtx( 6.0f, 0.0f, -6.0f, 0.0f, 1.0f, 0.0f, 1.0f, 1.0f),
        make_vtx(-6.0f, 0.0f, -6.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f)
    };
    rmj_u32 g_idx[6] = { 0U, 1U, 2U, 0U, 2U, 3U };
    rmj_mesh_payload g_pay = { g_verts, 4U, g_idx, 6U, { rmj_v3(-6.0f, 0.0f, -6.0f), rmj_v3(6.0f, 0.0f, 6.0f) }, { 0ULL }, NULL, 0U };

    /* Upload unit cube ([-1,1]^3, flat CCW outward faces) */
    rmj_vertex c_verts[24] = {
        /* +Z front */
        make_vtx(-1,-1, 1,  0, 0, 1, 0,0), make_vtx( 1,-1, 1,  0, 0, 1, 1,0),
        make_vtx( 1, 1, 1,  0, 0, 1, 1,1), make_vtx(-1, 1, 1,  0, 0, 1, 0,1),
        /* -Z back */
        make_vtx( 1,-1,-1,  0, 0,-1, 0,0), make_vtx(-1,-1,-1,  0, 0,-1, 1,0),
        make_vtx(-1, 1,-1,  0, 0,-1, 1,1), make_vtx( 1, 1,-1,  0, 0,-1, 0,1),
        /* +X right */
        make_vtx( 1,-1, 1,  1, 0, 0, 0,0), make_vtx( 1,-1,-1,  1, 0, 0, 1,0),
        make_vtx( 1, 1,-1,  1, 0, 0, 1,1), make_vtx( 1, 1, 1,  1, 0, 0, 0,1),
        /* -X left */
        make_vtx(-1,-1,-1, -1, 0, 0, 0,0), make_vtx(-1,-1, 1, -1, 0, 0, 1,0),
        make_vtx(-1, 1, 1, -1, 0, 0, 1,1), make_vtx(-1, 1,-1, -1, 0, 0, 0,1),
        /* +Y top */
        make_vtx(-1, 1, 1,  0, 1, 0, 0,0), make_vtx( 1, 1, 1,  0, 1, 0, 1,0),
        make_vtx( 1, 1,-1,  0, 1, 0, 1,1), make_vtx(-1, 1,-1,  0, 1, 0, 0,1),
        /* -Y bottom */
        make_vtx(-1,-1,-1,  0,-1, 0, 0,0), make_vtx( 1,-1,-1,  0,-1, 0, 1,0),
        make_vtx( 1,-1, 1,  0,-1, 0, 1,1), make_vtx(-1,-1, 1,  0,-1, 0, 0,1)
    };
    rmj_u32 c_idx[36];
    for (rmj_u32 f = 0U; f < 6U; ++f) {
        rmj_u32 v0 = f * 4U;
        rmj_u32 i0 = f * 6U;
        c_idx[i0 + 0U] = v0; c_idx[i0 + 1U] = v0 + 1U; c_idx[i0 + 2U] = v0 + 2U;
        c_idx[i0 + 3U] = v0; c_idx[i0 + 4U] = v0 + 2U; c_idx[i0 + 5U] = v0 + 3U;
    }
    rmj_mesh_payload c_pay = { c_verts, 24U, c_idx, 36U, { rmj_v3(-1.0f, -1.0f, -1.0f), rmj_v3(1.0f, 1.0f, 1.0f) }, { 0ULL }, NULL, 0U };

    rmj_vk_mesh_h h_ground = RMJ_VK_MESH_H_INVALID, h_cube = RMJ_VK_MESH_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_upload_mesh(vk, &g_pay, &h_ground)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_upload_mesh(vk, &c_pay, &h_cube)));

    rmj_render_snapshot snap;
    ASSERT_TRUE(rmj_result_is_ok(rmj_render_snapshot_init(&snap, alloc, 8U, 4U)));
    memset(&snap.camera, 0, sizeof(snap.camera));
    snap.camera.position = rmj_v3(0.0f, 5.0f, 8.0f);
    snap.camera.rotation = rmj_quat_from_axis_angle(rmj_v3(1.0f, 0.0f, 0.0f), atan2f(-4.2f, 8.0f));
    snap.camera.fov_y_rad = 1.04719755f;
    snap.camera.aspect = 1.0f;
    snap.camera.near_z = 0.1f;
    snap.camera.far_z = 0.0f;
    snap.camera.reverse_z = true;
    rmj_render_camera_build(&snap.camera);

    rmj_vec3 sun_dir = rmj_v3_norm(rmj_v3(0.95f, -0.60f, -0.20f));
    rmj_render_compute_csm(&snap.camera, sun_dir, 40.0f, 4U, 0.65f, snap.cascades);
    snap.cascade_count = 4U;

    snap.draws[0].world = rmj_mat4_id();
    snap.draws[0].normal_mat = rmj_mat4_id();
    snap.draws[0].casts_shadow = false;
    snap.draws[1].world = rmj_mat4_translate(rmj_v3(0.0f, 1.5f, 0.0f));
    snap.draws[1].normal_mat = rmj_mat4_id();
    snap.draws[1].casts_shadow = true;
    snap.draw_count = 2U;

    rmj_vk_mesh_h draw_meshes[2] = { h_ground, h_cube };
    rmj_vk_material_ubo draw_mats[2] = {
        { rmj_v4(0.75f, 0.75f, 0.75f, 1.0f), rmj_v4(0.0f, 0.0f, 0.0f, 0.0f), 0.0f, 0.85f, 1.0f, 0.0f },
        { rmj_v4(0.90f, 0.35f, 0.15f, 1.0f), rmj_v4(0.0f, 0.0f, 0.0f, 0.0f), 0.2f, 0.35f, 1.0f, 0.0f }
    };

    const rmj_usize fb_bytes = (rmj_usize)W * (rmj_usize)H * 4U;
    rmj_u8* img_shad = (rmj_u8*)rmj_alloc_aligned(alloc, fb_bytes, 16U, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    rmj_u8* img_nosh = (rmj_u8*)rmj_alloc_aligned(alloc, fb_bytes, 16U, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    ASSERT_TRUE(img_shad && img_nosh);

    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_render_offscreen(
        vk, &snap, draw_meshes, draw_mats, 2U,
        sun_dir, 4.0f, rmj_v3(1.0f, 0.96f, 0.90f), 1.0f,
        img_shad, fb_bytes)));
    rmj_u64 tv = rmj_vk_current_timeline_value(vk);
    ASSERT_TRUE(tv > 0ULL && tv == rmj_vk_completed_timeline_value(vk));

    snap.cascade_count = 0U; /* verify shadow-disabled pass also runs cleanly */
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_render_offscreen(
        vk, &snap, draw_meshes, draw_mats, 2U,
        sun_dir, 4.0f, rmj_v3(1.0f, 0.96f, 0.90f), 1.0f,
        img_nosh, fb_bytes)));

    /* Probe 1: Sky pixel at top center matches clear color (0.08, 0.11, 0.16, 1.0) -> (20, 28, 41, 255) */
    const rmj_u8* sky = img_shad + (4U * W + 128U) * 4U;
    ASSERT_TRUE(abs((int)sky[0] - 20) <= 2 && abs((int)sky[1] - 28) <= 2 && abs((int)sky[2] - 41) <= 2 && sky[3] == 255U);

    /* Probe 2: Cube front face (+Z) is strongly orange (R > G > B) and brighter than sky */
    rmj_u32 cx = 0U, cy = 0U, lx = 0U, ly = 0U, sx = 0U, sy = 0U;
    ASSERT_TRUE(project_px(snap.camera.view_proj, rmj_v3(0.0f, 1.5f, 1.0f), W, H, &cx, &cy));
    const rmj_u8* cube_px = img_shad + ((rmj_usize)cy * W + cx) * 4U;
    ASSERT_TRUE(cube_px[0] > cube_px[1] && cube_px[1] > cube_px[2] && cube_px[0] > 120U);

    /* Probe 3: Lit ground vs shadowed ground cast by elevated cube (unoccluded right of cube) */
    ASSERT_TRUE(project_px(snap.camera.view_proj, rmj_v3(-2.5f, 0.0f, 0.0f), W, H, &lx, &ly));
    ASSERT_TRUE(project_px(snap.camera.view_proj, rmj_v3(2.375f, 0.0f, -0.50f), W, H, &sx, &sy));
    const rmj_u8* lit_px = img_shad + ((rmj_usize)ly * W + lx) * 4U;
    const rmj_u8* sh_px  = img_shad + ((rmj_usize)sy * W + sx) * 4U;
    const rmj_u8* no_px  = img_nosh + ((rmj_usize)sy * W + sx) * 4U;
    rmj_f32 luma_lit = px_luma(img_shad, W, lx, ly);
    rmj_f32 luma_sh  = px_luma(img_shad, W, sx, sy);
    rmj_f32 luma_no  = px_luma(img_nosh, W, sx, sy);
    printf("[INFO] GPU PBR+CSM readback: sky=(%u,%u,%u) cube=(%u,%u,%u) lit=(%u,%u,%u %.1f) shadow=(%u,%u,%u %.1f) unshadowed=(%u,%u,%u %.1f)\n",
           sky[0], sky[1], sky[2], cube_px[0], cube_px[1], cube_px[2],
           lit_px[0], lit_px[1], lit_px[2], (double)luma_lit,
           sh_px[0], sh_px[1], sh_px[2], (double)luma_sh,
           no_px[0], no_px[1], no_px[2], (double)luma_no);
    ASSERT_TRUE(luma_lit > 100.0f);
    ASSERT_TRUE(luma_sh < luma_lit * 0.55f);
    ASSERT_TRUE(luma_no > luma_sh * 1.8f);

    /* Resize & verify clean re-render + textured PBR (albedo/normal/MR/emissive + mipmaps) */
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_pipeline_resize(vk, 128U, 128U)));
    snap.cascade_count = 4U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_render_offscreen(
        vk, &snap, draw_meshes, draw_mats, 2U,
        sun_dir, 4.0f, rmj_v3(1.0f, 0.96f, 0.90f), 1.0f,
        img_shad, 128U * 128U * 4U)));

    /* Upload 64x64 cyan sRGB albedo, 16x16 tilted normal (+X), 16x16 MR (matte dielectric), 16x16 red emissive */
    rmj_u8 alb_px[64U * 64U * 4U];
    for (rmj_u32 y = 0U; y < 64U; ++y) {
        for (rmj_u32 x = 0U; x < 64U; ++x) {
            rmj_u8* q = alb_px + ((rmj_usize)y * 64U + x) * 4U;
            q[0] = 0U; q[1] = 220U; q[2] = 255U; q[3] = 255U;
        }
    }
    rmj_u8 nrm_px[16U * 16U * 4U];
    for (rmj_u32 i = 0U; i < 16U * 16U; ++i) {
        /* Tangent-space normal tilted strongly toward +X (away from sun on -X/+Y/+Z!) */
        nrm_px[i * 4U + 0U] = 248U;
        nrm_px[i * 4U + 1U] = 128U;
        nrm_px[i * 4U + 2U] = 160U;
        nrm_px[i * 4U + 3U] = 255U;
    }
    rmj_u8 mr_px[16U * 16U * 4U];
    for (rmj_u32 i = 0U; i < 16U * 16U; ++i) {
        mr_px[i * 4U + 0U] = 255U;
        mr_px[i * 4U + 1U] = 230U; /* high roughness */
        mr_px[i * 4U + 2U] = 0U;   /* dielectric */
        mr_px[i * 4U + 3U] = 255U;
    }
    rmj_u8 em_px[16U * 16U * 4U];
    for (rmj_u32 i = 0U; i < 16U * 16U; ++i) {
        em_px[i * 4U + 0U] = 255U;
        em_px[i * 4U + 1U] = 0U;
        em_px[i * 4U + 2U] = 0U;
        em_px[i * 4U + 3U] = 255U;
    }
    rmj_vk_tex_h t_alb = RMJ_VK_TEX_H_INVALID, t_nrm = RMJ_VK_TEX_H_INVALID;
    rmj_vk_tex_h t_mr = RMJ_VK_TEX_H_INVALID, t_em = RMJ_VK_TEX_H_INVALID;
    rmj_texture_payload p_alb = { alb_px, 64U, 64U, true };
    rmj_texture_payload p_nrm = { nrm_px, 16U, 16U, false };
    rmj_texture_payload p_mr  = { mr_px,  16U, 16U, false };
    rmj_texture_payload p_em  = { em_px,  16U, 16U, true };
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_upload_texture(vk, &p_alb, &t_alb)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_upload_texture(vk, &p_nrm, &t_nrm)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_upload_texture(vk, &p_mr,  &t_mr)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_upload_texture(vk, &p_em,  &t_em)));

    /* Verify GPU block sub-allocator packs small buffers/images into pooled blocks while the 16 MiB CSM array is dedicated */
    rmj_vk_mem_stats ms;
    rmj_vk_get_mem_stats(vk, &ms);
    printf("[INFO] GPU VRAM allocator: blocks=%u suballocs=%u dedicated=%u live=%llu MiB block_bytes=%llu MiB peak=%llu MiB\n",
           ms.block_count, ms.suballoc_count, ms.dedicated_count,
           (unsigned long long)(ms.live_bytes / (1024ULL * 1024ULL)),
           (unsigned long long)(ms.block_bytes / (1024ULL * 1024ULL)),
           (unsigned long long)(ms.peak_live_bytes / (1024ULL * 1024ULL)));
    ASSERT_TRUE(ms.block_count > 0U && ms.block_count <= 4U);
    ASSERT_TRUE(ms.suballoc_count >= 16U);
    ASSERT_TRUE(ms.dedicated_count == 1U); /* 1024x1024x4 D32_SFLOAT shadow map = 16 MiB >= 32 MiB/2 */
    ASSERT_TRUE(ms.live_bytes > 0ULL && ms.peak_live_bytes >= ms.live_bytes);

    rmj_vk_material_ubo t_mats[2] = {
        draw_mats[0],
        { rmj_v4(1.0f, 1.0f, 1.0f, 1.0f), rmj_v4(0.0f, 0.0f, 0.0f, 0.0f), 1.0f, 1.0f, 1.0f, 0.0f }
    };
    rmj_vk_material_textures t_bind[2] = {
        { RMJ_VK_TEX_H_INVALID, RMJ_VK_TEX_H_INVALID, RMJ_VK_TEX_H_INVALID, RMJ_VK_TEX_H_INVALID },
        { t_alb, t_nrm, t_mr, RMJ_VK_TEX_H_INVALID }
    };
    rmj_u32 tx = 0U, ty = 0U;
    ASSERT_TRUE(project_px(snap.camera.view_proj, rmj_v3(0.0f, 1.5f, 1.0f), 128U, 128U, &tx, &ty));

    /* A) Textured cyan cube with flat normal (normal_scale=0) */
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_render_offscreen_textured(
        vk, &snap, draw_meshes, t_mats, t_bind, 2U,
        sun_dir, 4.0f, rmj_v3(1.0f, 1.0f, 1.0f), 1.0f, img_shad, 128U * 128U * 4U)));
    const rmj_u8* c_flat = img_shad + ((rmj_usize)ty * 128U + tx) * 4U;
    const rmj_u8 flat_r = c_flat[0], flat_g = c_flat[1], flat_b = c_flat[2];
    rmj_f32 l_flat = px_luma(img_shad, 128U, tx, ty);
    ASSERT_TRUE(flat_b > flat_r + 60U && flat_g > flat_r + 50U);

    /* B) Same cube with tilted normal map (normal_scale=1.0 -> tilts away from sun -> darker!) */
    t_mats[1].normal_scale = 1.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_render_offscreen_textured(
        vk, &snap, draw_meshes, t_mats, t_bind, 2U,
        sun_dir, 4.0f, rmj_v3(1.0f, 1.0f, 1.0f), 1.0f, img_nosh, 128U * 128U * 4U)));
    rmj_f32 l_nrm = px_luma(img_nosh, 128U, tx, ty);
    ASSERT_TRUE(l_nrm < l_flat * 0.65f);

    /* C) Red emissive map glows brightly even with sun_intensity = 0 */
    t_mats[1].emissive_pad = rmj_v4(3.0f, 3.0f, 3.0f, 0.0f);
    t_bind[1].emissive = t_em;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_render_offscreen_textured(
        vk, &snap, draw_meshes, t_mats, t_bind, 2U,
        sun_dir, 0.0f, rmj_v3(1.0f, 1.0f, 1.0f), 1.0f, img_shad, 128U * 128U * 4U)));
    const rmj_u8* c_em = img_shad + ((rmj_usize)ty * 128U + tx) * 4U;
    ASSERT_TRUE(c_em[0] > 180U && c_em[0] > c_em[1] + 100U && c_em[0] > c_em[2] + 100U);
    printf("[INFO] GPU Textured PBR+Mipmaps: cyan=(%u,%u,%u) flat_luma=%.1f normal_luma=%.1f emissive=(%u,%u,%u)\n",
           flat_r, flat_g, flat_b, (double)l_flat, (double)l_nrm, c_em[0], c_em[1], c_em[2]);

    /* D) Pipelined async ring stress: 8 consecutive frames (out_rgba8=NULL) across 3 slots,
     *    interleaving deferred mesh & texture destruction while frames are in flight. */
    rmj_vk_mesh_h temp_mesh = RMJ_VK_MESH_H_INVALID;
    rmj_vk_tex_h temp_tex = RMJ_VK_TEX_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_upload_mesh(vk, &c_pay, &temp_mesh)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_upload_texture(vk, &p_alb, &temp_tex)));
    for (rmj_u32 f = 0U; f < 8U; ++f) {
        rmj_vk_mesh_h fm[2] = { h_ground, (f == 0U || f == 1U) ? temp_mesh : h_cube };
        rmj_vk_material_textures ft[2] = {
            t_bind[0],
            { (f == 0U || f == 1U) ? temp_tex : t_alb, t_nrm, t_mr, t_em }
        };
        snap.draws[1].world = rmj_mat4_translate(rmj_v3((rmj_f32)f * 0.1f, 1.5f, 0.0f));
        ASSERT_TRUE(rmj_result_is_ok(rmj_vk_render_offscreen_textured(
            vk, &snap, fm, t_mats, ft, 2U,
            sun_dir, 4.0f, rmj_v3(1.0f, 1.0f, 1.0f), 1.0f, NULL, 0U)));
        if (f == 1U) {
            ASSERT_TRUE(rmj_result_is_ok(rmj_vk_destroy_mesh(vk, temp_mesh)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_vk_destroy_texture(vk, temp_tex)));
        }
        /* Also test draw_count == 0 shadow pass for SyncVal WAW cleanliness */
        if (f == 5U) {
            ASSERT_TRUE(rmj_result_is_ok(rmj_vk_render_offscreen_textured(
                vk, &snap, NULL, NULL, NULL, 0U,
                sun_dir, 4.0f, rmj_v3(1.0f, 1.0f, 1.0f), 1.0f, NULL, 0U)));
        }
    }
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_wait_idle(vk)));
    ASSERT_TRUE(rmj_vk_completed_timeline_value(vk) == rmj_vk_current_timeline_value(vk));

    /* E) Verify T3.3-A live Render Graph stats + zero-readback GPU VFX compute -> vkCmdDrawIndirect compositing */
    rmj_vk_caps caps_ex;
    rmj_vk_get_caps(vk, &caps_ex);
    rmj_vk_rg_stats rgst;
    rmj_vk_get_last_rg_stats(vk, &rgst);
    printf("[INFO] T3.3-A caps: sync2=%d dyn_render=%d ind_cnt=%d bda=%d bindless=%d q[g=%u,c=%u,t=%u] | RG passes=%u barriers=%u\n",
           (int)caps_ex.has_sync2, (int)caps_ex.has_dynamic_rendering, (int)caps_ex.has_indirect_count,
           (int)caps_ex.has_bda, (int)caps_ex.has_bindless,
           caps_ex.graphics_family, caps_ex.compute_family, caps_ex.transfer_family,
           rgst.executed_passes, rgst.barrier_count);
    ASSERT_TRUE(rgst.executed_passes >= 2U);

#ifdef RMJ_SHADER_SPV_DIR
    {
        rmj_u8 *vc = NULL, *vv = NULL, *vf = NULL;
        rmj_usize vcsz = 0U, vvsz = 0U, vfsz = 0U;
        if (rmj_result_is_ok(rmj_platform_read_file_all(RMJ_SHADER_SPV_DIR "/vfx_sim.comp.spv", 16U * 1024U * 1024U, &vc, &vcsz)) &&
            rmj_result_is_ok(rmj_platform_read_file_all(RMJ_SHADER_SPV_DIR "/vfx_draw.vert.spv", 16U * 1024U * 1024U, &vv, &vvsz)) &&
            rmj_result_is_ok(rmj_platform_read_file_all(RMJ_SHADER_SPV_DIR "/vfx_draw.frag.spv", 16U * 1024U * 1024U, &vf, &vfsz))) {
            rmj_vk_vfx_draw_desc vdd = RMJ_DESC_INIT(rmj_vk_vfx_draw_desc);
            vdd.vert_spv = vv; vdd.vert_spv_size = vvsz;
            vdd.frag_spv = vf; vdd.frag_spv_size = vfsz;
            ASSERT_TRUE(rmj_result_is_ok(rmj_vk_vfx_draw_init(vk, &vdd)));

            rmj_vk_vfx_desc vfd = RMJ_DESC_INIT(rmj_vk_vfx_desc);
            vfd.comp_spv = vc; vfd.comp_spv_size = vcsz;
            vfd.particle_cap = 128U;
            vfd.verts_per_particle = 6U;
            rmj_vk_vfx_sim* vsim = NULL;
            ASSERT_TRUE(rmj_result_is_ok(rmj_vk_vfx_create(vk, &vfd, &vsim)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_vk_vfx_reset(vsim)));

            /* Bright green billboard burst directly in front of camera at (0, 1.5, 0) */
            rmj_vfx_sim_ubo ubo;
            memset(&ubo, 0, sizeof(ubo));
            ubo.emitter_pos_dt = rmj_v4(0.0f, 1.5f, 0.0f, 0.016f);
            ubo.shape_ext_type = rmj_v4(0.1f, 0.1f, 0.1f, 0.0f);
            ubo.life_noise = rmj_v4(1.0f, 2.0f, 0.0f, 1.0f);
            ubo.size_plane = rmj_v4(2.5f, 2.5f, 2.5f, -100.0f);
            ubo.color_start = rmj_v4(0.0f, 5.0f, 0.0f, 1.0f);
            ubo.color_mid   = rmj_v4(0.0f, 5.0f, 0.0f, 1.0f);
            ubo.color_end   = rmj_v4(0.0f, 5.0f, 0.0f, 1.0f);
            ubo.cone_shell_emissive = rmj_v4(0.5f, 0.0f, 1.0f, 0.0f);
            ubo.wind_alpha = rmj_v4(0.0f, 0.0f, 0.0f, 1.0f);

            /* Baseline (0 VFX) vs zero-readback indirect VFX compositing */
            ASSERT_TRUE(rmj_result_is_ok(rmj_vk_render_offscreen_vfx(
                vk, &snap, NULL, NULL, NULL, 0U, NULL, 0U,
                sun_dir, 4.0f, rmj_v3(1.0f, 1.0f, 1.0f), 1.0f, img_nosh, 128U * 128U * 4U)));
            rmj_vk_vfx_draw_item vi = { vsim, &ubo, 32U, 77U };
            ASSERT_TRUE(rmj_result_is_ok(rmj_vk_render_offscreen_vfx(
                vk, &snap, NULL, NULL, NULL, 0U, &vi, 1U,
                sun_dir, 4.0f, rmj_v3(1.0f, 1.0f, 1.0f), 1.0f, img_shad, 128U * 128U * 4U)));
            rmj_u64 green_px = 0ULL;
            for (rmj_usize i = 0U; i < 128U * 128U * 4U; i += 4U) {
                if ((int)img_shad[i + 1U] > (int)img_nosh[i + 1U] + 40) green_px++;
            }
            rmj_vk_get_last_rg_stats(vk, &rgst);
            printf("[INFO] Zero-readback GPU VFX indirect draw: green_px=%llu rg_passes=%u rg_barriers=%u sync2=%d\n",
                   (unsigned long long)green_px, rgst.executed_passes, rgst.barrier_count, (int)rgst.used_sync2);
            ASSERT_TRUE(green_px > 40ULL);
            ASSERT_TRUE(rgst.executed_passes >= 4U && rgst.barrier_count >= 3U);
            ASSERT_TRUE(rmj_result_is_ok(rmj_vk_wait_idle(vk)));
            rmj_vk_vfx_destroy(vsim);
        }
        if (vc) rmj_free_aligned(alloc, vc, vcsz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        if (vv) rmj_free_aligned(alloc, vv, vvsz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        if (vf) rmj_free_aligned(alloc, vf, vfsz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    }
#endif

    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_destroy_texture(vk, t_alb)));
    ASSERT_TRUE(rmj_vk_destroy_texture(vk, t_alb) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_destroy_texture(vk, t_nrm)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_destroy_texture(vk, t_mr)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_destroy_texture(vk, t_em)));

    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_destroy_mesh(vk, h_cube)));
    ASSERT_TRUE(rmj_vk_destroy_mesh(vk, h_cube) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_destroy_mesh(vk, h_ground)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_wait_idle(vk)));
    (void)rmj_vk_collect_retired(vk, rmj_vk_completed_timeline_value(vk));
    rmj_vk_get_mem_stats(vk, &ms);
    printf("[INFO] GPU VRAM post-free: blocks=%u suballocs=%u dedicated=%u live=%llu KiB\n",
           ms.block_count, ms.suballoc_count, ms.dedicated_count,
           (unsigned long long)(ms.live_bytes / 1024ULL));
    ASSERT_TRUE(ms.live_bytes < 20ULL * 1024ULL * 1024ULL); /* per-frame targets + 16 MiB CSM + defaults */
    ASSERT_TRUE(rmj_vk_validation_errors(vk) == 0ULL);

    rmj_free_aligned(alloc, img_shad, fb_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    rmj_free_aligned(alloc, img_nosh, fb_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    rmj_render_snapshot_destroy(&snap, alloc);
    rmj_vk_destroy(vk);
    return 0;
}
#endif

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_log_init()));
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));

    ASSERT_TRUE(test_snapshot_interpolation_culling_and_csm() == 0);
    printf("[PASS] immutable render snapshot, prev_world lerp, reverse-Z frustum cull & CSM texel snap\n");

    ASSERT_TRUE(test_render_graph_compiler() == 0);
    printf("[PASS] render graph topo-sort, multi-writer RAW/WAR/WAW, barriers, lifetimes & cycle rejection\n");

    ASSERT_TRUE(test_vulkan_backend_and_retirement() == 0);
    printf("[PASS] Vulkan backend capability query & growable timeline-safe GPU retirement\n");

#ifdef RMJ_SHADER_SPV_DIR
    ASSERT_TRUE(test_vulkan_offscreen_pbr_and_csm() == 0);
    printf("[PASS] Vulkan live GPU offscreen PBR + 4-cascade CSM shadow readback & timeline sync\n");
#endif

    rmj_u64 val_errs = rmj_memory_validation_errors();
    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    ASSERT_TRUE(val_errs == 0U && leaks == 0U);
    printf("All render tests passed!\n");
    return 0;
}
