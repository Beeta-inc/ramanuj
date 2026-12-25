#include "ramanuj/core/log.h"
#include "ramanuj/render/render_graph.h"
#include "ramanuj/render/snapshot.h"
#include "ramanuj/render/vulkan_backend.h"

#include <math.h>
#include <stdio.h>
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
    rmj_vk_destroy(vk);
    ASSERT_TRUE(g_retired_hits == 601U); /* shutdown drains all 600 deferred items after idle */
    printf("[INFO] Vulkan probed: %s (Vulkan %u.%u, %llu MiB VRAM, tier=%d, timeline=%d, val=%d)\n",
           caps.device_name, caps.api_version_major, caps.api_version_minor,
           (unsigned long long)(caps.device_local_bytes / (1024ULL * 1024ULL)),
           (int)caps.recommended_tier, (int)caps.has_timeline_semaphores, (int)caps.validation_enabled);
    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_log_init()));
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));

    ASSERT_TRUE(test_snapshot_interpolation_culling_and_csm() == 0);
    printf("[PASS] immutable render snapshot, prev_world lerp, reverse-Z frustum cull & CSM texel snap\n");

    ASSERT_TRUE(test_render_graph_compiler() == 0);
    printf("[PASS] render graph topo-sort, multi-writer RAW/WAR/WAW, barriers, lifetimes & cycle rejection\n");

    ASSERT_TRUE(test_vulkan_backend_and_retirement() == 0);
    printf("[PASS] Vulkan backend capability query & growable timeline-safe GPU retirement\n");

    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    ASSERT_TRUE(leaks == 0U);
    printf("All render tests passed!\n");
    return 0;
}
