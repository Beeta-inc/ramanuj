#include "ramanuj/core/alloc.h"
#include "ramanuj/core/log.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/platform/sdl3_window.h"
#include "ramanuj/render/snapshot.h"
#include "ramanuj/render/vulkan_backend.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * TEST SUITE ONLY — Real SDL3 + Vulkan Swapchain integration smoke test (T3.3-A).
 * Verifies:
 *   1. SDL3 window creation & event polling with zero SDL/Vk types in public headers.
 *   2. rmj_vk_surface_provider extension merging + VkInstance/VkDevice ownership in Ramanuj.
 *   3. Native VkSwapchainKHR create -> render_and_present -> resize -> render_and_present.
 *   4. Single-owner teardown order (swapchain + VkSurfaceKHR -> vk -> SDL3 window) & 0 leaks.
 */

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

static bool load_spv(const char* name, rmj_u8** out_buf, rmj_usize* out_sz) {
    char path[512];
#ifdef RMJ_SHADER_SPV_DIR
    snprintf(path, sizeof(path), "%s/%s", RMJ_SHADER_SPV_DIR, name);
#else
    snprintf(path, sizeof(path), "shaders/%s", name);
#endif
    return rmj_result_is_ok(rmj_platform_read_file_all(
        path, 16U * 1024U * 1024U, out_buf, out_sz));
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_log_init()));
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));

    const char* disp = getenv("DISPLAY");
    const char* way = getenv("WAYLAND_DISPLAY");
    const char* sdl_drv = getenv("SDL_VIDEO_DRIVER");
    if ((!disp || !disp[0]) && (!way || !way[0]) && (!sdl_drv || !sdl_drv[0])) {
        printf("SKIP: sdl3_swapchain.unit (no DISPLAY/WAYLAND_DISPLAY present)\n");
        rmj_memory_shutdown();
        rmj_log_shutdown();
        return 0;
    }

    rmj_sdl3_window_desc wd = RMJ_DESC_INIT(rmj_sdl3_window_desc);
    wd.title = "Ramanuj SDL3 Swapchain Test";
    wd.width = 640U;
    wd.height = 360U;
    wd.resizable = true;
    wd.high_dpi = true;

    rmj_sdl3_window* win = NULL;
    rmj_result wr = rmj_sdl3_window_create(&wd, &win);
    if (!rmj_result_is_ok(wr)) {
        printf("SKIP: sdl3_swapchain.unit (SDL3 window init failed: %d)\n", (int)wr);
        ASSERT_TRUE(rmj_memory_check_leaks(true) == 0ULL);
        rmj_memory_shutdown();
        rmj_log_shutdown();
        return 0;
    }

    rmj_vk_surface_provider prov = rmj_sdl3_window_surface_provider(win);
    rmj_vk_desc vd = RMJ_DESC_INIT(rmj_vk_desc);
    vd.app_name = "RamanujSdl3Test";
    vd.enable_validation = true;
    vd.surface_provider = &prov;
    vd.enable_swapchain = true;

    rmj_vk_backend* vk = NULL;
    rmj_result vr = rmj_vk_create(&vd, &vk);
    if (!rmj_result_is_ok(vr)) {
        printf("SKIP: sdl3_swapchain.unit (Vulkan backend unavailable: %d)\n", (int)vr);
        rmj_sdl3_window_destroy(win);
        ASSERT_TRUE(rmj_memory_check_leaks(true) == 0ULL);
        rmj_memory_shutdown();
        rmj_log_shutdown();
        return 0;
    }

    rmj_vk_caps caps;
    rmj_vk_get_caps(vk, &caps);
    ASSERT_TRUE(caps.has_swapchain);

    rmj_u8 *vs = NULL, *fs = NULL, *ss = NULL;
    rmj_usize vsz = 0U, fsz = 0U, ssz = 0U;
    ASSERT_TRUE(load_spv("pbr.vert.spv", &vs, &vsz));
    ASSERT_TRUE(load_spv("pbr.frag.spv", &fs, &fsz));
    ASSERT_TRUE(load_spv("shadow.vert.spv", &ss, &ssz));

    rmj_vk_pipeline_desc pd = RMJ_DESC_INIT(rmj_vk_pipeline_desc);
    pd.vert_spv = vs; pd.vert_spv_size = vsz;
    pd.frag_spv = fs; pd.frag_spv_size = fsz;
    pd.shadow_vert_spv = ss; pd.shadow_vert_spv_size = ssz;
    pd.width = 640U;
    pd.height = 360U;
    pd.shadow_resolution = 512U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_pipeline_init(vk, &pd)));

    const rmj_allocator* a = rmj_memory_default_allocator();
    rmj_free_aligned(a, vs, vsz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    rmj_free_aligned(a, fs, fsz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    rmj_free_aligned(a, ss, ssz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);

    rmj_u32 dw = 640U, dh = 360U;
    rmj_sdl3_window_drawable_size(win, &dw, &dh);
    if (dw == 0U || dh == 0U) { dw = 640U; dh = 360U; }

    rmj_vk_swapchain_desc scd = RMJ_DESC_INIT(rmj_vk_swapchain_desc);
    scd.provider = &prov;
    scd.width = dw;
    scd.height = dh;
    scd.present_mode = RMJ_VK_PRESENT_MAILBOX;
    scd.srgb = false;

    rmj_vk_swapchain* sc = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_swapchain_create(vk, &scd, &sc)));
    rmj_u32 sc_imgs = rmj_vk_swapchain_image_count(sc);
    ASSERT_TRUE(sc_imgs >= 2U);

    /* Minimal triangle mesh */
    rmj_vertex verts[3];
    memset(verts, 0, sizeof(verts));
    verts[0].pos = rmj_v3(-1.0f, -0.5f, -3.0f); verts[0].normal = rmj_v3(0, 0, 1); verts[0].tangent = rmj_v4(1, 0, 0, 1); verts[0].color = rmj_v4(1, 1, 1, 1);
    verts[1].pos = rmj_v3( 1.0f, -0.5f, -3.0f); verts[1].normal = rmj_v3(0, 0, 1); verts[1].tangent = rmj_v4(1, 0, 0, 1); verts[1].color = rmj_v4(1, 1, 1, 1);
    verts[2].pos = rmj_v3( 0.0f,  1.0f, -3.0f); verts[2].normal = rmj_v3(0, 0, 1); verts[2].tangent = rmj_v4(1, 0, 0, 1); verts[2].color = rmj_v4(1, 1, 1, 1);
    rmj_u32 idxs[3] = { 0U, 1U, 2U };
    rmj_mesh_payload mp;
    memset(&mp, 0, sizeof(mp));
    mp.vertices = verts; mp.vertex_count = 3U;
    mp.indices = idxs;   mp.index_count = 3U;
    mp.bounds = (rmj_aabb){ rmj_v3(-1, -0.5f, -3), rmj_v3(1, 1, -3) };
    rmj_vk_mesh_h mesh = RMJ_VK_MESH_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_upload_mesh(vk, &mp, &mesh)));

    rmj_render_snapshot snap;
    ASSERT_TRUE(rmj_result_is_ok(rmj_render_snapshot_init(&snap, NULL, 16U, 4U)));
    rmj_render_snapshot_reset(&snap);
    snap.camera.position = rmj_v3(0.0f, 0.5f, 2.0f);
    snap.camera.rotation = rmj_quat_id();
    snap.camera.fov_y_rad = 1.04719755f;
    snap.camera.aspect = (rmj_f32)dw / (rmj_f32)dh;
    snap.camera.near_z = 0.1f;
    snap.camera.far_z = 0.0f;
    snap.camera.reverse_z = true;
    rmj_render_camera_build(&snap.camera);
    rmj_vec3 sun_dir = rmj_v3_norm(rmj_v3(0.55f, -0.78f, -0.30f));
    rmj_render_compute_csm(&snap.camera, sun_dir, 40.0f, 4U, 0.65f, snap.cascades);
    snap.cascade_count = 4U;

    snap.draws[0].world = rmj_mat4_id();
    snap.draws[0].normal_mat = rmj_mat4_id();
    snap.draws[0].casts_shadow = true;
    snap.draw_count = 1U;

    rmj_vk_material_ubo mat = {
        rmj_v4(0.9f, 0.4f, 0.2f, 1.0f), rmj_v4(0, 0, 0, 0),
        0.1f, 0.5f, 1.0f, 1.0f
    };
    rmj_vk_material_textures tex = {
        RMJ_VK_TEX_H_INVALID, RMJ_VK_TEX_H_INVALID, RMJ_VK_TEX_H_INVALID, RMJ_VK_TEX_H_INVALID
    };

    for (rmj_u32 f = 0U; f < 5U; ++f) {
        rmj_sdl3_frame_events ev;
        ASSERT_TRUE(rmj_result_is_ok(rmj_sdl3_window_poll_events(win, &ev)));
        bool needs_recreate = false;
        ASSERT_TRUE(rmj_result_is_ok(rmj_vk_swapchain_render_and_present(
            sc, &snap, &mesh, &mat, &tex, 1U,
            sun_dir, 3.5f, rmj_v3(1.0f, 0.96f, 0.90f), 1.0f, &needs_recreate)));
        if (needs_recreate) {
            rmj_sdl3_window_drawable_size(win, &dw, &dh);
            if (dw > 0U && dh > 0U) {
                ASSERT_TRUE(rmj_result_is_ok(rmj_vk_swapchain_resize(sc, dw, dh)));
            }
        }
    }

    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_swapchain_resize(sc, 800U, 450U)));
    for (rmj_u32 f = 0U; f < 3U; ++f) {
        rmj_sdl3_frame_events ev;
        ASSERT_TRUE(rmj_result_is_ok(rmj_sdl3_window_poll_events(win, &ev)));
        bool needs_recreate = false;
        ASSERT_TRUE(rmj_result_is_ok(rmj_vk_swapchain_render_and_present(
            sc, &snap, &mesh, &mat, &tex, 1U,
            sun_dir, 3.5f, rmj_v3(1.0f, 0.96f, 0.90f), 1.0f, &needs_recreate)));
    }

    rmj_u32 final_w = 0U, final_h = 0U;
    rmj_vk_swapchain_extent(sc, &final_w, &final_h);
    ASSERT_TRUE(rmj_vk_validation_errors(vk) == 0ULL);

    rmj_render_snapshot_destroy(&snap, NULL);
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_destroy_mesh(vk, mesh)));
    rmj_vk_swapchain_destroy(sc); /* Single-owner destroys VkSurfaceKHR via SDL3 */
    rmj_vk_destroy(vk);
    rmj_sdl3_window_destroy(win);
    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0ULL);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    printf("PASS: sdl3_swapchain.unit (imgs=%u, extent=%ux%u, frames=8, 0 val errors, 0 leaks)\n",
           sc_imgs, final_w, final_h);
    return 0;
}
