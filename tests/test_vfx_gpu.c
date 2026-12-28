/* TEST SUITE ONLY — live Vulkan compute VFX test & benchmark with SyncVal enabled. */
#include "ramanuj/core/alloc.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/render/vk_vfx.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

#ifndef RMJ_SHADER_SPV_DIR
#define RMJ_SHADER_SPV_DIR ""
#endif

static int test_gpu_compute_vfx(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));
    const rmj_allocator* alloc = rmj_memory_default_allocator();
    rmj_u8* spv = NULL;
    rmj_usize spv_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(
        rmj_platform_read_file_all(RMJ_SHADER_SPV_DIR "/vfx_sim.comp.spv", 4U * 1024U * 1024U, &spv, &spv_sz)));

    rmj_vk_desc vd = RMJ_DESC_INIT(rmj_vk_desc);
    vd.app_name = "RamanujGpuVfxTest";
    vd.enable_validation = true;
    rmj_vk_backend* vk = NULL;
    rmj_result r = rmj_vk_create(&vd, &vk);
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(alloc, spv, spv_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        rmj_memory_shutdown();
        if (r == RMJ_ERR_NOT_FOUND) {
            printf("[SKIP] No Vulkan ICD/GPU present for GPU compute VFX test\n");
            return 0;
        }
        return 1;
    }

    rmj_vk_caps caps;
    rmj_vk_get_caps(vk, &caps);

    const rmj_u32 CAP = 4096U;
    rmj_vk_vfx_desc vfd = RMJ_DESC_INIT(rmj_vk_vfx_desc);
    vfd.comp_spv = spv;
    vfd.comp_spv_size = spv_sz;
    vfd.particle_cap = CAP;
    vfd.verts_per_particle = 6U;
    rmj_vk_vfx_sim* sim = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_vfx_create(vk, &vfd, &sim)));

    rmj_vfx_emitter_desc em;
    memset(&em, 0, sizeof(em));
    em.max_particles = CAP;
    em.shape = RMJ_VFX_SHAPE_CONE;
    em.shell_only = true;
    em.shape_extents = rmj_v3(0.0f, -1.0f, 0.0f);
    em.cone_angle_rad = 0.25f;
    em.base_velocity = rmj_v3(0.0f, -10.0f, 0.0f);
    em.life_min = em.life_max = 1.0f;
    em.size_start = 1.0f;
    em.use_size_mid = true;
    em.size_mid = 4.0f;
    em.size_end = 2.0f;
    em.spin_rad_s = 2.0f;
    em.color_start = rmj_v4(1.0f, 0.0f, 0.0f, 1.0f);
    em.color_mid   = rmj_v4(0.0f, 1.0f, 0.0f, 0.5f);
    em.color_end   = rmj_v4(0.0f, 0.0f, 1.0f, 0.0f);
    em.gravity = rmj_v3(0.0f, -9.8f, 0.0f);
    em.vortex_enabled = true;
    em.vortex_axis = rmj_v3(0.0f, 1.0f, 0.0f);
    em.vortex_strength = 4.0f;
    em.noise_amp = 1.5f;
    em.noise_freq = 1.0f;
    em.noise_octaves = 3U;
    em.ground_plane_enabled = true;
    em.ground_plane_y = 0.0f;
    em.bounce_restitution = 0.5f;

    rmj_vfx_sim_ubo ubo;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_build_sim_ubo(&em, rmj_v3(0.0f, 0.5f, 0.0f), 0.0f, &ubo)));

    /* Spawn exactly 1000 particles and verify GPU VkDrawIndirectCommand + AliveIndexBuffer compaction! */
    rmj_u32 alive = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_vfx_step(sim, &ubo, 1000U, 1U, &alive)));
    ASSERT_TRUE(alive == 1000U);

    rmj_vfx_draw_indirect_cmd ind_cmd = { 0 };
    rmj_u32* alive_idx = (rmj_u32*)rmj_alloc_aligned(
        alloc, sizeof(rmj_u32) * CAP, _Alignof(rmj_u32), RMJ_ALLOC_SCRATCH, RMJ_MEM_VFX);
    rmj_vfx_particle* host_pts = (rmj_vfx_particle*)rmj_alloc_aligned(
        alloc, sizeof(rmj_vfx_particle) * CAP, _Alignof(rmj_vfx_particle), RMJ_ALLOC_SCRATCH, RMJ_MEM_VFX);
    rmj_u8* seen = (rmj_u8*)rmj_alloc_aligned(alloc, CAP, 16U, RMJ_ALLOC_SCRATCH, RMJ_MEM_VFX);
    ASSERT_TRUE(alive_idx && host_pts && seen);
    memset(seen, 0, CAP);

    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_vfx_readback_indirect(sim, &ind_cmd, alive_idx, 1000U)));
    ASSERT_TRUE(ind_cmd.vertex_count == 6U && ind_cmd.instance_count == 1000U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_vfx_readback_particles(sim, host_pts, CAP, NULL)));
    for (rmj_u32 k = 0U; k < 1000U; ++k) {
        rmj_u32 idx = alive_idx[k];
        ASSERT_TRUE(idx < CAP && !seen[idx] && host_pts[idx].vel_life.w > 0.0f);
        seen[idx] = 1U;
    }

    /* Spawn rest -> 4096, step 0.5s -> check bounce, color_mid, size_mid=4.0 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_vfx_step(sim, &ubo, 5000U, 2U, &alive)));
    ASSERT_TRUE(alive == CAP);
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_build_sim_ubo(&em, rmj_v3(0.0f, 0.5f, 0.0f), 0.25f, &ubo)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_vfx_step(sim, &ubo, 0U, 3U, &alive)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_vfx_step(sim, &ubo, 0U, 4U, &alive)));
    ASSERT_TRUE(alive == CAP);
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_vfx_readback_particles(sim, host_pts, CAP, NULL)));
    for (rmj_u32 i = 0U; i < CAP; ++i) {
        ASSERT_TRUE(host_pts[i].pos_age.y >= -1e-4f);
        ASSERT_TRUE(fabsf(host_pts[i].color.y - 1.0f) < 1e-3f);
        ASSERT_TRUE(fabsf(host_pts[i].size_rot_seed.x - 4.0f) < 1e-3f);
    }

    rmj_free_aligned(alloc, seen, CAP, RMJ_ALLOC_SCRATCH, RMJ_MEM_VFX);
    rmj_free_aligned(alloc, host_pts, sizeof(rmj_vfx_particle) * CAP, RMJ_ALLOC_SCRATCH, RMJ_MEM_VFX);
    rmj_free_aligned(alloc, alive_idx, sizeof(rmj_u32) * CAP, RMJ_ALLOC_SCRATCH, RMJ_MEM_VFX);

    /* Expire + indirect instance_count == 0 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_build_sim_ubo(&em, rmj_v3(0.0f, 0.5f, 0.0f), 0.6f, &ubo)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_vfx_step(sim, &ubo, 0U, 5U, &alive)));
    ASSERT_TRUE(alive == 0U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_vfx_readback_indirect(sim, &ind_cmd, NULL, 0U)));
    ASSERT_TRUE(ind_cmd.instance_count == 0U);

    /* Reset test */
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_vfx_reset(sim)));

    /* 65536 GPU compute benchmark (force fields + curl 3-octave + compaction + indirect draw cmd) */
    const rmj_u32 BIG_CAP = 65536U;
    rmj_vk_vfx_sim* big = NULL;
    vfd.particle_cap = BIG_CAP;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_vfx_create(vk, &vfd, &big)));
    em.life_min = em.life_max = 10.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_build_sim_ubo(&em, rmj_v3(0.0f, 5.0f, 0.0f), 0.016f, &ubo)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_vfx_step(big, &ubo, BIG_CAP, 10U, &alive)));
    ASSERT_TRUE(alive == BIG_CAP);

    const rmj_u32 ITERS = 20U;
    rmj_u64 t0 = rmj_platform_time_ns();
    for (rmj_u32 it = 0U; it < ITERS; ++it) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_vk_vfx_step(big, &ubo, 0U, 20U + it, &alive)));
    }
    rmj_u64 t1 = rmj_platform_time_ns();
    double ms_per_step = (double)(t1 - t0) / (1e6 * (double)ITERS);
    ASSERT_TRUE(alive == BIG_CAP);

    rmj_vk_vfx_destroy(big);
    rmj_vk_vfx_destroy(sim);
    rmj_u64 val_errs = rmj_vk_validation_errors(vk);
    rmj_vk_destroy(vk);
    rmj_free_aligned(alloc, spv, spv_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);

    ASSERT_TRUE(val_errs == 0ULL);
    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0ULL);
    rmj_memory_shutdown();
    printf("PASS: test_vfx_gpu (%s | indirect+alive-compact+curl3+vortex | 65536 compute=%.3f ms/step | 0 val errors | 0 leaks)\n",
           caps.device_name, ms_per_step);
    return 0;
}

int main(void) { return test_gpu_compute_vfx(); }
