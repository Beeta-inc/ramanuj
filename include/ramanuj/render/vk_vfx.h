#ifndef RAMANUJ_RENDER_VK_VFX_H
#define RAMANUJ_RENDER_VK_VFX_H

#include "../vfx/vfx.h"
#include "vulkan_backend.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Vulkan Compute VFX Simulation Backend (T2.5).
 *
 * Strictly zero Vulkan headers appear in this public header; all Vk* types live
 * inside src/render/vulkan/vk_vfx.c.
 *
 * Runs shaders/vfx_sim.comp directly on DEVICE_LOCAL SSBO memory with full
 * TRANSFER <-> COMPUTE <-> HOST synchronization barriers (zero SyncVal hazards).
 */

typedef struct rmj_vk_vfx_sim rmj_vk_vfx_sim;

typedef struct rmj_vk_vfx_desc {
    rmj_u32     struct_size;
    rmj_u32     version;
    const void* comp_spv;
    rmj_usize   comp_spv_size;
    rmj_u32     particle_cap; /* [1..1048576] */
} rmj_vk_vfx_desc;

/*
 * Creates a standalone Vulkan compute VFX simulation buffer & pipeline bound to vk.
 * Works with or without rmj_vk_pipeline_init() having been called.
 * Note: callers must externally synchronize calls sharing vk->graphics_queue.
 */
RMJ_API rmj_result rmj_vk_vfx_create(rmj_vk_backend* vk,
                                     const rmj_vk_vfx_desc* desc,
                                     rmj_vk_vfx_sim** out_sim);
RMJ_API void       rmj_vk_vfx_destroy(rmj_vk_vfx_sim* sim);

RMJ_API rmj_u32    rmj_vk_vfx_capacity(const rmj_vk_vfx_sim* sim);

/* Zeroes all particle slots and spawn/alive counters on GPU VRAM. */
RMJ_API rmj_result rmj_vk_vfx_reset(rmj_vk_vfx_sim* sim);

/*
 * Uploads SimUBO, resets atomic counters (spawn_remaining = spawn_budget, alive_count = 0),
 * dispatches vfx_sim.comp over ceil(capacity / 64) workgroups, and synchronizes completion.
 * If out_alive_count is non-NULL, returns the GPU-counted surviving/spawned particle count.
 */
RMJ_API rmj_result rmj_vk_vfx_step(rmj_vk_vfx_sim* sim,
                                   const rmj_vfx_sim_ubo* ubo,
                                   rmj_u32 spawn_budget,
                                   rmj_u32 frame_seed,
                                   rmj_u32* out_alive_count);

/*
 * Copies up to max_count particles from DEVICE_LOCAL VRAM into host memory for inspection,
 * CPU-side queries, or hybrid rendering. Also returns current GPU alive_count if non-NULL.
 */
RMJ_API rmj_result rmj_vk_vfx_readback_particles(rmj_vk_vfx_sim* sim,
                                                 rmj_vfx_particle* out_particles,
                                                 rmj_u32 max_count,
                                                 rmj_u32* out_alive_count);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_VK_VFX_H */
