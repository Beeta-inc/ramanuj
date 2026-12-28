#ifndef RAMANUJ_RENDER_VK_VFX_H
#define RAMANUJ_RENDER_VK_VFX_H

#include "../vfx/vfx.h"
#include "vulkan_backend.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Production Vulkan Compute VFX Simulation Backend (T2.5 Upgraded).
 *
 * Strictly zero Vulkan headers appear in this public header; all Vk* types live
 * inside src/render/vulkan/vk_vfx.c.
 *
 * Runs shaders/vfx_sim.comp on DEVICE_LOCAL VRAM SSBOs with:
 *  - ParticleBuffer (std430, 64B/particle, 16B aligned)
 *  - SpawnCounterBuffer (spawn_remaining, alive_count)
 *  - SimUBO (std140, 256B, full force-field/curve parity with CPU)
 *  - AliveIndexBuffer (GPU-compacted indices of surviving particles)
 *  - IndirectDrawBuffer (VkDrawIndirectCommand updated atomically on GPU)
 *  - Full TRANSFER <-> COMPUTE <-> HOST barriers (zero SyncVal hazards).
 */

typedef struct rmj_vk_vfx_sim rmj_vk_vfx_sim;

typedef struct rmj_vk_vfx_desc {
    rmj_u32     struct_size;
    rmj_u32     version;
    const void* comp_spv;
    rmj_usize   comp_spv_size;
    rmj_u32     particle_cap;       /* [1..1048576] */
    rmj_u32     verts_per_particle; /* 0 defaults to 6 (billboard quad) */
} rmj_vk_vfx_desc;

RMJ_API rmj_result rmj_vk_vfx_create(rmj_vk_backend* vk,
                                     const rmj_vk_vfx_desc* desc,
                                     rmj_vk_vfx_sim** out_sim);
RMJ_API void       rmj_vk_vfx_destroy(rmj_vk_vfx_sim* sim);
RMJ_API rmj_u32    rmj_vk_vfx_capacity(const rmj_vk_vfx_sim* sim);

/* Zeroes particle slots, counters, alive index list, and resets indirect draw command. */
RMJ_API rmj_result rmj_vk_vfx_reset(rmj_vk_vfx_sim* sim);

/*
 * Uploads 256B SimUBO, initializes counters & indirect draw command, dispatches vfx_sim.comp
 * (with optional GPU alive-index compaction for zero-readback instanced drawing), and waits.
 */
RMJ_API rmj_result rmj_vk_vfx_step(rmj_vk_vfx_sim* sim,
                                   const rmj_vfx_sim_ubo* ubo,
                                   rmj_u32 spawn_budget,
                                   rmj_u32 frame_seed,
                                   rmj_u32* out_alive_count);

RMJ_API rmj_result rmj_vk_vfx_readback_particles(rmj_vk_vfx_sim* sim,
                                                 rmj_vfx_particle* out_particles,
                                                 rmj_u32 max_count,
                                                 rmj_u32* out_alive_count);

RMJ_API rmj_result rmj_vk_vfx_readback_indirect(rmj_vk_vfx_sim* sim,
                                                rmj_vfx_draw_indirect_cmd* out_cmd,
                                                rmj_u32* out_alive_indices,
                                                rmj_u32 max_indices);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_VK_VFX_H */
