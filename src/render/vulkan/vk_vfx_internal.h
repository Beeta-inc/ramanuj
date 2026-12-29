#ifndef RAMANUJ_VK_VFX_INTERNAL_H
#define RAMANUJ_VK_VFX_INTERNAL_H

#include "ramanuj/render/vk_vfx.h"
#include "vk_backend_internal.h"

/*
 * Internal VFX -> Renderer bridge for zero-readback vkCmdDrawIndirect inside
 * the main Render Graph pass (T3.3-A / ENG-020).
 */

typedef struct rmj_vk_vfx_gpu_buffers {
    VkBuffer     particle_buf;
    VkDeviceSize particle_bytes;
    VkBuffer     alive_idx_buf;
    VkDeviceSize alive_idx_bytes;
    VkBuffer     indirect_buf;
    VkBuffer     counter_buf;
    rmj_u32      verts_per_particle;
    rmj_u32      particle_cap;
} rmj_vk_vfx_gpu_buffers;

void rmj_vk_vfx_get_gpu_buffers(const rmj_vk_vfx_sim* sim, rmj_vk_vfx_gpu_buffers* out_bufs);

/* Records compute upload + counter/indirect reset + vfx_sim.comp dispatch into an external command buffer (no fence wait). */
rmj_result rmj_vk_vfx_record_step_cmd(
    rmj_vk_vfx_sim* sim,
    VkCommandBuffer cmd,
    const rmj_vfx_sim_ubo* ubo,
    rmj_u32 spawn_budget,
    rmj_u32 frame_seed
);

#endif /* RAMANUJ_VK_VFX_INTERNAL_H */
