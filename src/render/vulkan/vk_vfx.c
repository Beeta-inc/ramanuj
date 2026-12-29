#include "ramanuj/render/vk_vfx.h"
#include "vk_backend_internal.h"
#include "ramanuj/core/log.h"

#include <stdint.h>
#include <string.h>

_Static_assert(sizeof(rmj_vfx_particle) == 64U, "rmj_vfx_particle must be 64B (std430)");
_Static_assert(sizeof(rmj_vfx_sim_ubo) == 256U, "rmj_vfx_sim_ubo must be 256B (std140)");
_Static_assert(sizeof(rmj_vfx_gpu_pc) == 16U, "rmj_vfx_gpu_pc must be 16B");
_Static_assert(sizeof(rmj_vfx_draw_indirect_cmd) == sizeof(VkDrawIndirectCommand),
               "rmj_vfx_draw_indirect_cmd must match VkDrawIndirectCommand");

typedef struct vfx_gpu_counters {
    rmj_u32 spawn_remaining;
    rmj_u32 alive_count;
} vfx_gpu_counters;

_Static_assert(sizeof(vfx_gpu_counters) == 8U, "vfx_gpu_counters must be 8B");

struct rmj_vk_vfx_sim {
    rmj_vk_backend*       vk;
    rmj_u32               particle_cap;
    rmj_u32               verts_per_particle;
    VkDeviceSize          particle_bytes;
    VkDeviceSize          alive_idx_bytes;

    VkCommandPool         cmd_pool;
    VkCommandBuffer       cmd_buf;
    VkFence               fence;

    VkDescriptorSetLayout set_layout;
    VkPipelineLayout      pipe_layout;
    VkPipeline            pipeline;
    VkDescriptorPool      desc_pool;
    VkDescriptorSet       desc_set;

    VkBuffer              particle_buf;
    rmj_vk_mem_alloc      particle_mem;

    VkBuffer              counter_buf;
    rmj_vk_mem_alloc      counter_mem;

    VkBuffer              ubo_buf;
    rmj_vk_mem_alloc      ubo_mem;

    VkBuffer              alive_idx_buf;
    rmj_vk_mem_alloc      alive_idx_mem;

    VkBuffer              indirect_buf;
    rmj_vk_mem_alloc      indirect_mem;

    VkBuffer              counter_rb_buf;
    rmj_vk_mem_alloc      counter_rb_mem;

    VkBuffer              indirect_rb_buf;
    rmj_vk_mem_alloc      indirect_rb_mem;

    VkBuffer              particle_rb_buf;
    rmj_vk_mem_alloc      particle_rb_mem;
    VkDeviceSize          particle_rb_bytes;

    VkBuffer              alive_idx_rb_buf;
    rmj_vk_mem_alloc      alive_idx_rb_mem;
    VkDeviceSize          alive_idx_rb_bytes;
};

static rmj_result vfx_create_buf(rmj_vk_backend* vk, VkDeviceSize size, VkBufferUsageFlags usage,
                                 VkMemoryPropertyFlags mem_flags, VkBuffer* out_buf,
                                 rmj_vk_mem_alloc* out_mem) {
    *out_buf = VK_NULL_HANDLE;
    memset(out_mem, 0, sizeof(*out_mem));

    VkBufferCreateInfo bci;
    memset(&bci, 0, sizeof(bci));
    bci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    bci.size = size;
    bci.usage = usage;
    bci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;

    if (vkCreateBuffer(vk->device, &bci, NULL, out_buf) != VK_SUCCESS) return RMJ_ERR_INTERNAL;
    VkMemoryRequirements req;
    vkGetBufferMemoryRequirements(vk->device, *out_buf, &req);
    rmj_vk_mem_tag tag = ((mem_flags & VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT) != 0U)
        ? RMJ_VK_MEM_TAG_STAGING : RMJ_VK_MEM_TAG_VFX;
    rmj_result r = rmj_vk_vram_alloc_tagged(vk, &req, mem_flags, RMJ_VK_MEM_CLASS_BUFFER, tag, false, false, out_mem);
    if (!rmj_result_is_ok(r)) {
        vkDestroyBuffer(vk->device, *out_buf, NULL);
        *out_buf = VK_NULL_HANDLE;
        return r;
    }
    if (vkBindBufferMemory(vk->device, *out_buf, out_mem->memory, out_mem->offset) != VK_SUCCESS) {
        rmj_vk_vram_free(vk, out_mem);
        vkDestroyBuffer(vk->device, *out_buf, NULL);
        *out_buf = VK_NULL_HANDLE;
        return RMJ_ERR_INTERNAL;
    }
    return RMJ_OK;
}

static void vfx_destroy_buf(rmj_vk_backend* vk, VkBuffer* buf, rmj_vk_mem_alloc* mem) {
    if (*buf != VK_NULL_HANDLE) {
        vkDestroyBuffer(vk->device, *buf, NULL);
        *buf = VK_NULL_HANDLE;
    }
    rmj_vk_vram_free(vk, mem);
}

static void vfx_buf_barrier(VkCommandBuffer cmd, VkBuffer buf, VkDeviceSize size,
                            VkAccessFlags src_access, VkAccessFlags dst_access,
                            VkPipelineStageFlags src_stage, VkPipelineStageFlags dst_stage) {
    VkBufferMemoryBarrier b;
    memset(&b, 0, sizeof(b));
    b.sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
    b.srcAccessMask = src_access;
    b.dstAccessMask = dst_access;
    b.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.buffer = buf;
    b.size = size;
    vkCmdPipelineBarrier(cmd, src_stage, dst_stage, 0U, 0U, NULL, 1U, &b, 0U, NULL);
}

static rmj_result vfx_submit_and_wait(rmj_vk_vfx_sim* sim) {
    rmj_vk_backend* vk = sim->vk;
    if (vkResetFences(vk->device, 1U, &sim->fence) != VK_SUCCESS) return RMJ_ERR_INTERNAL;
    VkSubmitInfo si;
    memset(&si, 0, sizeof(si));
    si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    si.commandBufferCount = 1U;
    si.pCommandBuffers = &sim->cmd_buf;
    if (vkQueueSubmit(vk->graphics_queue, 1U, &si, sim->fence) != VK_SUCCESS) {
        RMJ_LOGE("vk_vfx", "vkQueueSubmit failed for VFX compute");
        return RMJ_ERR_INTERNAL;
    }
    return (vkWaitForFences(vk->device, 1U, &sim->fence, VK_TRUE, UINT64_MAX) == VK_SUCCESS)
        ? RMJ_OK : RMJ_ERR_INTERNAL;
}

void rmj_vk_vfx_destroy(rmj_vk_vfx_sim* sim) {
    if (!sim || !sim->vk) return;
    rmj_vk_backend* vk = sim->vk;
    if (vk->device != VK_NULL_HANDLE) {
        (void)vkDeviceWaitIdle(vk->device);
        vfx_destroy_buf(vk, &sim->alive_idx_rb_buf, &sim->alive_idx_rb_mem);
        vfx_destroy_buf(vk, &sim->particle_rb_buf, &sim->particle_rb_mem);
        vfx_destroy_buf(vk, &sim->indirect_rb_buf, &sim->indirect_rb_mem);
        vfx_destroy_buf(vk, &sim->counter_rb_buf, &sim->counter_rb_mem);
        vfx_destroy_buf(vk, &sim->indirect_buf, &sim->indirect_mem);
        vfx_destroy_buf(vk, &sim->alive_idx_buf, &sim->alive_idx_mem);
        vfx_destroy_buf(vk, &sim->ubo_buf, &sim->ubo_mem);
        vfx_destroy_buf(vk, &sim->counter_buf, &sim->counter_mem);
        vfx_destroy_buf(vk, &sim->particle_buf, &sim->particle_mem);
        if (sim->desc_pool != VK_NULL_HANDLE) vkDestroyDescriptorPool(vk->device, sim->desc_pool, NULL);
        if (sim->pipeline != VK_NULL_HANDLE) vkDestroyPipeline(vk->device, sim->pipeline, NULL);
        if (sim->pipe_layout != VK_NULL_HANDLE) vkDestroyPipelineLayout(vk->device, sim->pipe_layout, NULL);
        if (sim->set_layout != VK_NULL_HANDLE) vkDestroyDescriptorSetLayout(vk->device, sim->set_layout, NULL);
        if (sim->fence != VK_NULL_HANDLE) vkDestroyFence(vk->device, sim->fence, NULL);
        if (sim->cmd_pool != VK_NULL_HANDLE) vkDestroyCommandPool(vk->device, sim->cmd_pool, NULL);
    }
    rmj_free_aligned(vk->alloc, sim, sizeof(*sim), RMJ_ALLOC_PERSISTENT, RMJ_MEM_VFX);
}

rmj_result rmj_vk_vfx_create(rmj_vk_backend* vk, const rmj_vk_vfx_desc* desc, rmj_vk_vfx_sim** out_sim) {
    if (!vk || !desc || !out_sim || desc->struct_size < sizeof(rmj_vk_vfx_desc) ||
        !desc->comp_spv || desc->comp_spv_size == 0U || (desc->comp_spv_size % 4U) != 0U ||
        ((uintptr_t)desc->comp_spv % _Alignof(uint32_t)) != 0U ||
        desc->particle_cap == 0U || desc->particle_cap > 1048576U) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_sim = NULL;
    if (vk->device == VK_NULL_HANDLE || vk->graphics_queue == VK_NULL_HANDLE) {
        return RMJ_ERR_INVALID_STATE;
    }
    if (vk->caps.max_push_constant_size < sizeof(rmj_vfx_gpu_pc)) {
        return RMJ_ERR_CAPABILITY_MISSING;
    }

    rmj_usize pb_sz = 0U, ib_sz = 0U;
    if (!rmj_mul_size_checked((rmj_usize)desc->particle_cap, sizeof(rmj_vfx_particle), &pb_sz) ||
        !rmj_mul_size_checked((rmj_usize)desc->particle_cap, sizeof(rmj_u32), &ib_sz)) {
        return RMJ_ERR_CAPACITY;
    }

    rmj_vk_vfx_sim* sim = (rmj_vk_vfx_sim*)rmj_alloc_aligned(
        vk->alloc, sizeof(*sim), _Alignof(rmj_vk_vfx_sim), RMJ_ALLOC_PERSISTENT, RMJ_MEM_VFX);
    if (!sim) return RMJ_ERR_OUT_OF_MEMORY;
    memset(sim, 0, sizeof(*sim));
    sim->vk = vk;
    sim->particle_cap = desc->particle_cap;
    sim->verts_per_particle = desc->verts_per_particle ? desc->verts_per_particle : 6U;
    sim->particle_bytes = (VkDeviceSize)pb_sz;
    sim->alive_idx_bytes = (VkDeviceSize)ib_sz;

    VkCommandPoolCreateInfo cpci = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO,
        .flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT,
        .queueFamilyIndex = vk->graphics_family
    };
    if (vkCreateCommandPool(vk->device, &cpci, NULL, &sim->cmd_pool) != VK_SUCCESS) {
        rmj_vk_vfx_destroy(sim);
        return RMJ_ERR_INTERNAL;
    }
    VkCommandBufferAllocateInfo cbai = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO,
        .commandPool = sim->cmd_pool,
        .level = VK_COMMAND_BUFFER_LEVEL_PRIMARY,
        .commandBufferCount = 1U
    };
    if (vkAllocateCommandBuffers(vk->device, &cbai, &sim->cmd_buf) != VK_SUCCESS) {
        rmj_vk_vfx_destroy(sim);
        return RMJ_ERR_INTERNAL;
    }
    VkFenceCreateInfo fci = {
        .sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO,
        .flags = VK_FENCE_CREATE_SIGNALED_BIT
    };
    if (vkCreateFence(vk->device, &fci, NULL, &sim->fence) != VK_SUCCESS) {
        rmj_vk_vfx_destroy(sim);
        return RMJ_ERR_INTERNAL;
    }

    /* Bindings: 0=ParticleSSBO, 1=CounterSSBO, 2=SimUBO, 3=AliveIndexSSBO, 4=IndirectDrawSSBO */
    VkDescriptorSetLayoutBinding bindings[5];
    memset(bindings, 0, sizeof(bindings));
    for (uint32_t i = 0U; i < 5U; ++i) {
        bindings[i].binding = i;
        bindings[i].descriptorType = (i == 2U) ? VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        bindings[i].descriptorCount = 1U;
        bindings[i].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    }
    VkDescriptorSetLayoutCreateInfo dslci = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
        .bindingCount = 5U,
        .pBindings = bindings
    };
    if (vkCreateDescriptorSetLayout(vk->device, &dslci, NULL, &sim->set_layout) != VK_SUCCESS) {
        rmj_vk_vfx_destroy(sim);
        return RMJ_ERR_INTERNAL;
    }

    VkPushConstantRange pcr = { VK_SHADER_STAGE_COMPUTE_BIT, 0U, (uint32_t)sizeof(rmj_vfx_gpu_pc) };
    VkPipelineLayoutCreateInfo plci = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
        .setLayoutCount = 1U,
        .pSetLayouts = &sim->set_layout,
        .pushConstantRangeCount = 1U,
        .pPushConstantRanges = &pcr
    };
    if (vkCreatePipelineLayout(vk->device, &plci, NULL, &sim->pipe_layout) != VK_SUCCESS) {
        rmj_vk_vfx_destroy(sim);
        return RMJ_ERR_INTERNAL;
    }

    VkShaderModuleCreateInfo smci = {
        .sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO,
        .codeSize = desc->comp_spv_size,
        .pCode = (const uint32_t*)desc->comp_spv
    };
    VkShaderModule sm = VK_NULL_HANDLE;
    if (vkCreateShaderModule(vk->device, &smci, NULL, &sm) != VK_SUCCESS) {
        rmj_vk_vfx_destroy(sim);
        return RMJ_ERR_CORRUPT_DATA;
    }
    VkComputePipelineCreateInfo cp_info = {
        .sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO,
        .stage = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
            .stage = VK_SHADER_STAGE_COMPUTE_BIT,
            .module = sm,
            .pName = "main"
        },
        .layout = sim->pipe_layout
    };
    VkResult pvr = vkCreateComputePipelines(vk->device, VK_NULL_HANDLE, 1U, &cp_info, NULL, &sim->pipeline);
    vkDestroyShaderModule(vk->device, sm, NULL);
    if (pvr != VK_SUCCESS) {
        RMJ_LOGE("vk_vfx", "vkCreateComputePipelines failed (VkResult=%d)", (int)pvr);
        rmj_vk_vfx_destroy(sim);
        return RMJ_ERR_INTERNAL;
    }

    VkBufferUsageFlags ssbo_usage =
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT;
    rmj_result r = vfx_create_buf(vk, sim->particle_bytes, ssbo_usage, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
                                  &sim->particle_buf, &sim->particle_mem);
    if (!rmj_result_is_ok(r)) { rmj_vk_vfx_destroy(sim); return r; }
    r = vfx_create_buf(vk, sizeof(vfx_gpu_counters), ssbo_usage, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
                       &sim->counter_buf, &sim->counter_mem);
    if (!rmj_result_is_ok(r)) { rmj_vk_vfx_destroy(sim); return r; }
    r = vfx_create_buf(vk, sim->alive_idx_bytes, ssbo_usage, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
                       &sim->alive_idx_buf, &sim->alive_idx_mem);
    if (!rmj_result_is_ok(r)) { rmj_vk_vfx_destroy(sim); return r; }
    r = vfx_create_buf(vk, sizeof(rmj_vfx_draw_indirect_cmd),
                       ssbo_usage | VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT,
                       VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
                       &sim->indirect_buf, &sim->indirect_mem);
    if (!rmj_result_is_ok(r)) { rmj_vk_vfx_destroy(sim); return r; }
    r = vfx_create_buf(vk, sizeof(rmj_vfx_sim_ubo), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
                       VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                       &sim->ubo_buf, &sim->ubo_mem);
    if (!rmj_result_is_ok(r)) { rmj_vk_vfx_destroy(sim); return r; }
    r = vfx_create_buf(vk, sizeof(vfx_gpu_counters), VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                       VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                       &sim->counter_rb_buf, &sim->counter_rb_mem);
    if (!rmj_result_is_ok(r)) { rmj_vk_vfx_destroy(sim); return r; }
    r = vfx_create_buf(vk, sizeof(rmj_vfx_draw_indirect_cmd), VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                       VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                       &sim->indirect_rb_buf, &sim->indirect_rb_mem);
    if (!rmj_result_is_ok(r)) { rmj_vk_vfx_destroy(sim); return r; }
    if (!sim->ubo_mem.mapped || !sim->counter_rb_mem.mapped || !sim->indirect_rb_mem.mapped) {
        rmj_vk_vfx_destroy(sim);
        return RMJ_ERR_INTERNAL;
    }

    VkDescriptorPoolSize sizes[2] = {
        { VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 4U },
        { VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1U }
    };
    VkDescriptorPoolCreateInfo dpci = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
        .maxSets = 1U,
        .poolSizeCount = 2U,
        .pPoolSizes = sizes
    };
    if (vkCreateDescriptorPool(vk->device, &dpci, NULL, &sim->desc_pool) != VK_SUCCESS) {
        rmj_vk_vfx_destroy(sim);
        return RMJ_ERR_INTERNAL;
    }
    VkDescriptorSetAllocateInfo dsai = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
        .descriptorPool = sim->desc_pool,
        .descriptorSetCount = 1U,
        .pSetLayouts = &sim->set_layout
    };
    if (vkAllocateDescriptorSets(vk->device, &dsai, &sim->desc_set) != VK_SUCCESS) {
        rmj_vk_vfx_destroy(sim);
        return RMJ_ERR_INTERNAL;
    }

    VkDescriptorBufferInfo bi[5] = {
        { sim->particle_buf,  0U, sim->particle_bytes },
        { sim->counter_buf,   0U, sizeof(vfx_gpu_counters) },
        { sim->ubo_buf,       0U, sizeof(rmj_vfx_sim_ubo) },
        { sim->alive_idx_buf, 0U, sim->alive_idx_bytes },
        { sim->indirect_buf,  0U, sizeof(rmj_vfx_draw_indirect_cmd) }
    };
    VkWriteDescriptorSet writes[5];
    memset(writes, 0, sizeof(writes));
    for (uint32_t i = 0U; i < 5U; ++i) {
        writes[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[i].dstSet = sim->desc_set;
        writes[i].dstBinding = i;
        writes[i].descriptorCount = 1U;
        writes[i].descriptorType = (i == 2U) ? VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        writes[i].pBufferInfo = &bi[i];
    }
    vkUpdateDescriptorSets(vk->device, 5U, writes, 0U, NULL);

    r = rmj_vk_vfx_reset(sim);
    if (!rmj_result_is_ok(r)) { rmj_vk_vfx_destroy(sim); return r; }
    *out_sim = sim;
    return RMJ_OK;
}

rmj_u32 rmj_vk_vfx_capacity(const rmj_vk_vfx_sim* sim) {
    return sim ? sim->particle_cap : 0U;
}

rmj_result rmj_vk_vfx_reset(rmj_vk_vfx_sim* sim) {
    if (!sim) return RMJ_ERR_INVALID_ARG;
    if (vkResetCommandBuffer(sim->cmd_buf, 0U) != VK_SUCCESS) return RMJ_ERR_INTERNAL;
    VkCommandBufferBeginInfo cbbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    if (vkBeginCommandBuffer(sim->cmd_buf, &cbbi) != VK_SUCCESS) return RMJ_ERR_INTERNAL;

    vkCmdFillBuffer(sim->cmd_buf, sim->particle_buf, 0U, sim->particle_bytes, 0U);
    vkCmdFillBuffer(sim->cmd_buf, sim->counter_buf, 0U, sizeof(vfx_gpu_counters), 0U);
    vkCmdFillBuffer(sim->cmd_buf, sim->alive_idx_buf, 0U, sim->alive_idx_bytes, 0U);
    rmj_vfx_draw_indirect_cmd zero_cmd = { sim->verts_per_particle, 0U, 0U, 0U };
    vkCmdUpdateBuffer(sim->cmd_buf, sim->indirect_buf, 0U, sizeof(zero_cmd), &zero_cmd);

    VkBufferMemoryBarrier b[4];
    memset(b, 0, sizeof(b));
    VkBuffer bufs[4] = { sim->particle_buf, sim->counter_buf, sim->alive_idx_buf, sim->indirect_buf };
    VkDeviceSize szs[4] = { sim->particle_bytes, sizeof(vfx_gpu_counters), sim->alive_idx_bytes, sizeof(zero_cmd) };
    for (int i = 0; i < 4; ++i) {
        b[i].sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
        b[i].srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        b[i].dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT;
        b[i].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b[i].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b[i].buffer = bufs[i];
        b[i].size = szs[i];
    }
    vkCmdPipelineBarrier(sim->cmd_buf,
                         VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                         0U, 0U, NULL, 4U, b, 0U, NULL);
    if (vkEndCommandBuffer(sim->cmd_buf) != VK_SUCCESS) return RMJ_ERR_INTERNAL;
    return vfx_submit_and_wait(sim);
}

rmj_result rmj_vk_vfx_step(rmj_vk_vfx_sim* sim, const rmj_vfx_sim_ubo* ubo,
                           rmj_u32 spawn_budget, rmj_u32 frame_seed, rmj_u32* out_alive_count) {
    if (!sim || !ubo) return RMJ_ERR_INVALID_ARG;
    if (spawn_budget > sim->particle_cap) spawn_budget = sim->particle_cap;
    memcpy(sim->ubo_mem.mapped, ubo, sizeof(*ubo));

    if (vkResetCommandBuffer(sim->cmd_buf, 0U) != VK_SUCCESS) return RMJ_ERR_INTERNAL;
    VkCommandBufferBeginInfo cbbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    if (vkBeginCommandBuffer(sim->cmd_buf, &cbbi) != VK_SUCCESS) return RMJ_ERR_INTERNAL;

    vfx_gpu_counters init_c = { spawn_budget, 0U };
    rmj_vfx_draw_indirect_cmd init_cmd = { sim->verts_per_particle, 0U, 0U, 0U };
    vkCmdUpdateBuffer(sim->cmd_buf, sim->counter_buf, 0U, sizeof(init_c), &init_c);
    vkCmdUpdateBuffer(sim->cmd_buf, sim->indirect_buf, 0U, sizeof(init_cmd), &init_cmd);

    VkBufferMemoryBarrier pre[2];
    memset(pre, 0, sizeof(pre));
    pre[0].sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
    pre[0].srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    pre[0].dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT;
    pre[0].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    pre[0].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    pre[0].buffer = sim->counter_buf;
    pre[0].size = sizeof(init_c);
    pre[1] = pre[0];
    pre[1].buffer = sim->indirect_buf;
    pre[1].size = sizeof(init_cmd);
    vkCmdPipelineBarrier(sim->cmd_buf,
                         VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                         0U, 0U, NULL, 2U, pre, 0U, NULL);

    vkCmdBindPipeline(sim->cmd_buf, VK_PIPELINE_BIND_POINT_COMPUTE, sim->pipeline);
    vkCmdBindDescriptorSets(sim->cmd_buf, VK_PIPELINE_BIND_POINT_COMPUTE, sim->pipe_layout,
                            0U, 1U, &sim->desc_set, 0U, NULL);
    /* bit 1 = compact alive indices + update VkDrawIndirectCommand */
    rmj_vfx_gpu_pc pc = { spawn_budget, frame_seed, sim->particle_cap, 2U };
    vkCmdPushConstants(sim->cmd_buf, sim->pipe_layout, VK_SHADER_STAGE_COMPUTE_BIT,
                       0U, (uint32_t)sizeof(pc), &pc);
    vkCmdDispatch(sim->cmd_buf, (sim->particle_cap + 63U) / 64U, 1U, 1U);

    if (out_alive_count) {
        vfx_buf_barrier(sim->cmd_buf, sim->counter_buf, sizeof(vfx_gpu_counters),
                        VK_ACCESS_SHADER_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT,
                        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT);
        VkBufferCopy cp = { 0U, 0U, sizeof(vfx_gpu_counters) };
        vkCmdCopyBuffer(sim->cmd_buf, sim->counter_buf, sim->counter_rb_buf, 1U, &cp);
        vfx_buf_barrier(sim->cmd_buf, sim->counter_rb_buf, sizeof(vfx_gpu_counters),
                        VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_HOST_READ_BIT,
                        VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT);
    }

    if (vkEndCommandBuffer(sim->cmd_buf) != VK_SUCCESS) return RMJ_ERR_INTERNAL;
    rmj_result r = vfx_submit_and_wait(sim);
    if (!rmj_result_is_ok(r)) return r;

    if (out_alive_count) {
        vfx_gpu_counters out_c = { 0U, 0U };
        memcpy(&out_c, sim->counter_rb_mem.mapped, sizeof(out_c));
        *out_alive_count = out_c.alive_count;
    }
    return RMJ_OK;
}

rmj_result rmj_vk_vfx_readback_particles(rmj_vk_vfx_sim* sim, rmj_vfx_particle* out_particles,
                                         rmj_u32 max_count, rmj_u32* out_alive_count) {
    if (!sim || (max_count > 0U && !out_particles)) return RMJ_ERR_INVALID_ARG;
    rmj_u32 copy_n = (max_count < sim->particle_cap) ? max_count : sim->particle_cap;
    VkDeviceSize copy_bytes = (VkDeviceSize)copy_n * sizeof(rmj_vfx_particle);

    if (copy_n > 0U && sim->particle_rb_bytes < copy_bytes) {
        vfx_destroy_buf(sim->vk, &sim->particle_rb_buf, &sim->particle_rb_mem);
        sim->particle_rb_bytes = 0U;
        rmj_result ar = vfx_create_buf(sim->vk, sim->particle_bytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                                       VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                                       &sim->particle_rb_buf, &sim->particle_rb_mem);
        if (!rmj_result_is_ok(ar)) return ar;
        if (!sim->particle_rb_mem.mapped) {
            vfx_destroy_buf(sim->vk, &sim->particle_rb_buf, &sim->particle_rb_mem);
            return RMJ_ERR_INTERNAL;
        }
        sim->particle_rb_bytes = sim->particle_bytes;
    }

    if (vkResetCommandBuffer(sim->cmd_buf, 0U) != VK_SUCCESS) return RMJ_ERR_INTERNAL;
    VkCommandBufferBeginInfo cbbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    if (vkBeginCommandBuffer(sim->cmd_buf, &cbbi) != VK_SUCCESS) return RMJ_ERR_INTERNAL;

    if (copy_n > 0U) {
        vfx_buf_barrier(sim->cmd_buf, sim->particle_buf, copy_bytes,
                        VK_ACCESS_SHADER_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT,
                        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT);
        VkBufferCopy cp = { 0U, 0U, copy_bytes };
        vkCmdCopyBuffer(sim->cmd_buf, sim->particle_buf, sim->particle_rb_buf, 1U, &cp);
        vfx_buf_barrier(sim->cmd_buf, sim->particle_rb_buf, copy_bytes,
                        VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_HOST_READ_BIT,
                        VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT);
    }
    if (out_alive_count) {
        vfx_buf_barrier(sim->cmd_buf, sim->counter_buf, sizeof(vfx_gpu_counters),
                        VK_ACCESS_SHADER_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT,
                        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT);
        VkBufferCopy cp = { 0U, 0U, sizeof(vfx_gpu_counters) };
        vkCmdCopyBuffer(sim->cmd_buf, sim->counter_buf, sim->counter_rb_buf, 1U, &cp);
        vfx_buf_barrier(sim->cmd_buf, sim->counter_rb_buf, sizeof(vfx_gpu_counters),
                        VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_HOST_READ_BIT,
                        VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT);
    }
    if (vkEndCommandBuffer(sim->cmd_buf) != VK_SUCCESS) return RMJ_ERR_INTERNAL;
    rmj_result r = vfx_submit_and_wait(sim);
    if (!rmj_result_is_ok(r)) return r;

    if (copy_n > 0U) memcpy(out_particles, sim->particle_rb_mem.mapped, (size_t)copy_bytes);
    if (out_alive_count) {
        vfx_gpu_counters out_c = { 0U, 0U };
        memcpy(&out_c, sim->counter_rb_mem.mapped, sizeof(out_c));
        *out_alive_count = out_c.alive_count;
    }
    return RMJ_OK;
}

rmj_result rmj_vk_vfx_readback_indirect(rmj_vk_vfx_sim* sim, rmj_vfx_draw_indirect_cmd* out_cmd,
                                        rmj_u32* out_alive_indices, rmj_u32 max_indices) {
    if (!sim || (!out_cmd && (!out_alive_indices || max_indices == 0U))) return RMJ_ERR_INVALID_ARG;
    rmj_u32 copy_n = (max_indices < sim->particle_cap) ? max_indices : sim->particle_cap;
    VkDeviceSize copy_bytes = (VkDeviceSize)copy_n * sizeof(rmj_u32);

    if (out_alive_indices && copy_n > 0U && sim->alive_idx_rb_bytes < copy_bytes) {
        vfx_destroy_buf(sim->vk, &sim->alive_idx_rb_buf, &sim->alive_idx_rb_mem);
        sim->alive_idx_rb_bytes = 0U;
        rmj_result ar = vfx_create_buf(sim->vk, sim->alive_idx_bytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                                       VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                                       &sim->alive_idx_rb_buf, &sim->alive_idx_rb_mem);
        if (!rmj_result_is_ok(ar)) return ar;
        if (!sim->alive_idx_rb_mem.mapped) {
            vfx_destroy_buf(sim->vk, &sim->alive_idx_rb_buf, &sim->alive_idx_rb_mem);
            return RMJ_ERR_INTERNAL;
        }
        sim->alive_idx_rb_bytes = sim->alive_idx_bytes;
    }

    if (vkResetCommandBuffer(sim->cmd_buf, 0U) != VK_SUCCESS) return RMJ_ERR_INTERNAL;
    VkCommandBufferBeginInfo cbbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    if (vkBeginCommandBuffer(sim->cmd_buf, &cbbi) != VK_SUCCESS) return RMJ_ERR_INTERNAL;

    if (out_cmd) {
        vfx_buf_barrier(sim->cmd_buf, sim->indirect_buf, sizeof(rmj_vfx_draw_indirect_cmd),
                        VK_ACCESS_SHADER_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT,
                        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT);
        VkBufferCopy cp = { 0U, 0U, sizeof(rmj_vfx_draw_indirect_cmd) };
        vkCmdCopyBuffer(sim->cmd_buf, sim->indirect_buf, sim->indirect_rb_buf, 1U, &cp);
        vfx_buf_barrier(sim->cmd_buf, sim->indirect_rb_buf, sizeof(rmj_vfx_draw_indirect_cmd),
                        VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_HOST_READ_BIT,
                        VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT);
    }
    if (out_alive_indices && copy_n > 0U) {
        vfx_buf_barrier(sim->cmd_buf, sim->alive_idx_buf, copy_bytes,
                        VK_ACCESS_SHADER_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT,
                        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT);
        VkBufferCopy cp = { 0U, 0U, copy_bytes };
        vkCmdCopyBuffer(sim->cmd_buf, sim->alive_idx_buf, sim->alive_idx_rb_buf, 1U, &cp);
        vfx_buf_barrier(sim->cmd_buf, sim->alive_idx_rb_buf, copy_bytes,
                        VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_HOST_READ_BIT,
                        VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT);
    }
    if (vkEndCommandBuffer(sim->cmd_buf) != VK_SUCCESS) return RMJ_ERR_INTERNAL;
    rmj_result r = vfx_submit_and_wait(sim);
    if (!rmj_result_is_ok(r)) return r;

    if (out_cmd) memcpy(out_cmd, sim->indirect_rb_mem.mapped, sizeof(*out_cmd));
    if (out_alive_indices && copy_n > 0U) {
        memcpy(out_alive_indices, sim->alive_idx_rb_mem.mapped, (size_t)copy_bytes);
    }
    return RMJ_OK;
}

#include "vk_vfx_internal.h"

void rmj_vk_vfx_get_gpu_buffers(const rmj_vk_vfx_sim* sim, rmj_vk_vfx_gpu_buffers* out_bufs) {
    if (!out_bufs) return;
    memset(out_bufs, 0, sizeof(*out_bufs));
    if (!sim) return;
    out_bufs->particle_buf = sim->particle_buf;
    out_bufs->particle_bytes = sim->particle_bytes;
    out_bufs->alive_idx_buf = sim->alive_idx_buf;
    out_bufs->alive_idx_bytes = sim->alive_idx_bytes;
    out_bufs->indirect_buf = sim->indirect_buf;
    out_bufs->counter_buf = sim->counter_buf;
    out_bufs->verts_per_particle = sim->verts_per_particle;
    out_bufs->particle_cap = sim->particle_cap;
}

rmj_result rmj_vk_vfx_record_step_cmd(
    rmj_vk_vfx_sim* sim,
    VkCommandBuffer cmd,
    const rmj_vfx_sim_ubo* ubo,
    rmj_u32 spawn_budget,
    rmj_u32 frame_seed
) {
    if (!sim || !cmd || !ubo || !sim->ubo_mem.mapped) return RMJ_ERR_INVALID_ARG;
    memcpy(sim->ubo_mem.mapped, ubo, sizeof(*ubo));

    vfx_gpu_counters init_c = { spawn_budget, 0U };
    rmj_vfx_draw_indirect_cmd init_cmd = { sim->verts_per_particle, 0U, 0U, 0U };
    vkCmdUpdateBuffer(cmd, sim->counter_buf, 0, sizeof(init_c), &init_c);
    vkCmdUpdateBuffer(cmd, sim->indirect_buf, 0, sizeof(init_cmd), &init_cmd);

    VkBufferMemoryBarrier pre[2];
    memset(pre, 0, sizeof(pre));
    pre[0].sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
    pre[0].srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    pre[0].dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT;
    pre[0].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    pre[0].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    pre[0].buffer = sim->counter_buf;
    pre[0].size = sizeof(init_c);
    pre[1] = pre[0];
    pre[1].buffer = sim->indirect_buf;
    pre[1].size = sizeof(init_cmd);
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                         0U, 0U, NULL, 2U, pre, 0U, NULL);

    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, sim->pipeline);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, sim->pipe_layout,
                            0U, 1U, &sim->desc_set, 0U, NULL);
    rmj_vfx_gpu_pc pc = { spawn_budget, frame_seed, sim->particle_cap, 2U };
    vkCmdPushConstants(cmd, sim->pipe_layout, VK_SHADER_STAGE_COMPUTE_BIT,
                       0U, (uint32_t)sizeof(pc), &pc);
    vkCmdDispatch(cmd, (sim->particle_cap + 63U) / 64U, 1U, 1U);
    return RMJ_OK;
}
