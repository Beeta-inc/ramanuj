#include "ramanuj/render/vk_vfx.h"
#include "vk_backend_internal.h"
#include "ramanuj/core/log.h"

#include <stdint.h>
#include <string.h>

_Static_assert(sizeof(rmj_vfx_particle) == 64U, "rmj_vfx_particle must be 64B (std430)");
_Static_assert(sizeof(rmj_vfx_sim_ubo) == 176U, "rmj_vfx_sim_ubo must be 176B (std140)");
_Static_assert(sizeof(rmj_vfx_gpu_pc) == 16U, "rmj_vfx_gpu_pc must be 16B");

typedef struct vfx_gpu_counters {
    rmj_u32 spawn_remaining;
    rmj_u32 alive_count;
} vfx_gpu_counters;

_Static_assert(sizeof(vfx_gpu_counters) == 8U, "vfx_gpu_counters must be 8B");

struct rmj_vk_vfx_sim {
    rmj_vk_backend*       vk;
    rmj_u32               particle_cap;
    VkDeviceSize          particle_bytes;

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

    VkBuffer              counter_rb_buf;
    rmj_vk_mem_alloc      counter_rb_mem;

    VkBuffer              particle_rb_buf;
    rmj_vk_mem_alloc      particle_rb_mem;
    VkDeviceSize          particle_rb_bytes;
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

    if (vkCreateBuffer(vk->device, &bci, NULL, out_buf) != VK_SUCCESS) {
        return RMJ_ERR_INTERNAL;
    }
    VkMemoryRequirements req;
    vkGetBufferMemoryRequirements(vk->device, *out_buf, &req);
    rmj_result r = rmj_vk_vram_alloc(vk, &req, mem_flags, RMJ_VK_MEM_CLASS_BUFFER, false, out_mem);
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
    b.offset = 0U;
    b.size = size;
    vkCmdPipelineBarrier(cmd, src_stage, dst_stage, 0U, 0U, NULL, 1U, &b, 0U, NULL);
}

static rmj_result vfx_submit_and_wait(rmj_vk_vfx_sim* sim) {
    rmj_vk_backend* vk = sim->vk;
    if (vkResetFences(vk->device, 1U, &sim->fence) != VK_SUCCESS) {
        return RMJ_ERR_INTERNAL;
    }
    VkSubmitInfo si;
    memset(&si, 0, sizeof(si));
    si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    si.commandBufferCount = 1U;
    si.pCommandBuffers = &sim->cmd_buf;
    if (vkQueueSubmit(vk->graphics_queue, 1U, &si, sim->fence) != VK_SUCCESS) {
        RMJ_LOGE("vk_vfx", "vkQueueSubmit failed for VFX compute");
        return RMJ_ERR_INTERNAL;
    }
    if (vkWaitForFences(vk->device, 1U, &sim->fence, VK_TRUE, UINT64_MAX) != VK_SUCCESS) {
        return RMJ_ERR_INTERNAL;
    }
    return RMJ_OK;
}

void rmj_vk_vfx_destroy(rmj_vk_vfx_sim* sim) {
    if (!sim || !sim->vk) return;
    rmj_vk_backend* vk = sim->vk;
    if (vk->device != VK_NULL_HANDLE) {
        (void)vkDeviceWaitIdle(vk->device);
        vfx_destroy_buf(vk, &sim->particle_rb_buf, &sim->particle_rb_mem);
        vfx_destroy_buf(vk, &sim->counter_rb_buf, &sim->counter_rb_mem);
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

rmj_result rmj_vk_vfx_create(rmj_vk_backend* vk,
                             const rmj_vk_vfx_desc* desc,
                             rmj_vk_vfx_sim** out_sim) {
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

    rmj_usize pb_sz = 0U;
    if (!rmj_mul_size_checked((rmj_usize)desc->particle_cap, sizeof(rmj_vfx_particle), &pb_sz)) {
        return RMJ_ERR_CAPACITY;
    }

    rmj_vk_vfx_sim* sim = (rmj_vk_vfx_sim*)rmj_alloc_aligned(
        vk->alloc, sizeof(*sim), _Alignof(rmj_vk_vfx_sim), RMJ_ALLOC_PERSISTENT, RMJ_MEM_VFX);
    if (!sim) return RMJ_ERR_OUT_OF_MEMORY;
    memset(sim, 0, sizeof(*sim));
    sim->vk = vk;
    sim->particle_cap = desc->particle_cap;
    sim->particle_bytes = (VkDeviceSize)pb_sz;

    /* Dedicated command pool/buffer/fence so compute VFX works without graphics pipeline init */
    VkCommandPoolCreateInfo cpci;
    memset(&cpci, 0, sizeof(cpci));
    cpci.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
    cpci.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    cpci.queueFamilyIndex = vk->graphics_family;
    if (vkCreateCommandPool(vk->device, &cpci, NULL, &sim->cmd_pool) != VK_SUCCESS) {
        rmj_vk_vfx_destroy(sim);
        return RMJ_ERR_INTERNAL;
    }
    VkCommandBufferAllocateInfo cbai;
    memset(&cbai, 0, sizeof(cbai));
    cbai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
    cbai.commandPool = sim->cmd_pool;
    cbai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    cbai.commandBufferCount = 1U;
    if (vkAllocateCommandBuffers(vk->device, &cbai, &sim->cmd_buf) != VK_SUCCESS) {
        rmj_vk_vfx_destroy(sim);
        return RMJ_ERR_INTERNAL;
    }
    VkFenceCreateInfo fci;
    memset(&fci, 0, sizeof(fci));
    fci.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
    fci.flags = VK_FENCE_CREATE_SIGNALED_BIT;
    if (vkCreateFence(vk->device, &fci, NULL, &sim->fence) != VK_SUCCESS) {
        rmj_vk_vfx_destroy(sim);
        return RMJ_ERR_INTERNAL;
    }

    /* Descriptor layout: 0=ParticleSSBO, 1=CounterSSBO, 2=SimUBO */
    VkDescriptorSetLayoutBinding bindings[3];
    memset(bindings, 0, sizeof(bindings));
    bindings[0].binding = 0U;
    bindings[0].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    bindings[0].descriptorCount = 1U;
    bindings[0].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;

    bindings[1].binding = 1U;
    bindings[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    bindings[1].descriptorCount = 1U;
    bindings[1].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;

    bindings[2].binding = 2U;
    bindings[2].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
    bindings[2].descriptorCount = 1U;
    bindings[2].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;

    VkDescriptorSetLayoutCreateInfo dslci;
    memset(&dslci, 0, sizeof(dslci));
    dslci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    dslci.bindingCount = 3U;
    dslci.pBindings = bindings;
    if (vkCreateDescriptorSetLayout(vk->device, &dslci, NULL, &sim->set_layout) != VK_SUCCESS) {
        rmj_vk_vfx_destroy(sim);
        return RMJ_ERR_INTERNAL;
    }

    VkPushConstantRange pcr;
    memset(&pcr, 0, sizeof(pcr));
    pcr.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    pcr.offset = 0U;
    pcr.size = (uint32_t)sizeof(rmj_vfx_gpu_pc);

    VkPipelineLayoutCreateInfo plci;
    memset(&plci, 0, sizeof(plci));
    plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    plci.setLayoutCount = 1U;
    plci.pSetLayouts = &sim->set_layout;
    plci.pushConstantRangeCount = 1U;
    plci.pPushConstantRanges = &pcr;
    if (vkCreatePipelineLayout(vk->device, &plci, NULL, &sim->pipe_layout) != VK_SUCCESS) {
        rmj_vk_vfx_destroy(sim);
        return RMJ_ERR_INTERNAL;
    }

    VkShaderModuleCreateInfo smci;
    memset(&smci, 0, sizeof(smci));
    smci.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
    smci.codeSize = desc->comp_spv_size;
    smci.pCode = (const uint32_t*)desc->comp_spv;
    VkShaderModule sm = VK_NULL_HANDLE;
    if (vkCreateShaderModule(vk->device, &smci, NULL, &sm) != VK_SUCCESS) {
        rmj_vk_vfx_destroy(sim);
        return RMJ_ERR_CORRUPT_DATA;
    }

    VkComputePipelineCreateInfo cp_info;
    memset(&cp_info, 0, sizeof(cp_info));
    cp_info.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    cp_info.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    cp_info.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    cp_info.stage.module = sm;
    cp_info.stage.pName = "main";
    cp_info.layout = sim->pipe_layout;
    VkResult pvr = vkCreateComputePipelines(vk->device, VK_NULL_HANDLE, 1U, &cp_info, NULL, &sim->pipeline);
    vkDestroyShaderModule(vk->device, sm, NULL);
    if (pvr != VK_SUCCESS) {
        RMJ_LOGE("vk_vfx", "vkCreateComputePipelines failed (VkResult=%d)", (int)pvr);
        rmj_vk_vfx_destroy(sim);
        return RMJ_ERR_INTERNAL;
    }

    /* GPU buffers */
    rmj_result r = vfx_create_buf(
        vk, sim->particle_bytes,
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
        &sim->particle_buf, &sim->particle_mem);
    if (!rmj_result_is_ok(r)) { rmj_vk_vfx_destroy(sim); return r; }

    r = vfx_create_buf(
        vk, sizeof(vfx_gpu_counters),
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
        &sim->counter_buf, &sim->counter_mem);
    if (!rmj_result_is_ok(r)) { rmj_vk_vfx_destroy(sim); return r; }

    r = vfx_create_buf(
        vk, sizeof(rmj_vfx_sim_ubo),
        VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
        &sim->ubo_buf, &sim->ubo_mem);
    if (!rmj_result_is_ok(r)) { rmj_vk_vfx_destroy(sim); return r; }

    r = vfx_create_buf(
        vk, sizeof(vfx_gpu_counters),
        VK_BUFFER_USAGE_TRANSFER_DST_BIT,
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
        &sim->counter_rb_buf, &sim->counter_rb_mem);
    if (!rmj_result_is_ok(r)) { rmj_vk_vfx_destroy(sim); return r; }

    if (!sim->ubo_mem.mapped || !sim->counter_rb_mem.mapped) {
        rmj_vk_vfx_destroy(sim);
        return RMJ_ERR_INTERNAL;
    }

    /* Descriptor pool + set */
    VkDescriptorPoolSize sizes[2];
    sizes[0].type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    sizes[0].descriptorCount = 2U;
    sizes[1].type = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
    sizes[1].descriptorCount = 1U;

    VkDescriptorPoolCreateInfo dpci;
    memset(&dpci, 0, sizeof(dpci));
    dpci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    dpci.maxSets = 1U;
    dpci.poolSizeCount = 2U;
    dpci.pPoolSizes = sizes;
    if (vkCreateDescriptorPool(vk->device, &dpci, NULL, &sim->desc_pool) != VK_SUCCESS) {
        rmj_vk_vfx_destroy(sim);
        return RMJ_ERR_INTERNAL;
    }

    VkDescriptorSetAllocateInfo dsai;
    memset(&dsai, 0, sizeof(dsai));
    dsai.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    dsai.descriptorPool = sim->desc_pool;
    dsai.descriptorSetCount = 1U;
    dsai.pSetLayouts = &sim->set_layout;
    if (vkAllocateDescriptorSets(vk->device, &dsai, &sim->desc_set) != VK_SUCCESS) {
        rmj_vk_vfx_destroy(sim);
        return RMJ_ERR_INTERNAL;
    }

    VkDescriptorBufferInfo bi[3];
    bi[0].buffer = sim->particle_buf; bi[0].offset = 0U; bi[0].range = sim->particle_bytes;
    bi[1].buffer = sim->counter_buf;  bi[1].offset = 0U; bi[1].range = sizeof(vfx_gpu_counters);
    bi[2].buffer = sim->ubo_buf;      bi[2].offset = 0U; bi[2].range = sizeof(rmj_vfx_sim_ubo);

    VkWriteDescriptorSet writes[3];
    memset(writes, 0, sizeof(writes));
    for (int i = 0; i < 3; ++i) {
        writes[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[i].dstSet = sim->desc_set;
        writes[i].dstBinding = (uint32_t)i;
        writes[i].descriptorCount = 1U;
        writes[i].descriptorType = (i < 2) ? VK_DESCRIPTOR_TYPE_STORAGE_BUFFER : VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
        writes[i].pBufferInfo = &bi[i];
    }
    vkUpdateDescriptorSets(vk->device, 3U, writes, 0U, NULL);

    r = rmj_vk_vfx_reset(sim);
    if (!rmj_result_is_ok(r)) {
        rmj_vk_vfx_destroy(sim);
        return r;
    }

    *out_sim = sim;
    return RMJ_OK;
}

rmj_u32 rmj_vk_vfx_capacity(const rmj_vk_vfx_sim* sim) {
    return sim ? sim->particle_cap : 0U;
}

rmj_result rmj_vk_vfx_reset(rmj_vk_vfx_sim* sim) {
    if (!sim) return RMJ_ERR_INVALID_ARG;
    if (vkResetCommandBuffer(sim->cmd_buf, 0U) != VK_SUCCESS) return RMJ_ERR_INTERNAL;
    VkCommandBufferBeginInfo cbbi;
    memset(&cbbi, 0, sizeof(cbbi));
    cbbi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    cbbi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    if (vkBeginCommandBuffer(sim->cmd_buf, &cbbi) != VK_SUCCESS) return RMJ_ERR_INTERNAL;

    vkCmdFillBuffer(sim->cmd_buf, sim->particle_buf, 0U, sim->particle_bytes, 0U);
    vkCmdFillBuffer(sim->cmd_buf, sim->counter_buf, 0U, sizeof(vfx_gpu_counters), 0U);

    VkBufferMemoryBarrier b[2];
    memset(b, 0, sizeof(b));
    b[0].sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
    b[0].srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    b[0].dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT;
    b[0].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b[0].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b[0].buffer = sim->particle_buf;
    b[0].size = sim->particle_bytes;
    b[1] = b[0];
    b[1].buffer = sim->counter_buf;
    b[1].size = sizeof(vfx_gpu_counters);
    vkCmdPipelineBarrier(sim->cmd_buf,
                         VK_PIPELINE_STAGE_TRANSFER_BIT,
                         VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                         0U, 0U, NULL, 2U, b, 0U, NULL);

    if (vkEndCommandBuffer(sim->cmd_buf) != VK_SUCCESS) return RMJ_ERR_INTERNAL;
    return vfx_submit_and_wait(sim);
}

rmj_result rmj_vk_vfx_step(rmj_vk_vfx_sim* sim,
                           const rmj_vfx_sim_ubo* ubo,
                           rmj_u32 spawn_budget,
                           rmj_u32 frame_seed,
                           rmj_u32* out_alive_count) {
    if (!sim || !ubo) return RMJ_ERR_INVALID_ARG;
    if (spawn_budget > sim->particle_cap) spawn_budget = sim->particle_cap;

    /* Previous submission already completed via sim->fence -> safe host write to UBO */
    memcpy(sim->ubo_mem.mapped, ubo, sizeof(*ubo));

    if (vkResetCommandBuffer(sim->cmd_buf, 0U) != VK_SUCCESS) return RMJ_ERR_INTERNAL;
    VkCommandBufferBeginInfo cbbi;
    memset(&cbbi, 0, sizeof(cbbi));
    cbbi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    cbbi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    if (vkBeginCommandBuffer(sim->cmd_buf, &cbbi) != VK_SUCCESS) return RMJ_ERR_INTERNAL;

    vfx_gpu_counters init_c = { spawn_budget, 0U };
    vkCmdUpdateBuffer(sim->cmd_buf, sim->counter_buf, 0U, sizeof(init_c), &init_c);
    vfx_buf_barrier(sim->cmd_buf, sim->counter_buf, sizeof(vfx_gpu_counters),
                    VK_ACCESS_TRANSFER_WRITE_BIT,
                    VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT,
                    VK_PIPELINE_STAGE_TRANSFER_BIT,
                    VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT);

    vkCmdBindPipeline(sim->cmd_buf, VK_PIPELINE_BIND_POINT_COMPUTE, sim->pipeline);
    vkCmdBindDescriptorSets(sim->cmd_buf, VK_PIPELINE_BIND_POINT_COMPUTE, sim->pipe_layout,
                            0U, 1U, &sim->desc_set, 0U, NULL);
    rmj_vfx_gpu_pc pc = { spawn_budget, frame_seed, sim->particle_cap, 0U };
    vkCmdPushConstants(sim->cmd_buf, sim->pipe_layout, VK_SHADER_STAGE_COMPUTE_BIT,
                       0U, (uint32_t)sizeof(pc), &pc);

    uint32_t groups = (sim->particle_cap + 63U) / 64U;
    vkCmdDispatch(sim->cmd_buf, groups, 1U, 1U);

    if (out_alive_count) {
        vfx_buf_barrier(sim->cmd_buf, sim->counter_buf, sizeof(vfx_gpu_counters),
                        VK_ACCESS_SHADER_WRITE_BIT,
                        VK_ACCESS_TRANSFER_READ_BIT,
                        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                        VK_PIPELINE_STAGE_TRANSFER_BIT);
        VkBufferCopy cp = { 0U, 0U, sizeof(vfx_gpu_counters) };
        vkCmdCopyBuffer(sim->cmd_buf, sim->counter_buf, sim->counter_rb_buf, 1U, &cp);
        vfx_buf_barrier(sim->cmd_buf, sim->counter_rb_buf, sizeof(vfx_gpu_counters),
                        VK_ACCESS_TRANSFER_WRITE_BIT,
                        VK_ACCESS_HOST_READ_BIT,
                        VK_PIPELINE_STAGE_TRANSFER_BIT,
                        VK_PIPELINE_STAGE_HOST_BIT);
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

rmj_result rmj_vk_vfx_readback_particles(rmj_vk_vfx_sim* sim,
                                         rmj_vfx_particle* out_particles,
                                         rmj_u32 max_count,
                                         rmj_u32* out_alive_count) {
    if (!sim || (max_count > 0U && !out_particles)) return RMJ_ERR_INVALID_ARG;
    rmj_u32 copy_n = (max_count < sim->particle_cap) ? max_count : sim->particle_cap;
    VkDeviceSize copy_bytes = (VkDeviceSize)copy_n * sizeof(rmj_vfx_particle);

    if (copy_n > 0U && sim->particle_rb_bytes < copy_bytes) {
        vfx_destroy_buf(sim->vk, &sim->particle_rb_buf, &sim->particle_rb_mem);
        sim->particle_rb_bytes = 0U;
        rmj_result ar = vfx_create_buf(
            sim->vk, sim->particle_bytes,
            VK_BUFFER_USAGE_TRANSFER_DST_BIT,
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
    VkCommandBufferBeginInfo cbbi;
    memset(&cbbi, 0, sizeof(cbbi));
    cbbi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    cbbi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    if (vkBeginCommandBuffer(sim->cmd_buf, &cbbi) != VK_SUCCESS) return RMJ_ERR_INTERNAL;

    if (copy_n > 0U) {
        vfx_buf_barrier(sim->cmd_buf, sim->particle_buf, copy_bytes,
                        VK_ACCESS_SHADER_WRITE_BIT,
                        VK_ACCESS_TRANSFER_READ_BIT,
                        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                        VK_PIPELINE_STAGE_TRANSFER_BIT);
        VkBufferCopy cp = { 0U, 0U, copy_bytes };
        vkCmdCopyBuffer(sim->cmd_buf, sim->particle_buf, sim->particle_rb_buf, 1U, &cp);
        vfx_buf_barrier(sim->cmd_buf, sim->particle_rb_buf, copy_bytes,
                        VK_ACCESS_TRANSFER_WRITE_BIT,
                        VK_ACCESS_HOST_READ_BIT,
                        VK_PIPELINE_STAGE_TRANSFER_BIT,
                        VK_PIPELINE_STAGE_HOST_BIT);
    }
    if (out_alive_count) {
        vfx_buf_barrier(sim->cmd_buf, sim->counter_buf, sizeof(vfx_gpu_counters),
                        VK_ACCESS_SHADER_WRITE_BIT,
                        VK_ACCESS_TRANSFER_READ_BIT,
                        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                        VK_PIPELINE_STAGE_TRANSFER_BIT);
        VkBufferCopy cp = { 0U, 0U, sizeof(vfx_gpu_counters) };
        vkCmdCopyBuffer(sim->cmd_buf, sim->counter_buf, sim->counter_rb_buf, 1U, &cp);
        vfx_buf_barrier(sim->cmd_buf, sim->counter_rb_buf, sizeof(vfx_gpu_counters),
                        VK_ACCESS_TRANSFER_WRITE_BIT,
                        VK_ACCESS_HOST_READ_BIT,
                        VK_PIPELINE_STAGE_TRANSFER_BIT,
                        VK_PIPELINE_STAGE_HOST_BIT);
    }

    if (vkEndCommandBuffer(sim->cmd_buf) != VK_SUCCESS) return RMJ_ERR_INTERNAL;
    rmj_result r = vfx_submit_and_wait(sim);
    if (!rmj_result_is_ok(r)) return r;

    if (copy_n > 0U) {
        memcpy(out_particles, sim->particle_rb_mem.mapped, (size_t)copy_bytes);
    }
    if (out_alive_count) {
        vfx_gpu_counters out_c = { 0U, 0U };
        memcpy(&out_c, sim->counter_rb_mem.mapped, sizeof(out_c));
        *out_alive_count = out_c.alive_count;
    }
    return RMJ_OK;
}
