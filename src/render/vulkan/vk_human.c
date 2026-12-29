#include "ramanuj/render/vk_human.h"
#include "vk_backend_internal.h"
#include "ramanuj/core/log.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

_Static_assert(sizeof(rmj_vertex) == 96U, "rmj_vertex must be 96B (24 uint words) for morph_eval.comp");
_Static_assert(offsetof(rmj_vertex, pos) == 0U, "rmj_vertex.pos offset must be 0");
_Static_assert(offsetof(rmj_vertex, normal) == 12U, "rmj_vertex.normal offset must be 12");
_Static_assert(offsetof(rmj_vertex, tangent) == 24U, "rmj_vertex.tangent offset must be 24");
_Static_assert(offsetof(rmj_vertex, joints) == 72U, "rmj_vertex.joints offset must be 72");
_Static_assert(offsetof(rmj_vertex, weights) == 80U, "rmj_vertex.weights offset must be 80");
_Static_assert(sizeof(rmj_skin_material_params) == 64U, "rmj_skin_material_params must be 64B");
_Static_assert(sizeof(rmj_hair_material_params) == 48U, "rmj_hair_material_params must be 48B");
_Static_assert(sizeof(rmj_eye_material_gpu_params) == 64U, "rmj_eye_material_gpu_params must be 64B");

typedef struct morph_push_const {
    rmj_u32 vertex_count;
    rmj_u32 weight_count;
    rmj_u32 renormalize_basis;
    rmj_u32 pad0;
} morph_push_const;

typedef struct hair_push_const {
    rmj_mat4 world;
    rmj_vec4 tess_params; /* x = length segs, y = radius scale, z = width strips, w = tip taper */
} hair_push_const;

typedef struct hair_patch_vert {
    rmj_vec4 cp_radius;
    rmj_vec2 root_uv;
    rmj_vec2 pad;
} hair_patch_vert;

_Static_assert(sizeof(morph_push_const) == 16U, "morph_push_const must be 16B");
_Static_assert(sizeof(hair_push_const) == 80U, "hair_push_const must be 80B");
_Static_assert(sizeof(hair_patch_vert) == 32U, "hair_patch_vert must be 32B");

typedef struct csr_range_u32 {
    rmj_u32 offset;
    rmj_u32 count;
} csr_range_u32;

typedef struct csr_delta_gpu {
    rmj_vec4 dp_tidx;
    rmj_vec4 dn_pad;
    rmj_vec4 dt_pad;
} csr_delta_gpu;

struct rmj_vk_human_mesh {
    rmj_u32          vertex_count;
    rmj_u32          index_count;
    rmj_u32          max_bones;
    rmj_u32          morph_target_count;
    rmj_u32          morph_delta_total;
    bool             has_morph;
    bool             morph_dispatched_once;

    VkBuffer         base_vbo;
    rmj_vk_mem_alloc base_vbo_mem;
    VkBuffer         deformed_vbo;
    rmj_vk_mem_alloc deformed_vbo_mem;
    VkBuffer         ibo;
    rmj_vk_mem_alloc ibo_mem;

    VkBuffer         csr_range_buf;
    rmj_vk_mem_alloc csr_range_mem;
    VkBuffer         csr_delta_buf;
    rmj_vk_mem_alloc csr_delta_mem;
    VkBuffer         morph_weight_buf;
    rmj_vk_mem_alloc morph_weight_mem;

    VkBuffer         bone_buf;
    rmj_vk_mem_alloc bone_mem;
    VkDeviceSize     bone_bytes;

    VkBuffer         mat_ubo_buf;
    rmj_vk_mem_alloc mat_ubo_mem;

    VkDescriptorPool desc_pool;
    VkDescriptorSet  morph_set;
    VkDescriptorSet  bone_set;
    VkDescriptorSet  shadow_bone_set;
    VkDescriptorSet  mat_set1;
    VkDescriptorSet  tex_set2;
};

struct rmj_vk_human_groom {
    rmj_u32          strand_count;
    rmj_u32          point_count;
    rmj_u32          patch_count;
    rmj_u32*         curve_offsets; /* host copy for segment rebuilding on point updates */

    VkBuffer         patch_vbo;
    rmj_vk_mem_alloc patch_vbo_mem;
    VkBuffer         hair_ubo_buf;
    rmj_vk_mem_alloc hair_ubo_mem;

    VkDescriptorPool desc_pool;
    VkDescriptorSet  hair_set1;
    VkDescriptorSet  tex_set2;
};

struct rmj_vk_human_ctx {
    rmj_vk_backend*       vk;
    bool                  has_hair_tess;

    VkCommandPool         cmd_pool;
    VkCommandBuffer       cmd_buf;
    VkFence               fence;

    VkDescriptorSetLayout morph_set_layout;
    VkPipelineLayout      morph_pipe_layout;
    VkPipeline            morph_pipe;

    VkDescriptorSetLayout human_set1_layout; /* binding 0: UBO (skin 64B / eye 64B / hair 48B) */
    VkDescriptorSetLayout human_set2_layout; /* bindings 0..2: combined image samplers */
    VkDescriptorSetLayout bone_set_layout;   /* binding 0: BonePalette SSBO */

    VkPipelineLayout      skinned_shadow_layout;
    VkPipeline            skinned_shadow_pipe;

    VkPipelineLayout      human_pipe_layout; /* set0(frame+csm), set1(mat UBO), set2(tex), set3(bones) */
    VkPipeline            skin_pipe;
    VkPipeline            eye_pipe;

    VkDescriptorSetLayout hair_set0_layout;  /* binding 0: UBO (VS/TES/FS), binding 1: CSM sampler (FS) */
    VkPipelineLayout      hair_pipe_layout;  /* set0(frame+csm), set1(hair UBO), set2(coverage tex) */
    VkPipeline            hair_pipe;

    VkDescriptorPool      frame_desc_pool;
    VkDescriptorSet       set0;
    VkDescriptorSet       hair_set0;
    VkDescriptorSet       static_set1;
    VkBuffer              frame_ubo_buf;
    rmj_vk_mem_alloc      frame_ubo_mem;
    VkBuffer              static_mat_ubo_buf;
    rmj_vk_mem_alloc      static_mat_ubo_mem;
    rmj_u32               static_mat_cap;
    VkDeviceSize          static_mat_stride;

    VkBuffer              readback_buf;
    rmj_vk_mem_alloc      readback_mem;
    VkDeviceSize          readback_bytes;
};

static bool valid_spv(const void* ptr, rmj_usize sz) {
    return ptr && sz > 0U && (sz % 4U) == 0U && (((uintptr_t)ptr % _Alignof(uint32_t)) == 0U);
}

static rmj_result hum_create_buf(rmj_vk_backend* vk, VkDeviceSize size, VkBufferUsageFlags usage,
                                 VkMemoryPropertyFlags flags, VkBuffer* out_buf,
                                 rmj_vk_mem_alloc* out_mem) {
    *out_buf = VK_NULL_HANDLE;
    memset(out_mem, 0, sizeof(*out_mem));
    VkBufferCreateInfo bci = {
        .sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO,
        .size = size,
        .usage = usage,
        .sharingMode = VK_SHARING_MODE_EXCLUSIVE
    };
    if (vkCreateBuffer(vk->device, &bci, NULL, out_buf) != VK_SUCCESS) return RMJ_ERR_INTERNAL;
    VkMemoryRequirements req;
    vkGetBufferMemoryRequirements(vk->device, *out_buf, &req);
    rmj_result r = rmj_vk_vram_alloc(vk, &req, flags, RMJ_VK_MEM_CLASS_BUFFER, false, out_mem);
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

static void hum_destroy_buf(rmj_vk_backend* vk, VkBuffer* buf, rmj_vk_mem_alloc* mem) {
    if (*buf != VK_NULL_HANDLE) {
        vkDestroyBuffer(vk->device, *buf, NULL);
        *buf = VK_NULL_HANDLE;
    }
    rmj_vk_vram_free(vk, mem);
}

static rmj_result hum_create_sm(rmj_vk_backend* vk, const void* spv, rmj_usize sz, VkShaderModule* out) {
    *out = VK_NULL_HANDLE;
    VkShaderModuleCreateInfo ci = {
        .sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO,
        .codeSize = sz,
        .pCode = (const uint32_t*)spv
    };
    return (vkCreateShaderModule(vk->device, &ci, NULL, out) == VK_SUCCESS) ? RMJ_OK : RMJ_ERR_INTERNAL;
}

static rmj_result hum_upload_via_staging(rmj_vk_backend* vk, const void* src, VkDeviceSize bytes, VkBuffer dst) {
    VkBuffer stg = VK_NULL_HANDLE;
    rmj_vk_mem_alloc sm;
    rmj_result r = hum_create_buf(vk, bytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                                  VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                                  &stg, &sm);
    if (!rmj_result_is_ok(r)) return r;
    memcpy(sm.mapped, src, (rmj_usize)bytes);

    VkCommandBuffer cmd = vk->pipe.upload_cmd_buf;
    (void)vkResetCommandBuffer(cmd, 0U);
    VkCommandBufferBeginInfo cbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    if (vkBeginCommandBuffer(cmd, &cbi) != VK_SUCCESS) {
        hum_destroy_buf(vk, &stg, &sm);
        return RMJ_ERR_INTERNAL;
    }
    VkBufferCopy region = { 0, 0, bytes };
    vkCmdCopyBuffer(cmd, stg, dst, 1U, &region);
    if (vkEndCommandBuffer(cmd) != VK_SUCCESS) {
        hum_destroy_buf(vk, &stg, &sm);
        return RMJ_ERR_INTERNAL;
    }
    (void)vkResetFences(vk->device, 1U, &vk->pipe.upload_fence);
    VkSubmitInfo si = {
        .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
        .commandBufferCount = 1U,
        .pCommandBuffers = &cmd
    };
    if (vkQueueSubmit(vk->graphics_queue, 1U, &si, vk->pipe.upload_fence) != VK_SUCCESS ||
        vkWaitForFences(vk->device, 1U, &vk->pipe.upload_fence, VK_TRUE, UINT64_MAX) != VK_SUCCESS) {
        hum_destroy_buf(vk, &stg, &sm);
        return RMJ_ERR_INTERNAL;
    }
    hum_destroy_buf(vk, &stg, &sm);
    return RMJ_OK;
}

static const rmj_vk_gpu_tex* hum_resolve_tex(const rmj_vk_pipeline_state* p,
                                             rmj_vk_tex_h req, rmj_vk_tex_h fallback) {
    if (rmj_result_is_ok(rmj_handle_pool_validate(&p->tex_handles, req.handle)) &&
        p->textures[req.handle.index].active) {
        return &p->textures[req.handle.index];
    }
    return &p->textures[fallback.handle.index];
}

static rmj_result hum_wait_backend_frames(rmj_vk_backend* vk) {
    if (vk->device != VK_NULL_HANDLE) {
        if (vkDeviceWaitIdle(vk->device) != VK_SUCCESS) return RMJ_ERR_INTERNAL;
    }
    return RMJ_OK;
}

static void hum_buf_barrier(VkCommandBuffer cmd, VkBuffer buf, VkDeviceSize size,
                            VkAccessFlags src_acc, VkAccessFlags dst_acc,
                            VkPipelineStageFlags src_stg, VkPipelineStageFlags dst_stg) {
    VkBufferMemoryBarrier b = {
        .sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER,
        .srcAccessMask = src_acc,
        .dstAccessMask = dst_acc,
        .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .buffer = buf,
        .offset = 0,
        .size = size
    };
    vkCmdPipelineBarrier(cmd, src_stg, dst_stg, 0U, 0U, NULL, 1U, &b, 0U, NULL);
}

static rmj_result hum_ensure_static_ubo_cap(rmj_vk_human_ctx* ctx, rmj_u32 count) {
    if (count == 0U) count = 1U;
    if (count <= ctx->static_mat_cap) return RMJ_OK;
    rmj_vk_backend* vk = ctx->vk;
    hum_destroy_buf(vk, &ctx->static_mat_ubo_buf, &ctx->static_mat_ubo_mem);
    VkDeviceSize bytes = (VkDeviceSize)count * ctx->static_mat_stride;
    rmj_result r = hum_create_buf(vk, bytes, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
                                  VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                                  &ctx->static_mat_ubo_buf, &ctx->static_mat_ubo_mem);
    if (!rmj_result_is_ok(r)) return r;
    ctx->static_mat_cap = count;

    VkDescriptorBufferInfo bi = { ctx->static_mat_ubo_buf, 0, sizeof(rmj_vk_material_ubo) };
    VkWriteDescriptorSet w = {
        .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
        .dstSet = ctx->static_set1,
        .dstBinding = 0U,
        .descriptorCount = 1U,
        .descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC,
        .pBufferInfo = &bi
    };
    vkUpdateDescriptorSets(vk->device, 1U, &w, 0U, NULL);
    return RMJ_OK;
}

static rmj_result hum_ensure_readback_cap(rmj_vk_human_ctx* ctx, VkDeviceSize bytes) {
    if (bytes <= ctx->readback_bytes && ctx->readback_buf != VK_NULL_HANDLE) return RMJ_OK;
    rmj_vk_backend* vk = ctx->vk;
    hum_destroy_buf(vk, &ctx->readback_buf, &ctx->readback_mem);
    ctx->readback_bytes = 0;
    rmj_result r = hum_create_buf(vk, bytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                                  VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                                  &ctx->readback_buf, &ctx->readback_mem);
    if (!rmj_result_is_ok(r)) return r;
    ctx->readback_bytes = bytes;
    return RMJ_OK;
}

void rmj_vk_human_destroy(rmj_vk_human_ctx* ctx) {
    if (!ctx || !ctx->vk) return;
    rmj_vk_backend* vk = ctx->vk;
    if (vk->device != VK_NULL_HANDLE) {
        (void)vkDeviceWaitIdle(vk->device);
        hum_destroy_buf(vk, &ctx->readback_buf, &ctx->readback_mem);
        hum_destroy_buf(vk, &ctx->static_mat_ubo_buf, &ctx->static_mat_ubo_mem);
        hum_destroy_buf(vk, &ctx->frame_ubo_buf, &ctx->frame_ubo_mem);
        if (ctx->frame_desc_pool) vkDestroyDescriptorPool(vk->device, ctx->frame_desc_pool, NULL);
        if (ctx->hair_pipe) vkDestroyPipeline(vk->device, ctx->hair_pipe, NULL);
        if (ctx->hair_pipe_layout) vkDestroyPipelineLayout(vk->device, ctx->hair_pipe_layout, NULL);
        if (ctx->hair_set0_layout) vkDestroyDescriptorSetLayout(vk->device, ctx->hair_set0_layout, NULL);
        if (ctx->eye_pipe) vkDestroyPipeline(vk->device, ctx->eye_pipe, NULL);
        if (ctx->skin_pipe) vkDestroyPipeline(vk->device, ctx->skin_pipe, NULL);
        if (ctx->human_pipe_layout) vkDestroyPipelineLayout(vk->device, ctx->human_pipe_layout, NULL);
        if (ctx->skinned_shadow_pipe) vkDestroyPipeline(vk->device, ctx->skinned_shadow_pipe, NULL);
        if (ctx->skinned_shadow_layout) vkDestroyPipelineLayout(vk->device, ctx->skinned_shadow_layout, NULL);
        if (ctx->bone_set_layout) vkDestroyDescriptorSetLayout(vk->device, ctx->bone_set_layout, NULL);
        if (ctx->human_set2_layout) vkDestroyDescriptorSetLayout(vk->device, ctx->human_set2_layout, NULL);
        if (ctx->human_set1_layout) vkDestroyDescriptorSetLayout(vk->device, ctx->human_set1_layout, NULL);
        if (ctx->morph_pipe) vkDestroyPipeline(vk->device, ctx->morph_pipe, NULL);
        if (ctx->morph_pipe_layout) vkDestroyPipelineLayout(vk->device, ctx->morph_pipe_layout, NULL);
        if (ctx->morph_set_layout) vkDestroyDescriptorSetLayout(vk->device, ctx->morph_set_layout, NULL);
        if (ctx->fence) vkDestroyFence(vk->device, ctx->fence, NULL);
        if (ctx->cmd_pool) vkDestroyCommandPool(vk->device, ctx->cmd_pool, NULL);
    }
    rmj_free_aligned(vk->alloc, ctx, sizeof(*ctx), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
}

bool rmj_vk_human_has_hair_tessellation(const rmj_vk_human_ctx* ctx) {
    return ctx && ctx->has_hair_tess;
}

rmj_result rmj_vk_human_create(const rmj_vk_human_desc* desc, rmj_vk_human_ctx** out_ctx) {
    if (!desc || !out_ctx || desc->struct_size < sizeof(rmj_vk_human_desc) || !desc->vk) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_ctx = NULL;
    rmj_vk_backend* vk = desc->vk;
    if (!vk->pipe.ready || vk->device == VK_NULL_HANDLE) return RMJ_ERR_INVALID_STATE;
    if (!valid_spv(desc->morph_comp_spv, desc->morph_comp_spv_size) ||
        !valid_spv(desc->skinned_vert_spv, desc->skinned_vert_spv_size) ||
        !valid_spv(desc->skinned_shadow_vert_spv, desc->skinned_shadow_vert_spv_size) ||
        !valid_spv(desc->skin_frag_spv, desc->skin_frag_spv_size) ||
        !valid_spv(desc->eye_frag_spv, desc->eye_frag_spv_size)) {
        return RMJ_ERR_INVALID_ARG;
    }

    rmj_vk_human_ctx* ctx = (rmj_vk_human_ctx*)rmj_alloc_aligned(
        vk->alloc, sizeof(*ctx), _Alignof(rmj_vk_human_ctx), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    if (!ctx) return RMJ_ERR_OUT_OF_MEMORY;
    memset(ctx, 0, sizeof(*ctx));
    ctx->vk = vk;
    ctx->static_mat_stride = vk->pipe.mat_stride;

    VkCommandPoolCreateInfo cpci = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO,
        .flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT,
        .queueFamilyIndex = vk->graphics_family
    };
    if (vkCreateCommandPool(vk->device, &cpci, NULL, &ctx->cmd_pool) != VK_SUCCESS) goto fail;
    VkCommandBufferAllocateInfo cbai = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO,
        .commandPool = ctx->cmd_pool,
        .level = VK_COMMAND_BUFFER_LEVEL_PRIMARY,
        .commandBufferCount = 1U
    };
    if (vkAllocateCommandBuffers(vk->device, &cbai, &ctx->cmd_buf) != VK_SUCCESS) goto fail;
    VkFenceCreateInfo fci = {
        .sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO,
        .flags = VK_FENCE_CREATE_SIGNALED_BIT
    };
    if (vkCreateFence(vk->device, &fci, NULL, &ctx->fence) != VK_SUCCESS) goto fail;

    /* 1. Morph compute pipeline */
    {
        VkDescriptorSetLayoutBinding mb[5];
        memset(mb, 0, sizeof(mb));
        for (uint32_t i = 0U; i < 5U; ++i) {
            mb[i].binding = i;
            mb[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
            mb[i].descriptorCount = 1U;
            mb[i].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
        }
        VkDescriptorSetLayoutCreateInfo dsl = {
            .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
            .bindingCount = 5U, .pBindings = mb
        };
        if (vkCreateDescriptorSetLayout(vk->device, &dsl, NULL, &ctx->morph_set_layout) != VK_SUCCESS) goto fail;
        VkPushConstantRange pcr = { VK_SHADER_STAGE_COMPUTE_BIT, 0U, (uint32_t)sizeof(morph_push_const) };
        VkPipelineLayoutCreateInfo pl = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
            .setLayoutCount = 1U, .pSetLayouts = &ctx->morph_set_layout,
            .pushConstantRangeCount = 1U, .pPushConstantRanges = &pcr
        };
        if (vkCreatePipelineLayout(vk->device, &pl, NULL, &ctx->morph_pipe_layout) != VK_SUCCESS) goto fail;
        VkShaderModule cm = VK_NULL_HANDLE;
        if (!rmj_result_is_ok(hum_create_sm(vk, desc->morph_comp_spv, desc->morph_comp_spv_size, &cm))) goto fail;
        VkComputePipelineCreateInfo cp = {
            .sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO,
            .stage = {
                .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
                .stage = VK_SHADER_STAGE_COMPUTE_BIT, .module = cm, .pName = "main"
            },
            .layout = ctx->morph_pipe_layout
        };
        VkResult vr = vkCreateComputePipelines(vk->device, VK_NULL_HANDLE, 1U, &cp, NULL, &ctx->morph_pipe);
        vkDestroyShaderModule(vk->device, cm, NULL);
        if (vr != VK_SUCCESS) goto fail;
    }

    /* 2. Shared human descriptor set layouts */
    {
        VkDescriptorSetLayoutBinding b1 = {
            .binding = 0U, .descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER,
            .descriptorCount = 1U, .stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT
        };
        VkDescriptorSetLayoutCreateInfo d1 = {
            .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
            .bindingCount = 1U, .pBindings = &b1
        };
        if (vkCreateDescriptorSetLayout(vk->device, &d1, NULL, &ctx->human_set1_layout) != VK_SUCCESS) goto fail;

        VkDescriptorSetLayoutBinding b2[3];
        memset(b2, 0, sizeof(b2));
        for (uint32_t i = 0U; i < 3U; ++i) {
            b2[i].binding = i;
            b2[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            b2[i].descriptorCount = 1U;
            b2[i].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
        }
        VkDescriptorSetLayoutCreateInfo d2 = {
            .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
            .bindingCount = 3U, .pBindings = b2
        };
        if (vkCreateDescriptorSetLayout(vk->device, &d2, NULL, &ctx->human_set2_layout) != VK_SUCCESS) goto fail;

        VkDescriptorSetLayoutBinding b3 = {
            .binding = 0U, .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
            .descriptorCount = 1U, .stageFlags = VK_SHADER_STAGE_VERTEX_BIT
        };
        VkDescriptorSetLayoutCreateInfo d3 = {
            .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
            .bindingCount = 1U, .pBindings = &b3
        };
        if (vkCreateDescriptorSetLayout(vk->device, &d3, NULL, &ctx->bone_set_layout) != VK_SUCCESS) goto fail;
    }

    /* 3. Skinned shadow + Skin SSS + Eye Refraction pipelines */
    {
        VkPushConstantRange sh_pcr = { VK_SHADER_STAGE_VERTEX_BIT, 0U, (uint32_t)sizeof(rmj_mat4) };
        VkPipelineLayoutCreateInfo sh_pl = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
            .setLayoutCount = 1U, .pSetLayouts = &ctx->bone_set_layout,
            .pushConstantRangeCount = 1U, .pPushConstantRanges = &sh_pcr
        };
        if (vkCreatePipelineLayout(vk->device, &sh_pl, NULL, &ctx->skinned_shadow_layout) != VK_SUCCESS) goto fail;

        VkDescriptorSetLayout h_sets[4] = {
            vk->pipe.set0_layout, ctx->human_set1_layout, ctx->human_set2_layout, ctx->bone_set_layout
        };
        VkPushConstantRange h_pcr = { VK_SHADER_STAGE_VERTEX_BIT, 0U, (uint32_t)sizeof(rmj_vk_object_pc) };
        VkPipelineLayoutCreateInfo h_pl = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
            .setLayoutCount = 4U, .pSetLayouts = h_sets,
            .pushConstantRangeCount = 1U, .pPushConstantRanges = &h_pcr
        };
        if (vkCreatePipelineLayout(vk->device, &h_pl, NULL, &ctx->human_pipe_layout) != VK_SUCCESS) goto fail;

        VkShaderModule sv = VK_NULL_HANDLE, ssv = VK_NULL_HANDLE, skf = VK_NULL_HANDLE, eyf = VK_NULL_HANDLE;
        if (!rmj_result_is_ok(hum_create_sm(vk, desc->skinned_vert_spv, desc->skinned_vert_spv_size, &sv)) ||
            !rmj_result_is_ok(hum_create_sm(vk, desc->skinned_shadow_vert_spv, desc->skinned_shadow_vert_spv_size, &ssv)) ||
            !rmj_result_is_ok(hum_create_sm(vk, desc->skin_frag_spv, desc->skin_frag_spv_size, &skf)) ||
            !rmj_result_is_ok(hum_create_sm(vk, desc->eye_frag_spv, desc->eye_frag_spv_size, &eyf))) {
            if (sv) vkDestroyShaderModule(vk->device, sv, NULL);
            if (ssv) vkDestroyShaderModule(vk->device, ssv, NULL);
            if (skf) vkDestroyShaderModule(vk->device, skf, NULL);
            if (eyf) vkDestroyShaderModule(vk->device, eyf, NULL);
            goto fail;
        }

        VkVertexInputBindingDescription vbind = { 0U, sizeof(rmj_vertex), VK_VERTEX_INPUT_RATE_VERTEX };
        VkVertexInputAttributeDescription vattrs[8] = {
            { 0U, 0U, VK_FORMAT_R32G32B32_SFLOAT,    (uint32_t)offsetof(rmj_vertex, pos) },
            { 1U, 0U, VK_FORMAT_R32G32B32_SFLOAT,    (uint32_t)offsetof(rmj_vertex, normal) },
            { 2U, 0U, VK_FORMAT_R32G32B32A32_SFLOAT, (uint32_t)offsetof(rmj_vertex, tangent) },
            { 3U, 0U, VK_FORMAT_R32G32_SFLOAT,       (uint32_t)offsetof(rmj_vertex, uv) },
            { 4U, 0U, VK_FORMAT_R32G32_SFLOAT,       (uint32_t)offsetof(rmj_vertex, uv1) },
            { 5U, 0U, VK_FORMAT_R32G32B32A32_SFLOAT, (uint32_t)offsetof(rmj_vertex, color) },
            { 6U, 0U, VK_FORMAT_R16G16B16A16_UINT,   (uint32_t)offsetof(rmj_vertex, joints) },
            { 7U, 0U, VK_FORMAT_R32G32B32A32_SFLOAT, (uint32_t)offsetof(rmj_vertex, weights) }
        };
        VkVertexInputAttributeDescription sh_attrs[3] = { vattrs[0], vattrs[6], vattrs[7] };

        VkPipelineVertexInputStateCreateInfo sh_vi = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO,
            .vertexBindingDescriptionCount = 1U, .pVertexBindingDescriptions = &vbind,
            .vertexAttributeDescriptionCount = 3U, .pVertexAttributeDescriptions = sh_attrs
        };
        VkPipelineVertexInputStateCreateInfo h_vi = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO,
            .vertexBindingDescriptionCount = 1U, .pVertexBindingDescriptions = &vbind,
            .vertexAttributeDescriptionCount = 8U, .pVertexAttributeDescriptions = vattrs
        };
        VkPipelineInputAssemblyStateCreateInfo ia = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO,
            .topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST
        };
        VkDynamicState dyn_s[2] = { VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR };
        VkPipelineDynamicStateCreateInfo dyn = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO,
            .dynamicStateCount = 2U, .pDynamicStates = dyn_s
        };
        VkPipelineViewportStateCreateInfo vp = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO,
            .viewportCount = 1U, .scissorCount = 1U
        };
        VkPipelineMultisampleStateCreateInfo ms = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO,
            .rasterizationSamples = VK_SAMPLE_COUNT_1_BIT
        };

        VkPipelineShaderStageCreateInfo sh_st = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
            .stage = VK_SHADER_STAGE_VERTEX_BIT, .module = ssv, .pName = "main"
        };
        VkPipelineRasterizationStateCreateInfo sh_rs = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO,
            .polygonMode = VK_POLYGON_MODE_FILL, .cullMode = VK_CULL_MODE_NONE,
            .frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE,
            .depthBiasEnable = VK_TRUE, .depthBiasConstantFactor = 1.5f, .depthBiasSlopeFactor = 1.75f,
            .lineWidth = 1.0f
        };
        VkPipelineDepthStencilStateCreateInfo sh_ds = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO,
            .depthTestEnable = VK_TRUE, .depthWriteEnable = VK_TRUE,
            .depthCompareOp = VK_COMPARE_OP_LESS_OR_EQUAL
        };
        VkGraphicsPipelineCreateInfo sh_gp = {
            .sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO,
            .stageCount = 1U, .pStages = &sh_st, .pVertexInputState = &sh_vi,
            .pInputAssemblyState = &ia, .pViewportState = &vp, .pRasterizationState = &sh_rs,
            .pMultisampleState = &ms, .pDepthStencilState = &sh_ds, .pDynamicState = &dyn,
            .layout = ctx->skinned_shadow_layout, .renderPass = vk->pipe.shadow_rp
        };

        VkPipelineRasterizationStateCreateInfo h_rs = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO,
            .polygonMode = VK_POLYGON_MODE_FILL, .cullMode = VK_CULL_MODE_NONE,
            .frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE, .lineWidth = 1.0f
        };
        VkPipelineDepthStencilStateCreateInfo h_ds = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO,
            .depthTestEnable = VK_TRUE, .depthWriteEnable = VK_TRUE,
            .depthCompareOp = VK_COMPARE_OP_GREATER_OR_EQUAL
        };
        VkPipelineColorBlendAttachmentState cb_att = {
            .colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                              VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT
        };
        VkPipelineColorBlendStateCreateInfo cb = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO,
            .attachmentCount = 1U, .pAttachments = &cb_att
        };
        VkPipelineShaderStageCreateInfo sk_st[2] = {
            { .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
              .stage = VK_SHADER_STAGE_VERTEX_BIT, .module = sv, .pName = "main" },
            { .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
              .stage = VK_SHADER_STAGE_FRAGMENT_BIT, .module = skf, .pName = "main" }
        };
        VkGraphicsPipelineCreateInfo sk_gp = {
            .sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO,
            .stageCount = 2U, .pStages = sk_st, .pVertexInputState = &h_vi,
            .pInputAssemblyState = &ia, .pViewportState = &vp, .pRasterizationState = &h_rs,
            .pMultisampleState = &ms, .pDepthStencilState = &h_ds, .pColorBlendState = &cb,
            .pDynamicState = &dyn, .layout = ctx->human_pipe_layout, .renderPass = vk->pipe.main_rp
        };
        VkPipelineShaderStageCreateInfo ey_st[2] = {
            sk_st[0],
            { .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
              .stage = VK_SHADER_STAGE_FRAGMENT_BIT, .module = eyf, .pName = "main" }
        };
        VkGraphicsPipelineCreateInfo ey_gp = sk_gp;
        ey_gp.pStages = ey_st;

        VkResult r0 = vkCreateGraphicsPipelines(vk->device, VK_NULL_HANDLE, 1U, &sh_gp, NULL, &ctx->skinned_shadow_pipe);
        VkResult r1 = vkCreateGraphicsPipelines(vk->device, VK_NULL_HANDLE, 1U, &sk_gp, NULL, &ctx->skin_pipe);
        VkResult r2 = vkCreateGraphicsPipelines(vk->device, VK_NULL_HANDLE, 1U, &ey_gp, NULL, &ctx->eye_pipe);
        vkDestroyShaderModule(vk->device, sv, NULL);
        vkDestroyShaderModule(vk->device, ssv, NULL);
        vkDestroyShaderModule(vk->device, skf, NULL);
        vkDestroyShaderModule(vk->device, eyf, NULL);
        if (r0 != VK_SUCCESS || r1 != VK_SUCCESS || r2 != VK_SUCCESS) goto fail;
    }

    /* 4. Optional GPU Hair Tessellation pipeline (requires tessellationShader device feature) */
    if (vk->caps.has_tessellation &&
        valid_spv(desc->hair_vert_spv, desc->hair_vert_spv_size) &&
        valid_spv(desc->hair_tesc_spv, desc->hair_tesc_spv_size) &&
        valid_spv(desc->hair_tese_spv, desc->hair_tese_spv_size) &&
        valid_spv(desc->hair_frag_spv, desc->hair_frag_spv_size)) {
        VkDescriptorSetLayoutBinding h0b[2] = {
            { 0U, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1U,
              VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_TESSELLATION_EVALUATION_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, NULL },
            { 1U, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1U, VK_SHADER_STAGE_FRAGMENT_BIT, NULL }
        };
        VkDescriptorSetLayoutCreateInfo h0d = {
            .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
            .bindingCount = 2U, .pBindings = h0b
        };
        if (vkCreateDescriptorSetLayout(vk->device, &h0d, NULL, &ctx->hair_set0_layout) != VK_SUCCESS) goto fail;

        VkDescriptorSetLayout hair_sets[3] = {
            ctx->hair_set0_layout, ctx->human_set1_layout, ctx->human_set2_layout
        };
        VkPushConstantRange hair_pcr = {
            VK_SHADER_STAGE_TESSELLATION_CONTROL_BIT | VK_SHADER_STAGE_TESSELLATION_EVALUATION_BIT,
            0U, (uint32_t)sizeof(hair_push_const)
        };
        VkPipelineLayoutCreateInfo hair_pl = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
            .setLayoutCount = 3U, .pSetLayouts = hair_sets,
            .pushConstantRangeCount = 1U, .pPushConstantRanges = &hair_pcr
        };
        if (vkCreatePipelineLayout(vk->device, &hair_pl, NULL, &ctx->hair_pipe_layout) != VK_SUCCESS) goto fail;

        VkShaderModule hv = VK_NULL_HANDLE, htc = VK_NULL_HANDLE, hte = VK_NULL_HANDLE, hf = VK_NULL_HANDLE;
        if (!rmj_result_is_ok(hum_create_sm(vk, desc->hair_vert_spv, desc->hair_vert_spv_size, &hv)) ||
            !rmj_result_is_ok(hum_create_sm(vk, desc->hair_tesc_spv, desc->hair_tesc_spv_size, &htc)) ||
            !rmj_result_is_ok(hum_create_sm(vk, desc->hair_tese_spv, desc->hair_tese_spv_size, &hte)) ||
            !rmj_result_is_ok(hum_create_sm(vk, desc->hair_frag_spv, desc->hair_frag_spv_size, &hf))) {
            if (hv) vkDestroyShaderModule(vk->device, hv, NULL);
            if (htc) vkDestroyShaderModule(vk->device, htc, NULL);
            if (hte) vkDestroyShaderModule(vk->device, hte, NULL);
            if (hf) vkDestroyShaderModule(vk->device, hf, NULL);
            goto fail;
        }

        VkVertexInputBindingDescription hbind = { 0U, sizeof(hair_patch_vert), VK_VERTEX_INPUT_RATE_VERTEX };
        VkVertexInputAttributeDescription hattrs[2] = {
            { 0U, 0U, VK_FORMAT_R32G32B32A32_SFLOAT, (uint32_t)offsetof(hair_patch_vert, cp_radius) },
            { 1U, 0U, VK_FORMAT_R32G32_SFLOAT,       (uint32_t)offsetof(hair_patch_vert, root_uv) }
        };
        VkPipelineVertexInputStateCreateInfo hvi = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO,
            .vertexBindingDescriptionCount = 1U, .pVertexBindingDescriptions = &hbind,
            .vertexAttributeDescriptionCount = 2U, .pVertexAttributeDescriptions = hattrs
        };
        VkPipelineInputAssemblyStateCreateInfo hia = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO,
            .topology = VK_PRIMITIVE_TOPOLOGY_PATCH_LIST
        };
        VkPipelineTessellationStateCreateInfo tess = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_TESSELLATION_STATE_CREATE_INFO,
            .patchControlPoints = 4U
        };
        VkDynamicState dyn_s[2] = { VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR };
        VkPipelineDynamicStateCreateInfo dyn = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO,
            .dynamicStateCount = 2U, .pDynamicStates = dyn_s
        };
        VkPipelineViewportStateCreateInfo vp = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO,
            .viewportCount = 1U, .scissorCount = 1U
        };
        VkPipelineMultisampleStateCreateInfo ms = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO,
            .rasterizationSamples = VK_SAMPLE_COUNT_1_BIT
        };
        VkPipelineRasterizationStateCreateInfo rs = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO,
            .polygonMode = VK_POLYGON_MODE_FILL, .cullMode = VK_CULL_MODE_NONE,
            .frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE, .lineWidth = 1.0f
        };
        VkPipelineDepthStencilStateCreateInfo ds = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO,
            .depthTestEnable = VK_TRUE, .depthWriteEnable = VK_TRUE,
            .depthCompareOp = VK_COMPARE_OP_GREATER_OR_EQUAL
        };
        VkPipelineColorBlendAttachmentState cb_att = {
            .blendEnable = VK_TRUE,
            .srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA,
            .dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA,
            .colorBlendOp = VK_BLEND_OP_ADD,
            .srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE,
            .dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA,
            .alphaBlendOp = VK_BLEND_OP_ADD,
            .colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                              VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT
        };
        VkPipelineColorBlendStateCreateInfo cb = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO,
            .attachmentCount = 1U, .pAttachments = &cb_att
        };
        VkPipelineShaderStageCreateInfo hst[4] = {
            { .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
              .stage = VK_SHADER_STAGE_VERTEX_BIT, .module = hv, .pName = "main" },
            { .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
              .stage = VK_SHADER_STAGE_TESSELLATION_CONTROL_BIT, .module = htc, .pName = "main" },
            { .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
              .stage = VK_SHADER_STAGE_TESSELLATION_EVALUATION_BIT, .module = hte, .pName = "main" },
            { .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
              .stage = VK_SHADER_STAGE_FRAGMENT_BIT, .module = hf, .pName = "main" }
        };
        VkGraphicsPipelineCreateInfo hgp = {
            .sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO,
            .stageCount = 4U, .pStages = hst, .pVertexInputState = &hvi,
            .pInputAssemblyState = &hia, .pTessellationState = &tess,
            .pViewportState = &vp, .pRasterizationState = &rs, .pMultisampleState = &ms,
            .pDepthStencilState = &ds, .pColorBlendState = &cb, .pDynamicState = &dyn,
            .layout = ctx->hair_pipe_layout, .renderPass = vk->pipe.main_rp
        };
        VkResult vr = vkCreateGraphicsPipelines(vk->device, VK_NULL_HANDLE, 1U, &hgp, NULL, &ctx->hair_pipe);
        vkDestroyShaderModule(vk->device, hv, NULL);
        vkDestroyShaderModule(vk->device, htc, NULL);
        vkDestroyShaderModule(vk->device, hte, NULL);
        vkDestroyShaderModule(vk->device, hf, NULL);
        if (vr != VK_SUCCESS) goto fail;
        ctx->has_hair_tess = true;
    }

    /* 5. Shared Frame UBO + set0 + hair_set0 + static_set1 */
    {
        if (!rmj_result_is_ok(hum_create_buf(vk, sizeof(rmj_vk_frame_ubo), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
                                             VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                                             &ctx->frame_ubo_buf, &ctx->frame_ubo_mem))) goto fail;
        VkDescriptorPoolSize ps[3] = {
            { VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 2U },
            { VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 2U },
            { VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, 1U }
        };
        VkDescriptorPoolCreateInfo dpci = {
            .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
            .maxSets = 3U, .poolSizeCount = 3U, .pPoolSizes = ps
        };
        if (vkCreateDescriptorPool(vk->device, &dpci, NULL, &ctx->frame_desc_pool) != VK_SUCCESS) goto fail;
        VkDescriptorSetLayout ls[3] = {
            vk->pipe.set0_layout, vk->pipe.set1_layout,
            ctx->has_hair_tess ? ctx->hair_set0_layout : vk->pipe.set0_layout
        };
        VkDescriptorSet sets[3] = { VK_NULL_HANDLE, VK_NULL_HANDLE, VK_NULL_HANDLE };
        VkDescriptorSetAllocateInfo dsai = {
            .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
            .descriptorPool = ctx->frame_desc_pool,
            .descriptorSetCount = ctx->has_hair_tess ? 3U : 2U,
            .pSetLayouts = ls
        };
        if (vkAllocateDescriptorSets(vk->device, &dsai, sets) != VK_SUCCESS) goto fail;
        ctx->set0 = sets[0];
        ctx->static_set1 = sets[1];
        if (ctx->has_hair_tess) ctx->hair_set0 = sets[2];

        VkDescriptorBufferInfo fbi = { ctx->frame_ubo_buf, 0, sizeof(rmj_vk_frame_ubo) };
        VkDescriptorImageInfo sii = { vk->pipe.shadow_sampler, vk->pipe.shadow_array_view, VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL };
        VkWriteDescriptorSet ws[4];
        memset(ws, 0, sizeof(ws));
        ws[0].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        ws[0].dstSet = ctx->set0; ws[0].dstBinding = 0U; ws[0].descriptorCount = 1U;
        ws[0].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER; ws[0].pBufferInfo = &fbi;
        ws[1].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        ws[1].dstSet = ctx->set0; ws[1].dstBinding = 1U; ws[1].descriptorCount = 1U;
        ws[1].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER; ws[1].pImageInfo = &sii;
        uint32_t wcnt = 2U;
        if (ctx->has_hair_tess) {
            ws[2] = ws[0]; ws[2].dstSet = ctx->hair_set0;
            ws[3] = ws[1]; ws[3].dstSet = ctx->hair_set0;
            wcnt = 4U;
        }
        vkUpdateDescriptorSets(vk->device, wcnt, ws, 0U, NULL);

        if (!rmj_result_is_ok(hum_ensure_static_ubo_cap(ctx, 16U))) goto fail;
    }

    RMJ_LOGI("vk_human", "Digital Human pipeline ready (hair_tess=%d)", (int)ctx->has_hair_tess);
    *out_ctx = ctx;
    return RMJ_OK;

fail:
    rmj_vk_human_destroy(ctx);
    return RMJ_ERR_INTERNAL;
}

void rmj_vk_human_destroy_mesh(rmj_vk_human_ctx* ctx, rmj_vk_human_mesh* mesh) {
    if (!ctx || !mesh || !ctx->vk) return;
    rmj_vk_backend* vk = ctx->vk;
    if (vk->device != VK_NULL_HANDLE) {
        (void)vkDeviceWaitIdle(vk->device);
        hum_destroy_buf(vk, &mesh->mat_ubo_buf, &mesh->mat_ubo_mem);
        hum_destroy_buf(vk, &mesh->bone_buf, &mesh->bone_mem);
        hum_destroy_buf(vk, &mesh->morph_weight_buf, &mesh->morph_weight_mem);
        hum_destroy_buf(vk, &mesh->csr_delta_buf, &mesh->csr_delta_mem);
        hum_destroy_buf(vk, &mesh->csr_range_buf, &mesh->csr_range_mem);
        hum_destroy_buf(vk, &mesh->ibo, &mesh->ibo_mem);
        hum_destroy_buf(vk, &mesh->deformed_vbo, &mesh->deformed_vbo_mem);
        hum_destroy_buf(vk, &mesh->base_vbo, &mesh->base_vbo_mem);
        if (mesh->desc_pool) vkDestroyDescriptorPool(vk->device, mesh->desc_pool, NULL);
    }
    rmj_free_aligned(vk->alloc, mesh, sizeof(*mesh), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
}

rmj_result rmj_vk_human_upload_mesh(
    rmj_vk_human_ctx* ctx,
    const rmj_mesh_payload* mesh,
    const rmj_morph_bank* morph_bank,
    rmj_u32 max_bones,
    rmj_vk_human_mesh** out_mesh
) {
    if (!ctx || !mesh || !out_mesh || !mesh->vertices || !mesh->indices ||
        mesh->vertex_count == 0U || mesh->index_count == 0U || (mesh->index_count % 3U) != 0U) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_mesh = NULL;
    rmj_vk_backend* vk = ctx->vk;
    rmj_u32 vc = mesh->vertex_count;
    rmj_u32 ic = mesh->index_count;
    rmj_u32 mbones = max_bones ? max_bones : 1U;
    if (mbones > 4096U) return RMJ_ERR_CAPACITY;
    if (morph_bank && rmj_morph_bank_vertex_count(morph_bank) != vc) return RMJ_ERR_INVALID_ARG;

    rmj_vk_human_mesh* gm = (rmj_vk_human_mesh*)rmj_alloc_aligned(
        vk->alloc, sizeof(*gm), _Alignof(rmj_vk_human_mesh), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    if (!gm) return RMJ_ERR_OUT_OF_MEMORY;
    memset(gm, 0, sizeof(*gm));
    gm->vertex_count = vc;
    gm->index_count = ic;
    gm->max_bones = mbones;

    VkDeviceSize vb_bytes = (VkDeviceSize)vc * (VkDeviceSize)sizeof(rmj_vertex);
    VkDeviceSize ib_bytes = (VkDeviceSize)ic * (VkDeviceSize)sizeof(rmj_u32);
    gm->bone_bytes = (VkDeviceSize)sizeof(rmj_vec4) + (VkDeviceSize)mbones * (VkDeviceSize)sizeof(rmj_mat4);

    if (!rmj_result_is_ok(hum_create_buf(vk, vb_bytes,
            VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
            VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, &gm->base_vbo, &gm->base_vbo_mem)) ||
        !rmj_result_is_ok(hum_create_buf(vk, vb_bytes,
            VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
            VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, &gm->deformed_vbo, &gm->deformed_vbo_mem)) ||
        !rmj_result_is_ok(hum_create_buf(vk, ib_bytes,
            VK_BUFFER_USAGE_INDEX_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
            VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, &gm->ibo, &gm->ibo_mem)) ||
        !rmj_result_is_ok(hum_create_buf(vk, gm->bone_bytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, &gm->bone_buf, &gm->bone_mem)) ||
        !rmj_result_is_ok(hum_create_buf(vk, 64U, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, &gm->mat_ubo_buf, &gm->mat_ubo_mem))) {
        rmj_vk_human_destroy_mesh(ctx, gm);
        return RMJ_ERR_INTERNAL;
    }

    if (!rmj_result_is_ok(hum_upload_via_staging(vk, mesh->vertices, vb_bytes, gm->base_vbo)) ||
        !rmj_result_is_ok(hum_upload_via_staging(vk, mesh->indices, ib_bytes, gm->ibo))) {
        rmj_vk_human_destroy_mesh(ctx, gm);
        return RMJ_ERR_INTERNAL;
    }

    /* Init bone buffer to identity palette with count = 0 */
    memset(gm->bone_mem.mapped, 0, (rmj_usize)gm->bone_bytes);

    /* Convert sparse morph bank into per-vertex CSR buffers for race-free compute evaluation. */
    rmj_u32 tcnt = morph_bank ? rmj_morph_bank_target_count(morph_bank) : 0U;
    rmj_u32 dtotal = morph_bank ? rmj_morph_bank_delta_total(morph_bank) : 0U;
    if (morph_bank && tcnt > 0U) {
        csr_range_u32* ranges = (csr_range_u32*)rmj_alloc_aligned(
            vk->alloc, sizeof(csr_range_u32) * (rmj_usize)vc, _Alignof(csr_range_u32),
            RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
        rmj_u32* cursors = (rmj_u32*)rmj_alloc_aligned(
            vk->alloc, sizeof(rmj_u32) * (rmj_usize)vc, _Alignof(rmj_u32),
            RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
        rmj_u32 dalloc = dtotal ? dtotal : 1U;
        csr_delta_gpu* gpu_deltas = (csr_delta_gpu*)rmj_alloc_aligned(
            vk->alloc, sizeof(csr_delta_gpu) * (rmj_usize)dalloc, _Alignof(csr_delta_gpu),
            RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
        if (!ranges || !cursors || !gpu_deltas) {
            if (ranges) rmj_free_aligned(vk->alloc, ranges, sizeof(csr_range_u32) * (rmj_usize)vc, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
            if (cursors) rmj_free_aligned(vk->alloc, cursors, sizeof(rmj_u32) * (rmj_usize)vc, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
            if (gpu_deltas) rmj_free_aligned(vk->alloc, gpu_deltas, sizeof(csr_delta_gpu) * (rmj_usize)dalloc, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
            rmj_vk_human_destroy_mesh(ctx, gm);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        memset(ranges, 0, sizeof(csr_range_u32) * (rmj_usize)vc);
        memset(gpu_deltas, 0, sizeof(csr_delta_gpu) * (rmj_usize)dalloc);

        const rmj_morph_delta* src_deltas = rmj_morph_bank_deltas(morph_bank);
        for (rmj_u32 ti = 0U; ti < tcnt; ++ti) {
            rmj_u32 off = rmj_morph_bank_target_delta_offset(morph_bank, ti);
            rmj_u32 cnt = rmj_morph_bank_target_delta_count(morph_bank, ti);
            for (rmj_u32 k = 0U; k < cnt; ++k) {
                rmj_u32 v = src_deltas[off + k].vertex_index;
                if (v < vc) ranges[v].count++;
            }
        }
        rmj_u32 run = 0U;
        for (rmj_u32 v = 0U; v < vc; ++v) {
            ranges[v].offset = run;
            cursors[v] = run;
            run += ranges[v].count;
        }
        for (rmj_u32 ti = 0U; ti < tcnt; ++ti) {
            rmj_u32 off = rmj_morph_bank_target_delta_offset(morph_bank, ti);
            rmj_u32 cnt = rmj_morph_bank_target_delta_count(morph_bank, ti);
            float tidx_bits = 0.0f;
            memcpy(&tidx_bits, &ti, sizeof(tidx_bits));
            for (rmj_u32 k = 0U; k < cnt; ++k) {
                const rmj_morph_delta* d = &src_deltas[off + k];
                if (d->vertex_index < vc) {
                    rmj_u32 slot = cursors[d->vertex_index]++;
                    gpu_deltas[slot].dp_tidx = rmj_v4(d->delta_pos.x, d->delta_pos.y, d->delta_pos.z, tidx_bits);
                    gpu_deltas[slot].dn_pad  = rmj_v4(d->delta_normal.x, d->delta_normal.y, d->delta_normal.z, 0.0f);
                    gpu_deltas[slot].dt_pad  = rmj_v4(d->delta_tangent.x, d->delta_tangent.y, d->delta_tangent.z, 0.0f);
                }
            }
        }

        VkDeviceSize rb = (VkDeviceSize)vc * (VkDeviceSize)sizeof(csr_range_u32);
        VkDeviceSize db = (VkDeviceSize)dalloc * (VkDeviceSize)sizeof(csr_delta_gpu);
        VkDeviceSize wb = (VkDeviceSize)tcnt * (VkDeviceSize)sizeof(rmj_f32);
        rmj_result br = RMJ_OK;
        if (!rmj_result_is_ok(hum_create_buf(vk, rb, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, &gm->csr_range_buf, &gm->csr_range_mem)) ||
            !rmj_result_is_ok(hum_create_buf(vk, db, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, &gm->csr_delta_buf, &gm->csr_delta_mem)) ||
            !rmj_result_is_ok(hum_create_buf(vk, wb, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
                VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, &gm->morph_weight_buf, &gm->morph_weight_mem)) ||
            !rmj_result_is_ok(hum_upload_via_staging(vk, ranges, rb, gm->csr_range_buf)) ||
            !rmj_result_is_ok(hum_upload_via_staging(vk, gpu_deltas, db, gm->csr_delta_buf))) {
            br = RMJ_ERR_INTERNAL;
        }
        rmj_free_aligned(vk->alloc, ranges, sizeof(csr_range_u32) * (rmj_usize)vc, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
        rmj_free_aligned(vk->alloc, cursors, sizeof(rmj_u32) * (rmj_usize)vc, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
        rmj_free_aligned(vk->alloc, gpu_deltas, sizeof(csr_delta_gpu) * (rmj_usize)dalloc, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
        if (!rmj_result_is_ok(br)) {
            rmj_vk_human_destroy_mesh(ctx, gm);
            return br;
        }
        memset(gm->morph_weight_mem.mapped, 0, (rmj_usize)wb);
        gm->has_morph = true;
        gm->morph_target_count = tcnt;
        gm->morph_delta_total = dtotal;
    }

    /* Per-mesh descriptor pool (morph set + bone set + shadow bone set + mat set1 + tex set2) */
    VkDescriptorPoolSize ps[3] = {
        { VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, gm->has_morph ? 7U : 2U },
        { VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1U },
        { VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 3U }
    };
    VkDescriptorPoolCreateInfo dpci = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
        .maxSets = gm->has_morph ? 5U : 4U,
        .poolSizeCount = 3U, .pPoolSizes = ps
    };
    if (vkCreateDescriptorPool(vk->device, &dpci, NULL, &gm->desc_pool) != VK_SUCCESS) {
        rmj_vk_human_destroy_mesh(ctx, gm);
        return RMJ_ERR_INTERNAL;
    }
    VkDescriptorSetLayout layouts[5] = {
        ctx->bone_set_layout, ctx->bone_set_layout, ctx->human_set1_layout, ctx->human_set2_layout, ctx->morph_set_layout
    };
    VkDescriptorSet out_sets[5] = { VK_NULL_HANDLE };
    VkDescriptorSetAllocateInfo dsai = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
        .descriptorPool = gm->desc_pool,
        .descriptorSetCount = gm->has_morph ? 5U : 4U,
        .pSetLayouts = layouts
    };
    if (vkAllocateDescriptorSets(vk->device, &dsai, out_sets) != VK_SUCCESS) {
        rmj_vk_human_destroy_mesh(ctx, gm);
        return RMJ_ERR_INTERNAL;
    }
    gm->bone_set = out_sets[0];
    gm->shadow_bone_set = out_sets[1];
    gm->mat_set1 = out_sets[2];
    gm->tex_set2 = out_sets[3];
    if (gm->has_morph) gm->morph_set = out_sets[4];

    VkDescriptorBufferInfo bone_bi = { gm->bone_buf, 0, gm->bone_bytes };
    VkDescriptorBufferInfo mat_bi  = { gm->mat_ubo_buf, 0, 64U };
    const rmj_vk_gpu_tex* ws = &vk->pipe.textures[vk->pipe.default_white_srgb.handle.index];
    const rmj_vk_gpu_tex* nu = &vk->pipe.textures[vk->pipe.default_normal_unorm.handle.index];
    const rmj_vk_gpu_tex* wu = &vk->pipe.textures[vk->pipe.default_white_unorm.handle.index];
    VkDescriptorImageInfo ti[3] = {
        { ws->sampler, ws->view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL },
        { nu->sampler, nu->view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL },
        { wu->sampler, wu->view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL }
    };
    VkWriteDescriptorSet writes[11];
    memset(writes, 0, sizeof(writes));
    uint32_t wc = 0U;
    writes[wc++] = (VkWriteDescriptorSet){
        .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, .dstSet = gm->bone_set, .dstBinding = 0U,
        .descriptorCount = 1U, .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, .pBufferInfo = &bone_bi
    };
    writes[wc++] = (VkWriteDescriptorSet){
        .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, .dstSet = gm->shadow_bone_set, .dstBinding = 0U,
        .descriptorCount = 1U, .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, .pBufferInfo = &bone_bi
    };
    writes[wc++] = (VkWriteDescriptorSet){
        .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, .dstSet = gm->mat_set1, .dstBinding = 0U,
        .descriptorCount = 1U, .descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, .pBufferInfo = &mat_bi
    };
    for (uint32_t b = 0U; b < 3U; ++b) {
        writes[wc++] = (VkWriteDescriptorSet){
            .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, .dstSet = gm->tex_set2, .dstBinding = b,
            .descriptorCount = 1U, .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, .pImageInfo = &ti[b]
        };
    }
    VkDescriptorBufferInfo mbi[5];
    if (gm->has_morph) {
        mbi[0] = (VkDescriptorBufferInfo){ gm->base_vbo, 0, vb_bytes };
        mbi[1] = (VkDescriptorBufferInfo){ gm->deformed_vbo, 0, vb_bytes };
        mbi[2] = (VkDescriptorBufferInfo){ gm->csr_range_buf, 0, (VkDeviceSize)vc * (VkDeviceSize)sizeof(csr_range_u32) };
        mbi[3] = (VkDescriptorBufferInfo){ gm->csr_delta_buf, 0, (VkDeviceSize)(dtotal ? dtotal : 1U) * (VkDeviceSize)sizeof(csr_delta_gpu) };
        mbi[4] = (VkDescriptorBufferInfo){ gm->morph_weight_buf, 0, (VkDeviceSize)tcnt * (VkDeviceSize)sizeof(rmj_f32) };
        for (uint32_t i = 0U; i < 5U; ++i) {
            writes[wc++] = (VkWriteDescriptorSet){
                .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, .dstSet = gm->morph_set, .dstBinding = i,
                .descriptorCount = 1U, .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, .pBufferInfo = &mbi[i]
            };
        }
    }
    vkUpdateDescriptorSets(vk->device, wc, writes, 0U, NULL);
    *out_mesh = gm;
    return RMJ_OK;
}

rmj_result rmj_vk_human_update_mesh_vertices(
    rmj_vk_human_ctx* ctx,
    rmj_vk_human_mesh* mesh,
    const rmj_vertex* verts,
    rmj_u32 vertex_count
) {
    if (!ctx || !mesh || !verts || vertex_count != mesh->vertex_count) return RMJ_ERR_INVALID_ARG;
    (void)hum_wait_backend_frames(ctx->vk);
    return hum_upload_via_staging(ctx->vk, verts,
                                  (VkDeviceSize)vertex_count * (VkDeviceSize)sizeof(rmj_vertex),
                                  mesh->base_vbo);
}

rmj_result rmj_vk_human_readback_deformed_vertices(
    rmj_vk_human_ctx* ctx,
    const rmj_vk_human_mesh* mesh,
    rmj_vertex* out_verts,
    rmj_u32 vertex_cap
) {
    if (!ctx || !mesh || !out_verts || vertex_cap < mesh->vertex_count || !mesh->has_morph) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_vk_backend* vk = ctx->vk;
    VkDeviceSize bytes = (VkDeviceSize)mesh->vertex_count * (VkDeviceSize)sizeof(rmj_vertex);
    VkBuffer rb = VK_NULL_HANDLE;
    rmj_vk_mem_alloc rm;
    rmj_result r = hum_create_buf(vk, bytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                                  VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                                  &rb, &rm);
    if (!rmj_result_is_ok(r)) return r;

    (void)hum_wait_backend_frames(vk);
    VkCommandBuffer cmd = vk->pipe.upload_cmd_buf;
    (void)vkResetCommandBuffer(cmd, 0U);
    VkCommandBufferBeginInfo cbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    if (vkBeginCommandBuffer(cmd, &cbi) != VK_SUCCESS) {
        hum_destroy_buf(vk, &rb, &rm);
        return RMJ_ERR_INTERNAL;
    }
    VkBufferCopy cpy = { 0, 0, bytes };
    vkCmdCopyBuffer(cmd, mesh->deformed_vbo, rb, 1U, &cpy);
    hum_buf_barrier(cmd, rb, bytes, VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_HOST_READ_BIT,
                    VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT);
    if (vkEndCommandBuffer(cmd) != VK_SUCCESS) {
        hum_destroy_buf(vk, &rb, &rm);
        return RMJ_ERR_INTERNAL;
    }
    (void)vkResetFences(vk->device, 1U, &vk->pipe.upload_fence);
    VkSubmitInfo si = {
        .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
        .commandBufferCount = 1U, .pCommandBuffers = &cmd
    };
    if (vkQueueSubmit(vk->graphics_queue, 1U, &si, vk->pipe.upload_fence) != VK_SUCCESS ||
        vkWaitForFences(vk->device, 1U, &vk->pipe.upload_fence, VK_TRUE, UINT64_MAX) != VK_SUCCESS) {
        hum_destroy_buf(vk, &rb, &rm);
        return RMJ_ERR_INTERNAL;
    }
    memcpy(out_verts, rm.mapped, (rmj_usize)bytes);
    hum_destroy_buf(vk, &rb, &rm);
    return RMJ_OK;
}

static rmj_u32 count_hair_patches(const rmj_u32* offsets, rmj_u32 strand_count) {
    rmj_u32 total = 0U;
    for (rmj_u32 s = 0U; s < strand_count; ++s) {
        rmj_u32 n = offsets[s + 1U] - offsets[s];
        if (n >= 2U) total += (n - 1U);
    }
    return total;
}

static void build_hair_patches(const rmj_u32* offsets, rmj_u32 strand_count,
                               const rmj_vec4* cps, hair_patch_vert* out_verts) {
    rmj_u32 w = 0U;
    for (rmj_u32 s = 0U; s < strand_count; ++s) {
        rmj_u32 start = offsets[s];
        rmj_u32 end = offsets[s + 1U];
        rmj_u32 n = end - start;
        if (n < 2U) continue;
        float u_root = (strand_count > 1U) ? ((float)s / (float)(strand_count - 1U)) : 0.5f;
        for (rmj_u32 k = 0U; k + 1U < n; ++k) {
            rmj_vec4 p1 = cps[start + k];
            rmj_vec4 p2 = cps[start + k + 1U];
            rmj_vec4 p0 = (k > 0U) ? cps[start + k - 1U] :
                rmj_v4(2.0f * p1.x - p2.x, 2.0f * p1.y - p2.y, 2.0f * p1.z - p2.z, p1.w);
            rmj_vec4 p3 = (k + 2U < n) ? cps[start + k + 2U] :
                rmj_v4(2.0f * p2.x - p1.x, 2.0f * p2.y - p1.y, 2.0f * p2.z - p1.z, p2.w);
            float v0 = (float)k / (float)(n - 1U);
            float v1 = (float)(k + 1U) / (float)(n - 1U);
            out_verts[w++] = (hair_patch_vert){ p0, rmj_v2(u_root, v0), rmj_v2(0.0f, 0.0f) };
            out_verts[w++] = (hair_patch_vert){ p1, rmj_v2(u_root, v0), rmj_v2(0.0f, 0.0f) };
            out_verts[w++] = (hair_patch_vert){ p2, rmj_v2(u_root, v1), rmj_v2(0.0f, 0.0f) };
            out_verts[w++] = (hair_patch_vert){ p3, rmj_v2(u_root, v1), rmj_v2(0.0f, 0.0f) };
        }
    }
}

void rmj_vk_human_destroy_groom(rmj_vk_human_ctx* ctx, rmj_vk_human_groom* groom) {
    if (!ctx || !groom || !ctx->vk) return;
    rmj_vk_backend* vk = ctx->vk;
    if (vk->device != VK_NULL_HANDLE) {
        (void)vkDeviceWaitIdle(vk->device);
        hum_destroy_buf(vk, &groom->hair_ubo_buf, &groom->hair_ubo_mem);
        hum_destroy_buf(vk, &groom->patch_vbo, &groom->patch_vbo_mem);
        if (groom->desc_pool) vkDestroyDescriptorPool(vk->device, groom->desc_pool, NULL);
    }
    if (groom->curve_offsets) {
        rmj_free_aligned(vk->alloc, groom->curve_offsets,
                         sizeof(rmj_u32) * (rmj_usize)(groom->strand_count + 1U),
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    }
    rmj_free_aligned(vk->alloc, groom, sizeof(*groom), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
}

rmj_result rmj_vk_human_upload_groom(
    rmj_vk_human_ctx* ctx,
    const rmj_groom_asset* groom,
    rmj_vk_human_groom** out_groom
) {
    if (!ctx || !groom || !out_groom) return RMJ_ERR_INVALID_ARG;
    *out_groom = NULL;
    rmj_vk_backend* vk = ctx->vk;
    rmj_u32 sc = rmj_groom_strand_count(groom);
    rmj_u32 pc = rmj_groom_point_count(groom);
    const rmj_u32* offs = rmj_groom_curve_offsets(groom);
    const rmj_vec4* cps = rmj_groom_control_points(groom);
    if (!sc || !offs || !cps) return RMJ_ERR_INVALID_ARG;

    rmj_u32 patch_cnt = count_hair_patches(offs, sc);
    if (patch_cnt == 0U) return RMJ_ERR_INVALID_ARG;

    rmj_vk_human_groom* gg = (rmj_vk_human_groom*)rmj_alloc_aligned(
        vk->alloc, sizeof(*gg), _Alignof(rmj_vk_human_groom), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    if (!gg) return RMJ_ERR_OUT_OF_MEMORY;
    memset(gg, 0, sizeof(*gg));
    gg->strand_count = sc;
    gg->point_count = pc;
    gg->patch_count = patch_cnt;
    gg->curve_offsets = (rmj_u32*)rmj_alloc_aligned(
        vk->alloc, sizeof(rmj_u32) * (rmj_usize)(sc + 1U), _Alignof(rmj_u32),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    if (!gg->curve_offsets) {
        rmj_vk_human_destroy_groom(ctx, gg);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memcpy(gg->curve_offsets, offs, sizeof(rmj_u32) * (rmj_usize)(sc + 1U));

    VkDeviceSize vb_bytes = (VkDeviceSize)patch_cnt * 4U * (VkDeviceSize)sizeof(hair_patch_vert);
    if (!rmj_result_is_ok(hum_create_buf(vk, vb_bytes, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
            &gg->patch_vbo, &gg->patch_vbo_mem)) ||
        !rmj_result_is_ok(hum_create_buf(vk, sizeof(rmj_hair_material_params), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
            &gg->hair_ubo_buf, &gg->hair_ubo_mem))) {
        rmj_vk_human_destroy_groom(ctx, gg);
        return RMJ_ERR_INTERNAL;
    }
    build_hair_patches(gg->curve_offsets, sc, cps, (hair_patch_vert*)gg->patch_vbo_mem.mapped);

    VkDescriptorPoolSize ps[2] = {
        { VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1U },
        { VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 3U }
    };
    VkDescriptorPoolCreateInfo dpci = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
        .maxSets = 2U, .poolSizeCount = 2U, .pPoolSizes = ps
    };
    if (vkCreateDescriptorPool(vk->device, &dpci, NULL, &gg->desc_pool) != VK_SUCCESS) {
        rmj_vk_human_destroy_groom(ctx, gg);
        return RMJ_ERR_INTERNAL;
    }
    VkDescriptorSetLayout ls[2] = { ctx->human_set1_layout, ctx->human_set2_layout };
    VkDescriptorSet out_sets[2] = { VK_NULL_HANDLE, VK_NULL_HANDLE };
    VkDescriptorSetAllocateInfo dsai = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
        .descriptorPool = gg->desc_pool, .descriptorSetCount = 2U, .pSetLayouts = ls
    };
    if (vkAllocateDescriptorSets(vk->device, &dsai, out_sets) != VK_SUCCESS) {
        rmj_vk_human_destroy_groom(ctx, gg);
        return RMJ_ERR_INTERNAL;
    }
    gg->hair_set1 = out_sets[0];
    gg->tex_set2 = out_sets[1];

    VkDescriptorBufferInfo hbi = { gg->hair_ubo_buf, 0, sizeof(rmj_hair_material_params) };
    const rmj_vk_gpu_tex* ws = &vk->pipe.textures[vk->pipe.default_white_srgb.handle.index];
    VkDescriptorImageInfo dii[3] = {
        { ws->sampler, ws->view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL },
        { ws->sampler, ws->view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL },
        { ws->sampler, ws->view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL }
    };
    VkWriteDescriptorSet ws_w[4];
    memset(ws_w, 0, sizeof(ws_w));
    ws_w[0] = (VkWriteDescriptorSet){
        .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, .dstSet = gg->hair_set1, .dstBinding = 0U,
        .descriptorCount = 1U, .descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, .pBufferInfo = &hbi
    };
    for (uint32_t b = 0U; b < 3U; ++b) {
        ws_w[1U + b] = (VkWriteDescriptorSet){
            .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, .dstSet = gg->tex_set2, .dstBinding = b,
            .descriptorCount = 1U, .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, .pImageInfo = &dii[b]
        };
    }
    vkUpdateDescriptorSets(vk->device, 4U, ws_w, 0U, NULL);
    *out_groom = gg;
    return RMJ_OK;
}

rmj_result rmj_vk_human_update_groom_points(
    rmj_vk_human_ctx* ctx,
    rmj_vk_human_groom* groom,
    const rmj_vec4* control_points,
    rmj_u32 point_count
) {
    if (!ctx || !groom || !control_points || point_count != groom->point_count) return RMJ_ERR_INVALID_ARG;
    (void)hum_wait_backend_frames(ctx->vk);
    build_hair_patches(groom->curve_offsets, groom->strand_count, control_points,
                       (hair_patch_vert*)groom->patch_vbo_mem.mapped);
    return RMJ_OK;
}

rmj_result rmj_vk_human_render_frame(
    rmj_vk_human_ctx* ctx,
    const rmj_render_snapshot* snap,
    const rmj_vk_human_static_draw* static_draws,
    rmj_u32 static_count,
    const rmj_vk_human_mesh_draw* mesh_draws,
    rmj_u32 mesh_count,
    const rmj_vk_human_hair_draw* hair_draws,
    rmj_u32 hair_count,
    rmj_vec3 sun_dir,
    rmj_f32 sun_intensity,
    rmj_vec3 sun_color,
    rmj_f32 exposure,
    rmj_u8* out_rgba8,
    rmj_usize out_rgba_bytes
) {
    if (!ctx || !snap ||
        (static_count > 0U && !static_draws) ||
        (mesh_count > 0U && !mesh_draws) ||
        (hair_count > 0U && !hair_draws)) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_vk_backend* vk = ctx->vk;
    rmj_vk_pipeline_state* p = &vk->pipe;
    VkDeviceSize need_rb = (VkDeviceSize)p->width * (VkDeviceSize)p->height * 4U;
    if (out_rgba8 && out_rgba_bytes < (rmj_usize)need_rb) return RMJ_ERR_INVALID_ARG;

    (void)vkWaitForFences(vk->device, 1U, &ctx->fence, VK_TRUE, UINT64_MAX);
    (void)hum_wait_backend_frames(vk);

    if (static_count > 0U && !rmj_result_is_ok(hum_ensure_static_ubo_cap(ctx, static_count))) {
        return RMJ_ERR_INTERNAL;
    }
    if (out_rgba8 && !rmj_result_is_ok(hum_ensure_readback_cap(ctx, need_rb))) {
        return RMJ_ERR_INTERNAL;
    }

    /* Update FrameUBO */
    rmj_vk_frame_ubo fubo;
    memset(&fubo, 0, sizeof(fubo));
    fubo.view = snap->camera.view;
    fubo.view_proj = snap->camera.view_proj;
    fubo.camera_pos = rmj_v4(snap->camera.position.x, snap->camera.position.y, snap->camera.position.z, 1.0f);
    rmj_vec3 ldir = rmj_v3_norm_fallback(sun_dir, rmj_v3(0.4f, -0.8f, -0.3f));
    fubo.sun_dir_intensity = rmj_v4(ldir.x, ldir.y, ldir.z, sun_intensity);
    fubo.sun_color_exposure = rmj_v4(sun_color.x, sun_color.y, sun_color.z, exposure > 0.0f ? exposure : 1.0f);
    rmj_u32 ccount = snap->cascade_count;
    if (ccount > RMJ_RENDER_MAX_CSM_CASCADES) ccount = RMJ_RENDER_MAX_CSM_CASCADES;
    for (rmj_u32 c = 0U; c < ccount; ++c) fubo.csm_vp[c] = snap->cascades[c].light_vp;
    fubo.csm_splits = rmj_v4(snap->cascades[0].split_depth, snap->cascades[1].split_depth,
                             snap->cascades[2].split_depth, snap->cascades[3].split_depth);
    fubo.params = rmj_v4((rmj_f32)ccount, 1.0f / (rmj_f32)p->shadow_res, 0.002f, 0.0f);
    memcpy(ctx->frame_ubo_mem.mapped, &fubo, sizeof(fubo));

    for (rmj_u32 i = 0U; i < static_count; ++i) {
        rmj_u8* dst = (rmj_u8*)ctx->static_mat_ubo_mem.mapped + (rmj_usize)i * (rmj_usize)ctx->static_mat_stride;
        memcpy(dst, &static_draws[i].mat, sizeof(rmj_vk_material_ubo));
    }

    /* Update per-mesh UBOs, bone palettes, morph weights, and textures */
    for (rmj_u32 i = 0U; i < mesh_count; ++i) {
        const rmj_vk_human_mesh_draw* d = &mesh_draws[i];
        rmj_vk_human_mesh* gm = d->mesh;
        if (!gm) return RMJ_ERR_INVALID_ARG;

        rmj_u32 copy_bones = (d->skin_matrices && d->skin_matrix_count > 0U) ? d->skin_matrix_count : 0U;
        if (copy_bones > gm->max_bones) copy_bones = gm->max_bones;
        rmj_u32 meta[4] = { copy_bones, 0U, 0U, 0U };
        memcpy(gm->bone_mem.mapped, meta, sizeof(meta));
        if (copy_bones > 0U) {
            memcpy((rmj_u8*)gm->bone_mem.mapped + sizeof(meta), d->skin_matrices,
                   (rmj_usize)copy_bones * sizeof(rmj_mat4));
        }

        if (gm->has_morph && d->morph_weights && d->morph_weight_count > 0U) {
            rmj_u32 wc = (d->morph_weight_count < gm->morph_target_count)
                ? d->morph_weight_count : gm->morph_target_count;
            memset(gm->morph_weight_mem.mapped, 0, (rmj_usize)gm->morph_target_count * sizeof(rmj_f32));
            memcpy(gm->morph_weight_mem.mapped, d->morph_weights, (rmj_usize)wc * sizeof(rmj_f32));
        }

        if (d->surface == RMJ_VK_HUMAN_SURFACE_EYE) {
            memcpy(gm->mat_ubo_mem.mapped, &d->eye_mat, sizeof(rmj_eye_material_gpu_params));
        } else {
            memcpy(gm->mat_ubo_mem.mapped, &d->skin_mat, sizeof(rmj_skin_material_params));
        }

        const rmj_vk_gpu_tex* t0 = hum_resolve_tex(p, d->albedo_tex, p->default_white_srgb);
        const rmj_vk_gpu_tex* t1 = hum_resolve_tex(p, d->normal_tex, p->default_normal_unorm);
        const rmj_vk_gpu_tex* t2 = hum_resolve_tex(p, d->aux_tex,
            (d->surface == RMJ_VK_HUMAN_SURFACE_EYE) ? p->default_white_srgb : p->default_white_unorm);
        VkDescriptorImageInfo ii[3] = {
            { t0->sampler, t0->view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL },
            { t1->sampler, t1->view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL },
            { t2->sampler, t2->view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL }
        };
        VkWriteDescriptorSet tw[3];
        memset(tw, 0, sizeof(tw));
        for (uint32_t b = 0U; b < 3U; ++b) {
            tw[b].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            tw[b].dstSet = gm->tex_set2; tw[b].dstBinding = b; tw[b].descriptorCount = 1U;
            tw[b].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER; tw[b].pImageInfo = &ii[b];
        }
        vkUpdateDescriptorSets(vk->device, 3U, tw, 0U, NULL);
    }

    for (rmj_u32 i = 0U; i < hair_count; ++i) {
        const rmj_vk_human_hair_draw* hd = &hair_draws[i];
        if (!hd->groom) return RMJ_ERR_INVALID_ARG;
        memcpy(hd->groom->hair_ubo_mem.mapped, &hd->hair_mat, sizeof(rmj_hair_material_params));
        const rmj_vk_gpu_tex* tcov = hum_resolve_tex(p, hd->coverage_tex, p->default_white_srgb);
        VkDescriptorImageInfo ii = { tcov->sampler, tcov->view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL };
        VkWriteDescriptorSet tw = {
            .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
            .dstSet = hd->groom->tex_set2, .dstBinding = 0U, .descriptorCount = 1U,
            .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, .pImageInfo = &ii
        };
        vkUpdateDescriptorSets(vk->device, 1U, &tw, 0U, NULL);
    }

    VkCommandBuffer cmd = ctx->cmd_buf;
    (void)vkResetCommandBuffer(cmd, 0U);
    VkCommandBufferBeginInfo cbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    if (vkBeginCommandBuffer(cmd, &cbi) != VK_SUCCESS) return RMJ_ERR_INTERNAL;

    /* Pass 0: GPU Morph Target Compute Evaluation */
    for (rmj_u32 i = 0U; i < mesh_count; ++i) {
        const rmj_vk_human_mesh_draw* d = &mesh_draws[i];
        rmj_vk_human_mesh* gm = d->mesh;
        if (!gm->has_morph || !d->morph_weights || d->morph_weight_count == 0U) continue;
        VkDeviceSize vb_bytes = (VkDeviceSize)gm->vertex_count * (VkDeviceSize)sizeof(rmj_vertex);
        if (gm->morph_dispatched_once) {
            hum_buf_barrier(cmd, gm->deformed_vbo, vb_bytes,
                            VK_ACCESS_VERTEX_ATTRIBUTE_READ_BIT | VK_ACCESS_TRANSFER_READ_BIT,
                            VK_ACCESS_SHADER_WRITE_BIT,
                            VK_PIPELINE_STAGE_VERTEX_INPUT_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT,
                            VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT);
        }
        morph_push_const mpc = {
            .vertex_count = gm->vertex_count,
            .weight_count = gm->morph_target_count,
            .renormalize_basis = d->renormalize_morph_basis ? 1U : 0U,
            .pad0 = 0U
        };
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, ctx->morph_pipe);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, ctx->morph_pipe_layout,
                                0U, 1U, &gm->morph_set, 0U, NULL);
        vkCmdPushConstants(cmd, ctx->morph_pipe_layout, VK_SHADER_STAGE_COMPUTE_BIT,
                           0U, (uint32_t)sizeof(mpc), &mpc);
        vkCmdDispatch(cmd, (gm->vertex_count + 63U) / 64U, 1U, 1U);
        hum_buf_barrier(cmd, gm->deformed_vbo, vb_bytes,
                        VK_ACCESS_SHADER_WRITE_BIT,
                        VK_ACCESS_VERTEX_ATTRIBUTE_READ_BIT | VK_ACCESS_TRANSFER_READ_BIT,
                        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                        VK_PIPELINE_STAGE_VERTEX_INPUT_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT);
        gm->morph_dispatched_once = true;
    }

    /* Pass 1: CSM Shadow Maps (static + skinned human meshes) */
    VkViewport sh_vp = { 0.0f, 0.0f, (float)p->shadow_res, (float)p->shadow_res, 0.0f, 1.0f };
    VkRect2D sh_sc = { { 0, 0 }, { p->shadow_res, p->shadow_res } };
    VkClearValue sh_clr;
    sh_clr.depthStencil.depth = 1.0f;
    sh_clr.depthStencil.stencil = 0U;

    for (rmj_u32 c = 0U; c < ccount; ++c) {
        VkRenderPassBeginInfo rpbi = {
            .sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO,
            .renderPass = p->shadow_rp,
            .framebuffer = p->shadow_fbs[c],
            .renderArea = sh_sc,
            .clearValueCount = 1U, .pClearValues = &sh_clr
        };
        vkCmdBeginRenderPass(cmd, &rpbi, VK_SUBPASS_CONTENTS_INLINE);
        vkCmdSetViewport(cmd, 0U, 1U, &sh_vp);
        vkCmdSetScissor(cmd, 0U, 1U, &sh_sc);

        if (static_count > 0U) {
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p->shadow_pipe);
            for (rmj_u32 i = 0U; i < static_count; ++i) {
                if (!rmj_result_is_ok(rmj_handle_pool_validate(&p->mesh_handles, static_draws[i].mesh.handle))) continue;
                const rmj_vk_gpu_mesh* sm = &p->meshes[static_draws[i].mesh.handle.index];
                if (!sm->active) continue;
                rmj_mat4 light_mvp = rmj_mat4_mul(snap->cascades[c].light_vp, static_draws[i].world);
                VkDeviceSize off = 0;
                vkCmdPushConstants(cmd, p->shadow_layout, VK_SHADER_STAGE_VERTEX_BIT, 0U, sizeof(light_mvp), &light_mvp);
                vkCmdBindVertexBuffers(cmd, 0U, 1U, &sm->vbo, &off);
                vkCmdBindIndexBuffer(cmd, sm->ibo, 0, VK_INDEX_TYPE_UINT32);
                vkCmdDrawIndexed(cmd, sm->index_count, 1U, 0U, 0, 0U);
            }
        }
        if (mesh_count > 0U) {
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, ctx->skinned_shadow_pipe);
            for (rmj_u32 i = 0U; i < mesh_count; ++i) {
                const rmj_vk_human_mesh_draw* d = &mesh_draws[i];
                rmj_vk_human_mesh* gm = d->mesh;
                VkBuffer active_vbo = (gm->has_morph && d->morph_weights && d->morph_weight_count > 0U)
                    ? gm->deformed_vbo : gm->base_vbo;
                rmj_mat4 light_mvp = rmj_mat4_mul(snap->cascades[c].light_vp, d->world);
                VkDeviceSize off = 0;
                vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, ctx->skinned_shadow_layout,
                                        0U, 1U, &gm->shadow_bone_set, 0U, NULL);
                vkCmdPushConstants(cmd, ctx->skinned_shadow_layout, VK_SHADER_STAGE_VERTEX_BIT,
                                   0U, sizeof(light_mvp), &light_mvp);
                vkCmdBindVertexBuffers(cmd, 0U, 1U, &active_vbo, &off);
                vkCmdBindIndexBuffer(cmd, gm->ibo, 0, VK_INDEX_TYPE_UINT32);
                vkCmdDrawIndexed(cmd, gm->index_count, 1U, 0U, 0, 0U);
            }
        }
        vkCmdEndRenderPass(cmd);
    }

    /* Pass 2: Main Reverse-Z Offscreen Pass (static PBR + skin SSS + eye refraction + tessellated hair) */
    VkClearValue m_clr[2];
    m_clr[0].color.float32[0] = 0.06f;
    m_clr[0].color.float32[1] = 0.08f;
    m_clr[0].color.float32[2] = 0.12f;
    m_clr[0].color.float32[3] = 1.0f;
    m_clr[1].depthStencil.depth = 0.0f;
    m_clr[1].depthStencil.stencil = 0U;
    VkRect2D m_sc = { { 0, 0 }, { p->width, p->height } };
    VkRenderPassBeginInfo m_rpbi = {
        .sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO,
        .renderPass = p->main_rp,
        .framebuffer = p->frames[0].main_fb,
        .renderArea = m_sc,
        .clearValueCount = 2U, .pClearValues = m_clr
    };
    vkCmdBeginRenderPass(cmd, &m_rpbi, VK_SUBPASS_CONTENTS_INLINE);
    VkViewport m_vp = { 0.0f, (float)p->height, (float)p->width, -(float)p->height, 0.0f, 1.0f };
    vkCmdSetViewport(cmd, 0U, 1U, &m_vp);
    vkCmdSetScissor(cmd, 0U, 1U, &m_sc);

    /* 2a. Static PBR meshes */
    if (static_count > 0U) {
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p->pbr_pipe);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p->pbr_layout, 0U, 1U, &ctx->set0, 0U, NULL);
        for (rmj_u32 i = 0U; i < static_count; ++i) {
            if (!rmj_result_is_ok(rmj_handle_pool_validate(&p->mesh_handles, static_draws[i].mesh.handle))) continue;
            const rmj_vk_gpu_mesh* sm = &p->meshes[static_draws[i].mesh.handle.index];
            if (!sm->active) continue;
            uint32_t dyn_off = (uint32_t)((VkDeviceSize)i * ctx->static_mat_stride);
            rmj_mat4 inv = rmj_mat4_id();
            (void)rmj_mat4_inverse(static_draws[i].world, &inv);
            rmj_vk_object_pc pc = { .world = static_draws[i].world, .normal_mat = rmj_mat4_transpose(inv) };
            VkDeviceSize off = 0;
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p->pbr_layout, 1U, 1U, &ctx->static_set1, 1U, &dyn_off);
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p->pbr_layout, 2U, 1U, &p->set2_default, 0U, NULL);
            vkCmdPushConstants(cmd, p->pbr_layout, VK_SHADER_STAGE_VERTEX_BIT, 0U, sizeof(pc), &pc);
            vkCmdBindVertexBuffers(cmd, 0U, 1U, &sm->vbo, &off);
            vkCmdBindIndexBuffer(cmd, sm->ibo, 0, VK_INDEX_TYPE_UINT32);
            vkCmdDrawIndexed(cmd, sm->index_count, 1U, 0U, 0, 0U);
        }
    }

    /* 2b. Skinned/Morphed Digital Human Skin & Eye meshes */
    for (rmj_u32 i = 0U; i < mesh_count; ++i) {
        const rmj_vk_human_mesh_draw* d = &mesh_draws[i];
        rmj_vk_human_mesh* gm = d->mesh;
        VkPipeline pipe = (d->surface == RMJ_VK_HUMAN_SURFACE_EYE) ? ctx->eye_pipe : ctx->skin_pipe;
        VkBuffer active_vbo = (gm->has_morph && d->morph_weights && d->morph_weight_count > 0U)
            ? gm->deformed_vbo : gm->base_vbo;
        rmj_mat4 inv = rmj_mat4_id();
        (void)rmj_mat4_inverse(d->world, &inv);
        rmj_vk_object_pc pc = { .world = d->world, .normal_mat = rmj_mat4_transpose(inv) };
        VkDescriptorSet sets[4] = { ctx->set0, gm->mat_set1, gm->tex_set2, gm->bone_set };
        VkDeviceSize off = 0;
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, ctx->human_pipe_layout,
                                0U, 4U, sets, 0U, NULL);
        vkCmdPushConstants(cmd, ctx->human_pipe_layout, VK_SHADER_STAGE_VERTEX_BIT, 0U, sizeof(pc), &pc);
        vkCmdBindVertexBuffers(cmd, 0U, 1U, &active_vbo, &off);
        vkCmdBindIndexBuffer(cmd, gm->ibo, 0, VK_INDEX_TYPE_UINT32);
        vkCmdDrawIndexed(cmd, gm->index_count, 1U, 0U, 0, 0U);
    }

    /* 2c. GPU-Tessellated Marschner Hair Strands */
    if (ctx->has_hair_tess && hair_count > 0U) {
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, ctx->hair_pipe);
        for (rmj_u32 i = 0U; i < hair_count; ++i) {
            const rmj_vk_human_hair_draw* hd = &hair_draws[i];
            rmj_vk_human_groom* gg = hd->groom;
            hair_push_const hpc = {
                .world = hd->world,
                .tess_params = rmj_v4(
                    hd->tess_segments > 0.0f ? hd->tess_segments : 8.0f,
                    hd->width_scale > 0.0f ? hd->width_scale : 1.0f,
                    1.0f,
                    hd->tip_taper > 0.0f ? hd->tip_taper : 0.25f
                )
            };
            VkDescriptorSet sets[3] = { ctx->hair_set0, gg->hair_set1, gg->tex_set2 };
            VkDeviceSize off = 0;
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, ctx->hair_pipe_layout,
                                    0U, 3U, sets, 0U, NULL);
            vkCmdPushConstants(cmd, ctx->hair_pipe_layout,
                               VK_SHADER_STAGE_TESSELLATION_CONTROL_BIT | VK_SHADER_STAGE_TESSELLATION_EVALUATION_BIT,
                               0U, (uint32_t)sizeof(hpc), &hpc);
            vkCmdBindVertexBuffers(cmd, 0U, 1U, &gg->patch_vbo, &off);
            vkCmdDraw(cmd, gg->patch_count * 4U, 1U, 0U, 0U);
        }
    }
    vkCmdEndRenderPass(cmd);

    if (out_rgba8) {
        VkBufferImageCopy bic;
        memset(&bic, 0, sizeof(bic));
        bic.imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        bic.imageSubresource.layerCount = 1U;
        bic.imageExtent.width = p->width;
        bic.imageExtent.height = p->height;
        bic.imageExtent.depth = 1U;
        vkCmdCopyImageToBuffer(cmd, p->frames[0].color_img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                               ctx->readback_buf, 1U, &bic);
        hum_buf_barrier(cmd, ctx->readback_buf, need_rb,
                        VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_HOST_READ_BIT,
                        VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT);
    }

    if (vkEndCommandBuffer(cmd) != VK_SUCCESS) return RMJ_ERR_INTERNAL;
    (void)vkResetFences(vk->device, 1U, &ctx->fence);
    VkSubmitInfo si = {
        .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
        .commandBufferCount = 1U, .pCommandBuffers = &cmd
    };
    if (vkQueueSubmit(vk->graphics_queue, 1U, &si, ctx->fence) != VK_SUCCESS ||
        vkWaitForFences(vk->device, 1U, &ctx->fence, VK_TRUE, UINT64_MAX) != VK_SUCCESS) {
        return RMJ_ERR_INTERNAL;
    }
    if (out_rgba8) {
        memcpy(out_rgba8, ctx->readback_mem.mapped, (rmj_usize)need_rb);
    }
    return RMJ_OK;
}
