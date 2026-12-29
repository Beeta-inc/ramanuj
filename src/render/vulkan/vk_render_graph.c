#include "vk_backend_internal.h"

#include <string.h>

static void map_usage_to_sync2(rmj_u32 usage, bool is_image,
                               VkPipelineStageFlags2* out_stage,
                               VkAccessFlags2* out_access,
                               VkImageLayout* out_layout) {
    VkPipelineStageFlags2 st = VK_PIPELINE_STAGE_2_NONE;
    VkAccessFlags2 ac = VK_ACCESS_2_NONE;
    VkImageLayout ly = VK_IMAGE_LAYOUT_UNDEFINED;

    if (usage & RMJ_RG_USAGE_COLOR_WRITE) {
        st |= VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT;
        ac |= VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT;
        ly = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
    }
    if (usage & RMJ_RG_USAGE_DEPTH_WRITE) {
        st |= VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT;
        ac |= VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT;
        ly = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;
    }
    if (usage & RMJ_RG_USAGE_DEPTH_READ) {
        st |= VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT;
        ac |= VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT | VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;
        ly = VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL;
    }
    if (usage & RMJ_RG_USAGE_SHADER_READ) {
        st |= VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT;
        ac |= VK_ACCESS_2_SHADER_SAMPLED_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_READ_BIT;
        if (ly == VK_IMAGE_LAYOUT_UNDEFINED) ly = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    }
    if (usage & RMJ_RG_USAGE_COMPUTE_WRITE) {
        st |= VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
        ac |= VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT | VK_ACCESS_2_SHADER_STORAGE_READ_BIT;
        if (is_image && ly == VK_IMAGE_LAYOUT_UNDEFINED) ly = VK_IMAGE_LAYOUT_GENERAL;
    }
    if (usage & RMJ_RG_USAGE_COMPUTE_READ) {
        st |= VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
        ac |= VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;
        if (is_image && ly == VK_IMAGE_LAYOUT_UNDEFINED) ly = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    }
    if (usage & RMJ_RG_USAGE_STORAGE_READ) {
        st |= VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
              VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
        ac |= VK_ACCESS_2_SHADER_STORAGE_READ_BIT;
    }
    if (usage & RMJ_RG_USAGE_STORAGE_WRITE) {
        st |= VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT;
        ac |= VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
    }
    if (usage & RMJ_RG_USAGE_VERTEX_READ) {
        st |= VK_PIPELINE_STAGE_2_VERTEX_INPUT_BIT;
        ac |= VK_ACCESS_2_VERTEX_ATTRIBUTE_READ_BIT;
    }
    if (usage & RMJ_RG_USAGE_INDEX_READ) {
        st |= VK_PIPELINE_STAGE_2_INDEX_INPUT_BIT;
        ac |= VK_ACCESS_2_INDEX_READ_BIT;
    }
    if (usage & RMJ_RG_USAGE_INDIRECT_ARGS) {
        st |= VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT;
        ac |= VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT;
    }
    if (usage & (RMJ_RG_USAGE_TRANSFER_SRC | RMJ_RG_USAGE_COPY_SRC)) {
        st |= VK_PIPELINE_STAGE_2_COPY_BIT;
        ac |= VK_ACCESS_2_TRANSFER_READ_BIT;
        if (is_image) ly = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
    }
    if (usage & (RMJ_RG_USAGE_TRANSFER_DST | RMJ_RG_USAGE_COPY_DST)) {
        st |= VK_PIPELINE_STAGE_2_COPY_BIT;
        ac |= VK_ACCESS_2_TRANSFER_WRITE_BIT;
        if (is_image) ly = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    }
    if (usage & RMJ_RG_USAGE_PRESENT) {
        st |= VK_PIPELINE_STAGE_2_NONE;
        ac |= VK_ACCESS_2_NONE;
        ly = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
    }
    if (st == VK_PIPELINE_STAGE_2_NONE) st = VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT;

    *out_stage = st;
    *out_access = ac;
    *out_layout = ly;
}

static VkPipelineStageFlags clamp_stage1(VkPipelineStageFlags2 s) {
    VkPipelineStageFlags out = (VkPipelineStageFlags)(s & 0x0001FFFFULL);
    if (s & VK_PIPELINE_STAGE_2_COPY_BIT) out |= VK_PIPELINE_STAGE_TRANSFER_BIT;
    return out ? out : VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT;
}

static VkAccessFlags clamp_access1(VkAccessFlags2 a) {
    return (VkAccessFlags)(a & 0x0001FFFFULL);
}

static const rmj_vk_rg_binding* find_binding(const rmj_vk_rg_binding* bindings, rmj_u32 count,
                                             rmj_rg_res_h res) {
    for (rmj_u32 i = 0U; i < count; ++i) {
        if (bindings[i].res.index == res.index) return &bindings[i];
    }
    return NULL;
}

void rmj_vk_rg_emit_pass_barriers(
    const rmj_vk_backend* vk,
    VkCommandBuffer cmd,
    const rmj_rg_graph* g,
    rmj_u32 pass_order,
    const rmj_vk_rg_binding* bindings,
    rmj_u32 binding_count
) {
    if (!vk || !g || !bindings || binding_count == 0U) return;
    const rmj_rg_barrier* barriers = NULL;
    rmj_u32 bcount = rmj_rg_get_barriers(g, &barriers);
    if (bcount == 0U || !barriers) return;

    for (rmj_u32 i = 0U; i < bcount; ++i) {
        if (barriers[i].after_pass_order != pass_order) continue;
        const rmj_vk_rg_binding* b = find_binding(bindings, binding_count, barriers[i].resource);
        if (!b) continue;

        VkPipelineStageFlags2 src_st = 0, dst_st = 0;
        VkAccessFlags2 src_ac = 0, dst_ac = 0;
        VkImageLayout old_ly = VK_IMAGE_LAYOUT_UNDEFINED, new_ly = VK_IMAGE_LAYOUT_UNDEFINED;
        map_usage_to_sync2(barriers[i].before_usage, b->is_image, &src_st, &src_ac, &old_ly);
        map_usage_to_sync2(barriers[i].after_usage,  b->is_image, &dst_st, &dst_ac, &new_ly);
        if (barriers[i].before_usage == RMJ_RG_USAGE_NONE) {
            src_st = VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT;
            src_ac = VK_ACCESS_2_NONE;
            old_ly = VK_IMAGE_LAYOUT_UNDEFINED;
        }
        /* For buffers, skip trivial NONE->* initial state transitions */
        if (!b->is_image && barriers[i].before_usage == RMJ_RG_USAGE_NONE) continue;
        if (b->is_image && b->image == VK_NULL_HANDLE) continue;
        if (!b->is_image && b->buffer == VK_NULL_HANDLE) continue;

        if (vk->caps.has_sync2 && vk->fn_cmd_pipeline_barrier2) {
            VkDependencyInfo di;
            memset(&di, 0, sizeof(di));
            di.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
            if (b->is_image) {
                VkImageMemoryBarrier2 imb;
                memset(&imb, 0, sizeof(imb));
                imb.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                imb.srcStageMask = src_st;
                imb.srcAccessMask = src_ac;
                imb.dstStageMask = dst_st;
                imb.dstAccessMask = dst_ac;
                imb.oldLayout = old_ly;
                imb.newLayout = new_ly;
                imb.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                imb.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                imb.image = b->image;
                imb.subresourceRange.aspectMask = b->aspect;
                imb.subresourceRange.levelCount = b->mip_count ? b->mip_count : 1U;
                imb.subresourceRange.layerCount = b->layer_count ? b->layer_count : 1U;
                di.imageMemoryBarrierCount = 1U;
                di.pImageMemoryBarriers = &imb;
                vk->fn_cmd_pipeline_barrier2(cmd, &di);
            } else {
                VkBufferMemoryBarrier2 bmb;
                memset(&bmb, 0, sizeof(bmb));
                bmb.sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2;
                bmb.srcStageMask = src_st;
                bmb.srcAccessMask = src_ac;
                bmb.dstStageMask = dst_st;
                bmb.dstAccessMask = dst_ac;
                bmb.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                bmb.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                bmb.buffer = b->buffer;
                bmb.offset = 0;
                bmb.size = b->buf_size ? b->buf_size : VK_WHOLE_SIZE;
                di.bufferMemoryBarrierCount = 1U;
                di.pBufferMemoryBarriers = &bmb;
                vk->fn_cmd_pipeline_barrier2(cmd, &di);
            }
        } else {
            VkPipelineStageFlags s1 = clamp_stage1(src_st);
            VkPipelineStageFlags d1 = clamp_stage1(dst_st);
            if (b->is_image) {
                VkImageMemoryBarrier imb;
                memset(&imb, 0, sizeof(imb));
                imb.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
                imb.srcAccessMask = clamp_access1(src_ac);
                imb.dstAccessMask = clamp_access1(dst_ac);
                imb.oldLayout = old_ly;
                imb.newLayout = new_ly;
                imb.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                imb.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                imb.image = b->image;
                imb.subresourceRange.aspectMask = b->aspect;
                imb.subresourceRange.levelCount = b->mip_count ? b->mip_count : 1U;
                imb.subresourceRange.layerCount = b->layer_count ? b->layer_count : 1U;
                vkCmdPipelineBarrier(cmd, s1, d1, 0U, 0U, NULL, 0U, NULL, 1U, &imb);
            } else {
                VkBufferMemoryBarrier bmb;
                memset(&bmb, 0, sizeof(bmb));
                bmb.sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
                bmb.srcAccessMask = clamp_access1(src_ac);
                bmb.dstAccessMask = clamp_access1(dst_ac);
                bmb.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                bmb.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                bmb.buffer = b->buffer;
                bmb.offset = 0;
                bmb.size = b->buf_size ? b->buf_size : VK_WHOLE_SIZE;
                vkCmdPipelineBarrier(cmd, s1, d1, 0U, 0U, NULL, 1U, &bmb, 0U, NULL);
            }
        }
    }
}
