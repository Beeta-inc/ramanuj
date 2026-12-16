#include "vk_internal.h"
#include <string.h>

bool rmj_vk_pt_resources_create(rmj_vk_backend* vk) {
    if (!rmj_vk_image_create(
            vk, vk->width, vk->height, VK_FORMAT_R8G8B8A8_UNORM,
            VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
            VK_IMAGE_ASPECT_COLOR_BIT, &vk->pt_image)) {
        return false;
    }

    VkDeviceSize sz = (VkDeviceSize)vk->width * vk->height * 4;
    if (!rmj_vk_buffer_create(
            vk, sz, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
            false, &vk->pt_staging)) {
        return false;
    }

    if (vk->headless) {
        if (!rmj_vk_buffer_create(
                vk, sz, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                false, &vk->readback)) {
            return false;
        }
    }

    VkSamplerCreateInfo sci = {
        .sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO,
        .magFilter = VK_FILTER_LINEAR,
        .minFilter = VK_FILTER_LINEAR,
        .addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE,
        .addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE,
        .addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE
    };
    if (vkCreateSampler(vk->device, &sci, NULL, &vk->fs_sampler) != VK_SUCCESS) return false;

    VkDescriptorPoolSize dps = {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1};
    VkDescriptorPoolCreateInfo dpci = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
        .maxSets = 1,
        .poolSizeCount = 1,
        .pPoolSizes = &dps
    };
    if (vkCreateDescriptorPool(vk->device, &dpci, NULL, &vk->desc_pool) != VK_SUCCESS) return false;

    VkDescriptorSetAllocateInfo dsai = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
        .descriptorPool = vk->desc_pool,
        .descriptorSetCount = 1,
        .pSetLayouts = &vk->fs_desc_layout
    };
    if (vkAllocateDescriptorSets(vk->device, &dsai, &vk->fs_desc_set) != VK_SUCCESS) return false;

    VkDescriptorImageInfo dii = {
        .sampler = vk->fs_sampler,
        .imageView = vk->pt_image.view,
        .imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL
    };
    VkWriteDescriptorSet wds = {
        .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
        .dstSet = vk->fs_desc_set,
        .dstBinding = 0,
        .descriptorCount = 1,
        .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
        .pImageInfo = &dii
    };
    vkUpdateDescriptorSets(vk->device, 1, &wds, 0, NULL);
    return true;
}

void rmj_vk_pt_resources_destroy(rmj_vk_backend* vk) {
    rmj_vk_buffer_destroy(vk, &vk->readback);
    rmj_vk_buffer_destroy(vk, &vk->pt_staging);
    rmj_vk_image_destroy(vk, &vk->pt_image);
    if (vk->fs_sampler) {
        vkDestroySampler(vk->device, vk->fs_sampler, NULL);
        vk->fs_sampler = VK_NULL_HANDLE;
    }
    if (vk->desc_pool) {
        vkDestroyDescriptorPool(vk->device, vk->desc_pool, NULL);
        vk->desc_pool = VK_NULL_HANDLE;
    }
}

void rmj_vk_record_pt_upload(rmj_vk_backend* vk, const u8* rgba8) {
    if (!vk->pt_staging.alloc.mapped || !rgba8) return;
    VkDeviceSize sz = (VkDeviceSize)vk->width * vk->height * 4;
    if (sz > vk->pt_staging.size) return;

    memcpy(vk->pt_staging.alloc.mapped, rgba8, (size_t)sz);

    VkImageMemoryBarrier to_dst = {
        .sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
        .oldLayout = VK_IMAGE_LAYOUT_UNDEFINED,
        .newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
        .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .image = vk->pt_image.handle,
        .subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1},
        .dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT
    };
    vkCmdPipelineBarrier(vk->cmd_buf, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                         VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, NULL, 0, NULL, 1, &to_dst);

    VkBufferImageCopy region = {
        .imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1},
        .imageExtent = {vk->width, vk->height, 1}
    };
    vkCmdCopyBufferToImage(vk->cmd_buf, vk->pt_staging.handle, vk->pt_image.handle,
                           VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &region);

    VkImageMemoryBarrier to_read = {
        .sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
        .oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
        .newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
        .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .image = vk->pt_image.handle,
        .subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1},
        .srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT,
        .dstAccessMask = VK_ACCESS_SHADER_READ_BIT
    };
    vkCmdPipelineBarrier(vk->cmd_buf, VK_PIPELINE_STAGE_TRANSFER_BIT,
                         VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0, NULL, 0, NULL, 1, &to_read);
}
