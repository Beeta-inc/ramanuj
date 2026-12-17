#include "vk_internal.h"
#include <string.h>

_Static_assert(sizeof(rmj_vk_pbr_pc) == 128, "PBR push constant size mismatch with SPIR-V");
_Static_assert(sizeof(rmj_vk_frame_ubo) == 10288, "Frame UBO size mismatch with SPIR-V");
_Static_assert(offsetof(rmj_cluster_ssbo_data, lights) == 16, "Cluster SSBO lights offset mismatch");
_Static_assert(offsetof(rmj_cluster_ssbo_data, cells) == 4112, "Cluster SSBO cells offset mismatch");
_Static_assert(offsetof(rmj_cluster_ssbo_data, light_indices) == 20496, "Cluster SSBO indices offset mismatch");

static bool upload_rgba8_image_sync(rmj_vk_backend* vk, rmj_vk_image* img, const u8* rgba8, u32 w, u32 h) {
    if (!vk || !vk->cmd_buf || !img || !img->handle || !rgba8 || w == 0 || h == 0) return false;
    VkDeviceSize sz = (VkDeviceSize)w * h * 4;
    if (!vk->tex_staging.handle || sz > vk->tex_staging.size) {
        rmj_vk_buffer_destroy(vk, &vk->tex_staging);
        VkDeviceSize alloc_sz = RMJ_MAX(sz, 1024ULL * 1024ULL);
        if (!rmj_vk_buffer_create(
                vk, alloc_sz, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                false, &vk->tex_staging)) {
            return false;
        }
    }
    if (!vk->tex_staging.alloc.mapped) return false;
    memcpy(vk->tex_staging.alloc.mapped, rgba8, (size_t)sz);

    vkWaitForFences(vk->device, 1, &vk->fence_frame, VK_TRUE, UINT64_MAX);
    vkResetCommandBuffer(vk->cmd_buf, 0);

    VkCommandBufferBeginInfo cbbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    vkBeginCommandBuffer(vk->cmd_buf, &cbbi);

    VkImageMemoryBarrier to_dst = {
        .sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
        .oldLayout = VK_IMAGE_LAYOUT_UNDEFINED,
        .newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
        .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .image = img->handle,
        .subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1},
        .dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT
    };
    vkCmdPipelineBarrier(vk->cmd_buf, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                         VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, NULL, 0, NULL, 1, &to_dst);

    VkBufferImageCopy reg = {
        .imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1},
        .imageExtent = {w, h, 1}
    };
    vkCmdCopyBufferToImage(vk->cmd_buf, vk->tex_staging.handle, img->handle,
                           VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &reg);

    VkImageMemoryBarrier to_ro = {
        .sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
        .oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
        .newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
        .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .image = img->handle,
        .subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1},
        .srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT,
        .dstAccessMask = VK_ACCESS_SHADER_READ_BIT
    };
    vkCmdPipelineBarrier(vk->cmd_buf, VK_PIPELINE_STAGE_TRANSFER_BIT,
                         VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0, NULL, 0, NULL, 1, &to_ro);

    vkEndCommandBuffer(vk->cmd_buf);

    VkSubmitInfo si = {
        .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
        .commandBufferCount = 1,
        .pCommandBuffers = &vk->cmd_buf
    };
    if (vkQueueSubmit(vk->graphics_queue, 1, &si, VK_NULL_HANDLE) != VK_SUCCESS) return false;
    vkQueueWaitIdle(vk->graphics_queue);
    return true;
}

void rmj_vk_descriptors_update_hdr_target(rmj_vk_backend* vk) {
    if (!vk) return;
    if (vk->hdr_readback.handle) {
        rmj_vk_buffer_destroy(vk, &vk->hdr_readback);
    }
    if (vk->headless) {
        VkDeviceSize hsz = (VkDeviceSize)vk->width * vk->height * 8ULL;
        rmj_vk_buffer_create(
            vk, hsz, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
            false, &vk->hdr_readback
        );
    }
    if (vk->tonemap_desc_set && vk->hdr_color.view && vk->fs_sampler) {
        VkDescriptorImageInfo dii = {
            .sampler = vk->fs_sampler,
            .imageView = vk->hdr_color.view,
            .imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL
        };
        VkWriteDescriptorSet wds = {
            .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
            .dstSet = vk->tonemap_desc_set,
            .dstBinding = 0,
            .descriptorCount = 1,
            .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
            .pImageInfo = &dii
        };
        vkUpdateDescriptorSets(vk->device, 1, &wds, 0, NULL);
    }
}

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

    VkMemoryPropertyFlags host_vis = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    if (!rmj_vk_buffer_create(vk, sizeof(rmj_vk_frame_ubo), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, host_vis, false, &vk->frame_ubo) ||
        !rmj_vk_buffer_create(vk, sizeof(rmj_cluster_ssbo_data), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, host_vis, false, &vk->cluster_ssbo)) {
        return false;
    }

    if (!rmj_vk_image_create(
            vk, 1, 1, VK_FORMAT_R8G8B8A8_UNORM,
            VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
            VK_IMAGE_ASPECT_COLOR_BIT, &vk->tex_default_white) ||
        !rmj_vk_image_create(
            vk, 1, 1, VK_FORMAT_R8G8B8A8_UNORM,
            VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
            VK_IMAGE_ASPECT_COLOR_BIT, &vk->tex_default_normal)) {
        return false;
    }
    static const u8 white_px[4] = {255, 255, 255, 255};
    static const u8 normal_px[4] = {128, 128, 255, 255};
    if (!upload_rgba8_image_sync(vk, &vk->tex_default_white, white_px, 1, 1) ||
        !upload_rgba8_image_sync(vk, &vk->tex_default_normal, normal_px, 1, 1)) {
        return false;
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

    VkSamplerCreateInfo psci = {
        .sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO,
        .magFilter = VK_FILTER_LINEAR,
        .minFilter = VK_FILTER_LINEAR,
        .addressModeU = VK_SAMPLER_ADDRESS_MODE_REPEAT,
        .addressModeV = VK_SAMPLER_ADDRESS_MODE_REPEAT,
        .addressModeW = VK_SAMPLER_ADDRESS_MODE_REPEAT
    };
    if (vkCreateSampler(vk->device, &psci, NULL, &vk->pbr_sampler) != VK_SUCCESS) return false;

    VkSamplerCreateInfo ssci = {
        .sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO,
        .magFilter = VK_FILTER_NEAREST,
        .minFilter = VK_FILTER_NEAREST,
        .addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE,
        .addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE,
        .addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE
    };
    if (vkCreateSampler(vk->device, &ssci, NULL, &vk->shadow_sampler) != VK_SUCCESS) return false;

    /* Fullscreen + Tonemap descriptor pool (2 sets) */
    VkDescriptorPoolSize dps = {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 2};
    VkDescriptorPoolCreateInfo dpci = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
        .maxSets = 2,
        .poolSizeCount = 1,
        .pPoolSizes = &dps
    };
    if (vkCreateDescriptorPool(vk->device, &dpci, NULL, &vk->desc_pool) != VK_SUCCESS) return false;

    VkDescriptorSetLayout fs_layouts[2] = {vk->fs_desc_layout, vk->fs_desc_layout};
    VkDescriptorSet fs_sets[2] = {VK_NULL_HANDLE, VK_NULL_HANDLE};
    VkDescriptorSetAllocateInfo dsai = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
        .descriptorPool = vk->desc_pool,
        .descriptorSetCount = 2,
        .pSetLayouts = fs_layouts
    };
    if (vkAllocateDescriptorSets(vk->device, &dsai, fs_sets) != VK_SUCCESS) return false;
    vk->fs_desc_set = fs_sets[0];
    vk->tonemap_desc_set = fs_sets[1];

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

    /* PBR clustered descriptor pool (64 sets x (1 UBO + 1 SSBO + 7 samplers)) */
    VkDescriptorPoolSize pbr_sizes[3] = {
        {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, RMJ_VK_PBR_SETS_CAP},
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, RMJ_VK_PBR_SETS_CAP},
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, RMJ_VK_PBR_SETS_CAP * 7U}
    };
    VkDescriptorPoolCreateInfo pdpci = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
        .maxSets = RMJ_VK_PBR_SETS_CAP,
        .poolSizeCount = 3,
        .pPoolSizes = pbr_sizes
    };
    if (vkCreateDescriptorPool(vk->device, &pdpci, NULL, &vk->pbr_desc_pool) != VK_SUCCESS) return false;

    VkDescriptorSetLayout pbr_layouts[RMJ_VK_PBR_SETS_CAP];
    for (u32 i = 0; i < RMJ_VK_PBR_SETS_CAP; ++i) pbr_layouts[i] = vk->pbr_desc_layout;
    VkDescriptorSetAllocateInfo pdsai = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
        .descriptorPool = vk->pbr_desc_pool,
        .descriptorSetCount = RMJ_VK_PBR_SETS_CAP,
        .pSetLayouts = pbr_layouts
    };
    if (vkAllocateDescriptorSets(vk->device, &pdsai, vk->pbr_sets) != VK_SUCCESS) return false;

    rmj_vk_descriptors_update_hdr_target(vk);
    return true;
}

void rmj_vk_sync_frame_textures(rmj_vk_backend* vk, const rmj_backend_tex_ref* textures, u32 tex_count) {
    if (!vk || !textures || tex_count == 0) return;
    for (u32 i = 0; i < tex_count; ++i) {
        const rmj_backend_tex_ref* tr = &textures[i];
        if (!tr->id || !tr->rgba8 || tr->width == 0 || tr->height == 0) continue;

        rmj_vk_cached_tex* slot = NULL;
        rmj_vk_cached_tex* free_slot = NULL;
        for (u32 c = 0; c < RMJ_VK_TEX_CACHE_CAP; ++c) {
            if (vk->tex_cache[c].used && vk->tex_cache[c].id == tr->id) {
                slot = &vk->tex_cache[c];
                break;
            }
            if (!vk->tex_cache[c].used && !free_slot) {
                free_slot = &vk->tex_cache[c];
            }
        }
        if (!slot) slot = free_slot;
        if (!slot) continue;

        if (!slot->used || slot->version != tr->version ||
            slot->width != tr->width || slot->height != tr->height) {
            rmj_vk_image_destroy(vk, &slot->img);
            if (!rmj_vk_image_create(
                    vk, tr->width, tr->height, VK_FORMAT_R8G8B8A8_UNORM,
                    VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                    VK_IMAGE_ASPECT_COLOR_BIT, &slot->img)) {
                slot->used = false;
                continue;
            }
            if (!upload_rgba8_image_sync(vk, &slot->img, tr->rgba8, tr->width, tr->height)) {
                rmj_vk_image_destroy(vk, &slot->img);
                slot->used = false;
                continue;
            }
            slot->used = true;
            slot->id = tr->id;
            slot->version = tr->version;
            slot->width = tr->width;
            slot->height = tr->height;
        }
    }
}

static VkImageView resolve_cached_view(rmj_vk_backend* vk, u32 tex_id, bool is_normal) {
    if (tex_id != 0) {
        for (u32 c = 0; c < RMJ_VK_TEX_CACHE_CAP; ++c) {
            if (vk->tex_cache[c].used && vk->tex_cache[c].id == tex_id && vk->tex_cache[c].img.view) {
                return vk->tex_cache[c].img.view;
            }
        }
    }
    return is_normal ? vk->tex_default_normal.view : vk->tex_default_white.view;
}

VkDescriptorSet rmj_vk_bind_pbr_material_set(
    rmj_vk_backend* vk,
    u32 set_slot,
    u32 alb_id, u32 nrm_id, u32 mr_id, u32 ao_id, u32 em_id
) {
    u32 idx = set_slot % RMJ_VK_PBR_SETS_CAP;
    VkDescriptorSet set = vk->pbr_sets[idx];

    VkDescriptorBufferInfo ubo_info = {vk->frame_ubo.handle, 0, sizeof(rmj_vk_frame_ubo)};
    VkDescriptorBufferInfo ssbo_info = {vk->cluster_ssbo.handle, 0, sizeof(rmj_cluster_ssbo_data)};
    VkDescriptorImageInfo img_infos[7] = {
        {vk->shadow_sampler, vk->shadow_atlas.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
        {vk->pbr_sampler, resolve_cached_view(vk, alb_id, false), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
        {vk->pbr_sampler, resolve_cached_view(vk, nrm_id, true),  VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
        {vk->pbr_sampler, resolve_cached_view(vk, mr_id,  false), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
        {vk->pbr_sampler, resolve_cached_view(vk, ao_id,  false), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
        {vk->pbr_sampler, resolve_cached_view(vk, em_id,  false), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
        {vk->shadow_sampler, vk->pt_shadow_atlas.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL}
    };

    VkWriteDescriptorSet writes[9];
    memset(writes, 0, sizeof(writes));
    writes[0] = (VkWriteDescriptorSet){
        .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
        .dstSet = set, .dstBinding = 0, .descriptorCount = 1,
        .descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, .pBufferInfo = &ubo_info
    };
    writes[1] = (VkWriteDescriptorSet){
        .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
        .dstSet = set, .dstBinding = 1, .descriptorCount = 1,
        .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, .pBufferInfo = &ssbo_info
    };
    for (u32 i = 0; i < 7; ++i) {
        writes[2 + i] = (VkWriteDescriptorSet){
            .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
            .dstSet = set, .dstBinding = 2 + i, .descriptorCount = 1,
            .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, .pImageInfo = &img_infos[i]
        };
    }
    vkUpdateDescriptorSets(vk->device, 9, writes, 0, NULL);
    return set;
}

void rmj_vk_pt_resources_destroy(rmj_vk_backend* vk) {
    for (u32 c = 0; c < RMJ_VK_TEX_CACHE_CAP; ++c) {
        if (vk->tex_cache[c].used) {
            rmj_vk_image_destroy(vk, &vk->tex_cache[c].img);
            vk->tex_cache[c].used = false;
        }
    }
    rmj_vk_image_destroy(vk, &vk->tex_default_white);
    rmj_vk_image_destroy(vk, &vk->tex_default_normal);
    rmj_vk_buffer_destroy(vk, &vk->tex_staging);
    rmj_vk_buffer_destroy(vk, &vk->frame_ubo);
    rmj_vk_buffer_destroy(vk, &vk->cluster_ssbo);
    rmj_vk_buffer_destroy(vk, &vk->hdr_readback);

    rmj_vk_buffer_destroy(vk, &vk->readback);
    rmj_vk_buffer_destroy(vk, &vk->pt_staging);
    rmj_vk_image_destroy(vk, &vk->pt_image);
    if (vk->shadow_sampler) {
        vkDestroySampler(vk->device, vk->shadow_sampler, NULL);
        vk->shadow_sampler = VK_NULL_HANDLE;
    }
    if (vk->pbr_sampler) {
        vkDestroySampler(vk->device, vk->pbr_sampler, NULL);
        vk->pbr_sampler = VK_NULL_HANDLE;
    }
    if (vk->fs_sampler) {
        vkDestroySampler(vk->device, vk->fs_sampler, NULL);
        vk->fs_sampler = VK_NULL_HANDLE;
    }
    if (vk->pbr_desc_pool) {
        vkDestroyDescriptorPool(vk->device, vk->pbr_desc_pool, NULL);
        vk->pbr_desc_pool = VK_NULL_HANDLE;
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
