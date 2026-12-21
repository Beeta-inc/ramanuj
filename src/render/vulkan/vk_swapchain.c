#include "vk_internal.h"
#include "ramanuj/core/alloc.h"
#include <string.h>

bool rmj_vk_swapchain_choose_format(rmj_vk_backend* vk) {
    vk->swap_format = VK_FORMAT_B8G8R8A8_UNORM;
    if (vk->headless) return true;

    uint32_t fmt_count = 0;
    vkGetPhysicalDeviceSurfaceFormatsKHR(vk->phys_dev, vk->surface, &fmt_count, NULL);
    if (fmt_count > 0) {
        VkSurfaceFormatKHR* fmts = (VkSurfaceFormatKHR*)rmj_calloc(RMJ_MEM_VULKAN, fmt_count, sizeof(VkSurfaceFormatKHR));
        if (!fmts) return false;
        vkGetPhysicalDeviceSurfaceFormatsKHR(vk->phys_dev, vk->surface, &fmt_count, fmts);
        vk->swap_format = fmts[0].format;
        for (u32 i = 0; i < fmt_count; ++i) {
            if (fmts[i].format == VK_FORMAT_B8G8R8A8_UNORM ||
                fmts[i].format == VK_FORMAT_R8G8B8A8_UNORM) {
                vk->swap_format = fmts[i].format;
                break;
            }
        }
        rmj_free(RMJ_MEM_VULKAN, fmts);
    }
    return true;
}

bool rmj_vk_targets_create(rmj_vk_backend* vk) {
    u32 sres = vk->shadow_res ? vk->shadow_res : RMJ_CSM_DEFAULT_RES;
    vk->shadow_res = sres;
    u32 pt_res = vk->pt_shadow_res ? vk->pt_shadow_res : RMJ_CLAMP(sres / 2U, 64U, RMJ_PT_SHADOW_DEFAULT_RES);
    vk->pt_shadow_res = pt_res;

    if (!rmj_vk_image_create(
            vk, vk->width, vk->height, VK_FORMAT_D32_SFLOAT,
            VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT, VK_IMAGE_ASPECT_DEPTH_BIT,
            &vk->depth_img)) {
        return false;
    }

    if (!rmj_vk_image_create(
            vk, sres * 2U, sres * 2U, VK_FORMAT_D32_SFLOAT,
            VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
            VK_IMAGE_ASPECT_DEPTH_BIT, &vk->shadow_atlas)) {
        return false;
    }
    VkFramebufferCreateInfo sfbci = {
        .sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO,
        .renderPass = vk->shadow_render_pass,
        .attachmentCount = 1,
        .pAttachments = &vk->shadow_atlas.view,
        .width = sres * 2U,
        .height = sres * 2U,
        .layers = 1
    };
    if (vkCreateFramebuffer(vk->device, &sfbci, NULL, &vk->shadow_fb) != VK_SUCCESS) return false;

    u32 pt_w = pt_res * RMJ_PT_SHADOW_FACES;
    u32 pt_h = pt_res * RMJ_PT_SHADOW_MAX_LIGHTS;
    if (!rmj_vk_image_create(
            vk, pt_w, pt_h, VK_FORMAT_D32_SFLOAT,
            VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
            VK_IMAGE_ASPECT_DEPTH_BIT, &vk->pt_shadow_atlas)) {
        return false;
    }
    VkFramebufferCreateInfo pfbci = {
        .sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO,
        .renderPass = vk->shadow_render_pass,
        .attachmentCount = 1,
        .pAttachments = &vk->pt_shadow_atlas.view,
        .width = pt_w,
        .height = pt_h,
        .layers = 1
    };
    if (vkCreateFramebuffer(vk->device, &pfbci, NULL, &vk->pt_shadow_fb) != VK_SUCCESS) return false;

    if (!rmj_vk_image_create(
            vk, vk->width, vk->height, VK_FORMAT_R16G16B16A16_SFLOAT,
            VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
            VK_IMAGE_ASPECT_COLOR_BIT, &vk->hdr_color)) {
        return false;
    }
    VkImageView hdr_atts[2] = {vk->hdr_color.view, vk->depth_img.view};
    VkFramebufferCreateInfo hfbci = {
        .sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO,
        .renderPass = vk->hdr_render_pass,
        .attachmentCount = 2,
        .pAttachments = hdr_atts,
        .width = vk->width,
        .height = vk->height,
        .layers = 1
    };
    if (vkCreateFramebuffer(vk->device, &hfbci, NULL, &vk->hdr_fb) != VK_SUCCESS) return false;

    if (vk->headless) {
        if (!rmj_vk_image_create(
                vk, vk->width, vk->height, vk->swap_format,
                VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
                VK_IMAGE_ASPECT_COLOR_BIT, &vk->offscreen_color)) {
            return false;
        }
        VkImageView atts[2] = {vk->offscreen_color.view, vk->depth_img.view};
        VkFramebufferCreateInfo fbci = {
            .sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO,
            .renderPass = vk->render_pass,
            .attachmentCount = 2,
            .pAttachments = atts,
            .width = vk->width,
            .height = vk->height,
            .layers = 1
        };
        return vkCreateFramebuffer(vk->device, &fbci, NULL, &vk->offscreen_fb) == VK_SUCCESS;
    }

    VkSurfaceCapabilitiesKHR scaps;
    vkGetPhysicalDeviceSurfaceCapabilitiesKHR(vk->phys_dev, vk->surface, &scaps);
    vk->swap_extent = (scaps.currentExtent.width != UINT32_MAX)
        ? scaps.currentExtent
        : (VkExtent2D){vk->width, vk->height};

    u32 img_count = scaps.minImageCount + 1;
    if (scaps.maxImageCount > 0 && img_count > scaps.maxImageCount) {
        img_count = scaps.maxImageCount;
    }

    VkSwapchainCreateInfoKHR sci = {
        .sType = VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR,
        .surface = vk->surface,
        .minImageCount = img_count,
        .imageFormat = vk->swap_format,
        .imageColorSpace = VK_COLOR_SPACE_SRGB_NONLINEAR_KHR,
        .imageExtent = vk->swap_extent,
        .imageArrayLayers = 1,
        .imageUsage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT,
        .imageSharingMode = VK_SHARING_MODE_EXCLUSIVE,
        .preTransform = scaps.currentTransform,
        .compositeAlpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR,
        .presentMode = VK_PRESENT_MODE_FIFO_KHR,
        .clipped = VK_TRUE
    };
    if (vkCreateSwapchainKHR(vk->device, &sci, NULL, &vk->swapchain) != VK_SUCCESS) return false;

    vkGetSwapchainImagesKHR(vk->device, vk->swapchain, &vk->swap_image_count, NULL);
    vk->swap_images = (VkImage*)rmj_calloc(RMJ_MEM_VULKAN, vk->swap_image_count, sizeof(VkImage));
    vk->swap_views = (VkImageView*)rmj_calloc(RMJ_MEM_VULKAN, vk->swap_image_count, sizeof(VkImageView));
    vk->framebuffers = (VkFramebuffer*)rmj_calloc(RMJ_MEM_VULKAN, vk->swap_image_count, sizeof(VkFramebuffer));
    if (!vk->swap_images || !vk->swap_views || !vk->framebuffers) return false;

    vkGetSwapchainImagesKHR(vk->device, vk->swapchain, &vk->swap_image_count, vk->swap_images);

    for (u32 i = 0; i < vk->swap_image_count; ++i) {
        VkImageViewCreateInfo ivci = {
            .sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO,
            .image = vk->swap_images[i],
            .viewType = VK_IMAGE_VIEW_TYPE_2D,
            .format = vk->swap_format,
            .subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1}
        };
        if (vkCreateImageView(vk->device, &ivci, NULL, &vk->swap_views[i]) != VK_SUCCESS) return false;

        VkImageView atts[2] = {vk->swap_views[i], vk->depth_img.view};
        VkFramebufferCreateInfo fbci = {
            .sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO,
            .renderPass = vk->render_pass,
            .attachmentCount = 2,
            .pAttachments = atts,
            .width = vk->swap_extent.width,
            .height = vk->swap_extent.height,
            .layers = 1
        };
        if (vkCreateFramebuffer(vk->device, &fbci, NULL, &vk->framebuffers[i]) != VK_SUCCESS) return false;
    }
    return true;
}

void rmj_vk_targets_destroy(rmj_vk_backend* vk) {
    if (vk->hdr_fb) {
        vkDestroyFramebuffer(vk->device, vk->hdr_fb, NULL);
        vk->hdr_fb = VK_NULL_HANDLE;
    }
    rmj_vk_image_destroy(vk, &vk->hdr_color);
    if (vk->pt_shadow_fb) {
        vkDestroyFramebuffer(vk->device, vk->pt_shadow_fb, NULL);
        vk->pt_shadow_fb = VK_NULL_HANDLE;
    }
    rmj_vk_image_destroy(vk, &vk->pt_shadow_atlas);
    if (vk->shadow_fb) {
        vkDestroyFramebuffer(vk->device, vk->shadow_fb, NULL);
        vk->shadow_fb = VK_NULL_HANDLE;
    }
    rmj_vk_image_destroy(vk, &vk->shadow_atlas);
    rmj_vk_image_destroy(vk, &vk->depth_img);
    if (vk->offscreen_fb) {
        vkDestroyFramebuffer(vk->device, vk->offscreen_fb, NULL);
        vk->offscreen_fb = VK_NULL_HANDLE;
    }
    rmj_vk_image_destroy(vk, &vk->offscreen_color);

    if (vk->framebuffers) {
        for (u32 i = 0; i < vk->swap_image_count; ++i) {
            if (vk->framebuffers[i]) vkDestroyFramebuffer(vk->device, vk->framebuffers[i], NULL);
            if (vk->swap_views[i]) vkDestroyImageView(vk->device, vk->swap_views[i], NULL);
        }
        rmj_free(RMJ_MEM_VULKAN, vk->framebuffers);
        rmj_free(RMJ_MEM_VULKAN, vk->swap_views);
        rmj_free(RMJ_MEM_VULKAN, vk->swap_images);
        vk->framebuffers = NULL;
        vk->swap_views = NULL;
        vk->swap_images = NULL;
        vk->swap_image_count = 0;
    }
    if (vk->swapchain) {
        vkDestroySwapchainKHR(vk->device, vk->swapchain, NULL);
        vk->swapchain = VK_NULL_HANDLE;
    }
}

static f32 half_to_f32(u16 h) {
    u32 sign = (u32)(h & 0x8000u) << 16;
    u32 exp = (h >> 10) & 0x1Fu;
    u32 mant = h & 0x03FFu;
    u32 bits = 0;
    if (exp == 0) {
        if (mant == 0) {
            bits = sign;
        } else {
            exp = 1;
            while ((mant & 0x0400u) == 0) { mant <<= 1; exp--; }
            mant &= 0x03FFu;
            bits = sign | ((exp + 112u) << 23) | (mant << 13);
        }
    } else if (exp == 31) {
        bits = sign | 0x7F800000u | (mant << 13);
    } else {
        bits = sign | ((exp + 112u) << 23) | (mant << 13);
    }
    f32 out = 0.0f;
    memcpy(&out, &bits, sizeof(out));
    return out;
}

rmj_hdr_stats rmj_vk_backend_get_hdr_stats(const rmj_vk_backend* c_vk) {
    rmj_vk_backend* vk = (rmj_vk_backend*)c_vk;
    if (!vk) return (rmj_hdr_stats){0};
    rmj_hdr_stats st = vk->last_hdr_stats;
    if (!vk->headless || !vk->hdr_color.handle || !vk->hdr_readback.handle) return st;

    VkImageLayout cur_hdr = vk->hdr_color.layout;
    if (cur_hdr == VK_IMAGE_LAYOUT_UNDEFINED) return st;

    vkWaitForFences(vk->device, 1, &vk->fence_frame, VK_TRUE, UINT64_MAX);
    vkResetCommandBuffer(vk->cmd_buf, 0);

    VkCommandBufferBeginInfo cbbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    vkBeginCommandBuffer(vk->cmd_buf, &cbbi);

    VkImageMemoryBarrier to_src = {
        .sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
        .oldLayout = cur_hdr,
        .newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
        .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .image = vk->hdr_color.handle,
        .subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1},
        .srcAccessMask = (cur_hdr == VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL) ? VK_ACCESS_SHADER_READ_BIT : VK_ACCESS_MEMORY_WRITE_BIT,
        .dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT
    };
    vkCmdPipelineBarrier(vk->cmd_buf,
                         (cur_hdr == VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL) ? VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT : VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
                         VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, NULL, 0, NULL, 1, &to_src);

    VkBufferImageCopy reg = {
        .imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1},
        .imageExtent = {vk->width, vk->height, 1}
    };
    vkCmdCopyImageToBuffer(vk->cmd_buf, vk->hdr_color.handle, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                           vk->hdr_readback.handle, 1, &reg);

    VkImageMemoryBarrier back_ro = {
        .sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
        .oldLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
        .newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
        .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .image = vk->hdr_color.handle,
        .subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1},
        .srcAccessMask = VK_ACCESS_TRANSFER_READ_BIT,
        .dstAccessMask = VK_ACCESS_SHADER_READ_BIT
    };
    vkCmdPipelineBarrier(vk->cmd_buf, VK_PIPELINE_STAGE_TRANSFER_BIT,
                         VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0, NULL, 0, NULL, 1, &back_ro);
    vk->hdr_color.layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;

    vkEndCommandBuffer(vk->cmd_buf);

    VkSubmitInfo si = {
        .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
        .commandBufferCount = 1,
        .pCommandBuffers = &vk->cmd_buf
    };
    if (vkQueueSubmit(vk->graphics_queue, 1, &si, VK_NULL_HANDLE) != VK_SUCCESS) return st;
    vkQueueWaitIdle(vk->graphics_queue);

    const u16* hpx = (const u16*)vk->hdr_readback.alloc.mapped;
    if (!hpx) return st;

    size_t count = (size_t)vk->width * vk->height;
    f64 sum_lum = 0.0;
    f32 max_lum = 0.0f;
    u64 above1 = 0;
    for (size_t i = 0; i < count; ++i) {
        f32 r = half_to_f32(hpx[i * 4 + 0]);
        f32 g = half_to_f32(hpx[i * 4 + 1]);
        f32 b = half_to_f32(hpx[i * 4 + 2]);
        f32 lum = 0.2126f * r + 0.7152f * g + 0.0722f * b;
        if (lum > max_lum) max_lum = lum;
        if (lum > 1.0f) above1++;
        sum_lum += (f64)lum;
    }
    st.max_luminance = max_lum;
    st.avg_luminance = count > 0 ? (f32)(sum_lum / (f64)count) : 0.0f;
    st.hdr_pixels_above_1 = above1;
    vk->last_hdr_stats = st;
    return st;
}

bool rmj_vk_backend_readback_rgba8(rmj_vk_backend* vk, u8* out_rgba8, u32 width, u32 height) {
    if (!vk || !vk->headless || !vk->offscreen_color.handle || !vk->readback.handle || !out_rgba8) {
        return false;
    }
    if (width != vk->width || height != vk->height) return false;
    VkImageLayout cur_off = vk->offscreen_color.layout;
    if (cur_off == VK_IMAGE_LAYOUT_UNDEFINED) return false;

    vkWaitForFences(vk->device, 1, &vk->fence_frame, VK_TRUE, UINT64_MAX);
    vkResetCommandBuffer(vk->cmd_buf, 0);

    VkCommandBufferBeginInfo cbbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    vkBeginCommandBuffer(vk->cmd_buf, &cbbi);

    VkImageMemoryBarrier to_src = {
        .sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
        .oldLayout = cur_off,
        .newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
        .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .image = vk->offscreen_color.handle,
        .subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1},
        .srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,
        .dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT
    };
    vkCmdPipelineBarrier(vk->cmd_buf, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
                         VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, NULL, 0, NULL, 1, &to_src);

    VkBufferImageCopy reg = {
        .imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1},
        .imageExtent = {vk->width, vk->height, 1}
    };
    vkCmdCopyImageToBuffer(vk->cmd_buf, vk->offscreen_color.handle, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                           vk->readback.handle, 1, &reg);

    VkImageMemoryBarrier back_gen = {
        .sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
        .oldLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
        .newLayout = VK_IMAGE_LAYOUT_GENERAL,
        .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .image = vk->offscreen_color.handle,
        .subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1},
        .srcAccessMask = VK_ACCESS_TRANSFER_READ_BIT,
        .dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT
    };
    vkCmdPipelineBarrier(vk->cmd_buf, VK_PIPELINE_STAGE_TRANSFER_BIT,
                         VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, 0, 0, NULL, 0, NULL, 1, &back_gen);
    vk->offscreen_color.layout = VK_IMAGE_LAYOUT_GENERAL;

    vkEndCommandBuffer(vk->cmd_buf);

    VkSubmitInfo si = {
        .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
        .commandBufferCount = 1,
        .pCommandBuffers = &vk->cmd_buf
    };
    if (vkQueueSubmit(vk->graphics_queue, 1, &si, VK_NULL_HANDLE) != VK_SUCCESS) return false;
    vkQueueWaitIdle(vk->graphics_queue);

    const u8* src = (const u8*)vk->readback.alloc.mapped;
    if (!src) return false;

    size_t sz = (size_t)vk->width * vk->height * 4;
    if (vk->swap_format == VK_FORMAT_B8G8R8A8_UNORM || vk->swap_format == VK_FORMAT_B8G8R8A8_SRGB) {
        size_t px_count = (size_t)vk->width * vk->height;
        for (size_t i = 0; i < px_count; ++i) {
            out_rgba8[i * 4 + 0] = src[i * 4 + 2];
            out_rgba8[i * 4 + 1] = src[i * 4 + 1];
            out_rgba8[i * 4 + 2] = src[i * 4 + 0];
            out_rgba8[i * 4 + 3] = src[i * 4 + 3];
        }
    } else {
        memcpy(out_rgba8, src, sz);
    }
    return true;
}
