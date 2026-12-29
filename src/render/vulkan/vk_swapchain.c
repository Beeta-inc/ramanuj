#include "vk_backend_internal.h"
#include "ramanuj/core/log.h"

#include <string.h>

#define RMJ_VK_SC_MAX_IMAGES 8U

struct rmj_vk_swapchain {
    rmj_vk_backend*         vk;
    rmj_vk_surface_provider provider;
    VkSurfaceKHR            surface;
    VkSwapchainKHR          swapchain;
    VkFormat                format;
    VkExtent2D              extent;
    rmj_vk_present_mode     req_mode;
    bool                    prefer_srgb;

    rmj_u32     image_count;
    VkImage     images[RMJ_VK_SC_MAX_IMAGES];
    VkImageView views[RMJ_VK_SC_MAX_IMAGES];

    VkSemaphore acquire_sems[RMJ_VK_MAX_FRAMES];
    VkSemaphore present_sems[RMJ_VK_SC_MAX_IMAGES];
    rmj_u32     sync_cursor;
};

static VkPresentModeKHR pick_present_mode(VkPhysicalDevice pd, VkSurfaceKHR surf, rmj_vk_present_mode req) {
    uint32_t count = 0U;
    if (vkGetPhysicalDeviceSurfacePresentModesKHR(pd, surf, &count, NULL) != VK_SUCCESS || count == 0U) {
        return VK_PRESENT_MODE_FIFO_KHR;
    }
    VkPresentModeKHR modes[16];
    if (count > 16U) count = 16U;
    if (vkGetPhysicalDeviceSurfacePresentModesKHR(pd, surf, &count, modes) != VK_SUCCESS) {
        return VK_PRESENT_MODE_FIFO_KHR;
    }
    VkPresentModeKHR want = VK_PRESENT_MODE_FIFO_KHR;
    if (req == RMJ_VK_PRESENT_MAILBOX) want = VK_PRESENT_MODE_MAILBOX_KHR;
    else if (req == RMJ_VK_PRESENT_IMMEDIATE) want = VK_PRESENT_MODE_IMMEDIATE_KHR;
    for (uint32_t i = 0U; i < count; ++i) {
        if (modes[i] == want) return want;
    }
    return VK_PRESENT_MODE_FIFO_KHR;
}

static VkSurfaceFormatKHR pick_surface_format(VkPhysicalDevice pd, VkSurfaceKHR surf, bool srgb) {
    uint32_t count = 0U;
    VkSurfaceFormatKHR fallback = { VK_FORMAT_B8G8R8A8_UNORM, VK_COLOR_SPACE_SRGB_NONLINEAR_KHR };
    if (vkGetPhysicalDeviceSurfaceFormatsKHR(pd, surf, &count, NULL) != VK_SUCCESS || count == 0U) {
        return fallback;
    }
    VkSurfaceFormatKHR fmts[32];
    if (count > 32U) count = 32U;
    if (vkGetPhysicalDeviceSurfaceFormatsKHR(pd, surf, &count, fmts) != VK_SUCCESS) return fallback;
    VkFormat want = srgb ? VK_FORMAT_B8G8R8A8_SRGB : VK_FORMAT_B8G8R8A8_UNORM;
    VkFormat alt  = srgb ? VK_FORMAT_R8G8B8A8_SRGB : VK_FORMAT_R8G8B8A8_UNORM;
    for (uint32_t i = 0U; i < count; ++i) {
        if ((fmts[i].format == want || fmts[i].format == alt) &&
            fmts[i].colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR) {
            return fmts[i];
        }
    }
    return fmts[0];
}

static void destroy_sc_images(rmj_vk_swapchain* sc) {
    if (!sc || !sc->vk) return;
    for (rmj_u32 i = 0U; i < sc->image_count; ++i) {
        if (sc->views[i] != VK_NULL_HANDLE) {
            vkDestroyImageView(sc->vk->device, sc->views[i], NULL);
            sc->views[i] = VK_NULL_HANDLE;
        }
        sc->images[i] = VK_NULL_HANDLE;
    }
    sc->image_count = 0U;
}

static rmj_result rebuild_swapchain(rmj_vk_swapchain* sc, rmj_u32 req_w, rmj_u32 req_h) {
    rmj_vk_backend* vk = sc->vk;
    VkSurfaceCapabilitiesKHR caps;
    if (vkGetPhysicalDeviceSurfaceCapabilitiesKHR(vk->phys_device, sc->surface, &caps) != VK_SUCCESS) {
        return RMJ_ERR_INTERNAL;
    }
    VkExtent2D ext;
    if (caps.currentExtent.width != UINT32_MAX && caps.currentExtent.height != UINT32_MAX) {
        ext = caps.currentExtent;
    } else {
        ext.width = req_w;
        ext.height = req_h;
        if (ext.width < caps.minImageExtent.width) ext.width = caps.minImageExtent.width;
        if (ext.height < caps.minImageExtent.height) ext.height = caps.minImageExtent.height;
        if (ext.width > caps.maxImageExtent.width) ext.width = caps.maxImageExtent.width;
        if (ext.height > caps.maxImageExtent.height) ext.height = caps.maxImageExtent.height;
    }
    if (ext.width == 0U || ext.height == 0U) {
        sc->extent = ext;
        return RMJ_OK; /* Minimized: caller skips present safely */
    }

    VkSurfaceFormatKHR sf = pick_surface_format(vk->phys_device, sc->surface, sc->prefer_srgb);
    VkPresentModeKHR pm = pick_present_mode(vk->phys_device, sc->surface, sc->req_mode);
    uint32_t img_count = caps.minImageCount + 1U;
    if (caps.maxImageCount > 0U && img_count > caps.maxImageCount) img_count = caps.maxImageCount;
    if (img_count > RMJ_VK_SC_MAX_IMAGES) img_count = RMJ_VK_SC_MAX_IMAGES;

    if ((caps.supportedUsageFlags & VK_IMAGE_USAGE_TRANSFER_DST_BIT) == 0U) {
        return RMJ_ERR_CAPABILITY_MISSING;
    }

    VkSwapchainKHR old_sc = sc->swapchain;
    VkSwapchainCreateInfoKHR sci;
    memset(&sci, 0, sizeof(sci));
    sci.sType = VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR;
    sci.surface = sc->surface;
    sci.minImageCount = img_count;
    sci.imageFormat = sf.format;
    sci.imageColorSpace = sf.colorSpace;
    sci.imageExtent = ext;
    sci.imageArrayLayers = 1U;
    sci.imageUsage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    sci.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
    sci.preTransform = caps.currentTransform;
    sci.compositeAlpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
    sci.presentMode = pm;
    sci.clipped = VK_TRUE;
    sci.oldSwapchain = old_sc;

    VkSwapchainKHR new_sc = VK_NULL_HANDLE;
    if (vkCreateSwapchainKHR(vk->device, &sci, NULL, &new_sc) != VK_SUCCESS) {
        return RMJ_ERR_INTERNAL;
    }
    destroy_sc_images(sc);
    if (old_sc != VK_NULL_HANDLE) vkDestroySwapchainKHR(vk->device, old_sc, NULL);
    sc->swapchain = new_sc;
    sc->format = sf.format;
    sc->extent = ext;

    uint32_t actual = 0U;
    if (vkGetSwapchainImagesKHR(vk->device, sc->swapchain, &actual, NULL) != VK_SUCCESS || actual == 0U) {
        return RMJ_ERR_INTERNAL;
    }
    if (actual > RMJ_VK_SC_MAX_IMAGES) actual = RMJ_VK_SC_MAX_IMAGES;
    if (vkGetSwapchainImagesKHR(vk->device, sc->swapchain, &actual, sc->images) != VK_SUCCESS) {
        return RMJ_ERR_INTERNAL;
    }
    sc->image_count = actual;

    for (rmj_u32 i = 0U; i < actual; ++i) {
        VkImageViewCreateInfo ivci;
        memset(&ivci, 0, sizeof(ivci));
        ivci.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        ivci.image = sc->images[i];
        ivci.viewType = VK_IMAGE_VIEW_TYPE_2D;
        ivci.format = sf.format;
        ivci.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        ivci.subresourceRange.levelCount = 1U;
        ivci.subresourceRange.layerCount = 1U;
        if (vkCreateImageView(vk->device, &ivci, NULL, &sc->views[i]) != VK_SUCCESS) {
            destroy_sc_images(sc);
            return RMJ_ERR_INTERNAL;
        }
    }
    return RMJ_OK;
}

rmj_result rmj_vk_swapchain_create(rmj_vk_backend* vk, const rmj_vk_swapchain_desc* desc,
                                   rmj_vk_swapchain** out_sc) {
    if (!vk || !desc || !out_sc || desc->struct_size < sizeof(rmj_vk_swapchain_desc) || !desc->provider) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_sc = NULL;
    if (!vk->caps.has_swapchain) return RMJ_ERR_CAPABILITY_MISSING;
    if (!desc->provider->create_surface) return RMJ_ERR_INVALID_ARG;

    rmj_vk_swapchain* sc = (rmj_vk_swapchain*)rmj_alloc_aligned(
        vk->alloc, sizeof(rmj_vk_swapchain), _Alignof(rmj_vk_swapchain),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    if (!sc) return RMJ_ERR_OUT_OF_MEMORY;
    memset(sc, 0, sizeof(*sc));
    sc->vk = vk;
    sc->provider = *desc->provider;
    sc->req_mode = desc->present_mode;
    sc->prefer_srgb = desc->srgb;

    rmj_u64 raw_surf = 0ULL;
    rmj_result r = sc->provider.create_surface(sc->provider.user_data, vk->instance, &raw_surf);
    if (!rmj_result_is_ok(r) || raw_surf == 0ULL) {
        rmj_free_aligned(vk->alloc, sc, sizeof(*sc), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
        return rmj_result_is_ok(r) ? RMJ_ERR_INTERNAL : r;
    }
    sc->surface = (VkSurfaceKHR)(uintptr_t)raw_surf;

    VkBool32 supported = VK_FALSE;
    if (vkGetPhysicalDeviceSurfaceSupportKHR(vk->phys_device, vk->graphics_family, sc->surface, &supported) != VK_SUCCESS ||
        supported != VK_TRUE) {
        rmj_vk_swapchain_destroy(sc);
        return RMJ_ERR_CAPABILITY_MISSING;
    }
    if (sc->provider.supports_present &&
        !sc->provider.supports_present(sc->provider.user_data, vk->phys_device, vk->graphics_family)) {
        rmj_vk_swapchain_destroy(sc);
        return RMJ_ERR_CAPABILITY_MISSING;
    }

    VkSemaphoreCreateInfo sci = { .sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO };
    for (rmj_u32 i = 0U; i < RMJ_VK_MAX_FRAMES; ++i) {
        if (vkCreateSemaphore(vk->device, &sci, NULL, &sc->acquire_sems[i]) != VK_SUCCESS) {
            rmj_vk_swapchain_destroy(sc);
            return RMJ_ERR_INTERNAL;
        }
    }
    for (rmj_u32 i = 0U; i < RMJ_VK_SC_MAX_IMAGES; ++i) {
        if (vkCreateSemaphore(vk->device, &sci, NULL, &sc->present_sems[i]) != VK_SUCCESS) {
            rmj_vk_swapchain_destroy(sc);
            return RMJ_ERR_INTERNAL;
        }
    }

    r = rebuild_swapchain(sc, desc->width, desc->height);
    if (!rmj_result_is_ok(r)) {
        rmj_vk_swapchain_destroy(sc);
        return r;
    }
    *out_sc = sc;
    return RMJ_OK;
}

void rmj_vk_swapchain_destroy(rmj_vk_swapchain* sc) {
    if (!sc) return;
    rmj_vk_backend* vk = sc->vk;
    if (vk && vk->device != VK_NULL_HANDLE) {
        (void)vkDeviceWaitIdle(vk->device);
        destroy_sc_images(sc);
        if (sc->swapchain != VK_NULL_HANDLE) vkDestroySwapchainKHR(vk->device, sc->swapchain, NULL);
        for (rmj_u32 i = 0U; i < RMJ_VK_MAX_FRAMES; ++i) {
            if (sc->acquire_sems[i] != VK_NULL_HANDLE) vkDestroySemaphore(vk->device, sc->acquire_sems[i], NULL);
        }
        for (rmj_u32 i = 0U; i < RMJ_VK_SC_MAX_IMAGES; ++i) {
            if (sc->present_sems[i] != VK_NULL_HANDLE) vkDestroySemaphore(vk->device, sc->present_sems[i], NULL);
        }
    }
    if (sc->surface != VK_NULL_HANDLE && sc->provider.destroy_surface && vk && vk->instance != VK_NULL_HANDLE) {
        sc->provider.destroy_surface(sc->provider.user_data, vk->instance, (rmj_u64)(uintptr_t)sc->surface);
    }
    rmj_free_aligned(vk->alloc, sc, sizeof(*sc), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
}

rmj_result rmj_vk_swapchain_resize(rmj_vk_swapchain* sc, rmj_u32 width, rmj_u32 height) {
    if (!sc) return RMJ_ERR_INVALID_ARG;
    (void)vkDeviceWaitIdle(sc->vk->device);
    return rebuild_swapchain(sc, width, height);
}

void rmj_vk_swapchain_extent(const rmj_vk_swapchain* sc, rmj_u32* out_w, rmj_u32* out_h) {
    if (out_w) *out_w = sc ? sc->extent.width : 0U;
    if (out_h) *out_h = sc ? sc->extent.height : 0U;
}

rmj_u32 rmj_vk_swapchain_image_count(const rmj_vk_swapchain* sc) {
    return sc ? sc->image_count : 0U;
}

rmj_result rmj_vk_swapchain_render_and_present(
    rmj_vk_swapchain* sc,
    const rmj_render_snapshot* snap,
    const rmj_vk_mesh_h* draw_meshes,
    const rmj_vk_material_ubo* draw_materials,
    const rmj_vk_material_textures* draw_textures,
    rmj_u32 draw_count,
    rmj_vec3 sun_dir,
    rmj_f32 sun_intensity,
    rmj_vec3 sun_color,
    rmj_f32 exposure,
    bool* out_needs_recreate
) {
    if (out_needs_recreate) *out_needs_recreate = false;
    if (!sc || !snap || !sc->vk->pipe.ready) return RMJ_ERR_INVALID_STATE;
    if (sc->extent.width == 0U || sc->extent.height == 0U || sc->swapchain == VK_NULL_HANDLE) {
        return RMJ_OK;
    }

    rmj_vk_backend* vk = sc->vk;
    rmj_vk_pipeline_state* p = &vk->pipe;
    if (p->width != sc->extent.width || p->height != sc->extent.height) {
        rmj_result rr = rmj_vk_pipeline_resize(vk, sc->extent.width, sc->extent.height);
        if (!rmj_result_is_ok(rr)) return rr;
    }

    rmj_u32 sync_idx = sc->sync_cursor % vk->frames_in_flight;
    VkSemaphore acq = sc->acquire_sems[sync_idx];
    uint32_t img_idx = 0U;
    VkResult vr = vkAcquireNextImageKHR(vk->device, sc->swapchain, UINT64_MAX, acq, VK_NULL_HANDLE, &img_idx);
    if (vr == VK_ERROR_OUT_OF_DATE_KHR) {
        if (out_needs_recreate) *out_needs_recreate = true;
        return RMJ_OK;
    }
    if (vr != VK_SUCCESS && vr != VK_SUBOPTIMAL_KHR) return RMJ_ERR_INTERNAL;
    if (vr == VK_SUBOPTIMAL_KHR && out_needs_recreate) *out_needs_recreate = true;

    /* Render scene into offscreen frame-slot target (reuses Render Graph + PBR + CSM) */
    rmj_result r = rmj_vk_render_offscreen_textured(
        vk, snap, draw_meshes, draw_materials, draw_textures, draw_count,
        sun_dir, sun_intensity, sun_color, exposure, NULL, 0U);
    if (!rmj_result_is_ok(r)) return r;

    /* Blit rendered slot image into acquired swapchain image and present */
    rmj_u32 last_slot = (p->frame_cursor + vk->frames_in_flight - 1U) % vk->frames_in_flight;
    rmj_vk_frame_slot* slot = &p->frames[last_slot];
    (void)rmj_vk_pipeline_wait_slot(vk, slot);

    VkCommandBuffer cmd = p->upload_cmd_buf;
    (void)vkResetCommandBuffer(cmd, 0U);
    VkCommandBufferBeginInfo cbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    if (vkBeginCommandBuffer(cmd, &cbi) != VK_SUCCESS) return RMJ_ERR_INTERNAL;

    VkImageMemoryBarrier pre[1];
    memset(pre, 0, sizeof(pre));
    pre[0].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
    pre[0].srcAccessMask = 0U;
    pre[0].dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    pre[0].oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    pre[0].newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    pre[0].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    pre[0].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    pre[0].image = sc->images[img_idx];
    pre[0].subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    pre[0].subresourceRange.levelCount = 1U;
    pre[0].subresourceRange.layerCount = 1U;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
                         0U, 0U, NULL, 0U, NULL, 1U, pre);

    VkImageBlit bl;
    memset(&bl, 0, sizeof(bl));
    bl.srcSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    bl.srcSubresource.layerCount = 1U;
    bl.srcOffsets[1].x = (int32_t)p->width;
    bl.srcOffsets[1].y = (int32_t)p->height;
    bl.srcOffsets[1].z = 1;
    bl.dstSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    bl.dstSubresource.layerCount = 1U;
    bl.dstOffsets[1].x = (int32_t)sc->extent.width;
    bl.dstOffsets[1].y = (int32_t)sc->extent.height;
    bl.dstOffsets[1].z = 1;
    vkCmdBlitImage(cmd, slot->color_img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                   sc->images[img_idx], VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                   1U, &bl, VK_FILTER_NEAREST);

    pre[0].srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    pre[0].dstAccessMask = 0U;
    pre[0].oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    pre[0].newLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,
                         0U, 0U, NULL, 0U, NULL, 1U, pre);
    if (vkEndCommandBuffer(cmd) != VK_SUCCESS) return RMJ_ERR_INTERNAL;

    VkPipelineStageFlags wait_stage = VK_PIPELINE_STAGE_TRANSFER_BIT;
    VkSemaphore pres_sem = sc->present_sems[img_idx];
    (void)vkResetFences(vk->device, 1U, &p->upload_fence);
    VkSubmitInfo si = {
        .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
        .waitSemaphoreCount = 1U, .pWaitSemaphores = &acq, .pWaitDstStageMask = &wait_stage,
        .commandBufferCount = 1U, .pCommandBuffers = &cmd,
        .signalSemaphoreCount = 1U, .pSignalSemaphores = &pres_sem
    };
    if (vkQueueSubmit(vk->graphics_queue, 1U, &si, p->upload_fence) != VK_SUCCESS) return RMJ_ERR_INTERNAL;
    if (vkWaitForFences(vk->device, 1U, &p->upload_fence, VK_TRUE, UINT64_MAX) != VK_SUCCESS) return RMJ_ERR_INTERNAL;

    VkPresentInfoKHR pi = {
        .sType = VK_STRUCTURE_TYPE_PRESENT_INFO_KHR,
        .waitSemaphoreCount = 1U, .pWaitSemaphores = &pres_sem,
        .swapchainCount = 1U, .pSwapchains = &sc->swapchain,
        .pImageIndices = &img_idx
    };
    vr = vkQueuePresentKHR(vk->graphics_queue, &pi);
    if (vr == VK_ERROR_OUT_OF_DATE_KHR || vr == VK_SUBOPTIMAL_KHR) {
        if (out_needs_recreate) *out_needs_recreate = true;
    } else if (vr != VK_SUCCESS) {
        return RMJ_ERR_INTERNAL;
    }
    sc->sync_cursor = (sync_idx + 1U) % vk->frames_in_flight;
    return RMJ_OK;
}
