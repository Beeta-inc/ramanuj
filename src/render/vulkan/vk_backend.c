#include "vk_internal.h"
#include "ramanuj/core/alloc.h"
#include <string.h>

static bool ensure_geometry_capacity(rmj_vk_backend* vk, const rmj_render_scene* scene) {
    u64 needed_verts = 0;
    u64 needed_indices = 0;
    for (u32 m = 0; m < scene->mesh_count; ++m) {
        needed_verts += scene->meshes[m].vertex_count;
        needed_indices += scene->meshes[m].index_count;
    }
    if (needed_verts == 0 || needed_indices == 0) return true;

    if (scene->mesh_count > vk->mesh_offset_capacity) {
        u32 new_cap = RMJ_MAX(scene->mesh_count, 32U);
        u32* vo = (u32*)rmj_realloc(RMJ_MEM_VULKAN, vk->mesh_v_offsets, sizeof(u32) * new_cap);
        u32* io = (u32*)rmj_realloc(RMJ_MEM_VULKAN, vk->mesh_i_offsets, sizeof(u32) * new_cap);
        if (!vo || !io) return false;
        vk->mesh_v_offsets = vo;
        vk->mesh_i_offsets = io;
        vk->mesh_offset_capacity = new_cap;
    }

    VkDeviceSize req_vbytes = needed_verts * sizeof(rmj_vertex);
    VkDeviceSize req_ibytes = needed_indices * sizeof(u32);
    VkMemoryPropertyFlags host_vis =
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;

    if (req_vbytes > vk->vbo.size) {
        rmj_vk_buffer_destroy(vk, &vk->vbo);
        VkDeviceSize alloc_v = RMJ_MAX(req_vbytes * 2, sizeof(rmj_vertex) * 65536ULL);
        if (!rmj_vk_buffer_create(vk, alloc_v, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, host_vis, false, &vk->vbo)) {
            return false;
        }
    }
    if (req_ibytes > vk->ibo.size) {
        rmj_vk_buffer_destroy(vk, &vk->ibo);
        VkDeviceSize alloc_i = RMJ_MAX(req_ibytes * 2, sizeof(u32) * 196608ULL);
        if (!rmj_vk_buffer_create(vk, alloc_i, VK_BUFFER_USAGE_INDEX_BUFFER_BIT, host_vis, false, &vk->ibo)) {
            return false;
        }
    }
    return true;
}

rmj_vk_backend* rmj_vk_backend_create(const rmj_rhi_desc* desc, rmj_gpu_caps* out_caps) {
    if (!desc) return NULL;
    rmj_vk_backend* vk = (rmj_vk_backend*)rmj_calloc(RMJ_MEM_VULKAN, 1, sizeof(rmj_vk_backend));
    if (!vk) return NULL;

    vk->window = desc->window;
    vk->width = desc->width ? desc->width : 1280;
    vk->height = desc->height ? desc->height : 720;
    vk->headless = !desc->window || rmj_window_is_headless(desc->window);

    if (!rmj_vk_device_init(vk, desc->enable_validation)) {
        rmj_vk_backend_destroy(vk);
        return NULL;
    }

    rmj_vk_allocator_init(vk);
    rmj_vk_swapchain_choose_format(vk);

    if (!rmj_vk_pipelines_create(vk) ||
        !rmj_vk_targets_create(vk) ||
        !rmj_vk_pt_resources_create(vk)) {
        rmj_vk_backend_destroy(vk);
        return NULL;
    }

    VkCommandPoolCreateInfo cpci = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO,
        .flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT,
        .queueFamilyIndex = vk->graphics_family
    };
    vkCreateCommandPool(vk->device, &cpci, NULL, &vk->cmd_pool);

    VkCommandBufferAllocateInfo cbai = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO,
        .commandPool = vk->cmd_pool,
        .level = VK_COMMAND_BUFFER_LEVEL_PRIMARY,
        .commandBufferCount = 1
    };
    vkAllocateCommandBuffers(vk->device, &cbai, &vk->cmd_buf);

    VkSemaphoreCreateInfo sci_s = {.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
    vkCreateSemaphore(vk->device, &sci_s, NULL, &vk->sem_avail);
    vkCreateSemaphore(vk->device, &sci_s, NULL, &vk->sem_render);
    VkFenceCreateInfo fci = {
        .sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO,
        .flags = VK_FENCE_CREATE_SIGNALED_BIT
    };
    vkCreateFence(vk->device, &fci, NULL, &vk->fence_frame);

    if (out_caps) *out_caps = vk->caps;
    RMJ_LOGI("vulkan", "Initialized device '%s' (API %u.%u, sw=%s, hw_rt=%s, ray_query=%s)",
             vk->caps.device_name, vk->caps.api_version_major, vk->caps.api_version_minor,
             vk->caps.is_software_device ? "yes" : "no",
             vk->caps.supports_ray_tracing_pipeline ? "yes" : "no",
             vk->caps.supports_ray_query ? "yes" : "no");
    return vk;
}

void rmj_vk_backend_destroy(rmj_vk_backend* vk) {
    if (!vk) return;
    if (vk->device) vkDeviceWaitIdle(vk->device);

    rmj_vk_rt_destroy_as(vk);
    rmj_vk_buffer_destroy(vk, &vk->vbo);
    rmj_vk_buffer_destroy(vk, &vk->ibo);
    rmj_free(RMJ_MEM_VULKAN, vk->mesh_v_offsets);
    rmj_free(RMJ_MEM_VULKAN, vk->mesh_i_offsets);

    rmj_vk_pt_resources_destroy(vk);

    if (vk->fence_frame) vkDestroyFence(vk->device, vk->fence_frame, NULL);
    if (vk->sem_avail) vkDestroySemaphore(vk->device, vk->sem_avail, NULL);
    if (vk->sem_render) vkDestroySemaphore(vk->device, vk->sem_render, NULL);
    if (vk->cmd_pool) vkDestroyCommandPool(vk->device, vk->cmd_pool, NULL);

    rmj_vk_pipelines_destroy(vk);
    rmj_vk_targets_destroy(vk);
    rmj_vk_allocator_destroy(vk);
    rmj_vk_device_shutdown(vk);
    rmj_free(RMJ_MEM_VULKAN, vk);
}

bool rmj_vk_backend_resize(rmj_vk_backend* vk, u32 width, u32 height) {
    if (!vk || width == 0 || height == 0) return false;
    vkDeviceWaitIdle(vk->device);
    vk->width = width;
    vk->height = height;
    rmj_vk_targets_destroy(vk);
    rmj_vk_pt_resources_destroy(vk);
    return rmj_vk_targets_create(vk) && rmj_vk_pt_resources_create(vk);
}

bool rmj_vk_backend_render(
    rmj_vk_backend* vk,
    const rmj_render_scene* scene,
    rmj_render_mode mode,
    const u8* pt_rgba8_if_fallback
) {
    if (!vk || !scene) return false;

    vkWaitForFences(vk->device, 1, &vk->fence_frame, VK_TRUE, UINT64_MAX);
    if (vk->rt_enabled && mode != RMJ_RENDER_RASTER && (!vk->as_built || scene->scene_dirty)) {
        rmj_vk_rt_build_scene_as(vk, scene);
    }
    vkResetFences(vk->device, 1, &vk->fence_frame);

    uint32_t img_idx = 0;
    if (!vk->headless) {
        VkResult ar = vkAcquireNextImageKHR(vk->device, vk->swapchain, UINT64_MAX, vk->sem_avail, VK_NULL_HANDLE, &img_idx);
        if (ar == VK_ERROR_OUT_OF_DATE_KHR) {
            rmj_vk_backend_resize(vk, vk->width, vk->height);
            return true;
        }
    }

    vkResetCommandBuffer(vk->cmd_buf, 0);
    VkCommandBufferBeginInfo cbbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    vkBeginCommandBuffer(vk->cmd_buf, &cbbi);

    bool present_pt = (mode != RMJ_RENDER_RASTER) && (pt_rgba8_if_fallback != NULL);
    if (present_pt) {
        rmj_vk_record_pt_upload(vk, pt_rgba8_if_fallback);
    }

    VkClearValue clears[2];
    clears[0].color = (VkClearColorValue){{0.08f, 0.11f, 0.16f, 1.0f}};
    clears[1].depthStencil = (VkClearDepthStencilValue){1.0f, 0};

    VkExtent2D ext = vk->headless ? (VkExtent2D){vk->width, vk->height} : vk->swap_extent;
    VkFramebuffer fb = vk->headless ? vk->offscreen_fb : vk->framebuffers[img_idx];

    VkRenderPassBeginInfo rpbi = {
        .sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO,
        .renderPass = vk->render_pass,
        .framebuffer = fb,
        .renderArea = {{0, 0}, ext},
        .clearValueCount = 2,
        .pClearValues = clears
    };
    vkCmdBeginRenderPass(vk->cmd_buf, &rpbi, VK_SUBPASS_CONTENTS_INLINE);

    VkViewport vp = {0.0f, 0.0f, (f32)ext.width, (f32)ext.height, 0.0f, 1.0f};
    VkRect2D sc = {{0, 0}, ext};
    vkCmdSetViewport(vk->cmd_buf, 0, 1, &vp);
    vkCmdSetScissor(vk->cmd_buf, 0, 1, &sc);

    if (present_pt) {
        vkCmdBindPipeline(vk->cmd_buf, VK_PIPELINE_BIND_POINT_GRAPHICS, vk->fs_pipeline);
        vkCmdBindDescriptorSets(vk->cmd_buf, VK_PIPELINE_BIND_POINT_GRAPHICS, vk->fs_layout,
                                0, 1, &vk->fs_desc_set, 0, NULL);
        vkCmdDraw(vk->cmd_buf, 3, 1, 0, 0);
    } else if (scene->mesh_count > 0 && scene->instance_count > 0 && ensure_geometry_capacity(vk, scene)) {
        rmj_vertex* v_ptr = (rmj_vertex*)vk->vbo.alloc.mapped;
        u32* i_ptr = (u32*)vk->ibo.alloc.mapped;
        if (v_ptr && i_ptr) {
            u32 v_cursor = 0, i_cursor = 0;
            for (u32 m = 0; m < scene->mesh_count; ++m) {
                const rmj_render_mesh* mesh = &scene->meshes[m];
                vk->mesh_v_offsets[m] = v_cursor;
                vk->mesh_i_offsets[m] = i_cursor;
                if (mesh->vertex_count > 0 && mesh->index_count > 0) {
                    memcpy(v_ptr + v_cursor, mesh->vertices, sizeof(rmj_vertex) * mesh->vertex_count);
                    memcpy(i_ptr + i_cursor, mesh->indices, sizeof(u32) * mesh->index_count);
                    v_cursor += mesh->vertex_count;
                    i_cursor += mesh->index_count;
                }
            }

            vkCmdBindPipeline(vk->cmd_buf, VK_PIPELINE_BIND_POINT_GRAPHICS, vk->raster_pipeline);
            VkDeviceSize zero_off = 0;
            vkCmdBindVertexBuffers(vk->cmd_buf, 0, 1, &vk->vbo.handle, &zero_off);
            vkCmdBindIndexBuffer(vk->cmd_buf, vk->ibo.handle, 0, VK_INDEX_TYPE_UINT32);

            rmj_mat4 vp_mat = rmj_mat4_mul(scene->proj, scene->view);
            vp_mat.m[1] = -vp_mat.m[1];
            vp_mat.m[5] = -vp_mat.m[5];
            vp_mat.m[9] = -vp_mat.m[9];
            vp_mat.m[13] = -vp_mat.m[13];

            for (u32 inst = 0; inst < scene->instance_count; ++inst) {
                u32 mid = scene->instances[inst].mesh_id;
                if (mid >= scene->mesh_count) continue;
                const rmj_render_mesh* mesh = &scene->meshes[mid];
                if (mesh->index_count == 0) continue;

                struct {
                    rmj_mat4 mvp;
                    rmj_vec4 tint;
                } pc;
                pc.mvp = rmj_mat4_mul(vp_mat, scene->instances[inst].transform);
                pc.tint = scene->instances[inst].tint;
                u32 mat_id = scene->instances[inst].material_id;
                if (scene->materials && mat_id < scene->material_count) {
                    const rmj_material* mat = &scene->materials[mat_id];
                    rmj_vec3 base_c = (rmj_v3_len_sq(mat->emission) > 0.1f) ? rmj_v3(1.0f, 0.95f, 0.78f) : mat->albedo;
                    pc.tint.x *= base_c.x;
                    pc.tint.y *= base_c.y;
                    pc.tint.z *= base_c.z;
                }
                vkCmdPushConstants(vk->cmd_buf, vk->raster_layout, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(pc), &pc);
                vkCmdDrawIndexed(vk->cmd_buf, mesh->index_count, 1,
                                 vk->mesh_i_offsets[mid], (int32_t)vk->mesh_v_offsets[mid], 0);
            }
        }
    }

    vkCmdEndRenderPass(vk->cmd_buf);
    vkEndCommandBuffer(vk->cmd_buf);

    VkPipelineStageFlags wait_stage = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    VkSubmitInfo si = {
        .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
        .waitSemaphoreCount = vk->headless ? 0 : 1,
        .pWaitSemaphores = vk->headless ? NULL : &vk->sem_avail,
        .pWaitDstStageMask = vk->headless ? NULL : &wait_stage,
        .commandBufferCount = 1,
        .pCommandBuffers = &vk->cmd_buf,
        .signalSemaphoreCount = vk->headless ? 0 : 1,
        .pSignalSemaphores = vk->headless ? NULL : &vk->sem_render
    };
    if (vkQueueSubmit(vk->graphics_queue, 1, &si, vk->fence_frame) != VK_SUCCESS) {
        return false;
    }

    if (!vk->headless) {
        VkPresentInfoKHR pi = {
            .sType = VK_STRUCTURE_TYPE_PRESENT_INFO_KHR,
            .waitSemaphoreCount = 1,
            .pWaitSemaphores = &vk->sem_render,
            .swapchainCount = 1,
            .pSwapchains = &vk->swapchain,
            .pImageIndices = &img_idx
        };
        vkQueuePresentKHR(vk->graphics_queue, &pi);
    }

    return true;
}

void* rmj_vk_backend_create_buffer(rmj_vk_backend* vk, size_t size, u32 usage, const void* init_data) {
    if (!vk || size == 0) return NULL;
    VkBufferUsageFlags vk_usage = 0;
    if (usage & RMJ_RHI_BUFFER_VERTEX)  vk_usage |= VK_BUFFER_USAGE_VERTEX_BUFFER_BIT;
    if (usage & RMJ_RHI_BUFFER_INDEX)   vk_usage |= VK_BUFFER_USAGE_INDEX_BUFFER_BIT;
    if (usage & RMJ_RHI_BUFFER_UNIFORM) vk_usage |= VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT;
    if (usage & RMJ_RHI_BUFFER_STORAGE) vk_usage |= VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
    if (vk_usage == 0) vk_usage = VK_BUFFER_USAGE_VERTEX_BUFFER_BIT;

    rmj_vk_buffer* buf = (rmj_vk_buffer*)rmj_calloc(RMJ_MEM_VULKAN, 1, sizeof(rmj_vk_buffer));
    if (!buf) return NULL;

    VkMemoryPropertyFlags host_vis =
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    if (!rmj_vk_buffer_create(vk, (VkDeviceSize)size, vk_usage, host_vis, false, buf)) {
        rmj_free(RMJ_MEM_VULKAN, buf);
        return NULL;
    }
    if (init_data && buf->alloc.mapped) {
        memcpy(buf->alloc.mapped, init_data, size);
    }
    return buf;
}

bool rmj_vk_backend_update_buffer(rmj_vk_backend* vk, void* buf_handle, size_t offset, const void* data, size_t size) {
    (void)vk;
    rmj_vk_buffer* buf = (rmj_vk_buffer*)buf_handle;
    if (!buf || !data || !buf->alloc.mapped) return false;
    if (offset + size > (size_t)buf->size) return false;
    memcpy((u8*)buf->alloc.mapped + offset, data, size);
    return true;
}

void rmj_vk_backend_destroy_buffer(rmj_vk_backend* vk, void* buf_handle) {
    rmj_vk_buffer* buf = (rmj_vk_buffer*)buf_handle;
    if (!vk || !buf) return;
    vkDeviceWaitIdle(vk->device);
    rmj_vk_buffer_destroy(vk, buf);
    rmj_free(RMJ_MEM_VULKAN, buf);
}

bool rmj_vk_backend_execute_cmds(
    rmj_vk_backend* vk,
    rmj_vec4 clear_color,
    rmj_mat4 view,
    rmj_mat4 proj,
    const rmj_vk_draw_item* items,
    u32 item_count,
    rmj_render_mode mode,
    const u8* pt_rgba8_if_fallback
) {
    if (!vk) return false;

    vkWaitForFences(vk->device, 1, &vk->fence_frame, VK_TRUE, UINT64_MAX);
    vkResetFences(vk->device, 1, &vk->fence_frame);

    uint32_t img_idx = 0;
    if (!vk->headless) {
        VkResult ar = vkAcquireNextImageKHR(vk->device, vk->swapchain, UINT64_MAX, vk->sem_avail, VK_NULL_HANDLE, &img_idx);
        if (ar == VK_ERROR_OUT_OF_DATE_KHR) {
            rmj_vk_backend_resize(vk, vk->width, vk->height);
            return true;
        }
    }

    vkResetCommandBuffer(vk->cmd_buf, 0);
    VkCommandBufferBeginInfo cbbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    vkBeginCommandBuffer(vk->cmd_buf, &cbbi);

    bool present_pt = (mode != RMJ_RENDER_RASTER) && (pt_rgba8_if_fallback != NULL);
    if (present_pt) {
        rmj_vk_record_pt_upload(vk, pt_rgba8_if_fallback);
    }

    VkClearValue clears[2];
    clears[0].color = (VkClearColorValue){{clear_color.x, clear_color.y, clear_color.z, clear_color.w}};
    clears[1].depthStencil = (VkClearDepthStencilValue){1.0f, 0};

    VkExtent2D ext = vk->headless ? (VkExtent2D){vk->width, vk->height} : vk->swap_extent;
    VkFramebuffer fb = vk->headless ? vk->offscreen_fb : vk->framebuffers[img_idx];

    VkRenderPassBeginInfo rpbi = {
        .sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO,
        .renderPass = vk->render_pass,
        .framebuffer = fb,
        .renderArea = {{0, 0}, ext},
        .clearValueCount = 2,
        .pClearValues = clears
    };
    vkCmdBeginRenderPass(vk->cmd_buf, &rpbi, VK_SUBPASS_CONTENTS_INLINE);

    VkViewport vp = {0.0f, 0.0f, (f32)ext.width, (f32)ext.height, 0.0f, 1.0f};
    VkRect2D sc = {{0, 0}, ext};
    vkCmdSetViewport(vk->cmd_buf, 0, 1, &vp);
    vkCmdSetScissor(vk->cmd_buf, 0, 1, &sc);

    if (present_pt) {
        vkCmdBindPipeline(vk->cmd_buf, VK_PIPELINE_BIND_POINT_GRAPHICS, vk->fs_pipeline);
        vkCmdBindDescriptorSets(vk->cmd_buf, VK_PIPELINE_BIND_POINT_GRAPHICS, vk->fs_layout,
                                0, 1, &vk->fs_desc_set, 0, NULL);
        vkCmdDraw(vk->cmd_buf, 3, 1, 0, 0);
    } else if (items && item_count > 0) {
        vkCmdBindPipeline(vk->cmd_buf, VK_PIPELINE_BIND_POINT_GRAPHICS, vk->raster_pipeline);
        rmj_mat4 vp_mat = rmj_mat4_mul(proj, view);
        vp_mat.m[1] = -vp_mat.m[1];
        vp_mat.m[5] = -vp_mat.m[5];
        vp_mat.m[9] = -vp_mat.m[9];
        vp_mat.m[13] = -vp_mat.m[13];

        for (u32 i = 0; i < item_count; ++i) {
            const rmj_vk_draw_item* it = &items[i];
            const rmj_vk_buffer* vbo = (const rmj_vk_buffer*)it->vbo_backend_handle;
            const rmj_vk_buffer* ibo = (const rmj_vk_buffer*)it->ibo_backend_handle;
            if (!vbo || !ibo || !vbo->handle || !ibo->handle || it->index_count == 0) continue;

            VkDeviceSize zero_off = 0;
            vkCmdBindVertexBuffers(vk->cmd_buf, 0, 1, &vbo->handle, &zero_off);
            vkCmdBindIndexBuffer(vk->cmd_buf, ibo->handle, 0, VK_INDEX_TYPE_UINT32);

            struct {
                rmj_mat4 mvp;
                rmj_vec4 tint;
            } pc;
            pc.mvp = rmj_mat4_mul(vp_mat, it->model);
            pc.tint = it->eff_tint;
            vkCmdPushConstants(vk->cmd_buf, vk->raster_layout, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(pc), &pc);
            vkCmdDrawIndexed(vk->cmd_buf, it->index_count, 1, it->first_index, it->vertex_offset, 0);
        }
    }

    vkCmdEndRenderPass(vk->cmd_buf);
    vkEndCommandBuffer(vk->cmd_buf);

    VkPipelineStageFlags wait_stage = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    VkSubmitInfo si = {
        .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
        .waitSemaphoreCount = vk->headless ? 0 : 1,
        .pWaitSemaphores = vk->headless ? NULL : &vk->sem_avail,
        .pWaitDstStageMask = vk->headless ? NULL : &wait_stage,
        .commandBufferCount = 1,
        .pCommandBuffers = &vk->cmd_buf,
        .signalSemaphoreCount = vk->headless ? 0 : 1,
        .pSignalSemaphores = vk->headless ? NULL : &vk->sem_render
    };
    if (vkQueueSubmit(vk->graphics_queue, 1, &si, vk->fence_frame) != VK_SUCCESS) {
        return false;
    }

    if (!vk->headless) {
        VkPresentInfoKHR pi = {
            .sType = VK_STRUCTURE_TYPE_PRESENT_INFO_KHR,
            .waitSemaphoreCount = 1,
            .pWaitSemaphores = &vk->sem_render,
            .swapchainCount = 1,
            .pSwapchains = &vk->swapchain,
            .pImageIndices = &img_idx
        };
        vkQueuePresentKHR(vk->graphics_queue, &pi);
    }

    return true;
}
