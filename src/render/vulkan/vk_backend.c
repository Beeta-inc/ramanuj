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
    vk->shadow_res = desc->shadow_res ? desc->shadow_res : RMJ_CSM_DEFAULT_RES;
    vk->pt_shadow_res = RMJ_CLAMP(vk->shadow_res / 2U, 64U, RMJ_PT_SHADOW_DEFAULT_RES);
    vk->headless = !desc->window || rmj_window_is_headless(desc->window);

    if (!rmj_vk_device_init(vk, desc->enable_validation)) {
        rmj_vk_backend_destroy(vk);
        return NULL;
    }

    rmj_vk_allocator_init(vk);
    rmj_vk_swapchain_choose_format(vk);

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

    if (!rmj_vk_pipelines_create(vk) ||
        !rmj_vk_targets_create(vk) ||
        !rmj_vk_pt_resources_create(vk)) {
        rmj_vk_backend_destroy(vk);
        return NULL;
    }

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
    for (u32 i = 0; i < 6U; ++i) {
        rmj_vk_buffer_destroy(vk, &vk->pt_ssbos[i]);
    }
    for (u32 i = 0; i < 2U; ++i) {
        rmj_vk_buffer_destroy(vk, &vk->erode_ssbos[i]);
    }
    rmj_vk_buffer_destroy(vk, &vk->particle_ssbo);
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
    uint32_t img_idx = 0;
    if (!vk->headless) {
        VkResult ar = vkAcquireNextImageKHR(vk->device, vk->swapchain, UINT64_MAX, vk->sem_avail, VK_NULL_HANDLE, &img_idx);
        if (ar == VK_ERROR_OUT_OF_DATE_KHR) {
            rmj_vk_backend_resize(vk, vk->width, vk->height);
            return true;
        }
    }
    vkResetFences(vk->device, 1, &vk->fence_frame);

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
    if (vk->headless) {
        vk->offscreen_color.layout = VK_IMAGE_LAYOUT_GENERAL;
    }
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

typedef struct vk_mat_set_key {
    u32 ids[5];
    VkDescriptorSet set;
} vk_mat_set_key;

bool rmj_vk_backend_execute_frame(rmj_vk_backend* vk, const rmj_backend_frame_params* frame) {
    if (!vk || !frame) return false;

    bool present_pt = (frame->mode != RMJ_RENDER_RASTER) && (frame->pt_rgba8_if_fallback != NULL);

    vkWaitForFences(vk->device, 1, &vk->fence_frame, VK_TRUE, UINT64_MAX);
    if (!present_pt && frame->textures && frame->texture_count > 0) {
        rmj_vk_sync_frame_textures(vk, frame->textures, frame->texture_count);
    }

    uint32_t img_idx = 0;
    if (!vk->headless) {
        VkResult ar = vkAcquireNextImageKHR(vk->device, vk->swapchain, UINT64_MAX, vk->sem_avail, VK_NULL_HANDLE, &img_idx);
        if (ar == VK_ERROR_OUT_OF_DATE_KHR) {
            rmj_vk_backend_resize(vk, vk->width, vk->height);
            return true;
        }
    }
    vkResetFences(vk->device, 1, &vk->fence_frame);

    VkExtent2D ext = vk->headless ? (VkExtent2D){vk->width, vk->height} : vk->swap_extent;
    VkFramebuffer fb = vk->headless ? vk->offscreen_fb : vk->framebuffers[img_idx];

    vk->last_hdr_stats.active_op = frame->tonemap_op;
    vk->last_hdr_stats.exposure = frame->exposure > 0.0f ? frame->exposure : 1.0f;

    /* Prepare Frame UBO, Cluster SSBO, and deduplicated per-draw descriptor sets */
    vk_mat_set_key set_cache[RMJ_VK_PBR_SETS_CAP];
    u32 set_cache_count = 0;
    VkDescriptorSet draw_sets[2048];
    u32 draw_cap = RMJ_MIN(frame->visible_count, 2048U);

    if (!present_pt) {
        rmj_vk_frame_ubo ubo;
        memset(&ubo, 0, sizeof(ubo));
        ubo.view = frame->view;
        ubo.proj = frame->proj;
        ubo.proj.m[1] = -ubo.proj.m[1];
        ubo.proj.m[5] = -ubo.proj.m[5];
        ubo.proj.m[9] = -ubo.proj.m[9];
        ubo.proj.m[13] = -ubo.proj.m[13];
        ubo.cam_pos_near = rmj_v4(
            frame->cam_pos.x, frame->cam_pos.y, frame->cam_pos.z,
            frame->near_z > 0.0f ? frame->near_z : 0.1f
        );
        if (frame->csm) {
            ubo.sun_dir_int = rmj_v4(
                frame->csm->sun_dir.x, frame->csm->sun_dir.y, frame->csm->sun_dir.z,
                frame->csm->sun_intensity
            );
            ubo.sun_col_far = rmj_v4(
                frame->csm->sun_color.x, frame->csm->sun_color.y, frame->csm->sun_color.z,
                frame->far_z > 1.0f ? frame->far_z : 300.0f
            );
            ubo.csm_meta = rmj_v4(
                (f32)(frame->csm->shadow_res ? frame->csm->shadow_res : vk->shadow_res),
                frame->csm->depth_bias,
                (f32)ext.width,
                (f32)ext.height
            );
            ubo.csm_splits = rmj_v4(
                frame->csm->split_depths[0], frame->csm->split_depths[1],
                frame->csm->split_depths[2], frame->csm->split_depths[3]
            );
            for (u32 c = 0; c < RMJ_CSM_MAX_CASCADES; ++c) {
                ubo.csm_vp[c] = frame->csm->light_view_proj[c];
            }
        } else {
            ubo.sun_dir_int = rmj_v4(0.45f, 0.75f, 0.50f, 0.0f);
            ubo.sun_col_far = rmj_v4(1.0f, 1.0f, 1.0f, frame->far_z > 1.0f ? frame->far_z : 300.0f);
            ubo.csm_meta = rmj_v4((f32)vk->shadow_res, 0.002f, (f32)ext.width, (f32)ext.height);
            ubo.csm_splits = rmj_v4(10.0f, 30.0f, 70.0f, 120.0f);
            for (u32 c = 0; c < RMJ_CSM_MAX_CASCADES; ++c) ubo.csm_vp[c] = rmj_mat4_identity();
        }
        if (frame->pt_shadows && frame->pt_shadows->count > 0) {
            u32 fres = frame->pt_shadows->face_res ? frame->pt_shadows->face_res : vk->pt_shadow_res;
            for (u32 s = 0; s < RMJ_PT_SHADOW_MAX_LIGHTS; ++s) {
                ubo.pt_shadow_idx[s] = frame->pt_shadows->light_indices[s];
                ubo.pt_shadow_pos_rad[s] = frame->pt_shadows->pos_rad[s];
            }
            ubo.pt_shadow_meta = rmj_v4(
                (f32)fres, frame->pt_shadows->depth_bias,
                (f32)RMJ_PT_SHADOW_MAX_LIGHTS, (f32)frame->pt_shadows->count
            );
            for (u32 k = 0; k < RMJ_PT_SHADOW_MAX_LIGHTS * RMJ_PT_SHADOW_FACES; ++k) {
                ubo.pt_shadow_vp[k] = frame->pt_shadows->light_view_proj[k];
            }
        } else {
            for (u32 s = 0; s < RMJ_PT_SHADOW_MAX_LIGHTS; ++s) {
                ubo.pt_shadow_idx[s] = -1;
                ubo.pt_shadow_pos_rad[s] = rmj_v4(0.0f, 0.0f, 0.0f, 1.0f);
            }
            ubo.pt_shadow_meta = rmj_v4((f32)vk->pt_shadow_res, 0.00025f, (f32)RMJ_PT_SHADOW_MAX_LIGHTS, 0.0f);
            for (u32 k = 0; k < RMJ_PT_SHADOW_MAX_LIGHTS * RMJ_PT_SHADOW_FACES; ++k) {
                ubo.pt_shadow_vp[k] = rmj_mat4_identity();
            }
        }
        u32 copy_bones = (frame->skin_matrices && frame->skin_matrix_count > 0)
            ? RMJ_MIN(frame->skin_matrix_count, RMJ_MAX_SKIN_BONES) : 0U;
        for (u32 b = 0; b < copy_bones; ++b) {
            ubo.skin_bones[b] = frame->skin_matrices[b];
        }
        for (u32 b = copy_bones; b < RMJ_MAX_SKIN_BONES; ++b) {
            ubo.skin_bones[b] = rmj_mat4_identity();
        }
        if (vk->frame_ubo.alloc.mapped) {
            memcpy(vk->frame_ubo.alloc.mapped, &ubo, sizeof(ubo));
        }

        if (vk->cluster_ssbo.alloc.mapped) {
            if (frame->clusters) {
                memcpy(vk->cluster_ssbo.alloc.mapped, frame->clusters, sizeof(*frame->clusters));
            } else {
                rmj_cluster_ssbo_data empty_cl;
                memset(&empty_cl, 0, sizeof(empty_cl));
                empty_cl.cluster_x = RMJ_CLUSTER_X;
                empty_cl.cluster_y = RMJ_CLUSTER_Y;
                empty_cl.cluster_z = RMJ_CLUSTER_Z;
                empty_cl.near_z = 0.1f;
                empty_cl.far_z = 300.0f;
                memcpy(vk->cluster_ssbo.alloc.mapped, &empty_cl, sizeof(empty_cl));
            }
        }

        if (!frame->use_legacy_raster_override && frame->visible_items) {
            for (u32 i = 0; i < draw_cap; ++i) {
                const rmj_vk_draw_item* it = &frame->visible_items[i];
                u32 k[5] = {it->tex_albedo_id, it->tex_normal_id, it->tex_mr_id, it->tex_ao_id, it->tex_emissive_id};
                VkDescriptorSet found = VK_NULL_HANDLE;
                for (u32 s = 0; s < set_cache_count; ++s) {
                    if (memcmp(set_cache[s].ids, k, sizeof(k)) == 0) {
                        found = set_cache[s].set;
                        break;
                    }
                }
                if (!found) {
                    if (set_cache_count < RMJ_VK_PBR_SETS_CAP) {
                        u32 slot = set_cache_count++;
                        found = rmj_vk_bind_pbr_material_set(vk, slot, k[0], k[1], k[2], k[3], k[4]);
                        memcpy(set_cache[slot].ids, k, sizeof(k));
                        set_cache[slot].set = found;
                    } else {
                        /* Fallback to default white/normal set 0 instead of mutating an in-use slot mid-frame */
                        found = set_cache[0].set;
                    }
                }
                draw_sets[i] = found;
            }
        }
        if (!frame->use_legacy_raster_override && set_cache_count == 0 && frame->shadow_count > 0) {
            rmj_vk_bind_pbr_material_set(vk, 0, 0, 0, 0, 0, 0);
        }
    }

    vkResetCommandBuffer(vk->cmd_buf, 0);
    VkCommandBufferBeginInfo cbbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    vkBeginCommandBuffer(vk->cmd_buf, &cbbi);

    if (present_pt) {
        rmj_vk_record_pt_upload(vk, frame->pt_rgba8_if_fallback);
        VkClearValue clears[2];
        clears[0].color = (VkClearColorValue){{frame->clear_color.x, frame->clear_color.y, frame->clear_color.z, frame->clear_color.w}};
        clears[1].depthStencil = (VkClearDepthStencilValue){1.0f, 0};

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
        vkCmdBindPipeline(vk->cmd_buf, VK_PIPELINE_BIND_POINT_GRAPHICS, vk->fs_pipeline);
        vkCmdBindDescriptorSets(vk->cmd_buf, VK_PIPELINE_BIND_POINT_GRAPHICS, vk->fs_layout,
                                0, 1, &vk->fs_desc_set, 0, NULL);
        vkCmdDraw(vk->cmd_buf, 3, 1, 0, 0);
        vkCmdEndRenderPass(vk->cmd_buf);
    } else {
        /* Pass 1A: CSM 2x2 Shadow Atlas Depth Pass */
        u32 sres = vk->shadow_res ? vk->shadow_res : RMJ_CSM_DEFAULT_RES;
        VkClearValue sh_clear;
        sh_clear.depthStencil = (VkClearDepthStencilValue){1.0f, 0};
        VkRenderPassBeginInfo srpbi = {
            .sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO,
            .renderPass = vk->shadow_render_pass,
            .framebuffer = vk->shadow_fb,
            .renderArea = {{0, 0}, {sres * 2U, sres * 2U}},
            .clearValueCount = 1,
            .pClearValues = &sh_clear
        };
        vkCmdBeginRenderPass(vk->cmd_buf, &srpbi, VK_SUBPASS_CONTENTS_INLINE);
        if (!frame->use_legacy_raster_override && frame->csm && frame->shadow_items && frame->shadow_count > 0) {
            vkCmdBindPipeline(vk->cmd_buf, VK_PIPELINE_BIND_POINT_GRAPHICS, vk->shadow_pipeline);
            vkCmdBindDescriptorSets(vk->cmd_buf, VK_PIPELINE_BIND_POINT_GRAPHICS, vk->pbr_layout,
                                    0, 1, &vk->pbr_sets[0], 0, NULL);
            for (u32 c = 0; c < RMJ_CSM_MAX_CASCADES; ++c) {
                i32 qx = (i32)((c & 1U) * sres);
                i32 qy = (i32)((c >> 1U) * sres);
                VkViewport svp = {(f32)qx, (f32)qy, (f32)sres, (f32)sres, 0.0f, 1.0f};
                VkRect2D ssc = {{qx, qy}, {sres, sres}};
                vkCmdSetViewport(vk->cmd_buf, 0, 1, &svp);
                vkCmdSetScissor(vk->cmd_buf, 0, 1, &ssc);

                for (u32 i = 0; i < frame->shadow_count; ++i) {
                    const rmj_vk_draw_item* it = &frame->shadow_items[i];
                    const rmj_vk_buffer* vbo = (const rmj_vk_buffer*)it->vbo_backend_handle;
                    const rmj_vk_buffer* ibo = (const rmj_vk_buffer*)it->ibo_backend_handle;
                    if (!vbo || !ibo || !vbo->handle || !ibo->handle || it->index_count == 0) continue;

                    VkDeviceSize zero_off = 0;
                    vkCmdBindVertexBuffers(vk->cmd_buf, 0, 1, &vbo->handle, &zero_off);
                    vkCmdBindIndexBuffer(vk->cmd_buf, ibo->handle, 0, VK_INDEX_TYPE_UINT32);
                    rmj_vk_pbr_pc spc;
                    memset(&spc, 0, sizeof(spc));
                    spc.model = rmj_mat4_mul(frame->csm->light_view_proj[c], it->model);
                    spc.skin_offset = it->skin_offset;
                    spc.skin_count = it->skin_count;
                    vkCmdPushConstants(vk->cmd_buf, vk->pbr_layout,
                                       VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                       0, sizeof(spc), &spc);
                    vkCmdDrawIndexed(vk->cmd_buf, it->index_count, 1, it->first_index, it->vertex_offset, 0);
                }
            }
        }
        vkCmdEndRenderPass(vk->cmd_buf);

        /* Pass 1B: Point-Light 6x4 Omnidirectional Shadow Atlas Depth Pass */
        u32 pt_res = vk->pt_shadow_res ? vk->pt_shadow_res : RMJ_PT_SHADOW_DEFAULT_RES;
        VkClearValue pt_clear;
        pt_clear.depthStencil = (VkClearDepthStencilValue){1.0f, 0};
        VkRenderPassBeginInfo prpbi = {
            .sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO,
            .renderPass = vk->shadow_render_pass,
            .framebuffer = vk->pt_shadow_fb,
            .renderArea = {{0, 0}, {pt_res * RMJ_PT_SHADOW_FACES, pt_res * RMJ_PT_SHADOW_MAX_LIGHTS}},
            .clearValueCount = 1,
            .pClearValues = &pt_clear
        };
        vkCmdBeginRenderPass(vk->cmd_buf, &prpbi, VK_SUBPASS_CONTENTS_INLINE);
        if (!frame->use_legacy_raster_override && frame->pt_shadows && frame->pt_shadows->count > 0 &&
            frame->shadow_items && frame->shadow_count > 0) {
            vkCmdBindPipeline(vk->cmd_buf, VK_PIPELINE_BIND_POINT_GRAPHICS, vk->shadow_pipeline);
            vkCmdBindDescriptorSets(vk->cmd_buf, VK_PIPELINE_BIND_POINT_GRAPHICS, vk->pbr_layout,
                                    0, 1, &vk->pbr_sets[0], 0, NULL);
            u32 pcnt = RMJ_MIN(frame->pt_shadows->count, RMJ_PT_SHADOW_MAX_LIGHTS);
            for (u32 s = 0; s < pcnt; ++s) {
                for (u32 f = 0; f < RMJ_PT_SHADOW_FACES; ++f) {
                    i32 qx = (i32)(f * pt_res);
                    i32 qy = (i32)(s * pt_res);
                    VkViewport pvp = {(f32)qx, (f32)qy, (f32)pt_res, (f32)pt_res, 0.0f, 1.0f};
                    VkRect2D psc = {{qx, qy}, {pt_res, pt_res}};
                    vkCmdSetViewport(vk->cmd_buf, 0, 1, &pvp);
                    vkCmdSetScissor(vk->cmd_buf, 0, 1, &psc);

                    rmj_mat4 face_vp = frame->pt_shadows->light_view_proj[s * RMJ_PT_SHADOW_FACES + f];
                    for (u32 i = 0; i < frame->shadow_count; ++i) {
                        const rmj_vk_draw_item* it = &frame->shadow_items[i];
                        const rmj_vk_buffer* vbo = (const rmj_vk_buffer*)it->vbo_backend_handle;
                        const rmj_vk_buffer* ibo = (const rmj_vk_buffer*)it->ibo_backend_handle;
                        if (!vbo || !ibo || !vbo->handle || !ibo->handle || it->index_count == 0) continue;

                        VkDeviceSize zero_off = 0;
                        vkCmdBindVertexBuffers(vk->cmd_buf, 0, 1, &vbo->handle, &zero_off);
                        vkCmdBindIndexBuffer(vk->cmd_buf, ibo->handle, 0, VK_INDEX_TYPE_UINT32);
                        rmj_vk_pbr_pc spc;
                        memset(&spc, 0, sizeof(spc));
                        spc.model = rmj_mat4_mul(face_vp, it->model);
                        spc.skin_offset = it->skin_offset;
                        spc.skin_count = it->skin_count;
                        vkCmdPushConstants(vk->cmd_buf, vk->pbr_layout,
                                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                           0, sizeof(spc), &spc);
                        vkCmdDrawIndexed(vk->cmd_buf, it->index_count, 1, it->first_index, it->vertex_offset, 0);
                    }
                }
            }
        }
        vkCmdEndRenderPass(vk->cmd_buf);

        /* Pass 2: HDR RGBA16F Geometry + Clustered Forward PBR Pass */
        VkClearValue hdr_clears[2];
        hdr_clears[0].color = (VkClearColorValue){{frame->clear_color.x, frame->clear_color.y, frame->clear_color.z, frame->clear_color.w}};
        hdr_clears[1].depthStencil = (VkClearDepthStencilValue){1.0f, 0};
        VkRenderPassBeginInfo hrpbi = {
            .sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO,
            .renderPass = vk->hdr_render_pass,
            .framebuffer = vk->hdr_fb,
            .renderArea = {{0, 0}, {vk->width, vk->height}},
            .clearValueCount = 2,
            .pClearValues = hdr_clears
        };
        vkCmdBeginRenderPass(vk->cmd_buf, &hrpbi, VK_SUBPASS_CONTENTS_INLINE);
        VkViewport hvp = {0.0f, 0.0f, (f32)vk->width, (f32)vk->height, 0.0f, 1.0f};
        VkRect2D hsc = {{0, 0}, {vk->width, vk->height}};
        vkCmdSetViewport(vk->cmd_buf, 0, 1, &hvp);
        vkCmdSetScissor(vk->cmd_buf, 0, 1, &hsc);

        if (frame->visible_items && frame->visible_count > 0) {
            if (frame->use_legacy_raster_override) {
                vkCmdBindPipeline(vk->cmd_buf, VK_PIPELINE_BIND_POINT_GRAPHICS, vk->hdr_legacy_pipeline);
                rmj_mat4 vp_mat = rmj_mat4_mul(frame->proj, frame->view);
                vp_mat.m[1] = -vp_mat.m[1];
                vp_mat.m[5] = -vp_mat.m[5];
                vp_mat.m[9] = -vp_mat.m[9];
                vp_mat.m[13] = -vp_mat.m[13];
                for (u32 i = 0; i < frame->visible_count; ++i) {
                    const rmj_vk_draw_item* it = &frame->visible_items[i];
                    const rmj_vk_buffer* vbo = (const rmj_vk_buffer*)it->vbo_backend_handle;
                    const rmj_vk_buffer* ibo = (const rmj_vk_buffer*)it->ibo_backend_handle;
                    if (!vbo || !ibo || !vbo->handle || !ibo->handle || it->index_count == 0) continue;
                    VkDeviceSize zero_off = 0;
                    vkCmdBindVertexBuffers(vk->cmd_buf, 0, 1, &vbo->handle, &zero_off);
                    vkCmdBindIndexBuffer(vk->cmd_buf, ibo->handle, 0, VK_INDEX_TYPE_UINT32);
                    struct { rmj_mat4 mvp; rmj_vec4 tint; } pc;
                    pc.mvp = rmj_mat4_mul(vp_mat, it->model);
                    pc.tint = it->eff_tint;
                    vkCmdPushConstants(vk->cmd_buf, vk->raster_layout, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(pc), &pc);
                    vkCmdDrawIndexed(vk->cmd_buf, it->index_count, 1, it->first_index, it->vertex_offset, 0);
                }
            } else {
                vkCmdBindPipeline(vk->cmd_buf, VK_PIPELINE_BIND_POINT_GRAPHICS, vk->pbr_pipeline);
                VkDescriptorSet prev_set = VK_NULL_HANDLE;
                for (u32 i = 0; i < frame->visible_count; ++i) {
                    const rmj_vk_draw_item* it = &frame->visible_items[i];
                    const rmj_vk_buffer* vbo = (const rmj_vk_buffer*)it->vbo_backend_handle;
                    const rmj_vk_buffer* ibo = (const rmj_vk_buffer*)it->ibo_backend_handle;
                    if (!vbo || !ibo || !vbo->handle || !ibo->handle || it->index_count == 0) continue;

                    VkDescriptorSet ds = draw_sets[i < draw_cap ? i : 0];
                    if (ds != prev_set) {
                        vkCmdBindDescriptorSets(vk->cmd_buf, VK_PIPELINE_BIND_POINT_GRAPHICS, vk->pbr_layout,
                                                0, 1, &ds, 0, NULL);
                        prev_set = ds;
                    }

                    VkDeviceSize zero_off = 0;
                    vkCmdBindVertexBuffers(vk->cmd_buf, 0, 1, &vbo->handle, &zero_off);
                    vkCmdBindIndexBuffer(vk->cmd_buf, ibo->handle, 0, VK_INDEX_TYPE_UINT32);

                    rmj_vk_pbr_pc pc;
                    memset(&pc, 0, sizeof(pc));
                    pc.model = it->model;
                    pc.albedo_rough = rmj_v4(
                        it->eff_tint.x, it->eff_tint.y, it->eff_tint.z,
                        RMJ_CLAMP(it->roughness, 0.0f, 1.0f)
                    );
                    pc.emit_metal = rmj_v4(it->emission.x, it->emission.y, it->emission.z, it->metallic);
                    pc.ao = it->ao > 0.0f ? it->ao : 1.0f;
                    pc.has_normal_map = (it->tex_normal_id != 0) ? 1U : 0U;
                    pc.uv_scale_x = it->uv_scale.x > 0.0f ? it->uv_scale.x : 1.0f;
                    pc.uv_scale_y = it->uv_scale.y > 0.0f ? it->uv_scale.y : 1.0f;
                    pc.skin_offset = it->skin_offset;
                    pc.skin_count = it->skin_count;
                    pc.geo_debug_mode = (u32)frame->geo_debug_mode;
                    vkCmdPushConstants(vk->cmd_buf, vk->pbr_layout,
                                       VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                       0, sizeof(pc), &pc);
                    vkCmdDrawIndexed(vk->cmd_buf, it->index_count, 1, it->first_index, it->vertex_offset, 0);
                }
            }
        }
        vkCmdEndRenderPass(vk->cmd_buf);
        vk->hdr_color.layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;

        /* Pass 3: ACES / Reinhard HDR -> LDR Tonemap Pass */
        VkClearValue ldr_clears[2];
        ldr_clears[0].color = (VkClearColorValue){{0.0f, 0.0f, 0.0f, 1.0f}};
        ldr_clears[1].depthStencil = (VkClearDepthStencilValue){1.0f, 0};
        VkRenderPassBeginInfo trpbi = {
            .sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO,
            .renderPass = vk->render_pass,
            .framebuffer = fb,
            .renderArea = {{0, 0}, ext},
            .clearValueCount = 2,
            .pClearValues = ldr_clears
        };
        vkCmdBeginRenderPass(vk->cmd_buf, &trpbi, VK_SUBPASS_CONTENTS_INLINE);
        VkViewport tvp = {0.0f, 0.0f, (f32)ext.width, (f32)ext.height, 0.0f, 1.0f};
        VkRect2D tsc = {{0, 0}, ext};
        vkCmdSetViewport(vk->cmd_buf, 0, 1, &tvp);
        vkCmdSetScissor(vk->cmd_buf, 0, 1, &tsc);
        vkCmdBindPipeline(vk->cmd_buf, VK_PIPELINE_BIND_POINT_GRAPHICS, vk->tonemap_pipeline);
        vkCmdBindDescriptorSets(vk->cmd_buf, VK_PIPELINE_BIND_POINT_GRAPHICS, vk->tonemap_layout,
                                0, 1, &vk->tonemap_desc_set, 0, NULL);
        rmj_vk_tonemap_pc tpc;
        rmj_pack_tonemap_sky_params(frame, tpc.p);
        vkCmdPushConstants(vk->cmd_buf, vk->tonemap_layout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(tpc), &tpc);
        vkCmdDraw(vk->cmd_buf, 3, 1, 0, 0);
        vkCmdEndRenderPass(vk->cmd_buf);
    }
    if (vk->headless) {
        vk->offscreen_color.layout = VK_IMAGE_LAYOUT_GENERAL;
    }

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
    rmj_backend_frame_params fp;
    memset(&fp, 0, sizeof(fp));
    fp.clear_color = clear_color;
    fp.view = view;
    fp.proj = proj;
    fp.visible_items = items;
    fp.visible_count = item_count;
    fp.shadow_items = items;
    fp.shadow_count = item_count;
    fp.tonemap_op = RMJ_TONEMAP_ACES_FILMIC;
    fp.exposure = 1.0f;
    fp.mode = mode;
    fp.pt_rgba8_if_fallback = pt_rgba8_if_fallback;
    return rmj_vk_backend_execute_frame(vk, &fp);
}

bool rmj_vk_particles_dispatch(
    rmj_vk_backend* vk,
    rmj_gpu_particle* io_particles,
    u32 count,
    const rmj_gpu_particle_params* params
) {
    if (!vk || !io_particles || !params || count == 0 || !vk->particle_pipeline || !vk->particle_desc_set) {
        return false;
    }
    vkWaitForFences(vk->device, 1, &vk->fence_frame, VK_TRUE, UINT64_MAX);

    VkDeviceSize req_bytes = (VkDeviceSize)count * sizeof(rmj_gpu_particle);
    if (count > vk->particle_capacity || !vk->particle_ssbo.handle) {
        rmj_vk_buffer_destroy(vk, &vk->particle_ssbo);
        u32 cap = RMJ_MAX(count, 1024U);
        VkDeviceSize alloc_bytes = (VkDeviceSize)cap * sizeof(rmj_gpu_particle);
        VkMemoryPropertyFlags host_vis =
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
        if (!rmj_vk_buffer_create(vk, alloc_bytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, host_vis, false, &vk->particle_ssbo)) {
            vk->particle_capacity = 0;
            return false;
        }
        vk->particle_capacity = cap;

        VkDescriptorBufferInfo dbi = {
            .buffer = vk->particle_ssbo.handle,
            .offset = 0,
            .range = alloc_bytes
        };
        VkWriteDescriptorSet wds = {
            .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
            .dstSet = vk->particle_desc_set,
            .dstBinding = 0,
            .descriptorCount = 1,
            .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
            .pBufferInfo = &dbi
        };
        vkUpdateDescriptorSets(vk->device, 1, &wds, 0, NULL);
    }

    if (!vk->particle_ssbo.alloc.mapped) return false;
    memcpy(vk->particle_ssbo.alloc.mapped, io_particles, (size_t)req_bytes);

    rmj_gpu_particle_params pc = *params;
    pc.count_f = (f32)count;

    vkResetCommandBuffer(vk->cmd_buf, 0);
    VkCommandBufferBeginInfo cbbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    vkBeginCommandBuffer(vk->cmd_buf, &cbbi);

    vkCmdBindPipeline(vk->cmd_buf, VK_PIPELINE_BIND_POINT_COMPUTE, vk->particle_pipeline);
    vkCmdBindDescriptorSets(vk->cmd_buf, VK_PIPELINE_BIND_POINT_COMPUTE, vk->particle_layout,
                            0, 1, &vk->particle_desc_set, 0, NULL);
    vkCmdPushConstants(vk->cmd_buf, vk->particle_layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(pc), &pc);
    vkCmdDispatch(vk->cmd_buf, (count + 63U) / 64U, 1, 1);

    VkBufferMemoryBarrier bar = {
        .sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER,
        .srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT,
        .dstAccessMask = VK_ACCESS_HOST_READ_BIT,
        .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .buffer = vk->particle_ssbo.handle,
        .offset = 0,
        .size = req_bytes
    };
    vkCmdPipelineBarrier(vk->cmd_buf, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                         VK_PIPELINE_STAGE_HOST_BIT, 0, 0, NULL, 1, &bar, 0, NULL);
    vkEndCommandBuffer(vk->cmd_buf);

    VkSubmitInfo si = {
        .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
        .commandBufferCount = 1,
        .pCommandBuffers = &vk->cmd_buf
    };
    if (vkQueueSubmit(vk->graphics_queue, 1, &si, VK_NULL_HANDLE) != VK_SUCCESS) return false;
    vkQueueWaitIdle(vk->graphics_queue);

    memcpy(io_particles, vk->particle_ssbo.alloc.mapped, (size_t)req_bytes);
    return true;
}

void rmj_vk_backend_invalidate_as(rmj_vk_backend* vk) {
    if (vk) vk->as_built = false;
}

_Static_assert(sizeof(rmj_bvh_node) == 32, "rmj_bvh_node must be 32 bytes for GPU std430");
_Static_assert(sizeof(rmj_rt_triangle) == 100, "rmj_rt_triangle must be 100 bytes for GPU std430");

static bool ensure_vk_pt_ssbo(
    rmj_vk_backend* vk,
    u32 binding,
    VkDeviceSize req_bytes,
    VkMemoryPropertyFlags mem_props,
    bool* out_grown
) {
    VkDeviceSize need = req_bytes > 64 ? req_bytes : 64;
    if (need <= vk->pt_ssbo_caps[binding] && vk->pt_ssbos[binding].handle) {
        return true;
    }
    rmj_vk_buffer_destroy(vk, &vk->pt_ssbos[binding]);
    VkDeviceSize alloc_bytes = need;
    if (alloc_bytes < 4096) alloc_bytes = 4096;
    if (!rmj_vk_buffer_create(vk, alloc_bytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
                              mem_props, false, &vk->pt_ssbos[binding])) {
        vk->pt_ssbo_caps[binding] = 0;
        return false;
    }
    vk->pt_ssbo_caps[binding] = alloc_bytes;
    VkDescriptorBufferInfo dbi = {
        .buffer = vk->pt_ssbos[binding].handle,
        .offset = 0,
        .range = alloc_bytes
    };
    VkWriteDescriptorSet wds = {
        .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
        .dstSet = vk->pt_comp_desc_set,
        .dstBinding = binding,
        .descriptorCount = 1,
        .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
        .pBufferInfo = &dbi
    };
    vkUpdateDescriptorSets(vk->device, 1, &wds, 0, NULL);
    if (out_grown) *out_grown = true;
    return true;
}

bool rmj_vk_pathtrace_dispatch(
    rmj_vk_backend* vk,
    const rmj_gpu_pt_dispatch_desc* desc,
    u8* out_rgba8
) {
    if (!vk || !desc || !out_rgba8 || !vk->caps.supports_compute ||
        !vk->pt_comp_pipeline || !vk->pt_comp_desc_set ||
        desc->width == 0U || desc->height == 0U) {
        return false;
    }

    vkWaitForFences(vk->device, 1, &vk->fence_frame, VK_TRUE, UINT64_MAX);

    const VkMemoryPropertyFlags host_vis =
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    const rmj_bvh* bvh = desc->bvh;
    const u32 node_cnt = bvh ? bvh->node_count : 0U;
    const u32 tri_cnt = bvh ? bvh->tri_count : 0U;

    const VkDeviceSize b_nodes = (VkDeviceSize)node_cnt * sizeof(rmj_bvh_node);
    const VkDeviceSize b_idx   = (VkDeviceSize)tri_cnt * sizeof(u32);
    const VkDeviceSize b_tris  = (VkDeviceSize)tri_cnt * sizeof(rmj_rt_triangle);
    const VkDeviceSize b_ml    = (VkDeviceSize)(desc->material_count * 3U + desc->light_count * 2U) * sizeof(rmj_vec4);
    const size_t px_cnt        = (size_t)desc->width * (size_t)desc->height;
    const VkDeviceSize b_acc   = (VkDeviceSize)(px_cnt * sizeof(rmj_vec4));
    const VkDeviceSize b_out   = (VkDeviceSize)(px_cnt * 4U);

    bool bvh_grown = false;
    if (!ensure_vk_pt_ssbo(vk, 0U, b_nodes, host_vis, &bvh_grown)) return false;
    if (!ensure_vk_pt_ssbo(vk, 1U, b_idx, host_vis, &bvh_grown)) return false;
    if (!ensure_vk_pt_ssbo(vk, 2U, b_tris, host_vis, &bvh_grown)) return false;
    if (!ensure_vk_pt_ssbo(vk, 3U, b_ml, host_vis, NULL)) return false;
    if (!ensure_vk_pt_ssbo(vk, 4U, b_acc, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, NULL)) return false;
    if (!ensure_vk_pt_ssbo(vk, 5U, b_out, host_vis, NULL)) return false;

    if (desc->bvh_dirty || bvh_grown) {
        if (bvh && node_cnt > 0U && bvh->nodes && vk->pt_ssbos[0].alloc.mapped) {
            memcpy(vk->pt_ssbos[0].alloc.mapped, bvh->nodes, (size_t)b_nodes);
        }
        if (bvh && tri_cnt > 0U && bvh->tri_indices && vk->pt_ssbos[1].alloc.mapped) {
            memcpy(vk->pt_ssbos[1].alloc.mapped, bvh->tri_indices, (size_t)b_idx);
        }
        if (bvh && tri_cnt > 0U && bvh->tris && vk->pt_ssbos[2].alloc.mapped) {
            memcpy(vk->pt_ssbos[2].alloc.mapped, bvh->tris, (size_t)b_tris);
        }
    }
    if (b_ml > 0U && vk->pt_ssbos[3].alloc.mapped) {
        rmj_pack_pt_ml_data(desc, (rmj_vec4*)vk->pt_ssbos[3].alloc.mapped);
    }

    rmj_vec4 pc[8];
    rmj_pack_pt_push_constants(desc, pc);

    vkResetCommandBuffer(vk->cmd_buf, 0);
    VkCommandBufferBeginInfo cbbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    vkBeginCommandBuffer(vk->cmd_buf, &cbbi);

    vkCmdBindPipeline(vk->cmd_buf, VK_PIPELINE_BIND_POINT_COMPUTE, vk->pt_comp_pipeline);
    vkCmdBindDescriptorSets(vk->cmd_buf, VK_PIPELINE_BIND_POINT_COMPUTE, vk->pt_comp_layout,
                            0, 1, &vk->pt_comp_desc_set, 0, NULL);
    vkCmdPushConstants(vk->cmd_buf, vk->pt_comp_layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(pc), pc);
    vkCmdDispatch(vk->cmd_buf, (desc->width + 7U) / 8U, (desc->height + 7U) / 8U, 1U);

    VkBufferMemoryBarrier bar = {
        .sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER,
        .srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT,
        .dstAccessMask = VK_ACCESS_HOST_READ_BIT,
        .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .buffer = vk->pt_ssbos[5].handle,
        .offset = 0,
        .size = b_out
    };
    vkCmdPipelineBarrier(vk->cmd_buf, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                         VK_PIPELINE_STAGE_HOST_BIT, 0, 0, NULL, 1, &bar, 0, NULL);
    vkEndCommandBuffer(vk->cmd_buf);

    VkSubmitInfo si = {
        .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
        .commandBufferCount = 1,
        .pCommandBuffers = &vk->cmd_buf
    };
    if (vkQueueSubmit(vk->graphics_queue, 1, &si, VK_NULL_HANDLE) != VK_SUCCESS) return false;
    vkQueueWaitIdle(vk->graphics_queue);

    if (!vk->pt_ssbos[5].alloc.mapped) return false;
    memcpy(out_rgba8, vk->pt_ssbos[5].alloc.mapped, (size_t)b_out);
    return true;
}

static bool ensure_vk_erode_ssbos(rmj_vk_backend* vk, VkDeviceSize req_bytes) {
    VkDeviceSize need = req_bytes > 64 ? req_bytes : 64;
    if (need <= vk->erode_ssbo_caps[0] && vk->erode_ssbos[0].handle &&
        need <= vk->erode_ssbo_caps[1] && vk->erode_ssbos[1].handle) {
        return true;
    }
    VkDeviceSize alloc_bytes = need < 4096 ? 4096 : need;
    const VkMemoryPropertyFlags host_vis =
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    for (u32 i = 0; i < 2U; ++i) {
        rmj_vk_buffer_destroy(vk, &vk->erode_ssbos[i]);
        if (!rmj_vk_buffer_create(vk, alloc_bytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
                                  host_vis, false, &vk->erode_ssbos[i])) {
            vk->erode_ssbo_caps[i] = 0;
            return false;
        }
        vk->erode_ssbo_caps[i] = alloc_bytes;
    }
    /* Set 0: binding0=buf0(src), binding1=buf1(dst)
     * Set 1: binding0=buf1(src), binding1=buf0(dst) */
    VkDescriptorBufferInfo dbi[4] = {
        {.buffer = vk->erode_ssbos[0].handle, .offset = 0, .range = alloc_bytes},
        {.buffer = vk->erode_ssbos[1].handle, .offset = 0, .range = alloc_bytes},
        {.buffer = vk->erode_ssbos[1].handle, .offset = 0, .range = alloc_bytes},
        {.buffer = vk->erode_ssbos[0].handle, .offset = 0, .range = alloc_bytes}
    };
    VkWriteDescriptorSet wds[4] = {
        {.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, .dstSet = vk->erode_desc_sets[0], .dstBinding = 0, .descriptorCount = 1, .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, .pBufferInfo = &dbi[0]},
        {.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, .dstSet = vk->erode_desc_sets[0], .dstBinding = 1, .descriptorCount = 1, .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, .pBufferInfo = &dbi[1]},
        {.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, .dstSet = vk->erode_desc_sets[1], .dstBinding = 0, .descriptorCount = 1, .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, .pBufferInfo = &dbi[2]},
        {.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, .dstSet = vk->erode_desc_sets[1], .dstBinding = 1, .descriptorCount = 1, .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, .pBufferInfo = &dbi[3]}
    };
    vkUpdateDescriptorSets(vk->device, 4, wds, 0, NULL);
    return true;
}

bool rmj_vk_terrain_erode_dispatch(
    rmj_vk_backend* vk,
    f32* io_heights,
    const rmj_gpu_terrain_erode_desc* desc
) {
    if (!vk || !io_heights || !desc || !vk->caps.supports_compute ||
        !vk->erode_pipeline || !vk->erode_desc_sets[0] || !vk->erode_desc_sets[1] ||
        desc->grid_x == 0U || desc->grid_z == 0U) {
        return false;
    }
    const u32 iters = desc->iterations ? desc->iterations : 1U;
    const size_t count = (size_t)desc->grid_x * (size_t)desc->grid_z;
    const VkDeviceSize bytes = (VkDeviceSize)(count * sizeof(f32));

    vkWaitForFences(vk->device, 1, &vk->fence_frame, VK_TRUE, UINT64_MAX);
    if (!ensure_vk_erode_ssbos(vk, bytes)) return false;
    if (!vk->erode_ssbos[0].alloc.mapped || !vk->erode_ssbos[1].alloc.mapped) return false;

    memcpy(vk->erode_ssbos[0].alloc.mapped, io_heights, (size_t)bytes);

    rmj_vec4 ep[2];
    rmj_pack_terrain_erode_pc(desc, ep);

    vkResetCommandBuffer(vk->cmd_buf, 0);
    VkCommandBufferBeginInfo cbbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    vkBeginCommandBuffer(vk->cmd_buf, &cbbi);
    vkCmdBindPipeline(vk->cmd_buf, VK_PIPELINE_BIND_POINT_COMPUTE, vk->erode_pipeline);
    vkCmdPushConstants(vk->cmd_buf, vk->erode_layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(ep), ep);

    const u32 wg_x = (desc->grid_x + 15U) / 16U;
    const u32 wg_z = (desc->grid_z + 15U) / 16U;
    for (u32 it = 0; it < iters; ++it) {
        const u32 set_idx = it & 1U;
        vkCmdBindDescriptorSets(vk->cmd_buf, VK_PIPELINE_BIND_POINT_COMPUTE, vk->erode_layout,
                                0, 1, &vk->erode_desc_sets[set_idx], 0, NULL);
        vkCmdDispatch(vk->cmd_buf, wg_x, wg_z, 1U);

        VkMemoryBarrier mb = {
            .sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER,
            .srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT,
            .dstAccessMask = (it + 1U < iters) ? VK_ACCESS_SHADER_READ_BIT : VK_ACCESS_HOST_READ_BIT
        };
        vkCmdPipelineBarrier(
            vk->cmd_buf,
            VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
            (it + 1U < iters) ? VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT : VK_PIPELINE_STAGE_HOST_BIT,
            0, 1, &mb, 0, NULL, 0, NULL
        );
    }
    vkEndCommandBuffer(vk->cmd_buf);

    VkSubmitInfo si = {
        .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
        .commandBufferCount = 1,
        .pCommandBuffers = &vk->cmd_buf
    };
    if (vkQueueSubmit(vk->graphics_queue, 1, &si, VK_NULL_HANDLE) != VK_SUCCESS) return false;
    vkQueueWaitIdle(vk->graphics_queue);

    const u32 final_buf = iters & 1U;
    memcpy(io_heights, vk->erode_ssbos[final_buf].alloc.mapped, (size_t)bytes);
    return true;
}
