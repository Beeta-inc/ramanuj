#include "vk_internal.h"
#include "ramanuj/core/alloc.h"
#include <string.h>

void rmj_vk_rt_destroy_as(rmj_vk_backend* vk) {
    if (!vk) return;
    if (vk->rt_enabled && vk->pfn_DestroyAccelerationStructureKHR) {
        if (vk->tlas) {
            vk->pfn_DestroyAccelerationStructureKHR(vk->device, vk->tlas, NULL);
            vk->tlas = VK_NULL_HANDLE;
        }
        if (vk->blas_list) {
            for (u32 i = 0; i < vk->blas_count; ++i) {
                if (vk->blas_list[i].handle) {
                    vk->pfn_DestroyAccelerationStructureKHR(vk->device, vk->blas_list[i].handle, NULL);
                }
                rmj_vk_buffer_destroy(vk, &vk->blas_list[i].buffer);
            }
        }
    }
    rmj_free(RMJ_MEM_VULKAN, vk->blas_list);
    vk->blas_list = NULL;
    vk->blas_count = 0;
    rmj_vk_buffer_destroy(vk, &vk->tlas_buf);
    vk->as_built = false;
}

static VkDeviceAddress buffer_device_addr(rmj_vk_backend* vk, VkBuffer buf) {
    VkBufferDeviceAddressInfo ai = {
        .sType = VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO,
        .buffer = buf
    };
    return vk->pfn_GetBufferDeviceAddress(vk->device, &ai);
}

static bool submit_one_shot(rmj_vk_backend* vk) {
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

void rmj_vk_rt_build_scene_as(rmj_vk_backend* vk, const rmj_render_scene* scene) {
    if (!vk || !vk->rt_enabled || !vk->pfn_CreateAccelerationStructureKHR ||
        !vk->pfn_GetBufferDeviceAddress || !vk->pfn_GetAccelerationStructureBuildSizesKHR ||
        !vk->pfn_CmdBuildAccelerationStructuresKHR || !vk->pfn_GetAccelerationStructureDeviceAddressKHR) {
        return;
    }
    if (!scene || scene->mesh_count == 0 || scene->instance_count == 0) return;

    rmj_vk_rt_destroy_as(vk);

    vk->blas_list = (rmj_vk_blas_entry*)rmj_calloc(RMJ_MEM_VULKAN, scene->mesh_count, sizeof(rmj_vk_blas_entry));
    if (!vk->blas_list) return;
    vk->blas_count = scene->mesh_count;

    VkBufferUsageFlags as_in_usage =
        VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT |
        VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR;
    VkMemoryPropertyFlags host_vis =
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;

    VkCommandBufferBeginInfo cbbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };

    u32 total_blas_tris = 0;
    for (u32 m = 0; m < scene->mesh_count; ++m) {
        const rmj_render_mesh* mesh = &scene->meshes[m];
        if (!mesh->vertices || !mesh->indices || mesh->vertex_count == 0 || mesh->index_count < 3) {
            continue;
        }

        rmj_vk_buffer vbuf = {0}, ibuf = {0}, scratch = {0};
        VkDeviceSize vsz = sizeof(rmj_vertex) * mesh->vertex_count;
        VkDeviceSize isz = sizeof(u32) * mesh->index_count;

        if (!rmj_vk_buffer_create(vk, vsz, as_in_usage, host_vis, true, &vbuf) ||
            !rmj_vk_buffer_create(vk, isz, as_in_usage, host_vis, true, &ibuf)) {
            rmj_vk_buffer_destroy(vk, &vbuf);
            rmj_vk_buffer_destroy(vk, &ibuf);
            continue;
        }
        memcpy(vbuf.alloc.mapped, mesh->vertices, (size_t)vsz);
        memcpy(ibuf.alloc.mapped, mesh->indices, (size_t)isz);

        u32 tri_count = mesh->index_count / 3;
        VkAccelerationStructureGeometryKHR geom = {
            .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR,
            .geometryType = VK_GEOMETRY_TYPE_TRIANGLES_KHR,
            .flags = VK_GEOMETRY_OPAQUE_BIT_KHR,
            .geometry.triangles = {
                .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_TRIANGLES_DATA_KHR,
                .vertexFormat = VK_FORMAT_R32G32B32_SFLOAT,
                .vertexData.deviceAddress = buffer_device_addr(vk, vbuf.handle),
                .vertexStride = sizeof(rmj_vertex),
                .maxVertex = mesh->vertex_count - 1,
                .indexType = VK_INDEX_TYPE_UINT32,
                .indexData.deviceAddress = buffer_device_addr(vk, ibuf.handle)
            }
        };
        VkAccelerationStructureBuildGeometryInfoKHR binfo = {
            .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR,
            .type = VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR,
            .flags = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR,
            .mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR,
            .geometryCount = 1,
            .pGeometries = &geom
        };
        VkAccelerationStructureBuildSizesInfoKHR bsizes = {
            .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR
        };
        vk->pfn_GetAccelerationStructureBuildSizesKHR(
            vk->device, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR,
            &binfo, &tri_count, &bsizes);

        rmj_vk_blas_entry* entry = &vk->blas_list[m];
        if (!rmj_vk_buffer_create(
                vk, bsizes.accelerationStructureSize,
                VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
                VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, true, &entry->buffer)) {
            rmj_vk_buffer_destroy(vk, &vbuf);
            rmj_vk_buffer_destroy(vk, &ibuf);
            continue;
        }

        VkAccelerationStructureCreateInfoKHR asci = {
            .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_CREATE_INFO_KHR,
            .buffer = entry->buffer.handle,
            .size = bsizes.accelerationStructureSize,
            .type = VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR
        };
        if (vk->pfn_CreateAccelerationStructureKHR(vk->device, &asci, NULL, &entry->handle) != VK_SUCCESS) {
            rmj_vk_buffer_destroy(vk, &entry->buffer);
            rmj_vk_buffer_destroy(vk, &vbuf);
            rmj_vk_buffer_destroy(vk, &ibuf);
            continue;
        }

        VkDeviceSize scratch_sz = RMJ_MAX(bsizes.buildScratchSize, 4096ULL);
        if (rmj_vk_buffer_create(
                vk, scratch_sz,
                VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
                VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, true, &scratch)) {
            binfo.dstAccelerationStructure = entry->handle;
            binfo.scratchData.deviceAddress = buffer_device_addr(vk, scratch.handle);
            VkAccelerationStructureBuildRangeInfoKHR brange = {.primitiveCount = tri_count};
            const VkAccelerationStructureBuildRangeInfoKHR* ranges[1] = {&brange};

            vkResetCommandBuffer(vk->cmd_buf, 0);
            vkBeginCommandBuffer(vk->cmd_buf, &cbbi);
            vk->pfn_CmdBuildAccelerationStructuresKHR(vk->cmd_buf, 1, &binfo, ranges);
            submit_one_shot(vk);

            VkAccelerationStructureDeviceAddressInfoKHR dai = {
                .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_DEVICE_ADDRESS_INFO_KHR,
                .accelerationStructure = entry->handle
            };
            entry->device_addr = vk->pfn_GetAccelerationStructureDeviceAddressKHR(vk->device, &dai);
            entry->tri_count = tri_count;
            total_blas_tris += tri_count;
        }

        rmj_vk_buffer_destroy(vk, &scratch);
        rmj_vk_buffer_destroy(vk, &ibuf);
        rmj_vk_buffer_destroy(vk, &vbuf);
    }

    /* Collect all instances referencing valid BLAS entries */
    VkAccelerationStructureInstanceKHR* tlas_insts = (VkAccelerationStructureInstanceKHR*)rmj_calloc(
        RMJ_MEM_VULKAN, scene->instance_count, sizeof(VkAccelerationStructureInstanceKHR));
    if (!tlas_insts) return;

    u32 valid_inst_count = 0;
    for (u32 i = 0; i < scene->instance_count; ++i) {
        const rmj_render_instance* src = &scene->instances[i];
        if (src->mesh_id >= vk->blas_count) continue;
        const rmj_vk_blas_entry* blas = &vk->blas_list[src->mesh_id];
        if (!blas->device_addr) continue;

        VkAccelerationStructureInstanceKHR dst;
        memset(&dst, 0, sizeof(dst));
        /* Column-major rmj_mat4 -> Row-major 3x4 VkTransformMatrixKHR */
        const f32* m = src->transform.m;
        dst.transform.matrix[0][0] = m[0]; dst.transform.matrix[0][1] = m[4]; dst.transform.matrix[0][2] = m[8];  dst.transform.matrix[0][3] = m[12];
        dst.transform.matrix[1][0] = m[1]; dst.transform.matrix[1][1] = m[5]; dst.transform.matrix[1][2] = m[9];  dst.transform.matrix[1][3] = m[13];
        dst.transform.matrix[2][0] = m[2]; dst.transform.matrix[2][1] = m[6]; dst.transform.matrix[2][2] = m[10]; dst.transform.matrix[2][3] = m[14];
        dst.instanceCustomIndex = src->material_id & 0xFFFFFFu;
        dst.mask = 0xFF;
        dst.flags = VK_GEOMETRY_INSTANCE_TRIANGLE_FACING_CULL_DISABLE_BIT_KHR;
        dst.accelerationStructureReference = blas->device_addr;
        tlas_insts[valid_inst_count++] = dst;
    }

    if (valid_inst_count > 0) {
        rmj_vk_buffer inst_buf = {0}, tscratch = {0};
        VkDeviceSize isz = sizeof(VkAccelerationStructureInstanceKHR) * valid_inst_count;
        if (rmj_vk_buffer_create(vk, isz, as_in_usage, host_vis, true, &inst_buf)) {
            memcpy(inst_buf.alloc.mapped, tlas_insts, (size_t)isz);

            VkAccelerationStructureGeometryKHR tgeom = {
                .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR,
                .geometryType = VK_GEOMETRY_TYPE_INSTANCES_KHR,
                .geometry.instances = {
                    .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_INSTANCES_DATA_KHR,
                    .data.deviceAddress = buffer_device_addr(vk, inst_buf.handle)
                }
            };
            VkAccelerationStructureBuildGeometryInfoKHR tinfo = {
                .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR,
                .type = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR,
                .flags = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR,
                .mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR,
                .geometryCount = 1,
                .pGeometries = &tgeom
            };
            VkAccelerationStructureBuildSizesInfoKHR tsizes = {
                .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR
            };
            vk->pfn_GetAccelerationStructureBuildSizesKHR(
                vk->device, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR,
                &tinfo, &valid_inst_count, &tsizes);

            if (rmj_vk_buffer_create(
                    vk, tsizes.accelerationStructureSize,
                    VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
                    VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, true, &vk->tlas_buf)) {
                VkAccelerationStructureCreateInfoKHR tci = {
                    .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_CREATE_INFO_KHR,
                    .buffer = vk->tlas_buf.handle,
                    .size = tsizes.accelerationStructureSize,
                    .type = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR
                };
                if (vk->pfn_CreateAccelerationStructureKHR(vk->device, &tci, NULL, &vk->tlas) == VK_SUCCESS &&
                    rmj_vk_buffer_create(
                        vk, RMJ_MAX(tsizes.buildScratchSize, 4096ULL),
                        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
                        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, true, &tscratch)) {
                    tinfo.dstAccelerationStructure = vk->tlas;
                    tinfo.scratchData.deviceAddress = buffer_device_addr(vk, tscratch.handle);
                    VkAccelerationStructureBuildRangeInfoKHR trange = {.primitiveCount = valid_inst_count};
                    const VkAccelerationStructureBuildRangeInfoKHR* tranges[1] = {&trange};

                    vkResetCommandBuffer(vk->cmd_buf, 0);
                    vkBeginCommandBuffer(vk->cmd_buf, &cbbi);
                    vk->pfn_CmdBuildAccelerationStructuresKHR(vk->cmd_buf, 1, &tinfo, tranges);
                    submit_one_shot(vk);
                    vk->as_built = true;
                    RMJ_LOGI("vulkan", "Built hardware BLAS (%u meshes, %u tris) + TLAS (%u instances) on GPU",
                             vk->blas_count, total_blas_tris, valid_inst_count);
                }
            }
            rmj_vk_buffer_destroy(vk, &tscratch);
            rmj_vk_buffer_destroy(vk, &inst_buf);
        }
    }

    rmj_free(RMJ_MEM_VULKAN, tlas_insts);
}
