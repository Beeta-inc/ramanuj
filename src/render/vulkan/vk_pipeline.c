#include "vk_backend_internal.h"
#include "ramanuj/core/log.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

/* Verify shared CPU/GPU std140 UBO and push-constant layouts match shaders/pbr.{vert,frag} */
_Static_assert(sizeof(rmj_vk_frame_ubo) == 464U, "rmj_vk_frame_ubo std140 size mismatch");
_Static_assert(offsetof(rmj_vk_frame_ubo, view_proj) == 64U, "view_proj offset mismatch");
_Static_assert(offsetof(rmj_vk_frame_ubo, camera_pos) == 128U, "camera_pos offset mismatch");
_Static_assert(offsetof(rmj_vk_frame_ubo, sun_dir_intensity) == 144U, "sun_dir_intensity offset mismatch");
_Static_assert(offsetof(rmj_vk_frame_ubo, sun_color_exposure) == 160U, "sun_color_exposure offset mismatch");
_Static_assert(offsetof(rmj_vk_frame_ubo, csm_vp) == 176U, "csm_vp offset mismatch");
_Static_assert(offsetof(rmj_vk_frame_ubo, csm_splits) == 432U, "csm_splits offset mismatch");
_Static_assert(offsetof(rmj_vk_frame_ubo, params) == 448U, "params offset mismatch");
_Static_assert(sizeof(rmj_vk_material_ubo) == 48U, "rmj_vk_material_ubo std140 size mismatch");
_Static_assert(offsetof(rmj_vk_material_ubo, metallic) == 32U, "metallic offset mismatch");
_Static_assert(offsetof(rmj_vk_material_ubo, roughness) == 36U, "roughness offset mismatch");
_Static_assert(offsetof(rmj_vk_material_ubo, ao) == 40U, "ao offset mismatch");
_Static_assert(offsetof(rmj_vk_material_ubo, normal_scale) == 44U, "normal_scale offset mismatch");
_Static_assert(sizeof(rmj_vk_object_pc) == 128U, "rmj_vk_object_pc exceeds minimum 128B Vulkan push constant");

typedef struct rmj_vk_retired_mesh {
    VkDevice       device;
    VkBuffer       vbo;
    VkDeviceMemory vbo_mem;
    VkBuffer       ibo;
    VkDeviceMemory ibo_mem;
    const rmj_allocator* alloc;
} rmj_vk_retired_mesh;

typedef struct rmj_vk_retired_tex {
    VkDevice       device;
    VkImage        img;
    VkDeviceMemory mem;
    VkImageView    view;
    VkSampler      sampler;
    const rmj_allocator* alloc;
} rmj_vk_retired_tex;

static void retire_gpu_mesh_cb(void* handle, void* user_data) {
    (void)user_data;
    rmj_vk_retired_mesh* rm = (rmj_vk_retired_mesh*)handle;
    if (!rm) return;
    if (rm->vbo != VK_NULL_HANDLE) vkDestroyBuffer(rm->device, rm->vbo, NULL);
    if (rm->vbo_mem != VK_NULL_HANDLE) vkFreeMemory(rm->device, rm->vbo_mem, NULL);
    if (rm->ibo != VK_NULL_HANDLE) vkDestroyBuffer(rm->device, rm->ibo, NULL);
    if (rm->ibo_mem != VK_NULL_HANDLE) vkFreeMemory(rm->device, rm->ibo_mem, NULL);
    rmj_free_aligned(rm->alloc, rm, sizeof(*rm), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
}

static void retire_gpu_tex_cb(void* handle, void* user_data) {
    (void)user_data;
    rmj_vk_retired_tex* rt = (rmj_vk_retired_tex*)handle;
    if (!rt) return;
    if (rt->sampler != VK_NULL_HANDLE) vkDestroySampler(rt->device, rt->sampler, NULL);
    if (rt->view != VK_NULL_HANDLE) vkDestroyImageView(rt->device, rt->view, NULL);
    if (rt->img != VK_NULL_HANDLE) vkDestroyImage(rt->device, rt->img, NULL);
    if (rt->mem != VK_NULL_HANDLE) vkFreeMemory(rt->device, rt->mem, NULL);
    rmj_free_aligned(rt->alloc, rt, sizeof(*rt), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
}

static bool find_mem_type(VkPhysicalDevice pd, uint32_t type_filter,
                          VkMemoryPropertyFlags req_flags, uint32_t* out_idx) {
    VkPhysicalDeviceMemoryProperties mp;
    vkGetPhysicalDeviceMemoryProperties(pd, &mp);
    for (uint32_t i = 0U; i < mp.memoryTypeCount; ++i) {
        if ((type_filter & (1U << i)) != 0U &&
            (mp.memoryTypes[i].propertyFlags & req_flags) == req_flags) {
            *out_idx = i;
            return true;
        }
    }
    return false;
}

static rmj_result create_buffer(rmj_vk_backend* vk, VkDeviceSize size, VkBufferUsageFlags usage,
                                VkMemoryPropertyFlags mem_flags, VkBuffer* out_buf,
                                VkDeviceMemory* out_mem) {
    *out_buf = VK_NULL_HANDLE;
    *out_mem = VK_NULL_HANDLE;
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
    uint32_t mt = 0U;
    if (!find_mem_type(vk->phys_device, req.memoryTypeBits, mem_flags, &mt)) {
        vkDestroyBuffer(vk->device, *out_buf, NULL);
        *out_buf = VK_NULL_HANDLE;
        return RMJ_ERR_NOT_FOUND;
    }
    VkMemoryAllocateInfo mai;
    memset(&mai, 0, sizeof(mai));
    mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    mai.allocationSize = req.size;
    mai.memoryTypeIndex = mt;
    if (vkAllocateMemory(vk->device, &mai, NULL, out_mem) != VK_SUCCESS) {
        vkDestroyBuffer(vk->device, *out_buf, NULL);
        *out_buf = VK_NULL_HANDLE;
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    if (vkBindBufferMemory(vk->device, *out_buf, *out_mem, 0) != VK_SUCCESS) {
        vkFreeMemory(vk->device, *out_mem, NULL);
        vkDestroyBuffer(vk->device, *out_buf, NULL);
        *out_buf = VK_NULL_HANDLE;
        *out_mem = VK_NULL_HANDLE;
        return RMJ_ERR_INTERNAL;
    }
    return RMJ_OK;
}

static rmj_result create_image_2d(rmj_vk_backend* vk, uint32_t w, uint32_t h, uint32_t layers,
                                  VkFormat fmt, VkImageUsageFlags usage, VkImage* out_img,
                                  VkDeviceMemory* out_mem) {
    *out_img = VK_NULL_HANDLE;
    *out_mem = VK_NULL_HANDLE;
    VkImageCreateInfo ici;
    memset(&ici, 0, sizeof(ici));
    ici.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    ici.imageType = VK_IMAGE_TYPE_2D;
    ici.format = fmt;
    ici.extent.width = w;
    ici.extent.height = h;
    ici.extent.depth = 1U;
    ici.mipLevels = 1U;
    ici.arrayLayers = layers;
    ici.samples = VK_SAMPLE_COUNT_1_BIT;
    ici.tiling = VK_IMAGE_TILING_OPTIMAL;
    ici.usage = usage;
    ici.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    ici.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    if (vkCreateImage(vk->device, &ici, NULL, out_img) != VK_SUCCESS) {
        return RMJ_ERR_INTERNAL;
    }
    VkMemoryRequirements req;
    vkGetImageMemoryRequirements(vk->device, *out_img, &req);
    uint32_t mt = 0U;
    if (!find_mem_type(vk->phys_device, req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, &mt)) {
        vkDestroyImage(vk->device, *out_img, NULL);
        *out_img = VK_NULL_HANDLE;
        return RMJ_ERR_NOT_FOUND;
    }
    VkMemoryAllocateInfo mai;
    memset(&mai, 0, sizeof(mai));
    mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    mai.allocationSize = req.size;
    mai.memoryTypeIndex = mt;
    if (vkAllocateMemory(vk->device, &mai, NULL, out_mem) != VK_SUCCESS) {
        vkDestroyImage(vk->device, *out_img, NULL);
        *out_img = VK_NULL_HANDLE;
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    if (vkBindImageMemory(vk->device, *out_img, *out_mem, 0) != VK_SUCCESS) {
        vkFreeMemory(vk->device, *out_mem, NULL);
        vkDestroyImage(vk->device, *out_img, NULL);
        *out_img = VK_NULL_HANDLE;
        *out_mem = VK_NULL_HANDLE;
        return RMJ_ERR_INTERNAL;
    }
    return RMJ_OK;
}

static rmj_result create_shader_module(rmj_vk_backend* vk, const void* code, rmj_usize size,
                                       VkShaderModule* out_mod) {
    *out_mod = VK_NULL_HANDLE;
    if (!code || size == 0U || (size % 4U) != 0U ||
        ((uintptr_t)code % _Alignof(uint32_t)) != 0U) {
        return RMJ_ERR_INVALID_ARG;
    }
    VkShaderModuleCreateInfo sci;
    memset(&sci, 0, sizeof(sci));
    sci.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
    sci.codeSize = size;
    sci.pCode = (const uint32_t*)code;
    return (vkCreateShaderModule(vk->device, &sci, NULL, out_mod) == VK_SUCCESS)
        ? RMJ_OK : RMJ_ERR_CORRUPT_DATA;
}

static rmj_result submit_and_wait(rmj_vk_backend* vk, VkCommandBuffer cmd) {
    VkSubmitInfo si;
    memset(&si, 0, sizeof(si));
    si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    si.commandBufferCount = 1U;
    si.pCommandBuffers = &cmd;

    VkTimelineSemaphoreSubmitInfo tsi;
    uint64_t sig_val = 0ULL;
    if (vk->timeline_sem != VK_NULL_HANDLE) {
        sig_val = vk->next_timeline_value + 1ULL;
        memset(&tsi, 0, sizeof(tsi));
        tsi.sType = VK_STRUCTURE_TYPE_TIMELINE_SEMAPHORE_SUBMIT_INFO;
        tsi.signalSemaphoreValueCount = 1U;
        tsi.pSignalSemaphoreValues = &sig_val;
        si.pNext = &tsi;
        si.signalSemaphoreCount = 1U;
        si.pSignalSemaphores = &vk->timeline_sem;
    }

    VkFence fence_to_signal = VK_NULL_HANDLE;
    if (vk->timeline_sem == VK_NULL_HANDLE && vk->pipe.submit_fence != VK_NULL_HANDLE) {
        (void)vkResetFences(vk->device, 1U, &vk->pipe.submit_fence);
        fence_to_signal = vk->pipe.submit_fence;
    }
    VkResult vr = vkQueueSubmit(vk->graphics_queue, 1U, &si, fence_to_signal);
    if (vr != VK_SUCCESS) {
        RMJ_LOGE("vulkan", "vkQueueSubmit failed (VkResult=%d)", (int)vr);
        return RMJ_ERR_INTERNAL;
    }
    if (vk->timeline_sem != VK_NULL_HANDLE) {
        vk->next_timeline_value = sig_val;
        VkSemaphoreWaitInfo wi;
        memset(&wi, 0, sizeof(wi));
        wi.sType = VK_STRUCTURE_TYPE_SEMAPHORE_WAIT_INFO;
        wi.semaphoreCount = 1U;
        wi.pSemaphores = &vk->timeline_sem;
        wi.pValues = &sig_val;
        vr = vkWaitSemaphores(vk->device, &wi, UINT64_MAX);
        if (vr != VK_SUCCESS) return RMJ_ERR_INTERNAL;
    } else if (fence_to_signal != VK_NULL_HANDLE) {
        vk->next_timeline_value++;
        vr = vkWaitForFences(vk->device, 1U, &fence_to_signal, VK_TRUE, UINT64_MAX);
        if (vr != VK_SUCCESS) return RMJ_ERR_INTERNAL;
    }
    (void)rmj_vk_collect_retired(vk, rmj_vk_completed_timeline_value(vk));
    return RMJ_OK;
}

static void destroy_offscreen_targets(rmj_vk_backend* vk) {
    rmj_vk_pipeline_state* p = &vk->pipe;
    if (p->main_fb != VK_NULL_HANDLE) { vkDestroyFramebuffer(vk->device, p->main_fb, NULL); p->main_fb = VK_NULL_HANDLE; }
    if (p->color_view != VK_NULL_HANDLE) { vkDestroyImageView(vk->device, p->color_view, NULL); p->color_view = VK_NULL_HANDLE; }
    if (p->color_img != VK_NULL_HANDLE) { vkDestroyImage(vk->device, p->color_img, NULL); p->color_img = VK_NULL_HANDLE; }
    if (p->color_mem != VK_NULL_HANDLE) { vkFreeMemory(vk->device, p->color_mem, NULL); p->color_mem = VK_NULL_HANDLE; }
    if (p->depth_view != VK_NULL_HANDLE) { vkDestroyImageView(vk->device, p->depth_view, NULL); p->depth_view = VK_NULL_HANDLE; }
    if (p->depth_img != VK_NULL_HANDLE) { vkDestroyImage(vk->device, p->depth_img, NULL); p->depth_img = VK_NULL_HANDLE; }
    if (p->depth_mem != VK_NULL_HANDLE) { vkFreeMemory(vk->device, p->depth_mem, NULL); p->depth_mem = VK_NULL_HANDLE; }
    if (p->readback_buf != VK_NULL_HANDLE) {
        if (p->readback_mapped) vkUnmapMemory(vk->device, p->readback_mem);
        vkDestroyBuffer(vk->device, p->readback_buf, NULL);
        p->readback_buf = VK_NULL_HANDLE;
        p->readback_mapped = NULL;
    }
    if (p->readback_mem != VK_NULL_HANDLE) { vkFreeMemory(vk->device, p->readback_mem, NULL); p->readback_mem = VK_NULL_HANDLE; }
    p->readback_bytes = 0U;
}

static rmj_result create_offscreen_targets(rmj_vk_backend* vk, rmj_u32 w, rmj_u32 h) {
    rmj_vk_pipeline_state* p = &vk->pipe;
    rmj_result r = create_image_2d(
        vk, w, h, 1U, VK_FORMAT_R8G8B8A8_UNORM,
        VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
        &p->color_img, &p->color_mem);
    if (!rmj_result_is_ok(r)) return r;

    r = create_image_2d(
        vk, w, h, 1U, VK_FORMAT_D32_SFLOAT,
        VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT,
        &p->depth_img, &p->depth_mem);
    if (!rmj_result_is_ok(r)) { destroy_offscreen_targets(vk); return r; }

    VkImageViewCreateInfo ivci;
    memset(&ivci, 0, sizeof(ivci));
    ivci.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    ivci.image = p->color_img;
    ivci.viewType = VK_IMAGE_VIEW_TYPE_2D;
    ivci.format = VK_FORMAT_R8G8B8A8_UNORM;
    ivci.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    ivci.subresourceRange.levelCount = 1U;
    ivci.subresourceRange.layerCount = 1U;
    if (vkCreateImageView(vk->device, &ivci, NULL, &p->color_view) != VK_SUCCESS) {
        destroy_offscreen_targets(vk);
        return RMJ_ERR_INTERNAL;
    }

    ivci.image = p->depth_img;
    ivci.format = VK_FORMAT_D32_SFLOAT;
    ivci.subresourceRange.aspectMask = VK_IMAGE_ASPECT_DEPTH_BIT;
    if (vkCreateImageView(vk->device, &ivci, NULL, &p->depth_view) != VK_SUCCESS) {
        destroy_offscreen_targets(vk);
        return RMJ_ERR_INTERNAL;
    }

    VkImageView atts[2] = { p->color_view, p->depth_view };
    VkFramebufferCreateInfo fci;
    memset(&fci, 0, sizeof(fci));
    fci.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
    fci.renderPass = p->main_rp;
    fci.attachmentCount = 2U;
    fci.pAttachments = atts;
    fci.width = w;
    fci.height = h;
    fci.layers = 1U;
    if (vkCreateFramebuffer(vk->device, &fci, NULL, &p->main_fb) != VK_SUCCESS) {
        destroy_offscreen_targets(vk);
        return RMJ_ERR_INTERNAL;
    }

    rmj_usize rb_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)w * 4U, (rmj_usize)h, &rb_bytes)) {
        destroy_offscreen_targets(vk);
        return RMJ_ERR_CAPACITY;
    }
    r = create_buffer(vk, (VkDeviceSize)rb_bytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                      VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                      &p->readback_buf, &p->readback_mem);
    if (!rmj_result_is_ok(r)) { destroy_offscreen_targets(vk); return r; }
    if (vkMapMemory(vk->device, p->readback_mem, 0, (VkDeviceSize)rb_bytes, 0, &p->readback_mapped) != VK_SUCCESS) {
        destroy_offscreen_targets(vk);
        return RMJ_ERR_INTERNAL;
    }
    p->readback_bytes = (VkDeviceSize)rb_bytes;
    p->width = w;
    p->height = h;
    return RMJ_OK;
}

static rmj_result ensure_mat_ubo_capacity(rmj_vk_backend* vk, rmj_u32 need_slots) {
    rmj_vk_pipeline_state* p = &vk->pipe;
    if (need_slots == 0U) need_slots = 1U;
    if (need_slots <= p->mat_ubo_cap_slots) return RMJ_OK;

    rmj_u32 ncap = p->mat_ubo_cap_slots ? p->mat_ubo_cap_slots : 64U;
    while (ncap < need_slots) {
        if (ncap > UINT32_MAX / 2U) return RMJ_ERR_CAPACITY;
        ncap *= 2U;
    }
    rmj_usize nbytes_sz = 0U;
    if (!rmj_mul_size_checked((rmj_usize)p->mat_stride, (rmj_usize)ncap, &nbytes_sz) ||
        nbytes_sz > (rmj_usize)UINT32_MAX) {
        return RMJ_ERR_CAPACITY;
    }
    VkDeviceSize nbytes = (VkDeviceSize)nbytes_sz;
    VkBuffer nbuf = VK_NULL_HANDLE;
    VkDeviceMemory nmem = VK_NULL_HANDLE;
    void* nmapped = NULL;
    rmj_result r = create_buffer(vk, nbytes, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
                                 VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                                 &nbuf, &nmem);
    if (!rmj_result_is_ok(r)) return r;
    if (vkMapMemory(vk->device, nmem, 0, nbytes, 0, &nmapped) != VK_SUCCESS) {
        vkFreeMemory(vk->device, nmem, NULL);
        vkDestroyBuffer(vk->device, nbuf, NULL);
        return RMJ_ERR_INTERNAL;
    }

    if (p->mat_ubo_buf != VK_NULL_HANDLE) {
        if (p->mat_ubo_mapped) vkUnmapMemory(vk->device, p->mat_ubo_mem);
        vkDestroyBuffer(vk->device, p->mat_ubo_buf, NULL);
        vkFreeMemory(vk->device, p->mat_ubo_mem, NULL);
    }
    p->mat_ubo_buf = nbuf;
    p->mat_ubo_mem = nmem;
    p->mat_ubo_mapped = nmapped;
    p->mat_ubo_cap_slots = ncap;

    VkDescriptorBufferInfo dbi;
    memset(&dbi, 0, sizeof(dbi));
    dbi.buffer = p->mat_ubo_buf;
    dbi.offset = 0;
    dbi.range = sizeof(rmj_vk_material_ubo);
    VkWriteDescriptorSet wds;
    memset(&wds, 0, sizeof(wds));
    wds.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    wds.dstSet = p->set1;
    wds.dstBinding = 0U;
    wds.descriptorCount = 1U;
    wds.descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC;
    wds.pBufferInfo = &dbi;
    vkUpdateDescriptorSets(vk->device, 1U, &wds, 0U, NULL);
    return RMJ_OK;
}

static rmj_result ensure_tex_desc_pool(rmj_vk_backend* vk, rmj_u32 need_sets) {
    rmj_vk_pipeline_state* p = &vk->pipe;
    if (need_sets == 0U) return RMJ_OK;
    if (need_sets <= p->tex_desc_cap) return RMJ_OK;

    rmj_u32 ncap = p->tex_desc_cap ? p->tex_desc_cap : 256U;
    while (ncap < need_sets) {
        if (ncap > UINT32_MAX / 2U) return RMJ_ERR_CAPACITY;
        ncap *= 2U;
    }
    rmj_usize set_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)ncap, sizeof(VkDescriptorSet), &set_bytes)) {
        return RMJ_ERR_CAPACITY;
    }
    if (ncap > UINT32_MAX / 4U) return RMJ_ERR_CAPACITY;

    VkDescriptorPoolSize psz = { VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, ncap * 4U };
    VkDescriptorPoolCreateInfo dpci = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
        .maxSets = ncap, .poolSizeCount = 1U, .pPoolSizes = &psz
    };
    VkDescriptorPool npool = VK_NULL_HANDLE;
    if (vkCreateDescriptorPool(vk->device, &dpci, NULL, &npool) != VK_SUCCESS) {
        return RMJ_ERR_INTERNAL;
    }
    VkDescriptorSet* nsets = (VkDescriptorSet*)rmj_alloc_aligned(
        vk->alloc, set_bytes, _Alignof(VkDescriptorSet), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    if (!nsets) {
        vkDestroyDescriptorPool(vk->device, npool, NULL);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    VkDescriptorSetLayout* layouts = (VkDescriptorSetLayout*)rmj_alloc_aligned(
        vk->alloc, sizeof(VkDescriptorSetLayout) * (rmj_usize)ncap,
        _Alignof(VkDescriptorSetLayout), RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
    if (!layouts) {
        rmj_free_aligned(vk->alloc, nsets, set_bytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
        vkDestroyDescriptorPool(vk->device, npool, NULL);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    for (rmj_u32 i = 0U; i < ncap; ++i) layouts[i] = p->set2_layout;
    VkDescriptorSetAllocateInfo dsai = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
        .descriptorPool = npool, .descriptorSetCount = ncap, .pSetLayouts = layouts
    };
    VkResult vr = vkAllocateDescriptorSets(vk->device, &dsai, nsets);
    rmj_free_aligned(vk->alloc, layouts, sizeof(VkDescriptorSetLayout) * (rmj_usize)ncap,
                     RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
    if (vr != VK_SUCCESS) {
        rmj_free_aligned(vk->alloc, nsets, set_bytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
        vkDestroyDescriptorPool(vk->device, npool, NULL);
        return RMJ_ERR_INTERNAL;
    }

    if (p->tex_desc_pool != VK_NULL_HANDLE) vkDestroyDescriptorPool(vk->device, p->tex_desc_pool, NULL);
    if (p->tex_desc_sets) {
        rmj_free_aligned(vk->alloc, p->tex_desc_sets,
                         sizeof(VkDescriptorSet) * (rmj_usize)p->tex_desc_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    }
    p->tex_desc_pool = npool;
    p->tex_desc_sets = nsets;
    p->tex_desc_cap = ncap;
    return RMJ_OK;
}

static rmj_u32 calc_mip_levels(rmj_u32 w, rmj_u32 h) {
    rmj_u32 m = w > h ? w : h;
    rmj_u32 levels = 1U;
    while (m > 1U) { m >>= 1U; levels++; }
    return levels;
}

static rmj_result upload_texture_internal(rmj_vk_backend* vk, const rmj_texture_payload* tex,
                                          rmj_vk_tex_h* out_handle) {
    if (!vk || !tex || !out_handle || !tex->pixels || tex->width == 0U || tex->height == 0U) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_handle = RMJ_VK_TEX_H_INVALID;
    rmj_vk_pipeline_state* p = &vk->pipe;
    if (tex->width > vk->caps.max_image_dim_2d || tex->height > vk->caps.max_image_dim_2d) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (rmj_handle_pool_live_count(&p->tex_handles) >= p->max_textures) return RMJ_ERR_CAPACITY;

    rmj_usize px_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)tex->width, (rmj_usize)tex->height, &px_bytes) ||
        !rmj_mul_size_checked(px_bytes, 4U, &px_bytes)) {
        return RMJ_ERR_CAPACITY;
    }

    VkFormat fmt = tex->is_srgb ? VK_FORMAT_R8G8B8A8_SRGB : VK_FORMAT_R8G8B8A8_UNORM;
    VkFormatProperties fp;
    vkGetPhysicalDeviceFormatProperties(vk->phys_device, fmt, &fp);
    bool can_linear_filter = (fp.optimalTilingFeatures & VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT) != 0U;
    bool can_blit_mips = can_linear_filter &&
                         (fp.optimalTilingFeatures & VK_FORMAT_FEATURE_BLIT_SRC_BIT) != 0U &&
                         (fp.optimalTilingFeatures & VK_FORMAT_FEATURE_BLIT_DST_BIT) != 0U;
    rmj_u32 mip_levels = (can_blit_mips && (tex->width > 1U || tex->height > 1U))
        ? calc_mip_levels(tex->width, tex->height) : 1U;

    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&p->tex_handles, &h);
    if (!rmj_result_is_ok(r) || h.index >= p->max_textures) {
        if (rmj_result_is_ok(r)) (void)rmj_handle_pool_free(&p->tex_handles, h);
        return rmj_result_is_ok(r) ? RMJ_ERR_CAPACITY : r;
    }

    VkBuffer stg = VK_NULL_HANDLE;
    VkDeviceMemory stg_mem = VK_NULL_HANDLE;
    VkImage img = VK_NULL_HANDLE;
    VkDeviceMemory img_mem = VK_NULL_HANDLE;
    VkImageView view = VK_NULL_HANDLE;
    VkSampler sampler = VK_NULL_HANDLE;
    void* ptr = NULL;

    r = create_buffer(vk, (VkDeviceSize)px_bytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                      VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                      &stg, &stg_mem);
    if (!rmj_result_is_ok(r)) goto tex_cleanup;
    if (vkMapMemory(vk->device, stg_mem, 0, (VkDeviceSize)px_bytes, 0, &ptr) != VK_SUCCESS) {
        r = RMJ_ERR_INTERNAL; goto tex_cleanup;
    }
    memcpy(ptr, tex->pixels, px_bytes);
    vkUnmapMemory(vk->device, stg_mem);

    VkImageCreateInfo ici;
    memset(&ici, 0, sizeof(ici));
    ici.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    ici.imageType = VK_IMAGE_TYPE_2D;
    ici.format = fmt;
    ici.extent.width = tex->width;
    ici.extent.height = tex->height;
    ici.extent.depth = 1U;
    ici.mipLevels = mip_levels;
    ici.arrayLayers = 1U;
    ici.samples = VK_SAMPLE_COUNT_1_BIT;
    ici.tiling = VK_IMAGE_TILING_OPTIMAL;
    ici.usage = VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT |
                (mip_levels > 1U ? VK_IMAGE_USAGE_TRANSFER_SRC_BIT : 0U);
    ici.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    ici.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    if (vkCreateImage(vk->device, &ici, NULL, &img) != VK_SUCCESS) { r = RMJ_ERR_INTERNAL; goto tex_cleanup; }

    VkMemoryRequirements req;
    vkGetImageMemoryRequirements(vk->device, img, &req);
    uint32_t mt = 0U;
    if (!find_mem_type(vk->phys_device, req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, &mt)) {
        r = RMJ_ERR_NOT_FOUND; goto tex_cleanup;
    }
    VkMemoryAllocateInfo mai = {
        .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
        .allocationSize = req.size, .memoryTypeIndex = mt
    };
    if (vkAllocateMemory(vk->device, &mai, NULL, &img_mem) != VK_SUCCESS) { r = RMJ_ERR_OUT_OF_MEMORY; goto tex_cleanup; }
    if (vkBindImageMemory(vk->device, img, img_mem, 0) != VK_SUCCESS) { r = RMJ_ERR_INTERNAL; goto tex_cleanup; }

    VkCommandBuffer cmd = p->cmd_buf;
    (void)vkResetCommandBuffer(cmd, 0U);
    VkCommandBufferBeginInfo cbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    if (vkBeginCommandBuffer(cmd, &cbi) != VK_SUCCESS) { r = RMJ_ERR_INTERNAL; goto tex_cleanup; }

    VkImageMemoryBarrier bar;
    memset(&bar, 0, sizeof(bar));
    bar.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
    bar.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    bar.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    bar.image = img;
    bar.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    bar.subresourceRange.levelCount = mip_levels;
    bar.subresourceRange.layerCount = 1U;
    bar.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    bar.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    bar.srcAccessMask = 0U;
    bar.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
                         0U, 0U, NULL, 0U, NULL, 1U, &bar);

    VkBufferImageCopy bic;
    memset(&bic, 0, sizeof(bic));
    bic.imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    bic.imageSubresource.layerCount = 1U;
    bic.imageExtent.width = tex->width;
    bic.imageExtent.height = tex->height;
    bic.imageExtent.depth = 1U;
    vkCmdCopyBufferToImage(cmd, stg, img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1U, &bic);

    bar.subresourceRange.levelCount = 1U;
    int32_t mw = (int32_t)tex->width;
    int32_t mh = (int32_t)tex->height;
    for (rmj_u32 level = 1U; level < mip_levels; ++level) {
        bar.subresourceRange.baseMipLevel = level - 1U;
        bar.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        bar.newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
        bar.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        bar.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
                             0U, 0U, NULL, 0U, NULL, 1U, &bar);

        int32_t nw = mw > 1 ? mw / 2 : 1;
        int32_t nh = mh > 1 ? mh / 2 : 1;
        VkImageBlit blit;
        memset(&blit, 0, sizeof(blit));
        blit.srcOffsets[1] = (VkOffset3D){ mw, mh, 1 };
        blit.srcSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        blit.srcSubresource.mipLevel = level - 1U;
        blit.srcSubresource.layerCount = 1U;
        blit.dstOffsets[1] = (VkOffset3D){ nw, nh, 1 };
        blit.dstSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        blit.dstSubresource.mipLevel = level;
        blit.dstSubresource.layerCount = 1U;
        vkCmdBlitImage(cmd, img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                       img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1U, &blit, VK_FILTER_LINEAR);

        bar.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
        bar.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        bar.srcAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
        bar.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                             0U, 0U, NULL, 0U, NULL, 1U, &bar);
        mw = nw; mh = nh;
    }
    bar.subresourceRange.baseMipLevel = mip_levels - 1U;
    bar.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    bar.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    bar.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    bar.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                         0U, 0U, NULL, 0U, NULL, 1U, &bar);

    if (vkEndCommandBuffer(cmd) != VK_SUCCESS) { r = RMJ_ERR_INTERNAL; goto tex_cleanup; }
    r = submit_and_wait(vk, cmd);
    if (!rmj_result_is_ok(r)) goto tex_cleanup;
    vkDestroyBuffer(vk->device, stg, NULL); stg = VK_NULL_HANDLE;
    vkFreeMemory(vk->device, stg_mem, NULL); stg_mem = VK_NULL_HANDLE;

    VkImageViewCreateInfo ivci;
    memset(&ivci, 0, sizeof(ivci));
    ivci.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    ivci.image = img;
    ivci.viewType = VK_IMAGE_VIEW_TYPE_2D;
    ivci.format = fmt;
    ivci.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    ivci.subresourceRange.levelCount = mip_levels;
    ivci.subresourceRange.layerCount = 1U;
    if (vkCreateImageView(vk->device, &ivci, NULL, &view) != VK_SUCCESS) { r = RMJ_ERR_INTERNAL; goto tex_cleanup; }

    VkFilter filt = can_linear_filter ? VK_FILTER_LINEAR : VK_FILTER_NEAREST;
    VkSamplerCreateInfo smci;
    memset(&smci, 0, sizeof(smci));
    smci.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    smci.magFilter = filt;
    smci.minFilter = filt;
    smci.mipmapMode = can_linear_filter ? VK_SAMPLER_MIPMAP_MODE_LINEAR : VK_SAMPLER_MIPMAP_MODE_NEAREST;
    smci.addressModeU = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    smci.addressModeV = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    smci.addressModeW = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    smci.maxLod = (float)mip_levels;
    if (vkCreateSampler(vk->device, &smci, NULL, &sampler) != VK_SUCCESS) { r = RMJ_ERR_INTERNAL; goto tex_cleanup; }

    p->textures[h.index] = (rmj_vk_gpu_tex){
        .img = img, .mem = img_mem, .view = view, .sampler = sampler,
        .width = tex->width, .height = tex->height, .mip_levels = mip_levels,
        .is_srgb = tex->is_srgb, .active = true
    };
    out_handle->handle = h;
    return RMJ_OK;

tex_cleanup:
    if (stg) vkDestroyBuffer(vk->device, stg, NULL);
    if (stg_mem) vkFreeMemory(vk->device, stg_mem, NULL);
    if (sampler) vkDestroySampler(vk->device, sampler, NULL);
    if (view) vkDestroyImageView(vk->device, view, NULL);
    if (img) vkDestroyImage(vk->device, img, NULL);
    if (img_mem) vkFreeMemory(vk->device, img_mem, NULL);
    (void)rmj_handle_pool_free(&p->tex_handles, h);
    return r;
}

void rmj_vk_pipeline_shutdown_internal(rmj_vk_backend* vk) {
    if (!vk || vk->device == VK_NULL_HANDLE) return;
    rmj_vk_pipeline_state* p = &vk->pipe;

    if (p->meshes) {
        for (rmj_u32 i = 0U; i < p->max_meshes; ++i) {
            if (!p->meshes[i].active) continue;
            if (p->meshes[i].vbo != VK_NULL_HANDLE) vkDestroyBuffer(vk->device, p->meshes[i].vbo, NULL);
            if (p->meshes[i].vbo_mem != VK_NULL_HANDLE) vkFreeMemory(vk->device, p->meshes[i].vbo_mem, NULL);
            if (p->meshes[i].ibo != VK_NULL_HANDLE) vkDestroyBuffer(vk->device, p->meshes[i].ibo, NULL);
            if (p->meshes[i].ibo_mem != VK_NULL_HANDLE) vkFreeMemory(vk->device, p->meshes[i].ibo_mem, NULL);
        }
        rmj_free_aligned(vk->alloc, p->meshes, sizeof(rmj_vk_gpu_mesh) * (rmj_usize)p->max_meshes,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
        p->meshes = NULL;
        rmj_handle_pool_destroy(&p->mesh_handles);
    }

    if (p->textures) {
        for (rmj_u32 i = 0U; i < p->max_textures; ++i) {
            if (!p->textures[i].active) continue;
            if (p->textures[i].sampler != VK_NULL_HANDLE) vkDestroySampler(vk->device, p->textures[i].sampler, NULL);
            if (p->textures[i].view != VK_NULL_HANDLE) vkDestroyImageView(vk->device, p->textures[i].view, NULL);
            if (p->textures[i].img != VK_NULL_HANDLE) vkDestroyImage(vk->device, p->textures[i].img, NULL);
            if (p->textures[i].mem != VK_NULL_HANDLE) vkFreeMemory(vk->device, p->textures[i].mem, NULL);
        }
        rmj_free_aligned(vk->alloc, p->textures, sizeof(rmj_vk_gpu_tex) * (rmj_usize)p->max_textures,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
        p->textures = NULL;
        rmj_handle_pool_destroy(&p->tex_handles);
    }

    if (p->tex_desc_pool != VK_NULL_HANDLE) vkDestroyDescriptorPool(vk->device, p->tex_desc_pool, NULL);
    if (p->tex_desc_sets) {
        rmj_free_aligned(vk->alloc, p->tex_desc_sets,
                         sizeof(VkDescriptorSet) * (rmj_usize)p->tex_desc_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
        p->tex_desc_sets = NULL;
    }

    destroy_offscreen_targets(vk);

    if (p->frame_ubo_buf != VK_NULL_HANDLE) {
        if (p->frame_ubo_mapped) vkUnmapMemory(vk->device, p->frame_ubo_mem);
        vkDestroyBuffer(vk->device, p->frame_ubo_buf, NULL);
    }
    if (p->frame_ubo_mem != VK_NULL_HANDLE) vkFreeMemory(vk->device, p->frame_ubo_mem, NULL);

    if (p->mat_ubo_buf != VK_NULL_HANDLE) {
        if (p->mat_ubo_mapped) vkUnmapMemory(vk->device, p->mat_ubo_mem);
        vkDestroyBuffer(vk->device, p->mat_ubo_buf, NULL);
    }
    if (p->mat_ubo_mem != VK_NULL_HANDLE) vkFreeMemory(vk->device, p->mat_ubo_mem, NULL);

    for (rmj_u32 c = 0U; c < RMJ_RENDER_MAX_CSM_CASCADES; ++c) {
        if (p->shadow_fbs[c] != VK_NULL_HANDLE) vkDestroyFramebuffer(vk->device, p->shadow_fbs[c], NULL);
        if (p->shadow_layer_views[c] != VK_NULL_HANDLE) vkDestroyImageView(vk->device, p->shadow_layer_views[c], NULL);
    }
    if (p->shadow_sampler != VK_NULL_HANDLE) vkDestroySampler(vk->device, p->shadow_sampler, NULL);
    if (p->shadow_array_view != VK_NULL_HANDLE) vkDestroyImageView(vk->device, p->shadow_array_view, NULL);
    if (p->shadow_img != VK_NULL_HANDLE) vkDestroyImage(vk->device, p->shadow_img, NULL);
    if (p->shadow_mem != VK_NULL_HANDLE) vkFreeMemory(vk->device, p->shadow_mem, NULL);

    if (p->pbr_pipe != VK_NULL_HANDLE) vkDestroyPipeline(vk->device, p->pbr_pipe, NULL);
    if (p->shadow_pipe != VK_NULL_HANDLE) vkDestroyPipeline(vk->device, p->shadow_pipe, NULL);
    if (p->main_rp != VK_NULL_HANDLE) vkDestroyRenderPass(vk->device, p->main_rp, NULL);
    if (p->shadow_rp != VK_NULL_HANDLE) vkDestroyRenderPass(vk->device, p->shadow_rp, NULL);
    if (p->desc_pool != VK_NULL_HANDLE) vkDestroyDescriptorPool(vk->device, p->desc_pool, NULL);
    if (p->pbr_layout != VK_NULL_HANDLE) vkDestroyPipelineLayout(vk->device, p->pbr_layout, NULL);
    if (p->shadow_layout != VK_NULL_HANDLE) vkDestroyPipelineLayout(vk->device, p->shadow_layout, NULL);
    if (p->set2_layout != VK_NULL_HANDLE) vkDestroyDescriptorSetLayout(vk->device, p->set2_layout, NULL);
    if (p->set1_layout != VK_NULL_HANDLE) vkDestroyDescriptorSetLayout(vk->device, p->set1_layout, NULL);
    if (p->set0_layout != VK_NULL_HANDLE) vkDestroyDescriptorSetLayout(vk->device, p->set0_layout, NULL);
    if (p->submit_fence != VK_NULL_HANDLE) vkDestroyFence(vk->device, p->submit_fence, NULL);
    if (p->cmd_pool != VK_NULL_HANDLE) vkDestroyCommandPool(vk->device, p->cmd_pool, NULL);
    memset(p, 0, sizeof(*p));
}

rmj_result rmj_vk_pipeline_init(rmj_vk_backend* vk, const rmj_vk_pipeline_desc* desc) {
    if (!vk || !desc || desc->struct_size < sizeof(rmj_vk_pipeline_desc) ||
        !desc->vert_spv || !desc->frag_spv || !desc->shadow_vert_spv) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (vk->device == VK_NULL_HANDLE) return RMJ_ERR_INVALID_STATE;
    if (vk->caps.max_push_constant_size < sizeof(rmj_vk_object_pc)) return RMJ_ERR_CAPABILITY_MISSING;
    VkFormatProperties d32_props;
    vkGetPhysicalDeviceFormatProperties(vk->phys_device, VK_FORMAT_D32_SFLOAT, &d32_props);
    if ((d32_props.optimalTilingFeatures &
         (VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT)) !=
        (VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT)) {
        return RMJ_ERR_CAPABILITY_MISSING;
    }
    VkFilter shadow_filter = ((d32_props.optimalTilingFeatures &
                               VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT) != 0U)
        ? VK_FILTER_LINEAR : VK_FILTER_NEAREST;

    if (vk->pipe.ready) {
        (void)vkDeviceWaitIdle(vk->device);
        (void)rmj_vk_collect_retired(vk, UINT64_MAX);
        rmj_vk_pipeline_shutdown_internal(vk);
    }

    rmj_vk_pipeline_state* p = &vk->pipe;
    rmj_u32 w = desc->width ? desc->width : 1280U;
    rmj_u32 h = desc->height ? desc->height : 720U;
    rmj_u32 sres = desc->shadow_resolution ? desc->shadow_resolution : 1024U;
    if (sres < 256U) sres = 256U;
    if (sres > 4096U) sres = 4096U;
    if (sres > vk->caps.max_image_dim_2d) sres = vk->caps.max_image_dim_2d;
    if (w > vk->caps.max_image_dim_2d || h > vk->caps.max_image_dim_2d) return RMJ_ERR_INVALID_ARG;
    p->shadow_res = sres;

    VkPhysicalDeviceProperties props;
    vkGetPhysicalDeviceProperties(vk->phys_device, &props);
    p->min_ubo_align = props.limits.minUniformBufferOffsetAlignment ? props.limits.minUniformBufferOffsetAlignment : 256U;
    p->mat_stride = (VkDeviceSize)RMJ_ALIGN_UP(sizeof(rmj_vk_material_ubo), (rmj_usize)p->min_ubo_align);
    p->max_meshes = desc->max_gpu_meshes ? desc->max_gpu_meshes : 1024U;
    p->max_textures = desc->max_gpu_textures ? desc->max_gpu_textures : 1024U;
    rmj_usize mesh_bytes = 0U, tex_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)p->max_meshes, sizeof(rmj_vk_gpu_mesh), &mesh_bytes) ||
        !rmj_mul_size_checked((rmj_usize)p->max_textures, sizeof(rmj_vk_gpu_tex), &tex_bytes)) {
        return RMJ_ERR_CAPACITY;
    }

    rmj_handle_pool_desc hpd = RMJ_DESC_INIT(rmj_handle_pool_desc);
    hpd.alloc = vk->alloc;
    hpd.initial_capacity = p->max_meshes;
    hpd.tag = RMJ_MEM_RENDER;
    rmj_result r = rmj_handle_pool_init(&p->mesh_handles, &hpd);
    if (!rmj_result_is_ok(r)) return r;
    p->meshes = (rmj_vk_gpu_mesh*)rmj_alloc_aligned(
        vk->alloc, mesh_bytes,
        _Alignof(rmj_vk_gpu_mesh), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    if (!p->meshes) {
        rmj_handle_pool_destroy(&p->mesh_handles);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(p->meshes, 0, mesh_bytes);

    hpd.initial_capacity = p->max_textures;
    r = rmj_handle_pool_init(&p->tex_handles, &hpd);
    if (!rmj_result_is_ok(r)) goto fail;
    p->textures = (rmj_vk_gpu_tex*)rmj_alloc_aligned(
        vk->alloc, tex_bytes, _Alignof(rmj_vk_gpu_tex), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    if (!p->textures) { rmj_handle_pool_destroy(&p->tex_handles); goto fail; }
    memset(p->textures, 0, tex_bytes);

    VkCommandPoolCreateInfo cpci;
    memset(&cpci, 0, sizeof(cpci));
    cpci.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
    cpci.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    cpci.queueFamilyIndex = vk->graphics_family;
    if (vkCreateCommandPool(vk->device, &cpci, NULL, &p->cmd_pool) != VK_SUCCESS) goto fail;

    VkCommandBufferAllocateInfo cbai;
    memset(&cbai, 0, sizeof(cbai));
    cbai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
    cbai.commandPool = p->cmd_pool;
    cbai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    cbai.commandBufferCount = 1U;
    if (vkAllocateCommandBuffers(vk->device, &cbai, &p->cmd_buf) != VK_SUCCESS) goto fail;

    VkFenceCreateInfo fenci;
    memset(&fenci, 0, sizeof(fenci));
    fenci.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
    if (vkCreateFence(vk->device, &fenci, NULL, &p->submit_fence) != VK_SUCCESS) goto fail;

    /* Descriptor layouts: set 0 (FrameUBO + CSM), set 1 (MaterialUBO dynamic), set 2 (4 PBR samplers) */
    VkDescriptorSetLayoutBinding s0b[2];
    memset(s0b, 0, sizeof(s0b));
    s0b[0].binding = 0U;
    s0b[0].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
    s0b[0].descriptorCount = 1U;
    s0b[0].stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
    s0b[1].binding = 1U;
    s0b[1].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    s0b[1].descriptorCount = 1U;
    s0b[1].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
    VkDescriptorSetLayoutCreateInfo dsl0 = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
        .bindingCount = 2U, .pBindings = s0b
    };
    if (vkCreateDescriptorSetLayout(vk->device, &dsl0, NULL, &p->set0_layout) != VK_SUCCESS) goto fail;

    VkDescriptorSetLayoutBinding s1b = {
        .binding = 0U,
        .descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC,
        .descriptorCount = 1U,
        .stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT
    };
    VkDescriptorSetLayoutCreateInfo dsl1 = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
        .bindingCount = 1U, .pBindings = &s1b
    };
    if (vkCreateDescriptorSetLayout(vk->device, &dsl1, NULL, &p->set1_layout) != VK_SUCCESS) goto fail;

    VkDescriptorSetLayoutBinding s2b[4];
    memset(s2b, 0, sizeof(s2b));
    for (uint32_t b = 0U; b < 4U; ++b) {
        s2b[b].binding = b;
        s2b[b].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        s2b[b].descriptorCount = 1U;
        s2b[b].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
    }
    VkDescriptorSetLayoutCreateInfo dsl2 = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
        .bindingCount = 4U, .pBindings = s2b
    };
    if (vkCreateDescriptorSetLayout(vk->device, &dsl2, NULL, &p->set2_layout) != VK_SUCCESS) goto fail;

    VkDescriptorSetLayout set_layouts[3] = { p->set0_layout, p->set1_layout, p->set2_layout };
    VkPushConstantRange pbr_pcr = {
        .stageFlags = VK_SHADER_STAGE_VERTEX_BIT,
        .offset = 0U, .size = sizeof(rmj_vk_object_pc)
    };
    VkPipelineLayoutCreateInfo plci = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
        .setLayoutCount = 3U, .pSetLayouts = set_layouts,
        .pushConstantRangeCount = 1U, .pPushConstantRanges = &pbr_pcr
    };
    if (vkCreatePipelineLayout(vk->device, &plci, NULL, &p->pbr_layout) != VK_SUCCESS) goto fail;

    VkPushConstantRange sh_pcr = {
        .stageFlags = VK_SHADER_STAGE_VERTEX_BIT,
        .offset = 0U, .size = sizeof(rmj_mat4)
    };
    VkPipelineLayoutCreateInfo sh_plci = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
        .pushConstantRangeCount = 1U, .pPushConstantRanges = &sh_pcr
    };
    if (vkCreatePipelineLayout(vk->device, &sh_plci, NULL, &p->shadow_layout) != VK_SUCCESS) goto fail;

    /* Shadow RenderPass (standard-Z D32_SFLOAT) */
    VkAttachmentDescription sh_att = {
        .format = VK_FORMAT_D32_SFLOAT,
        .samples = VK_SAMPLE_COUNT_1_BIT,
        .loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR,
        .storeOp = VK_ATTACHMENT_STORE_OP_STORE,
        .stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE,
        .stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE,
        .initialLayout = VK_IMAGE_LAYOUT_UNDEFINED,
        .finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL
    };
    VkAttachmentReference sh_ref = { .attachment = 0U, .layout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL };
    VkSubpassDescription sh_sp = {
        .pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS,
        .pDepthStencilAttachment = &sh_ref
    };
    VkSubpassDependency sh_deps[2] = {
        {
            .srcSubpass = VK_SUBPASS_EXTERNAL, .dstSubpass = 0U,
            .srcStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
            .dstStageMask = VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT,
            .srcAccessMask = VK_ACCESS_SHADER_READ_BIT,
            .dstAccessMask = VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT
        },
        {
            .srcSubpass = 0U, .dstSubpass = VK_SUBPASS_EXTERNAL,
            .srcStageMask = VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT,
            .dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
            .srcAccessMask = VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
            .dstAccessMask = VK_ACCESS_SHADER_READ_BIT
        }
    };
    VkRenderPassCreateInfo sh_rpci = {
        .sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO,
        .attachmentCount = 1U, .pAttachments = &sh_att,
        .subpassCount = 1U, .pSubpasses = &sh_sp,
        .dependencyCount = 2U, .pDependencies = sh_deps
    };
    if (vkCreateRenderPass(vk->device, &sh_rpci, NULL, &p->shadow_rp) != VK_SUCCESS) goto fail;

    /* Main PBR RenderPass (RGBA8_UNORM + reverse-Z D32_SFLOAT) */
    VkAttachmentDescription m_atts[2] = {
        {
            .format = VK_FORMAT_R8G8B8A8_UNORM,
            .samples = VK_SAMPLE_COUNT_1_BIT,
            .loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR,
            .storeOp = VK_ATTACHMENT_STORE_OP_STORE,
            .stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE,
            .stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE,
            .initialLayout = VK_IMAGE_LAYOUT_UNDEFINED,
            .finalLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL
        },
        {
            .format = VK_FORMAT_D32_SFLOAT,
            .samples = VK_SAMPLE_COUNT_1_BIT,
            .loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR,
            .storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE,
            .stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE,
            .stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE,
            .initialLayout = VK_IMAGE_LAYOUT_UNDEFINED,
            .finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL
        }
    };
    VkAttachmentReference c_ref = { .attachment = 0U, .layout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL };
    VkAttachmentReference d_ref = { .attachment = 1U, .layout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL };
    VkSubpassDescription m_sp = {
        .pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS,
        .colorAttachmentCount = 1U, .pColorAttachments = &c_ref,
        .pDepthStencilAttachment = &d_ref
    };
    VkSubpassDependency m_deps[2] = {
        {
            .srcSubpass = VK_SUBPASS_EXTERNAL, .dstSubpass = 0U,
            .srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT |
                            VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT |
                            VK_PIPELINE_STAGE_TRANSFER_BIT,
            .dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT |
                            VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT |
                            VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
            .srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT |
                             VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT |
                             VK_ACCESS_TRANSFER_READ_BIT,
            .dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT |
                             VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT |
                             VK_ACCESS_SHADER_READ_BIT
        },
        {
            .srcSubpass = 0U, .dstSubpass = VK_SUBPASS_EXTERNAL,
            .srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
            .dstStageMask = VK_PIPELINE_STAGE_TRANSFER_BIT,
            .srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,
            .dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT
        }
    };
    VkRenderPassCreateInfo m_rpci = {
        .sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO,
        .attachmentCount = 2U, .pAttachments = m_atts,
        .subpassCount = 1U, .pSubpasses = &m_sp,
        .dependencyCount = 2U, .pDependencies = m_deps
    };
    if (vkCreateRenderPass(vk->device, &m_rpci, NULL, &p->main_rp) != VK_SUCCESS) goto fail;

    /* Shadow map image array (4 cascades) + per-layer framebuffers + PCF sampler */
    if (!rmj_result_is_ok(create_image_2d(
            vk, sres, sres, RMJ_RENDER_MAX_CSM_CASCADES, VK_FORMAT_D32_SFLOAT,
            VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
            &p->shadow_img, &p->shadow_mem))) goto fail;

    VkImageViewCreateInfo siv;
    memset(&siv, 0, sizeof(siv));
    siv.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    siv.image = p->shadow_img;
    siv.viewType = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
    siv.format = VK_FORMAT_D32_SFLOAT;
    siv.subresourceRange.aspectMask = VK_IMAGE_ASPECT_DEPTH_BIT;
    siv.subresourceRange.levelCount = 1U;
    siv.subresourceRange.layerCount = RMJ_RENDER_MAX_CSM_CASCADES;
    if (vkCreateImageView(vk->device, &siv, NULL, &p->shadow_array_view) != VK_SUCCESS) goto fail;

    for (rmj_u32 c = 0U; c < RMJ_RENDER_MAX_CSM_CASCADES; ++c) {
        siv.viewType = VK_IMAGE_VIEW_TYPE_2D;
        siv.subresourceRange.baseArrayLayer = c;
        siv.subresourceRange.layerCount = 1U;
        if (vkCreateImageView(vk->device, &siv, NULL, &p->shadow_layer_views[c]) != VK_SUCCESS) goto fail;
        VkFramebufferCreateInfo sfci = {
            .sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO,
            .renderPass = p->shadow_rp,
            .attachmentCount = 1U, .pAttachments = &p->shadow_layer_views[c],
            .width = sres, .height = sres, .layers = 1U
        };
        if (vkCreateFramebuffer(vk->device, &sfci, NULL, &p->shadow_fbs[c]) != VK_SUCCESS) goto fail;
    }

    VkSamplerCreateInfo smci;
    memset(&smci, 0, sizeof(smci));
    smci.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    smci.magFilter = shadow_filter;
    smci.minFilter = shadow_filter;
    smci.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_BORDER;
    smci.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_BORDER;
    smci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_BORDER;
    smci.borderColor = VK_BORDER_COLOR_FLOAT_OPAQUE_WHITE;
    smci.compareEnable = VK_TRUE;
    smci.compareOp = VK_COMPARE_OP_LESS_OR_EQUAL;
    smci.maxLod = 1.0f;
    if (vkCreateSampler(vk->device, &smci, NULL, &p->shadow_sampler) != VK_SUCCESS) goto fail;

    if (!rmj_result_is_ok(create_offscreen_targets(vk, w, h))) goto fail;

    /* Create shader modules & pipelines */
    VkShaderModule vmod = VK_NULL_HANDLE, fmod = VK_NULL_HANDLE, smod = VK_NULL_HANDLE;
    if (!rmj_result_is_ok(create_shader_module(vk, desc->vert_spv, desc->vert_spv_size, &vmod)) ||
        !rmj_result_is_ok(create_shader_module(vk, desc->frag_spv, desc->frag_spv_size, &fmod)) ||
        !rmj_result_is_ok(create_shader_module(vk, desc->shadow_vert_spv, desc->shadow_vert_spv_size, &smod))) {
        if (vmod) vkDestroyShaderModule(vk->device, vmod, NULL);
        if (fmod) vkDestroyShaderModule(vk->device, fmod, NULL);
        if (smod) vkDestroyShaderModule(vk->device, smod, NULL);
        goto fail;
    }

    VkVertexInputBindingDescription vbind = {
        .binding = 0U, .stride = sizeof(rmj_vertex), .inputRate = VK_VERTEX_INPUT_RATE_VERTEX
    };
    VkVertexInputAttributeDescription vattrs[6] = {
        { 0U, 0U, VK_FORMAT_R32G32B32_SFLOAT,    (uint32_t)offsetof(rmj_vertex, pos) },
        { 1U, 0U, VK_FORMAT_R32G32B32_SFLOAT,    (uint32_t)offsetof(rmj_vertex, normal) },
        { 2U, 0U, VK_FORMAT_R32G32B32A32_SFLOAT, (uint32_t)offsetof(rmj_vertex, tangent) },
        { 3U, 0U, VK_FORMAT_R32G32_SFLOAT,       (uint32_t)offsetof(rmj_vertex, uv) },
        { 4U, 0U, VK_FORMAT_R32G32_SFLOAT,       (uint32_t)offsetof(rmj_vertex, uv1) },
        { 5U, 0U, VK_FORMAT_R32G32B32A32_SFLOAT, (uint32_t)offsetof(rmj_vertex, color) }
    };
    VkPipelineVertexInputStateCreateInfo pbr_vi = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO,
        .vertexBindingDescriptionCount = 1U, .pVertexBindingDescriptions = &vbind,
        .vertexAttributeDescriptionCount = 6U, .pVertexAttributeDescriptions = vattrs
    };
    VkPipelineVertexInputStateCreateInfo sh_vi = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO,
        .vertexBindingDescriptionCount = 1U, .pVertexBindingDescriptions = &vbind,
        .vertexAttributeDescriptionCount = 1U, .pVertexAttributeDescriptions = &vattrs[0]
    };
    VkPipelineInputAssemblyStateCreateInfo ia = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO,
        .topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST
    };
    VkDynamicState dyn_states[2] = { VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR };
    VkPipelineDynamicStateCreateInfo dyn = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO,
        .dynamicStateCount = 2U, .pDynamicStates = dyn_states
    };
    VkPipelineViewportStateCreateInfo vp = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO,
        .viewportCount = 1U, .scissorCount = 1U
    };
    VkPipelineMultisampleStateCreateInfo ms = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO,
        .rasterizationSamples = VK_SAMPLE_COUNT_1_BIT
    };

    /* Shadow pipeline (standard-Z LESS_OR_EQUAL, depth bias against acne) */
    VkPipelineShaderStageCreateInfo sh_stage = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
        .stage = VK_SHADER_STAGE_VERTEX_BIT, .module = smod, .pName = "main"
    };
    VkPipelineRasterizationStateCreateInfo sh_rs = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO,
        .polygonMode = VK_POLYGON_MODE_FILL,
        .cullMode = VK_CULL_MODE_NONE, /* double-sided shadow casting supports single-sided planes cleanly */
        .frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE,
        .depthBiasEnable = VK_TRUE,
        .depthBiasConstantFactor = 1.5f,
        .depthBiasSlopeFactor = 1.75f,
        .lineWidth = 1.0f
    };
    VkPipelineDepthStencilStateCreateInfo sh_ds = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO,
        .depthTestEnable = VK_TRUE,
        .depthWriteEnable = VK_TRUE,
        .depthCompareOp = VK_COMPARE_OP_LESS_OR_EQUAL
    };
    VkGraphicsPipelineCreateInfo sh_gpci = {
        .sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO,
        .stageCount = 1U, .pStages = &sh_stage,
        .pVertexInputState = &sh_vi,
        .pInputAssemblyState = &ia,
        .pViewportState = &vp,
        .pRasterizationState = &sh_rs,
        .pMultisampleState = &ms,
        .pDepthStencilState = &sh_ds,
        .pDynamicState = &dyn,
        .layout = p->shadow_layout,
        .renderPass = p->shadow_rp
    };
    VkResult vr = vkCreateGraphicsPipelines(vk->device, VK_NULL_HANDLE, 1U, &sh_gpci, NULL, &p->shadow_pipe);

    /* Main PBR pipeline (reverse-Z GREATER_OR_EQUAL) */
    VkPipelineShaderStageCreateInfo pbr_stages[2] = {
        { .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
          .stage = VK_SHADER_STAGE_VERTEX_BIT, .module = vmod, .pName = "main" },
        { .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
          .stage = VK_SHADER_STAGE_FRAGMENT_BIT, .module = fmod, .pName = "main" }
    };
    VkPipelineRasterizationStateCreateInfo pbr_rs = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO,
        .polygonMode = VK_POLYGON_MODE_FILL,
        .cullMode = VK_CULL_MODE_BACK_BIT,
        .frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE,
        .lineWidth = 1.0f
    };
    VkPipelineDepthStencilStateCreateInfo pbr_ds = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO,
        .depthTestEnable = VK_TRUE,
        .depthWriteEnable = VK_TRUE,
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
    VkGraphicsPipelineCreateInfo pbr_gpci = {
        .sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO,
        .stageCount = 2U, .pStages = pbr_stages,
        .pVertexInputState = &pbr_vi,
        .pInputAssemblyState = &ia,
        .pViewportState = &vp,
        .pRasterizationState = &pbr_rs,
        .pMultisampleState = &ms,
        .pDepthStencilState = &pbr_ds,
        .pColorBlendState = &cb,
        .pDynamicState = &dyn,
        .layout = p->pbr_layout,
        .renderPass = p->main_rp
    };
    VkResult vr2 = vkCreateGraphicsPipelines(vk->device, VK_NULL_HANDLE, 1U, &pbr_gpci, NULL, &p->pbr_pipe);
    vkDestroyShaderModule(vk->device, vmod, NULL);
    vkDestroyShaderModule(vk->device, fmod, NULL);
    vkDestroyShaderModule(vk->device, smod, NULL);
    if (vr != VK_SUCCESS || vr2 != VK_SUCCESS) goto fail;

    /* Uniform buffers & Descriptor Pool/Sets */
    if (!rmj_result_is_ok(create_buffer(
            vk, sizeof(rmj_vk_frame_ubo), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
            &p->frame_ubo_buf, &p->frame_ubo_mem))) goto fail;
    if (vkMapMemory(vk->device, p->frame_ubo_mem, 0, sizeof(rmj_vk_frame_ubo), 0, &p->frame_ubo_mapped) != VK_SUCCESS) goto fail;

    VkDescriptorPoolSize pool_sizes[3] = {
        { VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1U },
        { VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 5U },
        { VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, 1U }
    };
    VkDescriptorPoolCreateInfo dpci = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
        .maxSets = 3U, .poolSizeCount = 3U, .pPoolSizes = pool_sizes
    };
    if (vkCreateDescriptorPool(vk->device, &dpci, NULL, &p->desc_pool) != VK_SUCCESS) goto fail;

    VkDescriptorSetAllocateInfo dsai = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
        .descriptorPool = p->desc_pool,
        .descriptorSetCount = 3U, .pSetLayouts = set_layouts
    };
    VkDescriptorSet sets[3] = { VK_NULL_HANDLE, VK_NULL_HANDLE, VK_NULL_HANDLE };
    if (vkAllocateDescriptorSets(vk->device, &dsai, sets) != VK_SUCCESS) goto fail;
    p->set0 = sets[0];
    p->set1 = sets[1];
    p->set2_default = sets[2];

    VkDescriptorBufferInfo fbi = { .buffer = p->frame_ubo_buf, .offset = 0, .range = sizeof(rmj_vk_frame_ubo) };
    VkDescriptorImageInfo sii = {
        .sampler = p->shadow_sampler, .imageView = p->shadow_array_view,
        .imageLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL
    };
    VkWriteDescriptorSet writes[2];
    memset(writes, 0, sizeof(writes));
    writes[0].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    writes[0].dstSet = p->set0; writes[0].dstBinding = 0U; writes[0].descriptorCount = 1U;
    writes[0].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER; writes[0].pBufferInfo = &fbi;
    writes[1].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    writes[1].dstSet = p->set0; writes[1].dstBinding = 1U; writes[1].descriptorCount = 1U;
    writes[1].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER; writes[1].pImageInfo = &sii;
    vkUpdateDescriptorSets(vk->device, 2U, writes, 0U, NULL);

    if (!rmj_result_is_ok(ensure_mat_ubo_capacity(vk, 64U))) goto fail;
    if (!rmj_result_is_ok(ensure_tex_desc_pool(vk, 256U))) goto fail;

    /* Create 1x1 default fallback textures (white sRGB, white UNORM, flat normal UNORM) */
    {
        rmj_u8 px_white[4]  = { 255U, 255U, 255U, 255U };
        rmj_u8 px_normal[4] = { 128U, 128U, 255U, 255U };
        rmj_texture_payload t_ws = { px_white, 1U, 1U, true };
        rmj_texture_payload t_wu = { px_white, 1U, 1U, false };
        rmj_texture_payload t_nu = { px_normal, 1U, 1U, false };
        if (!rmj_result_is_ok(upload_texture_internal(vk, &t_ws, &p->default_white_srgb)) ||
            !rmj_result_is_ok(upload_texture_internal(vk, &t_wu, &p->default_white_unorm)) ||
            !rmj_result_is_ok(upload_texture_internal(vk, &t_nu, &p->default_normal_unorm))) {
            goto fail;
        }
        const rmj_vk_gpu_tex* g_ws = &p->textures[p->default_white_srgb.handle.index];
        const rmj_vk_gpu_tex* g_wu = &p->textures[p->default_white_unorm.handle.index];
        const rmj_vk_gpu_tex* g_nu = &p->textures[p->default_normal_unorm.handle.index];
        VkDescriptorImageInfo dii[4] = {
            { g_ws->sampler, g_ws->view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL },
            { g_nu->sampler, g_nu->view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL },
            { g_wu->sampler, g_wu->view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL },
            { g_ws->sampler, g_ws->view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL }
        };
        VkWriteDescriptorSet dw[4];
        memset(dw, 0, sizeof(dw));
        for (uint32_t b = 0U; b < 4U; ++b) {
            dw[b].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            dw[b].dstSet = p->set2_default;
            dw[b].dstBinding = b;
            dw[b].descriptorCount = 1U;
            dw[b].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            dw[b].pImageInfo = &dii[b];
        }
        vkUpdateDescriptorSets(vk->device, 4U, dw, 0U, NULL);
    }

    /* Transition all CSM array layers into DEPTH_STENCIL_READ_ONLY_OPTIMAL so set0 matches even if cascade_count < 4 */
    {
        VkCommandBuffer cmd = p->cmd_buf;
        (void)vkResetCommandBuffer(cmd, 0U);
        VkCommandBufferBeginInfo cbi = {
            .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
            .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
        };
        if (vkBeginCommandBuffer(cmd, &cbi) != VK_SUCCESS) goto fail;
        VkImageMemoryBarrier imb;
        memset(&imb, 0, sizeof(imb));
        imb.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
        imb.srcAccessMask = 0U;
        imb.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        imb.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        imb.newLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL;
        imb.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        imb.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        imb.image = p->shadow_img;
        imb.subresourceRange.aspectMask = VK_IMAGE_ASPECT_DEPTH_BIT;
        imb.subresourceRange.levelCount = 1U;
        imb.subresourceRange.layerCount = RMJ_RENDER_MAX_CSM_CASCADES;
        vkCmdPipelineBarrier(cmd,
                             VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                             VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                             0U, 0U, NULL, 0U, NULL, 1U, &imb);
        if (vkEndCommandBuffer(cmd) != VK_SUCCESS) goto fail;
        if (!rmj_result_is_ok(submit_and_wait(vk, cmd))) goto fail;
    }

    p->ready = true;
    RMJ_LOGI("vulkan", "Offscreen PBR+CSM pipeline ready (%ux%u, shadow=%ux%ux4, mat_stride=%llu)",
             p->width, p->height, p->shadow_res, p->shadow_res, (unsigned long long)p->mat_stride);
    return RMJ_OK;

fail:
    rmj_vk_pipeline_shutdown_internal(vk);
    return RMJ_ERR_INTERNAL;
}

rmj_result rmj_vk_pipeline_resize(rmj_vk_backend* vk, rmj_u32 width, rmj_u32 height) {
    if (!vk || width == 0U || height == 0U) return RMJ_ERR_INVALID_ARG;
    if (!vk->pipe.ready) return RMJ_ERR_INVALID_STATE;
    if (width > vk->caps.max_image_dim_2d || height > vk->caps.max_image_dim_2d) return RMJ_ERR_INVALID_ARG;
    if (vk->pipe.width == width && vk->pipe.height == height) return RMJ_OK;
    (void)vkDeviceWaitIdle(vk->device);
    destroy_offscreen_targets(vk);
    return create_offscreen_targets(vk, width, height);
}

rmj_result rmj_vk_upload_mesh(rmj_vk_backend* vk, const rmj_mesh_payload* mesh, rmj_vk_mesh_h* out_handle) {
    if (!vk || !mesh || !out_handle || !mesh->vertices || !mesh->indices ||
        mesh->vertex_count == 0U || mesh->index_count == 0U || (mesh->index_count % 3U) != 0U) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_handle = RMJ_VK_MESH_H_INVALID;
    if (!vk->pipe.ready) return RMJ_ERR_INVALID_STATE;
    if (rmj_handle_pool_live_count(&vk->pipe.mesh_handles) >= vk->pipe.max_meshes) return RMJ_ERR_CAPACITY;

    rmj_usize vb_sz = 0U, ib_sz = 0U;
    if (!rmj_mul_size_checked((rmj_usize)mesh->vertex_count, sizeof(rmj_vertex), &vb_sz) ||
        !rmj_mul_size_checked((rmj_usize)mesh->index_count, sizeof(rmj_u32), &ib_sz)) {
        return RMJ_ERR_CAPACITY;
    }
    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&vk->pipe.mesh_handles, &h);
    if (!rmj_result_is_ok(r) || h.index >= vk->pipe.max_meshes) {
        if (rmj_result_is_ok(r)) (void)rmj_handle_pool_free(&vk->pipe.mesh_handles, h);
        return rmj_result_is_ok(r) ? RMJ_ERR_CAPACITY : r;
    }

    VkBuffer stg_v = VK_NULL_HANDLE, stg_i = VK_NULL_HANDLE, vbo = VK_NULL_HANDLE, ibo = VK_NULL_HANDLE;
    VkDeviceMemory sm_v = VK_NULL_HANDLE, sm_i = VK_NULL_HANDLE, vm = VK_NULL_HANDLE, im = VK_NULL_HANDLE;
    void* ptr = NULL;

    r = create_buffer(vk, (VkDeviceSize)vb_sz, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                      VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, &stg_v, &sm_v);
    if (!rmj_result_is_ok(r)) goto cleanup;
    r = create_buffer(vk, (VkDeviceSize)ib_sz, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                      VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, &stg_i, &sm_i);
    if (!rmj_result_is_ok(r)) goto cleanup;
    if (vkMapMemory(vk->device, sm_v, 0, (VkDeviceSize)vb_sz, 0, &ptr) != VK_SUCCESS) { r = RMJ_ERR_INTERNAL; goto cleanup; }
    memcpy(ptr, mesh->vertices, vb_sz);
    vkUnmapMemory(vk->device, sm_v);
    if (vkMapMemory(vk->device, sm_i, 0, (VkDeviceSize)ib_sz, 0, &ptr) != VK_SUCCESS) { r = RMJ_ERR_INTERNAL; goto cleanup; }
    memcpy(ptr, mesh->indices, ib_sz);
    vkUnmapMemory(vk->device, sm_i);

    r = create_buffer(vk, (VkDeviceSize)vb_sz,
                      VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                      VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, &vbo, &vm);
    if (!rmj_result_is_ok(r)) goto cleanup;
    r = create_buffer(vk, (VkDeviceSize)ib_sz,
                      VK_BUFFER_USAGE_INDEX_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                      VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, &ibo, &im);
    if (!rmj_result_is_ok(r)) goto cleanup;

    VkCommandBuffer cmd = vk->pipe.cmd_buf;
    (void)vkResetCommandBuffer(cmd, 0U);
    VkCommandBufferBeginInfo cbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    if (vkBeginCommandBuffer(cmd, &cbi) != VK_SUCCESS) { r = RMJ_ERR_INTERNAL; goto cleanup; }
    VkBufferCopy vc = { 0, 0, (VkDeviceSize)vb_sz };
    VkBufferCopy ic = { 0, 0, (VkDeviceSize)ib_sz };
    vkCmdCopyBuffer(cmd, stg_v, vbo, 1U, &vc);
    vkCmdCopyBuffer(cmd, stg_i, ibo, 1U, &ic);
    if (vkEndCommandBuffer(cmd) != VK_SUCCESS) { r = RMJ_ERR_INTERNAL; goto cleanup; }
    r = submit_and_wait(vk, cmd);
    if (!rmj_result_is_ok(r)) goto cleanup;

    vkDestroyBuffer(vk->device, stg_v, NULL); vkFreeMemory(vk->device, sm_v, NULL);
    vkDestroyBuffer(vk->device, stg_i, NULL); vkFreeMemory(vk->device, sm_i, NULL);

    vk->pipe.meshes[h.index] = (rmj_vk_gpu_mesh){
        .vbo = vbo, .vbo_mem = vm, .ibo = ibo, .ibo_mem = im,
        .vertex_count = mesh->vertex_count, .index_count = mesh->index_count, .active = true
    };
    out_handle->handle = h;
    return RMJ_OK;

cleanup:
    if (stg_v) vkDestroyBuffer(vk->device, stg_v, NULL);
    if (sm_v) vkFreeMemory(vk->device, sm_v, NULL);
    if (stg_i) vkDestroyBuffer(vk->device, stg_i, NULL);
    if (sm_i) vkFreeMemory(vk->device, sm_i, NULL);
    if (vbo) vkDestroyBuffer(vk->device, vbo, NULL);
    if (vm) vkFreeMemory(vk->device, vm, NULL);
    if (ibo) vkDestroyBuffer(vk->device, ibo, NULL);
    if (im) vkFreeMemory(vk->device, im, NULL);
    (void)rmj_handle_pool_free(&vk->pipe.mesh_handles, h);
    return r;
}

rmj_result rmj_vk_destroy_mesh(rmj_vk_backend* vk, rmj_vk_mesh_h handle) {
    if (!vk || !vk->pipe.ready) return vk ? RMJ_ERR_INVALID_STATE : RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&vk->pipe.mesh_handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    rmj_vk_gpu_mesh* gm = &vk->pipe.meshes[handle.handle.index];
    if (!gm->active) return RMJ_ERR_STALE_HANDLE;

    rmj_vk_retired_mesh* rm = (rmj_vk_retired_mesh*)rmj_alloc_aligned(
        vk->alloc, sizeof(rmj_vk_retired_mesh), _Alignof(rmj_vk_retired_mesh),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    if (rm) {
        *rm = (rmj_vk_retired_mesh){
            .device = vk->device, .vbo = gm->vbo, .vbo_mem = gm->vbo_mem,
            .ibo = gm->ibo, .ibo_mem = gm->ibo_mem, .alloc = vk->alloc
        };
        if (!rmj_result_is_ok(rmj_vk_defer_retire(vk, vk->next_timeline_value, retire_gpu_mesh_cb, rm, NULL))) {
            (void)vkDeviceWaitIdle(vk->device);
            retire_gpu_mesh_cb(rm, NULL);
        }
    } else {
        (void)vkDeviceWaitIdle(vk->device);
        if (gm->vbo != VK_NULL_HANDLE) vkDestroyBuffer(vk->device, gm->vbo, NULL);
        if (gm->vbo_mem != VK_NULL_HANDLE) vkFreeMemory(vk->device, gm->vbo_mem, NULL);
        if (gm->ibo != VK_NULL_HANDLE) vkDestroyBuffer(vk->device, gm->ibo, NULL);
        if (gm->ibo_mem != VK_NULL_HANDLE) vkFreeMemory(vk->device, gm->ibo_mem, NULL);
    }
    memset(gm, 0, sizeof(*gm));
    return rmj_handle_pool_free(&vk->pipe.mesh_handles, handle.handle);
}

rmj_result rmj_vk_upload_texture(rmj_vk_backend* vk, const rmj_texture_payload* tex, rmj_vk_tex_h* out_handle) {
    if (!vk || !vk->pipe.ready) return vk ? RMJ_ERR_INVALID_STATE : RMJ_ERR_INVALID_ARG;
    return upload_texture_internal(vk, tex, out_handle);
}

rmj_result rmj_vk_destroy_texture(rmj_vk_backend* vk, rmj_vk_tex_h handle) {
    if (!vk || !vk->pipe.ready) return vk ? RMJ_ERR_INVALID_STATE : RMJ_ERR_INVALID_ARG;
    if (rmj_handle_eq(handle.handle, vk->pipe.default_white_srgb.handle) ||
        rmj_handle_eq(handle.handle, vk->pipe.default_white_unorm.handle) ||
        rmj_handle_eq(handle.handle, vk->pipe.default_normal_unorm.handle)) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_result vr = rmj_handle_pool_validate(&vk->pipe.tex_handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    rmj_vk_gpu_tex* gt = &vk->pipe.textures[handle.handle.index];
    if (!gt->active) return RMJ_ERR_STALE_HANDLE;

    rmj_vk_retired_tex* rt = (rmj_vk_retired_tex*)rmj_alloc_aligned(
        vk->alloc, sizeof(rmj_vk_retired_tex), _Alignof(rmj_vk_retired_tex),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    if (rt) {
        *rt = (rmj_vk_retired_tex){
            .device = vk->device, .img = gt->img, .mem = gt->mem,
            .view = gt->view, .sampler = gt->sampler, .alloc = vk->alloc
        };
        if (!rmj_result_is_ok(rmj_vk_defer_retire(vk, vk->next_timeline_value, retire_gpu_tex_cb, rt, NULL))) {
            (void)vkDeviceWaitIdle(vk->device);
            retire_gpu_tex_cb(rt, NULL);
        }
    } else {
        (void)vkDeviceWaitIdle(vk->device);
        if (gt->sampler != VK_NULL_HANDLE) vkDestroySampler(vk->device, gt->sampler, NULL);
        if (gt->view != VK_NULL_HANDLE) vkDestroyImageView(vk->device, gt->view, NULL);
        if (gt->img != VK_NULL_HANDLE) vkDestroyImage(vk->device, gt->img, NULL);
        if (gt->mem != VK_NULL_HANDLE) vkFreeMemory(vk->device, gt->mem, NULL);
    }
    memset(gt, 0, sizeof(*gt));
    return rmj_handle_pool_free(&vk->pipe.tex_handles, handle.handle);
}

static const rmj_vk_gpu_tex* resolve_tex_or_fallback(const rmj_vk_pipeline_state* p,
                                                     rmj_vk_tex_h req,
                                                     rmj_vk_tex_h fallback,
                                                     bool* out_custom) {
    if (rmj_result_is_ok(rmj_handle_pool_validate(&p->tex_handles, req.handle)) &&
        p->textures[req.handle.index].active) {
        if (out_custom) *out_custom = true;
        return &p->textures[req.handle.index];
    }
    return &p->textures[fallback.handle.index];
}

rmj_result rmj_vk_render_offscreen_textured(
    rmj_vk_backend* vk,
    const rmj_render_snapshot* snap,
    const rmj_vk_mesh_h* draw_meshes,
    const rmj_vk_material_ubo* draw_materials,
    const rmj_vk_material_textures* draw_textures,
    rmj_u32 draw_count,
    rmj_vec3 sun_dir,
    rmj_f32 sun_intensity,
    rmj_vec3 sun_color,
    rmj_f32 exposure,
    rmj_u8* out_rgba8,
    rmj_usize out_rgba_bytes
) {
    if (!vk || !snap || (draw_count > 0U && (!draw_meshes || !draw_materials || !snap->draws))) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!vk->pipe.ready || vk->pipe.main_fb == VK_NULL_HANDLE) return RMJ_ERR_INVALID_STATE;
    if (draw_count > snap->draw_count) return RMJ_ERR_INVALID_ARG;
    rmj_vk_pipeline_state* p = &vk->pipe;
    if (out_rgba8 && out_rgba_bytes < (rmj_usize)p->readback_bytes) return RMJ_ERR_INVALID_ARG;

    rmj_result r = ensure_mat_ubo_capacity(vk, draw_count ? draw_count : 1U);
    if (!rmj_result_is_ok(r)) return r;
    if (draw_textures && draw_count > 0U) {
        r = ensure_tex_desc_pool(vk, draw_count);
        if (!rmj_result_is_ok(r)) return r;
    }

    /* Populate FrameUBO + MaterialUBO + per-draw set2 texture descriptor sets */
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
    for (rmj_u32 c = 0U; c < ccount; ++c) {
        fubo.csm_vp[c] = snap->cascades[c].light_vp;
    }
    fubo.csm_splits = rmj_v4(
        snap->cascades[0].split_depth, snap->cascades[1].split_depth,
        snap->cascades[2].split_depth, snap->cascades[3].split_depth);
    fubo.params = rmj_v4((rmj_f32)ccount, 1.0f / (rmj_f32)p->shadow_res, 0.002f, 0.0f);
    memcpy(p->frame_ubo_mapped, &fubo, sizeof(fubo));

    for (rmj_u32 i = 0U; i < draw_count; ++i) {
        rmj_u8* dst = (rmj_u8*)p->mat_ubo_mapped + (rmj_usize)i * (rmj_usize)p->mat_stride;
        memcpy(dst, &draw_materials[i], sizeof(rmj_vk_material_ubo));
    }

    if (draw_textures) {
        for (rmj_u32 i = 0U; i < draw_count; ++i) {
            bool any_custom = false;
            const rmj_vk_gpu_tex* t0 = resolve_tex_or_fallback(p, draw_textures[i].albedo,   p->default_white_srgb,   &any_custom);
            const rmj_vk_gpu_tex* t1 = resolve_tex_or_fallback(p, draw_textures[i].normal,   p->default_normal_unorm, &any_custom);
            const rmj_vk_gpu_tex* t2 = resolve_tex_or_fallback(p, draw_textures[i].mr,       p->default_white_unorm,  &any_custom);
            const rmj_vk_gpu_tex* t3 = resolve_tex_or_fallback(p, draw_textures[i].emissive, p->default_white_srgb,   &any_custom);
            if (!any_custom) continue;
            VkDescriptorImageInfo ii[4] = {
                { t0->sampler, t0->view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL },
                { t1->sampler, t1->view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL },
                { t2->sampler, t2->view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL },
                { t3->sampler, t3->view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL }
            };
            VkWriteDescriptorSet dw[4];
            memset(dw, 0, sizeof(dw));
            for (uint32_t b = 0U; b < 4U; ++b) {
                dw[b].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
                dw[b].dstSet = p->tex_desc_sets[i];
                dw[b].dstBinding = b;
                dw[b].descriptorCount = 1U;
                dw[b].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
                dw[b].pImageInfo = &ii[b];
            }
            vkUpdateDescriptorSets(vk->device, 4U, dw, 0U, NULL);
        }
    }

    VkCommandBuffer cmd = p->cmd_buf;
    (void)vkResetCommandBuffer(cmd, 0U);
    VkCommandBufferBeginInfo cbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    if (vkBeginCommandBuffer(cmd, &cbi) != VK_SUCCESS) return RMJ_ERR_INTERNAL;

    /* Pass 1: CSM Shadow Maps (standard-Z D32_SFLOAT) */
    VkViewport sh_vp = { 0.0f, 0.0f, (float)p->shadow_res, (float)p->shadow_res, 0.0f, 1.0f };
    VkRect2D sh_sc = { { 0, 0 }, { p->shadow_res, p->shadow_res } };
    VkClearValue sh_clr;
    sh_clr.depthStencil.depth = 1.0f;
    sh_clr.depthStencil.stencil = 0U;
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p->shadow_pipe);
    vkCmdSetViewport(cmd, 0U, 1U, &sh_vp);
    vkCmdSetScissor(cmd, 0U, 1U, &sh_sc);

    for (rmj_u32 c = 0U; c < ccount; ++c) {
        VkRenderPassBeginInfo rpbi = {
            .sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO,
            .renderPass = p->shadow_rp,
            .framebuffer = p->shadow_fbs[c],
            .renderArea = sh_sc,
            .clearValueCount = 1U, .pClearValues = &sh_clr
        };
        vkCmdBeginRenderPass(cmd, &rpbi, VK_SUBPASS_CONTENTS_INLINE);
        for (rmj_u32 i = 0U; i < draw_count; ++i) {
            if (!snap->draws[i].casts_shadow) continue;
            if (!rmj_result_is_ok(rmj_handle_pool_validate(&p->mesh_handles, draw_meshes[i].handle))) continue;
            const rmj_vk_gpu_mesh* gm = &p->meshes[draw_meshes[i].handle.index];
            if (!gm->active) continue;
            rmj_mat4 light_mvp = rmj_mat4_mul(snap->cascades[c].light_vp, snap->draws[i].world);
            VkDeviceSize off = 0;
            vkCmdPushConstants(cmd, p->shadow_layout, VK_SHADER_STAGE_VERTEX_BIT, 0U, sizeof(light_mvp), &light_mvp);
            vkCmdBindVertexBuffers(cmd, 0U, 1U, &gm->vbo, &off);
            vkCmdBindIndexBuffer(cmd, gm->ibo, 0, VK_INDEX_TYPE_UINT32);
            vkCmdDrawIndexed(cmd, gm->index_count, 1U, 0U, 0, 0U);
        }
        vkCmdEndRenderPass(cmd);
    }

    /* Pass 2: Main Offscreen PBR Pass (reverse-Z depth, negative-height viewport keeps +Y up & CCW front faces) */
    VkClearValue m_clr[2];
    m_clr[0].color.float32[0] = 0.08f;
    m_clr[0].color.float32[1] = 0.11f;
    m_clr[0].color.float32[2] = 0.16f;
    m_clr[0].color.float32[3] = 1.0f;
    m_clr[1].depthStencil.depth = 0.0f; /* reverse-Z far plane clear */
    m_clr[1].depthStencil.stencil = 0U;

    VkRect2D m_sc = { { 0, 0 }, { p->width, p->height } };
    VkRenderPassBeginInfo m_rpbi = {
        .sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO,
        .renderPass = p->main_rp,
        .framebuffer = p->main_fb,
        .renderArea = m_sc,
        .clearValueCount = 2U, .pClearValues = m_clr
    };
    vkCmdBeginRenderPass(cmd, &m_rpbi, VK_SUBPASS_CONTENTS_INLINE);
    VkViewport m_vp = { 0.0f, (float)p->height, (float)p->width, -(float)p->height, 0.0f, 1.0f };
    vkCmdSetViewport(cmd, 0U, 1U, &m_vp);
    vkCmdSetScissor(cmd, 0U, 1U, &m_sc);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p->pbr_pipe);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p->pbr_layout, 0U, 1U, &p->set0, 0U, NULL);

    for (rmj_u32 i = 0U; i < draw_count; ++i) {
        if (!rmj_result_is_ok(rmj_handle_pool_validate(&p->mesh_handles, draw_meshes[i].handle))) continue;
        const rmj_vk_gpu_mesh* gm = &p->meshes[draw_meshes[i].handle.index];
        if (!gm->active) continue;
        uint32_t dyn_off = (uint32_t)((VkDeviceSize)i * p->mat_stride);
        rmj_vk_object_pc pc = {
            .world = snap->draws[i].world,
            .normal_mat = snap->draws[i].normal_mat
        };
        VkDescriptorSet s2 = p->set2_default;
        if (draw_textures) {
            bool any_custom = false;
            (void)resolve_tex_or_fallback(p, draw_textures[i].albedo,   p->default_white_srgb,   &any_custom);
            (void)resolve_tex_or_fallback(p, draw_textures[i].normal,   p->default_normal_unorm, &any_custom);
            (void)resolve_tex_or_fallback(p, draw_textures[i].mr,       p->default_white_unorm,  &any_custom);
            (void)resolve_tex_or_fallback(p, draw_textures[i].emissive, p->default_white_srgb,   &any_custom);
            if (any_custom) s2 = p->tex_desc_sets[i];
        }
        VkDeviceSize off = 0;
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p->pbr_layout, 1U, 1U, &p->set1, 1U, &dyn_off);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p->pbr_layout, 2U, 1U, &s2, 0U, NULL);
        vkCmdPushConstants(cmd, p->pbr_layout, VK_SHADER_STAGE_VERTEX_BIT, 0U, sizeof(pc), &pc);
        vkCmdBindVertexBuffers(cmd, 0U, 1U, &gm->vbo, &off);
        vkCmdBindIndexBuffer(cmd, gm->ibo, 0, VK_INDEX_TYPE_UINT32);
        vkCmdDrawIndexed(cmd, gm->index_count, 1U, 0U, 0, 0U);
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
        vkCmdCopyImageToBuffer(cmd, p->color_img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, p->readback_buf, 1U, &bic);

        VkBufferMemoryBarrier bmb;
        memset(&bmb, 0, sizeof(bmb));
        bmb.sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
        bmb.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        bmb.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
        bmb.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        bmb.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        bmb.buffer = p->readback_buf;
        bmb.offset = 0;
        bmb.size = p->readback_bytes;
        vkCmdPipelineBarrier(cmd,
                             VK_PIPELINE_STAGE_TRANSFER_BIT,
                             VK_PIPELINE_STAGE_HOST_BIT,
                             0U, 0U, NULL, 1U, &bmb, 0U, NULL);
    }

    if (vkEndCommandBuffer(cmd) != VK_SUCCESS) return RMJ_ERR_INTERNAL;
    r = submit_and_wait(vk, cmd);
    if (!rmj_result_is_ok(r)) return r;

    if (out_rgba8) {
        memcpy(out_rgba8, p->readback_mapped, (rmj_usize)p->readback_bytes);
    }
    return RMJ_OK;
}

rmj_result rmj_vk_render_offscreen(
    rmj_vk_backend* vk,
    const rmj_render_snapshot* snap,
    const rmj_vk_mesh_h* draw_meshes,
    const rmj_vk_material_ubo* draw_materials,
    rmj_u32 draw_count,
    rmj_vec3 sun_dir,
    rmj_f32 sun_intensity,
    rmj_vec3 sun_color,
    rmj_f32 exposure,
    rmj_u8* out_rgba8,
    rmj_usize out_rgba_bytes
) {
    return rmj_vk_render_offscreen_textured(
        vk, snap, draw_meshes, draw_materials, NULL, draw_count,
        sun_dir, sun_intensity, sun_color, exposure, out_rgba8, out_rgba_bytes);
}
