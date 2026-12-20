#include "vk_internal.h"
#include "ramanuj/core/alloc.h"
#include <string.h>

static uint32_t find_mem_type(VkPhysicalDevice phys, uint32_t type_filter, VkMemoryPropertyFlags props) {
    VkPhysicalDeviceMemoryProperties mp;
    vkGetPhysicalDeviceMemoryProperties(phys, &mp);
    for (uint32_t i = 0; i < mp.memoryTypeCount; ++i) {
        if ((type_filter & (1u << i)) &&
            (mp.memoryTypes[i].propertyFlags & props) == props) {
            return i;
        }
    }
    return UINT32_MAX;
}

static VkDeviceSize align_up(VkDeviceSize val, VkDeviceSize align) {
    if (align <= 1) return val;
    return (val + align - 1) & ~(align - 1);
}

void rmj_vk_allocator_init(rmj_vk_backend* vk) {
    memset(&vk->gpu_alloc, 0, sizeof(vk->gpu_alloc));
    VkPhysicalDeviceProperties props;
    vkGetPhysicalDeviceProperties(vk->phys_dev, &props);
    vk->gpu_alloc.buffer_image_granularity = RMJ_MAX(props.limits.bufferImageGranularity, 1ULL);
    vk->gpu_alloc.slab_capacity = 16;
    vk->gpu_alloc.slabs = (rmj_vk_slab*)rmj_calloc(RMJ_MEM_VULKAN, vk->gpu_alloc.slab_capacity, sizeof(rmj_vk_slab));
}

void rmj_vk_allocator_destroy(rmj_vk_backend* vk) {
    rmj_vk_allocator* a = &vk->gpu_alloc;
    if (a->slabs) {
        for (u32 i = 0; i < a->slab_count; ++i) {
            if (a->slabs[i].mapped_base) {
                vkUnmapMemory(vk->device, a->slabs[i].memory);
            }
            if (a->slabs[i].memory) {
                vkFreeMemory(vk->device, a->slabs[i].memory, NULL);
            }
        }
        rmj_free(RMJ_MEM_VULKAN, a->slabs);
    }
    memset(a, 0, sizeof(*a));
}

static bool create_slab(rmj_vk_backend* vk, uint32_t mem_type, VkDeviceSize min_size,
                        bool host_visible, bool dev_addr, u32* out_idx) {
    rmj_vk_allocator* a = &vk->gpu_alloc;
    if (a->slab_count >= a->slab_capacity) {
        u32 new_cap = a->slab_capacity ? a->slab_capacity * 2 : 16;
        rmj_vk_slab* grown = (rmj_vk_slab*)rmj_realloc(RMJ_MEM_VULKAN, a->slabs, sizeof(rmj_vk_slab) * new_cap);
        if (!grown) return false;
        a->slabs = grown;
        a->slab_capacity = new_cap;
    }

    VkDeviceSize slab_sz = RMJ_MAX(min_size, RMJ_VK_SLAB_SIZE);
    VkMemoryAllocateFlagsInfo flags_info = {
        .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_FLAGS_INFO,
        .flags = VK_MEMORY_ALLOCATE_DEVICE_ADDRESS_BIT
    };
    VkMemoryAllocateInfo mai = {
        .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
        .pNext = dev_addr ? &flags_info : NULL,
        .allocationSize = slab_sz,
        .memoryTypeIndex = mem_type
    };

    VkDeviceMemory mem = VK_NULL_HANDLE;
    if (vkAllocateMemory(vk->device, &mai, NULL, &mem) != VK_SUCCESS) {
        return false;
    }

    void* mapped = NULL;
    if (host_visible) {
        if (vkMapMemory(vk->device, mem, 0, slab_sz, 0, &mapped) != VK_SUCCESS) {
            vkFreeMemory(vk->device, mem, NULL);
            return false;
        }
    }

    u32 idx = a->slab_count++;
    rmj_vk_slab* s = &a->slabs[idx];
    memset(s, 0, sizeof(*s));
    s->memory = mem;
    s->size = slab_sz;
    s->mem_type_idx = mem_type;
    s->host_visible = host_visible;
    s->device_address = dev_addr;
    s->mapped_base = mapped;
    s->span_count = 1;
    s->spans[0] = (rmj_vk_span){.offset = 0, .size = slab_sz, .used = false};

    a->total_allocated_bytes += slab_sz;
    *out_idx = idx;
    return true;
}

static bool try_alloc_in_slab(rmj_vk_slab* s, VkDeviceSize req_sz, VkDeviceSize align,
                              rmj_vk_alloc_handle* out, u32 slab_idx) {
    for (u32 i = 0; i < s->span_count; ++i) {
        rmj_vk_span sp = s->spans[i];
        if (sp.used) continue;

        VkDeviceSize aligned_off = align_up(sp.offset, align);
        VkDeviceSize pad = aligned_off - sp.offset;
        if (sp.size < pad + req_sz) continue;

        VkDeviceSize leftover = sp.size - (pad + req_sz);
        if (pad > 0 && s->span_count + 2 >= RMJ_VK_MAX_SPANS) continue;
        if (leftover > 0 && s->span_count + 1 >= RMJ_VK_MAX_SPANS) continue;

        /* Split span: [pad free?] [used req_sz] [leftover free?] */
        if (pad > 0) {
            memmove(&s->spans[i + 1], &s->spans[i], sizeof(rmj_vk_span) * (s->span_count - i));
            s->spans[i] = (rmj_vk_span){sp.offset, pad, false};
            s->span_count++;
            i++;
        }

        s->spans[i] = (rmj_vk_span){aligned_off, req_sz, true};
        if (leftover > 0) {
            memmove(&s->spans[i + 2], &s->spans[i + 1], sizeof(rmj_vk_span) * (s->span_count - (i + 1)));
            s->spans[i + 1] = (rmj_vk_span){aligned_off + req_sz, leftover, false};
            s->span_count++;
        }

        out->slab_index = slab_idx;
        out->offset = aligned_off;
        out->size = req_sz;
        out->memory = s->memory;
        out->mapped = s->mapped_base ? ((u8*)s->mapped_base + aligned_off) : NULL;
        return true;
    }
    return false;
}

bool rmj_vk_alloc_mem(rmj_vk_backend* vk, const VkMemoryRequirements* req,
                      VkMemoryPropertyFlags props, bool dev_addr, rmj_vk_alloc_handle* out) {
    if (!vk || !req || !out) return false;
    memset(out, 0, sizeof(*out));

    uint32_t mt = find_mem_type(vk->phys_dev, req->memoryTypeBits, props);
    if (mt == UINT32_MAX) return false;

    bool host_vis = (props & VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT) != 0;
    VkDeviceSize eff_align = RMJ_MAX(req->alignment, vk->gpu_alloc.buffer_image_granularity);

    rmj_vk_allocator* a = &vk->gpu_alloc;
    for (u32 i = 0; i < a->slab_count; ++i) {
        rmj_vk_slab* s = &a->slabs[i];
        if (s->mem_type_idx != mt || s->host_visible != host_vis) continue;
        if (dev_addr && !s->device_address) continue;
        if (try_alloc_in_slab(s, req->size, eff_align, out, i)) {
            a->total_used_bytes += req->size;
            return true;
        }
    }

    u32 new_slab_idx = 0;
    if (!create_slab(vk, mt, req->size + eff_align, host_vis, dev_addr, &new_slab_idx)) {
        return false;
    }
    if (!try_alloc_in_slab(&a->slabs[new_slab_idx], req->size, eff_align, out, new_slab_idx)) {
        return false;
    }
    a->total_used_bytes += req->size;
    return true;
}

void rmj_vk_free_mem(rmj_vk_backend* vk, rmj_vk_alloc_handle* handle) {
    if (!vk || !handle || handle->memory == VK_NULL_HANDLE) return;
    rmj_vk_allocator* a = &vk->gpu_alloc;
    if (handle->slab_index >= a->slab_count) return;

    rmj_vk_slab* s = &a->slabs[handle->slab_index];
    for (u32 i = 0; i < s->span_count; ++i) {
        if (s->spans[i].used && s->spans[i].offset == handle->offset) {
            s->spans[i].used = false;
            if (a->total_used_bytes >= s->spans[i].size) {
                a->total_used_bytes -= s->spans[i].size;
            }
            /* Coalesce with next free span */
            if (i + 1 < s->span_count && !s->spans[i + 1].used) {
                s->spans[i].size += s->spans[i + 1].size;
                memmove(&s->spans[i + 1], &s->spans[i + 2], sizeof(rmj_vk_span) * (s->span_count - (i + 2)));
                s->span_count--;
            }
            /* Coalesce with previous free span */
            if (i > 0 && !s->spans[i - 1].used) {
                s->spans[i - 1].size += s->spans[i].size;
                memmove(&s->spans[i], &s->spans[i + 1], sizeof(rmj_vk_span) * (s->span_count - (i + 1)));
                s->span_count--;
            }
            break;
        }
    }
    memset(handle, 0, sizeof(*handle));
}

bool rmj_vk_buffer_create(rmj_vk_backend* vk, VkDeviceSize size, VkBufferUsageFlags usage,
                          VkMemoryPropertyFlags props, bool dev_addr, rmj_vk_buffer* out) {
    memset(out, 0, sizeof(*out));
    VkBufferCreateInfo bci = {
        .sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO,
        .size = size,
        .usage = usage,
        .sharingMode = VK_SHARING_MODE_EXCLUSIVE
    };
    if (vkCreateBuffer(vk->device, &bci, NULL, &out->handle) != VK_SUCCESS) return false;

    VkMemoryRequirements req;
    vkGetBufferMemoryRequirements(vk->device, out->handle, &req);
    if (!rmj_vk_alloc_mem(vk, &req, props, dev_addr, &out->alloc)) {
        vkDestroyBuffer(vk->device, out->handle, NULL);
        memset(out, 0, sizeof(*out));
        return false;
    }
    vkBindBufferMemory(vk->device, out->handle, out->alloc.memory, out->alloc.offset);
    out->size = size;
    return true;
}

void rmj_vk_buffer_destroy(rmj_vk_backend* vk, rmj_vk_buffer* buf) {
    if (!vk || !buf) return;
    if (buf->handle) vkDestroyBuffer(vk->device, buf->handle, NULL);
    rmj_vk_free_mem(vk, &buf->alloc);
    memset(buf, 0, sizeof(*buf));
}

bool rmj_vk_image_create(rmj_vk_backend* vk, u32 w, u32 h, VkFormat fmt,
                         VkImageUsageFlags usage, VkImageAspectFlags aspect, rmj_vk_image* out) {
    memset(out, 0, sizeof(*out));
    VkImageCreateInfo ici = {
        .sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO,
        .imageType = VK_IMAGE_TYPE_2D,
        .format = fmt,
        .extent = {w, h, 1},
        .mipLevels = 1,
        .arrayLayers = 1,
        .samples = VK_SAMPLE_COUNT_1_BIT,
        .tiling = VK_IMAGE_TILING_OPTIMAL,
        .usage = usage,
        .sharingMode = VK_SHARING_MODE_EXCLUSIVE,
        .initialLayout = VK_IMAGE_LAYOUT_UNDEFINED
    };
    if (vkCreateImage(vk->device, &ici, NULL, &out->handle) != VK_SUCCESS) return false;

    VkMemoryRequirements req;
    vkGetImageMemoryRequirements(vk->device, out->handle, &req);
    if (!rmj_vk_alloc_mem(vk, &req, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, false, &out->alloc)) {
        vkDestroyImage(vk->device, out->handle, NULL);
        memset(out, 0, sizeof(*out));
        return false;
    }
    vkBindImageMemory(vk->device, out->handle, out->alloc.memory, out->alloc.offset);

    VkImageViewCreateInfo ivci = {
        .sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO,
        .image = out->handle,
        .viewType = VK_IMAGE_VIEW_TYPE_2D,
        .format = fmt,
        .subresourceRange = {aspect, 0, 1, 0, 1}
    };
    if (vkCreateImageView(vk->device, &ivci, NULL, &out->view) != VK_SUCCESS) {
        rmj_vk_image_destroy(vk, out);
        return false;
    }
    out->width = w;
    out->height = h;
    out->format = fmt;
    out->layout = VK_IMAGE_LAYOUT_UNDEFINED;
    return true;
}

void rmj_vk_image_destroy(rmj_vk_backend* vk, rmj_vk_image* img) {
    if (!vk || !img) return;
    if (img->view) vkDestroyImageView(vk->device, img->view, NULL);
    if (img->handle) vkDestroyImage(vk->device, img->handle, NULL);
    rmj_vk_free_mem(vk, &img->alloc);
    memset(img, 0, sizeof(*img));
}
