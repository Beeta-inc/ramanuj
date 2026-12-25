#include "vk_backend_internal.h"
#include "ramanuj/core/log.h"

#include <string.h>

#define RMJ_VK_DEVICE_BLOCK_SIZE (32ULL * 1024ULL * 1024ULL)
#define RMJ_VK_HOST_BLOCK_SIZE   (16ULL * 1024ULL * 1024ULL)

static VkDeviceSize align_up_u64(VkDeviceSize v, VkDeviceSize align) {
    if (align <= 1ULL) return v;
    VkDeviceSize rem = v % align;
    return rem == 0ULL ? v : (v + (align - rem));
}

static bool find_mem_type_vram(const VkPhysicalDeviceMemoryProperties* mp, uint32_t type_filter,
                               VkMemoryPropertyFlags req_flags, uint32_t* out_idx) {
    for (uint32_t i = 0U; i < mp->memoryTypeCount; ++i) {
        if ((type_filter & (1U << i)) != 0U &&
            (mp->memoryTypes[i].propertyFlags & req_flags) == req_flags) {
            *out_idx = i;
            return true;
        }
    }
    return false;
}

static rmj_result alloc_new_block(rmj_vk_backend* vk, uint32_t mem_type, rmj_vk_mem_class mem_class,
                                  bool host_visible, VkDeviceSize block_size, bool dedicated,
                                  rmj_vk_mem_block** out_block) {
    *out_block = NULL;
    rmj_vk_mem_block* blk = (rmj_vk_mem_block*)rmj_alloc_aligned(
        vk->alloc, sizeof(rmj_vk_mem_block), _Alignof(rmj_vk_mem_block),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    rmj_vk_mem_node* node = (rmj_vk_mem_node*)rmj_alloc_aligned(
        vk->alloc, sizeof(rmj_vk_mem_node), _Alignof(rmj_vk_mem_node),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    if (!blk || !node) {
        if (blk) rmj_free_aligned(vk->alloc, blk, sizeof(*blk), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
        if (node) rmj_free_aligned(vk->alloc, node, sizeof(*node), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(blk, 0, sizeof(*blk));
    memset(node, 0, sizeof(*node));

    VkMemoryAllocateInfo mai;
    memset(&mai, 0, sizeof(mai));
    mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    mai.allocationSize = block_size;
    mai.memoryTypeIndex = mem_type;
    VkResult vr = vkAllocateMemory(vk->device, &mai, NULL, &blk->memory);
    if (vr != VK_SUCCESS) {
        RMJ_LOGE("vulkan", "vkAllocateMemory(%llu bytes, mt=%u) failed (VkResult=%d)",
                 (unsigned long long)block_size, mem_type, (int)vr);
        rmj_free_aligned(vk->alloc, node, sizeof(*node), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
        rmj_free_aligned(vk->alloc, blk, sizeof(*blk), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
        return (vr == VK_ERROR_OUT_OF_DEVICE_MEMORY) ? RMJ_ERR_OUT_OF_MEMORY : RMJ_ERR_INTERNAL;
    }

    if (host_visible) {
        vr = vkMapMemory(vk->device, blk->memory, 0, block_size, 0U, &blk->mapped);
        if (vr != VK_SUCCESS) {
            vkFreeMemory(vk->device, blk->memory, NULL);
            rmj_free_aligned(vk->alloc, node, sizeof(*node), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
            rmj_free_aligned(vk->alloc, blk, sizeof(*blk), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
            return RMJ_ERR_INTERNAL;
        }
    }

    node->offset = 0ULL;
    node->size = block_size;
    node->used = false;
    blk->size = block_size;
    blk->mem_type = mem_type;
    blk->mem_class = mem_class;
    blk->host_visible = host_visible;
    blk->dedicated = dedicated;
    blk->head = node;
    blk->next = vk->vram.blocks;
    vk->vram.blocks = blk;
    vk->vram.stats.block_count++;
    vk->vram.stats.block_bytes += (rmj_u64)block_size;
    *out_block = blk;
    return RMJ_OK;
}

static void destroy_block_locked(rmj_vk_backend* vk, rmj_vk_mem_block* blk) {
    rmj_vk_mem_node* cur = blk->head;
    while (cur) {
        rmj_vk_mem_node* nxt = cur->next;
        rmj_free_aligned(vk->alloc, cur, sizeof(*cur), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
        cur = nxt;
    }
    if (blk->mapped) {
        vkUnmapMemory(vk->device, blk->memory);
        blk->mapped = NULL;
    }
    if (blk->memory != VK_NULL_HANDLE) {
        vkFreeMemory(vk->device, blk->memory, NULL);
    }
    if (vk->vram.stats.block_count > 0U) vk->vram.stats.block_count--;
    if (vk->vram.stats.block_bytes >= (rmj_u64)blk->size) {
        vk->vram.stats.block_bytes -= (rmj_u64)blk->size;
    }
    rmj_free_aligned(vk->alloc, blk, sizeof(*blk), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
}

static bool try_suballoc_from_block(const rmj_allocator* host_alloc, rmj_vk_mem_block* blk,
                                    VkDeviceSize req_size, VkDeviceSize req_align,
                                    rmj_vk_mem_alloc* out_alloc) {
    for (rmj_vk_mem_node* n = blk->head; n != NULL; n = n->next) {
        if (n->used) continue;
        VkDeviceSize aligned_off = align_up_u64(n->offset, req_align);
        if (aligned_off < n->offset) continue;
        VkDeviceSize pad = aligned_off - n->offset;
        if (pad > n->size || req_size > n->size - pad) continue;

        /* Optional leading free fragment if alignment skipped bytes */
        if (pad > 0ULL) {
            rmj_vk_mem_node* lead = (rmj_vk_mem_node*)rmj_alloc_aligned(
                host_alloc, sizeof(rmj_vk_mem_node), _Alignof(rmj_vk_mem_node),
                RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
            if (!lead) return false;
            lead->offset = n->offset;
            lead->size = pad;
            lead->used = false;
            lead->prev = n->prev;
            lead->next = n;
            if (n->prev) n->prev->next = lead;
            else blk->head = lead;
            n->prev = lead;
            n->offset = aligned_off;
            n->size -= pad;
        }

        /* Optional trailing free fragment */
        VkDeviceSize tail_sz = n->size - req_size;
        if (tail_sz > 0ULL) {
            rmj_vk_mem_node* tail = (rmj_vk_mem_node*)rmj_alloc_aligned(
                host_alloc, sizeof(rmj_vk_mem_node), _Alignof(rmj_vk_mem_node),
                RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
            if (!tail) {
                /* Roll back split safely by coalescing optional lead node */
                if (n->prev && !n->prev->used && n->prev->offset + n->prev->size == n->offset) {
                    rmj_vk_mem_node* lead = n->prev;
                    n->offset = lead->offset;
                    n->size += lead->size;
                    n->prev = lead->prev;
                    if (lead->prev) lead->prev->next = n;
                    else blk->head = n;
                    rmj_free_aligned(host_alloc, lead, sizeof(*lead), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
                }
                return false;
            }
            tail->offset = n->offset + req_size;
            tail->size = tail_sz;
            tail->used = false;
            tail->prev = n;
            tail->next = n->next;
            if (n->next) n->next->prev = tail;
            n->next = tail;
            n->size = req_size;
        }

        n->used = true;
        blk->alloc_count++;
        out_alloc->block = blk;
        out_alloc->node = n;
        out_alloc->memory = blk->memory;
        out_alloc->offset = n->offset;
        out_alloc->size = n->size;
        out_alloc->mapped = blk->mapped ? ((rmj_u8*)blk->mapped + (rmj_usize)n->offset) : NULL;
        return true;
    }
    return false;
}

rmj_result rmj_vk_vram_init(rmj_vk_backend* vk) {
    if (!vk || vk->phys_device == VK_NULL_HANDLE) return RMJ_ERR_INVALID_ARG;
    memset(&vk->vram, 0, sizeof(vk->vram));
    rmj_result r = rmj_mutex_init(&vk->vram.lock);
    if (!rmj_result_is_ok(r)) return r;
    vk->vram.lock_ready = true;
    vkGetPhysicalDeviceMemoryProperties(vk->phys_device, &vk->vram.mem_props);
    VkPhysicalDeviceProperties props;
    vkGetPhysicalDeviceProperties(vk->phys_device, &props);
    vk->vram.buffer_image_granularity = props.limits.bufferImageGranularity ? props.limits.bufferImageGranularity : 1ULL;
    vk->vram.device_local_block_size = RMJ_VK_DEVICE_BLOCK_SIZE;
    vk->vram.host_visible_block_size = RMJ_VK_HOST_BLOCK_SIZE;
    return RMJ_OK;
}

void rmj_vk_vram_shutdown(rmj_vk_backend* vk) {
    if (!vk || !vk->vram.lock_ready) return;
    rmj_mutex_lock(&vk->vram.lock);
    rmj_vk_mem_block* cur = vk->vram.blocks;
    vk->vram.blocks = NULL;
    if (vk->vram.stats.live_bytes != 0ULL) {
        RMJ_LOGW("vulkan", "VRAM shutdown with %llu live bytes remaining",
                 (unsigned long long)vk->vram.stats.live_bytes);
    }
    while (cur) {
        rmj_vk_mem_block* nxt = cur->next;
        destroy_block_locked(vk, cur);
        cur = nxt;
    }
    rmj_mutex_unlock(&vk->vram.lock);
    rmj_mutex_destroy(&vk->vram.lock);
    vk->vram.lock_ready = false;
}

rmj_result rmj_vk_vram_alloc(rmj_vk_backend* vk, const VkMemoryRequirements* req,
                             VkMemoryPropertyFlags prop_flags, rmj_vk_mem_class mem_class,
                             bool force_dedicated, rmj_vk_mem_alloc* out_alloc) {
    if (!vk || !req || !out_alloc || req->size == 0ULL) return RMJ_ERR_INVALID_ARG;
    memset(out_alloc, 0, sizeof(*out_alloc));
    if (!vk->vram.lock_ready) return RMJ_ERR_INVALID_STATE;

    uint32_t mt = 0U;
    if (!find_mem_type_vram(&vk->vram.mem_props, req->memoryTypeBits, prop_flags, &mt)) {
        return RMJ_ERR_NOT_FOUND;
    }
    bool host_visible = (prop_flags & VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT) != 0U;
    VkDeviceSize default_blk_sz = host_visible ? vk->vram.host_visible_block_size : vk->vram.device_local_block_size;
    VkDeviceSize req_align = req->alignment ? req->alignment : 1ULL;
    if (host_visible && req_align < 16ULL) req_align = 16ULL;
    bool use_dedicated = force_dedicated || (req->size >= default_blk_sz / 2ULL);

    rmj_mutex_lock(&vk->vram.lock);
    if (!use_dedicated) {
        for (rmj_vk_mem_block* blk = vk->vram.blocks; blk != NULL; blk = blk->next) {
            if (blk->dedicated || blk->mem_type != mt || blk->mem_class != mem_class ||
                blk->host_visible != host_visible) {
                continue;
            }
            if (try_suballoc_from_block(vk->alloc, blk, req->size, req_align, out_alloc)) {
                vk->vram.stats.suballoc_count++;
                vk->vram.stats.live_bytes += (rmj_u64)out_alloc->size;
                if (vk->vram.stats.live_bytes > vk->vram.stats.peak_live_bytes) {
                    vk->vram.stats.peak_live_bytes = vk->vram.stats.live_bytes;
                }
                rmj_mutex_unlock(&vk->vram.lock);
                return RMJ_OK;
            }
        }
    }

    VkDeviceSize alloc_sz = use_dedicated ? req->size : default_blk_sz;
    rmj_vk_mem_block* new_blk = NULL;
    rmj_result r = alloc_new_block(vk, mt, mem_class, host_visible, alloc_sz, use_dedicated, &new_blk);
    if (!rmj_result_is_ok(r)) {
        rmj_mutex_unlock(&vk->vram.lock);
        return r;
    }
    bool ok = try_suballoc_from_block(vk->alloc, new_blk, req->size, req_align, out_alloc);
    if (!ok) {
        vk->vram.blocks = new_blk->next;
        destroy_block_locked(vk, new_blk);
        rmj_mutex_unlock(&vk->vram.lock);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    if (use_dedicated) vk->vram.stats.dedicated_count++;
    else vk->vram.stats.suballoc_count++;
    vk->vram.stats.live_bytes += (rmj_u64)out_alloc->size;
    if (vk->vram.stats.live_bytes > vk->vram.stats.peak_live_bytes) {
        vk->vram.stats.peak_live_bytes = vk->vram.stats.live_bytes;
    }
    rmj_mutex_unlock(&vk->vram.lock);
    return RMJ_OK;
}

void rmj_vk_vram_free(rmj_vk_backend* vk, rmj_vk_mem_alloc* alloc) {
    if (!vk || !alloc || !alloc->block || !alloc->node || !vk->vram.lock_ready) return;
    rmj_mutex_lock(&vk->vram.lock);
    rmj_vk_mem_block* blk = alloc->block;
    rmj_vk_mem_node* n = alloc->node;
    if (n->used) {
        n->used = false;
        if (blk->alloc_count > 0U) blk->alloc_count--;
        if (vk->vram.stats.live_bytes >= (rmj_u64)n->size) {
            vk->vram.stats.live_bytes -= (rmj_u64)n->size;
        }
        if (blk->dedicated) {
            if (vk->vram.stats.dedicated_count > 0U) vk->vram.stats.dedicated_count--;
        } else {
            if (vk->vram.stats.suballoc_count > 0U) vk->vram.stats.suballoc_count--;
        }

        /* Coalesce with next and prev free nodes */
        if (n->next && !n->next->used) {
            rmj_vk_mem_node* nxt = n->next;
            n->size += nxt->size;
            n->next = nxt->next;
            if (nxt->next) nxt->next->prev = n;
            rmj_free_aligned(vk->alloc, nxt, sizeof(*nxt), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
        }
        if (n->prev && !n->prev->used) {
            rmj_vk_mem_node* prv = n->prev;
            prv->size += n->size;
            prv->next = n->next;
            if (n->next) n->next->prev = prv;
            rmj_free_aligned(vk->alloc, n, sizeof(*n), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
        }

        /* Release dedicated blocks immediately; keep up to 1 warm pooled block per type/class */
        bool free_blk = blk->dedicated && (blk->alloc_count == 0U);
        if (!free_blk && blk->alloc_count == 0U) {
            rmj_u32 empty_peers = 0U;
            for (rmj_vk_mem_block* b = vk->vram.blocks; b != NULL; b = b->next) {
                if (!b->dedicated && b->alloc_count == 0U && b->mem_type == blk->mem_type &&
                    b->mem_class == blk->mem_class && b->host_visible == blk->host_visible) {
                    empty_peers++;
                }
            }
            if (empty_peers > 1U) free_blk = true;
        }
        if (free_blk) {
            rmj_vk_mem_block** pp = &vk->vram.blocks;
            while (*pp && *pp != blk) pp = &(*pp)->next;
            if (*pp == blk) {
                *pp = blk->next;
                destroy_block_locked(vk, blk);
            }
        }
    }
    rmj_mutex_unlock(&vk->vram.lock);
    memset(alloc, 0, sizeof(*alloc));
}

void rmj_vk_get_mem_stats(const rmj_vk_backend* vk, rmj_vk_mem_stats* out_stats) {
    if (!out_stats) return;
    if (!vk || !vk->vram.lock_ready) { memset(out_stats, 0, sizeof(*out_stats)); return; }
    rmj_mutex_lock(&((rmj_vk_backend*)vk)->vram.lock);
    *out_stats = vk->vram.stats;
    rmj_mutex_unlock(&((rmj_vk_backend*)vk)->vram.lock);
}
