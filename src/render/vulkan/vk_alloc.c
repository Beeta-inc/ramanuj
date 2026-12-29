#include "vk_backend_internal.h"
#include "ramanuj/core/log.h"

#include <string.h>

#define RMJ_VK_DEVICE_BLOCK_SIZE (32ULL * 1024ULL * 1024ULL)
#define RMJ_VK_HOST_BLOCK_SIZE   (16ULL * 1024ULL * 1024ULL)
#define TLSF_ALIGN_SHIFT         4U  /* 16B minimum granularity */
#define TLSF_SL_SHIFT            4U  /* 16 linear subdivisions per FL */
#define TLSF_SMALL_LIMIT         (1ULL << (TLSF_ALIGN_SHIFT + TLSF_SL_SHIFT)) /* 256B */

_Static_assert(RMJ_VK_TLSF_SL_COUNT == (1U << TLSF_SL_SHIFT), "TLSF SL count mismatch");

static VkDeviceSize align_up_u64(VkDeviceSize v, VkDeviceSize align) {
    if (align <= 1ULL) return v;
    VkDeviceSize rem = v % align;
    return rem == 0ULL ? v : (v + (align - rem));
}

static rmj_u32 log2_floor_u64(VkDeviceSize x) {
#if defined(__GNUC__) || defined(__clang__)
    if (x == 0ULL) return 0U;
    return 63U - (rmj_u32)__builtin_clzll((unsigned long long)x);
#else
    rmj_u32 r = 0U;
    while (x > 1ULL) { x >>= 1U; r++; }
    return r;
#endif
}

static rmj_u32 ctz_u32(rmj_u32 mask) {
#if defined(__GNUC__) || defined(__clang__)
    return (rmj_u32)__builtin_ctz(mask);
#else
    rmj_u32 r = 0U;
    while ((mask & 1U) == 0U && r < 32U) { mask >>= 1U; r++; }
    return r;
#endif
}

static void tlsf_mapping_insert(VkDeviceSize size, rmj_u32* out_fl, rmj_u32* out_sl) {
    if (size < TLSF_SMALL_LIMIT) {
        *out_fl = 0U;
        *out_sl = (rmj_u32)(size >> TLSF_ALIGN_SHIFT);
        if (*out_sl >= RMJ_VK_TLSF_SL_COUNT) *out_sl = RMJ_VK_TLSF_SL_COUNT - 1U;
        return;
    }
    rmj_u32 msb = log2_floor_u64(size);
    rmj_u32 fl = (msb - (TLSF_ALIGN_SHIFT + TLSF_SL_SHIFT)) + 1U;
    rmj_u32 sl = (rmj_u32)((size >> (msb - TLSF_SL_SHIFT)) & (RMJ_VK_TLSF_SL_COUNT - 1U));
    if (fl >= RMJ_VK_TLSF_FL_COUNT) {
        fl = RMJ_VK_TLSF_FL_COUNT - 1U;
        sl = RMJ_VK_TLSF_SL_COUNT - 1U;
    }
    *out_fl = fl;
    *out_sl = sl;
}

static void tlsf_mapping_search(VkDeviceSize size, rmj_u32* out_fl, rmj_u32* out_sl) {
    if (size >= TLSF_SMALL_LIMIT) {
        rmj_u32 msb = log2_floor_u64(size);
        VkDeviceSize step = 1ULL << (msb - TLSF_SL_SHIFT);
        VkDeviceSize mask = step - 1ULL;
        if ((size & mask) != 0ULL && size <= UINT64_MAX - mask) {
            size = (size + mask) & ~mask;
        }
    }
    tlsf_mapping_insert(size, out_fl, out_sl);
}

static void tlsf_remove_free(rmj_vk_mem_block* blk, rmj_vk_mem_node* n) {
    if (!n->in_freelist) return;
    rmj_u32 fl = n->fl;
    rmj_u32 sl = n->sl;
    if (n->free_prev) n->free_prev->free_next = n->free_next;
    else blk->free_bins[fl][sl] = n->free_next;
    if (n->free_next) n->free_next->free_prev = n->free_prev;
    n->free_prev = NULL;
    n->free_next = NULL;
    n->in_freelist = false;
    if (!blk->free_bins[fl][sl]) {
        blk->sl_bitmap[fl] &= ~(1U << sl);
        if (blk->sl_bitmap[fl] == 0U) {
            blk->fl_bitmap &= ~(1U << fl);
        }
    }
}

static void tlsf_insert_free(rmj_vk_mem_block* blk, rmj_vk_mem_node* n) {
    rmj_u32 fl = 0U, sl = 0U;
    tlsf_mapping_insert(n->size, &fl, &sl);
    n->fl = (rmj_u8)fl;
    n->sl = (rmj_u8)sl;
    n->free_prev = NULL;
    n->free_next = blk->free_bins[fl][sl];
    if (n->free_next) n->free_next->free_prev = n;
    blk->free_bins[fl][sl] = n;
    blk->sl_bitmap[fl] |= (1U << sl);
    blk->fl_bitmap |= (1U << fl);
    n->in_freelist = true;
}

static rmj_vk_mem_node* tlsf_find_fit(rmj_vk_mem_block* blk, VkDeviceSize req_size, VkDeviceSize req_align) {
    if (blk->fl_bitmap == 0U) return NULL;
    rmj_u32 ifl = 0U, isl = 0U;
    tlsf_mapping_insert(req_size, &ifl, &isl);
    /* Fast exact-fit check in insert bin (covers dedicated blocks & exact/near matches) */
    if (blk->free_bins[ifl][isl]) {
        rmj_u32 checked = 0U;
        for (rmj_vk_mem_node* n = blk->free_bins[ifl][isl]; n != NULL && checked < 8U; n = n->free_next, ++checked) {
            VkDeviceSize aligned_off = align_up_u64(n->offset, req_align);
            if (aligned_off < n->offset) continue;
            VkDeviceSize pad = aligned_off - n->offset;
            if (pad <= n->size && req_size <= n->size - pad) return n;
        }
    }

    rmj_u32 fl = 0U, sl = 0U;
    tlsf_mapping_search(req_size, &fl, &sl);
    for (rmj_u32 f = fl; f < RMJ_VK_TLSF_FL_COUNT; ) {
        rmj_u32 fl_mask = blk->fl_bitmap & (~0U << f);
        if (fl_mask == 0U) break;
        f = ctz_u32(fl_mask);
        rmj_u32 start_s = (f == fl) ? sl : 0U;
        rmj_u32 sl_mask = blk->sl_bitmap[f] & (~0U << start_s);
        while (sl_mask != 0U) {
            rmj_u32 s = ctz_u32(sl_mask);
            for (rmj_vk_mem_node* n = blk->free_bins[f][s]; n != NULL; n = n->free_next) {
                VkDeviceSize aligned_off = align_up_u64(n->offset, req_align);
                if (aligned_off < n->offset) continue;
                VkDeviceSize pad = aligned_off - n->offset;
                if (pad <= n->size && req_size <= n->size - pad) return n;
            }
            sl_mask &= ~(1U << s);
        }
        f++;
    }
    return NULL;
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
                                  bool host_visible, bool want_bda, VkDeviceSize block_size,
                                  bool dedicated, rmj_vk_mem_block** out_block) {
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

    VkMemoryAllocateFlagsInfo mafi;
    memset(&mafi, 0, sizeof(mafi));
    mafi.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_FLAGS_INFO;
    mafi.flags = VK_MEMORY_ALLOCATE_DEVICE_ADDRESS_BIT;

    VkMemoryAllocateInfo mai;
    memset(&mai, 0, sizeof(mai));
    mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    mai.allocationSize = block_size;
    mai.memoryTypeIndex = mem_type;
    if (want_bda && vk->bda_enabled && mem_class == RMJ_VK_MEM_CLASS_BUFFER) {
        mai.pNext = &mafi;
    }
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
    node->block = blk;
    blk->size = block_size;
    blk->mem_type = mem_type;
    blk->mem_class = mem_class;
    blk->host_visible = host_visible;
    blk->bda_enabled = (want_bda && vk->bda_enabled && mem_class == RMJ_VK_MEM_CLASS_BUFFER);
    blk->dedicated = dedicated;
    blk->head = node;
    tlsf_insert_free(blk, node);

    blk->next = vk->vram.blocks;
    vk->vram.blocks = blk;
    vk->vram.stats.total.block_count++;
    vk->vram.stats.total.block_bytes += (rmj_u64)block_size;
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
    if (vk->vram.stats.total.block_count > 0U) vk->vram.stats.total.block_count--;
    if (vk->vram.stats.total.block_bytes >= (rmj_u64)blk->size) {
        vk->vram.stats.total.block_bytes -= (rmj_u64)blk->size;
    }
    rmj_free_aligned(vk->alloc, blk, sizeof(*blk), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
}

static bool try_tlsf_suballoc_block(const rmj_allocator* host_alloc, rmj_vk_mem_block* blk,
                                    VkDeviceSize req_size, VkDeviceSize req_align,
                                    rmj_vk_mem_tag tag, rmj_vk_mem_alloc* out_alloc) {
    rmj_vk_mem_node* n = tlsf_find_fit(blk, req_size, req_align);
    if (!n) return false;

    VkDeviceSize aligned_off = align_up_u64(n->offset, req_align);
    VkDeviceSize pad = aligned_off - n->offset;
    VkDeviceSize tail_sz = (n->size - pad) - req_size;

    rmj_vk_mem_node* lead = NULL;
    rmj_vk_mem_node* tail = NULL;
    if (pad > 0ULL) {
        lead = (rmj_vk_mem_node*)rmj_alloc_aligned(
            host_alloc, sizeof(rmj_vk_mem_node), _Alignof(rmj_vk_mem_node),
            RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
        if (!lead) return false;
        memset(lead, 0, sizeof(*lead));
    }
    if (tail_sz > 0ULL) {
        tail = (rmj_vk_mem_node*)rmj_alloc_aligned(
            host_alloc, sizeof(rmj_vk_mem_node), _Alignof(rmj_vk_mem_node),
            RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
        if (!tail) {
            if (lead) rmj_free_aligned(host_alloc, lead, sizeof(*lead), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
            return false;
        }
        memset(tail, 0, sizeof(*tail));
    }

    tlsf_remove_free(blk, n);
    if (lead) {
        lead->offset = n->offset;
        lead->size = pad;
        lead->used = false;
        lead->block = blk;
        lead->prev = n->prev;
        lead->next = n;
        if (n->prev) n->prev->next = lead;
        else blk->head = lead;
        n->prev = lead;
        n->offset = aligned_off;
        n->size -= pad;
        tlsf_insert_free(blk, lead);
    }
    if (tail) {
        tail->offset = n->offset + req_size;
        tail->size = tail_sz;
        tail->used = false;
        tail->block = blk;
        tail->prev = n;
        tail->next = n->next;
        if (n->next) n->next->prev = tail;
        n->next = tail;
        n->size = req_size;
        tlsf_insert_free(blk, tail);
    }

    n->used = true;
    blk->alloc_count++;
    out_alloc->block = blk;
    out_alloc->node = n;
    out_alloc->memory = blk->memory;
    out_alloc->offset = n->offset;
    out_alloc->size = n->size;
    out_alloc->mapped = blk->mapped ? ((rmj_u8*)blk->mapped + (rmj_usize)n->offset) : NULL;
    out_alloc->tag = tag;
    return true;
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
    vk->vram.non_coherent_atom_size = props.limits.nonCoherentAtomSize ? props.limits.nonCoherentAtomSize : 1ULL;
    vk->vram.device_local_block_size = RMJ_VK_DEVICE_BLOCK_SIZE;
    vk->vram.host_visible_block_size = RMJ_VK_HOST_BLOCK_SIZE;
    return RMJ_OK;
}

void rmj_vk_vram_shutdown(rmj_vk_backend* vk) {
    if (!vk || !vk->vram.lock_ready) return;
    rmj_mutex_lock(&vk->vram.lock);
    rmj_vk_mem_block* cur = vk->vram.blocks;
    vk->vram.blocks = NULL;
    if (vk->vram.stats.total.live_bytes != 0ULL) {
        RMJ_LOGW("vulkan", "VRAM shutdown with %llu live bytes remaining",
                 (unsigned long long)vk->vram.stats.total.live_bytes);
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

rmj_result rmj_vk_vram_alloc_tagged(rmj_vk_backend* vk, const VkMemoryRequirements* req,
                                    VkMemoryPropertyFlags prop_flags, rmj_vk_mem_class mem_class,
                                    rmj_vk_mem_tag tag, bool force_dedicated, bool want_bda,
                                    rmj_vk_mem_alloc* out_alloc) {
    if (!vk || !req || !out_alloc || req->size == 0ULL) return RMJ_ERR_INVALID_ARG;
    if ((rmj_u32)tag >= (rmj_u32)RMJ_VK_MEM_TAG_COUNT) return RMJ_ERR_INVALID_ARG;
    memset(out_alloc, 0, sizeof(*out_alloc));
    if (!vk->vram.lock_ready) return RMJ_ERR_INVALID_STATE;

    uint32_t mt = 0U;
    if (!find_mem_type_vram(&vk->vram.mem_props, req->memoryTypeBits, prop_flags, &mt)) {
        return RMJ_ERR_NOT_FOUND;
    }
    bool host_visible = (prop_flags & VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT) != 0U;
    bool need_bda = want_bda && vk->bda_enabled && (mem_class == RMJ_VK_MEM_CLASS_BUFFER);
    VkDeviceSize default_blk_sz = host_visible ? vk->vram.host_visible_block_size : vk->vram.device_local_block_size;
    VkDeviceSize req_align = req->alignment ? req->alignment : 1ULL;
    if (req_align < (1ULL << TLSF_ALIGN_SHIFT)) req_align = (1ULL << TLSF_ALIGN_SHIFT);
    if (host_visible && vk->vram.non_coherent_atom_size > req_align) {
        req_align = vk->vram.non_coherent_atom_size;
    }
    bool use_dedicated = force_dedicated || (req->size >= default_blk_sz / 2ULL);

    rmj_mutex_lock(&vk->vram.lock);
    rmj_vk_mem_tag_stats* ts = &vk->vram.stats.tags[tag];
    if (ts->budget_bytes > 0ULL &&
        (req->size > ts->budget_bytes || ts->live_bytes > ts->budget_bytes - (rmj_u64)req->size)) {
        vk->vram.stats.budget_reject_count++;
        rmj_mutex_unlock(&vk->vram.lock);
        return RMJ_ERR_OUT_OF_MEMORY;
    }

    if (!use_dedicated) {
        for (rmj_vk_mem_block* blk = vk->vram.blocks; blk != NULL; blk = blk->next) {
            if (blk->dedicated || blk->mem_type != mt || blk->mem_class != mem_class ||
                blk->host_visible != host_visible || blk->bda_enabled != need_bda) {
                continue;
            }
            if (try_tlsf_suballoc_block(vk->alloc, blk, req->size, req_align, tag, out_alloc)) {
                vk->vram.stats.total.suballoc_count++;
                vk->vram.stats.total.live_bytes += (rmj_u64)out_alloc->size;
                if (vk->vram.stats.total.live_bytes > vk->vram.stats.total.peak_live_bytes) {
                    vk->vram.stats.total.peak_live_bytes = vk->vram.stats.total.live_bytes;
                }
                ts->live_bytes += (rmj_u64)out_alloc->size;
                if (ts->live_bytes > ts->peak_bytes) ts->peak_bytes = ts->live_bytes;
                ts->alloc_count++;
                vk->vram.stats.tlsf_alloc_ops++;
                rmj_mutex_unlock(&vk->vram.lock);
                return RMJ_OK;
            }
        }
    }

    VkDeviceSize alloc_sz = use_dedicated ? align_up_u64(req->size, req_align) : default_blk_sz;
    rmj_vk_mem_block* new_blk = NULL;
    rmj_result r = alloc_new_block(vk, mt, mem_class, host_visible, need_bda, alloc_sz, use_dedicated, &new_blk);
    if (!rmj_result_is_ok(r)) {
        rmj_mutex_unlock(&vk->vram.lock);
        return r;
    }
    if (!try_tlsf_suballoc_block(vk->alloc, new_blk, req->size, req_align, tag, out_alloc)) {
        vk->vram.blocks = new_blk->next;
        destroy_block_locked(vk, new_blk);
        rmj_mutex_unlock(&vk->vram.lock);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    if (use_dedicated) vk->vram.stats.total.dedicated_count++;
    else vk->vram.stats.total.suballoc_count++;
    vk->vram.stats.total.live_bytes += (rmj_u64)out_alloc->size;
    if (vk->vram.stats.total.live_bytes > vk->vram.stats.total.peak_live_bytes) {
        vk->vram.stats.total.peak_live_bytes = vk->vram.stats.total.live_bytes;
    }
    ts->live_bytes += (rmj_u64)out_alloc->size;
    if (ts->live_bytes > ts->peak_bytes) ts->peak_bytes = ts->live_bytes;
    ts->alloc_count++;
    vk->vram.stats.tlsf_alloc_ops++;
    rmj_mutex_unlock(&vk->vram.lock);
    return RMJ_OK;
}

rmj_result rmj_vk_vram_alloc(rmj_vk_backend* vk, const VkMemoryRequirements* req,
                             VkMemoryPropertyFlags prop_flags, rmj_vk_mem_class mem_class,
                             bool force_dedicated, rmj_vk_mem_alloc* out_alloc) {
    rmj_vk_mem_tag tag = (mem_class == RMJ_VK_MEM_CLASS_IMAGE_OPTIMAL)
        ? RMJ_VK_MEM_TAG_TEXTURE : RMJ_VK_MEM_TAG_GEOMETRY;
    if ((prop_flags & VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT) != 0U) tag = RMJ_VK_MEM_TAG_STAGING;
    return rmj_vk_vram_alloc_tagged(vk, req, prop_flags, mem_class, tag, force_dedicated, false, out_alloc);
}

void rmj_vk_vram_free(rmj_vk_backend* vk, rmj_vk_mem_alloc* alloc) {
    if (!vk || !alloc || !alloc->block || !alloc->node || !vk->vram.lock_ready) return;
    rmj_mutex_lock(&vk->vram.lock);
    rmj_vk_mem_block* blk = alloc->block;
    rmj_vk_mem_node* n = alloc->node;
    if (n->used) {
        rmj_vk_mem_tag tag = ((rmj_u32)alloc->tag < (rmj_u32)RMJ_VK_MEM_TAG_COUNT)
            ? alloc->tag : RMJ_VK_MEM_TAG_GEOMETRY;
        rmj_vk_mem_tag_stats* ts = &vk->vram.stats.tags[tag];
        n->used = false;
        if (blk->alloc_count > 0U) blk->alloc_count--;
        if (vk->vram.stats.total.live_bytes >= (rmj_u64)n->size) {
            vk->vram.stats.total.live_bytes -= (rmj_u64)n->size;
        }
        if (ts->live_bytes >= (rmj_u64)n->size) ts->live_bytes -= (rmj_u64)n->size;
        if (ts->alloc_count > 0U) ts->alloc_count--;
        if (blk->dedicated) {
            if (vk->vram.stats.total.dedicated_count > 0U) vk->vram.stats.total.dedicated_count--;
        } else {
            if (vk->vram.stats.total.suballoc_count > 0U) vk->vram.stats.total.suballoc_count--;
        }
        vk->vram.stats.tlsf_free_ops++;

        /* O(1) boundary-tag coalescing with physical next & prev free nodes */
        if (n->next && !n->next->used) {
            rmj_vk_mem_node* nxt = n->next;
            tlsf_remove_free(blk, nxt);
            n->size += nxt->size;
            n->next = nxt->next;
            if (nxt->next) nxt->next->prev = n;
            rmj_free_aligned(vk->alloc, nxt, sizeof(*nxt), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
            vk->vram.stats.tlsf_coalesce_ops++;
        }
        if (n->prev && !n->prev->used) {
            rmj_vk_mem_node* prv = n->prev;
            tlsf_remove_free(blk, prv);
            prv->size += n->size;
            prv->next = n->next;
            if (n->next) n->next->prev = prv;
            rmj_free_aligned(vk->alloc, n, sizeof(*n), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
            n = prv;
            vk->vram.stats.tlsf_coalesce_ops++;
        }
        tlsf_insert_free(blk, n);

        /* Release dedicated blocks immediately; keep at most 1 warm empty pooled block per key */
        bool free_blk = blk->dedicated && (blk->alloc_count == 0U);
        if (!free_blk && blk->alloc_count == 0U) {
            rmj_u32 empty_peers = 0U;
            for (rmj_vk_mem_block* b = vk->vram.blocks; b != NULL; b = b->next) {
                if (!b->dedicated && b->alloc_count == 0U && b->mem_type == blk->mem_type &&
                    b->mem_class == blk->mem_class && b->host_visible == blk->host_visible &&
                    b->bda_enabled == blk->bda_enabled) {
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
    *out_stats = vk->vram.stats.total;
    rmj_mutex_unlock(&((rmj_vk_backend*)vk)->vram.lock);
}

void rmj_vk_get_mem_stats_ex(const rmj_vk_backend* vk, rmj_vk_mem_stats_ex* out_stats) {
    if (!out_stats) return;
    if (!vk || !vk->vram.lock_ready) { memset(out_stats, 0, sizeof(*out_stats)); return; }
    rmj_mutex_lock(&((rmj_vk_backend*)vk)->vram.lock);
    *out_stats = vk->vram.stats;
    rmj_mutex_unlock(&((rmj_vk_backend*)vk)->vram.lock);
}

rmj_result rmj_vk_set_mem_budget(rmj_vk_backend* vk, rmj_vk_mem_tag tag, rmj_u64 budget_bytes) {
    if (!vk || (rmj_u32)tag >= (rmj_u32)RMJ_VK_MEM_TAG_COUNT) return RMJ_ERR_INVALID_ARG;
    if (!vk->vram.lock_ready) return RMJ_ERR_INVALID_STATE;
    rmj_mutex_lock(&vk->vram.lock);
    vk->vram.stats.tags[tag].budget_bytes = budget_bytes;
    rmj_mutex_unlock(&vk->vram.lock);
    return RMJ_OK;
}
