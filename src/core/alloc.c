#include "ramanuj/core/alloc.h"
#include "ramanuj/core/log.h"
#include "ramanuj/core/platform.h"

#include <stdatomic.h>
#include <string.h>

#ifndef NDEBUG
#  define RMJ_ALLOC_MAGIC_LIVE  0x524D4A414C4C4F43ULL /* "RMJALLOC" */
#  define RMJ_ALLOC_MAGIC_FREED 0x44454144414C4C4FULL /* "DEADALLO" */

typedef struct rmj_alloc_hdr {
    rmj_u64 magic;
    void* raw_ptr;
    const void* owner;
    rmj_usize user_size;
    rmj_usize alignment;
    rmj_alloc_class cls;
    rmj_mem_tag tag;
} rmj_alloc_hdr;
#endif

typedef struct rmj_mem_state {
    rmj_mutex lock;
    _Atomic bool initialized;
    _Atomic rmj_u64 validation_errors;
    rmj_mem_stats stats;
} rmj_mem_state;

static rmj_mem_state g_mem;
static const rmj_allocator g_default_allocator;

static const char* const g_class_names[RMJ_ALLOC_CLASS_COUNT] = {
    "system",
    "persistent",
    "arena",
    "frame",
    "scratch",
    "pool",
    "asset",
    "streaming"
};

static const char* const g_tag_names[RMJ_MEM_TAG_COUNT] = {
    "core",
    "jobs",
    "events",
    "ecs",
    "assets",
    "serialization",
    "world",
    "physics",
    "animation",
    "ai",
    "render",
    "audio",
    "vfx",
    "ui",
    "script",
    "network",
    "editor",
    "test"
};

const char* rmj_alloc_class_name(rmj_alloc_class cls) {
    if ((rmj_u32)cls >= (rmj_u32)RMJ_ALLOC_CLASS_COUNT) return "unknown";
    return g_class_names[cls];
}

const char* rmj_mem_tag_name(rmj_mem_tag tag) {
    if ((rmj_u32)tag >= (rmj_u32)RMJ_MEM_TAG_COUNT) return "unknown";
    return g_tag_names[tag];
}

static bool rmj_valid_class_tag(rmj_alloc_class cls, rmj_mem_tag tag) {
    return ((rmj_u32)cls < (rmj_u32)RMJ_ALLOC_CLASS_COUNT) &&
           ((rmj_u32)tag < (rmj_u32)RMJ_MEM_TAG_COUNT);
}

static bool mem_enter(void);
static void mem_leave(void);

static void record_validation_error(void) {
    atomic_fetch_add_explicit(&g_mem.validation_errors, 1ULL, memory_order_relaxed);
}

static void* rmj_default_alloc_with_delta(
    rmj_usize size,
    rmj_usize budget_check_bytes,
    rmj_usize alignment,
    rmj_alloc_class cls,
    rmj_mem_tag tag
) {
    if (size == 0U || !RMJ_IS_POW2(alignment) || alignment > RMJ_MAX_ALLOC_ALIGN ||
        !rmj_valid_class_tag(cls, tag)) {
        return NULL;
    }

    bool init = mem_enter();
    if (init && budget_check_bytes > 0U) {
        rmj_mutex_lock(&g_mem.lock);
        rmj_mem_bucket_stats* tb = &g_mem.stats.by_tag[tag];
        if (tb->budget_bytes > 0U &&
            ((rmj_u64)budget_check_bytes > tb->budget_bytes ||
             tb->live_bytes > tb->budget_bytes - (rmj_u64)budget_check_bytes)) {
            tb->budget_rejects++;
            rmj_mutex_unlock(&g_mem.lock);
            mem_leave();
            return NULL;
        }
        rmj_mutex_unlock(&g_mem.lock);
    }

    rmj_usize eff_align = alignment < sizeof(void*) ? sizeof(void*) : alignment;
#ifndef NDEBUG
    rmj_usize hdr_pad = (rmj_usize)RMJ_ALIGN_UP(sizeof(rmj_alloc_hdr), eff_align);
    if (hdr_pad < sizeof(rmj_alloc_hdr) || size > SIZE_MAX - hdr_pad) {
        if (init) mem_leave();
        return NULL;
    }
    void* raw = rmj_platform_aligned_alloc(hdr_pad + size, eff_align);
    if (!raw) {
        if (init) mem_leave();
        return NULL;
    }
    rmj_u8* user_bytes = (rmj_u8*)raw + hdr_pad;
    rmj_alloc_hdr* hdr = (rmj_alloc_hdr*)(void*)(user_bytes - sizeof(rmj_alloc_hdr));
    hdr->magic = RMJ_ALLOC_MAGIC_LIVE;
    hdr->raw_ptr = raw;
    hdr->owner = &g_default_allocator;
    hdr->user_size = size;
    hdr->alignment = eff_align;
    hdr->cls = cls;
    hdr->tag = tag;
    void* ptr = user_bytes;
#else
    void* raw = rmj_platform_aligned_alloc(size, eff_align);
    if (!raw) {
        if (init) mem_leave();
        return NULL;
    }
    void* ptr = raw;
#endif

    if (init) {
        rmj_mutex_lock(&g_mem.lock);
        rmj_mem_bucket_stats* tb = &g_mem.stats.by_tag[tag];
        /* Re-verify budget under lock in case of concurrent allocations */
        if (tb->budget_bytes > 0U && budget_check_bytes > 0U &&
            ((rmj_u64)budget_check_bytes > tb->budget_bytes ||
             tb->live_bytes > tb->budget_bytes - (rmj_u64)budget_check_bytes)) {
            tb->budget_rejects++;
            rmj_mutex_unlock(&g_mem.lock);
            mem_leave();
#ifndef NDEBUG
            hdr->magic = RMJ_ALLOC_MAGIC_FREED;
#endif
            rmj_platform_aligned_free(raw);
            return NULL;
        }
        g_mem.stats.total_live_bytes += (rmj_u64)size;
        g_mem.stats.total_alloc_count++;
        if (g_mem.stats.total_live_bytes > g_mem.stats.total_peak_bytes) {
            g_mem.stats.total_peak_bytes = g_mem.stats.total_live_bytes;
        }

        rmj_mem_bucket_stats* cb = &g_mem.stats.by_class[cls];
        cb->live_bytes += (rmj_u64)size;
        cb->alloc_count++;
        if (cb->live_bytes > cb->peak_bytes) cb->peak_bytes = cb->live_bytes;

        tb->live_bytes += (rmj_u64)size;
        tb->alloc_count++;
        if (tb->live_bytes > tb->peak_bytes) tb->peak_bytes = tb->live_bytes;
        rmj_mutex_unlock(&g_mem.lock);
        mem_leave();
    }
    return ptr;
}

static void* rmj_default_alloc_cb(
    void* user_data,
    rmj_usize size,
    rmj_usize alignment,
    rmj_alloc_class cls,
    rmj_mem_tag tag
) {
    (void)user_data;
    return rmj_default_alloc_with_delta(size, size, alignment, cls, tag);
}

static void rmj_default_free_cb(
    void* user_data,
    void* ptr,
    rmj_usize size,
    rmj_alloc_class cls,
    rmj_mem_tag tag
) {
    (void)user_data;
    if (!ptr) return;

    rmj_usize eff_size = size;
    rmj_alloc_class eff_cls = cls;
    rmj_mem_tag eff_tag = tag;
    void* raw = ptr;

#ifndef NDEBUG
    rmj_alloc_hdr* hdr = (rmj_alloc_hdr*)(void*)((rmj_u8*)ptr - sizeof(rmj_alloc_hdr));
    if (hdr->magic == RMJ_ALLOC_MAGIC_FREED) {
        record_validation_error();
        RMJ_LOGE("memory", "Double-free detected on ptr=%p", ptr);
        return;
    }
    if (hdr->magic != RMJ_ALLOC_MAGIC_LIVE || hdr->owner != &g_default_allocator) {
        record_validation_error();
        RMJ_LOGE("memory", "Invalid/foreign allocator free detected on ptr=%p", ptr);
        return;
    }
    if (hdr->user_size != size || hdr->cls != cls || hdr->tag != tag) {
        record_validation_error();
        RMJ_LOGE("memory",
                 "Allocation free mismatch on ptr=%p: got (size=%zu, cls=%s, tag=%s), expected (size=%zu, cls=%s, tag=%s)",
                 ptr, size, rmj_alloc_class_name(cls), rmj_mem_tag_name(tag),
                 hdr->user_size, rmj_alloc_class_name(hdr->cls), rmj_mem_tag_name(hdr->tag));
        eff_size = hdr->user_size;
        eff_cls = hdr->cls;
        eff_tag = hdr->tag;
    }
    raw = hdr->raw_ptr;
    hdr->magic = RMJ_ALLOC_MAGIC_FREED;
#endif

    rmj_platform_aligned_free(raw);

    if (rmj_valid_class_tag(eff_cls, eff_tag) && mem_enter()) {
        rmj_mutex_lock(&g_mem.lock);
        if (g_mem.stats.total_live_bytes >= (rmj_u64)eff_size) {
            g_mem.stats.total_live_bytes -= (rmj_u64)eff_size;
        }
        g_mem.stats.total_free_count++;

        rmj_mem_bucket_stats* cb = &g_mem.stats.by_class[eff_cls];
        if (cb->live_bytes >= (rmj_u64)eff_size) cb->live_bytes -= (rmj_u64)eff_size;
        cb->free_count++;

        rmj_mem_bucket_stats* tb = &g_mem.stats.by_tag[eff_tag];
        if (tb->live_bytes >= (rmj_u64)eff_size) tb->live_bytes -= (rmj_u64)eff_size;
        tb->free_count++;
        rmj_mutex_unlock(&g_mem.lock);
        mem_leave();
    }
}

static void* rmj_default_realloc_cb(
    void* user_data,
    void* ptr,
    rmj_usize old_size,
    rmj_usize new_size,
    rmj_usize alignment,
    rmj_alloc_class cls,
    rmj_mem_tag tag
) {
    if (!ptr) {
        return rmj_default_alloc_cb(user_data, new_size, alignment, cls, tag);
    }
    if (!RMJ_IS_POW2(alignment) || alignment > RMJ_MAX_ALLOC_ALIGN || !rmj_valid_class_tag(cls, tag)) {
        return NULL;
    }
    if (new_size == 0U) {
        rmj_default_free_cb(user_data, ptr, old_size, cls, tag);
        return NULL;
    }
#ifndef NDEBUG
    const rmj_alloc_hdr* hdr = (const rmj_alloc_hdr*)(const void*)((const rmj_u8*)ptr - sizeof(rmj_alloc_hdr));
    if (hdr->magic != RMJ_ALLOC_MAGIC_LIVE || hdr->owner != &g_default_allocator) {
        record_validation_error();
        RMJ_LOGE("memory", "Invalid/foreign allocator realloc detected on ptr=%p", ptr);
        return NULL;
    }
    if (hdr->user_size != old_size || hdr->cls != cls || hdr->tag != tag) {
        record_validation_error();
        RMJ_LOGE("memory",
                 "Allocation realloc mismatch on ptr=%p: got (size=%zu, cls=%s, tag=%s), expected (size=%zu, cls=%s, tag=%s)",
                 ptr, old_size, rmj_alloc_class_name(cls), rmj_mem_tag_name(tag),
                 hdr->user_size, rmj_alloc_class_name(hdr->cls), rmj_mem_tag_name(hdr->tag));
        old_size = hdr->user_size;
        cls = hdr->cls;
        tag = hdr->tag;
    }
#endif
    rmj_usize delta = (new_size > old_size) ? (new_size - old_size) : 0U;
    void* next = rmj_default_alloc_with_delta(new_size, delta, alignment, cls, tag);
    if (!next) return NULL;
    rmj_usize copy_bytes = RMJ_MIN(old_size, new_size);
    if (copy_bytes > 0U) {
        memcpy(next, ptr, copy_bytes);
    }
    rmj_default_free_cb(user_data, ptr, old_size, cls, tag);
    return next;
}

static const rmj_allocator g_default_allocator = {
    .alloc = rmj_default_alloc_cb,
    .realloc = rmj_default_realloc_cb,
    .free = rmj_default_free_cb,
    .user_data = NULL
};

static _Atomic int g_mem_state = 0; /* 0=uninit, 1=initing, 2=ready, 3=shutting_down */
static _Atomic rmj_u64 g_mem_callers = 0ULL;

static bool mem_enter(void) {
    if (atomic_load_explicit(&g_mem_state, memory_order_acquire) != 2) return false;
    atomic_fetch_add_explicit(&g_mem_callers, 1ULL, memory_order_acq_rel);
    if (atomic_load_explicit(&g_mem_state, memory_order_acquire) != 2) {
        atomic_fetch_sub_explicit(&g_mem_callers, 1ULL, memory_order_release);
        return false;
    }
    return true;
}

static void mem_leave(void) {
    atomic_fetch_sub_explicit(&g_mem_callers, 1ULL, memory_order_release);
}

rmj_result rmj_memory_init(void) {
    for (;;) {
        int st = atomic_load_explicit(&g_mem_state, memory_order_acquire);
        if (st == 2) return RMJ_OK;
        if (st == 0) {
            int expected = 0;
            if (atomic_compare_exchange_strong_explicit(&g_mem_state, &expected, 1,
                                                        memory_order_acq_rel, memory_order_acquire)) {
                memset(&g_mem.stats, 0, sizeof(g_mem.stats));
                atomic_init(&g_mem.validation_errors, 0ULL);
                rmj_result r = rmj_mutex_init(&g_mem.lock);
                if (!rmj_result_is_ok(r)) {
                    atomic_store_explicit(&g_mem_state, 0, memory_order_release);
                    return r;
                }
                atomic_store_explicit(&g_mem.initialized, true, memory_order_release);
                atomic_store_explicit(&g_mem_state, 2, memory_order_release);
                return RMJ_OK;
            }
        }
        /* Wait briefly for concurrent init (1) or shutdown (3) to complete */
    }
}

void rmj_memory_shutdown(void) {
    int expected = 2;
    if (!atomic_compare_exchange_strong_explicit(&g_mem_state, &expected, 3,
                                                 memory_order_acq_rel, memory_order_acquire)) {
        return;
    }
    atomic_store_explicit(&g_mem.initialized, false, memory_order_release);
    while (atomic_load_explicit(&g_mem_callers, memory_order_acquire) != 0ULL) {
        /* Drain active lock callers before reading final stats & destroying mutex */
    }
    rmj_mutex_lock(&g_mem.lock);
    rmj_u64 leaked_bytes = g_mem.stats.total_live_bytes;
    rmj_u64 leaked_allocs = (g_mem.stats.total_alloc_count >= g_mem.stats.total_free_count)
        ? (g_mem.stats.total_alloc_count - g_mem.stats.total_free_count) : 0ULL;
    rmj_mutex_unlock(&g_mem.lock);
    if (leaked_allocs > 0U || leaked_bytes > 0U) {
        RMJ_LOGE("memory", "Leak check failed: %llu live alloc(s), %llu byte(s)",
                 (unsigned long long)leaked_allocs, (unsigned long long)leaked_bytes);
    }
    rmj_mutex_destroy(&g_mem.lock);
    atomic_store_explicit(&g_mem_state, 0, memory_order_release);
}

const rmj_allocator* rmj_memory_default_allocator(void) {
    return &g_default_allocator;
}

rmj_result rmj_memory_set_tag_budget(rmj_mem_tag tag, rmj_u64 budget_bytes) {
    if ((rmj_u32)tag >= (rmj_u32)RMJ_MEM_TAG_COUNT) return RMJ_ERR_INVALID_ARG;
    if (!mem_enter()) return RMJ_ERR_INVALID_STATE;
    rmj_mutex_lock(&g_mem.lock);
    g_mem.stats.by_tag[tag].budget_bytes = budget_bytes;
    rmj_mutex_unlock(&g_mem.lock);
    mem_leave();
    return RMJ_OK;
}

void rmj_memory_get_stats(rmj_mem_stats* out_stats) {
    if (!out_stats) return;
    if (!mem_enter()) {
        memset(out_stats, 0, sizeof(*out_stats));
        return;
    }
    rmj_mutex_lock(&g_mem.lock);
    *out_stats = g_mem.stats;
    rmj_mutex_unlock(&g_mem.lock);
    mem_leave();
}

rmj_u64 rmj_memory_validation_errors(void) {
    return atomic_load_explicit(&g_mem.validation_errors, memory_order_relaxed);
}

rmj_u64 rmj_memory_check_leaks(bool log_leaks) {
    if (!mem_enter()) return 0U;
    rmj_u64 leaks = 0U;
    rmj_mutex_lock(&g_mem.lock);
    if (g_mem.stats.total_alloc_count > g_mem.stats.total_free_count) {
        leaks = g_mem.stats.total_alloc_count - g_mem.stats.total_free_count;
    }
    rmj_mem_stats snap = g_mem.stats;
    rmj_mutex_unlock(&g_mem.lock);
    mem_leave();

    if (log_leaks && leaks > 0U) {
        RMJ_LOGE("memory", "Detected %llu leaked allocations (%llu bytes live)",
                 (unsigned long long)leaks, (unsigned long long)snap.total_live_bytes);
        for (rmj_u32 i = 0U; i < (rmj_u32)RMJ_MEM_TAG_COUNT; ++i) {
            const rmj_mem_bucket_stats* b = &snap.by_tag[i];
            if (b->live_bytes > 0U || b->alloc_count != b->free_count) {
                RMJ_LOGE("memory", "  tag[%s]: %llu live bytes (%llu allocs / %llu frees)",
                         g_tag_names[i],
                         (unsigned long long)b->live_bytes,
                         (unsigned long long)b->alloc_count,
                         (unsigned long long)b->free_count);
            }
        }
    }
    rmj_u64 verr = rmj_memory_validation_errors();
    if (log_leaks && verr > 0U) {
        RMJ_LOGE("memory", "Detected %llu dev-mode memory validation error(s)", (unsigned long long)verr);
    }
    return leaks;
}

void* rmj_alloc_aligned(
    const rmj_allocator* a,
    rmj_usize size,
    rmj_usize alignment,
    rmj_alloc_class cls,
    rmj_mem_tag tag
) {
    const rmj_allocator* eff = a ? a : &g_default_allocator;
    if (!eff->alloc) return NULL;
    return eff->alloc(eff->user_data, size, alignment, cls, tag);
}

void* rmj_realloc_aligned(
    const rmj_allocator* a,
    void* ptr,
    rmj_usize old_size,
    rmj_usize new_size,
    rmj_usize alignment,
    rmj_alloc_class cls,
    rmj_mem_tag tag
) {
    const rmj_allocator* eff = a ? a : &g_default_allocator;
    if (!eff->realloc) return NULL;
    return eff->realloc(eff->user_data, ptr, old_size, new_size, alignment, cls, tag);
}

void rmj_free_aligned(
    const rmj_allocator* a,
    void* ptr,
    rmj_usize size,
    rmj_alloc_class cls,
    rmj_mem_tag tag
) {
    if (!ptr) return;
    const rmj_allocator* eff = a ? a : &g_default_allocator;
    if (!eff->free) return;
    eff->free(eff->user_data, ptr, size, cls, tag);
}

/* ============================================================================
 * Linear Arena Allocator
 * ============================================================================ */

rmj_result rmj_arena_init(rmj_arena* arena, const rmj_arena_desc* desc) {
    if (!arena || !desc || desc->struct_size < sizeof(rmj_arena_desc) || desc->capacity == 0U) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!rmj_valid_class_tag(desc->cls, desc->tag)) {
        return RMJ_ERR_INVALID_ARG;
    }
    memset(arena, 0, sizeof(*arena));
    const rmj_allocator* parent = desc->parent ? desc->parent : &g_default_allocator;
    rmj_u8* base = (rmj_u8*)rmj_alloc_aligned(parent, desc->capacity, 64U, desc->cls, desc->tag);
    if (!base) return RMJ_ERR_OUT_OF_MEMORY;

    arena->parent = parent;
    arena->base = base;
    arena->capacity = desc->capacity;
    arena->offset = 0U;
    arena->peak = 0U;
    arena->cls = desc->cls;
    arena->tag = desc->tag;
    return RMJ_OK;
}

void rmj_arena_destroy(rmj_arena* arena) {
    if (!arena) return;
    if (arena->base) {
        rmj_free_aligned(arena->parent, arena->base, arena->capacity, arena->cls, arena->tag);
    }
    memset(arena, 0, sizeof(*arena));
}

void* rmj_arena_alloc(rmj_arena* arena, rmj_usize size, rmj_usize alignment) {
    if (!arena || !arena->base || size == 0U || !RMJ_IS_POW2(alignment) ||
        alignment > RMJ_MAX_ALLOC_ALIGN) {
        return NULL;
    }
    uintptr_t cur = (uintptr_t)(arena->base + arena->offset);
    uintptr_t mask = (uintptr_t)(alignment - 1U);
    if (cur > UINTPTR_MAX - mask) return NULL;
    uintptr_t aligned_addr = (cur + mask) & ~mask;
    rmj_usize pad = (rmj_usize)(aligned_addr - cur);
    if (pad > arena->capacity - arena->offset || size > arena->capacity - arena->offset - pad) {
        return NULL;
    }
    arena->offset += pad + size;
    if (arena->offset > arena->peak) arena->peak = arena->offset;
    return (void*)aligned_addr;
}

void rmj_arena_reset(rmj_arena* arena) {
    if (!arena) return;
#ifndef NDEBUG
    if (arena->base && arena->offset > 0U) {
        memset(arena->base, 0xCD, arena->offset);
    }
#endif
    arena->offset = 0U;
}

rmj_arena_mark rmj_arena_mark_get(const rmj_arena* arena) {
    rmj_arena_mark m = { arena ? arena->offset : 0U };
    return m;
}

void rmj_arena_rewind(rmj_arena* arena, rmj_arena_mark mark) {
    if (!arena || !arena->base) return;
    if (mark.offset > arena->offset) {
        record_validation_error();
        RMJ_LOGE("memory", "Invalid out-of-order arena rewind (mark=%zu > offset=%zu)",
                 mark.offset, arena->offset);
        return;
    }
#ifndef NDEBUG
    if (arena->offset > mark.offset) {
        memset(arena->base + mark.offset, 0xCD, arena->offset - mark.offset);
    }
#endif
    arena->offset = mark.offset;
}

/* ============================================================================
 * O(1) Fixed-Size Slot Pool Allocator
 * ============================================================================ */

rmj_result rmj_pool_init(rmj_pool* pool, const rmj_pool_desc* desc) {
    if (!pool || !desc || desc->struct_size < sizeof(rmj_pool_desc) ||
        desc->block_size == 0U || desc->capacity == 0U) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!rmj_valid_class_tag(desc->cls, desc->tag)) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_usize align = desc->block_align ? desc->block_align : 16U;
    if (!RMJ_IS_POW2(align) || align > RMJ_MAX_ALLOC_ALIGN) return RMJ_ERR_INVALID_ARG;
    if (align < sizeof(void*)) align = sizeof(void*);

    if (desc->block_size > SIZE_MAX - (align - 1U)) return RMJ_ERR_INVALID_ARG;
    rmj_usize stride = (rmj_usize)RMJ_ALIGN_UP(desc->block_size, align);
    rmj_usize data_bytes = 0U;
    rmj_usize free_bytes = 0U;
    if (stride == 0U ||
        !rmj_mul_size_checked((rmj_usize)desc->capacity, stride, &data_bytes) ||
        !rmj_mul_size_checked((rmj_usize)desc->capacity, sizeof(rmj_u32), &free_bytes)) {
        return RMJ_ERR_OUT_OF_MEMORY;
    }

    memset(pool, 0, sizeof(*pool));
    const rmj_allocator* parent = desc->parent ? desc->parent : &g_default_allocator;
    rmj_u8* base = (rmj_u8*)rmj_alloc_aligned(parent, data_bytes, align, desc->cls, desc->tag);
    if (!base) return RMJ_ERR_OUT_OF_MEMORY;
    rmj_u32* fstack = (rmj_u32*)rmj_alloc_aligned(parent, free_bytes, _Alignof(rmj_u32), desc->cls, desc->tag);
    rmj_u8* occ = (rmj_u8*)rmj_alloc_aligned(parent, (rmj_usize)desc->capacity, _Alignof(rmj_u8), desc->cls, desc->tag);
    if (!fstack || !occ) {
        rmj_free_aligned(parent, occ, (rmj_usize)desc->capacity, desc->cls, desc->tag);
        rmj_free_aligned(parent, fstack, free_bytes, desc->cls, desc->tag);
        rmj_free_aligned(parent, base, data_bytes, desc->cls, desc->tag);
        return RMJ_ERR_OUT_OF_MEMORY;
    }

    for (rmj_u32 i = 0U; i < desc->capacity; ++i) {
        fstack[i] = desc->capacity - 1U - i;
        occ[i] = 0U;
    }

    pool->parent = parent;
    pool->base = base;
    pool->free_stack = fstack;
    pool->occupied = occ;
    pool->block_size = stride;
    pool->block_align = align;
    pool->capacity = desc->capacity;
    pool->free_top = desc->capacity;
    pool->cls = desc->cls;
    pool->tag = desc->tag;
    return RMJ_OK;
}

void rmj_pool_destroy(rmj_pool* pool) {
    if (!pool) return;
    if (pool->base) {
        rmj_free_aligned(pool->parent, pool->base, pool->block_size * (rmj_usize)pool->capacity, pool->cls, pool->tag);
    }
    if (pool->free_stack) {
        rmj_free_aligned(pool->parent, pool->free_stack, sizeof(rmj_u32) * (rmj_usize)pool->capacity, pool->cls, pool->tag);
    }
    if (pool->occupied) {
        rmj_free_aligned(pool->parent, pool->occupied, (rmj_usize)pool->capacity, pool->cls, pool->tag);
    }
    memset(pool, 0, sizeof(*pool));
}

void* rmj_pool_alloc(rmj_pool* pool) {
    if (!pool || !pool->base || pool->free_top == 0U) return NULL;
    rmj_u32 slot = pool->free_stack[--pool->free_top];
    pool->occupied[slot] = 1U;
    return pool->base + (rmj_usize)slot * pool->block_size;
}

rmj_result rmj_pool_free(rmj_pool* pool, void* ptr) {
    if (!pool || !pool->base) return RMJ_ERR_INVALID_STATE;
    if (!ptr) return RMJ_OK;
    uintptr_t p_addr = (uintptr_t)ptr;
    uintptr_t base_addr = (uintptr_t)pool->base;
    rmj_usize total = pool->block_size * (rmj_usize)pool->capacity;
    if (p_addr < base_addr || p_addr >= base_addr + total) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_usize offset = (rmj_usize)(p_addr - base_addr);
    if ((offset % pool->block_size) != 0U) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_u32 slot = (rmj_u32)(offset / pool->block_size);
    if (!pool->occupied[slot]) {
        return RMJ_ERR_INVALID_ARG; /* Double-free rejected */
    }
    if (pool->free_top >= pool->capacity) {
        return RMJ_ERR_INVALID_STATE;
    }
    pool->occupied[slot] = 0U;
    pool->free_stack[pool->free_top++] = slot;
    return RMJ_OK;
}

rmj_u32 rmj_pool_live_count(const rmj_pool* pool) {
    if (!pool) return 0U;
    return pool->capacity - pool->free_top;
}
