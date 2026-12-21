#include "ramanuj/core/alloc.h"
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>

#define RMJ_ALLOC_MAGIC 0x524D4A41u /* "RMJA" */

typedef struct rmj_alloc_hdr {
    _Alignas(max_align_t) u32 magic;
    u32 tag;
    size_t size;
} rmj_alloc_hdr;

_Static_assert((sizeof(rmj_alloc_hdr) % _Alignof(max_align_t)) == 0,
               "Allocation header must preserve max_align_t alignment");

static atomic_size_t g_live_bytes[RMJ_MEM_TAG_COUNT];
static atomic_size_t g_peak_bytes[RMJ_MEM_TAG_COUNT];
static atomic_uint_fast64_t g_alloc_cnt[RMJ_MEM_TAG_COUNT];
static atomic_uint_fast64_t g_free_cnt[RMJ_MEM_TAG_COUNT];

static void record_add(rmj_mem_tag tag, size_t sz) {
    u32 t = (tag < RMJ_MEM_TAG_COUNT) ? (u32)tag : (u32)RMJ_MEM_CORE;
    size_t now = atomic_fetch_add(&g_live_bytes[t], sz) + sz;
    size_t prev_peak = atomic_load(&g_peak_bytes[t]);
    while (now > prev_peak && !atomic_compare_exchange_weak(&g_peak_bytes[t], &prev_peak, now)) {}
    atomic_fetch_add(&g_alloc_cnt[t], 1);
}

static void record_sub(rmj_mem_tag tag, size_t sz) {
    u32 t = (tag < RMJ_MEM_TAG_COUNT) ? (u32)tag : (u32)RMJ_MEM_CORE;
    atomic_fetch_sub(&g_live_bytes[t], sz);
    atomic_fetch_add(&g_free_cnt[t], 1);
}

void* rmj_alloc(rmj_mem_tag tag, size_t size) {
    if (size == 0) size = 1;
    rmj_alloc_hdr* hdr = (rmj_alloc_hdr*)malloc(sizeof(rmj_alloc_hdr) + size);
    if (!hdr) return NULL;
    hdr->magic = RMJ_ALLOC_MAGIC;
    hdr->tag = (u32)tag;
    hdr->size = size;
    record_add(tag, size);
    return (void*)(hdr + 1);
}

void* rmj_calloc(rmj_mem_tag tag, size_t count, size_t elem_size) {
    size_t total = count * elem_size;
    void* p = rmj_alloc(tag, total);
    if (p && total > 0) memset(p, 0, total);
    return p;
}

void* rmj_realloc(rmj_mem_tag tag, void* ptr, size_t new_size) {
    if (!ptr) return rmj_alloc(tag, new_size);
    if (new_size == 0) {
        rmj_free(tag, ptr);
        return NULL;
    }
    rmj_alloc_hdr* old_hdr = ((rmj_alloc_hdr*)ptr) - 1;
    if (old_hdr->magic != RMJ_ALLOC_MAGIC) return NULL;

    size_t old_sz = old_hdr->size;
    rmj_mem_tag old_tag = (rmj_mem_tag)old_hdr->tag;
    rmj_alloc_hdr* new_hdr = (rmj_alloc_hdr*)realloc(old_hdr, sizeof(rmj_alloc_hdr) + new_size);
    if (!new_hdr) return NULL;

    record_sub(old_tag, old_sz);
    new_hdr->tag = (u32)tag;
    new_hdr->size = new_size;
    record_add(tag, new_size);
    return (void*)(new_hdr + 1);
}

void rmj_free(rmj_mem_tag tag, void* ptr) {
    if (!ptr) return;
    rmj_alloc_hdr* hdr = ((rmj_alloc_hdr*)ptr) - 1;
    if (hdr->magic != RMJ_ALLOC_MAGIC) return;
    rmj_mem_tag actual_tag = (hdr->tag < RMJ_MEM_TAG_COUNT) ? (rmj_mem_tag)hdr->tag : tag;
    size_t sz = hdr->size;
    hdr->magic = 0;
    record_sub(actual_tag, sz);
    free(hdr);
}

rmj_alloc_stats rmj_alloc_get_stats(void) {
    rmj_alloc_stats st;
    memset(&st, 0, sizeof(st));
    for (u32 i = 0; i < RMJ_MEM_TAG_COUNT; ++i) {
        st.by_tag[i].live_bytes = atomic_load(&g_live_bytes[i]);
        st.by_tag[i].peak_bytes = atomic_load(&g_peak_bytes[i]);
        st.by_tag[i].alloc_count = (u64)atomic_load(&g_alloc_cnt[i]);
        st.by_tag[i].free_count = (u64)atomic_load(&g_free_cnt[i]);
        st.total_live_bytes += st.by_tag[i].live_bytes;
        st.total_peak_bytes += st.by_tag[i].peak_bytes;
        st.total_allocs += st.by_tag[i].alloc_count;
        st.total_frees += st.by_tag[i].free_count;
    }
    return st;
}

const char* rmj_mem_tag_name(rmj_mem_tag tag) {
    static const char* names[RMJ_MEM_TAG_COUNT] = {
        "Core", "Arena", "Render", "Vulkan", "OpenGL",
        "BVH", "Physics", "World", "NPC", "Engine", "Script"
    };
    return (tag < RMJ_MEM_TAG_COUNT) ? names[tag] : "Unknown";
}
