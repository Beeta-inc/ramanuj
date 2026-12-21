#ifndef RAMANUJ_CORE_ALLOC_H
#define RAMANUJ_CORE_ALLOC_H

#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum rmj_mem_tag {
    RMJ_MEM_CORE = 0,
    RMJ_MEM_ARENA,
    RMJ_MEM_RENDER,
    RMJ_MEM_VULKAN,
    RMJ_MEM_OPENGL,
    RMJ_MEM_BVH,
    RMJ_MEM_PHYSICS,
    RMJ_MEM_WORLD,
    RMJ_MEM_NPC,
    RMJ_MEM_ENGINE,
    RMJ_MEM_SCRIPT,
    RMJ_MEM_TAG_COUNT
} rmj_mem_tag;

typedef struct rmj_alloc_tag_stats {
    size_t live_bytes;
    size_t peak_bytes;
    u64 alloc_count;
    u64 free_count;
} rmj_alloc_tag_stats;

typedef struct rmj_alloc_stats {
    size_t total_live_bytes;
    size_t total_peak_bytes;
    u64 total_allocs;
    u64 total_frees;
    rmj_alloc_tag_stats by_tag[RMJ_MEM_TAG_COUNT];
} rmj_alloc_stats;

void* rmj_alloc(rmj_mem_tag tag, size_t size);
void* rmj_calloc(rmj_mem_tag tag, size_t count, size_t elem_size);
void* rmj_realloc(rmj_mem_tag tag, void* ptr, size_t new_size);
void  rmj_free(rmj_mem_tag tag, void* ptr);

rmj_alloc_stats rmj_alloc_get_stats(void);
const char* rmj_mem_tag_name(rmj_mem_tag tag);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_CORE_ALLOC_H */
