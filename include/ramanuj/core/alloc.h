#ifndef RAMANUJ_CORE_ALLOC_H
#define RAMANUJ_CORE_ALLOC_H

#include "result.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Memory & Ownership API (architecture/04_memory_and_ownership.md).
 *
 * Contract:
 *  - Every engine allocation goes through rmj_allocator callbacks.
 *  - Alignments must be powers of two >= sizeof(void*).
 *  - size == 0 alloc returns NULL cleanly without error side effects.
 *  - Owned memory must be freed via the same allocator/class/tag that created it.
 */

typedef enum rmj_alloc_class {
    RMJ_ALLOC_SYSTEM = 0,
    RMJ_ALLOC_PERSISTENT,
    RMJ_ALLOC_ARENA,
    RMJ_ALLOC_FRAME,
    RMJ_ALLOC_SCRATCH,
    RMJ_ALLOC_POOL,
    RMJ_ALLOC_ASSET,
    RMJ_ALLOC_STREAMING,
    RMJ_ALLOC_CLASS_COUNT
} rmj_alloc_class;

typedef enum rmj_mem_tag {
    RMJ_MEM_CORE = 0,
    RMJ_MEM_JOBS,
    RMJ_MEM_EVENTS,
    RMJ_MEM_ECS,
    RMJ_MEM_ASSETS,
    RMJ_MEM_SERIALIZATION,
    RMJ_MEM_WORLD,
    RMJ_MEM_PHYSICS,
    RMJ_MEM_ANIMATION,
    RMJ_MEM_AI,
    RMJ_MEM_RENDER,
    RMJ_MEM_AUDIO,
    RMJ_MEM_VFX,
    RMJ_MEM_UI,
    RMJ_MEM_SCRIPT,
    RMJ_MEM_NETWORK,
    RMJ_MEM_EDITOR,
    RMJ_MEM_TEST,
    RMJ_MEM_TAG_COUNT
} rmj_mem_tag;

typedef struct rmj_allocator {
    void* (*alloc)(void* user_data, rmj_usize size, rmj_usize alignment,
                   rmj_alloc_class cls, rmj_mem_tag tag);
    void* (*realloc)(void* user_data, void* ptr, rmj_usize old_size,
                     rmj_usize new_size, rmj_usize alignment,
                     rmj_alloc_class cls, rmj_mem_tag tag);
    void  (*free)(void* user_data, void* ptr, rmj_usize size,
                  rmj_alloc_class cls, rmj_mem_tag tag);
    void* user_data;
} rmj_allocator;

typedef struct rmj_mem_bucket_stats {
    rmj_u64 live_bytes;
    rmj_u64 peak_bytes;
    rmj_u64 alloc_count;
    rmj_u64 free_count;
    rmj_u64 budget_bytes; /* 0 = unlimited */
    rmj_u64 budget_rejects;
} rmj_mem_bucket_stats;

typedef struct rmj_mem_stats {
    rmj_u64 total_live_bytes;
    rmj_u64 total_peak_bytes;
    rmj_u64 total_alloc_count;
    rmj_u64 total_free_count;
    rmj_mem_bucket_stats by_class[RMJ_ALLOC_CLASS_COUNT];
    rmj_mem_bucket_stats by_tag[RMJ_MEM_TAG_COUNT];
} rmj_mem_stats;

/* Lifecycle for the default tracked system allocator. Thread-safe once initialized. */
RMJ_API rmj_result rmj_memory_init(void);
RMJ_API void       rmj_memory_shutdown(void);

/* Borrowed pointer valid between rmj_memory_init and rmj_memory_shutdown. */
RMJ_API const rmj_allocator* rmj_memory_default_allocator(void);

/* Set per-tag memory ceiling in bytes (0 removes ceiling). Thread-safe. */
RMJ_API rmj_result rmj_memory_set_tag_budget(rmj_mem_tag tag, rmj_u64 budget_bytes);

/* Copy a thread-safe snapshot of allocation diagnostics. */
RMJ_API void rmj_memory_get_stats(rmj_mem_stats* out_stats);

#define RMJ_MAX_ALLOC_ALIGN ((rmj_usize)1U << 22) /* 4 MiB ceiling prevents overflow/absurd alignments */

/* Returns number of live allocations remaining across all tags. Logs leaks if log_leaks is true. */
RMJ_API rmj_u64 rmj_memory_check_leaks(bool log_leaks);

/* Returns count of dev-mode ownership/size/class/tag mismatches, double-frees, or invalid arena rewinds. */
RMJ_API rmj_u64 rmj_memory_validation_errors(void);

/* Human-readable names for diagnostics. */
RMJ_API const char* rmj_mem_tag_name(rmj_mem_tag tag);
RMJ_API const char* rmj_alloc_class_name(rmj_alloc_class cls);

/* Helper wrappers enforcing null/alignment checks cleanly. */
RMJ_API void* rmj_alloc_aligned(const rmj_allocator* a, rmj_usize size, rmj_usize alignment,
                                rmj_alloc_class cls, rmj_mem_tag tag);
RMJ_API void* rmj_realloc_aligned(const rmj_allocator* a, void* ptr, rmj_usize old_size,
                                  rmj_usize new_size, rmj_usize alignment,
                                  rmj_alloc_class cls, rmj_mem_tag tag);
RMJ_API void  rmj_free_aligned(const rmj_allocator* a, void* ptr, rmj_usize size,
                               rmj_alloc_class cls, rmj_mem_tag tag);

/*
 * Scoped Linear Arena Allocator (frame / scratch / temporary work).
 * Not internally synchronized: use one arena per thread or synchronize externally.
 */
typedef struct rmj_arena {
    const rmj_allocator* parent;
    rmj_u8* base;
    rmj_usize capacity;
    rmj_usize offset;
    rmj_usize peak;
    rmj_alloc_class cls;
    rmj_mem_tag tag;
} rmj_arena;

typedef struct rmj_arena_mark {
    rmj_usize offset;
} rmj_arena_mark;

typedef struct rmj_arena_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    const rmj_allocator* parent; /* NULL uses default allocator */
    rmj_usize capacity;
    rmj_alloc_class cls;
    rmj_mem_tag tag;
} rmj_arena_desc;

RMJ_API rmj_result     rmj_arena_init(rmj_arena* arena, const rmj_arena_desc* desc);
RMJ_API void           rmj_arena_destroy(rmj_arena* arena);
RMJ_API void*          rmj_arena_alloc(rmj_arena* arena, rmj_usize size, rmj_usize alignment);
RMJ_API void           rmj_arena_reset(rmj_arena* arena);
RMJ_API rmj_arena_mark rmj_arena_mark_get(const rmj_arena* arena);
RMJ_API void           rmj_arena_rewind(rmj_arena* arena, rmj_arena_mark mark);

/*
 * O(1) Fixed-Size Slot Pool Allocator.
 * Not internally synchronized: caller synchronizes if shared across threads.
 */
typedef struct rmj_pool {
    const rmj_allocator* parent;
    rmj_u8* base;
    rmj_u32* free_stack;
    rmj_u8* occupied;
    rmj_usize block_size;
    rmj_usize block_align;
    rmj_u32 capacity;
    rmj_u32 free_top;
    rmj_alloc_class cls;
    rmj_mem_tag tag;
} rmj_pool;

typedef struct rmj_pool_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    const rmj_allocator* parent; /* NULL uses default allocator */
    rmj_usize block_size;
    rmj_usize block_align; /* 0 defaults to max(sizeof(void*), 16) */
    rmj_u32 capacity;
    rmj_alloc_class cls;
    rmj_mem_tag tag;
} rmj_pool_desc;

RMJ_API rmj_result rmj_pool_init(rmj_pool* pool, const rmj_pool_desc* desc);
RMJ_API void       rmj_pool_destroy(rmj_pool* pool);
RMJ_API void*      rmj_pool_alloc(rmj_pool* pool);
RMJ_API rmj_result rmj_pool_free(rmj_pool* pool, void* ptr);
RMJ_API rmj_u32    rmj_pool_live_count(const rmj_pool* pool);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_CORE_ALLOC_H */
