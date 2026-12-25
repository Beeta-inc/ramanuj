#ifndef RAMANUJ_CORE_HANDLE_H
#define RAMANUJ_CORE_HANDLE_H

#include "alloc.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Generation-checked handles (architecture/03_public_c_api.md & 05_ecs_and_data_model.md).
 *
 * Zero-initialized handle {0, 0} is always invalid.
 * Live handles always have generation >= 1.
 */
typedef struct rmj_handle {
    rmj_u32 index;
    rmj_u32 generation;
} rmj_handle;

#define RMJ_HANDLE_INVALID ((rmj_handle){ 0U, 0U })

static inline bool rmj_handle_is_valid(rmj_handle h) {
    return h.generation != 0U;
}

static inline bool rmj_handle_eq(rmj_handle a, rmj_handle b) {
    return (a.index == b.index) && (a.generation == b.generation);
}

typedef struct rmj_handle_pool {
    const rmj_allocator* alloc;
    rmj_u32* generations;
    rmj_u8* alive;
    rmj_u32* free_list;
    rmj_u32 capacity;
    rmj_u32 free_count;
    rmj_u32 high_water;
    rmj_u32 live_count;
    rmj_u32 retired_count;
    rmj_u32 max_generation;
    rmj_mem_tag tag;
} rmj_handle_pool;

typedef struct rmj_handle_pool_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    const rmj_allocator* alloc; /* NULL uses default allocator */
    rmj_u32 initial_capacity;   /* Must be > 0 */
    rmj_mem_tag tag;
    rmj_u32 max_generation;     /* 0 = UINT32_MAX; slots retire permanently when exhausted */
} rmj_handle_pool_desc;

/* Caller owns rmj_handle_pool storage. Not internally synchronized. */
RMJ_API rmj_result rmj_handle_pool_init(rmj_handle_pool* pool, const rmj_handle_pool_desc* desc);
RMJ_API void       rmj_handle_pool_destroy(rmj_handle_pool* pool);

RMJ_API rmj_result rmj_handle_pool_alloc(rmj_handle_pool* pool, rmj_handle* out_handle);
RMJ_API rmj_result rmj_handle_pool_free(rmj_handle_pool* pool, rmj_handle handle);
RMJ_API rmj_result rmj_handle_pool_validate(const rmj_handle_pool* pool, rmj_handle handle);
RMJ_API bool       rmj_handle_pool_is_alive(const rmj_handle_pool* pool, rmj_handle handle);
RMJ_API rmj_u32    rmj_handle_pool_live_count(const rmj_handle_pool* pool);
RMJ_API rmj_u32    rmj_handle_pool_retired_count(const rmj_handle_pool* pool);
RMJ_API rmj_u32    rmj_handle_pool_capacity(const rmj_handle_pool* pool);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_CORE_HANDLE_H */
