#include "ramanuj/core/handle.h"

#include <string.h>

static rmj_result rmj_handle_pool_grow(rmj_handle_pool* pool, rmj_u32 new_cap) {
    if (new_cap <= pool->capacity) return RMJ_OK;
    rmj_usize new_u32_bytes = 0U;
    rmj_usize new_u8_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)new_cap, sizeof(rmj_u32), &new_u32_bytes) ||
        !rmj_mul_size_checked((rmj_usize)new_cap, sizeof(rmj_u8), &new_u8_bytes)) {
        return RMJ_ERR_CAPACITY;
    }
    const rmj_usize old_cap = (rmj_usize)pool->capacity;
    const rmj_usize old_u32_bytes = sizeof(rmj_u32) * old_cap;
    const rmj_usize old_u8_bytes  = sizeof(rmj_u8) * old_cap;

    rmj_u32* gens = (rmj_u32*)rmj_alloc_aligned(
        pool->alloc, new_u32_bytes, _Alignof(rmj_u32), RMJ_ALLOC_PERSISTENT, pool->tag
    );
    rmj_u8* alive = (rmj_u8*)rmj_alloc_aligned(
        pool->alloc, new_u8_bytes, _Alignof(rmj_u8), RMJ_ALLOC_PERSISTENT, pool->tag
    );
    rmj_u32* flist = (rmj_u32*)rmj_alloc_aligned(
        pool->alloc, new_u32_bytes, _Alignof(rmj_u32), RMJ_ALLOC_PERSISTENT, pool->tag
    );
    if (!gens || !alive || !flist) {
        rmj_free_aligned(pool->alloc, gens, new_u32_bytes, RMJ_ALLOC_PERSISTENT, pool->tag);
        rmj_free_aligned(pool->alloc, alive, new_u8_bytes, RMJ_ALLOC_PERSISTENT, pool->tag);
        rmj_free_aligned(pool->alloc, flist, new_u32_bytes, RMJ_ALLOC_PERSISTENT, pool->tag);
        return RMJ_ERR_OUT_OF_MEMORY;
    }

    if (old_cap > 0U) {
        memcpy(gens, pool->generations, old_u32_bytes);
        memcpy(alive, pool->alive, old_u8_bytes);
        if (pool->free_count > 0U) {
            memcpy(flist, pool->free_list, sizeof(rmj_u32) * (rmj_usize)pool->free_count);
        }
        rmj_free_aligned(pool->alloc, pool->generations, old_u32_bytes, RMJ_ALLOC_PERSISTENT, pool->tag);
        rmj_free_aligned(pool->alloc, pool->alive, old_u8_bytes, RMJ_ALLOC_PERSISTENT, pool->tag);
        rmj_free_aligned(pool->alloc, pool->free_list, old_u32_bytes, RMJ_ALLOC_PERSISTENT, pool->tag);
    }

    for (rmj_u32 i = pool->capacity; i < new_cap; ++i) {
        gens[i] = 1U;
        alive[i] = 0U;
    }
    pool->generations = gens;
    pool->alive = alive;
    pool->free_list = flist;
    pool->capacity = new_cap;
    return RMJ_OK;
}

rmj_result rmj_handle_pool_init(rmj_handle_pool* pool, const rmj_handle_pool_desc* desc) {
    if (!pool || !desc || desc->struct_size < sizeof(rmj_handle_pool_desc) ||
        desc->initial_capacity == 0U || (rmj_u32)desc->tag >= (rmj_u32)RMJ_MEM_TAG_COUNT) {
        return RMJ_ERR_INVALID_ARG;
    }
    memset(pool, 0, sizeof(*pool));
    pool->alloc = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    pool->tag = desc->tag;
    pool->max_generation = desc->max_generation ? desc->max_generation : UINT32_MAX;

    rmj_result r = rmj_handle_pool_grow(pool, desc->initial_capacity);
    if (!rmj_result_is_ok(r)) {
        rmj_handle_pool_destroy(pool);
        return r;
    }
    return RMJ_OK;
}

void rmj_handle_pool_destroy(rmj_handle_pool* pool) {
    if (!pool) return;
    const rmj_usize u32_bytes = sizeof(rmj_u32) * (rmj_usize)pool->capacity;
    const rmj_usize u8_bytes  = sizeof(rmj_u8) * (rmj_usize)pool->capacity;
    rmj_free_aligned(pool->alloc, pool->generations, u32_bytes, RMJ_ALLOC_PERSISTENT, pool->tag);
    rmj_free_aligned(pool->alloc, pool->alive, u8_bytes, RMJ_ALLOC_PERSISTENT, pool->tag);
    rmj_free_aligned(pool->alloc, pool->free_list, u32_bytes, RMJ_ALLOC_PERSISTENT, pool->tag);
    memset(pool, 0, sizeof(*pool));
}

rmj_result rmj_handle_pool_alloc(rmj_handle_pool* pool, rmj_handle* out_handle) {
    if (!pool || !out_handle) return RMJ_ERR_INVALID_ARG;
    *out_handle = RMJ_HANDLE_INVALID;
    if (!pool->generations) return RMJ_ERR_INVALID_STATE;

    rmj_u32 idx = 0U;
    if (pool->free_count > 0U) {
        idx = pool->free_list[--pool->free_count];
    } else {
        if (pool->high_water >= pool->capacity) {
            if (pool->capacity == UINT32_MAX) return RMJ_ERR_CAPACITY;
            rmj_u32 next_cap = (pool->capacity > UINT32_MAX / 2U) ? UINT32_MAX : (pool->capacity * 2U);
            rmj_result gr = rmj_handle_pool_grow(pool, next_cap);
            if (!rmj_result_is_ok(gr)) return gr;
        }
        idx = pool->high_water++;
    }

    pool->alive[idx] = 1U;
    pool->live_count++;
    out_handle->index = idx;
    out_handle->generation = pool->generations[idx];
    return RMJ_OK;
}

rmj_result rmj_handle_pool_validate(const rmj_handle_pool* pool, rmj_handle handle) {
    if (!pool || !pool->generations) return RMJ_ERR_INVALID_STATE;
    if (!rmj_handle_is_valid(handle) || handle.index >= pool->high_water) {
        return RMJ_ERR_INVALID_HANDLE;
    }
    if (pool->alive[handle.index] == 0U || pool->generations[handle.index] != handle.generation) {
        return RMJ_ERR_STALE_HANDLE;
    }
    return RMJ_OK;
}

rmj_result rmj_handle_pool_free(rmj_handle_pool* pool, rmj_handle handle) {
    if (!pool) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(pool, handle);
    if (!rmj_result_is_ok(vr)) return vr;

    rmj_u32 idx = handle.index;
    pool->alive[idx] = 0U;
    pool->live_count--;
    rmj_u32 max_gen = pool->max_generation ? pool->max_generation : UINT32_MAX;
    if (pool->generations[idx] >= max_gen) {
        /* Retire slot permanently rather than wrapping back to 1U and reviving old handles. */
        pool->generations[idx] = 0U;
        pool->retired_count++;
    } else {
        pool->generations[idx]++;
        pool->free_list[pool->free_count++] = idx;
    }
    return RMJ_OK;
}

bool rmj_handle_pool_is_alive(const rmj_handle_pool* pool, rmj_handle handle) {
    return rmj_result_is_ok(rmj_handle_pool_validate(pool, handle));
}

rmj_u32 rmj_handle_pool_live_count(const rmj_handle_pool* pool) {
    return pool ? pool->live_count : 0U;
}

rmj_u32 rmj_handle_pool_retired_count(const rmj_handle_pool* pool) {
    return pool ? pool->retired_count : 0U;
}

rmj_u32 rmj_handle_pool_capacity(const rmj_handle_pool* pool) {
    return pool ? pool->capacity : 0U;
}
