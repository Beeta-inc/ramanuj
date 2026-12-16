#include "ramanuj/core/arena.h"
#include "ramanuj/core/alloc.h"
#include <string.h>

bool rmj_arena_init(rmj_arena* arena, size_t capacity) {
    if (!arena || capacity == 0) return false;
    arena->base = (u8*)rmj_alloc(RMJ_MEM_ARENA, capacity);
    if (!arena->base) return false;
    arena->capacity = capacity;
    arena->offset = 0;
    arena->owns_memory = true;
    return true;
}

void rmj_arena_init_buffer(rmj_arena* arena, void* buffer, size_t capacity) {
    if (!arena) return;
    arena->base = (u8*)buffer;
    arena->capacity = capacity;
    arena->offset = 0;
    arena->owns_memory = false;
}

void rmj_arena_destroy(rmj_arena* arena) {
    if (!arena) return;
    if (arena->owns_memory && arena->base) {
        rmj_free(RMJ_MEM_ARENA, arena->base);
    }
    arena->base = NULL;
    arena->capacity = 0;
    arena->offset = 0;
    arena->owns_memory = false;
}

void rmj_arena_reset(rmj_arena* arena) {
    if (arena) arena->offset = 0;
}

void* rmj_arena_alloc(rmj_arena* arena, size_t size, size_t align) {
    if (!arena || !arena->base || size == 0) return NULL;
    if (align == 0) align = 1;
    size_t mask = align - 1;
    size_t aligned = (arena->offset + mask) & ~mask;
    if (aligned + size > arena->capacity) {
        return NULL;
    }
    void* ptr = arena->base + aligned;
    memset(ptr, 0, size);
    arena->offset = aligned + size;
    return ptr;
}
