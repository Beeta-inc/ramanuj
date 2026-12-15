#ifndef RAMANUJ_CORE_ARENA_H
#define RAMANUJ_CORE_ARENA_H

#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct rmj_arena {
    u8* base;
    size_t capacity;
    size_t offset;
    bool owns_memory;
} rmj_arena;

bool rmj_arena_init(rmj_arena* arena, size_t capacity);
void rmj_arena_init_buffer(rmj_arena* arena, void* buffer, size_t capacity);
void rmj_arena_destroy(rmj_arena* arena);
void rmj_arena_reset(rmj_arena* arena);
void* rmj_arena_alloc(rmj_arena* arena, size_t size, size_t align);

#define RMJ_ARENA_PUSH(arena, T) \
    ((T*)rmj_arena_alloc((arena), sizeof(T), _Alignof(T)))
#define RMJ_ARENA_PUSH_ARRAY(arena, T, count) \
    ((T*)rmj_arena_alloc((arena), sizeof(T) * (size_t)(count), _Alignof(T)))

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_CORE_ARENA_H */
