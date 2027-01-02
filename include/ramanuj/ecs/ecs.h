#ifndef RAMANUJ_ECS_ECS_H
#define RAMANUJ_ECS_ECS_H

#include "../core/alloc.h"
#include "../core/handle.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Sparse-Set ECS (architecture/05_ecs_and_data_model.md & ADR-004).
 *
 * Guarantees:
 *  - Entity identity is {index, generation}; destroyed entities fail validation.
 *  - Each component type is stored in a contiguous dense pool indexed by sparse map.
 *  - Immediate structural mutation is rejected while inside an active query scope.
 *  - Deferred command buffers record structural edits safely for flush at sync points.
 */

typedef struct rmj_ecs_world rmj_ecs_world;
typedef struct rmj_ecs_cmd_buf rmj_ecs_cmd_buf;

typedef struct rmj_entity {
    rmj_handle handle;
} rmj_entity;

#define RMJ_ENTITY_INVALID ((rmj_entity){ RMJ_HANDLE_INVALID })
#define RMJ_COMP_INVALID   UINT32_MAX
#define RMJ_ECS_MAX_QUERY_COMPS 16U

typedef rmj_u32 rmj_comp_id;

typedef void (*rmj_comp_destroy_fn)(void* component_ptr, rmj_entity entity, void* user_data);

static inline bool rmj_entity_is_valid(rmj_entity e) {
    return rmj_handle_is_valid(e.handle);
}

static inline bool rmj_entity_eq(rmj_entity a, rmj_entity b) {
    return rmj_handle_eq(a.handle, b.handle);
}

typedef struct rmj_ecs_world_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    const rmj_allocator* alloc; /* NULL uses default allocator */
    rmj_u32 initial_entities;   /* 0 = default (256) */
    rmj_u32 max_components;     /* 0 = default (64) */
} rmj_ecs_world_desc;

typedef struct rmj_comp_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    const char* name;
    rmj_usize size;                 /* May be 0 for tag components */
    rmj_usize alignment;            /* 0 defaults to min(max_align, pow2) */
    rmj_u64 reflect_type_id;        /* Optional rmj_type_id binding (0 = unreflected) */
    rmj_comp_destroy_fn on_destroy; /* Optional cleanup hook on remove / entity destroy */
    void* user_data;
} rmj_comp_desc;

typedef struct rmj_ecs_query_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    const rmj_comp_id* read_comps;
    rmj_u32 read_count;
    const rmj_comp_id* write_comps;
    rmj_u32 write_count;
} rmj_ecs_query_desc;

typedef struct rmj_ecs_query_iter {
    rmj_ecs_world* world;
    rmj_comp_id driver_comp;
    rmj_comp_id all_comps[RMJ_ECS_MAX_QUERY_COMPS];
    rmj_u32 all_count;
    rmj_u32 cursor;
    rmj_u32 dense_count;
    rmj_entity current;
    bool active;
} rmj_ecs_query_iter;

RMJ_API rmj_result rmj_ecs_world_create(const rmj_ecs_world_desc* desc, rmj_ecs_world** out_world);
RMJ_API void       rmj_ecs_world_destroy(rmj_ecs_world* world);
RMJ_API const rmj_allocator* rmj_ecs_world_allocator(const rmj_ecs_world* world);

/* Component registration & introspection (ECS <-> Reflection binding) */
RMJ_API rmj_result  rmj_ecs_register_component(rmj_ecs_world* world, const rmj_comp_desc* desc, rmj_comp_id* out_id);
RMJ_API rmj_comp_id rmj_ecs_find_component(const rmj_ecs_world* world, const char* name);
RMJ_API rmj_u32     rmj_ecs_component_count(const rmj_ecs_world* world);
RMJ_API const char* rmj_ecs_component_name(const rmj_ecs_world* world, rmj_comp_id comp);
RMJ_API rmj_usize   rmj_ecs_component_size(const rmj_ecs_world* world, rmj_comp_id comp);
RMJ_API rmj_u64     rmj_ecs_component_reflect_type(const rmj_ecs_world* world, rmj_comp_id comp);

/* Entity lifecycle (immediate; rejected during active query scope) */
RMJ_API rmj_result rmj_ecs_entity_create(rmj_ecs_world* world, rmj_entity* out_entity);
RMJ_API rmj_result rmj_ecs_entity_destroy(rmj_ecs_world* world, rmj_entity entity);
RMJ_API bool       rmj_ecs_entity_is_alive(const rmj_ecs_world* world, rmj_entity entity);
RMJ_API rmj_u32    rmj_ecs_entity_count(const rmj_ecs_world* world);

/* Immediate component ops (add/remove rejected during active query scope) */
RMJ_API rmj_result  rmj_ecs_add(rmj_ecs_world* world, rmj_entity entity, rmj_comp_id comp, const void* init_data);
RMJ_API rmj_result  rmj_ecs_remove(rmj_ecs_world* world, rmj_entity entity, rmj_comp_id comp);
RMJ_API bool        rmj_ecs_has(const rmj_ecs_world* world, rmj_entity entity, rmj_comp_id comp);
RMJ_API void*       rmj_ecs_get(rmj_ecs_world* world, rmj_entity entity, rmj_comp_id comp);
RMJ_API const void* rmj_ecs_get_const(const rmj_ecs_world* world, rmj_entity entity, rmj_comp_id comp);
RMJ_API rmj_u32     rmj_ecs_pool_count(const rmj_ecs_world* world, rmj_comp_id comp);
RMJ_API rmj_entity  rmj_ecs_pool_entity_at(const rmj_ecs_world* world, rmj_comp_id comp, rmj_u32 dense_index);

/* Query iteration with explicit read/write conflict checking */
RMJ_API rmj_result rmj_ecs_query_begin(rmj_ecs_world* world, const rmj_ecs_query_desc* desc, rmj_ecs_query_iter* out_it);
RMJ_API bool       rmj_ecs_query_next(rmj_ecs_query_iter* it);
RMJ_API void       rmj_ecs_query_end(rmj_ecs_query_iter* it);

/* Pure-C11 parallel ECS query dispatch via caller-supplied parallel_for (no jobs dependency) */
typedef void (*rmj_ecs_query_batch_fn)(rmj_ecs_world* world, rmj_entity entity,
                                       void* user_data, rmj_u32 worker_index);
typedef void (*rmj_ecs_range_fn)(rmj_u32 start, rmj_u32 end, void* user_data, rmj_u32 worker_index);
typedef rmj_result (*rmj_ecs_parallel_for_fn)(void* ctx, rmj_u32 count, rmj_u32 batch_size,
                                              rmj_ecs_range_fn fn, void* user_data);

RMJ_API rmj_result rmj_ecs_query_for_each_parallel(
    rmj_ecs_world* world,
    const rmj_ecs_query_desc* desc,
    rmj_u32 batch_size,
    rmj_ecs_parallel_for_fn parallel_for,
    void* parallel_ctx,
    rmj_ecs_query_batch_fn fn,
    void* user_data
);

/* Entity hierarchy prefab / sub-scene capture & instantiation (portable across worlds by component name) */
typedef struct rmj_ecs_prefab rmj_ecs_prefab;

RMJ_API rmj_result rmj_ecs_prefab_capture(const rmj_ecs_world* world, rmj_entity root,
                                          rmj_ecs_prefab** out_prefab);
RMJ_API rmj_result rmj_ecs_prefab_instantiate(rmj_ecs_world* world, const rmj_ecs_prefab* prefab,
                                              rmj_entity optional_parent, rmj_entity* out_root);
RMJ_API void       rmj_ecs_prefab_destroy(rmj_ecs_prefab* prefab);

/* Deferred structural command buffer (safe during iteration) */
RMJ_API rmj_result rmj_ecs_cmd_buf_create(const rmj_allocator* alloc, rmj_ecs_cmd_buf** out_buf);
RMJ_API void       rmj_ecs_cmd_buf_destroy(rmj_ecs_cmd_buf* buf);
RMJ_API void       rmj_ecs_cmd_buf_clear(rmj_ecs_cmd_buf* buf);
RMJ_API rmj_result rmj_ecs_cmd_destroy_entity(rmj_ecs_cmd_buf* buf, rmj_entity entity);
RMJ_API rmj_result rmj_ecs_cmd_add(rmj_ecs_cmd_buf* buf, rmj_entity entity, rmj_comp_id comp,
                                   const void* data, rmj_usize data_size);
RMJ_API rmj_result rmj_ecs_cmd_remove(rmj_ecs_cmd_buf* buf, rmj_entity entity, rmj_comp_id comp);
RMJ_API rmj_result rmj_ecs_cmd_flush(rmj_ecs_world* world, rmj_ecs_cmd_buf* buf);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_ECS_ECS_H */
