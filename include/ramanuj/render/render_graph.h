#ifndef RAMANUJ_RENDER_RENDER_GRAPH_H
#define RAMANUJ_RENDER_RENDER_GRAPH_H

#include "../core/alloc.h"
#include "../core/result.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Declarative Render Graph Compiler (architecture/09_rendering_and_vulkan.md, ADR-003).
 *
 * Passes declare resource reads/writes and usage states. The compiler computes:
 *  - Topological execution order (Kahn's algorithm) with cycle rejection
 *  - Dead-pass culling (backward liveness from pinned/present outputs)
 *  - Automatic resource state transitions (barriers) between passes
 *  - Transient resource lifetime windows [first_pass_order..last_pass_order] for memory aliasing
 *
 * Backend-neutral: zero Vulkan headers leak here.
 */

typedef struct rmj_rg_graph rmj_rg_graph;
typedef struct rmj_rg_res_h  { rmj_u32 index; } rmj_rg_res_h;
typedef struct rmj_rg_pass_h { rmj_u32 index; } rmj_rg_pass_h;

#define RMJ_RG_INVALID_INDEX UINT32_MAX
#define RMJ_RG_RES_INVALID   ((rmj_rg_res_h){ RMJ_RG_INVALID_INDEX })
#define RMJ_RG_PASS_INVALID  ((rmj_rg_pass_h){ RMJ_RG_INVALID_INDEX })

typedef enum rmj_rg_res_kind {
    RMJ_RG_RES_IMAGE = 0,
    RMJ_RG_RES_BUFFER
} rmj_rg_res_kind;

typedef enum rmj_rg_queue_kind {
    RMJ_RG_QUEUE_GRAPHICS = 0,
    RMJ_RG_QUEUE_COMPUTE  = 1,
    RMJ_RG_QUEUE_TRANSFER = 2
} rmj_rg_queue_kind;

typedef enum rmj_rg_usage {
    RMJ_RG_USAGE_NONE          = 0U,
    RMJ_RG_USAGE_COLOR_WRITE   = 1U << 0,
    RMJ_RG_USAGE_DEPTH_WRITE   = 1U << 1,
    RMJ_RG_USAGE_DEPTH_READ    = 1U << 2,
    RMJ_RG_USAGE_SHADER_READ   = 1U << 3,
    RMJ_RG_USAGE_COMPUTE_WRITE = 1U << 4,
    RMJ_RG_USAGE_TRANSFER_SRC  = 1U << 5,
    RMJ_RG_USAGE_TRANSFER_DST  = 1U << 6,
    RMJ_RG_USAGE_PRESENT       = 1U << 7,
    RMJ_RG_USAGE_VERTEX_READ   = 1U << 8,
    RMJ_RG_USAGE_INDEX_READ    = 1U << 9,
    RMJ_RG_USAGE_INDIRECT_ARGS = 1U << 10,
    RMJ_RG_USAGE_COMPUTE_READ  = 1U << 11,
    RMJ_RG_USAGE_STORAGE_READ  = 1U << 12,
    RMJ_RG_USAGE_STORAGE_WRITE = 1U << 13,
    RMJ_RG_USAGE_COPY_SRC      = 1U << 14,
    RMJ_RG_USAGE_COPY_DST      = 1U << 15
} rmj_rg_usage;

typedef struct rmj_rg_image_desc {
    const char* name;
    rmj_u32 width;
    rmj_u32 height;
    rmj_u32 format_id; /* backend-defined format enum value */
    bool    is_imported;
    bool    is_depth;
} rmj_rg_image_desc;

typedef struct rmj_rg_buffer_desc {
    const char* name;
    rmj_usize size;
    bool      is_imported;
} rmj_rg_buffer_desc;

typedef void (*rmj_rg_exec_fn)(rmj_u32 pass_index, void* cmd_ctx, void* user_data);

typedef struct rmj_rg_barrier {
    rmj_rg_res_h resource;
    rmj_u32      before_usage;
    rmj_u32      after_usage;
    rmj_u32      before_pass_order;
    rmj_u32      after_pass_order;
} rmj_rg_barrier;

typedef struct rmj_rg_lifetime {
    rmj_rg_res_h resource;
    bool         alive;
    bool         is_transient;
    rmj_u32      first_order;
    rmj_u32      last_order;
} rmj_rg_lifetime;

typedef struct rmj_rg_stats {
    rmj_u32 total_passes;
    rmj_u32 executed_passes;
    rmj_u32 culled_passes;
    rmj_u32 total_resources;
    rmj_u32 barrier_count;
} rmj_rg_stats;

RMJ_API rmj_result rmj_rg_create(const rmj_allocator* alloc, rmj_rg_graph** out_graph);
RMJ_API void       rmj_rg_destroy(rmj_rg_graph* g);
RMJ_API void       rmj_rg_reset(rmj_rg_graph* g);

RMJ_API rmj_result rmj_rg_add_image(rmj_rg_graph* g, const rmj_rg_image_desc* desc, rmj_rg_res_h* out_res);
RMJ_API rmj_result rmj_rg_add_buffer(rmj_rg_graph* g, const rmj_rg_buffer_desc* desc, rmj_rg_res_h* out_res);

RMJ_API rmj_result rmj_rg_add_pass(rmj_rg_graph* g, const char* name, rmj_rg_exec_fn exec_fn,
                                   void* user_data, rmj_rg_pass_h* out_pass);
RMJ_API rmj_result rmj_rg_pass_set_queue(rmj_rg_graph* g, rmj_rg_pass_h pass, rmj_rg_queue_kind queue);
RMJ_API rmj_rg_queue_kind rmj_rg_pass_get_queue(const rmj_rg_graph* g, rmj_rg_pass_h pass);
RMJ_API rmj_result rmj_rg_pass_read(rmj_rg_graph* g, rmj_rg_pass_h pass, rmj_rg_res_h res, rmj_u32 usage);
RMJ_API rmj_result rmj_rg_pass_write(rmj_rg_graph* g, rmj_rg_pass_h pass, rmj_rg_res_h res, rmj_u32 usage);
RMJ_API rmj_result rmj_rg_mark_output(rmj_rg_graph* g, rmj_rg_res_h res);
RMJ_API rmj_result rmj_rg_pin_pass(rmj_rg_graph* g, rmj_rg_pass_h pass);

/* Compile DAG: topological order, cycle rejection, dead-pass culling, barriers & lifetimes. */
RMJ_API rmj_result rmj_rg_compile(rmj_rg_graph* g);

/* Execute compiled live passes in topological order. */
RMJ_API rmj_result rmj_rg_execute(const rmj_rg_graph* g, void* cmd_ctx);

/* Introspection for tests, Vulkan barrier emission, and transient memory aliasing */
RMJ_API rmj_u32    rmj_rg_get_order(const rmj_rg_graph* g, rmj_rg_pass_h* out_passes, rmj_u32 max_out);
RMJ_API rmj_u32    rmj_rg_get_barriers(const rmj_rg_graph* g, const rmj_rg_barrier** out_barriers);
RMJ_API bool       rmj_rg_get_lifetime(const rmj_rg_graph* g, rmj_rg_res_h res, rmj_rg_lifetime* out_lt);
RMJ_API void       rmj_rg_get_stats(const rmj_rg_graph* g, rmj_rg_stats* out_stats);
RMJ_API rmj_rg_res_kind rmj_rg_res_kind_of(const rmj_rg_graph* g, rmj_rg_res_h res);
RMJ_API const char*     rmj_rg_pass_name(const rmj_rg_graph* g, rmj_rg_pass_h pass);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_RENDER_GRAPH_H */
