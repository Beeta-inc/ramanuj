#ifndef RAMANUJ_WORLD_WORLD_PARTITION_H
#define RAMANUJ_WORLD_WORLD_PARTITION_H

#include "../core/alloc.h"
#include "../core/handle.h"
#include "../core/result.h"
#include "../jobs/jobs.h"

#include <stdatomic.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * World Partition & Asynchronous Sector Streaming (architecture/08_simulation_architecture.md).
 *
 * Design guarantees:
 *  - Pure C11, zero OS/Qt/Vulkan headers; works identically in headless servers and clients.
 *  - World-origin-safe 32-bit signed grid coordinates (i32 x, z) with double-precision distances.
 *  - Independent readiness state machines for CPU, PHYSICS, AI, and GPU domains:
 *      * CPU must reach READY before PHYSICS, AI, or GPU begin loading.
 *      * PHYSICS, AI, and GPU load concurrently and never block each other.
 *      * Headless/server configurations pass RMJ_SECTOR_MASK_HEADLESS (GPU stays UNLOADED).
 *  - Safe unload & cooperative cancellation:
 *      * Pinning prevents eviction while actors, snapshots, or active work hold references.
 *      * CPU cannot unload while PHYSICS, AI, or GPU are still READY/LOADING/pinned.
 *      * In-flight worker jobs are never freed/invalidated before their fence completes.
 *  - Hysteresis radii (unload_radius > load_radius), velocity look-ahead, per-tick rate caps,
 *    CPU/GPU memory budgets, deterministic priority sorting, and failure retry cooldown.
 *
 * Threading contract:
 *  - rmj_world_partition_* API calls are single-threaded (caller/sim thread).
 *  - loader.load_fn executes on rmj_job_system worker threads when jobs != NULL (must NOT
 *    call back into rmj_world_partition). loader.unload_fn always executes on the caller thread.
 */

#define RMJ_WORLD_MAX_ANCHORS 16U

typedef struct rmj_world_partition rmj_world_partition;

typedef struct rmj_sector_h {
    rmj_handle handle;
} rmj_sector_h;

#define RMJ_SECTOR_H_INVALID ((rmj_sector_h){ RMJ_HANDLE_INVALID })

typedef struct rmj_sector_coord {
    rmj_i32 x;
    rmj_i32 z;
} rmj_sector_coord;

typedef struct rmj_sector_id {
    rmj_u64 value;
} rmj_sector_id;

typedef enum rmj_sector_domain {
    RMJ_SECTOR_DOMAIN_CPU     = 0,
    RMJ_SECTOR_DOMAIN_PHYSICS = 1,
    RMJ_SECTOR_DOMAIN_AI      = 2,
    RMJ_SECTOR_DOMAIN_GPU     = 3,
    RMJ_SECTOR_DOMAIN_COUNT   = 4
} rmj_sector_domain;

typedef enum rmj_sector_domain_mask {
    RMJ_SECTOR_MASK_NONE     = 0U,
    RMJ_SECTOR_MASK_CPU      = 1U << RMJ_SECTOR_DOMAIN_CPU,
    RMJ_SECTOR_MASK_PHYSICS  = 1U << RMJ_SECTOR_DOMAIN_PHYSICS,
    RMJ_SECTOR_MASK_AI       = 1U << RMJ_SECTOR_DOMAIN_AI,
    RMJ_SECTOR_MASK_GPU      = 1U << RMJ_SECTOR_DOMAIN_GPU,
    RMJ_SECTOR_MASK_HEADLESS = RMJ_SECTOR_MASK_CPU | RMJ_SECTOR_MASK_PHYSICS | RMJ_SECTOR_MASK_AI,
    RMJ_SECTOR_MASK_ALL      = RMJ_SECTOR_MASK_HEADLESS | RMJ_SECTOR_MASK_GPU
} rmj_sector_domain_mask;

typedef enum rmj_sector_state {
    RMJ_SECTOR_STATE_UNLOADED = 0,
    RMJ_SECTOR_STATE_LOADING,
    RMJ_SECTOR_STATE_READY,
    RMJ_SECTOR_STATE_UNLOADING,
    RMJ_SECTOR_STATE_FAILED
} rmj_sector_state;

typedef struct rmj_streaming_anchor {
    rmj_f64 x;
    rmj_f64 z;
    rmj_f64 vel_x;
    rmj_f64 vel_z;
} rmj_streaming_anchor;

typedef struct rmj_sector_load_request {
    rmj_sector_coord  coord;
    rmj_sector_id     id;
    rmj_sector_domain domain;
    rmj_u32           worker_index;
    const void*       cpu_payload;     /* Read-only CPU domain_data when domain != CPU */
    rmj_u64           out_cpu_bytes;   /* Populated by CPU loader for budget accounting */
    rmj_u64           out_gpu_bytes;   /* Populated by GPU loader for budget accounting */
    void*             out_domain_data; /* Owned by sector until unload_fn runs */
#ifdef __cplusplus
    std::atomic<bool>* cancel_flag;
#else
    _Atomic bool*     cancel_flag;     /* Cooperative cancel flag polled by long loaders */
#endif
} rmj_sector_load_request;

/*
 * load_fn: returns RMJ_OK on success (out_domain_data becomes owned by the partition and will
 * later be passed to unload_fn on the caller thread). On error, load_fn must clean up any
 * partial allocations itself and leave out_domain_data == NULL.
 */
typedef rmj_result (*rmj_sector_load_fn)(rmj_sector_load_request* req, void* user_data);
typedef void       (*rmj_sector_unload_fn)(rmj_sector_coord coord, rmj_sector_id id,
                                           rmj_sector_domain domain, void* domain_data,
                                           void* user_data);

typedef struct rmj_sector_loader_vtable {
    rmj_sector_load_fn   load_fn;
    rmj_sector_unload_fn unload_fn; /* Optional if payloads need no teardown */
    void*                user_data;
} rmj_sector_loader_vtable;

typedef struct rmj_world_partition_desc {
    rmj_u32                  struct_size;
    rmj_u32                  version;
    const rmj_allocator*     alloc;           /* NULL = default allocator */
    rmj_job_system*          jobs;            /* NULL = synchronous execution in tick() */
    rmj_f64                  cell_size;       /* Meters per sector edge (0 = 256.0) */
    rmj_u32                  max_sectors;     /* Max registered sectors (0 = 1024) */
    rmj_u32                  enabled_domains; /* Bitmask (0 = RMJ_SECTOR_MASK_ALL) */
    rmj_f64                  load_radius[RMJ_SECTOR_DOMAIN_COUNT];   /* 0 = defaults */
    rmj_f64                  unload_radius[RMJ_SECTOR_DOMAIN_COUNT]; /* 0 = load_radius + cell_size */
    rmj_f64                  lookahead_sec;      /* 0 = disabled */
    rmj_f64                  max_lookahead_dist; /* 0 = cell_size * 2.0 */
    rmj_u32                  max_loads_per_tick;   /* 0 = 4 */
    rmj_u32                  max_unloads_per_tick; /* 0 = 8 */
    rmj_u64                  cpu_budget_bytes;   /* 0 = unlimited */
    rmj_u64                  gpu_budget_bytes;   /* 0 = unlimited */
    rmj_f64                  retry_cooldown_sec; /* 0 = 5.0 */
    rmj_sector_loader_vtable loader;
} rmj_world_partition_desc;

typedef struct rmj_sector_info {
    rmj_sector_h     handle;
    rmj_sector_coord coord;
    rmj_sector_id    id;
    rmj_sector_state state[RMJ_SECTOR_DOMAIN_COUNT];
    rmj_result       last_error[RMJ_SECTOR_DOMAIN_COUNT];
    rmj_u32          pin_count[RMJ_SECTOR_DOMAIN_COUNT];
    rmj_u64          cpu_bytes;
    rmj_u64          gpu_bytes;
    rmj_f64          last_distance;
} rmj_sector_info;

typedef struct rmj_world_partition_stats {
    rmj_u32 registered_sectors;
    rmj_u32 in_flight_loads;
    rmj_u32 ready_count[RMJ_SECTOR_DOMAIN_COUNT];
    rmj_u32 failed_count[RMJ_SECTOR_DOMAIN_COUNT];
    rmj_u32 pinned_sectors;
    rmj_u64 cpu_bytes_used;
    rmj_u64 gpu_bytes_used;
    rmj_u64 evictions_blocked_by_pin;
    rmj_u64 budget_deferred_loads;
    rmj_u64 cancelled_loads;
    rmj_u64 total_loads_started;
    rmj_u64 total_loads_completed;
    rmj_u64 total_loads_failed;
    rmj_u64 total_unloads_completed;
} rmj_world_partition_stats;

/* Deterministic bijective ID <-> coordinate conversion & origin-safe floor cell lookup. */
RMJ_API rmj_sector_id    rmj_world_sector_id_from_coord(rmj_sector_coord coord);
RMJ_API rmj_sector_coord rmj_world_coord_from_sector_id(rmj_sector_id id);
RMJ_API rmj_result       rmj_world_coord_from_pos(rmj_f64 cell_size, rmj_f64 x, rmj_f64 z,
                                                  rmj_sector_coord* out_coord);

RMJ_API rmj_result rmj_world_partition_create(const rmj_world_partition_desc* desc,
                                              rmj_world_partition** out_wp);
/* Cancels all in-flight jobs, waits for completion, unloads dependents then CPU, and frees memory. */
RMJ_API void       rmj_world_partition_destroy(rmj_world_partition* wp);

RMJ_API rmj_result rmj_world_register_sector(rmj_world_partition* wp, rmj_sector_coord coord,
                                             rmj_sector_h* out_handle);
/* Fails with RMJ_ERR_INVALID_STATE while any domain is READY/LOADING or pinned. */
RMJ_API rmj_result rmj_world_unregister_sector(rmj_world_partition* wp, rmj_sector_h handle);
RMJ_API bool       rmj_world_find_sector(const rmj_world_partition* wp, rmj_sector_coord coord,
                                         rmj_sector_h* out_handle);

RMJ_API rmj_result rmj_world_set_anchors(rmj_world_partition* wp,
                                         const rmj_streaming_anchor* anchors,
                                         rmj_u32 count);

/* Pin/unpin specific domain bits (must be non-zero subset of RMJ_SECTOR_MASK_ALL). */
RMJ_API rmj_result rmj_world_sector_pin(rmj_world_partition* wp, rmj_sector_h handle, rmj_u32 domain_mask);
RMJ_API rmj_result rmj_world_sector_unpin(rmj_world_partition* wp, rmj_sector_h handle, rmj_u32 domain_mask);

/*
 * Advance sector streaming:
 *  1) Poll completed async load jobs (applying ready state or unloading cancelled results).
 *  2) Cancel in-flight loads outside unload_radius (or when budget-evicted).
 *  3) Unload farthest unpinned domains outside unload_radius (and over-budget evictions).
 *  4) Start highest-priority (nearest predicted anchor) loads up to max_loads_per_tick and budgets.
 */
RMJ_API rmj_result rmj_world_partition_tick(rmj_world_partition* wp, rmj_f64 dt_sec);

/* Force immediate retry of FAILED domains on the given sector (or reset cooldown). */
RMJ_API rmj_result rmj_world_sector_retry_failed(rmj_world_partition* wp, rmj_sector_h handle, rmj_u32 domain_mask);

RMJ_API bool       rmj_world_sector_is_ready(const rmj_world_partition* wp, rmj_sector_h handle, rmj_u32 domain_mask);
RMJ_API rmj_result rmj_world_sector_get_info(const rmj_world_partition* wp, rmj_sector_h handle,
                                             rmj_sector_info* out_info);
RMJ_API void*      rmj_world_sector_get_domain_data(const rmj_world_partition* wp, rmj_sector_h handle,
                                                    rmj_sector_domain domain);
RMJ_API void       rmj_world_get_stats(const rmj_world_partition* wp, rmj_world_partition_stats* out_stats);
RMJ_API rmj_u32    rmj_world_copy_sectors(const rmj_world_partition* wp, rmj_sector_info* out_infos,
                                          rmj_u32 capacity);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_WORLD_WORLD_PARTITION_H */
