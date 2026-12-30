#ifndef RAMANUJ_RUNTIME_RUNTIME_H
#define RAMANUJ_RUNTIME_RUNTIME_H

#include "../core/alloc.h"
#include "../ecs/ecs.h"
#include "../ecs/transform.h"
#include "../jobs/events.h"
#include "../jobs/jobs.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Runtime Lifecycle & Fixed-Step Frame Scheduler (architecture/07_runtime_lifecycle.md).
 *
 * Guarantees:
 *  - Runs headless with zero window or GPU device required.
 *  - Partial initialization unwinds cleanly in exact reverse dependency order.
 *  - Fixed simulation ticks use bounded catch-up and expose dropped/clamped time.
 *  - Systems register with explicit phase, priority, and read/write component intent.
 */

typedef struct rmj_runtime rmj_runtime;

typedef enum rmj_sim_phase {
    RMJ_SIM_PHASE_INPUT_COMMANDS = 0,
    RMJ_SIM_PHASE_PRE_SIM,
    RMJ_SIM_PHASE_AI_MOVEMENT,
    RMJ_SIM_PHASE_ANIMATION,
    RMJ_SIM_PHASE_PHYSICS,
    RMJ_SIM_PHASE_POST_SIM,
    RMJ_SIM_PHASE_TRANSFORM_SYNC,
    RMJ_SIM_PHASE_SNAPSHOT,
    RMJ_SIM_PHASE_COUNT
} rmj_sim_phase;

typedef void       (*rmj_system_fn)(rmj_runtime* rt, rmj_f32 dt, void* user_data);
typedef rmj_result (*rmj_system_ex_fn)(rmj_runtime* rt, rmj_f32 dt, void* user_data);

typedef struct rmj_system_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    const char* name;
    rmj_sim_phase phase;
    rmj_i32 priority; /* Lower executes earlier within same phase */
    rmj_system_fn fn;
    void* user_data;
    rmj_system_ex_fn fn_ex;         /* Optional fallible callback (preferred over fn when non-NULL) */
    const rmj_comp_id* read_comps;  /* Optional declared ECS read dependencies */
    rmj_u32 read_count;
    const rmj_comp_id* write_comps; /* Optional declared ECS write dependencies */
    rmj_u32 write_count;
} rmj_system_desc;

typedef struct rmj_runtime_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    bool headless;
    rmj_u32 worker_count;        /* 0 = auto */
    rmj_usize frame_arena_bytes; /* 0 = default (4 MiB) */
    rmj_f32 fixed_dt;            /* 0 = default (1/60s) */
    rmj_f32 max_frame_dt;        /* 0 = default (0.25s) */
    rmj_u32 max_ticks_per_frame; /* 0 = default (5) */
    rmj_u32 max_systems;         /* 0 = default (128) */
    const rmj_allocator* alloc;  /* NULL uses default allocator */
} rmj_runtime_desc;

typedef struct rmj_runtime_stats {
    rmj_u64 frame_count;
    rmj_u64 tick_count;
    rmj_u32 last_ticks_run;
    rmj_f32 last_alpha;
    rmj_f64 accumulator_sec;
    rmj_f64 dropped_sim_time_sec;
    rmj_u64 clamped_frames;
    rmj_u64 last_frame_ns;
    rmj_u64 last_sim_ns;
    rmj_usize frame_arena_peak;
} rmj_runtime_stats;

RMJ_API rmj_result rmj_runtime_create(const rmj_runtime_desc* desc, rmj_runtime** out_rt);
RMJ_API void       rmj_runtime_destroy(rmj_runtime* rt);

/* Register/unregister a deterministic system into/from a declared simulation phase. */
RMJ_API rmj_result rmj_runtime_register_system(rmj_runtime* rt, const rmj_system_desc* desc);
RMJ_API rmj_result rmj_runtime_unregister_system(rmj_runtime* rt, const char* name);
RMJ_API rmj_u32    rmj_runtime_system_count(const rmj_runtime* rt);
/* Returns true if two registered systems share a write-read or write-write ECS component hazard. */
RMJ_API bool       rmj_runtime_systems_conflict(const rmj_runtime* rt, rmj_u32 idx_a, rmj_u32 idx_b);

/*
 * Advance one frame.
 * If dt_override > 0, uses exact supplied delta (deterministic tests/tools).
 * If dt_override <= 0, measures elapsed monotonic wall-clock time.
 */
RMJ_API rmj_result rmj_runtime_step(rmj_runtime* rt, rmj_f32 dt_override);

/* Advance one exact fixed simulation tick (works while paused for PIE debugging). */
RMJ_API rmj_result rmj_runtime_step_once(rmj_runtime* rt);

/* Pause & time-scale controls for PIE, cutscenes, and slow-motion gameplay. */
RMJ_API void       rmj_runtime_set_paused(rmj_runtime* rt, bool paused);
RMJ_API bool       rmj_runtime_is_paused(const rmj_runtime* rt);
RMJ_API rmj_result rmj_runtime_set_time_scale(rmj_runtime* rt, rmj_f32 scale);
RMJ_API rmj_f32    rmj_runtime_get_time_scale(const rmj_runtime* rt);
/* Reset fixed-step accumulator, interpolation alpha, and tick counter (rejected mid-step). */
RMJ_API rmj_result rmj_runtime_reset_clock(rmj_runtime* rt);

/* Request or clear clean shutdown exit for runner loops. */
RMJ_API void rmj_runtime_request_quit(rmj_runtime* rt);
RMJ_API void rmj_runtime_clear_quit(rmj_runtime* rt);
RMJ_API bool rmj_runtime_should_quit(const rmj_runtime* rt);
RMJ_API bool rmj_runtime_is_in_step(const rmj_runtime* rt);
RMJ_API bool rmj_runtime_is_headless(const rmj_runtime* rt);

/* Borrowed service pointers valid for the lifetime of rmj_runtime. */
RMJ_API rmj_job_system* rmj_runtime_jobs(rmj_runtime* rt);
RMJ_API rmj_event_bus*  rmj_runtime_events(rmj_runtime* rt);
RMJ_API rmj_ecs_world*  rmj_runtime_ecs(rmj_runtime* rt);
RMJ_API rmj_arena*      rmj_runtime_frame_arena(rmj_runtime* rt);

RMJ_API void rmj_runtime_get_stats(const rmj_runtime* rt, rmj_runtime_stats* out_stats);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RUNTIME_RUNTIME_H */
