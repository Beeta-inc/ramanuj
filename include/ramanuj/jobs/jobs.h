#ifndef RAMANUJ_JOBS_JOBS_H
#define RAMANUJ_JOBS_JOBS_H

#include "../core/alloc.h"
#include "../core/handle.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Job System & DAG Scheduler (architecture/06_job_system_and_threading.md).
 *
 * Ownership & safety:
 *  - One configurable worker pool shared across engine subsystems.
 *  - Jobs carry explicit dependency fences (wait_for) and completion fences.
 *  - user_data must remain valid until the job's fence completes or is cancelled.
 *  - rmj_job_wait() pumps runnable work on the calling thread to reduce idle waits.
 *  - Shutdown stops accepting new work, cancels queued jobs, drains in-flight jobs,
 *    joins all workers, and releases all internal allocations.
 */

typedef struct rmj_job_system rmj_job_system;
typedef struct rmj_job_fence { rmj_handle handle; } rmj_job_fence;

#define RMJ_JOB_FENCE_INVALID ((rmj_job_fence){ RMJ_HANDLE_INVALID })

typedef void (*rmj_job_fn)(void* user_data, rmj_u32 worker_index);
typedef void (*rmj_job_range_fn)(rmj_u32 start, rmj_u32 end, void* user_data, rmj_u32 worker_index);

typedef struct rmj_job_system_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    const rmj_allocator* alloc; /* NULL uses default allocator */
    rmj_u32 worker_count;       /* 0 = auto (max(1, cpu_count - 1)) */
    rmj_u32 max_jobs;           /* 0 = default (4096) */
    rmj_u32 max_fences;         /* 0 = default (1024) */
    bool    enable_profiler;    /* Allocates lock-free per-worker timeline ring buffers */
    rmj_u32 profiler_cap_per_worker; /* 0 = default (1024 events per worker slot) */
} rmj_job_system_desc;

typedef struct rmj_job_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    rmj_job_fn fn;
    void* user_data;
    rmj_job_fence wait_for;     /* Optional dependency fence (RMJ_JOB_FENCE_INVALID = none) */
    rmj_job_fence signal_fence; /* Optional fence incremented by this job */
    bool cancellable;
    const char* debug_name;     /* Optional static-lifetime label for CPU profiler timeline */
} rmj_job_desc;

typedef struct rmj_job_profile_event {
    rmj_u64     start_ns;
    rmj_u64     end_ns;
    rmj_u64     frame_index;
    rmj_u32     worker_index;
    const char* name;
} rmj_job_profile_event;

typedef struct rmj_job_stats {
    rmj_u32 worker_count;
    rmj_u32 queue_depth;
    rmj_u64 submitted_count;
    rmj_u64 executed_count;
    rmj_u64 cancelled_count;
    rmj_u64 stolen_count;
    rmj_u64 total_exec_ns;
    rmj_u64 max_queue_latency_ns;
} rmj_job_stats;

RMJ_API rmj_result rmj_job_system_create(const rmj_job_system_desc* desc, rmj_job_system** out_js);
RMJ_API void       rmj_job_system_destroy(rmj_job_system* js);

/* Allocate/release a reusable generation-checked completion fence. */
RMJ_API rmj_result rmj_job_fence_create(rmj_job_system* js, rmj_job_fence* out_fence);
RMJ_API rmj_result rmj_job_fence_release(rmj_job_system* js, rmj_job_fence fence);
RMJ_API bool       rmj_job_fence_is_done(rmj_job_system* js, rmj_job_fence fence);

/* Submit one job. Fails cleanly if shutting down, invalid args, or capacity full. */
RMJ_API rmj_result rmj_job_submit(rmj_job_system* js, const rmj_job_desc* desc);

/* Split [0, count) into batches of batch_size and attach all batches to signal_fence. */
RMJ_API rmj_result rmj_job_dispatch_range(
    rmj_job_system* js,
    rmj_u32 count,
    rmj_u32 batch_size,
    rmj_job_range_fn fn,
    void* user_data,
    rmj_job_fence wait_for,
    rmj_job_fence signal_fence,
    bool cancellable
);

/* Wait until fence reaches 0 remaining jobs, helping execute queued work on caller thread. */
RMJ_API rmj_result rmj_job_wait(rmj_job_system* js, rmj_job_fence fence);

/* Cancel any queued (not yet started) cancellable jobs attached to fence. */
RMJ_API rmj_result rmj_job_cancel(rmj_job_system* js, rmj_job_fence fence);

/* Execute one queued runnable job on caller thread if available (returns true if executed). */
RMJ_API bool rmj_job_pump_one(rmj_job_system* js);

RMJ_API void rmj_job_get_stats(rmj_job_system* js, rmj_job_stats* out_stats);

/* Lock-free per-worker CPU profiler timeline & Chrome Trace JSON exporter */
RMJ_API rmj_result rmj_job_profiler_set_enabled(rmj_job_system* js, bool enabled);
RMJ_API void       rmj_job_profiler_frame_mark(rmj_job_system* js);
RMJ_API rmj_result rmj_job_profiler_read(rmj_job_system* js, rmj_job_profile_event* out_events,
                                         rmj_u32 max_events, rmj_u32* out_count);
RMJ_API rmj_result rmj_job_profiler_export_chrome_trace(rmj_job_system* js, const char* filepath);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_JOBS_JOBS_H */
