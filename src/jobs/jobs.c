#include "ramanuj/jobs/jobs.h"
#include "ramanuj/core/platform.h"

#include <string.h>

#define RMJ_JOB_NONE UINT32_MAX

typedef struct rmj_range_payload {
    rmj_job_range_fn fn;
    void* user_data;
    rmj_u32 start;
    rmj_u32 end;
} rmj_range_payload;

typedef struct rmj_job_slot {
    rmj_job_fn fn;
    void* user_data;
    rmj_range_payload* range_payload; /* non-NULL for dispatch_range jobs; owned by job_system */
    rmj_job_fence wait_for;
    rmj_job_fence signal_fence;
    rmj_u64 submit_ns;
    rmj_u32 next;
    bool cancellable;
    bool cancelled;
    bool in_use;
    bool is_waiting;
} rmj_job_slot;

typedef struct rmj_fence_slot {
    rmj_u32 remaining;
    rmj_u32 waiters_head;
} rmj_fence_slot;

struct rmj_job_system {
    const rmj_allocator* alloc;
    rmj_mutex lock;
    rmj_cond cv_work;
    rmj_cond cv_done;

    rmj_thread* workers;
    rmj_u32 worker_count;
    rmj_u32 worker_capacity;
    bool shutting_down;

    rmj_handle_pool fence_handles;
    rmj_fence_slot* fences;
    rmj_u32 max_fences;

    rmj_job_slot* jobs;
    rmj_u32 max_jobs;
    rmj_u32 free_job_head;
    rmj_u32 run_head;
    rmj_u32 run_tail;
    rmj_u32 queue_depth;

    rmj_job_stats stats;
};

typedef struct rmj_worker_arg {
    rmj_job_system* js;
    rmj_u32 worker_index;
} rmj_worker_arg;

static void range_job_trampoline(void* user_data, rmj_u32 worker_index) {
    rmj_range_payload* rp = (rmj_range_payload*)user_data;
    if (rp && rp->fn) {
        rp->fn(rp->start, rp->end, rp->user_data, worker_index);
    }
}

static rmj_u32 alloc_job_slot_locked(rmj_job_system* js) {
    if (js->free_job_head == RMJ_JOB_NONE) return RMJ_JOB_NONE;
    rmj_u32 idx = js->free_job_head;
    js->free_job_head = js->jobs[idx].next;
    memset(&js->jobs[idx], 0, sizeof(js->jobs[idx]));
    js->jobs[idx].next = RMJ_JOB_NONE;
    js->jobs[idx].in_use = true;
    return idx;
}

static void free_job_slot_locked(rmj_job_system* js, rmj_u32 idx) {
    if (js->jobs[idx].range_payload) {
        rmj_free_aligned(js->alloc, js->jobs[idx].range_payload, sizeof(rmj_range_payload),
                         RMJ_ALLOC_POOL, RMJ_MEM_JOBS);
        js->jobs[idx].range_payload = NULL;
    }
    js->jobs[idx].in_use = false;
    js->jobs[idx].is_waiting = false;
    js->jobs[idx].next = js->free_job_head;
    js->free_job_head = idx;
}

static void push_runnable_locked(rmj_job_system* js, rmj_u32 idx) {
    js->jobs[idx].is_waiting = false;
    js->jobs[idx].next = RMJ_JOB_NONE;
    if (js->run_tail == RMJ_JOB_NONE) {
        js->run_head = idx;
        js->run_tail = idx;
    } else {
        js->jobs[js->run_tail].next = idx;
        js->run_tail = idx;
    }
    js->queue_depth++;
}

static rmj_u32 pop_runnable_locked(rmj_job_system* js) {
    if (js->run_head == RMJ_JOB_NONE) return RMJ_JOB_NONE;
    rmj_u32 idx = js->run_head;
    js->run_head = js->jobs[idx].next;
    if (js->run_head == RMJ_JOB_NONE) {
        js->run_tail = RMJ_JOB_NONE;
    }
    js->jobs[idx].next = RMJ_JOB_NONE;
    if (js->queue_depth > 0U) js->queue_depth--;
    return idx;
}

static void release_fence_waiters_locked(rmj_job_system* js, rmj_u32 fidx) {
    rmj_u32 cur = js->fences[fidx].waiters_head;
    js->fences[fidx].waiters_head = RMJ_JOB_NONE;
    bool woke = false;
    while (cur != RMJ_JOB_NONE) {
        rmj_u32 next = js->jobs[cur].next;
        push_runnable_locked(js, cur);
        cur = next;
        woke = true;
    }
    if (woke) {
        rmj_cond_broadcast(&js->cv_work);
    }
}

static void complete_fence_one_locked(rmj_job_system* js, rmj_job_fence fence) {
    if (!rmj_handle_is_valid(fence.handle)) return;
    if (!rmj_handle_pool_is_alive(&js->fence_handles, fence.handle)) return;
    rmj_u32 fidx = fence.handle.index;
    if (js->fences[fidx].remaining > 0U) {
        js->fences[fidx].remaining--;
        if (js->fences[fidx].remaining == 0U) {
            release_fence_waiters_locked(js, fidx);
            rmj_cond_broadcast(&js->cv_done);
        }
    }
}

static bool run_one_job_locked(rmj_job_system* js, rmj_u32 worker_index) {
    rmj_u32 idx = pop_runnable_locked(js);
    if (idx == RMJ_JOB_NONE) return false;

    rmj_job_fn fn = js->jobs[idx].fn;
    void* ud = js->jobs[idx].user_data;
    rmj_range_payload* rp = js->jobs[idx].range_payload;
    rmj_job_fence sig = js->jobs[idx].signal_fence;
    rmj_u64 sub_ns = js->jobs[idx].submit_ns;
    bool cancelled = js->jobs[idx].cancelled;

    /* Ownership of range_payload transfers to this execution frame before releasing lock */
    js->jobs[idx].range_payload = NULL;
    free_job_slot_locked(js, idx);

    if (cancelled) {
        js->stats.cancelled_count++;
        if (rp) {
            rmj_free_aligned(js->alloc, rp, sizeof(rmj_range_payload), RMJ_ALLOC_POOL, RMJ_MEM_JOBS);
        }
        complete_fence_one_locked(js, sig);
        return true;
    }

    rmj_u64 start_ns = rmj_platform_time_ns();
    if (start_ns >= sub_ns) {
        rmj_u64 lat = start_ns - sub_ns;
        if (lat > js->stats.max_queue_latency_ns) {
            js->stats.max_queue_latency_ns = lat;
        }
    }

    rmj_mutex_unlock(&js->lock);
    if (fn) {
        fn(ud, worker_index);
    }
    rmj_u64 end_ns = rmj_platform_time_ns();
    if (rp) {
        rmj_free_aligned(js->alloc, rp, sizeof(rmj_range_payload), RMJ_ALLOC_POOL, RMJ_MEM_JOBS);
    }
    rmj_mutex_lock(&js->lock);

    js->stats.executed_count++;
    if (end_ns >= start_ns) {
        js->stats.total_exec_ns += (end_ns - start_ns);
    }
    complete_fence_one_locked(js, sig);
    return true;
}

static _Thread_local rmj_u32 t_worker_index = 0U;

static void worker_thread_main(void* user_data) {
    rmj_worker_arg* arg = (rmj_worker_arg*)user_data;
    rmj_job_system* js = arg->js;
    rmj_u32 widx = arg->worker_index;
    t_worker_index = widx;
    rmj_free_aligned(js->alloc, arg, sizeof(rmj_worker_arg), RMJ_ALLOC_PERSISTENT, RMJ_MEM_JOBS);

    rmj_mutex_lock(&js->lock);
    for (;;) {
        if (run_one_job_locked(js, widx)) {
            continue;
        }
        if (js->shutting_down) {
            break;
        }
        rmj_cond_wait(&js->cv_work, &js->lock);
    }
    rmj_mutex_unlock(&js->lock);
}

rmj_result rmj_job_system_create(const rmj_job_system_desc* desc, rmj_job_system** out_js) {
    if (!desc || !out_js || desc->struct_size < sizeof(rmj_job_system_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_js = NULL;

    const rmj_allocator* alloc = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_job_system* js = (rmj_job_system*)rmj_alloc_aligned(
        alloc, sizeof(rmj_job_system), _Alignof(rmj_job_system), RMJ_ALLOC_PERSISTENT, RMJ_MEM_JOBS
    );
    if (!js) return RMJ_ERR_OUT_OF_MEMORY;
    memset(js, 0, sizeof(*js));
    js->alloc = alloc;
    js->free_job_head = RMJ_JOB_NONE;
    js->run_head = RMJ_JOB_NONE;
    js->run_tail = RMJ_JOB_NONE;

    if (!rmj_result_is_ok(rmj_mutex_init(&js->lock))) {
        rmj_free_aligned(alloc, js, sizeof(*js), RMJ_ALLOC_PERSISTENT, RMJ_MEM_JOBS);
        return RMJ_ERR_INTERNAL;
    }
    if (!rmj_result_is_ok(rmj_cond_init(&js->cv_work))) {
        rmj_mutex_destroy(&js->lock);
        rmj_free_aligned(alloc, js, sizeof(*js), RMJ_ALLOC_PERSISTENT, RMJ_MEM_JOBS);
        return RMJ_ERR_INTERNAL;
    }
    if (!rmj_result_is_ok(rmj_cond_init(&js->cv_done))) {
        rmj_cond_destroy(&js->cv_work);
        rmj_mutex_destroy(&js->lock);
        rmj_free_aligned(alloc, js, sizeof(*js), RMJ_ALLOC_PERSISTENT, RMJ_MEM_JOBS);
        return RMJ_ERR_INTERNAL;
    }

    js->max_jobs = desc->max_jobs ? desc->max_jobs : 4096U;
    js->max_fences = desc->max_fences ? desc->max_fences : 1024U;
    rmj_u32 wcnt = desc->worker_count;
    if (wcnt == 0U) {
        rmj_u32 cpus = rmj_platform_cpu_count();
        wcnt = (cpus > 1U) ? (cpus - 1U) : 1U;
    }
    if (!rmj_mul_size_checked((rmj_usize)js->max_fences, sizeof(rmj_fence_slot), NULL) ||
        !rmj_mul_size_checked((rmj_usize)js->max_jobs, sizeof(rmj_job_slot), NULL) ||
        !rmj_mul_size_checked((rmj_usize)wcnt, sizeof(rmj_thread), NULL)) {
        rmj_job_system_destroy(js);
        return RMJ_ERR_CAPACITY;
    }

    rmj_handle_pool_desc hpd = RMJ_DESC_INIT(rmj_handle_pool_desc);
    hpd.alloc = alloc;
    hpd.initial_capacity = js->max_fences;
    hpd.tag = RMJ_MEM_JOBS;
    rmj_result r = rmj_handle_pool_init(&js->fence_handles, &hpd);
    if (!rmj_result_is_ok(r)) {
        rmj_job_system_destroy(js);
        return r;
    }

    js->fences = (rmj_fence_slot*)rmj_alloc_aligned(
        alloc, sizeof(rmj_fence_slot) * (rmj_usize)js->max_fences,
        _Alignof(rmj_fence_slot), RMJ_ALLOC_PERSISTENT, RMJ_MEM_JOBS
    );
    js->jobs = (rmj_job_slot*)rmj_alloc_aligned(
        alloc, sizeof(rmj_job_slot) * (rmj_usize)js->max_jobs,
        _Alignof(rmj_job_slot), RMJ_ALLOC_PERSISTENT, RMJ_MEM_JOBS
    );
    js->workers = (rmj_thread*)rmj_alloc_aligned(
        alloc, sizeof(rmj_thread) * (rmj_usize)wcnt,
        _Alignof(rmj_thread), RMJ_ALLOC_PERSISTENT, RMJ_MEM_JOBS
    );
    if (!js->fences || !js->jobs || !js->workers) {
        rmj_job_system_destroy(js);
        return RMJ_ERR_OUT_OF_MEMORY;
    }

    for (rmj_u32 i = 0U; i < js->max_fences; ++i) {
        js->fences[i].remaining = 0U;
        js->fences[i].waiters_head = RMJ_JOB_NONE;
    }
    for (rmj_u32 i = 0U; i < js->max_jobs; ++i) {
        memset(&js->jobs[i], 0, sizeof(js->jobs[i]));
        js->jobs[i].next = (i + 1U < js->max_jobs) ? (i + 1U) : RMJ_JOB_NONE;
    }
    js->free_job_head = 0U;

    js->worker_capacity = wcnt;
    js->worker_count = 0U;
    for (rmj_u32 i = 0U; i < wcnt; ++i) {
        rmj_worker_arg* warg = (rmj_worker_arg*)rmj_alloc_aligned(
            alloc, sizeof(rmj_worker_arg), _Alignof(rmj_worker_arg), RMJ_ALLOC_PERSISTENT, RMJ_MEM_JOBS
        );
        if (!warg) {
            rmj_job_system_destroy(js);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        warg->js = js;
        warg->worker_index = i + 1U; /* worker 0 reserved for main/caller helping */
        rmj_result tr = rmj_thread_create(&js->workers[i], worker_thread_main, warg);
        if (!rmj_result_is_ok(tr)) {
            rmj_free_aligned(alloc, warg, sizeof(*warg), RMJ_ALLOC_PERSISTENT, RMJ_MEM_JOBS);
            rmj_job_system_destroy(js);
            return tr;
        }
        js->worker_count++;
    }
    js->stats.worker_count = js->worker_count;
    *out_js = js;
    return RMJ_OK;
}

void rmj_job_system_destroy(rmj_job_system* js) {
    if (!js) return;
    const rmj_allocator* alloc = js->alloc;

    rmj_mutex_lock(&js->lock);
    js->shutting_down = true;
    /* Cancel ALL cancellable jobs (both runnable AND parked on waiters_head). */
    if (js->jobs) {
        for (rmj_u32 i = 0U; i < js->max_jobs; ++i) {
            if (js->jobs[i].in_use && js->jobs[i].cancellable) {
                js->jobs[i].cancelled = true;
            }
        }
    }
    rmj_cond_broadcast(&js->cv_work);
    rmj_cond_broadcast(&js->cv_done);
    rmj_mutex_unlock(&js->lock);

    for (rmj_u32 i = 0U; i < js->worker_count; ++i) {
        (void)rmj_thread_join(&js->workers[i]);
    }

    /* Reclaim any remaining waiting range payloads */
    if (js->jobs) {
        for (rmj_u32 i = 0U; i < js->max_jobs; ++i) {
            if (js->jobs[i].range_payload) {
                rmj_free_aligned(alloc, js->jobs[i].range_payload, sizeof(rmj_range_payload),
                                 RMJ_ALLOC_POOL, RMJ_MEM_JOBS);
                js->jobs[i].range_payload = NULL;
            }
        }
        rmj_free_aligned(alloc, js->jobs, sizeof(rmj_job_slot) * (rmj_usize)js->max_jobs,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_JOBS);
    }
    if (js->fences) {
        rmj_free_aligned(alloc, js->fences, sizeof(rmj_fence_slot) * (rmj_usize)js->max_fences,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_JOBS);
    }
    if (js->workers) {
        rmj_free_aligned(alloc, js->workers, sizeof(rmj_thread) * (rmj_usize)js->worker_capacity,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_JOBS);
    }
    rmj_handle_pool_destroy(&js->fence_handles);
    rmj_cond_destroy(&js->cv_done);
    rmj_cond_destroy(&js->cv_work);
    rmj_mutex_destroy(&js->lock);
    rmj_free_aligned(alloc, js, sizeof(*js), RMJ_ALLOC_PERSISTENT, RMJ_MEM_JOBS);
}

rmj_result rmj_job_fence_create(rmj_job_system* js, rmj_job_fence* out_fence) {
    if (!js || !out_fence) return RMJ_ERR_INVALID_ARG;
    *out_fence = RMJ_JOB_FENCE_INVALID;

    rmj_mutex_lock(&js->lock);
    if (js->shutting_down) {
        rmj_mutex_unlock(&js->lock);
        return RMJ_ERR_INVALID_STATE;
    }
    if (rmj_handle_pool_live_count(&js->fence_handles) >= js->max_fences) {
        rmj_mutex_unlock(&js->lock);
        return RMJ_ERR_CAPACITY;
    }
    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&js->fence_handles, &h);
    if (rmj_result_is_ok(r)) {
        js->fences[h.index].remaining = 0U;
        js->fences[h.index].waiters_head = RMJ_JOB_NONE;
        out_fence->handle = h;
    }
    rmj_mutex_unlock(&js->lock);
    return r;
}

rmj_result rmj_job_fence_release(rmj_job_system* js, rmj_job_fence fence) {
    if (!js) return RMJ_ERR_INVALID_ARG;
    rmj_mutex_lock(&js->lock);
    rmj_result vr = rmj_handle_pool_validate(&js->fence_handles, fence.handle);
    if (!rmj_result_is_ok(vr)) {
        rmj_mutex_unlock(&js->lock);
        return vr;
    }
    rmj_u32 fidx = fence.handle.index;
    if (js->fences[fidx].remaining > 0U || js->fences[fidx].waiters_head != RMJ_JOB_NONE) {
        rmj_mutex_unlock(&js->lock);
        return RMJ_ERR_INVALID_STATE;
    }
    rmj_result r = rmj_handle_pool_free(&js->fence_handles, fence.handle);
    rmj_mutex_unlock(&js->lock);
    return r;
}

bool rmj_job_fence_is_done(rmj_job_system* js, rmj_job_fence fence) {
    if (!js) return true;
    rmj_mutex_lock(&js->lock);
    bool done = true;
    if (rmj_handle_pool_is_alive(&js->fence_handles, fence.handle)) {
        done = (js->fences[fence.handle.index].remaining == 0U);
    }
    rmj_mutex_unlock(&js->lock);
    return done;
}

static rmj_result submit_internal_locked(
    rmj_job_system* js,
    rmj_job_fn fn,
    void* user_data,
    rmj_range_payload* rp,
    rmj_job_fence wait_for,
    rmj_job_fence signal_fence,
    bool cancellable
) {
    if (js->shutting_down) return RMJ_ERR_INVALID_STATE;
    if (rmj_handle_is_valid(signal_fence.handle) && rmj_handle_is_valid(wait_for.handle) &&
        rmj_handle_eq(signal_fence.handle, wait_for.handle)) {
        return RMJ_ERR_INVALID_ARG; /* Self-dependency deadlock rejected */
    }
    if (rmj_handle_is_valid(signal_fence.handle)) {
        rmj_result sr = rmj_handle_pool_validate(&js->fence_handles, signal_fence.handle);
        if (!rmj_result_is_ok(sr)) return sr;
        if (js->fences[signal_fence.handle.index].remaining == UINT32_MAX) return RMJ_ERR_CAPACITY;
    }
    bool has_wait = false;
    if (rmj_handle_is_valid(wait_for.handle)) {
        rmj_result wr = rmj_handle_pool_validate(&js->fence_handles, wait_for.handle);
        if (!rmj_result_is_ok(wr)) return wr;
        has_wait = (js->fences[wait_for.handle.index].remaining > 0U);
    }

    rmj_u32 slot = alloc_job_slot_locked(js);
    if (slot == RMJ_JOB_NONE) return RMJ_ERR_CAPACITY;

    js->jobs[slot].fn = fn;
    js->jobs[slot].user_data = user_data;
    js->jobs[slot].range_payload = rp;
    js->jobs[slot].wait_for = wait_for;
    js->jobs[slot].signal_fence = signal_fence;
    js->jobs[slot].submit_ns = rmj_platform_time_ns();
    js->jobs[slot].cancellable = cancellable;
    js->jobs[slot].cancelled = false;

    if (rmj_handle_is_valid(signal_fence.handle)) {
        js->fences[signal_fence.handle.index].remaining++;
    }
    js->stats.submitted_count++;

    if (has_wait) {
        rmj_u32 widx = wait_for.handle.index;
        js->jobs[slot].is_waiting = true;
        js->jobs[slot].next = js->fences[widx].waiters_head;
        js->fences[widx].waiters_head = slot;
    } else {
        push_runnable_locked(js, slot);
    }
    return RMJ_OK;
}

rmj_result rmj_job_submit(rmj_job_system* js, const rmj_job_desc* desc) {
    if (!js || !desc || desc->struct_size < sizeof(rmj_job_desc) || !desc->fn) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_mutex_lock(&js->lock);
    rmj_u32 before_q = js->queue_depth;
    rmj_result r = submit_internal_locked(
        js, desc->fn, desc->user_data, NULL,
        desc->wait_for, desc->signal_fence, desc->cancellable
    );
    bool wake = rmj_result_is_ok(r) && (js->queue_depth > before_q);
    rmj_mutex_unlock(&js->lock);
    if (wake) rmj_cond_signal(&js->cv_work);
    return r;
}

rmj_result rmj_job_dispatch_range(
    rmj_job_system* js,
    rmj_u32 count,
    rmj_u32 batch_size,
    rmj_job_range_fn fn,
    void* user_data,
    rmj_job_fence wait_for,
    rmj_job_fence signal_fence,
    bool cancellable
) {
    if (!js || !fn) return RMJ_ERR_INVALID_ARG;
    if (count == 0U) return RMJ_OK;
    rmj_u32 bs = batch_size ? batch_size : 1U;
    rmj_u32 batch_count = (count / bs) + ((count % bs) != 0U ? 1U : 0U);

    if (rmj_handle_is_valid(signal_fence.handle) && rmj_handle_is_valid(wait_for.handle) &&
        rmj_handle_eq(signal_fence.handle, wait_for.handle)) {
        return RMJ_ERR_INVALID_ARG;
    }

    /* Pre-allocate all range payloads outside lock for atomic all-or-nothing submission */
    rmj_range_payload** rps = (rmj_range_payload**)rmj_alloc_aligned(
        js->alloc, sizeof(rmj_range_payload*) * (rmj_usize)batch_count,
        _Alignof(rmj_range_payload*), RMJ_ALLOC_SCRATCH, RMJ_MEM_JOBS
    );
    if (!rps) return RMJ_ERR_OUT_OF_MEMORY;
    memset(rps, 0, sizeof(rmj_range_payload*) * (rmj_usize)batch_count);

    rmj_u32 start = 0U;
    for (rmj_u32 bi = 0U; bi < batch_count; ++bi) {
        rmj_u32 chunk = RMJ_MIN(bs, count - start);
        rmj_range_payload* rp = (rmj_range_payload*)rmj_alloc_aligned(
            js->alloc, sizeof(rmj_range_payload), _Alignof(rmj_range_payload),
            RMJ_ALLOC_POOL, RMJ_MEM_JOBS
        );
        if (!rp) {
            for (rmj_u32 k = 0U; k < bi; ++k) {
                rmj_free_aligned(js->alloc, rps[k], sizeof(rmj_range_payload), RMJ_ALLOC_POOL, RMJ_MEM_JOBS);
            }
            rmj_free_aligned(js->alloc, rps, sizeof(rmj_range_payload*) * (rmj_usize)batch_count,
                             RMJ_ALLOC_SCRATCH, RMJ_MEM_JOBS);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        rp->fn = fn; rp->user_data = user_data; rp->start = start; rp->end = start + chunk;
        rps[bi] = rp;
        start += chunk;
    }

    rmj_mutex_lock(&js->lock);
    /* Verify capacity & state upfront so we never partially enqueue */
    rmj_result check = RMJ_OK;
    if (js->shutting_down) {
        check = RMJ_ERR_INVALID_STATE;
    } else {
        if (rmj_handle_is_valid(signal_fence.handle)) {
            check = rmj_handle_pool_validate(&js->fence_handles, signal_fence.handle);
            if (rmj_result_is_ok(check) &&
                js->fences[signal_fence.handle.index].remaining > UINT32_MAX - batch_count) {
                check = RMJ_ERR_CAPACITY;
            }
        }
        if (rmj_result_is_ok(check) && rmj_handle_is_valid(wait_for.handle)) {
            check = rmj_handle_pool_validate(&js->fence_handles, wait_for.handle);
        }
        if (rmj_result_is_ok(check)) {
            rmj_u32 avail = 0U;
            rmj_u32 cur = js->free_job_head;
            while (cur != RMJ_JOB_NONE && avail < batch_count) { avail++; cur = js->jobs[cur].next; }
            if (avail < batch_count) check = RMJ_ERR_CAPACITY;
        }
    }

    if (!rmj_result_is_ok(check)) {
        rmj_mutex_unlock(&js->lock);
        for (rmj_u32 k = 0U; k < batch_count; ++k) {
            rmj_free_aligned(js->alloc, rps[k], sizeof(rmj_range_payload), RMJ_ALLOC_POOL, RMJ_MEM_JOBS);
        }
        rmj_free_aligned(js->alloc, rps, sizeof(rmj_range_payload*) * (rmj_usize)batch_count,
                         RMJ_ALLOC_SCRATCH, RMJ_MEM_JOBS);
        return check;
    }

    rmj_u32 before_q = js->queue_depth;
    for (rmj_u32 bi = 0U; bi < batch_count; ++bi) {
        (void)submit_internal_locked(js, range_job_trampoline, rps[bi], rps[bi],
                                     wait_for, signal_fence, cancellable);
    }
    bool wake = (js->queue_depth > before_q);
    rmj_mutex_unlock(&js->lock);
    rmj_free_aligned(js->alloc, rps, sizeof(rmj_range_payload*) * (rmj_usize)batch_count,
                     RMJ_ALLOC_SCRATCH, RMJ_MEM_JOBS);
    if (wake) rmj_cond_broadcast(&js->cv_work);
    return RMJ_OK;
}

rmj_result rmj_job_wait(rmj_job_system* js, rmj_job_fence fence) {
    if (!js) return RMJ_ERR_INVALID_ARG;
    if (!rmj_handle_is_valid(fence.handle)) return RMJ_OK;

    rmj_mutex_lock(&js->lock);
    rmj_result vr = rmj_handle_pool_validate(&js->fence_handles, fence.handle);
    if (!rmj_result_is_ok(vr)) {
        rmj_mutex_unlock(&js->lock);
        return vr;
    }

    /* Re-validate handle liveness each iteration to prevent ABA slot reuse races.
     * Never exit early during shutdown while remaining > 0 (in-flight job still uses caller data). */
    while (rmj_handle_pool_is_alive(&js->fence_handles, fence.handle) &&
           js->fences[fence.handle.index].remaining > 0U) {
        if (run_one_job_locked(js, t_worker_index)) {
            continue;
        }
        rmj_cond_wait(&js->cv_done, &js->lock);
    }
    rmj_mutex_unlock(&js->lock);
    return RMJ_OK;
}

rmj_result rmj_job_cancel(rmj_job_system* js, rmj_job_fence fence) {
    if (!js) return RMJ_ERR_INVALID_ARG;
    rmj_mutex_lock(&js->lock);
    rmj_result vr = rmj_handle_pool_validate(&js->fence_handles, fence.handle);
    if (!rmj_result_is_ok(vr)) {
        rmj_mutex_unlock(&js->lock);
        return vr;
    }

    /* Mark cancellable queued runnable jobs targeting this fence */
    rmj_u32 cur = js->run_head;
    while (cur != RMJ_JOB_NONE) {
        if (js->jobs[cur].cancellable &&
            rmj_handle_eq(js->jobs[cur].signal_fence.handle, fence.handle)) {
            js->jobs[cur].cancelled = true;
        }
        cur = js->jobs[cur].next;
    }
    /* Immediately unlink & retire cancellable waiting jobs targeting this fence */
    rmj_u32 completed = 0U;
    for (rmj_u32 f = 0U; f < js->max_fences; ++f) {
        rmj_u32 prev = RMJ_JOB_NONE;
        rmj_u32 w = js->fences[f].waiters_head;
        while (w != RMJ_JOB_NONE) {
            rmj_u32 next_w = js->jobs[w].next;
            if (js->jobs[w].cancellable &&
                rmj_handle_eq(js->jobs[w].signal_fence.handle, fence.handle)) {
                if (prev == RMJ_JOB_NONE) {
                    js->fences[f].waiters_head = next_w;
                } else {
                    js->jobs[prev].next = next_w;
                }
                js->stats.cancelled_count++;
                free_job_slot_locked(js, w);
                completed++;
            } else {
                prev = w;
            }
            w = next_w;
        }
    }
    for (rmj_u32 k = 0U; k < completed; ++k) {
        complete_fence_one_locked(js, fence);
    }
    rmj_cond_broadcast(&js->cv_work);
    rmj_mutex_unlock(&js->lock);
    return RMJ_OK;
}

bool rmj_job_pump_one(rmj_job_system* js) {
    if (!js) return false;
    rmj_mutex_lock(&js->lock);
    bool ran = run_one_job_locked(js, t_worker_index);
    rmj_mutex_unlock(&js->lock);
    return ran;
}

void rmj_job_get_stats(rmj_job_system* js, rmj_job_stats* out_stats) {
    if (!out_stats) return;
    if (!js) {
        memset(out_stats, 0, sizeof(*out_stats));
        return;
    }
    rmj_mutex_lock(&js->lock);
    *out_stats = js->stats;
    out_stats->queue_depth = js->queue_depth;
    rmj_mutex_unlock(&js->lock);
}
