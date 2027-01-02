#include "ramanuj/jobs/jobs.h"
#include "ramanuj/core/platform.h"

#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define RMJ_JOB_NONE UINT32_MAX
#define RMJ_WS_DEQUE_CAP 1024U
#define RMJ_WS_DEQUE_MASK (RMJ_WS_DEQUE_CAP - 1U)
#define RMJ_WS_BATCH_MAX 8U
#define RMJ_PROF_DEFAULT_CAP 1024U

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
    const char* debug_name;
    rmj_job_fence wait_for;
    rmj_job_fence signal_fence;
    rmj_u64 submit_ns;
    rmj_u32 next;
    bool cancellable;
    _Atomic bool cancelled;
    bool in_use;
    bool is_waiting;
} rmj_job_slot;

typedef struct rmj_prof_entry {
    _Atomic rmj_u64 seq; /* 0=empty, odd=writing, even=committed */
    _Atomic rmj_u64 start_ns;
    _Atomic rmj_u64 end_ns;
    _Atomic rmj_u64 frame_index;
    _Atomic uintptr_t name_ptr;
} rmj_prof_entry;

typedef struct rmj_prof_ring {
    alignas(64) _Atomic rmj_u64 write_idx;
    rmj_prof_entry* entries;
} rmj_prof_ring;

typedef struct rmj_fence_slot {
    rmj_u32 remaining;
    rmj_u32 waiters_head;
} rmj_fence_slot;

/* Per-worker Chase-Lev lock-free work-stealing ring deque (single owner push/pop, multi-thief steal). */
typedef struct rmj_ws_deque {
    alignas(64) _Atomic int64_t top;
    alignas(64) _Atomic int64_t bottom;
    _Atomic rmj_u32 items[RMJ_WS_DEQUE_CAP];
} rmj_ws_deque;

static void ws_deque_init(rmj_ws_deque* d) {
    atomic_init(&d->top, 0);
    atomic_init(&d->bottom, 0);
    for (rmj_u32 i = 0U; i < RMJ_WS_DEQUE_CAP; ++i) {
        atomic_init(&d->items[i], RMJ_JOB_NONE);
    }
}

/* Owner-only push. Returns false if ring is full. */
static bool ws_deque_push(rmj_ws_deque* d, rmj_u32 job_idx) {
    int64_t b = atomic_load_explicit(&d->bottom, memory_order_relaxed);
    int64_t t = atomic_load_explicit(&d->top, memory_order_acquire);
    if (b - t >= (int64_t)RMJ_WS_DEQUE_CAP) {
        return false;
    }
    atomic_store_explicit(&d->items[(rmj_u32)b & RMJ_WS_DEQUE_MASK], job_idx, memory_order_relaxed);
    atomic_store_explicit(&d->bottom, b + 1, memory_order_release);
    return true;
}

/* Owner-only LIFO pop. Returns RMJ_JOB_NONE if empty. */
static rmj_u32 ws_deque_pop(rmj_ws_deque* d) {
    int64_t b = atomic_load_explicit(&d->bottom, memory_order_relaxed) - 1;
    atomic_store_explicit(&d->bottom, b, memory_order_seq_cst);
    int64_t t = atomic_load_explicit(&d->top, memory_order_seq_cst);
    rmj_u32 idx = RMJ_JOB_NONE;
    if (t <= b) {
        idx = atomic_load_explicit(&d->items[(rmj_u32)b & RMJ_WS_DEQUE_MASK], memory_order_relaxed);
        if (t == b) {
            int64_t expected = t;
            if (!atomic_compare_exchange_strong_explicit(&d->top, &expected, t + 1,
                                                         memory_order_seq_cst, memory_order_relaxed)) {
                idx = RMJ_JOB_NONE;
            }
            atomic_store_explicit(&d->bottom, b + 1, memory_order_relaxed);
        }
    } else {
        atomic_store_explicit(&d->bottom, b + 1, memory_order_relaxed);
    }
    return idx;
}

/* Any-thread FIFO steal. Returns RMJ_JOB_NONE if empty or lost CAS race. */
static rmj_u32 ws_deque_steal(rmj_ws_deque* d) {
    int64_t t = atomic_load_explicit(&d->top, memory_order_seq_cst);
    int64_t b = atomic_load_explicit(&d->bottom, memory_order_seq_cst);
    if (t < b) {
        rmj_u32 idx = atomic_load_explicit(&d->items[(rmj_u32)t & RMJ_WS_DEQUE_MASK], memory_order_relaxed);
        if (atomic_compare_exchange_strong_explicit(&d->top, &t, t + 1,
                                                    memory_order_seq_cst, memory_order_relaxed)) {
            return idx;
        }
    }
    return RMJ_JOB_NONE;
}

struct rmj_job_system {
    const rmj_allocator* alloc;
    rmj_mutex lock;
    rmj_cond cv_work;
    rmj_cond cv_done;

    rmj_thread* workers;
    rmj_ws_deque* deques;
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
    _Atomic rmj_u32 deque_queued;
    _Atomic rmj_u64 stolen_count;

    rmj_prof_ring* prof_rings; /* worker_capacity + 1 slots (0 = caller helping, 1..N = workers) */
    rmj_u32 prof_cap;
    _Atomic bool prof_enabled;
    _Atomic rmj_u64 prof_frame_index;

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
    js->jobs[idx].fn = NULL;
    js->jobs[idx].user_data = NULL;
    js->jobs[idx].range_payload = NULL;
    js->jobs[idx].debug_name = NULL;
    js->jobs[idx].wait_for = RMJ_JOB_FENCE_INVALID;
    js->jobs[idx].signal_fence = RMJ_JOB_FENCE_INVALID;
    js->jobs[idx].submit_ns = 0U;
    js->jobs[idx].next = RMJ_JOB_NONE;
    js->jobs[idx].cancellable = false;
    atomic_store_explicit(&js->jobs[idx].cancelled, false, memory_order_relaxed);
    js->jobs[idx].in_use = true;
    js->jobs[idx].is_waiting = false;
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

static void record_prof_event(rmj_job_system* js, rmj_u32 worker_index, const char* name,
                              rmj_u64 start_ns, rmj_u64 end_ns) {
    if (!js->prof_rings || !atomic_load_explicit(&js->prof_enabled, memory_order_relaxed)) return;
    if (worker_index > js->worker_capacity) return;
    rmj_prof_ring* ring = &js->prof_rings[worker_index];
    if (!ring->entries || js->prof_cap == 0U) return;

    rmj_u64 idx = atomic_load_explicit(&ring->write_idx, memory_order_relaxed);
    rmj_u32 slot = (rmj_u32)(idx % (rmj_u64)js->prof_cap);
    rmj_prof_entry* e = &ring->entries[slot];
    rmj_u64 gen = atomic_load_explicit(&e->seq, memory_order_relaxed);
    /* Transition to odd (write in progress), store fields, then publish even generation. */
    atomic_store_explicit(&e->seq, gen + 1ULL, memory_order_release);
    atomic_store_explicit(&e->start_ns, start_ns, memory_order_relaxed);
    atomic_store_explicit(&e->end_ns, end_ns, memory_order_relaxed);
    atomic_store_explicit(&e->frame_index,
                          atomic_load_explicit(&js->prof_frame_index, memory_order_relaxed),
                          memory_order_relaxed);
    atomic_store_explicit(&e->name_ptr, (uintptr_t)(name ? name : "job"), memory_order_relaxed);
    atomic_store_explicit(&e->seq, gen + 2ULL, memory_order_release);
    atomic_store_explicit(&ring->write_idx, idx + 1ULL, memory_order_release);
}

static void execute_claimed_job_unlocked(rmj_job_system* js, rmj_u32 idx, rmj_u32 worker_index) {
    rmj_job_fn fn = js->jobs[idx].fn;
    void* ud = js->jobs[idx].user_data;
    rmj_range_payload* rp = js->jobs[idx].range_payload;
    const char* dbg_name = js->jobs[idx].debug_name;
    rmj_job_fence sig = js->jobs[idx].signal_fence;
    rmj_u64 sub_ns = js->jobs[idx].submit_ns;
    bool cancelled = atomic_load_explicit(&js->jobs[idx].cancelled, memory_order_acquire);

    if (cancelled) {
        rmj_mutex_lock(&js->lock);
        js->stats.cancelled_count++;
        js->jobs[idx].range_payload = NULL;
        free_job_slot_locked(js, idx);
        complete_fence_one_locked(js, sig);
        rmj_mutex_unlock(&js->lock);
        if (rp) {
            rmj_free_aligned(js->alloc, rp, sizeof(rmj_range_payload), RMJ_ALLOC_POOL, RMJ_MEM_JOBS);
        }
        return;
    }

    rmj_u64 start_ns = rmj_platform_time_ns();
    if (fn) {
        fn(ud, worker_index);
    }
    rmj_u64 end_ns = rmj_platform_time_ns();
    if (rp) {
        rmj_free_aligned(js->alloc, rp, sizeof(rmj_range_payload), RMJ_ALLOC_POOL, RMJ_MEM_JOBS);
    }
    if (worker_index > 0U) {
        record_prof_event(js, worker_index, dbg_name ? dbg_name : (rp ? "range_batch" : "job"),
                          start_ns, end_ns);
    }

    rmj_mutex_lock(&js->lock);
    if (worker_index == 0U) {
        record_prof_event(js, 0U, dbg_name ? dbg_name : (rp ? "range_batch" : "job"),
                          start_ns, end_ns);
    }
    js->jobs[idx].range_payload = NULL;
    if (start_ns >= sub_ns) {
        rmj_u64 lat = start_ns - sub_ns;
        if (lat > js->stats.max_queue_latency_ns) {
            js->stats.max_queue_latency_ns = lat;
        }
    }
    js->stats.executed_count++;
    if (end_ns >= start_ns) {
        js->stats.total_exec_ns += (end_ns - start_ns);
    }
    free_job_slot_locked(js, idx);
    complete_fence_one_locked(js, sig);
    rmj_mutex_unlock(&js->lock);
}

static bool run_one_job_locked(rmj_job_system* js, rmj_u32 worker_index) {
    rmj_u32 idx = pop_runnable_locked(js);
    if (idx == RMJ_JOB_NONE) return false;

    rmj_job_fn fn = js->jobs[idx].fn;
    void* ud = js->jobs[idx].user_data;
    rmj_range_payload* rp = js->jobs[idx].range_payload;
    const char* dbg_name = js->jobs[idx].debug_name;
    rmj_job_fence sig = js->jobs[idx].signal_fence;
    rmj_u64 sub_ns = js->jobs[idx].submit_ns;
    bool cancelled = atomic_load_explicit(&js->jobs[idx].cancelled, memory_order_acquire);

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
    if (worker_index > 0U) {
        record_prof_event(js, worker_index, dbg_name ? dbg_name : (rp ? "range_batch" : "job"),
                          start_ns, end_ns);
    }
    rmj_mutex_lock(&js->lock);
    if (worker_index == 0U) {
        record_prof_event(js, 0U, dbg_name ? dbg_name : (rp ? "range_batch" : "job"),
                          start_ns, end_ns);
    }

    js->stats.executed_count++;
    if (end_ns >= start_ns) {
        js->stats.total_exec_ns += (end_ns - start_ns);
    }
    complete_fence_one_locked(js, sig);
    return true;
}

static rmj_u32 try_steal_any(rmj_job_system* js, rmj_u32 skip_deque_idx) {
    rmj_u32 n = js->worker_capacity;
    if (!js->deques || n == 0U) return RMJ_JOB_NONE;
    rmj_u32 start = (skip_deque_idx < n) ? ((skip_deque_idx + 1U) % n) : 0U;
    for (rmj_u32 k = 0U; k < n; ++k) {
        rmj_u32 victim = (start + k) % n;
        if (victim == skip_deque_idx) continue;
        rmj_u32 idx = ws_deque_steal(&js->deques[victim]);
        if (idx != RMJ_JOB_NONE) {
            atomic_fetch_sub_explicit(&js->deque_queued, 1U, memory_order_acq_rel);
            atomic_fetch_add_explicit(&js->stolen_count, 1ULL, memory_order_relaxed);
            return idx;
        }
    }
    return RMJ_JOB_NONE;
}

static _Thread_local rmj_u32 t_worker_index = 0U;
static _Thread_local rmj_job_system* t_worker_js = NULL;

static void worker_thread_main(void* user_data) {
    rmj_worker_arg* arg = (rmj_worker_arg*)user_data;
    rmj_job_system* js = arg->js;
    rmj_u32 widx = arg->worker_index; /* 1..worker_count */
    rmj_u32 didx = widx - 1U;
    t_worker_index = widx;
    t_worker_js = js;
    rmj_free_aligned(js->alloc, arg, sizeof(rmj_worker_arg), RMJ_ALLOC_PERSISTENT, RMJ_MEM_JOBS);

    for (;;) {
        /* 1. Lock-free LIFO pop from own Chase-Lev deque */
        rmj_u32 job = ws_deque_pop(&js->deques[didx]);
        if (job != RMJ_JOB_NONE) {
            atomic_fetch_sub_explicit(&js->deque_queued, 1U, memory_order_acq_rel);
            execute_claimed_job_unlocked(js, job, widx);
            continue;
        }

        /* 2. Lock-free FIFO steal from peer worker deques */
        job = try_steal_any(js, didx);
        if (job != RMJ_JOB_NONE) {
            execute_claimed_job_unlocked(js, job, widx);
            continue;
        }

        /* 3. Pull a batch from global FIFO queue (amortizes mutex lock by up to 8x) */
        rmj_mutex_lock(&js->lock);
        rmj_u32 first = pop_runnable_locked(js);
        if (first != RMJ_JOB_NONE) {
            rmj_u32 want = js->worker_capacity ? (js->queue_depth / js->worker_capacity) : 0U;
            if (want > RMJ_WS_BATCH_MAX) want = RMJ_WS_BATCH_MAX;
            rmj_u32 pushed = 0U;
            for (rmj_u32 k = 0U; k < want; ++k) {
                rmj_u32 extra = pop_runnable_locked(js);
                if (extra == RMJ_JOB_NONE) break;
                /* Publish deque_queued BEFORE extra becomes stealable so thieves never underflow to UINT32_MAX */
                atomic_fetch_add_explicit(&js->deque_queued, 1U, memory_order_release);
                if (ws_deque_push(&js->deques[didx], extra)) {
                    pushed++;
                } else {
                    atomic_fetch_sub_explicit(&js->deque_queued, 1U, memory_order_relaxed);
                    push_runnable_locked(js, extra);
                    break;
                }
            }
            rmj_mutex_unlock(&js->lock);
            if (pushed > 0U) rmj_cond_broadcast(&js->cv_work);
            execute_claimed_job_unlocked(js, first, widx);
            continue;
        }

        if (js->shutting_down && atomic_load_explicit(&js->deque_queued, memory_order_acquire) == 0U) {
            rmj_mutex_unlock(&js->lock);
            break;
        }
        /* Timed wait prevents missed wakeups while peers still hold deque work during shutdown */
        (void)rmj_cond_wait_timeout_ns(&js->cv_work, &js->lock, 2000000ULL);
        rmj_mutex_unlock(&js->lock);
    }
    t_worker_index = 0U;
    t_worker_js = NULL;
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
        !rmj_mul_size_checked((rmj_usize)wcnt, sizeof(rmj_thread), NULL) ||
        !rmj_mul_size_checked((rmj_usize)wcnt, sizeof(rmj_ws_deque), NULL)) {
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
    js->deques = (rmj_ws_deque*)rmj_alloc_aligned(
        alloc, sizeof(rmj_ws_deque) * (rmj_usize)wcnt,
        _Alignof(rmj_ws_deque), RMJ_ALLOC_PERSISTENT, RMJ_MEM_JOBS
    );
    if (!js->fences || !js->jobs || !js->workers || !js->deques) {
        rmj_job_system_destroy(js);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    atomic_init(&js->deque_queued, 0U);
    atomic_init(&js->stolen_count, 0ULL);
    for (rmj_u32 i = 0U; i < wcnt; ++i) {
        ws_deque_init(&js->deques[i]);
    }

    for (rmj_u32 i = 0U; i < js->max_fences; ++i) {
        js->fences[i].remaining = 0U;
        js->fences[i].waiters_head = RMJ_JOB_NONE;
    }
    for (rmj_u32 i = 0U; i < js->max_jobs; ++i) {
        memset(&js->jobs[i], 0, sizeof(js->jobs[i]));
        atomic_init(&js->jobs[i].cancelled, false);
        js->jobs[i].next = (i + 1U < js->max_jobs) ? (i + 1U) : RMJ_JOB_NONE;
    }
    js->free_job_head = 0U;

    js->worker_capacity = wcnt;
    atomic_init(&js->prof_enabled, false);
    atomic_init(&js->prof_frame_index, 0ULL);
    if (desc->enable_profiler) {
        rmj_u32 pcap = desc->profiler_cap_per_worker ? desc->profiler_cap_per_worker : RMJ_PROF_DEFAULT_CAP;
        if (pcap < 16U) pcap = 16U;
        rmj_u32 rcnt = wcnt + 1U;
        rmj_usize ring_bytes = 0U, ent_bytes = 0U;
        if (!rmj_mul_size_checked((rmj_usize)rcnt, sizeof(rmj_prof_ring), &ring_bytes) ||
            !rmj_mul_size_checked((rmj_usize)pcap, sizeof(rmj_prof_entry), &ent_bytes)) {
            rmj_job_system_destroy(js);
            return RMJ_ERR_CAPACITY;
        }
        js->prof_rings = (rmj_prof_ring*)rmj_alloc_aligned(
            alloc, ring_bytes, _Alignof(rmj_prof_ring), RMJ_ALLOC_PERSISTENT, RMJ_MEM_JOBS);
        if (!js->prof_rings) {
            rmj_job_system_destroy(js);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        memset(js->prof_rings, 0, ring_bytes);
        js->prof_cap = pcap;
        for (rmj_u32 i = 0U; i < rcnt; ++i) {
            atomic_init(&js->prof_rings[i].write_idx, 0ULL);
            js->prof_rings[i].entries = (rmj_prof_entry*)rmj_alloc_aligned(
                alloc, ent_bytes, _Alignof(rmj_prof_entry), RMJ_ALLOC_PERSISTENT, RMJ_MEM_JOBS);
            if (!js->prof_rings[i].entries) {
                rmj_job_system_destroy(js);
                return RMJ_ERR_OUT_OF_MEMORY;
            }
            for (rmj_u32 e = 0U; e < pcap; ++e) {
                atomic_init(&js->prof_rings[i].entries[e].seq, 0ULL);
                atomic_init(&js->prof_rings[i].entries[e].start_ns, 0ULL);
                atomic_init(&js->prof_rings[i].entries[e].end_ns, 0ULL);
                atomic_init(&js->prof_rings[i].entries[e].frame_index, 0ULL);
                atomic_init(&js->prof_rings[i].entries[e].name_ptr, 0U);
            }
        }
        atomic_init(&js->prof_enabled, true);
    }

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
    /* Cancel ALL cancellable jobs (runnable, in deques, AND parked on waiters_head). */
    if (js->jobs) {
        for (rmj_u32 i = 0U; i < js->max_jobs; ++i) {
            if (js->jobs[i].in_use && js->jobs[i].cancellable) {
                atomic_store_explicit(&js->jobs[i].cancelled, true, memory_order_release);
            }
        }
    }
    rmj_cond_broadcast(&js->cv_work);
    rmj_cond_broadcast(&js->cv_done);
    rmj_mutex_unlock(&js->lock);

    for (rmj_u32 i = 0U; i < js->worker_count; ++i) {
        (void)rmj_thread_join(&js->workers[i]);
    }

    if (js->prof_rings) {
        rmj_u32 rcnt = js->worker_capacity + 1U;
        for (rmj_u32 i = 0U; i < rcnt; ++i) {
            if (js->prof_rings[i].entries) {
                rmj_free_aligned(alloc, js->prof_rings[i].entries,
                                 sizeof(rmj_prof_entry) * (rmj_usize)js->prof_cap,
                                 RMJ_ALLOC_PERSISTENT, RMJ_MEM_JOBS);
            }
        }
        rmj_free_aligned(alloc, js->prof_rings, sizeof(rmj_prof_ring) * (rmj_usize)rcnt,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_JOBS);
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
    if (js->deques) {
        rmj_free_aligned(alloc, js->deques, sizeof(rmj_ws_deque) * (rmj_usize)js->worker_capacity,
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
        if (h.index >= js->max_fences) {
            (void)rmj_handle_pool_free(&js->fence_handles, h);
            r = RMJ_ERR_CAPACITY;
        } else {
            js->fences[h.index].remaining = 0U;
            js->fences[h.index].waiters_head = RMJ_JOB_NONE;
            out_fence->handle = h;
        }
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

/* Iterative DFS over waiting jobs: returns true if start_fence transitively reaches target_fence. */
static bool fence_reaches_locked(const rmj_job_system* js, rmj_job_fence start_fence, rmj_job_fence target_fence) {
    if (!rmj_handle_is_valid(start_fence.handle) || !rmj_handle_is_valid(target_fence.handle)) {
        return false;
    }
    rmj_u32 start_idx = start_fence.handle.index;
    rmj_u32 target_idx = target_fence.handle.index;
    if (start_idx == target_idx) return true;
    if (js->max_fences == 0U || start_idx >= js->max_fences || target_idx >= js->max_fences) {
        return false;
    }

    rmj_u8 inline_vis[1024];
    rmj_u32 inline_stk[256];
    rmj_u8* visited = inline_vis;
    rmj_u32* stack = inline_stk;
    bool vis_heap = false;
    bool stk_heap = false;
    if (js->max_fences > sizeof(inline_vis)) {
        visited = (rmj_u8*)rmj_alloc_aligned(js->alloc, (rmj_usize)js->max_fences, 16U,
                                             RMJ_ALLOC_SCRATCH, RMJ_MEM_JOBS);
        if (!visited) return true; /* conservative reject on OOM */
        vis_heap = true;
    }
    if (js->max_fences > (rmj_u32)RMJ_ARRAY_COUNT(inline_stk)) {
        rmj_usize sb = 0U;
        if (!rmj_mul_size_checked((rmj_usize)js->max_fences, sizeof(rmj_u32), &sb)) {
            if (vis_heap) rmj_free_aligned(js->alloc, visited, (rmj_usize)js->max_fences, RMJ_ALLOC_SCRATCH, RMJ_MEM_JOBS);
            return true;
        }
        stack = (rmj_u32*)rmj_alloc_aligned(js->alloc, sb, _Alignof(rmj_u32),
                                            RMJ_ALLOC_SCRATCH, RMJ_MEM_JOBS);
        if (!stack) {
            if (vis_heap) rmj_free_aligned(js->alloc, visited, (rmj_usize)js->max_fences, RMJ_ALLOC_SCRATCH, RMJ_MEM_JOBS);
            return true;
        }
        stk_heap = true;
    }

    memset(visited, 0, (rmj_usize)js->max_fences);
    rmj_u32 top = 0U;
    visited[start_idx] = 1U;
    stack[top++] = start_idx;
    bool found = false;

    while (top > 0U && !found) {
        rmj_u32 fi = stack[--top];
        rmj_u32 j = js->fences[fi].waiters_head;
        while (j != RMJ_JOB_NONE) {
            const rmj_job_slot* slot = &js->jobs[j];
            if (rmj_handle_is_valid(slot->signal_fence.handle) &&
                rmj_handle_pool_is_alive(&js->fence_handles, slot->signal_fence.handle)) {
                rmj_u32 nxt = slot->signal_fence.handle.index;
                if (nxt == target_idx) {
                    found = true;
                    break;
                }
                if (!visited[nxt]) {
                    visited[nxt] = 1U;
                    stack[top++] = nxt;
                }
            }
            j = slot->next;
        }
    }

    if (stk_heap) {
        rmj_free_aligned(js->alloc, stack, sizeof(rmj_u32) * (rmj_usize)js->max_fences,
                         RMJ_ALLOC_SCRATCH, RMJ_MEM_JOBS);
    }
    if (vis_heap) {
        rmj_free_aligned(js->alloc, visited, (rmj_usize)js->max_fences,
                         RMJ_ALLOC_SCRATCH, RMJ_MEM_JOBS);
    }
    return found;
}

static rmj_result submit_internal_locked(
    rmj_job_system* js,
    rmj_job_fn fn,
    void* user_data,
    rmj_range_payload* rp,
    const char* debug_name,
    rmj_job_fence wait_for,
    rmj_job_fence signal_fence,
    bool cancellable,
    bool check_cycle
) {
    if (js->shutting_down) return RMJ_ERR_INVALID_STATE;
    if (rmj_handle_is_valid(signal_fence.handle)) {
        rmj_result sr = rmj_handle_pool_validate(&js->fence_handles, signal_fence.handle);
        if (!rmj_result_is_ok(sr)) return sr;
        if (js->fences[signal_fence.handle.index].remaining == UINT32_MAX) return RMJ_ERR_CAPACITY;
    }
    bool has_wait = false;
    if (rmj_handle_is_valid(wait_for.handle)) {
        rmj_result wr = rmj_handle_pool_validate(&js->fence_handles, wait_for.handle);
        if (!rmj_result_is_ok(wr)) return wr;
        if (check_cycle && rmj_handle_is_valid(signal_fence.handle) &&
            fence_reaches_locked(js, signal_fence, wait_for)) {
            return RMJ_ERR_INVALID_ARG; /* Direct or transitive DAG cycle rejected */
        }
        has_wait = (js->fences[wait_for.handle.index].remaining > 0U);
    }

    rmj_u32 slot = alloc_job_slot_locked(js);
    if (slot == RMJ_JOB_NONE) return RMJ_ERR_CAPACITY;

    js->jobs[slot].fn = fn;
    js->jobs[slot].user_data = user_data;
    js->jobs[slot].range_payload = rp;
    js->jobs[slot].debug_name = debug_name;
    js->jobs[slot].wait_for = wait_for;
    js->jobs[slot].signal_fence = signal_fence;
    js->jobs[slot].submit_ns = rmj_platform_time_ns();
    js->jobs[slot].cancellable = cancellable;
    atomic_store_explicit(&js->jobs[slot].cancelled, false, memory_order_relaxed);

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
        js, desc->fn, desc->user_data, NULL, desc->debug_name,
        desc->wait_for, desc->signal_fence, desc->cancellable, true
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

    /* Fast pre-validation under lock BEFORE allocating potentially huge range payloads */
    rmj_mutex_lock(&js->lock);
    rmj_result pre = RMJ_OK;
    if (js->shutting_down) {
        pre = RMJ_ERR_INVALID_STATE;
    } else if (batch_count > js->max_jobs) {
        pre = RMJ_ERR_CAPACITY;
    } else {
        if (rmj_handle_is_valid(signal_fence.handle)) {
            pre = rmj_handle_pool_validate(&js->fence_handles, signal_fence.handle);
            if (rmj_result_is_ok(pre) &&
                js->fences[signal_fence.handle.index].remaining > UINT32_MAX - batch_count) {
                pre = RMJ_ERR_CAPACITY;
            }
        }
        if (rmj_result_is_ok(pre) && rmj_handle_is_valid(wait_for.handle)) {
            pre = rmj_handle_pool_validate(&js->fence_handles, wait_for.handle);
        }
        if (rmj_result_is_ok(pre) &&
            rmj_handle_is_valid(signal_fence.handle) && rmj_handle_is_valid(wait_for.handle) &&
            fence_reaches_locked(js, signal_fence, wait_for)) {
            pre = RMJ_ERR_INVALID_ARG;
        }
        if (rmj_result_is_ok(pre)) {
            rmj_u32 avail = 0U;
            rmj_u32 cur = js->free_job_head;
            while (cur != RMJ_JOB_NONE && avail < batch_count) { avail++; cur = js->jobs[cur].next; }
            if (avail < batch_count) pre = RMJ_ERR_CAPACITY;
        }
    }
    rmj_mutex_unlock(&js->lock);
    if (!rmj_result_is_ok(pre)) return pre;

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
    /* Re-verify capacity, state & DAG acyclicity under lock so we never partially enqueue */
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
        if (rmj_result_is_ok(check) &&
            rmj_handle_is_valid(signal_fence.handle) && rmj_handle_is_valid(wait_for.handle) &&
            fence_reaches_locked(js, signal_fence, wait_for)) {
            check = RMJ_ERR_INVALID_ARG;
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
        (void)submit_internal_locked(js, range_job_trampoline, rps[bi], rps[bi], "range_batch",
                                     wait_for, signal_fence, cancellable, false);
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
    const rmj_u32 widx = (t_worker_js == js) ? t_worker_index : 0U;
    while (rmj_handle_pool_is_alive(&js->fence_handles, fence.handle) &&
           js->fences[fence.handle.index].remaining > 0U) {
        if (run_one_job_locked(js, widx)) {
            continue;
        }
        rmj_u32 skip = (widx > 0U) ? (widx - 1U) : UINT32_MAX;
        rmj_mutex_unlock(&js->lock);
        rmj_u32 owned = RMJ_JOB_NONE;
        if (widx > 0U) {
            owned = ws_deque_pop(&js->deques[widx - 1U]);
            if (owned != RMJ_JOB_NONE) {
                atomic_fetch_sub_explicit(&js->deque_queued, 1U, memory_order_acq_rel);
            }
        }
        if (owned == RMJ_JOB_NONE) {
            owned = try_steal_any(js, skip);
        }
        if (owned != RMJ_JOB_NONE) {
            execute_claimed_job_unlocked(js, owned, widx);
            rmj_mutex_lock(&js->lock);
            continue;
        }
        rmj_mutex_lock(&js->lock);
        if (!rmj_handle_pool_is_alive(&js->fence_handles, fence.handle) ||
            js->fences[fence.handle.index].remaining == 0U) {
            break;
        }
        if (js->run_head != RMJ_JOB_NONE) {
            continue;
        }
        (void)rmj_cond_wait_timeout_ns(&js->cv_done, &js->lock, 2000000ULL);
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

    /* Mark ALL cancellable in-use jobs (global queue AND worker deques) targeting this fence */
    for (rmj_u32 i = 0U; i < js->max_jobs; ++i) {
        if (js->jobs[i].in_use && !js->jobs[i].is_waiting && js->jobs[i].cancellable &&
            rmj_handle_eq(js->jobs[i].signal_fence.handle, fence.handle)) {
            atomic_store_explicit(&js->jobs[i].cancelled, true, memory_order_release);
        }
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
    const rmj_u32 widx = (t_worker_js == js) ? t_worker_index : 0U;
    rmj_mutex_lock(&js->lock);
    bool ran = run_one_job_locked(js, widx);
    rmj_mutex_unlock(&js->lock);
    if (ran) return true;
    rmj_u32 owned = RMJ_JOB_NONE;
    if (widx > 0U) {
        owned = ws_deque_pop(&js->deques[widx - 1U]);
        if (owned != RMJ_JOB_NONE) {
            atomic_fetch_sub_explicit(&js->deque_queued, 1U, memory_order_acq_rel);
        }
    }
    if (owned == RMJ_JOB_NONE) {
        rmj_u32 skip = (widx > 0U) ? (widx - 1U) : UINT32_MAX;
        owned = try_steal_any(js, skip);
    }
    if (owned != RMJ_JOB_NONE) {
        execute_claimed_job_unlocked(js, owned, widx);
        return true;
    }
    return false;
}

void rmj_job_get_stats(rmj_job_system* js, rmj_job_stats* out_stats) {
    if (!out_stats) return;
    if (!js) {
        memset(out_stats, 0, sizeof(*out_stats));
        return;
    }
    rmj_mutex_lock(&js->lock);
    *out_stats = js->stats;
    out_stats->queue_depth = js->queue_depth + atomic_load_explicit(&js->deque_queued, memory_order_relaxed);
    out_stats->stolen_count = atomic_load_explicit(&js->stolen_count, memory_order_relaxed);
    rmj_mutex_unlock(&js->lock);
}

rmj_result rmj_job_profiler_set_enabled(rmj_job_system* js, bool enabled) {
    if (!js) return RMJ_ERR_INVALID_ARG;
    if (enabled && !js->prof_rings) return RMJ_ERR_INVALID_STATE;
    atomic_store_explicit(&js->prof_enabled, enabled, memory_order_release);
    return RMJ_OK;
}

void rmj_job_profiler_frame_mark(rmj_job_system* js) {
    if (!js) return;
    atomic_fetch_add_explicit(&js->prof_frame_index, 1ULL, memory_order_relaxed);
}

rmj_result rmj_job_profiler_read(rmj_job_system* js, rmj_job_profile_event* out_events,
                                 rmj_u32 max_events, rmj_u32* out_count) {
    if (!js || !out_count || (max_events > 0U && !out_events)) return RMJ_ERR_INVALID_ARG;
    *out_count = 0U;
    if (!js->prof_rings || js->prof_cap == 0U) return RMJ_OK;

    rmj_u32 written = 0U;
    rmj_u32 rcnt = js->worker_capacity + 1U;
    for (rmj_u32 w = 0U; w < rcnt && written < max_events; ++w) {
        rmj_prof_ring* ring = &js->prof_rings[w];
        rmj_u64 head = atomic_load_explicit(&ring->write_idx, memory_order_acquire);
        rmj_u64 avail = (head < (rmj_u64)js->prof_cap) ? head : (rmj_u64)js->prof_cap;
        rmj_u64 start = head - avail;
        for (rmj_u64 k = start; k < head && written < max_events; ++k) {
            rmj_prof_entry* e = &ring->entries[k % (rmj_u64)js->prof_cap];
            rmj_u64 g1 = atomic_load_explicit(&e->seq, memory_order_acquire);
            if (g1 == 0ULL || (g1 & 1ULL) != 0ULL) continue;
            rmj_u64 s_ns = atomic_load_explicit(&e->start_ns, memory_order_relaxed);
            rmj_u64 e_ns = atomic_load_explicit(&e->end_ns, memory_order_relaxed);
            rmj_u64 fr = atomic_load_explicit(&e->frame_index, memory_order_relaxed);
            uintptr_t np = atomic_load_explicit(&e->name_ptr, memory_order_relaxed);
            rmj_u64 g2 = atomic_load_explicit(&e->seq, memory_order_acquire);
            if (g1 != g2) continue;
            out_events[written++] = (rmj_job_profile_event){
                .start_ns = s_ns,
                .end_ns = e_ns,
                .frame_index = fr,
                .worker_index = w,
                .name = np ? (const char*)np : "job"
            };
        }
    }
    *out_count = written;
    return RMJ_OK;
}

static bool prof_buf_reserve(const rmj_allocator* alloc, char** buf, rmj_usize* cap,
                             rmj_usize off, rmj_usize need) {
    if (need <= *cap - off) return true;
    rmj_usize req = 0U;
    if (off > SIZE_MAX - need) return false;
    req = off + need;
    rmj_usize ncap = (*cap > 0U) ? *cap : 256U;
    while (ncap < req) {
        if (ncap > SIZE_MAX / 2U) { ncap = req; break; }
        ncap *= 2U;
    }
    char* nb = (char*)rmj_alloc_aligned(alloc, ncap, 8U, RMJ_ALLOC_SCRATCH, RMJ_MEM_JOBS);
    if (!nb) return false;
    if (*buf && off > 0U) memcpy(nb, *buf, off);
    if (*buf) rmj_free_aligned(alloc, *buf, *cap, RMJ_ALLOC_SCRATCH, RMJ_MEM_JOBS);
    *buf = nb;
    *cap = ncap;
    return true;
}

static bool prof_buf_append_raw(const rmj_allocator* alloc, char** buf, rmj_usize* cap,
                                rmj_usize* off, const char* s, rmj_usize n) {
    if (!prof_buf_reserve(alloc, buf, cap, *off, n + 1U)) return false;
    memcpy(*buf + *off, s, n);
    *off += n;
    (*buf)[*off] = '\0';
    return true;
}

static bool prof_buf_append_json_str(const rmj_allocator* alloc, char** buf, rmj_usize* cap,
                                     rmj_usize* off, const char* s) {
    if (!prof_buf_append_raw(alloc, buf, cap, off, "\"", 1U)) return false;
    for (const unsigned char* p = (const unsigned char*)s; *p; ++p) {
        unsigned char c = *p;
        char esc[8];
        rmj_usize elen = 0U;
        if (c == '\"')      { esc[0] = '\\'; esc[1] = '\"'; elen = 2U; }
        else if (c == '\\') { esc[0] = '\\'; esc[1] = '\\'; elen = 2U; }
        else if (c == '\b') { esc[0] = '\\'; esc[1] = 'b';  elen = 2U; }
        else if (c == '\f') { esc[0] = '\\'; esc[1] = 'f';  elen = 2U; }
        else if (c == '\n') { esc[0] = '\\'; esc[1] = 'n';  elen = 2U; }
        else if (c == '\r') { esc[0] = '\\'; esc[1] = 'r';  elen = 2U; }
        else if (c == '\t') { esc[0] = '\\'; esc[1] = 't';  elen = 2U; }
        else if (c < 0x20U) {
            int n = snprintf(esc, sizeof(esc), "\\u%04x", (unsigned)c);
            if (n != 6) return false;
            elen = 6U;
        } else {
            esc[0] = (char)c;
            elen = 1U;
        }
        if (!prof_buf_append_raw(alloc, buf, cap, off, esc, elen)) return false;
    }
    return prof_buf_append_raw(alloc, buf, cap, off, "\"", 1U);
}

rmj_result rmj_job_profiler_export_chrome_trace(rmj_job_system* js, const char* filepath) {
    if (!js || !filepath || !filepath[0]) return RMJ_ERR_INVALID_ARG;
    if (!js->prof_rings || js->prof_cap == 0U) return RMJ_ERR_INVALID_STATE;

    rmj_usize rcnt = (rmj_usize)js->worker_capacity + 1U;
    rmj_usize max_ev_sz = 0U;
    rmj_usize ev_bytes = 0U;
    if (!rmj_mul_size_checked(rcnt, (rmj_usize)js->prof_cap, &max_ev_sz) ||
        max_ev_sz > (rmj_usize)UINT32_MAX ||
        !rmj_mul_size_checked(max_ev_sz, sizeof(rmj_job_profile_event), &ev_bytes)) {
        return RMJ_ERR_CAPACITY;
    }
    rmj_u32 max_ev = (rmj_u32)max_ev_sz;
    rmj_job_profile_event* evs = (rmj_job_profile_event*)rmj_alloc_aligned(
        js->alloc, ev_bytes, _Alignof(rmj_job_profile_event), RMJ_ALLOC_SCRATCH, RMJ_MEM_JOBS);
    if (!evs) return RMJ_ERR_OUT_OF_MEMORY;

    rmj_u32 cnt = 0U;
    rmj_result r = rmj_job_profiler_read(js, evs, max_ev, &cnt);
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(js->alloc, evs, ev_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_JOBS);
        return r;
    }

    rmj_usize cap = 0U;
    rmj_usize est = 0U;
    if (!rmj_mul_size_checked((rmj_usize)cnt, 160U, &est) || est > SIZE_MAX - 64U) {
        est = 4096U;
    } else {
        est += 64U;
    }
    char* buf = NULL;
    if (!prof_buf_reserve(js->alloc, &buf, &cap, 0U, est)) {
        rmj_free_aligned(js->alloc, evs, ev_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_JOBS);
        return RMJ_ERR_OUT_OF_MEMORY;
    }

    rmj_usize off = 0U;
    bool ok = prof_buf_append_raw(js->alloc, &buf, &cap, &off, "{\"traceEvents\":[", 16U);
    for (rmj_u32 i = 0U; ok && i < cnt; ++i) {
        double ts_us = (double)evs[i].start_ns * 0.001;
        double dur_us = (evs[i].end_ns >= evs[i].start_ns)
            ? (double)(evs[i].end_ns - evs[i].start_ns) * 0.001 : 0.0;
        const char* nm = evs[i].name ? evs[i].name : "job";
        const char* pfx = i ? ",{\"name\":" : "{\"name\":";
        ok = prof_buf_append_raw(js->alloc, &buf, &cap, &off, pfx, strlen(pfx));
        if (ok) ok = prof_buf_append_json_str(js->alloc, &buf, &cap, &off, nm);
        if (ok) {
            char tail[160];
            int n = snprintf(tail, sizeof(tail),
                             ",\"ph\":\"X\",\"ts\":%.3f,\"dur\":%.3f,\"pid\":1,\"tid\":%u,\"args\":{\"frame\":%llu}}",
                             ts_us, dur_us, evs[i].worker_index,
                             (unsigned long long)evs[i].frame_index);
            if (n < 0 || (rmj_usize)n >= sizeof(tail)) ok = false;
            else ok = prof_buf_append_raw(js->alloc, &buf, &cap, &off, tail, (rmj_usize)n);
        }
    }
    if (ok) ok = prof_buf_append_raw(js->alloc, &buf, &cap, &off, "]}\n", 3U);

    if (!ok) {
        r = RMJ_ERR_OUT_OF_MEMORY;
    } else {
        r = rmj_platform_write_file_atomic(filepath, buf, off);
    }
    if (buf) rmj_free_aligned(js->alloc, buf, cap, RMJ_ALLOC_SCRATCH, RMJ_MEM_JOBS);
    rmj_free_aligned(js->alloc, evs, ev_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_JOBS);
    return r;
}
