#include "ramanuj/core/log.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/jobs/events.h"
#include "ramanuj/jobs/jobs.h"

#include <stdio.h>
#include <string.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

typedef struct range_ctx {
    rmj_u32* out;
} range_ctx;

static void fill_range_fn(rmj_u32 start, rmj_u32 end, void* user_data, rmj_u32 worker_index) {
    (void)worker_index;
    range_ctx* ctx = (range_ctx*)user_data;
    for (rmj_u32 i = start; i < end; ++i) {
        ctx->out[i] = i * 3U + 1U;
    }
}

typedef struct dag_ctx {
    rmj_u32 value;
    rmj_u32 order[3];
    rmj_u32 step;
    rmj_mutex lock;
} dag_ctx;

static void dag_a(void* ud, rmj_u32 wi) {
    (void)wi;
    dag_ctx* c = (dag_ctx*)ud;
    rmj_platform_sleep_ms(2U);
    rmj_mutex_lock(&c->lock);
    c->value = 10U;
    c->order[c->step++] = 1U;
    rmj_mutex_unlock(&c->lock);
}

static void dag_b(void* ud, rmj_u32 wi) {
    (void)wi;
    dag_ctx* c = (dag_ctx*)ud;
    rmj_mutex_lock(&c->lock);
    c->value += 5U; /* must execute strictly after dag_a */
    c->order[c->step++] = 2U;
    rmj_mutex_unlock(&c->lock);
}

static void dag_c(void* ud, rmj_u32 wi) {
    (void)wi;
    dag_ctx* c = (dag_ctx*)ud;
    rmj_mutex_lock(&c->lock);
    c->value *= 2U; /* must execute strictly after dag_b -> (10+5)*2 = 30 */
    c->order[c->step++] = 3U;
    rmj_mutex_unlock(&c->lock);
}

static int test_job_system_dag_and_range(void) {
    rmj_job_system* js = NULL;
    rmj_job_system_desc jd = RMJ_DESC_INIT(rmj_job_system_desc);
    jd.worker_count = 3U;
    jd.max_jobs = 256U;
    jd.max_fences = 64U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_system_create(&jd, &js)));

    /* Parallel-for test */
    enum { N = 1024 };
    const rmj_allocator* a = rmj_memory_default_allocator();
    rmj_u32* arr = (rmj_u32*)rmj_alloc_aligned(a, sizeof(rmj_u32) * N, 16U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_TEST);
    ASSERT_TRUE(arr != NULL);
    memset(arr, 0, sizeof(rmj_u32) * N);
    range_ctx rctx = { .out = arr };

    rmj_job_fence rf;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &rf)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_dispatch_range(js, N, 64U, fill_range_fn, &rctx, RMJ_JOB_FENCE_INVALID, rf, true)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_wait(js, rf)));
    for (rmj_u32 i = 0U; i < N; ++i) {
        ASSERT_TRUE(arr[i] == i * 3U + 1U);
    }
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_release(js, rf)));
    /* Stale fence handle rejected */
    ASSERT_TRUE(rmj_job_fence_release(js, rf) == RMJ_ERR_STALE_HANDLE);
    rmj_free_aligned(a, arr, sizeof(rmj_u32) * N, RMJ_ALLOC_PERSISTENT, RMJ_MEM_TEST);

    /* Explicit DAG dependency chain: A -> B -> C */
    dag_ctx dc;
    memset(&dc, 0, sizeof(dc));
    ASSERT_TRUE(rmj_result_is_ok(rmj_mutex_init(&dc.lock)));
    rmj_job_fence fa, fb, fc;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &fa)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &fb)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &fc)));

    rmj_job_desc ja = RMJ_DESC_INIT(rmj_job_desc);
    ja.fn = dag_a; ja.user_data = &dc; ja.signal_fence = fa;
    rmj_job_desc jb = RMJ_DESC_INIT(rmj_job_desc);
    jb.fn = dag_b; jb.user_data = &dc; jb.wait_for = fa; jb.signal_fence = fb;
    rmj_job_desc jc = RMJ_DESC_INIT(rmj_job_desc);
    jc.fn = dag_c; jc.user_data = &dc; jc.wait_for = fb; jc.signal_fence = fc;

    ASSERT_TRUE(rmj_result_is_ok(rmj_job_submit(js, &ja)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_submit(js, &jb)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_submit(js, &jc)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_wait(js, fc)));

    ASSERT_TRUE(dc.value == 30U);
    ASSERT_TRUE(dc.order[0] == 1U && dc.order[1] == 2U && dc.order[2] == 3U);

    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_release(js, fa)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_release(js, fb)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_release(js, fc)));
    rmj_mutex_destroy(&dc.lock);

    rmj_job_stats st;
    rmj_job_get_stats(js, &st);
    ASSERT_TRUE(st.worker_count == 3U);
    ASSERT_TRUE(st.executed_count == 19U); /* 16 range batches + 3 DAG jobs */

    rmj_job_system_destroy(js);
    return 0;
}

typedef struct ev_ctx {
    rmj_event_bus* bus;
    rmj_u32 sum_p1;
    rmj_u32 sum_p2;
} ev_ctx;

static void slow_parent_fn(void* ud, rmj_u32 wi) {
    (void)wi;
    rmj_u32* flag = (rmj_u32*)ud;
    rmj_platform_sleep_ms(20U);
    (void)flag;
}

static void cancelled_child_fn(void* ud, rmj_u32 wi) {
    (void)wi;
    rmj_u32* ran = (rmj_u32*)ud;
    *ran = 1U;
}

static void on_ev_p1(rmj_u32 type, rmj_u32 phase, const void* payload, rmj_usize size, void* ud) {
    (void)type; (void)phase;
    ev_ctx* ctx = (ev_ctx*)ud;
    if (size == sizeof(rmj_u32)) {
        rmj_u32 v = 0U;
        memcpy(&v, payload, sizeof(v));
        ctx->sum_p1 += v;
        /* Re-entrantly publish and recursively dispatch phase 2 mid-loop */
        rmj_u32 v2 = v * 10U;
        (void)rmj_event_publish(ctx->bus, 2U, 2U, &v2, sizeof(v2));
        (void)rmj_event_dispatch_phase(ctx->bus, 2U);
    }
}

static void on_ev_p2(rmj_u32 type, rmj_u32 phase, const void* payload, rmj_usize size, void* ud) {
    (void)type; (void)phase;
    ev_ctx* ctx = (ev_ctx*)ud;
    if (size == sizeof(rmj_u32)) {
        rmj_u32 v = 0U;
        memcpy(&v, payload, sizeof(v));
        ctx->sum_p2 += v;
    }
}

static int test_waiting_job_cancel_and_reentrant_events(void) {
    /* Waiting DAG job cancelled immediately unblocks target fence before parent finishes */
    rmj_job_system* js = NULL;
    rmj_job_system_desc jd = RMJ_DESC_INIT(rmj_job_system_desc);
    jd.worker_count = 1U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_system_create(&jd, &js)));

    rmj_job_fence fp, fc;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &fp)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &fc)));

    rmj_u32 dummy = 0U, child_ran = 0U;
    rmj_job_desc jp = RMJ_DESC_INIT(rmj_job_desc);
    jp.fn = slow_parent_fn; jp.user_data = &dummy; jp.signal_fence = fp; jp.cancellable = false;
    rmj_job_desc jc = RMJ_DESC_INIT(rmj_job_desc);
    jc.fn = cancelled_child_fn; jc.user_data = &child_ran;
    jc.wait_for = fp; jc.signal_fence = fc; jc.cancellable = true;

    ASSERT_TRUE(rmj_result_is_ok(rmj_job_submit(js, &jp)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_submit(js, &jc)));
    /* Regression (H12): self-dependency must be rejected */
    rmj_job_desc jself = RMJ_DESC_INIT(rmj_job_desc);
    jself.fn = cancelled_child_fn; jself.user_data = &child_ran;
    jself.wait_for = fp; jself.signal_fence = fp;
    ASSERT_TRUE(rmj_job_submit(js, &jself) == RMJ_ERR_INVALID_ARG);
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_cancel(js, fc)));
    ASSERT_TRUE(rmj_job_fence_is_done(js, fc)); /* unblocked immediately without waiting on fp */
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_wait(js, fp)));
    ASSERT_TRUE(child_ran == 0U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_release(js, fc)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_release(js, fp)));
    rmj_job_system_destroy(js);
    return 0;
}

static int test_event_bus_phases(void) {
    rmj_event_bus* bus = NULL;
    rmj_event_bus_desc bd = RMJ_DESC_INIT(rmj_event_bus_desc);
    ASSERT_TRUE(rmj_result_is_ok(rmj_event_bus_create(&bd, &bus)));

    ev_ctx ctx = { .bus = bus, .sum_p1 = 0U, .sum_p2 = 0U };
    rmj_event_sub_h s1, s2;
    ASSERT_TRUE(rmj_result_is_ok(rmj_event_subscribe(bus, 1U, 1U, on_ev_p1, &ctx, &s1)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_event_subscribe(bus, 2U, 2U, on_ev_p2, &ctx, &s2)));

    rmj_u32 a = 3U, b = 4U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_event_publish(bus, 1U, 1U, &a, sizeof(a))));
    ASSERT_TRUE(rmj_result_is_ok(rmj_event_publish(bus, 1U, 1U, &b, sizeof(b))));

    ASSERT_TRUE(rmj_event_dispatch_phase(bus, 1U) == 2U);
    ASSERT_TRUE(ctx.sum_p1 == 7U && ctx.sum_p2 == 70U); /* dispatched recursively inside p1 */

    ASSERT_TRUE(rmj_result_is_ok(rmj_event_unsubscribe(bus, s1)));
    ASSERT_TRUE(rmj_event_unsubscribe(bus, s1) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(rmj_result_is_ok(rmj_event_publish(bus, 1U, 1U, &a, sizeof(a))));
    ASSERT_TRUE(rmj_event_dispatch_phase(bus, 1U) == 1U);
    ASSERT_TRUE(ctx.sum_p1 == 7U); /* unsubscribed listener not invoked */

    rmj_event_bus_destroy(bus);
    return 0;
}

typedef struct unsub_ctx {
    rmj_event_bus* bus;
    rmj_event_sub_h peer;
    rmj_u32 a_calls;
    rmj_u32 b_calls;
    bool republished;
} unsub_ctx;

static void on_unsub_a(rmj_u32 type, rmj_u32 phase, const void* payload, rmj_usize size, void* ud) {
    (void)type; (void)payload; (void)size;
    unsub_ctx* c = (unsub_ctx*)ud;
    c->a_calls++;
    if (rmj_handle_is_valid(c->peer.handle)) {
        (void)rmj_event_unsubscribe(c->bus, c->peer);
        c->peer = RMJ_EVENT_SUB_INVALID;
    }
    if (!c->republished) {
        c->republished = true;
        rmj_u32 v = 99U;
        (void)rmj_event_publish(c->bus, 7U, phase, &v, sizeof(v));
    }
}

static void on_unsub_b(rmj_u32 type, rmj_u32 phase, const void* payload, rmj_usize size, void* ud) {
    (void)type; (void)phase; (void)payload; (void)size;
    ((unsub_ctx*)ud)->b_calls++;
}

static int test_multihop_cycles_and_event_reentrancy(void) {
    rmj_job_system* js = NULL;
    rmj_job_system_desc jd = RMJ_DESC_INIT(rmj_job_system_desc);
    jd.worker_count = 1U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_system_create(&jd, &js)));

    rmj_job_fence f0, fa, fb, fc;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &f0)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &fa)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &fb)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &fc)));

    rmj_u32 dummy = 0U, ran = 0U;
    rmj_job_desc j0 = RMJ_DESC_INIT(rmj_job_desc);
    j0.fn = slow_parent_fn; j0.user_data = &dummy; j0.signal_fence = f0; j0.cancellable = false;
    rmj_job_desc ja = RMJ_DESC_INIT(rmj_job_desc);
    ja.fn = cancelled_child_fn; ja.user_data = &ran; ja.wait_for = f0; ja.signal_fence = fa; ja.cancellable = true;
    rmj_job_desc jb = RMJ_DESC_INIT(rmj_job_desc);
    jb.fn = cancelled_child_fn; jb.user_data = &ran; jb.wait_for = fa; jb.signal_fence = fb; jb.cancellable = true;
    rmj_job_desc jc = RMJ_DESC_INIT(rmj_job_desc);
    jc.fn = cancelled_child_fn; jc.user_data = &ran; jc.wait_for = fb; jc.signal_fence = fc; jc.cancellable = true;

    ASSERT_TRUE(rmj_result_is_ok(rmj_job_submit(js, &j0)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_submit(js, &ja)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_submit(js, &jb)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_submit(js, &jc)));

    /* 2-hop cycle (fb -> fa) and 3-hop cycle (fc -> fa) must be rejected */
    rmj_job_desc cyc2 = RMJ_DESC_INIT(rmj_job_desc);
    cyc2.fn = cancelled_child_fn; cyc2.user_data = &ran; cyc2.wait_for = fb; cyc2.signal_fence = fa;
    ASSERT_TRUE(rmj_job_submit(js, &cyc2) == RMJ_ERR_INVALID_ARG);
    rmj_job_desc cyc3 = RMJ_DESC_INIT(rmj_job_desc);
    cyc3.fn = cancelled_child_fn; cyc3.user_data = &ran; cyc3.wait_for = fc; cyc3.signal_fence = fa;
    ASSERT_TRUE(rmj_job_submit(js, &cyc3) == RMJ_ERR_INVALID_ARG);
    ASSERT_TRUE(rmj_job_dispatch_range(js, 8U, 4U, fill_range_fn, NULL, fc, fa, true) == RMJ_ERR_INVALID_ARG);

    ASSERT_TRUE(rmj_result_is_ok(rmj_job_wait(js, fc)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_release(js, fc)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_release(js, fb)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_release(js, fa)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_release(js, f0)));
    rmj_job_system_destroy(js);

    /* Peer unsubscribe mid-dispatch suppresses B immediately, and same-phase publish defers */
    rmj_event_bus* bus = NULL;
    rmj_event_bus_desc bd = RMJ_DESC_INIT(rmj_event_bus_desc);
    ASSERT_TRUE(rmj_result_is_ok(rmj_event_bus_create(&bd, &bus)));
    unsub_ctx uctx;
    memset(&uctx, 0, sizeof(uctx));
    uctx.bus = bus;
    rmj_event_sub_h sa, sb;
    ASSERT_TRUE(rmj_result_is_ok(rmj_event_subscribe(bus, 7U, 3U, on_unsub_a, &uctx, &sa)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_event_subscribe(bus, 7U, 3U, on_unsub_b, &uctx, &sb)));
    uctx.peer = sb;

    rmj_u32 payload = 1U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_event_publish(bus, 7U, 3U, &payload, sizeof(payload))));
    ASSERT_TRUE(rmj_event_dispatch_phase(bus, 3U) == 1U); /* republished event stays queued */
    ASSERT_TRUE(uctx.a_calls == 1U && uctx.b_calls == 0U);
    ASSERT_TRUE(rmj_event_dispatch_phase(bus, 3U) == 1U); /* deferred event arrives on next batch */
    ASSERT_TRUE(uctx.a_calls == 2U && uctx.b_calls == 0U);
    rmj_event_bus_destroy(bus);
    return 0;
}

typedef struct mt_submit_ctx {
    rmj_job_system* js;
    rmj_u32 tid;
    rmj_u32 errs;
} mt_submit_ctx;

static void mt_noop_fn(void* ud, rmj_u32 wi) {
    (void)ud; (void)wi;
}

static void mt_worker_submitter(void* ud) {
    mt_submit_ctx* ctx = (mt_submit_ctx*)ud;
    for (rmj_u32 iter = 0U; iter < 150U; ++iter) {
        rmj_job_fence f = RMJ_JOB_FENCE_INVALID;
        if (!rmj_result_is_ok(rmj_job_fence_create(ctx->js, &f))) { ctx->errs++; return; }
        rmj_job_desc jd = RMJ_DESC_INIT(rmj_job_desc);
        jd.fn = mt_noop_fn;
        jd.signal_fence = f;
        jd.cancellable = ((iter & 3U) == 0U);
        if (!rmj_result_is_ok(rmj_job_submit(ctx->js, &jd))) { ctx->errs++; (void)rmj_job_fence_release(ctx->js, f); return; }
        if ((iter & 3U) == 0U) {
            (void)rmj_job_cancel(ctx->js, f);
        }
        if (!rmj_result_is_ok(rmj_job_wait(ctx->js, f))) { ctx->errs++; return; }
        if (!rmj_result_is_ok(rmj_job_fence_release(ctx->js, f))) { ctx->errs++; return; }
    }
}

static void noop_range_fn(rmj_u32 start, rmj_u32 end, void* user_data, rmj_u32 worker_index) {
    (void)start;
    (void)end;
    (void)user_data;
    (void)worker_index;
}

typedef struct dag_gate_ctx {
    rmj_mutex lock;
    rmj_cond  cv;
    bool      open;
} dag_gate_ctx;

static void gated_parent_fn(void* ud, rmj_u32 wi) {
    (void)wi;
    dag_gate_ctx* g = (dag_gate_ctx*)ud;
    rmj_mutex_lock(&g->lock);
    while (!g->open) {
        rmj_cond_wait(&g->cv, &g->lock);
    }
    rmj_mutex_unlock(&g->lock);
}

static int test_eng007_stress_and_deep_dag(void) {
    /* 1. Deep 1,200-fence DAG chain (>1024 inline visited & >256 inline stack -> heap DFS) */
    {
        enum { CHAIN = 1200 };
        const rmj_allocator* a = rmj_memory_default_allocator();
        rmj_job_system* js = NULL;
        rmj_job_system_desc jd = RMJ_DESC_INIT(rmj_job_system_desc);
        jd.worker_count = 2U;
        jd.max_jobs = 1400U;
        jd.max_fences = 1280U;
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_system_create(&jd, &js)));

        dag_gate_ctx gate;
        gate.open = false;
        ASSERT_TRUE(rmj_result_is_ok(rmj_mutex_init(&gate.lock)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_cond_init(&gate.cv)));

        rmj_job_fence* fences = (rmj_job_fence*)rmj_alloc_aligned(
            a, sizeof(rmj_job_fence) * CHAIN, _Alignof(rmj_job_fence), RMJ_ALLOC_SCRATCH, RMJ_MEM_TEST);
        ASSERT_TRUE(fences != NULL);
        for (rmj_u32 i = 0U; i < CHAIN; ++i) {
            ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &fences[i])));
        }

        rmj_job_desc j0 = RMJ_DESC_INIT(rmj_job_desc);
        j0.fn = gated_parent_fn; j0.user_data = &gate; j0.signal_fence = fences[0]; j0.cancellable = false;
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_submit(js, &j0)));

        for (rmj_u32 i = 1U; i < CHAIN; ++i) {
            rmj_job_desc jk = RMJ_DESC_INIT(rmj_job_desc);
            jk.fn = mt_noop_fn;
            jk.wait_for = fences[i - 1U];
            jk.signal_fence = fences[i];
            jk.cancellable = true;
            ASSERT_TRUE(rmj_result_is_ok(rmj_job_submit(js, &jk)));
        }

        /* Releasing fences still referenced as signal OR wait_for must fail safely */
        ASSERT_TRUE(rmj_job_fence_release(js, fences[0]) == RMJ_ERR_INVALID_STATE);
        ASSERT_TRUE(rmj_job_fence_release(js, fences[CHAIN / 2U]) == RMJ_ERR_INVALID_STATE);
        ASSERT_TRUE(rmj_job_fence_release(js, fences[CHAIN - 1U]) == RMJ_ERR_INVALID_STATE);

        /* 1,199-hop cycle back to fences[0] must be rejected via heap-grown iterative DFS */
        rmj_job_desc cyc = RMJ_DESC_INIT(rmj_job_desc);
        cyc.fn = mt_noop_fn; cyc.wait_for = fences[CHAIN - 1U]; cyc.signal_fence = fences[0];
        ASSERT_TRUE(rmj_job_submit(js, &cyc) == RMJ_ERR_INVALID_ARG);

        /* Open gate and drain the entire chain cleanly */
        rmj_mutex_lock(&gate.lock);
        gate.open = true;
        rmj_cond_broadcast(&gate.cv);
        rmj_mutex_unlock(&gate.lock);

        ASSERT_TRUE(rmj_result_is_ok(rmj_job_wait(js, fences[CHAIN - 1U])));
        for (rmj_u32 i = 0U; i < CHAIN; ++i) {
            ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_release(js, fences[i])));
        }
        rmj_free_aligned(a, fences, sizeof(rmj_job_fence) * CHAIN, RMJ_ALLOC_SCRATCH, RMJ_MEM_TEST);
        rmj_job_system_destroy(js);
        rmj_cond_destroy(&gate.cv);
        rmj_mutex_destroy(&gate.lock);
    }

    /* 2. Multi-thread concurrent submit / cancel / wait / fence-release ABA stress */
    {
        rmj_job_system* js = NULL;
        rmj_job_system_desc jd = RMJ_DESC_INIT(rmj_job_system_desc);
        jd.worker_count = 4U;
        jd.max_jobs = 512U;
        jd.max_fences = 128U;
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_system_create(&jd, &js)));

        enum { MT = 4 };
        rmj_thread ths[MT];
        mt_submit_ctx ctxs[MT];
        for (rmj_u32 t = 0U; t < MT; ++t) {
            ctxs[t].js = js; ctxs[t].tid = t; ctxs[t].errs = 0U;
            ASSERT_TRUE(rmj_result_is_ok(rmj_thread_create(&ths[t], mt_worker_submitter, &ctxs[t])));
        }
        for (rmj_u32 t = 0U; t < MT; ++t) {
            ASSERT_TRUE(rmj_result_is_ok(rmj_thread_join(&ths[t])));
            ASSERT_TRUE(ctxs[t].errs == 0U);
        }

        /* Large dispatch_range fan-out with wait_for (exercises single upfront cycle check) */
        rmj_job_fence f0, f1;
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &f0)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &f1)));
        rmj_u32 dummy = 0U;
        rmj_job_desc jp = RMJ_DESC_INIT(rmj_job_desc);
        jp.fn = slow_parent_fn; jp.user_data = &dummy; jp.signal_fence = f0;
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_submit(js, &jp)));
        enum { N = 256 };
        rmj_u32 out[N];
        memset(out, 0, sizeof(out));
        range_ctx rctx = { .out = out };
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_dispatch_range(js, N, 1U, fill_range_fn, &rctx, f0, f1, true)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_wait(js, f1)));
        for (rmj_u32 i = 0U; i < N; ++i) ASSERT_TRUE(out[i] == i * 3U + 1U);
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_release(js, f1)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_release(js, f0)));
        rmj_job_system_destroy(js);
    }

    /* 3. Shutdown drains queued cancellable & waiting DAG jobs with zero leaks */
    {
        rmj_job_system* js = NULL;
        rmj_job_system_desc jd = RMJ_DESC_INIT(rmj_job_system_desc);
        jd.worker_count = 2U;
        jd.max_jobs = 128U;
        jd.max_fences = 32U;
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_system_create(&jd, &js)));
        rmj_job_fence fa, fb;
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &fa)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &fb)));
        rmj_u32 dummy = 0U;
        rmj_job_desc jp = RMJ_DESC_INIT(rmj_job_desc);
        jp.fn = slow_parent_fn; jp.user_data = &dummy; jp.signal_fence = fa; jp.cancellable = true;
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_submit(js, &jp)));
        /* Destroy immediately while range jobs sit parked on fa.waiters_head */
        ASSERT_TRUE(rmj_job_dispatch_range(js, 256U, 1U, noop_range_fn, NULL, fa, fb, true) == RMJ_ERR_CAPACITY);
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_dispatch_range(js, 32U, 2U, noop_range_fn, NULL, fa, fb, true)));
        rmj_job_system_destroy(js);
    }

    /* 4. Lock-free CPU profiler timeline & Chrome Trace JSON export */
    {
        rmj_job_system* js = NULL;
        rmj_job_system_desc jd = RMJ_DESC_INIT(rmj_job_system_desc);
        jd.worker_count = 2U;
        jd.max_jobs = 64U;
        jd.max_fences = 16U;
        jd.enable_profiler = true;
        jd.profiler_cap_per_worker = 64U;
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_system_create(&jd, &js)));
        rmj_job_fence f;
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &f)));
        rmj_job_desc jb = RMJ_DESC_INIT(rmj_job_desc);
        jb.fn = mt_noop_fn; jb.signal_fence = f; jb.debug_name = "prof_test_job";
        rmj_job_desc jb_esc = RMJ_DESC_INIT(rmj_job_desc);
        jb_esc.fn = mt_noop_fn; jb_esc.signal_fence = f; jb_esc.debug_name = "esc\"q\\s\n";
        rmj_job_profiler_frame_mark(js);
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_submit(js, &jb)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_submit(js, &jb_esc)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_dispatch_range(js, 16U, 4U, noop_range_fn, NULL,
                                                            RMJ_JOB_FENCE_INVALID, f, false)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_wait(js, f)));

        rmj_job_profile_event evs[128];
        rmj_u32 ev_cnt = 0U;
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_profiler_read(js, evs, 128U, &ev_cnt)));
        ASSERT_TRUE(ev_cnt >= 6U);
        bool saw_named = false;
        for (rmj_u32 i = 0U; i < ev_cnt; ++i) {
            if (evs[i].name && strcmp(evs[i].name, "prof_test_job") == 0 &&
                evs[i].frame_index == 1ULL && evs[i].end_ns >= evs[i].start_ns) {
                saw_named = true;
            }
        }
        ASSERT_TRUE(saw_named);
        const char* trace_path = "rmj_job_prof_test.json";
        rmj_result er = rmj_job_profiler_export_chrome_trace(js, trace_path);
        bool found_escaped = false;
        if (rmj_result_is_ok(er)) {
            FILE* fp = fopen(trace_path, "rb");
            if (fp) {
                char jbuf[4096];
                size_t got = fread(jbuf, 1U, sizeof(jbuf) - 1U, fp);
                fclose(fp);
                jbuf[got] = '\0';
                found_escaped = (strstr(jbuf, "\"esc\\\"q\\\\s\\n\"") != NULL);
            }
        }
        (void)remove(trace_path);
        ASSERT_TRUE(rmj_result_is_ok(er));
        ASSERT_TRUE(found_escaped);
        ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_release(js, f)));
        rmj_job_system_destroy(js);
    }
    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_log_init()));
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));

    ASSERT_TRUE(test_job_system_dag_and_range() == 0);
    printf("[PASS] job system worker pool, parallel-for & DAG dependencies\n");

    ASSERT_TRUE(test_waiting_job_cancel_and_reentrant_events() == 0);
    printf("[PASS] waiting DAG job immediate cancellation\n");

    ASSERT_TRUE(test_event_bus_phases() == 0);
    printf("[PASS] phase-delivered event bus, recursive dispatch & stale handles\n");

    ASSERT_TRUE(test_multihop_cycles_and_event_reentrancy() == 0);
    printf("[PASS] multi-hop job DAG cycle rejection, peer unsubscribe suppression & deferred publish\n");

    ASSERT_TRUE(test_eng007_stress_and_deep_dag() == 0);
    printf("[PASS] ENG-007 deep 1200-fence DAG, fence-lifetime guards, MT ABA stress & shutdown drain\n");

    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    ASSERT_TRUE(leaks == 0U);
    printf("All jobs & events tests passed!\n");
    return 0;
}
