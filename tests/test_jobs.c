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

static void on_ev_p1(rmj_u32 type, rmj_u32 phase, const void* payload, rmj_usize size, void* ud) {
    (void)type; (void)phase;
    ev_ctx* ctx = (ev_ctx*)ud;
    if (size == sizeof(rmj_u32)) {
        rmj_u32 v = 0U;
        memcpy(&v, payload, sizeof(v));
        ctx->sum_p1 += v;
        /* Re-entrantly publish follow-up event for phase 2 */
        rmj_u32 v2 = v * 10U;
        (void)rmj_event_publish(ctx->bus, 2U, 2U, &v2, sizeof(v2));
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
    ASSERT_TRUE(ctx.sum_p1 == 7U && ctx.sum_p2 == 0U);
    ASSERT_TRUE(rmj_event_dispatch_phase(bus, 2U) == 2U);
    ASSERT_TRUE(ctx.sum_p2 == 70U);

    ASSERT_TRUE(rmj_result_is_ok(rmj_event_unsubscribe(bus, s1)));
    ASSERT_TRUE(rmj_event_unsubscribe(bus, s1) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(rmj_result_is_ok(rmj_event_publish(bus, 1U, 1U, &a, sizeof(a))));
    ASSERT_TRUE(rmj_event_dispatch_phase(bus, 1U) == 1U);
    ASSERT_TRUE(ctx.sum_p1 == 7U); /* unsubscribed listener not invoked */

    rmj_event_bus_destroy(bus);
    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_log_init()));
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));

    ASSERT_TRUE(test_job_system_dag_and_range() == 0);
    printf("[PASS] job system worker pool, parallel-for & DAG dependencies\n");

    ASSERT_TRUE(test_event_bus_phases() == 0);
    printf("[PASS] phase-delivered event bus, re-entrancy & stale handles\n");

    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    ASSERT_TRUE(leaks == 0U);
    printf("All jobs & events tests passed!\n");
    return 0;
}
