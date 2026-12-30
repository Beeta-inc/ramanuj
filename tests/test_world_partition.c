#include "ramanuj/core/log.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/world/world_partition.h"

#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

typedef struct fake_payload {
    rmj_sector_coord coord;
    rmj_sector_domain domain;
    rmj_u32 magic;
} fake_payload;

typedef struct mock_loader_state {
    const rmj_allocator* alloc;
    _Atomic rmj_u32 load_calls[RMJ_SECTOR_DOMAIN_COUNT];
    _Atomic rmj_u32 unload_calls[RMJ_SECTOR_DOMAIN_COUNT];
    _Atomic rmj_u32 live_payloads;
    _Atomic rmj_u32 order_seq;
    _Atomic rmj_u32 first_order[RMJ_SECTOR_DOMAIN_COUNT];
    _Atomic bool    fail_gpu;
    _Atomic bool    delay_physics;
    _Atomic bool    saw_gpu_payload_during_delay;
    rmj_sector_coord fail_coord;
    bool            fail_specific_cpu;
    rmj_u64         cpu_bytes_per_sector;
    rmj_u64         gpu_bytes_per_sector;
    rmj_mutex       log_lock;
    rmj_sector_coord unload_order[64];
    rmj_sector_domain unload_dom_order[64];
    rmj_u32         unload_log_count;
} mock_loader_state;

static rmj_result mock_load_fn(rmj_sector_load_request* req, void* ud) {
    mock_loader_state* st = (mock_loader_state*)ud;
    atomic_fetch_add(&st->load_calls[req->domain], 1U);
    rmj_u32 seq = atomic_fetch_add(&st->order_seq, 1U) + 1U;
    rmj_u32 expected = 0U;
    (void)atomic_compare_exchange_strong(&st->first_order[req->domain], &expected, seq);

    /* Dependents must always observe valid CPU payload */
    if (req->domain != RMJ_SECTOR_DOMAIN_CPU) {
        const fake_payload* cp = (const fake_payload*)req->cpu_payload;
        if (!cp || cp->magic != 0xC0FFEE11U ||
            cp->coord.x != req->coord.x || cp->coord.z != req->coord.z) {
            return RMJ_ERR_INTERNAL;
        }
    }

    if (req->domain == RMJ_SECTOR_DOMAIN_CPU && st->fail_specific_cpu &&
        req->coord.x == st->fail_coord.x && req->coord.z == st->fail_coord.z) {
        return RMJ_ERR_IO;
    }

    if (req->domain == RMJ_SECTOR_DOMAIN_GPU && atomic_load(&st->fail_gpu)) {
        return RMJ_ERR_OUT_OF_MEMORY;
    }

    if (req->domain == RMJ_SECTOR_DOMAIN_PHYSICS && atomic_load(&st->delay_physics)) {
        /* Poll cooperative cancel_flag while GPU finishes independently */
        for (int iter = 0; iter < 150; ++iter) {
            if (req->cancel_flag && atomic_load_explicit(req->cancel_flag, memory_order_acquire)) {
                return RMJ_ERR_INVALID_STATE;
            }
            if (atomic_load(&st->load_calls[RMJ_SECTOR_DOMAIN_GPU]) > 0U) {
                atomic_store(&st->saw_gpu_payload_during_delay, true);
            }
            rmj_platform_sleep_ms(1U);
        }
    }

    fake_payload* p = (fake_payload*)rmj_alloc_aligned(
        st->alloc, sizeof(fake_payload), _Alignof(fake_payload),
        RMJ_ALLOC_STREAMING, RMJ_MEM_TEST);
    if (!p) return RMJ_ERR_OUT_OF_MEMORY;
    p->coord = req->coord;
    p->domain = req->domain;
    p->magic = 0xC0FFEE11U;
    atomic_fetch_add(&st->live_payloads, 1U);

    req->out_domain_data = p;
    req->out_cpu_bytes = (req->domain == RMJ_SECTOR_DOMAIN_CPU) ? st->cpu_bytes_per_sector : 0ULL;
    req->out_gpu_bytes = (req->domain == RMJ_SECTOR_DOMAIN_GPU) ? st->gpu_bytes_per_sector : 0ULL;
    return RMJ_OK;
}

static void mock_unload_fn(rmj_sector_coord coord, rmj_sector_id id,
                           rmj_sector_domain domain, void* domain_data, void* ud) {
    (void)id;
    mock_loader_state* st = (mock_loader_state*)ud;
    fake_payload* p = (fake_payload*)domain_data;
    if (p) {
        rmj_free_aligned(st->alloc, p, sizeof(fake_payload), RMJ_ALLOC_STREAMING, RMJ_MEM_TEST);
        atomic_fetch_sub(&st->live_payloads, 1U);
    }
    atomic_fetch_add(&st->unload_calls[domain], 1U);
    rmj_mutex_lock(&st->log_lock);
    if (st->unload_log_count < 64U) {
        st->unload_order[st->unload_log_count] = coord;
        st->unload_dom_order[st->unload_log_count] = domain;
        st->unload_log_count++;
    }
    rmj_mutex_unlock(&st->log_lock);
}

static void init_mock(mock_loader_state* st, const rmj_allocator* alloc) {
    memset(st, 0, sizeof(*st));
    st->alloc = alloc;
    st->cpu_bytes_per_sector = 1000ULL;
    st->gpu_bytes_per_sector = 2000ULL;
    (void)rmj_mutex_init(&st->log_lock);
}

static void destroy_mock(mock_loader_state* st) {
    rmj_mutex_destroy(&st->log_lock);
}

static int test_coords_and_ids(void) {
    rmj_sector_coord tests[] = {
        { 0, 0 }, { -1, -1 }, { 12345, -67890 }, { INT32_MIN, INT32_MAX }, { INT32_MAX, INT32_MIN }
    };
    for (rmj_usize i = 0U; i < sizeof(tests) / sizeof(tests[0]); ++i) {
        rmj_sector_id id = rmj_world_sector_id_from_coord(tests[i]);
        rmj_sector_coord back = rmj_world_coord_from_sector_id(id);
        ASSERT_TRUE(back.x == tests[i].x && back.z == tests[i].z);
    }

    rmj_sector_coord c;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_coord_from_pos(256.0, -0.01, 255.99, &c)));
    ASSERT_TRUE(c.x == -1 && c.z == 0);
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_coord_from_pos(256.0, 256.0, -256.01, &c)));
    ASSERT_TRUE(c.x == 1 && c.z == -2);
    ASSERT_TRUE(rmj_world_coord_from_pos(0.0, 0.0, 0.0, &c) == RMJ_ERR_INVALID_ARG);
    ASSERT_TRUE(rmj_world_coord_from_pos(256.0, 1e30, 0.0, &c) == RMJ_ERR_INVALID_ARG);
    return 0;
}

static int test_hysteresis_pins_and_headless(const rmj_allocator* alloc) {
    mock_loader_state st;
    init_mock(&st, alloc);

    rmj_world_partition_desc d = RMJ_DESC_INIT(rmj_world_partition_desc);
    d.alloc = alloc;
    d.cell_size = 100.0;
    d.max_sectors = 16U;
    d.enabled_domains = RMJ_SECTOR_MASK_HEADLESS; /* GPU must NEVER load */
    for (int i = 0; i < RMJ_SECTOR_DOMAIN_COUNT; ++i) {
        d.load_radius[i] = 150.0;
        d.unload_radius[i] = 300.0;
    }
    d.loader.load_fn = mock_load_fn;
    d.loader.unload_fn = mock_unload_fn;
    d.loader.user_data = &st;

    /* Invalid unload <= load rejected */
    d.unload_radius[0] = 150.0;
    rmj_world_partition* wp = NULL;
    ASSERT_TRUE(rmj_world_partition_create(&d, &wp) == RMJ_ERR_INVALID_ARG);
    d.unload_radius[0] = 300.0;

    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_create(&d, &wp)));
    rmj_sector_h h0, h_dup;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_register_sector(wp, (rmj_sector_coord){ 0, 0 }, &h0)));
    ASSERT_TRUE(rmj_world_register_sector(wp, (rmj_sector_coord){ 0, 0 }, &h_dup) == RMJ_ERR_INVALID_STATE);

    rmj_streaming_anchor a = { 50.0, 50.0, 0.0, 0.0 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_set_anchors(wp, &a, 1U)));
    /* Tick 1 loads CPU; Tick 2 loads PHYSICS + AI concurrently (sync mode completes in-tick) */
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.016)));
    ASSERT_TRUE(rmj_world_sector_is_ready(wp, h0, RMJ_SECTOR_MASK_CPU));
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.016)));
    ASSERT_TRUE(rmj_world_sector_is_ready(wp, h0, RMJ_SECTOR_MASK_HEADLESS));
    ASSERT_TRUE(!rmj_world_sector_is_ready(wp, h0, RMJ_SECTOR_MASK_GPU));
    ASSERT_TRUE(atomic_load(&st.load_calls[RMJ_SECTOR_DOMAIN_GPU]) == 0U);

    /* Move into hysteresis band (dist = 200m: > load 150, <= unload 300) -> stays resident */
    a.x = 300.0;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_set_anchors(wp, &a, 1U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.016)));
    ASSERT_TRUE(rmj_world_sector_is_ready(wp, h0, RMJ_SECTOR_MASK_HEADLESS));
    ASSERT_TRUE(atomic_load(&st.unload_calls[RMJ_SECTOR_DOMAIN_CPU]) == 0U);

    /* Pin sector and move far past unload_radius (dist = 900m) -> eviction blocked */
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_sector_pin(wp, h0, RMJ_SECTOR_MASK_PHYSICS)));
    a.x = 1000.0;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_set_anchors(wp, &a, 1U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.016)));
    ASSERT_TRUE(rmj_world_sector_is_ready(wp, h0, RMJ_SECTOR_MASK_CPU | RMJ_SECTOR_MASK_PHYSICS));
    ASSERT_TRUE(!rmj_world_sector_is_ready(wp, h0, RMJ_SECTOR_MASK_AI)); /* unpinned AI unloads independently! */
    ASSERT_TRUE(rmj_world_unregister_sector(wp, h0) == RMJ_ERR_INVALID_STATE);

    rmj_world_partition_stats stats;
    rmj_world_get_stats(wp, &stats);
    ASSERT_TRUE(stats.evictions_blocked_by_pin > 0U && stats.pinned_sectors == 1U);

    /* Unpin -> PHYSICS unloads BEFORE CPU */
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_sector_unpin(wp, h0, RMJ_SECTOR_MASK_PHYSICS)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.016)));
    ASSERT_TRUE(!rmj_world_sector_is_ready(wp, h0, RMJ_SECTOR_MASK_PHYSICS));
    ASSERT_TRUE(!rmj_world_sector_is_ready(wp, h0, RMJ_SECTOR_MASK_CPU));
    ASSERT_TRUE(st.unload_log_count == 3U);
    ASSERT_TRUE(st.unload_dom_order[0] == RMJ_SECTOR_DOMAIN_AI);
    ASSERT_TRUE(st.unload_dom_order[1] == RMJ_SECTOR_DOMAIN_PHYSICS);
    ASSERT_TRUE(st.unload_dom_order[2] == RMJ_SECTOR_DOMAIN_CPU);

    ASSERT_TRUE(rmj_result_is_ok(rmj_world_unregister_sector(wp, h0)));
    ASSERT_TRUE(rmj_world_unregister_sector(wp, h0) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(atomic_load(&st.live_payloads) == 0U);

    /* Hash tombstone churn > 2x hash_cap */
    for (rmj_i32 i = 0; i < 200; ++i) {
        rmj_sector_h th;
        ASSERT_TRUE(rmj_result_is_ok(rmj_world_register_sector(wp, (rmj_sector_coord){ i, -i }, &th)));
        ASSERT_TRUE(rmj_world_find_sector(wp, (rmj_sector_coord){ i, -i }, NULL));
        ASSERT_TRUE(rmj_result_is_ok(rmj_world_unregister_sector(wp, th)));
        ASSERT_TRUE(!rmj_world_find_sector(wp, (rmj_sector_coord){ i, -i }, NULL));
    }

    rmj_world_partition_destroy(wp);
    destroy_mock(&st);
    return 0;
}

static int test_async_independent_domains_cancel_and_destroy(const rmj_allocator* alloc) {
    rmj_job_system* js = NULL;
    rmj_job_system_desc jd = RMJ_DESC_INIT(rmj_job_system_desc);
    jd.alloc = alloc;
    jd.worker_count = 3U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_system_create(&jd, &js)));

    mock_loader_state st;
    init_mock(&st, alloc);
    atomic_store(&st.delay_physics, true);
    atomic_store(&st.fail_gpu, true);

    rmj_world_partition_desc d = RMJ_DESC_INIT(rmj_world_partition_desc);
    d.alloc = alloc;
    d.jobs = js;
    d.cell_size = 100.0;
    d.max_sectors = 16U;
    d.enabled_domains = RMJ_SECTOR_MASK_ALL;
    for (int i = 0; i < RMJ_SECTOR_DOMAIN_COUNT; ++i) {
        d.load_radius[i] = 200.0;
        d.unload_radius[i] = 350.0;
    }
    d.retry_cooldown_sec = 2.0;
    d.loader.load_fn = mock_load_fn;
    d.loader.unload_fn = mock_unload_fn;
    d.loader.user_data = &st;

    rmj_world_partition* wp = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_create(&d, &wp)));
    rmj_sector_h h0;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_register_sector(wp, (rmj_sector_coord){ 0, 0 }, &h0)));
    rmj_streaming_anchor a = { 50.0, 50.0, 0.0, 0.0 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_set_anchors(wp, &a, 1U)));

    /* Wait for CPU to finish asynchronously */
    for (int i = 0; i < 200 && !rmj_world_sector_is_ready(wp, h0, RMJ_SECTOR_MASK_CPU); ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.01)));
        rmj_platform_sleep_ms(1U);
    }
    ASSERT_TRUE(rmj_world_sector_is_ready(wp, h0, RMJ_SECTOR_MASK_CPU));

    /* Kick PHYSICS (slow), AI (fast), GPU (fails) concurrently */
    bool ai_ready_while_phys_loading = false;
    bool gpu_failed_while_ai_ready = false;
    for (int i = 0; i < 400; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.005)));
        rmj_sector_info info;
        ASSERT_TRUE(rmj_result_is_ok(rmj_world_sector_get_info(wp, h0, &info)));
        if (info.state[RMJ_SECTOR_DOMAIN_AI] == RMJ_SECTOR_STATE_READY &&
            info.state[RMJ_SECTOR_DOMAIN_PHYSICS] == RMJ_SECTOR_STATE_LOADING) {
            ai_ready_while_phys_loading = true;
        }
        if (info.state[RMJ_SECTOR_DOMAIN_AI] == RMJ_SECTOR_STATE_READY &&
            info.state[RMJ_SECTOR_DOMAIN_GPU] == RMJ_SECTOR_STATE_FAILED) {
            gpu_failed_while_ai_ready = true;
        }
        if (info.state[RMJ_SECTOR_DOMAIN_PHYSICS] == RMJ_SECTOR_STATE_READY &&
            info.state[RMJ_SECTOR_DOMAIN_AI] == RMJ_SECTOR_STATE_READY &&
            info.state[RMJ_SECTOR_DOMAIN_GPU] == RMJ_SECTOR_STATE_FAILED) {
            break;
        }
        rmj_platform_sleep_ms(1U);
    }
    ASSERT_TRUE(ai_ready_while_phys_loading);
    ASSERT_TRUE(gpu_failed_while_ai_ready);
    ASSERT_TRUE(atomic_load(&st.saw_gpu_payload_during_delay));

    /* Recover GPU via explicit retry_failed */
    atomic_store(&st.fail_gpu, false);
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_sector_retry_failed(wp, h0, RMJ_SECTOR_MASK_GPU)));
    for (int i = 0; i < 200 && !rmj_world_sector_is_ready(wp, h0, RMJ_SECTOR_MASK_ALL); ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.01)));
        rmj_platform_sleep_ms(1U);
    }
    ASSERT_TRUE(rmj_world_sector_is_ready(wp, h0, RMJ_SECTOR_MASK_ALL));

    /* Teleport away and start a fresh slow PHYSICS load on (1,0), then destroy mid-flight */
    rmj_sector_h h1;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_register_sector(wp, (rmj_sector_coord){ 1, 0 }, &h1)));
    a.x = 150.0;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_set_anchors(wp, &a, 1U)));
    for (int i = 0; i < 200 && !rmj_world_sector_is_ready(wp, h1, RMJ_SECTOR_MASK_CPU); ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.01)));
        rmj_platform_sleep_ms(1U);
    }
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.01))); /* launches PHYSICS/AI/GPU */
    rmj_world_partition_destroy(wp); /* must cooperatively cancel, wait, unload all, leak 0 */
    ASSERT_TRUE(atomic_load(&st.live_payloads) == 0U);

    rmj_job_system_destroy(js);
    destroy_mock(&st);
    return 0;
}

static int test_lookahead_priority_and_budgets(const rmj_allocator* alloc) {
    mock_loader_state st;
    init_mock(&st, alloc);
    st.cpu_bytes_per_sector = 1000ULL;
    st.gpu_bytes_per_sector = 2000ULL;

    rmj_world_partition_desc d = RMJ_DESC_INIT(rmj_world_partition_desc);
    d.alloc = alloc;
    d.cell_size = 100.0;
    d.max_sectors = 16U;
    d.enabled_domains = RMJ_SECTOR_MASK_CPU | RMJ_SECTOR_MASK_GPU;
    d.load_radius[RMJ_SECTOR_DOMAIN_CPU] = 160.0;
    d.unload_radius[RMJ_SECTOR_DOMAIN_CPU] = 300.0;
    d.load_radius[RMJ_SECTOR_DOMAIN_GPU] = 160.0;
    d.unload_radius[RMJ_SECTOR_DOMAIN_GPU] = 300.0;
    d.lookahead_sec = 2.0;
    d.max_lookahead_dist = 100.0;
    d.max_loads_per_tick = 1U;
    d.cpu_budget_bytes = 2000ULL;
    d.gpu_budget_bytes = 2000ULL;
    d.loader.load_fn = mock_load_fn;
    d.loader.unload_fn = mock_unload_fn;
    d.loader.user_data = &st;

    rmj_world_partition* wp = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_create(&d, &wp)));
    rmj_sector_h h_neg, h_pos, h_far;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_register_sector(wp, (rmj_sector_coord){ -1, 0 }, &h_neg)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_register_sector(wp, (rmj_sector_coord){  1, 0 }, &h_pos)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_register_sector(wp, (rmj_sector_coord){  3, 0 }, &h_far)));

    /* Anchor at x=50 moving +X at 100 m/s -> lookahead shifts toward (1,0), NOT (-1,0) */
    rmj_streaming_anchor a = { 50.0, 50.0, 100.0, 0.0 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_set_anchors(wp, &a, 1U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.016)));
    ASSERT_TRUE(rmj_world_sector_is_ready(wp, h_pos, RMJ_SECTOR_MASK_CPU));
    ASSERT_TRUE(!rmj_world_sector_is_ready(wp, h_neg, RMJ_SECTOR_MASK_CPU)); /* capped at 1 load/tick */

    /* Next tick loads GPU for h_pos (2000 bytes -> fills GPU budget) */
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.016)));
    ASSERT_TRUE(rmj_world_sector_is_ready(wp, h_pos, RMJ_SECTOR_MASK_GPU));

    /* Move anchor to x=350 (inside h_far=(3,0)): h_pos is outside load_radius (dist=150? wait x=350->[100,200] dist=150<=160, move to x=400 -> dist=200 > 160) */
    a = (rmj_streaming_anchor){ 400.0, 50.0, 0.0, 0.0 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_set_anchors(wp, &a, 1U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.016))); /* loads h_far CPU */
    ASSERT_TRUE(rmj_world_sector_is_ready(wp, h_far, RMJ_SECTOR_MASK_CPU));
    /* GPU budget is full (2000/2000); h_pos GPU is outside load_radius -> evicted to make room for h_far GPU! */
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.016)));
    ASSERT_TRUE(rmj_world_sector_is_ready(wp, h_far, RMJ_SECTOR_MASK_GPU));
    ASSERT_TRUE(!rmj_world_sector_is_ready(wp, h_pos, RMJ_SECTOR_MASK_GPU));

    /* PA-018: huge anchor velocity with lookahead_sec=0 must not produce NaN distances */
    rmj_world_partition_destroy(wp);
    ASSERT_TRUE(atomic_load(&st.live_payloads) == 0U);
    {
        d.lookahead_sec = 0.0;
        d.max_lookahead_dist = 100.0;
        ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_create(&d, &wp)));
        rmj_sector_h hp = RMJ_SECTOR_H_INVALID;
        ASSERT_TRUE(rmj_result_is_ok(rmj_world_register_sector(wp, (rmj_sector_coord){ 0, 0 }, &hp)));
        a = (rmj_streaming_anchor){ 50.0, 50.0, 1e30, 0.0 };
        ASSERT_TRUE(rmj_result_is_ok(rmj_world_set_anchors(wp, &a, 1U)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.016)));
        rmj_sector_info si = { 0 };
        ASSERT_TRUE(rmj_result_is_ok(rmj_world_sector_get_info(wp, hp, &si)));
        ASSERT_TRUE(isfinite(si.last_distance) && si.state[RMJ_SECTOR_DOMAIN_CPU] == RMJ_SECTOR_STATE_READY);
        rmj_world_partition_destroy(wp);
        ASSERT_TRUE(atomic_load(&st.live_payloads) == 0U);
    }
    destroy_mock(&st);
    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_log_init()));
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));
    const rmj_allocator* alloc = rmj_memory_default_allocator();

    ASSERT_TRUE(test_coords_and_ids() == 0);
    printf("[PASS] world partition bijective 64-bit IDs & origin-safe floor coord lookup\n");

    ASSERT_TRUE(test_hysteresis_pins_and_headless(alloc) == 0);
    printf("[PASS] headless isolation, hysteresis band, pins, ordered unload & tombstone churn\n");

    ASSERT_TRUE(test_async_independent_domains_cancel_and_destroy(alloc) == 0);
    printf("[PASS] async independent CPU/Physics/AI/GPU domains, fault isolation, retry & cancel-on-destroy\n");

    ASSERT_TRUE(test_lookahead_priority_and_budgets(alloc) == 0);
    printf("[PASS] velocity look-ahead priority, rate capping & GPU memory budget eviction\n");

    rmj_u64 val_errs = rmj_memory_validation_errors();
    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    ASSERT_TRUE(val_errs == 0ULL && leaks == 0ULL);
    printf("All world partition tests passed!\n");
    return 0;
}
