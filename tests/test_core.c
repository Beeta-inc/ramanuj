#include "ramanuj/core/alloc.h"
#include "ramanuj/core/handle.h"
#include "ramanuj/core/log.h"
#include "ramanuj/core/math.h"
#include "ramanuj/core/platform.h"

#include <stdio.h>
#include <string.h>

#define ASSERT_TRUE(cond) do {                                                \
    if (!(cond)) {                                                            \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond);      \
        return 1;                                                             \
    }                                                                         \
} while (0)

typedef struct log_capture {
    rmj_u32 count;
    rmj_log_level last_level;
    char last_cat[32];
    char last_msg[128];
} log_capture;

static void test_log_sink(
    rmj_log_level level,
    rmj_u64 timestamp_ns,
    const char* category,
    const char* message,
    void* user_data
) {
    (void)timestamp_ns;
    log_capture* cap = (log_capture*)user_data;
    cap->count++;
    cap->last_level = level;
    if (category) {
        strncpy(cap->last_cat, category, sizeof(cap->last_cat) - 1U);
        cap->last_cat[sizeof(cap->last_cat) - 1U] = '\0';
    }
    if (message) {
        strncpy(cap->last_msg, message, sizeof(cap->last_msg) - 1U);
        cap->last_msg[sizeof(cap->last_msg) - 1U] = '\0';
    }
}

static int test_results_and_descriptors(void) {
    ASSERT_TRUE(rmj_result_is_ok(RMJ_OK));
    ASSERT_TRUE(!rmj_result_is_ok(RMJ_ERR_STALE_HANDLE));
    ASSERT_TRUE(strcmp(rmj_result_str(RMJ_OK), "RMJ_OK") == 0);
    ASSERT_TRUE(strcmp(rmj_result_str(RMJ_ERR_BUDGET_EXCEEDED), "RMJ_ERR_BUDGET_EXCEEDED") == 0);

    rmj_arena_desc ad = RMJ_DESC_INIT(rmj_arena_desc);
    ASSERT_TRUE(ad.struct_size == sizeof(rmj_arena_desc));
    ASSERT_TRUE(ad.version == 0U);
    return 0;
}

static int test_allocator_budgets_and_alignment(void) {
    const rmj_allocator* a = rmj_memory_default_allocator();
    ASSERT_TRUE(a != NULL);

    /* Zero size & non-power-of-two alignment fail cleanly */
    ASSERT_TRUE(rmj_alloc_aligned(a, 0U, 16U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_TEST) == NULL);
    ASSERT_TRUE(rmj_alloc_aligned(a, 64U, 3U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_TEST) == NULL);

    /* Alignment guarantees */
    static const rmj_usize aligns[] = { 8U, 16U, 32U, 64U, 256U };
    for (rmj_usize i = 0U; i < RMJ_ARRAY_COUNT(aligns); ++i) {
        void* p = rmj_alloc_aligned(a, 128U, aligns[i], RMJ_ALLOC_PERSISTENT, RMJ_MEM_TEST);
        ASSERT_TRUE(p != NULL);
        ASSERT_TRUE(((uintptr_t)p % aligns[i]) == 0U);
        rmj_free_aligned(a, p, 128U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_TEST);
    }

    /* Realloc data preservation (grow & shrink) */
    rmj_u8* buf = (rmj_u8*)rmj_alloc_aligned(a, 16U, 16U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_TEST);
    ASSERT_TRUE(buf != NULL);
    for (rmj_u8 i = 0U; i < 16U; ++i) buf[i] = (rmj_u8)(i * 3U + 7U);
    buf = (rmj_u8*)rmj_realloc_aligned(a, buf, 16U, 64U, 32U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_TEST);
    ASSERT_TRUE(buf != NULL);
    ASSERT_TRUE(((uintptr_t)buf % 32U) == 0U);
    for (rmj_u8 i = 0U; i < 16U; ++i) ASSERT_TRUE(buf[i] == (rmj_u8)(i * 3U + 7U));
    buf = (rmj_u8*)rmj_realloc_aligned(a, buf, 64U, 8U, 16U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_TEST);
    ASSERT_TRUE(buf != NULL);
    for (rmj_u8 i = 0U; i < 8U; ++i) ASSERT_TRUE(buf[i] == (rmj_u8)(i * 3U + 7U));
    rmj_free_aligned(a, buf, 8U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_TEST);

    /* Per-tag budget enforcement */
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_set_tag_budget(RMJ_MEM_TEST, 512U)));
    void* ok_p = rmj_alloc_aligned(a, 256U, 16U, RMJ_ALLOC_ASSET, RMJ_MEM_TEST);
    ASSERT_TRUE(ok_p != NULL);
    void* over_p = rmj_alloc_aligned(a, 300U, 16U, RMJ_ALLOC_ASSET, RMJ_MEM_TEST);
    ASSERT_TRUE(over_p == NULL);

    rmj_mem_stats st;
    rmj_memory_get_stats(&st);
    ASSERT_TRUE(st.by_tag[RMJ_MEM_TEST].live_bytes == 256U);
    ASSERT_TRUE(st.by_tag[RMJ_MEM_TEST].budget_rejects == 1U);
    ASSERT_TRUE(st.by_class[RMJ_ALLOC_ASSET].live_bytes == 256U);

    rmj_free_aligned(a, ok_p, 256U, RMJ_ALLOC_ASSET, RMJ_MEM_TEST);
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_set_tag_budget(RMJ_MEM_TEST, 0U)));
    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0U);
    return 0;
}

static int test_arena_and_pool(void) {
    /* Arena mark/rewind/reset/exhaustion */
    rmj_arena arena;
    rmj_arena_desc ad = RMJ_DESC_INIT(rmj_arena_desc);
    ad.capacity = 256U;
    ad.cls = RMJ_ALLOC_FRAME;
    ad.tag = RMJ_MEM_TEST;
    ASSERT_TRUE(rmj_result_is_ok(rmj_arena_init(&arena, &ad)));

    void* p1 = rmj_arena_alloc(&arena, 24U, 16U);
    ASSERT_TRUE(p1 != NULL && ((uintptr_t)p1 % 16U) == 0U);
    rmj_arena_mark mark = rmj_arena_mark_get(&arena);

    void* p2 = rmj_arena_alloc(&arena, 64U, 64U);
    ASSERT_TRUE(p2 != NULL && ((uintptr_t)p2 % 64U) == 0U);
    ASSERT_TRUE(rmj_arena_alloc(&arena, 256U, 16U) == NULL);

    rmj_arena_rewind(&arena, mark);
    ASSERT_TRUE(arena.offset == mark.offset);
    rmj_arena_reset(&arena);
    ASSERT_TRUE(arena.offset == 0U);
    ASSERT_TRUE(arena.peak >= 128U);
    /* Regression (H6): actual returned pointer is 256-byte aligned even > 64B base */
    void* p256 = rmj_arena_alloc(&arena, 32U, 256U);
    ASSERT_TRUE(p256 != NULL && (((uintptr_t)p256) % 256U) == 0U);
    /* Regression (H16): RMJ_ALIGN_UP preserves upper 32 bits on u64 operands */
    rmj_u64 big_x = 0x1234567800000003ULL;
    ASSERT_TRUE(RMJ_ALIGN_UP(big_x, 16U) == 0x1234567800000010ULL);
    rmj_arena_destroy(&arena);

    /* Pool O(1) alloc/free/validation */
    rmj_pool pool;
    rmj_pool_desc pd = RMJ_DESC_INIT(rmj_pool_desc);
    pd.block_size = 40U;
    pd.block_align = 16U;
    pd.capacity = 4U;
    pd.cls = RMJ_ALLOC_POOL;
    pd.tag = RMJ_MEM_TEST;
    ASSERT_TRUE(rmj_result_is_ok(rmj_pool_init(&pool, &pd)));

    void* slots[4];
    for (int i = 0; i < 4; ++i) {
        slots[i] = rmj_pool_alloc(&pool);
        ASSERT_TRUE(slots[i] != NULL);
        ASSERT_TRUE(((uintptr_t)slots[i] % 16U) == 0U);
    }
    ASSERT_TRUE(rmj_pool_live_count(&pool) == 4U);
    ASSERT_TRUE(rmj_pool_alloc(&pool) == NULL);

    int foreign = 42;
    ASSERT_TRUE(rmj_pool_free(&pool, &foreign) == RMJ_ERR_INVALID_ARG);
    ASSERT_TRUE(rmj_pool_free(&pool, (rmj_u8*)slots[0] + 1U) == RMJ_ERR_INVALID_ARG);

    ASSERT_TRUE(rmj_result_is_ok(rmj_pool_free(&pool, slots[1])));
    ASSERT_TRUE(rmj_pool_free(&pool, slots[1]) == RMJ_ERR_INVALID_ARG); /* double-free rejected */
    ASSERT_TRUE(rmj_pool_live_count(&pool) == 3U);
    void* reused = rmj_pool_alloc(&pool);
    ASSERT_TRUE(reused == slots[1]);
    ASSERT_TRUE(rmj_pool_live_count(&pool) == 4U);

    rmj_pool_destroy(&pool);
    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0U);
    return 0;
}

static int test_handle_pool_generations(void) {
    rmj_handle_pool hp;
    rmj_handle_pool_desc hd = RMJ_DESC_INIT(rmj_handle_pool_desc);
    hd.initial_capacity = 2U;
    hd.tag = RMJ_MEM_ECS;
    ASSERT_TRUE(rmj_result_is_ok(rmj_handle_pool_init(&hp, &hd)));

    ASSERT_TRUE(!rmj_handle_is_valid(RMJ_HANDLE_INVALID));
    ASSERT_TRUE(rmj_handle_pool_validate(&hp, RMJ_HANDLE_INVALID) == RMJ_ERR_INVALID_HANDLE);

    rmj_handle h0, h1, h2, h3;
    ASSERT_TRUE(rmj_result_is_ok(rmj_handle_pool_alloc(&hp, &h0)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_handle_pool_alloc(&hp, &h1)));
    /* Triggers dynamic grow past initial capacity 2 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_handle_pool_alloc(&hp, &h2)));
    ASSERT_TRUE(rmj_handle_pool_capacity(&hp) >= 4U);
    ASSERT_TRUE(rmj_handle_pool_live_count(&hp) == 3U);

    ASSERT_TRUE(rmj_handle_pool_is_alive(&hp, h0));
    ASSERT_TRUE(rmj_result_is_ok(rmj_handle_pool_free(&hp, h0)));
    ASSERT_TRUE(!rmj_handle_pool_is_alive(&hp, h0));
    ASSERT_TRUE(rmj_handle_pool_validate(&hp, h0) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(rmj_handle_pool_free(&hp, h0) == RMJ_ERR_STALE_HANDLE);

    /* Reallocated slot reuses index but bumps generation */
    ASSERT_TRUE(rmj_result_is_ok(rmj_handle_pool_alloc(&hp, &h3)));
    ASSERT_TRUE(h3.index == h0.index);
    ASSERT_TRUE(h3.generation != h0.generation);
    ASSERT_TRUE(rmj_handle_pool_is_alive(&hp, h3));
    ASSERT_TRUE(rmj_handle_pool_validate(&hp, h0) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(!rmj_handle_eq(h0, h3));

    rmj_handle_pool_destroy(&hp);
    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0U);
    return 0;
}

typedef struct worker_ctx {
    rmj_mutex* lock;
    rmj_u32* counter;
    rmj_u32 iters;
} worker_ctx;

static void mt_worker_fn(void* user_data) {
    worker_ctx* ctx = (worker_ctx*)user_data;
    const rmj_allocator* a = rmj_memory_default_allocator();
    for (rmj_u32 i = 0U; i < ctx->iters; ++i) {
        void* p = rmj_alloc_aligned(a, 64U, 16U, RMJ_ALLOC_SCRATCH, RMJ_MEM_JOBS);
        if (p) {
            memset(p, (int)(i & 0xFFU), 64U);
            rmj_free_aligned(a, p, 64U, RMJ_ALLOC_SCRATCH, RMJ_MEM_JOBS);
        }
        rmj_mutex_lock(ctx->lock);
        (*ctx->counter)++;
        rmj_mutex_unlock(ctx->lock);
        if ((i % 25U) == 0U) {
            RMJ_LOGD("jobs", "worker tick %u", i);
        }
    }
}

static int test_log_and_platform_threads(void) {
    log_capture cap;
    memset(&cap, 0, sizeof(cap));
    rmj_log_set_sink(test_log_sink, &cap);
    rmj_log_set_level(RMJ_LOG_WARN);
    RMJ_LOGI("core", "filtered out");
    ASSERT_TRUE(cap.count == 0U);
    RMJ_LOGW("core", "hello %d", 7);
    ASSERT_TRUE(cap.count == 1U);
    ASSERT_TRUE(cap.last_level == RMJ_LOG_WARN);
    ASSERT_TRUE(strcmp(cap.last_cat, "core") == 0);
    ASSERT_TRUE(strcmp(cap.last_msg, "hello 7") == 0);
    rmj_log_set_sink(NULL, NULL);
    rmj_log_set_level(RMJ_LOG_INFO);

    rmj_u64 t0 = rmj_platform_time_ns();
    rmj_platform_sleep_ms(2U);
    rmj_u64 t1 = rmj_platform_time_ns();
    ASSERT_TRUE(t1 > t0);
    ASSERT_TRUE(rmj_platform_cpu_count() >= 1U);

    rmj_mutex lock;
    ASSERT_TRUE(rmj_result_is_ok(rmj_mutex_init(&lock)));
    rmj_u32 counter = 0U;
    worker_ctx ctx = { .lock = &lock, .counter = &counter, .iters = 200U };

    rmj_thread threads[4];
    for (int i = 0; i < 4; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_thread_create(&threads[i], mt_worker_fn, &ctx)));
    }
    for (int i = 0; i < 4; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_thread_join(&threads[i])));
    }
    rmj_mutex_destroy(&lock);
    ASSERT_TRUE(counter == 800U);
    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0U);
    return 0;
}

static int test_wave2a_primitives(void) {
    /* rwlock read/write */
    rmj_rwlock rw;
    ASSERT_TRUE(rmj_result_is_ok(rmj_rwlock_init(&rw)));
    rmj_rwlock_write_lock(&rw);
    rmj_rwlock_write_unlock(&rw);
    rmj_rwlock_read_lock(&rw);
    rmj_rwlock_read_unlock(&rw);
    rmj_rwlock_destroy(&rw);

    /* timed condvar wait returns false on timeout */
    rmj_mutex m;
    rmj_cond c;
    ASSERT_TRUE(rmj_result_is_ok(rmj_mutex_init(&m)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_cond_init(&c)));
    rmj_mutex_lock(&m);
    bool signaled = rmj_cond_wait_timeout_ns(&c, &m, 5000000ULL);
    rmj_mutex_unlock(&m);
    ASSERT_TRUE(!signaled);
    rmj_cond_destroy(&c);
    rmj_mutex_destroy(&m);

    /* virtual memory reserve / commit / decommit / release */
    rmj_usize ps = rmj_platform_page_size();
    ASSERT_TRUE(ps >= 4096U && RMJ_IS_POW2(ps));
    rmj_usize reserve_sz = ps * 16U;
    void* vm = rmj_vm_reserve(reserve_sz);
    ASSERT_TRUE(vm != NULL);
    ASSERT_TRUE(rmj_vm_commit(vm, ps * 2U));
    ((rmj_u32*)vm)[0] = 0xDEADBEEFU;
    ASSERT_TRUE(((rmj_u32*)vm)[0] == 0xDEADBEEFU);
    ASSERT_TRUE(rmj_vm_decommit(vm, ps * 2U));
    ASSERT_TRUE(rmj_vm_commit(vm, ps));
    /* freshly recommitted page is zeroed on Linux */
    ASSERT_TRUE(((rmj_u32*)vm)[0] == 0U);
    rmj_vm_release(vm, reserve_sz);

    /* Large World Coordinates origin rebasing keeps millimeter precision far from origin */
    rmj_dvec3 origin = rmj_dv3(1000000.0, 0.0, -2500000.0);
    rmj_dvec3 player = rmj_dv3(1000001.25, 3.5, -2499999.5);
    rmj_vec3 local = rmj_dv3_to_local_f32(player, origin);
    ASSERT_TRUE(local.x == 1.25f && local.y == 3.5f && local.z == 0.5f);
    rmj_dvec3 back = rmj_dv3_from_local_f32(local, origin);
    ASSERT_TRUE(back.x == player.x && back.y == player.y && back.z == player.z);

    /* Deterministic PCG32 sequence reproducibility */
    rmj_pcg32 r1, r2;
    rmj_pcg32_seed(&r1, 42ULL, 54ULL);
    rmj_pcg32_seed(&r2, 42ULL, 54ULL);
    for (int i = 0; i < 64; ++i) {
        ASSERT_TRUE(rmj_pcg32_next_u32(&r1) == rmj_pcg32_next_u32(&r2));
    }
    rmj_f32 f = rmj_pcg32_next_f32(&r1);
    ASSERT_TRUE(f >= 0.0f && f < 1.0f);
    return 0;
}

static int test_review_hardening_core(void) {
    const rmj_allocator* a = rmj_memory_default_allocator();

    /* Oversized alignment rejected cleanly */
    ASSERT_TRUE(rmj_alloc_aligned(a, 64U, RMJ_MAX_ALLOC_ALIGN * 2U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_TEST) == NULL);

    /* Invalid out-of-order arena rewind rejected & tracked */
    rmj_arena arena;
    rmj_arena_desc ad = RMJ_DESC_INIT(rmj_arena_desc);
    ad.capacity = 256U; ad.cls = RMJ_ALLOC_SCRATCH; ad.tag = RMJ_MEM_TEST;
    ASSERT_TRUE(rmj_result_is_ok(rmj_arena_init(&arena, &ad)));
    rmj_u8* p1 = (rmj_u8*)rmj_arena_alloc(&arena, 32U, 16U);
    ASSERT_TRUE(p1 != NULL);
    p1[0] = 0x5AU;
    rmj_arena_mark bad_mark = { 128U };
    rmj_u64 errs0 = rmj_memory_validation_errors();
    rmj_arena_rewind(&arena, bad_mark);
    ASSERT_TRUE(rmj_memory_validation_errors() == errs0 + 1ULL);
    ASSERT_TRUE(arena.offset == 32U);
    rmj_arena_reset(&arena);
#ifndef NDEBUG
    ASSERT_TRUE(p1[0] == 0xCDU); /* poisoned on reset in dev builds */
#endif
    rmj_arena_destroy(&arena);

#ifndef NDEBUG
    /* Dev-mode header detects wrong tag/size free without corrupting live stats */
    rmj_u64 v0 = rmj_memory_validation_errors();
    void* p = rmj_alloc_aligned(a, 64U, 16U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_TEST);
    ASSERT_TRUE(p != NULL);
    rmj_free_aligned(a, p, 32U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_CORE); /* wrong size & tag */
    ASSERT_TRUE(rmj_memory_validation_errors() == v0 + 1ULL);
    rmj_mem_stats st;
    rmj_memory_get_stats(&st);
    ASSERT_TRUE(st.by_tag[RMJ_MEM_TEST].live_bytes == 0U);
#endif

    /* Handle pool generation exhaustion retires slot permanently (never wraps back to 1) */
    rmj_handle_pool hp;
    rmj_handle_pool_desc hd = RMJ_DESC_INIT(rmj_handle_pool_desc);
    hd.initial_capacity = 1U;
    hd.tag = RMJ_MEM_TEST;
    hd.max_generation = 3U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_handle_pool_init(&hp, &hd)));

    rmj_handle h1, h2, h3, h4;
    ASSERT_TRUE(rmj_result_is_ok(rmj_handle_pool_alloc(&hp, &h1)) && h1.index == 0U && h1.generation == 1U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_handle_pool_free(&hp, h1)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_handle_pool_alloc(&hp, &h2)) && h2.index == 0U && h2.generation == 2U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_handle_pool_free(&hp, h2)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_handle_pool_alloc(&hp, &h3)) && h3.index == 0U && h3.generation == 3U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_handle_pool_free(&hp, h3)));
    ASSERT_TRUE(rmj_handle_pool_retired_count(&hp) == 1U);
    /* Next alloc must grow to index 1 instead of wrapping index 0 back to generation 1 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_handle_pool_alloc(&hp, &h4)) && h4.index == 1U && h4.generation == 1U);
    ASSERT_TRUE(rmj_handle_pool_validate(&hp, h1) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(rmj_handle_pool_validate(&hp, h3) == RMJ_ERR_STALE_HANDLE);
    rmj_handle_pool_destroy(&hp);
    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_log_init()));
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));

    ASSERT_TRUE(test_results_and_descriptors() == 0);
    printf("[PASS] results & versioned descriptors\n");

    ASSERT_TRUE(test_allocator_budgets_and_alignment() == 0);
    printf("[PASS] allocator callbacks, alignment, realloc & budgets\n");

    ASSERT_TRUE(test_arena_and_pool() == 0);
    printf("[PASS] arena mark/rewind & O(1) slot pool\n");

    ASSERT_TRUE(test_handle_pool_generations() == 0);
    printf("[PASS] generation-checked handle pool & stale rejection\n");

    ASSERT_TRUE(test_log_and_platform_threads() == 0);
    printf("[PASS] logger sink, platform clock & multithreaded stress\n");

    ASSERT_TRUE(test_wave2a_primitives() == 0);
    printf("[PASS] Wave 2A: rwlock, timed cond, mmap VM, LWC dvec3 & PCG32\n");

    ASSERT_TRUE(test_review_hardening_core() == 0);
    printf("[PASS] max-align guard, dev alloc validation, arena poison/rewind & handle retirement\n");

    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    ASSERT_TRUE(leaks == 0U);
    printf("All core tests passed!\n");
    return 0;
}
