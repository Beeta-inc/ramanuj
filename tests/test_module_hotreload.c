#include "ramanuj/core/alloc.h"
#include "ramanuj/module/module_hotreload.h"

#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

typedef struct shared_mod_state_prefix {
    rmj_u32 counter;
    rmj_f32 accum;
} shared_mod_state_prefix;

typedef struct drain_probe {
    rmj_u32 drain_calls;
    rmj_module_id last_id;
} drain_probe;

static void on_drain(void* ud, rmj_module_id mod_id) {
    drain_probe* dp = (drain_probe*)ud;
    dp->drain_calls++;
    dp->last_id = mod_id;
}

static void dummy_job_fn(rmj_u32 start, rmj_u32 end, void* ud, rmj_u32 worker_index) {
    (void)start;
    (void)end;
    (void)worker_index;
    _Atomic rmj_u32* v = (_Atomic rmj_u32*)ud;
    atomic_fetch_add_explicit(v, 1U, memory_order_release);
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));

    rmj_runtime_desc rd = RMJ_DESC_INIT(rmj_runtime_desc);
    rd.headless = true;
    rd.worker_count = 2U;
    rd.fixed_dt = 0.05f;
    rmj_runtime* rt = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_create(&rd, &rt)));

    rmj_reflect_registry* refl = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_create(NULL, 16U, &refl)));

    drain_probe dp = { 0U, 0ULL };
    rmj_module_registry_desc md = RMJ_DESC_INIT(rmj_module_registry_desc);
    md.runtime = rt;
    md.reflect = refl;
    md.staging_dir = RMJ_MOD_STAGING_DIR;
    md.drain_fn = on_drain;
    md.drain_user_data = &dp;
    rmj_module_registry* reg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_module_registry_create(&md, &reg)));

    /* Reject bad ABI on fresh load */
    rmj_module_h bad_h = RMJ_MODULE_H_INVALID;
    ASSERT_TRUE(rmj_module_load(reg, RMJ_MOD_BAD_ABI_PATH, &bad_h) == RMJ_ERR_UNSUPPORTED_VERSION);
    ASSERT_TRUE(rmj_runtime_system_count(rt) == 0U);
    ASSERT_TRUE(rmj_reflect_type_count(refl) == 0U);

    /* Load real v1 .so */
    rmj_module_h mod = RMJ_MODULE_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_module_load(reg, RMJ_MOD_V1_PATH, &mod)));
    /* Duplicate module_id rejected */
    ASSERT_TRUE(rmj_module_load(reg, RMJ_MOD_V1_PATH, &bad_h) == RMJ_ERR_INVALID_STATE);

    rmj_module_info info;
    ASSERT_TRUE(rmj_result_is_ok(rmj_module_get_info(reg, mod, &info)));
    ASSERT_TRUE(info.module_id == 100ULL && info.module_version == 1U && info.reload_generation == 1U);
    ASSERT_TRUE(info.registered_systems == 1U && strcmp(info.name, "test_gameplay") == 0);
    ASSERT_TRUE(rmj_runtime_system_count(rt) == 1U);
    const rmj_type_desc* td1 = rmj_reflect_find_by_name(refl, "ModTestComp");
    ASSERT_TRUE(td1 != NULL && td1->version == 1U && td1->field_count == 1U);

    /* Step runtime 3 fixed ticks -> counter = 3, accum = 0.15 */
    for (int i = 0; i < 3; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_step_once(rt)));
    }
    const shared_mod_state_prefix* st1 = (const shared_mod_state_prefix*)rmj_module_get_state(reg, mod);
    ASSERT_TRUE(st1 != NULL && st1->counter == 3U && fabsf(st1->accum - 0.15f) < 1e-4f);

    /* Attach a real job fence to verify safe drain before reload */
    rmj_job_system* js = rmj_runtime_jobs(rt);
    rmj_job_fence jf;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &jf)));
    _Atomic rmj_u32 job_hits = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_dispatch_range(js, 1U, 1U, dummy_job_fn, &job_hits, (rmj_job_fence){ 0 }, jf, false)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_module_set_job_fence(reg, mod, jf)));

    /* Hot-reload v1 -> v2 (migrates counter=3, accum=0.15, upgrades ModTestComp schema v1->v2!) */
    ASSERT_TRUE(rmj_result_is_ok(rmj_module_reload(reg, mod, RMJ_MOD_V2_PATH)));
    ASSERT_TRUE(atomic_load_explicit(&job_hits, memory_order_acquire) == 1U); /* job drained before dlclose */
    ASSERT_TRUE(dp.drain_calls == 1U && dp.last_id == 100ULL);
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_release(js, jf)));

    ASSERT_TRUE(rmj_result_is_ok(rmj_module_get_info(reg, mod, &info)));
    ASSERT_TRUE(info.module_version == 2U && info.reload_generation == 2U && info.reload_count == 1U);
    ASSERT_TRUE(rmj_runtime_system_count(rt) == 1U);
    const rmj_type_desc* td2 = rmj_reflect_find_by_name(refl, "ModTestComp");
    ASSERT_TRUE(td2 != NULL && td2->version == 2U && td2->field_count == 2U);

    /* Step runtime 2 more ticks with v2 (+10/tick) -> counter = 23, accum = 0.25 */
    for (int i = 0; i < 2; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_step_once(rt)));
    }
    const shared_mod_state_prefix* st2 = (const shared_mod_state_prefix*)rmj_module_get_state(reg, mod);
    ASSERT_TRUE(st2 != NULL && st2->counter == 23U && fabsf(st2->accum - 0.25f) < 1e-4f);

    /* Bad ABI reload rejected cleanly without disturbing running v2 */
    ASSERT_TRUE(rmj_module_reload(reg, mod, RMJ_MOD_BAD_ABI_PATH) == RMJ_ERR_UNSUPPORTED_VERSION);
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_step_once(rt)));
    st2 = (const shared_mod_state_prefix*)rmj_module_get_state(reg, mod);
    ASSERT_TRUE(st2->counter == 33U);

    /* Failed restore_state triggers full ROLLBACK to v2 with state intact! */
    ASSERT_TRUE(rmj_module_reload(reg, mod, RMJ_MOD_BAD_RESTORE_PATH) == RMJ_ERR_CORRUPT_DATA);
    ASSERT_TRUE(rmj_result_is_ok(rmj_module_get_info(reg, mod, &info)));
    ASSERT_TRUE(info.module_version == 2U && info.failed_reload_count == 2U);
    ASSERT_TRUE(rmj_runtime_system_count(rt) == 1U);
    st2 = (const shared_mod_state_prefix*)rmj_module_get_state(reg, mod);
    ASSERT_TRUE(st2 != NULL && st2->counter == 33U && fabsf(st2->accum - 0.30f) < 1e-4f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_step_once(rt)));
    ASSERT_TRUE(st2->counter == 43U);

    /* Unload tears down system + reflection types cleanly; stale handle rejected */
    ASSERT_TRUE(rmj_result_is_ok(rmj_module_unload(reg, mod)));
    ASSERT_TRUE(rmj_runtime_system_count(rt) == 0U);
    ASSERT_TRUE(rmj_reflect_find_by_name(refl, "ModTestComp") == NULL);
    ASSERT_TRUE(rmj_module_get_info(reg, mod, &info) == RMJ_ERR_STALE_HANDLE);

    rmj_module_registry_destroy(reg);
    rmj_reflect_destroy(refl);
    rmj_runtime_destroy(rt);
    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0ULL);
    rmj_memory_shutdown();
    printf("PASS: test_module_hotreload (v1->v2 .so swap, state migration, reflection upgrade, job drain, ABI/rollback safety, 0 leaks)\n");
    return 0;
}
