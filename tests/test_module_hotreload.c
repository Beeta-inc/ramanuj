/* TEST SUITE ONLY — exercises rmj_module v2 hot-reload using tests/fixtures/gameplay_mod_*.c. */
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
    rmj_u32 events_seen;
} shared_mod_state_prefix;

typedef struct test_svc_iface {
    rmj_u32 (*get_magic)(void);
} test_svc_iface;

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
    (void)start; (void)end; (void)worker_index;
    atomic_fetch_add_explicit((_Atomic rmj_u32*)ud, 1U, memory_order_release);
}

static void dummy_sys_fn(rmj_runtime* rt, rmj_f32 dt, void* ud) {
    (void)rt; (void)dt; (void)ud;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));

    rmj_runtime_desc rd = RMJ_DESC_INIT(rmj_runtime_desc);
    rd.headless = true; rd.worker_count = 2U; rd.fixed_dt = 0.05f;
    rmj_runtime* rt = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_create(&rd, &rt)));

    rmj_reflect_registry* refl = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_create(NULL, 16U, &refl)));

    drain_probe dp = { 0U, 0ULL };
    rmj_module_registry_desc md = RMJ_DESC_INIT(rmj_module_registry_desc);
    md.runtime = rt; md.reflect = refl; md.staging_dir = RMJ_MOD_STAGING_DIR;
    md.drain_fn = on_drain; md.drain_user_data = &dp;
    rmj_module_registry* reg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_module_registry_create(&md, &reg)));

    /* Reject bad ABI */
    rmj_module_h mod = RMJ_MODULE_H_INVALID;
    ASSERT_TRUE(rmj_module_load(reg, RMJ_MOD_BAD_ABI_PATH, &mod) == RMJ_ERR_UNSUPPORTED_VERSION);
    ASSERT_TRUE(rmj_result_is_ok(rmj_module_load(reg, RMJ_MOD_V1_PATH, &mod)));

    rmj_module_info info;
    ASSERT_TRUE(rmj_result_is_ok(rmj_module_get_info(reg, mod, &info)));
    ASSERT_TRUE(info.active_subscriptions == 1U && info.active_services == 1U && info.content_hash_fnv1a64 != 0ULL);

    /* Service vtable v1 */
    rmj_u32 sver = 0U;
    const test_svc_iface* svc = (const test_svc_iface*)rmj_module_find_service(reg, "TestGameplaySvc", 1U, &sver);
    ASSERT_TRUE(svc != NULL && sver == 1U && svc->get_magic() == 111U);

    /* Event bus delivery to v1 (+1) */
    rmj_u32 payload = 7U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_event_publish(rmj_runtime_events(rt), 42U, RMJ_SIM_PHASE_POST_SIM, &payload, sizeof(payload))));
    for (int i = 0; i < 3; ++i) ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_step_once(rt)));
    const shared_mod_state_prefix* st1 = (const shared_mod_state_prefix*)rmj_module_get_state(reg, mod);
    ASSERT_TRUE(st1->counter == 3U && st1->events_seen == 1U && fabsf(st1->accum - 0.15f) < 1e-4f);

    /* Content-hash polling skips unchanged .so */
    bool reloaded = true;
    ASSERT_TRUE(rmj_result_is_ok(rmj_module_check_and_reload(reg, mod, RMJ_MOD_V1_PATH, &reloaded)));
    ASSERT_TRUE(!reloaded);

    /* Attach job fence, then poll-reload v2 (bytes differ -> reloads automatically!) */
    rmj_job_system* js = rmj_runtime_jobs(rt);
    rmj_job_fence jf;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &jf)));
    _Atomic rmj_u32 job_hits = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_dispatch_range(js, 1U, 1U, dummy_job_fn, &job_hits, (rmj_job_fence){ 0 }, jf, false)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_module_set_job_fence(reg, mod, jf)));

    ASSERT_TRUE(rmj_result_is_ok(rmj_module_check_and_reload(reg, mod, RMJ_MOD_V2_PATH, &reloaded)));
    ASSERT_TRUE(reloaded && atomic_load_explicit(&job_hits, memory_order_acquire) == 1U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_release(js, jf)));

    /* Service vtable upgraded to v2, old v1 event listener cleanly replaced with v2 (+10) */
    svc = (const test_svc_iface*)rmj_module_find_service(reg, "TestGameplaySvc", 2U, &sver);
    ASSERT_TRUE(svc != NULL && sver == 2U && svc->get_magic() == 222U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_event_publish(rmj_runtime_events(rt), 42U, RMJ_SIM_PHASE_POST_SIM, &payload, sizeof(payload))));
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_step_once(rt)));
    const shared_mod_state_prefix* st2 = (const shared_mod_state_prefix*)rmj_module_get_state(reg, mod);
    ASSERT_TRUE(st2->counter == 13U && st2->events_seen == 11U);

    /* Failed restore triggers full rollback restoring v2 service & subscription */
    ASSERT_TRUE(rmj_module_reload(reg, mod, RMJ_MOD_BAD_RESTORE_PATH) == RMJ_ERR_CORRUPT_DATA);
    ASSERT_TRUE(rmj_result_is_ok(rmj_module_get_info(reg, mod, &info)));
    ASSERT_TRUE(info.module_version == 2U && info.failed_reload_count == 1U && info.last_error == RMJ_ERR_CORRUPT_DATA);
    svc = (const test_svc_iface*)rmj_module_find_service(reg, "TestGameplaySvc", 2U, &sver);
    ASSERT_TRUE(svc != NULL && svc->get_magic() == 222U);

    /* PA-008: duplicate system name rejected */
    rmj_system_desc dup = RMJ_DESC_INIT(rmj_system_desc);
    dup.name = "mod_test_sys"; dup.phase = RMJ_SIM_PHASE_POST_SIM; dup.fn = dummy_sys_fn;
    ASSERT_TRUE(rmj_runtime_register_system(rt, &dup) == RMJ_ERR_INVALID_STATE);

    /* PA-008: external reflected type depending on module type blocks unload and reload */
    const rmj_type_desc* mod_td = rmj_reflect_find_by_name(refl, "ModTestComp");
    ASSERT_TRUE(mod_td != NULL);
    rmj_type_id mod_tid = rmj_hash_cstr_64("ModTestComp");
    rmj_type_desc ext_td = RMJ_DESC_INIT(rmj_type_desc);
    ext_td.name = "ExtDepComp"; ext_td.module_id = 777ULL; ext_td.kind = RMJ_TYPE_STRUCT;
    ext_td.base_type_id = mod_tid; ext_td.size = mod_td->size; ext_td.alignment = mod_td->alignment;
    rmj_type_id ext_tid = RMJ_TYPE_ID_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register(refl, &ext_td, &ext_tid)));
    ASSERT_TRUE(rmj_reflect_module_entry_count(refl, 777ULL) == 1U);
    ASSERT_TRUE(rmj_reflect_module_has_dependents(refl, 100ULL));
    ASSERT_TRUE(rmj_module_reload(reg, mod, RMJ_MOD_V2_PATH) == RMJ_ERR_INVALID_STATE);
    ASSERT_TRUE(rmj_module_unload(reg, mod) == RMJ_ERR_INVALID_STATE);
    ASSERT_TRUE(rmj_reflect_unregister_module(refl, 777ULL) == 1U);
    ASSERT_TRUE(rmj_reflect_module_entry_count(refl, 777ULL) == 0U);
    ASSERT_TRUE(!rmj_reflect_module_has_dependents(refl, 100ULL));

    /* PA-008: replacing job fence waits on previous fence first */
    rmj_job_fence jf1, jf2;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &jf1)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_create(js, &jf2)));
    _Atomic rmj_u32 fence_hits = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_dispatch_range(js, 1U, 1U, dummy_job_fn, &fence_hits, (rmj_job_fence){ 0 }, jf1, false)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_module_set_job_fence(reg, mod, jf1)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_module_set_job_fence(reg, mod, jf2)));
    ASSERT_TRUE(atomic_load_explicit(&fence_hits, memory_order_acquire) == 1U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_module_unload(reg, mod)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_release(js, jf1)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_fence_release(js, jf2)));

    /* Unload invalidates service, unsubscribes event bus, removes system & reflection type */
    ASSERT_TRUE(rmj_module_find_service(reg, "TestGameplaySvc", 1U, NULL) == NULL);
    ASSERT_TRUE(rmj_runtime_system_count(rt) == 0U);
    ASSERT_TRUE(rmj_reflect_find_by_name(refl, "ModTestComp") == NULL);
    ASSERT_TRUE(rmj_result_is_ok(rmj_event_publish(rmj_runtime_events(rt), 42U, RMJ_SIM_PHASE_POST_SIM, &payload, sizeof(payload))));
    ASSERT_TRUE(rmj_result_is_ok(rmj_runtime_step_once(rt))); /* zero crash from stale event sub! */

    rmj_module_registry_destroy(reg);
    rmj_reflect_destroy(refl);
    rmj_runtime_destroy(rt);
    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0ULL);
    rmj_memory_shutdown();
    printf("PASS: test_module_hotreload (ABI v2, hash poll, services, event-bus tracking, migration, rollback, PA-008 guards, 0 leaks)\n");
    return 0;
}
