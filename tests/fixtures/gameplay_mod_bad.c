/*
 * ============================================================================
 *  TEST FIXTURE ONLY — NOT SHIPPED ENGINE CODE OR A REAL GAMEPLAY MODULE.
 *  Compiled solely for CTest (module_hotreload.unit) to test ABI mismatch
 *  rejection and full rollback when restore_state() fails during reload.
 * ============================================================================
 */
#include "ramanuj/module/module_hotreload.h"

static rmj_result bad_on_load(rmj_module_host* host, void** out_state) {
    (void)host; *out_state = NULL; return RMJ_OK;
}
static void bad_on_unload(rmj_module_host* host, void* state) { (void)host; (void)state; }
static rmj_result bad_restore(void* state, const rmj_u8* buf, rmj_usize size, rmj_u32 ver) {
    (void)state; (void)buf; (void)size; (void)ver;
    return RMJ_ERR_CORRUPT_DATA;
}

static const rmj_gameplay_module_api k_api_bad = {
    .struct_size = sizeof(rmj_gameplay_module_api),
#ifdef RMJ_MOD_BAD_ABI
    .abi_version = 999U,
#else
    .abi_version = RMJ_GAMEPLAY_MODULE_ABI_VERSION,
#endif
    .module_version = 3U,
    .module_id = 100ULL,
    .module_name = "test_gameplay",
    .on_load = bad_on_load,
    .on_unload = bad_on_unload,
    .save_state = NULL,
    .restore_state = bad_restore
};

RMJ_API const rmj_gameplay_module_api* rmj_gameplay_module_get_abi(void);
RMJ_API const rmj_gameplay_module_api* rmj_gameplay_module_get_abi(void) { return &k_api_bad; }
