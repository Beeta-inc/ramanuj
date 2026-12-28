#include "ramanuj/module/module_hotreload.h"

#include <stddef.h>
#include <string.h>

typedef struct mod_v2_state {
    rmj_u32 counter;
    rmj_f32 accum;
    rmj_u32 migrated_from;
    const rmj_allocator* alloc;
} mod_v2_state;

typedef struct mod_v2_comp {
    rmj_f32 value;
    rmj_f32 bonus;
} mod_v2_comp;

static const rmj_field_desc k_v2_fields[] = {
    {
        .name = "value",
        .type = RMJ_FIELD_F32,
        .offset = offsetof(mod_v2_comp, value),
        .size = sizeof(rmj_f32),
        .flags = RMJ_FIELD_FLAG_SERIALIZE
    },
    {
        .name = "bonus",
        .type = RMJ_FIELD_F32,
        .offset = offsetof(mod_v2_comp, bonus),
        .size = sizeof(rmj_f32),
        .flags = RMJ_FIELD_FLAG_SERIALIZE
    }
};

static void mod_v2_tick(rmj_runtime* rt, rmj_f32 dt, void* user_data) {
    (void)rt;
    mod_v2_state* st = (mod_v2_state*)user_data;
    st->counter += 10U;
    st->accum += dt;
}

static rmj_result mod_v2_on_load(rmj_module_host* host, void** out_state) {
    mod_v2_state* st = (mod_v2_state*)host->alloc->alloc(
        host->alloc->user_data, sizeof(*st), _Alignof(mod_v2_state), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SCRIPT);
    if (!st) return RMJ_ERR_OUT_OF_MEMORY;
    memset(st, 0, sizeof(*st));
    st->alloc = host->alloc;

    if (host->reflect) {
        rmj_type_desc td = RMJ_DESC_INIT(rmj_type_desc);
        td.name = "ModTestComp";
        td.kind = RMJ_TYPE_STRUCT;
        td.version = 2U;
        td.size = sizeof(mod_v2_comp);
        td.alignment = _Alignof(mod_v2_comp);
        td.fields = k_v2_fields;
        td.field_count = 2U;
        rmj_type_id tid = RMJ_TYPE_ID_INVALID;
        rmj_result rr = host->register_type(host, &td, &tid);
        if (!rmj_result_is_ok(rr)) {
            host->alloc->free(host->alloc->user_data, st, sizeof(*st), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SCRIPT);
            return rr;
        }
    }

    rmj_system_desc sd = RMJ_DESC_INIT(rmj_system_desc);
    sd.name = "mod_test_sys";
    sd.phase = RMJ_SIM_PHASE_POST_SIM;
    sd.priority = 10;
    sd.fn = mod_v2_tick;
    sd.user_data = st;
    rmj_result sr = host->register_system(host, &sd);
    if (!rmj_result_is_ok(sr)) {
        host->alloc->free(host->alloc->user_data, st, sizeof(*st), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SCRIPT);
        return sr;
    }

    *out_state = st;
    return RMJ_OK;
}

static void mod_v2_on_unload(rmj_module_host* host, void* state) {
    mod_v2_state* st = (mod_v2_state*)state;
    if (st) {
        host->alloc->free(host->alloc->user_data, st, sizeof(*st), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SCRIPT);
    }
}

typedef struct mod_v1_blob {
    rmj_u32 counter;
    rmj_f32 accum;
} mod_v1_blob;

typedef struct mod_v2_blob {
    rmj_u32 counter;
    rmj_f32 accum;
    rmj_u32 migrated_from;
} mod_v2_blob;

static rmj_result mod_v2_save(const void* state, const rmj_allocator* alloc,
                              rmj_u8** out_buf, rmj_usize* out_size, rmj_u32* out_ver) {
    const mod_v2_state* st = (const mod_v2_state*)state;
    mod_v2_blob* b = (mod_v2_blob*)alloc->alloc(
        alloc->user_data, sizeof(*b), _Alignof(mod_v2_blob), RMJ_ALLOC_SCRATCH, RMJ_MEM_SCRIPT);
    if (!b) return RMJ_ERR_OUT_OF_MEMORY;
    b->counter = st->counter;
    b->accum = st->accum;
    b->migrated_from = st->migrated_from;
    *out_buf = (rmj_u8*)b;
    *out_size = sizeof(*b);
    *out_ver = 2U;
    return RMJ_OK;
}

static rmj_result mod_v2_restore(void* state, const rmj_u8* buf, rmj_usize size, rmj_u32 ver) {
    mod_v2_state* st = (mod_v2_state*)state;
    if (ver == 1U && size == sizeof(mod_v1_blob)) {
        mod_v1_blob b1;
        memcpy(&b1, buf, sizeof(b1));
        st->counter = b1.counter;
        st->accum = b1.accum;
        st->migrated_from = 1U;
        return RMJ_OK;
    }
    if (ver == 2U && size == sizeof(mod_v2_blob)) {
        mod_v2_blob b2;
        memcpy(&b2, buf, sizeof(b2));
        st->counter = b2.counter;
        st->accum = b2.accum;
        st->migrated_from = b2.migrated_from;
        return RMJ_OK;
    }
    return RMJ_ERR_CORRUPT_DATA;
}

static const rmj_gameplay_module_api k_api_v2 = {
    .struct_size = sizeof(rmj_gameplay_module_api),
    .abi_version = RMJ_GAMEPLAY_MODULE_ABI_VERSION,
    .module_version = 2U,
    .module_id = 100ULL,
    .module_name = "test_gameplay",
    .on_load = mod_v2_on_load,
    .on_unload = mod_v2_on_unload,
    .save_state = mod_v2_save,
    .restore_state = mod_v2_restore
};

RMJ_API const rmj_gameplay_module_api* rmj_gameplay_module_get_abi(void);
RMJ_API const rmj_gameplay_module_api* rmj_gameplay_module_get_abi(void) {
    return &k_api_v2;
}
