#include "ramanuj/module/module_hotreload.h"
#include "ramanuj/core/log.h"
#include "ramanuj/core/platform.h"

#include <stdio.h>
#include <string.h>

#define RMJ_MOD_PATH_CAP 512U
#define RMJ_MOD_MAX_SO_BYTES (64U * 1024U * 1024U)

typedef struct mod_slot {
    bool                           active;
    rmj_handle                     handle;
    rmj_dynlib                     lib;
    const rmj_gameplay_module_api* api;
    void*                          state;
    rmj_module_host                host;
    char                           name[RMJ_MODULE_MAX_NAME_LEN];
    char                           shadow_path[RMJ_MOD_PATH_CAP];
    rmj_u32                        reload_gen;
    rmj_u32                        reload_count;
    rmj_u32                        failed_reload_count;
    char                           tracked_sys[RMJ_MODULE_MAX_TRACKED_SYSTEMS][RMJ_MODULE_MAX_NAME_LEN];
    rmj_u32                        tracked_sys_count;
    bool                           has_fence;
    rmj_job_fence                  job_fence;
} mod_slot;

struct rmj_module_registry {
    const rmj_allocator*  alloc;
    rmj_runtime*          runtime;
    rmj_reflect_registry* reflect;
    char                  staging_dir[RMJ_MOD_PATH_CAP];
    rmj_u32               max_modules;
    rmj_u64               global_copy_seq;
    rmj_module_drain_fn   drain_fn;
    void*                 drain_user_data;
    rmj_handle_pool       handles;
    mod_slot*             slots;
};

static rmj_result host_register_system(rmj_module_host* host, const rmj_system_desc* desc) {
    if (!host || !host->internal_ctx || !desc || !desc->name || !desc->name[0]) {
        return RMJ_ERR_INVALID_ARG;
    }
    mod_slot* slot = (mod_slot*)host->internal_ctx;
    if (strlen(desc->name) >= RMJ_MODULE_MAX_NAME_LEN) return RMJ_ERR_INVALID_ARG;
    if (slot->tracked_sys_count >= RMJ_MODULE_MAX_TRACKED_SYSTEMS) return RMJ_ERR_CAPACITY;
    for (rmj_u32 i = 0U; i < slot->tracked_sys_count; ++i) {
        if (strcmp(slot->tracked_sys[i], desc->name) == 0) return RMJ_ERR_INVALID_STATE;
    }

    rmj_result r = rmj_runtime_register_system(host->runtime, desc);
    if (!rmj_result_is_ok(r)) return r;

    rmj_usize nlen = strlen(desc->name);
    memcpy(slot->tracked_sys[slot->tracked_sys_count], desc->name, nlen + 1U);
    slot->tracked_sys_count++;
    return RMJ_OK;
}

static rmj_result host_unregister_system(rmj_module_host* host, const char* name) {
    if (!host || !host->internal_ctx || !name || !name[0]) return RMJ_ERR_INVALID_ARG;
    mod_slot* slot = (mod_slot*)host->internal_ctx;
    rmj_result r = rmj_runtime_unregister_system(host->runtime, name);
    for (rmj_u32 i = 0U; i < slot->tracked_sys_count; ++i) {
        if (strcmp(slot->tracked_sys[i], name) == 0) {
            for (rmj_u32 j = i + 1U; j < slot->tracked_sys_count; ++j) {
                memcpy(slot->tracked_sys[j - 1U], slot->tracked_sys[j], RMJ_MODULE_MAX_NAME_LEN);
            }
            slot->tracked_sys_count--;
            break;
        }
    }
    return r;
}

static rmj_result host_register_type(rmj_module_host* host, const rmj_type_desc* desc, rmj_type_id* out_id) {
    if (!host || !host->reflect || !desc) return RMJ_ERR_INVALID_ARG;
    rmj_type_desc copy = *desc;
    copy.module_id = host->module_id;
    return rmj_reflect_register(host->reflect, &copy, out_id);
}

static rmj_result host_register_enum(rmj_module_host* host, const rmj_enum_desc* desc, rmj_type_id* out_id) {
    if (!host || !host->reflect || !desc) return RMJ_ERR_INVALID_ARG;
    rmj_enum_desc copy = *desc;
    copy.module_id = host->module_id;
    return rmj_reflect_register_enum(host->reflect, &copy, out_id);
}

static void init_host_view(rmj_module_registry* reg, mod_slot* slot, rmj_module_id mod_id) {
    memset(&slot->host, 0, sizeof(slot->host));
    slot->host.module_id = mod_id;
    slot->host.runtime = reg->runtime;
    slot->host.reflect = reg->reflect;
    slot->host.alloc = reg->alloc;
    slot->host.internal_ctx = slot;
    slot->host.register_system = host_register_system;
    slot->host.unregister_system = host_unregister_system;
    slot->host.register_type = host_register_type;
    slot->host.register_enum = host_register_enum;
}

static void cleanup_slot_registrations(rmj_module_registry* reg, mod_slot* slot) {
    for (rmj_u32 i = 0U; i < slot->tracked_sys_count; ++i) {
        (void)rmj_runtime_unregister_system(reg->runtime, slot->tracked_sys[i]);
    }
    slot->tracked_sys_count = 0U;
    if (reg->reflect && slot->host.module_id > RMJ_MODULE_ENGINE) {
        (void)rmj_reflect_unregister_module(reg->reflect, slot->host.module_id);
    }
}

static void drain_slot_jobs(rmj_module_registry* reg, mod_slot* slot) {
    if (slot->has_fence) {
        rmj_job_system* js = rmj_runtime_jobs(reg->runtime);
        if (js) {
            (void)rmj_job_cancel(js, slot->job_fence);
            (void)rmj_job_wait(js, slot->job_fence);
        }
        slot->has_fence = false;
    }
    if (reg->drain_fn && slot->host.module_id > RMJ_MODULE_ENGINE) {
        reg->drain_fn(reg->drain_user_data, slot->host.module_id);
    }
}

static rmj_result shadow_copy_and_open(rmj_module_registry* reg,
                                       const char* so_path,
                                       rmj_u64 seq,
                                       char out_shadow[RMJ_MOD_PATH_CAP],
                                       rmj_dynlib* out_lib,
                                       const rmj_gameplay_module_api** out_api) {
    out_shadow[0] = '\0';
    out_lib->handle = NULL;
    *out_api = NULL;

    rmj_u8* bytes = NULL;
    rmj_usize size = 0U;
    rmj_result r = rmj_platform_read_file_all(so_path, RMJ_MOD_MAX_SO_BYTES, &bytes, &size);
    if (!rmj_result_is_ok(r)) return r;

    int n = snprintf(out_shadow, RMJ_MOD_PATH_CAP, "%s/rmj_mod_%llu.so",
                     reg->staging_dir, (unsigned long long)seq);
    if (n <= 0 || (rmj_usize)n >= RMJ_MOD_PATH_CAP) {
        rmj_free_aligned(reg->alloc, bytes, size, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        out_shadow[0] = '\0';
        return RMJ_ERR_CAPACITY;
    }

    r = rmj_platform_write_file_atomic(out_shadow, bytes, size);
    rmj_free_aligned(reg->alloc, bytes, size, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    if (!rmj_result_is_ok(r)) {
        out_shadow[0] = '\0';
        return r;
    }

    r = rmj_dynlib_open(out_shadow, out_lib);
    if (!rmj_result_is_ok(r)) {
        (void)remove(out_shadow);
        out_shadow[0] = '\0';
        return r;
    }

    void* sym = rmj_dynlib_symbol(*out_lib, RMJ_GAMEPLAY_MODULE_ENTRY_SYMBOL);
    if (!sym) {
        RMJ_LOGE("module", "Missing entry symbol '%s' in %s", RMJ_GAMEPLAY_MODULE_ENTRY_SYMBOL, so_path);
        rmj_dynlib_close(out_lib);
        (void)remove(out_shadow);
        out_shadow[0] = '\0';
        return RMJ_ERR_CAPABILITY_MISSING;
    }

    /* Strict ISO C11 object-to-function pointer cast via memcpy */
    rmj_gameplay_module_entry_fn entry = NULL;
    memcpy(&entry, &sym, sizeof(entry));
    const rmj_gameplay_module_api* api = entry();
    if (!api || api->struct_size < sizeof(rmj_gameplay_module_api)) {
        rmj_dynlib_close(out_lib);
        (void)remove(out_shadow);
        out_shadow[0] = '\0';
        return RMJ_ERR_CORRUPT_DATA;
    }
    if (api->abi_version != RMJ_GAMEPLAY_MODULE_ABI_VERSION) {
        RMJ_LOGE("module", "ABI mismatch in %s (got=%u expected=%u)",
                 so_path, api->abi_version, RMJ_GAMEPLAY_MODULE_ABI_VERSION);
        rmj_dynlib_close(out_lib);
        (void)remove(out_shadow);
        out_shadow[0] = '\0';
        return RMJ_ERR_UNSUPPORTED_VERSION;
    }
    if (api->module_id <= RMJ_MODULE_ENGINE || !api->module_name || !api->module_name[0] ||
        strlen(api->module_name) >= RMJ_MODULE_MAX_NAME_LEN || !api->on_load || !api->on_unload) {
        rmj_dynlib_close(out_lib);
        (void)remove(out_shadow);
        out_shadow[0] = '\0';
        return RMJ_ERR_INVALID_ARG;
    }

    *out_api = api;
    return RMJ_OK;
}

rmj_result rmj_module_registry_create(const rmj_module_registry_desc* desc,
                                      rmj_module_registry** out_reg) {
    if (!desc || !out_reg || desc->struct_size < sizeof(rmj_module_registry_desc) ||
        !desc->runtime || !desc->staging_dir || !desc->staging_dir[0]) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (strlen(desc->staging_dir) >= RMJ_MOD_PATH_CAP - 32U) return RMJ_ERR_INVALID_ARG;
    *out_reg = NULL;

    rmj_result mr = rmj_platform_mkdir_p(desc->staging_dir);
    if (!rmj_result_is_ok(mr)) return mr;

    rmj_u32 max_m = desc->max_modules ? desc->max_modules : 32U;
    if (max_m > 1024U) return RMJ_ERR_CAPACITY;
    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();

    rmj_usize sb = 0U;
    if (!rmj_mul_size_checked((rmj_usize)max_m, sizeof(mod_slot), &sb)) return RMJ_ERR_CAPACITY;

    rmj_module_registry* reg = (rmj_module_registry*)rmj_alloc_aligned(
        a, sizeof(*reg), _Alignof(rmj_module_registry), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SCRIPT);
    if (!reg) return RMJ_ERR_OUT_OF_MEMORY;
    memset(reg, 0, sizeof(*reg));
    reg->alloc = a;
    reg->runtime = desc->runtime;
    reg->reflect = desc->reflect;
    reg->max_modules = max_m;
    reg->global_copy_seq = 1ULL;
    reg->drain_fn = desc->drain_fn;
    reg->drain_user_data = desc->drain_user_data;
    memcpy(reg->staging_dir, desc->staging_dir, strlen(desc->staging_dir) + 1U);

    reg->slots = (mod_slot*)rmj_alloc_aligned(
        a, sb, _Alignof(mod_slot), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SCRIPT);
    if (!reg->slots) {
        rmj_module_registry_destroy(reg);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(reg->slots, 0, sb);

    rmj_handle_pool_desc hpd = RMJ_DESC_INIT(rmj_handle_pool_desc);
    hpd.alloc = a;
    hpd.initial_capacity = max_m;
    hpd.tag = RMJ_MEM_SCRIPT;
    rmj_result hr = rmj_handle_pool_init(&reg->handles, &hpd);
    if (!rmj_result_is_ok(hr)) {
        rmj_module_registry_destroy(reg);
        return hr;
    }

    *out_reg = reg;
    return RMJ_OK;
}

static void unload_slot_internal(rmj_module_registry* reg, mod_slot* slot) {
    if (!slot->active) return;
    drain_slot_jobs(reg, slot);
    if (slot->api && slot->api->on_unload) {
        slot->api->on_unload(&slot->host, slot->state);
    }
    slot->state = NULL;
    cleanup_slot_registrations(reg, slot);
    rmj_dynlib_close(&slot->lib);
    if (slot->shadow_path[0]) {
        (void)remove(slot->shadow_path);
        slot->shadow_path[0] = '\0';
    }
    slot->api = NULL;
    slot->active = false;
}

void rmj_module_registry_destroy(rmj_module_registry* reg) {
    if (!reg) return;
    if (reg->slots) {
        for (rmj_u32 i = 0U; i < reg->max_modules; ++i) {
            if (reg->slots[i].active) unload_slot_internal(reg, &reg->slots[i]);
        }
        rmj_free_aligned(reg->alloc, reg->slots, sizeof(mod_slot) * (rmj_usize)reg->max_modules,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_SCRIPT);
    }
    rmj_handle_pool_destroy(&reg->handles);
    rmj_free_aligned(reg->alloc, reg, sizeof(*reg), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SCRIPT);
}

rmj_result rmj_module_load(rmj_module_registry* reg, const char* so_path, rmj_module_h* out_handle) {
    if (!reg || !so_path || !so_path[0] || !out_handle) return RMJ_ERR_INVALID_ARG;
    *out_handle = RMJ_MODULE_H_INVALID;

    char shadow[RMJ_MOD_PATH_CAP];
    rmj_dynlib lib = { NULL };
    const rmj_gameplay_module_api* api = NULL;
    rmj_result r = shadow_copy_and_open(reg, so_path, reg->global_copy_seq++, shadow, &lib, &api);
    if (!rmj_result_is_ok(r)) return r;

    /* Reject duplicate module_id already loaded */
    for (rmj_u32 i = 0U; i < reg->max_modules; ++i) {
        if (reg->slots[i].active && reg->slots[i].host.module_id == api->module_id) {
            rmj_dynlib_close(&lib);
            (void)remove(shadow);
            return RMJ_ERR_INVALID_STATE;
        }
    }

    rmj_handle h;
    r = rmj_handle_pool_alloc(&reg->handles, &h);
    if (!rmj_result_is_ok(r) || h.index >= reg->max_modules) {
        if (rmj_result_is_ok(r)) (void)rmj_handle_pool_free(&reg->handles, h);
        rmj_dynlib_close(&lib);
        (void)remove(shadow);
        return rmj_result_is_ok(r) ? RMJ_ERR_CAPACITY : r;
    }

    mod_slot* slot = &reg->slots[h.index];
    memset(slot, 0, sizeof(*slot));
    slot->handle = h;
    slot->lib = lib;
    slot->api = api;
    slot->reload_gen = 1U;
    memcpy(slot->name, api->module_name, strlen(api->module_name) + 1U);
    memcpy(slot->shadow_path, shadow, strlen(shadow) + 1U);
    init_host_view(reg, slot, api->module_id);
    slot->active = true;

    void* mod_state = NULL;
    r = api->on_load(&slot->host, &mod_state);
    if (!rmj_result_is_ok(r)) {
        cleanup_slot_registrations(reg, slot);
        rmj_dynlib_close(&slot->lib);
        (void)remove(slot->shadow_path);
        slot->active = false;
        (void)rmj_handle_pool_free(&reg->handles, h);
        return r;
    }
    slot->state = mod_state;
    out_handle->handle = h;
    return RMJ_OK;
}

rmj_result rmj_module_reload(rmj_module_registry* reg, rmj_module_h handle, const char* new_so_path) {
    if (!reg || !new_so_path || !new_so_path[0]) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&reg->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;

    mod_slot* slot = &reg->slots[handle.handle.index];
    rmj_module_id expected_id = slot->host.module_id;

    /* 1) Shadow-copy, dlopen, and validate ABI of the new module BEFORE touching the old one */
    char new_shadow[RMJ_MOD_PATH_CAP];
    rmj_dynlib new_lib = { NULL };
    const rmj_gameplay_module_api* new_api = NULL;
    rmj_result r = shadow_copy_and_open(reg, new_so_path, reg->global_copy_seq++, new_shadow, &new_lib, &new_api);
    if (!rmj_result_is_ok(r)) {
        slot->failed_reload_count++;
        return r;
    }
    if (new_api->module_id != expected_id) {
        rmj_dynlib_close(&new_lib);
        (void)remove(new_shadow);
        slot->failed_reload_count++;
        return RMJ_ERR_INVALID_ARG;
    }

    /* 2) Drain any in-flight jobs tied to the old module */
    drain_slot_jobs(reg, slot);

    /* 3) Snapshot old module state for migration / rollback */
    rmj_u8* saved_buf = NULL;
    rmj_usize saved_sz = 0U;
    rmj_u32 saved_ver = 0U;
    if (slot->api->save_state) {
        r = slot->api->save_state(slot->state, reg->alloc, &saved_buf, &saved_sz, &saved_ver);
        if (!rmj_result_is_ok(r)) {
            rmj_dynlib_close(&new_lib);
            (void)remove(new_shadow);
            slot->failed_reload_count++;
            return r;
        }
    }

    /* 4) Stash old module handles so we can roll back seamlessly if new on_load/restore_state fails */
    rmj_dynlib old_lib = slot->lib;
    const rmj_gameplay_module_api* old_api = slot->api;
    char old_shadow[RMJ_MOD_PATH_CAP];
    memcpy(old_shadow, slot->shadow_path, sizeof(old_shadow));

    /* 5) Tear down old instance + its tracked systems & reflected types */
    old_api->on_unload(&slot->host, slot->state);
    slot->state = NULL;
    cleanup_slot_registrations(reg, slot);

    /* 6) Activate new module & migrate state */
    slot->lib = new_lib;
    slot->api = new_api;
    memcpy(slot->shadow_path, new_shadow, sizeof(new_shadow));
    init_host_view(reg, slot, new_api->module_id);

    void* new_state = NULL;
    r = new_api->on_load(&slot->host, &new_state);
    if (rmj_result_is_ok(r) && saved_buf && new_api->restore_state) {
        r = new_api->restore_state(new_state, saved_buf, saved_sz, saved_ver);
        if (!rmj_result_is_ok(r)) {
            new_api->on_unload(&slot->host, new_state);
            new_state = NULL;
        }
    }

    if (!rmj_result_is_ok(r)) {
        /* ROLLBACK: unload failed new .so, restore old working .so + saved state */
        RMJ_LOGW("module", "Reload failed (%d) for '%s'; rolling back to previous image",
                 (int)r, slot->name);
        cleanup_slot_registrations(reg, slot);
        rmj_dynlib_close(&slot->lib);
        (void)remove(slot->shadow_path);

        slot->lib = old_lib;
        slot->api = old_api;
        memcpy(slot->shadow_path, old_shadow, sizeof(old_shadow));
        init_host_view(reg, slot, old_api->module_id);

        void* restored_old = NULL;
        rmj_result rr = old_api->on_load(&slot->host, &restored_old);
        if (rmj_result_is_ok(rr) && saved_buf && old_api->restore_state) {
            (void)old_api->restore_state(restored_old, saved_buf, saved_sz, saved_ver);
        }
        slot->state = restored_old;
        if (saved_buf) {
            rmj_free_aligned(reg->alloc, saved_buf, saved_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_SCRIPT);
        }
        slot->failed_reload_count++;
        return r;
    }

    /* 7) Commit: close old library image & remove old shadow file */
    slot->state = new_state;
    memcpy(slot->name, new_api->module_name, strlen(new_api->module_name) + 1U);
    slot->reload_gen++;
    slot->reload_count++;
    if (saved_buf) {
        rmj_free_aligned(reg->alloc, saved_buf, saved_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_SCRIPT);
    }
    rmj_dynlib_close(&old_lib);
    if (old_shadow[0]) (void)remove(old_shadow);
    return RMJ_OK;
}

rmj_result rmj_module_unload(rmj_module_registry* reg, rmj_module_h handle) {
    if (!reg) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&reg->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    unload_slot_internal(reg, &reg->slots[handle.handle.index]);
    return rmj_handle_pool_free(&reg->handles, handle.handle);
}

rmj_result rmj_module_get_info(const rmj_module_registry* reg,
                               rmj_module_h handle,
                               rmj_module_info* out_info) {
    if (!reg || !out_info) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&reg->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    const mod_slot* slot = &reg->slots[handle.handle.index];
    memset(out_info, 0, sizeof(*out_info));
    out_info->module_id = slot->host.module_id;
    out_info->module_version = slot->api ? slot->api->module_version : 0U;
    out_info->reload_generation = slot->reload_gen;
    out_info->registered_systems = slot->tracked_sys_count;
    out_info->reload_count = slot->reload_count;
    out_info->failed_reload_count = slot->failed_reload_count;
    memcpy(out_info->name, slot->name, sizeof(out_info->name));
    return RMJ_OK;
}

void* rmj_module_get_state(rmj_module_registry* reg, rmj_module_h handle) {
    if (!reg || !rmj_result_is_ok(rmj_handle_pool_validate(&reg->handles, handle.handle))) {
        return NULL;
    }
    return reg->slots[handle.handle.index].state;
}

rmj_result rmj_module_set_job_fence(rmj_module_registry* reg,
                                    rmj_module_h handle,
                                    rmj_job_fence fence) {
    if (!reg) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&reg->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    mod_slot* slot = &reg->slots[handle.handle.index];
    slot->job_fence = fence;
    slot->has_fence = true;
    return RMJ_OK;
}
