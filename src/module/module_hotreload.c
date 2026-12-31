#include "ramanuj/module/module_hotreload.h"
#include "ramanuj/core/log.h"
#include "ramanuj/core/platform.h"

#include <stdio.h>
#include <string.h>

#define RMJ_MOD_PATH_CAP     512U
#define RMJ_MOD_MAX_SO_BYTES (64U * 1024U * 1024U)

typedef struct mod_service_entry {
    char        name[RMJ_MODULE_MAX_NAME_LEN];
    rmj_u32     version;
    const void* vtable;
} mod_service_entry;

typedef struct mod_comp_entity_snap {
    rmj_entity entity;
    rmj_u8*    blob;
    rmj_usize  blob_size;
} mod_comp_entity_snap;

typedef struct mod_comp_snap {
    rmj_comp_id           comp_id;
    char                  type_name[RMJ_MODULE_MAX_NAME_LEN];
    mod_comp_entity_snap* items;
    rmj_u32               count;
} mod_comp_snap;

typedef struct mod_slot {
    rmj_module_registry*           owner_reg;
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
    rmj_result                     last_error;
    rmj_u64                        last_reload_ns;
    rmj_u64                        content_hash;
    rmj_module_id                  deps[RMJ_MODULE_MAX_DEPS];
    rmj_u32                        dep_count;

    char                           tracked_sys[RMJ_MODULE_MAX_TRACKED_SYSTEMS][RMJ_MODULE_MAX_NAME_LEN];
    rmj_u32                        tracked_sys_count;
    rmj_event_sub_h                tracked_subs[RMJ_MODULE_MAX_TRACKED_SUBS];
    rmj_u32                        tracked_sub_count;
    mod_service_entry              services[RMJ_MODULE_MAX_TRACKED_SERVICES];
    rmj_u32                        service_count;
    rmj_comp_id                    tracked_comps[RMJ_MODULE_MAX_TRACKED_COMPS];
    rmj_u32                        tracked_comp_count;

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

static const mod_slot* find_slot_by_id(const rmj_module_registry* reg, rmj_module_id id) {
    for (rmj_u32 i = 0U; i < reg->max_modules; ++i) {
        if (reg->slots[i].active && reg->slots[i].host.module_id == id) return &reg->slots[i];
    }
    return NULL;
}

static bool has_dependents(const rmj_module_registry* reg, rmj_module_id id) {
    for (rmj_u32 i = 0U; i < reg->max_modules; ++i) {
        const mod_slot* s = &reg->slots[i];
        if (!s->active || s->host.module_id == id) continue;
        for (rmj_u32 d = 0U; d < s->dep_count; ++d) {
            if (s->deps[d] == id) return true;
        }
    }
    return false;
}

static rmj_result host_register_system(rmj_module_host* host, const rmj_system_desc* desc) {
    if (!host || !host->internal_ctx || !desc || !desc->name || !desc->name[0]) return RMJ_ERR_INVALID_ARG;
    mod_slot* slot = (mod_slot*)host->internal_ctx;
    if (strlen(desc->name) >= RMJ_MODULE_MAX_NAME_LEN) return RMJ_ERR_INVALID_ARG;
    if (slot->tracked_sys_count >= RMJ_MODULE_MAX_TRACKED_SYSTEMS) return RMJ_ERR_CAPACITY;
    for (rmj_u32 i = 0U; i < slot->tracked_sys_count; ++i) {
        if (strcmp(slot->tracked_sys[i], desc->name) == 0) return RMJ_ERR_INVALID_STATE;
    }
    rmj_result r = rmj_runtime_register_system(host->runtime, desc);
    if (!rmj_result_is_ok(r)) return r;
    memcpy(slot->tracked_sys[slot->tracked_sys_count], desc->name, strlen(desc->name) + 1U);
    slot->tracked_sys_count++;
    return RMJ_OK;
}

static rmj_result host_unregister_system(rmj_module_host* host, const char* name) {
    if (!host || !host->internal_ctx || !name || !name[0]) return RMJ_ERR_INVALID_ARG;
    mod_slot* slot = (mod_slot*)host->internal_ctx;
    rmj_result r = rmj_runtime_unregister_system(host->runtime, name);
    if (!rmj_result_is_ok(r)) return r;
    for (rmj_u32 i = 0U; i < slot->tracked_sys_count; ++i) {
        if (strcmp(slot->tracked_sys[i], name) == 0) {
            for (rmj_u32 j = i + 1U; j < slot->tracked_sys_count; ++j) {
                memcpy(slot->tracked_sys[j - 1U], slot->tracked_sys[j], RMJ_MODULE_MAX_NAME_LEN);
            }
            slot->tracked_sys_count--;
            break;
        }
    }
    return RMJ_OK;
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

static rmj_result host_subscribe_event(rmj_module_host* host, rmj_u32 event_type, rmj_u32 phase,
                                       rmj_event_handler_fn handler, void* user_data,
                                       rmj_event_sub_h* out_sub) {
    if (!host || !host->internal_ctx || !out_sub) return RMJ_ERR_INVALID_ARG;
    mod_slot* slot = (mod_slot*)host->internal_ctx;
    if (slot->tracked_sub_count >= RMJ_MODULE_MAX_TRACKED_SUBS) return RMJ_ERR_CAPACITY;
    rmj_event_bus* bus = rmj_runtime_events(host->runtime);
    if (!bus) return RMJ_ERR_INVALID_STATE;
    rmj_result r = rmj_event_subscribe(bus, event_type, phase, handler, user_data, out_sub);
    if (!rmj_result_is_ok(r)) return r;
    slot->tracked_subs[slot->tracked_sub_count++] = *out_sub;
    return RMJ_OK;
}

static rmj_result host_unsubscribe_event(rmj_module_host* host, rmj_event_sub_h sub) {
    if (!host || !host->internal_ctx) return RMJ_ERR_INVALID_ARG;
    mod_slot* slot = (mod_slot*)host->internal_ctx;
    rmj_event_bus* bus = rmj_runtime_events(host->runtime);
    if (!bus) return RMJ_ERR_INVALID_STATE;
    rmj_result r = rmj_event_unsubscribe(bus, sub);
    if (!rmj_result_is_ok(r)) return r;
    for (rmj_u32 i = 0U; i < slot->tracked_sub_count; ++i) {
        if (slot->tracked_subs[i].handle.index == sub.handle.index &&
            slot->tracked_subs[i].handle.generation == sub.handle.generation) {
            slot->tracked_subs[i] = slot->tracked_subs[--slot->tracked_sub_count];
            break;
        }
    }
    return RMJ_OK;
}

static rmj_result host_register_service(rmj_module_host* host, const char* name,
                                        rmj_u32 version, const void* vtable) {
    if (!host || !host->internal_ctx || !name || !name[0] || !vtable ||
        strlen(name) >= RMJ_MODULE_MAX_NAME_LEN) {
        return RMJ_ERR_INVALID_ARG;
    }
    mod_slot* slot = (mod_slot*)host->internal_ctx;
    for (rmj_u32 i = 0U; i < slot->service_count; ++i) {
        if (strcmp(slot->services[i].name, name) == 0) {
            slot->services[i].version = version;
            slot->services[i].vtable = vtable;
            return RMJ_OK;
        }
    }
    if (slot->service_count >= RMJ_MODULE_MAX_TRACKED_SERVICES) return RMJ_ERR_CAPACITY;
    mod_service_entry* se = &slot->services[slot->service_count++];
    memcpy(se->name, name, strlen(name) + 1U);
    se->version = version;
    se->vtable = vtable;
    return RMJ_OK;
}

static const void* host_get_service(rmj_module_host* host, const char* name,
                                    rmj_u32 min_version, rmj_u32* out_version) {
    if (!host || !host->internal_ctx || !name || !name[0]) return NULL;
    const mod_slot* self = (const mod_slot*)host->internal_ctx;
    return rmj_module_find_service(self->owner_reg, name, min_version, out_version);
}

static rmj_result host_track_ecs_component(rmj_module_host* host, rmj_comp_id comp_id) {
    if (!host || !host->internal_ctx || !host->reflect) return RMJ_ERR_INVALID_ARG;
    mod_slot* slot = (mod_slot*)host->internal_ctx;
    rmj_ecs_world* ecs = rmj_runtime_ecs(host->runtime);
    if (!ecs || comp_id >= rmj_ecs_component_count(ecs)) return RMJ_ERR_INVALID_ARG;
    if (rmj_ecs_component_reflect_type(ecs, comp_id) == RMJ_TYPE_ID_INVALID) return RMJ_ERR_INVALID_ARG;
    for (rmj_u32 i = 0U; i < slot->tracked_comp_count; ++i) {
        if (slot->tracked_comps[i] == comp_id) return RMJ_OK;
    }
    if (slot->tracked_comp_count >= RMJ_MODULE_MAX_TRACKED_COMPS) return RMJ_ERR_CAPACITY;
    slot->tracked_comps[slot->tracked_comp_count++] = comp_id;
    return RMJ_OK;
}

static void init_host_view(rmj_module_registry* reg, mod_slot* slot, rmj_module_id mod_id) {
    slot->owner_reg = reg;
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
    slot->host.subscribe_event = host_subscribe_event;
    slot->host.unsubscribe_event = host_unsubscribe_event;
    slot->host.register_service = host_register_service;
    slot->host.get_service = host_get_service;
    slot->host.track_ecs_component = host_track_ecs_component;
}

static rmj_result cleanup_slot_registrations(rmj_module_registry* reg, mod_slot* slot) {
    /* Refuse any partial teardown while stepping or while another module references reflected types */
    if (rmj_runtime_is_in_step(reg->runtime)) {
        RMJ_LOGE("module", "cleanup blocked while runtime is stepping for '%s'", slot->name);
        return RMJ_ERR_INVALID_STATE;
    }
    if (reg->reflect && slot->host.module_id > RMJ_MODULE_ENGINE &&
        rmj_reflect_module_has_dependents(reg->reflect, slot->host.module_id)) {
        RMJ_LOGE("module", "reflect_unregister_module blocked by live dependents for '%s'", slot->name);
        return RMJ_ERR_INVALID_STATE;
    }
    rmj_result first_err = RMJ_OK;
    rmj_event_bus* bus = rmj_runtime_events(reg->runtime);
    if (bus) {
        rmj_u32 kept_subs = 0U;
        for (rmj_u32 i = 0U; i < slot->tracked_sub_count; ++i) {
            rmj_result r = rmj_event_unsubscribe(bus, slot->tracked_subs[i]);
            if (!rmj_result_is_ok(r) && r != RMJ_ERR_STALE_HANDLE) {
                RMJ_LOGE("module", "event_unsubscribe failed (%d) for '%s'", (int)r, slot->name);
                slot->tracked_subs[kept_subs++] = slot->tracked_subs[i];
                if (rmj_result_is_ok(first_err)) first_err = r;
            }
        }
        slot->tracked_sub_count = kept_subs;
    } else {
        slot->tracked_sub_count = 0U;
    }
    rmj_u32 kept_sys = 0U;
    for (rmj_u32 i = 0U; i < slot->tracked_sys_count; ++i) {
        rmj_result r = rmj_runtime_unregister_system(reg->runtime, slot->tracked_sys[i]);
        if (!rmj_result_is_ok(r)) {
            RMJ_LOGE("module", "unregister_system failed (%d) for '%s'", (int)r, slot->name);
            if (kept_sys != i) {
                memcpy(slot->tracked_sys[kept_sys], slot->tracked_sys[i], RMJ_MODULE_MAX_NAME_LEN);
            }
            kept_sys++;
            if (rmj_result_is_ok(first_err)) first_err = r;
        }
    }
    slot->tracked_sys_count = kept_sys;
    if (reg->reflect && slot->host.module_id > RMJ_MODULE_ENGINE) {
        rmj_u32 expected = rmj_reflect_module_entry_count(reg->reflect, slot->host.module_id);
        rmj_u32 removed = rmj_reflect_unregister_module(reg->reflect, slot->host.module_id);
        rmj_u32 remaining = rmj_reflect_module_entry_count(reg->reflect, slot->host.module_id);
        if (removed != expected || remaining != 0U) {
            RMJ_LOGE("module", "reflect_unregister_module incomplete for '%s' (expected=%u removed=%u remaining=%u)",
                     slot->name, expected, removed, remaining);
            if (rmj_result_is_ok(first_err)) first_err = RMJ_ERR_INVALID_STATE;
        }
    }
    if (rmj_result_is_ok(first_err)) {
        slot->service_count = 0U;
    }
    return first_err;
}

static void drain_slot_jobs(rmj_module_registry* reg, mod_slot* slot) {
    if (slot->has_fence) {
        rmj_job_system* js = rmj_runtime_jobs(reg->runtime);
        if (js) {
            rmj_result cr = rmj_job_cancel(js, slot->job_fence);
            if (!rmj_result_is_ok(cr)) {
                RMJ_LOGW("module", "job_cancel failed (%d) for '%s'", (int)cr, slot->name);
            }
            rmj_result wr = rmj_job_wait(js, slot->job_fence);
            if (!rmj_result_is_ok(wr)) {
                RMJ_LOGW("module", "job_wait failed (%d) for '%s'", (int)wr, slot->name);
            }
        }
        slot->has_fence = false;
    }
    if (reg->drain_fn && slot->host.module_id > RMJ_MODULE_ENGINE) {
        reg->drain_fn(reg->drain_user_data, slot->host.module_id);
    }
}

static void free_comp_snaps(const rmj_allocator* a, mod_comp_snap* snaps, rmj_u32 count) {
    if (!snaps) return;
    for (rmj_u32 i = 0U; i < count; ++i) {
        for (rmj_u32 j = 0U; j < snaps[i].count; ++j) {
            if (snaps[i].items[j].blob) {
                rmj_free_aligned(a, snaps[i].items[j].blob, snaps[i].items[j].blob_size,
                                 RMJ_ALLOC_SCRATCH, RMJ_MEM_SERIALIZATION);
            }
        }
        if (snaps[i].items && snaps[i].count > 0U) {
            rmj_free_aligned(a, snaps[i].items, sizeof(mod_comp_entity_snap) * (rmj_usize)snaps[i].count,
                             RMJ_ALLOC_SCRATCH, RMJ_MEM_SCRIPT);
        }
    }
}

static rmj_result capture_comp_snaps(rmj_module_registry* reg, const mod_slot* slot,
                                     mod_comp_snap out_snaps[RMJ_MODULE_MAX_TRACKED_COMPS],
                                     rmj_u32* out_count) {
    *out_count = 0U;
    if (!reg->reflect || slot->tracked_comp_count == 0U) return RMJ_OK;
    rmj_ecs_world* ecs = rmj_runtime_ecs(reg->runtime);
    if (!ecs) return RMJ_OK;

    rmj_reflect_serde_opts opts = { .required_flags = RMJ_FIELD_FLAG_SERIALIZE };
    for (rmj_u32 ci = 0U; ci < slot->tracked_comp_count; ++ci) {
        rmj_comp_id cid = slot->tracked_comps[ci];
        rmj_type_id tid = (rmj_type_id)rmj_ecs_component_reflect_type(ecs, cid);
        const rmj_type_desc* td = rmj_reflect_find_by_id(reg->reflect, tid);
        if (!td || !td->name) {
            free_comp_snaps(reg->alloc, out_snaps, *out_count);
            *out_count = 0U;
            return RMJ_ERR_NOT_FOUND;
        }
        if (strlen(td->name) >= RMJ_MODULE_MAX_NAME_LEN) {
            free_comp_snaps(reg->alloc, out_snaps, *out_count);
            *out_count = 0U;
            return RMJ_ERR_CAPACITY;
        }

        rmj_u32 n = rmj_ecs_pool_count(ecs, cid);
        mod_comp_snap* cs = &out_snaps[*out_count];
        memset(cs, 0, sizeof(*cs));
        cs->comp_id = cid;
        memcpy(cs->type_name, td->name, strlen(td->name) + 1U);
        if (n > 0U) {
            cs->items = (mod_comp_entity_snap*)rmj_alloc_aligned(
                reg->alloc, sizeof(mod_comp_entity_snap) * (rmj_usize)n,
                _Alignof(mod_comp_entity_snap), RMJ_ALLOC_SCRATCH, RMJ_MEM_SCRIPT);
            if (!cs->items) {
                free_comp_snaps(reg->alloc, out_snaps, *out_count);
                *out_count = 0U;
                return RMJ_ERR_OUT_OF_MEMORY;
            }
            memset(cs->items, 0, sizeof(mod_comp_entity_snap) * (rmj_usize)n);
            cs->count = n;
            for (rmj_u32 j = 0U; j < n; ++j) {
                rmj_entity e = rmj_ecs_pool_entity_at(ecs, cid, j);
                const void* data = rmj_ecs_get_const(ecs, e, cid);
                cs->items[j].entity = e;
                rmj_result sr = rmj_reflect_pack_binary(reg->reflect, reg->alloc, tid, data, &opts,
                                                        &cs->items[j].blob, &cs->items[j].blob_size);
                if (!rmj_result_is_ok(sr)) {
                    (*out_count)++;
                    free_comp_snaps(reg->alloc, out_snaps, *out_count);
                    *out_count = 0U;
                    return sr;
                }
            }
        }
        (*out_count)++;
    }
    return RMJ_OK;
}

static rmj_result restore_comp_snaps(rmj_module_registry* reg,
                                     const mod_comp_snap* snaps,
                                     rmj_u32 count) {
    if (!reg->reflect || count == 0U) return RMJ_OK;
    rmj_ecs_world* ecs = rmj_runtime_ecs(reg->runtime);
    if (!ecs) return RMJ_OK;

    rmj_reflect_serde_opts opts = { .required_flags = RMJ_FIELD_FLAG_SERIALIZE };
    for (rmj_u32 i = 0U; i < count; ++i) {
        const mod_comp_snap* cs = &snaps[i];
        const rmj_type_desc* td = rmj_reflect_find_by_name(reg->reflect, cs->type_name);
        if (!td) return RMJ_ERR_NOT_FOUND;
        rmj_type_id tid = rmj_hash_cstr_64(td->name);
        for (rmj_u32 j = 0U; j < cs->count; ++j) {
            void* dst = rmj_ecs_get(ecs, cs->items[j].entity, cs->comp_id);
            if (!dst || !cs->items[j].blob) continue;
            if (td->destruct) {
                td->destruct(dst);
                rmj_result cr = rmj_reflect_construct_default(reg->reflect, tid, dst);
                if (!rmj_result_is_ok(cr)) return cr;
            }
            rmj_result dr = rmj_reflect_unpack_binary(reg->reflect, tid, dst, &opts,
                                                      cs->items[j].blob, cs->items[j].blob_size);
            if (!rmj_result_is_ok(dr)) return dr;
        }
    }
    return RMJ_OK;
}

static rmj_result shadow_copy_and_open(rmj_module_registry* reg,
                                       const char* so_path,
                                       rmj_u64 seq,
                                       char out_shadow[RMJ_MOD_PATH_CAP],
                                       rmj_dynlib* out_lib,
                                       const rmj_gameplay_module_api** out_api,
                                       rmj_u64* out_hash) {
    out_shadow[0] = '\0';
    out_lib->handle = NULL;
    *out_api = NULL;
    if (out_hash) *out_hash = 0ULL;

    rmj_u8* bytes = NULL;
    rmj_usize size = 0U;
    rmj_result r = rmj_platform_read_file_all(so_path, RMJ_MOD_MAX_SO_BYTES, &bytes, &size);
    if (!rmj_result_is_ok(r)) return r;
    if (!bytes || size == 0U) {
        if (bytes) rmj_free_aligned(NULL, bytes, size, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        return RMJ_ERR_CORRUPT_DATA;
    }
    if (out_hash) *out_hash = rmj_hash_fnv1a_64(bytes, size);

    int n = snprintf(out_shadow, RMJ_MOD_PATH_CAP, "%s/rmj_mod_%llu.so",
                     reg->staging_dir, (unsigned long long)seq);
    if (n <= 0 || (rmj_usize)n >= RMJ_MOD_PATH_CAP) {
        rmj_free_aligned(NULL, bytes, size, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        out_shadow[0] = '\0';
        return RMJ_ERR_CAPACITY;
    }

    r = rmj_platform_write_file_atomic(out_shadow, bytes, size);
    rmj_free_aligned(NULL, bytes, size, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    if (!rmj_result_is_ok(r)) { out_shadow[0] = '\0'; return r; }

    r = rmj_dynlib_open(out_shadow, out_lib);
    if (!rmj_result_is_ok(r)) { (void)remove(out_shadow); out_shadow[0] = '\0'; return r; }

    void* sym = rmj_dynlib_symbol(*out_lib, RMJ_GAMEPLAY_MODULE_ENTRY_SYMBOL);
    if (!sym) {
        rmj_dynlib_close(out_lib);
        (void)remove(out_shadow);
        out_shadow[0] = '\0';
        return RMJ_ERR_CAPABILITY_MISSING;
    }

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
        strlen(api->module_name) >= RMJ_MODULE_MAX_NAME_LEN || !api->on_load || !api->on_unload ||
        api->dependency_count > RMJ_MODULE_MAX_DEPS ||
        (api->dependency_count > 0U && !api->dependencies)) {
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
        !desc->runtime || !desc->staging_dir || !desc->staging_dir[0] ||
        strlen(desc->staging_dir) >= RMJ_MOD_PATH_CAP - 32U) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_reg = NULL;
    rmj_result mr = rmj_platform_mkdir_p(desc->staging_dir);
    if (!rmj_result_is_ok(mr)) return mr;

    rmj_u32 max_m = desc->max_modules ? desc->max_modules : 32U;
    if (max_m > 1024U) return RMJ_ERR_CAPACITY;
    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_usize sb = sizeof(mod_slot) * (rmj_usize)max_m;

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

    reg->slots = (mod_slot*)rmj_alloc_aligned(a, sb, _Alignof(mod_slot), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SCRIPT);
    if (!reg->slots) { rmj_module_registry_destroy(reg); return RMJ_ERR_OUT_OF_MEMORY; }
    memset(reg->slots, 0, sb);

    rmj_handle_pool_desc hpd = RMJ_DESC_INIT(rmj_handle_pool_desc);
    hpd.alloc = a; hpd.initial_capacity = max_m; hpd.tag = RMJ_MEM_SCRIPT;
    rmj_result hr = rmj_handle_pool_init(&reg->handles, &hpd);
    if (!rmj_result_is_ok(hr)) { rmj_module_registry_destroy(reg); return hr; }
    *out_reg = reg;
    return RMJ_OK;
}

static rmj_result unload_slot_internal(rmj_module_registry* reg, mod_slot* slot) {
    if (!slot->active) return RMJ_OK;
    drain_slot_jobs(reg, slot);
    rmj_result cr = cleanup_slot_registrations(reg, slot);
    if (!rmj_result_is_ok(cr)) {
        slot->last_error = cr;
        RMJ_LOGE("module", "Aborting unload for '%s' because cleanup failed (%d); keeping slot active & mapped",
                 slot->name, (int)cr);
        return cr;
    }
    drain_slot_jobs(reg, slot);
    if (slot->api && slot->api->on_unload) slot->api->on_unload(&slot->host, slot->state);
    slot->state = NULL;
    rmj_dynlib_close(&slot->lib);
    if (slot->shadow_path[0]) { (void)remove(slot->shadow_path); slot->shadow_path[0] = '\0'; }
    slot->api = NULL;
    slot->active = false;
    return RMJ_OK;
}

rmj_result rmj_module_registry_try_destroy(rmj_module_registry* reg) {
    if (!reg) return RMJ_OK;
    bool any_stuck = false;
    if (reg->slots) {
        /* Unload dependents before dependencies (multi-pass reverse tear-down) */
        for (rmj_u32 pass = 0U; pass < reg->max_modules; ++pass) {
            bool any = false;
            for (rmj_u32 i = 0U; i < reg->max_modules; ++i) {
                if (reg->slots[i].active && !has_dependents(reg, reg->slots[i].host.module_id)) {
                    if (rmj_result_is_ok(unload_slot_internal(reg, &reg->slots[i]))) {
                        if (rmj_handle_is_valid(reg->slots[i].handle)) {
                            (void)rmj_handle_pool_free(&reg->handles, reg->slots[i].handle);
                            reg->slots[i].handle = RMJ_HANDLE_INVALID;
                        }
                        any = true;
                    }
                }
            }
            if (!any) break;
        }
        for (rmj_u32 i = 0U; i < reg->max_modules; ++i) {
            if (reg->slots[i].active) {
                if (!has_dependents(reg, reg->slots[i].host.module_id) &&
                    rmj_result_is_ok(unload_slot_internal(reg, &reg->slots[i]))) {
                    if (rmj_handle_is_valid(reg->slots[i].handle)) {
                        (void)rmj_handle_pool_free(&reg->handles, reg->slots[i].handle);
                        reg->slots[i].handle = RMJ_HANDLE_INVALID;
                    }
                } else {
                    any_stuck = true;
                }
            }
        }
        if (any_stuck) {
            RMJ_LOGE("module", "Retaining module registry memory because one or more modules failed cleanup");
            return RMJ_ERR_INVALID_STATE;
        }
        rmj_free_aligned(reg->alloc, reg->slots, sizeof(mod_slot) * (rmj_usize)reg->max_modules,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_SCRIPT);
    }
    rmj_handle_pool_destroy(&reg->handles);
    rmj_free_aligned(reg->alloc, reg, sizeof(*reg), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SCRIPT);
    return RMJ_OK;
}

void rmj_module_registry_destroy(rmj_module_registry* reg) {
    (void)rmj_module_registry_try_destroy(reg);
}

static bool deps_satisfied(const rmj_module_registry* reg, const rmj_gameplay_module_api* api) {
    for (rmj_u32 i = 0U; i < api->dependency_count; ++i) {
        if (api->dependencies[i] == api->module_id) return false;
        if (!find_slot_by_id(reg, api->dependencies[i])) return false;
    }
    return true;
}

rmj_result rmj_module_load(rmj_module_registry* reg, const char* so_path, rmj_module_h* out_handle) {
    if (!reg || !so_path || !so_path[0] || !out_handle) return RMJ_ERR_INVALID_ARG;
    *out_handle = RMJ_MODULE_H_INVALID;
    if (rmj_runtime_is_in_step(reg->runtime)) return RMJ_ERR_INVALID_STATE;

    char shadow[RMJ_MOD_PATH_CAP];
    rmj_dynlib lib = { NULL };
    const rmj_gameplay_module_api* api = NULL;
    rmj_u64 hash = 0ULL;
    rmj_result r = shadow_copy_and_open(reg, so_path, reg->global_copy_seq++, shadow, &lib, &api, &hash);
    if (!rmj_result_is_ok(r)) return r;

    if (find_slot_by_id(reg, api->module_id)) {
        rmj_dynlib_close(&lib); (void)remove(shadow);
        return RMJ_ERR_INVALID_STATE;
    }
    if (!deps_satisfied(reg, api)) {
        rmj_dynlib_close(&lib); (void)remove(shadow);
        return RMJ_ERR_NOT_FOUND;
    }

    rmj_handle h;
    r = rmj_handle_pool_alloc(&reg->handles, &h);
    if (!rmj_result_is_ok(r) || h.index >= reg->max_modules) {
        if (rmj_result_is_ok(r)) (void)rmj_handle_pool_free(&reg->handles, h);
        rmj_dynlib_close(&lib); (void)remove(shadow);
        return rmj_result_is_ok(r) ? RMJ_ERR_CAPACITY : r;
    }

    mod_slot* slot = &reg->slots[h.index];
    memset(slot, 0, sizeof(*slot));
    slot->handle = h;
    slot->lib = lib;
    slot->api = api;
    slot->reload_gen = 1U;
    slot->content_hash = hash;
    slot->dep_count = api->dependency_count;
    if (slot->dep_count > 0U) {
        memcpy(slot->deps, api->dependencies, sizeof(rmj_module_id) * (rmj_usize)slot->dep_count);
    }
    memcpy(slot->name, api->module_name, strlen(api->module_name) + 1U);
    memcpy(slot->shadow_path, shadow, strlen(shadow) + 1U);
    init_host_view(reg, slot, api->module_id);
    slot->active = true;

    void* mod_state = NULL;
    r = api->on_load(&slot->host, &mod_state);
    if (!rmj_result_is_ok(r)) {
        drain_slot_jobs(reg, slot);
        rmj_result cr = cleanup_slot_registrations(reg, slot);
        if (rmj_result_is_ok(cr)) {
            drain_slot_jobs(reg, slot);
            rmj_dynlib_close(&slot->lib); (void)remove(slot->shadow_path);
            slot->active = false;
            (void)rmj_handle_pool_free(&reg->handles, h);
        } else {
            RMJ_LOGE("module", "on_load failed (%d) and cleanup failed (%d) for '%s'; keeping module mapped",
                     (int)r, (int)cr, slot->name);
            slot->state = mod_state;
            slot->last_error = cr;
            out_handle->handle = h;
        }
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

    rmj_u64 t0 = rmj_platform_time_ns();
    mod_slot* slot = &reg->slots[handle.handle.index];
    rmj_module_id expected_id = slot->host.module_id;

    if (rmj_runtime_is_in_step(reg->runtime) ||
        has_dependents(reg, expected_id) ||
        (reg->reflect && rmj_reflect_module_has_dependents(reg->reflect, expected_id))) {
        slot->failed_reload_count++;
        slot->last_error = RMJ_ERR_INVALID_STATE;
        return RMJ_ERR_INVALID_STATE;
    }

    char new_shadow[RMJ_MOD_PATH_CAP];
    rmj_dynlib new_lib = { NULL };
    const rmj_gameplay_module_api* new_api = NULL;
    rmj_u64 new_hash = 0ULL;
    rmj_result r = shadow_copy_and_open(reg, new_so_path, reg->global_copy_seq++,
                                        new_shadow, &new_lib, &new_api, &new_hash);
    if (!rmj_result_is_ok(r)) {
        slot->failed_reload_count++;
        slot->last_error = r;
        return r;
    }
    if (new_api->module_id != expected_id || !deps_satisfied(reg, new_api)) {
        rmj_dynlib_close(&new_lib); (void)remove(new_shadow);
        slot->failed_reload_count++;
        slot->last_error = (new_api->module_id != expected_id) ? RMJ_ERR_INVALID_ARG : RMJ_ERR_NOT_FOUND;
        return slot->last_error;
    }

    drain_slot_jobs(reg, slot);

    /* Snapshot old module state + tracked reflected ECS component blobs */
    rmj_u8* saved_buf = NULL;
    rmj_usize saved_sz = 0U;
    rmj_u32 saved_ver = 0U;
    if (slot->api->save_state) {
        r = slot->api->save_state(slot->state, reg->alloc, &saved_buf, &saved_sz, &saved_ver);
        if (!rmj_result_is_ok(r)) {
            rmj_dynlib_close(&new_lib); (void)remove(new_shadow);
            slot->failed_reload_count++;
            slot->last_error = r;
            return r;
        }
    }
    mod_comp_snap comp_snaps[RMJ_MODULE_MAX_TRACKED_COMPS];
    rmj_u32 comp_snap_count = 0U;
    r = capture_comp_snaps(reg, slot, comp_snaps, &comp_snap_count);
    if (!rmj_result_is_ok(r)) {
        if (saved_buf) rmj_free_aligned(reg->alloc, saved_buf, saved_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_SCRIPT);
        rmj_dynlib_close(&new_lib); (void)remove(new_shadow);
        slot->failed_reload_count++;
        slot->last_error = r;
        return r;
    }

    rmj_dynlib old_lib = slot->lib;
    const rmj_gameplay_module_api* old_api = slot->api;
    char old_shadow[RMJ_MOD_PATH_CAP];
    memcpy(old_shadow, slot->shadow_path, sizeof(old_shadow));

    rmj_result cr = cleanup_slot_registrations(reg, slot);
    if (!rmj_result_is_ok(cr)) {
        free_comp_snaps(reg->alloc, comp_snaps, comp_snap_count);
        if (saved_buf) rmj_free_aligned(reg->alloc, saved_buf, saved_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_SCRIPT);
        rmj_dynlib_close(&new_lib); (void)remove(new_shadow);
        slot->failed_reload_count++;
        slot->last_error = cr;
        return cr;
    }
    drain_slot_jobs(reg, slot);
    old_api->on_unload(&slot->host, slot->state);
    slot->state = NULL;
    slot->tracked_comp_count = 0U;

    slot->lib = new_lib;
    slot->api = new_api;
    memcpy(slot->shadow_path, new_shadow, sizeof(new_shadow));
    init_host_view(reg, slot, new_api->module_id);

    void* new_state = NULL;
    r = new_api->on_load(&slot->host, &new_state);
    bool new_loaded = rmj_result_is_ok(r);
    if (new_loaded && saved_buf && new_api->restore_state) {
        r = new_api->restore_state(new_state, saved_buf, saved_sz, saved_ver);
    }
    if (rmj_result_is_ok(r) && comp_snap_count > 0U) {
        r = restore_comp_snaps(reg, comp_snaps, comp_snap_count);
    }

    if (!rmj_result_is_ok(r)) {
        RMJ_LOGW("module", "Reload failed (%d) for '%s'; rolling back", (int)r, slot->name);
        rmj_result ncr = cleanup_slot_registrations(reg, slot);
        drain_slot_jobs(reg, slot);
        if (!rmj_result_is_ok(ncr)) {
            RMJ_LOGE("module", "New module cleanup failed (%d) during rollback for '%s'; keeping mapped",
                     (int)ncr, slot->name);
            /* old_api already ran on_unload; release old library and sync metadata to new module */
            rmj_dynlib_close(&old_lib);
            if (old_shadow[0]) (void)remove(old_shadow);
            slot->content_hash = new_hash;
            slot->dep_count = new_api->dependency_count;
            if (slot->dep_count > 0U) {
                memcpy(slot->deps, new_api->dependencies, sizeof(rmj_module_id) * (rmj_usize)slot->dep_count);
            }
            memcpy(slot->name, new_api->module_name, strlen(new_api->module_name) + 1U);
            slot->state = new_state;
            slot->failed_reload_count++;
            slot->last_error = ncr;
            free_comp_snaps(reg->alloc, comp_snaps, comp_snap_count);
            if (saved_buf) rmj_free_aligned(reg->alloc, saved_buf, saved_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_SCRIPT);
            return ncr;
        }
        if ((new_loaded || new_state != NULL) && new_api->on_unload) {
            new_api->on_unload(&slot->host, new_state);
        }
        slot->tracked_comp_count = 0U;
        rmj_dynlib_close(&slot->lib); (void)remove(slot->shadow_path);

        slot->lib = old_lib;
        slot->api = old_api;
        memcpy(slot->shadow_path, old_shadow, sizeof(old_shadow));
        init_host_view(reg, slot, old_api->module_id);

        void* restored_old = NULL;
        rmj_result rr = old_api->on_load(&slot->host, &restored_old);
        if (!rmj_result_is_ok(rr)) {
            RMJ_LOGE("module", "Rollback on_load failed (%d) for '%s'; unloading slot", (int)rr, slot->name);
            rmj_result rcr_cl = cleanup_slot_registrations(reg, slot);
            drain_slot_jobs(reg, slot);
            if (rmj_result_is_ok(rcr_cl)) {
                if (restored_old && old_api->on_unload) old_api->on_unload(&slot->host, restored_old);
                slot->state = NULL;
                slot->tracked_comp_count = 0U;
                rmj_dynlib_close(&slot->lib);
                if (slot->shadow_path[0]) { (void)remove(slot->shadow_path); slot->shadow_path[0] = '\0'; }
                slot->api = NULL;
                slot->active = false;
                (void)rmj_handle_pool_free(&reg->handles, slot->handle);
            } else {
                RMJ_LOGE("module", "Rollback cleanup failed (%d) for '%s'; keeping module active & mapped",
                         (int)rcr_cl, slot->name);
                slot->state = restored_old;
            }
            slot->failed_reload_count++;
            slot->last_error = r;
            free_comp_snaps(reg->alloc, comp_snaps, comp_snap_count);
            if (saved_buf) rmj_free_aligned(reg->alloc, saved_buf, saved_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_SCRIPT);
            return r;
        }
        if (saved_buf && old_api->restore_state) {
            rmj_result rsr = old_api->restore_state(restored_old, saved_buf, saved_sz, saved_ver);
            if (!rmj_result_is_ok(rsr)) {
                RMJ_LOGW("module", "Rollback restore_state failed (%d) for '%s'", (int)rsr, slot->name);
            }
        }
        if (comp_snap_count > 0U) {
            rmj_result rcr = restore_comp_snaps(reg, comp_snaps, comp_snap_count);
            if (!rmj_result_is_ok(rcr)) {
                RMJ_LOGW("module", "Rollback restore_comp_snaps failed (%d) for '%s'", (int)rcr, slot->name);
            }
        }
        slot->state = restored_old;
        free_comp_snaps(reg->alloc, comp_snaps, comp_snap_count);
        if (saved_buf) rmj_free_aligned(reg->alloc, saved_buf, saved_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_SCRIPT);
        slot->failed_reload_count++;
        slot->last_error = r;
        return r;
    }

    slot->state = new_state;
    slot->content_hash = new_hash;
    slot->dep_count = new_api->dependency_count;
    if (slot->dep_count > 0U) {
        memcpy(slot->deps, new_api->dependencies, sizeof(rmj_module_id) * (rmj_usize)slot->dep_count);
    }
    memcpy(slot->name, new_api->module_name, strlen(new_api->module_name) + 1U);
    slot->reload_gen++;
    slot->reload_count++;
    slot->last_error = RMJ_OK;
    slot->last_reload_ns = rmj_platform_time_ns() - t0;

    free_comp_snaps(reg->alloc, comp_snaps, comp_snap_count);
    if (saved_buf) rmj_free_aligned(reg->alloc, saved_buf, saved_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_SCRIPT);
    rmj_dynlib_close(&old_lib);
    if (old_shadow[0]) (void)remove(old_shadow);
    return RMJ_OK;
}

rmj_result rmj_module_check_and_reload(rmj_module_registry* reg, rmj_module_h handle,
                                       const char* so_path, bool* out_reloaded) {
    if (out_reloaded) *out_reloaded = false;
    if (!reg || !so_path || !so_path[0]) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&reg->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;

    rmj_u8* bytes = NULL;
    rmj_usize size = 0U;
    rmj_result r = rmj_platform_read_file_all(so_path, RMJ_MOD_MAX_SO_BYTES, &bytes, &size);
    if (!rmj_result_is_ok(r)) return r;
    if (!bytes || size == 0U) {
        if (bytes) rmj_free_aligned(NULL, bytes, size, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        return RMJ_ERR_CORRUPT_DATA;
    }
    rmj_u64 h = rmj_hash_fnv1a_64(bytes, size);
    rmj_free_aligned(NULL, bytes, size, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);

    if (h == reg->slots[handle.handle.index].content_hash) return RMJ_OK;
    r = rmj_module_reload(reg, handle, so_path);
    if (rmj_result_is_ok(r) && out_reloaded) *out_reloaded = true;
    return r;
}

rmj_result rmj_module_unload(rmj_module_registry* reg, rmj_module_h handle) {
    if (!reg) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&reg->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    mod_slot* slot = &reg->slots[handle.handle.index];
    if (rmj_runtime_is_in_step(reg->runtime) ||
        has_dependents(reg, slot->host.module_id) ||
        (reg->reflect && rmj_reflect_module_has_dependents(reg->reflect, slot->host.module_id))) {
        return RMJ_ERR_INVALID_STATE;
    }
    rmj_result ur = unload_slot_internal(reg, slot);
    if (!rmj_result_is_ok(ur)) return ur;
    return rmj_handle_pool_free(&reg->handles, handle.handle);
}

rmj_result rmj_module_get_info(const rmj_module_registry* reg, rmj_module_h handle, rmj_module_info* out_info) {
    if (!reg || !out_info) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&reg->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    const mod_slot* s = &reg->slots[handle.handle.index];
    memset(out_info, 0, sizeof(*out_info));
    out_info->module_id = s->host.module_id;
    out_info->module_version = s->api ? s->api->module_version : 0U;
    out_info->reload_generation = s->reload_gen;
    out_info->registered_systems = s->tracked_sys_count;
    out_info->active_subscriptions = s->tracked_sub_count;
    out_info->active_services = s->service_count;
    out_info->tracked_ecs_comps = s->tracked_comp_count;
    out_info->reload_count = s->reload_count;
    out_info->failed_reload_count = s->failed_reload_count;
    out_info->last_error = s->last_error;
    out_info->last_reload_ns = s->last_reload_ns;
    out_info->content_hash_fnv1a64 = s->content_hash;
    memcpy(out_info->name, s->name, sizeof(out_info->name));
    return RMJ_OK;
}

void* rmj_module_get_state(rmj_module_registry* reg, rmj_module_h handle) {
    if (!reg || !rmj_result_is_ok(rmj_handle_pool_validate(&reg->handles, handle.handle))) return NULL;
    return reg->slots[handle.handle.index].state;
}

rmj_result rmj_module_set_job_fence(rmj_module_registry* reg, rmj_module_h handle, rmj_job_fence fence) {
    if (!reg) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&reg->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    mod_slot* slot = &reg->slots[handle.handle.index];
    if (slot->has_fence) {
        rmj_job_system* js = rmj_runtime_jobs(reg->runtime);
        if (js) {
            rmj_result wr = rmj_job_wait(js, slot->job_fence);
            if (!rmj_result_is_ok(wr)) return wr;
        }
        slot->has_fence = false;
    }
    slot->job_fence = fence;
    slot->has_fence = true;
    return RMJ_OK;
}

const void* rmj_module_find_service(const rmj_module_registry* reg, const char* name,
                                    rmj_u32 min_version, rmj_u32* out_version) {
    if (!reg || !name || !name[0]) return NULL;
    for (rmj_u32 i = 0U; i < reg->max_modules; ++i) {
        const mod_slot* s = &reg->slots[i];
        if (!s->active) continue;
        for (rmj_u32 k = 0U; k < s->service_count; ++k) {
            if (strcmp(s->services[k].name, name) == 0 && s->services[k].version >= min_version) {
                if (out_version) *out_version = s->services[k].version;
                return s->services[k].vtable;
            }
        }
    }
    return NULL;
}
