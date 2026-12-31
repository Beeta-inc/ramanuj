#ifndef RAMANUJ_MODULE_HOTRELOAD_H
#define RAMANUJ_MODULE_HOTRELOAD_H

#include "../core/alloc.h"
#include "../core/handle.h"
#include "../core/result.h"
#include "../runtime/runtime.h"
#include "../serialize/reflect.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Production Native Gameplay Module (.so) Hot-Reload Registry (T2.6 Upgraded).
 *
 * Guarantees:
 *  - Pure C11 ABI with versioned struct_size & RMJ_GAMEPLAY_MODULE_ABI_VERSION.
 *  - Zero OS/Qt/Vulkan headers in public or internal module code (uses rmj_dynlib).
 *  - Shadow-copy .so staging (compiler can overwrite source binary safely; glibc loads
 *    a fresh image every reload; old shadow file unlinked after commit/unload).
 *  - Dependency-ordered loading & cycle rejection (dependencies[] on module API).
 *  - Content-hash change polling (rmj_module_check_and_reload) avoiding spurious reloads.
 *  - Automatic tracking & teardown of:
 *      * Runtime systems (rmj_runtime_unregister_system)
 *      * Reflection types & enums (rmj_reflect_unregister_module)
 *      * Event-bus subscriptions (rmj_event_unsubscribe)
 *      * Versioned inter-module service vtables (register_service / get_service)
 *  - Optional reflection-driven ECS component snapshot/restore across reloads.
 *  - Safe job drain + binary state migration + full rollback on any error.
 */

#define RMJ_GAMEPLAY_MODULE_ABI_VERSION   2U
#define RMJ_GAMEPLAY_MODULE_ENTRY_SYMBOL  "rmj_gameplay_module_get_abi"
#define RMJ_MODULE_MAX_TRACKED_SYSTEMS    64U
#define RMJ_MODULE_MAX_TRACKED_SUBS       64U
#define RMJ_MODULE_MAX_TRACKED_SERVICES   32U
#define RMJ_MODULE_MAX_TRACKED_COMPS      32U
#define RMJ_MODULE_MAX_DEPS               16U
#define RMJ_MODULE_MAX_NAME_LEN           64U

typedef struct rmj_module_registry rmj_module_registry;
typedef struct rmj_module_host     rmj_module_host;

typedef struct rmj_module_h {
    rmj_handle handle;
} rmj_module_h;
#define RMJ_MODULE_H_INVALID ((rmj_module_h){ RMJ_HANDLE_INVALID })

struct rmj_module_host {
    rmj_module_id         module_id;
    rmj_runtime*          runtime;
    rmj_reflect_registry* reflect;
    const rmj_allocator*  alloc;
    void*                 internal_ctx;

    rmj_result (*register_system)(rmj_module_host* host, const rmj_system_desc* desc);
    rmj_result (*unregister_system)(rmj_module_host* host, const char* name);
    rmj_result (*register_type)(rmj_module_host* host, const rmj_type_desc* desc, rmj_type_id* out_id);
    rmj_result (*register_enum)(rmj_module_host* host, const rmj_enum_desc* desc, rmj_type_id* out_id);

    /* Tracked event-bus subscriptions (automatically unsubscribed on unload/rollback). */
    rmj_result (*subscribe_event)(rmj_module_host* host, rmj_u32 event_type, rmj_u32 phase,
                                  rmj_event_handler_fn handler, void* user_data,
                                  rmj_event_sub_h* out_sub);
    rmj_result (*unsubscribe_event)(rmj_module_host* host, rmj_event_sub_h sub);

    /* Versioned inter-module service vtables (invalidated on unload/rollback). */
    rmj_result  (*register_service)(rmj_module_host* host, const char* name, rmj_u32 version, const void* vtable);
    const void* (*get_service)(rmj_module_host* host, const char* name, rmj_u32 min_version, rmj_u32* out_version);

    /* Track a reflected ECS component for automatic serialize/deserialize migration across reloads. */
    rmj_result (*track_ecs_component)(rmj_module_host* host, rmj_comp_id comp_id);
};

typedef struct rmj_gameplay_module_api {
    rmj_u32       struct_size;
    rmj_u32       abi_version;       /* Must equal RMJ_GAMEPLAY_MODULE_ABI_VERSION */
    rmj_u32       module_version;
    rmj_u32       dependency_count;  /* [0..RMJ_MODULE_MAX_DEPS] */
    rmj_module_id module_id;         /* Stable ID >= 2 (1 is RMJ_MODULE_ENGINE) */
    const char*   module_name;
    const rmj_module_id* dependencies; /* Optional array of required module_ids */

    rmj_result (*on_load)(rmj_module_host* host, void** out_module_state);
    void       (*on_unload)(rmj_module_host* host, void* module_state);

    rmj_result (*save_state)(const void* module_state,
                             const rmj_allocator* alloc,
                             rmj_u8** out_buf,
                             rmj_usize* out_size,
                             rmj_u32* out_state_version);
    rmj_result (*restore_state)(void* module_state,
                                const rmj_u8* buf,
                                rmj_usize size,
                                rmj_u32 state_version);
} rmj_gameplay_module_api;

typedef const rmj_gameplay_module_api* (*rmj_gameplay_module_entry_fn)(void);
typedef void (*rmj_module_drain_fn)(void* user_data, rmj_module_id module_id);

typedef struct rmj_module_registry_desc {
    rmj_u32               struct_size;
    rmj_u32               version;
    const rmj_allocator*  alloc;
    rmj_runtime*          runtime;
    rmj_reflect_registry* reflect;
    const char*           staging_dir;
    rmj_u32               max_modules; /* 0 defaults to 32 */
    rmj_module_drain_fn   drain_fn;
    void*                 drain_user_data;
} rmj_module_registry_desc;

typedef struct rmj_module_info {
    rmj_module_id module_id;
    rmj_u32       module_version;
    rmj_u32       reload_generation;
    rmj_u32       registered_systems;
    rmj_u32       active_subscriptions;
    rmj_u32       active_services;
    rmj_u32       tracked_ecs_comps;
    rmj_u32       reload_count;
    rmj_u32       failed_reload_count;
    rmj_result    last_error;
    rmj_u64       last_reload_ns;
    rmj_u64       content_hash_fnv1a64;
    char          name[RMJ_MODULE_MAX_NAME_LEN];
} rmj_module_info;

RMJ_API rmj_result rmj_module_registry_create(const rmj_module_registry_desc* desc,
                                              rmj_module_registry** out_reg);
RMJ_API rmj_result rmj_module_registry_try_destroy(rmj_module_registry* reg);
RMJ_API void       rmj_module_registry_destroy(rmj_module_registry* reg);

RMJ_API rmj_result rmj_module_load(rmj_module_registry* reg,
                                   const char* so_path,
                                   rmj_module_h* out_handle);

RMJ_API rmj_result rmj_module_reload(rmj_module_registry* reg,
                                     rmj_module_h handle,
                                     const char* new_so_path);

/* Polls content FNV-1a hash of so_path; reloads only if bytes differ. Sets *out_reloaded if non-NULL. */
RMJ_API rmj_result rmj_module_check_and_reload(rmj_module_registry* reg,
                                               rmj_module_h handle,
                                               const char* so_path,
                                               bool* out_reloaded);

RMJ_API rmj_result rmj_module_unload(rmj_module_registry* reg, rmj_module_h handle);
RMJ_API rmj_result rmj_module_get_info(const rmj_module_registry* reg,
                                       rmj_module_h handle,
                                       rmj_module_info* out_info);
RMJ_API void*      rmj_module_get_state(rmj_module_registry* reg, rmj_module_h handle);
RMJ_API rmj_result rmj_module_set_job_fence(rmj_module_registry* reg,
                                            rmj_module_h handle,
                                            rmj_job_fence fence);

/* Lookup a versioned service vtable published by any currently loaded module. */
RMJ_API const void* rmj_module_find_service(const rmj_module_registry* reg,
                                            const char* name,
                                            rmj_u32 min_version,
                                            rmj_u32* out_version);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_MODULE_HOTRELOAD_H */
