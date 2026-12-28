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
 * Native Gameplay Module (.so) Hot-Reload Registry (T2.6).
 *
 * Guarantees:
 *  - Pure C11 public ABI with versioned struct_size & RMJ_GAMEPLAY_MODULE_ABI_VERSION.
 *  - Zero OS/Qt/Vulkan headers in public or internal module code (uses rmj_dynlib).
 *  - Shadow-copies each .so into a unique staged path before dlopen so compilers can
 *    overwrite the source binary safely and glibc loads a fresh image every reload.
 *  - Safe job drain + automatic tracked system & reflection teardown before unload.
 *  - Compatible binary state migration (save_state -> on_unload -> on_load -> restore_state)
 *    with automatic rollback to the previous working .so if reload/validation/migration fails.
 */

#define RMJ_GAMEPLAY_MODULE_ABI_VERSION   1U
#define RMJ_GAMEPLAY_MODULE_ENTRY_SYMBOL  "rmj_gameplay_module_get_abi"
#define RMJ_MODULE_MAX_TRACKED_SYSTEMS    64U
#define RMJ_MODULE_MAX_NAME_LEN           64U

typedef struct rmj_module_registry rmj_module_registry;
typedef struct rmj_module_host     rmj_module_host;

typedef struct rmj_module_h {
    rmj_handle handle;
} rmj_module_h;
#define RMJ_MODULE_H_INVALID ((rmj_module_h){ RMJ_HANDLE_INVALID })

/*
 * Host services exposed to loaded gameplay modules.
 * Systems and reflected types registered through these helpers are automatically
 * tracked and cleanly unregistered on unload or failed-reload rollback.
 */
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
};

/*
 * Versioned C ABI table returned by RMJ_GAMEPLAY_MODULE_ENTRY_SYMBOL inside a gameplay .so.
 * Returned pointer must have static storage duration inside the module.
 */
typedef struct rmj_gameplay_module_api {
    rmj_u32     struct_size;
    rmj_u32     abi_version;    /* Must equal RMJ_GAMEPLAY_MODULE_ABI_VERSION */
    rmj_u32     module_version; /* Author-chosen version for state migration */
    rmj_u32     reserved;
    rmj_module_id module_id;    /* Stable non-zero ID (>= 2; 1 is RMJ_MODULE_ENGINE) */
    const char* module_name;    /* Non-empty short name (< 64 chars) */

    rmj_result (*on_load)(rmj_module_host* host, void** out_module_state);
    void       (*on_unload)(rmj_module_host* host, void* module_state);

    /*
     * Optional state migration callbacks.
     * save_state allocates *out_buf with host->alloc (RMJ_ALLOC_SCRATCH, RMJ_MEM_SCRIPT).
     * Host frees *out_buf with host->alloc after restore_state or rollback.
     */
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

/* Optional hook invoked before unloading/reloading to cancel/drain module-owned async work. */
typedef void (*rmj_module_drain_fn)(void* user_data, rmj_module_id module_id);

typedef struct rmj_module_registry_desc {
    rmj_u32               struct_size;
    rmj_u32               version;
    const rmj_allocator*  alloc;
    rmj_runtime*          runtime;     /* Required */
    rmj_reflect_registry* reflect;     /* Optional */
    const char*           staging_dir; /* Directory for shadow-copied .so images */
    rmj_u32               max_modules; /* 0 defaults to 32 */
    rmj_module_drain_fn   drain_fn;    /* Optional job drain hook */
    void*                 drain_user_data;
} rmj_module_registry_desc;

typedef struct rmj_module_info {
    rmj_module_id module_id;
    rmj_u32       module_version;
    rmj_u32       reload_generation;
    rmj_u32       registered_systems;
    rmj_u32       reload_count;
    rmj_u32       failed_reload_count;
    char          name[RMJ_MODULE_MAX_NAME_LEN];
} rmj_module_info;

RMJ_API rmj_result rmj_module_registry_create(const rmj_module_registry_desc* desc,
                                              rmj_module_registry** out_reg);
RMJ_API void       rmj_module_registry_destroy(rmj_module_registry* reg);

/* Load a gameplay .so from so_path into a new generation-checked slot. */
RMJ_API rmj_result rmj_module_load(rmj_module_registry* reg,
                                   const char* so_path,
                                   rmj_module_h* out_handle);

/*
 * Hot-reload an existing module from new_so_path.
 * Drains jobs, snapshots old state, swaps image via shadow copy, restores state.
 * On ANY error (missing file, bad ABI, failed on_load, failed restore_state), cleanly
 * rolls back to the previous working .so and returns the failure rmj_result.
 */
RMJ_API rmj_result rmj_module_reload(rmj_module_registry* reg,
                                     rmj_module_h handle,
                                     const char* new_so_path);

RMJ_API rmj_result rmj_module_unload(rmj_module_registry* reg, rmj_module_h handle);
RMJ_API rmj_result rmj_module_get_info(const rmj_module_registry* reg,
                                       rmj_module_h handle,
                                       rmj_module_info* out_info);
RMJ_API void*      rmj_module_get_state(rmj_module_registry* reg, rmj_module_h handle);

/* Optional: attach a job fence that rmj_module_reload/unload will wait on before dlclose. */
RMJ_API rmj_result rmj_module_set_job_fence(rmj_module_registry* reg,
                                            rmj_module_h handle,
                                            rmj_job_fence fence);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_MODULE_HOTRELOAD_H */
