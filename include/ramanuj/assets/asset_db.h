#ifndef RAMANUJ_ASSETS_ASSET_DB_H
#define RAMANUJ_ASSETS_ASSET_DB_H

#include "assets.h"
#include "../jobs/jobs.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Incremental Derived-Data Cache (DDC), Asset Dependency & Provenance DB,
 * and Background Asset Import Job Queue (B1).
 *
 * Guarantees:
 *  - Pure C11, zero Vulkan/Qt/OS header leaks.
 *  - Content-addressed DDC ("RMJD" v1) with CRC-32 integrity & atomic writes.
 *  - Dependency database ("RMJA" v1) with cycle detection, reverse-dependency
 *    lookup, incremental re-import check, and license/author/origin provenance.
 *  - Thread-safe mutex protection on DDC and Asset DB queries/updates.
 *  - DDC LRU max_bytes indexes existing .rmjddc entries on open and tracks reads/writes across sessions.
 *  - Background import queue backed by rmj_job_system with cooperative cancel,
 *    non-blocking poll, wait, and safe drain on destroy.
 *    (Control calls submit/cancel/poll/wait/release/destroy are single-owner.)
 */

#define RMJ_DDC_MAGIC           "RMJD"
#define RMJ_DDC_VERSION         1U
#define RMJ_ASSET_DB_MAGIC      "RMJA"
#define RMJ_ASSET_DB_VERSION    1U
#define RMJ_ASSET_DB_PATH_CAP   512U
#define RMJ_ASSET_DB_MAX_DEPS   64U
#define RMJ_ASSET_PROV_LIC_CAP  64U
#define RMJ_ASSET_PROV_AUTH_CAP 64U
#define RMJ_ASSET_PROV_ORIG_CAP 128U

typedef struct rmj_ddc rmj_ddc;
typedef struct rmj_asset_db rmj_asset_db;
typedef struct rmj_asset_import_queue rmj_asset_import_queue;

/* ---- 1. Derived-Data Cache (DDC) ---- */

typedef struct rmj_ddc_key {
    rmj_u64 hash;
} rmj_ddc_key;

typedef struct rmj_ddc_stats {
    rmj_u64 hits;
    rmj_u64 misses;
    rmj_u64 puts;
    rmj_u64 corrupt_entries;
    rmj_u64 total_bytes_stored;
    rmj_u32 entry_count;
} rmj_ddc_stats;

typedef struct rmj_ddc_desc {
    rmj_u32              struct_size;
    rmj_u32              version;
    const rmj_allocator* alloc;     /* NULL uses default allocator */
    const char*          cache_dir; /* Required directory path */
    rmj_u64              max_bytes; /* 0 = unlimited */
} rmj_ddc_desc;

RMJ_API rmj_ddc_key rmj_ddc_compute_key(rmj_u64 source_hash,
                                        rmj_u32 cook_version,
                                        rmj_u32 target_format,
                                        rmj_u64 settings_hash);

RMJ_API rmj_result rmj_ddc_create(const rmj_ddc_desc* desc, rmj_ddc** out_ddc);
RMJ_API void       rmj_ddc_destroy(rmj_ddc* ddc);
RMJ_API rmj_result rmj_ddc_put(rmj_ddc* ddc, rmj_ddc_key key, const void* data, rmj_usize size);
RMJ_API rmj_result rmj_ddc_get(rmj_ddc* ddc, rmj_ddc_key key, rmj_u8** out_data, rmj_usize* out_size);
RMJ_API bool       rmj_ddc_contains(rmj_ddc* ddc, rmj_ddc_key key);
RMJ_API rmj_result rmj_ddc_remove(rmj_ddc* ddc, rmj_ddc_key key);
RMJ_API void       rmj_ddc_get_stats(rmj_ddc* ddc, rmj_ddc_stats* out_stats);
/* Free buffer returned by rmj_ddc_get(). */
RMJ_API void       rmj_ddc_free_buffer(rmj_ddc* ddc, rmj_u8* buf, rmj_usize size);

/* ---- 2. Asset Dependency Database & Provenance ---- */

typedef struct rmj_asset_provenance {
    char license[RMJ_ASSET_PROV_LIC_CAP];
    char author[RMJ_ASSET_PROV_AUTH_CAP];
    char origin[RMJ_ASSET_PROV_ORIG_CAP];
    bool redistributable;
} rmj_asset_provenance;

typedef struct rmj_asset_db_record_desc {
    rmj_asset_id         id;
    rmj_asset_type       type;
    const char*          logical_key;
    const char*          source_path;
    rmj_u64              source_hash;
    rmj_u64              settings_hash;
    rmj_u32              cook_version;
    rmj_asset_provenance provenance;
} rmj_asset_db_record_desc;

typedef struct rmj_asset_db_record {
    rmj_asset_id         id;
    rmj_asset_type       type;
    char                 logical_key[RMJ_ASSET_NAME_CAP];
    char                 source_path[RMJ_ASSET_DB_PATH_CAP];
    rmj_u64              source_hash;
    rmj_u64              settings_hash;
    rmj_u32              cook_version;
    rmj_asset_provenance provenance;
    rmj_u32              dep_count;
    rmj_asset_id         deps[RMJ_ASSET_DB_MAX_DEPS];
} rmj_asset_db_record;

typedef struct rmj_asset_db_desc {
    rmj_u32              struct_size;
    rmj_u32              version;
    const rmj_allocator* alloc;     /* NULL uses default allocator */
    rmj_u32              max_records; /* 0 = default (1024) */
} rmj_asset_db_desc;

RMJ_API rmj_result rmj_asset_db_create(const rmj_asset_db_desc* desc, rmj_asset_db** out_db);
RMJ_API void       rmj_asset_db_destroy(rmj_asset_db* db);

RMJ_API rmj_result rmj_asset_db_upsert(rmj_asset_db* db, const rmj_asset_db_record_desc* desc);
RMJ_API rmj_result rmj_asset_db_remove(rmj_asset_db* db, rmj_asset_id id);
RMJ_API rmj_result rmj_asset_db_get(const rmj_asset_db* db, rmj_asset_id id, rmj_asset_db_record* out_rec);
RMJ_API rmj_u32    rmj_asset_db_count(const rmj_asset_db* db);

/* Adds directed edge (asset_id -> dep_id). Rejects self-deps and cycles with RMJ_ERR_INVALID_STATE. */
RMJ_API rmj_result rmj_asset_db_add_dependency(rmj_asset_db* db, rmj_asset_id asset_id, rmj_asset_id dep_id);
RMJ_API rmj_result rmj_asset_db_clear_dependencies(rmj_asset_db* db, rmj_asset_id asset_id);

/* Reverse query: writes IDs of all assets that directly depend on dep_id. */
RMJ_API rmj_result rmj_asset_db_get_dependents(const rmj_asset_db* db,
                                               rmj_asset_id dep_id,
                                               rmj_asset_id* out_ids,
                                               rmj_u32 max_ids,
                                               rmj_u32* out_count);

/* Incremental check: returns true if missing or hash/settings/cook_version changed. */
RMJ_API bool rmj_asset_db_needs_reimport(const rmj_asset_db* db,
                                         rmj_asset_id id,
                                         rmj_u64 current_source_hash,
                                         rmj_u64 current_settings_hash,
                                         rmj_u32 current_cook_version);

RMJ_API rmj_result rmj_asset_db_save_file(const rmj_asset_db* db, const char* filepath);
RMJ_API rmj_result rmj_asset_db_load_file(rmj_asset_db* db, const char* filepath);

/* ---- 3. Background Asset Import Queue ---- */

typedef struct rmj_asset_import_h { rmj_handle handle; } rmj_asset_import_h;
#define RMJ_ASSET_IMPORT_H_INVALID ((rmj_asset_import_h){ RMJ_HANDLE_INVALID })

typedef enum rmj_asset_import_status {
    RMJ_IMPORT_PENDING = 0,
    RMJ_IMPORT_RUNNING,
    RMJ_IMPORT_DONE,
    RMJ_IMPORT_CANCELLED,
    RMJ_IMPORT_FAILED
} rmj_asset_import_status;

typedef bool (*rmj_asset_cancel_fn)(const void* cancel_ctx);

typedef rmj_result (*rmj_asset_import_fn)(void* user_data,
                                          const rmj_allocator* alloc,
                                          rmj_asset_cancel_fn is_cancelled,
                                          const void* cancel_ctx);

typedef struct rmj_asset_import_task_desc {
    const char*         logical_key;
    rmj_asset_import_fn fn;
    void*               user_data;
} rmj_asset_import_task_desc;

typedef struct rmj_asset_import_queue_desc {
    rmj_u32              struct_size;
    rmj_u32              version;
    const rmj_allocator* alloc;     /* NULL uses default allocator */
    rmj_job_system*      jobs;      /* Required non-owning job system (must outlive queue) */
    rmj_u32              max_tasks; /* 0 = default (256) */
} rmj_asset_import_queue_desc;

RMJ_API rmj_result rmj_asset_import_queue_create(const rmj_asset_import_queue_desc* desc,
                                                 rmj_asset_import_queue** out_q);
RMJ_API void       rmj_asset_import_queue_destroy(rmj_asset_import_queue* q);

RMJ_API rmj_result rmj_asset_import_submit(rmj_asset_import_queue* q,
                                           const rmj_asset_import_task_desc* task,
                                           rmj_asset_import_h* out_handle);
RMJ_API rmj_result rmj_asset_import_cancel(rmj_asset_import_queue* q, rmj_asset_import_h handle);
RMJ_API rmj_result rmj_asset_import_poll(rmj_asset_import_queue* q,
                                         rmj_asset_import_h handle,
                                         rmj_asset_import_status* out_status,
                                         rmj_result* out_result);
RMJ_API rmj_result rmj_asset_import_wait(rmj_asset_import_queue* q,
                                         rmj_asset_import_h handle,
                                         rmj_result* out_result);
/* Releases a completed/cancelled/failed handle slot for reuse. */
RMJ_API rmj_result rmj_asset_import_release(rmj_asset_import_queue* q, rmj_asset_import_h handle);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_ASSETS_ASSET_DB_H */
