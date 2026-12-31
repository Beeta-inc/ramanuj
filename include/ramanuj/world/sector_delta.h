#ifndef RAMANUJ_WORLD_SECTOR_DELTA_H
#define RAMANUJ_WORLD_SECTOR_DELTA_H

#include "../core/alloc.h"
#include "../core/math.h"
#include "../core/result.h"
#include "terrain.h"
#include "world_partition.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Persistent Sector-Delta Serialization & Store (B2 / ENG-005).
 *
 * Pure C11, zero OS/Qt/Vulkan/physics headers.
 * Records world mutations made while a sector is loaded (entity removal, transforms,
 * arbitrary versioned entity state blobs, destruction/damage records, terrain height
 * edits, and terrain hole toggles) so they survive sector unload/reload and restarts.
 *
 * Binary format ("RMJS" v1) uses the versioned IEEE CRC-32 framed container from
 * ramanuj::serialize (codec.h) and atomic file writes (fsync + rename).
 */

#define RMJ_SECTOR_DELTA_MAGIC    "RMJS"
#define RMJ_SECTOR_DELTA_VERSION  1U
#define RMJ_SECTOR_DELTA_MAX_RECS 65536U
#define RMJ_SECTOR_DELTA_MAX_BLOB 65536U
#define RMJ_SECTOR_DELTA_MAX_FILE (32U * 1024U * 1024U)
#define RMJ_SECTOR_DELTA_PATH_CAP 512U

typedef enum rmj_sector_delta_type {
    RMJ_SECTOR_DELTA_ENTITY_REMOVED   = 1,
    RMJ_SECTOR_DELTA_ENTITY_TRANSFORM = 2,
    RMJ_SECTOR_DELTA_ENTITY_STATE     = 3,
    RMJ_SECTOR_DELTA_DESTRUCTION      = 4,
    RMJ_SECTOR_DELTA_TERRAIN_HEIGHT   = 5,
    RMJ_SECTOR_DELTA_TERRAIN_HOLE     = 6
} rmj_sector_delta_type;

typedef struct rmj_sector_delta_record {
    rmj_sector_delta_type type;
    rmj_u64               persistent_id; /* stable world entity/prop ID (0 for terrain ops) */
    rmj_u64               seq;           /* monotonic per-log sequence assigned on append */
    union {
        struct {
            rmj_transform transform;
        } xform;
        struct {
            rmj_u32 flags;
            rmj_u64 state_hash;
            rmj_u8* data; /* owned by log when size > 0 */
            rmj_u32 size;
        } state;
        struct {
            rmj_u32  fracture_mask;
            rmj_f32  damage;
            rmj_vec3 impact_point;
            rmj_vec3 impact_normal;
        } destruct;
        struct {
            rmj_u16 gx;
            rmj_u16 gz;
            rmj_f32 delta_height;
        } terrain_height;
        struct {
            rmj_u16 cx;
            rmj_u16 cz;
            rmj_u8  is_hole;
        } terrain_hole;
    } data;
} rmj_sector_delta_record;

typedef struct rmj_sector_delta_log {
    const rmj_allocator*     alloc;
    rmj_sector_id            sector_id;
    rmj_sector_coord         coord;
    rmj_u64                  revision;
    rmj_u64                  next_seq;
    bool                     dirty;
    rmj_sector_delta_record* records;
    rmj_u32                  count;
    rmj_u32                  capacity;
} rmj_sector_delta_log;

typedef struct rmj_sector_delta_store rmj_sector_delta_store;

typedef struct rmj_sector_delta_store_stats {
    rmj_u32 loaded_logs;
    rmj_u32 dirty_logs;
    rmj_u64 total_saved;
    rmj_u64 total_loaded;
    rmj_u64 total_records;
} rmj_sector_delta_store_stats;

/* ---- Delta Log Lifecycle & Recording ---- */
RMJ_API rmj_result rmj_sector_delta_log_create(const rmj_allocator* alloc,
                                               rmj_sector_coord coord,
                                               rmj_sector_delta_log** out_log);
RMJ_API void       rmj_sector_delta_log_destroy(rmj_sector_delta_log* log);
RMJ_API void       rmj_sector_delta_log_clear(rmj_sector_delta_log* log);

RMJ_API rmj_result rmj_sector_delta_add_removed(rmj_sector_delta_log* log, rmj_u64 persistent_id);
RMJ_API rmj_result rmj_sector_delta_add_transform(rmj_sector_delta_log* log, rmj_u64 persistent_id,
                                                  rmj_transform transform);
RMJ_API rmj_result rmj_sector_delta_add_state(rmj_sector_delta_log* log, rmj_u64 persistent_id,
                                              rmj_u32 flags, rmj_u64 state_hash,
                                              const void* data, rmj_u32 size);
RMJ_API rmj_result rmj_sector_delta_add_destruction(rmj_sector_delta_log* log, rmj_u64 persistent_id,
                                                    rmj_u32 fracture_mask, rmj_f32 damage,
                                                    rmj_vec3 impact_point, rmj_vec3 impact_normal);
RMJ_API rmj_result rmj_sector_delta_add_terrain_height(rmj_sector_delta_log* log,
                                                       rmj_u16 gx, rmj_u16 gz, rmj_f32 delta_height);
RMJ_API rmj_result rmj_sector_delta_add_terrain_hole(rmj_sector_delta_log* log,
                                                     rmj_u16 cx, rmj_u16 cz, bool is_hole);

/*
 * Compact redundant entries in-place:
 *  - Sums TERRAIN_HEIGHT deltas targeting the same (gx, gz).
 *  - Keeps only latest TERRAIN_HOLE per (cx, cz).
 *  - Keeps only latest TRANSFORM / STATE / DESTRUCTION per persistent_id.
 *  - Drops TRANSFORM / STATE / DESTRUCTION superseded by ENTITY_REMOVED for that ID.
 */
RMJ_API rmj_result rmj_sector_delta_compact(rmj_sector_delta_log* log);

/*
 * Validate and apply all TERRAIN_HEIGHT and TERRAIN_HOLE records to terrain.
 * Validates coordinates & finiteness before mutating any sample.
 */
RMJ_API rmj_result rmj_sector_delta_apply_to_terrain(const rmj_sector_delta_log* log,
                                                     rmj_terrain_sector* terrain);

/* ---- Terrain Sculpting Brush (atomic, emits exact delta records when log != NULL) ---- */
typedef enum rmj_terrain_brush_mode {
    RMJ_TERRAIN_BRUSH_RAISE = 0,
    RMJ_TERRAIN_BRUSH_LOWER,
    RMJ_TERRAIN_BRUSH_FLATTEN,
    RMJ_TERRAIN_BRUSH_SMOOTH,
    RMJ_TERRAIN_BRUSH_SET_HOLE,
    RMJ_TERRAIN_BRUSH_CLEAR_HOLE
} rmj_terrain_brush_mode;

typedef struct rmj_terrain_brush_desc {
    rmj_terrain_brush_mode mode;
    rmj_f32                center_x;      /* sector-local meters */
    rmj_f32                center_z;      /* sector-local meters */
    rmj_f32                radius;        /* > 0, sector-local meters */
    rmj_f32                strength;      /* raise/lower delta (raw) or [0..1] blend for flatten/smooth */
    rmj_f32                target_height; /* raw target height for FLATTEN */
} rmj_terrain_brush_desc;

/*
 * Apply a smooth cosine-falloff sculpting brush atomically to terrain.
 * If out_log != NULL, appends exact TERRAIN_HEIGHT / TERRAIN_HOLE delta records for
 * every modified sample/cell so the sculpt survives unload/reload.
 */
RMJ_API rmj_result rmj_sector_delta_apply_brush(rmj_terrain_sector* terrain,
                                                const rmj_terrain_brush_desc* brush,
                                                rmj_sector_delta_log* out_log);

/* ---- Serialization & Disk Persistence (caller frees *out_buf with PERSISTENT/SERIALIZATION) ---- */
RMJ_API rmj_result rmj_sector_delta_serialize(const rmj_allocator* alloc,
                                              const rmj_sector_delta_log* log,
                                              rmj_u8** out_buf, rmj_usize* out_size);
RMJ_API rmj_result rmj_sector_delta_deserialize(const rmj_allocator* alloc,
                                                const rmj_u8* buf, rmj_usize buf_size,
                                                rmj_sector_delta_log** out_log);
RMJ_API rmj_result rmj_sector_delta_save_file(const rmj_sector_delta_log* log, const char* path);
RMJ_API rmj_result rmj_sector_delta_load_file(const rmj_allocator* alloc, const char* path,
                                              rmj_sector_delta_log** out_log);
RMJ_API rmj_result rmj_sector_delta_format_path(const char* save_dir, rmj_sector_id id,
                                                char* out_path, rmj_usize out_cap);
RMJ_API rmj_result rmj_sector_delta_save_dir(rmj_sector_delta_log* log, const char* save_dir);
/* Returns RMJ_OK with an empty log if sector file does not exist; fails on corrupt/truncated files. */
RMJ_API rmj_result rmj_sector_delta_load_dir(const rmj_allocator* alloc, const char* save_dir,
                                             rmj_sector_coord coord,
                                             rmj_sector_delta_log** out_log);

/* ---- Sector Delta Store (save-on-unload / load-on-reload coordinator) ---- */
RMJ_API rmj_result rmj_sector_delta_store_create(const rmj_allocator* alloc, const char* save_dir,
                                                 rmj_u32 max_loaded_logs,
                                                 rmj_sector_delta_store** out_store);
RMJ_API void       rmj_sector_delta_store_destroy(rmj_sector_delta_store* store);
/* Load existing delta log for coord (or create empty) and retain it in memory. */
RMJ_API rmj_result rmj_sector_delta_store_load(rmj_sector_delta_store* store,
                                               rmj_sector_coord coord,
                                               rmj_sector_delta_log** out_log);
RMJ_API rmj_sector_delta_log* rmj_sector_delta_store_find(rmj_sector_delta_store* store,
                                                          rmj_sector_coord coord);
/* Persist dirty log atomically (including cleared logs) and drop it from memory (call on sector unload). */
RMJ_API rmj_result rmj_sector_delta_store_save_and_release(rmj_sector_delta_store* store,
                                                           rmj_sector_coord coord);
RMJ_API rmj_result rmj_sector_delta_store_flush_all(rmj_sector_delta_store* store);
RMJ_API void       rmj_sector_delta_store_get_stats(const rmj_sector_delta_store* store,
                                                    rmj_sector_delta_store_stats* out_stats);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_WORLD_SECTOR_DELTA_H */
