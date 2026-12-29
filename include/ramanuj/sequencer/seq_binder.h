#ifndef RAMANUJ_SEQ_BINDER_H
#define RAMANUJ_SEQ_BINDER_H

#include "../ecs/ecs.h"
#include "../jobs/events.h"
#include "sequencer.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Sequencer Live Runtime Binder & Mutable Authoring Model (T3.1 Hardened).
 *
 * Keeps ramanuj::sequencer, ramanuj::animation, ramanuj::audio, and ramanuj::vfx
 * completely decoupled while providing:
 *  - Dynamically sized mutable track/keyframe authoring (rmj_seq_authoring) backing
 *    the Qt6 timeline UI with in-memory RSEQ v2 Undo/Redo snapshots, .rseq file
 *    persistence, target/channel editing, and rmj_seq_author_bake() compilation.
 *  - Live cutscene playback binding (rmj_seq_binder) routing evaluated outputs to:
 *      * ECS transforms (via target_id <-> rmj_entity bindings, stale-entity safe)
 *      * Camera rig & cut callback
 *      * Animation & FACS facial channel callbacks
 *      * Audio / VFX trigger callbacks & rmj_event_bus publishing
 *    with configurable scratch capacities, explicit drop counters, and
 *    RMJ_ERR_CAPACITY signaling whenever any output overflows.
 */

#define RMJ_SEQ_BINDER_MAX_BINDINGS 256U
#define RMJ_SEQ_EVENT_TYPE_CUSTOM   0x53455131U /* 'SEQ1' */

typedef struct rmj_seq_authoring rmj_seq_authoring;
typedef struct rmj_seq_binder    rmj_seq_binder;

/* Compact event-bus payload (guaranteed <= RMJ_EVENT_MAX_PAYLOAD = 128B). */
typedef struct rmj_seq_event_payload {
    rmj_u64 target_id;
    rmj_u64 event_id;
    rmj_u64 payload;
    rmj_f32 seq_time;
    rmj_u32 reserved;
} rmj_seq_event_payload;

typedef struct rmj_seq_binder_stats {
    rmj_u32 last_transforms_dropped;
    rmj_u32 last_anims_dropped;
    rmj_u32 last_facials_dropped;
    rmj_u32 last_triggers_dropped;
    rmj_u64 total_transforms_dropped;
    rmj_u64 total_anims_dropped;
    rmj_u64 total_facials_dropped;
    rmj_u64 total_triggers_dropped;
    rmj_u32 eval_capacity;
    rmj_u32 trigger_capacity;
} rmj_seq_binder_stats;

typedef void (*rmj_seq_camera_cb)(void* ud, rmj_u64 active_cam_id, const rmj_seq_camera_state* cam);
typedef void (*rmj_seq_anim_cb)(void* ud, const rmj_seq_anim_eval* anim);
typedef void (*rmj_seq_facial_cb)(void* ud, const rmj_seq_facial_eval* facial);
typedef void (*rmj_seq_trigger_cb)(void* ud, const rmj_seq_trigger* trigger);

typedef struct rmj_seq_binder_desc {
    rmj_u32              struct_size;
    rmj_u32              version;
    const rmj_allocator* alloc;
    rmj_ecs_world*       ecs;              /* Optional live ECS target */
    rmj_event_bus*       event_bus;        /* Optional event bus sink */
    rmj_u32              event_phase;      /* Delivery phase for RMJ_SEQ_TRACK_EVENT */
    rmj_u32              eval_capacity;    /* Per-category capacity (0 defaults to 256) */
    rmj_u32              trigger_capacity; /* Trigger buffer capacity (0 defaults to 256) */
    rmj_seq_camera_cb    camera_cb;
    rmj_seq_anim_cb      anim_cb;
    rmj_seq_facial_cb    facial_cb;
    rmj_seq_trigger_cb   audio_cb;
    rmj_seq_trigger_cb   vfx_cb;
    void*                user_data;
} rmj_seq_binder_desc;

/* ---- Mutable Authoring Document (used by Editor UI & Tools) ---- */
RMJ_API rmj_result rmj_seq_author_create(const rmj_allocator* alloc, rmj_f32 duration,
                                         rmj_seq_authoring** out_doc);
RMJ_API void       rmj_seq_author_destroy(rmj_seq_authoring* doc);
RMJ_API rmj_result rmj_seq_author_set_duration(rmj_seq_authoring* doc, rmj_f32 duration);
RMJ_API rmj_f32    rmj_seq_author_duration(const rmj_seq_authoring* doc);
RMJ_API rmj_u32    rmj_seq_author_track_count(const rmj_seq_authoring* doc);
RMJ_API rmj_result rmj_seq_author_get_track_info(const rmj_seq_authoring* doc, rmj_u32 track_idx,
                                                 rmj_seq_track_type* out_type, rmj_u64* out_target_id,
                                                 rmj_u32* out_channel_id, char out_name[RMJ_SEQ_NAME_CAP],
                                                 rmj_u32* out_key_count);
RMJ_API rmj_result rmj_seq_author_set_track_target(rmj_seq_authoring* doc, rmj_u32 track_idx,
                                                   rmj_u64 target_id, rmj_u32 channel_id);
RMJ_API rmj_result rmj_seq_author_get_key(const rmj_seq_authoring* doc, rmj_u32 track_idx,
                                          rmj_u32 key_idx, rmj_seq_key* out_key);
RMJ_API rmj_result rmj_seq_author_add_track(rmj_seq_authoring* doc, rmj_seq_track_type type,
                                            rmj_u64 target_id, rmj_u32 channel_id,
                                            const char* name, rmj_u32* out_track_idx);
RMJ_API rmj_result rmj_seq_author_remove_track(rmj_seq_authoring* doc, rmj_u32 track_idx);
/* Inserts key keeping track sorted by time; returns inserted key index if out_key_idx != NULL. */
RMJ_API rmj_result rmj_seq_author_insert_key(rmj_seq_authoring* doc, rmj_u32 track_idx,
                                             const rmj_seq_key* key, rmj_u32* out_key_idx);
RMJ_API rmj_result rmj_seq_author_replace_key(rmj_seq_authoring* doc, rmj_u32 track_idx,
                                              rmj_u32 key_idx, const rmj_seq_key* key,
                                              rmj_u32* out_new_idx);
RMJ_API rmj_result rmj_seq_author_remove_key(rmj_seq_authoring* doc, rmj_u32 track_idx, rmj_u32 key_idx);
RMJ_API rmj_result rmj_seq_author_move_key(rmj_seq_authoring* doc, rmj_u32 track_idx,
                                           rmj_u32 key_idx, rmj_f32 new_time, rmj_u32* out_new_idx);
RMJ_API rmj_result rmj_seq_author_bake(const rmj_seq_authoring* doc, rmj_seq_asset** out_asset);
/* Binary snapshot save/load (RSEQ v2, reads v1/v2) for Undo/Redo and file persistence. */
RMJ_API rmj_result rmj_seq_author_save_bytes(const rmj_seq_authoring* doc, rmj_u8** out_buf,
                                             rmj_usize* out_size);
RMJ_API rmj_result rmj_seq_author_load_bytes(const rmj_allocator* alloc, const rmj_u8* buf,
                                             rmj_usize size, rmj_seq_authoring** out_doc);
RMJ_API rmj_result rmj_seq_author_save_file(const rmj_seq_authoring* doc, const char* path);
RMJ_API rmj_result rmj_seq_author_load_file(const rmj_allocator* alloc, const char* path,
                                            rmj_seq_authoring** out_doc);

/* ---- Live Runtime Binder ---- */
RMJ_API rmj_result rmj_seq_binder_create(const rmj_seq_binder_desc* desc, rmj_seq_binder** out_binder);
RMJ_API void       rmj_seq_binder_destroy(rmj_seq_binder* b);
RMJ_API rmj_result rmj_seq_binder_bind_entity(rmj_seq_binder* b, rmj_u64 target_id, rmj_entity entity);
RMJ_API rmj_result rmj_seq_binder_unbind(rmj_seq_binder* b, rmj_u64 target_id);
RMJ_API void       rmj_seq_binder_get_stats(const rmj_seq_binder* b, rmj_seq_binder_stats* out_stats);
RMJ_API void       rmj_seq_binder_reset_stats(rmj_seq_binder* b);
/* Evaluates player (advancing by dt when playing) and routes outputs; returns RMJ_ERR_CAPACITY if any dropped. */
RMJ_API rmj_result rmj_seq_binder_apply_step(rmj_seq_binder* b, rmj_seq_player* player, rmj_f32 dt);
/* Stateless scrub apply (zero event triggers fired); returns RMJ_ERR_CAPACITY if any dropped. */
RMJ_API rmj_result rmj_seq_binder_apply_at(rmj_seq_binder* b, const rmj_seq_asset* asset, rmj_f32 time_sec);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_SEQ_BINDER_H */
