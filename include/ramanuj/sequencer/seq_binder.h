#ifndef RAMANUJ_SEQ_BINDER_H
#define RAMANUJ_SEQ_BINDER_H

#include "../ecs/ecs.h"
#include "../jobs/events.h"
#include "sequencer.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Sequencer Live Runtime Binder & Mutable Authoring Model (T3.1).
 *
 * Keeps ramanuj::sequencer, ramanuj::animation, ramanuj::audio, and ramanuj::vfx
 * completely decoupled while providing:
 *  - Mutable track/keyframe authoring (rmj_seq_authoring) backing the Qt6 timeline
 *    UI with .rseq file persistence and rmj_seq_author_bake() compilation.
 *  - Live cutscene playback binding (rmj_seq_binder) routing evaluated outputs to:
 *      * ECS transforms (via target_id <-> rmj_entity bindings, stale-entity safe)
 *      * Camera rig & cut callback
 *      * Animation & FACS facial channel callbacks
 *      * Audio / VFX trigger callbacks & rmj_event_bus publishing
 */

#define RMJ_SEQ_BINDER_MAX_BINDINGS 128U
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

typedef void (*rmj_seq_camera_cb)(void* ud, rmj_u64 active_cam_id, const rmj_seq_camera_state* cam);
typedef void (*rmj_seq_anim_cb)(void* ud, const rmj_seq_anim_eval* anim);
typedef void (*rmj_seq_facial_cb)(void* ud, const rmj_seq_facial_eval* facial);
typedef void (*rmj_seq_trigger_cb)(void* ud, const rmj_seq_trigger* trigger);

typedef struct rmj_seq_binder_desc {
    rmj_u32              struct_size;
    rmj_u32              version;
    const rmj_allocator* alloc;
    rmj_ecs_world*       ecs;          /* Optional live ECS target */
    rmj_event_bus*       event_bus;    /* Optional event bus sink */
    rmj_u32              event_phase;  /* Delivery phase for RMJ_SEQ_TRACK_EVENT */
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
RMJ_API rmj_result rmj_seq_author_get_key(const rmj_seq_authoring* doc, rmj_u32 track_idx,
                                          rmj_u32 key_idx, rmj_seq_key* out_key);
RMJ_API rmj_result rmj_seq_author_add_track(rmj_seq_authoring* doc, rmj_seq_track_type type,
                                            rmj_u64 target_id, rmj_u32 channel_id,
                                            const char* name, rmj_u32* out_track_idx);
RMJ_API rmj_result rmj_seq_author_remove_track(rmj_seq_authoring* doc, rmj_u32 track_idx);
/* Inserts key keeping track sorted by time; returns inserted key index if out_key_idx != NULL. */
RMJ_API rmj_result rmj_seq_author_insert_key(rmj_seq_authoring* doc, rmj_u32 track_idx,
                                             const rmj_seq_key* key, rmj_u32* out_key_idx);
RMJ_API rmj_result rmj_seq_author_remove_key(rmj_seq_authoring* doc, rmj_u32 track_idx, rmj_u32 key_idx);
RMJ_API rmj_result rmj_seq_author_move_key(rmj_seq_authoring* doc, rmj_u32 track_idx,
                                           rmj_u32 key_idx, rmj_f32 new_time, rmj_u32* out_new_idx);
RMJ_API rmj_result rmj_seq_author_bake(const rmj_seq_authoring* doc, rmj_seq_asset** out_asset);
RMJ_API rmj_result rmj_seq_author_save_file(const rmj_seq_authoring* doc, const char* path);
RMJ_API rmj_result rmj_seq_author_load_file(const rmj_allocator* alloc, const char* path,
                                            rmj_seq_authoring** out_doc);

/* ---- Live Runtime Binder ---- */
RMJ_API rmj_result rmj_seq_binder_create(const rmj_seq_binder_desc* desc, rmj_seq_binder** out_binder);
RMJ_API void       rmj_seq_binder_destroy(rmj_seq_binder* b);
RMJ_API rmj_result rmj_seq_binder_bind_entity(rmj_seq_binder* b, rmj_u64 target_id, rmj_entity entity);
RMJ_API rmj_result rmj_seq_binder_unbind(rmj_seq_binder* b, rmj_u64 target_id);
/* Evaluates player (advancing by dt when playing) and routes transforms/camera/anim/facial/triggers. */
RMJ_API rmj_result rmj_seq_binder_apply_step(rmj_seq_binder* b, rmj_seq_player* player, rmj_f32 dt);
/* Stateless scrub apply (zero event triggers fired). */
RMJ_API rmj_result rmj_seq_binder_apply_at(rmj_seq_binder* b, const rmj_seq_asset* asset, rmj_f32 time_sec);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_SEQ_BINDER_H */
