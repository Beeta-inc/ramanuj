#ifndef RAMANUJ_SEQUENCER_H
#define RAMANUJ_SEQUENCER_H

#include "../core/alloc.h"
#include "../core/handle.h"
#include "../core/math.h"
#include "../core/result.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Sequencer / Cutscene Timeline Runtime (T3.1 Hardened).
 *
 * Guarantees:
 *  - Pure C11, zero Vulkan/Qt/OS/ECS/physics/audio-device dependencies.
 *  - Immutable shared sequence asset (rmj_seq_asset) separated from per-playback
 *    state (rmj_seq_player) with atomic ref-counting and generation safety.
 *  - Full track coverage: CAMERA_RIG, CAMERA_CUT, TRANSFORM, ANIMATION, FACIAL
 *    (FACS/morph weights), AUDIO, VFX, and EVENT triggers.
 *  - Interpolation: STEP, LINEAR, CUBIC (Catmull-Rom), and BEZIER (cubic Hermite
 *    with explicit per-key tangent_in / tangent_out controls).
 *  - Stateless evaluate(t) for editor scrubbing, deterministic replay, and cinematics,
 *    plus crossing-accurate trigger emission across forward, reverse, and loop wraps
 *    (zero double-fire on seam boundaries).
 *  - Explicit overflow accounting for EVERY output array (transforms, anims, facials,
 *    and triggers) — zero silent drops.
 *  - Zero per-frame heap allocations during evaluation.
 *  - Portable field-by-field RSEQ binary codec (writes v2, reads v1 and v2).
 */

#define RMJ_SEQ_MAX_TRACKS_DEFAULT 64U
#define RMJ_SEQ_MAX_TRACKS_LIMIT   4096U
#define RMJ_SEQ_MAX_KEYS_PER_TRACK 65536U
#define RMJ_SEQ_NAME_CAP           64U

typedef struct rmj_seq_asset  rmj_seq_asset;
typedef struct rmj_seq_player rmj_seq_player;

typedef enum rmj_seq_track_type {
    RMJ_SEQ_TRACK_CAMERA_RIG = 0,
    RMJ_SEQ_TRACK_CAMERA_CUT = 1,
    RMJ_SEQ_TRACK_TRANSFORM  = 2,
    RMJ_SEQ_TRACK_ANIMATION  = 3,
    RMJ_SEQ_TRACK_FACIAL     = 4,
    RMJ_SEQ_TRACK_AUDIO      = 5,
    RMJ_SEQ_TRACK_VFX        = 6,
    RMJ_SEQ_TRACK_EVENT      = 7
} rmj_seq_track_type;

typedef enum rmj_seq_interp {
    RMJ_SEQ_INTERP_STEP   = 0,
    RMJ_SEQ_INTERP_LINEAR = 1,
    RMJ_SEQ_INTERP_CUBIC  = 2, /* Catmull-Rom smooth interpolation */
    RMJ_SEQ_INTERP_BEZIER = 3  /* Cubic Hermite / Bezier using tangent_in & tangent_out */
} rmj_seq_interp;

typedef struct rmj_seq_camera_state {
    rmj_vec3 pos;
    rmj_quat rot;
    rmj_f32  fov_y_rad;
    rmj_f32  focus_dist;
    rmj_f32  aperture;
} rmj_seq_camera_state;

typedef struct rmj_seq_key {
    rmj_f32        time;
    rmj_seq_interp interp;
    /* Per-key Bezier/Hermite curve slopes (dv/dt) used when interp == RMJ_SEQ_INTERP_BEZIER. */
    rmj_f32        in_tangent;
    rmj_f32        out_tangent;
    union {
        rmj_seq_camera_state camera;
        rmj_u64              camera_cut_id;
        rmj_transform        transform;
        struct {
            rmj_u64 clip_asset_id;
            rmj_f32 clip_offset;
            rmj_f32 play_rate;
            rmj_f32 weight;
            bool    looping;
        } anim;
        rmj_f32 facial_weight;
        struct {
            rmj_u64 clip_asset_id;
            rmj_u32 bus_id;
            rmj_f32 gain;
        } audio;
        struct {
            rmj_u64  system_asset_id;
            rmj_u32  burst_count;
            rmj_vec3 local_offset;
        } vfx;
        struct {
            rmj_u64 event_id;
            rmj_u64 payload;
        } event;
    } data;
} rmj_seq_key;

typedef struct rmj_seq_track_desc {
    rmj_seq_track_type type;
    rmj_u64            target_id;   /* Entity/actor/camera/channel stable ID */
    rmj_u32            channel_id;  /* Facial/morph channel index or sub-slot */
    char               name[RMJ_SEQ_NAME_CAP];
    const rmj_seq_key* keys;
    rmj_u32            key_count;
} rmj_seq_track_desc;

typedef struct rmj_seq_asset_desc {
    rmj_u32                   struct_size;
    rmj_u32                   version;
    const rmj_allocator*      alloc;
    rmj_f32                   duration; /* > 0 seconds */
    const rmj_seq_track_desc* tracks;
    rmj_u32                   track_count;
} rmj_seq_asset_desc;

typedef struct rmj_seq_anim_eval {
    rmj_u64 target_id;
    rmj_u64 clip_asset_id;
    rmj_f32 sample_time;
    rmj_f32 weight;
    bool    looping;
} rmj_seq_anim_eval;

typedef struct rmj_seq_transform_eval {
    rmj_u64       target_id;
    rmj_transform transform;
} rmj_seq_transform_eval;

typedef struct rmj_seq_facial_eval {
    rmj_u64 target_id;
    rmj_u32 channel_id;
    rmj_f32 weight;
} rmj_seq_facial_eval;

typedef struct rmj_seq_trigger {
    rmj_seq_track_type type;      /* AUDIO, VFX, or EVENT */
    rmj_u64            target_id;
    rmj_f32            time;
    rmj_u64            asset_or_event_id;
    rmj_u64            payload;
    rmj_u32            bus_or_burst;
    rmj_f32            gain;
    rmj_vec3           local_offset;
} rmj_seq_trigger;

typedef struct rmj_seq_eval_out {
    bool                    has_camera;
    rmj_u64                 active_camera_id;
    rmj_seq_camera_state    camera;
    rmj_seq_transform_eval* transforms;
    rmj_u32                 transform_cap;
    rmj_u32                 transform_count;
    rmj_u32                 transforms_dropped;
    rmj_seq_anim_eval*      anims;
    rmj_u32                 anim_cap;
    rmj_u32                 anim_count;
    rmj_u32                 anims_dropped;
    rmj_seq_facial_eval*    facials;
    rmj_u32                 facial_cap;
    rmj_u32                 facial_count;
    rmj_u32                 facials_dropped;
    rmj_seq_trigger*        triggers;
    rmj_u32                 trigger_cap;
    rmj_u32                 trigger_count;
    rmj_u32                 triggers_dropped;
} rmj_seq_eval_out;

RMJ_API rmj_result rmj_seq_asset_create(const rmj_seq_asset_desc* desc, rmj_seq_asset** out_asset);
RMJ_API void       rmj_seq_asset_destroy(rmj_seq_asset* asset);
RMJ_API rmj_f32    rmj_seq_asset_duration(const rmj_seq_asset* asset);
RMJ_API rmj_u32    rmj_seq_asset_track_count(const rmj_seq_asset* asset);
RMJ_API rmj_result rmj_seq_asset_get_track_info(const rmj_seq_asset* asset, rmj_u32 track_idx,
                                                rmj_seq_track_type* out_type, rmj_u64* out_target_id,
                                                rmj_u32* out_channel_id, char out_name[RMJ_SEQ_NAME_CAP],
                                                rmj_u32* out_key_count);
RMJ_API rmj_result rmj_seq_asset_get_key(const rmj_seq_asset* asset, rmj_u32 track_idx,
                                         rmj_u32 key_idx, rmj_seq_key* out_key);

/* Stateless pose/camera/facial evaluation at exact time t (zero allocations). */
RMJ_API rmj_result rmj_seq_evaluate_at(const rmj_seq_asset* asset, rmj_f32 time_sec, rmj_seq_eval_out* out);

/* Stateful playback controller (holds atomic ref on asset so asset can be freed safely). */
RMJ_API rmj_result rmj_seq_player_create(const rmj_allocator* alloc, rmj_seq_asset* asset, rmj_seq_player** out_player);
RMJ_API void       rmj_seq_player_destroy(rmj_seq_player* p);
RMJ_API void       rmj_seq_player_play(rmj_seq_player* p);
RMJ_API void       rmj_seq_player_pause(rmj_seq_player* p);
RMJ_API void       rmj_seq_player_stop(rmj_seq_player* p);
RMJ_API rmj_result rmj_seq_player_set_rate(rmj_seq_player* p, rmj_f32 rate);
RMJ_API void       rmj_seq_player_set_looping(rmj_seq_player* p, bool looping);
RMJ_API rmj_result rmj_seq_player_seek(rmj_seq_player* p, rmj_f32 time_sec);
RMJ_API rmj_f32    rmj_seq_player_time(const rmj_seq_player* p);
RMJ_API rmj_result rmj_seq_player_step(rmj_seq_player* p, rmj_f32 dt, rmj_seq_eval_out* out);

/* Binary serialization (RSEQ v2 writer, backwards-compatible v1/v2 reader, CRC-32 framed via rmj_codec). */
RMJ_API rmj_result rmj_seq_asset_save_binary(const rmj_allocator* alloc, const rmj_seq_asset* asset,
                                             rmj_u8** out_buf, rmj_usize* out_size);
RMJ_API rmj_result rmj_seq_asset_load_binary(const rmj_allocator* alloc, const rmj_u8* buf,
                                             rmj_usize size, rmj_seq_asset** out_asset);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_SEQUENCER_H */
