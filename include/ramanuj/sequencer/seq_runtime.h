#ifndef RAMANUJ_SEQ_RUNTIME_H
#define RAMANUJ_SEQ_RUNTIME_H

#include "../animation/animation_instance.h"
#include "../audio/audio.h"
#include "../human/digital_human.h"
#include "../vfx/vfx.h"
#include "seq_binder.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Sequencer Multi-Subsystem Runtime Bridge (T3.1 #4-#7, T3.2 #19).
 *
 * Connects rmj_seq_binder callbacks directly to real engine runtimes while
 * keeping ramanuj::sequencer, ramanuj::animation, ramanuj::human, ramanuj::audio,
 * and ramanuj::vfx strictly decoupled from one another:
 *  - RMJ_SEQ_TRACK_ANIMATION -> rmj_anim_instance (play / set_time / evaluate)
 *  - RMJ_SEQ_TRACK_FACIAL    -> rmj_facs_rig -> rmj_morph_bank weights (full FACS->morph)
 *  - RMJ_SEQ_TRACK_AUDIO     -> rmj_audio_engine (rmj_audio_voice_play)
 *  - RMJ_SEQ_TRACK_VFX       -> rmj_vfx_runtime (rmj_vfx_spawn_event_burst)
 */

#define RMJ_SEQ_RT_MAX_ANIMS   64U
#define RMJ_SEQ_RT_MAX_FACIALS 32U
#define RMJ_SEQ_RT_MAX_CLIPS   128U
#define RMJ_SEQ_RT_MAX_VFX     128U

typedef struct rmj_seq_runtime_bridge rmj_seq_runtime_bridge;

typedef struct rmj_seq_runtime_stats {
    rmj_u32 anim_applied;
    rmj_u32 anim_misses;
    rmj_u32 facial_applied;
    rmj_u32 facial_misses;
    rmj_u32 audio_triggered;
    rmj_u32 audio_misses;
    rmj_u32 vfx_triggered;
    rmj_u32 vfx_misses;
} rmj_seq_runtime_stats;

RMJ_API rmj_result rmj_seq_runtime_create(const rmj_allocator* alloc,
                                          rmj_audio_engine* audio_eng,
                                          rmj_vfx_runtime* vfx_rt,
                                          rmj_seq_runtime_bridge** out_bridge);
RMJ_API void       rmj_seq_runtime_destroy(rmj_seq_runtime_bridge* br);

/* Register/unregister an animation clip asset ID -> rmj_anim_clip_h mapping. */
RMJ_API rmj_result rmj_seq_runtime_register_anim_clip(rmj_seq_runtime_bridge* br,
                                                      rmj_u64 clip_asset_id,
                                                      rmj_anim_clip_h clip);
RMJ_API rmj_result rmj_seq_runtime_unregister_anim_clip(rmj_seq_runtime_bridge* br,
                                                        rmj_u64 clip_asset_id);
/* Bind/unbind a Sequencer target_id -> live rmj_anim_instance* (evaluates pose + skin mats). */
RMJ_API rmj_result rmj_seq_runtime_bind_anim_target(rmj_seq_runtime_bridge* br,
                                                    rmj_u64 target_id,
                                                    rmj_anim_instance* inst,
                                                    bool compute_skin);
RMJ_API rmj_result rmj_seq_runtime_unbind_anim_target(rmj_seq_runtime_bridge* br,
                                                      rmj_u64 target_id);

/*
 * Bind/unbind a Sequencer target_id -> live FACS rig + caller-owned AU/target weight arrays.
 * Optional morph_bank evaluates CPU vertex buffers whenever base_pos/out_pos are supplied.
 */
RMJ_API rmj_result rmj_seq_runtime_bind_facial_target(rmj_seq_runtime_bridge* br,
                                                      rmj_u64 target_id,
                                                      const rmj_facs_rig* rig,
                                                      rmj_f32* au_weights,
                                                      rmj_u32 au_cap,
                                                      rmj_f32* out_morph_weights,
                                                      rmj_u32 morph_cap);
RMJ_API rmj_result rmj_seq_runtime_unbind_facial_target(rmj_seq_runtime_bridge* br,
                                                        rmj_u64 target_id);

/* Register/unregister an audio clip asset ID -> rmj_audio_clip_h mapping. */
RMJ_API rmj_result rmj_seq_runtime_register_audio_clip(rmj_seq_runtime_bridge* br,
                                                       rmj_u64 clip_asset_id,
                                                       rmj_audio_clip_h clip);
RMJ_API rmj_result rmj_seq_runtime_unregister_audio_clip(rmj_seq_runtime_bridge* br,
                                                         rmj_u64 clip_asset_id);
/* Register/unregister a VFX system asset ID -> rmj_vfx_system_def* mapping (refcounted). */
RMJ_API rmj_result rmj_seq_runtime_register_vfx_system(rmj_seq_runtime_bridge* br,
                                                       rmj_u64 system_asset_id,
                                                       const rmj_vfx_system_def* sys_def);
RMJ_API rmj_result rmj_seq_runtime_unregister_vfx_system(rmj_seq_runtime_bridge* br,
                                                         rmj_u64 system_asset_id);

/* Populate callbacks on rmj_seq_binder_desc to route straight into this bridge. */
RMJ_API void rmj_seq_runtime_attach_to_binder_desc(rmj_seq_runtime_bridge* br,
                                                   rmj_seq_binder_desc* inout_desc);

/* After stepping the binder, call to solve all bound FACS rigs -> morph target weights. */
RMJ_API rmj_result rmj_seq_runtime_flush_facials(rmj_seq_runtime_bridge* br);
RMJ_API void       rmj_seq_runtime_get_stats(const rmj_seq_runtime_bridge* br,
                                             rmj_seq_runtime_stats* out_stats);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_SEQ_RUNTIME_H */
