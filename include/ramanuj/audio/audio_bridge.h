#ifndef RAMANUJ_AUDIO_BRIDGE_H
#define RAMANUJ_AUDIO_BRIDGE_H

#include "audio.h"
#include "../physics/physics.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Audio <-> Physics Occlusion Integration Bridge (B4).
 *
 * Keeps ramanuj::audio pure (zero physics header dependency) while providing
 * smooth multi-ray aperture occlusion queries backed by rmj_physics_raycast_ignore_list:
 *  - Center ray + tangent-disc aperture rays give smooth partial doorway diffraction.
 *  - Optional material absorption callback maps hit rigid bodies to [0..1] absorption.
 *  - Temporal exponential smoothing eliminates abrupt filter clicks.
 */

typedef rmj_f32 (*rmj_audio_material_absorption_fn)(rmj_phys_body_h hit_body, void* user_data);

typedef struct rmj_audio_occlusion_desc {
    rmj_u32                            layer_mask;        /* 0 defaults to UINT32_MAX */
    rmj_u32                            sample_count;      /* 1..9 (0 defaults to 5: center + 4 disc) */
    rmj_f32                            aperture_radius;   /* meters around source (0 defaults to 0.35) */
    rmj_f32                            default_absorption;/* [0..1] when callback NULL (0 defaults to 0.85) */
    rmj_audio_material_absorption_fn   absorption_fn;     /* optional per-body acoustic absorption */
    void*                              absorption_ud;
    const rmj_phys_body_h*             ignore_bodies;
    rmj_u32                            ignore_count;
} rmj_audio_occlusion_desc;

/* Compute instantaneous acoustic occlusion in [0..1] between listener and source positions. */
RMJ_API rmj_result rmj_audio_occlusion_query(const rmj_physics_world* phys,
                                             rmj_vec3 listener_pos,
                                             rmj_vec3 source_pos,
                                             const rmj_audio_occlusion_desc* desc,
                                             rmj_f32* out_occlusion);

/* Exponentially smooth occlusion toward target over dt_sec (rate_hz e.g. 8.0). */
RMJ_API rmj_f32 rmj_audio_occlusion_smooth(rmj_f32 current,
                                           rmj_f32 target,
                                           rmj_f32 dt_sec,
                                           rmj_f32 rate_hz);

/*
 * Query physics occlusion, smooth *io_smoothed_occ, and update voice spatial state.
 * When use_cmd_queue == true, pushes via lock-free SPSC rmj_audio_cmd_set_spatial()
 * (safe while audio output thread owns rmj_audio_mix_block).
 */
RMJ_API rmj_result rmj_audio_bridge_update_voice(rmj_audio_engine* audio,
                                                 const rmj_physics_world* phys,
                                                 rmj_audio_voice_h voice,
                                                 rmj_vec3 listener_pos,
                                                 rmj_vec3 source_pos,
                                                 rmj_vec3 source_vel,
                                                 const rmj_audio_occlusion_desc* desc,
                                                 rmj_f32 dt_sec,
                                                 rmj_f32 smooth_rate_hz,
                                                 rmj_f32* io_smoothed_occ,
                                                 bool use_cmd_queue);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_AUDIO_BRIDGE_H */
