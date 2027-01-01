#ifndef RAMANUJ_AUDIO_INTERNAL_H
#define RAMANUJ_AUDIO_INTERNAL_H

#include "ramanuj/audio/audio.h"

#define RMJ_HRTF_AZ_BINS  36U  /* 10-degree azimuth spacing [0..360) */
#define RMJ_HRTF_EL_BINS  7U   /* -45, -30, -15, 0, +15, +30, +45 deg */
#define RMJ_HRTF_TAPS     64U  /* power of two for circular voice history */

typedef struct rmj_hrtf_bd_coef {
    rmj_f32 b0;
    rmj_f32 b1;
    rmj_f32 a1;
} rmj_hrtf_bd_coef;

typedef struct rmj_hrtf_bank {
    rmj_u32          sample_rate;
    /* Pinna elevation notch + front/back spectral tilt + shoulder bounce FIR (zero ITD truncation) */
    rmj_f32          ir_l[RMJ_HRTF_EL_BINS][RMJ_HRTF_AZ_BINS][RMJ_HRTF_TAPS];
    rmj_f32          ir_r[RMJ_HRTF_EL_BINS][RMJ_HRTF_AZ_BINS][RMJ_HRTF_TAPS];
    /* Exact causal 1-pole Brown-Duda head-shadowing shelf per ear (untruncated at 8k..192k Hz) */
    rmj_hrtf_bd_coef bd_l[RMJ_HRTF_EL_BINS][RMJ_HRTF_AZ_BINS];
    rmj_hrtf_bd_coef bd_r[RMJ_HRTF_EL_BINS][RMJ_HRTF_AZ_BINS];
    /* Exact Woodworth spherical-head ITD delay in samples (applied in decoupled voice delay line) */
    rmj_f32          itd_l[RMJ_HRTF_EL_BINS][RMJ_HRTF_AZ_BINS];
    rmj_f32          itd_r[RMJ_HRTF_EL_BINS][RMJ_HRTF_AZ_BINS];
} rmj_hrtf_bank;

rmj_result rmj_hrtf_bank_create(const rmj_allocator* alloc, rmj_u32 sample_rate, rmj_hrtf_bank** out_bank);
void       rmj_hrtf_bank_destroy(const rmj_allocator* alloc, rmj_hrtf_bank* bank);

/*
 * Bilinearly interpolate stereo pinna/shoulder FIRs, Brown-Duda 1-pole shelf coefficients,
 * and exact Woodworth ITD delays (samples) for a listener-space unit direction:
 *  - side  = dot(dir, listener_right)   [-1 left .. +1 right]
 *  - front = dot(dir, listener_forward) [-1 back .. +1 front]
 *  - up    = dot(dir, listener_up)      [-1 down .. +1 up]
 */
void rmj_hrtf_sample_direction(const rmj_hrtf_bank* bank,
                               rmj_f32 side, rmj_f32 front, rmj_f32 up,
                               rmj_f32 out_l[RMJ_HRTF_TAPS],
                               rmj_f32 out_r[RMJ_HRTF_TAPS],
                               rmj_hrtf_bd_coef* out_bd_l,
                               rmj_hrtf_bd_coef* out_bd_r,
                               rmj_f32* out_itd_l,
                               rmj_f32* out_itd_r);

#endif /* RAMANUJ_AUDIO_INTERNAL_H */
