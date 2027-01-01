#include "audio_internal.h"

#include <math.h>
#include <string.h>

/*
 * Analytical spherical-head binaural HRTF filter bank (valid across 8 kHz .. 192 kHz):
 *  - Decoupled exact Woodworth ITD (head radius 8.75 cm, c = 343 m/s) in samples,
 *    applied via per-voice fractional-sample delay line (zero clamping at 96/192 kHz).
 *  - Exact causal 1-pole Brown-Duda (1998) spherical-head shadowing shelf:
 *        H(s) = (1 + alpha * s/w0) / (1 + s/w0)
 *    which preserves unity gain at DC/LF and shadows/boosts HF accurately per ear
 *    (untruncated infinite decay at every sample rate).
 *  - Centered 64-tap pinna elevation notch (concha/helix cue shifting 6.2..10.5 kHz),
 *    front/back spectral tilt, and shoulder-bounce cue below the horizon.
 */

#define RMJ_HRTF_HEAD_RADIUS_M 0.0875
#define RMJ_HRTF_EAR_ANGLE_RAD (80.0 * 3.14159265358979323846 / 180.0)
#define RMJ_HRTF_BASE_DELAY    16.0 /* centered so half_win=14 fits completely at 8k..192k Hz */

static rmj_f64 clamp_d(rmj_f64 x, rmj_f64 lo, rmj_f64 hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static rmj_f64 sinc_d(rmj_f64 x) {
    if (fabs(x) < 1e-9) return 1.0;
    rmj_f64 px = 3.14159265358979323846 * x;
    return sin(px) / px;
}

/*
 * Woodworth spherical-head path delay (seconds) from incidence angle theta in [0, pi],
 * where theta = 0 is directly facing the ear and theta = pi is opposite the head.
 */
static rmj_f64 woodworth_delay_sec(rmj_f64 theta) {
    const rmj_f64 a_over_c = RMJ_HRTF_HEAD_RADIUS_M / (rmj_f64)RMJ_AUDIO_SPEED_OF_SOUND;
    const rmj_f64 half_pi = 1.5707963267948966;
    if (theta <= half_pi) {
        return a_over_c * (1.0 - cos(theta));
    }
    return a_over_c * (1.0 + (theta - half_pi));
}

static rmj_hrtf_bd_coef compute_brown_duda_coef(rmj_u32 sr, rmj_f64 cos_alpha) {
    const rmj_f64 w0 = (rmj_f64)RMJ_AUDIO_SPEED_OF_SOUND / RMJ_HRTF_HEAD_RADIUS_M; /* ~3920 rad/s */
    const rmj_f64 alpha_min = 0.14; /* deep contralateral HF shadow (~-17 dB) */
    /* Map cos_alpha = +1 (ipsilateral) -> boost ~2.0, -1 (contralateral) -> shadow ~0.14 */
    rmj_f64 alpha_bd = (1.0 + alpha_min * 0.5) - (1.0 - alpha_min * 0.5) * (-cos_alpha);
    alpha_bd = clamp_d(alpha_bd, alpha_min, 2.0);
    /* Bilinear transform of H(s) = (1 + alpha*s/w0) / (1 + s/w0): H(DC)=1, H(Nyquist)~alpha */
    rmj_f64 k = 2.0 * (rmj_f64)sr / w0;
    rmj_f64 denom = 1.0 + k;
    rmj_hrtf_bd_coef c;
    c.b0 = (rmj_f32)((1.0 + alpha_bd * k) / denom);
    c.b1 = (rmj_f32)((1.0 - alpha_bd * k) / denom);
    c.a1 = (rmj_f32)((1.0 - k) / denom);
    return c;
}

static void synth_pinna_ir(rmj_f32* out_ir, rmj_u32 sr, rmj_f64 elev_rad, rmj_f64 front_ness) {
    rmj_f64 fs = (rmj_f64)sr;
    rmj_f64 tmp[RMJ_HRTF_TAPS];
    const rmj_f64 half_win = 14.0;
    const rmj_f64 pi = 3.14159265358979323846;

    /* 1. Centered bandlimited impulse via Hann-windowed sinc (fits cleanly inside [2..30]) */
    rmj_f64 norm_sum = 0.0;
    for (rmj_u32 n = 0U; n < RMJ_HRTF_TAPS; ++n) {
        rmj_f64 d = (rmj_f64)n - RMJ_HRTF_BASE_DELAY;
        if (fabs(d) >= half_win) {
            tmp[n] = 0.0;
        } else {
            rmj_f64 win = 0.5 * (1.0 + cos(pi * d / half_win));
            tmp[n] = sinc_d(d * 0.92) * win;
        }
        norm_sum += tmp[n];
    }
    if (fabs(norm_sum) > 1e-6) {
        rmj_f64 inv = 1.0 / norm_sum;
        for (rmj_u32 n = 0U; n < RMJ_HRTF_TAPS; ++n) tmp[n] *= inv;
    }

    /* 2. Pinna elevation spectral notch (6.2 kHz below .. 10.5 kHz above) + front-back cue */
    rmj_f64 elev_norm = clamp_d((elev_rad + (pi * 0.25)) / (pi * 0.5), 0.0, 1.0);
    rmj_f64 notch_hz = 6200.0 + elev_norm * 4300.0;
    if (notch_hz > fs * 0.44) notch_hz = fs * 0.44;
    rmj_f64 nw0 = 2.0 * pi * notch_hz / fs;
    rmj_f64 ncw = cos(nw0), nsw = sin(nw0);
    rmj_f64 nq = 2.4;
    rmj_f64 nalpha = nsw / (2.0 * nq);
    rmj_f64 na_lin = (front_ness >= 0.0) ? 0.52 : 0.34; /* deeper pinna notch behind */
    rmj_f64 nb0 = 1.0 + nalpha * na_lin;
    rmj_f64 nb1 = -2.0 * ncw;
    rmj_f64 nb2 = 1.0 - nalpha * na_lin;
    rmj_f64 na0 = 1.0 + nalpha / na_lin;
    rmj_f64 na1 = -2.0 * ncw;
    rmj_f64 na2 = 1.0 - nalpha / na_lin;
    rmj_f64 ninv = 1.0 / na0;
    nb0 *= ninv; nb1 *= ninv; nb2 *= ninv;
    na1 *= ninv; na2 *= ninv;

    rmj_f64 z1 = 0.0, z2 = 0.0;
    rmj_f64 lp_prev = 0.0;
    rmj_f64 lp_cut = (front_ness < 0.0) ? clamp_d(0.45 + 0.35 * (1.0 + front_ness), 0.35, 1.0) : 1.0;
    rmj_f64 rear_damp = (front_ness < 0.0) ? (1.0 + 0.18 * front_ness) : 1.0;

    rmj_f64 filtered[RMJ_HRTF_TAPS];
    for (rmj_u32 n = 0U; n < RMJ_HRTF_TAPS; ++n) {
        rmj_f64 x = tmp[n];
        rmj_f64 y = nb0 * x + z1;
        z1 = nb1 * x - na1 * y + z2;
        z2 = nb2 * x - na2 * y;
        if (lp_cut < 0.999) {
            lp_prev = lp_prev + lp_cut * (y - lp_prev);
            y = lp_prev;
        }
        filtered[n] = y * rear_damp;
    }

    /* Subtle shoulder bounce tap when source is below horizon (clamped well inside 64 taps) */
    rmj_u32 sh_tap = (rmj_u32)clamp_d(0.00055 * fs, 4.0, 24.0);
    rmj_f64 sh_gain = (elev_rad < 0.0) ? clamp_d(-elev_rad / (pi * 0.25), 0.0, 1.0) * 0.16 : 0.0;

    for (rmj_u32 n = 0U; n < RMJ_HRTF_TAPS; ++n) {
        rmj_f64 v = filtered[n];
        if (sh_gain > 0.0 && n >= sh_tap) v += filtered[n - sh_tap] * sh_gain;
        if (n >= RMJ_HRTF_TAPS - 6U) {
            rmj_f64 t = (rmj_f64)(RMJ_HRTF_TAPS - 1U - n) / 6.0;
            v *= 0.5 * (1.0 - cos(pi * t));
        }
        out_ir[n] = (rmj_f32)(v * 0.72);
    }
}

rmj_result rmj_hrtf_bank_create(const rmj_allocator* alloc, rmj_u32 sample_rate, rmj_hrtf_bank** out_bank) {
    if (!out_bank || sample_rate < 8000U || sample_rate > 192000U) return RMJ_ERR_INVALID_ARG;
    *out_bank = NULL;
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_hrtf_bank* bank = (rmj_hrtf_bank*)rmj_alloc_aligned(
        a, sizeof(*bank), _Alignof(rmj_hrtf_bank), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    if (!bank) return RMJ_ERR_OUT_OF_MEMORY;
    memset(bank, 0, sizeof(*bank));
    bank->sample_rate = sample_rate;

    const rmj_f64 pi = 3.14159265358979323846;
    const rmj_f64 ear_sx = sin(RMJ_HRTF_EAR_ANGLE_RAD);
    const rmj_f64 ear_cz = -cos(RMJ_HRTF_EAR_ANGLE_RAD); /* forward is -Z */

    for (rmj_u32 ei = 0U; ei < RMJ_HRTF_EL_BINS; ++ei) {
        rmj_f64 elev_deg = -45.0 + (rmj_f64)ei * 15.0;
        rmj_f64 elev_rad = elev_deg * (pi / 180.0);
        rmj_f64 ce = cos(elev_rad);

        for (rmj_u32 ai = 0U; ai < RMJ_HRTF_AZ_BINS; ++ai) {
            rmj_f64 az_rad = ((rmj_f64)ai / (rmj_f64)RMJ_HRTF_AZ_BINS) * (2.0 * pi);
            rmj_f64 dx = sin(az_rad) * ce;
            rmj_f64 dz = -cos(az_rad) * ce; /* +1 front => dz = -1 */
            rmj_f64 front_ness = -dz;

            rmj_f64 cos_l = clamp_d(dx * (-ear_sx) + dz * ear_cz, -1.0, 1.0);
            rmj_f64 cos_r = clamp_d(dx * ear_sx + dz * ear_cz, -1.0, 1.0);
            rmj_f64 th_l = acos(cos_l);
            rmj_f64 th_r = acos(cos_r);

            bank->itd_l[ei][ai] = (rmj_f32)(woodworth_delay_sec(th_l) * (rmj_f64)sample_rate);
            bank->itd_r[ei][ai] = (rmj_f32)(woodworth_delay_sec(th_r) * (rmj_f64)sample_rate);
            bank->bd_l[ei][ai] = compute_brown_duda_coef(sample_rate, cos_l);
            bank->bd_r[ei][ai] = compute_brown_duda_coef(sample_rate, cos_r);

            synth_pinna_ir(bank->ir_l[ei][ai], sample_rate, elev_rad, front_ness);
            synth_pinna_ir(bank->ir_r[ei][ai], sample_rate, elev_rad, front_ness);
        }
    }
    *out_bank = bank;
    return RMJ_OK;
}

void rmj_hrtf_bank_destroy(const rmj_allocator* alloc, rmj_hrtf_bank* bank) {
    if (!bank) return;
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_free_aligned(a, bank, sizeof(*bank), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
}

void rmj_hrtf_sample_direction(const rmj_hrtf_bank* bank,
                               rmj_f32 side, rmj_f32 front, rmj_f32 up,
                               rmj_f32 out_l[RMJ_HRTF_TAPS],
                               rmj_f32 out_r[RMJ_HRTF_TAPS],
                               rmj_hrtf_bd_coef* out_bd_l,
                               rmj_hrtf_bd_coef* out_bd_r,
                               rmj_f32* out_itd_l,
                               rmj_f32* out_itd_r) {
    if (!bank || !out_l || !out_r) return;
    const rmj_f64 pi = 3.14159265358979323846;

    rmj_f64 az = atan2((rmj_f64)side, (rmj_f64)front); /* 0=front, +pi/2=right, -pi/2=left */
    if (az < 0.0) az += 2.0 * pi;
    rmj_f64 az_f = (az / (2.0 * pi)) * (rmj_f64)RMJ_HRTF_AZ_BINS;
    rmj_u32 a0 = ((rmj_u32)floor(az_f)) % RMJ_HRTF_AZ_BINS;
    rmj_u32 a1 = (a0 + 1U) % RMJ_HRTF_AZ_BINS;
    rmj_f32 wa = (rmj_f32)(az_f - floor(az_f));
    rmj_f32 wa0 = 1.0f - wa;

    rmj_f64 el_rad = asin(clamp_d((rmj_f64)up, -1.0, 1.0));
    rmj_f64 el_deg = clamp_d(el_rad * (180.0 / pi), -45.0, 45.0);
    rmj_f64 el_f = (el_deg + 45.0) / 15.0;
    rmj_u32 e0 = (rmj_u32)clamp_d(floor(el_f), 0.0, (rmj_f64)(RMJ_HRTF_EL_BINS - 1U));
    rmj_u32 e1 = (e0 + 1U < RMJ_HRTF_EL_BINS) ? (e0 + 1U) : e0;
    rmj_f32 we = (rmj_f32)(el_f - (rmj_f64)e0);
    rmj_f32 we0 = 1.0f - we;

    rmj_f32 w00 = wa0 * we0, w10 = wa * we0, w01 = wa0 * we, w11 = wa * we;
    const rmj_f32* l00 = bank->ir_l[e0][a0];
    const rmj_f32* l10 = bank->ir_l[e0][a1];
    const rmj_f32* l01 = bank->ir_l[e1][a0];
    const rmj_f32* l11 = bank->ir_l[e1][a1];
    const rmj_f32* r00 = bank->ir_r[e0][a0];
    const rmj_f32* r10 = bank->ir_r[e0][a1];
    const rmj_f32* r01 = bank->ir_r[e1][a0];
    const rmj_f32* r11 = bank->ir_r[e1][a1];

    for (rmj_u32 k = 0U; k < RMJ_HRTF_TAPS; ++k) {
        out_l[k] = l00[k] * w00 + l10[k] * w10 + l01[k] * w01 + l11[k] * w11;
        out_r[k] = r00[k] * w00 + r10[k] * w10 + r01[k] * w01 + r11[k] * w11;
    }

    if (out_bd_l) {
        rmj_hrtf_bd_coef c00 = bank->bd_l[e0][a0], c10 = bank->bd_l[e0][a1];
        rmj_hrtf_bd_coef c01 = bank->bd_l[e1][a0], c11 = bank->bd_l[e1][a1];
        out_bd_l->b0 = c00.b0 * w00 + c10.b0 * w10 + c01.b0 * w01 + c11.b0 * w11;
        out_bd_l->b1 = c00.b1 * w00 + c10.b1 * w10 + c01.b1 * w01 + c11.b1 * w11;
        out_bd_l->a1 = c00.a1 * w00 + c10.a1 * w10 + c01.a1 * w01 + c11.a1 * w11;
    }
    if (out_bd_r) {
        rmj_hrtf_bd_coef c00 = bank->bd_r[e0][a0], c10 = bank->bd_r[e0][a1];
        rmj_hrtf_bd_coef c01 = bank->bd_r[e1][a0], c11 = bank->bd_r[e1][a1];
        out_bd_r->b0 = c00.b0 * w00 + c10.b0 * w10 + c01.b0 * w01 + c11.b0 * w11;
        out_bd_r->b1 = c00.b1 * w00 + c10.b1 * w10 + c01.b1 * w01 + c11.b1 * w11;
        out_bd_r->a1 = c00.a1 * w00 + c10.a1 * w10 + c01.a1 * w01 + c11.a1 * w11;
    }
    if (out_itd_l) {
        *out_itd_l = bank->itd_l[e0][a0] * w00 + bank->itd_l[e0][a1] * w10 +
                     bank->itd_l[e1][a0] * w01 + bank->itd_l[e1][a1] * w11;
    }
    if (out_itd_r) {
        *out_itd_r = bank->itd_r[e0][a0] * w00 + bank->itd_r[e0][a1] * w10 +
                     bank->itd_r[e1][a0] * w01 + bank->itd_r[e1][a1] * w11;
    }
}
