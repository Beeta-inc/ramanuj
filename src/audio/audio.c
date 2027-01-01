#include "audio_internal.h"

#include <math.h>
#include <stdatomic.h>
#include <stdint.h>
#include <string.h>

#define RMJ_AUDIO_STREAM_BUF_FRAMES 256U
#define RMJ_AUDIO_ITD_MAX_FRAMES    256U /* 1.33 ms @ 192 kHz, power of two */
#define RMJ_AUDIO_PRE_DELAY_MAX     4800U /* 100 ms @ 48 kHz */
#define RMJ_AUDIO_NUM_COMBS         4U
#define RMJ_AUDIO_NUM_ALLPASS       2U

/* Freeverb-inspired mutually-prime comb/all-pass lengths (scaled to sample_rate) */
static const rmj_u32 k_comb_len_48k[RMJ_AUDIO_NUM_COMBS]    = { 1213U, 1327U, 1459U, 1601U };
static const rmj_u32 k_allpass_len_48k[RMJ_AUDIO_NUM_ALLPASS] = { 241U, 587U };
static const rmj_u32 k_stereo_spread_48k = 23U;

typedef struct biquad_state {
    rmj_f32 b0, b1, b2, a1, a2;
    rmj_f32 z1_l, z2_l, z1_r, z2_r;
    bool    active;
} biquad_state;

typedef struct freeverb_channel {
    rmj_f32* comb_buf[RMJ_AUDIO_NUM_COMBS];
    rmj_u32  comb_len[RMJ_AUDIO_NUM_COMBS];
    rmj_u32  comb_pos[RMJ_AUDIO_NUM_COMBS];
    rmj_f32  comb_lp[RMJ_AUDIO_NUM_COMBS];
    rmj_f32* ap_buf[RMJ_AUDIO_NUM_ALLPASS];
    rmj_u32  ap_len[RMJ_AUDIO_NUM_ALLPASS];
    rmj_u32  ap_pos[RMJ_AUDIO_NUM_ALLPASS];
} freeverb_channel;

typedef struct audio_clip_slot {
    bool                          active;
    bool                          is_stream;
    rmj_handle                    handle;
    rmj_u32                       sample_rate;
    rmj_u32                       channels;
    rmj_u32                       frame_count;
    rmj_f32*                      pcm;
    rmj_audio_stream_read_fn      stream_read;
    rmj_audio_stream_seek_zero_fn stream_seek_zero;
    void*                         stream_ud;
    rmj_u32                       ref_count;
} audio_clip_slot;

typedef struct audio_bus_state {
    rmj_u32          parent_bus;
    rmj_f32          gain;
    rmj_f32          reverb_mix;
    rmj_f32          reverb_decay;
    rmj_f32          reverb_damping;
    rmj_f32          reverb_pre_delay_ms;
    bool             muted;
    biquad_state     eq;
    rmj_f32*         pre_delay_l;
    rmj_f32*         pre_delay_r;
    rmj_u32          pre_delay_pos;
    rmj_u32          pre_delay_cap;
    freeverb_channel rev_l;
    freeverb_channel rev_r;
    rmj_f32*         scratch_dry;
    rmj_f32*         scratch_wet;
} audio_bus_state;

typedef struct audio_voice_slot {
    bool                        active;
    bool                        paused;
    bool                        virtualized;
    bool                        stream_eof;
    bool                        stream_primed;
    bool                        has_ramped_once;
    bool                        disable_hrtf;
    bool                        hrtf_has_prev;
    bool                        hrtf_was_active;
    rmj_handle                  handle;
    rmj_u32                     clip_index;
    rmj_u32                     bus_id;
    bool                        spatial_3d;
    bool                        looping;
    rmj_f32                     gain;
    rmj_f32                     pitch;
    rmj_f32                     priority;
    rmj_vec3                    position;
    rmj_vec3                    velocity;
    rmj_vec3                    forward;
    rmj_f32                     cone_inner_rad;
    rmj_f32                     cone_outer_rad;
    rmj_f32                     cone_outer_gain;
    rmj_audio_attenuation_model atten_model;
    rmj_f32                     min_distance;
    rmj_f32                     max_distance;
    rmj_f32                     rolloff;
    rmj_f32                     occlusion;
    rmj_f32                     reverb_send;
    rmj_f32                     doppler_scale;
    rmj_audio_quality_tier      quality_tier;
    rmj_u32                     delay_remaining;
    rmj_f32                     env_gain;
    rmj_f32                     fade_in_step;
    rmj_f32                     fade_out_step;
    bool                        fading_out;
    rmj_f32                     cur_gl;
    rmj_f32                     cur_gr;
    rmj_f64                     cursor_frame;
    biquad_state                occ_lp;
    biquad_state                voice_eq;
    rmj_f32                     itd_buf_l[RMJ_AUDIO_ITD_MAX_FRAMES];
    rmj_f32                     itd_buf_r[RMJ_AUDIO_ITD_MAX_FRAMES];
    rmj_u32                     itd_pos;
    /* HRTF binaural FIR + causal Brown-Duda IIR + decoupled fractional Woodworth ITD */
    rmj_f32                     hrtf_hist[RMJ_HRTF_TAPS];
    rmj_u32                     hrtf_pos;
    rmj_f32                     hrtf_prev_l[RMJ_HRTF_TAPS];
    rmj_f32                     hrtf_prev_r[RMJ_HRTF_TAPS];
    rmj_f32                     hrtf_cur_l[RMJ_HRTF_TAPS];
    rmj_f32                     hrtf_cur_r[RMJ_HRTF_TAPS];
    rmj_hrtf_bd_coef            bd_prev_l;
    rmj_hrtf_bd_coef            bd_prev_r;
    rmj_hrtf_bd_coef            bd_cur_l;
    rmj_hrtf_bd_coef            bd_cur_r;
    rmj_f32                     bd_l_x1, bd_l_y1;
    rmj_f32                     bd_r_x1, bd_r_y1;
    rmj_f32                     hrtf_itd_prev_l, hrtf_itd_prev_r;
    rmj_f32                     hrtf_itd_cur_l, hrtf_itd_cur_r;
    /* Streaming audio chunk buffer + 4-frame Hermite resampling history */
    rmj_f32                     stream_buf[RMJ_AUDIO_STREAM_BUF_FRAMES * 2U];
    rmj_u32                     stream_buf_pos;
    rmj_u32                     stream_buf_len;
    rmj_f32                     stream_hist_l[4];
    rmj_f32                     stream_hist_r[4];
    rmj_f64                     stream_frac;
    rmj_u32                     stream_drain_rem;
} audio_voice_slot;

typedef enum audio_cmd_type {
    ACMD_SET_GAIN     = 0,
    ACMD_SET_SPATIAL  = 1,
    ACMD_STOP         = 2,
    ACMD_SET_PAUSED   = 3,
    ACMD_FADE_OUT     = 4,
    ACMD_SET_LISTENER = 5,
    ACMD_SET_BUS_GAIN = 6
} audio_cmd_type;

typedef struct audio_cmd {
    audio_cmd_type     type;
    rmj_audio_voice_h  voice;
    rmj_u32            bus_id;
    rmj_f32            gain_or_occ;
    rmj_vec3           pos;
    rmj_vec3           vel;
    rmj_audio_listener listener;
    bool               paused;
} audio_cmd;

typedef struct voice_rank_item {
    rmj_u32 slot_idx;
    rmj_f32 score;
} voice_rank_item;

/* All fields _Atomic so Boehm C11 seqlock has zero UB / zero TSan races. */
typedef struct audio_stats_atomic {
    _Atomic rmj_u32   live_clips;
    _Atomic rmj_u32   live_voices;
    _Atomic rmj_u32   active_mixed_voices;
    _Atomic rmj_u32   virtualized_voices;
    _Atomic rmj_u32   streaming_voices;
    _Atomic rmj_u32   cmd_dropped;
    _Atomic rmj_u64   total_frames_mixed;
    _Atomic rmj_f32   last_peak_abs;
    _Atomic rmj_f32   last_limiter_gain;
    _Atomic rmj_f32   active_zone_reverb_mix;
    _Atomic rmj_i32   active_zone_priority;
    _Atomic bool      hrtf_enabled;
    _Atomic rmj_usize memory_bytes;
} audio_stats_atomic;

struct rmj_audio_engine {
    const rmj_allocator*       alloc;
    rmj_u32                    sample_rate;
    rmj_u32                    max_clips;
    rmj_u32                    max_voices;
    rmj_u32                    max_active_voices;
    rmj_u32                    max_block_frames;
    rmj_u32                    rng_state;
    rmj_audio_output_fn        output_fn;
    void*                      output_user_data;

    rmj_hrtf_bank*             hrtf;
    _Atomic bool               hrtf_enabled;

    rmj_audio_listener         listener;
    rmj_vec3                   listener_right;
    rmj_vec3                   listener_up;

    rmj_audio_limiter_desc     limiter;
    rmj_f32                    limiter_env;
    rmj_audio_reverb_zone_desc zones[RMJ_AUDIO_MAX_REVERB_ZONES];
    biquad_state               zone_lp;
    rmj_f32                    cur_z_mix;
    rmj_f32                    cur_z_dec;
    rmj_f32                    cur_z_damp;
    rmj_f32                    cur_z_w;
    rmj_i32                    cur_z_prio;
    bool                       has_zone_state;

    rmj_handle_pool            clip_handles;
    audio_clip_slot*           clips;
    rmj_handle_pool            voice_handles;
    audio_voice_slot*          voices;
    voice_rank_item*           rank_scratch;
    rmj_f32*                   mix_out_scratch;

    audio_bus_state            buses[RMJ_AUDIO_MAX_BUSES];
    rmj_u32                    bus_topo_order[RMJ_AUDIO_MAX_BUSES];

    /* Lock-free SPSC command ring */
    audio_cmd                  cmd_ring[RMJ_AUDIO_CMD_RING_CAP];
    _Atomic rmj_u32            cmd_head;
    _Atomic rmj_u32            cmd_tail;
    _Atomic rmj_u32            cmd_dropped;

    /* Lock-free C11 seqlock (atomic fields + release/acquire fences) */
    _Atomic rmj_u32            stats_seq;
    rmj_u64                    total_frames_mixed_local;
    audio_stats_atomic         stats;
};

static bool v3_finite(rmj_vec3 v) { return isfinite(v.x) && isfinite(v.y) && isfinite(v.z); }
static rmj_f32 db_to_lin(rmj_f32 db) { return powf(10.0f, db * 0.05f); }
static rmj_u32 rng_u32(rmj_u32* s) {
    *s = (*s * 747796405U) + 2891336453U;
    rmj_u32 w = ((*s >> ((*s >> 28U) + 4U)) ^ *s) * 277803737U;
    return (w >> 22U) ^ w;
}
static rmj_f32 rng_f01(rmj_u32* s) { return (rmj_f32)(rng_u32(s) >> 8) * (1.0f / 16777216.0f); }

static void biquad_configure(biquad_state* bq, const rmj_audio_biquad_desc* d, rmj_u32 sr) {
    if (!d || d->type == RMJ_AUDIO_BIQUAD_BYPASS || !isfinite(d->freq_hz) || d->freq_hz <= 0.0f) {
        bq->active = false;
        bq->b0 = 1.0f; bq->b1 = bq->b2 = bq->a1 = bq->a2 = 0.0f;
        return;
    }
    rmj_f32 max_f = (rmj_f32)sr * 0.47f;
    rmj_f32 fc = (d->freq_hz < 20.0f) ? 20.0f : ((d->freq_hz > max_f) ? max_f : d->freq_hz);
    rmj_f32 q = (isfinite(d->q) && d->q >= 0.1f) ? d->q : 0.70710678f;
    if (q > 20.0f) q = 20.0f;
    rmj_f32 gdb = isfinite(d->gain_db) ? d->gain_db : 0.0f;
    if (gdb < -24.0f) gdb = -24.0f;
    if (gdb > 24.0f) gdb = 24.0f;

    rmj_f32 w0 = RMJ_TAU * fc / (rmj_f32)sr;
    rmj_f32 cw = cosf(w0), sw = sinf(w0);
    rmj_f32 alpha = sw / (2.0f * q);
    rmj_f32 A = powf(10.0f, gdb * 0.025f);
    rmj_f32 b0 = 1.0f, b1 = 0.0f, b2 = 0.0f, a0 = 1.0f, a1 = 0.0f, a2 = 0.0f;

    switch (d->type) {
        case RMJ_AUDIO_BIQUAD_LOWPASS:
            b0 = (1.0f - cw) * 0.5f; b1 = 1.0f - cw; b2 = b0;
            a0 = 1.0f + alpha; a1 = -2.0f * cw; a2 = 1.0f - alpha;
            break;
        case RMJ_AUDIO_BIQUAD_HIGHPASS:
            b0 = (1.0f + cw) * 0.5f; b1 = -(1.0f + cw); b2 = b0;
            a0 = 1.0f + alpha; a1 = -2.0f * cw; a2 = 1.0f - alpha;
            break;
        case RMJ_AUDIO_BIQUAD_BANDPASS:
            b0 = alpha; b1 = 0.0f; b2 = -alpha;
            a0 = 1.0f + alpha; a1 = -2.0f * cw; a2 = 1.0f - alpha;
            break;
        case RMJ_AUDIO_BIQUAD_PEAKING:
            b0 = 1.0f + alpha * A; b1 = -2.0f * cw; b2 = 1.0f - alpha * A;
            a0 = 1.0f + alpha / A; a1 = -2.0f * cw; a2 = 1.0f - alpha / A;
            break;
        case RMJ_AUDIO_BIQUAD_LOWSHELF: {
            rmj_f32 sa = 2.0f * sqrtf(A) * alpha;
            b0 = A * ((A + 1.0f) - (A - 1.0f) * cw + sa);
            b1 = 2.0f * A * ((A - 1.0f) - (A + 1.0f) * cw);
            b2 = A * ((A + 1.0f) - (A - 1.0f) * cw - sa);
            a0 = (A + 1.0f) + (A - 1.0f) * cw + sa;
            a1 = -2.0f * ((A - 1.0f) + (A + 1.0f) * cw);
            a2 = (A + 1.0f) + (A - 1.0f) * cw - sa;
            break;
        }
        case RMJ_AUDIO_BIQUAD_HIGHSHELF: {
            rmj_f32 sa = 2.0f * sqrtf(A) * alpha;
            b0 = A * ((A + 1.0f) + (A - 1.0f) * cw + sa);
            b1 = -2.0f * A * ((A - 1.0f) + (A + 1.0f) * cw);
            b2 = A * ((A + 1.0f) + (A - 1.0f) * cw - sa);
            a0 = (A + 1.0f) - (A - 1.0f) * cw + sa;
            a1 = 2.0f * ((A - 1.0f) - (A + 1.0f) * cw);
            a2 = (A + 1.0f) - (A - 1.0f) * cw - sa;
            break;
        }
        default:
            bq->active = false;
            return;
    }
    rmj_f32 inv = 1.0f / a0;
    bq->b0 = b0 * inv; bq->b1 = b1 * inv; bq->b2 = b2 * inv;
    bq->a1 = a1 * inv; bq->a2 = a2 * inv;
    bq->active = true;
}

static inline void biquad_process_stereo(biquad_state* bq, rmj_f32* l, rmj_f32* r) {
    if (!bq->active) return;
    rmj_f32 xl = isfinite(*l) ? *l : 0.0f;
    rmj_f32 xr = isfinite(*r) ? *r : 0.0f;
    rmj_f32 yl = bq->b0 * xl + bq->z1_l;
    bq->z1_l = bq->b1 * xl - bq->a1 * yl + bq->z2_l;
    bq->z2_l = bq->b2 * xl - bq->a2 * yl;
    rmj_f32 yr = bq->b0 * xr + bq->z1_r;
    bq->z1_r = bq->b1 * xr - bq->a1 * yr + bq->z2_r;
    bq->z2_r = bq->b2 * xr - bq->a2 * yr;
    if (!isfinite(yl) || !isfinite(bq->z1_l) || !isfinite(bq->z2_l)) {
        yl = 0.0f; bq->z1_l = 0.0f; bq->z2_l = 0.0f;
    }
    if (!isfinite(yr) || !isfinite(bq->z1_r) || !isfinite(bq->z2_r)) {
        yr = 0.0f; bq->z1_r = 0.0f; bq->z2_r = 0.0f;
    }
    if (fabsf(bq->z1_l) < 1e-20f) bq->z1_l = 0.0f;
    if (fabsf(bq->z2_l) < 1e-20f) bq->z2_l = 0.0f;
    if (fabsf(bq->z1_r) < 1e-20f) bq->z1_r = 0.0f;
    if (fabsf(bq->z2_r) < 1e-20f) bq->z2_r = 0.0f;
    *l = yl; *r = yr;
}

static rmj_f32 freeverb_tick(freeverb_channel* ch, rmj_f32 inp, rmj_f32 feedback, rmj_f32 damp) {
    rmj_f32 out = 0.0f;
    rmj_f32 damp_inv = 1.0f - damp;
    rmj_f32 safe_in = isfinite(inp) ? inp : 0.0f;
    for (rmj_u32 c = 0U; c < RMJ_AUDIO_NUM_COMBS; ++c) {
        rmj_f32 y = ch->comb_buf[c][ch->comb_pos[c]];
        rmj_f32 lp = y * damp_inv + ch->comb_lp[c] * damp;
        if (!isfinite(lp) || fabsf(lp) < 1e-20f) lp = 0.0f;
        ch->comb_lp[c] = lp;
        rmj_f32 w = safe_in + lp * feedback;
        ch->comb_buf[c][ch->comb_pos[c]] = isfinite(w) ? w : 0.0f;
        ch->comb_pos[c] = (ch->comb_pos[c] + 1U) % ch->comb_len[c];
        out += y;
    }
    out *= (1.0f / (rmj_f32)RMJ_AUDIO_NUM_COMBS);
    for (rmj_u32 a = 0U; a < RMJ_AUDIO_NUM_ALLPASS; ++a) {
        rmj_f32 buf_out = ch->ap_buf[a][ch->ap_pos[a]];
        rmj_f32 y = -out + buf_out;
        rmj_f32 w = out + buf_out * 0.5f;
        ch->ap_buf[a][ch->ap_pos[a]] = (isfinite(w) && fabsf(w) >= 1e-20f) ? w : 0.0f;
        ch->ap_pos[a] = (ch->ap_pos[a] + 1U) % ch->ap_len[a];
        out = isfinite(y) ? y : 0.0f;
    }
    return out;
}

static void freeverb_free(const rmj_allocator* a, freeverb_channel* ch) {
    for (rmj_u32 c = 0U; c < RMJ_AUDIO_NUM_COMBS; ++c) {
        if (ch->comb_buf[c]) rmj_free_aligned(a, ch->comb_buf[c], sizeof(rmj_f32) * ch->comb_len[c], RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    }
    for (rmj_u32 ap = 0U; ap < RMJ_AUDIO_NUM_ALLPASS; ++ap) {
        if (ch->ap_buf[ap]) rmj_free_aligned(a, ch->ap_buf[ap], sizeof(rmj_f32) * ch->ap_len[ap], RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    }
}

static bool freeverb_init(const rmj_allocator* a, freeverb_channel* ch, rmj_u32 sr, rmj_u32 spread) {
    rmj_f64 scale = (rmj_f64)sr / 48000.0;
    for (rmj_u32 c = 0U; c < RMJ_AUDIO_NUM_COMBS; ++c) {
        rmj_u32 len = (rmj_u32)((rmj_f64)(k_comb_len_48k[c] + spread) * scale);
        if (len < 16U) len = 16U;
        ch->comb_len[c] = len;
        ch->comb_buf[c] = (rmj_f32*)rmj_alloc_aligned(a, sizeof(rmj_f32) * len, _Alignof(rmj_f32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        if (!ch->comb_buf[c]) return false;
        memset(ch->comb_buf[c], 0, sizeof(rmj_f32) * len);
    }
    for (rmj_u32 ap = 0U; ap < RMJ_AUDIO_NUM_ALLPASS; ++ap) {
        rmj_u32 len = (rmj_u32)((rmj_f64)(k_allpass_len_48k[ap] + spread) * scale);
        if (len < 8U) len = 8U;
        ch->ap_len[ap] = len;
        ch->ap_buf[ap] = (rmj_f32*)rmj_alloc_aligned(a, sizeof(rmj_f32) * len, _Alignof(rmj_f32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        if (!ch->ap_buf[ap]) return false;
        memset(ch->ap_buf[ap], 0, sizeof(rmj_f32) * len);
    }
    return true;
}

static void rebuild_bus_topo(rmj_audio_engine* eng) {
    rmj_u32 depth[RMJ_AUDIO_MAX_BUSES] = { 0 };
    for (rmj_u32 b = 1U; b < RMJ_AUDIO_MAX_BUSES; ++b) {
        rmj_u32 d = 0U, cur = b;
        while (cur != RMJ_AUDIO_MASTER_BUS && d < RMJ_AUDIO_MAX_BUSES) {
            cur = eng->buses[cur].parent_bus;
            d++;
        }
        depth[b] = d;
    }
    rmj_u32 out = 0U;
    for (rmj_i32 d = (rmj_i32)RMJ_AUDIO_MAX_BUSES; d >= 0; --d) {
        for (rmj_u32 b = 0U; b < RMJ_AUDIO_MAX_BUSES; ++b) {
            if ((rmj_i32)depth[b] == d) eng->bus_topo_order[out++] = b;
        }
    }
}

static rmj_u16 rd_u16_le(const rmj_u8* p) { return (rmj_u16)((rmj_u32)p[0] | ((rmj_u32)p[1] << 8)); }
static rmj_u32 rd_u32_le(const rmj_u8* p) {
    return (rmj_u32)p[0] | ((rmj_u32)p[1] << 8) | ((rmj_u32)p[2] << 16) | ((rmj_u32)p[3] << 24);
}

#define RMJ_AUDIO_WAV_MAX_FRAMES (64U * 1024U * 1024U)
#define RMJ_AUDIO_WAV_MAX_BYTES  (256U * 1024U * 1024U)

rmj_result rmj_audio_decode_wav(const rmj_allocator* alloc, const rmj_u8* wav, rmj_usize wav_size,
                                rmj_f32** out_pcm, rmj_u32* out_frames, rmj_u32* out_sr, rmj_u32* out_ch) {
    if (!wav || wav_size < 44U || !out_pcm || !out_frames || !out_sr || !out_ch) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_pcm = NULL; *out_frames = 0U; *out_sr = 0U; *out_ch = 0U;
    if (memcmp(wav, "RIFF", 4) != 0 || memcmp(wav + 8, "WAVE", 4) != 0) return RMJ_ERR_CORRUPT_DATA;

    bool have_fmt = false, have_data = false;
    rmj_u16 fmt_tag = 0U, channels = 0U, bits = 0U;
    rmj_u32 sample_rate = 0U;
    const rmj_u8* data_ptr = NULL;
    rmj_u32 data_sz = 0U;

    rmj_usize pos = 12U;
    while (pos + 8U <= wav_size) {
        const rmj_u8* ch_id = wav + pos;
        rmj_u32 ch_sz = rd_u32_le(wav + pos + 4U);
        pos += 8U;
        if ((rmj_u64)ch_sz > (rmj_u64)(wav_size - pos)) return RMJ_ERR_CORRUPT_DATA;
        if (memcmp(ch_id, "fmt ", 4) == 0 && ch_sz >= 16U) {
            fmt_tag = rd_u16_le(wav + pos);
            channels = rd_u16_le(wav + pos + 2U);
            sample_rate = rd_u32_le(wav + pos + 4U);
            bits = rd_u16_le(wav + pos + 14U);
            have_fmt = true;
        } else if (memcmp(ch_id, "data", 4) == 0) {
            data_ptr = wav + pos;
            data_sz = ch_sz;
            have_data = true;
        }
        rmj_u64 skip = (rmj_u64)ch_sz + (rmj_u64)(ch_sz & 1U);
        if (skip > (rmj_u64)(wav_size - pos)) break;
        pos += (rmj_usize)skip;
    }
    if (!have_fmt || !have_data || (channels != 1U && channels != 2U) || sample_rate < 8000U || sample_rate > 192000U) {
        return RMJ_ERR_CORRUPT_DATA;
    }
    bool is_float = (fmt_tag == 3U && bits == 32U);
    bool is_pcm = (fmt_tag == 1U && (bits == 8U || bits == 16U || bits == 24U || bits == 32U));
    if (!is_float && !is_pcm) return RMJ_ERR_UNSUPPORTED_VERSION;

    rmj_u32 bps = bits / 8U;
    rmj_u32 frame_bytes = bps * channels;
    rmj_u32 frames = data_sz / frame_bytes;
    if (frames == 0U) return RMJ_ERR_CORRUPT_DATA;
    if (frames > RMJ_AUDIO_WAV_MAX_FRAMES) return RMJ_ERR_CAPACITY;

    rmj_usize total_samples = 0U, total_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)frames, (rmj_usize)channels, &total_samples) ||
        !rmj_mul_size_checked(total_samples, sizeof(rmj_f32), &total_bytes) ||
        total_bytes > RMJ_AUDIO_WAV_MAX_BYTES) {
        return RMJ_ERR_CAPACITY;
    }

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_f32* pcm = (rmj_f32*)rmj_alloc_aligned(a, total_bytes,
                                               _Alignof(rmj_f32), RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);
    if (!pcm) return RMJ_ERR_OUT_OF_MEMORY;

    for (rmj_usize i = 0U; i < total_samples; ++i) {
        const rmj_u8* sp = data_ptr + i * bps;
        if (is_float) {
            rmj_f32 fv = 0.0f; memcpy(&fv, sp, 4U);
            pcm[i] = isfinite(fv) ? fv : 0.0f;
        } else if (bits == 8U) {
            pcm[i] = ((rmj_f32)sp[0] - 128.0f) * (1.0f / 128.0f);
        } else if (bits == 16U) {
            int16_t s16 = (int16_t)rd_u16_le(sp);
            pcm[i] = (rmj_f32)s16 * (1.0f / 32768.0f);
        } else if (bits == 24U) {
            int32_t s24 = (int32_t)((rmj_u32)sp[0] | ((rmj_u32)sp[1] << 8) | ((rmj_u32)sp[2] << 16));
            if (s24 & 0x00800000) s24 |= (int32_t)0xFF000000U;
            pcm[i] = (rmj_f32)s24 * (1.0f / 8388608.0f);
        } else {
            int32_t s32 = (int32_t)rd_u32_le(sp);
            pcm[i] = (rmj_f32)((rmj_f64)s32 / 2147483648.0);
        }
    }

    *out_pcm = pcm; *out_frames = frames; *out_sr = sample_rate; *out_ch = channels;
    return RMJ_OK;
}

rmj_f32 rmj_audio_compute_attenuation(rmj_audio_attenuation_model model, rmj_f32 distance,
                                      rmj_f32 min_distance, rmj_f32 max_distance, rmj_f32 rolloff) {
    if (!isfinite(distance) || distance < 0.0f) distance = 0.0f;
    if (!isfinite(min_distance) || min_distance < 0.0f) min_distance = 0.0f;
    if (!isfinite(max_distance) || max_distance < min_distance) max_distance = min_distance + 1.0f;
    if (!isfinite(rolloff) || rolloff < 0.0f) rolloff = 1.0f;
    if (model == RMJ_AUDIO_ATTEN_NONE || distance <= min_distance) return 1.0f;
    switch (model) {
        case RMJ_AUDIO_ATTEN_LINEAR: {
            rmj_f32 span = max_distance - min_distance;
            if (span <= 1e-6f) return 0.0f;
            rmj_f32 g = 1.0f - rolloff * ((distance - min_distance) / span);
            return fmaxf(0.0f, fminf(1.0f, g));
        }
        case RMJ_AUDIO_ATTEN_INVERSE: {
            rmj_f32 d = fminf(distance, max_distance);
            rmj_f32 ref = fmaxf(min_distance, 1e-3f);
            rmj_f32 denom = ref + rolloff * (d - ref);
            return (denom <= 1e-6f) ? 1.0f : fminf(1.0f, ref / denom);
        }
        case RMJ_AUDIO_ATTEN_EXPONENTIAL: {
            rmj_f32 ref = fmaxf(min_distance, 1e-3f);
            rmj_f32 d = fminf(distance, max_distance);
            rmj_f32 g = powf(d / ref, -rolloff);
            return isfinite(g) ? fminf(1.0f, g) : 0.0f;
        }
        default: return 1.0f;
    }
}

static void free_clip_pcm(rmj_audio_engine* eng, audio_clip_slot* c) {
    if (c->pcm && c->frame_count > 0U && c->channels > 0U) {
        rmj_free_aligned(eng->alloc, c->pcm,
                         (rmj_usize)c->frame_count * (rmj_usize)c->channels * sizeof(rmj_f32),
                         RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);
        c->pcm = NULL;
    }
    c->frame_count = 0U;
}

void rmj_audio_destroy(rmj_audio_engine* eng) {
    if (!eng) return;
    const rmj_allocator* a = eng->alloc;
    if (eng->hrtf) rmj_hrtf_bank_destroy(a, eng->hrtf);
    if (eng->clips) {
        for (rmj_u32 i = 0U; i < eng->max_clips; ++i) {
            if (eng->clips[i].active) free_clip_pcm(eng, &eng->clips[i]);
        }
        rmj_free_aligned(a, eng->clips, sizeof(audio_clip_slot) * (rmj_usize)eng->max_clips, RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    }
    if (eng->voices) rmj_free_aligned(a, eng->voices, sizeof(audio_voice_slot) * (rmj_usize)eng->max_voices, RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    if (eng->rank_scratch) rmj_free_aligned(a, eng->rank_scratch, sizeof(voice_rank_item) * (rmj_usize)eng->max_voices, RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    if (eng->mix_out_scratch) rmj_free_aligned(a, eng->mix_out_scratch, sizeof(rmj_f32) * 2U * (rmj_usize)eng->max_block_frames, RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    for (rmj_u32 b = 0U; b < RMJ_AUDIO_MAX_BUSES; ++b) {
        audio_bus_state* bs = &eng->buses[b];
        freeverb_free(a, &bs->rev_l);
        freeverb_free(a, &bs->rev_r);
        if (bs->pre_delay_l) rmj_free_aligned(a, bs->pre_delay_l, sizeof(rmj_f32) * bs->pre_delay_cap, RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        if (bs->pre_delay_r) rmj_free_aligned(a, bs->pre_delay_r, sizeof(rmj_f32) * bs->pre_delay_cap, RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        if (bs->scratch_dry) rmj_free_aligned(a, bs->scratch_dry, sizeof(rmj_f32) * 2U * (rmj_usize)eng->max_block_frames, RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        if (bs->scratch_wet) rmj_free_aligned(a, bs->scratch_wet, sizeof(rmj_f32) * 2U * (rmj_usize)eng->max_block_frames, RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    }
    rmj_handle_pool_destroy(&eng->clip_handles);
    rmj_handle_pool_destroy(&eng->voice_handles);
    rmj_free_aligned(a, eng, sizeof(*eng), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
}

rmj_result rmj_audio_create(const rmj_audio_engine_desc* desc, rmj_audio_engine** out_eng) {
    if (!desc || !out_eng || desc->struct_size < sizeof(rmj_audio_engine_desc)) return RMJ_ERR_INVALID_ARG;
    *out_eng = NULL;
    rmj_u32 sr = desc->sample_rate ? desc->sample_rate : 48000U;
    rmj_u32 mc = desc->max_clips ? desc->max_clips : 128U;
    rmj_u32 mv = desc->max_voices ? desc->max_voices : 256U;
    rmj_u32 ma = desc->max_active_voices ? desc->max_active_voices : 48U;
    rmj_u32 mb = desc->max_block_frames ? desc->max_block_frames : 1024U;
    if (sr < 8000U || sr > 192000U || mc > 65536U || mv > 65536U || mb > 65536U) return RMJ_ERR_INVALID_ARG;
    if (ma > mv) ma = mv;

    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_audio_engine* eng = (rmj_audio_engine*)rmj_alloc_aligned(a, sizeof(*eng), _Alignof(rmj_audio_engine), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    if (!eng) return RMJ_ERR_OUT_OF_MEMORY;
    memset(eng, 0, sizeof(*eng));
    eng->alloc = a; eng->sample_rate = sr; eng->max_clips = mc; eng->max_voices = mv;
    eng->max_active_voices = ma; eng->max_block_frames = mb;
    eng->rng_state = desc->seed ? desc->seed : 0xA511E9B3U;
    eng->output_fn = desc->output_fn; eng->output_user_data = desc->output_user_data;
    eng->listener.forward = rmj_v3(0.0f, 0.0f, -1.0f);
    eng->listener.up = rmj_v3(0.0f, 1.0f, 0.0f);
    eng->listener_right = rmj_v3(1.0f, 0.0f, 0.0f);
    eng->listener_up = rmj_v3(0.0f, 1.0f, 0.0f);
    eng->limiter = (rmj_audio_limiter_desc){ true, -1.0f, 8.0f, 2.0f, 60.0f, 0.0f };
    eng->limiter_env = 1.0f;
    atomic_init(&eng->hrtf_enabled, desc->enable_hrtf);
    atomic_init(&eng->cmd_head, 0U);
    atomic_init(&eng->cmd_tail, 0U);
    atomic_init(&eng->cmd_dropped, 0U);
    atomic_init(&eng->stats_seq, 0U);
    eng->total_frames_mixed_local = 0ULL;
    atomic_init(&eng->stats.live_clips, 0U);
    atomic_init(&eng->stats.live_voices, 0U);
    atomic_init(&eng->stats.active_mixed_voices, 0U);
    atomic_init(&eng->stats.virtualized_voices, 0U);
    atomic_init(&eng->stats.streaming_voices, 0U);
    atomic_init(&eng->stats.cmd_dropped, 0U);
    atomic_init(&eng->stats.total_frames_mixed, 0ULL);
    atomic_init(&eng->stats.last_peak_abs, 0.0f);
    atomic_init(&eng->stats.last_limiter_gain, 1.0f);
    atomic_init(&eng->stats.active_zone_reverb_mix, 0.0f);
    atomic_init(&eng->stats.active_zone_priority, 0);
    atomic_init(&eng->stats.hrtf_enabled, desc->enable_hrtf);
    atomic_init(&eng->stats.memory_bytes, 0U);

    if (!rmj_result_is_ok(rmj_hrtf_bank_create(a, sr, &eng->hrtf))) {
        rmj_audio_destroy(eng); return RMJ_ERR_OUT_OF_MEMORY;
    }

    rmj_usize cb = sizeof(audio_clip_slot) * (rmj_usize)mc;
    rmj_usize vb = sizeof(audio_voice_slot) * (rmj_usize)mv;
    rmj_usize rb = sizeof(voice_rank_item) * (rmj_usize)mv;
    rmj_usize ob = sizeof(rmj_f32) * 2U * (rmj_usize)mb;
    eng->clips = (audio_clip_slot*)rmj_alloc_aligned(a, cb, _Alignof(audio_clip_slot), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    eng->voices = (audio_voice_slot*)rmj_alloc_aligned(a, vb, _Alignof(audio_voice_slot), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    eng->rank_scratch = (voice_rank_item*)rmj_alloc_aligned(a, rb, _Alignof(voice_rank_item), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    eng->mix_out_scratch = (rmj_f32*)rmj_alloc_aligned(a, ob, _Alignof(rmj_f32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    if (!eng->clips || !eng->voices || !eng->rank_scratch || !eng->mix_out_scratch) {
        rmj_audio_destroy(eng); return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(eng->clips, 0, cb); memset(eng->voices, 0, vb);
    memset(eng->rank_scratch, 0, rb); memset(eng->mix_out_scratch, 0, ob);

    rmj_u32 pd_cap = (rmj_u32)((rmj_f64)sr * 0.105) + 16U;
    for (rmj_u32 b = 0U; b < RMJ_AUDIO_MAX_BUSES; ++b) {
        audio_bus_state* bs = &eng->buses[b];
        bs->gain = 1.0f; bs->reverb_decay = 0.5f; bs->reverb_damping = 0.25f;
        bs->pre_delay_cap = pd_cap;
        bs->pre_delay_l = (rmj_f32*)rmj_alloc_aligned(a, sizeof(rmj_f32) * pd_cap, _Alignof(rmj_f32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        bs->pre_delay_r = (rmj_f32*)rmj_alloc_aligned(a, sizeof(rmj_f32) * pd_cap, _Alignof(rmj_f32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        bs->scratch_dry = (rmj_f32*)rmj_alloc_aligned(a, ob, _Alignof(rmj_f32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        bs->scratch_wet = (rmj_f32*)rmj_alloc_aligned(a, ob, _Alignof(rmj_f32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        if (!bs->pre_delay_l || !bs->pre_delay_r || !bs->scratch_dry || !bs->scratch_wet ||
            !freeverb_init(a, &bs->rev_l, sr, 0U) || !freeverb_init(a, &bs->rev_r, sr, k_stereo_spread_48k)) {
            rmj_audio_destroy(eng); return RMJ_ERR_OUT_OF_MEMORY;
        }
        memset(bs->pre_delay_l, 0, sizeof(rmj_f32) * pd_cap);
        memset(bs->pre_delay_r, 0, sizeof(rmj_f32) * pd_cap);
        memset(bs->scratch_dry, 0, ob); memset(bs->scratch_wet, 0, ob);
    }
    rebuild_bus_topo(eng);

    rmj_handle_pool_desc hpd = RMJ_DESC_INIT(rmj_handle_pool_desc);
    hpd.alloc = a; hpd.initial_capacity = mc; hpd.tag = RMJ_MEM_AUDIO;
    if (!rmj_result_is_ok(rmj_handle_pool_init(&eng->clip_handles, &hpd))) { rmj_audio_destroy(eng); return RMJ_ERR_OUT_OF_MEMORY; }
    hpd.initial_capacity = mv;
    if (!rmj_result_is_ok(rmj_handle_pool_init(&eng->voice_handles, &hpd))) { rmj_audio_destroy(eng); return RMJ_ERR_OUT_OF_MEMORY; }
    *out_eng = eng;
    return RMJ_OK;
}

static bool listener_vecs_valid(const rmj_audio_listener* l) {
    if (!l || !v3_finite(l->position) || !v3_finite(l->forward) || !v3_finite(l->up) || !v3_finite(l->velocity)) {
        return false;
    }
    rmj_f32 flsq = rmj_v3_len_sq(l->forward);
    rmj_f32 ulsq = rmj_v3_len_sq(l->up);
    if (!isfinite(flsq) || flsq < 1e-8f || !isfinite(ulsq) || ulsq < 1e-8f) return false;
    rmj_vec3 fwd = rmj_v3_norm(l->forward);
    rmj_vec3 right = rmj_v3_cross(fwd, rmj_v3_norm(l->up));
    rmj_f32 rlsq = rmj_v3_len_sq(right);
    return isfinite(rlsq) && rlsq >= 1e-8f;
}

rmj_result rmj_audio_set_listener(rmj_audio_engine* eng, const rmj_audio_listener* l) {
    if (!eng || !listener_vecs_valid(l)) return RMJ_ERR_INVALID_ARG;
    rmj_vec3 fwd = rmj_v3_norm(l->forward);
    rmj_vec3 right = rmj_v3_norm(rmj_v3_cross(fwd, rmj_v3_norm(l->up)));
    rmj_vec3 ortho_up = rmj_v3_norm(rmj_v3_cross(right, fwd));
    eng->listener = *l;
    eng->listener.forward = fwd;
    eng->listener.up = ortho_up;
    eng->listener_right = right;
    eng->listener_up = ortho_up;
    return RMJ_OK;
}

rmj_result rmj_audio_set_hrtf_enabled(rmj_audio_engine* eng, bool enabled) {
    if (!eng) return RMJ_ERR_INVALID_ARG;
    atomic_store_explicit(&eng->hrtf_enabled, enabled, memory_order_release);
    return RMJ_OK;
}

rmj_result rmj_audio_configure_bus(rmj_audio_engine* eng, rmj_u32 bus_id, const rmj_audio_bus_desc* d) {
    if (!eng || !d || bus_id >= RMJ_AUDIO_MAX_BUSES ||
        !isfinite(d->gain) || d->gain < 0.0f ||
        !isfinite(d->reverb_mix) || d->reverb_mix < 0.0f || d->reverb_mix > 1.0f ||
        !isfinite(d->reverb_decay) || d->reverb_decay < 0.0f || d->reverb_decay > 0.96f ||
        !isfinite(d->reverb_damping) || d->reverb_damping < 0.0f || d->reverb_damping > 0.95f ||
        !isfinite(d->reverb_pre_delay_ms) || d->reverb_pre_delay_ms < 0.0f || d->reverb_pre_delay_ms > 100.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_u32 parent = (bus_id == RMJ_AUDIO_MASTER_BUS) ? RMJ_AUDIO_MASTER_BUS : d->parent_bus;
    if (parent >= RMJ_AUDIO_MAX_BUSES) return RMJ_ERR_INVALID_ARG;
    if (bus_id != RMJ_AUDIO_MASTER_BUS) {
        if (parent == bus_id) return RMJ_ERR_INVALID_ARG;
        rmj_u32 cur = parent;
        for (rmj_u32 s = 0U; s < RMJ_AUDIO_MAX_BUSES; ++s) {
            if (cur == bus_id) return RMJ_ERR_INVALID_ARG;
            if (cur == RMJ_AUDIO_MASTER_BUS) break;
            cur = eng->buses[cur].parent_bus;
        }
    }
    audio_bus_state* bs = &eng->buses[bus_id];
    bs->parent_bus = parent; bs->gain = d->gain; bs->reverb_mix = d->reverb_mix;
    bs->reverb_decay = d->reverb_decay; bs->reverb_damping = d->reverb_damping;
    bs->reverb_pre_delay_ms = d->reverb_pre_delay_ms; bs->muted = d->muted;
    biquad_configure(&bs->eq, &d->eq, eng->sample_rate);
    rebuild_bus_topo(eng);
    return RMJ_OK;
}

rmj_result rmj_audio_set_master_limiter(rmj_audio_engine* eng, const rmj_audio_limiter_desc* d) {
    if (!eng || !d || !isfinite(d->threshold_db) || d->threshold_db > 0.0f || d->threshold_db < -60.0f ||
        !isfinite(d->ratio) || d->ratio < 1.0f ||
        !isfinite(d->attack_ms) || d->attack_ms <= 0.0f || !isfinite(d->release_ms) || d->release_ms <= 0.0f ||
        !isfinite(d->makeup_db) || d->makeup_db < -60.0f || d->makeup_db > 36.0f) return RMJ_ERR_INVALID_ARG;
    eng->limiter = *d;
    return RMJ_OK;
}

rmj_result rmj_audio_set_reverb_zone(rmj_audio_engine* eng, rmj_u32 idx, const rmj_audio_reverb_zone_desc* d) {
    if (!eng || !d || idx >= RMJ_AUDIO_MAX_REVERB_ZONES || !v3_finite(d->center) ||
        !isfinite(d->inner_radius) || d->inner_radius < 0.0f ||
        !isfinite(d->outer_radius) || d->outer_radius < d->inner_radius ||
        !isfinite(d->reverb_mix) || d->reverb_mix < 0.0f || d->reverb_mix > 1.0f ||
        !isfinite(d->reverb_decay) || d->reverb_decay < 0.0f || d->reverb_decay > 0.96f ||
        !isfinite(d->reverb_damping) || d->reverb_damping < 0.0f || d->reverb_damping > 0.95f ||
        !isfinite(d->lowpass_hz) || d->lowpass_hz < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    eng->zones[idx] = *d;
    return RMJ_OK;
}

rmj_result rmj_audio_clip_create(rmj_audio_engine* eng, const rmj_audio_clip_desc* d, rmj_audio_clip_h* out_clip) {
    if (!eng || !d || !out_clip || d->struct_size < sizeof(rmj_audio_clip_desc) ||
        !d->pcm_interleaved || d->frame_count == 0U || d->sample_rate < 8000U || d->sample_rate > 384000U ||
        (d->channels != 1U && d->channels != 2U)) return RMJ_ERR_INVALID_ARG;
    *out_clip = RMJ_AUDIO_CLIP_INVALID;
    rmj_usize samples = 0U, bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)d->frame_count, (rmj_usize)d->channels, &samples) ||
        !rmj_mul_size_checked(samples, sizeof(rmj_f32), &bytes)) {
        return RMJ_ERR_CAPACITY;
    }
    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&eng->clip_handles, &h);
    if (!rmj_result_is_ok(r) || h.index >= eng->max_clips) {
        if (rmj_result_is_ok(r)) (void)rmj_handle_pool_free(&eng->clip_handles, h);
        return rmj_result_is_ok(r) ? RMJ_ERR_CAPACITY : r;
    }
    rmj_f32* pcm = (rmj_f32*)rmj_alloc_aligned(eng->alloc, bytes, _Alignof(rmj_f32), RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);
    if (!pcm) { (void)rmj_handle_pool_free(&eng->clip_handles, h); return RMJ_ERR_OUT_OF_MEMORY; }
    for (rmj_usize i = 0U; i < samples; ++i) {
        rmj_f32 s = d->pcm_interleaved[i];
        pcm[i] = isfinite(s) ? s : 0.0f;
    }
    audio_clip_slot* c = &eng->clips[h.index];
    memset(c, 0, sizeof(*c));
    c->active = true; c->handle = h; c->sample_rate = d->sample_rate;
    c->channels = d->channels; c->frame_count = d->frame_count; c->pcm = pcm;
    out_clip->handle = h;
    return RMJ_OK;
}

rmj_result rmj_audio_stream_create(rmj_audio_engine* eng, const rmj_audio_stream_desc* d, rmj_audio_clip_h* out_clip) {
    if (!eng || !d || !out_clip || d->struct_size < sizeof(rmj_audio_stream_desc) ||
        !d->read_fn || d->sample_rate < 8000U || d->sample_rate > 384000U || (d->channels != 1U && d->channels != 2U)) return RMJ_ERR_INVALID_ARG;
    *out_clip = RMJ_AUDIO_CLIP_INVALID;
    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&eng->clip_handles, &h);
    if (!rmj_result_is_ok(r) || h.index >= eng->max_clips) {
        if (rmj_result_is_ok(r)) (void)rmj_handle_pool_free(&eng->clip_handles, h);
        return rmj_result_is_ok(r) ? RMJ_ERR_CAPACITY : r;
    }
    audio_clip_slot* c = &eng->clips[h.index];
    memset(c, 0, sizeof(*c));
    c->active = true; c->is_stream = true; c->handle = h;
    c->sample_rate = d->sample_rate; c->channels = d->channels;
    c->stream_read = d->read_fn; c->stream_seek_zero = d->seek_zero_fn; c->stream_ud = d->user_data;
    out_clip->handle = h;
    return RMJ_OK;
}

rmj_result rmj_audio_clip_destroy(rmj_audio_engine* eng, rmj_audio_clip_h clip) {
    if (!eng) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&eng->clip_handles, clip.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    audio_clip_slot* c = &eng->clips[clip.handle.index];
    if (c->ref_count > 0U) return RMJ_ERR_INVALID_STATE;
    free_clip_pcm(eng, c); c->active = false;
    return rmj_handle_pool_free(&eng->clip_handles, clip.handle);
}

static void voice_release(rmj_audio_engine* eng, audio_voice_slot* v) {
    if (!v->active) return;
    if (v->clip_index < eng->max_clips && eng->clips[v->clip_index].ref_count > 0U) {
        eng->clips[v->clip_index].ref_count--;
    }
    v->active = false;
    (void)rmj_handle_pool_free(&eng->voice_handles, v->handle);
}

rmj_result rmj_audio_voice_play(rmj_audio_engine* eng, const rmj_audio_voice_desc* d, rmj_audio_voice_h* out_voice) {
    if (!eng || !d || !out_voice || d->struct_size < sizeof(rmj_audio_voice_desc) ||
        d->bus_id >= RMJ_AUDIO_MAX_BUSES || (rmj_u32)d->atten_model > RMJ_AUDIO_ATTEN_EXPONENTIAL ||
        (rmj_u32)d->quality_tier > RMJ_AUDIO_QUALITY_VIRTUAL || !isfinite(d->gain) || d->gain < 0.0f ||
        !isfinite(d->pitch) || d->pitch < 0.0f || d->pitch > 64.0f || !isfinite(d->priority) ||
        !v3_finite(d->position) || !v3_finite(d->velocity) || !v3_finite(d->forward) ||
        !isfinite(d->cone_inner_rad) || d->cone_inner_rad < 0.0f ||
        !isfinite(d->cone_outer_rad) || d->cone_outer_rad < 0.0f ||
        !isfinite(d->cone_outer_gain) ||
        !isfinite(d->min_distance) || d->min_distance < 0.0f ||
        !isfinite(d->max_distance) || d->max_distance < 0.0f ||
        !isfinite(d->rolloff) || d->rolloff < 0.0f ||
        !isfinite(d->occlusion) || d->occlusion < 0.0f || d->occlusion > 1.0f ||
        !isfinite(d->reverb_send) || d->reverb_send < 0.0f || d->reverb_send > 1.0f ||
        !isfinite(d->doppler_scale) || d->doppler_scale < 0.0f || d->doppler_scale > 4.0f ||
        !isfinite(d->fade_in_sec) || d->fade_in_sec < 0.0f) return RMJ_ERR_INVALID_ARG;
    *out_voice = RMJ_AUDIO_VOICE_INVALID;
    rmj_result cr = rmj_handle_pool_validate(&eng->clip_handles, d->clip.handle);
    if (!rmj_result_is_ok(cr)) return cr;

    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&eng->voice_handles, &h);
    if (!rmj_result_is_ok(r) || h.index >= eng->max_voices) {
        if (rmj_result_is_ok(r)) (void)rmj_handle_pool_free(&eng->voice_handles, h);
        return rmj_result_is_ok(r) ? RMJ_ERR_CAPACITY : r;
    }
    audio_clip_slot* c = &eng->clips[d->clip.handle.index];
    if (c->is_stream && (c->ref_count > 0U || !c->stream_read)) {
        (void)rmj_handle_pool_free(&eng->voice_handles, h);
        return RMJ_ERR_INVALID_STATE;
    }
    c->ref_count++;
    if (c->is_stream && c->stream_seek_zero) c->stream_seek_zero(c->stream_ud);

    audio_voice_slot* v = &eng->voices[h.index];
    memset(v, 0, sizeof(*v));
    v->active = true; v->handle = h; v->clip_index = d->clip.handle.index;
    v->bus_id = d->bus_id; v->spatial_3d = d->spatial_3d; v->looping = d->looping;
    v->gain = d->gain; v->pitch = (d->pitch > 0.0f) ? d->pitch : 1.0f;
    v->priority = d->priority; v->position = d->position; v->velocity = d->velocity;
    v->forward = (rmj_v3_len_sq(d->forward) > 1e-6f) ? rmj_v3_norm(d->forward) : rmj_v3(0.0f, 0.0f, 0.0f);
    v->cone_inner_rad = d->cone_inner_rad;
    v->cone_outer_rad = (d->cone_outer_rad > d->cone_inner_rad) ? d->cone_outer_rad : d->cone_inner_rad;
    v->cone_outer_gain = fmaxf(0.0f, fminf(1.0f, d->cone_outer_gain));
    v->atten_model = d->atten_model; v->min_distance = d->min_distance;
    v->max_distance = (d->max_distance > d->min_distance) ? d->max_distance : (d->min_distance + 1.0f);
    v->rolloff = (d->rolloff > 0.0f) ? d->rolloff : 1.0f;
    v->occlusion = d->occlusion; v->reverb_send = d->reverb_send; v->doppler_scale = d->doppler_scale;
    v->quality_tier = d->quality_tier;
    v->disable_hrtf = d->disable_hrtf;
    v->delay_remaining = d->delay_frames;
    if (d->fade_in_sec > 1e-4f) {
        v->env_gain = 0.0f;
        v->fade_in_step = 1.0f / (d->fade_in_sec * (rmj_f32)eng->sample_rate);
    } else {
        v->env_gain = 1.0f;
    }
    biquad_configure(&v->voice_eq, &d->voice_eq, eng->sample_rate);
    out_voice->handle = h;
    return RMJ_OK;
}

rmj_result rmj_audio_cue_play(rmj_audio_engine* eng, const rmj_audio_cue_desc* cue,
                              const rmj_audio_voice_desc* base_desc, rmj_audio_voice_h* out_voice) {
    if (!eng || !cue || !base_desc || !out_voice || cue->clip_count == 0U || cue->clip_count > RMJ_AUDIO_MAX_CUE_CLIPS ||
        !isfinite(cue->pitch_min) || cue->pitch_min < 0.0f ||
        !isfinite(cue->pitch_max) || cue->pitch_max < 0.0f ||
        !isfinite(cue->gain_min)  || cue->gain_min  < 0.0f ||
        !isfinite(cue->gain_max)  || cue->gain_max  < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_f32 total_w = 0.0f;
    for (rmj_u32 i = 0U; i < cue->clip_count; ++i) {
        if (!isfinite(cue->weights[i]) || cue->weights[i] < 0.0f) return RMJ_ERR_INVALID_ARG;
        total_w += (cue->weights[i] > 0.0f) ? cue->weights[i] : 1.0f;
    }
    rmj_f32 pick = rng_f01(&eng->rng_state) * total_w;
    rmj_u32 chosen = 0U;
    rmj_f32 acc = 0.0f;
    for (rmj_u32 i = 0U; i < cue->clip_count; ++i) {
        acc += (cue->weights[i] > 0.0f) ? cue->weights[i] : 1.0f;
        if (pick <= acc) { chosen = i; break; }
    }
    rmj_audio_voice_desc vd = *base_desc;
    vd.clip = cue->clips[chosen];
    rmj_f32 pmin = (cue->pitch_min > 0.0f) ? cue->pitch_min : 1.0f;
    rmj_f32 pmax = (cue->pitch_max >= pmin) ? cue->pitch_max : pmin;
    rmj_f32 gmin = (cue->gain_min > 0.0f) ? cue->gain_min : 1.0f;
    rmj_f32 gmax = (cue->gain_max >= gmin) ? cue->gain_max : gmin;
    vd.pitch = (vd.pitch > 0.0f ? vd.pitch : 1.0f) * (pmin + (pmax - pmin) * rng_f01(&eng->rng_state));
    vd.gain *= (gmin + (gmax - gmin) * rng_f01(&eng->rng_state));
    return rmj_audio_voice_play(eng, &vd, out_voice);
}

rmj_result rmj_audio_voice_stop(rmj_audio_engine* eng, rmj_audio_voice_h voice) {
    if (!eng) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&eng->voice_handles, voice.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    voice_release(eng, &eng->voices[voice.handle.index]);
    return RMJ_OK;
}

rmj_result rmj_audio_voice_fade_out(rmj_audio_engine* eng, rmj_audio_voice_h voice, rmj_f32 fade_sec) {
    if (!eng || !isfinite(fade_sec) || fade_sec < 0.0f) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&eng->voice_handles, voice.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    audio_voice_slot* v = &eng->voices[voice.handle.index];
    if (fade_sec <= 1e-4f) { voice_release(eng, v); return RMJ_OK; }
    v->fading_out = true;
    v->fade_out_step = 1.0f / (fade_sec * (rmj_f32)eng->sample_rate);
    return RMJ_OK;
}

rmj_result rmj_audio_voice_set_paused(rmj_audio_engine* eng, rmj_audio_voice_h voice, bool paused) {
    if (!eng) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&eng->voice_handles, voice.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    eng->voices[voice.handle.index].paused = paused;
    return RMJ_OK;
}

rmj_result rmj_audio_voice_set_spatial(rmj_audio_engine* eng, rmj_audio_voice_h voice,
                                       rmj_vec3 pos, rmj_vec3 vel, rmj_f32 occ) {
    if (!eng || !v3_finite(pos) || !v3_finite(vel) || !isfinite(occ) || occ < 0.0f || occ > 1.0f) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&eng->voice_handles, voice.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    audio_voice_slot* v = &eng->voices[voice.handle.index];
    v->position = pos; v->velocity = vel; v->occlusion = occ;
    return RMJ_OK;
}

rmj_result rmj_audio_voice_set_gain(rmj_audio_engine* eng, rmj_audio_voice_h voice, rmj_f32 gain) {
    if (!eng || !isfinite(gain) || gain < 0.0f) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&eng->voice_handles, voice.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    eng->voices[voice.handle.index].gain = gain;
    return RMJ_OK;
}

rmj_result rmj_audio_voice_set_quality(rmj_audio_engine* eng, rmj_audio_voice_h voice, rmj_audio_quality_tier tier) {
    if (!eng || (rmj_u32)tier > RMJ_AUDIO_QUALITY_VIRTUAL) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&eng->voice_handles, voice.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    eng->voices[voice.handle.index].quality_tier = tier;
    return RMJ_OK;
}

bool rmj_audio_voice_is_playing(const rmj_audio_engine* eng, rmj_audio_voice_h voice) {
    return eng && rmj_result_is_ok(rmj_handle_pool_validate(&eng->voice_handles, voice.handle));
}
bool rmj_audio_voice_is_virtual(const rmj_audio_engine* eng, rmj_audio_voice_h voice) {
    if (!eng || !rmj_result_is_ok(rmj_handle_pool_validate(&eng->voice_handles, voice.handle))) return false;
    return eng->voices[voice.handle.index].virtualized;
}

static rmj_result cmd_push(rmj_audio_engine* eng, const audio_cmd* c) {
    rmj_u32 head = atomic_load_explicit(&eng->cmd_head, memory_order_relaxed);
    rmj_u32 tail = atomic_load_explicit(&eng->cmd_tail, memory_order_acquire);
    if (head - tail >= RMJ_AUDIO_CMD_RING_CAP) {
        atomic_fetch_add_explicit(&eng->cmd_dropped, 1U, memory_order_relaxed);
        return RMJ_ERR_CAPACITY;
    }
    eng->cmd_ring[head & (RMJ_AUDIO_CMD_RING_CAP - 1U)] = *c;
    atomic_store_explicit(&eng->cmd_head, head + 1U, memory_order_release);
    return RMJ_OK;
}

rmj_result rmj_audio_cmd_set_gain(rmj_audio_engine* eng, rmj_audio_voice_h v, rmj_f32 gain) {
    if (!eng || !isfinite(gain) || gain < 0.0f) return RMJ_ERR_INVALID_ARG;
    return cmd_push(eng, &(audio_cmd){ .type = ACMD_SET_GAIN, .voice = v, .gain_or_occ = gain });
}
rmj_result rmj_audio_cmd_set_spatial(rmj_audio_engine* eng, rmj_audio_voice_h v, rmj_vec3 p, rmj_vec3 vel, rmj_f32 occ) {
    if (!eng || !v3_finite(p) || !v3_finite(vel) || !isfinite(occ) || occ < 0.0f || occ > 1.0f) return RMJ_ERR_INVALID_ARG;
    return cmd_push(eng, &(audio_cmd){ .type = ACMD_SET_SPATIAL, .voice = v, .pos = p, .vel = vel, .gain_or_occ = occ });
}
rmj_result rmj_audio_cmd_stop(rmj_audio_engine* eng, rmj_audio_voice_h v) {
    if (!eng) return RMJ_ERR_INVALID_ARG;
    return cmd_push(eng, &(audio_cmd){ .type = ACMD_STOP, .voice = v });
}
rmj_result rmj_audio_cmd_set_paused(rmj_audio_engine* eng, rmj_audio_voice_h v, bool paused) {
    if (!eng) return RMJ_ERR_INVALID_ARG;
    return cmd_push(eng, &(audio_cmd){ .type = ACMD_SET_PAUSED, .voice = v, .paused = paused });
}
rmj_result rmj_audio_cmd_fade_out(rmj_audio_engine* eng, rmj_audio_voice_h v, rmj_f32 fade_sec) {
    if (!eng || !isfinite(fade_sec) || fade_sec < 0.0f) return RMJ_ERR_INVALID_ARG;
    return cmd_push(eng, &(audio_cmd){ .type = ACMD_FADE_OUT, .voice = v, .gain_or_occ = fade_sec });
}
rmj_result rmj_audio_cmd_set_listener(rmj_audio_engine* eng, const rmj_audio_listener* l) {
    if (!eng || !listener_vecs_valid(l)) return RMJ_ERR_INVALID_ARG;
    return cmd_push(eng, &(audio_cmd){ .type = ACMD_SET_LISTENER, .listener = *l });
}
rmj_result rmj_audio_cmd_set_bus_gain(rmj_audio_engine* eng, rmj_u32 bus_id, rmj_f32 gain) {
    if (!eng || bus_id >= RMJ_AUDIO_MAX_BUSES || !isfinite(gain) || gain < 0.0f) return RMJ_ERR_INVALID_ARG;
    return cmd_push(eng, &(audio_cmd){ .type = ACMD_SET_BUS_GAIN, .bus_id = bus_id, .gain_or_occ = gain });
}

static void drain_cmds(rmj_audio_engine* eng) {
    rmj_u32 tail = atomic_load_explicit(&eng->cmd_tail, memory_order_relaxed);
    rmj_u32 head = atomic_load_explicit(&eng->cmd_head, memory_order_acquire);
    while (tail != head) {
        const audio_cmd* c = &eng->cmd_ring[tail & (RMJ_AUDIO_CMD_RING_CAP - 1U)];
        if (c->type == ACMD_SET_GAIN)         (void)rmj_audio_voice_set_gain(eng, c->voice, c->gain_or_occ);
        else if (c->type == ACMD_SET_SPATIAL) (void)rmj_audio_voice_set_spatial(eng, c->voice, c->pos, c->vel, c->gain_or_occ);
        else if (c->type == ACMD_STOP)        (void)rmj_audio_voice_stop(eng, c->voice);
        else if (c->type == ACMD_SET_PAUSED)  (void)rmj_audio_voice_set_paused(eng, c->voice, c->paused);
        else if (c->type == ACMD_FADE_OUT)    (void)rmj_audio_voice_fade_out(eng, c->voice, c->gain_or_occ);
        else if (c->type == ACMD_SET_LISTENER)(void)rmj_audio_set_listener(eng, &c->listener);
        else if (c->type == ACMD_SET_BUS_GAIN && c->bus_id < RMJ_AUDIO_MAX_BUSES) {
            eng->buses[c->bus_id].gain = c->gain_or_occ;
        }
        tail++;
    }
    atomic_store_explicit(&eng->cmd_tail, tail, memory_order_release);
}

static inline rmj_f32 hermite4(rmj_f32 y0, rmj_f32 y1, rmj_f32 y2, rmj_f32 y3, rmj_f32 t) {
    rmj_f32 c0 = y1;
    rmj_f32 c1 = 0.5f * (y2 - y0);
    rmj_f32 c2 = y0 - 2.5f * y1 + 2.0f * y2 - 0.5f * y3;
    rmj_f32 c3 = 0.5f * (y3 - y0) + 1.5f * (y1 - y2);
    return ((c3 * t + c2) * t + c1) * t + c0;
}

static inline rmj_u32 wrap_or_clamp_idx(rmj_i64 idx, rmj_u32 count, bool looping) {
    if (looping) {
        rmj_i64 m = idx % (rmj_i64)count;
        if (m < 0) m += (rmj_i64)count;
        return (rmj_u32)m;
    }
    if (idx < 0) return 0U;
    if (idx >= (rmj_i64)count) return count - 1U;
    return (rmj_u32)idx;
}

static bool sample_resident_clip(const audio_clip_slot* c, rmj_f64 frame_pos, bool looping,
                                 bool cubic, rmj_f32* out_l, rmj_f32* out_r) {
    if (c->frame_count == 0U) { *out_l = *out_r = 0.0f; return false; }
    rmj_f64 fc = (rmj_f64)c->frame_count;
    if (looping) {
        frame_pos = fmod(frame_pos, fc);
        if (frame_pos < 0.0) frame_pos += fc;
    } else if (frame_pos >= fc) {
        *out_l = *out_r = 0.0f; return false;
    }
    rmj_i64 i1 = (rmj_i64)frame_pos;
    rmj_f32 t = (rmj_f32)(frame_pos - (rmj_f64)i1);
    if (!cubic || c->frame_count < 4U) {
        rmj_u32 a = wrap_or_clamp_idx(i1, c->frame_count, looping);
        rmj_u32 b = wrap_or_clamp_idx(i1 + 1, c->frame_count, looping);
        if (c->channels == 1U) *out_l = *out_r = c->pcm[a] + (c->pcm[b] - c->pcm[a]) * t;
        else {
            *out_l = c->pcm[a * 2U] + (c->pcm[b * 2U] - c->pcm[a * 2U]) * t;
            *out_r = c->pcm[a * 2U + 1U] + (c->pcm[b * 2U + 1U] - c->pcm[a * 2U + 1U]) * t;
        }
        return true;
    }
    rmj_u32 p0 = wrap_or_clamp_idx(i1 - 1, c->frame_count, looping);
    rmj_u32 p1 = wrap_or_clamp_idx(i1,     c->frame_count, looping);
    rmj_u32 p2 = wrap_or_clamp_idx(i1 + 1, c->frame_count, looping);
    rmj_u32 p3 = wrap_or_clamp_idx(i1 + 2, c->frame_count, looping);
    if (c->channels == 1U) {
        *out_l = *out_r = hermite4(c->pcm[p0], c->pcm[p1], c->pcm[p2], c->pcm[p3], t);
    } else {
        *out_l = hermite4(c->pcm[p0 * 2U], c->pcm[p1 * 2U], c->pcm[p2 * 2U], c->pcm[p3 * 2U], t);
        *out_r = hermite4(c->pcm[p0 * 2U + 1U], c->pcm[p1 * 2U + 1U], c->pcm[p2 * 2U + 1U], c->pcm[p3 * 2U + 1U], t);
    }
    return true;
}

static bool pull_raw_stream_frame(audio_voice_slot* v, const audio_clip_slot* c, rmj_f32* out_l, rmj_f32* out_r) {
    /* 3 attempts handle exact EOF boundary: (0) read 0+eof -> (1) seek0+refill -> (2) consume frame */
    for (int attempt = 0; attempt < 3; ++attempt) {
        if (v->stream_buf_pos < v->stream_buf_len) {
            rmj_u32 p = v->stream_buf_pos++;
            if (c->channels == 1U) *out_l = *out_r = v->stream_buf[p];
            else { *out_l = v->stream_buf[p * 2U]; *out_r = v->stream_buf[p * 2U + 1U]; }
            return true;
        }
        if (v->stream_eof && !v->looping) return false;
        if (v->stream_eof && v->looping) {
            if (c->stream_seek_zero) c->stream_seek_zero(c->stream_ud);
            v->stream_eof = false;
        }
        bool eof = false;
        rmj_u32 got = c->stream_read(c->stream_ud, v->stream_buf, RMJ_AUDIO_STREAM_BUF_FRAMES, c->channels, v->looping, &eof);
        if (got > RMJ_AUDIO_STREAM_BUF_FRAMES) got = RMJ_AUDIO_STREAM_BUF_FRAMES;
        for (rmj_u32 si = 0U; si < got * c->channels; ++si) {
            if (!isfinite(v->stream_buf[si])) v->stream_buf[si] = 0.0f;
        }
        v->stream_buf_pos = 0U;
        v->stream_buf_len = got;
        v->stream_eof = eof;
        if (got > 0U) continue;
        if (!v->looping || !eof) return false;
    }
    return false;
}

static bool sample_stream_voice(audio_voice_slot* v, const audio_clip_slot* c,
                                rmj_f64 step, bool cubic, rmj_f32* out_l, rmj_f32* out_r) {
    if (!isfinite(step) || step < 0.0) step = 0.0;
    if (step > 64.0) step = 64.0;
    if (!v->stream_primed) {
        rmj_f32 l0 = 0.0f, r0 = 0.0f;
        if (!pull_raw_stream_frame(v, c, &l0, &r0)) return false;
        v->stream_hist_l[0] = v->stream_hist_l[1] = l0;
        v->stream_hist_r[0] = v->stream_hist_r[1] = r0;
        rmj_f32 l2 = l0, r2 = r0, l3 = l0, r3 = r0;
        rmj_u32 drain = 0U;
        if (pull_raw_stream_frame(v, c, &l2, &r2)) {
            if (pull_raw_stream_frame(v, c, &l3, &r3)) {
                drain = 2U;
            } else {
                l3 = l2; r3 = r2;
                drain = 1U;
            }
        } else {
            l2 = l0; r2 = r0; l3 = l0; r3 = r0;
        }
        v->stream_hist_l[2] = l2; v->stream_hist_r[2] = r2;
        v->stream_hist_l[3] = l3; v->stream_hist_r[3] = r3;
        v->stream_frac = 0.0;
        v->stream_drain_rem = drain + 1U; /* includes hist[1] */
        v->stream_primed = true;
    }
    if (v->stream_drain_rem == 0U) { *out_l = *out_r = 0.0f; return false; }

    rmj_f32 t = (rmj_f32)v->stream_frac;
    if (cubic) {
        *out_l = hermite4(v->stream_hist_l[0], v->stream_hist_l[1], v->stream_hist_l[2], v->stream_hist_l[3], t);
        *out_r = hermite4(v->stream_hist_r[0], v->stream_hist_r[1], v->stream_hist_r[2], v->stream_hist_r[3], t);
    } else {
        *out_l = v->stream_hist_l[1] + (v->stream_hist_l[2] - v->stream_hist_l[1]) * t;
        *out_r = v->stream_hist_r[1] + (v->stream_hist_r[2] - v->stream_hist_r[1]) * t;
    }

    v->stream_frac += step;
    while (v->stream_frac >= 1.0) {
        v->stream_frac -= 1.0;
        v->stream_hist_l[0] = v->stream_hist_l[1]; v->stream_hist_r[0] = v->stream_hist_r[1];
        v->stream_hist_l[1] = v->stream_hist_l[2]; v->stream_hist_r[1] = v->stream_hist_r[2];
        v->stream_hist_l[2] = v->stream_hist_l[3]; v->stream_hist_r[2] = v->stream_hist_r[3];
        rmj_f32 nl = 0.0f, nr = 0.0f;
        if (pull_raw_stream_frame(v, c, &nl, &nr)) {
            v->stream_hist_l[3] = nl; v->stream_hist_r[3] = nr;
        } else {
            v->stream_hist_l[3] = v->stream_hist_l[2];
            v->stream_hist_r[3] = v->stream_hist_r[2];
            if (v->stream_drain_rem > 0U) v->stream_drain_rem--;
            if (v->stream_drain_rem == 0U) break;
        }
    }
    return true;
}

rmj_result rmj_audio_mix_block(rmj_audio_engine* eng, rmj_u32 frame_count, rmj_f32* out_stereo_interleaved) {
    if (!eng || frame_count == 0U || frame_count > eng->max_block_frames) return RMJ_ERR_INVALID_ARG;
    drain_cmds(eng);

    rmj_usize floats = (rmj_usize)frame_count * 2U;
    for (rmj_u32 b = 0U; b < RMJ_AUDIO_MAX_BUSES; ++b) {
        memset(eng->buses[b].scratch_dry, 0, sizeof(rmj_f32) * floats);
        memset(eng->buses[b].scratch_wet, 0, sizeof(rmj_f32) * floats);
    }

    /* Evaluate winning spatial Reverb Zone by (priority DESC, weight DESC) with smooth ramping */
    rmj_f32 tgt_z_mix = 0.0f, tgt_z_dec = 0.5f, tgt_z_damp = 0.25f, z_lp = 0.0f;
    rmj_f32 best_w = 0.0f;
    rmj_i32 best_prio = INT32_MIN;
    bool have_zone = false;
    for (rmj_u32 zi = 0U; zi < RMJ_AUDIO_MAX_REVERB_ZONES; ++zi) {
        const rmj_audio_reverb_zone_desc* z = &eng->zones[zi];
        if (!z->active) continue;
        rmj_f32 dist = rmj_v3_dist(eng->listener.position, z->center);
        if (dist >= z->outer_radius && z->outer_radius > z->inner_radius) continue;
        rmj_f32 w = 1.0f;
        if (dist > z->inner_radius && z->outer_radius > z->inner_radius) {
            w = 1.0f - (dist - z->inner_radius) / (z->outer_radius - z->inner_radius);
        } else if (dist > z->outer_radius) continue;
        if (!have_zone || z->priority > best_prio || (z->priority == best_prio && w > best_w)) {
            have_zone = true;
            best_prio = z->priority;
            best_w = w;
            tgt_z_mix = z->reverb_mix * w;
            tgt_z_dec = z->reverb_decay;
            tgt_z_damp = z->reverb_damping;
            z_lp = z->lowpass_hz;
        }
    }
    if (!eng->has_zone_state) {
        eng->cur_z_mix = tgt_z_mix; eng->cur_z_dec = tgt_z_dec; eng->cur_z_damp = tgt_z_damp;
        eng->cur_z_w = have_zone ? best_w : 0.0f;
        eng->has_zone_state = true;
    } else {
        rmj_f32 z_alpha = 1.0f - expf(-(rmj_f32)frame_count / (0.04f * (rmj_f32)eng->sample_rate));
        rmj_f32 tgt_z_w = have_zone ? best_w : 0.0f;
        eng->cur_z_mix  += (tgt_z_mix  - eng->cur_z_mix)  * z_alpha;
        eng->cur_z_dec  += (tgt_z_dec  - eng->cur_z_dec)  * z_alpha;
        eng->cur_z_damp += (tgt_z_damp - eng->cur_z_damp) * z_alpha;
        eng->cur_z_w    += (tgt_z_w    - eng->cur_z_w)    * z_alpha;
    }
    eng->cur_z_prio = have_zone ? best_prio : 0;
    rmj_f32 z_mix = (eng->cur_z_mix > 1e-4f) ? eng->cur_z_mix : 0.0f;
    rmj_f32 z_dec = eng->cur_z_dec;
    rmj_f32 z_damp = eng->cur_z_damp;
    rmj_f32 z_w = (eng->cur_z_w > 1e-4f) ? eng->cur_z_w : 0.0f;
    if (z_lp > 0.0f) {
        rmj_audio_biquad_desc zd = { RMJ_AUDIO_BIQUAD_LOWPASS, z_lp, 0.7071f, 0.0f };
        biquad_configure(&eng->zone_lp, &zd, eng->sample_rate);
    } else {
        eng->zone_lp.active = false;
    }

    /* Score & virtualize voices */
    rmj_u32 rank_n = 0U, live_clips = 0U, live_voices = 0U, streaming_n = 0U;
    for (rmj_u32 i = 0U; i < eng->max_clips; ++i) if (eng->clips[i].active) live_clips++;
    for (rmj_u32 i = 0U; i < eng->max_voices; ++i) {
        audio_voice_slot* v = &eng->voices[i];
        if (!v->active) continue;
        live_voices++;
        if (eng->clips[v->clip_index].is_stream) streaming_n++;
        if (v->paused) continue;
        rmj_f32 att = v->spatial_3d ? rmj_audio_compute_attenuation(
            v->atten_model, rmj_v3_dist(v->position, eng->listener.position),
            v->min_distance, v->max_distance, v->rolloff) : 1.0f;
        rmj_f32 score = (v->quality_tier == RMJ_AUDIO_QUALITY_VIRTUAL) ? -1e9f : (v->priority + v->gain * att);
        eng->rank_scratch[rank_n++] = (voice_rank_item){ i, score };
        v->virtualized = true;
    }
    rmj_u32 active_cap = (rank_n < eng->max_active_voices) ? rank_n : eng->max_active_voices;
    for (rmj_u32 i = 0U; i < active_cap; ++i) {
        rmj_u32 best = i;
        for (rmj_u32 j = i + 1U; j < rank_n; ++j) {
            if (eng->rank_scratch[j].score > eng->rank_scratch[best].score ||
                (eng->rank_scratch[j].score == eng->rank_scratch[best].score &&
                 eng->rank_scratch[j].slot_idx < eng->rank_scratch[best].slot_idx)) best = j;
        }
        if (best != i) { voice_rank_item tmp = eng->rank_scratch[i]; eng->rank_scratch[i] = eng->rank_scratch[best]; eng->rank_scratch[best] = tmp; }
        audio_voice_slot* v = &eng->voices[eng->rank_scratch[i].slot_idx];
        if (v->quality_tier != RMJ_AUDIO_QUALITY_VIRTUAL) v->virtualized = false;
    }

    bool hrtf_on = eng->hrtf && atomic_load_explicit(&eng->hrtf_enabled, memory_order_acquire);
    rmj_u32 active_mixed = 0U, virtual_n = 0U;
    rmj_f32 inv_blk = 1.0f / (rmj_f32)frame_count;
    for (rmj_u32 i = 0U; i < eng->max_voices; ++i) {
        audio_voice_slot* v = &eng->voices[i];
        if (!v->active || v->paused) continue;
        const audio_clip_slot* c = &eng->clips[v->clip_index];
        rmj_f64 base_step = ((rmj_f64)c->sample_rate / (rmj_f64)eng->sample_rate) * (rmj_f64)v->pitch;

        if (v->virtualized) {
            virtual_n++;
            if (v->hrtf_was_active) {
                memset(v->hrtf_hist, 0, sizeof(v->hrtf_hist));
                v->hrtf_pos = 0U;
                v->hrtf_has_prev = false;
                v->bd_l_x1 = v->bd_l_y1 = 0.0f;
                v->bd_r_x1 = v->bd_r_y1 = 0.0f;
                memset(v->itd_buf_l, 0, sizeof(v->itd_buf_l));
                memset(v->itd_buf_r, 0, sizeof(v->itd_buf_r));
                v->itd_pos = 0U;
                v->hrtf_was_active = false;
            }
            if (!c->is_stream && c->frame_count > 0U) {
                v->cursor_frame += base_step * (rmj_f64)frame_count;
                if (!v->looping && v->cursor_frame >= (rmj_f64)c->frame_count) voice_release(eng, v);
                else if (v->looping) v->cursor_frame = fmod(v->cursor_frame, (rmj_f64)c->frame_count);
            }
            continue;
        }

        active_mixed++;
        bool full = (v->quality_tier == RMJ_AUDIO_QUALITY_FULL);
        bool use_hrtf = (hrtf_on && full && v->spatial_3d && !v->disable_hrtf);
        rmj_f32 att = 1.0f, pan_l = 0.70710678f, pan_r = 0.70710678f, doppler = 1.0f, cone_g = 1.0f;
        rmj_f32 side = 0.0f, front = 1.0f, up_d = 0.0f;
        rmj_f32 dist = 0.0f;
        rmj_u32 itd_delay_l = 0U, itd_delay_r = 0U;

        if (v->spatial_3d) {
            rmj_vec3 to_src = rmj_v3_sub(v->position, eng->listener.position);
            dist = rmj_v3_len(to_src);
            att = rmj_audio_compute_attenuation(v->atten_model, dist, v->min_distance, v->max_distance, v->rolloff);
            if (dist > 1e-4f) {
                rmj_vec3 dir = rmj_v3_scale(to_src, 1.0f / dist);
                side = fmaxf(-1.0f, fminf(1.0f, rmj_v3_dot(dir, eng->listener_right)));
                front = fmaxf(-1.0f, fminf(1.0f, rmj_v3_dot(dir, eng->listener.forward)));
                up_d = fmaxf(-1.0f, fminf(1.0f, rmj_v3_dot(dir, eng->listener_up)));
                rmj_f32 ang = (side + 1.0f) * (RMJ_HALF_PI * 0.5f);
                pan_l = cosf(ang); pan_r = sinf(ang);

                if (full) {
                    if (!use_hrtf) {
                        /* Acoustic ITD Haas ear-to-ear micro-delay (max ~0.65 ms @ 48kHz) */
                        rmj_u32 itd = (rmj_u32)(fabsf(side) * 0.00065f * (rmj_f32)eng->sample_rate);
                        if (itd >= RMJ_AUDIO_ITD_MAX_FRAMES) itd = RMJ_AUDIO_ITD_MAX_FRAMES - 1U;
                        if (side > 0.0f) itd_delay_l = itd; else itd_delay_r = itd;
                    }

                    /* Directional emission cone */
                    if (rmj_v3_len_sq(v->forward) > 1e-6f && v->cone_outer_rad > 0.0f) {
                        rmj_f32 d_ang = acosf(fmaxf(-1.0f, fminf(1.0f, rmj_v3_dot(v->forward, rmj_v3_neg(dir)))));
                        if (d_ang > v->cone_inner_rad) {
                            if (d_ang >= v->cone_outer_rad) cone_g = v->cone_outer_gain;
                            else {
                                rmj_f32 t = (d_ang - v->cone_inner_rad) / fmaxf(v->cone_outer_rad - v->cone_inner_rad, 1e-5f);
                                cone_g = 1.0f + (v->cone_outer_gain - 1.0f) * t;
                            }
                        }
                    }

                    if (v->doppler_scale > 0.0f) {
                        rmj_f32 vl = rmj_v3_dot(eng->listener.velocity, dir) * v->doppler_scale;
                        rmj_f32 vs = rmj_v3_dot(v->velocity, dir) * v->doppler_scale;
                        rmj_f32 denom = fmaxf(10.0f, RMJ_AUDIO_SPEED_OF_SOUND + vs);
                        doppler = fmaxf(0.25f, fminf(4.0f, (RMJ_AUDIO_SPEED_OF_SOUND + vl) / denom));
                    }
                }
            }
        }

        if (v->hrtf_was_active && !use_hrtf) {
            memset(v->hrtf_hist, 0, sizeof(v->hrtf_hist));
            v->hrtf_pos = 0U;
            v->hrtf_has_prev = false;
            v->bd_l_x1 = v->bd_l_y1 = 0.0f;
            v->bd_r_x1 = v->bd_r_y1 = 0.0f;
            memset(v->itd_buf_l, 0, sizeof(v->itd_buf_l));
            memset(v->itd_buf_r, 0, sizeof(v->itd_buf_r));
            v->itd_pos = 0U;
            v->hrtf_was_active = false;
        }

        if (use_hrtf) {
            rmj_hrtf_sample_direction(eng->hrtf, side, front, up_d,
                                      v->hrtf_cur_l, v->hrtf_cur_r,
                                      &v->bd_cur_l, &v->bd_cur_r,
                                      &v->hrtf_itd_cur_l, &v->hrtf_itd_cur_r);
            if (!v->hrtf_has_prev) {
                memcpy(v->hrtf_prev_l, v->hrtf_cur_l, sizeof(v->hrtf_cur_l));
                memcpy(v->hrtf_prev_r, v->hrtf_cur_r, sizeof(v->hrtf_cur_r));
                v->bd_prev_l = v->bd_cur_l;
                v->bd_prev_r = v->bd_cur_r;
                v->hrtf_itd_prev_l = v->hrtf_itd_cur_l;
                v->hrtf_itd_prev_r = v->hrtf_itd_cur_r;
                v->bd_l_x1 = v->bd_l_y1 = 0.0f;
                v->bd_r_x1 = v->bd_r_y1 = 0.0f;
                memset(v->hrtf_hist, 0, sizeof(v->hrtf_hist));
                v->hrtf_pos = 0U;
                memset(v->itd_buf_l, 0, sizeof(v->itd_buf_l));
                memset(v->itd_buf_r, 0, sizeof(v->itd_buf_r));
                v->itd_pos = 0U;
                v->hrtf_has_prev = true;
                v->hrtf_was_active = true;
            }
        }

        rmj_f32 tgt_gl = use_hrtf ? (v->gain * att * cone_g)
                                  : (v->gain * att * cone_g * pan_l * (v->spatial_3d ? 1.41421356f : 1.0f));
        rmj_f32 tgt_gr = use_hrtf ? (v->gain * att * cone_g)
                                  : (v->gain * att * cone_g * pan_r * (v->spatial_3d ? 1.41421356f : 1.0f));
        if (!v->has_ramped_once) { v->cur_gl = tgt_gl; v->cur_gr = tgt_gr; v->has_ramped_once = true; }
        rmj_f32 d_gl = (tgt_gl - v->cur_gl) * inv_blk;
        rmj_f32 d_gr = (tgt_gr - v->cur_gr) * inv_blk;

        /* Occlusion + distance air-absorption biquad low-pass */
        if (full && (v->occlusion > 0.001f || (v->spatial_3d && dist > 15.0f))) {
            rmj_f32 occ_hz = 20000.0f * powf(0.03f, v->occlusion);
            rmj_f32 air_hz = 20000.0f / (1.0f + fmaxf(0.0f, dist - 15.0f) * 0.025f);
            rmj_audio_biquad_desc lpd = { RMJ_AUDIO_BIQUAD_LOWPASS, fminf(occ_hz, air_hz), 0.7071f, 0.0f };
            biquad_configure(&v->occ_lp, &lpd, eng->sample_rate);
        } else {
            v->occ_lp.active = false;
        }

        rmj_f32 rev_send = full ? fmaxf(v->reverb_send, z_mix > 0.0f ? 0.5f * z_w : 0.0f) : 0.0f;
        audio_bus_state* bs = &eng->buses[v->bus_id];
        bool ended = false;
        rmj_f64 step = base_step * (rmj_f64)doppler;
        if (!isfinite(step) || step < 0.0) step = 0.0;
        if (step > 64.0) step = 64.0;

        for (rmj_u32 f = 0U; f < frame_count; ++f) {
            if (v->delay_remaining > 0U) { v->delay_remaining--; continue; }

            rmj_f32 sl = 0.0f, sr = 0.0f;
            bool ok = c->is_stream ? sample_stream_voice(v, c, step, full, &sl, &sr)
                                   : sample_resident_clip(c, v->cursor_frame, v->looping, full, &sl, &sr);
            if (!ok) { ended = true; break; }
            if (!c->is_stream) v->cursor_frame += step;

            biquad_process_stereo(&v->voice_eq, &sl, &sr);
            biquad_process_stereo(&v->occ_lp, &sl, &sr);

            /* Envelope (fade-in / fade-out) */
            if (v->fading_out) {
                v->env_gain -= v->fade_out_step;
                if (v->env_gain <= 0.0f) { v->env_gain = 0.0f; ended = true; break; }
            } else if (v->env_gain < 1.0f && v->fade_in_step > 0.0f) {
                v->env_gain = fminf(1.0f, v->env_gain + v->fade_in_step);
            }

            v->cur_gl += d_gl; v->cur_gr += d_gr;
            rmj_f32 ol = 0.0f, or_ = 0.0f;
            if (use_hrtf) {
                rmj_f32 mono = 0.5f * (sl + sr) * v->env_gain * v->cur_gl;
                v->hrtf_hist[v->hrtf_pos] = isfinite(mono) ? mono : 0.0f;
                rmj_f32 xf = (rmj_f32)f * inv_blk;
                rmj_f32 xfm = 1.0f - xf;
                rmj_f32 acc_l = 0.0f, acc_r = 0.0f;
                rmj_u32 hp = v->hrtf_pos;
                for (rmj_u32 k = 0U; k < RMJ_HRTF_TAPS; ++k) {
                    rmj_f32 x = v->hrtf_hist[(hp - k) & (RMJ_HRTF_TAPS - 1U)];
                    rmj_f32 hl = v->hrtf_prev_l[k] * xfm + v->hrtf_cur_l[k] * xf;
                    rmj_f32 hr = v->hrtf_prev_r[k] * xfm + v->hrtf_cur_r[k] * xf;
                    acc_l += x * hl;
                    acc_r += x * hr;
                }
                v->hrtf_pos = (hp + 1U) & (RMJ_HRTF_TAPS - 1U);

                /* Exact causal 1-pole Brown-Duda head-shadowing shelf per ear */
                rmj_f32 xl = isfinite(acc_l) ? acc_l : 0.0f;
                rmj_f32 xr = isfinite(acc_r) ? acc_r : 0.0f;
                rmj_f32 b0l = v->bd_prev_l.b0 * xfm + v->bd_cur_l.b0 * xf;
                rmj_f32 b1l = v->bd_prev_l.b1 * xfm + v->bd_cur_l.b1 * xf;
                rmj_f32 a1l = v->bd_prev_l.a1 * xfm + v->bd_cur_l.a1 * xf;
                rmj_f32 yl = b0l * xl + b1l * v->bd_l_x1 - a1l * v->bd_l_y1;
                if (!isfinite(yl) || fabsf(yl) < 1e-20f) yl = 0.0f;
                v->bd_l_x1 = xl;
                v->bd_l_y1 = yl;

                rmj_f32 b0r = v->bd_prev_r.b0 * xfm + v->bd_cur_r.b0 * xf;
                rmj_f32 b1r = v->bd_prev_r.b1 * xfm + v->bd_cur_r.b1 * xf;
                rmj_f32 a1r = v->bd_prev_r.a1 * xfm + v->bd_cur_r.a1 * xf;
                rmj_f32 yr = b0r * xr + b1r * v->bd_r_x1 - a1r * v->bd_r_y1;
                if (!isfinite(yr) || fabsf(yr) < 1e-20f) yr = 0.0f;
                v->bd_r_x1 = xr;
                v->bd_r_y1 = yr;

                /* Decoupled fractional Woodworth ITD delay line */
                rmj_f32 dl_s = v->hrtf_itd_prev_l * xfm + v->hrtf_itd_cur_l * xf;
                rmj_f32 dr_s = v->hrtf_itd_prev_r * xfm + v->hrtf_itd_cur_r * xf;
                rmj_f32 max_d = (rmj_f32)(RMJ_AUDIO_ITD_MAX_FRAMES - 2U);
                if (!isfinite(dl_s) || dl_s < 0.0f) dl_s = 0.0f;
                if (dl_s > max_d) dl_s = max_d;
                if (!isfinite(dr_s) || dr_s < 0.0f) dr_s = 0.0f;
                if (dr_s > max_d) dr_s = max_d;

                rmj_u32 ip = v->itd_pos;
                v->itd_buf_l[ip] = yl;
                v->itd_buf_r[ip] = yr;
                rmj_u32 dl0 = (rmj_u32)dl_s;
                rmj_f32 dlf = dl_s - (rmj_f32)dl0;
                rmj_f32 l0 = v->itd_buf_l[(ip + RMJ_AUDIO_ITD_MAX_FRAMES - dl0) & (RMJ_AUDIO_ITD_MAX_FRAMES - 1U)];
                rmj_f32 l1 = v->itd_buf_l[(ip + RMJ_AUDIO_ITD_MAX_FRAMES - (dl0 + 1U)) & (RMJ_AUDIO_ITD_MAX_FRAMES - 1U)];
                ol = l0 + (l1 - l0) * dlf;

                rmj_u32 dr0 = (rmj_u32)dr_s;
                rmj_f32 drf = dr_s - (rmj_f32)dr0;
                rmj_f32 r0 = v->itd_buf_r[(ip + RMJ_AUDIO_ITD_MAX_FRAMES - dr0) & (RMJ_AUDIO_ITD_MAX_FRAMES - 1U)];
                rmj_f32 r1 = v->itd_buf_r[(ip + RMJ_AUDIO_ITD_MAX_FRAMES - (dr0 + 1U)) & (RMJ_AUDIO_ITD_MAX_FRAMES - 1U)];
                or_ = r0 + (r1 - r0) * drf;
                v->itd_pos = (ip + 1U) & (RMJ_AUDIO_ITD_MAX_FRAMES - 1U);
            } else {
                ol = sl * v->cur_gl * v->env_gain;
                or_ = sr * v->cur_gr * v->env_gain;
                if (full && (itd_delay_l > 0U || itd_delay_r > 0U)) {
                    v->itd_buf_l[v->itd_pos] = ol;
                    v->itd_buf_r[v->itd_pos] = or_;
                    ol  = v->itd_buf_l[(v->itd_pos + RMJ_AUDIO_ITD_MAX_FRAMES - itd_delay_l) & (RMJ_AUDIO_ITD_MAX_FRAMES - 1U)];
                    or_ = v->itd_buf_r[(v->itd_pos + RMJ_AUDIO_ITD_MAX_FRAMES - itd_delay_r) & (RMJ_AUDIO_ITD_MAX_FRAMES - 1U)];
                    v->itd_pos = (v->itd_pos + 1U) & (RMJ_AUDIO_ITD_MAX_FRAMES - 1U);
                }
            }

            bs->scratch_dry[f * 2U] += ol;
            bs->scratch_dry[f * 2U + 1U] += or_;
            if (rev_send > 0.0f) {
                bs->scratch_wet[f * 2U] += ol * rev_send;
                bs->scratch_wet[f * 2U + 1U] += or_ * rev_send;
            }
        }
        if (use_hrtf) {
            memcpy(v->hrtf_prev_l, v->hrtf_cur_l, sizeof(v->hrtf_cur_l));
            memcpy(v->hrtf_prev_r, v->hrtf_cur_r, sizeof(v->hrtf_cur_r));
            v->bd_prev_l = v->bd_cur_l;
            v->bd_prev_r = v->bd_cur_r;
            v->hrtf_itd_prev_l = v->hrtf_itd_cur_l;
            v->hrtf_itd_prev_r = v->hrtf_itd_cur_r;
        }
        if (ended) voice_release(eng, v);
    }

    /* Bus leaf->root fold with Biquad EQ + Pre-Delayed Freeverb Stereo Reverb */
    for (rmj_u32 idx = 0U; idx < RMJ_AUDIO_MAX_BUSES; ++idx) {
        rmj_u32 b = eng->bus_topo_order[idx];
        audio_bus_state* bs = &eng->buses[b];
        if (bs->muted) {
            memset(bs->scratch_dry, 0, sizeof(rmj_f32) * floats);
            memset(bs->scratch_wet, 0, sizeof(rmj_f32) * floats);
            continue;
        }

        rmj_f32 rmix = bs->reverb_mix;
        rmj_f32 rdec = bs->reverb_decay;
        rmj_f32 rdmp = bs->reverb_damping;
        bool zone_override = (b == RMJ_AUDIO_MASTER_BUS && z_mix > bs->reverb_mix);
        if (zone_override) {
            rmix = z_mix; rdec = z_dec; rdmp = z_damp;
        }
        rmj_u32 pd_frames = (rmj_u32)((bs->reverb_pre_delay_ms * 0.001f) * (rmj_f32)eng->sample_rate);
        if (pd_frames >= bs->pre_delay_cap) pd_frames = bs->pre_delay_cap - 1U;

        for (rmj_u32 f = 0U; f < frame_count; ++f) {
            rmj_f32 dl = bs->scratch_dry[f * 2U];
            rmj_f32 dr = bs->scratch_dry[f * 2U + 1U];
            biquad_process_stereo(&bs->eq, &dl, &dr);
            if (b == RMJ_AUDIO_MASTER_BUS && eng->zone_lp.active) {
                biquad_process_stereo(&eng->zone_lp, &dl, &dr);
            }
            if (rmix > 0.0f) {
                rmj_f32 z_inject = zone_override ? 0.5f : 0.0f;
                rmj_f32 in_l = bs->scratch_wet[f * 2U] + dl * z_inject;
                rmj_f32 in_r = bs->scratch_wet[f * 2U + 1U] + dr * z_inject;
                bs->pre_delay_l[bs->pre_delay_pos] = in_l;
                bs->pre_delay_r[bs->pre_delay_pos] = in_r;
                rmj_u32 ridx = (bs->pre_delay_pos + bs->pre_delay_cap - pd_frames) % bs->pre_delay_cap;
                rmj_f32 wl = freeverb_tick(&bs->rev_l, bs->pre_delay_l[ridx], rdec, rdmp);
                rmj_f32 wr = freeverb_tick(&bs->rev_r, bs->pre_delay_r[ridx], rdec, rdmp);
                bs->pre_delay_pos = (bs->pre_delay_pos + 1U) % bs->pre_delay_cap;
                dl += wl * rmix;
                dr += wr * rmix;
            }
            bs->scratch_dry[f * 2U] = dl * bs->gain;
            bs->scratch_dry[f * 2U + 1U] = dr * bs->gain;
        }
        if (b != RMJ_AUDIO_MASTER_BUS) {
            audio_bus_state* p = &eng->buses[bs->parent_bus];
            for (rmj_u32 s = 0U; s < floats; ++s) p->scratch_dry[s] += bs->scratch_dry[s];
        }
    }

    /* Master Stereo Soft-Knee Compressor/Limiter (6 dB quadratic knee) + tanh safety ceiling */
    const rmj_f32* master = eng->buses[RMJ_AUDIO_MASTER_BUS].scratch_dry;
    rmj_f32 thresh_db = eng->limiter.threshold_db;
    rmj_f32 makeup = db_to_lin(eng->limiter.makeup_db);
    rmj_f32 att_c = expf(-1.0f / fmaxf(1.0f, eng->limiter.attack_ms * 0.001f * (rmj_f32)eng->sample_rate));
    rmj_f32 rel_c = expf(-1.0f / fmaxf(1.0f, eng->limiter.release_ms * 0.001f * (rmj_f32)eng->sample_rate));
    rmj_f32 slope = (1.0f / eng->limiter.ratio) - 1.0f;
    const rmj_f32 knee_db = 6.0f;
    rmj_f32 peak = 0.0f, last_lg = 1.0f;
    for (rmj_u32 f = 0U; f < frame_count; ++f) {
        rmj_f32 l = isfinite(master[f * 2U]) ? master[f * 2U] : 0.0f;
        rmj_f32 r = isfinite(master[f * 2U + 1U]) ? master[f * 2U + 1U] : 0.0f;
        if (eng->limiter.enabled) {
            rmj_f32 lvl = fmaxf(fabsf(l), fabsf(r));
            rmj_f32 tgt_g = 1.0f;
            if (lvl > 1e-6f) {
                rmj_f32 lvl_db = 20.0f * log10f(lvl);
                rmj_f32 over_db = lvl_db - thresh_db;
                rmj_f32 gain_db = 0.0f;
                if (over_db > -0.5f * knee_db) {
                    if (over_db < 0.5f * knee_db) {
                        rmj_f32 kd = over_db + 0.5f * knee_db;
                        gain_db = slope * (kd * kd) / (2.0f * knee_db);
                    } else {
                        gain_db = slope * over_db;
                    }
                    tgt_g = db_to_lin(gain_db);
                }
            }
            rmj_f32 c = (tgt_g < eng->limiter_env) ? att_c : rel_c;
            eng->limiter_env = eng->limiter_env * c + tgt_g * (1.0f - c);
            last_lg = eng->limiter_env;
            l *= eng->limiter_env * makeup;
            r *= eng->limiter_env * makeup;
        }
        l = tanhf(l); r = tanhf(r);
        eng->mix_out_scratch[f * 2U] = l;
        eng->mix_out_scratch[f * 2U + 1U] = r;
        peak = fmaxf(peak, fmaxf(fabsf(l), fabsf(r)));
    }
    if (out_stereo_interleaved) memcpy(out_stereo_interleaved, eng->mix_out_scratch, sizeof(rmj_f32) * floats);
    if (eng->output_fn) eng->output_fn(eng->output_user_data, eng->mix_out_scratch, frame_count, eng->sample_rate);

    rmj_usize mem_bytes = sizeof(*eng) +
        (eng->hrtf ? sizeof(rmj_hrtf_bank) : 0U) +
        sizeof(audio_clip_slot) * (rmj_usize)eng->max_clips +
        sizeof(audio_voice_slot) * (rmj_usize)eng->max_voices +
        sizeof(voice_rank_item) * (rmj_usize)eng->max_voices +
        sizeof(rmj_f32) * 2U * (rmj_usize)eng->max_block_frames * (1U + RMJ_AUDIO_MAX_BUSES * 2U);
    for (rmj_u32 b = 0U; b < RMJ_AUDIO_MAX_BUSES; ++b) {
        const audio_bus_state* bs = &eng->buses[b];
        mem_bytes += sizeof(rmj_f32) * 2U * (rmj_usize)bs->pre_delay_cap;
        for (rmj_u32 ci = 0U; ci < RMJ_AUDIO_NUM_COMBS; ++ci) {
            mem_bytes += sizeof(rmj_f32) * ((rmj_usize)bs->rev_l.comb_len[ci] + (rmj_usize)bs->rev_r.comb_len[ci]);
        }
        for (rmj_u32 ai = 0U; ai < RMJ_AUDIO_NUM_ALLPASS; ++ai) {
            mem_bytes += sizeof(rmj_f32) * ((rmj_usize)bs->rev_l.ap_len[ai] + (rmj_usize)bs->rev_r.ap_len[ai]);
        }
    }

    eng->total_frames_mixed_local += (rmj_u64)frame_count;
    rmj_u32 seq = atomic_load_explicit(&eng->stats_seq, memory_order_relaxed);
    atomic_store_explicit(&eng->stats_seq, seq + 1U, memory_order_relaxed);
    atomic_thread_fence(memory_order_release);
    atomic_store_explicit(&eng->stats.live_clips, live_clips, memory_order_relaxed);
    atomic_store_explicit(&eng->stats.live_voices, live_voices, memory_order_relaxed);
    atomic_store_explicit(&eng->stats.active_mixed_voices, active_mixed, memory_order_relaxed);
    atomic_store_explicit(&eng->stats.virtualized_voices, virtual_n, memory_order_relaxed);
    atomic_store_explicit(&eng->stats.streaming_voices, streaming_n, memory_order_relaxed);
    atomic_store_explicit(&eng->stats.cmd_dropped, atomic_load_explicit(&eng->cmd_dropped, memory_order_relaxed), memory_order_relaxed);
    atomic_store_explicit(&eng->stats.total_frames_mixed, eng->total_frames_mixed_local, memory_order_relaxed);
    atomic_store_explicit(&eng->stats.last_peak_abs, peak, memory_order_relaxed);
    atomic_store_explicit(&eng->stats.last_limiter_gain, last_lg, memory_order_relaxed);
    atomic_store_explicit(&eng->stats.active_zone_reverb_mix, z_mix, memory_order_relaxed);
    atomic_store_explicit(&eng->stats.active_zone_priority, eng->cur_z_prio, memory_order_relaxed);
    atomic_store_explicit(&eng->stats.hrtf_enabled, hrtf_on, memory_order_relaxed);
    atomic_store_explicit(&eng->stats.memory_bytes, mem_bytes, memory_order_relaxed);
    atomic_thread_fence(memory_order_release);
    atomic_store_explicit(&eng->stats_seq, seq + 2U, memory_order_release);
    return RMJ_OK;
}

void rmj_audio_get_stats(const rmj_audio_engine* eng, rmj_audio_stats* out_stats) {
    if (!eng || !out_stats) return;
    rmj_audio_stats snap;
    memset(&snap, 0, sizeof(snap));
    for (;;) {
        rmj_u32 s0 = atomic_load_explicit(&eng->stats_seq, memory_order_acquire);
        if (s0 & 1U) continue;
        snap.live_clips = atomic_load_explicit(&eng->stats.live_clips, memory_order_relaxed);
        snap.live_voices = atomic_load_explicit(&eng->stats.live_voices, memory_order_relaxed);
        snap.active_mixed_voices = atomic_load_explicit(&eng->stats.active_mixed_voices, memory_order_relaxed);
        snap.virtualized_voices = atomic_load_explicit(&eng->stats.virtualized_voices, memory_order_relaxed);
        snap.streaming_voices = atomic_load_explicit(&eng->stats.streaming_voices, memory_order_relaxed);
        snap.cmd_dropped = atomic_load_explicit(&eng->stats.cmd_dropped, memory_order_relaxed);
        snap.total_frames_mixed = atomic_load_explicit(&eng->stats.total_frames_mixed, memory_order_relaxed);
        snap.last_peak_abs = atomic_load_explicit(&eng->stats.last_peak_abs, memory_order_relaxed);
        snap.last_limiter_gain = atomic_load_explicit(&eng->stats.last_limiter_gain, memory_order_relaxed);
        snap.active_zone_reverb_mix = atomic_load_explicit(&eng->stats.active_zone_reverb_mix, memory_order_relaxed);
        snap.active_zone_priority = atomic_load_explicit(&eng->stats.active_zone_priority, memory_order_relaxed);
        snap.hrtf_enabled = atomic_load_explicit(&eng->stats.hrtf_enabled, memory_order_relaxed);
        snap.memory_bytes = atomic_load_explicit(&eng->stats.memory_bytes, memory_order_relaxed);
        atomic_thread_fence(memory_order_acquire);
        rmj_u32 s1 = atomic_load_explicit(&eng->stats_seq, memory_order_acquire);
        if (s0 == s1) break;
    }
    *out_stats = snap;
}
