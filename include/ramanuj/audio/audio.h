#ifndef RAMANUJ_AUDIO_H
#define RAMANUJ_AUDIO_H

#include "../core/alloc.h"
#include "../core/handle.h"
#include "../core/math.h"
#include "../core/result.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Production AAA Spatial Audio Engine & Real-Time DSP Mixer (T2.7 Upgraded).
 *
 * Guarantees:
 *  - Pure C11, zero OS/ALSA/PipeWire/Vulkan/Qt/ECS/physics/animation dependencies.
 *  - Zero bare malloc/free, zero hardcoded sound/bus names, zero per-block heap allocs.
 *  - Built-in WAV PCM/float asset decoder (8/16/24/32-bit PCM & 32-bit IEEE float).
 *  - Cubic Hermite (4-point Catmull-Rom) resampling + Doppler + parameter de-zippering.
 *  - True 3D spatialization: distance models, directional sound cones, equal-power panning,
 *    ITD Haas ear-to-ear micro-delay, air-absorption HF roll-off, occlusion biquad LPF.
 *  - Hierarchical buses (cycle-checked) with RBJ DF2T biquad parametric EQ and full
 *    Freeverb-class stereo reverb (pre-delay + 4 parallel damped combs + 2 series all-pass).
 *  - Spatial Reverb Zones blended smoothly by listener position.
 *  - Master stereo soft-knee compressor/limiter + tanh safety ceiling.
 *  - Weighted randomized Sound Cues, fade-in/fade-out envelopes, sample-accurate delay.
 *  - Lock-free SPSC atomic command queue for concurrent sim->audio thread updates.
 */

#define RMJ_AUDIO_MAX_BUSES        16U
#define RMJ_AUDIO_MASTER_BUS       0U
#define RMJ_AUDIO_SPEED_OF_SOUND   343.0f
#define RMJ_AUDIO_MAX_CUE_CLIPS    16U
#define RMJ_AUDIO_MAX_REVERB_ZONES 32U
#define RMJ_AUDIO_CMD_RING_CAP     256U /* power of two */

typedef struct rmj_audio_engine rmj_audio_engine;

typedef struct rmj_audio_clip_h  { rmj_handle handle; } rmj_audio_clip_h;
typedef struct rmj_audio_voice_h { rmj_handle handle; } rmj_audio_voice_h;
#define RMJ_AUDIO_CLIP_INVALID   ((rmj_audio_clip_h){ RMJ_HANDLE_INVALID })
#define RMJ_AUDIO_VOICE_INVALID  ((rmj_audio_voice_h){ RMJ_HANDLE_INVALID })

typedef enum rmj_audio_attenuation_model {
    RMJ_AUDIO_ATTEN_NONE        = 0,
    RMJ_AUDIO_ATTEN_LINEAR      = 1,
    RMJ_AUDIO_ATTEN_INVERSE     = 2,
    RMJ_AUDIO_ATTEN_EXPONENTIAL = 3
} rmj_audio_attenuation_model;

typedef enum rmj_audio_quality_tier {
    RMJ_AUDIO_QUALITY_FULL    = 0, /* Cubic + ITD + Doppler + cone + biquad + reverb */
    RMJ_AUDIO_QUALITY_REDUCED = 1, /* Linear + pan + attenuation */
    RMJ_AUDIO_QUALITY_VIRTUAL = 2  /* Silent timeline advance */
} rmj_audio_quality_tier;

typedef enum rmj_audio_biquad_type {
    RMJ_AUDIO_BIQUAD_BYPASS    = 0,
    RMJ_AUDIO_BIQUAD_LOWPASS   = 1,
    RMJ_AUDIO_BIQUAD_HIGHPASS  = 2,
    RMJ_AUDIO_BIQUAD_BANDPASS  = 3,
    RMJ_AUDIO_BIQUAD_LOWSHELF  = 4,
    RMJ_AUDIO_BIQUAD_HIGHSHELF = 5,
    RMJ_AUDIO_BIQUAD_PEAKING   = 6
} rmj_audio_biquad_type;

typedef rmj_u32 (*rmj_audio_stream_read_fn)(void* user_data,
                                            rmj_f32* out_interleaved,
                                            rmj_u32 frame_count,
                                            rmj_u32 channels,
                                            bool looping,
                                            bool* out_eof);
typedef void (*rmj_audio_stream_seek_zero_fn)(void* user_data);

typedef void (*rmj_audio_output_fn)(void* user_data,
                                    const rmj_f32* stereo_interleaved,
                                    rmj_u32 frame_count,
                                    rmj_u32 sample_rate);

typedef struct rmj_audio_biquad_desc {
    rmj_audio_biquad_type type;
    rmj_f32 freq_hz;  /* [20 .. sr*0.48] */
    rmj_f32 q;        /* [0.1 .. 20.0], 0 defaults to 0.7071 */
    rmj_f32 gain_db;  /* Used for shelf/peaking [-24 .. +24] */
} rmj_audio_biquad_desc;

typedef struct rmj_audio_limiter_desc {
    bool    enabled;
    rmj_f32 threshold_db; /* [-60 .. 0], e.g. -1.0 */
    rmj_f32 ratio;        /* [1 .. 20], e.g. 8.0 */
    rmj_f32 attack_ms;    /* [0.1 .. 100], e.g. 2.0 */
    rmj_f32 release_ms;   /* [5 .. 1000], e.g. 60.0 */
    rmj_f32 makeup_db;    /* [-12 .. +24] */
} rmj_audio_limiter_desc;

typedef struct rmj_audio_clip_desc {
    rmj_u32        struct_size;
    rmj_u32        version;
    const rmj_f32* pcm_interleaved;
    rmj_u32        frame_count;
    rmj_u32        sample_rate;
    rmj_u32        channels; /* 1 or 2 */
} rmj_audio_clip_desc;

typedef struct rmj_audio_stream_desc {
    rmj_u32                       struct_size;
    rmj_u32                       version;
    rmj_u32                       sample_rate;
    rmj_u32                       channels; /* 1 or 2 */
    rmj_audio_stream_read_fn      read_fn;
    rmj_audio_stream_seek_zero_fn seek_zero_fn;
    void*                         user_data;
} rmj_audio_stream_desc;

typedef struct rmj_audio_bus_desc {
    rmj_u32               parent_bus;
    rmj_f32               gain;
    rmj_f32               reverb_mix;          /* [0..1] */
    rmj_f32               reverb_decay;        /* [0..0.96] room feedback */
    rmj_f32               reverb_damping;      /* [0..0.95] HF absorption inside tail */
    rmj_f32               reverb_pre_delay_ms; /* [0..100] */
    rmj_audio_biquad_desc eq;
    bool                  muted;
} rmj_audio_bus_desc;

typedef struct rmj_audio_reverb_zone_desc {
    bool     active;
    rmj_vec3 center;
    rmj_f32  inner_radius;
    rmj_f32  outer_radius; /* >= inner_radius */
    rmj_i32  priority;
    rmj_f32  reverb_mix;
    rmj_f32  reverb_decay;
    rmj_f32  reverb_damping;
    rmj_f32  lowpass_hz;   /* 0 = no zone LPF override */
} rmj_audio_reverb_zone_desc;

typedef struct rmj_audio_voice_desc {
    rmj_u32                     struct_size;
    rmj_u32                     version;
    rmj_audio_clip_h            clip;
    rmj_u32                     bus_id;
    bool                        spatial_3d;
    bool                        looping;
    rmj_f32                     gain;
    rmj_f32                     pitch;
    rmj_f32                     priority;
    rmj_vec3                    position;
    rmj_vec3                    velocity;
    rmj_vec3                    forward;        /* Directional cone forward (zero = omnidirectional) */
    rmj_f32                     cone_inner_rad; /* Full-gain cone half-angle */
    rmj_f32                     cone_outer_rad; /* Outer cone half-angle (>= inner) */
    rmj_f32                     cone_outer_gain;/* Gain outside outer cone [0..1] */
    rmj_audio_attenuation_model atten_model;
    rmj_f32                     min_distance;
    rmj_f32                     max_distance;
    rmj_f32                     rolloff;        /* 0 defaults to 1.0 */
    rmj_f32                     occlusion;      /* [0..1] biquad LPF + mild gain dip */
    rmj_f32                     reverb_send;    /* [0..1] */
    rmj_f32                     doppler_scale;  /* [0..4] */
    rmj_f32                     fade_in_sec;    /* >= 0 */
    rmj_u32                     delay_frames;   /* Sample-accurate start delay */
    rmj_audio_biquad_desc       voice_eq;
    rmj_audio_quality_tier      quality_tier;
    bool                        disable_hrtf;   /* Opt out of engine HRTF for this voice */
} rmj_audio_voice_desc;

typedef struct rmj_audio_cue_desc {
    rmj_audio_clip_h clips[RMJ_AUDIO_MAX_CUE_CLIPS];
    rmj_f32          weights[RMJ_AUDIO_MAX_CUE_CLIPS]; /* 0 defaults to 1.0 */
    rmj_u32          clip_count;
    rmj_f32          pitch_min; /* 0 defaults to 1.0 */
    rmj_f32          pitch_max; /* 0 defaults to 1.0 */
    rmj_f32          gain_min;  /* 0 defaults to 1.0 */
    rmj_f32          gain_max;  /* 0 defaults to 1.0 */
} rmj_audio_cue_desc;

typedef struct rmj_audio_listener {
    rmj_vec3 position;
    rmj_vec3 forward;
    rmj_vec3 up;
    rmj_vec3 velocity;
} rmj_audio_listener;

typedef struct rmj_audio_engine_desc {
    rmj_u32              struct_size;
    rmj_u32              version;
    const rmj_allocator* alloc;
    rmj_u32              sample_rate;       /* 0 defaults to 48000 */
    rmj_u32              max_clips;         /* 0 defaults to 128 */
    rmj_u32              max_voices;        /* 0 defaults to 256 */
    rmj_u32              max_active_voices; /* 0 defaults to 48 */
    rmj_u32              max_block_frames;  /* 0 defaults to 1024 */
    rmj_u32              seed;              /* Deterministic cue PRNG seed */
    bool                 enable_hrtf;       /* Precompute Woodworth/Brown-Duda HRTF binaural bank */
    rmj_audio_output_fn  output_fn;
    void*                output_user_data;
} rmj_audio_engine_desc;

typedef struct rmj_audio_stats {
    rmj_u32   live_clips;
    rmj_u32   live_voices;
    rmj_u32   active_mixed_voices;
    rmj_u32   virtualized_voices;
    rmj_u32   streaming_voices;
    rmj_u32   cmd_dropped;
    rmj_u64   total_frames_mixed;
    rmj_f32   last_peak_abs;
    rmj_f32   last_limiter_gain;
    rmj_f32   active_zone_reverb_mix;
    rmj_i32   active_zone_priority;
    bool      hrtf_enabled;
    rmj_usize memory_bytes;
} rmj_audio_stats;

RMJ_API rmj_result rmj_audio_create(const rmj_audio_engine_desc* desc, rmj_audio_engine** out_eng);
RMJ_API void       rmj_audio_destroy(rmj_audio_engine* eng);

RMJ_API rmj_result rmj_audio_set_listener(rmj_audio_engine* eng, const rmj_audio_listener* listener);
RMJ_API rmj_result rmj_audio_set_hrtf_enabled(rmj_audio_engine* eng, bool enabled);
RMJ_API rmj_result rmj_audio_configure_bus(rmj_audio_engine* eng, rmj_u32 bus_id, const rmj_audio_bus_desc* desc);
RMJ_API rmj_result rmj_audio_set_master_limiter(rmj_audio_engine* eng, const rmj_audio_limiter_desc* desc);
RMJ_API rmj_result rmj_audio_set_reverb_zone(rmj_audio_engine* eng, rmj_u32 zone_index,
                                             const rmj_audio_reverb_zone_desc* desc);

/* Pure C11 WAV decoder (8/16/24/32-bit PCM & 32-bit IEEE float, mono/stereo). */
RMJ_API rmj_result rmj_audio_decode_wav(const rmj_allocator* alloc,
                                        const rmj_u8* wav_bytes,
                                        rmj_usize wav_size,
                                        rmj_f32** out_pcm_interleaved,
                                        rmj_u32* out_frame_count,
                                        rmj_u32* out_sample_rate,
                                        rmj_u32* out_channels);

RMJ_API rmj_result rmj_audio_clip_create(rmj_audio_engine* eng, const rmj_audio_clip_desc* desc, rmj_audio_clip_h* out_clip);
RMJ_API rmj_result rmj_audio_stream_create(rmj_audio_engine* eng, const rmj_audio_stream_desc* desc, rmj_audio_clip_h* out_clip);
RMJ_API rmj_result rmj_audio_clip_destroy(rmj_audio_engine* eng, rmj_audio_clip_h clip);

RMJ_API rmj_result rmj_audio_voice_play(rmj_audio_engine* eng, const rmj_audio_voice_desc* desc, rmj_audio_voice_h* out_voice);
RMJ_API rmj_result rmj_audio_cue_play(rmj_audio_engine* eng, const rmj_audio_cue_desc* cue,
                                      const rmj_audio_voice_desc* base_desc, rmj_audio_voice_h* out_voice);
RMJ_API rmj_result rmj_audio_voice_stop(rmj_audio_engine* eng, rmj_audio_voice_h voice);
RMJ_API rmj_result rmj_audio_voice_fade_out(rmj_audio_engine* eng, rmj_audio_voice_h voice, rmj_f32 fade_sec);
RMJ_API rmj_result rmj_audio_voice_set_paused(rmj_audio_engine* eng, rmj_audio_voice_h voice, bool paused);
RMJ_API rmj_result rmj_audio_voice_set_spatial(rmj_audio_engine* eng, rmj_audio_voice_h voice,
                                               rmj_vec3 position, rmj_vec3 velocity, rmj_f32 occlusion);
RMJ_API rmj_result rmj_audio_voice_set_gain(rmj_audio_engine* eng, rmj_audio_voice_h voice, rmj_f32 gain);
RMJ_API rmj_result rmj_audio_voice_set_quality(rmj_audio_engine* eng, rmj_audio_voice_h voice, rmj_audio_quality_tier tier);
RMJ_API bool       rmj_audio_voice_is_playing(const rmj_audio_engine* eng, rmj_audio_voice_h voice);
RMJ_API bool       rmj_audio_voice_is_virtual(const rmj_audio_engine* eng, rmj_audio_voice_h voice);

/*
 * Lock-free SPSC simulation->audio command queue (safe across single producer & mixer thread).
 * NOTE: Non-cmd_* mutators (voice_play, voice_stop, clip_create, clip_destroy, configure_bus,
 * set_reverb_zone, set_master_limiter, set_listener) are NOT thread-safe against a concurrent
 * rmj_audio_mix_block() on another thread; stop the device or use cmd_* while streaming live.
 */
RMJ_API rmj_result rmj_audio_cmd_set_gain(rmj_audio_engine* eng, rmj_audio_voice_h voice, rmj_f32 gain);
RMJ_API rmj_result rmj_audio_cmd_set_spatial(rmj_audio_engine* eng, rmj_audio_voice_h voice,
                                             rmj_vec3 position, rmj_vec3 velocity, rmj_f32 occlusion);
RMJ_API rmj_result rmj_audio_cmd_stop(rmj_audio_engine* eng, rmj_audio_voice_h voice);
RMJ_API rmj_result rmj_audio_cmd_set_paused(rmj_audio_engine* eng, rmj_audio_voice_h voice, bool paused);
RMJ_API rmj_result rmj_audio_cmd_fade_out(rmj_audio_engine* eng, rmj_audio_voice_h voice, rmj_f32 fade_sec);
RMJ_API rmj_result rmj_audio_cmd_set_listener(rmj_audio_engine* eng, const rmj_audio_listener* listener);
RMJ_API rmj_result rmj_audio_cmd_set_bus_gain(rmj_audio_engine* eng, rmj_u32 bus_id, rmj_f32 gain);

RMJ_API rmj_f32    rmj_audio_compute_attenuation(rmj_audio_attenuation_model model,
                                                 rmj_f32 distance,
                                                 rmj_f32 min_distance,
                                                 rmj_f32 max_distance,
                                                 rmj_f32 rolloff);

RMJ_API rmj_result rmj_audio_mix_block(rmj_audio_engine* eng, rmj_u32 frame_count, rmj_f32* out_stereo_interleaved);
/* Lock-free seqlock snapshot (safe concurrently while rmj_audio_mix_block runs on audio thread). */
RMJ_API void       rmj_audio_get_stats(const rmj_audio_engine* eng, rmj_audio_stats* out_stats);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_AUDIO_H */
