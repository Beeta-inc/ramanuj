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
 * Spatial Audio Engine & Deterministic Software Mixer (T2.7).
 *
 * Guarantees:
 *  - Pure C11, zero OS/ALSA/PipeWire/Vulkan/Qt/ECS/physics/animation dependencies.
 *  - Optional caller output callback allows real-time hardware sinks to pull mixed blocks.
 *  - Hierarchical mixer buses (cycle-checked) with per-bus gain, mute & stereo reverb tail.
 *  - Resident PCM clips AND callback-backed streaming sources (zero giant RAM loads).
 *  - 2D/3D voices with generation-checked handles, priority virtualization, distance models
 *    (NONE/LINEAR/INVERSE/EXPONENTIAL), equal-power stereo panning, Doppler shift, and
 *    1-pole low-pass occlusion filtering.
 *  - Zero per-block heap allocations during rmj_audio_mix_block().
 */

#define RMJ_AUDIO_MAX_BUSES        16U
#define RMJ_AUDIO_MASTER_BUS       0U
#define RMJ_AUDIO_SPEED_OF_SOUND   343.0f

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
    RMJ_AUDIO_QUALITY_FULL    = 0, /* Pan + Doppler + occlusion + reverb send */
    RMJ_AUDIO_QUALITY_REDUCED = 1, /* Pan + attenuation (no Doppler/reverb) */
    RMJ_AUDIO_QUALITY_VIRTUAL = 2  /* Time advances silently, zero DSP cost */
} rmj_audio_quality_tier;

/* Callback for streaming decoded PCM float32 frames (interleaved) on demand. */
typedef rmj_u32 (*rmj_audio_stream_read_fn)(void* user_data,
                                            rmj_f32* out_interleaved,
                                            rmj_u32 frame_count,
                                            rmj_u32 channels,
                                            bool looping,
                                            bool* out_eof);
typedef void (*rmj_audio_stream_seek_zero_fn)(void* user_data);

/* Optional hardware output sink receiving mixed stereo interleaved float32 blocks. */
typedef void (*rmj_audio_output_fn)(void* user_data,
                                    const rmj_f32* stereo_interleaved,
                                    rmj_u32 frame_count,
                                    rmj_u32 sample_rate);

typedef struct rmj_audio_clip_desc {
    rmj_u32        struct_size;
    rmj_u32        version;
    const rmj_f32* pcm_interleaved; /* Interleaved float32 frames */
    rmj_u32        frame_count;
    rmj_u32        sample_rate;     /* Hz (> 0) */
    rmj_u32        channels;        /* 1 (mono) or 2 (stereo) */
} rmj_audio_clip_desc;

typedef struct rmj_audio_stream_desc {
    rmj_u32                       struct_size;
    rmj_u32                       version;
    rmj_u32                       sample_rate; /* Hz (> 0) */
    rmj_u32                       channels;    /* 1 or 2 */
    rmj_audio_stream_read_fn      read_fn;     /* Required */
    rmj_audio_stream_seek_zero_fn seek_zero_fn;/* Optional (used on loop/restart) */
    void*                         user_data;
} rmj_audio_stream_desc;

typedef struct rmj_audio_bus_desc {
    rmj_u32 parent_bus;    /* [0..RMJ_AUDIO_MAX_BUSES-1], ignored for master (0) */
    rmj_f32 gain;          /* Linear >= 0 */
    rmj_f32 reverb_mix;    /* [0..1] wet stereo reverb amount */
    rmj_f32 reverb_decay;  /* [0..0.95] feedback decay */
    bool    muted;
} rmj_audio_bus_desc;

typedef struct rmj_audio_voice_desc {
    rmj_u32                     struct_size;
    rmj_u32                     version;
    rmj_audio_clip_h            clip;
    rmj_u32                     bus_id;       /* [0..RMJ_AUDIO_MAX_BUSES-1] */
    bool                        spatial_3d;
    bool                        looping;
    rmj_f32                     gain;         /* Linear >= 0 (0 defaults to 1 if use_default_gain? No: explicit >= 0) */
    rmj_f32                     pitch;        /* > 0 (0 defaults to 1.0) */
    rmj_f32                     priority;     /* Higher survives voice budget culling */
    rmj_vec3                    position;
    rmj_vec3                    velocity;
    rmj_audio_attenuation_model atten_model;
    rmj_f32                     min_distance; /* >= 0 */
    rmj_f32                     max_distance; /* > min_distance for LINEAR/clamped */
    rmj_f32                     rolloff;      /* >= 0 (0 defaults to 1.0) */
    rmj_f32                     occlusion;    /* [0..1] low-pass damping */
    rmj_f32                     reverb_send;  /* [0..1] */
    rmj_f32                     doppler_scale;/* [0..4] */
    rmj_audio_quality_tier      quality_tier;
} rmj_audio_voice_desc;

typedef struct rmj_audio_listener {
    rmj_vec3 position;
    rmj_vec3 forward;  /* Non-zero, normalized internally */
    rmj_vec3 up;       /* Non-zero, normalized internally */
    rmj_vec3 velocity;
} rmj_audio_listener;

typedef struct rmj_audio_engine_desc {
    rmj_u32              struct_size;
    rmj_u32              version;
    const rmj_allocator* alloc;
    rmj_u32              sample_rate;       /* 0 defaults to 48000 Hz */
    rmj_u32              max_clips;         /* 0 defaults to 128 */
    rmj_u32              max_voices;        /* 0 defaults to 128 (total tracked voices) */
    rmj_u32              max_active_voices; /* 0 defaults to 32 (simultaneously DSP-mixed) */
    rmj_u32              max_block_frames;  /* 0 defaults to 1024 */
    rmj_audio_output_fn  output_fn;         /* Optional hardware sink */
    void*                output_user_data;
} rmj_audio_engine_desc;

typedef struct rmj_audio_stats {
    rmj_u32   live_clips;
    rmj_u32   live_voices;
    rmj_u32   active_mixed_voices;
    rmj_u32   virtualized_voices;
    rmj_u32   streaming_voices;
    rmj_u64   total_frames_mixed;
    rmj_f32   last_peak_abs;
    rmj_usize memory_bytes;
} rmj_audio_stats;

RMJ_API rmj_result rmj_audio_create(const rmj_audio_engine_desc* desc, rmj_audio_engine** out_eng);
RMJ_API void       rmj_audio_destroy(rmj_audio_engine* eng);

RMJ_API rmj_result rmj_audio_set_listener(rmj_audio_engine* eng, const rmj_audio_listener* listener);
RMJ_API rmj_result rmj_audio_configure_bus(rmj_audio_engine* eng, rmj_u32 bus_id, const rmj_audio_bus_desc* desc);

RMJ_API rmj_result rmj_audio_clip_create(rmj_audio_engine* eng,
                                         const rmj_audio_clip_desc* desc,
                                         rmj_audio_clip_h* out_clip);
RMJ_API rmj_result rmj_audio_stream_create(rmj_audio_engine* eng,
                                           const rmj_audio_stream_desc* desc,
                                           rmj_audio_clip_h* out_clip);
RMJ_API rmj_result rmj_audio_clip_destroy(rmj_audio_engine* eng, rmj_audio_clip_h clip);

RMJ_API rmj_result rmj_audio_voice_play(rmj_audio_engine* eng,
                                        const rmj_audio_voice_desc* desc,
                                        rmj_audio_voice_h* out_voice);
RMJ_API rmj_result rmj_audio_voice_stop(rmj_audio_engine* eng, rmj_audio_voice_h voice);
RMJ_API rmj_result rmj_audio_voice_set_paused(rmj_audio_engine* eng, rmj_audio_voice_h voice, bool paused);
RMJ_API rmj_result rmj_audio_voice_set_spatial(rmj_audio_engine* eng, rmj_audio_voice_h voice,
                                               rmj_vec3 position, rmj_vec3 velocity, rmj_f32 occlusion);
RMJ_API rmj_result rmj_audio_voice_set_gain(rmj_audio_engine* eng, rmj_audio_voice_h voice, rmj_f32 gain);
RMJ_API rmj_result rmj_audio_voice_set_quality(rmj_audio_engine* eng, rmj_audio_voice_h voice,
                                               rmj_audio_quality_tier tier);
RMJ_API bool       rmj_audio_voice_is_playing(const rmj_audio_engine* eng, rmj_audio_voice_h voice);
RMJ_API bool       rmj_audio_voice_is_virtual(const rmj_audio_engine* eng, rmj_audio_voice_h voice);

/* Computes pure spatial gain attenuation for distance testing / telemetry. */
RMJ_API rmj_f32 rmj_audio_compute_attenuation(rmj_audio_attenuation_model model,
                                              rmj_f32 distance,
                                              rmj_f32 min_distance,
                                              rmj_f32 max_distance,
                                              rmj_f32 rolloff);

/*
 * Mixes exactly frame_count stereo interleaved float32 samples into out_stereo_interleaved
 * (if non-NULL, must hold frame_count * 2 floats) and pushes to output_fn if configured.
 * Zero heap allocations per call.
 */
RMJ_API rmj_result rmj_audio_mix_block(rmj_audio_engine* eng,
                                       rmj_u32 frame_count,
                                       rmj_f32* out_stereo_interleaved);

RMJ_API void rmj_audio_get_stats(const rmj_audio_engine* eng, rmj_audio_stats* out_stats);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_AUDIO_H */
