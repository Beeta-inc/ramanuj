#ifndef RAMANUJ_AUDIO_DEVICE_H
#define RAMANUJ_AUDIO_DEVICE_H

#include "audio.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Lock-Free Audio Ring Buffer, Output Thread & PipeWire/ALSA Device Backends (B4).
 *
 * Guarantees:
 *  - Pure C11 public API, zero OS/ALSA/PipeWire/Pulse headers in include/ramanuj/.
 *  - Lock-free SPSC stereo f32 PCM ring buffer (wait-free producer & consumer).
 *  - Dedicated mixer thread + device output thread with zero per-block heap allocs.
 *  - Runtime dynamic loading (zero mandatory -dev packages):
 *      * PipeWire (native when built with RMJ_HAVE_PIPEWIRE, else libpipewire-0.3
 *        presence probe + libpulse-simple.so.0 PipeWire-Pulse daemon fallback).
 *      * ALSA fallback (libasound.so.2, FLOAT_LE with automatic S16_LE fallback).
 *      * Injectable callback backend for deterministic XRUN/disconnect/reconnect tests.
 *  - Automatic XRUN recovery, disconnect detection, exponential backoff, and
 *    reconnection without tearing down the audio engine or losing active voices.
 */

typedef struct rmj_audio_ring_buffer rmj_audio_ring_buffer;
typedef struct rmj_audio_device      rmj_audio_device;

typedef enum rmj_audio_backend_type {
    RMJ_AUDIO_BACKEND_AUTO     = 0, /* Try PipeWire (or PipeWire-Pulse) -> ALSA */
    RMJ_AUDIO_BACKEND_PIPEWIRE = 1,
    RMJ_AUDIO_BACKEND_ALSA     = 2,
    RMJ_AUDIO_BACKEND_CALLBACK = 3  /* Caller-supplied vtable (testing/custom host) */
} rmj_audio_backend_type;

typedef enum rmj_audio_device_state {
    RMJ_AUDIO_DEV_STOPPED      = 0,
    RMJ_AUDIO_DEV_CONNECTED    = 1,
    RMJ_AUDIO_DEV_RECONNECTING = 2,
    RMJ_AUDIO_DEV_FAILED       = 3
} rmj_audio_device_state;

typedef enum rmj_audio_write_status {
    RMJ_AUDIO_WRITE_OK           = 0,
    RMJ_AUDIO_WRITE_XRUN         = 1, /* Transient underrun/overrun; device recoverable */
    RMJ_AUDIO_WRITE_DISCONNECTED = 2, /* Device lost/unplugged; trigger reconnect */
    RMJ_AUDIO_WRITE_FATAL        = 3
} rmj_audio_write_status;

/* Injectable backend vtable for custom hosts and deterministic disconnect/reconnect tests. */
typedef struct rmj_audio_backend_vtable {
    rmj_result (*open_fn)(void* user_data, rmj_u32 sample_rate, rmj_u32 period_frames, void** out_handle);
    rmj_audio_write_status (*write_fn)(void* user_data, void* handle,
                                       const rmj_f32* stereo_interleaved,
                                       rmj_u32 frame_count,
                                       rmj_u32* out_frames_written);
    rmj_result (*recover_fn)(void* user_data, void* handle); /* optional */
    void       (*close_fn)(void* user_data, void* handle);
    void*      user_data;
} rmj_audio_backend_vtable;

/* ---- Lock-Free SPSC Stereo f32 PCM Ring Buffer ---- */

RMJ_API rmj_result rmj_audio_ring_create(const rmj_allocator* alloc,
                                         rmj_u32 min_capacity_frames,
                                         rmj_audio_ring_buffer** out_ring);
RMJ_API void       rmj_audio_ring_destroy(rmj_audio_ring_buffer* ring);
RMJ_API rmj_u32    rmj_audio_ring_capacity(const rmj_audio_ring_buffer* ring);
RMJ_API rmj_u32    rmj_audio_ring_available_read(const rmj_audio_ring_buffer* ring);
RMJ_API rmj_u32    rmj_audio_ring_available_write(const rmj_audio_ring_buffer* ring);
RMJ_API rmj_u32    rmj_audio_ring_write(rmj_audio_ring_buffer* ring,
                                        const rmj_f32* stereo_interleaved,
                                        rmj_u32 frame_count);
RMJ_API rmj_u32    rmj_audio_ring_read(rmj_audio_ring_buffer* ring,
                                       rmj_f32* out_stereo_interleaved,
                                       rmj_u32 frame_count);
/* Must only be called when quiescent or exclusively from the consumer thread (SPSC invariant). */
RMJ_API void       rmj_audio_ring_clear(rmj_audio_ring_buffer* ring);

/* ---- Live Audio Output Device & Output Thread ---- */

typedef struct rmj_audio_device_desc {
    rmj_u32                  struct_size;
    rmj_u32                  version;
    const rmj_allocator*     alloc;
    rmj_audio_engine*        engine;               /* Required non-owning engine (must outlive device) */
    rmj_audio_backend_type   backend;              /* Default AUTO */
    const char*              device_name;          /* Optional ALSA/Pulse device string (NULL = default) */
    rmj_u32                  sample_rate;          /* 0 defaults to 48000 */
    rmj_u32                  period_frames;        /* 0 defaults to 256 */
    rmj_u32                  ring_capacity_frames; /* 0 defaults to 4096 */
    rmj_u32                  reconnect_initial_ms; /* 0 defaults to 50 */
    rmj_u32                  reconnect_max_ms;     /* 0 defaults to 2000 */
    rmj_audio_backend_vtable callback_backend;     /* Required when backend == CALLBACK */
} rmj_audio_device_desc;

typedef struct rmj_audio_device_stats {
    rmj_audio_device_state state;
    rmj_audio_backend_type active_backend;
    char                   backend_name[32];
    rmj_u32                sample_rate;
    rmj_u32                period_frames;
    rmj_u32                ring_capacity_frames;
    rmj_u32                ring_fill_frames;
    rmj_u64                frames_mixed;
    rmj_u64                frames_written;
    rmj_u64                underruns;
    rmj_u64                overruns;
    rmj_u64                xrun_recoveries;
    rmj_u64                disconnect_count;
    rmj_u64                reconnect_count;
    rmj_u64                open_failures;
} rmj_audio_device_stats;

/* Non-destructive probe reporting which runtime backend library is loadable. */
RMJ_API bool rmj_audio_device_probe_backend(rmj_audio_backend_type backend,
                                            char* out_name,
                                            rmj_usize name_cap);

RMJ_API rmj_result rmj_audio_device_create(const rmj_audio_device_desc* desc,
                                           rmj_audio_device** out_dev);
RMJ_API rmj_result rmj_audio_device_start(rmj_audio_device* dev);
RMJ_API rmj_result rmj_audio_device_stop(rmj_audio_device* dev);
RMJ_API void       rmj_audio_device_destroy(rmj_audio_device* dev);
RMJ_API void       rmj_audio_device_get_stats(const rmj_audio_device* dev,
                                              rmj_audio_device_stats* out_stats);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_AUDIO_DEVICE_H */
