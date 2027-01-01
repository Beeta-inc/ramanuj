#include "ramanuj/audio/audio_device.h"
#include "ramanuj/core/platform.h"

#include <errno.h>
#include <math.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* ============================================================================
 * 1. Lock-Free SPSC Stereo f32 PCM Ring Buffer
 * ============================================================================ */

struct rmj_audio_ring_buffer {
    const rmj_allocator* alloc;
    rmj_u32              cap_frames; /* power of two */
    rmj_u32              mask;
    rmj_f32*             samples;    /* cap_frames * 2 floats */
    _Atomic rmj_u64      read_pos;
    _Atomic rmj_u64      write_pos;
};

static rmj_u32 next_pow2_u32(rmj_u32 v) {
    if (v <= 2U) return 2U;
    v--;
    v |= v >> 1U;
    v |= v >> 2U;
    v |= v >> 4U;
    v |= v >> 8U;
    v |= v >> 16U;
    return v + 1U;
}

rmj_result rmj_audio_ring_create(const rmj_allocator* alloc, rmj_u32 min_cap_frames,
                                 rmj_audio_ring_buffer** out_ring) {
    if (!out_ring || min_cap_frames == 0U || min_cap_frames > (1U << 24U)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_ring = NULL;
    rmj_u32 cap = next_pow2_u32(min_cap_frames);
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_audio_ring_buffer* r = (rmj_audio_ring_buffer*)rmj_alloc_aligned(
        a, sizeof(*r), _Alignof(rmj_audio_ring_buffer), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    if (!r) return RMJ_ERR_OUT_OF_MEMORY;
    memset(r, 0, sizeof(*r));
    rmj_usize bytes = (rmj_usize)cap * 2U * sizeof(rmj_f32);
    r->samples = (rmj_f32*)rmj_alloc_aligned(a, bytes, 16U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    if (!r->samples) {
        rmj_free_aligned(a, r, sizeof(*r), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(r->samples, 0, bytes);
    r->alloc = a;
    r->cap_frames = cap;
    r->mask = cap - 1U;
    atomic_init(&r->read_pos, 0ULL);
    atomic_init(&r->write_pos, 0ULL);
    *out_ring = r;
    return RMJ_OK;
}

void rmj_audio_ring_destroy(rmj_audio_ring_buffer* ring) {
    if (!ring) return;
    rmj_free_aligned(ring->alloc, ring->samples, (rmj_usize)ring->cap_frames * 2U * sizeof(rmj_f32),
                     RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    rmj_free_aligned(ring->alloc, ring, sizeof(*ring), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
}

rmj_u32 rmj_audio_ring_capacity(const rmj_audio_ring_buffer* r) {
    return r ? r->cap_frames : 0U;
}

rmj_u32 rmj_audio_ring_available_read(const rmj_audio_ring_buffer* r) {
    if (!r) return 0U;
    rmj_u64 wr = atomic_load_explicit(&r->write_pos, memory_order_acquire);
    rmj_u64 rd = atomic_load_explicit(&r->read_pos, memory_order_relaxed);
    return (wr >= rd) ? (rmj_u32)(wr - rd) : 0U;
}

rmj_u32 rmj_audio_ring_available_write(const rmj_audio_ring_buffer* r) {
    if (!r) return 0U;
    rmj_u64 wr = atomic_load_explicit(&r->write_pos, memory_order_relaxed);
    rmj_u64 rd = atomic_load_explicit(&r->read_pos, memory_order_acquire);
    rmj_u64 used = (wr >= rd) ? (wr - rd) : 0ULL;
    return (used <= (rmj_u64)r->cap_frames) ? (rmj_u32)((rmj_u64)r->cap_frames - used) : 0U;
}

rmj_u32 rmj_audio_ring_write(rmj_audio_ring_buffer* r, const rmj_f32* src, rmj_u32 frames) {
    if (!r || !src || frames == 0U) return 0U;
    rmj_u64 wr = atomic_load_explicit(&r->write_pos, memory_order_relaxed);
    rmj_u64 rd = atomic_load_explicit(&r->read_pos, memory_order_acquire);
    rmj_u64 used = (wr >= rd) ? (wr - rd) : 0ULL;
    rmj_u32 free_f = (used < (rmj_u64)r->cap_frames) ? (rmj_u32)((rmj_u64)r->cap_frames - used) : 0U;
    rmj_u32 n = (frames < free_f) ? frames : free_f;
    if (n == 0U) return 0U;

    rmj_u32 idx = (rmj_u32)(wr & (rmj_u64)r->mask);
    rmj_u32 first = r->cap_frames - idx;
    if (first > n) first = n;
    memcpy(r->samples + (rmj_usize)idx * 2U, src, (rmj_usize)first * 2U * sizeof(rmj_f32));
    if (n > first) {
        memcpy(r->samples, src + (rmj_usize)first * 2U, (rmj_usize)(n - first) * 2U * sizeof(rmj_f32));
    }
    atomic_store_explicit(&r->write_pos, wr + (rmj_u64)n, memory_order_release);
    return n;
}

rmj_u32 rmj_audio_ring_read(rmj_audio_ring_buffer* r, rmj_f32* dst, rmj_u32 frames) {
    if (!r || !dst || frames == 0U) return 0U;
    rmj_u64 rd = atomic_load_explicit(&r->read_pos, memory_order_relaxed);
    rmj_u64 wr = atomic_load_explicit(&r->write_pos, memory_order_acquire);
    rmj_u64 avail = (wr >= rd) ? (wr - rd) : 0ULL;
    rmj_u32 n = (frames < avail) ? frames : (rmj_u32)avail;
    if (n == 0U) return 0U;

    rmj_u32 idx = (rmj_u32)(rd & (rmj_u64)r->mask);
    rmj_u32 first = r->cap_frames - idx;
    if (first > n) first = n;
    memcpy(dst, r->samples + (rmj_usize)idx * 2U, (rmj_usize)first * 2U * sizeof(rmj_f32));
    if (n > first) {
        memcpy(dst + (rmj_usize)first * 2U, r->samples, (rmj_usize)(n - first) * 2U * sizeof(rmj_f32));
    }
    atomic_store_explicit(&r->read_pos, rd + (rmj_u64)n, memory_order_release);
    return n;
}

void rmj_audio_ring_clear(rmj_audio_ring_buffer* r) {
    if (!r) return;
    rmj_u64 wr = atomic_load_explicit(&r->write_pos, memory_order_acquire);
    atomic_store_explicit(&r->read_pos, wr, memory_order_release);
}

/* ============================================================================
 * 2. Dynamic Runtime Backends: PipeWire/Pulse (libpulse-simple.so.0) & ALSA (libasound.so.2)
 * ============================================================================ */

static void copy_name(char* dst, rmj_usize cap, const char* src) {
    if (!dst || cap == 0U) return;
    if (!src) { dst[0] = '\0'; return; }
    rmj_usize n = strlen(src);
    if (n >= cap) n = cap - 1U;
    memcpy(dst, src, n);
    dst[n] = '\0';
}

/* --- PipeWire-Pulse compatibility (libpulse-simple.so.0) --- */
#define RMJ_PA_STREAM_PLAYBACK  1
#define RMJ_PA_SAMPLE_FLOAT32LE 5

typedef struct rmj_pa_sample_spec {
    int      format;
    rmj_u32  rate;
    rmj_u8   channels;
} rmj_pa_sample_spec;

typedef struct rmj_pa_buffer_attr {
    rmj_u32 maxlength;
    rmj_u32 tlength;
    rmj_u32 prebuf;
    rmj_u32 minreq;
    rmj_u32 fragsize;
} rmj_pa_buffer_attr;

typedef struct pa_api {
    rmj_dynlib lib;
    void* (*simple_new)(const char* server, const char* name, int dir, const char* dev,
                        const char* stream_name, const rmj_pa_sample_spec* ss,
                        const void* map, const rmj_pa_buffer_attr* attr, int* error);
    int   (*simple_write)(void* s, const void* data, size_t bytes, int* error);
    void  (*simple_free)(void* s);
    bool  has_pipewire_so;
} pa_api;

static _Atomic int g_pa_state = 0;
static pa_api g_pa;

static bool load_pa_api(void) {
    int st = atomic_load_explicit(&g_pa_state, memory_order_acquire);
    if (st == 2) return true;
    if (st == -1) return false;
    int exp = 0;
    while (!atomic_compare_exchange_weak_explicit(&g_pa_state, &exp, 1,
                                                  memory_order_acq_rel, memory_order_acquire)) {
        if (exp == 2) return true;
        if (exp == -1) return false;
        rmj_platform_sleep_ms(0U);
        exp = 0;
    }
    rmj_dynlib pw_probe = { NULL };
    bool have_pw = rmj_result_is_ok(rmj_dynlib_open("libpipewire-0.3.so.0", &pw_probe));
    if (pw_probe.handle) rmj_dynlib_close(&pw_probe);

    rmj_dynlib lib = { NULL };
    if (!rmj_result_is_ok(rmj_dynlib_open("libpulse-simple.so.0", &lib))) {
        (void)rmj_dynlib_open("libpulse-simple.so", &lib);
    }
    if (!lib.handle) {
        atomic_store_explicit(&g_pa_state, -1, memory_order_release);
        return false;
    }
    void* s_new   = rmj_dynlib_symbol(lib, "pa_simple_new");
    void* s_write = rmj_dynlib_symbol(lib, "pa_simple_write");
    void* s_free  = rmj_dynlib_symbol(lib, "pa_simple_free");
    if (!s_new || !s_write || !s_free) {
        rmj_dynlib_close(&lib);
        atomic_store_explicit(&g_pa_state, -1, memory_order_release);
        return false;
    }
    g_pa.lib = lib;
    g_pa.has_pipewire_so = have_pw;
    memcpy(&g_pa.simple_new, &s_new, sizeof(s_new));
    memcpy(&g_pa.simple_write, &s_write, sizeof(s_write));
    memcpy(&g_pa.simple_free, &s_free, sizeof(s_free));
    atomic_store_explicit(&g_pa_state, 2, memory_order_release);
    return true;
}

typedef struct pa_handle {
    void* s;
} pa_handle;

/* --- ALSA (libasound.so.2, exact enum values verified against /usr/include/alsa/pcm.h) --- */
#define RMJ_SND_PCM_STREAM_PLAYBACK       0
#define RMJ_SND_PCM_FORMAT_S16_LE         2
#define RMJ_SND_PCM_FORMAT_FLOAT_LE       14
#define RMJ_SND_PCM_ACCESS_RW_INTERLEAVED 3

typedef struct alsa_api {
    rmj_dynlib lib;
    int  (*open)(void** pcm, const char* name, int stream, int mode);
    int  (*close)(void* pcm);
    int  (*set_params)(void* pcm, int format, int access, unsigned int channels,
                       unsigned int rate, int soft_resample, unsigned int latency_us);
    long (*writei)(void* pcm, const void* buffer, unsigned long size);
    int  (*recover)(void* pcm, int err, int silent);
    int  (*drop)(void* pcm);
} alsa_api;

static _Atomic int g_alsa_state = 0;
static alsa_api g_alsa;

static bool load_alsa_api(void) {
    int st = atomic_load_explicit(&g_alsa_state, memory_order_acquire);
    if (st == 2) return true;
    if (st == -1) return false;
    int exp = 0;
    while (!atomic_compare_exchange_weak_explicit(&g_alsa_state, &exp, 1,
                                                  memory_order_acq_rel, memory_order_acquire)) {
        if (exp == 2) return true;
        if (exp == -1) return false;
        rmj_platform_sleep_ms(0U);
        exp = 0;
    }
    rmj_dynlib lib = { NULL };
    if (!rmj_result_is_ok(rmj_dynlib_open("libasound.so.2", &lib))) {
        (void)rmj_dynlib_open("libasound.so", &lib);
    }
    if (!lib.handle) {
        atomic_store_explicit(&g_alsa_state, -1, memory_order_release);
        return false;
    }
    void* s_open    = rmj_dynlib_symbol(lib, "snd_pcm_open");
    void* s_close   = rmj_dynlib_symbol(lib, "snd_pcm_close");
    void* s_params  = rmj_dynlib_symbol(lib, "snd_pcm_set_params");
    void* s_writei  = rmj_dynlib_symbol(lib, "snd_pcm_writei");
    void* s_recover = rmj_dynlib_symbol(lib, "snd_pcm_recover");
    void* s_drop    = rmj_dynlib_symbol(lib, "snd_pcm_drop");
    if (!s_open || !s_close || !s_params || !s_writei || !s_recover || !s_drop) {
        rmj_dynlib_close(&lib);
        atomic_store_explicit(&g_alsa_state, -1, memory_order_release);
        return false;
    }
    g_alsa.lib = lib;
    memcpy(&g_alsa.open, &s_open, sizeof(s_open));
    memcpy(&g_alsa.close, &s_close, sizeof(s_close));
    memcpy(&g_alsa.set_params, &s_params, sizeof(s_params));
    memcpy(&g_alsa.writei, &s_writei, sizeof(s_writei));
    memcpy(&g_alsa.recover, &s_recover, sizeof(s_recover));
    memcpy(&g_alsa.drop, &s_drop, sizeof(s_drop));
    atomic_store_explicit(&g_alsa_state, 2, memory_order_release);
    return true;
}

bool rmj_audio_device_probe_backend(rmj_audio_backend_type backend, char* out_name, rmj_usize name_cap) {
    if (out_name && name_cap > 0U) out_name[0] = '\0';
    if (backend == RMJ_AUDIO_BACKEND_CALLBACK) {
        copy_name(out_name, name_cap, "callback");
        return true;
    }
    if (backend == RMJ_AUDIO_BACKEND_PIPEWIRE || backend == RMJ_AUDIO_BACKEND_AUTO) {
        if (load_pa_api()) {
            copy_name(out_name, name_cap, g_pa.has_pipewire_so ? "pipewire-pulse" : "pulseaudio");
            return true;
        }
        if (backend == RMJ_AUDIO_BACKEND_PIPEWIRE) return false;
    }
    if (backend == RMJ_AUDIO_BACKEND_ALSA || backend == RMJ_AUDIO_BACKEND_AUTO) {
        if (load_alsa_api()) {
            copy_name(out_name, name_cap, "alsa");
            return true;
        }
    }
    return false;
}

/* ============================================================================
 * 3. Audio Output Device (Mixer Thread + Output Thread + Disconnect/Reconnect)
 * ============================================================================ */

enum {
    RMJ_BNAME_NONE = 0U,
    RMJ_BNAME_CALLBACK,
    RMJ_BNAME_PIPEWIRE_PULSE,
    RMJ_BNAME_PULSEAUDIO,
    RMJ_BNAME_ALSA_F32,
    RMJ_BNAME_ALSA_S16
};

static const char* const k_backend_names[] = {
    "",
    "callback",
    "pipewire-pulse",
    "pulseaudio",
    "alsa-f32",
    "alsa-s16"
};

struct rmj_audio_device {
    const rmj_allocator*     alloc;
    rmj_audio_engine*        engine;
    rmj_audio_backend_type   requested_backend;
    _Atomic rmj_u32          active_backend;
    _Atomic rmj_u32          backend_name_id;
    char                     device_name[128];
    bool                     has_device_name;
    rmj_u32                  sample_rate;
    rmj_u32                  period_frames;
    rmj_u32                  reconnect_initial_ms;
    rmj_u32                  reconnect_max_ms;
    rmj_audio_backend_vtable cb;

    rmj_audio_ring_buffer*   ring;
    rmj_f32*                 mix_scratch;
    rmj_f32*                 out_scratch;
    rmj_i16*                 s16_scratch; /* ALSA S16_LE fallback conversion */

    void*                    backend_handle;
    bool                     alsa_use_s16;

    rmj_thread               mixer_thread;
    rmj_thread               output_thread;
    rmj_mutex                wake_lock;
    rmj_cond                 wake_cond;
    _Atomic bool             stop_flag;
    bool                     running;

    /* Stats protected by atomics for lock-free TSan-clean inspection */
    _Atomic rmj_u32          state;
    _Atomic rmj_u64          frames_mixed;
    _Atomic rmj_u64          frames_written;
    _Atomic rmj_u64          underruns;
    _Atomic rmj_u64          overruns;
    _Atomic rmj_u64          xrun_recoveries;
    _Atomic rmj_u64          disconnect_count;
    _Atomic rmj_u64          reconnect_count;
    _Atomic rmj_u64          open_failures;
};

static bool dev_open_backend(rmj_audio_device* dev, rmj_result* out_err) {
    if (out_err) *out_err = RMJ_ERR_CAPABILITY_MISSING;
    dev->backend_handle = NULL;
    dev->alsa_use_s16 = false;

    if (dev->requested_backend == RMJ_AUDIO_BACKEND_CALLBACK) {
        if (!dev->cb.open_fn) {
            if (out_err) *out_err = RMJ_ERR_INVALID_ARG;
            atomic_fetch_add_explicit(&dev->open_failures, 1ULL, memory_order_relaxed);
            return false;
        }
        void* h = NULL;
        rmj_result r = dev->cb.open_fn(dev->cb.user_data, dev->sample_rate, dev->period_frames, &h);
        if (!rmj_result_is_ok(r) || !h) {
            if (out_err) *out_err = rmj_result_is_ok(r) ? RMJ_ERR_INVALID_STATE : r;
            atomic_fetch_add_explicit(&dev->open_failures, 1ULL, memory_order_relaxed);
            return false;
        }
        dev->backend_handle = h;
        atomic_store_explicit(&dev->backend_name_id, RMJ_BNAME_CALLBACK, memory_order_release);
        atomic_store_explicit(&dev->active_backend, (rmj_u32)RMJ_AUDIO_BACKEND_CALLBACK, memory_order_release);
        if (out_err) *out_err = RMJ_OK;
        return true;
    }

    if ((dev->requested_backend == RMJ_AUDIO_BACKEND_AUTO ||
         dev->requested_backend == RMJ_AUDIO_BACKEND_PIPEWIRE) && load_pa_api()) {
        rmj_pa_sample_spec ss = {
            .format = RMJ_PA_SAMPLE_FLOAT32LE,
            .rate = dev->sample_rate,
            .channels = 2U
        };
        rmj_u32 bytes_per_frame = 2U * (rmj_u32)sizeof(rmj_f32);
        rmj_pa_buffer_attr attr = {
            .maxlength = (rmj_u32)-1,
            .tlength = dev->period_frames * 4U * bytes_per_frame,
            .prebuf = (rmj_u32)-1,
            .minreq = dev->period_frames * bytes_per_frame,
            .fragsize = (rmj_u32)-1
        };
        int err = 0;
        const char* dev_arg = dev->has_device_name ? dev->device_name : NULL;
        void* s = g_pa.simple_new(NULL, "ramanuj", RMJ_PA_STREAM_PLAYBACK, dev_arg,
                                  "game_audio", &ss, NULL, &attr, &err);
        if (s) {
            dev->backend_handle = s;
            atomic_store_explicit(&dev->backend_name_id,
                                  g_pa.has_pipewire_so ? RMJ_BNAME_PIPEWIRE_PULSE : RMJ_BNAME_PULSEAUDIO,
                                  memory_order_release);
            atomic_store_explicit(&dev->active_backend, (rmj_u32)RMJ_AUDIO_BACKEND_PIPEWIRE, memory_order_release);
            if (out_err) *out_err = RMJ_OK;
            return true;
        }
        if (dev->requested_backend == RMJ_AUDIO_BACKEND_PIPEWIRE) {
            atomic_fetch_add_explicit(&dev->open_failures, 1ULL, memory_order_relaxed);
            return false;
        }
    }

    if ((dev->requested_backend == RMJ_AUDIO_BACKEND_AUTO ||
         dev->requested_backend == RMJ_AUDIO_BACKEND_ALSA) && load_alsa_api()) {
        void* pcm = NULL;
        const char* name = dev->has_device_name ? dev->device_name : "default";
        if (g_alsa.open(&pcm, name, RMJ_SND_PCM_STREAM_PLAYBACK, 0) == 0 && pcm) {
            rmj_u32 lat_us = (rmj_u32)(((rmj_u64)dev->period_frames * 4ULL * 1000000ULL) / (rmj_u64)dev->sample_rate);
            if (g_alsa.set_params(pcm, RMJ_SND_PCM_FORMAT_FLOAT_LE, RMJ_SND_PCM_ACCESS_RW_INTERLEAVED,
                                  2U, dev->sample_rate, 1, lat_us) == 0) {
                dev->alsa_use_s16 = false;
                dev->backend_handle = pcm;
                atomic_store_explicit(&dev->backend_name_id, RMJ_BNAME_ALSA_F32, memory_order_release);
                atomic_store_explicit(&dev->active_backend, (rmj_u32)RMJ_AUDIO_BACKEND_ALSA, memory_order_release);
                if (out_err) *out_err = RMJ_OK;
                return true;
            }
            if (g_alsa.set_params(pcm, RMJ_SND_PCM_FORMAT_S16_LE, RMJ_SND_PCM_ACCESS_RW_INTERLEAVED,
                                  2U, dev->sample_rate, 1, lat_us) == 0) {
                dev->alsa_use_s16 = true;
                dev->backend_handle = pcm;
                atomic_store_explicit(&dev->backend_name_id, RMJ_BNAME_ALSA_S16, memory_order_release);
                atomic_store_explicit(&dev->active_backend, (rmj_u32)RMJ_AUDIO_BACKEND_ALSA, memory_order_release);
                if (out_err) *out_err = RMJ_OK;
                return true;
            }
            (void)g_alsa.close(pcm);
        }
    }
    atomic_fetch_add_explicit(&dev->open_failures, 1ULL, memory_order_relaxed);
    return false;
}

static void dev_close_backend(rmj_audio_device* dev) {
    if (!dev->backend_handle) return;
    rmj_audio_backend_type ab = (rmj_audio_backend_type)atomic_load_explicit(&dev->active_backend, memory_order_acquire);
    if (ab == RMJ_AUDIO_BACKEND_CALLBACK) {
        if (dev->cb.close_fn) dev->cb.close_fn(dev->cb.user_data, dev->backend_handle);
    } else if (ab == RMJ_AUDIO_BACKEND_PIPEWIRE) {
        g_pa.simple_free(dev->backend_handle);
    } else if (ab == RMJ_AUDIO_BACKEND_ALSA) {
        (void)g_alsa.drop(dev->backend_handle);
        (void)g_alsa.close(dev->backend_handle);
    }
    dev->backend_handle = NULL;
}

static rmj_audio_write_status dev_write_backend(rmj_audio_device* dev, const rmj_f32* pcm,
                                                rmj_u32 frames, rmj_u32* out_written) {
    *out_written = 0U;
    if (!dev->backend_handle) return RMJ_AUDIO_WRITE_DISCONNECTED;
    rmj_audio_backend_type ab = (rmj_audio_backend_type)atomic_load_explicit(&dev->active_backend, memory_order_acquire);

    if (ab == RMJ_AUDIO_BACKEND_CALLBACK) {
        rmj_audio_write_status st = dev->cb.write_fn(dev->cb.user_data, dev->backend_handle,
                                                     pcm, frames, out_written);
        if (st == RMJ_AUDIO_WRITE_XRUN && dev->cb.recover_fn) {
            if (rmj_result_is_ok(dev->cb.recover_fn(dev->cb.user_data, dev->backend_handle))) {
                atomic_fetch_add_explicit(&dev->xrun_recoveries, 1ULL, memory_order_relaxed);
                return RMJ_AUDIO_WRITE_XRUN;
            }
            return RMJ_AUDIO_WRITE_DISCONNECTED;
        }
        return st;
    }
    if (ab == RMJ_AUDIO_BACKEND_PIPEWIRE) {
        int err = 0;
        size_t bytes = (size_t)frames * 2U * sizeof(rmj_f32);
        if (g_pa.simple_write(dev->backend_handle, pcm, bytes, &err) < 0) {
            return RMJ_AUDIO_WRITE_DISCONNECTED;
        }
        *out_written = frames;
        return RMJ_AUDIO_WRITE_OK;
    }
    if (ab == RMJ_AUDIO_BACKEND_ALSA) {
        const rmj_u8* base = (const rmj_u8*)pcm;
        rmj_usize frame_stride = 2U * sizeof(rmj_f32);
        if (dev->alsa_use_s16) {
            for (rmj_u32 i = 0U; i < frames * 2U; ++i) {
                rmj_f32 v = pcm[i];
                if (!isfinite(v)) v = 0.0f;
                if (v > 1.0f) v = 1.0f;
                if (v < -1.0f) v = -1.0f;
                dev->s16_scratch[i] = (rmj_i16)lroundf(v * 32767.0f);
            }
            base = (const rmj_u8*)dev->s16_scratch;
            frame_stride = 2U * sizeof(rmj_i16);
        }
        rmj_u32 total_written = 0U;
        while (total_written < frames) {
            if (atomic_load_explicit(&dev->stop_flag, memory_order_acquire)) break;
            unsigned long rem = (unsigned long)(frames - total_written);
            const void* ptr = base + (rmj_usize)total_written * frame_stride;
            long written = g_alsa.writei(dev->backend_handle, ptr, rem);
            if (written > 0) {
                total_written += (rmj_u32)written;
                continue;
            }
            if (written == 0) continue;
            *out_written = total_written;
            if (written == -EPIPE || written == -EINTR || written == -ESTRPIPE) {
                if (g_alsa.recover(dev->backend_handle, (int)written, 1) == 0) {
                    atomic_fetch_add_explicit(&dev->xrun_recoveries, 1ULL, memory_order_relaxed);
                    return RMJ_AUDIO_WRITE_XRUN;
                }
                return RMJ_AUDIO_WRITE_DISCONNECTED;
            }
            if (written == -ENODEV || written == -EIO || written == -EBADFD) {
                return RMJ_AUDIO_WRITE_DISCONNECTED;
            }
            return RMJ_AUDIO_WRITE_FATAL;
        }
        *out_written = total_written;
        return RMJ_AUDIO_WRITE_OK;
    }
    return RMJ_AUDIO_WRITE_FATAL;
}

static void dev_sleep_interruptible(rmj_audio_device* dev, rmj_u32 ms) {
    if (ms == 0U) return;
    rmj_mutex_lock(&dev->wake_lock);
    if (!atomic_load_explicit(&dev->stop_flag, memory_order_acquire) &&
        atomic_load_explicit(&dev->state, memory_order_acquire) != RMJ_AUDIO_DEV_FAILED) {
        (void)rmj_cond_wait_timeout_ns(&dev->wake_cond, &dev->wake_lock, (rmj_u64)ms * 1000000ULL);
    }
    rmj_mutex_unlock(&dev->wake_lock);
}

static void mixer_thread_entry(void* ud) {
    rmj_audio_device* dev = (rmj_audio_device*)ud;
    rmj_u32 period = dev->period_frames;
    rmj_u32 period_ms = (period * 1000U) / dev->sample_rate;
    if (period_ms == 0U) period_ms = 1U;
    rmj_u32 half_ms = (period_ms > 2U) ? (period_ms / 2U) : 1U;

    while (!atomic_load_explicit(&dev->stop_flag, memory_order_acquire) &&
           atomic_load_explicit(&dev->state, memory_order_acquire) != RMJ_AUDIO_DEV_FAILED) {
        if (rmj_audio_ring_available_write(dev->ring) < period) {
            atomic_fetch_add_explicit(&dev->overruns, 1ULL, memory_order_relaxed);
            dev_sleep_interruptible(dev, half_ms);
            continue;
        }
        if (!rmj_result_is_ok(rmj_audio_mix_block(dev->engine, period, dev->mix_scratch))) {
            dev_sleep_interruptible(dev, half_ms);
            continue;
        }
        rmj_u32 wr = rmj_audio_ring_write(dev->ring, dev->mix_scratch, period);
        atomic_fetch_add_explicit(&dev->frames_mixed, (rmj_u64)wr, memory_order_relaxed);
    }
}

static void output_thread_entry(void* ud) {
    rmj_audio_device* dev = (rmj_audio_device*)ud;
    rmj_u32 period = dev->period_frames;
    rmj_u32 backoff_ms = dev->reconnect_initial_ms;
    bool was_connected = (atomic_load_explicit(&dev->state, memory_order_acquire) == RMJ_AUDIO_DEV_CONNECTED);

    while (!atomic_load_explicit(&dev->stop_flag, memory_order_acquire)) {
        if (!dev->backend_handle) {
            atomic_store_explicit(&dev->state, RMJ_AUDIO_DEV_RECONNECTING, memory_order_release);
            if (dev_open_backend(dev, NULL)) {
                atomic_store_explicit(&dev->state, RMJ_AUDIO_DEV_CONNECTED, memory_order_release);
                if (was_connected) {
                    atomic_fetch_add_explicit(&dev->reconnect_count, 1ULL, memory_order_relaxed);
                }
                was_connected = true;
            } else {
                dev_sleep_interruptible(dev, backoff_ms);
                backoff_ms = (backoff_ms < dev->reconnect_max_ms / 2U)
                    ? (backoff_ms * 2U) : dev->reconnect_max_ms;
                continue;
            }
        }

        rmj_u32 got = rmj_audio_ring_read(dev->ring, dev->out_scratch, period);
        if (got < period) {
            memset(dev->out_scratch + (rmj_usize)got * 2U, 0,
                   (rmj_usize)(period - got) * 2U * sizeof(rmj_f32));
            atomic_fetch_add_explicit(&dev->underruns, 1ULL, memory_order_relaxed);
        }

        rmj_u32 written = 0U;
        rmj_audio_write_status ws = dev_write_backend(dev, dev->out_scratch, period, &written);
        if (ws == RMJ_AUDIO_WRITE_OK) {
            backoff_ms = dev->reconnect_initial_ms;
            atomic_fetch_add_explicit(&dev->frames_written, (rmj_u64)written, memory_order_relaxed);
        } else if (ws == RMJ_AUDIO_WRITE_XRUN) {
            /* Recovered inline; continue next period */
            atomic_fetch_add_explicit(&dev->frames_written, (rmj_u64)written, memory_order_relaxed);
        } else if (ws == RMJ_AUDIO_WRITE_DISCONNECTED) {
            dev_close_backend(dev);
            atomic_fetch_add_explicit(&dev->disconnect_count, 1ULL, memory_order_relaxed);
            atomic_store_explicit(&dev->state, RMJ_AUDIO_DEV_RECONNECTING, memory_order_release);
            dev_sleep_interruptible(dev, backoff_ms);
            backoff_ms = (backoff_ms < dev->reconnect_max_ms / 2U)
                ? (backoff_ms * 2U) : dev->reconnect_max_ms;
        } else {
            dev_close_backend(dev);
            atomic_store_explicit(&dev->state, RMJ_AUDIO_DEV_FAILED, memory_order_release);
            rmj_mutex_lock(&dev->wake_lock);
            rmj_cond_broadcast(&dev->wake_cond);
            rmj_mutex_unlock(&dev->wake_lock);
            break;
        }
    }
    dev_close_backend(dev);
}

rmj_result rmj_audio_device_create(const rmj_audio_device_desc* desc, rmj_audio_device** out_dev) {
    if (!desc || !out_dev || desc->struct_size < sizeof(rmj_audio_device_desc) || !desc->engine) {
        return RMJ_ERR_INVALID_ARG;
    }
    if ((rmj_u32)desc->backend > RMJ_AUDIO_BACKEND_CALLBACK) return RMJ_ERR_INVALID_ARG;
    if (desc->backend == RMJ_AUDIO_BACKEND_CALLBACK && (!desc->callback_backend.open_fn || !desc->callback_backend.write_fn)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_dev = NULL;

    rmj_u32 sr = desc->sample_rate ? desc->sample_rate : 48000U;
    rmj_u32 period = desc->period_frames ? desc->period_frames : 256U;
    rmj_u32 ring_cap = desc->ring_capacity_frames ? desc->ring_capacity_frames : 4096U;
    if (sr < 8000U || sr > 192000U || period < 32U || period > 8192U) return RMJ_ERR_INVALID_ARG;
    if (ring_cap < period * 2U) ring_cap = period * 2U;

    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_audio_device* dev = (rmj_audio_device*)rmj_alloc_aligned(
        a, sizeof(*dev), _Alignof(rmj_audio_device), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    if (!dev) return RMJ_ERR_OUT_OF_MEMORY;
    memset(dev, 0, sizeof(*dev));
    dev->alloc = a;
    dev->engine = desc->engine;
    dev->requested_backend = desc->backend;
    atomic_init(&dev->active_backend, (rmj_u32)RMJ_AUDIO_BACKEND_AUTO);
    atomic_init(&dev->backend_name_id, RMJ_BNAME_NONE);
    dev->sample_rate = sr;
    dev->period_frames = period;
    dev->reconnect_initial_ms = desc->reconnect_initial_ms ? desc->reconnect_initial_ms : 50U;
    dev->reconnect_max_ms = desc->reconnect_max_ms ? desc->reconnect_max_ms : 2000U;
    if (dev->reconnect_max_ms < dev->reconnect_initial_ms) dev->reconnect_max_ms = dev->reconnect_initial_ms;
    dev->cb = desc->callback_backend;
    if (desc->device_name && desc->device_name[0]) {
        copy_name(dev->device_name, sizeof(dev->device_name), desc->device_name);
        dev->has_device_name = true;
    }
    atomic_init(&dev->stop_flag, false);
    atomic_init(&dev->state, RMJ_AUDIO_DEV_STOPPED);

    rmj_result r = rmj_mutex_init(&dev->wake_lock);
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(a, dev, sizeof(*dev), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        return r;
    }
    r = rmj_cond_init(&dev->wake_cond);
    if (!rmj_result_is_ok(r)) {
        rmj_mutex_destroy(&dev->wake_lock);
        rmj_free_aligned(a, dev, sizeof(*dev), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        return r;
    }

    r = rmj_audio_ring_create(a, ring_cap, &dev->ring);
    rmj_usize fbytes = (rmj_usize)period * 2U * sizeof(rmj_f32);
    rmj_usize s16bytes = (rmj_usize)period * 2U * sizeof(rmj_i16);
    if (rmj_result_is_ok(r)) {
        dev->mix_scratch = (rmj_f32*)rmj_alloc_aligned(a, fbytes, 16U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        dev->out_scratch = (rmj_f32*)rmj_alloc_aligned(a, fbytes, 16U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        dev->s16_scratch = (rmj_i16*)rmj_alloc_aligned(a, s16bytes, 16U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        if (!dev->mix_scratch || !dev->out_scratch || !dev->s16_scratch) r = RMJ_ERR_OUT_OF_MEMORY;
    }
    if (!rmj_result_is_ok(r)) {
        rmj_audio_device_destroy(dev);
        return r;
    }
    memset(dev->mix_scratch, 0, fbytes);
    memset(dev->out_scratch, 0, fbytes);
    memset(dev->s16_scratch, 0, s16bytes);
    *out_dev = dev;
    return RMJ_OK;
}

rmj_result rmj_audio_device_start(rmj_audio_device* dev) {
    if (!dev) return RMJ_ERR_INVALID_ARG;
    if (dev->running) return RMJ_ERR_INVALID_STATE;
    atomic_store_explicit(&dev->stop_flag, false, memory_order_release);
    rmj_audio_ring_clear(dev->ring);

    rmj_result open_res = RMJ_OK;
    if (!dev_open_backend(dev, &open_res)) {
        atomic_store_explicit(&dev->state, RMJ_AUDIO_DEV_FAILED, memory_order_release);
        return rmj_result_is_ok(open_res) ? RMJ_ERR_CAPABILITY_MISSING : open_res;
    }
    atomic_store_explicit(&dev->state, RMJ_AUDIO_DEV_CONNECTED, memory_order_release);

    rmj_result r = rmj_thread_create(&dev->mixer_thread, mixer_thread_entry, dev);
    if (!rmj_result_is_ok(r)) {
        dev_close_backend(dev);
        atomic_store_explicit(&dev->state, RMJ_AUDIO_DEV_STOPPED, memory_order_release);
        return r;
    }
    r = rmj_thread_create(&dev->output_thread, output_thread_entry, dev);
    if (!rmj_result_is_ok(r)) {
        atomic_store_explicit(&dev->stop_flag, true, memory_order_release);
        rmj_mutex_lock(&dev->wake_lock);
        rmj_cond_broadcast(&dev->wake_cond);
        rmj_mutex_unlock(&dev->wake_lock);
        (void)rmj_thread_join(&dev->mixer_thread);
        dev_close_backend(dev);
        atomic_store_explicit(&dev->state, RMJ_AUDIO_DEV_STOPPED, memory_order_release);
        return r;
    }
    dev->running = true;
    return RMJ_OK;
}

rmj_result rmj_audio_device_stop(rmj_audio_device* dev) {
    if (!dev) return RMJ_ERR_INVALID_ARG;
    if (!dev->running) return RMJ_OK;
    atomic_store_explicit(&dev->stop_flag, true, memory_order_release);
    rmj_mutex_lock(&dev->wake_lock);
    rmj_cond_broadcast(&dev->wake_cond);
    rmj_mutex_unlock(&dev->wake_lock);
    (void)rmj_thread_join(&dev->mixer_thread);
    (void)rmj_thread_join(&dev->output_thread);
    dev_close_backend(dev);
    dev->running = false;
    atomic_store_explicit(&dev->state, RMJ_AUDIO_DEV_STOPPED, memory_order_release);
    return RMJ_OK;
}

void rmj_audio_device_destroy(rmj_audio_device* dev) {
    if (!dev) return;
    (void)rmj_audio_device_stop(dev);
    const rmj_allocator* a = dev->alloc;
    rmj_usize fbytes = (rmj_usize)dev->period_frames * 2U * sizeof(rmj_f32);
    rmj_usize s16bytes = (rmj_usize)dev->period_frames * 2U * sizeof(rmj_i16);
    if (dev->s16_scratch) rmj_free_aligned(a, dev->s16_scratch, s16bytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    if (dev->out_scratch) rmj_free_aligned(a, dev->out_scratch, fbytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    if (dev->mix_scratch) rmj_free_aligned(a, dev->mix_scratch, fbytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    if (dev->ring) rmj_audio_ring_destroy(dev->ring);
    rmj_cond_destroy(&dev->wake_cond);
    rmj_mutex_destroy(&dev->wake_lock);
    rmj_free_aligned(a, dev, sizeof(*dev), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
}

void rmj_audio_device_get_stats(const rmj_audio_device* dev, rmj_audio_device_stats* out_stats) {
    if (!dev || !out_stats) return;
    memset(out_stats, 0, sizeof(*out_stats));
    out_stats->state = (rmj_audio_device_state)atomic_load_explicit(&dev->state, memory_order_acquire);
    out_stats->active_backend = (rmj_audio_backend_type)atomic_load_explicit(&dev->active_backend, memory_order_acquire);
    rmj_u32 name_id = atomic_load_explicit(&dev->backend_name_id, memory_order_acquire);
    if (name_id < RMJ_ARRAY_COUNT(k_backend_names)) {
        copy_name(out_stats->backend_name, sizeof(out_stats->backend_name), k_backend_names[name_id]);
    }
    out_stats->sample_rate = dev->sample_rate;
    out_stats->period_frames = dev->period_frames;
    out_stats->ring_capacity_frames = rmj_audio_ring_capacity(dev->ring);
    out_stats->ring_fill_frames = rmj_audio_ring_available_read(dev->ring);
    out_stats->frames_mixed = atomic_load_explicit(&dev->frames_mixed, memory_order_relaxed);
    out_stats->frames_written = atomic_load_explicit(&dev->frames_written, memory_order_relaxed);
    out_stats->underruns = atomic_load_explicit(&dev->underruns, memory_order_relaxed);
    out_stats->overruns = atomic_load_explicit(&dev->overruns, memory_order_relaxed);
    out_stats->xrun_recoveries = atomic_load_explicit(&dev->xrun_recoveries, memory_order_relaxed);
    out_stats->disconnect_count = atomic_load_explicit(&dev->disconnect_count, memory_order_relaxed);
    out_stats->reconnect_count = atomic_load_explicit(&dev->reconnect_count, memory_order_relaxed);
    out_stats->open_failures = atomic_load_explicit(&dev->open_failures, memory_order_relaxed);
}
