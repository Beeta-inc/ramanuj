/* TEST SUITE ONLY — verifies B4 Audio: FLAC/OGG codecs, streaming, resampling, HRTF, ring buffer, device thread/reconnect, physics occlusion, and voice stress. */
#include "ramanuj/audio/audio.h"
#include "ramanuj/audio/audio_bridge.h"
#include "ramanuj/audio/audio_codec.h"
#include "ramanuj/audio/audio_device.h"
#include "ramanuj/core/platform.h"

#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

#ifndef RMJ_AUDIO_FIXTURES_DIR
#define RMJ_AUDIO_FIXTURES_DIR "tests/fixtures"
#endif

static void wr_u16_le(rmj_u8* p, rmj_u16 v) { p[0] = (rmj_u8)(v & 0xFFU); p[1] = (rmj_u8)(v >> 8U); }
static void wr_u32_le(rmj_u8* p, rmj_u32 v) {
    p[0] = (rmj_u8)(v & 0xFFU); p[1] = (rmj_u8)((v >> 8U) & 0xFFU);
    p[2] = (rmj_u8)((v >> 16U) & 0xFFU); p[3] = (rmj_u8)((v >> 24U) & 0xFFU);
}

static rmj_f32 calc_rms(const rmj_f32* pcm, rmj_u32 frames, rmj_u32 ch, rmj_u32 c_idx) {
    rmj_f64 acc = 0.0;
    for (rmj_u32 i = 0U; i < frames; ++i) {
        rmj_f64 v = (rmj_f64)pcm[i * ch + c_idx];
        acc += v * v;
    }
    return frames ? (rmj_f32)sqrt(acc / (rmj_f64)frames) : 0.0f;
}

static rmj_u32 count_zero_crossings(const rmj_f32* pcm, rmj_u32 frames, rmj_u32 ch, rmj_u32 c_idx) {
    rmj_u32 zc = 0U;
    for (rmj_u32 i = 1U; i < frames; ++i) {
        rmj_f32 a = pcm[(i - 1U) * ch + c_idx];
        rmj_f32 b = pcm[i * ch + c_idx];
        if ((a < 0.0f && b >= 0.0f) || (a >= 0.0f && b < 0.0f)) zc++;
    }
    return zc;
}

static void make_fixture_path(char out[512], const char* name) {
    snprintf(out, 512U, "%s/%s", RMJ_AUDIO_FIXTURES_DIR, name);
}

/* ---- 1. Lock-free SPSC PCM ring buffer (wrap-around + concurrent TSan stress) ---- */
typedef struct ring_stress_ctx {
    rmj_audio_ring_buffer* ring;
    rmj_u32                total_frames;
    _Atomic bool           ok;
} ring_stress_ctx;

static void ring_producer(void* ud) {
    ring_stress_ctx* c = (ring_stress_ctx*)ud;
    rmj_f32 chunk[128 * 2];
    rmj_u32 seq = 0U;
    while (seq < c->total_frames) {
        rmj_u32 batch = c->total_frames - seq;
        if (batch > 128U) batch = 128U;
        for (rmj_u32 i = 0U; i < batch; ++i) {
            rmj_f32 v = (rmj_f32)(seq + i);
            chunk[i * 2U] = v;
            chunk[i * 2U + 1U] = -v;
        }
        rmj_u32 wr = rmj_audio_ring_write(c->ring, chunk, batch);
        seq += wr;
        if (wr == 0U) rmj_platform_sleep_ms(0U);
    }
}

static void ring_consumer(void* ud) {
    ring_stress_ctx* c = (ring_stress_ctx*)ud;
    rmj_f32 chunk[97 * 2]; /* intentionally coprime to producer chunk */
    rmj_u32 seq = 0U;
    while (seq < c->total_frames) {
        rmj_u32 rd = rmj_audio_ring_read(c->ring, chunk, 97U);
        for (rmj_u32 i = 0U; i < rd; ++i) {
            rmj_f32 exp = (rmj_f32)(seq + i);
            if (chunk[i * 2U] != exp || chunk[i * 2U + 1U] != -exp) {
                atomic_store(&c->ok, false);
                return;
            }
        }
        seq += rd;
        if (rd == 0U) rmj_platform_sleep_ms(0U);
    }
}

static int test_ring_buffer(const rmj_allocator* alloc) {
    rmj_audio_ring_buffer* ring = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_ring_create(alloc, 100U, &ring)));
    ASSERT_TRUE(rmj_audio_ring_capacity(ring) == 128U);
    ASSERT_TRUE(rmj_audio_ring_available_write(ring) == 128U);
    ASSERT_TRUE(rmj_audio_ring_available_read(ring) == 0U);

    rmj_f32 buf[160 * 2];
    for (rmj_u32 i = 0U; i < 160U * 2U; ++i) buf[i] = (rmj_f32)i;
    ASSERT_TRUE(rmj_audio_ring_write(ring, buf, 160U) == 128U); /* clamped cleanly at cap */
    ASSERT_TRUE(rmj_audio_ring_available_write(ring) == 0U);
    rmj_f32 out[256 * 2];
    ASSERT_TRUE(rmj_audio_ring_read(ring, out, 80U) == 80U);
    ASSERT_TRUE(rmj_audio_ring_available_read(ring) == 48U);
    ASSERT_TRUE(rmj_audio_ring_write(ring, buf, 80U) == 80U); /* wraps across boundary */
    ASSERT_TRUE(rmj_audio_ring_read(ring, out + 160, 128U) == 128U);
    for (rmj_u32 i = 0U; i < 48U * 2U; ++i) ASSERT_TRUE(out[160U + i] == buf[160U + i]);
    for (rmj_u32 i = 0U; i < 80U * 2U; ++i) ASSERT_TRUE(out[256U + i] == buf[i]);
    rmj_audio_ring_clear(ring);
    ASSERT_TRUE(rmj_audio_ring_available_read(ring) == 0U);

    ring_stress_ctx sc = { ring, 20000U, true };
    rmj_thread tp, tc;
    ASSERT_TRUE(rmj_result_is_ok(rmj_thread_create(&tp, ring_producer, &sc)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_thread_create(&tc, ring_consumer, &sc)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_thread_join(&tp)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_thread_join(&tc)));
    ASSERT_TRUE(atomic_load(&sc.ok));
    rmj_audio_ring_destroy(ring);
    return 0;
}

/* ---- 2. FLAC (16b mono + 24b stereo) & OGG Vorbis decoding + streaming + resampling ---- */
static int test_codecs_and_streaming(const rmj_allocator* alloc) {
    char p_flac16[512], p_flac24[512], p_ogg[512];
    make_fixture_path(p_flac16, "test_sine_44k_mono.flac");
    make_fixture_path(p_flac24, "test_sine_48k_24b_stereo.flac");
    make_fixture_path(p_ogg,    "test_sine_44k_stereo.ogg");

    rmj_u8* raw = NULL; rmj_usize sz = 0U;
    rmj_f32* pcm = NULL; rmj_u32 frames = 0U, sr = 0U, ch = 0U;
    rmj_audio_format fmt = RMJ_AUDIO_FMT_UNKNOWN;

    /* 2a. FLAC 16-bit mono 44.1 kHz 440 Hz */
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_read_file_all(p_flac16, 1024U * 1024U, &raw, &sz)));
    ASSERT_TRUE(rmj_audio_probe_format(raw, sz) == RMJ_AUDIO_FMT_FLAC);
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_decode_memory(alloc, raw, sz, &pcm, &frames, &sr, &ch, &fmt)));
    ASSERT_TRUE(fmt == RMJ_AUDIO_FMT_FLAC && sr == 44100U && ch == 1U && frames == 4410U);
    rmj_f32 rms = calc_rms(pcm, frames, ch, 0U);
    rmj_u32 zc = count_zero_crossings(pcm, frames, ch, 0U);
    /* 440 Hz * 0.1s = 44 cycles => ~88 zero crossings */
    ASSERT_TRUE(rms > 0.05f && rms < 0.25f && zc >= 84U && zc <= 92U);
    rmj_free_aligned(alloc, pcm, (rmj_usize)frames * ch * sizeof(rmj_f32), RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);

    /* Corrupt CRC-16 in last byte must be rejected */
    raw[sz - 1U] ^= 0xFFU;
    ASSERT_TRUE(rmj_audio_decode_flac(alloc, raw, sz, &pcm, &frames, &sr, &ch) == RMJ_ERR_CORRUPT_DATA);
    ASSERT_TRUE(pcm == NULL);
    /* Truncated FLAC rejected */
    ASSERT_TRUE(rmj_audio_decode_flac(alloc, raw, 20U, &pcm, &frames, &sr, &ch) == RMJ_ERR_CORRUPT_DATA);
    rmj_free_aligned(NULL, raw, sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);

    /* 2b. FLAC 24-bit stereo 48 kHz (440 Hz L / 880 Hz R) */
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_read_file_all(p_flac24, 1024U * 1024U, &raw, &sz)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_decode_flac(alloc, raw, sz, &pcm, &frames, &sr, &ch)));
    ASSERT_TRUE(sr == 48000U && ch == 2U && frames == 4800U);
    rmj_u32 zcl = count_zero_crossings(pcm, frames, ch, 0U);
    rmj_u32 zcr = count_zero_crossings(pcm, frames, ch, 1U);
    ASSERT_TRUE(zcl >= 84U && zcl <= 92U && zcr >= 170U && zcr <= 182U);
    rmj_free_aligned(alloc, pcm, (rmj_usize)frames * ch * sizeof(rmj_f32), RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);
    rmj_free_aligned(NULL, raw, sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);

    /* 2c. OGG Vorbis stereo 44.1 kHz (440 Hz L / 660 Hz R) */
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_read_file_all(p_ogg, 1024U * 1024U, &raw, &sz)));
    ASSERT_TRUE(rmj_audio_probe_format(raw, sz) == RMJ_AUDIO_FMT_OGG);
    if (rmj_audio_codec_available(RMJ_AUDIO_FMT_OGG)) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_decode_memory(alloc, raw, sz, &pcm, &frames, &sr, &ch, &fmt)));
        ASSERT_TRUE(fmt == RMJ_AUDIO_FMT_OGG && sr == 44100U && ch == 2U && frames >= 6400U);
        zcl = count_zero_crossings(pcm, frames, ch, 0U);
        zcr = count_zero_crossings(pcm, frames, ch, 1U);
        /* 0.15s: 440Hz -> ~132 zc, 660Hz -> ~198 zc */
        ASSERT_TRUE(zcl >= 122U && zcl <= 142U && zcr >= 186U && zcr <= 210U);
        rmj_free_aligned(alloc, pcm, (rmj_usize)frames * ch * sizeof(rmj_f32), RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);
        ASSERT_TRUE(rmj_audio_decode_ogg(alloc, raw, 24U, &pcm, &frames, &sr, &ch) == RMJ_ERR_CORRUPT_DATA);
    } else {
        ASSERT_TRUE(rmj_audio_decode_ogg(alloc, raw, sz, &pcm, &frames, &sr, &ch) == RMJ_ERR_CAPABILITY_MISSING);
    }
    rmj_free_aligned(NULL, raw, sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);

    /* 2d. Pull-based file streaming (FLAC 44.1k->48k resampling + looping + close guard) */
    rmj_audio_engine_desc ed = RMJ_DESC_INIT(rmj_audio_engine_desc);
    ed.alloc = alloc; ed.sample_rate = 48000U; ed.max_block_frames = 512U;
    rmj_audio_engine* eng = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_create(&ed, &eng)));

    rmj_audio_stream_reader* rdr = NULL;
    rmj_audio_clip_h sclip;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_stream_open_file(eng, alloc, p_flac16, &rdr, &sclip)));
    ASSERT_TRUE(rmj_audio_stream_get_format(rdr) == RMJ_AUDIO_FMT_FLAC &&
                rmj_audio_stream_get_sample_rate(rdr) == 44100U &&
                rmj_audio_stream_get_channels(rdr) == 1U);

    rmj_audio_voice_desc vd = RMJ_DESC_INIT(rmj_audio_voice_desc);
    vd.clip = sclip; vd.bus_id = RMJ_AUDIO_MASTER_BUS; vd.gain = 1.0f; vd.pitch = 1.0f; vd.looping = true;
    rmj_audio_voice_h sv;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &sv)));
    /* Closing stream while voice is playing must fail with RMJ_ERR_INVALID_STATE */
    ASSERT_TRUE(rmj_audio_stream_close(eng, rdr) == RMJ_ERR_INVALID_STATE);

    /* Mix 0.25s (12000 frames @ 48kHz) spanning >2 loops of the 0.1s 44.1kHz FLAC stream */
    rmj_f32 mix[512 * 2];
    rmj_u32 total_zc = 0U;
    rmj_f32 prev = 0.0f;
    for (int blk = 0; blk < 24; ++blk) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 500U, mix)));
        for (int f = 0; f < 500; ++f) {
            rmj_f32 s = mix[f * 2];
            ASSERT_TRUE(isfinite(s));
            if (blk > 0 && ((prev < 0.0f && s >= 0.0f) || (prev >= 0.0f && s < 0.0f))) total_zc++;
            prev = s;
        }
    }
    /* If resampled accurately (44.1k->48k), 23 blocks = 0.2396s @ 440Hz => ~211 zc (not ~230!) */
    ASSERT_TRUE(total_zc >= 198U && total_zc <= 222U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_stop(eng, sv)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_stream_close(eng, rdr)));

    /* Also verify OGG file streaming if libvorbisfile is available */
    if (rmj_audio_codec_available(RMJ_AUDIO_FMT_OGG)) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_stream_open_file(eng, alloc, p_ogg, &rdr, &sclip)));
        vd.clip = sclip; vd.looping = false;
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &sv)));
        rmj_f32 peak = 0.0f;
        for (int b = 0; b < 30; ++b) {
            ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 512U, mix)));
            for (int s = 0; s < 1024; ++s) {
                ASSERT_TRUE(isfinite(mix[s]));
                if (fabsf(mix[s]) > peak) peak = fabsf(mix[s]);
            }
        }
        ASSERT_TRUE(peak > 0.05f && !rmj_audio_voice_is_playing(eng, sv));
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_stream_close(eng, rdr)));
    }

    /* WAV memory streaming round-trip */
    rmj_u8 wav[44 + 64 * 2];
    memcpy(wav, "RIFF", 4); wr_u32_le(wav + 4, sizeof(wav) - 8U);
    memcpy(wav + 8, "WAVE", 4); memcpy(wav + 12, "fmt ", 4); wr_u32_le(wav + 16, 16U);
    wr_u16_le(wav + 20, 1U); wr_u16_le(wav + 22, 1U); wr_u32_le(wav + 24, 48000U);
    wr_u32_le(wav + 28, 96000U); wr_u16_le(wav + 32, 2U); wr_u16_le(wav + 34, 16U);
    memcpy(wav + 36, "data", 4); wr_u32_le(wav + 40, 64U * 2U);
    for (int i = 0; i < 64; ++i) wr_u16_le(wav + 44 + i * 2, (rmj_u16)(rmj_i16)8192);
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_stream_open_memory(eng, alloc, wav, sizeof(wav), &rdr, &sclip)));
    vd.clip = sclip; vd.looping = false;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &sv)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 256U, mix)));
    ASSERT_TRUE(mix[10] > 0.1f && !rmj_audio_voice_is_playing(eng, sv));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_stream_close(eng, rdr)));

    rmj_audio_destroy(eng);
    return 0;
}

/* ---- 3. HRTF binaural processing (ILD, front/back, elevation cues, orbit continuity) ---- */
static void measure_hrtf_response(rmj_audio_engine* eng, rmj_audio_clip_h clip,
                                  rmj_vec3 pos, rmj_f32* out_rms_l, rmj_f32* out_rms_r,
                                  rmj_f32* out_diff_buf, rmj_u32 frames) {
    rmj_audio_voice_desc vd = RMJ_DESC_INIT(rmj_audio_voice_desc);
    vd.clip = clip; vd.spatial_3d = true; vd.looping = true; vd.gain = 0.7f; vd.pitch = 1.0f;
    vd.position = pos; vd.atten_model = RMJ_AUDIO_ATTEN_NONE;
    rmj_audio_voice_h vh;
    (void)rmj_audio_voice_play(eng, &vd, &vh);
    rmj_f32 out[512 * 2];
    (void)rmj_audio_mix_block(eng, frames, out);
    *out_rms_l = calc_rms(out, frames, 2U, 0U);
    *out_rms_r = calc_rms(out, frames, 2U, 1U);
    if (out_diff_buf) memcpy(out_diff_buf, out, frames * 2U * sizeof(rmj_f32));
    (void)rmj_audio_voice_stop(eng, vh);
}

static int test_hrtf_binaural(const rmj_allocator* alloc) {
    rmj_audio_engine_desc ed = RMJ_DESC_INIT(rmj_audio_engine_desc);
    ed.alloc = alloc; ed.sample_rate = 48000U; ed.max_block_frames = 512U; ed.enable_hrtf = true;
    rmj_audio_engine* eng = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_create(&ed, &eng)));

    /* Broadband harmonic signal so pinna notches & head shadow show clear spectral contrast */
    rmj_f32 sig[256];
    for (int i = 0; i < 256; ++i) {
        rmj_f32 t = (rmj_f32)i / 48000.0f;
        sig[i] = 0.35f * sinf(RMJ_TAU * 1000.0f * t) + 0.35f * sinf(RMJ_TAU * 7500.0f * t);
    }
    rmj_audio_clip_desc cd = RMJ_DESC_INIT(rmj_audio_clip_desc);
    cd.pcm_interleaved = sig; cd.frame_count = 256U; cd.sample_rate = 48000U; cd.channels = 1U;
    rmj_audio_clip_h clip;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_create(eng, &cd, &clip)));

    rmj_f32 l_right = 0.0f, r_right = 0.0f;
    measure_hrtf_response(eng, clip, rmj_v3(5.0f, 0.0f, 0.0f), &l_right, &r_right, NULL, 256U);
    ASSERT_TRUE(r_right > l_right * 1.4f); /* strong ipsilateral boost / contralateral shadow */

    rmj_f32 l_front = 0.0f, r_front = 0.0f, l_back = 0.0f, r_back = 0.0f;
    rmj_f32 front_buf[256 * 2], back_buf[256 * 2];
    measure_hrtf_response(eng, clip, rmj_v3(0.0f, 0.0f, -5.0f), &l_front, &r_front, front_buf, 256U);
    measure_hrtf_response(eng, clip, rmj_v3(0.0f, 0.0f,  5.0f), &l_back,  &r_back,  back_buf,  256U);
    ASSERT_TRUE(fabsf(l_front - r_front) < 0.02f); /* symmetric on median plane */
    ASSERT_TRUE(l_front > l_back * 1.05f);         /* front louder/brighter than rear */

    rmj_f32 l_up = 0.0f, r_up = 0.0f, l_dn = 0.0f, r_dn = 0.0f;
    rmj_f32 up_buf[256 * 2], dn_buf[256 * 2];
    measure_hrtf_response(eng, clip, rmj_v3(0.0f,  3.5f, -3.5f), &l_up, &r_up, up_buf, 256U);
    measure_hrtf_response(eng, clip, rmj_v3(0.0f, -3.5f, -3.5f), &l_dn, &r_dn, dn_buf, 256U);
    rmj_f32 el_diff = 0.0f;
    for (int i = 0; i < 256; ++i) el_diff += fabsf(up_buf[i * 2] - dn_buf[i * 2]);
    ASSERT_TRUE(el_diff > 1.0f); /* distinct elevation pinna/shoulder response */

    /* Continuous orbit cross-fade check: zero NaNs, finite bounded jumps */
    rmj_audio_voice_desc vd = RMJ_DESC_INIT(rmj_audio_voice_desc);
    vd.clip = clip; vd.spatial_3d = true; vd.looping = true; vd.gain = 0.6f; vd.pitch = 1.0f;
    vd.atten_model = RMJ_AUDIO_ATTEN_NONE;
    rmj_audio_voice_h vo;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &vo)));
    rmj_f32 obuf[256 * 2];
    for (int step = 0; step < 36; ++step) {
        rmj_f32 ang = (rmj_f32)step * (RMJ_TAU / 36.0f);
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_set_spatial(
            eng, vo, rmj_v3(sinf(ang) * 4.0f, sinf(ang * 2.0f) * 2.0f, -cosf(ang) * 4.0f),
            rmj_v3(0, 0, 0), 0.0f)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 256U, obuf)));
        for (int i = 0; i < 512; ++i) ASSERT_TRUE(isfinite(obuf[i]) && fabsf(obuf[i]) <= 1.0f);
    }
    rmj_audio_stats st; rmj_audio_get_stats(eng, &st);
    ASSERT_TRUE(st.hrtf_enabled);
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_stop(eng, vo)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_destroy(eng, clip)));
    rmj_audio_destroy(eng);
    return 0;
}

/* ---- 4. Device output thread + XRUN recovery + disconnect/reconnect state machine ---- */
typedef struct fake_dev_ctx {
    _Atomic rmj_u32 opens;
    _Atomic rmj_u32 writes;
    _Atomic rmj_u32 recovers;
    _Atomic rmj_u32 closes;
    _Atomic bool    fail_open_once;
    _Atomic bool    trigger_xrun;
    _Atomic bool    trigger_disconnect;
} fake_dev_ctx;

static rmj_result fdev_open(void* ud, rmj_u32 sr, rmj_u32 period, void** out_h) {
    (void)sr; (void)period;
    fake_dev_ctx* c = (fake_dev_ctx*)ud;
    if (atomic_exchange(&c->fail_open_once, false)) return RMJ_ERR_IO;
    atomic_fetch_add(&c->opens, 1U);
    *out_h = ud;
    return RMJ_OK;
}
static rmj_audio_write_status fdev_write(void* ud, void* h, const rmj_f32* pcm, rmj_u32 frames, rmj_u32* out_w) {
    (void)h; (void)pcm;
    fake_dev_ctx* c = (fake_dev_ctx*)ud;
    if (atomic_exchange(&c->trigger_xrun, false)) return RMJ_AUDIO_WRITE_XRUN;
    if (atomic_exchange(&c->trigger_disconnect, false)) return RMJ_AUDIO_WRITE_DISCONNECTED;
    *out_w = frames;
    atomic_fetch_add(&c->writes, 1U);
    rmj_platform_sleep_ms(1U);
    return RMJ_AUDIO_WRITE_OK;
}
static rmj_result fdev_recover(void* ud, void* h) {
    (void)h;
    atomic_fetch_add(&((fake_dev_ctx*)ud)->recovers, 1U);
    return RMJ_OK;
}
static void fdev_close(void* ud, void* h) {
    (void)h;
    atomic_fetch_add(&((fake_dev_ctx*)ud)->closes, 1U);
}

static int test_device_thread_and_reconnect(const rmj_allocator* alloc) {
    /* Non-destructive probe of runtime PipeWire-Pulse/ALSA availability */
    char bname[32];
    bool have_hw = rmj_audio_device_probe_backend(RMJ_AUDIO_BACKEND_AUTO, bname, sizeof(bname));
    if (have_hw) ASSERT_TRUE(bname[0] != '\0');

    rmj_audio_engine_desc ed = RMJ_DESC_INIT(rmj_audio_engine_desc);
    ed.alloc = alloc; ed.sample_rate = 48000U; ed.max_block_frames = 512U;
    rmj_audio_engine* eng = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_create(&ed, &eng)));

    fake_dev_ctx fc;
    memset(&fc, 0, sizeof(fc));
    rmj_audio_device_desc dd = RMJ_DESC_INIT(rmj_audio_device_desc);
    dd.alloc = alloc; dd.engine = eng; dd.backend = RMJ_AUDIO_BACKEND_CALLBACK;
    dd.sample_rate = 48000U; dd.period_frames = 128U; dd.ring_capacity_frames = 1024U;
    dd.reconnect_initial_ms = 5U; dd.reconnect_max_ms = 20U;
    dd.callback_backend.open_fn = fdev_open;
    dd.callback_backend.write_fn = fdev_write;
    dd.callback_backend.recover_fn = fdev_recover;
    dd.callback_backend.close_fn = fdev_close;
    dd.callback_backend.user_data = &fc;

    rmj_audio_device* dev = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_device_create(&dd, &dev)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_device_start(dev)));

    /* Wait for initial audio output, trigger XRUN recovery, then disconnect + failed reopen + reconnect */
    for (int i = 0; i < 100 && atomic_load(&fc.writes) < 4U; ++i) rmj_platform_sleep_ms(1U);
    atomic_store(&fc.trigger_xrun, true);
    for (int i = 0; i < 100 && atomic_load(&fc.recovers) < 1U; ++i) rmj_platform_sleep_ms(1U);
    atomic_store(&fc.fail_open_once, true);
    atomic_store(&fc.trigger_disconnect, true);
    for (int i = 0; i < 200; ++i) {
        rmj_audio_device_stats ds;
        rmj_audio_device_get_stats(dev, &ds);
        if (ds.disconnect_count >= 1ULL && ds.reconnect_count >= 1ULL && ds.state == RMJ_AUDIO_DEV_CONNECTED) {
            break;
        }
        rmj_platform_sleep_ms(2U);
    }

    rmj_audio_device_stats ds;
    rmj_audio_device_get_stats(dev, &ds);
    ASSERT_TRUE(ds.frames_written > 0ULL && ds.frames_mixed > 0ULL);
    ASSERT_TRUE(ds.xrun_recoveries == 1ULL);
    ASSERT_TRUE(ds.disconnect_count == 1ULL && ds.reconnect_count == 1ULL && ds.open_failures >= 1ULL);
    ASSERT_TRUE(ds.state == RMJ_AUDIO_DEV_CONNECTED);

    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_device_stop(dev)));
    rmj_audio_device_destroy(dev);
    rmj_audio_destroy(eng);
    return 0;
}

/* ---- 5. Physics-based multi-ray aperture occlusion bridge ---- */
static rmj_f32 wall_absorb_cb(rmj_phys_body_h body, void* ud) {
    (void)body; (void)ud;
    return 0.6f; /* acoustic curtain / thin wood */
}

static int test_physics_occlusion_bridge(const rmj_allocator* alloc) {
    rmj_physics_world_desc pd = RMJ_DESC_INIT(rmj_physics_world_desc);
    pd.alloc = alloc; pd.max_bodies = 16U;
    rmj_physics_world* phys = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&pd, &phys)));

    /* Open sightline -> occlusion 0.0 */
    rmj_f32 occ = 1.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_occlusion_query(
        phys, rmj_v3(0, 1, 0), rmj_v3(0, 1, -10), NULL, &occ)));
    ASSERT_TRUE(occ == 0.0f);

    /* Place solid wall covering center of ray (z = -5, half extents 1x2x0.5) */
    rmj_phys_body_desc bd = RMJ_DESC_INIT(rmj_phys_body_desc);
    bd.type = RMJ_PHYS_BODY_STATIC;
    bd.shape.type = RMJ_PHYS_SHAPE_BOX;
    bd.shape.leaf.type = RMJ_PHYS_SHAPE_BOX;
    bd.shape.leaf.local_rot = rmj_quat_id();
    bd.shape.leaf.data.box.half_extents = rmj_v3(1.0f, 2.0f, 0.5f);
    bd.position = rmj_v3(0.0f, 1.0f, -5.0f);
    bd.rotation = rmj_quat_id();
    rmj_phys_body_h wall;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(phys, &bd, &wall)));

    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_occlusion_query(
        phys, rmj_v3(0, 1, 0), rmj_v3(0, 1, -10), NULL, &occ)));
    ASSERT_TRUE(occ > 0.8f);

    /* Custom material absorption callback returns 0.6 */
    rmj_audio_occlusion_desc od = {
        .sample_count = 5U, .aperture_radius = 0.25f, .absorption_fn = wall_absorb_cb
    };
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_occlusion_query(
        phys, rmj_v3(0, 1, 0), rmj_v3(0, 1, -10), &od, &occ)));
    ASSERT_TRUE(fabsf(occ - 0.6f) < 1e-4f);

    /* Partial doorway corner (wall edge at x = +1.0, source at x = +1.0, aperture 0.5) -> intermediate occ */
    od.absorption_fn = NULL; od.default_absorption = 1.0f; od.aperture_radius = 0.6f; od.sample_count = 9U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_occlusion_query(
        phys, rmj_v3(1.0f, 1.0f, 0.0f), rmj_v3(1.0f, 1.0f, -10.0f), &od, &occ)));
    ASSERT_TRUE(occ > 0.1f && occ < 0.9f);

    /* Ignoring wall body drops occlusion back to 0.0 */
    od.ignore_bodies = &wall; od.ignore_count = 1U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_occlusion_query(
        phys, rmj_v3(0, 1, 0), rmj_v3(0, 1, -10), &od, &occ)));
    ASSERT_TRUE(occ == 0.0f);

    /* Bridge update with smoothing + SPSC command push */
    rmj_audio_engine_desc ed = RMJ_DESC_INIT(rmj_audio_engine_desc);
    ed.alloc = alloc; ed.sample_rate = 48000U; ed.max_block_frames = 256U;
    rmj_audio_engine* eng = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_create(&ed, &eng)));
    rmj_f32 tone[64];
    for (int i = 0; i < 64; ++i) tone[i] = 0.5f;
    rmj_audio_clip_desc cd = RMJ_DESC_INIT(rmj_audio_clip_desc);
    cd.pcm_interleaved = tone; cd.frame_count = 64U; cd.sample_rate = 48000U; cd.channels = 1U;
    rmj_audio_clip_h clip;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_create(eng, &cd, &clip)));
    rmj_audio_voice_desc vd = RMJ_DESC_INIT(rmj_audio_voice_desc);
    vd.clip = clip; vd.spatial_3d = true; vd.looping = true; vd.gain = 0.5f; vd.pitch = 1.0f;
    rmj_audio_voice_h vh;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &vh)));
    rmj_f32 sm = 0.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_bridge_update_voice(
        eng, phys, vh, rmj_v3(0, 1, 0), rmj_v3(0, 1, -10), rmj_v3(0, 0, 0),
        NULL, 0.016f, 10.0f, &sm, true)));
    ASSERT_TRUE(sm > 0.05f && sm < 0.85f); /* smoothed partway toward 0.85 */
    rmj_f32 out[256 * 2];
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 256U, out)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_stop(eng, vh)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_destroy(eng, clip)));
    rmj_audio_destroy(eng);
    rmj_physics_destroy(phys);
    return 0;
}

/* ---- 6. Many-voice stress test + reverb zone priority + soft-knee limiter + concurrent SPSC ---- */
typedef struct cmd_spam_ctx {
    rmj_audio_engine* eng;
    rmj_audio_voice_h voices[16];
    _Atomic bool      stop;
} cmd_spam_ctx;

static void cmd_spam_thread(void* ud) {
    cmd_spam_ctx* c = (cmd_spam_ctx*)ud;
    rmj_u32 k = 0U;
    while (!atomic_load_explicit(&c->stop, memory_order_acquire)) {
        rmj_audio_voice_h v = c->voices[k & 15U];
        rmj_f32 a = (rmj_f32)k * 0.05f;
        (void)rmj_audio_cmd_set_spatial(c->eng, v, rmj_v3(sinf(a) * 10.0f, 0.0f, -cosf(a) * 10.0f),
                                        rmj_v3(cosf(a) * 2.0f, 0.0f, sinf(a) * 2.0f), 0.25f);
        rmj_audio_stats snap;
        rmj_audio_get_stats(c->eng, &snap);
        k++;
        if ((k & 31U) == 0U) rmj_platform_sleep_ms(0U);
    }
}

static int test_many_voice_stress_and_zones(const rmj_allocator* alloc) {
    rmj_audio_engine_desc ed = RMJ_DESC_INIT(rmj_audio_engine_desc);
    ed.alloc = alloc; ed.sample_rate = 48000U; ed.max_clips = 8U;
    ed.max_voices = 256U; ed.max_active_voices = 64U; ed.max_block_frames = 512U;
    ed.enable_hrtf = true;
    rmj_audio_engine* eng = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_create(&ed, &eng)));

    /* Reverb zone priority check: zone 1 (priority 10) must beat zone 0 (priority 1) */
    rmj_audio_reverb_zone_desc z0 = {
        .active = true, .center = rmj_v3(0, 0, 0), .inner_radius = 10.0f, .outer_radius = 20.0f,
        .priority = 1, .reverb_mix = 0.2f, .reverb_decay = 0.4f, .reverb_damping = 0.3f
    };
    rmj_audio_reverb_zone_desc z1 = {
        .active = true, .center = rmj_v3(0, 0, 0), .inner_radius = 5.0f, .outer_radius = 10.0f,
        .priority = 10, .reverb_mix = 0.8f, .reverb_decay = 0.7f, .reverb_damping = 0.2f
    };
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_set_reverb_zone(eng, 0U, &z0)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_set_reverb_zone(eng, 1U, &z1)));

    rmj_f32 pcm[128];
    for (int i = 0; i < 128; ++i) pcm[i] = 0.2f * sinf(RMJ_TAU * (rmj_f32)i / 32.0f);
    rmj_audio_clip_desc cd = RMJ_DESC_INIT(rmj_audio_clip_desc);
    cd.pcm_interleaved = pcm; cd.frame_count = 128U; cd.sample_rate = 48000U; cd.channels = 1U;
    rmj_audio_clip_h clip;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_create(eng, &cd, &clip)));

    rmj_audio_voice_h voices[256];
    for (rmj_u32 i = 0U; i < 256U; ++i) {
        rmj_audio_voice_desc vd = RMJ_DESC_INIT(rmj_audio_voice_desc);
        vd.clip = clip; vd.spatial_3d = true; vd.looping = true; vd.gain = 1.2f; vd.pitch = 0.8f + 0.002f * (rmj_f32)i;
        vd.priority = (rmj_f32)(i % 5U);
        rmj_f32 a = (rmj_f32)i * (RMJ_TAU / 256.0f);
        vd.position = rmj_v3(sinf(a) * (2.0f + (rmj_f32)(i % 10U)), 0.0f, -cosf(a) * (2.0f + (rmj_f32)(i % 10U)));
        vd.atten_model = RMJ_AUDIO_ATTEN_INVERSE; vd.min_distance = 1.0f; vd.max_distance = 40.0f; vd.rolloff = 1.0f;
        vd.reverb_send = 0.2f; vd.doppler_scale = 0.5f;
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &voices[i])));
    }

    cmd_spam_ctx sc;
    sc.eng = eng;
    for (int i = 0; i < 16; ++i) sc.voices[i] = voices[i];
    atomic_init(&sc.stop, false);
    rmj_thread th;
    ASSERT_TRUE(rmj_result_is_ok(rmj_thread_create(&th, cmd_spam_thread, &sc)));

    rmj_f32 out[512 * 2];
    for (int blk = 0; blk < 20; ++blk) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 256U, out)));
        for (int i = 0; i < 512; ++i) {
            ASSERT_TRUE(isfinite(out[i]) && fabsf(out[i]) <= 1.0f);
        }
    }
    atomic_store_explicit(&sc.stop, true, memory_order_release);
    ASSERT_TRUE(rmj_result_is_ok(rmj_thread_join(&th)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 64U, out))); /* drain spam thread cmds */

    rmj_audio_stats st; rmj_audio_get_stats(eng, &st);
    ASSERT_TRUE(st.live_voices == 256U && st.active_mixed_voices == 64U && st.virtualized_voices == 192U);
    ASSERT_TRUE(st.active_zone_priority == 10 && st.active_zone_reverb_mix > 0.7f);
    ASSERT_TRUE(st.last_peak_abs <= 1.0f && st.last_limiter_gain < 1.0f);

    /* Listener SPSC update command */
    rmj_audio_listener nl = { rmj_v3(1.0f, 0.0f, 0.0f), rmj_v3(0.0f, 0.0f, -1.0f), rmj_v3(0.0f, 1.0f, 0.0f), rmj_v3(0, 0, 0) };
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_cmd_set_listener(eng, &nl)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 64U, out)));

    for (rmj_u32 i = 0U; i < 256U; ++i) ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_stop(eng, voices[i])));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_destroy(eng, clip)));
    rmj_audio_destroy(eng);
    return 0;
}

/* ---- 7. Audit regression tests: codecs, EOF-boundary/tiny streams, FLAC fuzz, WAV edge cases ---- */
typedef struct custom_stream_ctx {
    rmj_u32 total_frames;
    rmj_u32 pos;
    rmj_u32 seeks;
} custom_stream_ctx;

static rmj_u32 custom_stream_read(void* ud, rmj_f32* out, rmj_u32 frames, rmj_u32 ch, bool loop, bool* out_eof) {
    (void)loop;
    custom_stream_ctx* c = (custom_stream_ctx*)ud;
    if (c->pos >= c->total_frames) {
        *out_eof = true;
        return 0U;
    }
    rmj_u32 take = c->total_frames - c->pos;
    if (take > frames) take = frames;
    for (rmj_u32 i = 0U; i < take; ++i) {
        rmj_f32 v = (rmj_f32)sin((double)(c->pos + i) * 0.1);
        for (rmj_u32 k = 0U; k < ch; ++k) out[i * ch + k] = v;
    }
    c->pos += take;
    *out_eof = false; /* intentionally report EOF only on the next 0-frame read */
    return take;
}
static void custom_stream_seek0(void* ud) {
    custom_stream_ctx* c = (custom_stream_ctx*)ud;
    c->pos = 0U;
    c->seeks++;
}

static rmj_u8 flac_test_crc8(const rmj_u8* p, rmj_usize n) {
    rmj_u32 c = 0U;
    for (rmj_usize i = 0U; i < n; ++i) {
        c ^= (rmj_u32)p[i];
        for (int b = 0; b < 8; ++b) c = (c & 0x80U) ? ((c << 1U) ^ 0x07U) : (c << 1U);
    }
    return (rmj_u8)(c & 0xFFU);
}

static int test_audit_codecs_and_streams(const rmj_allocator* alloc) {
    ASSERT_TRUE(rmj_audio_codec_available(RMJ_AUDIO_FMT_WAV));
    ASSERT_TRUE(rmj_audio_codec_available(RMJ_AUDIO_FMT_FLAC));
    ASSERT_TRUE(!rmj_audio_codec_available(RMJ_AUDIO_FMT_UNKNOWN));

    char p_flac16[512], p_ogg[512];
    make_fixture_path(p_flac16, "test_sine_44k_mono.flac");
    make_fixture_path(p_ogg,    "test_sine_44k_stereo.ogg");

    rmj_audio_engine_desc ed = RMJ_DESC_INIT(rmj_audio_engine_desc);
    ed.alloc = alloc; ed.sample_rate = 48000U; ed.max_block_frames = 512U;
    rmj_audio_engine* eng = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_create(&ed, &eng)));

    /* FLAC & OGG stream_open_memory + looping OGG */
    rmj_u8* raw = NULL; rmj_usize sz = 0U;
    rmj_audio_stream_reader* rdr = NULL; rmj_audio_clip_h sc; rmj_audio_voice_h sv;
    rmj_f32 mix[512 * 2];
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_read_file_all(p_flac16, 1024U * 1024U, &raw, &sz)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_stream_open_memory(eng, alloc, raw, sz, &rdr, &sc)));
    rmj_audio_voice_desc vd = RMJ_DESC_INIT(rmj_audio_voice_desc);
    vd.clip = sc; vd.gain = 1.0f; vd.pitch = 1.0f; vd.looping = true;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &sv)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 256U, mix)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_stop(eng, sv)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_stream_close(eng, rdr)));

    /* FLAC with injected PADDING block before frames must still decode; non-STREAMINFO first rejected */
    rmj_u8 padded[16384];
    ASSERT_TRUE(sz + 8U < sizeof(padded));
    /* Walk existing metadata blocks (ffmpeg writes STREAMINFO + VORBIS_COMMENT/PADDING) */
    rmj_usize meta_off = 4U;
    rmj_usize last_hdr = 4U;
    while (meta_off + 4U <= sz) {
        last_hdr = meta_off;
        bool is_last = (raw[meta_off] & 0x80U) != 0U;
        rmj_u32 blen = ((rmj_u32)raw[meta_off + 1U] << 16U) | ((rmj_u32)raw[meta_off + 2U] << 8U) | (rmj_u32)raw[meta_off + 3U];
        meta_off += 4U + blen;
        if (is_last) break;
    }
    ASSERT_TRUE(meta_off < sz);
    memcpy(padded, raw, meta_off);
    padded[last_hdr] &= 0x7FU;
    padded[meta_off] = 0x81U; padded[meta_off + 1U] = 0U; padded[meta_off + 2U] = 0U; padded[meta_off + 3U] = 4U;
    padded[meta_off + 4U] = padded[meta_off + 5U] = padded[meta_off + 6U] = padded[meta_off + 7U] = 0U;
    memcpy(padded + meta_off + 8U, raw + meta_off, sz - meta_off);
    rmj_f32* pcm = NULL; rmj_u32 nf = 0U, sr = 0U, ch = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_decode_flac(alloc, padded, sz + 8U, &pcm, &nf, &sr, &ch)));
    ASSERT_TRUE(nf == 4410U && sr == 44100U && ch == 1U);
    rmj_free_aligned(alloc, pcm, (rmj_usize)nf * ch * sizeof(rmj_f32), RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);

    /* Non-STREAMINFO first metadata block rejected */
    rmj_u8 bad_first[46];
    memcpy(bad_first, "fLaC", 4);
    bad_first[4] = 0x81U; bad_first[5] = 0U; bad_first[6] = 0U; bad_first[7] = 4U;
    memset(bad_first + 8, 0, sizeof(bad_first) - 8U);
    ASSERT_TRUE(rmj_audio_decode_flac(alloc, bad_first, sizeof(bad_first), &pcm, &nf, &sr, &ch) == RMJ_ERR_CORRUPT_DATA);

    /* Invalid min_block > max_block rejected */
    rmj_u8 bad_blk[64];
    memcpy(bad_blk, raw, 42U);
    bad_blk[8] = 0x20U; bad_blk[9] = 0x00U;  /* min_block = 8192 */
    bad_blk[10] = 0x10U; bad_blk[11] = 0x00U; /* max_block = 4096 */
    ASSERT_TRUE(rmj_audio_decode_flac(alloc, bad_blk, 42U, &pcm, &nf, &sr, &ch) == RMJ_ERR_CORRUPT_DATA);

    /* Overlong UTF-8 frame number (0xC0 0x80) with valid CRC-8 must be rejected */
    rmj_u8 bad_utf[64];
    memcpy(bad_utf, raw, 42U);
    bad_utf[4] = 0x80U;
    bad_utf[42] = 0xFFU; bad_utf[43] = 0xF8U; bad_utf[44] = 0x10U; bad_utf[45] = 0x00U;
    bad_utf[46] = 0xC0U; bad_utf[47] = 0x80U; /* overlong encoding of 0 */
    bad_utf[48] = flac_test_crc8(bad_utf + 42U, 6U);
    memset(bad_utf + 49U, 0, 15U);
    ASSERT_TRUE(rmj_audio_decode_flac(alloc, bad_utf, sizeof(bad_utf), &pcm, &nf, &sr, &ch) == RMJ_ERR_CORRUPT_DATA);

    /* Adversarial mutated FLAC bodies (exercise FIXED/LPC/residual parsers under ASan/UBSan) */
    rmj_u32 lfsr = 0xDEADBEEFU;
    for (int trial = 0; trial < 32; ++trial) {
        memcpy(padded, raw, sz);
        for (int k = 0; k < 6; ++k) {
            lfsr ^= lfsr << 13U; lfsr ^= lfsr >> 17U; lfsr ^= lfsr << 5U;
            rmj_usize idx = 42U + (lfsr % (sz - 42U));
            padded[idx] ^= (rmj_u8)(lfsr & 0xFFU);
        }
        rmj_f32* fp = NULL; rmj_u32 ff = 0U, fsr = 0U, fch = 0U;
        if (rmj_result_is_ok(rmj_audio_decode_flac(alloc, padded, sz, &fp, &ff, &fsr, &fch))) {
            rmj_free_aligned(alloc, fp, (rmj_usize)ff * fch * sizeof(rmj_f32), RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);
        }
    }
    rmj_free_aligned(NULL, raw, sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);

    if (rmj_audio_codec_available(RMJ_AUDIO_FMT_OGG)) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_platform_read_file_all(p_ogg, 1024U * 1024U, &raw, &sz)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_stream_open_memory(eng, alloc, raw, sz, &rdr, &sc)));
        vd.clip = sc; vd.looping = true;
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &sv)));
        for (int b = 0; b < 32; ++b) {
            ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 512U, mix)));
        }
        ASSERT_TRUE(rmj_audio_voice_is_playing(eng, sv));
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_stop(eng, sv)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_stream_close(eng, rdr)));
        rmj_free_aligned(NULL, raw, sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    }

    /* Exact-EOF-boundary looping stream (512 frames = 2 * 256) + 1/2/3-frame streams */
    custom_stream_ctx cctx = { 512U, 0U, 0U };
    rmj_audio_stream_desc sd = RMJ_DESC_INIT(rmj_audio_stream_desc);
    sd.sample_rate = 48000U; sd.channels = 1U;
    sd.read_fn = custom_stream_read; sd.seek_zero_fn = custom_stream_seek0; sd.user_data = &cctx;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_stream_create(eng, &sd, &sc)));
    vd.clip = sc; vd.looping = true; vd.pitch = 1.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &sv)));
    for (int b = 0; b < 6; ++b) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 256U, mix)));
        ASSERT_TRUE(rmj_audio_voice_is_playing(eng, sv));
    }
    ASSERT_TRUE(cctx.seeks >= 2U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_stop(eng, sv)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_destroy(eng, sc)));

    rmj_u32 tiny_lens[3] = { 1U, 2U, 3U };
    for (int t = 0; t < 3; ++t) {
        custom_stream_ctx tc = { tiny_lens[t], 0U, 0U };
        sd.user_data = &tc;
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_stream_create(eng, &sd, &sc)));
        vd.clip = sc; vd.looping = false;
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &sv)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 64U, mix)));
        ASSERT_TRUE(!rmj_audio_voice_is_playing(eng, sv));
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_destroy(eng, sc)));
    }

    /* Extreme sample_rate and pitch rejection */
    sd.sample_rate = 100U;
    ASSERT_TRUE(rmj_audio_stream_create(eng, &sd, &sc) == RMJ_ERR_INVALID_ARG);
    sd.sample_rate = 48000U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_stream_create(eng, &sd, &sc)));
    vd.clip = sc; vd.pitch = 128.0f;
    ASSERT_TRUE(rmj_audio_voice_play(eng, &vd, &sv) == RMJ_ERR_INVALID_ARG);
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_destroy(eng, sc)));

    /* WAV stream: data chunk BEFORE fmt chunk, ch_sz == UINT32_MAX, and wav_data_bytes < frame_bytes */
    rmj_u8 wav_rev[44 + 32 * 2];
    memcpy(wav_rev, "RIFF", 4); wr_u32_le(wav_rev + 4, sizeof(wav_rev) - 8U);
    memcpy(wav_rev + 8, "WAVE", 4);
    memcpy(wav_rev + 12, "data", 4); wr_u32_le(wav_rev + 16, 32U * 2U);
    for (int i = 0; i < 32; ++i) wr_u16_le(wav_rev + 20 + i * 2, (rmj_u16)(rmj_i16)12000);
    memcpy(wav_rev + 20 + 64, "fmt ", 4); wr_u32_le(wav_rev + 24 + 64, 16U);
    wr_u16_le(wav_rev + 28 + 64, 1U); wr_u16_le(wav_rev + 30 + 64, 1U);
    wr_u32_le(wav_rev + 32 + 64, 48000U); wr_u32_le(wav_rev + 36 + 64, 96000U);
    wr_u16_le(wav_rev + 40 + 64, 2U); wr_u16_le(wav_rev + 42 + 64, 16U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_stream_open_memory(eng, alloc, wav_rev, sizeof(wav_rev), &rdr, &sc)));
    vd.clip = sc; vd.pitch = 1.0f; vd.looping = false;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &sv)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 128U, mix)));
    ASSERT_TRUE(mix[4] > 0.2f && !rmj_audio_voice_is_playing(eng, sv));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_stream_close(eng, rdr)));

    /* ch_sz == UINT32_MAX must reject immediately without hang/overflow */
    rmj_u8 wav_huge[44];
    memcpy(wav_huge, "RIFF", 4); wr_u32_le(wav_huge + 4, 36U);
    memcpy(wav_huge + 8, "WAVE", 4); memcpy(wav_huge + 12, "JUNK", 4); wr_u32_le(wav_huge + 16, UINT32_MAX);
    memset(wav_huge + 20, 0, 24U);
    ASSERT_TRUE(rmj_audio_stream_open_memory(eng, alloc, wav_huge, sizeof(wav_huge), &rdr, &sc) == RMJ_ERR_CORRUPT_DATA);
    ASSERT_TRUE(rmj_audio_decode_wav(alloc, wav_huge, sizeof(wav_huge), &pcm, &nf, &sr, &ch) == RMJ_ERR_CORRUPT_DATA);

    /* wav_data_bytes < frame_bytes rejected */
    rmj_u8 wav_short[46];
    memcpy(wav_short, "RIFF", 4); wr_u32_le(wav_short + 4, 38U);
    memcpy(wav_short + 8, "WAVE", 4); memcpy(wav_short + 12, "fmt ", 4); wr_u32_le(wav_short + 16, 16U);
    wr_u16_le(wav_short + 20, 1U); wr_u16_le(wav_short + 22, 2U); wr_u32_le(wav_short + 24, 48000U);
    wr_u32_le(wav_short + 28, 192000U); wr_u16_le(wav_short + 32, 4U); wr_u16_le(wav_short + 34, 16U);
    memcpy(wav_short + 36, "data", 4); wr_u32_le(wav_short + 40, 2U); /* < 4 bytes per stereo S16 frame */
    wav_short[44] = 0; wav_short[45] = 0;
    ASSERT_TRUE(rmj_audio_stream_open_memory(eng, alloc, wav_short, sizeof(wav_short), &rdr, &sc) == RMJ_ERR_CORRUPT_DATA);

    rmj_audio_destroy(eng);
    return 0;
}

/* ---- 8. Audit regression tests: HRTF across 8k..192k, LF vs HF ILD, wrap, limiter, cmds ---- */
static int test_audit_hrtf_dsp_and_cmds(const rmj_allocator* alloc) {
    static const rmj_u32 k_srs[] = { 8000U, 48000U, 96000U, 192000U };
    for (rmj_usize si = 0U; si < RMJ_ARRAY_COUNT(k_srs); ++si) {
        rmj_u32 sr = k_srs[si];
        rmj_audio_engine_desc ed = RMJ_DESC_INIT(rmj_audio_engine_desc);
        ed.alloc = alloc; ed.sample_rate = sr; ed.max_block_frames = 512U; ed.enable_hrtf = true;
        rmj_audio_engine* eng = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_create(&ed, &eng)));

        rmj_f32 lf[512], hf[512];
        rmj_f32 hf_hz = (sr == 8000U) ? 3000.0f : 7000.0f;
        for (rmj_u32 i = 0U; i < 512U; ++i) {
            rmj_f32 t = (rmj_f32)i / (rmj_f32)sr;
            lf[i] = 0.4f * sinf(RMJ_TAU * 150.0f * t);
            hf[i] = 0.4f * sinf(RMJ_TAU * hf_hz * t);
        }
        rmj_audio_clip_desc cd = RMJ_DESC_INIT(rmj_audio_clip_desc);
        cd.frame_count = 512U; cd.sample_rate = sr; cd.channels = 1U;
        rmj_audio_clip_h c_lf, c_hf;
        cd.pcm_interleaved = lf; ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_create(eng, &cd, &c_lf)));
        cd.pcm_interleaved = hf; ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_create(eng, &cd, &c_hf)));

        rmj_f32 ll = 0.0f, lr = 0.0f, hl = 0.0f, hr = 0.0f;
        measure_hrtf_response(eng, c_lf, rmj_v3(5.0f, 0.0f, 0.0f), &ll, &lr, NULL, 512U);
        measure_hrtf_response(eng, c_hf, rmj_v3(5.0f, 0.0f, 0.0f), &hl, &hr, NULL, 512U);
        rmj_f32 lf_ild = (ll > 1e-4f) ? (lr / ll) : 1.0f;
        rmj_f32 hf_ild = (hl > 1e-4f) ? (hr / hl) : 1.0f;
        /* Brown-Duda spherical head: LF diffracts around head (small ILD), HF strongly shadowed (large ILD) */
        ASSERT_TRUE(isfinite(lf_ild) && isfinite(hf_ild));
        ASSERT_TRUE(lf_ild > 0.7f && lf_ild < 1.8f);
        ASSERT_TRUE(hf_ild > 2.0f && hf_ild > lf_ild * 1.6f);

        /* Wrap continuity check across az = 350 deg -> 0 deg + live HRTF toggle + quality tier switch */
        if (sr == 48000U) {
            rmj_audio_voice_desc vd = RMJ_DESC_INIT(rmj_audio_voice_desc);
            vd.clip = c_hf; vd.spatial_3d = true; vd.looping = true; vd.gain = 0.5f; vd.pitch = 1.0f;
            vd.atten_model = RMJ_AUDIO_ATTEN_NONE;
            vd.position = rmj_v3(sinf(-10.0f * RMJ_PI / 180.0f) * 4.0f, 0.0f, -cosf(-10.0f * RMJ_PI / 180.0f) * 4.0f);
            rmj_audio_voice_h vo;
            ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &vo)));
            rmj_f32 b0[256 * 2], b1[256 * 2];
            ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 256U, b0)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_set_spatial(eng, vo, rmj_v3(0.0f, 0.0f, -4.0f), rmj_v3(0,0,0), 0.0f)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 256U, b1)));
            ASSERT_TRUE(fabsf(b1[0] - b0[255 * 2]) < 0.65f); /* continuous across wrap seam */

            ASSERT_TRUE(rmj_result_is_ok(rmj_audio_set_hrtf_enabled(eng, false)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 128U, b0)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_audio_set_hrtf_enabled(eng, true)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_set_quality(eng, vo, RMJ_AUDIO_QUALITY_REDUCED)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 128U, b0)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_set_quality(eng, vo, RMJ_AUDIO_QUALITY_VIRTUAL)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 128U, b0)));
            ASSERT_TRUE(rmj_audio_voice_is_virtual(eng, vo));
            ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_set_quality(eng, vo, RMJ_AUDIO_QUALITY_FULL)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 128U, b0)));

            /* cmds: fade_out, set_bus_gain, set_paused, degenerate cmd_set_listener, cue NaN */
            rmj_audio_listener deg = { rmj_v3(0,0,0), rmj_v3(0,1,0), rmj_v3(0,1,0), rmj_v3(0,0,0) };
            ASSERT_TRUE(rmj_audio_cmd_set_listener(eng, &deg) == RMJ_ERR_INVALID_ARG);
            deg.forward = rmj_v3(0,0,0);
            ASSERT_TRUE(rmj_audio_cmd_set_listener(eng, &deg) == RMJ_ERR_INVALID_ARG);

            ASSERT_TRUE(rmj_result_is_ok(rmj_audio_cmd_set_bus_gain(eng, RMJ_AUDIO_MASTER_BUS, 0.5f)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_audio_cmd_set_paused(eng, vo, true)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 64U, b0)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_audio_cmd_set_paused(eng, vo, false)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_audio_cmd_fade_out(eng, vo, 0.001f)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 128U, b0)));
            ASSERT_TRUE(!rmj_audio_voice_is_playing(eng, vo));

            rmj_audio_cue_desc bad_cue = { .clips = { c_hf }, .clip_count = 1U, .pitch_min = NAN };
            ASSERT_TRUE(rmj_audio_cue_play(eng, &bad_cue, &vd, &vo) == RMJ_ERR_INVALID_ARG);

            /* memory_bytes includes pre-delay + freeverb buffers (> 1 MiB across 16 buses) */
            rmj_audio_stats st; rmj_audio_get_stats(eng, &st);
            ASSERT_TRUE(st.memory_bytes > 1024U * 1024U);
        }

        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_destroy(eng, c_lf)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_destroy(eng, c_hf)));
        rmj_audio_destroy(eng);
    }

    /* Soft-knee limiter continuity across over_db = -3, 0, +3 */
    rmj_audio_engine_desc ed = RMJ_DESC_INIT(rmj_audio_engine_desc);
    ed.alloc = alloc; ed.sample_rate = 48000U; ed.max_block_frames = 256U;
    rmj_audio_engine* eng = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_create(&ed, &eng)));
    rmj_audio_limiter_desc ld = { true, -6.0f, 8.0f, 0.1f, 50.0f, 0.0f };
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_set_master_limiter(eng, &ld)));
    rmj_f32 dc[64]; for (int i = 0; i < 64; ++i) dc[i] = 1.0f;
    rmj_audio_clip_desc cd = RMJ_DESC_INIT(rmj_audio_clip_desc);
    cd.pcm_interleaved = dc; cd.frame_count = 64U; cd.sample_rate = 48000U; cd.channels = 1U;
    rmj_audio_clip_h clip; ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_create(eng, &cd, &clip)));
    /* Compensate for equal-power center pan (0.7071) so master bus sees exact -9, -6, -3 dB (over_db = -3, 0, +3) */
    rmj_f32 gains[3] = {
        1.41421356f * powf(10.0f, -9.0f / 20.0f),
        1.41421356f * powf(10.0f, -6.0f / 20.0f),
        1.41421356f * powf(10.0f, -3.0f / 20.0f)
    };
    rmj_f32 lgs[3];
    for (int k = 0; k < 3; ++k) {
        rmj_audio_voice_desc vd = RMJ_DESC_INIT(rmj_audio_voice_desc);
        vd.clip = clip; vd.gain = gains[k]; vd.pitch = 1.0f; vd.looping = true;
        rmj_audio_voice_h vh; ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &vh)));
        rmj_f32 out[256 * 2];
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 256U, out)));
        rmj_audio_stats st; rmj_audio_get_stats(eng, &st);
        lgs[k] = st.last_limiter_gain;
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_stop(eng, vh)));
    }
    ASSERT_TRUE(lgs[0] > 0.999f && lgs[1] < 0.94f && lgs[1] > 0.91f && lgs[2] < 0.76f && lgs[2] > 0.72f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_destroy(eng, clip)));
    rmj_audio_destroy(eng);
    return 0;
}

/* ---- 9. Audit regression tests: device fatal/flap/restart/probe + audio_bridge edge cases ---- */
typedef struct adv_dev_ctx {
    _Atomic rmj_u32 opens;
    _Atomic rmj_u32 closes;
    _Atomic int     mode; /* 0 = normal, 1 = fatal, 2 = flap disconnect */
    _Atomic rmj_u32 flaps;
    rmj_u64         last_open_ns;
    _Atomic rmj_u64 max_flap_gap_ns;
} adv_dev_ctx;

static rmj_result adev_open(void* ud, rmj_u32 sr, rmj_u32 period, void** out_h) {
    (void)sr; (void)period;
    adv_dev_ctx* c = (adv_dev_ctx*)ud;
    rmj_u64 now = rmj_platform_time_ns();
    if (c->last_open_ns != 0ULL && now > c->last_open_ns) {
        rmj_u64 gap = now - c->last_open_ns;
        rmj_u64 prev = atomic_load(&c->max_flap_gap_ns);
        if (gap > prev) atomic_store(&c->max_flap_gap_ns, gap);
    }
    c->last_open_ns = now;
    atomic_fetch_add(&c->opens, 1U);
    *out_h = ud;
    return RMJ_OK;
}
static rmj_result adev_open_fail(void* ud, rmj_u32 sr, rmj_u32 period, void** out_h) {
    (void)ud; (void)sr; (void)period; (void)out_h;
    return RMJ_ERR_IO;
}
static rmj_audio_write_status adev_write(void* ud, void* h, const rmj_f32* pcm, rmj_u32 frames, rmj_u32* out_w) {
    (void)h; (void)pcm;
    adv_dev_ctx* c = (adv_dev_ctx*)ud;
    int m = atomic_load(&c->mode);
    if (m == 1) return RMJ_AUDIO_WRITE_FATAL;
    if (m == 2) {
        atomic_fetch_add(&c->flaps, 1U);
        return RMJ_AUDIO_WRITE_DISCONNECTED;
    }
    *out_w = frames;
    rmj_platform_sleep_ms(1U);
    return RMJ_AUDIO_WRITE_OK;
}
static void adev_close(void* ud, void* h) {
    (void)h;
    atomic_fetch_add(&((adv_dev_ctx*)ud)->closes, 1U);
}

static int test_audit_device_and_bridge(const rmj_allocator* alloc) {
    char name[32];
    ASSERT_TRUE(rmj_audio_device_probe_backend(RMJ_AUDIO_BACKEND_CALLBACK, name, sizeof(name)));
    ASSERT_TRUE(strcmp(name, "callback") == 0);
    (void)rmj_audio_device_probe_backend(RMJ_AUDIO_BACKEND_PIPEWIRE, name, sizeof(name));
    (void)rmj_audio_device_probe_backend(RMJ_AUDIO_BACKEND_ALSA, name, sizeof(name));

    rmj_audio_engine_desc ed = RMJ_DESC_INIT(rmj_audio_engine_desc);
    ed.alloc = alloc; ed.sample_rate = 48000U; ed.max_block_frames = 256U;
    rmj_audio_engine* eng = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_create(&ed, &eng)));

    /* Callback open_fn error propagation */
    rmj_audio_device_desc dd = RMJ_DESC_INIT(rmj_audio_device_desc);
    dd.alloc = alloc; dd.engine = eng; dd.backend = RMJ_AUDIO_BACKEND_CALLBACK;
    dd.callback_backend.open_fn = adev_open_fail;
    dd.callback_backend.write_fn = adev_write;
    rmj_audio_device* dev = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_device_create(&dd, &dev)));
    ASSERT_TRUE(rmj_audio_device_start(dev) == RMJ_ERR_IO);
    rmj_audio_device_destroy(dev);

    /* Close == NULL, recover == NULL, double-start, restart, and WRITE_FATAL stops mixer thread */
    adv_dev_ctx ac; memset(&ac, 0, sizeof(ac));
    dd.period_frames = 128U; dd.ring_capacity_frames = 512U;
    dd.reconnect_initial_ms = 5U; dd.reconnect_max_ms = 25U;
    dd.callback_backend.open_fn = adev_open;
    dd.callback_backend.write_fn = adev_write;
    dd.callback_backend.close_fn = NULL;
    dd.callback_backend.recover_fn = NULL;
    dd.callback_backend.user_data = &ac;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_device_create(&dd, &dev)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_device_start(dev)));
    ASSERT_TRUE(rmj_audio_device_start(dev) == RMJ_ERR_INVALID_STATE);
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_device_stop(dev)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_device_start(dev))); /* clean restart */
    atomic_store(&ac.mode, 1); /* FATAL */
    for (int i = 0; i < 500; ++i) {
        rmj_audio_device_stats ds; rmj_audio_device_get_stats(dev, &ds);
        if (ds.state == RMJ_AUDIO_DEV_FAILED) break;
        rmj_platform_sleep_ms(1U);
    }
    rmj_audio_device_stats ds; rmj_audio_device_get_stats(dev, &ds);
    ASSERT_TRUE(ds.state == RMJ_AUDIO_DEV_FAILED);
    rmj_u64 fm0 = ds.frames_mixed;
    rmj_platform_sleep_ms(20U);
    rmj_audio_device_get_stats(dev, &ds);
    /* Mixer thread must have exited when output hit FATAL (no unbounded overrun spin) */
    ASSERT_TRUE(ds.frames_mixed <= fm0 + 128ULL);
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_device_stop(dev)));
    rmj_audio_device_destroy(dev);

    /* Flapping open-ok/write-disconnect backoff doubles & closes match opens */
    memset(&ac, 0, sizeof(ac));
    atomic_store(&ac.mode, 2);
    dd.callback_backend.close_fn = adev_close;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_device_create(&dd, &dev)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_device_start(dev)));
    for (int i = 0; i < 500 && atomic_load(&ac.flaps) < 4U; ++i) rmj_platform_sleep_ms(2U);
    ASSERT_TRUE(atomic_load(&ac.flaps) >= 4U);
    ASSERT_TRUE(atomic_load(&ac.max_flap_gap_ns) >= 15000000ULL); /* doubled past initial 5 ms */
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_device_stop(dev)));
    ASSERT_TRUE(atomic_load(&ac.closes) == atomic_load(&ac.opens));
    rmj_audio_device_destroy(dev);

    /* audio_bridge edge cases */
    rmj_physics_world_desc pd = RMJ_DESC_INIT(rmj_physics_world_desc);
    pd.alloc = alloc; pd.max_bodies = 8U;
    rmj_physics_world* phys = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&pd, &phys)));
    rmj_phys_body_desc bd = RMJ_DESC_INIT(rmj_phys_body_desc);
    bd.type = RMJ_PHYS_BODY_STATIC;
    bd.shape.type = RMJ_PHYS_SHAPE_BOX;
    bd.shape.leaf.type = RMJ_PHYS_SHAPE_BOX;
    bd.shape.leaf.local_rot = rmj_quat_id();
    bd.shape.leaf.data.box.half_extents = rmj_v3(2.0f, 0.5f, 2.0f);
    bd.position = rmj_v3(0.0f, 5.0f, 0.0f);
    bd.rotation = rmj_quat_id();
    rmj_phys_body_h ceil_b;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(phys, &bd, &ceil_b)));

    rmj_f32 occ = -1.0f;
    rmj_audio_occlusion_desc od = { .sample_count = 5U, .aperture_radius = 0.0f, .default_absorption = 0.0f };
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_occlusion_query(phys, rmj_v3(0, 0, 0), rmj_v3(0, 10, 0), &od, &occ)));
    ASSERT_TRUE(fabsf(occ - 0.85f) < 1e-5f); /* documented: default_absorption = 0 defaults to 0.85 */

    od.sample_count = 1U; od.default_absorption = 0.8f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_occlusion_query(phys, rmj_v3(0, 0, 0), rmj_v3(0, 10, 0), &od, &occ)));
    ASSERT_TRUE(fabsf(occ - 0.8f) < 1e-5f); /* vertical ray + samples=1 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_occlusion_query(phys, rmj_v3(0, 0, 0), rmj_v3(0, 0, 0), &od, &occ)));
    ASSERT_TRUE(occ == 0.0f); /* dist == 0 */

    od.aperture_radius = -1.0f;
    ASSERT_TRUE(rmj_audio_occlusion_query(phys, rmj_v3(0, 0, 0), rmj_v3(0, 10, 0), &od, &occ) == RMJ_ERR_INVALID_ARG);
    od.aperture_radius = 0.35f; od.default_absorption = -0.1f;
    ASSERT_TRUE(rmj_audio_occlusion_query(phys, rmj_v3(0, 0, 0), rmj_v3(0, 10, 0), &od, &occ) == RMJ_ERR_INVALID_ARG);

    rmj_f32 tone[32]; for (int i = 0; i < 32; ++i) tone[i] = 0.3f;
    rmj_audio_clip_desc cd = RMJ_DESC_INIT(rmj_audio_clip_desc);
    cd.pcm_interleaved = tone; cd.frame_count = 32U; cd.sample_rate = 48000U; cd.channels = 1U;
    rmj_audio_clip_h clip; ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_create(eng, &cd, &clip)));
    rmj_audio_voice_desc vd = RMJ_DESC_INIT(rmj_audio_voice_desc);
    vd.clip = clip; vd.spatial_3d = true; vd.gain = 0.5f; vd.pitch = 1.0f;
    rmj_audio_voice_h vh; ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &vh)));
    rmj_f32 sm = NAN;
    ASSERT_TRUE(rmj_audio_bridge_update_voice(eng, phys, vh, rmj_v3(0,0,0), rmj_v3(0,10,0), rmj_v3(0,0,0),
                                              NULL, 0.016f, 10.0f, &sm, false) == RMJ_ERR_INVALID_ARG);
    sm = 0.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_bridge_update_voice(eng, phys, vh, rmj_v3(0,0,0), rmj_v3(0,10,0), rmj_v3(0,0,0),
                                                             NULL, 0.016f, 10.0f, &sm, false)));
    ASSERT_TRUE(sm > 0.05f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_stop(eng, vh)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_destroy(eng, clip)));
    rmj_physics_destroy(phys);
    rmj_audio_destroy(eng);
    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));
    const rmj_allocator* alloc = rmj_memory_default_allocator();

    ASSERT_TRUE(test_ring_buffer(alloc) == 0);
    printf("[PASS] lock-free SPSC stereo f32 PCM ring buffer & concurrent stress\n");

    ASSERT_TRUE(test_codecs_and_streaming(alloc) == 0);
    printf("[PASS] FLAC (16b/24b) & OGG Vorbis decoding, pull-based streaming & resampling\n");

    ASSERT_TRUE(test_hrtf_binaural(alloc) == 0);
    printf("[PASS] analytical Woodworth/Brown-Duda HRTF binaural ILD, front/back & elevation cues\n");

    ASSERT_TRUE(test_device_thread_and_reconnect(alloc) == 0);
    printf("[PASS] audio output thread, backend probe, XRUN recovery & disconnect/reconnect\n");

    ASSERT_TRUE(test_physics_occlusion_bridge(alloc) == 0);
    printf("[PASS] decoupled multi-ray physics occlusion bridge & temporal smoothing\n");

    ASSERT_TRUE(test_many_voice_stress_and_zones(alloc) == 0);
    printf("[PASS] 256-voice (64 active HRTF) stress, reverb zone priority, limiter & SPSC cmds\n");

    ASSERT_TRUE(test_audit_codecs_and_streams(alloc) == 0);
    printf("[PASS] audit regressions: codecs, EOF-boundary/tiny streams, FLAC fuzz & WAV edge cases\n");

    ASSERT_TRUE(test_audit_hrtf_dsp_and_cmds(alloc) == 0);
    printf("[PASS] audit regressions: HRTF 8k..192k LF/HF ILD, wrap, toggle, limiter & cmds\n");

    ASSERT_TRUE(test_audit_device_and_bridge(alloc) == 0);
    printf("[PASS] audit regressions: device fatal/flap/restart/probe & audio_bridge edge cases\n");

    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0ULL);
    ASSERT_TRUE(rmj_memory_validation_errors() == 0ULL);
    rmj_memory_shutdown();
    printf("audio_b4.unit PASS\n");
    return 0;
}
