/* TEST SUITE ONLY — verifies T2.7 upgraded AAA DSP spatial audio engine. */
#include "ramanuj/audio/audio.h"
#include "ramanuj/core/alloc.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

typedef struct fake_stream_ctx { rmj_u32 produced, limit; rmj_f32 value; } fake_stream_ctx;
static rmj_u32 fake_stream_read(void* ud, rmj_f32* out, rmj_u32 frames, rmj_u32 ch, bool loop, bool* eof) {
    fake_stream_ctx* s = (fake_stream_ctx*)ud; (void)loop;
    rmj_u32 n = frames;
    if (s->produced + n > s->limit) { n = s->limit - s->produced; *eof = true; }
    for (rmj_u32 i = 0U; i < n * ch; ++i) out[i] = s->value;
    s->produced += n;
    return n;
}
static void fake_stream_seek0(void* ud) { ((fake_stream_ctx*)ud)->produced = 0U; }

static void wr_u16(rmj_u8* p, rmj_u16 v) { p[0] = (rmj_u8)(v & 0xFFU); p[1] = (rmj_u8)(v >> 8); }
static void wr_u32(rmj_u8* p, rmj_u32 v) {
    p[0] = (rmj_u8)(v & 0xFFU); p[1] = (rmj_u8)((v >> 8) & 0xFFU);
    p[2] = (rmj_u8)((v >> 16) & 0xFFU); p[3] = (rmj_u8)(v >> 24);
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));
    const rmj_allocator* alloc = rmj_memory_default_allocator();

    /* 1) Built-in WAV decoder (16-bit PCM mono) + corrupt rejection */
    rmj_u8 wav[44 + 64 * 2];
    memcpy(wav, "RIFF", 4); wr_u32(wav + 4, sizeof(wav) - 8U);
    memcpy(wav + 8, "WAVE", 4); memcpy(wav + 12, "fmt ", 4); wr_u32(wav + 16, 16U);
    wr_u16(wav + 20, 1U); wr_u16(wav + 22, 1U); wr_u32(wav + 24, 48000U);
    wr_u32(wav + 28, 96000U); wr_u16(wav + 32, 2U); wr_u16(wav + 34, 16U);
    memcpy(wav + 36, "data", 4); wr_u32(wav + 40, 64U * 2U);
    for (int i = 0; i < 64; ++i) wr_u16(wav + 44 + i * 2, (rmj_u16)(int16_t)16384);
    rmj_f32* dec_pcm = NULL; rmj_u32 dec_f = 0U, dec_sr = 0U, dec_ch = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_decode_wav(alloc, wav, sizeof(wav), &dec_pcm, &dec_f, &dec_sr, &dec_ch)));
    ASSERT_TRUE(dec_f == 64U && dec_sr == 48000U && dec_ch == 1U && fabsf(dec_pcm[0] - 0.5f) < 1e-3f);
    wav[0] = 'X';
    rmj_f32* bad_pcm = NULL; rmj_u32 bad_f = 0U, bad_sr = 0U, bad_ch = 0U;
    ASSERT_TRUE(rmj_audio_decode_wav(alloc, wav, sizeof(wav), &bad_pcm, &bad_f, &bad_sr, &bad_ch) == RMJ_ERR_CORRUPT_DATA);
    ASSERT_TRUE(bad_pcm == NULL && bad_f == 0U);

    rmj_audio_engine_desc ed = RMJ_DESC_INIT(rmj_audio_engine_desc);
    ed.sample_rate = 48000U; ed.max_clips = 16U; ed.max_voices = 16U;
    ed.max_active_voices = 4U; ed.max_block_frames = 256U;
    rmj_audio_engine* eng = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_create(&ed, &eng)));

    rmj_audio_clip_desc cd = RMJ_DESC_INIT(rmj_audio_clip_desc);
    cd.pcm_interleaved = dec_pcm; cd.frame_count = dec_f; cd.sample_rate = dec_sr; cd.channels = dec_ch;
    rmj_audio_clip_h clip;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_create(eng, &cd, &clip)));
    rmj_free_aligned(alloc, dec_pcm, sizeof(rmj_f32) * 64U, RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);

    /* 2) Directional cone + ITD panning + Freeverb reverb zone + biquad EQ */
    rmj_audio_reverb_zone_desc rz = {
        .active = true, .center = rmj_v3(0,0,0), .inner_radius = 2.0f, .outer_radius = 10.0f,
        .reverb_mix = 0.65f, .reverb_decay = 0.7f, .reverb_damping = 0.25f, .lowpass_hz = 0.0f
    };
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_set_reverb_zone(eng, 0U, &rz)));

    rmj_audio_voice_desc vd = RMJ_DESC_INIT(rmj_audio_voice_desc);
    vd.clip = clip; vd.bus_id = RMJ_AUDIO_MASTER_BUS; vd.spatial_3d = true; vd.looping = true;
    vd.gain = 0.8f; vd.pitch = 1.0f; vd.position = rmj_v3(4.0f, 0.0f, 0.0f);
    vd.forward = rmj_v3(1.0f, 0.0f, 0.0f); /* facing AWAY from listener at origin */
    vd.cone_inner_rad = 0.3f; vd.cone_outer_rad = 1.0f; vd.cone_outer_gain = 0.2f;
    vd.atten_model = RMJ_AUDIO_ATTEN_NONE; vd.reverb_send = 0.8f;
    rmj_audio_voice_h v1;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &v1)));

    rmj_f32 out[256 * 2];
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 256U, out)));
    /* Cone facing away attenuates right channel cleanly (~0.8 * 0.2 * 1.414 = 0.226) */
    ASSERT_TRUE(fabsf(out[200]) < 1e-3f && out[201] > 0.1f && out[201] < 0.35f);

    /* Freeverb tail persists across multiple blocks after stop */
    for (int i = 0; i < 12; ++i) ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 256U, out)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_stop(eng, v1)));
    rmj_f32 tail_peak = 0.0f;
    for (int i = 0; i < 4; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 256U, out)));
        for (int s = 0; s < 512; ++s) if (fabsf(out[s]) > tail_peak) tail_peak = fabsf(out[s]);
    }
    ASSERT_TRUE(tail_peak > 0.02f);

    /* 3) Lock-free SPSC command queue + fade-out + master limiter */
    rmj_audio_cue_desc cue;
    memset(&cue, 0, sizeof(cue));
    cue.clips[0] = clip; cue.weights[0] = 1.0f; cue.clip_count = 1U;
    cue.pitch_min = 0.9f; cue.pitch_max = 1.1f; cue.gain_min = 1.0f; cue.gain_max = 1.0f;
    vd.spatial_3d = false; vd.gain = 4.0f; vd.fade_in_sec = 0.0f; /* intentionally loud -> limiter engages */
    rmj_audio_voice_h vc;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_cue_play(eng, &cue, &vd, &vc)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 256U, out)));
    rmj_audio_stats st; rmj_audio_get_stats(eng, &st);
    ASSERT_TRUE(st.last_peak_abs <= 1.0f && st.last_limiter_gain < 0.99f);

    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_cmd_set_gain(eng, vc, 0.25f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 256U, out)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_fade_out(eng, vc, 0.002f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 256U, out)));
    ASSERT_TRUE(!rmj_audio_voice_is_playing(eng, vc));

    /* 4) Biquad HPF/LPF & streaming EOF */
    rmj_audio_bus_desc bus_eq = {
        .parent_bus = RMJ_AUDIO_MASTER_BUS, .gain = 1.0f,
        .eq = { RMJ_AUDIO_BIQUAD_HIGHPASS, 2000.0f, 0.7071f, 0.0f }
    };
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_configure_bus(eng, 1U, &bus_eq)));
    vd.bus_id = 1U; vd.gain = 0.5f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &vc)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 256U, out)));
    /* DC through 2 kHz HPF decays strongly by end of block */
    ASSERT_TRUE(fabsf(out[510]) < 0.05f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_cmd_stop(eng, vc)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 64U, out)));
    ASSERT_TRUE(!rmj_audio_voice_is_playing(eng, vc));

    fake_stream_ctx fsc = { 0U, 100U, 0.25f };
    rmj_audio_stream_desc sd = RMJ_DESC_INIT(rmj_audio_stream_desc);
    sd.sample_rate = 48000U; sd.channels = 1U;
    sd.read_fn = fake_stream_read; sd.seek_zero_fn = fake_stream_seek0; sd.user_data = &fsc;
    rmj_audio_clip_h sclip;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_stream_create(eng, &sd, &sclip)));
    vd.clip = sclip; vd.bus_id = RMJ_AUDIO_MASTER_BUS; vd.looping = false;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &vc)));
    /* PA-022: reject concurrent second voice on single-cursor stream */
    rmj_audio_voice_h vc2;
    ASSERT_TRUE(!rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &vc2)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 200U, out)));
    ASSERT_TRUE(!rmj_audio_voice_is_playing(eng, vc) && fsc.produced == 100U);

    /* PA-022: NaN PCM clip samples sanitized; invalid limiter threshold rejected */
    rmj_f32 nan_pcm[8] = { NAN, INFINITY, -INFINITY, 0.25f, 0.0f, 0.0f, 0.0f, 0.0f };
    rmj_audio_clip_desc ncd = RMJ_DESC_INIT(rmj_audio_clip_desc);
    ncd.pcm_interleaved = nan_pcm; ncd.frame_count = 8U; ncd.sample_rate = 48000U; ncd.channels = 1U;
    rmj_audio_clip_h nclip;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_create(eng, &ncd, &nclip)));
    vd.clip = nclip; vd.looping = false; vd.gain = 1.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &vc)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 64U, out)));
    for (int i = 0; i < 128; ++i) ASSERT_TRUE(isfinite(out[i]));
    rmj_audio_limiter_desc bad_lim = { .enabled = true, .threshold_db = 5.0f, .ratio = 4.0f, .attack_ms = 2.0f, .release_ms = 60.0f, .makeup_db = 0.0f };
    ASSERT_TRUE(!rmj_result_is_ok(rmj_audio_set_master_limiter(eng, &bad_lim)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_destroy(eng, nclip)));

    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_destroy(eng, sclip)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_destroy(eng, clip)));
    rmj_audio_destroy(eng);
    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0ULL);
    rmj_memory_shutdown();
    printf("PASS: test_audio (WAV decode, Freeverb stereo reverb+zones, RBJ biquad EQ, limiter, cone+ITD, cues, fades, SPSC cmds, 0 leaks)\n");
    return 0;
}
