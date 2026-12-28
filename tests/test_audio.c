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

typedef struct fake_stream_ctx {
    rmj_u32 produced;
    rmj_u32 limit;
    rmj_f32 value;
} fake_stream_ctx;

static rmj_u32 fake_stream_read(void* ud, rmj_f32* out, rmj_u32 frames,
                                rmj_u32 ch, bool looping, bool* out_eof) {
    fake_stream_ctx* s = (fake_stream_ctx*)ud;
    (void)looping;
    rmj_u32 n = frames;
    if (s->produced + n > s->limit) {
        n = s->limit - s->produced;
        *out_eof = true;
    }
    for (rmj_u32 i = 0U; i < n * ch; ++i) out[i] = s->value;
    s->produced += n;
    return n;
}

static void fake_stream_seek0(void* ud) {
    fake_stream_ctx* s = (fake_stream_ctx*)ud;
    s->produced = 0U;
}

static rmj_u32 g_sink_calls = 0U;
static void test_sink(void* ud, const rmj_f32* stereo, rmj_u32 frames, rmj_u32 sr) {
    (void)ud; (void)stereo;
    if (frames > 0U && sr == 48000U) g_sink_calls++;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));

    rmj_audio_engine_desc ed = RMJ_DESC_INIT(rmj_audio_engine_desc);
    ed.sample_rate = 48000U;
    ed.max_clips = 16U;
    ed.max_voices = 16U;
    ed.max_active_voices = 2U;
    ed.max_block_frames = 256U;
    ed.output_fn = test_sink;
    rmj_audio_engine* eng = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_create(&ed, &eng)));

    /* Bus hierarchy + cycle rejection */
    rmj_audio_bus_desc b1 = { .parent_bus = RMJ_AUDIO_MASTER_BUS, .gain = 1.0f, .reverb_mix = 0.0f, .reverb_decay = 0.5f, .muted = false };
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_configure_bus(eng, 1U, &b1)));
    rmj_audio_bus_desc b2 = { .parent_bus = 1U, .gain = 0.5f, .reverb_mix = 0.0f, .reverb_decay = 0.5f, .muted = false };
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_configure_bus(eng, 2U, &b2)));
    rmj_audio_bus_desc cyc = { .parent_bus = 2U, .gain = 1.0f };
    ASSERT_TRUE(rmj_audio_configure_bus(eng, 1U, &cyc) == RMJ_ERR_INVALID_ARG); /* cycle 1->2->1 rejected */

    /* Attenuation math */
    ASSERT_TRUE(fabsf(rmj_audio_compute_attenuation(RMJ_AUDIO_ATTEN_NONE, 100.0f, 1.0f, 10.0f, 1.0f) - 1.0f) < 1e-5f);
    ASSERT_TRUE(fabsf(rmj_audio_compute_attenuation(RMJ_AUDIO_ATTEN_LINEAR, 5.5f, 1.0f, 10.0f, 1.0f) - 0.5f) < 1e-5f);
    ASSERT_TRUE(rmj_audio_compute_attenuation(RMJ_AUDIO_ATTEN_LINEAR, 12.0f, 1.0f, 10.0f, 1.0f) == 0.0f);
    ASSERT_TRUE(rmj_audio_compute_attenuation(RMJ_AUDIO_ATTEN_INVERSE, 10.0f, 1.0f, 100.0f, 1.0f) < 0.2f);
    ASSERT_TRUE(rmj_audio_compute_attenuation(RMJ_AUDIO_ATTEN_EXPONENTIAL, 4.0f, 1.0f, 100.0f, 2.0f) < 0.1f);

    /* Constant DC mono clip for exact pan/bus/occlusion checks */
    rmj_f32 dc[256];
    for (int i = 0; i < 256; ++i) dc[i] = 0.5f;
    rmj_audio_clip_desc cd = RMJ_DESC_INIT(rmj_audio_clip_desc);
    cd.pcm_interleaved = dc; cd.frame_count = 256U; cd.sample_rate = 48000U; cd.channels = 1U;
    rmj_audio_clip_h clip = RMJ_AUDIO_CLIP_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_create(eng, &cd, &clip)));

    /* Right-side 3D panning (+X) -> R >> L */
    rmj_audio_voice_desc vd = RMJ_DESC_INIT(rmj_audio_voice_desc);
    vd.clip = clip; vd.bus_id = 2U; vd.spatial_3d = true; vd.looping = true;
    vd.gain = 1.0f; vd.pitch = 1.0f; vd.priority = 10.0f;
    vd.position = rmj_v3(5.0f, 0.0f, 0.0f);
    vd.atten_model = RMJ_AUDIO_ATTEN_NONE;
    rmj_audio_voice_h vr = RMJ_AUDIO_VOICE_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &vr)));
    /* Ref-count guard: cannot destroy clip while playing */
    ASSERT_TRUE(rmj_audio_clip_destroy(eng, clip) == RMJ_ERR_INVALID_STATE);

    rmj_f32 out[256 * 2];
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 256U, out)));
    ASSERT_TRUE(fabsf(out[10]) < 1e-4f);       /* hard left silent */
    ASSERT_TRUE(out[11] > 0.3f && out[11] < 0.4f); /* ~0.5 * bus2(0.5) * sqrt(2) = 0.3535 */
    ASSERT_TRUE(g_sink_calls == 1U);

    /* Bus mute silences child bus */
    b1.muted = true;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_configure_bus(eng, 1U, &b1)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 256U, out)));
    ASSERT_TRUE(fabsf(out[11]) < 1e-6f);
    b1.muted = false;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_configure_bus(eng, 1U, &b1)));

    /* Priority virtualization: max_active_voices == 2; play 2 higher-priority voices -> vr virtualized */
    vd.priority = 20.0f; vd.bus_id = RMJ_AUDIO_MASTER_BUS;
    rmj_audio_voice_h vh1, vh2;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &vh1)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &vh2)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 64U, out)));
    ASSERT_TRUE(rmj_audio_voice_is_virtual(eng, vr));
    ASSERT_TRUE(!rmj_audio_voice_is_virtual(eng, vh1) && !rmj_audio_voice_is_virtual(eng, vh2));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_stop(eng, vr)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_stop(eng, vh1)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_stop(eng, vh2)));

    /* Occlusion low-pass test (sine-like alternating impulse) */
    rmj_f32 hi[256];
    for (int i = 0; i < 256; ++i) hi[i] = (i & 1) ? 0.5f : -0.5f;
    rmj_audio_clip_desc cd_hi = RMJ_DESC_INIT(rmj_audio_clip_desc);
    cd_hi.pcm_interleaved = hi; cd_hi.frame_count = 256U; cd_hi.sample_rate = 48000U; cd_hi.channels = 1U;
    rmj_audio_clip_h c_hi;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_create(eng, &cd_hi, &c_hi)));
    vd.clip = c_hi; vd.spatial_3d = false; vd.occlusion = 0.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &vh1)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 128U, out)));
    rmj_f32 dry_peak = 0.0f;
    for (int i = 0; i < 256; ++i) if (fabsf(out[i]) > dry_peak) dry_peak = fabsf(out[i]);
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_set_spatial(eng, vh1, rmj_v3(0,0,0), rmj_v3(0,0,0), 1.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 128U, out)));
    rmj_f32 occ_peak = 0.0f;
    for (int i = 64; i < 256; ++i) if (fabsf(out[i]) > occ_peak) occ_peak = fabsf(out[i]);
    ASSERT_TRUE(occ_peak < dry_peak * 0.35f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_stop(eng, vh1)));

    /* Reverb tail persists across blocks even after voice stops! */
    rmj_audio_bus_desc rv_bus = { .parent_bus = RMJ_AUDIO_MASTER_BUS, .gain = 1.0f, .reverb_mix = 0.6f, .reverb_decay = 0.5f, .muted = false };
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_configure_bus(eng, 3U, &rv_bus)));
    vd.clip = clip; vd.bus_id = 3U; vd.reverb_send = 1.0f; vd.occlusion = 0.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &vh1)));
    for (int b = 0; b < 8; ++b) ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 256U, out)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_stop(eng, vh1)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 256U, out)));
    rmj_f32 tail_peak = 0.0f;
    for (int i = 0; i < 512; ++i) if (fabsf(out[i]) > tail_peak) tail_peak = fabsf(out[i]);
    ASSERT_TRUE(tail_peak > 0.05f);

    /* Streaming clip callback + auto-stop on EOF */
    fake_stream_ctx fsc = { 0U, 100U, 0.25f };
    rmj_audio_stream_desc sd = RMJ_DESC_INIT(rmj_audio_stream_desc);
    sd.sample_rate = 48000U; sd.channels = 1U;
    sd.read_fn = fake_stream_read; sd.seek_zero_fn = fake_stream_seek0; sd.user_data = &fsc;
    rmj_audio_clip_h sclip;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_stream_create(eng, &sd, &sclip)));
    vd.clip = sclip; vd.bus_id = RMJ_AUDIO_MASTER_BUS; vd.looping = false; vd.reverb_send = 0.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_voice_play(eng, &vd, &vh2)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(eng, 200U, out)));
    ASSERT_TRUE(!rmj_audio_voice_is_playing(eng, vh2)); /* ended cleanly at EOF */
    ASSERT_TRUE(fsc.produced == 100U);

    /* Stale handles + clean destroy */
    ASSERT_TRUE(rmj_audio_voice_set_gain(eng, vh2, 0.5f) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_destroy(eng, sclip)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_destroy(eng, c_hi)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_destroy(eng, clip)));
    ASSERT_TRUE(rmj_audio_clip_destroy(eng, clip) == RMJ_ERR_STALE_HANDLE);

    rmj_audio_destroy(eng);
    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0ULL);
    rmj_memory_shutdown();
    printf("PASS: test_audio (3D pan, attenuation, bus cycle/mute, virtualization, occlusion, reverb tail, streaming, 0 leaks)\n");
    return 0;
}
