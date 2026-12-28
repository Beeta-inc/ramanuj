#include "ramanuj/audio/audio.h"

#include <math.h>
#include <string.h>

#define RMJ_AUDIO_STREAM_BUF_FRAMES 256U
#define RMJ_AUDIO_REVERB_DELAY_L    1559U
#define RMJ_AUDIO_REVERB_DELAY_R    1613U

typedef struct audio_clip_slot {
    bool                          active;
    bool                          is_stream;
    rmj_handle                    handle;
    rmj_u32                       sample_rate;
    rmj_u32                       channels;
    rmj_u32                       frame_count;
    rmj_f32*                      pcm; /* Resident clip samples (interleaved) */
    rmj_audio_stream_read_fn      stream_read;
    rmj_audio_stream_seek_zero_fn stream_seek_zero;
    void*                         stream_ud;
    rmj_u32                       ref_count;
} audio_clip_slot;

typedef struct audio_bus_state {
    rmj_u32  parent_bus;
    rmj_f32  gain;
    rmj_f32  reverb_mix;
    rmj_f32  reverb_decay;
    bool     muted;
    rmj_f32* rev_buf_l;
    rmj_f32* rev_buf_r;
    rmj_u32  rev_cursor_l;
    rmj_u32  rev_cursor_r;
    rmj_f32* scratch_dry; /* 2 * max_block_frames */
    rmj_f32* scratch_wet; /* 2 * max_block_frames */
} audio_bus_state;

typedef struct audio_voice_slot {
    bool                        active;
    bool                        paused;
    bool                        virtualized;
    bool                        stream_eof;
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
    rmj_audio_attenuation_model atten_model;
    rmj_f32                     min_distance;
    rmj_f32                     max_distance;
    rmj_f32                     rolloff;
    rmj_f32                     occlusion;
    rmj_f32                     reverb_send;
    rmj_f32                     doppler_scale;
    rmj_audio_quality_tier      quality_tier;
    rmj_f64                     cursor_frame;
    rmj_f32                     lp_l;
    rmj_f32                     lp_r;
    /* Small per-voice ring/chunk buffer for streaming sources */
    rmj_f32                     stream_buf[RMJ_AUDIO_STREAM_BUF_FRAMES * 2U];
    rmj_u32                     stream_buf_pos;
    rmj_u32                     stream_buf_len;
} audio_voice_slot;

typedef struct voice_rank_item {
    rmj_u32 slot_idx;
    rmj_f32 score;
} voice_rank_item;

struct rmj_audio_engine {
    const rmj_allocator* alloc;
    rmj_u32              sample_rate;
    rmj_u32              max_clips;
    rmj_u32              max_voices;
    rmj_u32              max_active_voices;
    rmj_u32              max_block_frames;
    rmj_audio_output_fn  output_fn;
    void*                output_user_data;

    rmj_audio_listener   listener;
    rmj_vec3             listener_right;

    rmj_handle_pool      clip_handles;
    audio_clip_slot*     clips;
    rmj_handle_pool      voice_handles;
    audio_voice_slot*    voices;
    voice_rank_item*     rank_scratch;
    rmj_f32*             mix_out_scratch;

    audio_bus_state      buses[RMJ_AUDIO_MAX_BUSES];
    rmj_u32              bus_topo_order[RMJ_AUDIO_MAX_BUSES];
    rmj_audio_stats      stats;
};

static bool v3_finite(rmj_vec3 v) { return isfinite(v.x) && isfinite(v.y) && isfinite(v.z); }

static void rebuild_bus_topo(rmj_audio_engine* eng) {
    /* Leaf-to-root order (higher depth first, master 0 last) so child buses mix into parents */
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

rmj_f32 rmj_audio_compute_attenuation(rmj_audio_attenuation_model model,
                                      rmj_f32 distance,
                                      rmj_f32 min_distance,
                                      rmj_f32 max_distance,
                                      rmj_f32 rolloff) {
    if (!isfinite(distance) || distance < 0.0f) distance = 0.0f;
    if (!isfinite(min_distance) || min_distance < 0.0f) min_distance = 0.0f;
    if (!isfinite(max_distance) || max_distance < min_distance) max_distance = min_distance + 1.0f;
    if (!isfinite(rolloff) || rolloff < 0.0f) rolloff = 1.0f;
    if (model == RMJ_AUDIO_ATTEN_NONE) return 1.0f;
    if (distance <= min_distance) return 1.0f;

    switch (model) {
        case RMJ_AUDIO_ATTEN_LINEAR: {
            rmj_f32 span = max_distance - min_distance;
            if (span <= 1e-6f) return 0.0f;
            rmj_f32 g = 1.0f - rolloff * ((distance - min_distance) / span);
            return (g < 0.0f) ? 0.0f : ((g > 1.0f) ? 1.0f : g);
        }
        case RMJ_AUDIO_ATTEN_INVERSE: {
            rmj_f32 d = (distance > max_distance) ? max_distance : distance;
            rmj_f32 denom = min_distance + rolloff * (d - min_distance);
            if (denom <= 1e-6f) return 1.0f;
            rmj_f32 ref = (min_distance > 1e-6f) ? min_distance : 1.0f;
            rmj_f32 g = ref / denom;
            return (g > 1.0f) ? 1.0f : g;
        }
        case RMJ_AUDIO_ATTEN_EXPONENTIAL: {
            rmj_f32 ref = (min_distance > 1e-6f) ? min_distance : 1.0f;
            rmj_f32 d = (distance > max_distance) ? max_distance : distance;
            rmj_f32 g = powf(d / ref, -rolloff);
            if (!isfinite(g)) return 0.0f;
            return (g > 1.0f) ? 1.0f : g;
        }
        default:
            return 1.0f;
    }
}

static void free_clip_pcm(rmj_audio_engine* eng, audio_clip_slot* c) {
    if (c->pcm && c->frame_count > 0U && c->channels > 0U) {
        rmj_usize bytes = (rmj_usize)c->frame_count * (rmj_usize)c->channels * sizeof(rmj_f32);
        rmj_free_aligned(eng->alloc, c->pcm, bytes, RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);
        c->pcm = NULL;
    }
    c->frame_count = 0U;
}

void rmj_audio_destroy(rmj_audio_engine* eng) {
    if (!eng) return;
    const rmj_allocator* a = eng->alloc;
    if (eng->clips) {
        for (rmj_u32 i = 0U; i < eng->max_clips; ++i) {
            if (eng->clips[i].active) free_clip_pcm(eng, &eng->clips[i]);
        }
        rmj_free_aligned(a, eng->clips, sizeof(audio_clip_slot) * (rmj_usize)eng->max_clips,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    }
    if (eng->voices) {
        rmj_free_aligned(a, eng->voices, sizeof(audio_voice_slot) * (rmj_usize)eng->max_voices,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    }
    if (eng->rank_scratch) {
        rmj_free_aligned(a, eng->rank_scratch, sizeof(voice_rank_item) * (rmj_usize)eng->max_voices,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    }
    if (eng->mix_out_scratch) {
        rmj_free_aligned(a, eng->mix_out_scratch, sizeof(rmj_f32) * 2U * (rmj_usize)eng->max_block_frames,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    }
    for (rmj_u32 b = 0U; b < RMJ_AUDIO_MAX_BUSES; ++b) {
        if (eng->buses[b].rev_buf_l) {
            rmj_free_aligned(a, eng->buses[b].rev_buf_l, sizeof(rmj_f32) * RMJ_AUDIO_REVERB_DELAY_L,
                             RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        }
        if (eng->buses[b].rev_buf_r) {
            rmj_free_aligned(a, eng->buses[b].rev_buf_r, sizeof(rmj_f32) * RMJ_AUDIO_REVERB_DELAY_R,
                             RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        }
        if (eng->buses[b].scratch_dry) {
            rmj_free_aligned(a, eng->buses[b].scratch_dry, sizeof(rmj_f32) * 2U * (rmj_usize)eng->max_block_frames,
                             RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        }
        if (eng->buses[b].scratch_wet) {
            rmj_free_aligned(a, eng->buses[b].scratch_wet, sizeof(rmj_f32) * 2U * (rmj_usize)eng->max_block_frames,
                             RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        }
    }
    rmj_handle_pool_destroy(&eng->clip_handles);
    rmj_handle_pool_destroy(&eng->voice_handles);
    rmj_free_aligned(a, eng, sizeof(*eng), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
}

rmj_result rmj_audio_create(const rmj_audio_engine_desc* desc, rmj_audio_engine** out_eng) {
    if (!desc || !out_eng || desc->struct_size < sizeof(rmj_audio_engine_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_eng = NULL;
    rmj_u32 sr = desc->sample_rate ? desc->sample_rate : 48000U;
    rmj_u32 mc = desc->max_clips ? desc->max_clips : 128U;
    rmj_u32 mv = desc->max_voices ? desc->max_voices : 128U;
    rmj_u32 ma = desc->max_active_voices ? desc->max_active_voices : 32U;
    rmj_u32 mb = desc->max_block_frames ? desc->max_block_frames : 1024U;
    if (sr < 8000U || sr > 192000U || mc > 65536U || mv > 65536U || mb > 65536U) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (ma > mv) ma = mv;

    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_audio_engine* eng = (rmj_audio_engine*)rmj_alloc_aligned(
        a, sizeof(*eng), _Alignof(rmj_audio_engine), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    if (!eng) return RMJ_ERR_OUT_OF_MEMORY;
    memset(eng, 0, sizeof(*eng));
    eng->alloc = a;
    eng->sample_rate = sr;
    eng->max_clips = mc;
    eng->max_voices = mv;
    eng->max_active_voices = ma;
    eng->max_block_frames = mb;
    eng->output_fn = desc->output_fn;
    eng->output_user_data = desc->output_user_data;

    eng->listener.position = rmj_v3(0.0f, 0.0f, 0.0f);
    eng->listener.forward = rmj_v3(0.0f, 0.0f, -1.0f);
    eng->listener.up = rmj_v3(0.0f, 1.0f, 0.0f);
    eng->listener.velocity = rmj_v3(0.0f, 0.0f, 0.0f);
    eng->listener_right = rmj_v3(1.0f, 0.0f, 0.0f);

    rmj_usize cb = 0U, vb = 0U, rb = 0U, ob = 0U;
    if (!rmj_mul_size_checked((rmj_usize)mc, sizeof(audio_clip_slot), &cb) ||
        !rmj_mul_size_checked((rmj_usize)mv, sizeof(audio_voice_slot), &vb) ||
        !rmj_mul_size_checked((rmj_usize)mv, sizeof(voice_rank_item), &rb) ||
        !rmj_mul_size_checked((rmj_usize)mb * 2U, sizeof(rmj_f32), &ob)) {
        rmj_audio_destroy(eng);
        return RMJ_ERR_CAPACITY;
    }

    eng->clips = (audio_clip_slot*)rmj_alloc_aligned(a, cb, _Alignof(audio_clip_slot), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    eng->voices = (audio_voice_slot*)rmj_alloc_aligned(a, vb, _Alignof(audio_voice_slot), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    eng->rank_scratch = (voice_rank_item*)rmj_alloc_aligned(a, rb, _Alignof(voice_rank_item), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    eng->mix_out_scratch = (rmj_f32*)rmj_alloc_aligned(a, ob, _Alignof(rmj_f32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    if (!eng->clips || !eng->voices || !eng->rank_scratch || !eng->mix_out_scratch) {
        rmj_audio_destroy(eng);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(eng->clips, 0, cb);
    memset(eng->voices, 0, vb);
    memset(eng->rank_scratch, 0, rb);
    memset(eng->mix_out_scratch, 0, ob);

    for (rmj_u32 b = 0U; b < RMJ_AUDIO_MAX_BUSES; ++b) {
        audio_bus_state* bs = &eng->buses[b];
        bs->parent_bus = RMJ_AUDIO_MASTER_BUS;
        bs->gain = 1.0f;
        bs->reverb_mix = 0.0f;
        bs->reverb_decay = 0.45f;
        bs->muted = false;
        bs->rev_buf_l = (rmj_f32*)rmj_alloc_aligned(a, sizeof(rmj_f32) * RMJ_AUDIO_REVERB_DELAY_L, _Alignof(rmj_f32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        bs->rev_buf_r = (rmj_f32*)rmj_alloc_aligned(a, sizeof(rmj_f32) * RMJ_AUDIO_REVERB_DELAY_R, _Alignof(rmj_f32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        bs->scratch_dry = (rmj_f32*)rmj_alloc_aligned(a, ob, _Alignof(rmj_f32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        bs->scratch_wet = (rmj_f32*)rmj_alloc_aligned(a, ob, _Alignof(rmj_f32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
        if (!bs->rev_buf_l || !bs->rev_buf_r || !bs->scratch_dry || !bs->scratch_wet) {
            rmj_audio_destroy(eng);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        memset(bs->rev_buf_l, 0, sizeof(rmj_f32) * RMJ_AUDIO_REVERB_DELAY_L);
        memset(bs->rev_buf_r, 0, sizeof(rmj_f32) * RMJ_AUDIO_REVERB_DELAY_R);
        memset(bs->scratch_dry, 0, ob);
        memset(bs->scratch_wet, 0, ob);
    }
    rebuild_bus_topo(eng);

    rmj_handle_pool_desc hpd = RMJ_DESC_INIT(rmj_handle_pool_desc);
    hpd.alloc = a; hpd.initial_capacity = mc; hpd.tag = RMJ_MEM_AUDIO;
    rmj_result hr = rmj_handle_pool_init(&eng->clip_handles, &hpd);
    if (!rmj_result_is_ok(hr)) { rmj_audio_destroy(eng); return hr; }
    hpd.initial_capacity = mv;
    hr = rmj_handle_pool_init(&eng->voice_handles, &hpd);
    if (!rmj_result_is_ok(hr)) { rmj_audio_destroy(eng); return hr; }

    *out_eng = eng;
    return RMJ_OK;
}

rmj_result rmj_audio_set_listener(rmj_audio_engine* eng, const rmj_audio_listener* listener) {
    if (!eng || !listener || !v3_finite(listener->position) || !v3_finite(listener->forward) ||
        !v3_finite(listener->up) || !v3_finite(listener->velocity)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (rmj_v3_len_sq(listener->forward) < 1e-8f || rmj_v3_len_sq(listener->up) < 1e-8f) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_vec3 fwd = rmj_v3_norm(listener->forward);
    rmj_vec3 right = rmj_v3_cross(fwd, rmj_v3_norm(listener->up));
    if (rmj_v3_len_sq(right) < 1e-8f) return RMJ_ERR_INVALID_ARG;
    eng->listener = *listener;
    eng->listener.forward = fwd;
    eng->listener_right = rmj_v3_norm(right);
    return RMJ_OK;
}

rmj_result rmj_audio_configure_bus(rmj_audio_engine* eng, rmj_u32 bus_id, const rmj_audio_bus_desc* desc) {
    if (!eng || !desc || bus_id >= RMJ_AUDIO_MAX_BUSES ||
        !isfinite(desc->gain) || desc->gain < 0.0f ||
        !isfinite(desc->reverb_mix) || desc->reverb_mix < 0.0f || desc->reverb_mix > 1.0f ||
        !isfinite(desc->reverb_decay) || desc->reverb_decay < 0.0f || desc->reverb_decay > 0.95f) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_u32 parent = (bus_id == RMJ_AUDIO_MASTER_BUS) ? RMJ_AUDIO_MASTER_BUS : desc->parent_bus;
    if (parent >= RMJ_AUDIO_MAX_BUSES) return RMJ_ERR_INVALID_ARG;
    if (bus_id != RMJ_AUDIO_MASTER_BUS) {
        if (parent == bus_id) return RMJ_ERR_INVALID_ARG;
        rmj_u32 cur = parent;
        for (rmj_u32 steps = 0U; steps < RMJ_AUDIO_MAX_BUSES; ++steps) {
            if (cur == bus_id) return RMJ_ERR_INVALID_ARG; /* cycle */
            if (cur == RMJ_AUDIO_MASTER_BUS) break;
            cur = eng->buses[cur].parent_bus;
        }
    }
    audio_bus_state* bs = &eng->buses[bus_id];
    bs->parent_bus = parent;
    bs->gain = desc->gain;
    bs->reverb_mix = desc->reverb_mix;
    bs->reverb_decay = desc->reverb_decay;
    bs->muted = desc->muted;
    rebuild_bus_topo(eng);
    return RMJ_OK;
}

rmj_result rmj_audio_clip_create(rmj_audio_engine* eng, const rmj_audio_clip_desc* desc, rmj_audio_clip_h* out_clip) {
    if (!eng || !desc || !out_clip || desc->struct_size < sizeof(rmj_audio_clip_desc) ||
        !desc->pcm_interleaved || desc->frame_count == 0U || desc->sample_rate == 0U ||
        (desc->channels != 1U && desc->channels != 2U)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_clip = RMJ_AUDIO_CLIP_INVALID;
    rmj_usize samples = 0U, bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)desc->frame_count, (rmj_usize)desc->channels, &samples) ||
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
    if (!pcm) {
        (void)rmj_handle_pool_free(&eng->clip_handles, h);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memcpy(pcm, desc->pcm_interleaved, bytes);

    audio_clip_slot* c = &eng->clips[h.index];
    memset(c, 0, sizeof(*c));
    c->active = true;
    c->is_stream = false;
    c->handle = h;
    c->sample_rate = desc->sample_rate;
    c->channels = desc->channels;
    c->frame_count = desc->frame_count;
    c->pcm = pcm;
    out_clip->handle = h;
    return RMJ_OK;
}

rmj_result rmj_audio_stream_create(rmj_audio_engine* eng, const rmj_audio_stream_desc* desc, rmj_audio_clip_h* out_clip) {
    if (!eng || !desc || !out_clip || desc->struct_size < sizeof(rmj_audio_stream_desc) ||
        !desc->read_fn || desc->sample_rate == 0U || (desc->channels != 1U && desc->channels != 2U)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_clip = RMJ_AUDIO_CLIP_INVALID;
    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&eng->clip_handles, &h);
    if (!rmj_result_is_ok(r) || h.index >= eng->max_clips) {
        if (rmj_result_is_ok(r)) (void)rmj_handle_pool_free(&eng->clip_handles, h);
        return rmj_result_is_ok(r) ? RMJ_ERR_CAPACITY : r;
    }
    audio_clip_slot* c = &eng->clips[h.index];
    memset(c, 0, sizeof(*c));
    c->active = true;
    c->is_stream = true;
    c->handle = h;
    c->sample_rate = desc->sample_rate;
    c->channels = desc->channels;
    c->stream_read = desc->read_fn;
    c->stream_seek_zero = desc->seek_zero_fn;
    c->stream_ud = desc->user_data;
    out_clip->handle = h;
    return RMJ_OK;
}

rmj_result rmj_audio_clip_destroy(rmj_audio_engine* eng, rmj_audio_clip_h clip) {
    if (!eng) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&eng->clip_handles, clip.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    audio_clip_slot* c = &eng->clips[clip.handle.index];
    if (c->ref_count > 0U) return RMJ_ERR_INVALID_STATE;
    free_clip_pcm(eng, c);
    c->active = false;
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

rmj_result rmj_audio_voice_play(rmj_audio_engine* eng, const rmj_audio_voice_desc* desc, rmj_audio_voice_h* out_voice) {
    if (!eng || !desc || !out_voice || desc->struct_size < sizeof(rmj_audio_voice_desc) ||
        desc->bus_id >= RMJ_AUDIO_MAX_BUSES ||
        (rmj_u32)desc->atten_model > RMJ_AUDIO_ATTEN_EXPONENTIAL ||
        (rmj_u32)desc->quality_tier > RMJ_AUDIO_QUALITY_VIRTUAL ||
        !isfinite(desc->gain) || desc->gain < 0.0f ||
        !isfinite(desc->pitch) || desc->pitch < 0.0f ||
        !isfinite(desc->priority) ||
        !v3_finite(desc->position) || !v3_finite(desc->velocity) ||
        !isfinite(desc->min_distance) || desc->min_distance < 0.0f ||
        !isfinite(desc->max_distance) || desc->max_distance < 0.0f ||
        !isfinite(desc->rolloff) || desc->rolloff < 0.0f ||
        !isfinite(desc->occlusion) || desc->occlusion < 0.0f || desc->occlusion > 1.0f ||
        !isfinite(desc->reverb_send) || desc->reverb_send < 0.0f || desc->reverb_send > 1.0f ||
        !isfinite(desc->doppler_scale) || desc->doppler_scale < 0.0f || desc->doppler_scale > 4.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_voice = RMJ_AUDIO_VOICE_INVALID;
    rmj_result cr = rmj_handle_pool_validate(&eng->clip_handles, desc->clip.handle);
    if (!rmj_result_is_ok(cr)) return cr;

    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&eng->voice_handles, &h);
    if (!rmj_result_is_ok(r) || h.index >= eng->max_voices) {
        if (rmj_result_is_ok(r)) (void)rmj_handle_pool_free(&eng->voice_handles, h);
        return rmj_result_is_ok(r) ? RMJ_ERR_CAPACITY : r;
    }

    audio_clip_slot* c = &eng->clips[desc->clip.handle.index];
    c->ref_count++;
    if (c->is_stream && c->stream_seek_zero) c->stream_seek_zero(c->stream_ud);

    audio_voice_slot* v = &eng->voices[h.index];
    memset(v, 0, sizeof(*v));
    v->active = true;
    v->handle = h;
    v->clip_index = desc->clip.handle.index;
    v->bus_id = desc->bus_id;
    v->spatial_3d = desc->spatial_3d;
    v->looping = desc->looping;
    v->gain = desc->gain;
    v->pitch = (desc->pitch > 0.0f) ? desc->pitch : 1.0f;
    v->priority = desc->priority;
    v->position = desc->position;
    v->velocity = desc->velocity;
    v->atten_model = desc->atten_model;
    v->min_distance = desc->min_distance;
    v->max_distance = (desc->max_distance > desc->min_distance) ? desc->max_distance : (desc->min_distance + 1.0f);
    v->rolloff = (desc->rolloff > 0.0f) ? desc->rolloff : 1.0f;
    v->occlusion = desc->occlusion;
    v->reverb_send = desc->reverb_send;
    v->doppler_scale = desc->doppler_scale;
    v->quality_tier = desc->quality_tier;
    out_voice->handle = h;
    return RMJ_OK;
}

rmj_result rmj_audio_voice_stop(rmj_audio_engine* eng, rmj_audio_voice_h voice) {
    if (!eng) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&eng->voice_handles, voice.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    voice_release(eng, &eng->voices[voice.handle.index]);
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
                                       rmj_vec3 position, rmj_vec3 velocity, rmj_f32 occlusion) {
    if (!eng || !v3_finite(position) || !v3_finite(velocity) ||
        !isfinite(occlusion) || occlusion < 0.0f || occlusion > 1.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_result vr = rmj_handle_pool_validate(&eng->voice_handles, voice.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    audio_voice_slot* v = &eng->voices[voice.handle.index];
    v->position = position;
    v->velocity = velocity;
    v->occlusion = occlusion;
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
    if (!eng) return false;
    return rmj_result_is_ok(rmj_handle_pool_validate(&eng->voice_handles, voice.handle));
}

bool rmj_audio_voice_is_virtual(const rmj_audio_engine* eng, rmj_audio_voice_h voice) {
    if (!eng || !rmj_result_is_ok(rmj_handle_pool_validate(&eng->voice_handles, voice.handle))) return false;
    return eng->voices[voice.handle.index].virtualized;
}

static bool sample_resident_clip(const audio_clip_slot* c, rmj_f64 frame_pos, bool looping,
                                 rmj_f32* out_l, rmj_f32* out_r) {
    if (c->frame_count == 0U) { *out_l = *out_r = 0.0f; return false; }
    rmj_f64 fc = (rmj_f64)c->frame_count;
    if (looping) {
        frame_pos = fmod(frame_pos, fc);
        if (frame_pos < 0.0) frame_pos += fc;
    } else if (frame_pos >= fc) {
        *out_l = *out_r = 0.0f;
        return false;
    }
    rmj_u32 i0 = (rmj_u32)frame_pos;
    if (i0 >= c->frame_count) i0 = c->frame_count - 1U;
    rmj_u32 i1 = i0 + 1U;
    if (i1 >= c->frame_count) i1 = looping ? 0U : i0;
    rmj_f32 t = (rmj_f32)(frame_pos - (rmj_f64)i0);
    if (c->channels == 1U) {
        rmj_f32 s = c->pcm[i0] + (c->pcm[i1] - c->pcm[i0]) * t;
        *out_l = *out_r = s;
    } else {
        rmj_f32 l0 = c->pcm[i0 * 2U], r0 = c->pcm[i0 * 2U + 1U];
        rmj_f32 l1 = c->pcm[i1 * 2U], r1 = c->pcm[i1 * 2U + 1U];
        *out_l = l0 + (l1 - l0) * t;
        *out_r = r0 + (r1 - r0) * t;
    }
    return true;
}

static bool sample_stream_voice(audio_voice_slot* v, const audio_clip_slot* c,
                                rmj_f32* out_l, rmj_f32* out_r) {
    if (v->stream_buf_pos >= v->stream_buf_len) {
        if (v->stream_eof && !v->looping) return false;
        bool eof = false;
        rmj_u32 got = c->stream_read(c->stream_ud, v->stream_buf, RMJ_AUDIO_STREAM_BUF_FRAMES,
                                     c->channels, v->looping, &eof);
        v->stream_buf_pos = 0U;
        v->stream_buf_len = got;
        v->stream_eof = eof;
        if (got == 0U) return false;
    }
    rmj_u32 p = v->stream_buf_pos++;
    if (c->channels == 1U) {
        *out_l = *out_r = v->stream_buf[p];
    } else {
        *out_l = v->stream_buf[p * 2U];
        *out_r = v->stream_buf[p * 2U + 1U];
    }
    return true;
}

rmj_result rmj_audio_mix_block(rmj_audio_engine* eng, rmj_u32 frame_count, rmj_f32* out_stereo_interleaved) {
    if (!eng || frame_count == 0U || frame_count > eng->max_block_frames) {
        return RMJ_ERR_INVALID_ARG;
    }

    rmj_usize floats = (rmj_usize)frame_count * 2U;
    for (rmj_u32 b = 0U; b < RMJ_AUDIO_MAX_BUSES; ++b) {
        memset(eng->buses[b].scratch_dry, 0, sizeof(rmj_f32) * floats);
        memset(eng->buses[b].scratch_wet, 0, sizeof(rmj_f32) * floats);
    }

    /* 1) Score live unpaused voices to enforce max_active_voices priority virtualization */
    rmj_u32 rank_n = 0U;
    rmj_u32 live_clips = 0U, live_voices = 0U, streaming_n = 0U;
    for (rmj_u32 i = 0U; i < eng->max_clips; ++i) {
        if (eng->clips[i].active) live_clips++;
    }
    for (rmj_u32 i = 0U; i < eng->max_voices; ++i) {
        audio_voice_slot* v = &eng->voices[i];
        if (!v->active) continue;
        live_voices++;
        if (eng->clips[v->clip_index].is_stream) streaming_n++;
        if (v->paused) continue;
        rmj_f32 att = 1.0f;
        if (v->spatial_3d) {
            rmj_f32 dist = rmj_v3_dist(v->position, eng->listener.position);
            att = rmj_audio_compute_attenuation(v->atten_model, dist, v->min_distance, v->max_distance, v->rolloff);
        }
        rmj_f32 score = v->priority + v->gain * att;
        if (v->quality_tier == RMJ_AUDIO_QUALITY_VIRTUAL) score = -1e9f;
        eng->rank_scratch[rank_n].slot_idx = i;
        eng->rank_scratch[rank_n].score = score;
        rank_n++;
        v->virtualized = true;
    }

    /* Partial selection sort for top max_active_voices (zero alloc, deterministic tie-break) */
    rmj_u32 active_cap = (rank_n < eng->max_active_voices) ? rank_n : eng->max_active_voices;
    for (rmj_u32 i = 0U; i < active_cap; ++i) {
        rmj_u32 best = i;
        for (rmj_u32 j = i + 1U; j < rank_n; ++j) {
            if (eng->rank_scratch[j].score > eng->rank_scratch[best].score ||
                (eng->rank_scratch[j].score == eng->rank_scratch[best].score &&
                 eng->rank_scratch[j].slot_idx < eng->rank_scratch[best].slot_idx)) {
                best = j;
            }
        }
        if (best != i) {
            voice_rank_item tmp = eng->rank_scratch[i];
            eng->rank_scratch[i] = eng->rank_scratch[best];
            eng->rank_scratch[best] = tmp;
        }
        audio_voice_slot* v = &eng->voices[eng->rank_scratch[i].slot_idx];
        if (v->quality_tier != RMJ_AUDIO_QUALITY_VIRTUAL) v->virtualized = false;
    }

    /* 2) Mix active voices (advance virtual voices silently so timing stays coherent) */
    rmj_u32 active_mixed = 0U, virtual_n = 0U;
    for (rmj_u32 i = 0U; i < eng->max_voices; ++i) {
        audio_voice_slot* v = &eng->voices[i];
        if (!v->active || v->paused) continue;
        const audio_clip_slot* c = &eng->clips[v->clip_index];
        rmj_f64 base_step = ((rmj_f64)c->sample_rate / (rmj_f64)eng->sample_rate) * (rmj_f64)v->pitch;

        if (v->virtualized) {
            virtual_n++;
            if (!c->is_stream && c->frame_count > 0U) {
                v->cursor_frame += base_step * (rmj_f64)frame_count;
                if (!v->looping && v->cursor_frame >= (rmj_f64)c->frame_count) {
                    voice_release(eng, v);
                } else if (v->looping) {
                    v->cursor_frame = fmod(v->cursor_frame, (rmj_f64)c->frame_count);
                }
            }
            continue;
        }

        active_mixed++;
        rmj_f32 att = 1.0f, pan_l = 0.70710678f, pan_r = 0.70710678f;
        rmj_f32 doppler = 1.0f;
        if (v->spatial_3d) {
            rmj_vec3 to_src = rmj_v3_sub(v->position, eng->listener.position);
            rmj_f32 dist = rmj_v3_len(to_src);
            att = rmj_audio_compute_attenuation(v->atten_model, dist, v->min_distance, v->max_distance, v->rolloff);
            if (dist > 1e-4f) {
                rmj_vec3 dir = rmj_v3_scale(to_src, 1.0f / dist);
                rmj_f32 side = rmj_v3_dot(dir, eng->listener_right);
                if (side < -1.0f) side = -1.0f;
                if (side > 1.0f) side = 1.0f;
                rmj_f32 ang = (side + 1.0f) * (RMJ_HALF_PI * 0.5f); /* [0..pi/2] equal-power */
                pan_l = cosf(ang);
                pan_r = sinf(ang);

                if (v->quality_tier == RMJ_AUDIO_QUALITY_FULL && v->doppler_scale > 0.0f) {
                    rmj_f32 vl = rmj_v3_dot(eng->listener.velocity, dir) * v->doppler_scale;
                    rmj_f32 vs = rmj_v3_dot(v->velocity, dir) * v->doppler_scale;
                    rmj_f32 denom = RMJ_AUDIO_SPEED_OF_SOUND + vs;
                    if (denom < 10.0f) denom = 10.0f;
                    doppler = (RMJ_AUDIO_SPEED_OF_SOUND + vl) / denom;
                    if (doppler < 0.25f) doppler = 0.25f;
                    if (doppler > 4.0f) doppler = 4.0f;
                }
            }
        }
        rmj_f32 gl = v->gain * att * pan_l * (v->spatial_3d ? 1.41421356f : 1.0f);
        rmj_f32 gr = v->gain * att * pan_r * (v->spatial_3d ? 1.41421356f : 1.0f);
        rmj_f32 lp_alpha = (v->quality_tier == RMJ_AUDIO_QUALITY_FULL)
            ? (1.0f - v->occlusion * 0.85f) : 1.0f;
        rmj_f32 rev_send = (v->quality_tier == RMJ_AUDIO_QUALITY_FULL) ? v->reverb_send : 0.0f;

        audio_bus_state* bs = &eng->buses[v->bus_id];
        bool ended = false;
        rmj_f64 step = base_step * (rmj_f64)doppler;
        for (rmj_u32 f = 0U; f < frame_count; ++f) {
            rmj_f32 sl = 0.0f, sr = 0.0f;
            bool ok = c->is_stream
                ? sample_stream_voice(v, c, &sl, &sr)
                : sample_resident_clip(c, v->cursor_frame, v->looping, &sl, &sr);
            if (!ok) { ended = true; break; }
            if (!c->is_stream) v->cursor_frame += step;

            v->lp_l += (sl - v->lp_l) * lp_alpha;
            v->lp_r += (sr - v->lp_r) * lp_alpha;
            rmj_f32 ol = v->lp_l * gl;
            rmj_f32 or_ = v->lp_r * gr;
            bs->scratch_dry[f * 2U] += ol;
            bs->scratch_dry[f * 2U + 1U] += or_;
            if (rev_send > 0.0f) {
                bs->scratch_wet[f * 2U] += ol * rev_send;
                bs->scratch_wet[f * 2U + 1U] += or_ * rev_send;
            }
        }
        if (ended) voice_release(eng, v);
    }

    /* 3) Bus topology fold leaf -> root with stereo reverb tail */
    for (rmj_u32 idx = 0U; idx < RMJ_AUDIO_MAX_BUSES; ++idx) {
        rmj_u32 b = eng->bus_topo_order[idx];
        audio_bus_state* bs = &eng->buses[b];
        if (bs->muted) {
            memset(bs->scratch_dry, 0, sizeof(rmj_f32) * floats);
            continue;
        }
        rmj_f32 gain = bs->gain;
        rmj_f32 rmix = bs->reverb_mix;
        rmj_f32 rdec = bs->reverb_decay;
        for (rmj_u32 f = 0U; f < frame_count; ++f) {
            rmj_f32 dl = bs->scratch_dry[f * 2U];
            rmj_f32 dr = bs->scratch_dry[f * 2U + 1U];
            if (rmix > 0.0f) {
                rmj_f32 wl = bs->rev_buf_l[bs->rev_cursor_l];
                rmj_f32 wr = bs->rev_buf_r[bs->rev_cursor_r];
                bs->rev_buf_l[bs->rev_cursor_l] = bs->scratch_wet[f * 2U] + wr * rdec;
                bs->rev_buf_r[bs->rev_cursor_r] = bs->scratch_wet[f * 2U + 1U] + wl * rdec;
                bs->rev_cursor_l = (bs->rev_cursor_l + 1U) % RMJ_AUDIO_REVERB_DELAY_L;
                bs->rev_cursor_r = (bs->rev_cursor_r + 1U) % RMJ_AUDIO_REVERB_DELAY_R;
                dl += wl * rmix;
                dr += wr * rmix;
            }
            dl *= gain;
            dr *= gain;
            bs->scratch_dry[f * 2U] = dl;
            bs->scratch_dry[f * 2U + 1U] = dr;
        }
        if (b != RMJ_AUDIO_MASTER_BUS) {
            audio_bus_state* p = &eng->buses[bs->parent_bus];
            for (rmj_u32 s = 0U; s < floats; ++s) p->scratch_dry[s] += bs->scratch_dry[s];
        }
    }

    /* 4) Master clamp + optional sink push */
    const rmj_f32* master = eng->buses[RMJ_AUDIO_MASTER_BUS].scratch_dry;
    rmj_f32 peak = 0.0f;
    for (rmj_u32 s = 0U; s < floats; ++s) {
        rmj_f32 x = master[s];
        if (x > 1.0f) x = 1.0f;
        if (x < -1.0f) x = -1.0f;
        eng->mix_out_scratch[s] = x;
        rmj_f32 ax = fabsf(x);
        if (ax > peak) peak = ax;
    }
    if (out_stereo_interleaved) {
        memcpy(out_stereo_interleaved, eng->mix_out_scratch, sizeof(rmj_f32) * floats);
    }
    if (eng->output_fn) {
        eng->output_fn(eng->output_user_data, eng->mix_out_scratch, frame_count, eng->sample_rate);
    }

    eng->stats.live_clips = live_clips;
    eng->stats.live_voices = live_voices;
    eng->stats.active_mixed_voices = active_mixed;
    eng->stats.virtualized_voices = virtual_n;
    eng->stats.streaming_voices = streaming_n;
    eng->stats.total_frames_mixed += frame_count;
    eng->stats.last_peak_abs = peak;
    eng->stats.memory_bytes = sizeof(*eng) +
        sizeof(audio_clip_slot) * (rmj_usize)eng->max_clips +
        sizeof(audio_voice_slot) * (rmj_usize)eng->max_voices +
        sizeof(voice_rank_item) * (rmj_usize)eng->max_voices +
        sizeof(rmj_f32) * (rmj_usize)eng->max_block_frames * 2U +
        (rmj_usize)RMJ_AUDIO_MAX_BUSES * (
            sizeof(rmj_f32) * (RMJ_AUDIO_REVERB_DELAY_L + RMJ_AUDIO_REVERB_DELAY_R) +
            sizeof(rmj_f32) * (rmj_usize)eng->max_block_frames * 4U);
    return RMJ_OK;
}

void rmj_audio_get_stats(const rmj_audio_engine* eng, rmj_audio_stats* out_stats) {
    if (!eng || !out_stats) return;
    *out_stats = eng->stats;
}
