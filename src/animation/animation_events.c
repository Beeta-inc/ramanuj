#include "ramanuj/animation/animation_events.h"

#include <math.h>
#include <string.h>

#define RMJ_ANIM_EVENT_MAX_LOOP_EMIT 64U

rmj_anim_event_id rmj_anim_event_id_hash(const char* name) {
    rmj_u64 h = 14695981039346656037ULL;
    if (name) {
        for (const unsigned char* p = (const unsigned char*)name; *p != '\0'; ++p) {
            h ^= (rmj_u64)(*p);
            h *= 1099511628211ULL;
        }
    }
    return (rmj_anim_event_id){ h };
}

static void emit_one(const rmj_anim_event_track_entry* e,
                     rmj_u32 source_state,
                     rmj_u64 instance_id,
                     rmj_anim_event_fired* out_events,
                     rmj_u32 max_out,
                     rmj_u32* io_count,
                     rmj_u32* io_dropped,
                     rmj_anim_event_emit_fn emit_cb,
                     void* user_data) {
    rmj_anim_event_fired f;
    memset(&f, 0, sizeof(f));
    f.event_id = e->event_id;
    memcpy(f.name, e->name, sizeof(f.name));
    f.tag = e->tag;
    f.source_state = source_state;
    f.time_sec = e->time_sec;
    f.f32_param = e->f32_param;
    f.i32_param = e->i32_param;
    f.u64_param = e->u64_param;
    f.instance_id = instance_id;

    if (out_events && *io_count < max_out) {
        out_events[(*io_count)++] = f;
    } else if (out_events) {
        (*io_dropped)++;
    }
    if (emit_cb) {
        emit_cb(&f, user_data);
    }
}

static void emit_range_fwd(const rmj_anim_event_track* track,
                           rmj_f32 lo, bool inc_lo,
                           rmj_f32 hi, bool inc_hi,
                           rmj_u32 source_state,
                           rmj_u64 instance_id,
                           rmj_anim_event_fired* out_events,
                           rmj_u32 max_out,
                           rmj_u32* io_count,
                           rmj_u32* io_dropped,
                           rmj_anim_event_emit_fn emit_cb,
                           void* user_data) {
    for (rmj_u32 i = 0U; i < track->event_count; ++i) {
        rmj_f32 t = track->events[i].time_sec;
        bool ok_lo = inc_lo ? (t >= lo) : (t > lo);
        bool ok_hi = inc_hi ? (t <= hi) : (t < hi);
        if (ok_lo && ok_hi) {
            emit_one(&track->events[i], source_state, instance_id,
                     out_events, max_out, io_count, io_dropped, emit_cb, user_data);
        }
    }
}

static void emit_range_rev(const rmj_anim_event_track* track,
                           rmj_f32 lo, bool inc_lo,
                           rmj_f32 hi, bool inc_hi,
                           rmj_u32 source_state,
                           rmj_u64 instance_id,
                           rmj_anim_event_fired* out_events,
                           rmj_u32 max_out,
                           rmj_u32* io_count,
                           rmj_u32* io_dropped,
                           rmj_anim_event_emit_fn emit_cb,
                           void* user_data) {
    for (rmj_u32 idx = track->event_count; idx > 0U; --idx) {
        rmj_u32 i = idx - 1U;
        rmj_f32 t = track->events[i].time_sec;
        bool ok_lo = inc_lo ? (t >= lo) : (t > lo);
        bool ok_hi = inc_hi ? (t <= hi) : (t < hi);
        if (ok_lo && ok_hi) {
            emit_one(&track->events[i], source_state, instance_id,
                     out_events, max_out, io_count, io_dropped, emit_cb, user_data);
        }
    }
}

rmj_result rmj_anim_event_track_init(rmj_anim_event_track* track,
                                     const rmj_anim_event_track_desc* desc) {
    if (!track || !desc || desc->struct_size < sizeof(rmj_anim_event_track_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!isfinite(desc->duration) || desc->duration < 0.0f ||
        desc->key_count > RMJ_ANIM_EVENT_MAX_PER_CLIP) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (desc->key_count > 0U && !desc->keys) {
        return RMJ_ERR_INVALID_ARG;
    }
    for (rmj_u32 i = 0U; i < desc->key_count; ++i) {
        const rmj_anim_event_key* k = &desc->keys[i];
        if (!isfinite(k->time_sec) || k->time_sec < 0.0f || k->time_sec > desc->duration ||
            !isfinite(k->f32_param)) {
            return RMJ_ERR_INVALID_ARG;
        }
        if (k->name && strlen(k->name) >= RMJ_ANIM_EVENT_NAME_CAP) {
            return RMJ_ERR_INVALID_ARG;
        }
    }

    memset(track, 0, sizeof(*track));
    const rmj_allocator* alloc = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    track->alloc = alloc;
    track->duration = desc->duration;
    track->event_count = desc->key_count;
    if (desc->key_count == 0U) {
        return RMJ_OK;
    }

    rmj_usize bytes = sizeof(rmj_anim_event_track_entry) * (rmj_usize)desc->key_count;
    rmj_anim_event_track_entry* buf = (rmj_anim_event_track_entry*)rmj_alloc_aligned(
        alloc, bytes, _Alignof(rmj_anim_event_track_entry),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!buf) {
        memset(track, 0, sizeof(*track));
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(buf, 0, bytes);

    for (rmj_u32 i = 0U; i < desc->key_count; ++i) {
        const rmj_anim_event_key* k = &desc->keys[i];
        rmj_anim_event_track_entry e;
        memset(&e, 0, sizeof(e));
        e.time_sec = k->time_sec;
        e.tag = k->tag;
        e.f32_param = k->f32_param;
        e.i32_param = k->i32_param;
        e.u64_param = k->u64_param;
        if (k->name && k->name[0] != '\0') {
            rmj_usize n = strlen(k->name);
            memcpy(e.name, k->name, n);
            e.event_id = rmj_anim_event_id_hash(k->name);
        }
        /* Stable insertion sort by time_sec ascending */
        rmj_u32 pos = i;
        while (pos > 0U && buf[pos - 1U].time_sec > e.time_sec) {
            buf[pos] = buf[pos - 1U];
            pos--;
        }
        buf[pos] = e;
    }

    track->events = buf;
    return RMJ_OK;
}

void rmj_anim_event_track_destroy(rmj_anim_event_track* track) {
    if (!track) return;
    if (track->events && track->event_count > 0U) {
        rmj_free_aligned(track->alloc, track->events,
                         sizeof(rmj_anim_event_track_entry) * (rmj_usize)track->event_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    memset(track, 0, sizeof(*track));
}

static rmj_f32 wrap_time_ev(rmj_f32 t, rmj_f32 dur, bool loop) {
    if (dur <= 0.0f) return 0.0f;
    if (loop) {
        rmj_f64 d = (rmj_f64)dur;
        rmj_f64 w = fmod((rmj_f64)t, d);
        if (w < 0.0) w += d;
        if (w >= d) w = 0.0;
        return (rmj_f32)w;
    }
    if (t < 0.0f) return 0.0f;
    if (t > dur) return dur;
    return t;
}

rmj_result rmj_anim_event_collect(const rmj_anim_event_track* track,
                                  rmj_f32 prev_time,
                                  rmj_f32 signed_dt,
                                  bool looping,
                                  bool include_start,
                                  rmj_u32 source_state,
                                  rmj_u64 instance_id,
                                  rmj_anim_event_fired* out_events,
                                  rmj_u32 max_out,
                                  rmj_u32* out_count,
                                  rmj_u32* out_dropped,
                                  rmj_anim_event_emit_fn emit_cb,
                                  void* user_data) {
    if (!track || !isfinite(prev_time) || !isfinite(signed_dt)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (max_out > 0U && !out_events) return RMJ_ERR_INVALID_ARG;

    rmj_u32 emitted = 0U;
    rmj_u32 dropped = 0U;
    if (track->event_count == 0U || !track->events) {
        if (out_count) *out_count = 0U;
        if (out_dropped) *out_dropped = 0U;
        return RMJ_OK;
    }

    rmj_f32 dur = track->duration;
    rmj_f64 dur_d = (rmj_f64)dur;
    if (dur <= 0.0f) {
        if (include_start) {
            emit_range_fwd(track, 0.0f, true, 0.0f, true, source_state, instance_id,
                           out_events, max_out, &emitted, &dropped, emit_cb, user_data);
        }
        if (out_count) *out_count = emitted;
        if (out_dropped) *out_dropped = dropped;
        return RMJ_OK;
    }

    rmj_f32 t0 = wrap_time_ev(prev_time, dur, looping);
    rmj_f64 raw_end_d = looping ? ((rmj_f64)t0 + (rmj_f64)signed_dt)
                                : ((rmj_f64)prev_time + (rmj_f64)signed_dt);

    if (fabsf(signed_dt) <= 1e-8f) {
        if (include_start) {
            emit_range_fwd(track, t0, true, t0, true, source_state, instance_id,
                           out_events, max_out, &emitted, &dropped, emit_cb, user_data);
        }
    } else if (!looping) {
        rmj_f32 t1 = (raw_end_d <= 0.0) ? 0.0f : ((raw_end_d >= dur_d) ? dur : (rmj_f32)raw_end_d);
        if (signed_dt > 0.0f) {
            emit_range_fwd(track, t0, include_start, t1, true, source_state, instance_id,
                           out_events, max_out, &emitted, &dropped, emit_cb, user_data);
        } else {
            emit_range_rev(track, t1, true, t0, include_start, source_state, instance_id,
                           out_events, max_out, &emitted, &dropped, emit_cb, user_data);
        }
    } else if (signed_dt > 0.0f) {
        if (raw_end_d < dur_d) {
            emit_range_fwd(track, t0, include_start, (rmj_f32)raw_end_d, true, source_state, instance_id,
                           out_events, max_out, &emitted, &dropped, emit_cb, user_data);
        } else {
            rmj_f64 k_total = floor(raw_end_d / dur_d);
            rmj_f64 full_d = (k_total >= 1.0) ? (k_total - 1.0) : 0.0;
            rmj_f64 rem_d = raw_end_d - k_total * dur_d;
            if (rem_d < 0.0) rem_d = 0.0;
            if (rem_d > dur_d) rem_d = dur_d;

            emit_range_fwd(track, t0, include_start, dur, true, source_state, instance_id,
                           out_events, max_out, &emitted, &dropped, emit_cb, user_data);
            rmj_u64 full_n = (full_d > (rmj_f64)UINT32_MAX) ? (rmj_u64)UINT32_MAX : (rmj_u64)full_d;
            rmj_u64 run_n = (full_n > RMJ_ANIM_EVENT_MAX_LOOP_EMIT) ? RMJ_ANIM_EVENT_MAX_LOOP_EMIT : full_n;
            if (full_n > run_n) {
                rmj_u64 skipped = (full_n - run_n) * (rmj_u64)track->event_count;
                dropped += (skipped > (rmj_u64)(UINT32_MAX - dropped)) ? (UINT32_MAX - dropped) : (rmj_u32)skipped;
            }
            for (rmj_u64 c = 0ULL; c < run_n; ++c) {
                emit_range_fwd(track, 0.0f, true, dur, true, source_state, instance_id,
                               out_events, max_out, &emitted, &dropped, emit_cb, user_data);
            }
            emit_range_fwd(track, 0.0f, true, (rmj_f32)rem_d, true, source_state, instance_id,
                           out_events, max_out, &emitted, &dropped, emit_cb, user_data);
        }
    } else {
        if (raw_end_d >= 0.0) {
            emit_range_rev(track, (rmj_f32)raw_end_d, true, t0, include_start, source_state, instance_id,
                           out_events, max_out, &emitted, &dropped, emit_cb, user_data);
        } else {
            rmj_f64 over_d = -raw_end_d;
            rmj_f64 full_d = floor(over_d / dur_d);
            rmj_f64 rem_d = over_d - full_d * dur_d;
            rmj_f64 t1_d = (rem_d <= 0.0) ? dur_d : (dur_d - rem_d);
            if (t1_d < 0.0) t1_d = 0.0;
            if (t1_d > dur_d) t1_d = dur_d;

            emit_range_rev(track, 0.0f, true, t0, include_start, source_state, instance_id,
                           out_events, max_out, &emitted, &dropped, emit_cb, user_data);
            rmj_u64 full_n = (full_d > (rmj_f64)UINT32_MAX) ? (rmj_u64)UINT32_MAX : (rmj_u64)full_d;
            rmj_u64 run_n = (full_n > RMJ_ANIM_EVENT_MAX_LOOP_EMIT) ? RMJ_ANIM_EVENT_MAX_LOOP_EMIT : full_n;
            if (full_n > run_n) {
                rmj_u64 skipped = (full_n - run_n) * (rmj_u64)track->event_count;
                dropped += (skipped > (rmj_u64)(UINT32_MAX - dropped)) ? (UINT32_MAX - dropped) : (rmj_u32)skipped;
            }
            for (rmj_u64 c = 0ULL; c < run_n; ++c) {
                emit_range_rev(track, 0.0f, true, dur, true, source_state, instance_id,
                               out_events, max_out, &emitted, &dropped, emit_cb, user_data);
            }
            emit_range_rev(track, (rmj_f32)t1_d, true, dur, true, source_state, instance_id,
                           out_events, max_out, &emitted, &dropped, emit_cb, user_data);
        }
    }

    if (out_count) *out_count = emitted;
    if (out_dropped) *out_dropped = dropped;
    return RMJ_OK;
}
