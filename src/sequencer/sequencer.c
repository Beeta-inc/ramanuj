#include "ramanuj/sequencer/sequencer.h"
#include "ramanuj/serialize/codec.h"

#include <math.h>
#include <stdatomic.h>
#include <stdint.h>
#include <string.h>

#define RMJ_SEQ_MAGIC      "RSEQ"
#define RMJ_SEQ_VERSION_V1 1U
#define RMJ_SEQ_VERSION_V2 2U

typedef struct seq_track_rt {
    rmj_seq_track_type type;
    rmj_u64            target_id;
    rmj_u32            channel_id;
    char               name[RMJ_SEQ_NAME_CAP];
    rmj_seq_key*       keys;
    rmj_u32            key_count;
} seq_track_rt;

struct rmj_seq_asset {
    const rmj_allocator* alloc;
    rmj_f32              duration;
    seq_track_rt*        tracks;
    rmj_u32              track_count;
    _Atomic rmj_u32      ref_count;
};

struct rmj_seq_player {
    const rmj_allocator* alloc;
    rmj_seq_asset*       asset;
    rmj_f32              time;
    rmj_f32              rate;
    bool                 playing;
    bool                 looping;
    bool                 just_started;
};

static bool v3_finite(rmj_vec3 v) { return isfinite(v.x) && isfinite(v.y) && isfinite(v.z); }
static bool q_finite(rmj_quat q) { return isfinite(q.x) && isfinite(q.y) && isfinite(q.z) && isfinite(q.w); }

static rmj_f32 catmull_rom(rmj_f32 p0, rmj_f32 p1, rmj_f32 p2, rmj_f32 p3, rmj_f32 t) {
    rmj_f32 t2 = t * t, t3 = t2 * t;
    return 0.5f * ((2.0f * p1) + (-p0 + p2) * t +
                   (2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3) * t2 +
                   (-p0 + 3.0f * p1 - 3.0f * p2 + p3) * t3);
}

static rmj_f32 hermite_bezier(rmj_f32 p0, rmj_f32 m0_slope, rmj_f32 p1, rmj_f32 m1_slope,
                              rmj_f32 dt, rmj_f32 u) {
    rmj_f32 u2 = u * u, u3 = u2 * u;
    rmj_f32 h00 = 2.0f * u3 - 3.0f * u2 + 1.0f;
    rmj_f32 h10 = u3 - 2.0f * u2 + u;
    rmj_f32 h01 = -2.0f * u3 + 3.0f * u2;
    rmj_f32 h11 = u3 - u2;
    return h00 * p0 + h10 * (m0_slope * dt) + h01 * p1 + h11 * (m1_slope * dt);
}

static rmj_f32 bezier_ease_param(rmj_f32 out_tan, rmj_f32 in_tan, rmj_f32 u) {
    /* Smooth normalized progress curve for vector/camera channels driven by scalar tangent handles. */
    rmj_f32 s = hermite_bezier(0.0f, 1.0f + out_tan, 1.0f, 1.0f + in_tan, 1.0f, u);
    return isfinite(s) ? s : u;
}

static rmj_vec3 catmull_rom_v3(rmj_vec3 p0, rmj_vec3 p1, rmj_vec3 p2, rmj_vec3 p3, rmj_f32 t) {
    return rmj_v3(catmull_rom(p0.x, p1.x, p2.x, p3.x, t),
                  catmull_rom(p0.y, p1.y, p2.y, p3.y, t),
                  catmull_rom(p0.z, p1.z, p2.z, p3.z, t));
}

static rmj_quat slerp_shortest(rmj_quat a, rmj_quat b, rmj_f32 t) {
    rmj_f32 dot = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    if (dot < 0.0f) {
        b = (rmj_quat){ -b.x, -b.y, -b.z, -b.w };
    }
    return rmj_quat_norm(rmj_quat_slerp(a, b, t));
}

static void seq_asset_release(rmj_seq_asset* asset) {
    if (!asset) return;
    if (atomic_fetch_sub_explicit(&asset->ref_count, 1U, memory_order_acq_rel) == 1U) {
        const rmj_allocator* a = asset->alloc;
        if (asset->tracks) {
            for (rmj_u32 i = 0U; i < asset->track_count; ++i) {
                if (asset->tracks[i].keys && asset->tracks[i].key_count > 0U) {
                    rmj_free_aligned(a, asset->tracks[i].keys,
                                     sizeof(rmj_seq_key) * (rmj_usize)asset->tracks[i].key_count,
                                     RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
                }
            }
            rmj_free_aligned(a, asset->tracks, sizeof(seq_track_rt) * (rmj_usize)asset->track_count,
                             RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        }
        rmj_free_aligned(a, asset, sizeof(*asset), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
}

static bool validate_key(const rmj_seq_key* k, rmj_seq_track_type type, rmj_f32 duration) {
    if (!isfinite(k->time) || k->time < 0.0f || k->time > duration ||
        (rmj_u32)k->interp > RMJ_SEQ_INTERP_BEZIER ||
        !isfinite(k->in_tangent) || !isfinite(k->out_tangent)) {
        return false;
    }
    switch (type) {
        case RMJ_SEQ_TRACK_CAMERA_RIG:
            return v3_finite(k->data.camera.pos) && q_finite(k->data.camera.rot) &&
                   rmj_quat_dot(k->data.camera.rot, k->data.camera.rot) > 1e-8f &&
                   isfinite(k->data.camera.fov_y_rad) && k->data.camera.fov_y_rad > 0.01f &&
                   isfinite(k->data.camera.focus_dist) && k->data.camera.focus_dist >= 0.0f &&
                   isfinite(k->data.camera.aperture) && k->data.camera.aperture >= 0.0f;
        case RMJ_SEQ_TRACK_TRANSFORM:
            return v3_finite(k->data.transform.pos) && q_finite(k->data.transform.rot) &&
                   rmj_quat_dot(k->data.transform.rot, k->data.transform.rot) > 1e-8f &&
                   v3_finite(k->data.transform.scale);
        case RMJ_SEQ_TRACK_ANIMATION:
            return isfinite(k->data.anim.clip_offset) && isfinite(k->data.anim.play_rate) &&
                   isfinite(k->data.anim.weight) && k->data.anim.weight >= 0.0f;
        case RMJ_SEQ_TRACK_FACIAL:
            return isfinite(k->data.facial_weight);
        case RMJ_SEQ_TRACK_AUDIO:
            return isfinite(k->data.audio.gain) && k->data.audio.gain >= 0.0f;
        case RMJ_SEQ_TRACK_VFX:
            return v3_finite(k->data.vfx.local_offset);
        case RMJ_SEQ_TRACK_CAMERA_CUT:
        case RMJ_SEQ_TRACK_EVENT:
            return true;
        default:
            return false;
    }
}

rmj_result rmj_seq_asset_create(const rmj_seq_asset_desc* desc, rmj_seq_asset** out_asset) {
    if (!desc || !out_asset || desc->struct_size < sizeof(rmj_seq_asset_desc) ||
        !isfinite(desc->duration) || desc->duration <= 0.0f ||
        (desc->track_count > 0U && !desc->tracks) || desc->track_count > RMJ_SEQ_MAX_TRACKS_LIMIT) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_asset = NULL;

    for (rmj_u32 ti = 0U; ti < desc->track_count; ++ti) {
        const rmj_seq_track_desc* t = &desc->tracks[ti];
        if ((rmj_u32)t->type > RMJ_SEQ_TRACK_EVENT ||
            (t->key_count > 0U && !t->keys) || t->key_count > RMJ_SEQ_MAX_KEYS_PER_TRACK) {
            return RMJ_ERR_INVALID_ARG;
        }
        for (rmj_u32 ki = 0U; ki < t->key_count; ++ki) {
            if (!validate_key(&t->keys[ki], t->type, desc->duration)) return RMJ_ERR_INVALID_ARG;
            if (ki > 0U && t->keys[ki].time < t->keys[ki - 1U].time) return RMJ_ERR_INVALID_ARG;
        }
    }

    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_seq_asset* asset = (rmj_seq_asset*)rmj_alloc_aligned(
        a, sizeof(*asset), _Alignof(rmj_seq_asset), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!asset) return RMJ_ERR_OUT_OF_MEMORY;
    memset(asset, 0, sizeof(*asset));
    asset->alloc = a;
    asset->duration = desc->duration;
    asset->track_count = desc->track_count;
    atomic_init(&asset->ref_count, 1U);

    if (desc->track_count > 0U) {
        rmj_usize tb = sizeof(seq_track_rt) * (rmj_usize)desc->track_count;
        asset->tracks = (seq_track_rt*)rmj_alloc_aligned(
            a, tb, _Alignof(seq_track_rt), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        if (!asset->tracks) { seq_asset_release(asset); return RMJ_ERR_OUT_OF_MEMORY; }
        memset(asset->tracks, 0, tb);

        for (rmj_u32 ti = 0U; ti < desc->track_count; ++ti) {
            const rmj_seq_track_desc* src = &desc->tracks[ti];
            seq_track_rt* dst = &asset->tracks[ti];
            dst->type = src->type;
            dst->target_id = src->target_id;
            dst->channel_id = src->channel_id;
            memcpy(dst->name, src->name, RMJ_SEQ_NAME_CAP);
            dst->name[RMJ_SEQ_NAME_CAP - 1U] = '\0';
            dst->key_count = src->key_count;
            if (src->key_count > 0U) {
                rmj_usize kb = sizeof(rmj_seq_key) * (rmj_usize)src->key_count;
                dst->keys = (rmj_seq_key*)rmj_alloc_aligned(
                    a, kb, _Alignof(rmj_seq_key), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
                if (!dst->keys) {
                    dst->key_count = 0U;
                    seq_asset_release(asset);
                    return RMJ_ERR_OUT_OF_MEMORY;
                }
                memcpy(dst->keys, src->keys, kb);
            }
        }
    }

    *out_asset = asset;
    return RMJ_OK;
}

void rmj_seq_asset_destroy(rmj_seq_asset* asset) { seq_asset_release(asset); }
rmj_f32 rmj_seq_asset_duration(const rmj_seq_asset* asset) { return asset ? asset->duration : 0.0f; }
rmj_u32 rmj_seq_asset_track_count(const rmj_seq_asset* asset) { return asset ? asset->track_count : 0U; }

rmj_result rmj_seq_asset_get_track_info(const rmj_seq_asset* asset, rmj_u32 track_idx,
                                        rmj_seq_track_type* out_type, rmj_u64* out_target_id,
                                        rmj_u32* out_channel_id, char out_name[RMJ_SEQ_NAME_CAP],
                                        rmj_u32* out_key_count) {
    if (!asset || track_idx >= asset->track_count) return RMJ_ERR_INVALID_ARG;
    const seq_track_rt* t = &asset->tracks[track_idx];
    if (out_type) *out_type = t->type;
    if (out_target_id) *out_target_id = t->target_id;
    if (out_channel_id) *out_channel_id = t->channel_id;
    if (out_name) memcpy(out_name, t->name, RMJ_SEQ_NAME_CAP);
    if (out_key_count) *out_key_count = t->key_count;
    return RMJ_OK;
}

rmj_result rmj_seq_asset_get_key(const rmj_seq_asset* asset, rmj_u32 track_idx,
                                 rmj_u32 key_idx, rmj_seq_key* out_key) {
    if (!asset || !out_key || track_idx >= asset->track_count) return RMJ_ERR_INVALID_ARG;
    const seq_track_rt* t = &asset->tracks[track_idx];
    if (key_idx >= t->key_count) return RMJ_ERR_INVALID_ARG;
    *out_key = t->keys[key_idx];
    return RMJ_OK;
}

static rmj_u32 find_key_span(const seq_track_rt* tr, rmj_f32 t, rmj_u32* out_i1,
                             rmj_f32* out_alpha, rmj_f32* out_dt) {
    rmj_u32 n = tr->key_count;
    if (n == 1U || t <= tr->keys[0].time) {
        *out_i1 = 0U; *out_alpha = 0.0f; *out_dt = 0.0f; return 0U;
    }
    if (t >= tr->keys[n - 1U].time) {
        *out_i1 = n - 1U; *out_alpha = 0.0f; *out_dt = 0.0f; return n - 1U;
    }
    rmj_u32 lo = 0U, hi = n - 1U;
    while (lo + 1U < hi) {
        rmj_u32 mid = lo + (hi - lo) / 2U;
        if (tr->keys[mid].time <= t) lo = mid; else hi = mid;
    }
    rmj_f32 dt = tr->keys[hi].time - tr->keys[lo].time;
    *out_i1 = hi;
    *out_dt = dt;
    *out_alpha = (dt > 1e-6f) ? ((t - tr->keys[lo].time) / dt) : 0.0f;
    return lo;
}

rmj_result rmj_seq_evaluate_at(const rmj_seq_asset* asset, rmj_f32 time_sec, rmj_seq_eval_out* out) {
    if (!asset || !out || !isfinite(time_sec)) return RMJ_ERR_INVALID_ARG;
    if (time_sec < 0.0f) time_sec = 0.0f;
    if (time_sec > asset->duration) time_sec = asset->duration;

    out->has_camera = false;
    out->active_camera_id = 0ULL;
    out->transform_count = 0U;
    out->transforms_dropped = 0U;
    out->anim_count = 0U;
    out->anims_dropped = 0U;
    out->facial_count = 0U;
    out->facials_dropped = 0U;

    for (rmj_u32 ti = 0U; ti < asset->track_count; ++ti) {
        const seq_track_rt* tr = &asset->tracks[ti];
        if (tr->key_count == 0U) continue;
        rmj_u32 i1 = 0U;
        rmj_f32 u = 0.0f, dt_span = 0.0f;
        rmj_u32 i0 = find_key_span(tr, time_sec, &i1, &u, &dt_span);
        rmj_u32 ip = (i0 > 0U) ? (i0 - 1U) : i0;
        rmj_u32 in = (i1 + 1U < tr->key_count) ? (i1 + 1U) : i1;
        const rmj_seq_key* k0 = &tr->keys[i0];
        const rmj_seq_key* k1 = &tr->keys[i1];

        switch (tr->type) {
            case RMJ_SEQ_TRACK_CAMERA_RIG: {
                rmj_seq_camera_state cs = k0->data.camera;
                if (i0 != i1 && k0->interp != RMJ_SEQ_INTERP_STEP) {
                    if (k0->interp == RMJ_SEQ_INTERP_CUBIC) {
                        cs.pos = catmull_rom_v3(tr->keys[ip].data.camera.pos, k0->data.camera.pos,
                                                k1->data.camera.pos, tr->keys[in].data.camera.pos, u);
                        cs.fov_y_rad = catmull_rom(tr->keys[ip].data.camera.fov_y_rad, k0->data.camera.fov_y_rad,
                                                   k1->data.camera.fov_y_rad, tr->keys[in].data.camera.fov_y_rad, u);
                        cs.focus_dist = catmull_rom(tr->keys[ip].data.camera.focus_dist, k0->data.camera.focus_dist,
                                                    k1->data.camera.focus_dist, tr->keys[in].data.camera.focus_dist, u);
                        cs.aperture = catmull_rom(tr->keys[ip].data.camera.aperture, k0->data.camera.aperture,
                                                  k1->data.camera.aperture, tr->keys[in].data.camera.aperture, u);
                        cs.rot = slerp_shortest(rmj_quat_norm(k0->data.camera.rot),
                                                rmj_quat_norm(k1->data.camera.rot), u);
                    } else if (k0->interp == RMJ_SEQ_INTERP_BEZIER) {
                        rmj_f32 eu = bezier_ease_param(k0->out_tangent, k1->in_tangent, u);
                        rmj_f32 clamped_u = (eu < 0.0f) ? 0.0f : ((eu > 1.0f) ? 1.0f : eu);
                        cs.pos = rmj_v3_lerp(k0->data.camera.pos, k1->data.camera.pos, eu);
                        cs.fov_y_rad = rmj_lerpf(k0->data.camera.fov_y_rad, k1->data.camera.fov_y_rad, eu);
                        cs.focus_dist = rmj_lerpf(k0->data.camera.focus_dist, k1->data.camera.focus_dist, eu);
                        cs.aperture = rmj_lerpf(k0->data.camera.aperture, k1->data.camera.aperture, eu);
                        cs.rot = slerp_shortest(rmj_quat_norm(k0->data.camera.rot),
                                                rmj_quat_norm(k1->data.camera.rot), clamped_u);
                    } else {
                        cs.pos = rmj_v3_lerp(k0->data.camera.pos, k1->data.camera.pos, u);
                        cs.fov_y_rad = rmj_lerpf(k0->data.camera.fov_y_rad, k1->data.camera.fov_y_rad, u);
                        cs.focus_dist = rmj_lerpf(k0->data.camera.focus_dist, k1->data.camera.focus_dist, u);
                        cs.aperture = rmj_lerpf(k0->data.camera.aperture, k1->data.camera.aperture, u);
                        cs.rot = slerp_shortest(rmj_quat_norm(k0->data.camera.rot),
                                                rmj_quat_norm(k1->data.camera.rot), u);
                    }
                } else {
                    cs.rot = rmj_quat_norm(cs.rot);
                }
                out->has_camera = true;
                out->camera = cs;
                break;
            }
            case RMJ_SEQ_TRACK_CAMERA_CUT:
                out->active_camera_id = k0->data.camera_cut_id;
                break;
            case RMJ_SEQ_TRACK_TRANSFORM: {
                if (!out->transforms || out->transform_count >= out->transform_cap) {
                    if (out->transforms) out->transforms_dropped++;
                    break;
                }
                rmj_transform tf = k0->data.transform;
                if (i0 != i1 && k0->interp != RMJ_SEQ_INTERP_STEP) {
                    if (k0->interp == RMJ_SEQ_INTERP_CUBIC) {
                        tf.pos = catmull_rom_v3(tr->keys[ip].data.transform.pos, k0->data.transform.pos,
                                                k1->data.transform.pos, tr->keys[in].data.transform.pos, u);
                        tf.scale = catmull_rom_v3(tr->keys[ip].data.transform.scale, k0->data.transform.scale,
                                                  k1->data.transform.scale, tr->keys[in].data.transform.scale, u);
                        tf.rot = slerp_shortest(rmj_quat_norm(k0->data.transform.rot),
                                                rmj_quat_norm(k1->data.transform.rot), u);
                    } else if (k0->interp == RMJ_SEQ_INTERP_BEZIER) {
                        rmj_f32 eu = bezier_ease_param(k0->out_tangent, k1->in_tangent, u);
                        rmj_f32 clamped_u = (eu < 0.0f) ? 0.0f : ((eu > 1.0f) ? 1.0f : eu);
                        tf.pos = rmj_v3_lerp(k0->data.transform.pos, k1->data.transform.pos, eu);
                        tf.scale = rmj_v3_lerp(k0->data.transform.scale, k1->data.transform.scale, eu);
                        tf.rot = slerp_shortest(rmj_quat_norm(k0->data.transform.rot),
                                                rmj_quat_norm(k1->data.transform.rot), clamped_u);
                    } else {
                        tf.pos = rmj_v3_lerp(k0->data.transform.pos, k1->data.transform.pos, u);
                        tf.scale = rmj_v3_lerp(k0->data.transform.scale, k1->data.transform.scale, u);
                        tf.rot = slerp_shortest(rmj_quat_norm(k0->data.transform.rot),
                                                rmj_quat_norm(k1->data.transform.rot), u);
                    }
                } else {
                    tf.rot = rmj_quat_norm(tf.rot);
                }
                out->transforms[out->transform_count++] = (rmj_seq_transform_eval){ tr->target_id, tf };
                break;
            }
            case RMJ_SEQ_TRACK_ANIMATION: {
                if (time_sec < k0->time) break;
                if (!out->anims || out->anim_count >= out->anim_cap) {
                    if (out->anims) out->anims_dropped++;
                    break;
                }
                rmj_f32 w = k0->data.anim.weight;
                if (i0 != i1 && k0->interp != RMJ_SEQ_INTERP_STEP) {
                    if (k0->interp == RMJ_SEQ_INTERP_BEZIER) {
                        w = hermite_bezier(k0->data.anim.weight, k0->out_tangent,
                                           k1->data.anim.weight, k1->in_tangent, dt_span, u);
                    } else {
                        w = rmj_lerpf(k0->data.anim.weight, k1->data.anim.weight, u);
                    }
                }
                rmj_f32 sample_t = k0->data.anim.clip_offset + (time_sec - k0->time) * k0->data.anim.play_rate;
                out->anims[out->anim_count++] = (rmj_seq_anim_eval){
                    tr->target_id, k0->data.anim.clip_asset_id, sample_t, w, k0->data.anim.looping
                };
                break;
            }
            case RMJ_SEQ_TRACK_FACIAL: {
                if (!out->facials || out->facial_count >= out->facial_cap) {
                    if (out->facials) out->facials_dropped++;
                    break;
                }
                rmj_f32 w = k0->data.facial_weight;
                if (i0 != i1 && k0->interp != RMJ_SEQ_INTERP_STEP) {
                    if (k0->interp == RMJ_SEQ_INTERP_CUBIC) {
                        w = catmull_rom(tr->keys[ip].data.facial_weight, k0->data.facial_weight,
                                        k1->data.facial_weight, tr->keys[in].data.facial_weight, u);
                    } else if (k0->interp == RMJ_SEQ_INTERP_BEZIER) {
                        w = hermite_bezier(k0->data.facial_weight, k0->out_tangent,
                                           k1->data.facial_weight, k1->in_tangent, dt_span, u);
                    } else {
                        w = rmj_lerpf(k0->data.facial_weight, k1->data.facial_weight, u);
                    }
                }
                out->facials[out->facial_count++] = (rmj_seq_facial_eval){ tr->target_id, tr->channel_id, w };
                break;
            }
            default:
                break;
        }
    }
    return RMJ_OK;
}

static void collect_triggers_interval(const rmj_seq_asset* asset, rmj_f32 t0, rmj_f32 t1,
                                      bool inclusive_start, bool inclusive_end,
                                      bool forward, rmj_seq_eval_out* out) {
    if (!out->triggers) return;
    for (rmj_u32 ti = 0U; ti < asset->track_count; ++ti) {
        const seq_track_rt* tr = &asset->tracks[ti];
        if (tr->type != RMJ_SEQ_TRACK_AUDIO && tr->type != RMJ_SEQ_TRACK_VFX &&
            tr->type != RMJ_SEQ_TRACK_EVENT) {
            continue;
        }
        for (rmj_u32 ki = 0U; ki < tr->key_count; ++ki) {
            const rmj_seq_key* k = &tr->keys[ki];
            bool hit = false;
            if (forward) {
                bool lo_ok = inclusive_start ? (k->time >= t0) : (k->time > t0);
                bool hi_ok = inclusive_end ? (k->time <= t1) : (k->time < t1);
                hit = lo_ok && hi_ok;
            } else {
                bool hi_ok = inclusive_start ? (k->time <= t0) : (k->time < t0);
                bool lo_ok = inclusive_end ? (k->time >= t1) : (k->time > t1);
                hit = hi_ok && lo_ok;
            }
            if (!hit) continue;
            if (out->trigger_count >= out->trigger_cap) {
                out->triggers_dropped++;
                continue;
            }
            rmj_seq_trigger trig = { 0 };
            trig.type = tr->type;
            trig.target_id = tr->target_id;
            trig.time = k->time;
            if (tr->type == RMJ_SEQ_TRACK_AUDIO) {
                trig.asset_or_event_id = k->data.audio.clip_asset_id;
                trig.bus_or_burst = k->data.audio.bus_id;
                trig.gain = k->data.audio.gain;
            } else if (tr->type == RMJ_SEQ_TRACK_VFX) {
                trig.asset_or_event_id = k->data.vfx.system_asset_id;
                trig.bus_or_burst = k->data.vfx.burst_count;
                trig.local_offset = k->data.vfx.local_offset;
            } else {
                trig.asset_or_event_id = k->data.event.event_id;
                trig.payload = k->data.event.payload;
            }
            out->triggers[out->trigger_count++] = trig;
        }
    }
}

rmj_result rmj_seq_player_create(const rmj_allocator* alloc, rmj_seq_asset* asset, rmj_seq_player** out_player) {
    if (!asset || !out_player) return RMJ_ERR_INVALID_ARG;
    *out_player = NULL;
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_seq_player* p = (rmj_seq_player*)rmj_alloc_aligned(
        a, sizeof(*p), _Alignof(rmj_seq_player), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!p) return RMJ_ERR_OUT_OF_MEMORY;
    memset(p, 0, sizeof(*p));
    p->alloc = a;
    atomic_fetch_add_explicit(&asset->ref_count, 1U, memory_order_relaxed);
    p->asset = asset;
    p->rate = 1.0f;
    p->just_started = true;
    *out_player = p;
    return RMJ_OK;
}

void rmj_seq_player_destroy(rmj_seq_player* p) {
    if (!p) return;
    seq_asset_release(p->asset);
    rmj_free_aligned(p->alloc, p, sizeof(*p), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
}

void rmj_seq_player_play(rmj_seq_player* p) { if (p) p->playing = true; }
void rmj_seq_player_pause(rmj_seq_player* p) { if (p) p->playing = false; }
void rmj_seq_player_stop(rmj_seq_player* p) {
    if (!p) return;
    p->playing = false;
    p->time = 0.0f;
    p->just_started = true;
}

rmj_result rmj_seq_player_set_rate(rmj_seq_player* p, rmj_f32 rate) {
    if (!p || !isfinite(rate)) return RMJ_ERR_INVALID_ARG;
    p->rate = rate;
    return RMJ_OK;
}

void rmj_seq_player_set_looping(rmj_seq_player* p, bool looping) { if (p) p->looping = looping; }

rmj_result rmj_seq_player_seek(rmj_seq_player* p, rmj_f32 time_sec) {
    if (!p || !isfinite(time_sec)) return RMJ_ERR_INVALID_ARG;
    if (time_sec < 0.0f) time_sec = 0.0f;
    if (time_sec > p->asset->duration) time_sec = p->asset->duration;
    p->time = time_sec;
    p->just_started = (time_sec == 0.0f);
    return RMJ_OK;
}

rmj_f32 rmj_seq_player_time(const rmj_seq_player* p) { return p ? p->time : 0.0f; }

rmj_result rmj_seq_player_step(rmj_seq_player* p, rmj_f32 dt, rmj_seq_eval_out* out) {
    if (!p || !out || !isfinite(dt) || dt < 0.0f) return RMJ_ERR_INVALID_ARG;
    out->trigger_count = 0U;
    out->triggers_dropped = 0U;

    rmj_f32 dur = p->asset->duration;
    if (p->playing && dt > 0.0f && p->rate != 0.0f && dur > 0.0f) {
        rmj_f64 dur_d = (rmj_f64)dur;
        rmj_f32 prev = p->time;
        rmj_f64 delta_d = (rmj_f64)dt * (rmj_f64)p->rate;
        rmj_f64 next_d = (rmj_f64)prev + delta_d;
        bool inc0 = p->just_started;
        p->just_started = false;

        if (delta_d > 0.0) {
            if (!p->looping) {
                rmj_f32 next = (next_d >= dur_d) ? dur : (rmj_f32)next_d;
                if (next_d >= dur_d) p->playing = false;
                collect_triggers_interval(p->asset, prev, next, inc0, true, true, out);
                p->time = next;
            } else {
                if (next_d < dur_d) {
                    collect_triggers_interval(p->asset, prev, (rmj_f32)next_d, inc0, true, true, out);
                    p->time = (rmj_f32)next_d;
                } else {
                    collect_triggers_interval(p->asset, prev, dur, inc0, false, true, out);
                    rmj_f64 over_d = next_d - dur_d;
                    rmj_f64 full_d = floor(over_d / dur_d);
                    rmj_f64 rem_d = over_d - full_d * dur_d;
                    if (rem_d < 0.0) rem_d = 0.0;
                    if (rem_d >= dur_d) rem_d = 0.0;
                    rmj_u64 loops = (full_d > 64.0) ? 64ULL : (rmj_u64)full_d;
                    for (rmj_u64 c = 0ULL; c < loops; ++c) {
                        collect_triggers_interval(p->asset, 0.0f, dur, true, false, true, out);
                    }
                    if (rem_d > 0.0) {
                        collect_triggers_interval(p->asset, 0.0f, (rmj_f32)rem_d, true, true, true, out);
                    } else {
                        p->just_started = true;
                    }
                    p->time = (rmj_f32)rem_d;
                }
            }
        } else {
            if (!p->looping) {
                rmj_f32 next = (next_d <= 0.0) ? 0.0f : (rmj_f32)next_d;
                if (next_d <= 0.0) p->playing = false;
                collect_triggers_interval(p->asset, prev, next, inc0, true, false, out);
                p->time = next;
            } else {
                if (next_d > 0.0) {
                    collect_triggers_interval(p->asset, prev, (rmj_f32)next_d, inc0, true, false, out);
                    p->time = (rmj_f32)next_d;
                } else {
                    collect_triggers_interval(p->asset, prev, 0.0f, inc0, false, false, out);
                    rmj_f64 over_d = -next_d;
                    rmj_f64 full_d = floor(over_d / dur_d);
                    rmj_f64 rem_d = over_d - full_d * dur_d;
                    if (rem_d < 0.0) rem_d = 0.0;
                    if (rem_d >= dur_d) rem_d = 0.0;
                    rmj_u64 loops = (full_d > 64.0) ? 64ULL : (rmj_u64)full_d;
                    for (rmj_u64 c = 0ULL; c < loops; ++c) {
                        collect_triggers_interval(p->asset, dur, 0.0f, true, false, false, out);
                    }
                    rmj_f32 next = (rem_d > 0.0) ? (rmj_f32)(dur_d - rem_d) : dur;
                    if (rem_d > 0.0) {
                        collect_triggers_interval(p->asset, dur, next, true, true, false, out);
                    } else {
                        p->just_started = true;
                    }
                    p->time = next;
                }
            }
        }
    }
    return rmj_seq_evaluate_at(p->asset, p->time, out);
}

static void write_v3(rmj_bin_writer* w, rmj_vec3 v) {
    (void)rmj_bin_writer_write_f32(w, v.x);
    (void)rmj_bin_writer_write_f32(w, v.y);
    (void)rmj_bin_writer_write_f32(w, v.z);
}
static void write_quat(rmj_bin_writer* w, rmj_quat q) {
    (void)rmj_bin_writer_write_f32(w, q.x);
    (void)rmj_bin_writer_write_f32(w, q.y);
    (void)rmj_bin_writer_write_f32(w, q.z);
    (void)rmj_bin_writer_write_f32(w, q.w);
}
static bool read_v3(rmj_bin_reader* rd, rmj_vec3* v) {
    return rmj_result_is_ok(rmj_bin_reader_read_f32(rd, &v->x)) &&
           rmj_result_is_ok(rmj_bin_reader_read_f32(rd, &v->y)) &&
           rmj_result_is_ok(rmj_bin_reader_read_f32(rd, &v->z));
}
static bool read_quat(rmj_bin_reader* rd, rmj_quat* q) {
    return rmj_result_is_ok(rmj_bin_reader_read_f32(rd, &q->x)) &&
           rmj_result_is_ok(rmj_bin_reader_read_f32(rd, &q->y)) &&
           rmj_result_is_ok(rmj_bin_reader_read_f32(rd, &q->z)) &&
           rmj_result_is_ok(rmj_bin_reader_read_f32(rd, &q->w));
}

rmj_result rmj_seq_asset_save_binary(const rmj_allocator* alloc, const rmj_seq_asset* asset,
                                     rmj_u8** out_buf, rmj_usize* out_size) {
    if (!asset || !out_buf || !out_size) return RMJ_ERR_INVALID_ARG;
    *out_buf = NULL; *out_size = 0U;
    const rmj_allocator* a = alloc ? alloc : asset->alloc;
    rmj_bin_writer w;
    rmj_result r = rmj_bin_writer_init(&w, a, 256U);
    if (!rmj_result_is_ok(r)) return r;

    (void)rmj_bin_writer_write_f32(&w, asset->duration);
    (void)rmj_bin_writer_write_u32(&w, asset->track_count);
    for (rmj_u32 ti = 0U; ti < asset->track_count; ++ti) {
        const seq_track_rt* tr = &asset->tracks[ti];
        (void)rmj_bin_writer_write_u32(&w, (rmj_u32)tr->type);
        (void)rmj_bin_writer_write_u64(&w, tr->target_id);
        (void)rmj_bin_writer_write_u32(&w, tr->channel_id);
        (void)rmj_bin_writer_write_str(&w, tr->name);
        (void)rmj_bin_writer_write_u32(&w, tr->key_count);
        for (rmj_u32 ki = 0U; ki < tr->key_count; ++ki) {
            const rmj_seq_key* k = &tr->keys[ki];
            (void)rmj_bin_writer_write_f32(&w, k->time);
            (void)rmj_bin_writer_write_u32(&w, (rmj_u32)k->interp);
            /* RSEQ v2: explicit Bezier/Hermite tangents per key */
            (void)rmj_bin_writer_write_f32(&w, k->in_tangent);
            (void)rmj_bin_writer_write_f32(&w, k->out_tangent);
            switch (tr->type) {
                case RMJ_SEQ_TRACK_CAMERA_RIG:
                    write_v3(&w, k->data.camera.pos);
                    write_quat(&w, k->data.camera.rot);
                    (void)rmj_bin_writer_write_f32(&w, k->data.camera.fov_y_rad);
                    (void)rmj_bin_writer_write_f32(&w, k->data.camera.focus_dist);
                    (void)rmj_bin_writer_write_f32(&w, k->data.camera.aperture);
                    break;
                case RMJ_SEQ_TRACK_CAMERA_CUT:
                    (void)rmj_bin_writer_write_u64(&w, k->data.camera_cut_id);
                    break;
                case RMJ_SEQ_TRACK_TRANSFORM:
                    write_v3(&w, k->data.transform.pos);
                    write_quat(&w, k->data.transform.rot);
                    write_v3(&w, k->data.transform.scale);
                    break;
                case RMJ_SEQ_TRACK_ANIMATION:
                    (void)rmj_bin_writer_write_u64(&w, k->data.anim.clip_asset_id);
                    (void)rmj_bin_writer_write_f32(&w, k->data.anim.clip_offset);
                    (void)rmj_bin_writer_write_f32(&w, k->data.anim.play_rate);
                    (void)rmj_bin_writer_write_f32(&w, k->data.anim.weight);
                    (void)rmj_bin_writer_write_u8(&w, k->data.anim.looping ? 1U : 0U);
                    break;
                case RMJ_SEQ_TRACK_FACIAL:
                    (void)rmj_bin_writer_write_f32(&w, k->data.facial_weight);
                    break;
                case RMJ_SEQ_TRACK_AUDIO:
                    (void)rmj_bin_writer_write_u64(&w, k->data.audio.clip_asset_id);
                    (void)rmj_bin_writer_write_u32(&w, k->data.audio.bus_id);
                    (void)rmj_bin_writer_write_f32(&w, k->data.audio.gain);
                    break;
                case RMJ_SEQ_TRACK_VFX:
                    (void)rmj_bin_writer_write_u64(&w, k->data.vfx.system_asset_id);
                    (void)rmj_bin_writer_write_u32(&w, k->data.vfx.burst_count);
                    write_v3(&w, k->data.vfx.local_offset);
                    break;
                case RMJ_SEQ_TRACK_EVENT:
                    (void)rmj_bin_writer_write_u64(&w, k->data.event.event_id);
                    (void)rmj_bin_writer_write_u64(&w, k->data.event.payload);
                    break;
                default:
                    break;
            }
        }
    }
    if (!rmj_result_is_ok(w.error)) {
        rmj_result er = w.error;
        rmj_bin_writer_destroy(&w);
        return er;
    }
    r = rmj_bin_pack_container(a, RMJ_SEQ_MAGIC, RMJ_SEQ_VERSION_V2, w.data, w.size, out_buf, out_size);
    rmj_bin_writer_destroy(&w);
    return r;
}

rmj_result rmj_seq_asset_load_binary(const rmj_allocator* alloc, const rmj_u8* buf,
                                     rmj_usize size, rmj_seq_asset** out_asset) {
    if (!buf || !out_asset) return RMJ_ERR_INVALID_ARG;
    *out_asset = NULL;
    rmj_bin_header hdr;
    rmj_bin_reader rd;
    rmj_result r = rmj_bin_open_container(buf, size, RMJ_SEQ_MAGIC,
                                          RMJ_SEQ_VERSION_V1, RMJ_SEQ_VERSION_V2, &hdr, &rd);
    if (!rmj_result_is_ok(r)) return r;

    rmj_f32 duration = 0.0f;
    rmj_u32 track_count = 0U;
    if (!rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &duration)) ||
        !rmj_result_is_ok(rmj_bin_reader_read_u32(&rd, &track_count)) ||
        track_count > RMJ_SEQ_MAX_TRACKS_LIMIT) {
        return RMJ_ERR_CORRUPT_DATA;
    }

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_seq_track_desc* tracks = NULL;
    if (track_count > 0U) {
        tracks = (rmj_seq_track_desc*)rmj_alloc_aligned(
            a, sizeof(rmj_seq_track_desc) * (rmj_usize)track_count,
            _Alignof(rmj_seq_track_desc), RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
        if (!tracks) return RMJ_ERR_OUT_OF_MEMORY;
        memset(tracks, 0, sizeof(rmj_seq_track_desc) * (rmj_usize)track_count);
    }

    bool has_tangents = (hdr.version >= RMJ_SEQ_VERSION_V2);
    rmj_result out_r = RMJ_OK;
    for (rmj_u32 ti = 0U; ti < track_count; ++ti) {
        rmj_u32 type_u = 0U, kc = 0U;
        if (!rmj_result_is_ok(rmj_bin_reader_read_u32(&rd, &type_u)) ||
            type_u > RMJ_SEQ_TRACK_EVENT ||
            !rmj_result_is_ok(rmj_bin_reader_read_u64(&rd, &tracks[ti].target_id)) ||
            !rmj_result_is_ok(rmj_bin_reader_read_u32(&rd, &tracks[ti].channel_id)) ||
            !rmj_result_is_ok(rmj_bin_reader_read_str(&rd, tracks[ti].name, RMJ_SEQ_NAME_CAP)) ||
            !rmj_result_is_ok(rmj_bin_reader_read_u32(&rd, &kc)) || kc > RMJ_SEQ_MAX_KEYS_PER_TRACK) {
            out_r = RMJ_ERR_CORRUPT_DATA;
            break;
        }
        tracks[ti].type = (rmj_seq_track_type)type_u;
        tracks[ti].key_count = kc;
        if (kc > 0U) {
            rmj_seq_key* ks = (rmj_seq_key*)rmj_alloc_aligned(
                a, sizeof(rmj_seq_key) * (rmj_usize)kc,
                _Alignof(rmj_seq_key), RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
            if (!ks) { out_r = RMJ_ERR_OUT_OF_MEMORY; break; }
            memset(ks, 0, sizeof(rmj_seq_key) * (rmj_usize)kc);
            for (rmj_u32 ki = 0U; ki < kc; ++ki) {
                rmj_u32 iu = 0U;
                if (!rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &ks[ki].time)) ||
                    !rmj_result_is_ok(rmj_bin_reader_read_u32(&rd, &iu))) {
                    out_r = RMJ_ERR_CORRUPT_DATA;
                    break;
                }
                if (has_tangents) {
                    if (!rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &ks[ki].in_tangent)) ||
                        !rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &ks[ki].out_tangent))) {
                        out_r = RMJ_ERR_CORRUPT_DATA;
                        break;
                    }
                }
                ks[ki].interp = (rmj_seq_interp)iu;
                bool ok = false;
                switch (tracks[ti].type) {
                    case RMJ_SEQ_TRACK_CAMERA_RIG:
                        ok = read_v3(&rd, &ks[ki].data.camera.pos) &&
                             read_quat(&rd, &ks[ki].data.camera.rot) &&
                             rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &ks[ki].data.camera.fov_y_rad)) &&
                             rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &ks[ki].data.camera.focus_dist)) &&
                             rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &ks[ki].data.camera.aperture));
                        break;
                    case RMJ_SEQ_TRACK_CAMERA_CUT:
                        ok = rmj_result_is_ok(rmj_bin_reader_read_u64(&rd, &ks[ki].data.camera_cut_id));
                        break;
                    case RMJ_SEQ_TRACK_TRANSFORM:
                        ok = read_v3(&rd, &ks[ki].data.transform.pos) &&
                             read_quat(&rd, &ks[ki].data.transform.rot) &&
                             read_v3(&rd, &ks[ki].data.transform.scale);
                        break;
                    case RMJ_SEQ_TRACK_ANIMATION: {
                        rmj_u8 lp = 0U;
                        ok = rmj_result_is_ok(rmj_bin_reader_read_u64(&rd, &ks[ki].data.anim.clip_asset_id)) &&
                             rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &ks[ki].data.anim.clip_offset)) &&
                             rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &ks[ki].data.anim.play_rate)) &&
                             rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &ks[ki].data.anim.weight)) &&
                             rmj_result_is_ok(rmj_bin_reader_read_u8(&rd, &lp));
                        ks[ki].data.anim.looping = (lp != 0U);
                        break;
                    }
                    case RMJ_SEQ_TRACK_FACIAL:
                        ok = rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &ks[ki].data.facial_weight));
                        break;
                    case RMJ_SEQ_TRACK_AUDIO:
                        ok = rmj_result_is_ok(rmj_bin_reader_read_u64(&rd, &ks[ki].data.audio.clip_asset_id)) &&
                             rmj_result_is_ok(rmj_bin_reader_read_u32(&rd, &ks[ki].data.audio.bus_id)) &&
                             rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &ks[ki].data.audio.gain));
                        break;
                    case RMJ_SEQ_TRACK_VFX:
                        ok = rmj_result_is_ok(rmj_bin_reader_read_u64(&rd, &ks[ki].data.vfx.system_asset_id)) &&
                             rmj_result_is_ok(rmj_bin_reader_read_u32(&rd, &ks[ki].data.vfx.burst_count)) &&
                             read_v3(&rd, &ks[ki].data.vfx.local_offset);
                        break;
                    case RMJ_SEQ_TRACK_EVENT:
                        ok = rmj_result_is_ok(rmj_bin_reader_read_u64(&rd, &ks[ki].data.event.event_id)) &&
                             rmj_result_is_ok(rmj_bin_reader_read_u64(&rd, &ks[ki].data.event.payload));
                        break;
                    default:
                        ok = false;
                        break;
                }
                if (!ok) { out_r = RMJ_ERR_CORRUPT_DATA; break; }
            }
            tracks[ti].keys = ks;
            if (!rmj_result_is_ok(out_r)) break;
        }
    }
    if (rmj_result_is_ok(out_r) && rd.cursor != rd.size) out_r = RMJ_ERR_CORRUPT_DATA;

    if (rmj_result_is_ok(out_r)) {
        rmj_seq_asset_desc sd = RMJ_DESC_INIT(rmj_seq_asset_desc);
        sd.alloc = a; sd.duration = duration; sd.tracks = tracks; sd.track_count = track_count;
        out_r = rmj_seq_asset_create(&sd, out_asset);
    }

    if (tracks) {
        for (rmj_u32 ti = 0U; ti < track_count; ++ti) {
            if (tracks[ti].keys && tracks[ti].key_count > 0U) {
                rmj_free_aligned(a, (void*)(uintptr_t)tracks[ti].keys,
                                 sizeof(rmj_seq_key) * (rmj_usize)tracks[ti].key_count,
                                 RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
            }
        }
        rmj_free_aligned(a, tracks, sizeof(rmj_seq_track_desc) * (rmj_usize)track_count,
                         RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    }
    return out_r;
}
