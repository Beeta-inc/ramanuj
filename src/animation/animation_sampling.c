#include "animation_internal.h"

#include <math.h>

static rmj_f32 resolve_sample_time(rmj_f32 time_sec, rmj_f32 duration, bool loop) {
    if (duration <= 0.0f) return 0.0f;
    if (loop) {
        rmj_f32 t = fmodf(time_sec, duration);
        if (t < 0.0f) t += duration;
        if (t >= duration) t = 0.0f;
        return t;
    }
    if (time_sec < 0.0f) return 0.0f;
    if (time_sec > duration) return duration;
    return time_sec;
}

static rmj_vec3 sample_vec3_track(const rmj_vec3_key* keys, rmj_u32 count,
                                  rmj_f32 t, rmj_anim_interp interp) {
    if (count == 1U || t <= keys[0].time) return keys[0].value;
    if (t >= keys[count - 1U].time) return keys[count - 1U].value;

    /* Binary search largest index lo such that keys[lo].time <= t */
    rmj_u32 lo = 0U, hi = count - 1U;
    while (lo + 1U < hi) {
        rmj_u32 mid = lo + (hi - lo) / 2U;
        if (keys[mid].time <= t) lo = mid;
        else hi = mid;
    }
    if (interp == RMJ_ANIM_INTERP_STEP) return keys[lo].value;
    rmj_f32 span = keys[hi].time - keys[lo].time;
    if (span <= 1e-8f) return keys[hi].value;
    rmj_f32 alpha = (t - keys[lo].time) / span;
    if (alpha < 0.0f) alpha = 0.0f;
    if (alpha > 1.0f) alpha = 1.0f;
    return rmj_v3_lerp(keys[lo].value, keys[hi].value, alpha);
}

static rmj_quat sample_quat_track(const rmj_quat_key* keys, rmj_u32 count,
                                  rmj_f32 t, rmj_anim_interp interp) {
    if (count == 1U || t <= keys[0].time) return keys[0].value;
    if (t >= keys[count - 1U].time) return keys[count - 1U].value;

    rmj_u32 lo = 0U, hi = count - 1U;
    while (lo + 1U < hi) {
        rmj_u32 mid = lo + (hi - lo) / 2U;
        if (keys[mid].time <= t) lo = mid;
        else hi = mid;
    }
    if (interp == RMJ_ANIM_INTERP_STEP) return keys[lo].value;
    rmj_f32 span = keys[hi].time - keys[lo].time;
    if (span <= 1e-8f) return keys[hi].value;
    rmj_f32 alpha = (t - keys[lo].time) / span;
    if (alpha < 0.0f) alpha = 0.0f;
    if (alpha > 1.0f) alpha = 1.0f;
    return rmj_quat_slerp(keys[lo].value, keys[hi].value, alpha);
}

rmj_result rmj_anim_clip_sample_internal(const rmj_anim_clip_registry* reg,
                                         rmj_anim_clip_h clip,
                                         rmj_f32 time_sec,
                                         bool loop,
                                         const rmj_f32* mask_weights,
                                         rmj_u32 mask_count,
                                         rmj_anim_pose* out_pose) {
    if (!reg || !out_pose || !out_pose->local_transforms || !isfinite(time_sec)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (mask_weights && mask_count != out_pose->bone_count) {
        return RMJ_ERR_INVALID_ARG;
    }
    const rmj_anim_clip_data* c = rmj_anim_clip_get_data(reg, clip);
    if (!c) return RMJ_ERR_STALE_HANDLE;

    rmj_f32 t = resolve_sample_time(time_sec, c->duration, loop);
    for (rmj_u32 i = 0U; i < c->channel_count; ++i) {
        const rmj_anim_channel_data* ch = &c->channels[i];
        if (ch->target_bone >= out_pose->bone_count) continue;
        if (mask_weights && mask_weights[ch->target_bone] <= 1e-6f) continue;
        rmj_transform* dst = &out_pose->local_transforms[ch->target_bone];
        if (ch->pos_count > 0U) {
            dst->pos = sample_vec3_track(ch->pos_keys, ch->pos_count, t, ch->interp);
        }
        if (ch->rot_count > 0U) {
            dst->rot = sample_quat_track(ch->rot_keys, ch->rot_count, t, ch->interp);
        }
        if (ch->scale_count > 0U) {
            dst->scale = sample_vec3_track(ch->scale_keys, ch->scale_count, t, ch->interp);
        }
    }
    out_pose->globals_valid = false;
    out_pose->skin_valid = false;
    return RMJ_OK;
}

rmj_result rmj_anim_clip_sample(const rmj_anim_clip_registry* reg,
                                rmj_anim_clip_h clip,
                                rmj_f32 time_sec,
                                bool loop,
                                rmj_anim_pose* out_pose) {
    return rmj_anim_clip_sample_internal(reg, clip, time_sec, loop, NULL, 0U, out_pose);
}

rmj_result rmj_anim_clip_sample_normalized(const rmj_anim_clip_registry* reg,
                                           rmj_anim_clip_h clip,
                                           rmj_f32 norm_time,
                                           rmj_anim_pose* out_pose) {
    if (!isfinite(norm_time)) return RMJ_ERR_INVALID_ARG;
    const rmj_anim_clip_data* c = rmj_anim_clip_get_data(reg, clip);
    if (!c) return RMJ_ERR_STALE_HANDLE;
    rmj_f32 nt = norm_time < 0.0f ? 0.0f : (norm_time > 1.0f ? 1.0f : norm_time);
    return rmj_anim_clip_sample_internal(reg, clip, nt * c->duration, false, NULL, 0U, out_pose);
}
