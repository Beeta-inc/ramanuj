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

rmj_vec3 rmj_anim_eval_vec3_track(const rmj_vec3_key* keys,
                                  const rmj_vec3* in_tan,
                                  const rmj_vec3* out_tan,
                                  rmj_u32 count,
                                  rmj_f32 t,
                                  rmj_anim_interp interp) {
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
    rmj_f32 s = (t - keys[lo].time) / span;
    if (s < 0.0f) s = 0.0f;
    if (s > 1.0f) s = 1.0f;
    if (interp == RMJ_ANIM_INTERP_CUBICSPLINE && in_tan && out_tan) {
        rmj_f32 s2 = s * s;
        rmj_f32 s3 = s2 * s;
        rmj_f32 h00 = 2.0f * s3 - 3.0f * s2 + 1.0f;
        rmj_f32 h10 = s3 - 2.0f * s2 + s;
        rmj_f32 h01 = -2.0f * s3 + 3.0f * s2;
        rmj_f32 h11 = s3 - s2;
        rmj_vec3 p0 = keys[lo].value;
        rmj_vec3 p1 = keys[hi].value;
        rmj_vec3 m0 = rmj_v3_scale(out_tan[lo], span);
        rmj_vec3 m1 = rmj_v3_scale(in_tan[hi], span);
        return (rmj_vec3){
            h00 * p0.x + h10 * m0.x + h01 * p1.x + h11 * m1.x,
            h00 * p0.y + h10 * m0.y + h01 * p1.y + h11 * m1.y,
            h00 * p0.z + h10 * m0.z + h01 * p1.z + h11 * m1.z
        };
    }
    return rmj_v3_lerp(keys[lo].value, keys[hi].value, s);
}

rmj_quat rmj_anim_eval_quat_track(const rmj_quat_key* keys,
                                  const rmj_quat* in_tan,
                                  const rmj_quat* out_tan,
                                  rmj_u32 count,
                                  rmj_f32 t,
                                  rmj_anim_interp interp) {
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
    rmj_f32 s = (t - keys[lo].time) / span;
    if (s < 0.0f) s = 0.0f;
    if (s > 1.0f) s = 1.0f;
    if (interp == RMJ_ANIM_INTERP_CUBICSPLINE && in_tan && out_tan) {
        rmj_f32 s2 = s * s;
        rmj_f32 s3 = s2 * s;
        rmj_f32 h00 = 2.0f * s3 - 3.0f * s2 + 1.0f;
        rmj_f32 h10 = s3 - 2.0f * s2 + s;
        rmj_f32 h01 = -2.0f * s3 + 3.0f * s2;
        rmj_f32 h11 = s3 - s2;
        rmj_quat p0 = keys[lo].value;
        rmj_quat p1 = keys[hi].value;
        rmj_quat m0 = out_tan[lo];
        rmj_quat m1 = in_tan[hi];
        rmj_quat q = {
            h00 * p0.x + h10 * span * m0.x + h01 * p1.x + h11 * span * m1.x,
            h00 * p0.y + h10 * span * m0.y + h01 * p1.y + h11 * span * m1.y,
            h00 * p0.z + h10 * span * m0.z + h01 * p1.z + h11 * span * m1.z,
            h00 * p0.w + h10 * span * m0.w + h01 * p1.w + h11 * span * m1.w
        };
        return (rmj_quat_dot(q, q) > 1e-12f) ? rmj_quat_norm(q) : p0;
    }
    return rmj_quat_slerp(keys[lo].value, keys[hi].value, s);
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
            dst->pos = rmj_anim_eval_vec3_track(ch->pos_keys, ch->pos_in_tangents, ch->pos_out_tangents,
                                                ch->pos_count, t, ch->interp);
        }
        if (ch->rot_count > 0U) {
            dst->rot = rmj_anim_eval_quat_track(ch->rot_keys, ch->rot_in_tangents, ch->rot_out_tangents,
                                                ch->rot_count, t, ch->interp);
        }
        if (ch->scale_count > 0U) {
            dst->scale = rmj_anim_eval_vec3_track(ch->scale_keys, ch->scale_in_tangents, ch->scale_out_tangents,
                                                  ch->scale_count, t, ch->interp);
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
