#include "ramanuj/audio/audio_bridge.h"

#include <math.h>
#include <stdint.h>

static bool v3_is_finite(rmj_vec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static rmj_f32 clamp01(rmj_f32 x) {
    if (!isfinite(x) || x < 0.0f) return 0.0f;
    if (x > 1.0f) return 1.0f;
    return x;
}

rmj_result rmj_audio_occlusion_query(const rmj_physics_world* phys,
                                     rmj_vec3 listener_pos,
                                     rmj_vec3 source_pos,
                                     const rmj_audio_occlusion_desc* desc,
                                     rmj_f32* out_occlusion) {
    if (!phys || !out_occlusion || !v3_is_finite(listener_pos) || !v3_is_finite(source_pos)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_occlusion = 0.0f;

    rmj_u32 layer_mask = (desc && desc->layer_mask != 0U) ? desc->layer_mask : UINT32_MAX;
    rmj_u32 samples = (desc && desc->sample_count != 0U) ? desc->sample_count : 5U;
    if (samples > 9U) samples = 9U;
    rmj_f32 radius = 0.35f;
    rmj_f32 def_abs = 0.85f;
    if (desc) {
        if (!isfinite(desc->aperture_radius) || desc->aperture_radius < 0.0f) {
            return RMJ_ERR_INVALID_ARG;
        }
        if (!isfinite(desc->default_absorption) || desc->default_absorption < 0.0f || desc->default_absorption > 1.0f) {
            return RMJ_ERR_INVALID_ARG;
        }
        if (desc->aperture_radius > 0.0f) radius = desc->aperture_radius;
        if (desc->default_absorption > 0.0f) def_abs = desc->default_absorption;
        if (desc->ignore_count > 0U && !desc->ignore_bodies) return RMJ_ERR_INVALID_ARG;
    }

    rmj_vec3 delta = rmj_v3_sub(source_pos, listener_pos);
    rmj_f32 dist = rmj_v3_len(delta);
    if (dist <= 1e-4f) return RMJ_OK;
    rmj_vec3 fwd = rmj_v3_scale(delta, 1.0f / dist);

    /* Orthonormal tangent basis perpendicular to ray for aperture sampling */
    rmj_vec3 ref_up = (fabsf(fwd.y) < 0.9f) ? rmj_v3(0.0f, 1.0f, 0.0f) : rmj_v3(1.0f, 0.0f, 0.0f);
    rmj_vec3 right = rmj_v3_norm(rmj_v3_cross(fwd, ref_up));
    rmj_vec3 up = rmj_v3_norm(rmj_v3_cross(right, fwd));

    rmj_f32 occ_sum = 0.0f;
    rmj_u32 valid_rays = 0U;
    for (rmj_u32 i = 0U; i < samples; ++i) {
        rmj_vec3 target = source_pos;
        if (i > 0U && radius > 1e-4f) {
            rmj_f32 ang = (rmj_f32)(i - 1U) * (RMJ_TAU / (rmj_f32)(samples - 1U));
            rmj_vec3 off = rmj_v3_add(rmj_v3_scale(right, cosf(ang) * radius),
                                      rmj_v3_scale(up, sinf(ang) * radius));
            target = rmj_v3_add(source_pos, off);
        }
        rmj_vec3 rdelta = rmj_v3_sub(target, listener_pos);
        rmj_f32 rdist = rmj_v3_len(rdelta);
        if (rdist <= 1e-4f) continue;
        rmj_vec3 rdir = rmj_v3_scale(rdelta, 1.0f / rdist);
        rmj_phys_ray_hit hit;
        rmj_result rr = rmj_physics_raycast_ignore_list(
            phys, listener_pos, rdir, rdist, layer_mask,
            desc ? desc->ignore_bodies : NULL,
            desc ? desc->ignore_count : 0U,
            &hit);
        if (!rmj_result_is_ok(rr)) return rr;
        valid_rays++;
        if (hit.hit && hit.distance < rdist - 1e-3f) {
            rmj_f32 absorb = (desc && desc->absorption_fn)
                ? clamp01(desc->absorption_fn(hit.body, desc->absorption_ud))
                : def_abs;
            occ_sum += absorb;
        }
    }
    if (valid_rays > 0U) {
        *out_occlusion = clamp01(occ_sum / (rmj_f32)valid_rays);
    }
    return RMJ_OK;
}

rmj_f32 rmj_audio_occlusion_smooth(rmj_f32 current, rmj_f32 target, rmj_f32 dt_sec, rmj_f32 rate_hz) {
    current = clamp01(current);
    target = clamp01(target);
    if (!isfinite(dt_sec) || dt_sec <= 0.0f || !isfinite(rate_hz) || rate_hz <= 0.0f) {
        return target;
    }
    rmj_f32 alpha = 1.0f - expf(-rate_hz * dt_sec);
    return clamp01(current + (target - current) * alpha);
}

rmj_result rmj_audio_bridge_update_voice(rmj_audio_engine* audio,
                                         const rmj_physics_world* phys,
                                         rmj_audio_voice_h voice,
                                         rmj_vec3 listener_pos,
                                         rmj_vec3 source_pos,
                                         rmj_vec3 source_vel,
                                         const rmj_audio_occlusion_desc* desc,
                                         rmj_f32 dt_sec,
                                         rmj_f32 smooth_rate_hz,
                                         rmj_f32* io_smoothed_occ,
                                         bool use_cmd_queue) {
    if (!audio || !phys || !io_smoothed_occ || !isfinite(*io_smoothed_occ) || !v3_is_finite(source_vel)) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_f32 raw_occ = 0.0f;
    rmj_result r = rmj_audio_occlusion_query(phys, listener_pos, source_pos, desc, &raw_occ);
    if (!rmj_result_is_ok(r)) return r;
    rmj_f32 smoothed = rmj_audio_occlusion_smooth(*io_smoothed_occ, raw_occ, dt_sec, smooth_rate_hz);
    r = use_cmd_queue
        ? rmj_audio_cmd_set_spatial(audio, voice, source_pos, source_vel, smoothed)
        : rmj_audio_voice_set_spatial(audio, voice, source_pos, source_vel, smoothed);
    if (rmj_result_is_ok(r)) *io_smoothed_occ = smoothed;
    return r;
}
