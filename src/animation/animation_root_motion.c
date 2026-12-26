#include "animation_internal.h"
#include "ramanuj/animation/animation_root_motion.h"

#include <math.h>
#include <string.h>

static bool v3_finite(rmj_vec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static rmj_quat extract_twist_around_axis(rmj_quat q, rmj_vec3 axis_u) {
    rmj_vec3 qv = rmj_v3(q.x, q.y, q.z);
    rmj_vec3 proj = rmj_v3_scale(axis_u, rmj_v3_dot(qv, axis_u));
    rmj_quat twist = { proj.x, proj.y, proj.z, q.w };
    if (rmj_quat_dot(twist, twist) < 1e-12f) return rmj_quat_id();
    return rmj_quat_norm(twist);
}

static rmj_quat quat_pow_u64(rmj_quat base, rmj_u64 exp) {
    rmj_quat res = rmj_quat_id();
    rmj_quat b = (rmj_quat_dot(base, base) > 1e-12f) ? rmj_quat_norm(base) : rmj_quat_id();
    while (exp > 0ULL) {
        if ((exp & 1ULL) != 0ULL) {
            res = rmj_quat_norm(rmj_quat_mul(b, res));
        }
        exp >>= 1U;
        if (exp > 0ULL) {
            b = rmj_quat_norm(rmj_quat_mul(b, b));
        }
    }
    return res;
}

static rmj_quat safe_quat_norm(rmj_quat q) {
    return (rmj_quat_dot(q, q) > 1e-12f) ? rmj_quat_norm(q) : rmj_quat_id();
}

static rmj_transform sample_root_at_time(const rmj_anim_clip_data* c,
                                         const rmj_transform* bind_root,
                                         rmj_u32 root_bone,
                                         rmj_f32 t) {
    rmj_transform tr = bind_root ? *bind_root : rmj_transform_id();
    tr.rot = safe_quat_norm(tr.rot);

    for (rmj_u32 i = 0U; i < c->channel_count; ++i) {
        const rmj_anim_channel_data* ch = &c->channels[i];
        if (ch->target_bone != root_bone) continue;
        if (ch->pos_count > 0U) {
            const rmj_vec3_key* keys = ch->pos_keys;
            rmj_u32 n = ch->pos_count;
            if (n == 1U || t <= keys[0].time) {
                tr.pos = keys[0].value;
            } else if (t >= keys[n - 1U].time) {
                tr.pos = keys[n - 1U].value;
            } else {
                rmj_u32 lo = 0U, hi = n - 1U;
                while (lo + 1U < hi) {
                    rmj_u32 mid = lo + (hi - lo) / 2U;
                    if (keys[mid].time <= t) lo = mid;
                    else hi = mid;
                }
                if (ch->interp == RMJ_ANIM_INTERP_STEP) {
                    tr.pos = keys[lo].value;
                } else {
                    rmj_f32 span = keys[hi].time - keys[lo].time;
                    rmj_f32 a = (span > 1e-8f) ? ((t - keys[lo].time) / span) : 1.0f;
                    if (a < 0.0f) a = 0.0f;
                    if (a > 1.0f) a = 1.0f;
                    tr.pos = rmj_v3_lerp(keys[lo].value, keys[hi].value, a);
                }
            }
        }
        if (ch->rot_count > 0U) {
            const rmj_quat_key* keys = ch->rot_keys;
            rmj_u32 n = ch->rot_count;
            if (n == 1U || t <= keys[0].time) {
                tr.rot = safe_quat_norm(keys[0].value);
            } else if (t >= keys[n - 1U].time) {
                tr.rot = safe_quat_norm(keys[n - 1U].value);
            } else {
                rmj_u32 lo = 0U, hi = n - 1U;
                while (lo + 1U < hi) {
                    rmj_u32 mid = lo + (hi - lo) / 2U;
                    if (keys[mid].time <= t) lo = mid;
                    else hi = mid;
                }
                if (ch->interp == RMJ_ANIM_INTERP_STEP) {
                    tr.rot = safe_quat_norm(keys[lo].value);
                } else {
                    rmj_f32 span = keys[hi].time - keys[lo].time;
                    rmj_f32 a = (span > 1e-8f) ? ((t - keys[lo].time) / span) : 1.0f;
                    if (a < 0.0f) a = 0.0f;
                    if (a > 1.0f) a = 1.0f;
                    tr.rot = safe_quat_norm(rmj_quat_slerp(keys[lo].value, keys[hi].value, a));
                }
            }
        }
    }
    return tr;
}

static rmj_f32 wrap_time_rm(rmj_f32 t, rmj_f32 dur, bool loop) {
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

static rmj_quat filter_rot_for_mode(rmj_quat q, rmj_u32 flags, rmj_vec3 up_u) {
    if (flags & RMJ_RM_FLAG_ROT_FULL) return safe_quat_norm(q);
    if (flags & RMJ_RM_FLAG_ROT_YAW)  return extract_twist_around_axis(safe_quat_norm(q), up_u);
    return rmj_quat_id();
}

rmj_result rmj_root_motion_extract_clip(const rmj_anim_clip_registry* clip_reg,
                                        rmj_anim_clip_h clip,
                                        rmj_f32 prev_time,
                                        rmj_f32 signed_dt,
                                        bool looping,
                                        const rmj_transform* bind_root_local,
                                        const rmj_root_motion_desc* desc,
                                        rmj_root_motion_delta* out_delta) {
    if (!clip_reg || !desc || !out_delta || !isfinite(prev_time) || !isfinite(signed_dt) ||
        !v3_finite(desc->up_axis)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (desc->mode < RMJ_ROOT_MOTION_DISABLED || desc->mode > RMJ_ROOT_MOTION_CONSUME_ONLY) {
        return RMJ_ERR_INVALID_ARG;
    }
    const rmj_anim_clip_data* c = rmj_anim_clip_get_data(clip_reg, clip);
    if (!c) return RMJ_ERR_STALE_HANDLE;

    memset(out_delta, 0, sizeof(*out_delta));
    out_delta->delta_rot = rmj_quat_id();
    if (desc->mode == RMJ_ROOT_MOTION_DISABLED || desc->flags == RMJ_RM_FLAG_NONE ||
        c->duration <= 0.0f || fabsf(signed_dt) <= 1e-8f) {
        return RMJ_OK;
    }

    rmj_f32 dur = c->duration;
    rmj_f64 dur_d = (rmj_f64)dur;
    rmj_vec3 up_u = (rmj_v3_len_sq(desc->up_axis) > 1e-8f)
        ? rmj_v3_norm(desc->up_axis) : rmj_v3(0.0f, 1.0f, 0.0f);

    rmj_f32 t0 = wrap_time_rm(prev_time, dur, looping);
    rmj_f64 raw_end_d = looping ? ((rmj_f64)t0 + (rmj_f64)signed_dt)
                                : ((rmj_f64)prev_time + (rmj_f64)signed_dt);
    rmj_transform tr0 = sample_root_at_time(c, bind_root_local, desc->root_bone, t0);
    rmj_quat r0 = filter_rot_for_mode(tr0.rot, desc->flags, up_u);
    rmj_vec3 dp = rmj_v3(0.0f, 0.0f, 0.0f);
    rmj_quat filtered_dr = rmj_quat_id();

    if (!looping) {
        rmj_f32 t1 = (raw_end_d <= 0.0) ? 0.0f : ((raw_end_d >= dur_d) ? dur : (rmj_f32)raw_end_d);
        rmj_transform tr1 = sample_root_at_time(c, bind_root_local, desc->root_bone, t1);
        rmj_quat r1 = filter_rot_for_mode(tr1.rot, desc->flags, up_u);
        dp = rmj_v3_sub(tr1.pos, tr0.pos);
        filtered_dr = rmj_quat_norm(rmj_quat_mul(r1, rmj_quat_conj(r0)));
    } else {
        rmj_transform tr_start = sample_root_at_time(c, bind_root_local, desc->root_bone, 0.0f);
        rmj_transform tr_end   = sample_root_at_time(c, bind_root_local, desc->root_bone, dur);
        rmj_quat r_start = filter_rot_for_mode(tr_start.rot, desc->flags, up_u);
        rmj_quat r_end   = filter_rot_for_mode(tr_end.rot, desc->flags, up_u);
        rmj_vec3 cycle_dp = rmj_v3_sub(tr_end.pos, tr_start.pos);
        rmj_quat cycle_dr = rmj_quat_norm(rmj_quat_mul(r_end, rmj_quat_conj(r_start)));

        if (signed_dt > 0.0f) {
            if (raw_end_d < dur_d) {
                rmj_f32 t1 = (rmj_f32)raw_end_d;
                rmj_transform tr1 = sample_root_at_time(c, bind_root_local, desc->root_bone, t1);
                rmj_quat r1 = filter_rot_for_mode(tr1.rot, desc->flags, up_u);
                dp = rmj_v3_sub(tr1.pos, tr0.pos);
                filtered_dr = rmj_quat_norm(rmj_quat_mul(r1, rmj_quat_conj(r0)));
            } else {
                rmj_f64 k_total = floor(raw_end_d / dur_d);
                rmj_f64 full_d = (k_total >= 1.0) ? (k_total - 1.0) : 0.0;
                rmj_f64 max_loops = 1e9;
                if (full_d > max_loops) full_d = max_loops;
                rmj_u64 full_n = (rmj_u64)full_d;
                rmj_f64 rem_d = raw_end_d - k_total * dur_d;
                if (rem_d < 0.0) rem_d = 0.0;
                if (rem_d > dur_d) rem_d = dur_d;
                rmj_f32 t1 = (rmj_f32)rem_d;
                rmj_transform tr1 = sample_root_at_time(c, bind_root_local, desc->root_bone, t1);
                rmj_quat r1 = filter_rot_for_mode(tr1.rot, desc->flags, up_u);

                /* Tail [t0 -> dur] + full_n * [0 -> dur] + head [0 -> t1] */
                dp = rmj_v3_add(rmj_v3_sub(tr_end.pos, tr0.pos),
                                rmj_v3_add(rmj_v3_scale(cycle_dp, (rmj_f32)full_n),
                                           rmj_v3_sub(tr1.pos, tr_start.pos)));
                rmj_quat tail_dr = rmj_quat_norm(rmj_quat_mul(r_end, rmj_quat_conj(r0)));
                rmj_quat mid_dr  = quat_pow_u64(cycle_dr, full_n);
                rmj_quat head_dr = rmj_quat_norm(rmj_quat_mul(r1, rmj_quat_conj(r_start)));
                filtered_dr = rmj_quat_norm(rmj_quat_mul(head_dr, rmj_quat_mul(mid_dr, tail_dr)));
            }
        } else {
            /* Reverse looping: raw_end_d < t0 */
            if (raw_end_d >= 0.0) {
                rmj_f32 t1 = (rmj_f32)raw_end_d;
                rmj_transform tr1 = sample_root_at_time(c, bind_root_local, desc->root_bone, t1);
                rmj_quat r1 = filter_rot_for_mode(tr1.rot, desc->flags, up_u);
                dp = rmj_v3_sub(tr1.pos, tr0.pos);
                filtered_dr = rmj_quat_norm(rmj_quat_mul(r1, rmj_quat_conj(r0)));
            } else {
                /* Map negative raw_end_d continuously into t1 in (0, dur] so exact -k*dur matches */
                rmj_f64 over_d = -raw_end_d;
                rmj_f64 full_d = floor(over_d / dur_d);
                rmj_f64 rem_d = over_d - full_d * dur_d;
                rmj_f64 max_loops = 1e9;
                if (full_d > max_loops) full_d = max_loops;
                rmj_u64 full_n = (rmj_u64)full_d;
                rmj_f64 t1_d = (rem_d <= 0.0) ? dur_d : (dur_d - rem_d);
                if (t1_d < 0.0) t1_d = 0.0;
                if (t1_d > dur_d) t1_d = dur_d;
                rmj_f32 t1 = (rmj_f32)t1_d;
                rmj_transform tr1 = sample_root_at_time(c, bind_root_local, desc->root_bone, t1);
                rmj_quat r1 = filter_rot_for_mode(tr1.rot, desc->flags, up_u);
                rmj_quat inv_cycle_dr = rmj_quat_conj(cycle_dr);

                /* Backward [t0 -> 0] + full_n * [dur -> 0] + backward [dur -> t1] */
                dp = rmj_v3_add(rmj_v3_sub(tr_start.pos, tr0.pos),
                                rmj_v3_add(rmj_v3_scale(rmj_v3_neg(cycle_dp), (rmj_f32)full_n),
                                           rmj_v3_sub(tr1.pos, tr_end.pos)));
                rmj_quat tail_dr = rmj_quat_norm(rmj_quat_mul(r_start, rmj_quat_conj(r0)));
                rmj_quat mid_dr  = quat_pow_u64(inv_cycle_dr, full_n);
                rmj_quat head_dr = rmj_quat_norm(rmj_quat_mul(r1, rmj_quat_conj(r_end)));
                filtered_dr = rmj_quat_norm(rmj_quat_mul(head_dr, rmj_quat_mul(mid_dr, tail_dr)));
            }
        }
    }

    if ((desc->flags & RMJ_RM_FLAG_POS_X) == 0U) dp.x = 0.0f;
    if ((desc->flags & RMJ_RM_FLAG_POS_Y) == 0U) dp.y = 0.0f;
    if ((desc->flags & RMJ_RM_FLAG_POS_Z) == 0U) dp.z = 0.0f;

    if (filtered_dr.w < 0.0f) {
        filtered_dr = (rmj_quat){ -filtered_dr.x, -filtered_dr.y, -filtered_dr.z, -filtered_dr.w };
    }

    out_delta->delta_pos = dp;
    out_delta->heading_delta_pos = rmj_quat_rotate_v3(rmj_quat_conj(r0), dp);
    out_delta->delta_rot = filtered_dr;
    out_delta->has_motion = (rmj_v3_len_sq(dp) > 1e-12f) ||
                            (fabsf(1.0f - filtered_dr.w) > 1e-7f);
    return RMJ_OK;
}

rmj_result rmj_root_motion_strip_pose(rmj_anim_pose* pose,
                                      const rmj_transform* bind_root_local,
                                      const rmj_root_motion_desc* desc) {
    if (!pose || !pose->local_transforms || !desc || !v3_finite(desc->up_axis)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (desc->mode < RMJ_ROOT_MOTION_DISABLED || desc->mode > RMJ_ROOT_MOTION_CONSUME_ONLY) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (desc->root_bone >= pose->bone_count) return RMJ_ERR_INVALID_ARG;
    if (desc->mode != RMJ_ROOT_MOTION_EXTRACT || desc->flags == RMJ_RM_FLAG_NONE) {
        return RMJ_OK;
    }

    rmj_transform ref = bind_root_local ? *bind_root_local : rmj_transform_id();
    rmj_transform* root = &pose->local_transforms[desc->root_bone];
    if (desc->flags & RMJ_RM_FLAG_POS_X) root->pos.x = ref.pos.x;
    if (desc->flags & RMJ_RM_FLAG_POS_Y) root->pos.y = ref.pos.y;
    if (desc->flags & RMJ_RM_FLAG_POS_Z) root->pos.z = ref.pos.z;

    if (desc->flags & RMJ_RM_FLAG_ROT_FULL) {
        root->rot = safe_quat_norm(ref.rot);
    } else if (desc->flags & RMJ_RM_FLAG_ROT_YAW) {
        rmj_vec3 up_u = (rmj_v3_len_sq(desc->up_axis) > 1e-8f)
            ? rmj_v3_norm(desc->up_axis) : rmj_v3(0.0f, 1.0f, 0.0f);
        rmj_quat cur_r = safe_quat_norm(root->rot);
        rmj_quat yaw = extract_twist_around_axis(cur_r, up_u);
        rmj_quat ref_yaw = extract_twist_around_axis(safe_quat_norm(ref.rot), up_u);
        /* Remove bone's yaw twist while preserving pitch/roll lean & reference yaw */
        root->rot = rmj_quat_norm(rmj_quat_mul(ref_yaw, rmj_quat_mul(rmj_quat_conj(yaw), cur_r)));
    }
    pose->globals_valid = false;
    pose->skin_valid = false;
    return RMJ_OK;
}

rmj_result rmj_root_motion_apply_to_transform(rmj_transform* io_character_tr,
                                              const rmj_root_motion_delta* delta,
                                              bool apply_pos,
                                              bool apply_rot) {
    if (!io_character_tr || !delta || !v3_finite(delta->heading_delta_pos) ||
        !isfinite(delta->delta_rot.x) || !isfinite(delta->delta_rot.y) ||
        !isfinite(delta->delta_rot.z) || !isfinite(delta->delta_rot.w) ||
        rmj_quat_dot(delta->delta_rot, delta->delta_rot) < 1e-8f ||
        !isfinite(io_character_tr->rot.x) || !isfinite(io_character_tr->rot.y) ||
        !isfinite(io_character_tr->rot.z) || !isfinite(io_character_tr->rot.w) ||
        rmj_quat_dot(io_character_tr->rot, io_character_tr->rot) < 1e-8f) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_quat cur_rot = rmj_quat_norm(io_character_tr->rot);
    if (apply_pos) {
        rmj_vec3 world_dp = rmj_quat_rotate_v3(cur_rot, delta->heading_delta_pos);
        io_character_tr->pos = rmj_v3_add(io_character_tr->pos, world_dp);
    }
    if (apply_rot) {
        io_character_tr->rot = rmj_quat_norm(rmj_quat_mul(delta->delta_rot, cur_rot));
    }
    return RMJ_OK;
}
