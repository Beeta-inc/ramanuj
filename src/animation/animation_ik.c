#include "ramanuj/animation/animation_ik.h"

#include <math.h>
#include <string.h>

static bool v3_finite(rmj_vec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static bool q_finite(rmj_quat q) {
    return isfinite(q.x) && isfinite(q.y) && isfinite(q.z) && isfinite(q.w);
}

static rmj_f32 clampf(rmj_f32 v, rmj_f32 lo, rmj_f32 hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static rmj_vec3 mat4_pos(rmj_mat4 m) {
    return rmj_v3(m.m[12], m.m[13], m.m[14]);
}

static rmj_quat mat4_rot_unit(rmj_mat4 m) {
    rmj_vec3 c0 = rmj_v3(m.m[0], m.m[1], m.m[2]);
    rmj_vec3 c1 = rmj_v3(m.m[4], m.m[5], m.m[6]);
    rmj_vec3 c2 = rmj_v3(m.m[8], m.m[9], m.m[10]);
    rmj_f32 l0 = rmj_v3_len(c0), l1 = rmj_v3_len(c1), l2 = rmj_v3_len(c2);
    if (l0 < 1e-6f || l1 < 1e-6f || l2 < 1e-6f) return rmj_quat_id();
    c0 = rmj_v3_scale(c0, 1.0f / l0);
    c1 = rmj_v3_scale(c1, 1.0f / l1);
    c2 = rmj_v3_scale(c2, 1.0f / l2);
    if (rmj_v3_dot(c0, rmj_v3_cross(c1, c2)) < 0.0f) {
        c0 = rmj_v3_neg(c0);
    }
    rmj_mat4 rm = rmj_mat4_id();
    rm.m[0] = c0.x; rm.m[1] = c0.y; rm.m[2] = c0.z;
    rm.m[4] = c1.x; rm.m[5] = c1.y; rm.m[6] = c1.z;
    rm.m[8] = c2.x; rm.m[9] = c2.y; rm.m[10] = c2.z;
    rmj_quat q = rmj_mat4_to_quat(rm);
    return (rmj_quat_dot(q, q) > 1e-12f) ? rmj_quat_norm(q) : rmj_quat_id();
}

static rmj_quat quat_from_to_unit(rmj_vec3 from_u, rmj_vec3 to_u) {
    rmj_f32 d = clampf(rmj_v3_dot(from_u, to_u), -1.0f, 1.0f);
    if (d >= 1.0f - 1e-6f) return rmj_quat_id();
    if (d <= -1.0f + 1e-6f) {
        rmj_vec3 ref = (fabsf(from_u.x) < 0.9f) ? rmj_v3(1.0f, 0.0f, 0.0f) : rmj_v3(0.0f, 1.0f, 0.0f);
        rmj_vec3 axis = rmj_v3_norm_fallback(rmj_v3_cross(from_u, ref), rmj_v3(0.0f, 1.0f, 0.0f));
        return (rmj_quat){ axis.x, axis.y, axis.z, 0.0f };
    }
    rmj_vec3 c = rmj_v3_cross(from_u, to_u);
    return rmj_quat_norm((rmj_quat){ c.x, c.y, c.z, 1.0f + d });
}

static rmj_quat get_parent_global_rot(const rmj_anim_pose* pose,
                                      const rmj_skeleton_registry* skel_reg,
                                      rmj_skeleton_h skel,
                                      rmj_u32 bone) {
    rmj_u32 p = rmj_skeleton_get_bone_parent(skel_reg, skel, bone);
    if (p == RMJ_BONE_NO_PARENT || p >= pose->bone_count) return rmj_quat_id();
    return mat4_rot_unit(pose->global_matrices[p]);
}

static void apply_model_delta_to_bone(rmj_anim_pose* pose,
                                      const rmj_skeleton_registry* skel_reg,
                                      rmj_skeleton_h skel,
                                      rmj_u32 bone,
                                      rmj_quat q_delta_model,
                                      rmj_f32 weight) {
    rmj_quat qp = get_parent_global_rot(pose, skel_reg, skel, bone);
    rmj_quat q_orig_local = rmj_quat_norm(pose->local_transforms[bone].rot);
    rmj_quat q_global_new = rmj_quat_norm(rmj_quat_mul(q_delta_model, rmj_quat_mul(qp, q_orig_local)));
    rmj_quat q_new_local = rmj_quat_norm(rmj_quat_mul(rmj_quat_conj(qp), q_global_new));
    pose->local_transforms[bone].rot = (weight >= 1.0f - 1e-6f)
        ? q_new_local : rmj_quat_slerp(q_orig_local, q_new_local, weight);
    pose->globals_valid = false;
    pose->skin_valid = false;
}

static rmj_result ensure_globals(rmj_anim_pose* pose,
                                 const rmj_skeleton_registry* skel_reg,
                                 rmj_skeleton_h skel) {
    if (!pose || !pose->local_transforms || !pose->global_matrices || !skel_reg) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_u32 bc = rmj_skeleton_bone_count(skel_reg, skel);
    if (bc == 0U) return RMJ_ERR_STALE_HANDLE;
    if (pose->bone_count < bc) return RMJ_ERR_CAPACITY;
    if (!pose->globals_valid) {
        return rmj_anim_pose_eval(pose, skel_reg, skel, false);
    }
    return RMJ_OK;
}

static rmj_vec3 perpendicular_fallback(rmj_vec3 dir_u, rmj_vec3 preferred, rmj_vec3 secondary) {
    rmj_vec3 p = rmj_v3_sub(preferred, rmj_v3_scale(dir_u, rmj_v3_dot(preferred, dir_u)));
    if (rmj_v3_len_sq(p) > 1e-8f) return rmj_v3_norm(p);
    rmj_vec3 s = rmj_v3_sub(secondary, rmj_v3_scale(dir_u, rmj_v3_dot(secondary, dir_u)));
    if (rmj_v3_len_sq(s) > 1e-8f) return rmj_v3_norm(s);
    rmj_vec3 ref = (fabsf(dir_u.x) < 0.9f) ? rmj_v3(1.0f, 0.0f, 0.0f) : rmj_v3(0.0f, 1.0f, 0.0f);
    return rmj_v3_norm(rmj_v3_cross(dir_u, ref));
}

rmj_result rmj_ik_solve_two_bone(rmj_anim_pose* pose,
                                 const rmj_skeleton_registry* skel_reg,
                                 rmj_skeleton_h skel,
                                 const rmj_ik_two_bone_desc* desc) {
    if (!pose || !skel_reg || !desc || !v3_finite(desc->target_pos) ||
        !v3_finite(desc->pole_pos) || !isfinite(desc->weight) || !isfinite(desc->max_extension)) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_f32 max_ext = (desc->max_extension == 0.0f) ? 0.9999f : desc->max_extension;
    if (max_ext <= 0.5f || max_ext > 1.0f) return RMJ_ERR_INVALID_ARG;

    rmj_result r = ensure_globals(pose, skel_reg, skel);
    if (!rmj_result_is_ok(r)) return r;

    rmj_u32 bc = rmj_skeleton_bone_count(skel_reg, skel);
    if (desc->root_bone >= bc || desc->mid_bone >= bc || desc->tip_bone >= bc) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (rmj_skeleton_get_bone_parent(skel_reg, skel, desc->mid_bone) != desc->root_bone ||
        rmj_skeleton_get_bone_parent(skel_reg, skel, desc->tip_bone) != desc->mid_bone) {
        return RMJ_ERR_INVALID_ARG;
    }

    rmj_f32 w = clampf(desc->weight, 0.0f, 1.0f);
    if (w <= 1e-6f) return RMJ_OK;

    rmj_vec3 p_root = mat4_pos(pose->global_matrices[desc->root_bone]);
    rmj_vec3 p_mid  = mat4_pos(pose->global_matrices[desc->mid_bone]);
    rmj_vec3 p_tip  = mat4_pos(pose->global_matrices[desc->tip_bone]);

    rmj_f32 l1 = rmj_v3_dist(p_mid, p_root);
    rmj_f32 l2 = rmj_v3_dist(p_tip, p_mid);
    if (l1 < 1e-5f || l2 < 1e-5f) return RMJ_ERR_INVALID_STATE;

    rmj_vec3 to_target = rmj_v3_sub(desc->target_pos, p_root);
    rmj_f32 raw_d = rmj_v3_len(to_target);
    if (raw_d < 1e-5f) return RMJ_OK;
    rmj_vec3 dir_t = rmj_v3_scale(to_target, 1.0f / raw_d);

    rmj_f32 min_d = fabsf(l1 - l2) + 1e-4f * (l1 + l2);
    rmj_f32 max_d = (l1 + l2) * max_ext;
    if (min_d > max_d) min_d = max_d;
    rmj_f32 d = clampf(raw_d, min_d, max_d);

    rmj_f32 cos_a = clampf((l1 * l1 + d * d - l2 * l2) / (2.0f * l1 * d), -1.0f, 1.0f);
    rmj_f32 sin_a = sqrtf(fmaxf(0.0f, 1.0f - cos_a * cos_a));

    rmj_vec3 bend_normal = perpendicular_fallback(
        dir_t,
        rmj_v3_sub(desc->pole_pos, p_root),
        rmj_v3_sub(p_mid, p_root)
    );
    rmj_vec3 p_mid_new = rmj_v3_add(p_root, rmj_v3_add(rmj_v3_scale(dir_t, l1 * cos_a),
                                                       rmj_v3_scale(bend_normal, l1 * sin_a)));
    rmj_vec3 p_tip_new = rmj_v3_add(p_root, rmj_v3_scale(dir_t, d));

    rmj_quat orig_root_q = pose->local_transforms[desc->root_bone].rot;
    rmj_quat orig_mid_q  = pose->local_transforms[desc->mid_bone].rot;

    /* Step 1: rotate root bone so upper segment points directly toward p_mid_new */
    rmj_vec3 u1_cur = rmj_v3_scale(rmj_v3_sub(p_mid, p_root), 1.0f / l1);
    rmj_vec3 u1_new = rmj_v3_norm_fallback(rmj_v3_sub(p_mid_new, p_root), u1_cur);
    apply_model_delta_to_bone(pose, skel_reg, skel, desc->root_bone,
                              quat_from_to_unit(u1_cur, u1_new), 1.0f);
    r = rmj_anim_pose_eval(pose, skel_reg, skel, false);
    if (!rmj_result_is_ok(r)) return r;

    /* Step 2: rotate mid bone so lower segment points directly toward p_tip_new */
    rmj_vec3 p_mid_after = mat4_pos(pose->global_matrices[desc->mid_bone]);
    rmj_vec3 p_tip_after = mat4_pos(pose->global_matrices[desc->tip_bone]);
    rmj_vec3 u2_cur = rmj_v3_norm_fallback(rmj_v3_sub(p_tip_after, p_mid_after), rmj_v3(0.0f, -1.0f, 0.0f));
    rmj_vec3 u2_new = rmj_v3_norm_fallback(rmj_v3_sub(p_tip_new, p_mid_after), u2_cur);
    apply_model_delta_to_bone(pose, skel_reg, skel, desc->mid_bone,
                              quat_from_to_unit(u2_cur, u2_new), 1.0f);

    if (w < 1.0f - 1e-6f) {
        pose->local_transforms[desc->root_bone].rot = rmj_quat_slerp(
            rmj_quat_norm(orig_root_q), pose->local_transforms[desc->root_bone].rot, w);
        pose->local_transforms[desc->mid_bone].rot = rmj_quat_slerp(
            rmj_quat_norm(orig_mid_q), pose->local_transforms[desc->mid_bone].rot, w);
    }
    return rmj_anim_pose_eval(pose, skel_reg, skel, false);
}

rmj_result rmj_ik_solve_look_at(rmj_anim_pose* pose,
                                const rmj_skeleton_registry* skel_reg,
                                rmj_skeleton_h skel,
                                const rmj_ik_look_at_desc* desc) {
    if (!pose || !skel_reg || !desc || !v3_finite(desc->local_forward) ||
        !v3_finite(desc->local_up) || !v3_finite(desc->target_pos) ||
        !v3_finite(desc->world_up) || !isfinite(desc->max_angle_rad) || !isfinite(desc->weight)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (rmj_v3_len_sq(desc->local_forward) < 1e-8f) return RMJ_ERR_INVALID_ARG;
    rmj_f32 max_ang = (desc->max_angle_rad == 0.0f) ? RMJ_PI : desc->max_angle_rad;
    if (max_ang <= 0.0f || max_ang > RMJ_PI + 1e-5f) return RMJ_ERR_INVALID_ARG;

    rmj_result r = ensure_globals(pose, skel_reg, skel);
    if (!rmj_result_is_ok(r)) return r;

    rmj_u32 bc = rmj_skeleton_bone_count(skel_reg, skel);
    if (desc->bone >= bc) return RMJ_ERR_INVALID_ARG;
    rmj_f32 w = clampf(desc->weight, 0.0f, 1.0f);
    if (w <= 1e-6f) return RMJ_OK;

    rmj_vec3 pos = mat4_pos(pose->global_matrices[desc->bone]);
    rmj_vec3 to_tgt = rmj_v3_sub(desc->target_pos, pos);
    if (rmj_v3_len_sq(to_tgt) < 1e-8f) return RMJ_OK;
    rmj_vec3 des_fwd = rmj_v3_norm(to_tgt);

    rmj_quat q_cur_model = mat4_rot_unit(pose->global_matrices[desc->bone]);
    rmj_vec3 local_fwd_u = rmj_v3_norm(desc->local_forward);
    rmj_vec3 cur_fwd = rmj_v3_norm(rmj_quat_rotate_v3(q_cur_model, local_fwd_u));

    /* Clamp angular deviation against max_angle_rad */
    rmj_f32 dot = clampf(rmj_v3_dot(cur_fwd, des_fwd), -1.0f, 1.0f);
    rmj_f32 ang = acosf(dot);
    rmj_vec3 clamped_fwd = des_fwd;
    if (ang > max_ang) {
        rmj_quat q_full = quat_from_to_unit(cur_fwd, des_fwd);
        rmj_quat q_clamp = rmj_quat_slerp(rmj_quat_id(), q_full, max_ang / ang);
        clamped_fwd = rmj_v3_norm(rmj_quat_rotate_v3(q_clamp, cur_fwd));
    }

    rmj_quat orig_local = rmj_quat_norm(pose->local_transforms[desc->bone].rot);
    rmj_quat q_delta = quat_from_to_unit(cur_fwd, clamped_fwd);
    apply_model_delta_to_bone(pose, skel_reg, skel, desc->bone, q_delta, 1.0f);

    /* Optional roll-free up alignment around clamped_fwd at full weight before final SLERP */
    if (desc->preserve_up && rmj_v3_len_sq(desc->local_up) > 1e-8f) {
        r = rmj_anim_pose_eval(pose, skel_reg, skel, false);
        if (!rmj_result_is_ok(r)) return r;
        rmj_vec3 w_up = (rmj_v3_len_sq(desc->world_up) > 1e-8f)
            ? rmj_v3_norm(desc->world_up) : rmj_v3(0.0f, 1.0f, 0.0f);
        rmj_vec3 tgt_up_proj = rmj_v3_sub(w_up, rmj_v3_scale(clamped_fwd, rmj_v3_dot(w_up, clamped_fwd)));
        rmj_quat q_after = mat4_rot_unit(pose->global_matrices[desc->bone]);
        rmj_vec3 cur_up = rmj_quat_rotate_v3(q_after, rmj_v3_norm(desc->local_up));
        rmj_vec3 cur_up_proj = rmj_v3_sub(cur_up, rmj_v3_scale(clamped_fwd, rmj_v3_dot(cur_up, clamped_fwd)));
        if (rmj_v3_len_sq(tgt_up_proj) > 1e-6f && rmj_v3_len_sq(cur_up_proj) > 1e-6f) {
            rmj_quat q_twist = quat_from_to_unit(rmj_v3_norm(cur_up_proj), rmj_v3_norm(tgt_up_proj));
            apply_model_delta_to_bone(pose, skel_reg, skel, desc->bone, q_twist, 1.0f);
        }
    }
    if (w < 1.0f - 1e-6f) {
        pose->local_transforms[desc->bone].rot = rmj_quat_slerp(
            orig_local, pose->local_transforms[desc->bone].rot, w);
    }
    return rmj_anim_pose_eval(pose, skel_reg, skel, false);
}

rmj_result rmj_ik_solve_foot_placement(rmj_anim_pose* pose,
                                       const rmj_skeleton_registry* skel_reg,
                                       rmj_skeleton_h skel,
                                       const rmj_ik_foot_desc* desc) {
    if (!pose || !skel_reg || !desc || !v3_finite(desc->ground_pos) ||
        !v3_finite(desc->ground_normal) || !v3_finite(desc->pole_pos) ||
        !v3_finite(desc->ankle_up_axis) || !isfinite(desc->sole_offset) ||
        desc->sole_offset < 0.0f || !isfinite(desc->max_slope_rad) || !isfinite(desc->weight)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (rmj_v3_len_sq(desc->ground_normal) < 1e-8f) return RMJ_ERR_INVALID_ARG;
    rmj_f32 max_slope = (desc->max_slope_rad == 0.0f) ? RMJ_HALF_PI : desc->max_slope_rad;
    if (max_slope <= 0.0f || max_slope > RMJ_HALF_PI + 1e-5f) return RMJ_ERR_INVALID_ARG;

    rmj_vec3 gn = rmj_v3_norm(desc->ground_normal);
    rmj_vec3 world_up = rmj_v3(0.0f, 1.0f, 0.0f);
    rmj_f32 d = clampf(rmj_v3_dot(world_up, gn), -1.0f, 1.0f);
    rmj_f32 ang = acosf(d);
    if (ang > max_slope) {
        rmj_quat q_tilt = rmj_quat_slerp(rmj_quat_id(), quat_from_to_unit(world_up, gn), max_slope / ang);
        gn = rmj_v3_norm(rmj_quat_rotate_v3(q_tilt, world_up));
    }

    rmj_ik_two_bone_desc tb = {
        desc->hip_bone, desc->knee_bone, desc->ankle_bone,
        rmj_v3_add(desc->ground_pos, rmj_v3_scale(gn, desc->sole_offset)),
        desc->pole_pos, desc->weight, desc->max_extension
    };
    rmj_result r = rmj_ik_solve_two_bone(pose, skel_reg, skel, &tb);
    if (!rmj_result_is_ok(r)) return r;

    rmj_f32 w = clampf(desc->weight, 0.0f, 1.0f);
    if (w > 1e-6f && rmj_v3_len_sq(desc->ankle_up_axis) > 1e-8f) {
        rmj_quat q_ankle = mat4_rot_unit(pose->global_matrices[desc->ankle_bone]);
        rmj_vec3 cur_up = rmj_v3_norm(rmj_quat_rotate_v3(q_ankle, rmj_v3_norm(desc->ankle_up_axis)));
        rmj_quat q_align = quat_from_to_unit(cur_up, gn);
        apply_model_delta_to_bone(pose, skel_reg, skel, desc->ankle_bone, q_align, w);
        r = rmj_anim_pose_eval(pose, skel_reg, skel, false);
    }
    return r;
}

rmj_result rmj_ik_solve_hand_target(rmj_anim_pose* pose,
                                    const rmj_skeleton_registry* skel_reg,
                                    rmj_skeleton_h skel,
                                    const rmj_ik_hand_desc* desc) {
    if (!pose || !skel_reg || !desc || !isfinite(desc->weight)) return RMJ_ERR_INVALID_ARG;
    if (desc->has_target_rot && (!q_finite(desc->target_rot) ||
        rmj_quat_dot(desc->target_rot, desc->target_rot) < 1e-8f)) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_ik_two_bone_desc tb = {
        desc->upper_bone, desc->lower_bone, desc->hand_bone,
        desc->target_pos, desc->pole_pos, desc->weight, desc->max_extension
    };
    rmj_result r = rmj_ik_solve_two_bone(pose, skel_reg, skel, &tb);
    if (!rmj_result_is_ok(r)) return r;

    rmj_f32 w = clampf(desc->weight, 0.0f, 1.0f);
    if (desc->has_target_rot && w > 1e-6f) {
        rmj_quat q_parent = get_parent_global_rot(pose, skel_reg, skel, desc->hand_bone);
        rmj_quat q_orig = rmj_quat_norm(pose->local_transforms[desc->hand_bone].rot);
        rmj_quat q_target_local = rmj_quat_norm(rmj_quat_mul(rmj_quat_conj(q_parent),
                                                             rmj_quat_norm(desc->target_rot)));
        pose->local_transforms[desc->hand_bone].rot = rmj_quat_slerp(q_orig, q_target_local, w);
        r = rmj_anim_pose_eval(pose, skel_reg, skel, false);
    }
    return r;
}

rmj_result rmj_ik_solve_fabrik(rmj_anim_pose* pose,
                               const rmj_skeleton_registry* skel_reg,
                               rmj_skeleton_h skel,
                               const rmj_ik_fabrik_desc* desc) {
    if (!pose || !skel_reg || !desc || !desc->chain_bones ||
        desc->chain_length < 2U || desc->chain_length > RMJ_IK_MAX_FABRIK_CHAIN ||
        !v3_finite(desc->target_pos) || !isfinite(desc->tolerance) ||
        desc->tolerance < 0.0f || !isfinite(desc->weight)) {
        return RMJ_ERR_INVALID_ARG;
    }

    rmj_result r = ensure_globals(pose, skel_reg, skel);
    if (!rmj_result_is_ok(r)) return r;

    rmj_u32 bc = rmj_skeleton_bone_count(skel_reg, skel);
    rmj_u32 n = desc->chain_length;
    for (rmj_u32 i = 0U; i < n; ++i) {
        if (desc->chain_bones[i] >= bc) return RMJ_ERR_INVALID_ARG;
        if (i > 0U && rmj_skeleton_get_bone_parent(skel_reg, skel, desc->chain_bones[i]) !=
                      desc->chain_bones[i - 1U]) {
            return RMJ_ERR_INVALID_ARG;
        }
    }

    rmj_f32 w = clampf(desc->weight, 0.0f, 1.0f);
    if (w <= 1e-6f) return RMJ_OK;

    rmj_vec3 pos[RMJ_IK_MAX_FABRIK_CHAIN];
    rmj_f32  seg[RMJ_IK_MAX_FABRIK_CHAIN];
    rmj_quat orig_rots[RMJ_IK_MAX_FABRIK_CHAIN];
    rmj_f32  total_len = 0.0f;

    for (rmj_u32 i = 0U; i < n; ++i) {
        pos[i] = mat4_pos(pose->global_matrices[desc->chain_bones[i]]);
        orig_rots[i] = rmj_quat_norm(pose->local_transforms[desc->chain_bones[i]].rot);
    }
    for (rmj_u32 i = 0U; i + 1U < n; ++i) {
        seg[i] = rmj_v3_dist(pos[i + 1U], pos[i]);
        if (seg[i] < 1e-5f) return RMJ_ERR_INVALID_STATE;
        total_len += seg[i];
    }

    rmj_vec3 root_origin = pos[0];
    rmj_f32 to_tgt_len = rmj_v3_dist(desc->target_pos, root_origin);
    if (to_tgt_len >= total_len) {
        rmj_vec3 dir = rmj_v3_norm_fallback(rmj_v3_sub(desc->target_pos, root_origin),
                                            rmj_v3(0.0f, 1.0f, 0.0f));
        for (rmj_u32 i = 0U; i + 1U < n; ++i) {
            pos[i + 1U] = rmj_v3_add(pos[i], rmj_v3_scale(dir, seg[i]));
        }
    } else {
        rmj_f32 tol = (desc->tolerance == 0.0f) ? 1e-3f : desc->tolerance;
        rmj_u32 iters = (desc->max_iterations == 0U) ? 16U : desc->max_iterations;

        /* Break collinear trap when a reachable target sits straight along a straight chain */
        if (n >= 3U && to_tgt_len < total_len - tol) {
            rmj_vec3 axis = (to_tgt_len > 1e-5f)
                ? rmj_v3_scale(rmj_v3_sub(desc->target_pos, root_origin), 1.0f / to_tgt_len)
                : rmj_v3_norm_fallback(rmj_v3_sub(pos[1], root_origin), rmj_v3(0.0f, 1.0f, 0.0f));
            bool all_collinear = true;
            for (rmj_u32 i = 1U; i < n; ++i) {
                rmj_vec3 rel = rmj_v3_sub(pos[i], root_origin);
                rmj_vec3 perp = rmj_v3_sub(rel, rmj_v3_scale(axis, rmj_v3_dot(rel, axis)));
                if (rmj_v3_len_sq(perp) > 1e-6f * total_len * total_len) {
                    all_collinear = false;
                    break;
                }
            }
            if (all_collinear) {
                rmj_vec3 ref = (fabsf(axis.x) < 0.9f) ? rmj_v3(1.0f, 0.0f, 0.0f) : rmj_v3(0.0f, 0.0f, 1.0f);
                rmj_vec3 side = rmj_v3_norm(rmj_v3_cross(axis, ref));
                for (rmj_u32 i = 1U; i + 1U < n; ++i) {
                    rmj_f32 sign = (i & 1U) ? 1.0f : -1.0f;
                    pos[i] = rmj_v3_add(pos[i], rmj_v3_scale(side, sign * 0.05f * total_len));
                }
            }
        }

        for (rmj_u32 it = 0U; it < iters; ++it) {
            if (rmj_v3_dist(pos[n - 1U], desc->target_pos) <= tol) break;
            /* Backward reaching: pull tip to target */
            pos[n - 1U] = desc->target_pos;
            for (rmj_u32 i = n - 1U; i > 0U; --i) {
                rmj_vec3 d = rmj_v3_norm_fallback(rmj_v3_sub(pos[i - 1U], pos[i]),
                                                  rmj_v3(0.0f, -1.0f, 0.0f));
                pos[i - 1U] = rmj_v3_add(pos[i], rmj_v3_scale(d, seg[i - 1U]));
            }
            /* Forward reaching: anchor root at original position */
            pos[0] = root_origin;
            for (rmj_u32 i = 0U; i + 1U < n; ++i) {
                rmj_vec3 d = rmj_v3_norm_fallback(rmj_v3_sub(pos[i + 1U], pos[i]),
                                                  rmj_v3(0.0f, 1.0f, 0.0f));
                pos[i + 1U] = rmj_v3_add(pos[i], rmj_v3_scale(d, seg[i]));
            }
        }
    }

    /* Convert solved joint positions back to incremental parent-local rotations */
    for (rmj_u32 i = 0U; i + 1U < n; ++i) {
        rmj_u32 bi = desc->chain_bones[i];
        rmj_u32 ci = desc->chain_bones[i + 1U];
        rmj_vec3 cur_p = mat4_pos(pose->global_matrices[bi]);
        rmj_vec3 cur_c = mat4_pos(pose->global_matrices[ci]);
        rmj_vec3 cur_dir = rmj_v3_norm_fallback(rmj_v3_sub(cur_c, cur_p), rmj_v3(0.0f, 1.0f, 0.0f));
        rmj_vec3 des_dir = rmj_v3_norm_fallback(rmj_v3_sub(pos[i + 1U], pos[i]), cur_dir);
        apply_model_delta_to_bone(pose, skel_reg, skel, bi,
                                  quat_from_to_unit(cur_dir, des_dir), 1.0f);
        r = rmj_anim_pose_eval(pose, skel_reg, skel, false);
        if (!rmj_result_is_ok(r)) return r;
    }

    if (w < 1.0f - 1e-6f) {
        for (rmj_u32 i = 0U; i + 1U < n; ++i) {
            rmj_u32 bi = desc->chain_bones[i];
            pose->local_transforms[bi].rot = rmj_quat_slerp(
                orig_rots[i], pose->local_transforms[bi].rot, w);
        }
        r = rmj_anim_pose_eval(pose, skel_reg, skel, false);
    }
    return r;
}

rmj_result rmj_ik_solve_multi_effector(rmj_anim_pose* pose,
                                       const rmj_skeleton_registry* skel_reg,
                                       rmj_skeleton_h skel,
                                       const rmj_ik_effector_desc* effectors,
                                       rmj_u32 effector_count,
                                       bool compute_skin) {
    if (!pose || !skel_reg || (effector_count > 0U && !effectors)) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_result r = ensure_globals(pose, skel_reg, skel);
    if (!rmj_result_is_ok(r)) return r;

    for (rmj_u32 i = 0U; i < effector_count; ++i) {
        if (effectors[i].type < RMJ_IK_EFFECTOR_TWO_BONE ||
            effectors[i].type > RMJ_IK_EFFECTOR_FABRIK) {
            return RMJ_ERR_INVALID_ARG;
        }
    }

    for (rmj_u32 i = 0U; i < effector_count; ++i) {
        const rmj_ik_effector_desc* ef = &effectors[i];
        switch (ef->type) {
            case RMJ_IK_EFFECTOR_TWO_BONE:
                r = rmj_ik_solve_two_bone(pose, skel_reg, skel, &ef->params.two_bone);
                break;
            case RMJ_IK_EFFECTOR_LOOK_AT:
                r = rmj_ik_solve_look_at(pose, skel_reg, skel, &ef->params.look_at);
                break;
            case RMJ_IK_EFFECTOR_FOOT:
                r = rmj_ik_solve_foot_placement(pose, skel_reg, skel, &ef->params.foot);
                break;
            case RMJ_IK_EFFECTOR_HAND:
                r = rmj_ik_solve_hand_target(pose, skel_reg, skel, &ef->params.hand);
                break;
            case RMJ_IK_EFFECTOR_FABRIK:
                r = rmj_ik_solve_fabrik(pose, skel_reg, skel, &ef->params.fabrik);
                break;
            default:
                return RMJ_ERR_INVALID_ARG;
        }
        if (!rmj_result_is_ok(r)) return r;
    }
    return rmj_anim_pose_eval(pose, skel_reg, skel, compute_skin);
}
