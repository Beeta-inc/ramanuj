#include "ramanuj/animation/animation_graph.h"

#include <math.h>
#include <string.h>

typedef struct rmj_graph_state_slot {
    bool                        bound;
    rmj_anim_clip_h             clip;
    rmj_blend_space_h           blend_space;
    char                        param_x_name[RMJ_ANIM_SM_NAME_CAP];
    char                        param_y_name[RMJ_ANIM_SM_NAME_CAP];
    const rmj_anim_event_track* event_track;
    rmj_f32                     speed;
    bool                        looping;
} rmj_graph_state_slot;

typedef struct rmj_graph_layer_slot {
    rmj_anim_clip_h     clip;
    rmj_anim_layer_mode mode;
    rmj_bone_mask       mask;
    bool                has_mask;
    rmj_anim_pose       pose;
    rmj_anim_pose       ref_pose;
    bool                has_ref;
    rmj_f32             weight;
    rmj_f32             speed;
    bool                looping;
    rmj_f32             time_sec;
} rmj_graph_layer_slot;

struct rmj_anim_graph {
    const rmj_allocator*            alloc;
    rmj_u64                         instance_id;
    const rmj_skeleton_registry*    skel_reg;
    rmj_skeleton_h                  skeleton;
    const rmj_anim_clip_registry*   clip_reg;
    const rmj_anim_sm_registry*     sm_reg;
    rmj_anim_sm_h                   sm_def;
    const rmj_blend_space_registry* bs_reg;
    rmj_anim_sm_instance*           sm_inst;

    rmj_u32                         bone_count;
    rmj_u32                         state_count;
    rmj_graph_state_slot*           states;

    rmj_graph_layer_slot            layers[RMJ_ANIM_GRAPH_MAX_LAYERS];
    rmj_u32                         layer_count;

    rmj_ik_effector_desc            ik_effectors[RMJ_ANIM_GRAPH_MAX_IK];
    rmj_u32                         ik_count;

    rmj_root_motion_desc            root_motion;
    rmj_transform                   bind_root_local;

    rmj_anim_pose                   out_pose;
    rmj_anim_pose                   scratch_pose;
    rmj_anim_pose                   bs_pose;
    bool                            has_bs_pose;

    rmj_u32                         prev_state;
    rmj_f32                         state_track_time;
    rmj_f32                         bs_norm_time;
    bool                            first_frame;
    rmj_usize                       owned_bytes;
};

static rmj_f32 wrap_time_g(rmj_f32 t, rmj_f32 dur, bool loop) {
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

static bool copy_name(char dst[RMJ_ANIM_SM_NAME_CAP], const char* src) {
    dst[0] = '\0';
    if (!src || src[0] == '\0') return true;
    rmj_usize n = strlen(src);
    if (n >= RMJ_ANIM_SM_NAME_CAP) return false;
    memcpy(dst, src, n + 1U);
    return true;
}

void rmj_anim_graph_destroy(rmj_anim_graph* g) {
    if (!g) return;
    const rmj_allocator* a = g->alloc;
    for (rmj_u32 i = 0U; i < g->layer_count; ++i) {
        if (g->layers[i].has_mask) rmj_bone_mask_destroy(&g->layers[i].mask);
        rmj_anim_pose_destroy(&g->layers[i].pose);
        if (g->layers[i].has_ref) rmj_anim_pose_destroy(&g->layers[i].ref_pose);
    }
    if (g->has_bs_pose) rmj_anim_pose_destroy(&g->bs_pose);
    rmj_anim_pose_destroy(&g->scratch_pose);
    rmj_anim_pose_destroy(&g->out_pose);
    if (g->sm_inst) rmj_anim_sm_instance_destroy(g->sm_inst);
    if (g->states && g->state_count > 0U) {
        rmj_free_aligned(a, g->states, sizeof(*g->states) * (rmj_usize)g->state_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    rmj_free_aligned(a, g, sizeof(*g), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
}

rmj_result rmj_anim_graph_create(const rmj_anim_graph_desc* desc,
                                 rmj_anim_graph** out_graph) {
    if (!desc || !out_graph || desc->struct_size < sizeof(rmj_anim_graph_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_graph = NULL;
    if (!desc->skel_reg || !desc->clip_reg || !desc->sm_reg) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!rmj_skeleton_is_valid(desc->skel_reg, desc->skeleton) ||
        !rmj_anim_sm_def_is_valid(desc->sm_reg, desc->sm_def)) {
        return RMJ_ERR_STALE_HANDLE;
    }
    if (desc->layer_count > RMJ_ANIM_GRAPH_MAX_LAYERS) return RMJ_ERR_INVALID_ARG;
    if (desc->layer_count > 0U && !desc->layers) return RMJ_ERR_INVALID_ARG;
    if (desc->state_binding_count > 0U && !desc->state_bindings) return RMJ_ERR_INVALID_ARG;

    rmj_u32 bc = rmj_skeleton_bone_count(desc->skel_reg, desc->skeleton);
    rmj_u32 sc = rmj_anim_sm_state_count(desc->sm_reg, desc->sm_def);
    if (bc == 0U || sc == 0U) return RMJ_ERR_INVALID_ARG;
    if (desc->root_motion.mode != RMJ_ROOT_MOTION_DISABLED &&
        desc->root_motion.root_bone >= bc) {
        return RMJ_ERR_INVALID_ARG;
    }

    const rmj_allocator* alloc = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_anim_graph* g = (rmj_anim_graph*)rmj_alloc_aligned(
        alloc, sizeof(*g), _Alignof(rmj_anim_graph), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!g) return RMJ_ERR_OUT_OF_MEMORY;
    memset(g, 0, sizeof(*g));
    g->alloc = alloc;
    g->instance_id = desc->instance_id;
    g->skel_reg = desc->skel_reg;
    g->skeleton = desc->skeleton;
    g->clip_reg = desc->clip_reg;
    g->sm_reg = desc->sm_reg;
    g->sm_def = desc->sm_def;
    g->bs_reg = desc->bs_reg;
    g->bone_count = bc;
    g->state_count = sc;
    g->root_motion = desc->root_motion;
    g->bind_root_local = rmj_transform_id();
    g->first_frame = true;
    g->owned_bytes = sizeof(*g);

    if (desc->root_motion.root_bone < bc) {
        (void)rmj_skeleton_get_bone_bind_local(desc->skel_reg, desc->skeleton,
                                               desc->root_motion.root_bone, &g->bind_root_local);
    }

    rmj_usize st_bytes = sizeof(*g->states) * (rmj_usize)sc;
    g->states = (rmj_graph_state_slot*)rmj_alloc_aligned(
        alloc, st_bytes, _Alignof(rmj_graph_state_slot), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!g->states) { rmj_anim_graph_destroy(g); return RMJ_ERR_OUT_OF_MEMORY; }
    memset(g->states, 0, st_bytes);
    g->owned_bytes += st_bytes;
    for (rmj_u32 i = 0U; i < sc; ++i) {
        g->states[i].clip = RMJ_ANIM_CLIP_H_INVALID;
        g->states[i].blend_space = RMJ_BLEND_SPACE_H_INVALID;
        g->states[i].speed = 1.0f;
        g->states[i].looping = true;
    }

    for (rmj_u32 i = 0U; i < desc->state_binding_count; ++i) {
        const rmj_anim_graph_state_binding* sb = &desc->state_bindings[i];
        if (sb->state_index >= sc) { rmj_anim_graph_destroy(g); return RMJ_ERR_INVALID_ARG; }
        rmj_graph_state_slot* dst = &g->states[sb->state_index];
        if (dst->bound) { rmj_anim_graph_destroy(g); return RMJ_ERR_INVALID_ARG; }
        if (!rmj_handle_eq(sb->clip.handle, RMJ_HANDLE_INVALID) &&
            !rmj_anim_clip_is_valid(desc->clip_reg, sb->clip)) {
            rmj_anim_graph_destroy(g); return RMJ_ERR_STALE_HANDLE;
        }
        if (!rmj_handle_eq(sb->blend_space.handle, RMJ_HANDLE_INVALID)) {
            if (!desc->bs_reg || !rmj_blend_space_is_valid(desc->bs_reg, sb->blend_space)) {
                rmj_anim_graph_destroy(g); return RMJ_ERR_STALE_HANDLE;
            }
        }
        if (sb->use_explicit_speed && !isfinite(sb->speed)) {
            rmj_anim_graph_destroy(g); return RMJ_ERR_INVALID_ARG;
        }
        if (!copy_name(dst->param_x_name, sb->param_x_name) ||
            !copy_name(dst->param_y_name, sb->param_y_name)) {
            rmj_anim_graph_destroy(g); return RMJ_ERR_INVALID_ARG;
        }
        dst->bound = true;
        dst->clip = sb->clip;
        dst->blend_space = sb->blend_space;
        dst->event_track = sb->event_track;
        dst->speed = sb->use_explicit_speed ? sb->speed : 1.0f;
        dst->looping = sb->looping;
    }

    rmj_anim_sm_instance_desc smid = RMJ_DESC_INIT(rmj_anim_sm_instance_desc);
    smid.alloc = alloc;
    smid.skel_reg = desc->skel_reg;
    smid.skeleton = desc->skeleton;
    smid.clip_reg = desc->clip_reg;
    smid.sm_reg = desc->sm_reg;
    smid.sm_def = desc->sm_def;
    smid.event_cb = desc->sm_event_cb;
    smid.event_user_data = desc->sm_event_user_data;
    rmj_result r = rmj_anim_sm_instance_create(&smid, &g->sm_inst);
    if (!rmj_result_is_ok(r)) { rmj_anim_graph_destroy(g); return r; }
    g->owned_bytes += rmj_anim_sm_instance_memory_bytes(g->sm_inst);
    g->prev_state = rmj_anim_sm_get_current_state(g->sm_inst);

    r = rmj_anim_pose_init(&g->out_pose, alloc, bc);
    if (!rmj_result_is_ok(r)) { rmj_anim_graph_destroy(g); return r; }
    r = rmj_anim_pose_init(&g->scratch_pose, alloc, bc);
    if (!rmj_result_is_ok(r)) { rmj_anim_graph_destroy(g); return r; }
    g->owned_bytes += 2U * ((rmj_usize)bc * (sizeof(rmj_transform) + 2U * sizeof(rmj_mat4)));
    for (rmj_u32 i = 0U; i < sc; ++i) {
        if (g->states[i].bound && !rmj_handle_eq(g->states[i].blend_space.handle, RMJ_HANDLE_INVALID)) {
            r = rmj_anim_pose_init(&g->bs_pose, alloc, bc);
            if (!rmj_result_is_ok(r)) { rmj_anim_graph_destroy(g); return r; }
            g->has_bs_pose = true;
            g->owned_bytes += (rmj_usize)bc * (sizeof(rmj_transform) + 2U * sizeof(rmj_mat4));
            break;
        }
    }

    for (rmj_u32 i = 0U; i < desc->layer_count; ++i) {
        const rmj_anim_graph_layer_cfg* lc = &desc->layers[i];
        rmj_graph_layer_slot* ls = &g->layers[i];
        if (!rmj_anim_clip_is_valid(desc->clip_reg, lc->clip)) {
            rmj_anim_graph_destroy(g); return RMJ_ERR_STALE_HANDLE;
        }
        if (lc->mode != RMJ_ANIM_LAYER_OVERRIDE && lc->mode != RMJ_ANIM_LAYER_ADDITIVE) {
            rmj_anim_graph_destroy(g); return RMJ_ERR_INVALID_ARG;
        }
        if (!isfinite(lc->weight) || lc->weight < 0.0f || lc->weight > 1.0f || !isfinite(lc->speed)) {
            rmj_anim_graph_destroy(g); return RMJ_ERR_INVALID_ARG;
        }
        if (lc->mode == RMJ_ANIM_LAYER_ADDITIVE &&
            !rmj_anim_clip_is_valid(desc->clip_reg, lc->ref_clip)) {
            rmj_anim_graph_destroy(g); return RMJ_ERR_STALE_HANDLE;
        }
        ls->clip = lc->clip;
        ls->mode = lc->mode;
        ls->weight = lc->weight;
        ls->speed = lc->speed;
        ls->looping = lc->looping;
        ls->time_sec = 0.0f;

        r = rmj_anim_pose_init(&ls->pose, alloc, bc);
        if (!rmj_result_is_ok(r)) { rmj_anim_graph_destroy(g); return r; }
        g->owned_bytes += (rmj_usize)bc * (sizeof(rmj_transform) + 2U * sizeof(rmj_mat4));
        g->layer_count = i + 1U;

        if (lc->mask) {
            if (!lc->mask->weights || lc->mask->bone_count != bc) {
                rmj_anim_graph_destroy(g); return RMJ_ERR_INVALID_ARG;
            }
            r = rmj_bone_mask_init(&ls->mask, alloc, bc, 0.0f);
            if (!rmj_result_is_ok(r)) { rmj_anim_graph_destroy(g); return r; }
            memcpy(ls->mask.weights, lc->mask->weights, sizeof(rmj_f32) * (rmj_usize)bc);
            ls->has_mask = true;
            g->owned_bytes += sizeof(rmj_f32) * (rmj_usize)bc;
        }
        if (lc->mode == RMJ_ANIM_LAYER_ADDITIVE) {
            r = rmj_anim_pose_init(&ls->ref_pose, alloc, bc);
            if (!rmj_result_is_ok(r)) { rmj_anim_graph_destroy(g); return r; }
            ls->has_ref = true;
            g->owned_bytes += (rmj_usize)bc * (sizeof(rmj_transform) + 2U * sizeof(rmj_mat4));
            (void)rmj_anim_pose_reset_to_bind(&ls->ref_pose, desc->skel_reg, desc->skeleton);
            (void)rmj_anim_clip_sample(desc->clip_reg, lc->ref_clip, 0.0f, false, &ls->ref_pose);
        }
    }

    *out_graph = g;
    return RMJ_OK;
}

rmj_result rmj_anim_graph_set_float(rmj_anim_graph* g, const char* name, rmj_f32 val) {
    return g ? rmj_anim_sm_set_float(g->sm_inst, name, val) : RMJ_ERR_INVALID_ARG;
}
rmj_result rmj_anim_graph_set_int(rmj_anim_graph* g, const char* name, rmj_i32 val) {
    return g ? rmj_anim_sm_set_int(g->sm_inst, name, val) : RMJ_ERR_INVALID_ARG;
}
rmj_result rmj_anim_graph_set_bool(rmj_anim_graph* g, const char* name, bool val) {
    return g ? rmj_anim_sm_set_bool(g->sm_inst, name, val) : RMJ_ERR_INVALID_ARG;
}
rmj_result rmj_anim_graph_fire_trigger(rmj_anim_graph* g, const char* name) {
    return g ? rmj_anim_sm_fire_trigger(g->sm_inst, name) : RMJ_ERR_INVALID_ARG;
}

rmj_result rmj_anim_graph_set_layer_weight(rmj_anim_graph* g, rmj_u32 layer_index, rmj_f32 weight) {
    if (!g || layer_index >= g->layer_count || !isfinite(weight) || weight < 0.0f || weight > 1.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    g->layers[layer_index].weight = weight;
    return RMJ_OK;
}

rmj_result rmj_anim_graph_set_ik_effectors(rmj_anim_graph* g,
                                           const rmj_ik_effector_desc* effectors,
                                           rmj_u32 effector_count) {
    if (!g || effector_count > RMJ_ANIM_GRAPH_MAX_IK) return RMJ_ERR_INVALID_ARG;
    if (effector_count > 0U && !effectors) return RMJ_ERR_INVALID_ARG;
    for (rmj_u32 i = 0U; i < effector_count; ++i) {
        if ((rmj_u32)effectors[i].type > (rmj_u32)RMJ_IK_EFFECTOR_FABRIK) {
            return RMJ_ERR_INVALID_ARG;
        }
    }
    if (effector_count > 0U) {
        memcpy(g->ik_effectors, effectors, sizeof(*effectors) * (rmj_usize)effector_count);
    }
    g->ik_count = effector_count;
    return RMJ_OK;
}

rmj_result rmj_anim_graph_update_and_eval(rmj_anim_graph* g,
                                          rmj_f32 dt_sec,
                                          rmj_anim_lod lod,
                                          bool compute_skin,
                                          rmj_anim_event_fired* out_events,
                                          rmj_u32 max_events,
                                          rmj_anim_event_emit_fn event_cb,
                                          void* event_user_data,
                                          rmj_anim_graph_eval_out* out_info) {
    if (!g || !isfinite(dt_sec) || dt_sec < 0.0f || (rmj_u32)lod > (rmj_u32)RMJ_ANIM_LOD_MINIMAL) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (max_events > 0U && !out_events) return RMJ_ERR_INVALID_ARG;

    rmj_anim_graph_eval_out info;
    memset(&info, 0, sizeof(info));
    info.root_motion.delta_rot = rmj_quat_id();
    info.executed_lod = lod;

    rmj_result r = rmj_anim_sm_update(g->sm_inst, dt_sec);
    if (!rmj_result_is_ok(r)) return r;

    rmj_u32 st = rmj_anim_sm_get_current_state(g->sm_inst);
    info.active_state = st;
    if (st >= g->state_count) return RMJ_ERR_INVALID_ARG;
    const rmj_graph_state_slot* slot = &g->states[st];

    bool entered_new = g->first_frame || (st != g->prev_state);
    if (entered_new) {
        g->prev_state = st;
        g->state_track_time = 0.0f;
        g->bs_norm_time = 0.0f;
        g->first_frame = false;
    }

    rmj_f32 signed_dt = slot->speed * dt_sec;
    rmj_f32 prev_t = g->state_track_time;

    if (lod == RMJ_ANIM_LOD_MINIMAL) {
        /* Far-crowd LOD: primary clip sample + globals only */
        r = rmj_anim_pose_reset_to_bind(&g->out_pose, g->skel_reg, g->skeleton);
        if (!rmj_result_is_ok(r)) return r;
        if (!rmj_handle_eq(slot->clip.handle, RMJ_HANDLE_INVALID)) {
            rmj_f32 dur = rmj_anim_clip_get_duration(g->clip_reg, slot->clip);
            g->state_track_time = wrap_time_g(prev_t + signed_dt, dur, slot->looping);
            r = rmj_anim_clip_sample(g->clip_reg, slot->clip, g->state_track_time,
                                     slot->looping, &g->out_pose);
            if (!rmj_result_is_ok(r)) return r;
        }
        r = rmj_anim_pose_eval(&g->out_pose, g->skel_reg, g->skeleton, false);
        if (!rmj_result_is_ok(r)) return r;
        if (out_info) *out_info = info;
        return RMJ_OK;
    }

    /* FULL or REDUCED: evaluate state machine pose first */
    r = rmj_anim_sm_evaluate(g->sm_inst, false);
    if (!rmj_result_is_ok(r)) return r;
    r = rmj_anim_pose_copy(&g->out_pose, rmj_anim_sm_get_pose_const(g->sm_inst));
    if (!rmj_result_is_ok(r)) return r;

    /* Blend-space override when bound to active state (and not mid-crossfade) */
    bool used_bs = false;
    if (g->bs_reg && !rmj_handle_eq(slot->blend_space.handle, RMJ_HANDLE_INVALID)) {
        rmj_f32 px = 0.0f, py = 0.0f;
        if (slot->param_x_name[0] != '\0') {
            (void)rmj_anim_sm_get_float(g->sm_inst, slot->param_x_name, &px);
        }
        if (slot->param_y_name[0] != '\0') {
            (void)rmj_anim_sm_get_float(g->sm_inst, slot->param_y_name, &py);
        }
        rmj_blend_weights bw;
        r = rmj_blend_space_compute_weights(g->bs_reg, slot->blend_space, px, py, &bw);
        if (!rmj_result_is_ok(r)) return r;
        rmj_f32 cycle_dur = 1.0f;
        (void)rmj_blend_space_get_cycle_duration(g->bs_reg, g->clip_reg, slot->blend_space, &bw, &cycle_dur);
        rmj_f32 prev_bs_nt = g->bs_norm_time;
        rmj_f32 d_nt = (cycle_dur > 1e-6f) ? (signed_dt / cycle_dur) : 0.0f;
        if (cycle_dur > 1e-6f) {
            g->bs_norm_time = wrap_time_g(prev_bs_nt + d_nt, 1.0f, slot->looping);
        }
        if (rmj_anim_sm_is_transitioning(g->sm_inst) && g->has_bs_pose) {
            rmj_f32 tr_a = rmj_anim_sm_get_transition_alpha(g->sm_inst);
            r = rmj_blend_space_evaluate(g->bs_reg, slot->blend_space, g->skel_reg, g->skeleton,
                                         g->clip_reg, px, py, g->bs_norm_time, slot->looping,
                                         &g->scratch_pose, &g->bs_pose, false, false);
            if (!rmj_result_is_ok(r)) return r;
            r = rmj_anim_pose_blend(&g->out_pose, &g->out_pose, &g->bs_pose, tr_a);
            if (!rmj_result_is_ok(r)) return r;
        } else if (rmj_anim_sm_is_transitioning(g->sm_inst)) {
            /* Keep state machine's crossfaded pose intact when entering blend-space state */
            r = rmj_blend_space_evaluate(g->bs_reg, slot->blend_space, g->skel_reg, g->skeleton,
                                         g->clip_reg, px, py, g->bs_norm_time, slot->looping,
                                         &g->scratch_pose, &g->bs_pose, false, false);
            if (!rmj_result_is_ok(r)) return r;
            g->has_bs_pose = true;
        } else {
            r = rmj_blend_space_evaluate(g->bs_reg, slot->blend_space, g->skel_reg, g->skeleton,
                                         g->clip_reg, px, py, g->bs_norm_time, slot->looping,
                                         &g->scratch_pose, &g->out_pose, false, false);
            if (!rmj_result_is_ok(r)) return r;
            (void)rmj_anim_pose_copy(&g->bs_pose, &g->out_pose);
            g->has_bs_pose = true;
        }
        if (g->root_motion.mode != RMJ_ROOT_MOTION_DISABLED) {
            rmj_vec3 sum_dp = rmj_v3(0.0f, 0.0f, 0.0f);
            rmj_vec3 sum_hdp = rmj_v3(0.0f, 0.0f, 0.0f);
            rmj_quat sum_dr = { 0.0f, 0.0f, 0.0f, 0.0f };
            rmj_f32 w_total = 0.0f;
            for (rmj_u32 k = 0U; k < bw.active_count; ++k) {
                rmj_f32 wk = bw.weights[k];
                if (wk <= 1e-6f) continue;
                rmj_anim_clip_h sc_clip = rmj_blend_space_get_sample_clip(
                    g->bs_reg, slot->blend_space, bw.sample_indices[k]);
                if (rmj_handle_eq(sc_clip.handle, RMJ_HANDLE_INVALID)) continue;
                rmj_f32 c_dur = rmj_anim_clip_get_duration(g->clip_reg, sc_clip);
                if (c_dur <= 0.0f) continue;
                rmj_root_motion_delta d_k;
                r = rmj_root_motion_extract_clip(g->clip_reg, sc_clip, prev_bs_nt * c_dur,
                                                 d_nt * c_dur, slot->looping,
                                                 &g->bind_root_local, &g->root_motion, &d_k);
                if (!rmj_result_is_ok(r)) return r;
                sum_dp = rmj_v3_add(sum_dp, rmj_v3_scale(d_k.delta_pos, wk));
                sum_hdp = rmj_v3_add(sum_hdp, rmj_v3_scale(d_k.heading_delta_pos, wk));
                rmj_f32 sgn = (w_total > 0.0f && rmj_quat_dot(sum_dr, d_k.delta_rot) < 0.0f) ? -wk : wk;
                sum_dr = (rmj_quat){
                    sum_dr.x + d_k.delta_rot.x * sgn,
                    sum_dr.y + d_k.delta_rot.y * sgn,
                    sum_dr.z + d_k.delta_rot.z * sgn,
                    sum_dr.w + d_k.delta_rot.w * sgn
                };
                w_total += wk;
            }
            if (w_total > 1e-6f) {
                rmj_f32 inv_w = 1.0f / w_total;
                info.root_motion.delta_pos = rmj_v3_scale(sum_dp, inv_w);
                info.root_motion.heading_delta_pos = rmj_v3_scale(sum_hdp, inv_w);
                info.root_motion.delta_rot = (rmj_quat_dot(sum_dr, sum_dr) > 1e-12f)
                    ? rmj_quat_norm(sum_dr) : rmj_quat_id();
                if (info.root_motion.delta_rot.w < 0.0f) {
                    rmj_quat q = info.root_motion.delta_rot;
                    info.root_motion.delta_rot = (rmj_quat){ -q.x, -q.y, -q.z, -q.w };
                }
                info.root_motion.has_motion = (rmj_v3_len_sq(info.root_motion.delta_pos) > 1e-12f) ||
                                              (fabsf(1.0f - info.root_motion.delta_rot.w) > 1e-7f);
            }
            if (g->root_motion.mode == RMJ_ROOT_MOTION_EXTRACT) {
                r = rmj_root_motion_strip_pose(&g->out_pose, &g->bind_root_local, &g->root_motion);
                if (!rmj_result_is_ok(r)) return r;
            }
        }
        used_bs = true;
    }

    /* Root motion & event collection from active state clip/event track */
    if (!rmj_handle_eq(slot->clip.handle, RMJ_HANDLE_INVALID)) {
        rmj_f32 dur = rmj_anim_clip_get_duration(g->clip_reg, slot->clip);
        if (g->root_motion.mode != RMJ_ROOT_MOTION_DISABLED && !used_bs) {
            r = rmj_root_motion_extract_clip(g->clip_reg, slot->clip, prev_t, signed_dt,
                                             slot->looping, &g->bind_root_local,
                                             &g->root_motion, &info.root_motion);
            if (!rmj_result_is_ok(r)) return r;
            if (g->root_motion.mode == RMJ_ROOT_MOTION_EXTRACT) {
                r = rmj_root_motion_strip_pose(&g->out_pose, &g->bind_root_local, &g->root_motion);
                if (!rmj_result_is_ok(r)) return r;
            }
        }
        if (slot->event_track) {
            rmj_u32 fc = 0U, dc = 0U;
            r = rmj_anim_event_collect(slot->event_track, prev_t, signed_dt, slot->looping,
                                       entered_new, st, g->instance_id,
                                       out_events, max_events, &fc, &dc, event_cb, event_user_data);
            if (!rmj_result_is_ok(r)) return r;
            info.events_fired = fc;
            info.events_dropped = dc;
        }
        g->state_track_time = wrap_time_g(prev_t + signed_dt, dur, slot->looping);
    } else if (slot->event_track) {
        rmj_u32 fc = 0U, dc = 0U;
        r = rmj_anim_event_collect(slot->event_track, prev_t, signed_dt, slot->looping,
                                   entered_new, st, g->instance_id,
                                   out_events, max_events, &fc, &dc, event_cb, event_user_data);
        if (!rmj_result_is_ok(r)) return r;
        info.events_fired = fc;
        info.events_dropped = dc;
        g->state_track_time = wrap_time_g(prev_t + signed_dt, slot->event_track->duration, slot->looping);
    }

    if (lod == RMJ_ANIM_LOD_FULL) {
        /* Apply ordered masked OVERRIDE/ADDITIVE layers */
        for (rmj_u32 i = 0U; i < g->layer_count; ++i) {
            rmj_graph_layer_slot* ls = &g->layers[i];
            rmj_f32 ldur = rmj_anim_clip_get_duration(g->clip_reg, ls->clip);
            ls->time_sec = wrap_time_g(ls->time_sec + ls->speed * dt_sec, ldur, ls->looping);
            if (ls->weight <= 1e-6f) continue;
            r = rmj_anim_pose_reset_to_bind(&ls->pose, g->skel_reg, g->skeleton);
            if (!rmj_result_is_ok(r)) return r;
            if (ls->has_mask) {
                r = rmj_anim_clip_sample_masked(g->clip_reg, ls->clip, ls->time_sec, ls->looping,
                                                &ls->mask, &ls->pose);
            } else {
                r = rmj_anim_clip_sample(g->clip_reg, ls->clip, ls->time_sec, ls->looping, &ls->pose);
            }
            if (!rmj_result_is_ok(r)) return r;
            rmj_anim_layer_desc ld;
            ld.mode = ls->mode;
            ld.pose = &ls->pose;
            ld.ref_pose = ls->has_ref ? &ls->ref_pose : NULL;
            ld.mask = ls->has_mask ? &ls->mask : NULL;
            ld.weight = ls->weight;
            r = rmj_anim_layer_apply(&g->out_pose, &ld);
            if (!rmj_result_is_ok(r)) return r;
        }

        /* Apply IK effector stack */
        if (g->ik_count > 0U) {
            r = rmj_ik_solve_multi_effector(&g->out_pose, g->skel_reg, g->skeleton,
                                            g->ik_effectors, g->ik_count, compute_skin);
            if (!rmj_result_is_ok(r)) return r;
        } else {
            r = rmj_anim_pose_eval(&g->out_pose, g->skel_reg, g->skeleton, compute_skin);
            if (!rmj_result_is_ok(r)) return r;
        }
    } else {
        /* REDUCED: globals only, no layers/IK/skin */
        r = rmj_anim_pose_eval(&g->out_pose, g->skel_reg, g->skeleton, false);
        if (!rmj_result_is_ok(r)) return r;
    }

    if (out_info) *out_info = info;
    return RMJ_OK;
}

rmj_anim_pose* rmj_anim_graph_get_pose(rmj_anim_graph* g) {
    return g ? &g->out_pose : NULL;
}

const rmj_anim_pose* rmj_anim_graph_get_pose_const(const rmj_anim_graph* g) {
    return g ? &g->out_pose : NULL;
}

rmj_u32 rmj_anim_graph_get_state(const rmj_anim_graph* g) {
    return g ? rmj_anim_sm_get_current_state(g->sm_inst) : 0U;
}

rmj_usize rmj_anim_graph_memory_bytes(const rmj_anim_graph* g) {
    return g ? g->owned_bytes : 0U;
}
