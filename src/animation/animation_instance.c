#include "ramanuj/animation/animation_instance.h"

#include <math.h>
#include <string.h>

rmj_result rmj_anim_instance_create(const rmj_anim_instance_desc* desc,
                                    rmj_anim_instance** out_inst) {
    if (!desc || !out_inst || desc->struct_size < sizeof(rmj_anim_instance_desc) ||
        !desc->skel_reg || !desc->clip_reg) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_inst = NULL;
    rmj_u32 bones = rmj_skeleton_bone_count(desc->skel_reg, desc->skeleton);
    if (bones == 0U) return RMJ_ERR_STALE_HANDLE;

    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_anim_instance* inst = (rmj_anim_instance*)rmj_alloc_aligned(
        a, sizeof(rmj_anim_instance), _Alignof(rmj_anim_instance),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!inst) return RMJ_ERR_OUT_OF_MEMORY;
    memset(inst, 0, sizeof(*inst));
    inst->alloc = a;
    inst->skel_reg = desc->skel_reg;
    inst->skeleton = desc->skeleton;
    inst->clip_reg = desc->clip_reg;
    inst->clip = RMJ_ANIM_CLIP_H_INVALID;
    inst->speed = 1.0f;

    rmj_result r = rmj_anim_pose_init(&inst->current_pose, a, bones);
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(a, inst, sizeof(*inst), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        return r;
    }
    r = rmj_anim_pose_init(&inst->prev_pose, a, bones);
    if (!rmj_result_is_ok(r)) {
        rmj_anim_pose_destroy(&inst->current_pose);
        rmj_free_aligned(a, inst, sizeof(*inst), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        return r;
    }
    (void)rmj_anim_pose_reset_to_bind(&inst->current_pose, desc->skel_reg, desc->skeleton);
    (void)rmj_anim_pose_copy(&inst->prev_pose, &inst->current_pose);
    *out_inst = inst;
    return RMJ_OK;
}

void rmj_anim_instance_destroy(rmj_anim_instance* inst) {
    if (!inst) return;
    rmj_anim_pose_destroy(&inst->prev_pose);
    rmj_anim_pose_destroy(&inst->current_pose);
    rmj_free_aligned(inst->alloc, inst, sizeof(*inst), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
}

rmj_result rmj_anim_instance_play(rmj_anim_instance* inst, rmj_anim_clip_h clip,
                                  bool loop, bool reset_time) {
    if (!inst) return RMJ_ERR_INVALID_ARG;
    if (!rmj_anim_clip_is_valid(inst->clip_reg, clip)) return RMJ_ERR_STALE_HANDLE;
    inst->clip = clip;
    inst->looping = loop;
    inst->playing = true;
    inst->paused = false;
    rmj_f32 dur = rmj_anim_clip_get_duration(inst->clip_reg, clip);
    if (reset_time) {
        inst->current_time = (inst->speed < 0.0f) ? dur : 0.0f;
        inst->prev_time = inst->current_time;
    } else if (dur <= 0.0f) {
        inst->current_time = 0.0f;
        inst->prev_time = 0.0f;
    } else if (loop) {
        rmj_f32 t = fmodf(inst->current_time, dur);
        if (t < 0.0f) t += dur;
        if (t >= dur) t = 0.0f;
        inst->current_time = t;
    } else {
        if (inst->current_time < 0.0f) inst->current_time = 0.0f;
        else if (inst->current_time > dur) inst->current_time = dur;
    }
    return RMJ_OK;
}

rmj_result rmj_anim_instance_pause(rmj_anim_instance* inst, bool paused) {
    if (!inst) return RMJ_ERR_INVALID_ARG;
    inst->paused = paused;
    return RMJ_OK;
}

rmj_result rmj_anim_instance_stop(rmj_anim_instance* inst) {
    if (!inst) return RMJ_ERR_INVALID_ARG;
    inst->playing = false;
    inst->paused = false;
    inst->current_time = 0.0f;
    inst->prev_time = 0.0f;
    return RMJ_OK;
}

rmj_result rmj_anim_instance_set_speed(rmj_anim_instance* inst, rmj_f32 speed) {
    if (!inst || !isfinite(speed)) return RMJ_ERR_INVALID_ARG;
    inst->speed = speed;
    return RMJ_OK;
}

rmj_result rmj_anim_instance_set_time(rmj_anim_instance* inst, rmj_f32 time_sec) {
    if (!inst || !isfinite(time_sec)) return RMJ_ERR_INVALID_ARG;
    inst->prev_time = inst->current_time;
    rmj_f32 dur = rmj_anim_clip_is_valid(inst->clip_reg, inst->clip)
        ? rmj_anim_clip_get_duration(inst->clip_reg, inst->clip) : 0.0f;
    if (dur <= 0.0f) {
        inst->current_time = 0.0f;
    } else if (inst->looping) {
        rmj_f32 t = fmodf(time_sec, dur);
        if (t < 0.0f) t += dur;
        if (t >= dur) t = 0.0f;
        inst->current_time = t;
    } else {
        inst->current_time = time_sec < 0.0f ? 0.0f : (time_sec > dur ? dur : time_sec);
    }
    return RMJ_OK;
}

rmj_f32 rmj_anim_instance_get_normalized_time(const rmj_anim_instance* inst) {
    if (!inst || !rmj_anim_clip_is_valid(inst->clip_reg, inst->clip)) return 0.0f;
    rmj_f32 dur = rmj_anim_clip_get_duration(inst->clip_reg, inst->clip);
    if (dur <= 0.0f) return 0.0f;
    rmj_f32 nt = inst->current_time / dur;
    return nt < 0.0f ? 0.0f : (nt > 1.0f ? 1.0f : nt);
}

rmj_result rmj_anim_instance_advance(rmj_anim_instance* inst, rmj_f32 dt_sec) {
    if (!inst || !isfinite(dt_sec) || dt_sec < 0.0f) return RMJ_ERR_INVALID_ARG;
    if (!inst->playing || inst->paused) return RMJ_OK;
    if (!rmj_anim_clip_is_valid(inst->clip_reg, inst->clip)) return RMJ_ERR_STALE_HANDLE;

    rmj_f32 dur = rmj_anim_clip_get_duration(inst->clip_reg, inst->clip);
    inst->prev_time = inst->current_time;
    if (dur <= 0.0f) {
        inst->current_time = 0.0f;
        if (!inst->looping) inst->playing = false;
        return RMJ_OK;
    }
    rmj_f32 next = inst->current_time + dt_sec * inst->speed;
    if (inst->looping) {
        next = fmodf(next, dur);
        if (next < 0.0f) next += dur;
        if (next >= dur) next = 0.0f;
        inst->current_time = next;
    } else {
        if (next >= dur) {
            inst->current_time = dur;
            inst->playing = false;
        } else if (next <= 0.0f) {
            inst->current_time = 0.0f;
            inst->playing = false;
        } else {
            inst->current_time = next;
        }
    }
    return RMJ_OK;
}

rmj_result rmj_anim_instance_evaluate(rmj_anim_instance* inst, bool compute_skin) {
    if (!inst) return RMJ_ERR_INVALID_ARG;
    if (!rmj_skeleton_is_valid(inst->skel_reg, inst->skeleton)) return RMJ_ERR_STALE_HANDLE;
    if (rmj_handle_is_valid(inst->clip.handle) &&
        !rmj_anim_clip_is_valid(inst->clip_reg, inst->clip)) {
        return RMJ_ERR_STALE_HANDLE;
    }

    (void)rmj_anim_pose_copy(&inst->prev_pose, &inst->current_pose);
    rmj_result r = rmj_anim_pose_reset_to_bind(&inst->current_pose, inst->skel_reg, inst->skeleton);
    if (!rmj_result_is_ok(r)) return r;

    if (rmj_handle_is_valid(inst->clip.handle)) {
        r = rmj_anim_clip_sample(inst->clip_reg, inst->clip, inst->current_time,
                                 inst->looping, &inst->current_pose);
        if (!rmj_result_is_ok(r)) return r;
    }
    return rmj_anim_pose_eval(&inst->current_pose, inst->skel_reg, inst->skeleton, compute_skin);
}
