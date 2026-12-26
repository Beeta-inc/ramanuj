#ifndef RAMANUJ_ANIMATION_INSTANCE_H
#define RAMANUJ_ANIMATION_INSTANCE_H

#include "animation_clip.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Per-Character Animation Playback Instance (T2.3-C).
 *
 * Multiple characters share immutable skeleton & clip handles while owning independent
 * playback timers, speed (including negative reverse playback), pause/loop state,
 * current_pose, and prev_pose.
 */

typedef struct rmj_anim_instance {
    const rmj_allocator*         alloc;
    const rmj_skeleton_registry* skel_reg;
    rmj_skeleton_h               skeleton;
    const rmj_anim_clip_registry* clip_reg;
    rmj_anim_clip_h              clip;
    rmj_f32                      current_time;
    rmj_f32                      prev_time;
    rmj_f32                      speed;
    bool                         looping;
    bool                         playing;
    bool                         paused;
    rmj_anim_pose                current_pose;
    rmj_anim_pose                prev_pose;
} rmj_anim_instance;

typedef struct rmj_anim_instance_desc {
    rmj_u32                       struct_size;
    rmj_u32                       version;
    const rmj_allocator*          alloc; /* NULL uses default allocator */
    const rmj_skeleton_registry*  skel_reg;
    rmj_skeleton_h                skeleton;
    const rmj_anim_clip_registry* clip_reg;
} rmj_anim_instance_desc;

RMJ_API rmj_result rmj_anim_instance_create(const rmj_anim_instance_desc* desc,
                                            rmj_anim_instance** out_inst);
RMJ_API void       rmj_anim_instance_destroy(rmj_anim_instance* inst);

RMJ_API rmj_result rmj_anim_instance_play(rmj_anim_instance* inst, rmj_anim_clip_h clip,
                                          bool loop, bool reset_time);
RMJ_API rmj_result rmj_anim_instance_pause(rmj_anim_instance* inst, bool paused);
RMJ_API rmj_result rmj_anim_instance_stop(rmj_anim_instance* inst);
RMJ_API rmj_result rmj_anim_instance_set_speed(rmj_anim_instance* inst, rmj_f32 speed);
RMJ_API rmj_result rmj_anim_instance_set_time(rmj_anim_instance* inst, rmj_f32 time_sec);
RMJ_API rmj_f32    rmj_anim_instance_get_normalized_time(const rmj_anim_instance* inst);

/* Advance playback clock (supports negative speed for reverse playback and loop wrapping). */
RMJ_API rmj_result rmj_anim_instance_advance(rmj_anim_instance* inst, rmj_f32 dt_sec);

/* Snapshot prev_pose, reset current_pose to bind, sample clip, and evaluate global/skin mats. */
RMJ_API rmj_result rmj_anim_instance_evaluate(rmj_anim_instance* inst, bool compute_skin);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_ANIMATION_INSTANCE_H */
