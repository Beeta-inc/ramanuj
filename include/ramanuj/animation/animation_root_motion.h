#ifndef RAMANUJ_ANIMATION_ROOT_MOTION_H
#define RAMANUJ_ANIMATION_ROOT_MOTION_H

#include "animation_clip.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Root Motion Extraction & In-Place Pose Stripping (T2.3-H).
 *
 * Guarantees:
 *  - Pure C11, zero Vulkan/Qt/OS/ECS/physics coupling.
 *  - Never overwrites a physics-controlled character transform directly; returns
 *    explicit delta displacement/rotation so gameplay/character-controller owns
 *    how motion is consumed (apply to kinematic controller, world transform, or ignore).
 *  - Zero hardcoded bone names or assumed up axes.
 *  - Zero heap allocations; handles forward, reverse, loop-seam wraps, and multi-loop steps.
 */

typedef enum rmj_root_motion_mode {
    RMJ_ROOT_MOTION_DISABLED     = 0, /* In-place only; delta zeroed, pose untouched */
    RMJ_ROOT_MOTION_EXTRACT      = 1, /* Extract delta AND strip extracted axes from pose */
    RMJ_ROOT_MOTION_CONSUME_ONLY = 2  /* Extract delta without modifying pose */
} rmj_root_motion_mode;

typedef enum rmj_root_motion_flags {
    RMJ_RM_FLAG_NONE     = 0U,
    RMJ_RM_FLAG_POS_X    = (1U << 0U),
    RMJ_RM_FLAG_POS_Y    = (1U << 1U),
    RMJ_RM_FLAG_POS_Z    = (1U << 2U),
    RMJ_RM_FLAG_ROT_YAW  = (1U << 3U),
    RMJ_RM_FLAG_ROT_FULL = (1U << 4U),
    RMJ_RM_FLAG_POS_XZ   = RMJ_RM_FLAG_POS_X | RMJ_RM_FLAG_POS_Z,
    RMJ_RM_FLAG_POS_ALL  = RMJ_RM_FLAG_POS_X | RMJ_RM_FLAG_POS_Y | RMJ_RM_FLAG_POS_Z
} rmj_root_motion_flags;

typedef struct rmj_root_motion_desc {
    rmj_u32              root_bone; /* Bone index carrying root motion */
    rmj_root_motion_mode mode;
    rmj_u32              flags;     /* Bitmask of rmj_root_motion_flags */
    rmj_vec3             up_axis;   /* Non-zero up axis for ROT_YAW (0 -> (0,1,0)) */
} rmj_root_motion_desc;

typedef struct rmj_root_motion_delta {
    rmj_vec3 delta_pos;         /* Delta translation in root-bone parent/clip space */
    rmj_vec3 heading_delta_pos; /* Delta translation rotated by inverse(prev_rot) (character-local) */
    rmj_quat delta_rot;         /* Delta rotation (filtered to yaw or full per flags) */
    bool     has_motion;        /* True when mode != DISABLED and non-trivial delta exists */
} rmj_root_motion_delta;

/*
 * Extract root motion delta over signed advancement [prev_time -> prev_time + signed_dt].
 * Supports loop wrapping (including multi-loop steps) and negative signed_dt reverse playback.
 * Zero heap allocations; thread-safe.
 */
RMJ_API rmj_result rmj_root_motion_extract_clip(const rmj_anim_clip_registry* clip_reg,
                                                rmj_anim_clip_h clip,
                                                rmj_f32 prev_time,
                                                rmj_f32 signed_dt,
                                                bool looping,
                                                const rmj_transform* bind_root_local,
                                                const rmj_root_motion_desc* desc,
                                                rmj_root_motion_delta* out_delta);

/*
 * Strip extracted root-motion axes from pose->local_transforms[desc->root_bone] back to
 * bind_root_local so the animated mesh stays in-place without double-moving.
 * Only modifies the pose when desc->mode == RMJ_ROOT_MOTION_EXTRACT.
 */
RMJ_API rmj_result rmj_root_motion_strip_pose(rmj_anim_pose* pose,
                                              const rmj_transform* bind_root_local,
                                              const rmj_root_motion_desc* desc);

/*
 * Pure math helper for kinematic / cinematic callers to apply an extracted root-motion
 * delta onto a character world transform (using heading_delta_pos rotated by character rot).
 * Never call directly on a dynamic physics-owned rigid body transform.
 */
RMJ_API rmj_result rmj_root_motion_apply_to_transform(rmj_transform* io_character_tr,
                                                      const rmj_root_motion_delta* delta,
                                                      bool apply_pos,
                                                      bool apply_rot);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_ANIMATION_ROOT_MOTION_H */
