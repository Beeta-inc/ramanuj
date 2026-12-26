#ifndef RAMANUJ_ANIMATION_POSE_H
#define RAMANUJ_ANIMATION_POSE_H

#include "skeleton.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Per-Instance Animation Pose Buffer (T2.3-A).
 *
 * Separates immutable shared skeleton assets from mutable per-character pose storage
 * so hundreds/thousands of characters can evaluate poses concurrently on worker threads.
 */

typedef struct rmj_anim_pose {
    const rmj_allocator* alloc;
    rmj_u32              bone_count;
    rmj_transform*       local_transforms;
    rmj_mat4*            global_matrices;
    rmj_mat4*            skin_matrices;
    bool                 globals_valid;
    bool                 skin_valid;
} rmj_anim_pose;

RMJ_API rmj_result rmj_anim_pose_init(rmj_anim_pose* pose, const rmj_allocator* alloc,
                                      rmj_u32 bone_count);
RMJ_API void       rmj_anim_pose_destroy(rmj_anim_pose* pose);

RMJ_API rmj_result rmj_anim_pose_reset_to_bind(rmj_anim_pose* pose,
                                               const rmj_skeleton_registry* reg,
                                               rmj_skeleton_h skel);

RMJ_API rmj_result rmj_anim_pose_copy(rmj_anim_pose* dst, const rmj_anim_pose* src);

/* Blend local transforms: out = lerp(a, b, alpha) with shortest-arc quaternion SLERP. */
RMJ_API rmj_result rmj_anim_pose_blend(rmj_anim_pose* out_pose,
                                       const rmj_anim_pose* a,
                                       const rmj_anim_pose* b,
                                       rmj_f32 alpha);

/* Evaluate global_matrices (and optionally skin_matrices = global * ibm) in topological order. */
RMJ_API rmj_result rmj_anim_pose_eval(rmj_anim_pose* pose,
                                      const rmj_skeleton_registry* reg,
                                      rmj_skeleton_h skel,
                                      bool compute_skin);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_ANIMATION_POSE_H */
