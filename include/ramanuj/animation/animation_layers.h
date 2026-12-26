#ifndef RAMANUJ_ANIMATION_LAYERS_H
#define RAMANUJ_ANIMATION_LAYERS_H

#include "animation_clip.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Animation Layers, Bone Masks & Partial Skeleton Evaluation (T2.3-F).
 *
 * Guarantees:
 *  - Pure C11, zero Vulkan/Qt/OS headers; zero hardcoded bone names or body parts.
 *  - Non-recursive topological subtree masking (safe on arbitrary out-of-order hierarchies).
 *  - Zero heap allocations during masked sampling, additive delta application, and layer stacking.
 *  - Supports OVERRIDE (TRS lerp/SLERP) and ADDITIVE (explicit reference-pose delta) blending
 *    in strict caller-specified layer order, skipping bones with zero effective weight.
 */

typedef struct rmj_bone_mask {
    const rmj_allocator* alloc;
    rmj_f32*             weights; /* [bone_count], each in [0.0f .. 1.0f] */
    rmj_u32              bone_count;
} rmj_bone_mask;

typedef enum rmj_anim_layer_mode {
    RMJ_ANIM_LAYER_OVERRIDE = 0,
    RMJ_ANIM_LAYER_ADDITIVE = 1
} rmj_anim_layer_mode;

typedef struct rmj_anim_layer_desc {
    rmj_anim_layer_mode   mode;
    const rmj_anim_pose*  pose;     /* Required source layer pose */
    const rmj_anim_pose*  ref_pose; /* Required when mode == ADDITIVE (reference pose for delta) */
    const rmj_bone_mask*  mask;     /* Optional per-bone mask; NULL applies weight 1.0 to all bones */
    rmj_f32               weight;   /* Layer blend weight clamped to [0.0f .. 1.0f] */
} rmj_anim_layer_desc;

RMJ_API rmj_result rmj_bone_mask_init(rmj_bone_mask* mask,
                                      const rmj_allocator* alloc,
                                      rmj_u32 bone_count,
                                      rmj_f32 default_weight);
RMJ_API void       rmj_bone_mask_destroy(rmj_bone_mask* mask);

RMJ_API rmj_result rmj_bone_mask_fill(rmj_bone_mask* mask, rmj_f32 weight);
RMJ_API rmj_result rmj_bone_mask_set_bone(rmj_bone_mask* mask, rmj_u32 bone_index, rmj_f32 weight);
RMJ_API rmj_result rmj_bone_mask_set_by_name(rmj_bone_mask* mask,
                                             const rmj_skeleton_registry* skel_reg,
                                             rmj_skeleton_h skel,
                                             const char* bone_name,
                                             rmj_f32 weight);

/* Non-recursive O(bone_count) subtree mask fill using skeleton topological order. */
RMJ_API rmj_result rmj_bone_mask_set_branch(rmj_bone_mask* mask,
                                            const rmj_skeleton_registry* skel_reg,
                                            rmj_skeleton_h skel,
                                            rmj_u32 root_bone_index,
                                            rmj_f32 weight,
                                            bool include_root);
RMJ_API rmj_result rmj_bone_mask_set_branch_by_name(rmj_bone_mask* mask,
                                                    const rmj_skeleton_registry* skel_reg,
                                                    rmj_skeleton_h skel,
                                                    const char* root_bone_name,
                                                    rmj_f32 weight,
                                                    bool include_root);

/* Zero-alloc partial skeleton clip sampler: skips channels whose bone mask weight <= 1e-6f. */
RMJ_API rmj_result rmj_anim_clip_sample_masked(const rmj_anim_clip_registry* clip_reg,
                                               rmj_anim_clip_h clip,
                                               rmj_f32 time_sec,
                                               bool loop,
                                               const rmj_bone_mask* mask,
                                               rmj_anim_pose* out_pose);

/* Apply one OVERRIDE or ADDITIVE layer in-place onto base_pose (zero heap allocations). */
RMJ_API rmj_result rmj_anim_layer_apply(rmj_anim_pose* base_pose,
                                        const rmj_anim_layer_desc* layer);

/*
 * Apply an ordered stack of layers onto out_pose (starting from whatever base pose is in out_pose)
 * and optionally evaluate global and skin matrices. Zero heap allocations.
 */
RMJ_API rmj_result rmj_anim_layer_stack_eval(rmj_anim_pose* out_pose,
                                             const rmj_anim_layer_desc* layers,
                                             rmj_u32 layer_count,
                                             const rmj_skeleton_registry* skel_reg,
                                             rmj_skeleton_h skel,
                                             bool eval_globals,
                                             bool compute_skin);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_ANIMATION_LAYERS_H */
