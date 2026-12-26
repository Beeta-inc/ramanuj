#ifndef RAMANUJ_ANIMATION_IK_H
#define RAMANUJ_ANIMATION_IK_H

#include "animation_pose.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Inverse Kinematics Solvers (T2.3-G).
 *
 * Guarantees:
 *  - Pure C11, zero Vulkan/Qt/OS/physics/renderer dependencies.
 *  - Zero hardcoded bone names or limb axes (caller passes bone indices and local axes).
 *  - Zero heap allocations; thread-safe across independent poses.
 *  - Operates in skeleton model space and converts rotations cleanly back to parent-local
 *    transforms, preserving exact bone segment lengths and supporting out-of-order hierarchies.
 *  - Rejects invalid chains, non-finite targets/poles, degenerate bones, and stale handles.
 */

#define RMJ_IK_MAX_FABRIK_CHAIN 64U

typedef struct rmj_ik_two_bone_desc {
    rmj_u32  root_bone;     /* Upper limb bone (must be parent of mid_bone) */
    rmj_u32  mid_bone;      /* Joint bone (must be parent of tip_bone) */
    rmj_u32  tip_bone;      /* End effector bone */
    rmj_vec3 target_pos;    /* Desired tip position in skeleton model space */
    rmj_vec3 pole_pos;      /* Hint position in model space controlling mid-bone bend plane */
    rmj_f32  weight;        /* Blend weight clamped to [0.0f .. 1.0f] */
    rmj_f32  max_extension; /* Fraction of (l1+l2) in (0.5f .. 1.0f]; 0 defaults to 0.9999f */
} rmj_ik_two_bone_desc;

typedef struct rmj_ik_look_at_desc {
    rmj_u32  bone;          /* Bone to rotate toward target_pos */
    rmj_vec3 local_forward; /* Non-zero bone-local forward axis (e.g. (0,0,-1) or (1,0,0)) */
    rmj_vec3 local_up;      /* Optional non-zero bone-local up axis for twist alignment */
    rmj_vec3 target_pos;    /* Target point in skeleton model space */
    rmj_vec3 world_up;      /* Optional model-space up hint when local_up is non-zero */
    rmj_f32  max_angle_rad; /* Cone limit in (0 .. RMJ_PI]; 0 defaults to RMJ_PI (unclamped) */
    rmj_f32  weight;        /* Blend weight clamped to [0.0f .. 1.0f] */
    bool     preserve_up;   /* If true, aligns local_up toward world_up without roll */
} rmj_ik_look_at_desc;

typedef struct rmj_ik_foot_desc {
    rmj_u32  hip_bone;
    rmj_u32  knee_bone;
    rmj_u32  ankle_bone;
    rmj_vec3 ground_pos;     /* Ground hit position in skeleton model space */
    rmj_vec3 ground_normal;  /* Ground surface normal (finite non-zero) */
    rmj_vec3 pole_pos;       /* Knee bend hint in skeleton model space */
    rmj_vec3 ankle_up_axis;  /* Bone-local up axis on ankle aligned to ground_normal */
    rmj_f32  sole_offset;    /* Offset from ground along ground_normal to ankle pivot (>= 0) */
    rmj_f32  max_slope_rad;  /* Max foot tilt angle from (0,1,0) in (0..HALF_PI]; 0 -> HALF_PI */
    rmj_f32  max_extension;  /* Fraction in (0.5..1.0]; 0 -> 0.9999f */
    rmj_f32  weight;         /* Blend weight clamped to [0.0f .. 1.0f] */
} rmj_ik_foot_desc;

typedef struct rmj_ik_hand_desc {
    rmj_u32  upper_bone;
    rmj_u32  lower_bone;
    rmj_u32  hand_bone;
    rmj_vec3 target_pos;     /* Desired hand position in skeleton model space */
    rmj_vec3 pole_pos;       /* Elbow bend hint in skeleton model space */
    bool     has_target_rot; /* If true, blends hand global orientation toward target_rot */
    rmj_quat target_rot;     /* Desired hand orientation in skeleton model space */
    rmj_f32  max_extension;  /* Fraction in (0.5..1.0]; 0 -> 0.9999f */
    rmj_f32  weight;         /* Blend weight clamped to [0.0f .. 1.0f] */
} rmj_ik_hand_desc;

typedef struct rmj_ik_fabrik_desc {
    const rmj_u32* chain_bones;    /* Ordered ancestor -> tip; chain_bones[k] parent == chain_bones[k-1] */
    rmj_u32        chain_length;   /* [2 .. RMJ_IK_MAX_FABRIK_CHAIN] */
    rmj_vec3       target_pos;     /* Desired tip position in skeleton model space */
    rmj_f32        tolerance;      /* Convergence distance (> 0; 0 defaults to 1e-3f) */
    rmj_u32        max_iterations; /* Solver iterations (0 defaults to 16U) */
    rmj_f32        weight;         /* Blend weight clamped to [0.0f .. 1.0f] */
} rmj_ik_fabrik_desc;

typedef enum rmj_ik_effector_type {
    RMJ_IK_EFFECTOR_TWO_BONE = 0,
    RMJ_IK_EFFECTOR_LOOK_AT  = 1,
    RMJ_IK_EFFECTOR_FOOT     = 2,
    RMJ_IK_EFFECTOR_HAND     = 3,
    RMJ_IK_EFFECTOR_FABRIK   = 4
} rmj_ik_effector_type;

typedef struct rmj_ik_effector_desc {
    rmj_ik_effector_type type;
    union {
        rmj_ik_two_bone_desc two_bone;
        rmj_ik_look_at_desc  look_at;
        rmj_ik_foot_desc     foot;
        rmj_ik_hand_desc     hand;
        rmj_ik_fabrik_desc   fabrik;
    } params;
} rmj_ik_effector_desc;

RMJ_API rmj_result rmj_ik_solve_two_bone(rmj_anim_pose* pose,
                                         const rmj_skeleton_registry* skel_reg,
                                         rmj_skeleton_h skel,
                                         const rmj_ik_two_bone_desc* desc);

RMJ_API rmj_result rmj_ik_solve_look_at(rmj_anim_pose* pose,
                                        const rmj_skeleton_registry* skel_reg,
                                        rmj_skeleton_h skel,
                                        const rmj_ik_look_at_desc* desc);

RMJ_API rmj_result rmj_ik_solve_foot_placement(rmj_anim_pose* pose,
                                               const rmj_skeleton_registry* skel_reg,
                                               rmj_skeleton_h skel,
                                               const rmj_ik_foot_desc* desc);

RMJ_API rmj_result rmj_ik_solve_hand_target(rmj_anim_pose* pose,
                                            const rmj_skeleton_registry* skel_reg,
                                            rmj_skeleton_h skel,
                                            const rmj_ik_hand_desc* desc);

RMJ_API rmj_result rmj_ik_solve_fabrik(rmj_anim_pose* pose,
                                       const rmj_skeleton_registry* skel_reg,
                                       rmj_skeleton_h skel,
                                       const rmj_ik_fabrik_desc* desc);

/* Solve an ordered sequence of effectors on a single pose (validates types, zero heap allocs). */
RMJ_API rmj_result rmj_ik_solve_multi_effector(rmj_anim_pose* pose,
                                               const rmj_skeleton_registry* skel_reg,
                                               rmj_skeleton_h skel,
                                               const rmj_ik_effector_desc* effectors,
                                               rmj_u32 effector_count,
                                               bool compute_skin);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_ANIMATION_IK_H */
