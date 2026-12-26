#ifndef RAMANUJ_ANIM_PHYSICS_RAGDOLL_H
#define RAMANUJ_ANIM_PHYSICS_RAGDOLL_H

#include "../animation/animation_pose.h"
#include "../physics/physics.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Animation <-> Physics Ragdoll & Physical Animation Bridge (T2.3-I).
 *
 * Layering guarantees:
 *  - Separate target ramanuj::anim_physics so ramanuj::animation stays 100% pure
 *    with zero physics/ECS dependencies.
 *  - Zero hardcoded bone names, skeleton layouts, axes, masses, or limb counts.
 *  - Zero heap allocations per frame (all scratch buffers pre-allocated at create).
 *  - Respects ADR-005 state authority: dynamic physics bodies own simulation state;
 *    animation never overwrites active dynamic bodies.
 *  - Atomic stale-handle validation before mutating poses or physics body types.
 */

typedef struct rmj_ragdoll rmj_ragdoll;

typedef enum rmj_ragdoll_mode {
    RMJ_RAGDOLL_ANIMATED            = 0, /* Bodies KINEMATIC, driven from animation pose */
    RMJ_RAGDOLL_BLENDING_TO_RAGDOLL = 1, /* Bodies DYNAMIC; pose blends snapshot -> physics */
    RMJ_RAGDOLL_SIMULATED           = 2, /* Bodies DYNAMIC; pose read fully from physics */
    RMJ_RAGDOLL_RECOVERING          = 3, /* Bodies KINEMATIC; pose blends physics snapshot -> anim */
    RMJ_RAGDOLL_PARTIAL             = 4  /* Per-bone weight decides KINEMATIC vs DYNAMIC */
} rmj_ragdoll_mode;

typedef struct rmj_ragdoll_bone_binding {
    rmj_u32         bone_index;   /* Skeleton bone index (must be unique across bindings) */
    rmj_phys_body_h body;         /* Valid physics body handle (must be unique across bindings) */
    rmj_transform   body_offset;  /* Rigid body frame relative to bone frame (unit scale) */
    rmj_f32         weight;       /* Per-bone physical weight in [0..1] (used in PARTIAL/blends) */
    bool            is_root_body; /* Optional flag (at most one binding) for root sync & recovery */
} rmj_ragdoll_bone_binding;

typedef struct rmj_ragdoll_desc {
    rmj_u32                         struct_size;
    rmj_u32                         version;
    const rmj_allocator*            alloc;         /* NULL uses default allocator */
    const rmj_skeleton_registry*    skel_reg;
    rmj_skeleton_h                  skeleton;
    rmj_physics_world*              phys_world;
    const rmj_ragdoll_bone_binding* bindings;
    rmj_u32                         binding_count; /* Must be in [1..bone_count] */
} rmj_ragdoll_desc;

typedef struct rmj_ragdoll_recover_desc {
    rmj_f32  blend_duration;      /* Seconds to blend ragdoll snapshot -> anim (0 = instant) */
    bool     align_root_to_phys;  /* Reposition character root to ragdoll root body (yaw-upright) */
    bool     raycast_ground;      /* Raycast along -up_axis to snap character root to ground */
    rmj_vec3 up_axis;             /* Non-zero up axis (zero -> (0,1,0)) */
    rmj_vec3 forward_axis_local;  /* Local bone forward for yaw extraction (zero -> (0,0,-1)) */
    rmj_u32  ground_layer_mask;   /* Layer mask for ground ray (0 -> RMJ_PHYS_LAYER_DEFAULT) */
    rmj_f32  ray_up_offset;       /* Start ray offset along +up_axis (<=0 -> 0.5f) */
    rmj_f32  ray_max_dist;        /* Max ground ray length (<=0 -> 3.0f) */
    rmj_f32  foot_height_offset;  /* Offset along +up_axis from hit point to character origin */
} rmj_ragdoll_recover_desc;

RMJ_API rmj_result rmj_ragdoll_create(const rmj_ragdoll_desc* desc, rmj_ragdoll** out_ragdoll);
RMJ_API void       rmj_ragdoll_destroy(rmj_ragdoll* ragdoll);

RMJ_API rmj_ragdoll_mode rmj_ragdoll_get_mode(const rmj_ragdoll* ragdoll);
RMJ_API rmj_u32          rmj_ragdoll_get_binding_count(const rmj_ragdoll* ragdoll);
RMJ_API rmj_f32          rmj_ragdoll_get_blend_alpha(const rmj_ragdoll* ragdoll);

/*
 * Drive KINEMATIC bound bodies from the evaluated animation pose and track finite-difference
 * velocities over dt for realistic momentum handoff when entering ragdoll.
 * Dynamic bodies (in SIMULATED/BLENDING_TO_RAGDOLL or weighted PARTIAL bones) are NEVER overwritten.
 */
RMJ_API rmj_result rmj_ragdoll_sync_to_physics(rmj_ragdoll* ragdoll,
                                               const rmj_transform* character_world_tr,
                                               const rmj_anim_pose* pose,
                                               rmj_f32 dt);

/*
 * Switch all bound bodies to DYNAMIC, transferring tracked animated momentum scaled by
 * velocity_scale (must be >= 0). If blend_in_sec > 0, smoothly blends current_pose into
 * simulated physics pose before entering RMJ_RAGDOLL_SIMULATED.
 */
RMJ_API rmj_result rmj_ragdoll_trigger_ragdoll(rmj_ragdoll* ragdoll,
                                               const rmj_transform* character_world_tr,
                                               const rmj_anim_pose* current_pose,
                                               rmj_f32 blend_in_sec,
                                               rmj_f32 velocity_scale);

/*
 * Enter RMJ_RAGDOLL_PARTIAL mode where each binding with weight > 0.001 is DYNAMIC
 * and bindings with weight <= 0.001 remain KINEMATIC. Call rmj_ragdoll_sync_to_physics
 * first while in ANIMATED mode if bodies may be stale relative to the current pose.
 */
RMJ_API rmj_result rmj_ragdoll_set_partial_mode(rmj_ragdoll* ragdoll);

/*
 * Update per-bone physical weight in [0..1]. In PARTIAL mode, immediately switches the
 * corresponding body between KINEMATIC and DYNAMIC as the weight crosses 0.001.
 */
RMJ_API rmj_result rmj_ragdoll_set_bone_weight(rmj_ragdoll* ragdoll,
                                               rmj_u32 bone_index,
                                               rmj_f32 weight);

/*
 * Capture the current physics ragdoll pose, switch bound bodies back to KINEMATIC,
 * optionally realign/ground-snap io_character_tr, and smoothly blend back to animation.
 * Passing cfg == NULL performs an immediate in-place reset to ANIMATED.
 * Ground raycasts automatically ignore every bound ragdoll body via
 * rmj_physics_raycast_ignore_list.
 */
RMJ_API rmj_result rmj_ragdoll_recover(rmj_ragdoll* ragdoll,
                                       const rmj_ragdoll_recover_desc* cfg,
                                       rmj_transform* io_character_tr,
                                       const rmj_anim_pose* current_pose);

typedef struct rmj_ragdoll_pd_config {
    rmj_f32 linear_kp;   /* Positional spring stiffness (N/m, >= 0; 0 disables linear drive) */
    rmj_f32 linear_kd;   /* Positional velocity damping (N*s/m, >= 0) */
    rmj_f32 angular_kp;  /* Rotational spring stiffness (N*m/rad, >= 0; 0 disables angular drive) */
    rmj_f32 angular_kd;  /* Rotational velocity damping (N*m*s/rad, >= 0) */
    rmj_f32 max_force;   /* Clamped linear force magnitude (N, >= 0; 0 = unclamped) */
    rmj_f32 max_torque;  /* Clamped angular torque magnitude (N*m, >= 0; 0 = unclamped) */
} rmj_ragdoll_pd_config;

/*
 * Active physical-animation PD motor drive: applies clamped spring-damper forces and
 * shortest-arc torques on active DYNAMIC bound bodies toward target_pose (never overwrites
 * dynamic body poses or velocities directly — obeys ADR-005). Call before rmj_physics_step.
 * In PARTIAL mode, per-bone physical weight scales the drive only on dynamic bones.
 */
RMJ_API rmj_result rmj_ragdoll_apply_pd_drive(rmj_ragdoll* ragdoll,
                                              const rmj_transform* character_world_tr,
                                              const rmj_anim_pose* target_pose,
                                              const rmj_ragdoll_pd_config* cfg);

/*
 * Read active dynamic body poses back into io_pose in topological order, applying inverse
 * body_offset and preserving bone scales. When sync_root_transform is true and a root
 * binding is active in SIMULATED mode, io_character_tr follows the root physics body and
 * root-level bone locals are rebased so every child bone remains exact in world space.
 */
RMJ_API rmj_result rmj_ragdoll_sync_from_physics(rmj_ragdoll* ragdoll,
                                                 rmj_f32 dt,
                                                 rmj_transform* io_character_tr,
                                                 bool sync_root_transform,
                                                 rmj_anim_pose* io_pose);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_ANIM_PHYSICS_RAGDOLL_H */
