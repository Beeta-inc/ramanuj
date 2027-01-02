#ifndef RAMANUJ_PHYSICS_PHYSICS_H
#define RAMANUJ_PHYSICS_PHYSICS_H

#include "../core/alloc.h"
#include "../core/handle.h"
#include "../core/math.h"
#include "../ecs/ecs.h"
#include "../ecs/transform.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Physics Service Contract (architecture/08_simulation_architecture.md, ADR-005).
 *
 * State authority:
 *  - Physics owns active dynamic-body state (pose, velocity, forces, sleeping).
 *  - ECS stores body configuration & handles; transforms sync at declared phase
 *    boundaries via rmj_physics_sync_static_from_ecs / rmj_physics_sync_to_ecs.
 *  - Rendering consumes interpolated snapshots only.
 *
 * Backend isolation:
 *  - All handles and worlds are opaque behind a C11 ABI so external backends
 *    (e.g. Jolt Physics C wrapper) can plug in without changing callers.
 *  - Built-in default backend is a deterministic, offline-safe native C11 solver
 *    with separated broadphase, narrowphase, contact cache, sequential-impulse
 *    solver, CCD, sleeping, queries, character controller, and raycast vehicles.
 */

typedef struct rmj_physics_world rmj_physics_world;
typedef struct rmj_phys_body_h { rmj_handle handle; } rmj_phys_body_h;
typedef struct rmj_phys_vehicle_h { rmj_handle handle; } rmj_phys_vehicle_h;
typedef struct rmj_phys_joint_h { rmj_handle handle; } rmj_phys_joint_h;

#define RMJ_PHYS_BODY_INVALID    ((rmj_phys_body_h){ RMJ_HANDLE_INVALID })
#define RMJ_PHYS_VEHICLE_INVALID ((rmj_phys_vehicle_h){ RMJ_HANDLE_INVALID })
#define RMJ_PHYS_JOINT_INVALID   ((rmj_phys_joint_h){ RMJ_HANDLE_INVALID })

#define RMJ_PHYS_LAYER_ALL       0xFFFFFFFFU
#define RMJ_PHYS_LAYER_DEFAULT   (1U << 0)
#define RMJ_PHYS_MAX_COMPOUND    8U
#define RMJ_PHYS_MAX_WHEELS      8U

typedef enum rmj_phys_backend {
    RMJ_PHYS_BACKEND_NATIVE_C11 = 0
} rmj_phys_backend;

typedef enum rmj_phys_body_type {
    RMJ_PHYS_BODY_STATIC = 0,
    RMJ_PHYS_BODY_KINEMATIC,
    RMJ_PHYS_BODY_DYNAMIC
} rmj_phys_body_type;

typedef enum rmj_phys_shape_type {
    RMJ_PHYS_SHAPE_SPHERE = 0,
    RMJ_PHYS_SHAPE_BOX,
    RMJ_PHYS_SHAPE_CAPSULE,
    RMJ_PHYS_SHAPE_PLANE,
    RMJ_PHYS_SHAPE_HEIGHTFIELD,
    RMJ_PHYS_SHAPE_CONVEX_HULL,
    RMJ_PHYS_SHAPE_TRI_MESH,
    RMJ_PHYS_SHAPE_COMPOUND
} rmj_phys_shape_type;

typedef enum rmj_phys_contact_phase {
    RMJ_PHYS_CONTACT_ENTER = 0,
    RMJ_PHYS_CONTACT_STAY,
    RMJ_PHYS_CONTACT_EXIT
} rmj_phys_contact_phase;

typedef struct rmj_phys_heightfield_desc {
    const rmj_f32* heights; /* width * depth samples, row-major (z * width + x) */
    rmj_u32 width;
    rmj_u32 depth;
    rmj_f32 cell_size_x;
    rmj_f32 cell_size_z;
    rmj_f32 height_scale;   /* multiplies raw sample values (0 defaults to 1.0) */
} rmj_phys_heightfield_desc;

typedef struct rmj_phys_trimesh_desc {
    const rmj_vec3* vertices;
    rmj_u32 vertex_count;
    const rmj_u32* indices; /* triangle list, index_count % 3 == 0 */
    rmj_u32 index_count;
} rmj_phys_trimesh_desc;

typedef struct rmj_phys_convex_desc {
    const rmj_vec3* points;
    rmj_u32 point_count;
} rmj_phys_convex_desc;

/* Single leaf shape (used directly or as compound child with local offset). */
typedef struct rmj_phys_shape_leaf {
    rmj_phys_shape_type type;
    rmj_vec3 local_pos;
    rmj_quat local_rot;
    union {
        struct { rmj_f32 radius; } sphere;
        struct { rmj_vec3 half_extents; } box;
        struct { rmj_f32 radius; rmj_f32 half_height; } capsule; /* axis along +Y */
        struct { rmj_vec3 normal; rmj_f32 distance; } plane;     /* dot(n, p) <= distance */
        rmj_phys_heightfield_desc heightfield;
        rmj_phys_trimesh_desc trimesh;
        rmj_phys_convex_desc convex;
    } data;
} rmj_phys_shape_leaf;

typedef struct rmj_phys_shape_desc {
    rmj_phys_shape_type type;
    rmj_phys_shape_leaf leaf; /* used when type != RMJ_PHYS_SHAPE_COMPOUND */
    const rmj_phys_shape_leaf* children; /* copied on create when COMPOUND */
    rmj_u32 child_count;
} rmj_phys_shape_desc;

typedef struct rmj_phys_body_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    rmj_phys_body_type type;
    rmj_phys_shape_desc shape;
    rmj_entity entity;          /* optional ECS entity association */
    rmj_vec3 position;
    rmj_quat rotation;
    rmj_vec3 linear_velocity;
    rmj_vec3 angular_velocity;
    rmj_f32 mass;               /* dynamic only; <= 0 defaults to 1.0 */
    rmj_f32 friction;           /* [0..2], default 0.5 */
    rmj_f32 restitution;        /* [0..1], default 0.1 */
    rmj_f32 linear_damping;     /* default 0.02 */
    rmj_f32 angular_damping;    /* default 0.05 */
    rmj_u32 layer;              /* 0 defaults to RMJ_PHYS_LAYER_DEFAULT */
    rmj_u32 mask;               /* 0 defaults to RMJ_PHYS_LAYER_ALL */
    bool is_trigger;
    bool enable_ccd;
    bool allow_sleep;
    bool lock_rotation;         /* locks angular integration (useful for capsules/chars) */
    bool start_sleeping;
    rmj_f32 break_impulse;      /* >0 emits RMJ_PHYS_DESTRUCT_BODY_FRACTURED on exceeding contact impulse */
} rmj_phys_body_desc;

typedef struct rmj_phys_body_state {
    rmj_vec3 position;
    rmj_quat rotation;
    rmj_vec3 linear_velocity;
    rmj_vec3 angular_velocity;
    bool sleeping;
    bool active;
} rmj_phys_body_state;

typedef struct rmj_phys_contact_event {
    rmj_phys_body_h body_a;
    rmj_phys_body_h body_b;
    rmj_entity entity_a;
    rmj_entity entity_b;
    rmj_vec3 point;
    rmj_vec3 normal; /* points from B to A */
    rmj_f32 penetration;
    rmj_f32 normal_impulse;
    rmj_phys_contact_phase phase;
    bool is_trigger;
} rmj_phys_contact_event;

typedef struct rmj_phys_ray_hit {
    bool hit;
    rmj_phys_body_h body;
    rmj_entity entity;
    rmj_vec3 point;
    rmj_vec3 normal;
    rmj_f32 distance;
} rmj_phys_ray_hit;

typedef struct rmj_phys_wheel_desc {
    rmj_vec3 hardpoint_local;     /* chassis-local suspension mount */
    rmj_f32 rest_length;
    rmj_f32 wheel_radius;
    rmj_f32 suspension_stiffness; /* N/m */
    rmj_f32 suspension_damping;   /* N*s/m */
    rmj_f32 max_force;
    rmj_f32 tire_grip;            /* lateral friction coefficient */
    bool driven;
    bool steerable;
} rmj_phys_wheel_desc;

#define RMJ_PHYS_MAX_GEARS       10U

typedef struct rmj_phys_drivetrain_desc {
    bool    enabled;
    rmj_f32 idle_rpm;              /* 0 defaults to 800 */
    rmj_f32 redline_rpm;           /* 0 defaults to 6500 */
    rmj_f32 peak_torque_nm;        /* 0 defaults to 320 */
    rmj_f32 final_drive_ratio;     /* 0 defaults to 3.7 */
    rmj_f32 reverse_ratio;         /* 0 defaults to 3.2 (positive magnitude) */
    rmj_f32 gear_ratios[RMJ_PHYS_MAX_GEARS]; /* forward gear ratios (0 count uses 5-speed defaults) */
    rmj_u32 gear_count;
    rmj_f32 shift_up_rpm;          /* 0 defaults to 0.85 * redline_rpm */
    rmj_f32 shift_down_rpm;        /* 0 defaults to 0.38 * redline_rpm */
    rmj_f32 shift_time_sec;        /* 0 defaults to 0.18 s */
    rmj_f32 engine_braking_torque; /* N*m at redline off-throttle (0 defaults to 40) */
    rmj_f32 drivetrain_efficiency; /* [0.1..1.0], 0 defaults to 0.88 */
} rmj_phys_drivetrain_desc;

typedef struct rmj_phys_drivetrain_state {
    rmj_i32 current_gear;     /* -1 = R, 0 = N, 1..gear_count = forward */
    rmj_f32 engine_rpm;
    rmj_f32 wheel_rpm;
    rmj_f32 vehicle_speed_ms;
    rmj_f32 drive_torque_nm;
    bool    shifting;
} rmj_phys_drivetrain_state;

typedef struct rmj_phys_vehicle_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    rmj_phys_body_h chassis;
    rmj_phys_wheel_desc wheels[RMJ_PHYS_MAX_WHEELS];
    rmj_u32 wheel_count;
    bool enable_ackermann;         /* computes inner/outer steer angles from wheel hardpoints */
    rmj_f32 anti_roll_stiffness;   /* N/m coupling left/right axle compression (0 disables) */
    rmj_phys_drivetrain_desc drivetrain;
} rmj_phys_vehicle_desc;

typedef struct rmj_phys_vehicle_input {
    rmj_f32 throttle;     /* [-1..1] */
    rmj_f32 brake;        /* [0..1] */
    rmj_f32 steer_rad;    /* steering angle in radians */
    rmj_f32 engine_force; /* total drive force split across driven wheels (when drivetrain disabled) */
    rmj_f32 brake_force;
    rmj_i32 gear_override;/* 0 = automatic, -1 = reverse, 1..gear_count = manual forward gear */
} rmj_phys_vehicle_input;

typedef struct rmj_phys_wheel_state {
    bool grounded;
    rmj_f32 compression; /* [0..rest_length] */
    rmj_vec3 contact_point;
    rmj_vec3 contact_normal;
    rmj_f32 suspension_force;
    rmj_f32 steer_angle_rad;
    rmj_f32 spin_angle_rad;
    rmj_f32 angular_vel_rad_s;
} rmj_phys_wheel_state;

typedef struct rmj_phys_character_desc {
    rmj_f32 max_slope_deg; /* default 45 deg */
    rmj_f32 step_height;   /* default 0.35 m */
    rmj_f32 skin_width;    /* default 0.02 m */
} rmj_phys_character_desc;

typedef struct rmj_phys_character_move_result {
    rmj_vec3 final_position;
    bool grounded;
    rmj_vec3 ground_normal;
    bool stepped_up;
    bool hit_wall;
} rmj_phys_character_move_result;

typedef struct rmj_physics_world_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    const rmj_allocator* alloc; /* NULL uses default allocator */
    rmj_phys_backend backend;
    rmj_vec3 gravity;           /* (0,0,0) uses (0, -9.81, 0) */
    bool zero_gravity;          /* explicitly keep gravity == (0,0,0) */
    rmj_u32 max_bodies;         /* 0 = default (1024) */
    rmj_u32 max_vehicles;       /* 0 = default (64) */
    rmj_u32 max_joints;         /* 0 = default (512) */
    rmj_u32 solver_iterations;  /* 0 = default (10) */
    rmj_f32 sleep_linear_eps;   /* 0 = default (0.05 m/s) */
    rmj_f32 sleep_angular_eps;  /* 0 = default (0.05 rad/s) */
    rmj_f32 sleep_time_sec;     /* 0 = default (0.5 s) */
    rmj_u32 substeps;           /* 0 or 1 = single step; [2..16] internal fixed substeps per step */
} rmj_physics_world_desc;

typedef struct rmj_physics_stats {
    rmj_u32 body_count;
    rmj_u32 dynamic_count;
    rmj_u32 sleeping_count;
    rmj_u32 active_joints;
    rmj_u32 broadphase_pairs;
    rmj_u32 active_contacts;
    rmj_u32 contact_events;
    rmj_u32 destruction_events;
    rmj_u32 ccd_substeps;
    rmj_u64 step_count;
    rmj_u32 overflow_contacts;
    rmj_u32 overflow_events;
    rmj_u32 overflow_destruct;
    rmj_u32 overflow_pairs;
    rmj_f32 max_joint_error;
    rmj_u32 dbvt_height_dynamic;
    rmj_u32 dbvt_height_static;
    rmj_u32 island_count;
    rmj_u32 max_island_size;
    rmj_u32 overflow_bvh;
} rmj_physics_stats;

typedef void (*rmj_phys_range_fn)(rmj_u32 start, rmj_u32 end, void* user_data, rmj_u32 worker_index);
typedef rmj_result (*rmj_phys_parallel_for_fn)(void* ctx, rmj_u32 count, rmj_u32 batch_size,
                                               rmj_phys_range_fn fn, void* user_data);

/* Built-in ECS binding component (config + authority handle). */
typedef struct rmj_comp_physics_body {
    rmj_phys_body_h body;
    rmj_phys_body_type type;
    bool sync_to_ecs;
} rmj_comp_physics_body;

/* Lifecycle */
RMJ_API rmj_result rmj_physics_create(const rmj_physics_world_desc* desc, rmj_physics_world** out_world);
RMJ_API void       rmj_physics_destroy(rmj_physics_world* world);

/* Body creation, destruction & validation */
RMJ_API rmj_result rmj_physics_body_create(rmj_physics_world* world, const rmj_phys_body_desc* desc,
                                           rmj_phys_body_h* out_body);
RMJ_API rmj_result rmj_physics_body_destroy(rmj_physics_world* world, rmj_phys_body_h body);
RMJ_API rmj_result rmj_physics_body_validate(const rmj_physics_world* world, rmj_phys_body_h body);

/* Explicit dynamic-body commands (forces/torques cleared after each step) */
RMJ_API rmj_result rmj_physics_body_get_state(const rmj_physics_world* world, rmj_phys_body_h body,
                                              rmj_phys_body_state* out_state);
RMJ_API rmj_result rmj_physics_body_set_pose(rmj_physics_world* world, rmj_phys_body_h body,
                                             rmj_vec3 position, rmj_quat rotation);
RMJ_API rmj_result rmj_physics_body_set_velocity(rmj_physics_world* world, rmj_phys_body_h body,
                                                 rmj_vec3 linear_vel, rmj_vec3 angular_vel);
RMJ_API rmj_result rmj_physics_body_add_force(rmj_physics_world* world, rmj_phys_body_h body,
                                              rmj_vec3 force);
RMJ_API rmj_result rmj_physics_body_add_force_at_point(rmj_physics_world* world, rmj_phys_body_h body,
                                                       rmj_vec3 force, rmj_vec3 world_point);
RMJ_API rmj_result rmj_physics_body_add_torque(rmj_physics_world* world, rmj_phys_body_h body,
                                               rmj_vec3 torque);
RMJ_API rmj_result rmj_physics_body_add_impulse(rmj_physics_world* world, rmj_phys_body_h body,
                                                rmj_vec3 impulse);
RMJ_API rmj_result rmj_physics_body_wake(rmj_physics_world* world, rmj_phys_body_h body);
RMJ_API rmj_result rmj_physics_body_get_type(const rmj_physics_world* world, rmj_phys_body_h body,
                                             rmj_phys_body_type* out_type);
RMJ_API rmj_result rmj_physics_body_set_type(rmj_physics_world* world, rmj_phys_body_h body,
                                             rmj_phys_body_type type, rmj_f32 dynamic_mass);
RMJ_API rmj_result rmj_physics_body_set_filter(rmj_physics_world* world, rmj_phys_body_h body,
                                               rmj_u32 layer, rmj_u32 mask);

/* Fixed-step simulation & diagnostics */
RMJ_API rmj_result rmj_physics_step(rmj_physics_world* world, rmj_f32 fixed_dt);
/* Deterministic parallel island step (bit-exact across worker counts; NULL falls back to serial). */
RMJ_API rmj_result rmj_physics_step_parallel(rmj_physics_world* world, rmj_f32 fixed_dt,
                                             rmj_phys_parallel_for_fn parallel_for,
                                             void* parallel_ctx);
/* Pre-validate and shift all body poses, BVH nodes, cached contacts, and events by -delta. */
RMJ_API bool       rmj_physics_can_shift_origin(const rmj_physics_world* world, rmj_vec3 delta);
RMJ_API rmj_result rmj_physics_shift_origin(rmj_physics_world* world, rmj_vec3 delta);
RMJ_API void       rmj_physics_get_stats(const rmj_physics_world* world, rmj_physics_stats* out_stats);
RMJ_API rmj_u32    rmj_physics_get_contact_events(const rmj_physics_world* world,
                                                  const rmj_phys_contact_event** out_events);

/* Spatial queries */
RMJ_API rmj_result rmj_physics_raycast(
    const rmj_physics_world* world,
    rmj_vec3 origin,
    rmj_vec3 dir,
    rmj_f32 max_dist,
    rmj_u32 layer_mask,
    rmj_phys_body_h ignore_body,
    rmj_phys_ray_hit* out_hit
);
RMJ_API rmj_result rmj_physics_raycast_ex(
    const rmj_physics_world* world,
    rmj_vec3 origin,
    rmj_vec3 dir,
    rmj_f32 max_dist,
    rmj_u32 layer_mask,
    rmj_phys_body_h ignore_body,
    rmj_phys_ray_hit* out_hit,
    bool* out_overflow
);

RMJ_API rmj_result rmj_physics_raycast_ignore_list(
    const rmj_physics_world* world,
    rmj_vec3 origin,
    rmj_vec3 dir,
    rmj_f32 max_dist,
    rmj_u32 layer_mask,
    const rmj_phys_body_h* ignore_bodies,
    rmj_u32 ignore_count,
    rmj_phys_ray_hit* out_hit
);
RMJ_API rmj_result rmj_physics_raycast_ignore_list_ex(
    const rmj_physics_world* world,
    rmj_vec3 origin,
    rmj_vec3 dir,
    rmj_f32 max_dist,
    rmj_u32 layer_mask,
    const rmj_phys_body_h* ignore_bodies,
    rmj_u32 ignore_count,
    rmj_phys_ray_hit* out_hit,
    bool* out_overflow
);

RMJ_API rmj_result rmj_physics_overlap_sphere(
    const rmj_physics_world* world,
    rmj_vec3 center,
    rmj_f32 radius,
    rmj_u32 layer_mask,
    rmj_phys_body_h* out_bodies,
    rmj_u32 max_out,
    rmj_u32* out_count
);
RMJ_API rmj_result rmj_physics_overlap_sphere_ex(
    const rmj_physics_world* world,
    rmj_vec3 center,
    rmj_f32 radius,
    rmj_u32 layer_mask,
    rmj_phys_body_h* out_bodies,
    rmj_u32 max_out,
    rmj_u32* out_count,
    bool* out_overflow
);

/* Suspension vehicle subsystem */
RMJ_API rmj_result rmj_physics_vehicle_create(rmj_physics_world* world, const rmj_phys_vehicle_desc* desc,
                                              rmj_phys_vehicle_h* out_vehicle);
RMJ_API rmj_result rmj_physics_vehicle_destroy(rmj_physics_world* world, rmj_phys_vehicle_h vehicle);
RMJ_API rmj_result rmj_physics_vehicle_set_input(rmj_physics_world* world, rmj_phys_vehicle_h vehicle,
                                                 const rmj_phys_vehicle_input* input);
RMJ_API rmj_result rmj_physics_vehicle_get_wheel_state(const rmj_physics_world* world,
                                                       rmj_phys_vehicle_h vehicle,
                                                       rmj_u32 wheel_idx,
                                                       rmj_phys_wheel_state* out_state);
RMJ_API rmj_result rmj_physics_vehicle_get_drivetrain_state(const rmj_physics_world* world,
                                                            rmj_phys_vehicle_h vehicle,
                                                            rmj_phys_drivetrain_state* out_state);

/* Kinematic capsule character controller (slopes + step-up) */
RMJ_API rmj_result rmj_physics_character_move(
    rmj_physics_world* world,
    rmj_phys_body_h capsule_body,
    const rmj_phys_character_desc* cfg,
    rmj_vec3 desired_velocity,
    rmj_f32 dt,
    rmj_phys_character_move_result* out_result
);

/* ECS <-> Physics authority synchronization helpers (ADR-005) */
RMJ_API rmj_result rmj_ecs_register_physics_component(rmj_ecs_world* ecs, rmj_comp_id* out_id);
RMJ_API rmj_comp_id rmj_ecs_physics_comp_id(const rmj_ecs_world* ecs);
RMJ_API rmj_result rmj_physics_sync_static_from_ecs(rmj_physics_world* world, rmj_ecs_world* ecs);
RMJ_API rmj_result rmj_physics_sync_to_ecs(const rmj_physics_world* world, rmj_ecs_world* ecs);

/* Destruction / fracture events (emitted at step boundary for gameplay, collision & visuals) */
typedef enum rmj_phys_destruction_type {
    RMJ_PHYS_DESTRUCT_JOINT_BROKEN = 0,
    RMJ_PHYS_DESTRUCT_BODY_FRACTURED
} rmj_phys_destruction_type;

typedef struct rmj_phys_destruction_event {
    rmj_phys_destruction_type type;
    rmj_phys_joint_h          joint;
    rmj_phys_body_h           body_a;
    rmj_phys_body_h           body_b;
    rmj_entity                entity_a;
    rmj_entity                entity_b;
    rmj_vec3                  point;
    rmj_vec3                  normal;
    rmj_f32                   impulse;
    rmj_f32                   force;
    rmj_f32                   torque;
} rmj_phys_destruction_event;

RMJ_API rmj_result rmj_physics_body_set_break_impulse(rmj_physics_world* world, rmj_phys_body_h body,
                                                      rmj_f32 break_impulse);
RMJ_API rmj_u32    rmj_physics_get_destruction_events(const rmj_physics_world* world,
                                                      const rmj_phys_destruction_event** out_events);

/* Joints / Constraints (ragdolls, doors, chains, breakable fixed welds) */
typedef enum rmj_phys_joint_type {
    RMJ_PHYS_JOINT_DISTANCE = 0,
    RMJ_PHYS_JOINT_BALL_SOCKET,
    RMJ_PHYS_JOINT_HINGE,
    RMJ_PHYS_JOINT_CONE_TWIST,
    RMJ_PHYS_JOINT_FIXED
} rmj_phys_joint_type;

typedef struct rmj_phys_joint_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    rmj_phys_joint_type type;
    rmj_phys_body_h body_a;
    rmj_phys_body_h body_b;
    rmj_vec3 local_anchor_a;
    rmj_vec3 local_anchor_b;
    rmj_vec3 local_axis_a;      /* HINGE pin / CONE_TWIST bone axis (zero -> (0,1,0)) */
    rmj_vec3 local_axis_b;      /* zero -> rotated from local_axis_a at create time */
    rmj_vec3 local_ref_a;       /* reference perpendicular axis for angle/twist (zero -> auto) */
    rmj_vec3 local_ref_b;       /* zero -> rotated from local_ref_a at create time */
    rmj_f32 distance;           /* RMJ_PHYS_JOINT_DISTANCE: target length (<0 uses initial distance) */
    rmj_f32 stiffness;          /* [0..1] Baumgarte position stabilization factor (0 defaults to 0.2) */
    bool enable_limits;         /* HINGE [min,max] or CONE_TWIST swing/twist limits */
    rmj_f32 min_angle_rad;      /* HINGE lower limit in [-pi..pi] */
    rmj_f32 max_angle_rad;      /* HINGE upper limit in [-pi..pi] */
    rmj_f32 swing_limit_rad;    /* CONE_TWIST half-cone angle in [0..pi] */
    rmj_f32 twist_limit_rad;    /* CONE_TWIST symmetric twist limit in [0..pi] */
    bool enable_motor;          /* HINGE angular velocity motor */
    rmj_f32 motor_target_vel;   /* rad/s (body B relative to body A around hinge axis) */
    rmj_f32 max_motor_torque;   /* N*m */
    rmj_f32 break_force;        /* >0 breaks joint when linear constraint force (N) exceeds limit */
    rmj_f32 break_torque;       /* >0 breaks joint when angular constraint torque (N*m) exceeds limit */
    bool collide_connected;
    rmj_f32 compliance;         /* >=0 XPBD/CFM inverse stiffness (0 = rigid hard constraint) */
    rmj_f32 max_bias_vel;       /* >=0 Baumgarte velocity bias clamp in m/s & rad/s (0 defaults to 10.0) */
    bool disable_warm_start;    /* false (default) enables cross-step constraint warm starting */
} rmj_phys_joint_desc;

typedef struct rmj_phys_joint_state {
    bool active;
    bool broken;
    rmj_f32 angle_rad;          /* HINGE angle or CONE_TWIST swing angle */
    rmj_f32 twist_rad;          /* CONE_TWIST twist angle */
    rmj_f32 reaction_force;     /* N */
    rmj_f32 reaction_torque;    /* N*m */
    rmj_f32 position_error;     /* anchor separation or distance error (meters) */
} rmj_phys_joint_state;

RMJ_API rmj_result rmj_physics_joint_create(rmj_physics_world* world, const rmj_phys_joint_desc* desc,
                                            rmj_phys_joint_h* out_joint);
RMJ_API rmj_result rmj_physics_joint_destroy(rmj_physics_world* world, rmj_phys_joint_h joint);
RMJ_API rmj_result rmj_physics_joint_get_state(const rmj_physics_world* world, rmj_phys_joint_h joint,
                                               rmj_phys_joint_state* out_state);
RMJ_API rmj_result rmj_physics_joint_set_motor(rmj_physics_world* world, rmj_phys_joint_h joint,
                                               bool enable, rmj_f32 target_vel, rmj_f32 max_torque);

/* Heightfield helper shared by terrain/collision/tests */
RMJ_API bool rmj_phys_sample_heightfield(
    const rmj_phys_heightfield_desc* hf,
    rmj_vec3 origin,
    rmj_f32 world_x,
    rmj_f32 world_z,
    rmj_f32* out_height,
    rmj_vec3* out_normal
);

/* Pure C11 Debug Visualization API (zero renderer/OS headers, zero heap allocations). */
typedef struct rmj_phys_debug_line {
    rmj_vec3 a;
    rmj_vec3 b;
    rmj_u32  color_rgba; /* 0xRRGGBBAA */
} rmj_phys_debug_line;

typedef enum rmj_phys_debug_flags {
    RMJ_PHYS_DEBUG_SHAPES   = 1U << 0,
    RMJ_PHYS_DEBUG_AABBS    = 1U << 1,
    RMJ_PHYS_DEBUG_CONTACTS = 1U << 2,
    RMJ_PHYS_DEBUG_JOINTS   = 1U << 3,
    RMJ_PHYS_DEBUG_VEHICLES = 1U << 4,
    RMJ_PHYS_DEBUG_BVH      = 1U << 5,
    RMJ_PHYS_DEBUG_ALL      = 0x3FU
} rmj_phys_debug_flags;

typedef void (*rmj_phys_debug_line_fn)(const rmj_phys_debug_line* line, void* user_data);

/* Emits debug wireframe lines to emit_fn (may be NULL to count only). Returns total lines emitted. */
RMJ_API rmj_u32 rmj_physics_debug_draw(const rmj_physics_world* world,
                                       rmj_u32 flags,
                                       rmj_phys_debug_line_fn emit_fn,
                                       void* user_data);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_PHYSICS_PHYSICS_H */
