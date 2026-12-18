#ifndef RAMANUJ_PHYSICS_PHYSICS_H
#define RAMANUJ_PHYSICS_PHYSICS_H

#include "../core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum rmj_shape_type {
    RMJ_SHAPE_SPHERE = 0,
    RMJ_SHAPE_BOX,
    RMJ_SHAPE_CAPSULE,
    RMJ_SHAPE_PLANE
} rmj_shape_type;

typedef struct rmj_collider {
    rmj_shape_type type;
    union {
        struct { f32 radius; } sphere;
        struct { rmj_vec3 half_extents; } box;
        struct { f32 radius; f32 half_height; } capsule;
        struct { rmj_vec3 normal; f32 distance; } plane;
    } data;
} rmj_collider;

typedef enum rmj_body_flags {
    RMJ_BODY_DYNAMIC   = 0,
    RMJ_BODY_STATIC    = 1 << 0,
    RMJ_BODY_KINEMATIC = 1 << 1,
    RMJ_BODY_SLEEPING  = 1 << 2,
    RMJ_BODY_CCD       = 1 << 3
} rmj_body_flags;

typedef struct rmj_rigid_body {
    u32 id;
    u32 flags;
    u32 layer_mask;
    u32 collide_mask;

    rmj_vec3 pos;
    rmj_quat rot;
    rmj_vec3 vel;
    rmj_vec3 ang_vel;
    rmj_vec3 force_accum;
    rmj_vec3 torque_accum;

    f32 mass;
    f32 inv_mass;
    rmj_vec3 inv_inertia_local;
    f32 restitution;
    f32 friction;
    f32 linear_damping;
    f32 angular_damping;
    f32 sleep_timer;

    rmj_collider collider;
    rmj_aabb world_aabb;
    void* user_data;
} rmj_rigid_body;

typedef enum rmj_joint_type {
    RMJ_JOINT_BALL_SOCKET = 0,
    RMJ_JOINT_DISTANCE,
    RMJ_JOINT_HINGE
} rmj_joint_type;

typedef struct rmj_joint {
    u32 id;
    rmj_joint_type type;
    u32 body_a;
    u32 body_b;
    rmj_vec3 local_anchor_a;
    rmj_vec3 local_anchor_b;
    rmj_vec3 local_axis_a;
    f32 target_distance;
    f32 stiffness;
    f32 max_impulse;
    bool disable_self_collision;
} rmj_joint;

typedef struct rmj_contact_point {
    rmj_vec3 pos;
    rmj_vec3 normal; /* Points from A to B */
    f32 penetration;
    f32 normal_impulse;
    f32 tangent_impulse[2];
} rmj_contact_point;

typedef struct rmj_physics_hit {
    bool hit;
    u32 body_id;
    f32 distance;
    rmj_vec3 point;
    rmj_vec3 normal;
} rmj_physics_hit;

typedef struct rmj_physics_stats {
    u32 body_count;
    u32 active_bodies;
    u32 joint_count;
    u32 contact_count;
    u32 substeps_last_step;
    f64 step_time_ms;
} rmj_physics_stats;

typedef struct rmj_physics_world rmj_physics_world;

typedef struct rmj_physics_desc {
    u32 max_bodies;
    u32 max_joints;
    rmj_vec3 gravity;
    u32 solver_iterations;
    u32 substeps;
    f32 fixed_dt;
} rmj_physics_desc;

rmj_physics_world* rmj_physics_create(const rmj_physics_desc* desc);
void rmj_physics_destroy(rmj_physics_world* world);
void rmj_physics_clear(rmj_physics_world* world);

u32 rmj_physics_add_body(rmj_physics_world* world, const rmj_rigid_body* body_desc);
bool rmj_physics_remove_body(rmj_physics_world* world, u32 body_id);
void rmj_physics_update_body(rmj_physics_world* world, u32 body_id);
rmj_rigid_body* rmj_physics_get_body(rmj_physics_world* world, u32 body_id);
const rmj_rigid_body* rmj_physics_get_body_const(const rmj_physics_world* world, u32 body_id);
u32 rmj_physics_body_count(const rmj_physics_world* world);
rmj_rigid_body* rmj_physics_body_at(rmj_physics_world* world, u32 index);

u32 rmj_physics_add_joint(rmj_physics_world* world, const rmj_joint* joint_desc);
void rmj_physics_apply_force(rmj_physics_world* world, u32 body_id, rmj_vec3 force);
void rmj_physics_apply_impulse(rmj_physics_world* world, u32 body_id, rmj_vec3 impulse, rmj_vec3 world_point);

/* Fixed-timestep accumulator step with substeps & sequential impulse solver */
void rmj_physics_step(rmj_physics_world* world, f32 dt);

/* Continuous collision & raycast queries */
rmj_physics_hit rmj_physics_raycast(const rmj_physics_world* world, rmj_ray ray, u32 layer_mask, u32 ignore_body_id);
rmj_physics_hit rmj_physics_sphere_sweep(const rmj_physics_world* world, rmj_vec3 start, rmj_vec3 dir, f32 radius, f32 max_dist, u32 layer_mask, u32 ignore_body_id);

rmj_physics_stats rmj_physics_get_stats(const rmj_physics_world* world);
void rmj_physics_set_gravity(rmj_physics_world* world, rmj_vec3 gravity);
rmj_vec3 rmj_physics_get_gravity(const rmj_physics_world* world);

/* Chaos 4-Wheel Raycast Suspension Vehicle Physics */
typedef struct rmj_vehicle_wheel {
    rmj_vec3 local_offset;
    bool is_front_steer;
    bool is_driven;
    f32 compression;
    f32 prev_length;
    f32 spin_angle;
    f32 steer_angle;
    bool grounded;
    rmj_vec3 contact_point;
} rmj_vehicle_wheel;

typedef struct rmj_vehicle {
    u32 chassis_body_id;
    rmj_vehicle_wheel wheels[4];
    f32 wheel_radius;
    f32 suspension_rest;
    f32 spring_stiffness;
    f32 spring_damping;
    f32 max_engine_force;
    f32 max_brake_force;
    f32 max_steer_rad;
    f32 throttle;
    f32 steering;
    bool handbrake;
    bool nitro_boost;
    f32 speed_mps;
    f32 rpm;
    i32 gear;
} rmj_vehicle;

void rmj_vehicle_init(rmj_vehicle* v, u32 chassis_body_id, bool offroad_truck);
void rmj_vehicle_set_input(rmj_vehicle* v, f32 throttle, f32 steering, bool handbrake, bool nitro_boost);
void rmj_vehicle_step(
    rmj_vehicle* v,
    rmj_physics_world* world,
    f32 dt,
    f32 (*sample_terrain)(const void*, f32, f32),
    const void* terrain_ctx
);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_PHYSICS_PHYSICS_H */
