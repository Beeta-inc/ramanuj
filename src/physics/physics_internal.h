#ifndef RAMANUJ_PHYSICS_INTERNAL_H
#define RAMANUJ_PHYSICS_INTERNAL_H

#include "ramanuj/physics/physics.h"

#define RMJ_PHYS_INITIAL_CONTACTS_CAP 2048U
#define RMJ_PHYS_INITIAL_EVENTS_CAP   2048U
#define RMJ_PHYS_MAX_MANIFOLD_PTS     4U
#define RMJ_PHYS_MAX_CONVEX_PTS       4096U

typedef struct rmj_phys_pair_id {
    rmj_phys_body_h a;
    rmj_phys_body_h b;
} rmj_phys_pair_id;

static inline bool rmj_phys_pair_id_eq(rmj_phys_pair_id x, rmj_phys_pair_id y) {
    return rmj_handle_eq(x.a.handle, y.a.handle) && rmj_handle_eq(x.b.handle, y.b.handle);
}

static inline rmj_phys_pair_id rmj_phys_make_pair_id(rmj_phys_body_h a, rmj_phys_body_h b) {
    if (a.handle.index > b.handle.index ||
        (a.handle.index == b.handle.index && a.handle.generation > b.handle.generation)) {
        rmj_phys_body_h t = a; a = b; b = t;
    }
    return (rmj_phys_pair_id){ a, b };
}

typedef struct rmj_phys_manifold {
    rmj_vec3 points[RMJ_PHYS_MAX_MANIFOLD_PTS];
    rmj_f32 penetrations[RMJ_PHYS_MAX_MANIFOLD_PTS];
    rmj_u32 feature_ids[RMJ_PHYS_MAX_MANIFOLD_PTS];
    rmj_vec3 normal; /* points from B to A */
    rmj_u32 count;
} rmj_phys_manifold;

typedef struct rmj_phys_shape_owned {
    rmj_phys_shape_type type;
    rmj_vec3 local_pos;
    rmj_quat local_rot;
    rmj_f32 radius;
    rmj_f32 half_height;
    rmj_vec3 half_extents;
    rmj_vec3 plane_normal;
    rmj_f32 plane_distance;
    /* Owned copied buffers (NULL unless used) */
    rmj_f32* hf_heights;
    rmj_u32 hf_width;
    rmj_u32 hf_depth;
    rmj_f32 hf_cell_x;
    rmj_f32 hf_cell_z;
    rmj_f32 hf_scale;
    rmj_vec3* tri_verts;
    rmj_u32 tri_vert_count;
    rmj_u32* tri_indices;
    rmj_u32 tri_index_count;
    rmj_vec3* convex_pts;
    rmj_u32 convex_count;
    rmj_aabb local_bounds; /* computed for convex/trimesh/hf */
} rmj_phys_shape_owned;

typedef struct rmj_phys_body {
    bool active;
    rmj_phys_body_h handle;
    rmj_entity entity;
    rmj_phys_body_type type;
    rmj_phys_shape_type root_shape_type;
    rmj_phys_shape_owned* leaves;
    rmj_u32 leaf_count;

    rmj_vec3 position;
    rmj_quat rotation;
    rmj_vec3 prev_position;
    rmj_quat prev_rotation;
    rmj_vec3 linear_vel;
    rmj_vec3 angular_vel;
    rmj_vec3 force_accum;
    rmj_vec3 torque_accum;

    rmj_f32 mass;
    rmj_f32 inv_mass;
    rmj_vec3 inv_inertia_local;
    rmj_f32 friction;
    rmj_f32 restitution;
    rmj_f32 linear_damping;
    rmj_f32 angular_damping;
    rmj_u32 layer;
    rmj_u32 mask;

    bool is_trigger;
    bool enable_ccd;
    bool allow_sleep;
    bool lock_rotation;
    bool sleeping;
    rmj_f32 sleep_timer;

    rmj_aabb world_aabb;
    bool unbounded; /* true for infinite planes */
    rmj_f32 min_extent;
} rmj_phys_body;

typedef struct rmj_phys_contact {
    rmj_u32 idx_a;
    rmj_u32 idx_b;
    rmj_phys_pair_id pair_id;
    rmj_u32 feature_id;
    rmj_u32 event_index; /* index in w->events, or UINT32_MAX if none */
    rmj_vec3 point;
    rmj_vec3 normal;     /* points from B to A */
    rmj_vec3 tangent[2]; /* orthonormal tangent basis */
    rmj_f32 penetration;
    rmj_f32 normal_impulse;
    rmj_f32 tangent_impulse[2];
    rmj_f32 friction;
    rmj_f32 restitution;
    rmj_f32 bias_vel;
    bool is_trigger;
} rmj_phys_contact;

typedef struct rmj_phys_warm_point {
    rmj_u32 feature_id;
    rmj_f32 normal_impulse;
    rmj_f32 tangent_impulse[2];
} rmj_phys_warm_point;

typedef struct rmj_phys_pair_prev {
    rmj_phys_pair_id pair_id;
    rmj_entity entity_a;
    rmj_entity entity_b;
    rmj_phys_warm_point warm[RMJ_PHYS_MAX_MANIFOLD_PTS];
    rmj_u32 warm_count;
    bool is_trigger;
    bool seen;
} rmj_phys_pair_prev;

typedef struct rmj_phys_vehicle {
    bool active;
    rmj_phys_vehicle_h handle;
    rmj_phys_body_h chassis;
    rmj_phys_wheel_desc wheels[RMJ_PHYS_MAX_WHEELS];
    rmj_phys_wheel_state states[RMJ_PHYS_MAX_WHEELS];
    rmj_u32 wheel_count;
    rmj_phys_vehicle_input input;
} rmj_phys_vehicle;

struct rmj_physics_world {
    const rmj_allocator* alloc;
    rmj_vec3 gravity;
    rmj_u32 max_bodies;
    rmj_u32 max_vehicles;
    rmj_u32 solver_iterations;
    rmj_f32 sleep_linear_eps;
    rmj_f32 sleep_angular_eps;
    rmj_f32 sleep_time_sec;

    rmj_handle_pool body_handles;
    rmj_phys_body* bodies;

    rmj_handle_pool vehicle_handles;
    rmj_phys_vehicle* vehicles;

    rmj_phys_contact* contacts;
    rmj_u32 contact_count;
    rmj_u32 contact_cap;

    rmj_phys_pair_prev* prev_pairs;
    rmj_u32 prev_pair_count;
    rmj_phys_pair_prev* next_pairs;
    rmj_u32 pair_cap;

    rmj_phys_contact_event* events;
    rmj_u32 event_count;
    rmj_u32 event_cap;

    rmj_u32 overflow_contacts;
    rmj_u32 overflow_events;

    rmj_physics_stats stats;
};

/* Internal narrowphase & query functions (src/physics/narrowphase.c) */
void rmj_phys_leaf_world_pose(const rmj_phys_body* b, const rmj_phys_shape_owned* leaf,
                              rmj_vec3* out_pos, rmj_quat* out_rot);
rmj_aabb rmj_phys_compute_body_aabb(const rmj_phys_body* b, bool* out_unbounded);
bool rmj_phys_collide_bodies_manifold(const rmj_phys_body* a, const rmj_phys_body* b,
                                      rmj_phys_manifold* out_manifold);
bool rmj_phys_collide_bodies(const rmj_phys_body* a, const rmj_phys_body* b,
                             rmj_vec3* out_point, rmj_vec3* out_normal,
                             rmj_f32* out_penetration);
bool rmj_phys_raycast_body(const rmj_phys_body* b, rmj_vec3 origin, rmj_vec3 dir,
                           rmj_f32 max_dist, rmj_f32* out_t, rmj_vec3* out_normal);
bool rmj_phys_overlap_body_sphere(const rmj_phys_body* b, rmj_vec3 center, rmj_f32 radius);

#endif /* RAMANUJ_PHYSICS_INTERNAL_H */
