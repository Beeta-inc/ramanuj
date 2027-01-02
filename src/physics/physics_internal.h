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

/* ---- Spatial Acceleration: Dynamic BVH (DBVT) & Static Triangle BVH ---- */
#define RMJ_PHYS_DBVT_NULL UINT32_MAX

typedef struct rmj_dbvt_node {
    rmj_aabb box;
    rmj_u32 parent;
    rmj_u32 child[2];
    rmj_u32 user_id; /* body index for leaf nodes */
    int height;
} rmj_dbvt_node;

typedef struct rmj_dbvt {
    const rmj_allocator* alloc;
    rmj_dbvt_node* nodes;
    rmj_u32 cap;
    rmj_u32 count;
    rmj_u32 root;
    rmj_u32 free_head;
} rmj_dbvt;

typedef struct rmj_tri_bvh_node {
    rmj_aabb box;
    rmj_u32 left;
    rmj_u32 right;
    rmj_u32 tri_start;
    rmj_u32 tri_count; /* >0 means leaf */
} rmj_tri_bvh_node;

typedef struct rmj_tri_bvh {
    const rmj_allocator* alloc;
    rmj_tri_bvh_node* nodes;
    rmj_u32 node_count;
    rmj_u32 node_cap;
    rmj_u32* tri_order;
    rmj_u32 tri_count;
} rmj_tri_bvh;

typedef void (*rmj_dbvt_visit_fn)(rmj_u32 user_id, void* ctx);
typedef void (*rmj_tri_visit_fn)(rmj_u32 tri_idx, void* ctx);

rmj_result rmj_dbvt_init(rmj_dbvt* tree, const rmj_allocator* alloc, rmj_u32 initial_cap);
void       rmj_dbvt_destroy(rmj_dbvt* tree);
rmj_u32    rmj_dbvt_insert(rmj_dbvt* tree, rmj_aabb tight_box, rmj_u32 user_id);
void       rmj_dbvt_remove(rmj_dbvt* tree, rmj_u32 proxy);
void       rmj_dbvt_update(rmj_dbvt* tree, rmj_u32 proxy, rmj_aabb tight_box, rmj_vec3 disp);
void       rmj_dbvt_shift(rmj_dbvt* tree, rmj_vec3 delta);
rmj_u32    rmj_dbvt_height(const rmj_dbvt* tree);
void       rmj_dbvt_query_aabb(const rmj_dbvt* tree, rmj_aabb query, rmj_dbvt_visit_fn fn, void* ctx);
void       rmj_dbvt_query_ray(const rmj_dbvt* tree, rmj_ray ray, rmj_f32 max_t, rmj_dbvt_visit_fn fn, void* ctx);
bool       rmj_dbvt_query_aabb_ex(const rmj_dbvt* tree, rmj_aabb query, rmj_dbvt_visit_fn fn, void* ctx);
bool       rmj_dbvt_query_ray_ex(const rmj_dbvt* tree, rmj_ray ray, rmj_f32 max_t, rmj_dbvt_visit_fn fn, void* ctx);
rmj_u32    rmj_dbvt_debug_draw(const rmj_dbvt* tree, rmj_u32 color_rgba,
                               rmj_phys_debug_line_fn emit_fn, void* user_data);

rmj_result rmj_tri_bvh_build(rmj_tri_bvh* bvh, const rmj_allocator* alloc,
                             const rmj_vec3* verts, const rmj_u32* indices, rmj_u32 index_count);
void       rmj_tri_bvh_destroy(rmj_tri_bvh* bvh);
void       rmj_tri_bvh_query_aabb(const rmj_tri_bvh* bvh, rmj_aabb local_box, rmj_tri_visit_fn fn, void* ctx);
void       rmj_tri_bvh_query_ray(const rmj_tri_bvh* bvh, rmj_ray local_ray, rmj_f32 max_t, rmj_tri_visit_fn fn, void* ctx);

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
    rmj_tri_bvh tri_bvh;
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
    rmj_vec3 veh_force_accum;
    rmj_vec3 veh_torque_accum;

    rmj_f32 mass;
    rmj_f32 base_mass;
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

    rmj_f32 break_impulse;
    bool fractured_this_step;
    rmj_u32 ignore_joint_count; /* active !collide_connected joints referencing this body */

    rmj_aabb world_aabb;
    bool unbounded; /* true for infinite planes */
    rmj_u32 bvh_proxy;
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
    rmj_vec3 point;
    rmj_vec3 normal;
    rmj_vec3 tangent[2];
    rmj_f32 normal_impulse;
    rmj_f32 tangent_impulse[2];
} rmj_phys_warm_point;

typedef struct rmj_phys_pair_prev {
    rmj_phys_pair_id pair_id;
    rmj_entity entity_a;
    rmj_entity entity_b;
    rmj_phys_warm_point warm[RMJ_PHYS_MAX_MANIFOLD_PTS];
    rmj_u32 warm_count;
    rmj_u32 last_event_idx;
    bool is_trigger;
    bool seen;
    bool entered_this_step;
} rmj_phys_pair_prev;

typedef struct rmj_phys_pair_hash_slot {
    rmj_u64 key;      /* canonical (min_idx << 32) | max_idx; UINT64_MAX = empty */
    rmj_u32 pair_idx; /* index into prev_pairs or next_pairs */
    rmj_u32 pad;
} rmj_phys_pair_hash_slot;

typedef struct rmj_phys_active_joint_ref {
    rmj_u32 joint_idx;
    rmj_u32 idx_a;
    rmj_u32 idx_b;
} rmj_phys_active_joint_ref;

typedef struct rmj_phys_island {
    rmj_u32 body_start;
    rmj_u32 body_count;
    rmj_u32 contact_start;
    rmj_u32 contact_count;
    rmj_u32 joint_start;
    rmj_u32 joint_count;
    rmj_f32 max_joint_err;
    bool all_sleep_ok;
} rmj_phys_island;

typedef struct rmj_phys_vehicle {
    bool active;
    rmj_phys_vehicle_h handle;
    rmj_phys_body_h chassis;
    rmj_phys_wheel_desc wheels[RMJ_PHYS_MAX_WHEELS];
    rmj_phys_wheel_state states[RMJ_PHYS_MAX_WHEELS];
    rmj_f32 prev_comp[RMJ_PHYS_MAX_WHEELS];
    bool prev_grounded[RMJ_PHYS_MAX_WHEELS];
    rmj_f32 wheel_spin[RMJ_PHYS_MAX_WHEELS];
    rmj_f32 wheel_omega[RMJ_PHYS_MAX_WHEELS];
    rmj_u32 wheel_count;
    bool enable_ackermann;
    rmj_f32 anti_roll_stiffness;
    rmj_f32 wheelbase;
    rmj_f32 track_width;
    rmj_phys_drivetrain_desc drivetrain;
    rmj_phys_drivetrain_state dt_state;
    rmj_f32 shift_timer;
    rmj_i32 target_gear;
    rmj_phys_vehicle_input input;
} rmj_phys_vehicle;

typedef struct rmj_phys_joint {
    bool active;
    bool broken;
    rmj_phys_joint_h handle;
    rmj_phys_joint_type type;
    rmj_phys_body_h body_a;
    rmj_phys_body_h body_b;
    rmj_vec3 local_anchor_a;
    rmj_vec3 local_anchor_b;
    rmj_vec3 local_axis_a;
    rmj_vec3 local_axis_b;
    rmj_vec3 local_ref_a;
    rmj_vec3 local_ref_b;
    rmj_quat rel_rot_init;
    rmj_f32 distance;
    rmj_f32 stiffness;
    rmj_f32 compliance;
    rmj_f32 max_bias_vel;
    bool disable_warm_start;
    bool enable_limits;
    rmj_f32 min_angle_rad;
    rmj_f32 max_angle_rad;
    rmj_f32 swing_limit_rad;
    rmj_f32 twist_limit_rad;
    bool enable_motor;
    rmj_f32 motor_target_vel;
    rmj_f32 max_motor_torque;
    rmj_f32 break_force;
    rmj_f32 break_torque;
    bool collide_connected;
    /* Cross-step warm-started accumulated impulses & stability state */
    rmj_f32 lambda_dist;
    rmj_vec3 lambda_lin;
    rmj_vec3 lambda_ang;       /* total angular impulse vector (for reaction torque & break_torque) */
    rmj_vec3 lambda_ang_align; /* coupled 2-DOF HINGE alignment impulse (world space) */
    rmj_vec3 lambda_ang_fixed; /* coupled 3-DOF FIXED orientation impulse (world space) */
    rmj_f32 lambda_limit_min;
    rmj_f32 lambda_limit_max;
    rmj_f32 lambda_swing;
    rmj_f32 lambda_twist_min;
    rmj_f32 lambda_twist_max;
    rmj_f32 lambda_motor;
    bool last_limit_min_active;
    bool last_limit_max_active;
    bool last_swing_active;
    bool last_twist_min_active;
    bool last_twist_max_active;
    rmj_vec3 prev_swing_axis;  /* world-space continuity axis for 180-deg CONE_TWIST / HINGE */
    rmj_quat prev_rot_a;       /* body A rotation at previous solve for body-local warm starting */
    rmj_f32 cur_angle_rad;
    rmj_f32 cur_twist_rad;
    rmj_f32 last_force;
    rmj_f32 last_torque;
    rmj_f32 last_pos_error;
} rmj_phys_joint;

struct rmj_physics_world {
    const rmj_allocator* alloc;
    rmj_vec3 gravity;
    rmj_u32 max_bodies;
    rmj_u32 max_vehicles;
    rmj_u32 max_joints;
    rmj_u32 solver_iterations;
    rmj_u32 substeps;
    rmj_f32 sleep_linear_eps;
    rmj_f32 sleep_angular_eps;
    rmj_f32 sleep_time_sec;
    rmj_f32 prev_dt;

    rmj_handle_pool body_handles;
    rmj_phys_body* bodies;

    rmj_dbvt dynamic_bvh;
    rmj_dbvt static_bvh;

    rmj_handle_pool vehicle_handles;
    rmj_phys_vehicle* vehicles;

    rmj_handle_pool joint_handles;
    rmj_phys_joint* joints;
    rmj_phys_active_joint_ref* active_joints_buf;
    rmj_u32 active_joints_cap;

    rmj_phys_contact* contacts;
    rmj_u32 contact_count;
    rmj_u32 contact_cap;

    rmj_phys_pair_prev* prev_pairs;
    rmj_u32 prev_pair_count;
    rmj_phys_pair_prev* next_pairs;
    rmj_u32 pair_cap;

    rmj_phys_pair_hash_slot* pair_hash_prev;
    rmj_u32 pair_hash_cap;
    bool pair_hash_prev_valid;

    rmj_u64* ignore_hash;
    rmj_u32 ignore_hash_cap;
    bool ignore_hash_valid;

    rmj_phys_contact_event* events;
    rmj_u32 event_count;
    rmj_u32 event_cap;

    rmj_phys_destruction_event* destruct_events;
    rmj_u32 destruct_count;
    rmj_u32 destruct_cap;

    /* Persistent zero-alloc island decomposition buffers (rebuilt per substep) */
    rmj_u32* uf_parent;
    rmj_u32* uf_rank;
    rmj_u32* isl_id;
    rmj_u32* isl_body_order;
    rmj_vec3* isl_disp;
    rmj_u32 isl_body_cap;
    rmj_u32* isl_contact_order;
    rmj_u32 isl_contact_cap;
    rmj_u32* isl_joint_order;
    rmj_u32 isl_joint_cap;
    rmj_phys_island* islands;
    rmj_u32 isl_cap;
    rmj_u32 last_island_count;
    rmj_u32 last_max_island_size;
    bool islands_valid;

    rmj_u32 overflow_contacts;
    rmj_u32 overflow_events;
    rmj_u32 overflow_destruct;
    rmj_u32 overflow_pairs;
    rmj_u32 overflow_bvh;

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
