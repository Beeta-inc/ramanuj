#ifndef RAMANUJ_AI_CROWD_H
#define RAMANUJ_AI_CROWD_H

#include "navmesh.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Crowd Simulation, Local Avoidance & 4-Tier Simulation LOD (T2.4-C).
 *
 * Guarantees:
 *  - Pure C11, zero Vulkan/Qt/OS/ECS/physics dependencies.
 *  - Zero hardcoded factions, roles, traffic lanes, or pedestrian presets.
 *  - O(N) spatial-hash neighbor grid (zero O(N^2) pairwise scans).
 *  - Zero per-tick heap allocations (all path buffers and hash buckets preallocated).
 *  - Generation-checked agent handles.
 *  - 4-tier Simulation LOD (FULL / REDUCED / MACRO / DORMANT) with multi-anchor
 *    hysteresis; DORMANT agents consume zero continuous sim while preserving all
 *    persistent state (position, goal, remaining waypoints, group/traffic/user data).
 */

typedef struct rmj_crowd rmj_crowd;
typedef struct rmj_crowd_agent_h { rmj_handle handle; } rmj_crowd_agent_h;
#define RMJ_CROWD_AGENT_INVALID ((rmj_crowd_agent_h){ RMJ_HANDLE_INVALID })

typedef enum rmj_ai_lod {
    RMJ_AI_LOD_FULL    = 0, /* Full VO avoidance, separation, nav clamping, full-rate callbacks */
    RMJ_AI_LOD_REDUCED = 1, /* Soft separation, simplified steering, throttled decision callback */
    RMJ_AI_LOD_MACRO   = 2, /* Abstract direct path/goal movement, zero neighbor/raycast queries */
    RMJ_AI_LOD_DORMANT = 3, /* Zero simulation; all persistent state preserved */
    RMJ_AI_LOD_COUNT   = 4
} rmj_ai_lod;

typedef struct rmj_crowd_lod_config {
    rmj_f32 dist_reduced;              /* Transition FULL -> REDUCED (0 -> 40.0f) */
    rmj_f32 dist_macro;                /* Transition REDUCED -> MACRO (0 -> 120.0f) */
    rmj_f32 dist_dormant;              /* Transition MACRO -> DORMANT (0 -> 300.0f) */
    rmj_f32 hysteresis;                /* Exit margin toward closer tier (0 -> 5.0f) */
    rmj_f32 reduced_decision_interval; /* Seconds between decision callbacks in REDUCED (0 -> 0.25f) */
    rmj_f32 macro_update_interval;     /* Seconds between updates in MACRO (0 -> 1.0f) */
} rmj_crowd_lod_config;

typedef struct rmj_crowd_lod_anchor {
    rmj_vec3 position;
} rmj_crowd_lod_anchor;

#define RMJ_CROWD_MAX_AVOID_NEIGHBORS 64U

typedef void (*rmj_crowd_decision_fn)(void* user_data,
                                      rmj_crowd_agent_h agent,
                                      rmj_ai_lod lod,
                                      rmj_f32 dt);

/* Generic parallel-for callback so callers can plug in ramanuj::jobs without coupling ramanuj::ai. */
typedef void (*rmj_crowd_range_fn)(rmj_u32 start, rmj_u32 end, void* user_data, rmj_u32 worker_index);
typedef rmj_result (*rmj_crowd_parallel_for_fn)(void* ctx,
                                                rmj_u32 count,
                                                rmj_u32 batch_size,
                                                rmj_crowd_range_fn fn,
                                                void* user_data);

typedef struct rmj_crowd_desc {
    rmj_u32              struct_size;
    rmj_u32              version;
    const rmj_allocator* alloc;              /* NULL uses default allocator */
    const rmj_navmesh*   navmesh;            /* Optional; NULL runs free-plane crowd sim */
    rmj_u32              max_agents;         /* 0 defaults to 256 */
    rmj_u32              max_path_waypoints; /* 0 defaults to 32 */
    rmj_u32              max_avoid_neighbors;/* 0 defaults to 16; clamped [4..RMJ_CROWD_MAX_AVOID_NEIGHBORS] */
    rmj_f32              spatial_cell_size;  /* 0 defaults to 4.0f */
    rmj_crowd_lod_config lod;
    rmj_crowd_decision_fn decision_fn;       /* Optional sequential per-agent AI hook respecting LOD rate */
    void*                decision_user_data;
} rmj_crowd_desc;

typedef struct rmj_crowd_agent_desc {
    rmj_vec3             position;
    rmj_f32              radius;                 /* <= 0 defaults to 0.4f */
    rmj_f32              max_speed;              /* <= 0 defaults to 3.5f */
    rmj_f32              max_accel;              /* <= 0 defaults to 12.0f */
    rmj_f32              neighbor_dist;          /* <= 0 defaults to 6.0f */
    rmj_f32              separation_weight;      /* <= 0 defaults to 1.5f */
    rmj_f32              avoidance_time_horizon; /* <= 0 defaults to 1.8f */
    rmj_nav_query_filter nav_filter;
    rmj_u32              group_id;               /* Caller-defined group/flock ID */
    rmj_u32              user_tag;               /* Caller-defined persistent tag */
    void*                user_data;              /* Caller-owned opaque pointer (preserved in DORMANT) */
} rmj_crowd_agent_desc;

typedef struct rmj_crowd_agent_state {
    rmj_vec3   position;
    rmj_vec3   velocity;
    rmj_vec3   goal_pos;
    bool       has_goal;
    bool       at_goal;
    bool       offmesh_active;
    rmj_u32    offmesh_tag;
    rmj_u32    group_id;
    rmj_u32    user_tag;
    rmj_ai_lod lod;
    rmj_u32    remaining_waypoints;
    rmj_f32    traffic_yield_factor;
    void*      user_data;
} rmj_crowd_agent_state;

typedef struct rmj_crowd_stats {
    rmj_u32   live_agents;
    rmj_u32   count_by_lod[RMJ_AI_LOD_COUNT];
    rmj_u64   neighbor_checks;
    rmj_u32   decision_callbacks_invoked;
    rmj_u32   offmesh_active_count;
    rmj_usize memory_bytes;
} rmj_crowd_stats;

RMJ_API rmj_result rmj_crowd_create(const rmj_crowd_desc* desc, rmj_crowd** out_crowd);
RMJ_API void       rmj_crowd_destroy(rmj_crowd* crowd);

/* Not allowed inside decision_fn callback (returns RMJ_ERR_INVALID_STATE). */
RMJ_API rmj_result rmj_crowd_agent_add(rmj_crowd* crowd,
                                       const rmj_crowd_agent_desc* desc,
                                       rmj_crowd_agent_h* out_agent);
RMJ_API rmj_result rmj_crowd_agent_remove(rmj_crowd* crowd, rmj_crowd_agent_h agent);

/* Sets destination; plans A*+funnel path if a navmesh is attached, else moves directly.
 * Safe to invoke from decision_fn on the current agent. */
RMJ_API rmj_result rmj_crowd_agent_set_goal(rmj_crowd* crowd,
                                            rmj_crowd_agent_h agent,
                                            rmj_vec3 goal_pos);
RMJ_API rmj_result rmj_crowd_agent_clear_goal(rmj_crowd* crowd, rmj_crowd_agent_h agent);

/* Traffic / formation speed yield multiplier in [0..1] (0 = full stop/yield, 1 = normal speed). */
RMJ_API rmj_result rmj_crowd_agent_set_traffic_yield(rmj_crowd* crowd,
                                                     rmj_crowd_agent_h agent,
                                                     rmj_f32 yield_factor);

/* Overrides LOD manually; pass lock=false to resume automatic anchor-based hysteresis. */
RMJ_API rmj_result rmj_crowd_agent_set_lod_override(rmj_crowd* crowd,
                                                    rmj_crowd_agent_h agent,
                                                    rmj_ai_lod lod,
                                                    bool lock);

RMJ_API rmj_result rmj_crowd_agent_get_state(const rmj_crowd* crowd,
                                             rmj_crowd_agent_h agent,
                                             rmj_crowd_agent_state* out_state);

/*
 * Advances crowd simulation deterministically by dt seconds (Jacobi order-independent steering
 * and overlap relaxation with raycast wall-safety).
 * If anchor_count == 0, all non-locked agents remain at RMJ_AI_LOD_FULL.
 * Inside decision_fn, agent_add/remove/clear_goal/set_lod_override and nested updates return RMJ_ERR_INVALID_STATE.
 */
RMJ_API rmj_result rmj_crowd_update(rmj_crowd* crowd,
                                    const rmj_crowd_lod_anchor* anchors,
                                    rmj_u32 anchor_count,
                                    rmj_f32 dt);

/*
 * Multi-threaded deterministic variant using caller-supplied par_fn (e.g. rmj_job_dispatch_range).
 * Parallelizes steering, integration, and Jacobi overlap resolution across disjoint agent ranges
 * while keeping decision_fn sequential on the calling thread for safety. Bit-identical to
 * rmj_crowd_update() for any worker count. Passing par_fn == NULL runs single-threaded.
 */
RMJ_API rmj_result rmj_crowd_update_parallel(rmj_crowd* crowd,
                                             const rmj_crowd_lod_anchor* anchors,
                                             rmj_u32 anchor_count,
                                             rmj_f32 dt,
                                             rmj_crowd_parallel_for_fn par_fn,
                                             void* par_ctx,
                                             rmj_u32 batch_size);

RMJ_API void rmj_crowd_get_stats(const rmj_crowd* crowd, rmj_crowd_stats* out_stats);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_AI_CROWD_H */
