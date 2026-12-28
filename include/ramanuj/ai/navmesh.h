#ifndef RAMANUJ_AI_NAVMESH_H
#define RAMANUJ_AI_NAVMESH_H

#include "../core/alloc.h"
#include "../core/handle.h"
#include "../core/math.h"
#include "../core/result.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Navigation Mesh, Off-Mesh Links, Dynamic Obstacles & Pathfinding (T2.4-A).
 *
 * Guarantees:
 *  - Pure C11, zero Vulkan/Qt/OS/ECS/physics dependencies.
 *  - Zero hardcoded maps, area names, faction rules, or link types.
 *  - Supports convex polygons (3..16 verts), automatic shared-edge adjacency,
 *    area capability bitmasks & traversal costs, off-mesh links (one-way or
 *    bidirectional), and live toggleable dynamic obstacle boxes/cylinders.
 *  - Expected O(P*V) edge-midpoint spatial-hash adjacency, XZ polygon grid lookup,
 *    per-polygon off-mesh link CSR lists, and indexed binary min-heap A*
 *    (strictly bounded to poly_count, decrease-key updates, deterministic ties)
 *    with funnel string-pulling.
 *  - Generation-checked obstacle handles; zero bare heap allocations.
 */

#define RMJ_NAVMESH_MAX_POLY_VERTS 16U
#define RMJ_NAV_NO_POLY            UINT32_MAX
#define RMJ_NAV_AREA_ALL           0xFFFFFFFFU
#define RMJ_NAV_MAX_WORLD_COORD    1000000.0f

typedef struct rmj_navmesh rmj_navmesh;
typedef struct rmj_nav_obstacle_h { rmj_handle handle; } rmj_nav_obstacle_h;
#define RMJ_NAV_OBSTACLE_INVALID ((rmj_nav_obstacle_h){ RMJ_HANDLE_INVALID })

typedef struct rmj_nav_poly_desc {
    const rmj_u32* indices;     /* CCW vertex indices in XZ plane when viewed from +Y */
    rmj_u32        index_count; /* [3 .. RMJ_NAVMESH_MAX_POLY_VERTS] */
    rmj_u32        area_flags;  /* Caller-defined capability bitmask (0 -> 1U) */
    rmj_f32        area_cost;   /* Multiplier >= 1e-3f (0 -> 1.0f) */
} rmj_nav_poly_desc;

typedef struct rmj_nav_link_desc {
    rmj_vec3 start_pos;
    rmj_vec3 end_pos;
    rmj_f32  radius;        /* <= 0 defaults to 0.5f */
    rmj_f32  cost;          /* <= 0 auto-computes Euclidean distance */
    rmj_u32  area_flags;    /* 0 -> 1U */
    rmj_u32  user_tag;      /* Caller-defined link identifier */
    bool     bidirectional;
} rmj_nav_link_desc;

typedef struct rmj_navmesh_desc {
    rmj_u32                  struct_size;
    rmj_u32                  version;
    const rmj_allocator*     alloc;           /* NULL uses default allocator */
    const rmj_vec3*          vertices;
    rmj_u32                  vertex_count;
    const rmj_nav_poly_desc* polys;
    rmj_u32                  poly_count;
    const rmj_nav_link_desc* links;           /* Optional off-mesh links */
    rmj_u32                  link_count;
    rmj_u32                  max_obstacles;   /* 0 defaults to 256 */
    rmj_f32                  weld_eps;        /* Shared-edge vertex match tolerance (<=0 -> 1e-3f) */
} rmj_navmesh_desc;

typedef enum rmj_nav_obstacle_type {
    RMJ_NAV_OBSTACLE_CYLINDER = 0,
    RMJ_NAV_OBSTACLE_BOX      = 1
} rmj_nav_obstacle_type;

typedef struct rmj_nav_obstacle_desc {
    rmj_nav_obstacle_type type;
    rmj_vec3              center;
    rmj_vec3              half_extents; /* BOX half-extents */
    rmj_f32               radius;       /* CYLINDER radius */
    rmj_f32               height;       /* CYLINDER total height (<= 0 -> 2.0f) */
    bool                  blocks_fully; /* True: impassable; false: adds extra_cost_mul */
    rmj_f32               extra_cost_mul;
} rmj_nav_obstacle_desc;

typedef struct rmj_nav_waypoint {
    rmj_vec3 pos;
    rmj_u32  poly_index;
    bool     is_offmesh_start;
    bool     is_offmesh_end;
    rmj_u32  link_user_tag;
} rmj_nav_waypoint;

typedef struct rmj_nav_query_filter {
    rmj_u32 include_flags; /* 0 -> RMJ_NAV_AREA_ALL */
    rmj_u32 exclude_flags;
} rmj_nav_query_filter;

typedef struct rmj_nav_ray_hit {
    bool     hit;
    rmj_vec3 point;
    rmj_vec3 normal;
    rmj_f32  t;         /* Fraction along [start -> end] in [0..1] */
    rmj_u32  last_poly;
} rmj_nav_ray_hit;

RMJ_API rmj_result rmj_navmesh_create(const rmj_navmesh_desc* desc, rmj_navmesh** out_nav);
RMJ_API void       rmj_navmesh_destroy(rmj_navmesh* nav);

RMJ_API rmj_u32 rmj_navmesh_poly_count(const rmj_navmesh* nav);
RMJ_API rmj_u32 rmj_navmesh_link_count(const rmj_navmesh* nav);

/* Dynamic obstacle management (generation-checked handles; zero navmesh rebuild).
 * Blocking/cost obstacles apply conservatively over overlapping polygons (exact XZ circle test for cylinders). */
RMJ_API rmj_result rmj_nav_obstacle_add(rmj_navmesh* nav,
                                        const rmj_nav_obstacle_desc* desc,
                                        rmj_nav_obstacle_h* out_obs);
RMJ_API rmj_result rmj_nav_obstacle_remove(rmj_navmesh* nav, rmj_nav_obstacle_h obs);
RMJ_API rmj_result rmj_nav_obstacle_set_enabled(rmj_navmesh* nav,
                                                rmj_nav_obstacle_h obs,
                                                bool enabled);

/* Nearest walkable polygon & clamped point query */
RMJ_API rmj_result rmj_navmesh_find_nearest_poly(const rmj_navmesh* nav,
                                                 rmj_vec3 query_pos,
                                                 rmj_vec3 search_half_extents,
                                                 const rmj_nav_query_filter* filter,
                                                 rmj_u32* out_poly,
                                                 rmj_vec3* out_closest_pos);

/*
 * Exact A* pathfinding (admissible/consistent heuristic scaled by min area/link cost)
 * over convex polygon adjacency + off-mesh links with funnel string-pulling into world-space
 * waypoints. Start/end positions snap to nearest walkable polygon within +/-5m half-extents.
 * Returns RMJ_ERR_NOT_FOUND if unreachable. If max_waypoints > 0 and more waypoints are
 * needed, writes the prefix up to max_waypoints, sets *out_count = max_waypoints, and
 * returns RMJ_ERR_CAPACITY. Passing max_waypoints == 0 queries reachability & cost only.
 */
RMJ_API rmj_result rmj_navmesh_find_path(const rmj_navmesh* nav,
                                         rmj_vec3 start_pos,
                                         rmj_vec3 end_pos,
                                         const rmj_nav_query_filter* filter,
                                         rmj_nav_waypoint* out_waypoints,
                                         rmj_u32 max_waypoints,
                                         rmj_u32* out_count,
                                         rmj_f32* out_total_cost);

/* Walkable-surface raycast in XZ across shared polygon portals (stops at walls/obstacles). */
RMJ_API rmj_result rmj_navmesh_raycast(const rmj_navmesh* nav,
                                       rmj_vec3 start_pos,
                                       rmj_vec3 end_pos,
                                       const rmj_nav_query_filter* filter,
                                       rmj_nav_ray_hit* out_hit);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_AI_NAVMESH_H */
