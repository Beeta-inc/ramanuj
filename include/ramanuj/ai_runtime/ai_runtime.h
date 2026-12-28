#ifndef RAMANUJ_AI_RUNTIME_H
#define RAMANUJ_AI_RUNTIME_H

#include "../ai/ai_core.h"
#include "../ai/crowd.h"
#include "../ai/navmesh.h"
#include "../animation/animation_graph.h"
#include "../jobs/jobs.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Autonomous NPC Runtime Orchestrator (rmj_ai_runtime / ramanuj::ai_runtime).
 *
 * Bridges pure ramanuj::ai + pure ramanuj::animation + ramanuj::jobs without
 * adding any cross-dependencies back into ramanuj::ai or ramanuj::animation:
 *
 *   Stimuli + LOS -> Perception -> Threat Memory -> Blackboard -> Behavior Tree
 *   -> Utility AI -> NavMesh A* -> Parallel Jacobi Crowd -> Animation Graph (LOD-matched)
 *
 * Guarantees:
 *  - Zero Vulkan/Qt/OS/ECS/physics headers (physics LOS or terrain queries are caller callbacks).
 *  - Zero hardcoded factions, roles, bone names, clip names, state names, or actions.
 *  - Zero per-tick heap allocations across steady-state NPC simulation.
 *  - Generation-checked rmj_npc_h handles.
 *  - Optional parallel execution over rmj_job_system (single-threaded fallback when NULL).
 *  - 4-tier Simulation LOD (FULL / REDUCED / MACRO / DORMANT) preserves full persistent
 *    state (memory, blackboard, BT state, animation state, path/goal, user data) in DORMANT.
 */

typedef struct rmj_npc_world rmj_npc_world;
typedef struct rmj_npc_h { rmj_handle handle; } rmj_npc_h;
#define RMJ_NPC_INVALID ((rmj_npc_h){ RMJ_HANDLE_INVALID })

/*
 * Optional caller-supplied SM parameter names for automatic crowd -> animation driving.
 * Any NULL pointer is safely skipped; zero hardcoded names.
 */
typedef struct rmj_npc_anim_params {
    const char* speed;      /* FLOAT: horizontal crowd speed (m/s) */
    const char* dir_x;      /* FLOAT: local/world normalized velocity X */
    const char* dir_z;      /* FLOAT: local/world normalized velocity Z */
    const char* has_threat; /* BOOL: true when threat memory active */
    const char* is_moving;  /* BOOL: true when horizontal speed > moving_threshold */
    rmj_f32     moving_threshold; /* <= 0 defaults to 0.1f */
    bool        compute_skin;     /* Compute skinning matrices in FULL animation LOD */
} rmj_npc_anim_params;

/* Standard Blackboard keys populated automatically before BT/Utility evaluation (unless skipped). */
typedef struct rmj_npc_bb_keys {
    const char* pos;               /* VEC3  (NULL -> "npc_pos") */
    const char* speed;             /* FLOAT (NULL -> "npc_speed") */
    const char* at_goal;           /* BOOL  (NULL -> "npc_at_goal") */
    const char* has_threat;        /* BOOL  (NULL -> "has_threat") */
    const char* threat_id;         /* U64   (NULL -> "threat_id") */
    const char* threat_pos;        /* VEC3  (NULL -> "threat_pos") */
    const char* threat_confidence; /* FLOAT (NULL -> "threat_confidence") */
    const char* threat_score;      /* FLOAT (NULL -> "threat_score") */
    const char* threat_age;        /* FLOAT (NULL -> "threat_age") */
    const char* utility_action;    /* U64   (NULL -> "utility_action_tag") */
    const char* utility_score;     /* FLOAT (NULL -> "utility_score") */
    const char* goal_override;     /* VEC3: if BT/utility sets this & goal_dirty=true, routes via NavMesh */
    const char* goal_dirty;        /* BOOL: cleared automatically after routing */
} rmj_npc_bb_keys;

/*
 * Optional utility decision hook invoked after BT tick on FULL / due REDUCED NPCs.
 * Caller populates out_actions[0..max_actions-1]; rmj_ai_runtime runs rmj_ai_utility_eval()
 * and optionally invokes on_chosen(user_data, npc, bb, chosen_tag, chosen_score).
 */
typedef rmj_u32 (*rmj_npc_build_utility_fn)(void* user_data,
                                            rmj_npc_h npc,
                                            rmj_ai_blackboard* bb,
                                            const rmj_ai_perception* perc,
                                            rmj_ai_utility_action* out_actions,
                                            rmj_u32 max_actions,
                                            rmj_ai_consideration* scratch_cons,
                                            rmj_u32 max_cons);

typedef void (*rmj_npc_utility_chosen_fn)(void* user_data,
                                          rmj_npc_h npc,
                                          rmj_ai_blackboard* bb,
                                          rmj_u32 action_tag,
                                          rmj_f32 score,
                                          bool* out_set_goal,
                                          rmj_vec3* out_goal_pos,
                                          bool* out_set_yield,
                                          rmj_f32* out_yield_factor);

typedef struct rmj_npc_world_desc {
    rmj_u32                 struct_size;
    rmj_u32                 version;
    const rmj_allocator*    alloc;             /* NULL uses default allocator */
    const rmj_navmesh*      navmesh;           /* Optional shared immutable NavMesh */
    rmj_job_system*         job_system;        /* Optional worker pool (NULL = single-threaded) */
    rmj_u32                 max_agents;        /* 0 defaults to 256 */
    rmj_u32                 max_path_waypoints;/* 0 defaults to 32 */
    rmj_u32                 max_avoid_neighbors;/* 0 defaults to 16 */
    rmj_f32                 spatial_cell_size; /* 0 defaults to 4.0f */
    rmj_crowd_lod_config    lod;
    rmj_u32                 batch_size;        /* 0 = auto-tuned from live agent & worker counts */
    bool                    parallel_callbacks;/* False runs LOS/BT/Utility/AnimEvent callbacks sequentially */
    rmj_npc_bb_keys         bb_keys;
    rmj_ai_los_fn           los_fn;            /* Optional LOS callback (e.g. physics or navmesh raycast) */
    void*                   los_user_data;
    rmj_anim_event_emit_fn  anim_event_cb;     /* Optional event consumer (VFX/audio decoupled) */
    void*                   anim_event_user_data;
} rmj_npc_world_desc;

typedef struct rmj_npc_agent_desc {
    rmj_crowd_agent_desc       crowd;
    rmj_u32                    blackboard_max_keys;  /* 0 defaults to 32 */
    rmj_ai_perception_config   perception;
    rmj_u32                    max_memories;         /* 0 defaults to 8 */
    const rmj_ai_bt_tree*      bt_tree;              /* Optional shared ref-counted BT */
    rmj_ai_bt_callbacks        bt_callbacks;
    rmj_npc_build_utility_fn   utility_build_fn;     /* Optional utility action builder */
    rmj_npc_utility_chosen_fn  utility_chosen_fn;    /* Optional winning-action handler */
    void*                      utility_user_data;
    rmj_anim_graph*            anim_graph;           /* Optional caller-owned per-NPC anim graph (non-owning) */
    rmj_npc_anim_params        anim_params;
    rmj_f32                    eye_height_offset;    /* Offset above crowd position.y (0 -> 1.6f) */
    rmj_vec3                   initial_forward;      /* Zero defaults to (0, 0, -1) */
} rmj_npc_agent_desc;

typedef struct rmj_npc_agent_snapshot {
    rmj_vec3          position;
    rmj_vec3          velocity;
    rmj_vec3          forward;
    rmj_vec3          goal_pos;
    bool              has_goal;
    bool              at_goal;
    bool              offmesh_active;
    rmj_ai_lod        lod;
    bool              has_threat;
    rmj_ai_memory_entry best_threat;
    rmj_ai_bt_status  last_bt_status;
    rmj_u32           last_utility_tag;
    rmj_f32           last_utility_score;
    rmj_u32           last_anim_state;
    rmj_anim_lod      last_anim_lod;
    rmj_u32           group_id;
    rmj_u32           user_tag;
    void*             user_data;
} rmj_npc_agent_snapshot;

typedef struct rmj_npc_world_stats {
    rmj_u32         live_agents;
    rmj_u32         count_by_lod[RMJ_AI_LOD_COUNT];
    rmj_u32         brain_updates;
    rmj_u32         bt_ticks;
    rmj_u32         utility_evals;
    rmj_u32         anim_evals;
    rmj_u32         goal_replans;
    rmj_crowd_stats crowd;
    rmj_usize       total_memory_bytes;
} rmj_npc_world_stats;

RMJ_API rmj_result rmj_npc_world_create(const rmj_npc_world_desc* desc, rmj_npc_world** out_world);
RMJ_API void       rmj_npc_world_destroy(rmj_npc_world* world);

RMJ_API rmj_result rmj_npc_spawn(rmj_npc_world* world, const rmj_npc_agent_desc* desc, rmj_npc_h* out_npc);
RMJ_API rmj_result rmj_npc_despawn(rmj_npc_world* world, rmj_npc_h npc);

RMJ_API rmj_result rmj_npc_set_goal(rmj_npc_world* world, rmj_npc_h npc, rmj_vec3 goal_pos);
RMJ_API rmj_result rmj_npc_clear_goal(rmj_npc_world* world, rmj_npc_h npc);
RMJ_API rmj_result rmj_npc_set_lod_override(rmj_npc_world* world, rmj_npc_h npc, rmj_ai_lod lod, bool lock);
RMJ_API rmj_result rmj_npc_set_traffic_yield(rmj_npc_world* world, rmj_npc_h npc, rmj_f32 yield_factor);

RMJ_API rmj_ai_blackboard* rmj_npc_get_blackboard(rmj_npc_world* world, rmj_npc_h npc);
RMJ_API rmj_ai_perception* rmj_npc_get_perception(rmj_npc_world* world, rmj_npc_h npc);
RMJ_API rmj_result         rmj_npc_get_snapshot(const rmj_npc_world* world, rmj_npc_h npc,
                                                rmj_npc_agent_snapshot* out_snap);

/*
 * Advances the complete autonomous NPC simulation by dt seconds:
 *  1) Parallel crowd steering/integration/Jacobi overlap via rmj_crowd_update_parallel
 *  2) LOD-gated Perception -> Memory -> Blackboard -> BT -> Utility -> Goal routing
 *  3) LOD-matched Animation Graph evaluation (skipped in DORMANT)
 */
RMJ_API rmj_result rmj_npc_world_step(rmj_npc_world* world,
                                      const rmj_ai_stimulus* stimuli,
                                      rmj_u32 stimulus_count,
                                      const rmj_crowd_lod_anchor* anchors,
                                      rmj_u32 anchor_count,
                                      rmj_f32 dt);

RMJ_API void rmj_npc_world_get_stats(const rmj_npc_world* world, rmj_npc_world_stats* out_stats);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_AI_RUNTIME_H */
