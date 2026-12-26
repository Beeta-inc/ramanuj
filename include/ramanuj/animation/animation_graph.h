#ifndef RAMANUJ_ANIMATION_GRAPH_H
#define RAMANUJ_ANIMATION_GRAPH_H

#include "animation_events.h"
#include "animation_ik.h"
#include "animation_layers.h"
#include "animation_root_motion.h"
#include "animation_state.h"
#include "blend_space.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Composable Runtime Animation Graph (T2.3-J).
 *
 * Ties together shared immutable assets (skeleton, clips, state machine, blend spaces,
 * event tracks) with per-character zero-alloc runtime evaluation:
 *  - State machine + blend-space state overrides (1D/2D driven by named SM float params)
 *  - Root-motion extraction & in-place pose stripping (never mutates ECS/physics)
 *  - Animation event/notify collection (optional callback + caller buffer)
 *  - Ordered OVERRIDE / ADDITIVE masked bone layers
 *  - Multi-effector IK stack
 *  - Explicit evaluation LOD (FULL / REDUCED / MINIMAL) for T2.4 crowd scaling
 *
 * Pure C11, zero Vulkan/Qt/OS/ECS/physics dependencies; zero hardcoded names/bones/axes.
 */

#define RMJ_ANIM_GRAPH_MAX_LAYERS 8U
#define RMJ_ANIM_GRAPH_MAX_IK     8U

typedef struct rmj_anim_graph rmj_anim_graph;

typedef enum rmj_anim_lod {
    RMJ_ANIM_LOD_FULL    = 0, /* SM + blend space + root motion + events + layers + IK + globals/skin */
    RMJ_ANIM_LOD_REDUCED = 1, /* SM + blend space + root motion + events + globals (no layers/IK/skin) */
    RMJ_ANIM_LOD_MINIMAL = 2  /* Primary clip sample + globals only (far-crowd LOD) */
} rmj_anim_lod;

typedef struct rmj_anim_graph_state_binding {
    rmj_u32                     state_index;  /* Valid SM state index */
    rmj_anim_clip_h             clip;         /* Primary clip for RM/minimal-LOD fallback (may be invalid) */
    rmj_blend_space_h           blend_space;  /* Optional 1D/2D blend space driving this state */
    const char*                 param_x_name; /* SM FLOAT param driving blend_space X axis */
    const char*                 param_y_name; /* SM FLOAT param driving blend_space Y axis (2D) */
    const rmj_anim_event_track* event_track;  /* Optional event track (caller owns lifetime) */
    rmj_f32                     speed;        /* Playback rate for events/RM/BS phase (0 -> 1.0 if use_default_speed) */
    bool                        looping;
    bool                        use_explicit_speed; /* If true, use `speed` verbatim (allows 0 or negative) */
} rmj_anim_graph_state_binding;

typedef struct rmj_anim_graph_layer_cfg {
    rmj_anim_clip_h     clip;
    rmj_anim_layer_mode mode;
    const rmj_bone_mask* mask;      /* Optional mask copied on create (NULL = full skeleton) */
    rmj_anim_clip_h     ref_clip;   /* Optional additive reference clip (sampled at t=0) */
    rmj_f32             weight;     /* [0..1] */
    rmj_f32             speed;      /* Playback speed */
    bool                looping;
} rmj_anim_graph_layer_cfg;

typedef struct rmj_anim_graph_desc {
    rmj_u32                             struct_size;
    rmj_u32                             version;
    const rmj_allocator*                alloc;          /* NULL uses default allocator */
    rmj_u64                             instance_id;    /* Echoed in emitted animation events */
    const rmj_skeleton_registry*        skel_reg;
    rmj_skeleton_h                      skeleton;
    const rmj_anim_clip_registry*       clip_reg;
    const rmj_anim_sm_registry*         sm_reg;
    rmj_anim_sm_h                       sm_def;
    const rmj_blend_space_registry*     bs_reg;         /* Required only if a state uses blend_space */
    const rmj_anim_graph_state_binding* state_bindings;
    rmj_u32                             state_binding_count;
    const rmj_anim_graph_layer_cfg*     layers;
    rmj_u32                             layer_count;    /* [0..RMJ_ANIM_GRAPH_MAX_LAYERS] */
    rmj_root_motion_desc                root_motion;    /* mode == DISABLED to turn off */
    rmj_anim_sm_event_fn                sm_event_cb;    /* Optional SM transition callback */
    void*                               sm_event_user_data;
} rmj_anim_graph_desc;

typedef struct rmj_anim_graph_eval_out {
    rmj_root_motion_delta root_motion;
    rmj_u32               events_fired;
    rmj_u32               events_dropped;
    rmj_u32               active_state;
    rmj_anim_lod          executed_lod;
} rmj_anim_graph_eval_out;

RMJ_API rmj_result rmj_anim_graph_create(const rmj_anim_graph_desc* desc,
                                         rmj_anim_graph** out_graph);
RMJ_API void       rmj_anim_graph_destroy(rmj_anim_graph* graph);

/* Parameter forwarding into embedded state machine (zero allocs). */
RMJ_API rmj_result rmj_anim_graph_set_float(rmj_anim_graph* graph, const char* name, rmj_f32 val);
RMJ_API rmj_result rmj_anim_graph_set_int(rmj_anim_graph* graph, const char* name, rmj_i32 val);
RMJ_API rmj_result rmj_anim_graph_set_bool(rmj_anim_graph* graph, const char* name, bool val);
RMJ_API rmj_result rmj_anim_graph_fire_trigger(rmj_anim_graph* graph, const char* name);

/* Dynamic layer weights & IK effector list (zero allocs). */
RMJ_API rmj_result rmj_anim_graph_set_layer_weight(rmj_anim_graph* graph,
                                                   rmj_u32 layer_index,
                                                   rmj_f32 weight);
RMJ_API rmj_result rmj_anim_graph_set_ik_effectors(rmj_anim_graph* graph,
                                                   const rmj_ik_effector_desc* effectors,
                                                   rmj_u32 effector_count);

/*
 * Advance SM/layer/blend-space/event/root-motion timers and evaluate the final pose.
 * Zero heap allocations; thread-safe across independent rmj_anim_graph instances.
 */
RMJ_API rmj_result rmj_anim_graph_update_and_eval(rmj_anim_graph* graph,
                                                  rmj_f32 dt_sec,
                                                  rmj_anim_lod lod,
                                                  bool compute_skin,
                                                  rmj_anim_event_fired* out_events,
                                                  rmj_u32 max_events,
                                                  rmj_anim_event_emit_fn event_cb,
                                                  void* event_user_data,
                                                  rmj_anim_graph_eval_out* out_info);

RMJ_API rmj_anim_pose*       rmj_anim_graph_get_pose(rmj_anim_graph* graph);
RMJ_API const rmj_anim_pose* rmj_anim_graph_get_pose_const(const rmj_anim_graph* graph);
RMJ_API rmj_u32              rmj_anim_graph_get_state(const rmj_anim_graph* graph);
RMJ_API rmj_usize            rmj_anim_graph_memory_bytes(const rmj_anim_graph* graph);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_ANIMATION_GRAPH_H */
