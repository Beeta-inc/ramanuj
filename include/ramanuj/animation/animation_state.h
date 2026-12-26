#ifndef RAMANUJ_ANIMATION_STATE_H
#define RAMANUJ_ANIMATION_STATE_H

#include "animation_clip.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Animation State Machines (T2.3-D).
 *
 * Guarantees:
 *  - Pure C11, zero Vulkan/Qt/OS headers; works identically in headless servers and clients.
 *  - Strict asset/instance separation: immutable rmj_anim_sm_h definitions live in
 *    rmj_anim_sm_registry (generation-checked handles) and are safely shared across
 *    hundreds of concurrent rmj_anim_sm_instance characters on rmj_job_system.
 *  - Zero heap allocations during parameter updates, state updates, event polling,
 *    and pose evaluation.
 *  - Deterministic transition selection ordered by (priority DESC, declaration index ASC).
 *  - Pop-free mid-crossfade interruption snapshots the blended pose at interruption time.
 *  - Explicit state entry/exit & transition event queue with overflow counter (plus optional callback).
 */

#define RMJ_ANIM_SM_MAX_STATES      1024U
#define RMJ_ANIM_SM_MAX_PARAMS      512U
#define RMJ_ANIM_SM_MAX_TRANSITIONS 4096U
#define RMJ_ANIM_SM_ANY_STATE       UINT32_MAX
#define RMJ_ANIM_SM_EVENT_CAP       32U
#define RMJ_ANIM_SM_NAME_CAP        64U

typedef struct rmj_anim_sm_registry rmj_anim_sm_registry;
typedef struct rmj_anim_sm_instance rmj_anim_sm_instance;

typedef struct rmj_anim_sm_h {
    rmj_handle handle;
} rmj_anim_sm_h;

#define RMJ_ANIM_SM_H_INVALID ((rmj_anim_sm_h){ RMJ_HANDLE_INVALID })

typedef enum rmj_anim_param_type {
    RMJ_ANIM_PARAM_FLOAT   = 0,
    RMJ_ANIM_PARAM_INT     = 1,
    RMJ_ANIM_PARAM_BOOL    = 2,
    RMJ_ANIM_PARAM_TRIGGER = 3
} rmj_anim_param_type;

typedef enum rmj_anim_cond_op {
    RMJ_ANIM_COND_EQ      = 0,
    RMJ_ANIM_COND_NEQ     = 1,
    RMJ_ANIM_COND_GT      = 2,
    RMJ_ANIM_COND_GTE     = 3,
    RMJ_ANIM_COND_LT      = 4,
    RMJ_ANIM_COND_LTE     = 5,
    RMJ_ANIM_COND_TRUE    = 6,
    RMJ_ANIM_COND_FALSE   = 7,
    RMJ_ANIM_COND_TRIGGER = 8
} rmj_anim_cond_op;

typedef enum rmj_anim_sm_event_type {
    RMJ_ANIM_SM_EVENT_STATE_ENTER      = 0,
    RMJ_ANIM_SM_EVENT_STATE_EXIT       = 1,
    RMJ_ANIM_SM_EVENT_TRANSITION_START = 2,
    RMJ_ANIM_SM_EVENT_TRANSITION_END   = 3
} rmj_anim_sm_event_type;

typedef struct rmj_anim_sm_event {
    rmj_anim_sm_event_type type;
    rmj_u32                state_index;
    rmj_u32                other_state_index; /* Prev state for ENTER/START, next for EXIT/START */
    rmj_u32                state_tag;
    rmj_u32                transition_index;  /* UINT32_MAX if not associated with a transition */
} rmj_anim_sm_event;

typedef void (*rmj_anim_sm_event_fn)(const rmj_anim_sm_event* ev, void* user_data);

typedef struct rmj_anim_param_desc {
    const char*         name; /* Non-empty unique name (< RMJ_ANIM_SM_NAME_CAP) */
    rmj_anim_param_type type;
    rmj_f32             default_float;
    rmj_i32             default_int;
    bool                default_bool;
} rmj_anim_param_desc;

typedef struct rmj_anim_sm_state_desc {
    const char*     name;      /* Non-empty unique name (< RMJ_ANIM_SM_NAME_CAP) */
    rmj_anim_clip_h clip;      /* May be RMJ_ANIM_CLIP_H_INVALID for bind/external pose states */
    rmj_f32         speed;     /* Finite; negative = reverse, 0 = hold, 1 = normal */
    bool            looping;
    rmj_u32         state_tag; /* Optional caller-defined tag echoed in state events */
} rmj_anim_sm_state_desc;

typedef struct rmj_anim_sm_cond_desc {
    rmj_u32          param_index;
    rmj_anim_cond_op op;
    rmj_f32          float_value;
    rmj_i32          int_value;
} rmj_anim_sm_cond_desc;

typedef struct rmj_anim_sm_transition_desc {
    rmj_u32                      from_state;           /* < state_count or RMJ_ANIM_SM_ANY_STATE */
    rmj_u32                      to_state;             /* < state_count */
    rmj_f32                      duration;             /* Crossfade duration sec (>= 0; 0 = instant) */
    rmj_i32                      priority;             /* Higher evaluated first; tie = declaration order */
    bool                         has_exit_time;
    rmj_f32                      exit_time_norm;       /* [0..1] when has_exit_time == true */
    bool                         interrupt_active;     /* May interrupt an in-flight crossfade */
    bool                         can_transition_to_self;
    const rmj_anim_sm_cond_desc* conditions;           /* All conditions are AND-ed */
    rmj_u32                      condition_count;
} rmj_anim_sm_transition_desc;

typedef struct rmj_anim_sm_def_desc {
    rmj_u32                            struct_size;
    rmj_u32                            version;
    const char*                        name; /* Optional machine name */
    const rmj_anim_clip_registry*      clip_reg;
    const rmj_anim_param_desc*         params;
    rmj_u32                            param_count;
    const rmj_anim_sm_state_desc*      states;
    rmj_u32                            state_count;
    rmj_u32                            entry_state_index;
    const rmj_anim_sm_transition_desc* transitions;
    rmj_u32                            transition_count;
} rmj_anim_sm_def_desc;

typedef struct rmj_anim_sm_registry_desc {
    rmj_u32              struct_size;
    rmj_u32              version;
    const rmj_allocator* alloc;   /* NULL uses default allocator */
    rmj_u32              max_sms; /* 0 defaults to 128 */
} rmj_anim_sm_registry_desc;

typedef struct rmj_anim_sm_instance_desc {
    rmj_u32                       struct_size;
    rmj_u32                       version;
    const rmj_allocator*          alloc; /* NULL uses default allocator */
    const rmj_skeleton_registry*  skel_reg;
    rmj_skeleton_h                skeleton;
    const rmj_anim_clip_registry* clip_reg;
    const rmj_anim_sm_registry*   sm_reg;
    rmj_anim_sm_h                 sm_def;
    rmj_anim_sm_event_fn          event_cb;      /* Optional immediate event callback */
    void*                         event_user_data;
} rmj_anim_sm_instance_desc;

RMJ_API rmj_result rmj_anim_sm_registry_create(const rmj_anim_sm_registry_desc* desc,
                                               rmj_anim_sm_registry** out_reg);
RMJ_API void       rmj_anim_sm_registry_destroy(rmj_anim_sm_registry* reg);

RMJ_API rmj_result rmj_anim_sm_def_create(rmj_anim_sm_registry* reg,
                                          const rmj_anim_sm_def_desc* desc,
                                          rmj_anim_sm_h* out_sm);
RMJ_API rmj_result rmj_anim_sm_def_destroy(rmj_anim_sm_registry* reg, rmj_anim_sm_h sm);
RMJ_API bool       rmj_anim_sm_def_is_valid(const rmj_anim_sm_registry* reg, rmj_anim_sm_h sm);

RMJ_API rmj_u32 rmj_anim_sm_find_param(const rmj_anim_sm_registry* reg, rmj_anim_sm_h sm,
                                       const char* name);
RMJ_API rmj_u32 rmj_anim_sm_find_state(const rmj_anim_sm_registry* reg, rmj_anim_sm_h sm,
                                       const char* name);
RMJ_API rmj_u32 rmj_anim_sm_state_count(const rmj_anim_sm_registry* reg, rmj_anim_sm_h sm);
RMJ_API rmj_u32 rmj_anim_sm_param_count(const rmj_anim_sm_registry* reg, rmj_anim_sm_h sm);

/* Per-character runtime instance lifecycle */
RMJ_API rmj_result rmj_anim_sm_instance_create(const rmj_anim_sm_instance_desc* desc,
                                               rmj_anim_sm_instance** out_inst);
RMJ_API void       rmj_anim_sm_instance_destroy(rmj_anim_sm_instance* inst);

/* Parameter setters/getters (name or index; zero heap allocations) */
RMJ_API rmj_result rmj_anim_sm_set_float(rmj_anim_sm_instance* inst, const char* name, rmj_f32 val);
RMJ_API rmj_result rmj_anim_sm_set_int(rmj_anim_sm_instance* inst, const char* name, rmj_i32 val);
RMJ_API rmj_result rmj_anim_sm_set_bool(rmj_anim_sm_instance* inst, const char* name, bool val);
RMJ_API rmj_result rmj_anim_sm_fire_trigger(rmj_anim_sm_instance* inst, const char* name);
RMJ_API rmj_result rmj_anim_sm_reset_trigger(rmj_anim_sm_instance* inst, const char* name);

RMJ_API rmj_result rmj_anim_sm_get_float(const rmj_anim_sm_instance* inst, const char* name, rmj_f32* out_val);
RMJ_API rmj_result rmj_anim_sm_get_int(const rmj_anim_sm_instance* inst, const char* name, rmj_i32* out_val);
RMJ_API rmj_result rmj_anim_sm_get_bool(const rmj_anim_sm_instance* inst, const char* name, bool* out_val);

/* Advance timers, evaluate transitions, handle crossfades & emit events (zero heap allocs). */
RMJ_API rmj_result rmj_anim_sm_update(rmj_anim_sm_instance* inst, rmj_f32 dt_sec);

/* Evaluate current (or blended crossfade) pose into instance's current_pose (zero heap allocs). */
RMJ_API rmj_result rmj_anim_sm_evaluate(rmj_anim_sm_instance* inst, bool compute_skin);

/* State inspection & event polling */
RMJ_API rmj_u32 rmj_anim_sm_get_current_state(const rmj_anim_sm_instance* inst);
RMJ_API rmj_f32 rmj_anim_sm_get_state_time(const rmj_anim_sm_instance* inst);
RMJ_API rmj_f32 rmj_anim_sm_get_state_normalized_time(const rmj_anim_sm_instance* inst);
RMJ_API bool    rmj_anim_sm_is_transitioning(const rmj_anim_sm_instance* inst);
RMJ_API rmj_f32 rmj_anim_sm_get_transition_alpha(const rmj_anim_sm_instance* inst);
RMJ_API rmj_anim_pose*       rmj_anim_sm_get_pose(rmj_anim_sm_instance* inst);
RMJ_API const rmj_anim_pose* rmj_anim_sm_get_pose_const(const rmj_anim_sm_instance* inst);

RMJ_API rmj_u32 rmj_anim_sm_poll_events(rmj_anim_sm_instance* inst,
                                        rmj_anim_sm_event* out_events,
                                        rmj_u32 max_events);
RMJ_API rmj_u64 rmj_anim_sm_dropped_event_count(const rmj_anim_sm_instance* inst);
RMJ_API rmj_usize rmj_anim_sm_instance_memory_bytes(const rmj_anim_sm_instance* inst);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_ANIMATION_STATE_H */
