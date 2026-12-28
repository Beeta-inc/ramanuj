#ifndef RAMANUJ_AI_CORE_H
#define RAMANUJ_AI_CORE_H

#include "../core/alloc.h"
#include "../core/math.h"
#include "../core/result.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * AI Core Decision & Perception Systems (T2.4-B).
 *
 * Guarantees:
 *  - Pure C11, zero Vulkan/Qt/OS/ECS/physics dependencies.
 *  - Zero hardcoded factions, entity classes, threat tags, or actions.
 *  - Zero per-tick heap allocations across blackboard writes, perception updates,
 *    behavior tree ticking, and utility scoring.
 *  - Shared immutable behavior tree definitions separated from per-agent instances.
 */

#define RMJ_AI_BB_NAME_MAX     48U
#define RMJ_AI_BT_MAX_CHILDREN 16U
#define RMJ_AI_BT_MAX_NODES    4096U
#define RMJ_AI_BT_MAX_DEPTH    64U
#define RMJ_AI_UTILITY_MAX_ACT 64U

/* ==================== Typed Named Blackboard ==================== */

typedef enum rmj_ai_bb_type {
    RMJ_AI_BB_BOOL  = 0,
    RMJ_AI_BB_INT   = 1,
    RMJ_AI_BB_FLOAT = 2,
    RMJ_AI_BB_VEC3  = 3,
    RMJ_AI_BB_U64   = 4
} rmj_ai_bb_type;

typedef struct rmj_ai_blackboard rmj_ai_blackboard;

typedef struct rmj_ai_bb_desc {
    rmj_u32              struct_size;
    rmj_u32              version;
    const rmj_allocator* alloc;    /* NULL uses default allocator */
    rmj_u32              max_keys; /* 0 defaults to 64 */
} rmj_ai_bb_desc;

RMJ_API rmj_result rmj_ai_bb_create(const rmj_ai_bb_desc* desc, rmj_ai_blackboard** out_bb);
RMJ_API void       rmj_ai_bb_destroy(rmj_ai_blackboard* bb);
RMJ_API void       rmj_ai_bb_clear(rmj_ai_blackboard* bb);
RMJ_API rmj_u32    rmj_ai_bb_count(const rmj_ai_blackboard* bb);
RMJ_API rmj_usize  rmj_ai_bb_memory_bytes(const rmj_ai_blackboard* bb);

RMJ_API rmj_result rmj_ai_bb_set_bool(rmj_ai_blackboard* bb, const char* name, bool value);
RMJ_API rmj_result rmj_ai_bb_set_int(rmj_ai_blackboard* bb, const char* name, rmj_i64 value);
RMJ_API rmj_result rmj_ai_bb_set_float(rmj_ai_blackboard* bb, const char* name, rmj_f32 value);
RMJ_API rmj_result rmj_ai_bb_set_vec3(rmj_ai_blackboard* bb, const char* name, rmj_vec3 value);
RMJ_API rmj_result rmj_ai_bb_set_u64(rmj_ai_blackboard* bb, const char* name, rmj_u64 value);

RMJ_API rmj_result rmj_ai_bb_get_bool(const rmj_ai_blackboard* bb, const char* name, bool* out_val);
RMJ_API rmj_result rmj_ai_bb_get_int(const rmj_ai_blackboard* bb, const char* name, rmj_i64* out_val);
RMJ_API rmj_result rmj_ai_bb_get_float(const rmj_ai_blackboard* bb, const char* name, rmj_f32* out_val);
RMJ_API rmj_result rmj_ai_bb_get_vec3(const rmj_ai_blackboard* bb, const char* name, rmj_vec3* out_val);
RMJ_API rmj_result rmj_ai_bb_get_u64(const rmj_ai_blackboard* bb, const char* name, rmj_u64* out_val);
RMJ_API bool       rmj_ai_bb_has(const rmj_ai_blackboard* bb, const char* name);

/* ==================== Perception & Decaying Memory ==================== */

typedef enum rmj_ai_stimulus_kind {
    RMJ_AI_STIM_SIGHT  = 0,
    RMJ_AI_STIM_SOUND  = 1,
    RMJ_AI_STIM_DIRECT = 2 /* Caller-injected direct awareness (e.g. damage/contact hint) */
} rmj_ai_stimulus_kind;

typedef struct rmj_ai_stimulus {
    rmj_u64              entity_id;
    rmj_ai_stimulus_kind kind;
    rmj_vec3             position;
    rmj_vec3             velocity;
    rmj_f32              intensity;     /* Sight visibility or sound loudness multiplier (> 0) */
    rmj_f32              threat_weight; /* Caller-defined threat score contribution */
    rmj_u32              channel_mask;  /* Caller-defined filtering mask (0 -> 1U) */
} rmj_ai_stimulus;

typedef struct rmj_ai_memory_entry {
    bool                 active;
    rmj_u64              entity_id;
    rmj_ai_stimulus_kind last_kind;
    rmj_vec3             last_known_pos;
    rmj_vec3             last_known_vel;
    rmj_f32              age;            /* Seconds since last sensed */
    rmj_f32              confidence;     /* Decays in [0..1] */
    rmj_f32              threat_score;   /* Decays alongside confidence */
    bool                 sensed_this_tick;
} rmj_ai_memory_entry;

typedef bool (*rmj_ai_los_fn)(void* user_data, rmj_vec3 from_pos, rmj_vec3 to_pos);

typedef struct rmj_ai_perception_config {
    rmj_f32 sight_range;
    rmj_f32 sight_half_angle_rad; /* Half FOV cone around forward vector */
    rmj_f32 close_sense_radius;   /* Optional 360-deg proximity sense (0 disables) */
    rmj_f32 hearing_range;
    rmj_f32 hearing_threshold;    /* Minimum attenuated intensity [0..inf) to register */
    rmj_f32 memory_max_age;       /* Seconds before stale memory expires */
    rmj_f32 memory_decay_rate;    /* Linear confidence decay per second */
    rmj_u32 channel_filter;       /* Bitmask accepted (0 -> 0xFFFFFFFFU) */
} rmj_ai_perception_config;

typedef struct rmj_ai_perception_desc {
    rmj_u32                  struct_size;
    rmj_u32                  version;
    const rmj_allocator*     alloc;        /* NULL uses default allocator */
    rmj_ai_perception_config config;
    rmj_u32                  max_memories; /* 0 defaults to 16 */
} rmj_ai_perception_desc;

typedef struct rmj_ai_perception rmj_ai_perception;

RMJ_API rmj_result rmj_ai_perception_create(const rmj_ai_perception_desc* desc,
                                            rmj_ai_perception** out_perc);
RMJ_API void       rmj_ai_perception_destroy(rmj_ai_perception* perc);
RMJ_API void       rmj_ai_perception_clear(rmj_ai_perception* perc);
RMJ_API rmj_usize  rmj_ai_perception_memory_bytes(const rmj_ai_perception* perc);

RMJ_API rmj_result rmj_ai_perception_update(rmj_ai_perception* perc,
                                            rmj_vec3 eye_pos,
                                            rmj_vec3 forward_dir,
                                            const rmj_ai_stimulus* stimuli,
                                            rmj_u32 stimulus_count,
                                            rmj_ai_los_fn los_fn,
                                            void* los_user_data,
                                            rmj_f32 dt);

RMJ_API rmj_u32 rmj_ai_perception_memory_count(const rmj_ai_perception* perc);
RMJ_API bool    rmj_ai_perception_find_memory(const rmj_ai_perception* perc,
                                              rmj_u64 entity_id,
                                              rmj_ai_memory_entry* out_entry);
RMJ_API bool    rmj_ai_perception_get_best_threat(const rmj_ai_perception* perc,
                                                  rmj_ai_memory_entry* out_entry);

/* ==================== Behavior Tree (Shared Asset + Per-Agent Instance) ==================== */

typedef enum rmj_ai_bt_status {
    RMJ_AI_BT_SUCCESS = 0,
    RMJ_AI_BT_FAILURE = 1,
    RMJ_AI_BT_RUNNING = 2
} rmj_ai_bt_status;

typedef enum rmj_ai_bt_node_type {
    RMJ_AI_BT_SEQUENCE  = 0,
    RMJ_AI_BT_SELECTOR  = 1,
    RMJ_AI_BT_PARALLEL  = 2,
    RMJ_AI_BT_INVERTER  = 3,
    RMJ_AI_BT_SUCCEEDER = 4,
    RMJ_AI_BT_REPEAT    = 5,
    RMJ_AI_BT_CONDITION = 6,
    RMJ_AI_BT_ACTION    = 7
} rmj_ai_bt_node_type;

typedef enum rmj_ai_bt_parallel_policy {
    RMJ_AI_BT_PAR_REQUIRE_ONE = 0,
    RMJ_AI_BT_PAR_REQUIRE_ALL = 1
} rmj_ai_bt_parallel_policy;

typedef struct rmj_ai_bt_node_desc {
    rmj_ai_bt_node_type       type;
    rmj_u32                   children[RMJ_AI_BT_MAX_CHILDREN];
    rmj_u32                   child_count;
    rmj_u32                   leaf_tag;        /* Caller-defined ID for CONDITION/ACTION */
    rmj_u32                   repeat_count;    /* REPEAT: 0 = repeat until child fails */
    rmj_ai_bt_parallel_policy success_policy;
    rmj_ai_bt_parallel_policy failure_policy;
} rmj_ai_bt_node_desc;

typedef struct rmj_ai_bt_desc {
    rmj_u32                    struct_size;
    rmj_u32                    version;
    const rmj_allocator*       alloc;
    const rmj_ai_bt_node_desc* nodes;
    rmj_u32                    node_count;
    rmj_u32                    root_index;
} rmj_ai_bt_desc;

typedef struct rmj_ai_bt_tree     rmj_ai_bt_tree;
typedef struct rmj_ai_bt_instance rmj_ai_bt_instance;

typedef bool (*rmj_ai_bt_cond_fn)(void* user_data, rmj_ai_blackboard* bb, rmj_u32 leaf_tag);
typedef rmj_ai_bt_status (*rmj_ai_bt_action_fn)(void* user_data, rmj_ai_blackboard* bb,
                                                rmj_u32 leaf_tag, rmj_f32 dt);

typedef struct rmj_ai_bt_callbacks {
    rmj_ai_bt_cond_fn   cond_fn;
    rmj_ai_bt_action_fn action_fn;
    void*               user_data;
} rmj_ai_bt_callbacks;

/*
 * Compiles an immutable shared Behavior Tree asset.
 * Enforces strict single-parent tree topology (no cycles or shared DAG nodes),
 * node_count <= RMJ_AI_BT_MAX_NODES, and depth <= RMJ_AI_BT_MAX_DEPTH.
 * Trees are internally reference-counted: instances retain a reference so calling
 * rmj_ai_bt_destroy() before destroying existing instances is safe (do not call
 * rmj_ai_bt_instance_create() after rmj_ai_bt_destroy()).
 */
RMJ_API rmj_result rmj_ai_bt_create(const rmj_ai_bt_desc* desc, rmj_ai_bt_tree** out_tree);
RMJ_API void       rmj_ai_bt_destroy(rmj_ai_bt_tree* tree);

RMJ_API rmj_result rmj_ai_bt_instance_create(const rmj_ai_bt_tree* tree,
                                             const rmj_allocator* alloc,
                                             rmj_ai_bt_instance** out_inst);
RMJ_API void       rmj_ai_bt_instance_destroy(rmj_ai_bt_instance* inst);
RMJ_API void       rmj_ai_bt_instance_reset(rmj_ai_bt_instance* inst);
RMJ_API rmj_usize  rmj_ai_bt_instance_memory_bytes(const rmj_ai_bt_instance* inst);

RMJ_API rmj_result rmj_ai_bt_tick(rmj_ai_bt_instance* inst,
                                  rmj_ai_blackboard* bb,
                                  const rmj_ai_bt_callbacks* cbs,
                                  rmj_f32 dt,
                                  rmj_ai_bt_status* out_status);

/* ==================== Utility AI Scorer ==================== */

typedef enum rmj_ai_curve_type {
    RMJ_AI_CURVE_LINEAR    = 0,
    RMJ_AI_CURVE_QUADRATIC = 1,
    RMJ_AI_CURVE_LOGISTIC  = 2,
    RMJ_AI_CURVE_STEP      = 3
} rmj_ai_curve_type;

typedef struct rmj_ai_consideration {
    rmj_f32           input;
    rmj_f32           min_val;
    rmj_f32           max_val;
    rmj_ai_curve_type curve;
    rmj_f32           exponent;  /* QUADRATIC exponent (<=0 -> 2.0f) or LOGISTIC steepness (<=0 -> 10.0f) */
    rmj_f32           midpoint;  /* STEP / LOGISTIC normalized midpoint in [0..1] (0 -> 0.5f) */
    bool              invert;
} rmj_ai_consideration;

typedef struct rmj_ai_utility_action {
    rmj_u32                      action_tag;
    const rmj_ai_consideration*  considerations;
    rmj_u32                      consideration_count;
    rmj_f32                      weight; /* Multiplier >= 0 (0 -> 1.0f) */
} rmj_ai_utility_action;

RMJ_API rmj_result rmj_ai_utility_eval(const rmj_ai_utility_action* actions,
                                       rmj_u32 action_count,
                                       rmj_f32* out_scores,
                                       rmj_u32* out_best_index,
                                       rmj_f32* out_best_score);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_AI_CORE_H */
