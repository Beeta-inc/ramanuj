#include "ramanuj/ai_runtime/ai_runtime.h"

#include <math.h>
#include <string.h>

#define NPC_UTIL_MAX_CONS 128U
#define NPC_MAX_ANIM_EVTS 16U

typedef struct npc_slot {
    bool                      active;
    rmj_npc_h                 handle;
    rmj_crowd_agent_h         crowd_h;
    rmj_ai_blackboard*        bb;
    rmj_ai_perception*        perc;
    rmj_ai_bt_instance*       bt_inst;
    rmj_ai_bt_callbacks       bt_cbs;
    rmj_npc_build_utility_fn  util_build_fn;
    rmj_npc_utility_chosen_fn util_chosen_fn;
    void*                     util_user_data;
    rmj_anim_graph*           anim_graph; /* Non-owning */
    rmj_npc_anim_params       anim_params;
    rmj_f32                   eye_height;
    rmj_vec3                  forward;
    rmj_f32                   decision_accum;
    rmj_ai_bt_status          last_bt_status;
    rmj_u32                   last_utility_tag;
    rmj_f32                   last_utility_score;
    rmj_u32                   last_anim_state;
    rmj_anim_lod              last_anim_lod;
    bool                      has_pending_goal;
    rmj_vec3                  pending_goal;
    bool                      has_pending_yield;
    rmj_f32                   pending_yield;
    rmj_u32                   tick_brain_runs;
    rmj_u32                   tick_bt_runs;
    rmj_u32                   tick_util_runs;
    rmj_u32                   tick_anim_runs;
    rmj_u32                   tick_goal_replans;
    rmj_crowd_agent_state     cached_state;
    bool                      run_brain_this_tick;
    rmj_f32                   brain_dt;
} npc_slot;

struct rmj_npc_world {
    const rmj_allocator*    alloc;
    const rmj_navmesh*      navmesh;
    rmj_job_system*         js;
    rmj_crowd*              crowd;
    rmj_u32                 max_agents;
    rmj_u32                 batch_size;
    rmj_crowd_lod_config    lod;
    bool                    parallel_callbacks;
    bool                    in_step;
    rmj_npc_bb_keys         keys;
    rmj_ai_los_fn           los_fn;
    void*                   los_user_data;
    rmj_anim_event_emit_fn  anim_event_cb;
    void*                   anim_event_user_data;
    rmj_handle_pool         handles;
    npc_slot*               agents;
    rmj_npc_world_stats     stats;
};

static const char* key_or(const char* k, const char* def) { return (k && k[0] != '\0') ? k : def; }

static rmj_u32 compute_batch_size(const rmj_npc_world* w, rmj_u32 count) {
    if (w->batch_size > 0U) return w->batch_size;
    if (!w->js || count == 0U) return count ? count : 1U;
    rmj_job_stats jst;
    rmj_job_get_stats(w->js, &jst);
    rmj_u32 threads = jst.worker_count + 1U;
    rmj_u32 bsz = (count + threads * 2U - 1U) / (threads * 2U);
    if (bsz < 32U) bsz = 32U;
    if (bsz > 256U) bsz = 256U;
    return bsz;
}

typedef struct npc_range_wrap {
    rmj_crowd_range_fn fn;
    void*              ud;
} npc_range_wrap;

static void npc_range_tramp(rmj_u32 s, rmj_u32 e, void* ud, rmj_u32 wi) {
    npc_range_wrap* w = (npc_range_wrap*)ud;
    w->fn(s, e, w->ud, wi);
}

static rmj_result npc_jobs_par_for(void* ctx, rmj_u32 count, rmj_u32 batch_size,
                                   rmj_crowd_range_fn fn, void* ud) {
    rmj_job_system* js = (rmj_job_system*)ctx;
    rmj_job_fence fence = RMJ_JOB_FENCE_INVALID;
    rmj_result r = rmj_job_fence_create(js, &fence);
    if (!rmj_result_is_ok(r)) return r;
    npc_range_wrap wrap = { fn, ud };
    r = rmj_job_dispatch_range(js, count, batch_size, npc_range_tramp, &wrap,
                               RMJ_JOB_FENCE_INVALID, fence, false);
    if (rmj_result_is_ok(r)) r = rmj_job_wait(js, fence);
    (void)rmj_job_fence_release(js, fence);
    return r;
}

static void npc_slot_free(npc_slot* s) {
    if (s->bt_inst) { rmj_ai_bt_instance_destroy(s->bt_inst); s->bt_inst = NULL; }
    if (s->perc)    { rmj_ai_perception_destroy(s->perc);     s->perc = NULL; }
    if (s->bb)      { rmj_ai_bb_destroy(s->bb);               s->bb = NULL; }
    s->active = false;
}

void rmj_npc_world_destroy(rmj_npc_world* world) {
    if (!world) return;
    if (world->agents) {
        for (rmj_u32 i = 0U; i < world->max_agents; ++i) {
            if (world->agents[i].active) {
                npc_slot_free(&world->agents[i]);
            }
        }
        rmj_free_aligned(world->alloc, world->agents,
                         sizeof(npc_slot) * (rmj_usize)world->max_agents,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    }
    if (world->crowd) rmj_crowd_destroy(world->crowd);
    rmj_handle_pool_destroy(&world->handles);
    rmj_free_aligned(world->alloc, world, sizeof(*world), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
}

rmj_result rmj_npc_world_create(const rmj_npc_world_desc* desc, rmj_npc_world** out_world) {
    if (!desc || !out_world || desc->struct_size < sizeof(rmj_npc_world_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_world = NULL;
    rmj_u32 max_a = desc->max_agents ? desc->max_agents : 256U;
    if (max_a > (1U << 20U)) return RMJ_ERR_CAPACITY;

    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_npc_world* w = (rmj_npc_world*)rmj_alloc_aligned(
        a, sizeof(*w), _Alignof(rmj_npc_world), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    if (!w) return RMJ_ERR_OUT_OF_MEMORY;
    memset(w, 0, sizeof(*w));
    w->alloc = a;
    w->navmesh = desc->navmesh;
    w->js = desc->job_system;
    w->max_agents = max_a;
    w->batch_size = desc->batch_size;
    w->parallel_callbacks = desc->parallel_callbacks;
    w->los_fn = desc->los_fn;
    w->los_user_data = desc->los_user_data;
    w->anim_event_cb = desc->anim_event_cb;
    w->anim_event_user_data = desc->anim_event_user_data;

    w->lod = desc->lod;
    if (w->lod.reduced_decision_interval <= 0.0f) w->lod.reduced_decision_interval = 0.25f;
    if (w->lod.macro_update_interval <= 0.0f) w->lod.macro_update_interval = 1.0f;

    w->keys.pos               = key_or(desc->bb_keys.pos, "npc_pos");
    w->keys.speed             = key_or(desc->bb_keys.speed, "npc_speed");
    w->keys.at_goal           = key_or(desc->bb_keys.at_goal, "npc_at_goal");
    w->keys.has_threat        = key_or(desc->bb_keys.has_threat, "has_threat");
    w->keys.threat_id         = key_or(desc->bb_keys.threat_id, "threat_id");
    w->keys.threat_pos        = key_or(desc->bb_keys.threat_pos, "threat_pos");
    w->keys.threat_confidence = key_or(desc->bb_keys.threat_confidence, "threat_confidence");
    w->keys.threat_score      = key_or(desc->bb_keys.threat_score, "threat_score");
    w->keys.threat_age        = key_or(desc->bb_keys.threat_age, "threat_age");
    w->keys.utility_action    = key_or(desc->bb_keys.utility_action, "utility_action_tag");
    w->keys.utility_score     = key_or(desc->bb_keys.utility_score, "utility_score");
    w->keys.goal_override     = key_or(desc->bb_keys.goal_override, "goal_override");
    w->keys.goal_dirty        = key_or(desc->bb_keys.goal_dirty, "goal_dirty");

    rmj_crowd_desc cd = RMJ_DESC_INIT(rmj_crowd_desc);
    cd.alloc = a;
    cd.navmesh = desc->navmesh;
    cd.max_agents = max_a;
    cd.max_path_waypoints = desc->max_path_waypoints;
    cd.max_avoid_neighbors = desc->max_avoid_neighbors;
    cd.spatial_cell_size = desc->spatial_cell_size;
    cd.lod = desc->lod;
    rmj_result r = rmj_crowd_create(&cd, &w->crowd);
    if (!rmj_result_is_ok(r)) { rmj_npc_world_destroy(w); return r; }

    rmj_usize ab = 0U;
    if (!rmj_mul_size_checked((rmj_usize)max_a, sizeof(npc_slot), &ab)) {
        rmj_npc_world_destroy(w);
        return RMJ_ERR_CAPACITY;
    }
    w->agents = (npc_slot*)rmj_alloc_aligned(a, ab, _Alignof(npc_slot), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    if (!w->agents) { rmj_npc_world_destroy(w); return RMJ_ERR_OUT_OF_MEMORY; }
    memset(w->agents, 0, ab);

    rmj_handle_pool_desc hpd = RMJ_DESC_INIT(rmj_handle_pool_desc);
    hpd.alloc = a; hpd.initial_capacity = max_a; hpd.tag = RMJ_MEM_AI;
    r = rmj_handle_pool_init(&w->handles, &hpd);
    if (!rmj_result_is_ok(r)) { rmj_npc_world_destroy(w); return r; }

    *out_world = w;
    return RMJ_OK;
}

rmj_result rmj_npc_spawn(rmj_npc_world* world, const rmj_npc_agent_desc* desc, rmj_npc_h* out_npc) {
    if (!world || !desc || !out_npc) return RMJ_ERR_INVALID_ARG;
    if (world->in_step) return RMJ_ERR_INVALID_STATE;
    *out_npc = RMJ_NPC_INVALID;

    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&world->handles, &h);
    if (!rmj_result_is_ok(r) || h.index >= world->max_agents) {
        if (rmj_result_is_ok(r)) (void)rmj_handle_pool_free(&world->handles, h);
        return rmj_result_is_ok(r) ? RMJ_ERR_CAPACITY : r;
    }

    npc_slot* s = &world->agents[h.index];
    memset(s, 0, sizeof(*s));
    s->handle.handle = h;

    r = rmj_crowd_agent_add(world->crowd, &desc->crowd, &s->crowd_h);
    if (!rmj_result_is_ok(r)) {
        (void)rmj_handle_pool_free(&world->handles, h);
        return r;
    }

    rmj_ai_bb_desc bbd = RMJ_DESC_INIT(rmj_ai_bb_desc);
    bbd.alloc = world->alloc;
    bbd.max_keys = desc->blackboard_max_keys ? desc->blackboard_max_keys : 32U;
    r = rmj_ai_bb_create(&bbd, &s->bb);
    if (!rmj_result_is_ok(r)) {
        (void)rmj_crowd_agent_remove(world->crowd, s->crowd_h);
        (void)rmj_handle_pool_free(&world->handles, h);
        return r;
    }

    rmj_ai_perception_desc pd = RMJ_DESC_INIT(rmj_ai_perception_desc);
    pd.alloc = world->alloc;
    pd.config = desc->perception;
    pd.max_memories = desc->max_memories ? desc->max_memories : 8U;
    r = rmj_ai_perception_create(&pd, &s->perc);
    if (!rmj_result_is_ok(r)) {
        npc_slot_free(s);
        (void)rmj_crowd_agent_remove(world->crowd, s->crowd_h);
        (void)rmj_handle_pool_free(&world->handles, h);
        return r;
    }

    if (desc->bt_tree) {
        r = rmj_ai_bt_instance_create(desc->bt_tree, world->alloc, &s->bt_inst);
        if (!rmj_result_is_ok(r)) {
            npc_slot_free(s);
            (void)rmj_crowd_agent_remove(world->crowd, s->crowd_h);
            (void)rmj_handle_pool_free(&world->handles, h);
            return r;
        }
    }

    s->active = true;
    s->bt_cbs = desc->bt_callbacks;
    s->util_build_fn = desc->utility_build_fn;
    s->util_chosen_fn = desc->utility_chosen_fn;
    s->util_user_data = desc->utility_user_data;
    s->anim_graph = desc->anim_graph;
    s->anim_params = desc->anim_params;
    if (s->anim_params.moving_threshold <= 0.0f) s->anim_params.moving_threshold = 0.1f;
    s->eye_height = (desc->eye_height_offset > 0.0f) ? desc->eye_height_offset : 1.6f;
    rmj_f32 fl2 = rmj_v3_len_sq(desc->initial_forward);
    s->forward = (fl2 > 1e-8f) ? rmj_v3_scale(desc->initial_forward, 1.0f / sqrtf(fl2)) : rmj_v3(0.0f, 0.0f, -1.0f);
    s->last_bt_status = RMJ_AI_BT_SUCCESS;
    s->last_anim_lod = RMJ_ANIM_LOD_FULL;
    (void)rmj_crowd_agent_get_state(world->crowd, s->crowd_h, &s->cached_state);
    out_npc->handle = h;
    return RMJ_OK;
}

static rmj_result get_npc_mut(rmj_npc_world* w, rmj_npc_h h, npc_slot** out_s) {
    if (!w) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&w->handles, h.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    *out_s = &w->agents[h.handle.index];
    return RMJ_OK;
}

rmj_result rmj_npc_despawn(rmj_npc_world* world, rmj_npc_h npc) {
    if (!world) return RMJ_ERR_INVALID_ARG;
    if (world->in_step) return RMJ_ERR_INVALID_STATE;
    npc_slot* s = NULL;
    rmj_result r = get_npc_mut(world, npc, &s);
    if (!rmj_result_is_ok(r)) return r;
    (void)rmj_crowd_agent_remove(world->crowd, s->crowd_h);
    npc_slot_free(s);
    return rmj_handle_pool_free(&world->handles, npc.handle);
}

rmj_result rmj_npc_set_goal(rmj_npc_world* world, rmj_npc_h npc, rmj_vec3 goal_pos) {
    npc_slot* s = NULL;
    rmj_result r = get_npc_mut(world, npc, &s);
    if (!rmj_result_is_ok(r)) return r;
    return rmj_crowd_agent_set_goal(world->crowd, s->crowd_h, goal_pos);
}

rmj_result rmj_npc_clear_goal(rmj_npc_world* world, rmj_npc_h npc) {
    if (!world) return RMJ_ERR_INVALID_ARG;
    if (world->in_step) return RMJ_ERR_INVALID_STATE;
    npc_slot* s = NULL;
    rmj_result r = get_npc_mut(world, npc, &s);
    if (!rmj_result_is_ok(r)) return r;
    return rmj_crowd_agent_clear_goal(world->crowd, s->crowd_h);
}

rmj_result rmj_npc_set_lod_override(rmj_npc_world* world, rmj_npc_h npc, rmj_ai_lod lod, bool lock) {
    if (!world) return RMJ_ERR_INVALID_ARG;
    if (world->in_step) return RMJ_ERR_INVALID_STATE;
    npc_slot* s = NULL;
    rmj_result r = get_npc_mut(world, npc, &s);
    if (!rmj_result_is_ok(r)) return r;
    return rmj_crowd_agent_set_lod_override(world->crowd, s->crowd_h, lod, lock);
}

rmj_result rmj_npc_set_traffic_yield(rmj_npc_world* world, rmj_npc_h npc, rmj_f32 yield_factor) {
    npc_slot* s = NULL;
    rmj_result r = get_npc_mut(world, npc, &s);
    if (!rmj_result_is_ok(r)) return r;
    return rmj_crowd_agent_set_traffic_yield(world->crowd, s->crowd_h, yield_factor);
}

rmj_ai_blackboard* rmj_npc_get_blackboard(rmj_npc_world* world, rmj_npc_h npc) {
    if (!world || !rmj_result_is_ok(rmj_handle_pool_validate(&world->handles, npc.handle))) return NULL;
    return world->agents[npc.handle.index].bb;
}

rmj_ai_perception* rmj_npc_get_perception(rmj_npc_world* world, rmj_npc_h npc) {
    if (!world || !rmj_result_is_ok(rmj_handle_pool_validate(&world->handles, npc.handle))) return NULL;
    return world->agents[npc.handle.index].perc;
}

rmj_result rmj_npc_get_snapshot(const rmj_npc_world* world, rmj_npc_h npc,
                                rmj_npc_agent_snapshot* out_snap) {
    if (!world || !out_snap) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&world->handles, npc.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    const npc_slot* s = &world->agents[npc.handle.index];
    rmj_crowd_agent_state cst;
    rmj_result cr = rmj_crowd_agent_get_state(world->crowd, s->crowd_h, &cst);
    if (!rmj_result_is_ok(cr)) return cr;

    memset(out_snap, 0, sizeof(*out_snap));
    out_snap->position = cst.position;
    out_snap->velocity = cst.velocity;
    out_snap->forward = s->forward;
    out_snap->goal_pos = cst.goal_pos;
    out_snap->has_goal = cst.has_goal;
    out_snap->at_goal = cst.at_goal;
    out_snap->offmesh_active = cst.offmesh_active;
    out_snap->lod = cst.lod;
    out_snap->has_threat = rmj_ai_perception_get_best_threat(s->perc, &out_snap->best_threat);
    out_snap->last_bt_status = s->last_bt_status;
    out_snap->last_utility_tag = s->last_utility_tag;
    out_snap->last_utility_score = s->last_utility_score;
    out_snap->last_anim_state = s->last_anim_state;
    out_snap->last_anim_lod = s->last_anim_lod;
    out_snap->group_id = cst.group_id;
    out_snap->user_tag = cst.user_tag;
    out_snap->user_data = cst.user_data;
    return RMJ_OK;
}

typedef struct npc_step_ctx {
    rmj_npc_world*         world;
    const rmj_ai_stimulus* stimuli;
    rmj_u32                stimulus_count;
    rmj_f32                dt;
} npc_step_ctx;

static void npc_brain_range(rmj_u32 start, rmj_u32 end, void* ud, rmj_u32 worker_index) {
    (void)worker_index;
    npc_step_ctx* ctx = (npc_step_ctx*)ud;
    rmj_npc_world* w = ctx->world;
    const rmj_npc_bb_keys* k = &w->keys;

    for (rmj_u32 i = start; i < end; ++i) {
        npc_slot* s = &w->agents[i];
        s->tick_brain_runs = 0U;
        s->tick_bt_runs = 0U;
        s->tick_util_runs = 0U;
        s->tick_goal_replans = 0U;
        s->has_pending_goal = false;
        s->has_pending_yield = false;
        if (!s->active || !s->run_brain_this_tick) continue;

        s->tick_brain_runs = 1U;
        rmj_vec3 eye = rmj_v3(s->cached_state.position.x,
                              s->cached_state.position.y + s->eye_height,
                              s->cached_state.position.z);
        (void)rmj_ai_perception_update(s->perc, eye, s->forward,
                                       ctx->stimuli, ctx->stimulus_count,
                                       w->los_fn, w->los_user_data, s->brain_dt);

        rmj_f32 spd = sqrtf(s->cached_state.velocity.x * s->cached_state.velocity.x +
                            s->cached_state.velocity.z * s->cached_state.velocity.z);
        rmj_ai_memory_entry best = { 0 };
        bool has_threat = rmj_ai_perception_get_best_threat(s->perc, &best);

        (void)rmj_ai_bb_set_vec3(s->bb, k->pos, s->cached_state.position);
        (void)rmj_ai_bb_set_float(s->bb, k->speed, spd);
        (void)rmj_ai_bb_set_bool(s->bb, k->at_goal, s->cached_state.at_goal);
        (void)rmj_ai_bb_set_bool(s->bb, k->has_threat, has_threat);
        (void)rmj_ai_bb_set_u64(s->bb, k->threat_id, has_threat ? best.entity_id : 0ULL);
        (void)rmj_ai_bb_set_vec3(s->bb, k->threat_pos, has_threat ? best.last_known_pos : rmj_v3(0, 0, 0));
        (void)rmj_ai_bb_set_float(s->bb, k->threat_confidence, has_threat ? best.confidence : 0.0f);
        (void)rmj_ai_bb_set_float(s->bb, k->threat_score, has_threat ? best.threat_score : 0.0f);
        (void)rmj_ai_bb_set_float(s->bb, k->threat_age, has_threat ? best.age : 0.0f);

        if (s->bt_inst) {
            rmj_ai_bt_status bst = RMJ_AI_BT_FAILURE;
            if (rmj_result_is_ok(rmj_ai_bt_tick(s->bt_inst, s->bb, &s->bt_cbs, s->brain_dt, &bst))) {
                s->last_bt_status = bst;
                s->tick_bt_runs = 1U;
            }
        }

        /* Check if BT requested a navigation goal override through the blackboard */
        bool goal_dirty = false;
        if (rmj_result_is_ok(rmj_ai_bb_get_bool(s->bb, k->goal_dirty, &goal_dirty)) && goal_dirty) {
            rmj_vec3 ov_goal;
            if (rmj_result_is_ok(rmj_ai_bb_get_vec3(s->bb, k->goal_override, &ov_goal))) {
                s->has_pending_goal = true;
                s->pending_goal = ov_goal;
            }
            (void)rmj_ai_bb_set_bool(s->bb, k->goal_dirty, false);
        }

        if (s->util_build_fn) {
            rmj_ai_utility_action actions[RMJ_AI_UTILITY_MAX_ACT];
            rmj_ai_consideration cons[NPC_UTIL_MAX_CONS];
            rmj_u32 act_cnt = s->util_build_fn(s->util_user_data, s->handle, s->bb, s->perc,
                                               actions, RMJ_AI_UTILITY_MAX_ACT,
                                               cons, NPC_UTIL_MAX_CONS);
            if (act_cnt > 0U && act_cnt <= RMJ_AI_UTILITY_MAX_ACT) {
                rmj_u32 best_i = 0U;
                rmj_f32 best_s = 0.0f;
                if (rmj_result_is_ok(rmj_ai_utility_eval(actions, act_cnt, NULL, &best_i, &best_s))) {
                    s->last_utility_tag = actions[best_i].action_tag;
                    s->last_utility_score = best_s;
                    s->tick_util_runs = 1U;
                    (void)rmj_ai_bb_set_u64(s->bb, k->utility_action, (rmj_u64)s->last_utility_tag);
                    (void)rmj_ai_bb_set_float(s->bb, k->utility_score, best_s);
                    if (s->util_chosen_fn) {
                        bool set_g = false, set_y = false;
                        rmj_vec3 gpos = rmj_v3(0, 0, 0);
                        rmj_f32 yval = 1.0f;
                        s->util_chosen_fn(s->util_user_data, s->handle, s->bb,
                                          s->last_utility_tag, best_s,
                                          &set_g, &gpos, &set_y, &yval);
                        if (set_g) { s->has_pending_goal = true; s->pending_goal = gpos; }
                        if (set_y) { s->has_pending_yield = true; s->pending_yield = yval; }
                    }
                }
            }
        }
    }
}

static void npc_apply_goals_range(rmj_u32 start, rmj_u32 end, void* ud, rmj_u32 worker_index) {
    (void)worker_index;
    npc_step_ctx* ctx = (npc_step_ctx*)ud;
    rmj_npc_world* w = ctx->world;
    for (rmj_u32 i = start; i < end; ++i) {
        npc_slot* s = &w->agents[i];
        if (!s->active) continue;
        if (s->has_pending_yield) {
            (void)rmj_crowd_agent_set_traffic_yield(w->crowd, s->crowd_h, s->pending_yield);
            s->has_pending_yield = false;
        }
        if (s->has_pending_goal) {
            if (rmj_result_is_ok(rmj_crowd_agent_set_goal(w->crowd, s->crowd_h, s->pending_goal))) {
                s->tick_goal_replans = 1U;
            }
            s->has_pending_goal = false;
        }
    }
}

static void npc_anim_range(rmj_u32 start, rmj_u32 end, void* ud, rmj_u32 worker_index) {
    (void)worker_index;
    npc_step_ctx* ctx = (npc_step_ctx*)ud;
    rmj_npc_world* w = ctx->world;
    for (rmj_u32 i = start; i < end; ++i) {
        npc_slot* s = &w->agents[i];
        s->tick_anim_runs = 0U;
        if (!s->active) continue;
        rmj_crowd_agent_state cst;
        if (!rmj_result_is_ok(rmj_crowd_agent_get_state(w->crowd, s->crowd_h, &cst))) continue;
        s->cached_state = cst;

        rmj_f32 spd = sqrtf(cst.velocity.x * cst.velocity.x + cst.velocity.z * cst.velocity.z);
        if (spd > 1e-3f) {
            s->forward = rmj_v3(cst.velocity.x / spd, 0.0f, cst.velocity.z / spd);
        }
        if (!s->anim_graph || cst.lod == RMJ_AI_LOD_DORMANT) continue;

        rmj_anim_lod alod = (cst.lod == RMJ_AI_LOD_FULL) ? RMJ_ANIM_LOD_FULL :
                            (cst.lod == RMJ_AI_LOD_REDUCED) ? RMJ_ANIM_LOD_REDUCED : RMJ_ANIM_LOD_MINIMAL;
        const rmj_npc_anim_params* ap = &s->anim_params;
        if (ap->speed)      (void)rmj_anim_graph_set_float(s->anim_graph, ap->speed, spd);
        if (ap->dir_x)      (void)rmj_anim_graph_set_float(s->anim_graph, ap->dir_x, s->forward.x);
        if (ap->dir_z)      (void)rmj_anim_graph_set_float(s->anim_graph, ap->dir_z, s->forward.z);
        if (ap->is_moving)  (void)rmj_anim_graph_set_bool(s->anim_graph, ap->is_moving, spd > ap->moving_threshold);
        if (ap->has_threat) (void)rmj_anim_graph_set_bool(s->anim_graph, ap->has_threat,
                                                          rmj_ai_perception_get_best_threat(s->perc, NULL));

        rmj_anim_event_fired evts[NPC_MAX_ANIM_EVTS];
        rmj_anim_graph_eval_out info;
        bool want_skin = (alod == RMJ_ANIM_LOD_FULL) && ap->compute_skin;
        if (rmj_result_is_ok(rmj_anim_graph_update_and_eval(
                s->anim_graph, ctx->dt, alod, want_skin,
                evts, NPC_MAX_ANIM_EVTS,
                w->anim_event_cb, w->anim_event_user_data, &info))) {
            s->last_anim_state = info.active_state;
            s->last_anim_lod = info.executed_lod;
            s->tick_anim_runs = 1U;
        }
    }
}

rmj_result rmj_npc_world_step(rmj_npc_world* world,
                              const rmj_ai_stimulus* stimuli,
                              rmj_u32 stimulus_count,
                              const rmj_crowd_lod_anchor* anchors,
                              rmj_u32 anchor_count,
                              rmj_f32 dt) {
    if (!world || !isfinite(dt) || dt < 0.0f) return RMJ_ERR_INVALID_ARG;
    if (world->in_step) return RMJ_ERR_INVALID_STATE;
    if (stimulus_count > 0U && !stimuli) return RMJ_ERR_INVALID_ARG;
    if (anchor_count > 0U && !anchors) return RMJ_ERR_INVALID_ARG;

    world->in_step = true;
    rmj_u32 bsz = compute_batch_size(world, world->max_agents);
    rmj_crowd_parallel_for_fn par_fn = world->js ? npc_jobs_par_for : NULL;
    void* par_ctx = world->js;

    /* Zero-dt pass updates LOD classification without advancing brains or motion */
    rmj_result r = rmj_crowd_update_parallel(world->crowd, anchors, anchor_count, 0.0f, par_fn, par_ctx, bsz);
    if (!rmj_result_is_ok(r)) { world->in_step = false; return r; }

    /* Select which NPCs run brain updates this tick according to Simulation LOD */
    for (rmj_u32 i = 0U; i < world->max_agents; ++i) {
        npc_slot* s = &world->agents[i];
        s->run_brain_this_tick = false;
        s->brain_dt = 0.0f;
        if (dt == 0.0f) {
            s->tick_brain_runs = 0U;
            s->tick_bt_runs = 0U;
            s->tick_util_runs = 0U;
            s->tick_anim_runs = 0U;
            s->tick_goal_replans = 0U;
        }
        if (!s->active) continue;
        if (!rmj_result_is_ok(rmj_crowd_agent_get_state(world->crowd, s->crowd_h, &s->cached_state))) continue;
        if (s->cached_state.lod == RMJ_AI_LOD_FULL) {
            if (dt > 0.0f) { s->run_brain_this_tick = true; s->brain_dt = dt; }
        } else if (s->cached_state.lod == RMJ_AI_LOD_REDUCED && dt > 0.0f) {
            s->decision_accum += dt;
            if (s->decision_accum >= world->lod.reduced_decision_interval) {
                s->run_brain_this_tick = true;
                s->brain_dt = s->decision_accum;
                s->decision_accum = 0.0f;
            }
        }
    }

    npc_step_ctx sctx = { world, stimuli, stimulus_count, dt };
    if (dt > 0.0f) {
        /* 1. Autonomous brain pipeline (parallel when opted-in and job_system attached) */
        if (world->js && world->parallel_callbacks) {
            r = npc_jobs_par_for(world->js, world->max_agents, bsz, npc_brain_range, &sctx);
        } else {
            npc_brain_range(0U, world->max_agents, &sctx, 0U);
            r = RMJ_OK;
        }
        if (!rmj_result_is_ok(r)) { world->in_step = false; return r; }

        /* 2. Apply pending NavMesh goals & traffic yields in parallel (disjoint per agent, const navmesh) */
        if (world->js) {
            r = npc_jobs_par_for(world->js, world->max_agents, bsz, npc_apply_goals_range, &sctx);
        } else {
            npc_apply_goals_range(0U, world->max_agents, &sctx, 0U);
            r = RMJ_OK;
        }
        if (!rmj_result_is_ok(r)) { world->in_step = false; return r; }

        /* 3. Parallel deterministic Jacobi crowd steering, integration & wall-safe overlap relaxation */
        r = rmj_crowd_update_parallel(world->crowd, anchors, anchor_count, dt, par_fn, par_ctx, bsz);
        if (!rmj_result_is_ok(r)) { world->in_step = false; return r; }

        /* 4. Parallel LOD-matched Animation Graph evaluation (skipped in DORMANT) */
        if (world->js && (world->parallel_callbacks || !world->anim_event_cb)) {
            r = npc_jobs_par_for(world->js, world->max_agents, bsz, npc_anim_range, &sctx);
        } else {
            npc_anim_range(0U, world->max_agents, &sctx, 0U);
            r = RMJ_OK;
        }
        if (!rmj_result_is_ok(r)) { world->in_step = false; return r; }
    }

    /* Aggregate telemetry & exact memory footprint */
    memset(&world->stats, 0, sizeof(world->stats));
    rmj_crowd_get_stats(world->crowd, &world->stats.crowd);
    world->stats.live_agents = world->stats.crowd.live_agents;
    memcpy(world->stats.count_by_lod, world->stats.crowd.count_by_lod, sizeof(world->stats.count_by_lod));
    rmj_usize mem = sizeof(*world) + sizeof(npc_slot) * (rmj_usize)world->max_agents +
                    world->stats.crowd.memory_bytes;
    for (rmj_u32 i = 0U; i < world->max_agents; ++i) {
        const npc_slot* s = &world->agents[i];
        if (!s->active) continue;
        world->stats.brain_updates += s->tick_brain_runs;
        world->stats.bt_ticks      += s->tick_bt_runs;
        world->stats.utility_evals += s->tick_util_runs;
        world->stats.anim_evals    += s->tick_anim_runs;
        world->stats.goal_replans  += s->tick_goal_replans;
        mem += rmj_ai_bb_memory_bytes(s->bb);
        mem += rmj_ai_perception_memory_bytes(s->perc);
        if (s->bt_inst)    mem += rmj_ai_bt_instance_memory_bytes(s->bt_inst);
        if (s->anim_graph) mem += rmj_anim_graph_memory_bytes(s->anim_graph);
    }
    world->stats.total_memory_bytes = mem;
    world->in_step = false;
    return RMJ_OK;
}

void rmj_npc_world_get_stats(const rmj_npc_world* world, rmj_npc_world_stats* out_stats) {
    if (!world || !out_stats) return;
    *out_stats = world->stats;
}
