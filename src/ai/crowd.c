#include "ramanuj/ai/crowd.h"

#include <float.h>
#include <math.h>
#include <string.h>

typedef struct crowd_agent_slot {
    bool                 active;
    rmj_crowd_agent_h    handle;
    rmj_vec3             pos;
    rmj_vec3             vel;
    rmj_vec3             next_vel;
    rmj_vec3             overlap_disp;
    bool                 had_overlap;
    rmj_u64              last_neighbor_checks;
    rmj_vec3             goal_pos;
    bool                 has_goal;
    bool                 at_goal;
    rmj_f32              radius;
    rmj_f32              max_speed;
    rmj_f32              max_accel;
    rmj_f32              neighbor_dist;
    rmj_f32              separation_weight;
    rmj_f32              avoidance_horizon;
    rmj_f32              traffic_yield;
    rmj_nav_query_filter nav_filter;
    rmj_u32              group_id;
    rmj_u32              user_tag;
    void*                user_data;
    rmj_ai_lod           lod;
    bool                 lod_locked;
    rmj_f32              decision_accum;
    rmj_f32              macro_accum;
    rmj_u32              wp_count;
    rmj_u32              wp_index;
    bool                 path_truncated;
    bool                 offmesh_active;
    rmj_u32              offmesh_tag;
    rmj_vec3             offmesh_start;
    rmj_vec3             offmesh_end;
    rmj_f32              offmesh_t;
    rmj_u32              spatial_next;
    rmj_i32              cell_x;
    rmj_i32              cell_z;
} crowd_agent_slot;

struct rmj_crowd {
    const rmj_allocator*  alloc;
    const rmj_navmesh*    navmesh;
    rmj_u32               max_agents;
    rmj_u32               max_wp;
    rmj_u32               max_avoid_neighbors;
    rmj_f32               cell_size;
    rmj_crowd_lod_config  lod;
    rmj_crowd_decision_fn decision_fn;
    void*                 decision_user_data;
    bool                  in_update;
    rmj_handle_pool       handles;
    crowd_agent_slot*     agents;
    rmj_nav_waypoint*     wp_pool;     /* max_agents * max_wp contiguous storage */
    rmj_u32*              hash_heads;  /* Power-of-two spatial hash bucket heads */
    rmj_u32               hash_cap;
    rmj_crowd_stats       stats;
};

static bool crowd_v3_finite(rmj_vec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static bool crowd_v3_safe(rmj_vec3 v) {
    return crowd_v3_finite(v) &&
           fabsf(v.x) <= RMJ_NAV_MAX_WORLD_COORD &&
           fabsf(v.y) <= RMJ_NAV_MAX_WORLD_COORD &&
           fabsf(v.z) <= RMJ_NAV_MAX_WORLD_COORD;
}

static rmj_u32 crowd_next_pow2(rmj_u32 x) {
    rmj_u32 p = 32U;
    while (p < x && p < (1U << 30U)) p <<= 1U;
    return p;
}

static rmj_u32 hash_cell(rmj_i32 cx, rmj_i32 cz, rmj_u32 mask) {
    rmj_u32 h = ((rmj_u32)cx * 73856093U) ^ ((rmj_u32)cz * 19349663U);
    return h & mask;
}

static rmj_i32 floor_cell(rmj_f32 x, rmj_f32 cell_size) {
    rmj_f64 q = floor((rmj_f64)x / (rmj_f64)cell_size);
    if (q < -2147483600.0) return -2147483600;
    if (q >  2147483600.0) return  2147483600;
    return (rmj_i32)q;
}

static rmj_vec3 xz_clamp_len(rmj_vec3 v, rmj_f32 max_len) {
    rmj_f32 l2 = v.x * v.x + v.z * v.z;
    if (l2 > max_len * max_len && l2 > 1e-12f) {
        rmj_f32 s = max_len / sqrtf(l2);
        return rmj_v3(v.x * s, 0.0f, v.z * s);
    }
    return rmj_v3(v.x, 0.0f, v.z);
}

static rmj_f32 xz_len(rmj_vec3 v) {
    return sqrtf(v.x * v.x + v.z * v.z);
}

static rmj_nav_waypoint* agent_wps(rmj_crowd* c, rmj_u32 idx) {
    return &c->wp_pool[(rmj_usize)idx * (rmj_usize)c->max_wp];
}

void rmj_crowd_destroy(rmj_crowd* crowd) {
    if (!crowd) return;
    const rmj_allocator* a = crowd->alloc;
    if (crowd->agents) {
        rmj_free_aligned(a, crowd->agents, sizeof(crowd_agent_slot) * (rmj_usize)crowd->max_agents,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    }
    if (crowd->wp_pool) {
        rmj_free_aligned(a, crowd->wp_pool,
                         sizeof(rmj_nav_waypoint) * (rmj_usize)crowd->max_agents * (rmj_usize)crowd->max_wp,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    }
    if (crowd->hash_heads) {
        rmj_free_aligned(a, crowd->hash_heads, sizeof(rmj_u32) * (rmj_usize)crowd->hash_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    }
    rmj_handle_pool_destroy(&crowd->handles);
    rmj_free_aligned(a, crowd, sizeof(*crowd), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
}

rmj_result rmj_crowd_create(const rmj_crowd_desc* desc, rmj_crowd** out_crowd) {
    if (!desc || !out_crowd || desc->struct_size < sizeof(rmj_crowd_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_crowd = NULL;
    if (!isfinite(desc->spatial_cell_size) || desc->spatial_cell_size < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_u32 max_a = desc->max_agents ? desc->max_agents : 256U;
    rmj_u32 max_w = desc->max_path_waypoints ? desc->max_path_waypoints : 32U;
    rmj_u32 max_nb = desc->max_avoid_neighbors ? desc->max_avoid_neighbors : 16U;
    if (max_nb < 4U) max_nb = 4U;
    if (max_nb > RMJ_CROWD_MAX_AVOID_NEIGHBORS) max_nb = RMJ_CROWD_MAX_AVOID_NEIGHBORS;
    if (max_a > (1U << 20U) || max_w > 1024U) return RMJ_ERR_CAPACITY;
    rmj_u32 hcap = crowd_next_pow2(max_a * 2U);

    rmj_f32 cell_sz = (desc->spatial_cell_size > 0.0f) ? desc->spatial_cell_size : 4.0f;
    if (cell_sz < 0.1f) return RMJ_ERR_INVALID_ARG;

    rmj_crowd_lod_config lc = desc->lod;
    if (!isfinite(lc.dist_reduced) || lc.dist_reduced < 0.0f ||
        !isfinite(lc.dist_macro) || lc.dist_macro < 0.0f ||
        !isfinite(lc.dist_dormant) || lc.dist_dormant < 0.0f ||
        !isfinite(lc.hysteresis) || lc.hysteresis < 0.0f ||
        !isfinite(lc.reduced_decision_interval) || lc.reduced_decision_interval < 0.0f ||
        !isfinite(lc.macro_update_interval) || lc.macro_update_interval < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (lc.dist_reduced <= 0.0f) lc.dist_reduced = 40.0f;
    if (lc.dist_macro <= 0.0f) lc.dist_macro = 120.0f;
    if (lc.dist_dormant <= 0.0f) lc.dist_dormant = 300.0f;
    if (lc.hysteresis <= 0.0f) lc.hysteresis = 5.0f;
    if (lc.reduced_decision_interval <= 0.0f) lc.reduced_decision_interval = 0.25f;
    if (lc.macro_update_interval <= 0.0f) lc.macro_update_interval = 1.0f;
    if (lc.dist_macro < lc.dist_reduced || lc.dist_dormant < lc.dist_macro) {
        return RMJ_ERR_INVALID_ARG;
    }

    rmj_usize ab = 0U, wb = 0U, hb = 0U, wp_total = 0U;
    if (!rmj_mul_size_checked((rmj_usize)max_a, sizeof(crowd_agent_slot), &ab) ||
        !rmj_mul_size_checked((rmj_usize)max_a, (rmj_usize)max_w, &wp_total) ||
        !rmj_mul_size_checked(wp_total, sizeof(rmj_nav_waypoint), &wb) ||
        !rmj_mul_size_checked((rmj_usize)hcap, sizeof(rmj_u32), &hb)) {
        return RMJ_ERR_CAPACITY;
    }

    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_crowd* c = (rmj_crowd*)rmj_alloc_aligned(a, sizeof(*c), _Alignof(rmj_crowd),
                                                 RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    if (!c) return RMJ_ERR_OUT_OF_MEMORY;
    memset(c, 0, sizeof(*c));
    c->alloc = a;
    c->navmesh = desc->navmesh;
    c->max_agents = max_a;
    c->max_wp = max_w;
    c->max_avoid_neighbors = max_nb;
    c->cell_size = cell_sz;
    c->lod = lc;
    c->decision_fn = desc->decision_fn;
    c->decision_user_data = desc->decision_user_data;
    c->hash_cap = hcap;

    c->agents = (crowd_agent_slot*)rmj_alloc_aligned(a, ab, _Alignof(crowd_agent_slot),
                                                     RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    c->wp_pool = (rmj_nav_waypoint*)rmj_alloc_aligned(a, wb, _Alignof(rmj_nav_waypoint),
                                                      RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    c->hash_heads = (rmj_u32*)rmj_alloc_aligned(a, hb, _Alignof(rmj_u32),
                                                RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    if (!c->agents || !c->wp_pool || !c->hash_heads) {
        rmj_crowd_destroy(c);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(c->agents, 0, ab);
    memset(c->wp_pool, 0, wb);

    rmj_handle_pool_desc hpd = RMJ_DESC_INIT(rmj_handle_pool_desc);
    hpd.alloc = a; hpd.initial_capacity = max_a; hpd.tag = RMJ_MEM_AI;
    rmj_result hr = rmj_handle_pool_init(&c->handles, &hpd);
    if (!rmj_result_is_ok(hr)) { rmj_crowd_destroy(c); return hr; }

    c->stats.memory_bytes = sizeof(*c) + ab + wb + hb;
    *out_crowd = c;
    return RMJ_OK;
}

rmj_result rmj_crowd_agent_add(rmj_crowd* crowd, const rmj_crowd_agent_desc* desc, rmj_crowd_agent_h* out_agent) {
    if (!crowd || !desc || !out_agent || !crowd_v3_safe(desc->position)) return RMJ_ERR_INVALID_ARG;
    if (crowd->in_update) return RMJ_ERR_INVALID_STATE;
    if (!isfinite(desc->radius) || desc->radius < 0.0f ||
        !isfinite(desc->max_speed) || desc->max_speed < 0.0f ||
        !isfinite(desc->max_accel) || desc->max_accel < 0.0f ||
        !isfinite(desc->neighbor_dist) || desc->neighbor_dist < 0.0f ||
        !isfinite(desc->separation_weight) || desc->separation_weight < 0.0f ||
        !isfinite(desc->avoidance_time_horizon) || desc->avoidance_time_horizon < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_agent = RMJ_CROWD_AGENT_INVALID;

    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&crowd->handles, &h);
    if (!rmj_result_is_ok(r) || h.index >= crowd->max_agents) {
        if (rmj_result_is_ok(r)) (void)rmj_handle_pool_free(&crowd->handles, h);
        return rmj_result_is_ok(r) ? RMJ_ERR_CAPACITY : r;
    }

    crowd_agent_slot* s = &crowd->agents[h.index];
    memset(s, 0, sizeof(*s));
    s->active = true;
    s->handle.handle = h;
    s->pos = desc->position;
    s->radius = (desc->radius > 0.0f) ? desc->radius : 0.4f;
    s->max_speed = (desc->max_speed > 0.0f) ? desc->max_speed : 3.5f;
    s->max_accel = (desc->max_accel > 0.0f) ? desc->max_accel : 12.0f;
    s->neighbor_dist = (desc->neighbor_dist > 0.0f) ? desc->neighbor_dist : 6.0f;
    s->separation_weight = (desc->separation_weight > 0.0f) ? desc->separation_weight : 1.5f;
    s->avoidance_horizon = (desc->avoidance_time_horizon > 0.0f) ? desc->avoidance_time_horizon : 1.8f;
    s->traffic_yield = 1.0f;
    s->nav_filter = desc->nav_filter;
    s->group_id = desc->group_id;
    s->user_tag = desc->user_tag;
    s->user_data = desc->user_data;
    s->lod = RMJ_AI_LOD_FULL;
    s->spatial_next = UINT32_MAX;

    out_agent->handle = h;
    return RMJ_OK;
}

static rmj_result get_agent_mut(rmj_crowd* c, rmj_crowd_agent_h h, crowd_agent_slot** out_s) {
    if (!c) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&c->handles, h.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    *out_s = &c->agents[h.handle.index];
    return RMJ_OK;
}

rmj_result rmj_crowd_agent_remove(rmj_crowd* crowd, rmj_crowd_agent_h agent) {
    if (!crowd) return RMJ_ERR_INVALID_ARG;
    if (crowd->in_update) return RMJ_ERR_INVALID_STATE;
    crowd_agent_slot* s = NULL;
    rmj_result r = get_agent_mut(crowd, agent, &s);
    if (!rmj_result_is_ok(r)) return r;
    s->active = false;
    return rmj_handle_pool_free(&crowd->handles, agent.handle);
}

static rmj_result set_agent_goal_internal(rmj_crowd* crowd, rmj_u32 idx, rmj_vec3 goal_pos) {
    crowd_agent_slot* s = &crowd->agents[idx];
    rmj_nav_waypoint* wps = agent_wps(crowd, idx);

    if (crowd->navmesh) {
        rmj_nav_waypoint stack_wps[64];
        rmj_nav_waypoint* tmp_wps = stack_wps;
        bool heap_wps = false;
        if (crowd->max_wp > 64U) {
            tmp_wps = (rmj_nav_waypoint*)rmj_alloc_aligned(
                crowd->alloc, sizeof(rmj_nav_waypoint) * (rmj_usize)crowd->max_wp,
                _Alignof(rmj_nav_waypoint), RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
            if (!tmp_wps) return RMJ_ERR_OUT_OF_MEMORY;
            heap_wps = true;
        }
        rmj_u32 count = 0U;
        rmj_result pr = rmj_navmesh_find_path(crowd->navmesh, s->pos, goal_pos, &s->nav_filter,
                                              tmp_wps, crowd->max_wp, &count, NULL);
        if (!rmj_result_is_ok(pr) && pr != RMJ_ERR_CAPACITY) {
            if (heap_wps) {
                rmj_free_aligned(crowd->alloc, tmp_wps, sizeof(rmj_nav_waypoint) * (rmj_usize)crowd->max_wp,
                                 RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
            }
            return pr;
        }
        if (count == 0U) {
            if (heap_wps) {
                rmj_free_aligned(crowd->alloc, tmp_wps, sizeof(rmj_nav_waypoint) * (rmj_usize)crowd->max_wp,
                                 RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
            }
            return RMJ_ERR_NOT_FOUND;
        }
        memcpy(wps, tmp_wps, sizeof(rmj_nav_waypoint) * (rmj_usize)count);
        if (heap_wps) {
            rmj_free_aligned(crowd->alloc, tmp_wps, sizeof(rmj_nav_waypoint) * (rmj_usize)crowd->max_wp,
                             RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
        }
        s->wp_count = count;
        s->wp_index = (count > 1U && !wps[0].is_offmesh_start &&
                       xz_len(rmj_v3_sub(wps[0].pos, s->pos)) < s->radius * 0.5f) ? 1U : 0U;
        s->goal_pos = (pr == RMJ_OK) ? wps[count - 1U].pos : goal_pos;
        s->path_truncated = (pr == RMJ_ERR_CAPACITY);
        s->offmesh_active = false;
        s->at_goal = false;
    } else {
        s->wp_count = 0U;
        s->wp_index = 0U;
        s->path_truncated = false;
        s->offmesh_active = false;
        s->at_goal = false;
        wps[0] = (rmj_nav_waypoint){ goal_pos, RMJ_NAV_NO_POLY, false, false, 0U };
        s->wp_count = 1U;
        s->wp_index = 0U;
        s->goal_pos = goal_pos;
    }
    s->has_goal = true;
    return RMJ_OK;
}

rmj_result rmj_crowd_agent_set_goal(rmj_crowd* crowd, rmj_crowd_agent_h agent, rmj_vec3 goal_pos) {
    if (!crowd_v3_safe(goal_pos)) return RMJ_ERR_INVALID_ARG;
    crowd_agent_slot* s = NULL;
    rmj_result r = get_agent_mut(crowd, agent, &s);
    if (!rmj_result_is_ok(r)) return r;
    return set_agent_goal_internal(crowd, agent.handle.index, goal_pos);
}

rmj_result rmj_crowd_agent_clear_goal(rmj_crowd* crowd, rmj_crowd_agent_h agent) {
    if (!crowd) return RMJ_ERR_INVALID_ARG;
    if (crowd->in_update) return RMJ_ERR_INVALID_STATE;
    crowd_agent_slot* s = NULL;
    rmj_result r = get_agent_mut(crowd, agent, &s);
    if (!rmj_result_is_ok(r)) return r;
    s->has_goal = false;
    s->at_goal = false;
    s->path_truncated = false;
    s->wp_count = 0U;
    s->wp_index = 0U;
    s->offmesh_active = false;
    s->vel = rmj_v3(0.0f, 0.0f, 0.0f);
    return RMJ_OK;
}

rmj_result rmj_crowd_agent_set_traffic_yield(rmj_crowd* crowd, rmj_crowd_agent_h agent, rmj_f32 yield_factor) {
    if (!isfinite(yield_factor) || yield_factor < 0.0f || yield_factor > 1.0f) return RMJ_ERR_INVALID_ARG;
    crowd_agent_slot* s = NULL;
    rmj_result r = get_agent_mut(crowd, agent, &s);
    if (!rmj_result_is_ok(r)) return r;
    s->traffic_yield = yield_factor;
    return RMJ_OK;
}

rmj_result rmj_crowd_agent_set_lod_override(rmj_crowd* crowd, rmj_crowd_agent_h agent,
                                            rmj_ai_lod lod, bool lock) {
    if (!crowd || (rmj_u32)lod >= RMJ_AI_LOD_COUNT) return RMJ_ERR_INVALID_ARG;
    if (crowd->in_update) return RMJ_ERR_INVALID_STATE;
    crowd_agent_slot* s = NULL;
    rmj_result r = get_agent_mut(crowd, agent, &s);
    if (!rmj_result_is_ok(r)) return r;
    s->lod = lod;
    s->lod_locked = lock;
    if (lod == RMJ_AI_LOD_DORMANT) {
        s->vel = rmj_v3(0.0f, 0.0f, 0.0f);
    }
    return RMJ_OK;
}

rmj_result rmj_crowd_agent_get_state(const rmj_crowd* crowd, rmj_crowd_agent_h agent,
                                     rmj_crowd_agent_state* out_state) {
    if (!crowd || !out_state) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&crowd->handles, agent.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    const crowd_agent_slot* s = &crowd->agents[agent.handle.index];
    memset(out_state, 0, sizeof(*out_state));
    out_state->position = s->pos;
    out_state->velocity = s->vel;
    out_state->goal_pos = s->goal_pos;
    out_state->has_goal = s->has_goal;
    out_state->at_goal = s->at_goal;
    out_state->offmesh_active = s->offmesh_active;
    out_state->offmesh_tag = s->offmesh_tag;
    out_state->group_id = s->group_id;
    out_state->user_tag = s->user_tag;
    out_state->lod = s->lod;
    out_state->remaining_waypoints = (s->has_goal && s->wp_index < s->wp_count) ? (s->wp_count - s->wp_index) : 0U;
    out_state->traffic_yield_factor = s->traffic_yield;
    out_state->user_data = s->user_data;
    return RMJ_OK;
}

static rmj_ai_lod eval_lod_with_hysteresis(const rmj_crowd_lod_config* cfg,
                                           rmj_ai_lod cur, rmj_f32 min_dist) {
    rmj_f32 h = cfg->hysteresis;
    rmj_ai_lod next = cur;
    while (next < RMJ_AI_LOD_DORMANT) {
        rmj_f32 thr = (next == RMJ_AI_LOD_FULL) ? cfg->dist_reduced :
                      (next == RMJ_AI_LOD_REDUCED) ? cfg->dist_macro : cfg->dist_dormant;
        if (min_dist > thr) next = (rmj_ai_lod)((rmj_u32)next + 1U);
        else break;
    }
    while (next > RMJ_AI_LOD_FULL) {
        rmj_f32 thr = (next == RMJ_AI_LOD_DORMANT) ? cfg->dist_dormant :
                      (next == RMJ_AI_LOD_MACRO) ? cfg->dist_macro : cfg->dist_reduced;
        rmj_f32 back = (thr > h) ? (thr - h) : 0.0f;
        if (min_dist <= back) next = (rmj_ai_lod)((rmj_u32)next - 1U);
        else break;
    }
    return next;
}

static rmj_vec3 compute_preferred_vel(rmj_crowd* c, rmj_u32 idx) {
    crowd_agent_slot* s = &c->agents[idx];
    if (!s->has_goal || s->at_goal || s->wp_index >= s->wp_count || s->offmesh_active) {
        return rmj_v3(0.0f, 0.0f, 0.0f);
    }
    rmj_nav_waypoint* wps = agent_wps(c, idx);
    rmj_vec3 target = wps[s->wp_index].pos;
    rmj_vec3 to_t = rmj_v3_sub(target, s->pos);
    rmj_f32 dist = xz_len(to_t);
    rmj_f32 arrive = (s->radius > 0.25f) ? s->radius : 0.25f;

    while (dist < arrive && s->wp_index < s->wp_count) {
        if (wps[s->wp_index].is_offmesh_start && (s->wp_index + 1U) < s->wp_count &&
            wps[s->wp_index + 1U].is_offmesh_end) {
            s->offmesh_active = true;
            s->offmesh_tag = wps[s->wp_index].link_user_tag;
            s->offmesh_start = s->pos;
            s->offmesh_end = wps[s->wp_index + 1U].pos;
            s->offmesh_t = 0.0f;
            s->wp_index += 2U;
            return rmj_v3(0.0f, 0.0f, 0.0f);
        }
        s->wp_index++;
        if (s->wp_index >= s->wp_count) {
            s->at_goal = true;
            return rmj_v3(0.0f, 0.0f, 0.0f);
        }
        target = wps[s->wp_index].pos;
        to_t = rmj_v3_sub(target, s->pos);
        dist = xz_len(to_t);
    }

    rmj_f32 spd = s->max_speed * s->traffic_yield;
    bool final_wp = (s->wp_index + 1U >= s->wp_count);
    rmj_f32 slow_r = s->radius * 2.5f;
    if (final_wp && dist < slow_r && slow_r > 1e-4f) {
        spd *= (dist / slow_r);
    }
    if (dist < 1e-5f) return rmj_v3(0.0f, 0.0f, 0.0f);
    return rmj_v3(to_t.x / dist * spd, 0.0f, to_t.z / dist * spd);
}

static rmj_f32 time_to_collision_xz(rmj_vec3 rel_pos, rmj_vec3 rel_vel, rmj_f32 sum_r, rmj_f32 max_t) {
    rmj_f32 a = rel_vel.x * rel_vel.x + rel_vel.z * rel_vel.z;
    rmj_f32 c = (rel_pos.x * rel_pos.x + rel_pos.z * rel_pos.z) - sum_r * sum_r;
    if (c <= 0.0f) return 0.0f;
    if (a < 1e-6f) return FLT_MAX;
    rmj_f32 b = rel_pos.x * rel_vel.x + rel_pos.z * rel_vel.z;
    if (b >= 0.0f) return FLT_MAX;
    rmj_f32 disc = b * b - a * c;
    if (disc < 0.0f) return FLT_MAX;
    rmj_f32 t = (-b - sqrtf(disc)) / a;
    if (t < 0.0f || t > max_t) return FLT_MAX;
    return t;
}

static rmj_vec3 compute_avoidance_vel(const rmj_crowd* c, rmj_u32 idx, rmj_vec3 v_pref,
                                      bool full_vo, rmj_u64* out_checks) {
    const crowd_agent_slot* s = &c->agents[idx];
    rmj_f32 q_rad = s->neighbor_dist;
    rmj_i32 cx0 = floor_cell(s->pos.x - q_rad, c->cell_size);
    rmj_i32 cx1 = floor_cell(s->pos.x + q_rad, c->cell_size);
    rmj_i32 cz0 = floor_cell(s->pos.z - q_rad, c->cell_size);
    rmj_i32 cz1 = floor_cell(s->pos.z + q_rad, c->cell_size);
    rmj_u32 mask = c->hash_cap - 1U;
    rmj_u32 max_nb = c->max_avoid_neighbors;

    rmj_u32 nbs[RMJ_CROWD_MAX_AVOID_NEIGHBORS];
    rmj_f32 nb_d2[RMJ_CROWD_MAX_AVOID_NEIGHBORS];
    rmj_u32 nb_cnt = 0U;
    rmj_u64 checks = 0U;
    rmj_vec3 sep_force = rmj_v3(0.0f, 0.0f, 0.0f);
    rmj_f32 q_rad2 = q_rad * q_rad;

    for (rmj_i32 cz = cz0; cz <= cz1; ++cz) {
        for (rmj_i32 cx = cx0; cx <= cx1; ++cx) {
            rmj_u32 bi = hash_cell(cx, cz, mask);
            for (rmj_u32 ni = c->hash_heads[bi]; ni != UINT32_MAX; ni = c->agents[ni].spatial_next) {
                if (ni == idx) continue;
                const crowd_agent_slot* nb = &c->agents[ni];
                if (nb->cell_x != cx || nb->cell_z != cz) continue;
                rmj_f32 dx = s->pos.x - nb->pos.x;
                rmj_f32 dz = s->pos.z - nb->pos.z;
                rmj_f32 d2 = dx * dx + dz * dz;
                if (d2 > q_rad2) continue;
                checks++;

                rmj_f32 sum_r = s->radius + nb->radius;
                rmj_f32 sep_r = sum_r + 0.35f;
                if (d2 < sep_r * sep_r) {
                    rmj_f32 d = sqrtf(d2);
                    rmj_f32 nx, nz;
                    if (d > 1e-4f) {
                        nx = dx / d; nz = dz / d;
                    } else {
                        rmj_f32 ang = (rmj_f32)((idx * 131U + ni * 17U) & 255U) * (RMJ_TAU / 256.0f);
                        nx = cosf(ang); nz = sinf(ang);
                    }
                    rmj_f32 push = (sep_r - d) / sep_r;
                    sep_force.x += nx * push * s->separation_weight * s->max_speed;
                    sep_force.z += nz * push * s->separation_weight * s->max_speed;
                }

                if (full_vo) {
                    if (nb_cnt < max_nb) {
                        nbs[nb_cnt] = ni; nb_d2[nb_cnt] = d2; nb_cnt++;
                    } else {
                        rmj_u32 worst = 0U;
                        for (rmj_u32 k = 1U; k < max_nb; ++k) {
                            if (nb_d2[k] > nb_d2[worst] || (nb_d2[k] == nb_d2[worst] && nbs[k] > nbs[worst])) {
                                worst = k;
                            }
                        }
                        if (d2 < nb_d2[worst] || (d2 == nb_d2[worst] && ni < nbs[worst])) {
                            nbs[worst] = ni; nb_d2[worst] = d2;
                        }
                    }
                }
            }
        }
    }
    *out_checks = checks;

    rmj_vec3 desired = xz_clamp_len(rmj_v3_add(v_pref, sep_force), s->max_speed * s->traffic_yield);
    if (!full_vo || nb_cnt == 0U || xz_len(v_pref) < 1e-3f) {
        return desired;
    }

    rmj_f32 pref_ang = atan2f(v_pref.z, v_pref.x);
    rmj_f32 base_spd = xz_len(v_pref);
    rmj_f32 best_cost = FLT_MAX;
    rmj_vec3 best_v = desired;
    static const rmj_f32 k_angles[] = {
        0.0f, 0.25f, -0.25f, 0.55f, -0.55f, 0.90f, -0.90f, 1.35f, -1.35f, 1.90f, -1.90f
    };
    static const rmj_f32 k_scales[] = { 1.0f, 0.55f, 0.15f };
    rmj_u32 n_ang = (rmj_u32)(sizeof(k_angles) / sizeof(k_angles[0]));
    rmj_u32 n_scl = (rmj_u32)(sizeof(k_scales) / sizeof(k_scales[0]));

    for (rmj_u32 si = 0U; si < n_scl; ++si) {
        rmj_f32 spd = base_spd * k_scales[si];
        for (rmj_u32 ai = 0U; ai < n_ang; ++ai) {
            rmj_f32 ang = pref_ang + k_angles[ai];
            rmj_vec3 cand = rmj_v3(cosf(ang) * spd, 0.0f, sinf(ang) * spd);
            rmj_f32 goal_err = xz_len(rmj_v3_sub(cand, desired));
            rmj_f32 side_bias = (k_angles[ai] > 0.0f) ? 0.0f : 0.02f;
            rmj_f32 min_ttc = FLT_MAX;
            for (rmj_u32 k = 0U; k < nb_cnt; ++k) {
                const crowd_agent_slot* nb = &c->agents[nbs[k]];
                rmj_vec3 rel_pos = rmj_v3_sub(nb->pos, s->pos);
                rmj_vec3 rel_vel = rmj_v3_sub(cand, nb->vel);
                rmj_f32 ttc = time_to_collision_xz(rel_pos, rel_vel, s->radius + nb->radius + 0.12f,
                                                   s->avoidance_horizon);
                if (ttc < min_ttc) min_ttc = ttc;
            }
            rmj_f32 col_pen = (min_ttc < FLT_MAX) ? (4.0f * s->max_speed / (min_ttc + 0.12f)) : 0.0f;
            rmj_f32 cost = goal_err + side_bias + col_pen;
            if (cost < best_cost) {
                best_cost = cost;
                best_v = cand;
            }
        }
    }
    return best_v;
}

typedef struct crowd_task_ctx {
    rmj_crowd* crowd;
    rmj_f32    dt;
} crowd_task_ctx;

static rmj_result run_range(rmj_crowd* crowd, rmj_crowd_parallel_for_fn par_fn, void* par_ctx,
                            rmj_u32 batch_size, rmj_crowd_range_fn fn, void* task_ctx) {
    rmj_u32 count = crowd->max_agents;
    if (count == 0U) return RMJ_OK;
    if (par_fn) {
        rmj_u32 bsz = batch_size ? batch_size : 32U;
        return par_fn(par_ctx, count, bsz, fn, task_ctx);
    }
    fn(0U, count, task_ctx, 0U);
    return RMJ_OK;
}

static void rebuild_spatial_hash(rmj_crowd* crowd) {
    for (rmj_u32 i = 0U; i < crowd->hash_cap; ++i) crowd->hash_heads[i] = UINT32_MAX;
    rmj_u32 mask = crowd->hash_cap - 1U;
    for (rmj_u32 i = 0U; i < crowd->max_agents; ++i) {
        crowd_agent_slot* s = &crowd->agents[i];
        if (!s->active || s->offmesh_active || (s->lod != RMJ_AI_LOD_FULL && s->lod != RMJ_AI_LOD_REDUCED)) {
            continue;
        }
        s->cell_x = floor_cell(s->pos.x, crowd->cell_size);
        s->cell_z = floor_cell(s->pos.z, crowd->cell_size);
        rmj_u32 bi = hash_cell(s->cell_x, s->cell_z, mask);
        s->spatial_next = crowd->hash_heads[bi];
        crowd->hash_heads[bi] = i;
    }
}

/* Phase 2: Read-only neighbor/navmesh steering & MACRO progression (disjoint per agent) */
static void crowd_steer_range(rmj_u32 start, rmj_u32 end, void* ud, rmj_u32 worker_index) {
    (void)worker_index;
    crowd_task_ctx* ctx = (crowd_task_ctx*)ud;
    rmj_crowd* crowd = ctx->crowd;
    rmj_f32 dt = ctx->dt;

    for (rmj_u32 i = start; i < end; ++i) {
        crowd_agent_slot* s = &crowd->agents[i];
        s->last_neighbor_checks = 0U;
        if (!s->active || s->lod == RMJ_AI_LOD_DORMANT) continue;

        if (s->offmesh_active) {
            s->next_vel = rmj_v3(0.0f, 0.0f, 0.0f);
            continue;
        }

        if (s->has_goal && s->path_truncated && s->wp_index >= s->wp_count && crowd->navmesh) {
            (void)set_agent_goal_internal(crowd, i, s->goal_pos);
        }

        if (s->lod == RMJ_AI_LOD_MACRO) {
            s->macro_accum += dt;
            if (s->macro_accum < crowd->lod.macro_update_interval) {
                s->next_vel = s->vel;
                continue;
            }
            rmj_f32 step_dt = s->macro_accum;
            s->macro_accum = 0.0f;
            rmj_f32 spd = s->max_speed * s->traffic_yield;
            rmj_f32 budget = spd * step_dt;
            rmj_vec3 last_dir = rmj_v3(0.0f, 0.0f, 0.0f);
            rmj_nav_waypoint* wps = agent_wps(crowd, i);
            rmj_u32 macro_replans = 0U;
            while (budget > 1e-4f && s->has_goal && !s->at_goal && s->wp_index < s->wp_count) {
                if (wps[s->wp_index].is_offmesh_start && (s->wp_index + 1U) < s->wp_count &&
                    wps[s->wp_index + 1U].is_offmesh_end) {
                    rmj_f32 ld = rmj_v3_dist(s->pos, wps[s->wp_index + 1U].pos);
                    s->pos = wps[s->wp_index + 1U].pos;
                    budget = (budget > ld) ? (budget - ld) : 0.0f;
                    s->wp_index += 2U;
                    if (s->wp_index >= s->wp_count) s->at_goal = true;
                    continue;
                }
                rmj_vec3 tgt = wps[s->wp_index].pos;
                rmj_vec3 to_t = rmj_v3_sub(tgt, s->pos);
                rmj_f32 d = rmj_v3_len(to_t);
                if (budget >= d) {
                    s->pos = tgt;
                    budget -= d;
                    s->wp_index++;
                    if (s->wp_index >= s->wp_count) {
                        if (s->path_truncated && crowd->navmesh && macro_replans < 2U) {
                            macro_replans++;
                            if (!rmj_result_is_ok(set_agent_goal_internal(crowd, i, s->goal_pos))) {
                                s->at_goal = true;
                            }
                        } else {
                            s->at_goal = true;
                        }
                    }
                } else if (d > 1e-5f) {
                    last_dir = rmj_v3_scale(to_t, 1.0f / d);
                    s->pos = rmj_v3_add(s->pos, rmj_v3_scale(last_dir, budget));
                    budget = 0.0f;
                } else {
                    budget = 0.0f;
                }
            }
            s->next_vel = rmj_v3_scale(last_dir, spd);
            s->vel = s->next_vel;
            continue;
        }

        rmj_vec3 v_pref = compute_preferred_vel(crowd, i);
        if (s->at_goal && s->path_truncated && crowd->navmesh) {
            s->at_goal = false;
            if (rmj_result_is_ok(set_agent_goal_internal(crowd, i, s->goal_pos))) {
                v_pref = compute_preferred_vel(crowd, i);
            } else {
                s->at_goal = true;
            }
        }
        if (s->offmesh_active) {
            s->next_vel = rmj_v3(0.0f, 0.0f, 0.0f);
            continue;
        }
        rmj_vec3 target_vel = compute_avoidance_vel(crowd, i, v_pref, s->lod == RMJ_AI_LOD_FULL,
                                                    &s->last_neighbor_checks);
        rmj_vec3 dv = rmj_v3_sub(target_vel, s->vel);
        rmj_f32 max_dv = s->max_accel * dt;
        dv = xz_clamp_len(dv, max_dv);
        s->next_vel = xz_clamp_len(rmj_v3_add(s->vel, dv), s->max_speed);
    }
}

/* Phase 3: Integration + off-mesh + navmesh raycast wall-slide (disjoint per agent) */
static void crowd_integrate_range(rmj_u32 start, rmj_u32 end, void* ud, rmj_u32 worker_index) {
    (void)worker_index;
    crowd_task_ctx* ctx = (crowd_task_ctx*)ud;
    rmj_crowd* crowd = ctx->crowd;
    rmj_f32 dt = ctx->dt;

    for (rmj_u32 i = start; i < end; ++i) {
        crowd_agent_slot* s = &crowd->agents[i];
        if (!s->active || s->lod == RMJ_AI_LOD_DORMANT || s->lod == RMJ_AI_LOD_MACRO) continue;

        if (s->offmesh_active) {
            rmj_f32 dist = rmj_v3_dist(s->offmesh_start, s->offmesh_end);
            rmj_f32 spd = (s->max_speed * s->traffic_yield > 0.1f) ? (s->max_speed * s->traffic_yield) : 0.1f;
            rmj_f32 dur = (dist > 1e-3f) ? (dist / spd) : 0.01f;
            s->offmesh_t += dt / dur;
            if (s->offmesh_t >= 1.0f) {
                s->pos = s->offmesh_end;
                s->offmesh_active = false;
                s->offmesh_t = 0.0f;
            } else {
                s->pos = rmj_v3_lerp(s->offmesh_start, s->offmesh_end, s->offmesh_t);
            }
            s->vel = rmj_v3(0.0f, 0.0f, 0.0f);
            continue;
        }

        s->vel = s->next_vel;
        rmj_vec3 cand_pos = rmj_v3(s->pos.x + s->vel.x * dt, s->pos.y, s->pos.z + s->vel.z * dt);
        if (crowd->navmesh && xz_len(rmj_v3_sub(cand_pos, s->pos)) > 1e-5f) {
            rmj_nav_ray_hit hit;
            if (rmj_result_is_ok(rmj_navmesh_raycast(crowd->navmesh, s->pos, cand_pos, &s->nav_filter, &hit)) &&
                hit.hit) {
                rmj_f32 vn = s->vel.x * hit.normal.x + s->vel.z * hit.normal.z;
                if (vn < 0.0f) {
                    s->vel.x -= hit.normal.x * vn;
                    s->vel.z -= hit.normal.z * vn;
                }
                cand_pos = rmj_v3(hit.point.x + hit.normal.x * 0.01f, hit.point.y, hit.point.z + hit.normal.z * 0.01f);
            }
            rmj_u32 poly = RMJ_NAV_NO_POLY;
            rmj_vec3 clamped;
            if (rmj_result_is_ok(rmj_navmesh_find_nearest_poly(crowd->navmesh, cand_pos,
                                                               rmj_v3(s->radius + 0.5f, 2.0f, s->radius + 0.5f),
                                                               &s->nav_filter, &poly, &clamped))) {
                cand_pos = clamped;
            }
        }
        s->pos = cand_pos;
    }
}

/* Phase 4A: Deterministic Jacobi overlap displacement calculation (read-only neighbor positions) */
static void crowd_overlap_calc_range(rmj_u32 start, rmj_u32 end, void* ud, rmj_u32 worker_index) {
    (void)worker_index;
    crowd_task_ctx* ctx = (crowd_task_ctx*)ud;
    rmj_crowd* crowd = ctx->crowd;
    rmj_u32 mask = crowd->hash_cap - 1U;

    for (rmj_u32 i = start; i < end; ++i) {
        crowd_agent_slot* s = &crowd->agents[i];
        s->overlap_disp = rmj_v3(0.0f, 0.0f, 0.0f);
        s->had_overlap = false;
        if (!s->active || s->offmesh_active || (s->lod != RMJ_AI_LOD_FULL && s->lod != RMJ_AI_LOD_REDUCED)) {
            continue;
        }
        rmj_f32 qr = s->radius * 2.5f + 1.0f;
        rmj_i32 cx0 = floor_cell(s->pos.x - qr, crowd->cell_size);
        rmj_i32 cx1 = floor_cell(s->pos.x + qr, crowd->cell_size);
        rmj_i32 cz0 = floor_cell(s->pos.z - qr, crowd->cell_size);
        rmj_i32 cz1 = floor_cell(s->pos.z + qr, crowd->cell_size);
        rmj_f32 dx_acc = 0.0f, dz_acc = 0.0f;
        for (rmj_i32 cz = cz0; cz <= cz1; ++cz) {
            for (rmj_i32 cx = cx0; cx <= cx1; ++cx) {
                rmj_u32 bi = hash_cell(cx, cz, mask);
                for (rmj_u32 ni = crowd->hash_heads[bi]; ni != UINT32_MAX; ni = crowd->agents[ni].spatial_next) {
                    if (ni == i) continue;
                    const crowd_agent_slot* b = &crowd->agents[ni];
                    if (b->offmesh_active || b->cell_x != cx || b->cell_z != cz) continue;
                    rmj_f32 dx = s->pos.x - b->pos.x;
                    rmj_f32 dz = s->pos.z - b->pos.z;
                    rmj_f32 min_d = s->radius + b->radius;
                    rmj_f32 d2 = dx * dx + dz * dz;
                    if (d2 >= min_d * min_d - 1e-6f) continue;
                    s->had_overlap = true;
                    rmj_f32 d = sqrtf(d2);
                    rmj_f32 nx, nz;
                    if (d > 1e-4f) {
                        nx = dx / d; nz = dz / d;
                    } else {
                        /* Antisymmetric deterministic tie-breaker for exact coincident centers */
                        rmj_f32 sign = (i < ni) ? -1.0f : 1.0f;
                        nx = sign; nz = 0.0f;
                    }
                    rmj_f32 half_pen = (min_d - d) * 0.5f;
                    dx_acc += nx * half_pen;
                    dz_acc += nz * half_pen;
                }
            }
        }
        /* Clamp total Jacobi step per pass to avoid overshoot spikes in extreme crushes */
        s->overlap_disp = xz_clamp_len(rmj_v3(dx_acc, 0.0f, dz_acc), s->radius * 1.25f);
    }
}

/* Phase 4B: Navigation-safe overlap commit via raycast so overlaps never push through walls */
static void crowd_overlap_commit_range(rmj_u32 start, rmj_u32 end, void* ud, rmj_u32 worker_index) {
    (void)worker_index;
    crowd_task_ctx* ctx = (crowd_task_ctx*)ud;
    rmj_crowd* crowd = ctx->crowd;

    for (rmj_u32 i = start; i < end; ++i) {
        crowd_agent_slot* s = &crowd->agents[i];
        if (!s->active || !s->had_overlap || s->offmesh_active ||
            (s->lod != RMJ_AI_LOD_FULL && s->lod != RMJ_AI_LOD_REDUCED)) {
            continue;
        }
        rmj_vec3 disp = s->overlap_disp;
        if (disp.x * disp.x + disp.z * disp.z < 1e-10f) continue;
        rmj_vec3 cand = rmj_v3(s->pos.x + disp.x, s->pos.y, s->pos.z + disp.z);
        if (crowd->navmesh) {
            rmj_nav_ray_hit hit;
            if (rmj_result_is_ok(rmj_navmesh_raycast(crowd->navmesh, s->pos, cand, &s->nav_filter, &hit)) &&
                hit.hit) {
                /* Stop cleanly on the interior side of the wall; never tunnel to parallel corridors */
                cand = rmj_v3(hit.point.x + hit.normal.x * 0.01f, hit.point.y, hit.point.z + hit.normal.z * 0.01f);
            } else {
                rmj_u32 poly = RMJ_NAV_NO_POLY;
                rmj_vec3 clamped;
                if (rmj_result_is_ok(rmj_navmesh_find_nearest_poly(crowd->navmesh, cand,
                                                                   rmj_v3(0.35f, 1.5f, 0.35f),
                                                                   &s->nav_filter, &poly, &clamped))) {
                    cand = clamped;
                } else {
                    cand = s->pos;
                }
            }
        }
        s->pos = cand;
    }
}

rmj_result rmj_crowd_update_parallel(rmj_crowd* crowd,
                                     const rmj_crowd_lod_anchor* anchors,
                                     rmj_u32 anchor_count,
                                     rmj_f32 dt,
                                     rmj_crowd_parallel_for_fn par_fn,
                                     void* par_ctx,
                                     rmj_u32 batch_size) {
    if (!crowd || !isfinite(dt) || dt < 0.0f) return RMJ_ERR_INVALID_ARG;
    if (crowd->in_update) return RMJ_ERR_INVALID_STATE;
    if (anchor_count > 0U && !anchors) return RMJ_ERR_INVALID_ARG;
    for (rmj_u32 i = 0U; i < anchor_count; ++i) {
        if (!crowd_v3_safe(anchors[i].position)) return RMJ_ERR_INVALID_ARG;
    }

    crowd->in_update = true;
    memset(&crowd->stats.count_by_lod, 0, sizeof(crowd->stats.count_by_lod));
    crowd->stats.live_agents = 0U;
    crowd->stats.neighbor_checks = 0U;
    crowd->stats.decision_callbacks_invoked = 0U;
    crowd->stats.offmesh_active_count = 0U;

    /* 1. Update LOD tiers with multi-anchor hysteresis */
    for (rmj_u32 i = 0U; i < crowd->max_agents; ++i) {
        crowd_agent_slot* s = &crowd->agents[i];
        if (!s->active) continue;
        crowd->stats.live_agents++;

        if (!s->lod_locked) {
            if (anchor_count == 0U) {
                s->lod = RMJ_AI_LOD_FULL;
            } else {
                rmj_f32 min_d = FLT_MAX;
                for (rmj_u32 ai = 0U; ai < anchor_count; ++ai) {
                    rmj_f32 d = rmj_v3_dist(s->pos, anchors[ai].position);
                    if (d < min_d) min_d = d;
                }
                s->lod = eval_lod_with_hysteresis(&crowd->lod, s->lod, min_d);
            }
        }
        crowd->stats.count_by_lod[s->lod]++;
        if (s->lod == RMJ_AI_LOD_DORMANT) {
            s->vel = rmj_v3(0.0f, 0.0f, 0.0f);
            s->next_vel = rmj_v3(0.0f, 0.0f, 0.0f);
            continue;
        }
        if (s->offmesh_active) crowd->stats.offmesh_active_count++;
    }

    if (dt == 0.0f) {
        rebuild_spatial_hash(crowd);
        crowd->in_update = false;
        return RMJ_OK;
    }

    /* 1.5 Invoke decision_fn sequentially on caller thread so user callbacks stay safe */
    if (crowd->decision_fn) {
        for (rmj_u32 i = 0U; i < crowd->max_agents; ++i) {
            crowd_agent_slot* s = &crowd->agents[i];
            if (!s->active || s->lod == RMJ_AI_LOD_DORMANT) continue;
            if (s->lod == RMJ_AI_LOD_FULL) {
                crowd->decision_fn(crowd->decision_user_data, s->handle, s->lod, dt);
                crowd->stats.decision_callbacks_invoked++;
            } else if (s->lod == RMJ_AI_LOD_REDUCED) {
                s->decision_accum += dt;
                if (s->decision_accum >= crowd->lod.reduced_decision_interval) {
                    crowd->decision_fn(crowd->decision_user_data, s->handle, s->lod, s->decision_accum);
                    s->decision_accum = 0.0f;
                    crowd->stats.decision_callbacks_invoked++;
                }
            }
        }
    }

    /* Build read-only spatial hash after callbacks (in case goals updated) */
    rebuild_spatial_hash(crowd);

    crowd_task_ctx tctx = { crowd, dt };

    /* 2. Parallel symmetric steering & MACRO updates */
    rmj_result r = run_range(crowd, par_fn, par_ctx, batch_size, crowd_steer_range, &tctx);
    if (!rmj_result_is_ok(r)) {
        crowd->in_update = false;
        return r;
    }
    rmj_u64 total_checks = 0U;
    for (rmj_u32 i = 0U; i < crowd->max_agents; ++i) {
        total_checks += crowd->agents[i].last_neighbor_checks;
    }
    crowd->stats.neighbor_checks = total_checks;

    /* 3. Parallel integration + off-mesh + navmesh raycast wall-slide */
    r = run_range(crowd, par_fn, par_ctx, batch_size, crowd_integrate_range, &tctx);
    if (!rmj_result_is_ok(r)) {
        crowd->in_update = false;
        return r;
    }

    /* 4. Parallel deterministic Jacobi overlap relaxation with raycast wall safety */
    for (rmj_u32 iter = 0U; iter < 8U; ++iter) {
        rebuild_spatial_hash(crowd);
        r = run_range(crowd, par_fn, par_ctx, batch_size, crowd_overlap_calc_range, &tctx);
        if (!rmj_result_is_ok(r)) {
            crowd->in_update = false;
            return r;
        }
        bool any_overlap = false;
        for (rmj_u32 i = 0U; i < crowd->max_agents; ++i) {
            if (crowd->agents[i].had_overlap) { any_overlap = true; break; }
        }
        if (!any_overlap) break;
        r = run_range(crowd, par_fn, par_ctx, batch_size, crowd_overlap_commit_range, &tctx);
        if (!rmj_result_is_ok(r)) {
            crowd->in_update = false;
            return r;
        }
    }

    crowd->in_update = false;
    return RMJ_OK;
}

rmj_result rmj_crowd_update(rmj_crowd* crowd, const rmj_crowd_lod_anchor* anchors,
                            rmj_u32 anchor_count, rmj_f32 dt) {
    return rmj_crowd_update_parallel(crowd, anchors, anchor_count, dt, NULL, NULL, 0U);
}

void rmj_crowd_get_stats(const rmj_crowd* crowd, rmj_crowd_stats* out_stats) {
    if (!crowd || !out_stats) return;
    *out_stats = crowd->stats;
}
