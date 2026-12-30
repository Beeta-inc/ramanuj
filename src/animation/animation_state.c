#include "ramanuj/animation/animation_state.h"

#include <math.h>
#include <string.h>

typedef struct rmj_anim_param_data {
    char                name[RMJ_ANIM_SM_NAME_CAP];
    rmj_anim_param_type type;
    rmj_f32             default_float;
    rmj_i32             default_int;
    bool                default_bool;
} rmj_anim_param_data;

typedef struct rmj_anim_sm_state_data {
    char            name[RMJ_ANIM_SM_NAME_CAP];
    rmj_anim_clip_h clip;
    rmj_f32         speed;
    bool            looping;
    rmj_u32         state_tag;
} rmj_anim_sm_state_data;

typedef struct rmj_anim_sm_cond_data {
    rmj_u32          param_index;
    rmj_anim_cond_op op;
    rmj_f32          float_value;
    rmj_i32          int_value;
} rmj_anim_sm_cond_data;

typedef struct rmj_anim_sm_trans_data {
    rmj_u32 from_state;
    rmj_u32 to_state;
    rmj_f32 duration;
    rmj_i32 priority;
    bool    has_exit_time;
    rmj_f32 exit_time_norm;
    bool    interrupt_active;
    bool    can_transition_to_self;
    rmj_u32 cond_offset;
    rmj_u32 cond_count;
} rmj_anim_sm_trans_data;

typedef struct rmj_anim_sm_def_data {
    bool                    active;
    rmj_anim_sm_h           handle;
    char                    name[RMJ_ANIM_SM_NAME_CAP];
    rmj_anim_param_data*    params;
    rmj_u32                 param_count;
    rmj_anim_sm_state_data* states;
    rmj_u32                 state_count;
    rmj_u32                 entry_state_index;
    rmj_anim_sm_trans_data* transitions;
    rmj_u32*                sorted_trans;
    rmj_u32                 transition_count;
    rmj_anim_sm_cond_data*  conds;
    rmj_u32                 cond_count;
} rmj_anim_sm_def_data;

struct rmj_anim_sm_registry {
    const rmj_allocator*  alloc;
    rmj_u32               max_sms;
    rmj_handle_pool       handles;
    rmj_anim_sm_def_data* slots;
};

typedef union rmj_anim_param_val {
    rmj_f32 f;
    rmj_i32 i;
    bool    b;
} rmj_anim_param_val;

struct rmj_anim_sm_instance {
    const rmj_allocator*          alloc;
    const rmj_skeleton_registry*  skel_reg;
    rmj_skeleton_h                skeleton;
    const rmj_anim_clip_registry* clip_reg;
    const rmj_anim_sm_registry*   sm_reg;
    rmj_anim_sm_h                 sm_def;
    rmj_anim_sm_event_fn          event_cb;
    void*                         event_user_data;

    rmj_anim_param_val* param_vals;
    rmj_u32             param_count;

    rmj_u32 current_state;
    rmj_f32 current_time;
    rmj_f32 prev_time;

    bool    in_transition;
    bool    use_interrupt_pose;
    rmj_u32 from_state;
    rmj_f32 from_time;
    rmj_f32 trans_elapsed;
    rmj_f32 trans_duration;
    rmj_u32 trans_index;

    rmj_anim_pose current_pose;
    rmj_anim_pose from_pose;
    rmj_anim_pose interrupt_pose;

    rmj_anim_sm_event events[RMJ_ANIM_SM_EVENT_CAP];
    rmj_u32           ev_head;
    rmj_u32           ev_count;
    rmj_u64           dropped_events;
};

static bool copy_name(char dst[RMJ_ANIM_SM_NAME_CAP], const char* src, bool allow_empty) {
    if (!src || src[0] == '\0') {
        if (!allow_empty) return false;
        dst[0] = '\0';
        return true;
    }
    rmj_usize len = strlen(src);
    if (len >= RMJ_ANIM_SM_NAME_CAP) return false;
    memcpy(dst, src, len + 1U);
    return true;
}

static bool cond_op_valid_for_type(rmj_anim_cond_op op, rmj_anim_param_type type) {
    switch (type) {
        case RMJ_ANIM_PARAM_FLOAT:
        case RMJ_ANIM_PARAM_INT:
            return op == RMJ_ANIM_COND_EQ || op == RMJ_ANIM_COND_NEQ ||
                   op == RMJ_ANIM_COND_GT || op == RMJ_ANIM_COND_GTE ||
                   op == RMJ_ANIM_COND_LT || op == RMJ_ANIM_COND_LTE;
        case RMJ_ANIM_PARAM_BOOL:
            return op == RMJ_ANIM_COND_TRUE || op == RMJ_ANIM_COND_FALSE;
        case RMJ_ANIM_PARAM_TRIGGER:
            return op == RMJ_ANIM_COND_TRIGGER;
        default:
            return false;
    }
}

static bool trans_comes_before(const rmj_anim_sm_trans_data* trs, rmj_u32 a, rmj_u32 b) {
    if (trs[a].priority != trs[b].priority) {
        return trs[a].priority > trs[b].priority;
    }
    return a < b;
}

static void sift_down_trans(const rmj_anim_sm_trans_data* trs, rmj_u32* arr,
                            rmj_u32 start, rmj_u32 end) {
    rmj_u32 root = start;
    while (root * 2U + 1U < end) {
        rmj_u32 child = root * 2U + 1U;
        rmj_u32 swap_idx = root;
        /* Max-heap using reverse order so ascending extraction places highest priority first */
        if (trans_comes_before(trs, arr[swap_idx], arr[child])) swap_idx = child;
        if (child + 1U < end && trans_comes_before(trs, arr[swap_idx], arr[child + 1U])) {
            swap_idx = child + 1U;
        }
        if (swap_idx == root) return;
        rmj_u32 tmp = arr[root];
        arr[root] = arr[swap_idx];
        arr[swap_idx] = tmp;
        root = swap_idx;
    }
}

static void sort_transitions(const rmj_anim_sm_trans_data* trs, rmj_u32* sorted, rmj_u32 count) {
    for (rmj_u32 i = 0U; i < count; ++i) sorted[i] = i;
    if (count < 2U) return;
    for (rmj_u32 i = count / 2U; i > 0U; --i) {
        sift_down_trans(trs, sorted, i - 1U, count);
    }
    for (rmj_u32 end = count; end > 1U; --end) {
        rmj_u32 tmp = sorted[0];
        sorted[0] = sorted[end - 1U];
        sorted[end - 1U] = tmp;
        sift_down_trans(trs, sorted, 0U, end - 1U);
    }
}

static void free_def_data(const rmj_allocator* a, rmj_anim_sm_def_data* d) {
    if (!d) return;
    if (d->params && d->param_count > 0U) {
        rmj_free_aligned(a, d->params, sizeof(rmj_anim_param_data) * (rmj_usize)d->param_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (d->states && d->state_count > 0U) {
        rmj_free_aligned(a, d->states, sizeof(rmj_anim_sm_state_data) * (rmj_usize)d->state_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (d->transitions && d->transition_count > 0U) {
        rmj_free_aligned(a, d->transitions, sizeof(rmj_anim_sm_trans_data) * (rmj_usize)d->transition_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (d->sorted_trans && d->transition_count > 0U) {
        rmj_free_aligned(a, d->sorted_trans, sizeof(rmj_u32) * (rmj_usize)d->transition_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (d->conds && d->cond_count > 0U) {
        rmj_free_aligned(a, d->conds, sizeof(rmj_anim_sm_cond_data) * (rmj_usize)d->cond_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    memset(d, 0, sizeof(*d));
}

static const rmj_anim_sm_def_data* get_def(const rmj_anim_sm_registry* reg, rmj_anim_sm_h sm) {
    if (!reg || !rmj_result_is_ok(rmj_handle_pool_validate(&reg->handles, sm.handle))) {
        return NULL;
    }
    const rmj_anim_sm_def_data* d = &reg->slots[sm.handle.index];
    return d->active ? d : NULL;
}

static rmj_u32 find_param_in_def(const rmj_anim_sm_def_data* d, const char* name) {
    if (!d || !name || name[0] == '\0') return UINT32_MAX;
    for (rmj_u32 i = 0U; i < d->param_count; ++i) {
        if (strcmp(d->params[i].name, name) == 0) return i;
    }
    return UINT32_MAX;
}

static rmj_u32 find_state_in_def(const rmj_anim_sm_def_data* d, const char* name) {
    if (!d || !name || name[0] == '\0') return UINT32_MAX;
    for (rmj_u32 i = 0U; i < d->state_count; ++i) {
        if (strcmp(d->states[i].name, name) == 0) return i;
    }
    return UINT32_MAX;
}

static void push_event(rmj_anim_sm_instance* inst, rmj_anim_sm_event_type type,
                       rmj_u32 state_idx, rmj_u32 other_idx, rmj_u32 tag, rmj_u32 trans_idx) {
    rmj_anim_sm_event ev = { type, state_idx, other_idx, tag, trans_idx };
    if (inst->ev_count < RMJ_ANIM_SM_EVENT_CAP) {
        rmj_u32 pos = (inst->ev_head + inst->ev_count) % RMJ_ANIM_SM_EVENT_CAP;
        inst->events[pos] = ev;
        inst->ev_count++;
    } else {
        inst->dropped_events++;
    }
    if (inst->event_cb) {
        inst->event_cb(&ev, inst->event_user_data);
    }
}

static rmj_f32 advance_clip_time(rmj_f32 cur_time, rmj_f32 dt, rmj_f32 speed,
                                 rmj_f32 duration, bool looping) {
    if (duration <= 0.0f) return 0.0f;
    rmj_f32 next = cur_time + dt * speed;
    if (looping) {
        next = fmodf(next, duration);
        if (next < 0.0f) next += duration;
        if (next >= duration) next = 0.0f;
        return next;
    }
    if (next < 0.0f) return 0.0f;
    if (next > duration) return duration;
    return next;
}

static rmj_result sample_state_pose(const rmj_anim_sm_instance* inst,
                                    const rmj_anim_sm_state_data* st,
                                    rmj_f32 time_sec,
                                    rmj_anim_pose* out_pose) {
    rmj_result r = rmj_anim_pose_reset_to_bind(out_pose, inst->skel_reg, inst->skeleton);
    if (!rmj_result_is_ok(r)) return r;
    if (rmj_handle_is_valid(st->clip.handle)) {
        return rmj_anim_clip_sample(inst->clip_reg, st->clip, time_sec, st->looping, out_pose);
    }
    return RMJ_OK;
}

static rmj_result evaluate_local_blended_pose(rmj_anim_sm_instance* inst,
                                              const rmj_anim_sm_def_data* def,
                                              rmj_anim_pose* out_pose) {
    const rmj_anim_sm_state_data* cur_st = &def->states[inst->current_state];
    if (!inst->in_transition) {
        return sample_state_pose(inst, cur_st, inst->current_time, out_pose);
    }

    rmj_f32 alpha = (inst->trans_duration > 0.0f)
        ? (inst->trans_elapsed / inst->trans_duration) : 1.0f;
    if (alpha < 0.0f) alpha = 0.0f;
    if (alpha > 1.0f) alpha = 1.0f;

    rmj_result r = RMJ_OK;
    if (inst->use_interrupt_pose) {
        rmj_anim_pose* tmp_cur = (out_pose == &inst->interrupt_pose) ? &inst->from_pose : out_pose;
        r = sample_state_pose(inst, cur_st, inst->current_time, tmp_cur);
        if (!rmj_result_is_ok(r)) return r;
        return rmj_anim_pose_blend(out_pose, &inst->interrupt_pose, tmp_cur, alpha);
    }

    const rmj_anim_sm_state_data* from_st = &def->states[inst->from_state];
    r = sample_state_pose(inst, from_st, inst->from_time, &inst->from_pose);
    if (!rmj_result_is_ok(r)) return r;
    r = sample_state_pose(inst, cur_st, inst->current_time, out_pose);
    if (!rmj_result_is_ok(r)) return r;
    return rmj_anim_pose_blend(out_pose, &inst->from_pose, out_pose, alpha);
}

static bool exit_time_reached(rmj_f32 prev_time, rmj_f32 cur_time, rmj_f32 dt,
                              rmj_f32 speed, rmj_f32 duration, bool looping,
                              rmj_f32 exit_time_norm) {
    if (duration <= 0.0f) return true;
    rmj_f64 dur_d = (rmj_f64)duration;
    rmj_f64 target = (rmj_f64)exit_time_norm * dur_d;
    rmj_f64 delta = (rmj_f64)dt * (rmj_f64)speed;
    if (speed >= 0.0f) {
        if (!looping) return (rmj_f64)cur_time >= target;
        if (delta >= dur_d) return true;
        rmj_f64 unwrapped = (rmj_f64)prev_time + delta;
        return ((rmj_f64)prev_time <= target && unwrapped >= target) ||
               (unwrapped >= dur_d + target);
    }
    if (!looping) return (rmj_f64)cur_time <= target;
    if (-delta >= dur_d) return true;
    rmj_f64 unwrapped = (rmj_f64)prev_time + delta;
    return ((rmj_f64)prev_time >= target && unwrapped <= target) ||
           (unwrapped <= target - dur_d);
}

static bool eval_single_cond(const rmj_anim_sm_instance* inst,
                             const rmj_anim_sm_def_data* def,
                             const rmj_anim_sm_cond_data* c) {
    rmj_anim_param_type t = def->params[c->param_index].type;
    const rmj_anim_param_val* v = &inst->param_vals[c->param_index];
    switch (t) {
        case RMJ_ANIM_PARAM_FLOAT:
            switch (c->op) {
                case RMJ_ANIM_COND_EQ:  return fabsf(v->f - c->float_value) <= 1e-6f;
                case RMJ_ANIM_COND_NEQ: return fabsf(v->f - c->float_value) > 1e-6f;
                case RMJ_ANIM_COND_GT:  return v->f > c->float_value;
                case RMJ_ANIM_COND_GTE: return v->f >= c->float_value;
                case RMJ_ANIM_COND_LT:  return v->f < c->float_value;
                case RMJ_ANIM_COND_LTE: return v->f <= c->float_value;
                default: return false;
            }
        case RMJ_ANIM_PARAM_INT:
            switch (c->op) {
                case RMJ_ANIM_COND_EQ:  return v->i == c->int_value;
                case RMJ_ANIM_COND_NEQ: return v->i != c->int_value;
                case RMJ_ANIM_COND_GT:  return v->i > c->int_value;
                case RMJ_ANIM_COND_GTE: return v->i >= c->int_value;
                case RMJ_ANIM_COND_LT:  return v->i < c->int_value;
                case RMJ_ANIM_COND_LTE: return v->i <= c->int_value;
                default: return false;
            }
        case RMJ_ANIM_PARAM_BOOL:
            return (c->op == RMJ_ANIM_COND_TRUE) ? v->b : !v->b;
        case RMJ_ANIM_PARAM_TRIGGER:
            return v->b;
        default:
            return false;
    }
}

rmj_result rmj_anim_sm_registry_create(const rmj_anim_sm_registry_desc* desc,
                                       rmj_anim_sm_registry** out_reg) {
    if (!desc || !out_reg || desc->struct_size < sizeof(rmj_anim_sm_registry_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_reg = NULL;
    rmj_u32 max_s = desc->max_sms ? desc->max_sms : 128U;
    rmj_usize slots_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)max_s, sizeof(rmj_anim_sm_def_data), &slots_bytes)) {
        return RMJ_ERR_CAPACITY;
    }
    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_anim_sm_registry* reg = (rmj_anim_sm_registry*)rmj_alloc_aligned(
        a, sizeof(rmj_anim_sm_registry), _Alignof(rmj_anim_sm_registry),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!reg) return RMJ_ERR_OUT_OF_MEMORY;
    memset(reg, 0, sizeof(*reg));
    reg->alloc = a;
    reg->max_sms = max_s;

    rmj_handle_pool_desc hpd = RMJ_DESC_INIT(rmj_handle_pool_desc);
    hpd.alloc = a;
    hpd.initial_capacity = max_s;
    hpd.tag = RMJ_MEM_ANIMATION;
    rmj_result r = rmj_handle_pool_init(&reg->handles, &hpd);
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(a, reg, sizeof(*reg), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        return r;
    }
    reg->slots = (rmj_anim_sm_def_data*)rmj_alloc_aligned(
        a, slots_bytes, _Alignof(rmj_anim_sm_def_data), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!reg->slots) {
        rmj_handle_pool_destroy(&reg->handles);
        rmj_free_aligned(a, reg, sizeof(*reg), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(reg->slots, 0, slots_bytes);
    *out_reg = reg;
    return RMJ_OK;
}

void rmj_anim_sm_registry_destroy(rmj_anim_sm_registry* reg) {
    if (!reg) return;
    const rmj_allocator* a = reg->alloc;
    if (reg->slots) {
        for (rmj_u32 i = 0U; i < reg->max_sms; ++i) {
            if (reg->slots[i].active) free_def_data(a, &reg->slots[i]);
        }
        rmj_free_aligned(a, reg->slots, sizeof(rmj_anim_sm_def_data) * (rmj_usize)reg->max_sms,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    rmj_handle_pool_destroy(&reg->handles);
    rmj_free_aligned(a, reg, sizeof(*reg), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
}

rmj_result rmj_anim_sm_def_create(rmj_anim_sm_registry* reg,
                                  const rmj_anim_sm_def_desc* desc,
                                  rmj_anim_sm_h* out_sm) {
    if (!reg || !desc || !out_sm || desc->struct_size < sizeof(rmj_anim_sm_def_desc) ||
        desc->state_count == 0U || desc->state_count > RMJ_ANIM_SM_MAX_STATES || !desc->states ||
        desc->entry_state_index >= desc->state_count ||
        desc->param_count > RMJ_ANIM_SM_MAX_PARAMS || (desc->param_count > 0U && !desc->params) ||
        desc->transition_count > RMJ_ANIM_SM_MAX_TRANSITIONS ||
        (desc->transition_count > 0U && !desc->transitions)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_sm = RMJ_ANIM_SM_H_INVALID;
    if (rmj_handle_pool_live_count(&reg->handles) >= reg->max_sms) {
        return RMJ_ERR_CAPACITY;
    }

    char tmp_name[RMJ_ANIM_SM_NAME_CAP];
    if (!copy_name(tmp_name, desc->name, true)) return RMJ_ERR_INVALID_ARG;

    /* Validate parameters */
    for (rmj_u32 i = 0U; i < desc->param_count; ++i) {
        const rmj_anim_param_desc* pd = &desc->params[i];
        char pbuf[RMJ_ANIM_SM_NAME_CAP];
        if (!copy_name(pbuf, pd->name, false)) return RMJ_ERR_INVALID_ARG;
        if (pd->type < RMJ_ANIM_PARAM_FLOAT || pd->type > RMJ_ANIM_PARAM_TRIGGER) {
            return RMJ_ERR_INVALID_ARG;
        }
        if (pd->type == RMJ_ANIM_PARAM_FLOAT && !isfinite(pd->default_float)) {
            return RMJ_ERR_INVALID_ARG;
        }
        for (rmj_u32 j = i + 1U; j < desc->param_count; ++j) {
            if (desc->params[j].name && strcmp(pd->name, desc->params[j].name) == 0) {
                return RMJ_ERR_INVALID_ARG;
            }
        }
    }

    /* Validate states */
    for (rmj_u32 i = 0U; i < desc->state_count; ++i) {
        const rmj_anim_sm_state_desc* sd = &desc->states[i];
        char sbuf[RMJ_ANIM_SM_NAME_CAP];
        if (!copy_name(sbuf, sd->name, false) || !isfinite(sd->speed)) {
            return RMJ_ERR_INVALID_ARG;
        }
        if (rmj_handle_is_valid(sd->clip.handle)) {
            if (!desc->clip_reg || !rmj_anim_clip_is_valid(desc->clip_reg, sd->clip)) {
                return RMJ_ERR_STALE_HANDLE;
            }
        }
        for (rmj_u32 j = i + 1U; j < desc->state_count; ++j) {
            if (desc->states[j].name && strcmp(sd->name, desc->states[j].name) == 0) {
                return RMJ_ERR_INVALID_ARG;
            }
        }
    }

    /* Validate transitions & count total conditions */
    rmj_u32 total_conds = 0U;
    for (rmj_u32 i = 0U; i < desc->transition_count; ++i) {
        const rmj_anim_sm_transition_desc* td = &desc->transitions[i];
        if ((td->from_state != RMJ_ANIM_SM_ANY_STATE && td->from_state >= desc->state_count) ||
            td->to_state >= desc->state_count || !isfinite(td->duration) || td->duration < 0.0f) {
            return RMJ_ERR_INVALID_ARG;
        }
        if (td->from_state == td->to_state && !td->can_transition_to_self) {
            return RMJ_ERR_INVALID_ARG;
        }
        if (td->has_exit_time &&
            (!isfinite(td->exit_time_norm) || td->exit_time_norm < 0.0f || td->exit_time_norm > 1.0f)) {
            return RMJ_ERR_INVALID_ARG;
        }
        if (td->condition_count == 0U && !td->has_exit_time) {
            return RMJ_ERR_INVALID_ARG;
        }
        if (td->condition_count > 0U && !td->conditions) {
            return RMJ_ERR_INVALID_ARG;
        }
        if (td->condition_count > UINT32_MAX - total_conds) {
            return RMJ_ERR_CAPACITY;
        }
        for (rmj_u32 c = 0U; c < td->condition_count; ++c) {
            const rmj_anim_sm_cond_desc* cd = &td->conditions[c];
            if (cd->param_index >= desc->param_count) return RMJ_ERR_INVALID_ARG;
            rmj_anim_param_type pt = desc->params[cd->param_index].type;
            if (!cond_op_valid_for_type(cd->op, pt)) return RMJ_ERR_INVALID_ARG;
            if (pt == RMJ_ANIM_PARAM_FLOAT && !isfinite(cd->float_value)) {
                return RMJ_ERR_INVALID_ARG;
            }
        }
        total_conds += td->condition_count;
    }

    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&reg->handles, &h);
    if (!rmj_result_is_ok(r) || h.index >= reg->max_sms) {
        if (rmj_result_is_ok(r)) (void)rmj_handle_pool_free(&reg->handles, h);
        return rmj_result_is_ok(r) ? RMJ_ERR_CAPACITY : r;
    }

    const rmj_allocator* a = reg->alloc;
    rmj_anim_sm_def_data d;
    memset(&d, 0, sizeof(d));
    memcpy(d.name, tmp_name, sizeof(d.name));
    d.entry_state_index = desc->entry_state_index;

    if (desc->param_count > 0U) {
        rmj_usize pb = 0U;
        if (!rmj_mul_size_checked((rmj_usize)desc->param_count, sizeof(rmj_anim_param_data), &pb)) {
            r = RMJ_ERR_CAPACITY; goto fail;
        }
        d.params = (rmj_anim_param_data*)rmj_alloc_aligned(
            a, pb, _Alignof(rmj_anim_param_data), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        if (!d.params) { r = RMJ_ERR_OUT_OF_MEMORY; goto fail; }
        d.param_count = desc->param_count;
        for (rmj_u32 i = 0U; i < desc->param_count; ++i) {
            (void)copy_name(d.params[i].name, desc->params[i].name, false);
            d.params[i].type = desc->params[i].type;
            d.params[i].default_float = desc->params[i].default_float;
            d.params[i].default_int = desc->params[i].default_int;
            d.params[i].default_bool = desc->params[i].default_bool;
        }
    }

    {
        rmj_usize sb = 0U;
        if (!rmj_mul_size_checked((rmj_usize)desc->state_count, sizeof(rmj_anim_sm_state_data), &sb)) {
            r = RMJ_ERR_CAPACITY; goto fail;
        }
        d.states = (rmj_anim_sm_state_data*)rmj_alloc_aligned(
            a, sb, _Alignof(rmj_anim_sm_state_data), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        if (!d.states) { r = RMJ_ERR_OUT_OF_MEMORY; goto fail; }
        d.state_count = desc->state_count;
        for (rmj_u32 i = 0U; i < desc->state_count; ++i) {
            (void)copy_name(d.states[i].name, desc->states[i].name, false);
            d.states[i].clip = desc->states[i].clip;
            d.states[i].speed = desc->states[i].speed;
            d.states[i].looping = desc->states[i].looping;
            d.states[i].state_tag = desc->states[i].state_tag;
        }
    }

    if (total_conds > 0U) {
        rmj_usize cb = 0U;
        if (!rmj_mul_size_checked((rmj_usize)total_conds, sizeof(rmj_anim_sm_cond_data), &cb)) {
            r = RMJ_ERR_CAPACITY; goto fail;
        }
        d.conds = (rmj_anim_sm_cond_data*)rmj_alloc_aligned(
            a, cb, _Alignof(rmj_anim_sm_cond_data), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        if (!d.conds) { r = RMJ_ERR_OUT_OF_MEMORY; goto fail; }
        d.cond_count = total_conds;
    }

    if (desc->transition_count > 0U) {
        rmj_usize tb = 0U, ib = 0U;
        if (!rmj_mul_size_checked((rmj_usize)desc->transition_count, sizeof(rmj_anim_sm_trans_data), &tb) ||
            !rmj_mul_size_checked((rmj_usize)desc->transition_count, sizeof(rmj_u32), &ib)) {
            r = RMJ_ERR_CAPACITY; goto fail;
        }
        d.transitions = (rmj_anim_sm_trans_data*)rmj_alloc_aligned(
            a, tb, _Alignof(rmj_anim_sm_trans_data), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        d.sorted_trans = (rmj_u32*)rmj_alloc_aligned(
            a, ib, _Alignof(rmj_u32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        if (!d.transitions || !d.sorted_trans) { r = RMJ_ERR_OUT_OF_MEMORY; goto fail; }
        d.transition_count = desc->transition_count;

        rmj_u32 coff = 0U;
        for (rmj_u32 i = 0U; i < desc->transition_count; ++i) {
            const rmj_anim_sm_transition_desc* src = &desc->transitions[i];
            rmj_anim_sm_trans_data* dst = &d.transitions[i];
            dst->from_state = src->from_state;
            dst->to_state = src->to_state;
            dst->duration = src->duration;
            dst->priority = src->priority;
            dst->has_exit_time = src->has_exit_time;
            dst->exit_time_norm = src->exit_time_norm;
            dst->interrupt_active = src->interrupt_active;
            dst->can_transition_to_self = src->can_transition_to_self;
            dst->cond_offset = coff;
            dst->cond_count = src->condition_count;
            for (rmj_u32 c = 0U; c < src->condition_count; ++c) {
                d.conds[coff + c].param_index = src->conditions[c].param_index;
                d.conds[coff + c].op = src->conditions[c].op;
                d.conds[coff + c].float_value = src->conditions[c].float_value;
                d.conds[coff + c].int_value = src->conditions[c].int_value;
            }
            coff += src->condition_count;
        }
        sort_transitions(d.transitions, d.sorted_trans, d.transition_count);
    }

    d.active = true;
    d.handle.handle = h;
    reg->slots[h.index] = d;
    out_sm->handle = h;
    return RMJ_OK;

fail:
    free_def_data(a, &d);
    (void)rmj_handle_pool_free(&reg->handles, h);
    return r;
}

rmj_result rmj_anim_sm_def_destroy(rmj_anim_sm_registry* reg, rmj_anim_sm_h sm) {
    if (!reg) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&reg->handles, sm.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    rmj_anim_sm_def_data* d = &reg->slots[sm.handle.index];
    if (!d->active) return RMJ_ERR_STALE_HANDLE;
    free_def_data(reg->alloc, d);
    return rmj_handle_pool_free(&reg->handles, sm.handle);
}

bool rmj_anim_sm_def_is_valid(const rmj_anim_sm_registry* reg, rmj_anim_sm_h sm) {
    return get_def(reg, sm) != NULL;
}

rmj_u32 rmj_anim_sm_find_param(const rmj_anim_sm_registry* reg, rmj_anim_sm_h sm, const char* name) {
    return find_param_in_def(get_def(reg, sm), name);
}

rmj_u32 rmj_anim_sm_find_state(const rmj_anim_sm_registry* reg, rmj_anim_sm_h sm, const char* name) {
    return find_state_in_def(get_def(reg, sm), name);
}

rmj_u32 rmj_anim_sm_state_count(const rmj_anim_sm_registry* reg, rmj_anim_sm_h sm) {
    const rmj_anim_sm_def_data* d = get_def(reg, sm);
    return d ? d->state_count : 0U;
}

rmj_u32 rmj_anim_sm_param_count(const rmj_anim_sm_registry* reg, rmj_anim_sm_h sm) {
    const rmj_anim_sm_def_data* d = get_def(reg, sm);
    return d ? d->param_count : 0U;
}

rmj_result rmj_anim_sm_instance_create(const rmj_anim_sm_instance_desc* desc,
                                       rmj_anim_sm_instance** out_inst) {
    if (!desc || !out_inst || desc->struct_size < sizeof(rmj_anim_sm_instance_desc) ||
        !desc->skel_reg || !desc->clip_reg || !desc->sm_reg) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_inst = NULL;
    rmj_u32 bones = rmj_skeleton_bone_count(desc->skel_reg, desc->skeleton);
    if (bones == 0U) return RMJ_ERR_STALE_HANDLE;
    const rmj_anim_sm_def_data* def = get_def(desc->sm_reg, desc->sm_def);
    if (!def) return RMJ_ERR_STALE_HANDLE;

    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_anim_sm_instance* inst = (rmj_anim_sm_instance*)rmj_alloc_aligned(
        a, sizeof(rmj_anim_sm_instance), _Alignof(rmj_anim_sm_instance),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!inst) return RMJ_ERR_OUT_OF_MEMORY;
    memset(inst, 0, sizeof(*inst));
    inst->alloc = a;
    inst->skel_reg = desc->skel_reg;
    inst->skeleton = desc->skeleton;
    inst->clip_reg = desc->clip_reg;
    inst->sm_reg = desc->sm_reg;
    inst->sm_def = desc->sm_def;
    inst->event_cb = desc->event_cb;
    inst->event_user_data = desc->event_user_data;

    rmj_result r = RMJ_OK;
    if (def->param_count > 0U) {
        rmj_usize pb = 0U;
        if (!rmj_mul_size_checked((rmj_usize)def->param_count, sizeof(rmj_anim_param_val), &pb)) {
            r = RMJ_ERR_CAPACITY; goto fail;
        }
        inst->param_vals = (rmj_anim_param_val*)rmj_alloc_aligned(
            a, pb, _Alignof(rmj_anim_param_val), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        if (!inst->param_vals) { r = RMJ_ERR_OUT_OF_MEMORY; goto fail; }
        inst->param_count = def->param_count;
        for (rmj_u32 i = 0U; i < def->param_count; ++i) {
            if (def->params[i].type == RMJ_ANIM_PARAM_FLOAT) {
                inst->param_vals[i].f = def->params[i].default_float;
            } else if (def->params[i].type == RMJ_ANIM_PARAM_INT) {
                inst->param_vals[i].i = def->params[i].default_int;
            } else if (def->params[i].type == RMJ_ANIM_PARAM_BOOL) {
                inst->param_vals[i].b = def->params[i].default_bool;
            } else {
                inst->param_vals[i].b = false;
            }
        }
    }

    r = rmj_anim_pose_init(&inst->current_pose, a, bones);
    if (!rmj_result_is_ok(r)) goto fail;
    r = rmj_anim_pose_init(&inst->from_pose, a, bones);
    if (!rmj_result_is_ok(r)) goto fail;
    r = rmj_anim_pose_init(&inst->interrupt_pose, a, bones);
    if (!rmj_result_is_ok(r)) goto fail;

    (void)rmj_anim_pose_reset_to_bind(&inst->current_pose, desc->skel_reg, desc->skeleton);
    (void)rmj_anim_pose_copy(&inst->from_pose, &inst->current_pose);
    (void)rmj_anim_pose_copy(&inst->interrupt_pose, &inst->current_pose);

    inst->current_state = def->entry_state_index;
    const rmj_anim_sm_state_data* es = &def->states[inst->current_state];
    if (es->speed < 0.0f && rmj_handle_is_valid(es->clip.handle)) {
        inst->current_time = rmj_anim_clip_get_duration(desc->clip_reg, es->clip);
    } else {
        inst->current_time = 0.0f;
    }
    inst->prev_time = inst->current_time;
    inst->trans_index = UINT32_MAX;

    push_event(inst, RMJ_ANIM_SM_EVENT_STATE_ENTER, inst->current_state,
               UINT32_MAX, es->state_tag, UINT32_MAX);
    *out_inst = inst;
    return RMJ_OK;

fail:
    rmj_anim_sm_instance_destroy(inst);
    return r;
}

void rmj_anim_sm_instance_destroy(rmj_anim_sm_instance* inst) {
    if (!inst) return;
    const rmj_allocator* a = inst->alloc;
    rmj_anim_pose_destroy(&inst->interrupt_pose);
    rmj_anim_pose_destroy(&inst->from_pose);
    rmj_anim_pose_destroy(&inst->current_pose);
    if (inst->param_vals && inst->param_count > 0U) {
        rmj_free_aligned(a, inst->param_vals, sizeof(rmj_anim_param_val) * (rmj_usize)inst->param_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    rmj_free_aligned(a, inst, sizeof(*inst), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
}

rmj_usize rmj_anim_sm_instance_memory_bytes(const rmj_anim_sm_instance* inst) {
    if (!inst) return 0U;
    rmj_usize bytes = sizeof(*inst);
    bytes += sizeof(rmj_anim_param_val) * (rmj_usize)inst->param_count;
    rmj_usize bc = (rmj_usize)inst->current_pose.bone_count;
    bytes += 3U * bc * (sizeof(rmj_transform) + 2U * sizeof(rmj_mat4));
    return bytes;
}

rmj_result rmj_anim_sm_set_float(rmj_anim_sm_instance* inst, const char* name, rmj_f32 val) {
    if (!inst || !name || !isfinite(val)) return RMJ_ERR_INVALID_ARG;
    const rmj_anim_sm_def_data* def = get_def(inst->sm_reg, inst->sm_def);
    if (!def) return RMJ_ERR_STALE_HANDLE;
    rmj_u32 idx = find_param_in_def(def, name);
    if (idx == UINT32_MAX) return RMJ_ERR_NOT_FOUND;
    if (def->params[idx].type != RMJ_ANIM_PARAM_FLOAT) return RMJ_ERR_INVALID_ARG;
    inst->param_vals[idx].f = val;
    return RMJ_OK;
}

rmj_result rmj_anim_sm_set_int(rmj_anim_sm_instance* inst, const char* name, rmj_i32 val) {
    if (!inst || !name) return RMJ_ERR_INVALID_ARG;
    const rmj_anim_sm_def_data* def = get_def(inst->sm_reg, inst->sm_def);
    if (!def) return RMJ_ERR_STALE_HANDLE;
    rmj_u32 idx = find_param_in_def(def, name);
    if (idx == UINT32_MAX) return RMJ_ERR_NOT_FOUND;
    if (def->params[idx].type != RMJ_ANIM_PARAM_INT) return RMJ_ERR_INVALID_ARG;
    inst->param_vals[idx].i = val;
    return RMJ_OK;
}

rmj_result rmj_anim_sm_set_bool(rmj_anim_sm_instance* inst, const char* name, bool val) {
    if (!inst || !name) return RMJ_ERR_INVALID_ARG;
    const rmj_anim_sm_def_data* def = get_def(inst->sm_reg, inst->sm_def);
    if (!def) return RMJ_ERR_STALE_HANDLE;
    rmj_u32 idx = find_param_in_def(def, name);
    if (idx == UINT32_MAX) return RMJ_ERR_NOT_FOUND;
    if (def->params[idx].type != RMJ_ANIM_PARAM_BOOL) return RMJ_ERR_INVALID_ARG;
    inst->param_vals[idx].b = val;
    return RMJ_OK;
}

rmj_result rmj_anim_sm_fire_trigger(rmj_anim_sm_instance* inst, const char* name) {
    if (!inst || !name) return RMJ_ERR_INVALID_ARG;
    const rmj_anim_sm_def_data* def = get_def(inst->sm_reg, inst->sm_def);
    if (!def) return RMJ_ERR_STALE_HANDLE;
    rmj_u32 idx = find_param_in_def(def, name);
    if (idx == UINT32_MAX) return RMJ_ERR_NOT_FOUND;
    if (def->params[idx].type != RMJ_ANIM_PARAM_TRIGGER) return RMJ_ERR_INVALID_ARG;
    inst->param_vals[idx].b = true;
    return RMJ_OK;
}

rmj_result rmj_anim_sm_reset_trigger(rmj_anim_sm_instance* inst, const char* name) {
    if (!inst || !name) return RMJ_ERR_INVALID_ARG;
    const rmj_anim_sm_def_data* def = get_def(inst->sm_reg, inst->sm_def);
    if (!def) return RMJ_ERR_STALE_HANDLE;
    rmj_u32 idx = find_param_in_def(def, name);
    if (idx == UINT32_MAX) return RMJ_ERR_NOT_FOUND;
    if (def->params[idx].type != RMJ_ANIM_PARAM_TRIGGER) return RMJ_ERR_INVALID_ARG;
    inst->param_vals[idx].b = false;
    return RMJ_OK;
}

rmj_result rmj_anim_sm_get_float(const rmj_anim_sm_instance* inst, const char* name, rmj_f32* out_val) {
    if (!inst || !name || !out_val) return RMJ_ERR_INVALID_ARG;
    const rmj_anim_sm_def_data* def = get_def(inst->sm_reg, inst->sm_def);
    if (!def) return RMJ_ERR_STALE_HANDLE;
    rmj_u32 idx = find_param_in_def(def, name);
    if (idx == UINT32_MAX) return RMJ_ERR_NOT_FOUND;
    if (def->params[idx].type != RMJ_ANIM_PARAM_FLOAT) return RMJ_ERR_INVALID_ARG;
    *out_val = inst->param_vals[idx].f;
    return RMJ_OK;
}

rmj_result rmj_anim_sm_get_int(const rmj_anim_sm_instance* inst, const char* name, rmj_i32* out_val) {
    if (!inst || !name || !out_val) return RMJ_ERR_INVALID_ARG;
    const rmj_anim_sm_def_data* def = get_def(inst->sm_reg, inst->sm_def);
    if (!def) return RMJ_ERR_STALE_HANDLE;
    rmj_u32 idx = find_param_in_def(def, name);
    if (idx == UINT32_MAX) return RMJ_ERR_NOT_FOUND;
    if (def->params[idx].type != RMJ_ANIM_PARAM_INT) return RMJ_ERR_INVALID_ARG;
    *out_val = inst->param_vals[idx].i;
    return RMJ_OK;
}

rmj_result rmj_anim_sm_get_bool(const rmj_anim_sm_instance* inst, const char* name, bool* out_val) {
    if (!inst || !name || !out_val) return RMJ_ERR_INVALID_ARG;
    const rmj_anim_sm_def_data* def = get_def(inst->sm_reg, inst->sm_def);
    if (!def) return RMJ_ERR_STALE_HANDLE;
    rmj_u32 idx = find_param_in_def(def, name);
    if (idx == UINT32_MAX) return RMJ_ERR_NOT_FOUND;
    if (def->params[idx].type != RMJ_ANIM_PARAM_BOOL &&
        def->params[idx].type != RMJ_ANIM_PARAM_TRIGGER) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_val = inst->param_vals[idx].b;
    return RMJ_OK;
}

rmj_result rmj_anim_sm_update(rmj_anim_sm_instance* inst, rmj_f32 dt_sec) {
    if (!inst || !isfinite(dt_sec) || dt_sec < 0.0f) return RMJ_ERR_INVALID_ARG;
    if (!rmj_skeleton_is_valid(inst->skel_reg, inst->skeleton)) return RMJ_ERR_STALE_HANDLE;
    const rmj_anim_sm_def_data* def = get_def(inst->sm_reg, inst->sm_def);
    if (!def) return RMJ_ERR_STALE_HANDLE;

    const rmj_anim_sm_state_data* cur_st = &def->states[inst->current_state];
    rmj_f32 cur_dur = 0.0f;
    if (rmj_handle_is_valid(cur_st->clip.handle)) {
        if (!rmj_anim_clip_is_valid(inst->clip_reg, cur_st->clip)) return RMJ_ERR_STALE_HANDLE;
        cur_dur = rmj_anim_clip_get_duration(inst->clip_reg, cur_st->clip);
    }
    rmj_f32 from_dur = 0.0f;
    if (inst->in_transition && !inst->use_interrupt_pose) {
        const rmj_anim_sm_state_data* fst = &def->states[inst->from_state];
        if (rmj_handle_is_valid(fst->clip.handle)) {
            if (!rmj_anim_clip_is_valid(inst->clip_reg, fst->clip)) return RMJ_ERR_STALE_HANDLE;
            from_dur = rmj_anim_clip_get_duration(inst->clip_reg, fst->clip);
        }
    }

    /* Advance current state & optional active crossfade */
    inst->prev_time = inst->current_time;
    inst->current_time = advance_clip_time(inst->current_time, dt_sec, cur_st->speed,
                                           cur_dur, cur_st->looping);
    if (inst->in_transition) {
        if (!inst->use_interrupt_pose) {
            const rmj_anim_sm_state_data* fst = &def->states[inst->from_state];
            inst->from_time = advance_clip_time(inst->from_time, dt_sec, fst->speed,
                                                from_dur, fst->looping);
        }
        inst->trans_elapsed += dt_sec;
        if (inst->trans_elapsed >= inst->trans_duration) {
            rmj_u32 ended_from = inst->from_state;
            rmj_u32 ended_tr = inst->trans_index;
            inst->in_transition = false;
            inst->use_interrupt_pose = false;
            inst->trans_elapsed = 0.0f;
            inst->trans_duration = 0.0f;
            inst->trans_index = UINT32_MAX;
            push_event(inst, RMJ_ANIM_SM_EVENT_TRANSITION_END, inst->current_state,
                       ended_from, cur_st->state_tag, ended_tr);
        }
    }

    /* Select highest-priority eligible transition (tie-broken by declaration order) */
    for (rmj_u32 si = 0U; si < def->transition_count; ++si) {
        rmj_u32 ti = def->sorted_trans[si];
        const rmj_anim_sm_trans_data* tr = &def->transitions[ti];
        if (tr->from_state != RMJ_ANIM_SM_ANY_STATE && tr->from_state != inst->current_state) {
            continue;
        }
        if (tr->to_state == inst->current_state && !tr->can_transition_to_self) {
            continue;
        }
        if (inst->in_transition) {
            if (!tr->interrupt_active || ti == inst->trans_index) continue;
        }
        if (tr->has_exit_time &&
            !exit_time_reached(inst->prev_time, inst->current_time, dt_sec,
                               cur_st->speed, cur_dur, cur_st->looping,
                               tr->exit_time_norm)) {
            continue;
        }

        bool ok = true;
        for (rmj_u32 c = 0U; c < tr->cond_count; ++c) {
            if (!eval_single_cond(inst, def, &def->conds[tr->cond_offset + c])) {
                ok = false;
                break;
            }
        }
        if (!ok) continue;

        /* Validate target state's clip before mutating state */
        const rmj_anim_sm_state_data* dst_st = &def->states[tr->to_state];
        rmj_f32 dst_dur = 0.0f;
        if (rmj_handle_is_valid(dst_st->clip.handle)) {
            if (!rmj_anim_clip_is_valid(inst->clip_reg, dst_st->clip)) {
                return RMJ_ERR_STALE_HANDLE;
            }
            dst_dur = rmj_anim_clip_get_duration(inst->clip_reg, dst_st->clip);
        }

        /* Snapshot current blended pose on mid-crossfade interruption (zero visual pop) */
        bool snap_interrupt = (inst->in_transition && tr->duration > 0.0f);
        if (snap_interrupt) {
            rmj_result sr = evaluate_local_blended_pose(inst, def, &inst->interrupt_pose);
            if (!rmj_result_is_ok(sr)) return sr;
        }

        /* Consume any trigger parameters referenced by this fired transition */
        for (rmj_u32 c = 0U; c < tr->cond_count; ++c) {
            const rmj_anim_sm_cond_data* cd = &def->conds[tr->cond_offset + c];
            if (def->params[cd->param_index].type == RMJ_ANIM_PARAM_TRIGGER) {
                inst->param_vals[cd->param_index].b = false;
            }
        }

        rmj_u32 old_state = inst->current_state;
        rmj_u32 old_tag = cur_st->state_tag;
        rmj_f32 old_time = inst->current_time;

        inst->from_state = old_state;
        inst->from_time = old_time;
        inst->current_state = tr->to_state;
        inst->current_time = (dst_st->speed < 0.0f) ? dst_dur : 0.0f;
        inst->prev_time = inst->current_time;
        inst->trans_index = ti;

        if (tr->duration > 0.0f) {
            inst->in_transition = true;
            inst->use_interrupt_pose = snap_interrupt;
            inst->trans_elapsed = 0.0f;
            inst->trans_duration = tr->duration;
            push_event(inst, RMJ_ANIM_SM_EVENT_STATE_EXIT, old_state, tr->to_state, old_tag, ti);
            push_event(inst, RMJ_ANIM_SM_EVENT_TRANSITION_START, tr->to_state, old_state, dst_st->state_tag, ti);
            push_event(inst, RMJ_ANIM_SM_EVENT_STATE_ENTER, tr->to_state, old_state, dst_st->state_tag, ti);
        } else {
            inst->in_transition = false;
            inst->use_interrupt_pose = false;
            inst->trans_elapsed = 0.0f;
            inst->trans_duration = 0.0f;
            inst->trans_index = UINT32_MAX;
            push_event(inst, RMJ_ANIM_SM_EVENT_STATE_EXIT, old_state, tr->to_state, old_tag, ti);
            push_event(inst, RMJ_ANIM_SM_EVENT_TRANSITION_START, tr->to_state, old_state, dst_st->state_tag, ti);
            push_event(inst, RMJ_ANIM_SM_EVENT_STATE_ENTER, tr->to_state, old_state, dst_st->state_tag, ti);
            push_event(inst, RMJ_ANIM_SM_EVENT_TRANSITION_END, tr->to_state, old_state, dst_st->state_tag, ti);
        }
        break; /* At most one transition per update tick */
    }
    return RMJ_OK;
}

rmj_result rmj_anim_sm_evaluate(rmj_anim_sm_instance* inst, bool compute_skin) {
    if (!inst) return RMJ_ERR_INVALID_ARG;
    if (!rmj_skeleton_is_valid(inst->skel_reg, inst->skeleton)) return RMJ_ERR_STALE_HANDLE;
    const rmj_anim_sm_def_data* def = get_def(inst->sm_reg, inst->sm_def);
    if (!def) return RMJ_ERR_STALE_HANDLE;

    const rmj_anim_sm_state_data* cur_st = &def->states[inst->current_state];
    if (rmj_handle_is_valid(cur_st->clip.handle) &&
        !rmj_anim_clip_is_valid(inst->clip_reg, cur_st->clip)) {
        return RMJ_ERR_STALE_HANDLE;
    }
    if (inst->in_transition && !inst->use_interrupt_pose) {
        const rmj_anim_sm_state_data* fst = &def->states[inst->from_state];
        if (rmj_handle_is_valid(fst->clip.handle) &&
            !rmj_anim_clip_is_valid(inst->clip_reg, fst->clip)) {
            return RMJ_ERR_STALE_HANDLE;
        }
    }

    rmj_result r = evaluate_local_blended_pose(inst, def, &inst->current_pose);
    if (!rmj_result_is_ok(r)) return r;
    return rmj_anim_pose_eval(&inst->current_pose, inst->skel_reg, inst->skeleton, compute_skin);
}

rmj_u32 rmj_anim_sm_get_current_state(const rmj_anim_sm_instance* inst) {
    return inst ? inst->current_state : UINT32_MAX;
}

rmj_f32 rmj_anim_sm_get_state_time(const rmj_anim_sm_instance* inst) {
    return inst ? inst->current_time : 0.0f;
}

rmj_f32 rmj_anim_sm_get_state_normalized_time(const rmj_anim_sm_instance* inst) {
    if (!inst) return 0.0f;
    const rmj_anim_sm_def_data* def = get_def(inst->sm_reg, inst->sm_def);
    if (!def) return 0.0f;
    const rmj_anim_sm_state_data* st = &def->states[inst->current_state];
    if (!rmj_handle_is_valid(st->clip.handle)) return 0.0f;
    rmj_f32 dur = rmj_anim_clip_get_duration(inst->clip_reg, st->clip);
    if (dur <= 0.0f) return 0.0f;
    rmj_f32 nt = inst->current_time / dur;
    return nt < 0.0f ? 0.0f : (nt > 1.0f ? 1.0f : nt);
}

bool rmj_anim_sm_is_transitioning(const rmj_anim_sm_instance* inst) {
    return inst ? inst->in_transition : false;
}

rmj_f32 rmj_anim_sm_get_transition_alpha(const rmj_anim_sm_instance* inst) {
    if (!inst || !inst->in_transition || inst->trans_duration <= 0.0f) return 0.0f;
    rmj_f32 a = inst->trans_elapsed / inst->trans_duration;
    return a < 0.0f ? 0.0f : (a > 1.0f ? 1.0f : a);
}

rmj_anim_pose* rmj_anim_sm_get_pose(rmj_anim_sm_instance* inst) {
    return inst ? &inst->current_pose : NULL;
}

const rmj_anim_pose* rmj_anim_sm_get_pose_const(const rmj_anim_sm_instance* inst) {
    return inst ? &inst->current_pose : NULL;
}

rmj_u32 rmj_anim_sm_poll_events(rmj_anim_sm_instance* inst,
                                rmj_anim_sm_event* out_events,
                                rmj_u32 max_events) {
    if (!inst || !out_events || max_events == 0U) return 0U;
    rmj_u32 n = (inst->ev_count < max_events) ? inst->ev_count : max_events;
    for (rmj_u32 i = 0U; i < n; ++i) {
        out_events[i] = inst->events[inst->ev_head];
        inst->ev_head = (inst->ev_head + 1U) % RMJ_ANIM_SM_EVENT_CAP;
    }
    inst->ev_count -= n;
    return n;
}

rmj_u64 rmj_anim_sm_dropped_event_count(const rmj_anim_sm_instance* inst) {
    return inst ? inst->dropped_events : 0ULL;
}
