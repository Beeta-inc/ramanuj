#include "ramanuj/ai/ai_core.h"

#include <math.h>
#include <stdatomic.h>
#include <string.h>

static bool bb_v3_finite(rmj_vec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static rmj_u64 fnv1a_str(const char* s) {
    rmj_u64 h = 14695981039346656037ULL;
    while (*s) {
        h ^= (rmj_u64)(unsigned char)(*s++);
        h *= 1099511628211ULL;
    }
    return h;
}

static rmj_f32 clamp01(rmj_f32 x) {
    if (x < 0.0f) return 0.0f;
    if (x > 1.0f) return 1.0f;
    return x;
}

/* ==================== Typed Named Blackboard ==================== */

typedef struct bb_entry {
    bool           occupied;
    rmj_u64        hash;
    char           name[RMJ_AI_BB_NAME_MAX];
    rmj_ai_bb_type type;
    union {
        bool     b;
        rmj_i64  i;
        rmj_f32  f;
        rmj_vec3 v3;
        rmj_u64  u;
    } val;
} bb_entry;

struct rmj_ai_blackboard {
    const rmj_allocator* alloc;
    bb_entry*            entries;
    rmj_u32*             slots;     /* Open-addressing hash index -> entry index or UINT32_MAX */
    rmj_u32              capacity;  /* Max keys */
    rmj_u32              slot_cap;  /* Power-of-two hash capacity >= 2 * capacity */
    rmj_u32              count;
};

static rmj_u32 next_pow2_u32(rmj_u32 x) {
    rmj_u32 p = 16U;
    while (p < x && p < (1U << 30U)) p <<= 1U;
    return p;
}

rmj_result rmj_ai_bb_create(const rmj_ai_bb_desc* desc, rmj_ai_blackboard** out_bb) {
    if (!desc || !out_bb || desc->struct_size < sizeof(rmj_ai_bb_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_bb = NULL;
    rmj_u32 cap = desc->max_keys ? desc->max_keys : 64U;
    if (cap > (1U << 24U)) return RMJ_ERR_CAPACITY;
    rmj_u32 scap = next_pow2_u32(cap * 2U);

    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_ai_blackboard* bb = (rmj_ai_blackboard*)rmj_alloc_aligned(
        a, sizeof(*bb), _Alignof(rmj_ai_blackboard), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    if (!bb) return RMJ_ERR_OUT_OF_MEMORY;
    memset(bb, 0, sizeof(*bb));
    bb->alloc = a;
    bb->capacity = cap;
    bb->slot_cap = scap;

    rmj_usize eb = 0U, sb = 0U;
    if (!rmj_mul_size_checked((rmj_usize)cap, sizeof(bb_entry), &eb) ||
        !rmj_mul_size_checked((rmj_usize)scap, sizeof(rmj_u32), &sb)) {
        rmj_ai_bb_destroy(bb);
        return RMJ_ERR_CAPACITY;
    }
    bb->entries = (bb_entry*)rmj_alloc_aligned(a, eb, _Alignof(bb_entry), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    bb->slots = (rmj_u32*)rmj_alloc_aligned(a, sb, _Alignof(rmj_u32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    if (!bb->entries || !bb->slots) {
        rmj_ai_bb_destroy(bb);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    rmj_ai_bb_clear(bb);
    *out_bb = bb;
    return RMJ_OK;
}

void rmj_ai_bb_destroy(rmj_ai_blackboard* bb) {
    if (!bb) return;
    const rmj_allocator* a = bb->alloc;
    if (bb->entries) {
        rmj_free_aligned(a, bb->entries, sizeof(bb_entry) * (rmj_usize)bb->capacity,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    }
    if (bb->slots) {
        rmj_free_aligned(a, bb->slots, sizeof(rmj_u32) * (rmj_usize)bb->slot_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    }
    rmj_free_aligned(a, bb, sizeof(*bb), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
}

void rmj_ai_bb_clear(rmj_ai_blackboard* bb) {
    if (!bb) return;
    memset(bb->entries, 0, sizeof(bb_entry) * (rmj_usize)bb->capacity);
    for (rmj_u32 i = 0U; i < bb->slot_cap; ++i) bb->slots[i] = UINT32_MAX;
    bb->count = 0U;
}

rmj_u32 rmj_ai_bb_count(const rmj_ai_blackboard* bb) { return bb ? bb->count : 0U; }

rmj_usize rmj_ai_bb_memory_bytes(const rmj_ai_blackboard* bb) {
    if (!bb) return 0U;
    return sizeof(*bb) + sizeof(bb_entry) * (rmj_usize)bb->capacity +
           sizeof(rmj_u32) * (rmj_usize)bb->slot_cap;
}

static bool bb_name_valid(const char* name, rmj_usize* out_len) {
    if (!name || name[0] == '\0') return false;
    rmj_usize len = strlen(name);
    if (len == 0U || len >= RMJ_AI_BB_NAME_MAX) return false;
    if (out_len) *out_len = len;
    return true;
}

static bb_entry* bb_find(const rmj_ai_blackboard* bb, const char* name, rmj_u64 hash) {
    rmj_u32 mask = bb->slot_cap - 1U;
    rmj_u32 pos = (rmj_u32)hash & mask;
    for (rmj_u32 probe = 0U; probe < bb->slot_cap; ++probe) {
        rmj_u32 ei = bb->slots[(pos + probe) & mask];
        if (ei == UINT32_MAX) return NULL;
        bb_entry* e = &bb->entries[ei];
        if (e->occupied && e->hash == hash && strcmp(e->name, name) == 0) return e;
    }
    return NULL;
}

static rmj_result bb_upsert(rmj_ai_blackboard* bb, const char* name, rmj_ai_bb_type type, bb_entry** out_e) {
    rmj_usize len = 0U;
    if (!bb || !bb_name_valid(name, &len)) return RMJ_ERR_INVALID_ARG;
    rmj_u64 h = fnv1a_str(name);
    bb_entry* existing = bb_find(bb, name, h);
    if (existing) {
        if (existing->type != type) return RMJ_ERR_INVALID_ARG;
        *out_e = existing;
        return RMJ_OK;
    }
    if (bb->count >= bb->capacity) return RMJ_ERR_CAPACITY;
    rmj_u32 ei = bb->count++;
    bb_entry* e = &bb->entries[ei];
    memset(e, 0, sizeof(*e));
    e->occupied = true;
    e->hash = h;
    e->type = type;
    memcpy(e->name, name, len + 1U);

    rmj_u32 mask = bb->slot_cap - 1U;
    rmj_u32 pos = (rmj_u32)h & mask;
    for (rmj_u32 probe = 0U; probe < bb->slot_cap; ++probe) {
        rmj_u32 idx = (pos + probe) & mask;
        if (bb->slots[idx] == UINT32_MAX) { bb->slots[idx] = ei; break; }
    }
    *out_e = e;
    return RMJ_OK;
}

rmj_result rmj_ai_bb_set_bool(rmj_ai_blackboard* bb, const char* name, bool value) {
    bb_entry* e = NULL;
    rmj_result r = bb_upsert(bb, name, RMJ_AI_BB_BOOL, &e);
    if (rmj_result_is_ok(r)) e->val.b = value;
    return r;
}

rmj_result rmj_ai_bb_set_int(rmj_ai_blackboard* bb, const char* name, rmj_i64 value) {
    bb_entry* e = NULL;
    rmj_result r = bb_upsert(bb, name, RMJ_AI_BB_INT, &e);
    if (rmj_result_is_ok(r)) e->val.i = value;
    return r;
}

rmj_result rmj_ai_bb_set_float(rmj_ai_blackboard* bb, const char* name, rmj_f32 value) {
    if (!isfinite(value)) return RMJ_ERR_INVALID_ARG;
    bb_entry* e = NULL;
    rmj_result r = bb_upsert(bb, name, RMJ_AI_BB_FLOAT, &e);
    if (rmj_result_is_ok(r)) e->val.f = value;
    return r;
}

rmj_result rmj_ai_bb_set_vec3(rmj_ai_blackboard* bb, const char* name, rmj_vec3 value) {
    if (!bb_v3_finite(value)) return RMJ_ERR_INVALID_ARG;
    bb_entry* e = NULL;
    rmj_result r = bb_upsert(bb, name, RMJ_AI_BB_VEC3, &e);
    if (rmj_result_is_ok(r)) e->val.v3 = value;
    return r;
}

rmj_result rmj_ai_bb_set_u64(rmj_ai_blackboard* bb, const char* name, rmj_u64 value) {
    bb_entry* e = NULL;
    rmj_result r = bb_upsert(bb, name, RMJ_AI_BB_U64, &e);
    if (rmj_result_is_ok(r)) e->val.u = value;
    return r;
}

static rmj_result bb_lookup_typed(const rmj_ai_blackboard* bb, const char* name,
                                  rmj_ai_bb_type type, const bb_entry** out_e) {
    if (!bb || !bb_name_valid(name, NULL)) return RMJ_ERR_INVALID_ARG;
    const bb_entry* e = bb_find(bb, name, fnv1a_str(name));
    if (!e) return RMJ_ERR_NOT_FOUND;
    if (e->type != type) return RMJ_ERR_INVALID_ARG;
    *out_e = e;
    return RMJ_OK;
}

rmj_result rmj_ai_bb_get_bool(const rmj_ai_blackboard* bb, const char* name, bool* out_val) {
    if (!out_val) return RMJ_ERR_INVALID_ARG;
    const bb_entry* e = NULL;
    rmj_result r = bb_lookup_typed(bb, name, RMJ_AI_BB_BOOL, &e);
    if (rmj_result_is_ok(r)) *out_val = e->val.b;
    return r;
}

rmj_result rmj_ai_bb_get_int(const rmj_ai_blackboard* bb, const char* name, rmj_i64* out_val) {
    if (!out_val) return RMJ_ERR_INVALID_ARG;
    const bb_entry* e = NULL;
    rmj_result r = bb_lookup_typed(bb, name, RMJ_AI_BB_INT, &e);
    if (rmj_result_is_ok(r)) *out_val = e->val.i;
    return r;
}

rmj_result rmj_ai_bb_get_float(const rmj_ai_blackboard* bb, const char* name, rmj_f32* out_val) {
    if (!out_val) return RMJ_ERR_INVALID_ARG;
    const bb_entry* e = NULL;
    rmj_result r = bb_lookup_typed(bb, name, RMJ_AI_BB_FLOAT, &e);
    if (rmj_result_is_ok(r)) *out_val = e->val.f;
    return r;
}

rmj_result rmj_ai_bb_get_vec3(const rmj_ai_blackboard* bb, const char* name, rmj_vec3* out_val) {
    if (!out_val) return RMJ_ERR_INVALID_ARG;
    const bb_entry* e = NULL;
    rmj_result r = bb_lookup_typed(bb, name, RMJ_AI_BB_VEC3, &e);
    if (rmj_result_is_ok(r)) *out_val = e->val.v3;
    return r;
}

rmj_result rmj_ai_bb_get_u64(const rmj_ai_blackboard* bb, const char* name, rmj_u64* out_val) {
    if (!out_val) return RMJ_ERR_INVALID_ARG;
    const bb_entry* e = NULL;
    rmj_result r = bb_lookup_typed(bb, name, RMJ_AI_BB_U64, &e);
    if (rmj_result_is_ok(r)) *out_val = e->val.u;
    return r;
}

bool rmj_ai_bb_has(const rmj_ai_blackboard* bb, const char* name) {
    if (!bb || !bb_name_valid(name, NULL)) return false;
    return bb_find(bb, name, fnv1a_str(name)) != NULL;
}

/* ==================== Perception & Decaying Memory ==================== */

struct rmj_ai_perception {
    const rmj_allocator*     alloc;
    rmj_ai_perception_config cfg;
    rmj_f32                  sight_cos;
    rmj_ai_memory_entry*     memories;
    rmj_u32                  max_memories;
};

rmj_result rmj_ai_perception_create(const rmj_ai_perception_desc* desc, rmj_ai_perception** out_perc) {
    if (!desc || !out_perc || desc->struct_size < sizeof(rmj_ai_perception_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_perc = NULL;
    const rmj_ai_perception_config* c = &desc->config;
    if (!isfinite(c->sight_range) || c->sight_range < 0.0f ||
        !isfinite(c->sight_half_angle_rad) || c->sight_half_angle_rad < 0.0f || c->sight_half_angle_rad > RMJ_PI ||
        !isfinite(c->close_sense_radius) || c->close_sense_radius < 0.0f ||
        !isfinite(c->hearing_range) || c->hearing_range < 0.0f ||
        !isfinite(c->hearing_threshold) || c->hearing_threshold < 0.0f ||
        !isfinite(c->memory_max_age) || c->memory_max_age < 0.0f ||
        !isfinite(c->memory_decay_rate) || c->memory_decay_rate < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }

    rmj_u32 max_m = desc->max_memories ? desc->max_memories : 16U;
    rmj_usize mb = 0U;
    if (!rmj_mul_size_checked((rmj_usize)max_m, sizeof(rmj_ai_memory_entry), &mb)) {
        return RMJ_ERR_CAPACITY;
    }
    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_ai_perception* p = (rmj_ai_perception*)rmj_alloc_aligned(
        a, sizeof(*p), _Alignof(rmj_ai_perception), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    if (!p) return RMJ_ERR_OUT_OF_MEMORY;
    memset(p, 0, sizeof(*p));
    p->alloc = a;
    p->cfg = *c;
    if (p->cfg.channel_filter == 0U) p->cfg.channel_filter = 0xFFFFFFFFU;
    if (p->cfg.memory_max_age == 0.0f) p->cfg.memory_max_age = 10.0f;
    if (p->cfg.memory_decay_rate == 0.0f) p->cfg.memory_decay_rate = 1.0f / p->cfg.memory_max_age;
    p->sight_cos = cosf(p->cfg.sight_half_angle_rad);
    p->max_memories = max_m;
    p->memories = (rmj_ai_memory_entry*)rmj_alloc_aligned(a, mb, _Alignof(rmj_ai_memory_entry),
                                                          RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    if (!p->memories) {
        rmj_ai_perception_destroy(p);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(p->memories, 0, mb);
    *out_perc = p;
    return RMJ_OK;
}

void rmj_ai_perception_destroy(rmj_ai_perception* perc) {
    if (!perc) return;
    const rmj_allocator* a = perc->alloc;
    if (perc->memories) {
        rmj_free_aligned(a, perc->memories, sizeof(rmj_ai_memory_entry) * (rmj_usize)perc->max_memories,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    }
    rmj_free_aligned(a, perc, sizeof(*perc), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
}

void rmj_ai_perception_clear(rmj_ai_perception* perc) {
    if (!perc) return;
    memset(perc->memories, 0, sizeof(rmj_ai_memory_entry) * (rmj_usize)perc->max_memories);
}

rmj_usize rmj_ai_perception_memory_bytes(const rmj_ai_perception* perc) {
    if (!perc) return 0U;
    return sizeof(*perc) + sizeof(rmj_ai_memory_entry) * (rmj_usize)perc->max_memories;
}

static rmj_f32 memory_priority(const rmj_ai_memory_entry* m) {
    return m->confidence * (1.0f + (m->threat_score > 0.0f ? m->threat_score : 0.0f));
}

rmj_result rmj_ai_perception_update(rmj_ai_perception* perc,
                                    rmj_vec3 eye_pos,
                                    rmj_vec3 forward_dir,
                                    const rmj_ai_stimulus* stimuli,
                                    rmj_u32 stimulus_count,
                                    rmj_ai_los_fn los_fn,
                                    void* los_user_data,
                                    rmj_f32 dt) {
    if (!perc || !bb_v3_finite(eye_pos) || !bb_v3_finite(forward_dir) || !isfinite(dt) || dt < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (stimulus_count > 0U && !stimuli) return RMJ_ERR_INVALID_ARG;

    rmj_f32 fl2 = rmj_v3_len_sq(forward_dir);
    rmj_vec3 fwd = (fl2 > 1e-8f) ? rmj_v3_scale(forward_dir, 1.0f / sqrtf(fl2)) : rmj_v3(0.0f, 0.0f, -1.0f);

    /* Age & decay existing memories */
    for (rmj_u32 i = 0U; i < perc->max_memories; ++i) {
        rmj_ai_memory_entry* m = &perc->memories[i];
        if (!m->active) continue;
        m->sensed_this_tick = false;
        m->age += dt;
        rmj_f32 old_conf = m->confidence;
        rmj_f32 decay = perc->cfg.memory_decay_rate * dt;
        m->confidence = (old_conf > decay) ? (old_conf - decay) : 0.0f;
        if (m->confidence <= 1e-4f || m->age > perc->cfg.memory_max_age) {
            m->active = false;
            m->threat_score = 0.0f;
        } else if (old_conf > 1e-6f && m->threat_score > 0.0f) {
            m->threat_score *= (m->confidence / old_conf);
        }
    }

    for (rmj_u32 si = 0U; si < stimulus_count; ++si) {
        const rmj_ai_stimulus* s = &stimuli[si];
        if (!bb_v3_finite(s->position) || !bb_v3_finite(s->velocity) ||
            !isfinite(s->intensity) || !isfinite(s->threat_weight) || s->intensity <= 0.0f) {
            continue;
        }
        rmj_u32 ch = s->channel_mask ? s->channel_mask : 1U;
        if ((ch & perc->cfg.channel_filter) == 0U) continue;

        bool sensed = false;
        rmj_f32 conf = 0.0f;
        rmj_vec3 delta = rmj_v3_sub(s->position, eye_pos);
        rmj_f32 dist = rmj_v3_len(delta);

        if (s->kind == RMJ_AI_STIM_DIRECT) {
            sensed = true;
            conf = clamp01(s->intensity);
        } else if (s->kind == RMJ_AI_STIM_SIGHT) {
            rmj_f32 eff_range = perc->cfg.sight_range * s->intensity;
            bool in_close = (perc->cfg.close_sense_radius > 0.0f && dist <= perc->cfg.close_sense_radius);
            bool in_cone = false;
            if (dist <= eff_range) {
                if (dist < 1e-4f) {
                    in_cone = true;
                } else {
                    rmj_f32 dot = rmj_v3_dot(fwd, rmj_v3_scale(delta, 1.0f / dist));
                    in_cone = (dot >= perc->sight_cos);
                }
            }
            if (in_close || in_cone) {
                bool los_ok = (!los_fn) || los_fn(los_user_data, eye_pos, s->position);
                if (los_ok) {
                    sensed = true;
                    rmj_f32 range_den = (eff_range > perc->cfg.close_sense_radius) ? eff_range : perc->cfg.close_sense_radius;
                    conf = (range_den > 1e-4f) ? clamp01(1.0f - (dist / range_den) * 0.5f) : 1.0f;
                }
            }
        } else if (s->kind == RMJ_AI_STIM_SOUND) {
            rmj_f32 eff_range = perc->cfg.hearing_range;
            if (eff_range > 0.0f && dist <= eff_range) {
                rmj_f32 atten = s->intensity * (1.0f - (dist / eff_range));
                if (atten >= perc->cfg.hearing_threshold && atten > 0.0f) {
                    sensed = true;
                    conf = clamp01(atten);
                }
            }
        }

        if (!sensed) continue;

        /* Find existing slot, free slot, or weakest slot to evict */
        rmj_u32 target_idx = UINT32_MAX;
        rmj_u32 free_idx = UINT32_MAX;
        rmj_u32 weak_idx = 0U;
        rmj_f32 weak_prio = 1e30f;
        for (rmj_u32 i = 0U; i < perc->max_memories; ++i) {
            const rmj_ai_memory_entry* m = &perc->memories[i];
            if (m->active && m->entity_id == s->entity_id) { target_idx = i; break; }
            if (!m->active && free_idx == UINT32_MAX) free_idx = i;
            if (m->active) {
                rmj_f32 pr = memory_priority(m);
                if (pr < weak_prio) { weak_prio = pr; weak_idx = i; }
            }
        }
        rmj_f32 new_threat = (s->threat_weight > 0.0f) ? (s->threat_weight * conf) : 0.0f;
        rmj_f32 new_prio = conf * (1.0f + new_threat);
        if (target_idx == UINT32_MAX) {
            if (free_idx != UINT32_MAX) {
                target_idx = free_idx;
            } else if (new_prio > weak_prio) {
                target_idx = weak_idx;
            } else {
                continue;
            }
        }

        rmj_ai_memory_entry* m = &perc->memories[target_idx];
        m->active = true;
        m->entity_id = s->entity_id;
        m->last_kind = s->kind;
        m->last_known_pos = s->position;
        m->last_known_vel = s->velocity;
        m->age = 0.0f;
        if (m->sensed_this_tick) {
            if (conf > m->confidence) m->confidence = conf;
            if (new_threat > m->threat_score) m->threat_score = new_threat;
        } else {
            m->confidence = conf;
            m->threat_score = new_threat;
        }
        m->sensed_this_tick = true;
    }
    return RMJ_OK;
}

rmj_u32 rmj_ai_perception_memory_count(const rmj_ai_perception* perc) {
    if (!perc) return 0U;
    rmj_u32 n = 0U;
    for (rmj_u32 i = 0U; i < perc->max_memories; ++i) {
        if (perc->memories[i].active) n++;
    }
    return n;
}

bool rmj_ai_perception_find_memory(const rmj_ai_perception* perc,
                                   rmj_u64 entity_id,
                                   rmj_ai_memory_entry* out_entry) {
    if (!perc) return false;
    for (rmj_u32 i = 0U; i < perc->max_memories; ++i) {
        if (perc->memories[i].active && perc->memories[i].entity_id == entity_id) {
            if (out_entry) *out_entry = perc->memories[i];
            return true;
        }
    }
    return false;
}

bool rmj_ai_perception_get_best_threat(const rmj_ai_perception* perc, rmj_ai_memory_entry* out_entry) {
    if (!perc) return false;
    rmj_u32 best_i = UINT32_MAX;
    rmj_f32 best_score = 0.0f;
    for (rmj_u32 i = 0U; i < perc->max_memories; ++i) {
        const rmj_ai_memory_entry* m = &perc->memories[i];
        if (!m->active) continue;
        rmj_f32 sc = m->threat_score * (0.25f + 0.75f * m->confidence);
        if (isfinite(sc) && sc > best_score) { best_score = sc; best_i = i; }
    }
    if (best_i == UINT32_MAX) return false;
    if (out_entry) *out_entry = perc->memories[best_i];
    return true;
}

/* ==================== Behavior Tree ==================== */

struct rmj_ai_bt_tree {
    const rmj_allocator* alloc;
    rmj_ai_bt_node_desc* nodes;
    rmj_u32              node_count;
    rmj_u32              root_index;
    _Atomic rmj_u32      ref_count;
};

typedef struct bt_node_state {
    rmj_u32 running_child;
    rmj_u32 repeat_done;
    rmj_u32 child_status_mask; /* Bit k*2: 0=running, 1=success, 2=failure */
} bt_node_state;

struct rmj_ai_bt_instance {
    const rmj_allocator*  alloc;
    const rmj_ai_bt_tree* tree;
    bt_node_state*        states;
    rmj_u32               node_count;
};

static void bt_tree_free_raw(rmj_ai_bt_tree* tree) {
    if (!tree) return;
    const rmj_allocator* a = tree->alloc;
    if (tree->nodes) {
        rmj_free_aligned(a, tree->nodes, sizeof(rmj_ai_bt_node_desc) * (rmj_usize)tree->node_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    }
    rmj_free_aligned(a, tree, sizeof(*tree), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
}

static void bt_tree_release(rmj_ai_bt_tree* tree) {
    if (!tree) return;
    rmj_u32 prev = atomic_fetch_sub_explicit(&tree->ref_count, 1U, memory_order_acq_rel);
    if (prev == 1U) {
        bt_tree_free_raw(tree);
    }
}

typedef struct bt_val_frame {
    rmj_u32 node_idx;
    rmj_u32 next_child;
} bt_val_frame;

static bool bt_validate_iterative(const rmj_ai_bt_node_desc* nodes, rmj_u32 node_count,
                                  rmj_u32 start_idx, rmj_u8* color, bool enforce_max_depth,
                                  bt_val_frame* stack, rmj_u32 stack_cap) {
    (void)node_count;
    rmj_u32 sp = 0U;
    color[start_idx] = 1U;
    stack[sp++] = (bt_val_frame){ start_idx, 0U };
    if (enforce_max_depth && sp > RMJ_AI_BT_MAX_DEPTH) return false;

    while (sp > 0U) {
        bt_val_frame* f = &stack[sp - 1U];
        const rmj_ai_bt_node_desc* n = &nodes[f->node_idx];
        if (f->next_child < n->child_count) {
            rmj_u32 child = n->children[f->next_child++];
            if (color[child] == 1U) return false; /* Cycle */
            if (color[child] == 2U) continue;
            if (sp >= stack_cap) return false;
            if (enforce_max_depth && (sp + 1U) > RMJ_AI_BT_MAX_DEPTH) return false;
            color[child] = 1U;
            stack[sp++] = (bt_val_frame){ child, 0U };
        } else {
            color[f->node_idx] = 2U;
            sp--;
        }
    }
    return true;
}

rmj_result rmj_ai_bt_create(const rmj_ai_bt_desc* desc, rmj_ai_bt_tree** out_tree) {
    if (!desc || !out_tree || desc->struct_size < sizeof(rmj_ai_bt_desc) ||
        !desc->nodes || desc->node_count == 0U || desc->root_index >= desc->node_count) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_tree = NULL;
    if (desc->node_count > RMJ_AI_BT_MAX_NODES) return RMJ_ERR_CAPACITY;

    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_u8* parent_seen = (rmj_u8*)rmj_alloc_aligned(a, (rmj_usize)desc->node_count, _Alignof(rmj_u8),
                                                     RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
    rmj_u8* color = (rmj_u8*)rmj_alloc_aligned(a, (rmj_usize)desc->node_count, _Alignof(rmj_u8),
                                               RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
    bt_val_frame* vstack = (bt_val_frame*)rmj_alloc_aligned(
        a, sizeof(bt_val_frame) * (rmj_usize)desc->node_count,
        _Alignof(bt_val_frame), RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
    if (!parent_seen || !color || !vstack) {
        if (parent_seen) rmj_free_aligned(a, parent_seen, (rmj_usize)desc->node_count, RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
        if (color)       rmj_free_aligned(a, color,       (rmj_usize)desc->node_count, RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
        if (vstack)      rmj_free_aligned(a, vstack,      sizeof(bt_val_frame) * (rmj_usize)desc->node_count,
                                          RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(parent_seen, 0, (rmj_usize)desc->node_count);
    memset(color, 0, (rmj_usize)desc->node_count);

    bool valid = true;
    for (rmj_u32 i = 0U; i < desc->node_count && valid; ++i) {
        const rmj_ai_bt_node_desc* n = &desc->nodes[i];
        if (n->child_count > RMJ_AI_BT_MAX_CHILDREN) { valid = false; break; }
        switch (n->type) {
            case RMJ_AI_BT_SEQUENCE:
            case RMJ_AI_BT_SELECTOR:
            case RMJ_AI_BT_PARALLEL:
                if (n->child_count == 0U) valid = false;
                break;
            case RMJ_AI_BT_INVERTER:
            case RMJ_AI_BT_SUCCEEDER:
            case RMJ_AI_BT_REPEAT:
                if (n->child_count != 1U) valid = false;
                break;
            case RMJ_AI_BT_CONDITION:
            case RMJ_AI_BT_ACTION:
                if (n->child_count != 0U) valid = false;
                break;
            default:
                valid = false;
                break;
        }
        for (rmj_u32 c = 0U; c < n->child_count && valid; ++c) {
            rmj_u32 ch = n->children[c];
            if (ch >= desc->node_count || ch == desc->root_index || parent_seen[ch] != 0U) {
                valid = false; /* Out-of-range, root back-edge, or shared DAG node (multi-parent) */
                break;
            }
            parent_seen[ch] = 1U;
        }
    }

    if (valid) {
        /* Validate depth & acyclicity starting from root_index first */
        valid = bt_validate_iterative(desc->nodes, desc->node_count, desc->root_index,
                                      color, true, vstack, desc->node_count);
    }
    for (rmj_u32 i = 0U; i < desc->node_count && valid; ++i) {
        if (color[i] == 0U) {
            valid = bt_validate_iterative(desc->nodes, desc->node_count, i,
                                          color, false, vstack, desc->node_count);
        }
    }
    rmj_free_aligned(a, parent_seen, (rmj_usize)desc->node_count, RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
    rmj_free_aligned(a, color,       (rmj_usize)desc->node_count, RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
    rmj_free_aligned(a, vstack,      sizeof(bt_val_frame) * (rmj_usize)desc->node_count,
                     RMJ_ALLOC_SCRATCH, RMJ_MEM_AI);
    if (!valid) return RMJ_ERR_INVALID_ARG;

    rmj_usize nb = 0U;
    if (!rmj_mul_size_checked((rmj_usize)desc->node_count, sizeof(rmj_ai_bt_node_desc), &nb)) {
        return RMJ_ERR_CAPACITY;
    }
    rmj_ai_bt_tree* t = (rmj_ai_bt_tree*)rmj_alloc_aligned(a, sizeof(*t), _Alignof(rmj_ai_bt_tree),
                                                           RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    if (!t) return RMJ_ERR_OUT_OF_MEMORY;
    memset(t, 0, sizeof(*t));
    t->alloc = a;
    t->node_count = desc->node_count;
    t->root_index = desc->root_index;
    atomic_init(&t->ref_count, 1U);
    t->nodes = (rmj_ai_bt_node_desc*)rmj_alloc_aligned(a, nb, _Alignof(rmj_ai_bt_node_desc),
                                                       RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    if (!t->nodes) {
        bt_tree_free_raw(t);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memcpy(t->nodes, desc->nodes, nb);
    *out_tree = t;
    return RMJ_OK;
}

void rmj_ai_bt_destroy(rmj_ai_bt_tree* tree) {
    bt_tree_release(tree);
}

rmj_result rmj_ai_bt_instance_create(const rmj_ai_bt_tree* tree,
                                     const rmj_allocator* alloc,
                                     rmj_ai_bt_instance** out_inst) {
    if (!tree || !out_inst) return RMJ_ERR_INVALID_ARG;
    *out_inst = NULL;
    const rmj_allocator* a = alloc ? alloc : tree->alloc;
    rmj_usize sb = 0U;
    if (!rmj_mul_size_checked((rmj_usize)tree->node_count, sizeof(bt_node_state), &sb)) {
        return RMJ_ERR_CAPACITY;
    }
    rmj_ai_bt_instance* inst = (rmj_ai_bt_instance*)rmj_alloc_aligned(
        a, sizeof(*inst), _Alignof(rmj_ai_bt_instance), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    if (!inst) return RMJ_ERR_OUT_OF_MEMORY;
    memset(inst, 0, sizeof(*inst));
    inst->alloc = a;
    inst->node_count = tree->node_count;
    inst->states = (bt_node_state*)rmj_alloc_aligned(a, sb, _Alignof(bt_node_state),
                                                     RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    if (!inst->states) {
        rmj_ai_bt_instance_destroy(inst);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    /* Retain shared immutable tree reference so destroying tree before instance is safe */
    atomic_fetch_add_explicit(&((rmj_ai_bt_tree*)(uintptr_t)tree)->ref_count, 1U, memory_order_relaxed);
    inst->tree = tree;
    rmj_ai_bt_instance_reset(inst);
    *out_inst = inst;
    return RMJ_OK;
}

void rmj_ai_bt_instance_destroy(rmj_ai_bt_instance* inst) {
    if (!inst) return;
    const rmj_allocator* a = inst->alloc;
    rmj_ai_bt_tree* tree = (rmj_ai_bt_tree*)(uintptr_t)inst->tree;
    if (inst->states) {
        rmj_free_aligned(a, inst->states, sizeof(bt_node_state) * (rmj_usize)inst->node_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    }
    rmj_free_aligned(a, inst, sizeof(*inst), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AI);
    if (tree) bt_tree_release(tree);
}

void rmj_ai_bt_instance_reset(rmj_ai_bt_instance* inst) {
    if (!inst) return;
    memset(inst->states, 0, sizeof(bt_node_state) * (rmj_usize)inst->node_count);
}

rmj_usize rmj_ai_bt_instance_memory_bytes(const rmj_ai_bt_instance* inst) {
    if (!inst) return 0U;
    return sizeof(*inst) + sizeof(bt_node_state) * (rmj_usize)inst->node_count;
}

static void bt_reset_subtree_iter(rmj_ai_bt_instance* inst, rmj_u32 root_idx) {
    rmj_u32 stack_idx[RMJ_AI_BT_MAX_DEPTH + 1U];
    rmj_u32 stack_cur[RMJ_AI_BT_MAX_DEPTH + 1U];
    rmj_u32 sp = 0U;
    inst->states[root_idx] = (bt_node_state){ 0U, 0U, 0U };
    stack_idx[sp] = root_idx;
    stack_cur[sp] = 0U;
    sp++;
    while (sp > 0U) {
        rmj_u32 idx = stack_idx[sp - 1U];
        const rmj_ai_bt_node_desc* n = &inst->tree->nodes[idx];
        if (stack_cur[sp - 1U] < n->child_count) {
            rmj_u32 child = n->children[stack_cur[sp - 1U]++];
            inst->states[child] = (bt_node_state){ 0U, 0U, 0U };
            if (sp <= RMJ_AI_BT_MAX_DEPTH) {
                stack_idx[sp] = child;
                stack_cur[sp] = 0U;
                sp++;
            }
        } else {
            sp--;
        }
    }
}

typedef struct bt_eval_frame {
    rmj_u32 node_idx;
    rmj_u32 cursor;
    rmj_u8  entered;
    rmj_u8  par_succ;
    rmj_u8  par_fail;
} bt_eval_frame;

static rmj_ai_bt_status bt_eval_iterative(rmj_ai_bt_instance* inst, rmj_u32 root_idx,
                                          rmj_ai_blackboard* bb, const rmj_ai_bt_callbacks* cbs,
                                          rmj_f32 dt) {
    bt_eval_frame stack[RMJ_AI_BT_MAX_DEPTH + 1U];
    rmj_u32 sp = 0U;
    stack[sp++] = (bt_eval_frame){ root_idx, 0U, 0U, 0U, 0U };
    bool has_result = false;
    rmj_ai_bt_status last_res = RMJ_AI_BT_FAILURE;

    while (sp > 0U) {
        bt_eval_frame* f = &stack[sp - 1U];
        const rmj_ai_bt_node_desc* n = &inst->tree->nodes[f->node_idx];
        bt_node_state* st = &inst->states[f->node_idx];

        if (!f->entered) {
            f->entered = 1U;
            switch (n->type) {
                case RMJ_AI_BT_SEQUENCE:
                case RMJ_AI_BT_SELECTOR:
                    f->cursor = st->running_child;
                    if (f->cursor >= n->child_count) {
                        st->running_child = 0U;
                        last_res = (n->type == RMJ_AI_BT_SEQUENCE) ? RMJ_AI_BT_SUCCESS : RMJ_AI_BT_FAILURE;
                        has_result = true;
                        sp--;
                        continue;
                    }
                    if (sp > RMJ_AI_BT_MAX_DEPTH) {
                        last_res = RMJ_AI_BT_FAILURE; has_result = true; sp--; continue;
                    }
                    stack[sp++] = (bt_eval_frame){ n->children[f->cursor], 0U, 0U, 0U, 0U };
                    continue;

                case RMJ_AI_BT_PARALLEL:
                    f->cursor = 0U;
                    f->par_succ = 0U;
                    f->par_fail = 0U;
                    while (f->cursor < n->child_count) {
                        rmj_u32 shift = f->cursor * 2U;
                        rmj_u32 prev = (st->child_status_mask >> shift) & 3U;
                        if (prev == 1U) { f->par_succ++; f->cursor++; continue; }
                        if (prev == 2U) { f->par_fail++; f->cursor++; continue; }
                        break;
                    }
                    if (f->cursor < n->child_count) {
                        if (sp > RMJ_AI_BT_MAX_DEPTH) {
                            last_res = RMJ_AI_BT_FAILURE; has_result = true; sp--; continue;
                        }
                        stack[sp++] = (bt_eval_frame){ n->children[f->cursor], 0U, 0U, 0U, 0U };
                        continue;
                    }
                    /* All children already resolved */
                    has_result = true;
                    break;

                case RMJ_AI_BT_INVERTER:
                case RMJ_AI_BT_SUCCEEDER:
                case RMJ_AI_BT_REPEAT:
                    if (sp > RMJ_AI_BT_MAX_DEPTH) {
                        last_res = RMJ_AI_BT_FAILURE; has_result = true; sp--; continue;
                    }
                    stack[sp++] = (bt_eval_frame){ n->children[0], 0U, 0U, 0U, 0U };
                    continue;

                case RMJ_AI_BT_CONDITION:
                    last_res = (cbs && cbs->cond_fn && cbs->cond_fn(cbs->user_data, bb, n->leaf_tag))
                        ? RMJ_AI_BT_SUCCESS : RMJ_AI_BT_FAILURE;
                    has_result = true;
                    sp--;
                    continue;

                case RMJ_AI_BT_ACTION:
                    last_res = (cbs && cbs->action_fn)
                        ? cbs->action_fn(cbs->user_data, bb, n->leaf_tag, dt)
                        : RMJ_AI_BT_FAILURE;
                    has_result = true;
                    sp--;
                    continue;

                default:
                    last_res = RMJ_AI_BT_FAILURE;
                    has_result = true;
                    sp--;
                    continue;
            }
        }

        if (!has_result) {
            last_res = RMJ_AI_BT_FAILURE;
            sp--;
            has_result = true;
            continue;
        }
        rmj_ai_bt_status r = last_res;
        has_result = false;

        switch (n->type) {
            case RMJ_AI_BT_SEQUENCE:
                if (r == RMJ_AI_BT_RUNNING) {
                    st->running_child = f->cursor;
                    last_res = RMJ_AI_BT_RUNNING; has_result = true; sp--;
                } else if (r == RMJ_AI_BT_FAILURE) {
                    st->running_child = 0U;
                    last_res = RMJ_AI_BT_FAILURE; has_result = true; sp--;
                } else {
                    f->cursor++;
                    if (f->cursor < n->child_count) {
                        if (sp > RMJ_AI_BT_MAX_DEPTH) {
                            last_res = RMJ_AI_BT_FAILURE; has_result = true; sp--;
                        } else {
                            stack[sp++] = (bt_eval_frame){ n->children[f->cursor], 0U, 0U, 0U, 0U };
                        }
                    } else {
                        st->running_child = 0U;
                        last_res = RMJ_AI_BT_SUCCESS; has_result = true; sp--;
                    }
                }
                break;

            case RMJ_AI_BT_SELECTOR:
                if (r == RMJ_AI_BT_RUNNING) {
                    st->running_child = f->cursor;
                    last_res = RMJ_AI_BT_RUNNING; has_result = true; sp--;
                } else if (r == RMJ_AI_BT_SUCCESS) {
                    st->running_child = 0U;
                    last_res = RMJ_AI_BT_SUCCESS; has_result = true; sp--;
                } else {
                    f->cursor++;
                    if (f->cursor < n->child_count) {
                        if (sp > RMJ_AI_BT_MAX_DEPTH) {
                            last_res = RMJ_AI_BT_FAILURE; has_result = true; sp--;
                        } else {
                            stack[sp++] = (bt_eval_frame){ n->children[f->cursor], 0U, 0U, 0U, 0U };
                        }
                    } else {
                        st->running_child = 0U;
                        last_res = RMJ_AI_BT_FAILURE; has_result = true; sp--;
                    }
                }
                break;

            case RMJ_AI_BT_PARALLEL: {
                if (f->cursor < n->child_count) {
                    rmj_u32 shift = f->cursor * 2U;
                    if (r == RMJ_AI_BT_SUCCESS) {
                        st->child_status_mask |= (1U << shift);
                        f->par_succ++;
                    } else if (r == RMJ_AI_BT_FAILURE) {
                        st->child_status_mask |= (2U << shift);
                        f->par_fail++;
                    }
                    f->cursor++;
                }
                while (f->cursor < n->child_count) {
                    rmj_u32 shift = f->cursor * 2U;
                    rmj_u32 prev = (st->child_status_mask >> shift) & 3U;
                    if (prev == 1U) { f->par_succ++; f->cursor++; continue; }
                    if (prev == 2U) { f->par_fail++; f->cursor++; continue; }
                    break;
                }
                if (f->cursor < n->child_count) {
                    if (sp > RMJ_AI_BT_MAX_DEPTH) {
                        last_res = RMJ_AI_BT_FAILURE; has_result = true; sp--;
                    } else {
                        stack[sp++] = (bt_eval_frame){ n->children[f->cursor], 0U, 0U, 0U, 0U };
                    }
                } else {
                    bool done_fail = (n->failure_policy == RMJ_AI_BT_PAR_REQUIRE_ONE && f->par_fail > 0U) ||
                                     (n->failure_policy == RMJ_AI_BT_PAR_REQUIRE_ALL && f->par_fail == n->child_count);
                    bool done_succ = (n->success_policy == RMJ_AI_BT_PAR_REQUIRE_ONE && f->par_succ > 0U) ||
                                     (n->success_policy == RMJ_AI_BT_PAR_REQUIRE_ALL && f->par_succ == n->child_count);
                    if (done_fail || done_succ) {
                        bt_reset_subtree_iter(inst, f->node_idx);
                        last_res = done_fail ? RMJ_AI_BT_FAILURE : RMJ_AI_BT_SUCCESS;
                    } else if ((rmj_u32)f->par_succ + (rmj_u32)f->par_fail == n->child_count) {
                        bt_reset_subtree_iter(inst, f->node_idx);
                        last_res = RMJ_AI_BT_FAILURE;
                    } else {
                        last_res = RMJ_AI_BT_RUNNING;
                    }
                    has_result = true;
                    sp--;
                }
                break;
            }

            case RMJ_AI_BT_INVERTER:
                if (r == RMJ_AI_BT_SUCCESS) last_res = RMJ_AI_BT_FAILURE;
                else if (r == RMJ_AI_BT_FAILURE) last_res = RMJ_AI_BT_SUCCESS;
                else last_res = RMJ_AI_BT_RUNNING;
                has_result = true; sp--;
                break;

            case RMJ_AI_BT_SUCCEEDER:
                last_res = (r == RMJ_AI_BT_RUNNING) ? RMJ_AI_BT_RUNNING : RMJ_AI_BT_SUCCESS;
                has_result = true; sp--;
                break;

            case RMJ_AI_BT_REPEAT:
                if (r == RMJ_AI_BT_RUNNING) {
                    last_res = RMJ_AI_BT_RUNNING;
                } else if (r == RMJ_AI_BT_FAILURE) {
                    st->repeat_done = 0U;
                    last_res = RMJ_AI_BT_FAILURE;
                } else if (n->repeat_count > 0U && ++st->repeat_done >= n->repeat_count) {
                    st->repeat_done = 0U;
                    last_res = RMJ_AI_BT_SUCCESS;
                } else {
                    last_res = RMJ_AI_BT_RUNNING;
                }
                has_result = true; sp--;
                break;

            default:
                last_res = RMJ_AI_BT_FAILURE;
                has_result = true; sp--;
                break;
        }
    }
    return last_res;
}

rmj_result rmj_ai_bt_tick(rmj_ai_bt_instance* inst,
                          rmj_ai_blackboard* bb,
                          const rmj_ai_bt_callbacks* cbs,
                          rmj_f32 dt,
                          rmj_ai_bt_status* out_status) {
    if (!inst || !out_status || !isfinite(dt) || dt < 0.0f) return RMJ_ERR_INVALID_ARG;
    *out_status = bt_eval_iterative(inst, inst->tree->root_index, bb, cbs, dt);
    return RMJ_OK;
}

/* ==================== Utility AI Scorer ==================== */

static rmj_f32 eval_curve(const rmj_ai_consideration* c) {
    rmj_f32 span = c->max_val - c->min_val;
    rmj_f32 t = (fabsf(span) > 1e-8f) ? clamp01((c->input - c->min_val) / span) : 0.0f;
    rmj_f32 y = t;
    switch (c->curve) {
        case RMJ_AI_CURVE_LINEAR:
            y = t;
            break;
        case RMJ_AI_CURVE_QUADRATIC: {
            rmj_f32 expv = (c->exponent > 0.0f) ? c->exponent : 2.0f;
            y = powf(t, expv);
            break;
        }
        case RMJ_AI_CURVE_LOGISTIC: {
            rmj_f32 k = (c->exponent > 0.0f) ? c->exponent : 10.0f;
            rmj_f32 mid = (c->midpoint > 0.0f) ? clamp01(c->midpoint) : 0.5f;
            y = 1.0f / (1.0f + expf(-k * (t - mid)));
            break;
        }
        case RMJ_AI_CURVE_STEP: {
            rmj_f32 mid = (c->midpoint > 0.0f) ? clamp01(c->midpoint) : 0.5f;
            y = (t >= mid) ? 1.0f : 0.0f;
            break;
        }
        default:
            y = 0.0f;
            break;
    }
    if (c->invert) y = 1.0f - y;
    return clamp01(y);
}

rmj_result rmj_ai_utility_eval(const rmj_ai_utility_action* actions,
                               rmj_u32 action_count,
                               rmj_f32* out_scores,
                               rmj_u32* out_best_index,
                               rmj_f32* out_best_score) {
    if (!actions || action_count == 0U || action_count > RMJ_AI_UTILITY_MAX_ACT) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_u32 best_i = 0U;
    rmj_f32 best_s = -1.0f;
    for (rmj_u32 i = 0U; i < action_count; ++i) {
        const rmj_ai_utility_action* a = &actions[i];
        if (a->consideration_count > 0U && !a->considerations) return RMJ_ERR_INVALID_ARG;
        if (!isfinite(a->weight) || a->weight < 0.0f) return RMJ_ERR_INVALID_ARG;
        rmj_f32 w = (a->weight > 0.0f) ? a->weight : 1.0f;
        rmj_f32 score = 1.0f;
        if (a->consideration_count > 0U) {
            for (rmj_u32 c = 0U; c < a->consideration_count; ++c) {
                if (!isfinite(a->considerations[c].input) ||
                    !isfinite(a->considerations[c].min_val) ||
                    !isfinite(a->considerations[c].max_val)) {
                    return RMJ_ERR_INVALID_ARG;
                }
                score *= eval_curve(&a->considerations[c]);
                if (score <= 0.0f) break;
            }
            /* Multiplicative compensation factor avoids unfairly penalizing multi-factor actions */
            if (score > 0.0f && a->consideration_count > 1U) {
                rmj_f32 mod_factor = 1.0f - (1.0f / (rmj_f32)a->consideration_count);
                rmj_f32 makeup = (1.0f - score) * mod_factor;
                score = score + (makeup * score);
            }
        }
        score *= w;
        if (out_scores) out_scores[i] = score;
        if (score > best_s) { best_s = score; best_i = i; }
    }
    if (out_best_index) *out_best_index = best_i;
    if (out_best_score) *out_best_score = best_s;
    return RMJ_OK;
}
