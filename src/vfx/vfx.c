#include "ramanuj/vfx/vfx.h"

#include <math.h>
#include <stdatomic.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

_Static_assert(sizeof(rmj_vfx_particle) == 64U, "rmj_vfx_particle std430 size must be 64 bytes");
_Static_assert(offsetof(rmj_vfx_particle, vel_life) == 16U, "vel_life offset mismatch");
_Static_assert(offsetof(rmj_vfx_particle, color) == 32U, "color offset mismatch");
_Static_assert(offsetof(rmj_vfx_particle, size_rot_seed) == 48U, "size_rot_seed offset mismatch");
_Static_assert(sizeof(rmj_vfx_sim_ubo) == 176U, "rmj_vfx_sim_ubo std140 size must be 176 bytes");
_Static_assert(offsetof(rmj_vfx_sim_ubo, cone_params) == 160U, "cone_params offset mismatch");
_Static_assert(sizeof(rmj_vfx_gpu_pc) == 16U, "rmj_vfx_gpu_pc size must be 16 bytes");

struct rmj_vfx_system_def {
    const rmj_allocator*  alloc;
    rmj_vfx_emitter_desc* emitters;
    rmj_u32               emitter_count;
    _Atomic rmj_u32       ref_count;
};

typedef struct vfx_emitter_state {
    rmj_vfx_particle*     particles;
    rmj_u32               capacity;
    rmj_u32               alive_count;
    rmj_f32               spawn_accum;
    rmj_u32               pending_burst;
    rmj_u32               rng_state;
    rmj_u32               spawn_cursor;
    rmj_vfx_ribbon_point* ribbon_ring;
    rmj_u32               ribbon_cap;
    rmj_u32               ribbon_head;
    rmj_u32               ribbon_count;
    rmj_f32               ribbon_sample_accum;
    rmj_f32               elapsed;
} vfx_emitter_state;

typedef struct vfx_instance_slot {
    bool                      active;
    rmj_vfx_instance_h        handle;
    const rmj_vfx_system_def* def;
    rmj_vec3                  world_pos;
    vfx_emitter_state         emitters[RMJ_VFX_MAX_EMITTERS_PER_SYS];
    rmj_u32                   emitter_count;
} vfx_instance_slot;

struct rmj_vfx_runtime {
    const rmj_allocator* alloc;
    rmj_u32              max_instances;
    rmj_vfx_quality_tier quality;
    rmj_vfx_collision_fn collision_fn;
    void*                collision_user_data;
    rmj_handle_pool      handles;
    vfx_instance_slot*   instances;
    rmj_vfx_stats        stats;
};

static bool vfx_v3_finite(rmj_vec3 v) { return isfinite(v.x) && isfinite(v.y) && isfinite(v.z); }
static bool vfx_v4_finite(rmj_vec4 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z) && isfinite(v.w);
}

static rmj_f32 quality_mul(rmj_vfx_quality_tier t) {
    switch (t) {
        case RMJ_VFX_QUALITY_LOW:    return 0.25f;
        case RMJ_VFX_QUALITY_MEDIUM: return 0.50f;
        case RMJ_VFX_QUALITY_HIGH:   return 1.00f;
        case RMJ_VFX_QUALITY_ULTRA:  return 1.00f;
        default:                     return 1.00f;
    }
}

static rmj_u32 vfx_rng_u32(rmj_u32* s) {
    *s = (*s * 747796405U) + 2891336453U;
    rmj_u32 word = ((*s >> ((*s >> 28U) + 4U)) ^ *s) * 277803737U;
    return (word >> 22U) ^ word;
}

static rmj_f32 vfx_rng_f01(rmj_u32* s) {
    return (rmj_f32)(vfx_rng_u32(s) >> 8) * (1.0f / 16777216.0f);
}

static rmj_vec4 vfx_lerp4(rmj_vec4 a, rmj_vec4 b, rmj_f32 t) {
    return rmj_v4(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t,
                  a.z + (b.z - a.z) * t, a.w + (b.w - a.w) * t);
}

static void vfx_def_release(rmj_vfx_system_def* def) {
    if (!def) return;
    if (atomic_fetch_sub_explicit(&def->ref_count, 1U, memory_order_acq_rel) == 1U) {
        const rmj_allocator* a = def->alloc;
        if (def->emitters) {
            rmj_free_aligned(a, def->emitters,
                             sizeof(rmj_vfx_emitter_desc) * (rmj_usize)def->emitter_count,
                             RMJ_ALLOC_PERSISTENT, RMJ_MEM_VFX);
        }
        rmj_free_aligned(a, def, sizeof(*def), RMJ_ALLOC_PERSISTENT, RMJ_MEM_VFX);
    }
}

rmj_result rmj_vfx_system_create(const rmj_vfx_system_desc* desc, rmj_vfx_system_def** out_def) {
    if (!desc || !out_def || desc->struct_size < sizeof(rmj_vfx_system_desc) ||
        !desc->emitters || desc->emitter_count == 0U ||
        desc->emitter_count > RMJ_VFX_MAX_EMITTERS_PER_SYS) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_def = NULL;

    for (rmj_u32 i = 0U; i < desc->emitter_count; ++i) {
        const rmj_vfx_emitter_desc* e = &desc->emitters[i];
        if ((rmj_u32)e->renderer > RMJ_VFX_RENDER_MESH ||
            (rmj_u32)e->sim_mode > RMJ_VFX_SIM_GPU_COMPUTE ||
            (rmj_u32)e->shape > RMJ_VFX_SHAPE_CONE ||
            e->max_particles == 0U || e->max_particles > 1048576U ||
            !isfinite(e->spawn_rate) || e->spawn_rate < 0.0f ||
            !isfinite(e->duration) || e->duration < 0.0f ||
            !vfx_v3_finite(e->local_offset) || !vfx_v3_finite(e->shape_extents) ||
            (e->shape == RMJ_VFX_SHAPE_SPHERE && e->shape_extents.x < 0.0f) ||
            (e->shape == RMJ_VFX_SHAPE_BOX && (e->shape_extents.x < 0.0f || e->shape_extents.y < 0.0f || e->shape_extents.z < 0.0f)) ||
            !isfinite(e->cone_angle_rad) || e->cone_angle_rad < 0.0f || e->cone_angle_rad > RMJ_PI ||
            !vfx_v3_finite(e->base_velocity) || !isfinite(e->velocity_spread) ||
            !isfinite(e->life_min) || !isfinite(e->life_max) ||
            e->life_min <= 0.0f || e->life_max < e->life_min ||
            !isfinite(e->size_start) || !isfinite(e->size_end) ||
            !isfinite(e->spin_rad_s) ||
            !vfx_v4_finite(e->color_start) || !vfx_v4_finite(e->color_mid) || !vfx_v4_finite(e->color_end) ||
            !isfinite(e->emissive_scale) || !vfx_v3_finite(e->gravity) ||
            !isfinite(e->drag) || e->drag < 0.0f ||
            !isfinite(e->noise_amp) || !isfinite(e->noise_freq) ||
            !isfinite(e->ground_plane_y) ||
            !isfinite(e->bounce_restitution) || e->bounce_restitution < 0.0f || e->bounce_restitution > 1.0f ||
            !isfinite(e->ribbon_width) || e->ribbon_width < 0.0f) {
            return RMJ_ERR_INVALID_ARG;
        }
    }

    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_usize eb = 0U;
    if (!rmj_mul_size_checked((rmj_usize)desc->emitter_count, sizeof(rmj_vfx_emitter_desc), &eb)) {
        return RMJ_ERR_CAPACITY;
    }
    rmj_vfx_system_def* def = (rmj_vfx_system_def*)rmj_alloc_aligned(
        a, sizeof(*def), _Alignof(rmj_vfx_system_def), RMJ_ALLOC_PERSISTENT, RMJ_MEM_VFX);
    if (!def) return RMJ_ERR_OUT_OF_MEMORY;
    memset(def, 0, sizeof(*def));
    def->alloc = a;
    def->emitter_count = desc->emitter_count;
    atomic_init(&def->ref_count, 1U);
    def->emitters = (rmj_vfx_emitter_desc*)rmj_alloc_aligned(
        a, eb, _Alignof(rmj_vfx_emitter_desc), RMJ_ALLOC_PERSISTENT, RMJ_MEM_VFX);
    if (!def->emitters) {
        rmj_free_aligned(a, def, sizeof(*def), RMJ_ALLOC_PERSISTENT, RMJ_MEM_VFX);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memcpy(def->emitters, desc->emitters, eb);
    *out_def = def;
    return RMJ_OK;
}

void rmj_vfx_system_destroy(rmj_vfx_system_def* def) { vfx_def_release(def); }

rmj_u32 rmj_vfx_system_emitter_count(const rmj_vfx_system_def* def) {
    return def ? def->emitter_count : 0U;
}

rmj_result rmj_vfx_system_get_emitter_desc(const rmj_vfx_system_def* def,
                                           rmj_u32 emitter_index,
                                           rmj_vfx_emitter_desc* out_desc) {
    if (!def || !out_desc || emitter_index >= def->emitter_count) return RMJ_ERR_INVALID_ARG;
    *out_desc = def->emitters[emitter_index];
    return RMJ_OK;
}

rmj_result rmj_vfx_build_sim_ubo(const rmj_vfx_emitter_desc* em,
                                 rmj_vec3 emitter_world_pos,
                                 rmj_f32 dt,
                                 rmj_vfx_sim_ubo* out_ubo) {
    if (!em || !out_ubo || !vfx_v3_finite(emitter_world_pos) || !isfinite(dt) || dt < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_vec3 origin = rmj_v3_add(emitter_world_pos, em->local_offset);
    out_ubo->emitter_pos_dt  = rmj_v4(origin.x, origin.y, origin.z, dt);
    out_ubo->gravity_drag    = rmj_v4(em->gravity.x, em->gravity.y, em->gravity.z, em->drag);
    out_ubo->shape_ext_type  = rmj_v4(em->shape_extents.x, em->shape_extents.y, em->shape_extents.z,
                                      (rmj_f32)em->shape);
    out_ubo->vel_base_spread = rmj_v4(em->base_velocity.x, em->base_velocity.y, em->base_velocity.z,
                                      em->velocity_spread);
    out_ubo->life_noise      = rmj_v4(em->life_min, em->life_max, em->noise_amp, em->noise_freq);
    out_ubo->size_plane      = rmj_v4(em->size_start, em->size_end, em->ground_plane_y,
                                      em->bounce_restitution);
    out_ubo->color_start     = em->color_start;
    out_ubo->color_mid       = em->color_mid;
    out_ubo->color_end       = em->color_end;
    out_ubo->misc_flags      = rmj_v4(em->emissive_scale, em->spin_rad_s,
                                      em->ground_plane_enabled ? 1.0f : 0.0f,
                                      em->kill_on_collide ? 1.0f : 0.0f);
    out_ubo->cone_params     = rmj_v4(em->cone_angle_rad, 0.0f, 0.0f, 0.0f);
    return RMJ_OK;
}

static void vfx_slot_free(rmj_vfx_runtime* rt, vfx_instance_slot* s) {
    for (rmj_u32 ei = 0U; ei < s->emitter_count; ++ei) {
        vfx_emitter_state* es = &s->emitters[ei];
        if (es->particles && es->capacity > 0U) {
            rmj_free_aligned(rt->alloc, es->particles,
                             sizeof(rmj_vfx_particle) * (rmj_usize)es->capacity,
                             RMJ_ALLOC_PERSISTENT, RMJ_MEM_VFX);
            es->particles = NULL;
            es->capacity = 0U;
        }
        if (es->ribbon_ring && es->ribbon_cap > 0U) {
            rmj_free_aligned(rt->alloc, es->ribbon_ring,
                             sizeof(rmj_vfx_ribbon_point) * (rmj_usize)es->ribbon_cap,
                             RMJ_ALLOC_PERSISTENT, RMJ_MEM_VFX);
            es->ribbon_ring = NULL;
            es->ribbon_cap = 0U;
        }
    }
    if (s->def) {
        vfx_def_release((rmj_vfx_system_def*)(uintptr_t)s->def);
        s->def = NULL;
    }
    s->emitter_count = 0U;
    s->active = false;
}

void rmj_vfx_runtime_destroy(rmj_vfx_runtime* rt) {
    if (!rt) return;
    if (rt->instances) {
        for (rmj_u32 i = 0U; i < rt->max_instances; ++i) {
            if (rt->instances[i].active) vfx_slot_free(rt, &rt->instances[i]);
        }
        rmj_free_aligned(rt->alloc, rt->instances,
                         sizeof(vfx_instance_slot) * (rmj_usize)rt->max_instances,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_VFX);
    }
    rmj_handle_pool_destroy(&rt->handles);
    rmj_free_aligned(rt->alloc, rt, sizeof(*rt), RMJ_ALLOC_PERSISTENT, RMJ_MEM_VFX);
}

rmj_result rmj_vfx_runtime_create(const rmj_vfx_runtime_desc* desc, rmj_vfx_runtime** out_rt) {
    if (!desc || !out_rt || desc->struct_size < sizeof(rmj_vfx_runtime_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_rt = NULL;
    rmj_u32 max_i = desc->max_instances ? desc->max_instances : 128U;
    if (max_i > (1U << 20U)) return RMJ_ERR_CAPACITY;
    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_usize ib = 0U;
    if (!rmj_mul_size_checked((rmj_usize)max_i, sizeof(vfx_instance_slot), &ib)) {
        return RMJ_ERR_CAPACITY;
    }
    rmj_vfx_runtime* rt = (rmj_vfx_runtime*)rmj_alloc_aligned(
        a, sizeof(*rt), _Alignof(rmj_vfx_runtime), RMJ_ALLOC_PERSISTENT, RMJ_MEM_VFX);
    if (!rt) return RMJ_ERR_OUT_OF_MEMORY;
    memset(rt, 0, sizeof(*rt));
    rt->alloc = a;
    rt->max_instances = max_i;
    rt->quality = ((rmj_u32)desc->quality_tier <= RMJ_VFX_QUALITY_ULTRA)
        ? desc->quality_tier : RMJ_VFX_QUALITY_HIGH;
    rt->collision_fn = desc->collision_fn;
    rt->collision_user_data = desc->collision_user_data;
    rt->instances = (vfx_instance_slot*)rmj_alloc_aligned(
        a, ib, _Alignof(vfx_instance_slot), RMJ_ALLOC_PERSISTENT, RMJ_MEM_VFX);
    if (!rt->instances) { rmj_vfx_runtime_destroy(rt); return RMJ_ERR_OUT_OF_MEMORY; }
    memset(rt->instances, 0, ib);

    rmj_handle_pool_desc hpd = RMJ_DESC_INIT(rmj_handle_pool_desc);
    hpd.alloc = a; hpd.initial_capacity = max_i; hpd.tag = RMJ_MEM_VFX;
    rmj_result hr = rmj_handle_pool_init(&rt->handles, &hpd);
    if (!rmj_result_is_ok(hr)) { rmj_vfx_runtime_destroy(rt); return hr; }
    *out_rt = rt;
    return RMJ_OK;
}

void rmj_vfx_runtime_set_quality(rmj_vfx_runtime* rt, rmj_vfx_quality_tier tier) {
    if (!rt || (rmj_u32)tier > RMJ_VFX_QUALITY_ULTRA) return;
    rt->quality = tier;
}

rmj_result rmj_vfx_spawn(rmj_vfx_runtime* rt, const rmj_vfx_system_def* def,
                         rmj_vec3 world_pos, rmj_vfx_instance_h* out_inst) {
    if (!rt || !def || !out_inst || !vfx_v3_finite(world_pos)) return RMJ_ERR_INVALID_ARG;
    *out_inst = RMJ_VFX_INSTANCE_INVALID;

    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&rt->handles, &h);
    if (!rmj_result_is_ok(r) || h.index >= rt->max_instances) {
        if (rmj_result_is_ok(r)) (void)rmj_handle_pool_free(&rt->handles, h);
        return rmj_result_is_ok(r) ? RMJ_ERR_CAPACITY : r;
    }

    vfx_instance_slot* s = &rt->instances[h.index];
    memset(s, 0, sizeof(*s));
    s->handle.handle = h;
    s->world_pos = world_pos;
    atomic_fetch_add_explicit(&((rmj_vfx_system_def*)(uintptr_t)def)->ref_count, 1U, memory_order_relaxed);
    s->def = def;
    s->emitter_count = def->emitter_count;
    s->active = true;

    for (rmj_u32 ei = 0U; ei < def->emitter_count; ++ei) {
        const rmj_vfx_emitter_desc* em = &def->emitters[ei];
        vfx_emitter_state* es = &s->emitters[ei];
        rmj_usize pb = 0U;
        if (!rmj_mul_size_checked((rmj_usize)em->max_particles, sizeof(rmj_vfx_particle), &pb)) {
            vfx_slot_free(rt, s);
            (void)rmj_handle_pool_free(&rt->handles, h);
            return RMJ_ERR_CAPACITY;
        }
        es->particles = (rmj_vfx_particle*)rmj_alloc_aligned(
            rt->alloc, pb, _Alignof(rmj_vfx_particle), RMJ_ALLOC_PERSISTENT, RMJ_MEM_VFX);
        if (!es->particles) {
            vfx_slot_free(rt, s);
            (void)rmj_handle_pool_free(&rt->handles, h);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        memset(es->particles, 0, pb);
        es->capacity = em->max_particles;
        es->rng_state = (em->seed ? em->seed : 0x9E3779B9U) ^ (h.generation * 2654435761U) ^ (ei * 40503U);
        if (es->rng_state == 0U) es->rng_state = 1U;

        if (em->renderer == RMJ_VFX_RENDER_RIBBON) {
            rmj_u32 rc = em->ribbon_max_points ? em->ribbon_max_points : 32U;
            if (rc > 1024U) rc = 1024U;
            rmj_usize rb = (rmj_usize)rc * sizeof(rmj_vfx_ribbon_point);
            es->ribbon_ring = (rmj_vfx_ribbon_point*)rmj_alloc_aligned(
                rt->alloc, rb, _Alignof(rmj_vfx_ribbon_point), RMJ_ALLOC_PERSISTENT, RMJ_MEM_VFX);
            if (!es->ribbon_ring) {
                vfx_slot_free(rt, s);
                (void)rmj_handle_pool_free(&rt->handles, h);
                return RMJ_ERR_OUT_OF_MEMORY;
            }
            memset(es->ribbon_ring, 0, rb);
            es->ribbon_cap = rc;
        }
    }

    out_inst->handle = h;
    return RMJ_OK;
}

rmj_result rmj_vfx_despawn(rmj_vfx_runtime* rt, rmj_vfx_instance_h inst) {
    if (!rt) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&rt->handles, inst.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    vfx_slot_free(rt, &rt->instances[inst.handle.index]);
    return rmj_handle_pool_free(&rt->handles, inst.handle);
}

rmj_result rmj_vfx_set_position(rmj_vfx_runtime* rt, rmj_vfx_instance_h inst, rmj_vec3 world_pos) {
    if (!rt || !vfx_v3_finite(world_pos)) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&rt->handles, inst.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    rt->instances[inst.handle.index].world_pos = world_pos;
    return RMJ_OK;
}

rmj_result rmj_vfx_emit_burst(rmj_vfx_runtime* rt, rmj_vfx_instance_h inst,
                              rmj_u32 emitter_index, rmj_u32 count) {
    if (!rt) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&rt->handles, inst.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    vfx_instance_slot* s = &rt->instances[inst.handle.index];
    if (emitter_index >= s->emitter_count) return RMJ_ERR_INVALID_ARG;
    rmj_u32 cur = s->emitters[emitter_index].pending_burst;
    s->emitters[emitter_index].pending_burst = (UINT32_MAX - cur < count) ? UINT32_MAX : (cur + count);
    return RMJ_OK;
}

rmj_result rmj_vfx_spawn_event_burst(rmj_vfx_runtime* rt, const rmj_vfx_system_def* def,
                                     rmj_vec3 world_pos, rmj_u32 burst_count,
                                     rmj_vfx_instance_h* out_inst) {
    rmj_result r = rmj_vfx_spawn(rt, def, world_pos, out_inst);
    if (!rmj_result_is_ok(r)) return r;
    for (rmj_u32 ei = 0U; ei < def->emitter_count; ++ei) {
        (void)rmj_vfx_emit_burst(rt, *out_inst, ei, burst_count);
    }
    return RMJ_OK;
}

static void spawn_one_particle(const rmj_vfx_emitter_desc* em, vfx_emitter_state* es,
                               rmj_vec3 world_pos, rmj_vfx_particle* p) {
    rmj_vec3 origin = rmj_v3_add(world_pos, em->local_offset);
    rmj_f32 rx = vfx_rng_f01(&es->rng_state) * 2.0f - 1.0f;
    rmj_f32 ry = vfx_rng_f01(&es->rng_state) * 2.0f - 1.0f;
    rmj_f32 rz = vfx_rng_f01(&es->rng_state) * 2.0f - 1.0f;
    rmj_f32 rvx = vfx_rng_f01(&es->rng_state) * 2.0f - 1.0f;
    rmj_f32 rvy = vfx_rng_f01(&es->rng_state) * 2.0f - 1.0f;
    rmj_f32 rvz = vfx_rng_f01(&es->rng_state) * 2.0f - 1.0f;
    rmj_vec3 off = rmj_v3(0.0f, 0.0f, 0.0f);
    rmj_vec3 vel = rmj_v3(em->base_velocity.x + rvx * em->velocity_spread,
                          em->base_velocity.y + rvy * em->velocity_spread,
                          em->base_velocity.z + rvz * em->velocity_spread);

    if (em->shape == RMJ_VFX_SHAPE_BOX) {
        off = rmj_v3(rx * em->shape_extents.x, ry * em->shape_extents.y, rz * em->shape_extents.z);
    } else if (em->shape == RMJ_VFX_SHAPE_SPHERE) {
        rmj_vec3 d = rmj_v3(rx, ry, rz);
        rmj_f32 l = rmj_v3_len(d);
        rmj_f32 rad = (em->shape_extents.x > 0.0f) ? em->shape_extents.x : 0.0f;
        rmj_f32 r = rad * vfx_rng_f01(&es->rng_state);
        if (l > 1e-4f) off = rmj_v3_scale(d, r / l);
    } else if (em->shape == RMJ_VFX_SHAPE_CONE) {
        rmj_f32 al = rmj_v3_len(em->shape_extents);
        rmj_vec3 n = (al > 1e-4f) ? rmj_v3_scale(em->shape_extents, 1.0f / al) : rmj_v3(0.0f, 1.0f, 0.0f);
        rmj_vec3 ref = (fabsf(n.y) < 0.99f) ? rmj_v3(0.0f, 1.0f, 0.0f) : rmj_v3(1.0f, 0.0f, 0.0f);
        rmj_vec3 t = rmj_v3_norm(rmj_v3_cross(ref, n));
        rmj_vec3 b = rmj_v3_cross(n, t);
        rmj_f32 phi = vfx_rng_f01(&es->rng_state) * RMJ_TAU;
        rmj_f32 half_ang = em->cone_angle_rad;
        if (half_ang < 0.0f) half_ang = 0.0f;
        if (half_ang > RMJ_PI) half_ang = RMJ_PI;
        rmj_f32 cos_max = cosf(half_ang);
        rmj_f32 cos_th = cos_max + (1.0f - cos_max) * vfx_rng_f01(&es->rng_state);
        rmj_f32 sin_th_sq = 1.0f - cos_th * cos_th;
        rmj_f32 sin_th = sqrtf(sin_th_sq > 0.0f ? sin_th_sq : 0.0f);
        rmj_vec3 dir = rmj_v3_add(
            rmj_v3_add(rmj_v3_scale(t, cosf(phi) * sin_th), rmj_v3_scale(b, sinf(phi) * sin_th)),
            rmj_v3_scale(n, cos_th));
        rmj_f32 base_spd = rmj_v3_len(em->base_velocity);
        if (base_spd > 1e-4f || em->velocity_spread != 0.0f) {
            rmj_f32 spd = base_spd + rvx * em->velocity_spread;
            if (spd < 0.0f) spd = 0.0f;
            vel = rmj_v3_scale(dir, spd);
        }
    }

    rmj_f32 life = em->life_min + (em->life_max - em->life_min) * vfx_rng_f01(&es->rng_state);
    rmj_f32 seed01 = vfx_rng_f01(&es->rng_state);

    p->pos_age = rmj_v4(origin.x + off.x, origin.y + off.y, origin.z + off.z, 0.0f);
    p->vel_life = rmj_v4(vel.x, vel.y, vel.z, life);
    p->color = em->color_start;
    p->size_rot_seed = rmj_v4(em->size_start, seed01 * RMJ_TAU, em->spin_rad_s, seed01);
}

rmj_result rmj_vfx_runtime_step(rmj_vfx_runtime* rt, rmj_f32 dt) {
    if (!rt || !isfinite(dt) || dt < 0.0f) return RMJ_ERR_INVALID_ARG;
    rmj_f32 qmul = quality_mul(rt->quality);
    rt->stats.live_instances = 0U;
    rt->stats.total_alive_particles = 0U;
    rt->stats.memory_bytes = sizeof(*rt) + sizeof(vfx_instance_slot) * (rmj_usize)rt->max_instances;

    for (rmj_u32 ii = 0U; ii < rt->max_instances; ++ii) {
        vfx_instance_slot* s = &rt->instances[ii];
        if (!s->active) continue;
        rt->stats.live_instances++;

        for (rmj_u32 ei = 0U; ei < s->emitter_count; ++ei) {
            const rmj_vfx_emitter_desc* em = &s->def->emitters[ei];
            vfx_emitter_state* es = &s->emitters[ei];
            rt->stats.memory_bytes += sizeof(rmj_vfx_particle) * (rmj_usize)es->capacity +
                                      sizeof(rmj_vfx_ribbon_point) * (rmj_usize)es->ribbon_cap;

            if (em->sim_mode == RMJ_VFX_SIM_GPU_COMPUTE) continue; /* Driven by Vulkan compute backend */

            es->elapsed += dt;
            rmj_u32 eff_cap = (rmj_u32)((rmj_f32)es->capacity * qmul);
            if (eff_cap == 0U && es->capacity > 0U) eff_cap = 1U;

            bool emitting = em->looping || em->duration == 0.0f || es->elapsed <= em->duration;
            rmj_u32 want_spawn = es->pending_burst;
            es->pending_burst = 0U;
            if (emitting && em->spawn_rate > 0.0f && dt > 0.0f) {
                es->spawn_accum += em->spawn_rate * qmul * dt;
                rmj_u32 rate_n = (rmj_u32)floorf(es->spawn_accum);
                es->spawn_accum -= (rmj_f32)rate_n;
                want_spawn += rate_n;
            }

            /* Record ribbon trail head sample */
            if (em->renderer == RMJ_VFX_RENDER_RIBBON && es->ribbon_ring && es->ribbon_cap > 0U && dt > 0.0f) {
                for (rmj_u32 ri = 0U; ri < es->ribbon_cap; ++ri) {
                    if (es->ribbon_ring[ri].life > 0.0f) es->ribbon_ring[ri].age += dt;
                }
                es->ribbon_sample_accum += dt;
                if (es->ribbon_sample_accum >= 0.03f) {
                    es->ribbon_sample_accum = 0.0f;
                    rmj_vfx_ribbon_point* rp = &es->ribbon_ring[es->ribbon_head];
                    rp->pos = rmj_v3_add(s->world_pos, em->local_offset);
                    rp->width = (em->ribbon_width > 0.0f) ? em->ribbon_width : em->size_start;
                    rp->color = em->color_start;
                    rp->age = 0.0f;
                    rp->life = em->life_max;
                    es->ribbon_head = (es->ribbon_head + 1U) % es->ribbon_cap;
                    if (es->ribbon_count < es->ribbon_cap) es->ribbon_count++;
                }
            }

            /* Spawn into dead slots up to eff_cap */
            rmj_u32 alive = 0U;
            for (rmj_u32 pi = 0U; pi < es->capacity; ++pi) {
                rmj_vfx_particle* p = &es->particles[pi];
                if (p->vel_life.w <= 0.0f) {
                    if (want_spawn > 0U && alive < eff_cap) {
                        spawn_one_particle(em, es, s->world_pos, p);
                        want_spawn--;
                        rt->stats.total_spawned++;
                    } else {
                        continue;
                    }
                } else if (dt > 0.0f) {
                    p->pos_age.w += dt;
                    if (p->pos_age.w >= p->vel_life.w) {
                        p->vel_life.w = 0.0f;
                        continue;
                    }
                    rmj_vec3 prev = rmj_v3(p->pos_age.x, p->pos_age.y, p->pos_age.z);
                    rmj_vec3 vel  = rmj_v3(p->vel_life.x, p->vel_life.y, p->vel_life.z);
                    vel = rmj_v3_add(vel, rmj_v3_scale(em->gravity, dt));
                    if (em->noise_amp != 0.0f) {
                        rmj_f32 ph = (p->pos_age.w + p->size_rot_seed.w * 17.3f) * em->noise_freq;
                        vel.x += sinf(ph + prev.z * 0.5f) * em->noise_amp * dt;
                        vel.y += cosf(ph * 1.3f + prev.x * 0.5f) * em->noise_amp * dt;
                        vel.z += sinf(ph * 0.9f + prev.y * 0.5f) * em->noise_amp * dt;
                    }
                    rmj_f32 damp = 1.0f - em->drag * dt;
                    if (damp < 0.0f) damp = 0.0f;
                    vel = rmj_v3_scale(vel, damp);
                    rmj_vec3 next = rmj_v3_add(prev, rmj_v3_scale(vel, dt));

                    if (em->ground_plane_enabled && next.y < em->ground_plane_y) {
                        rt->stats.total_collisions++;
                        if (em->kill_on_collide) {
                            p->vel_life.w = 0.0f;
                            continue;
                        }
                        next.y = em->ground_plane_y;
                        if (vel.y < 0.0f) vel.y = -vel.y * em->bounce_restitution;
                    }
                    if (rt->collision_fn) {
                        rmj_vfx_collision_hit hit = { 0 };
                        rt->collision_fn(rt->collision_user_data, prev, next, &hit);
                        if (hit.hit) {
                            rt->stats.total_collisions++;
                            if (hit.kill || em->kill_on_collide) {
                                p->vel_life.w = 0.0f;
                                continue;
                            }
                            next = hit.point;
                            rmj_f32 vn = rmj_v3_dot(vel, hit.normal);
                            if (vn < 0.0f) {
                                rmj_f32 e = (hit.restitution > 0.0f) ? hit.restitution : em->bounce_restitution;
                                vel = rmj_v3_sub(vel, rmj_v3_scale(hit.normal, (1.0f + e) * vn));
                            }
                        }
                    }

                    rmj_f32 tn = p->pos_age.w / p->vel_life.w;
                    p->pos_age = rmj_v4(next.x, next.y, next.z, p->pos_age.w);
                    p->vel_life = rmj_v4(vel.x, vel.y, vel.z, p->vel_life.w);
                    p->color = (tn < 0.5f)
                        ? vfx_lerp4(em->color_start, em->color_mid, tn * 2.0f)
                        : vfx_lerp4(em->color_mid, em->color_end, (tn - 0.5f) * 2.0f);
                    p->size_rot_seed.x = em->size_start + (em->size_end - em->size_start) * tn;
                    p->size_rot_seed.y += p->size_rot_seed.z * dt;
                }
                alive++;
            }
            es->alive_count = alive;
            rt->stats.total_alive_particles += alive;
        }
    }
    return RMJ_OK;
}

rmj_result rmj_vfx_get_particles(const rmj_vfx_runtime* rt, rmj_vfx_instance_h inst,
                                 rmj_u32 emitter_index, const rmj_vfx_particle** out_ptr,
                                 rmj_u32* out_capacity, rmj_u32* out_alive_count) {
    if (!rt || !out_ptr) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&rt->handles, inst.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    const vfx_instance_slot* s = &rt->instances[inst.handle.index];
    if (emitter_index >= s->emitter_count) return RMJ_ERR_INVALID_ARG;
    const vfx_emitter_state* es = &s->emitters[emitter_index];
    *out_ptr = es->particles;
    if (out_capacity) *out_capacity = es->capacity;
    if (out_alive_count) *out_alive_count = es->alive_count;
    return RMJ_OK;
}

rmj_result rmj_vfx_get_ribbon_points(const rmj_vfx_runtime* rt, rmj_vfx_instance_h inst,
                                     rmj_u32 emitter_index, rmj_vfx_ribbon_point* out_points,
                                     rmj_u32 max_points, rmj_u32* out_count) {
    if (!rt || !out_count || (max_points > 0U && !out_points)) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&rt->handles, inst.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    const vfx_instance_slot* s = &rt->instances[inst.handle.index];
    if (emitter_index >= s->emitter_count) return RMJ_ERR_INVALID_ARG;
    const vfx_emitter_state* es = &s->emitters[emitter_index];
    if (!es->ribbon_ring || es->ribbon_count == 0U || max_points == 0U) { *out_count = 0U; return RMJ_OK; }

    rmj_u32 total = es->ribbon_count;
    rmj_u32 start = (es->ribbon_head + es->ribbon_cap - total) % es->ribbon_cap;
    rmj_u32 written = 0U;
    for (rmj_u32 i = 0U; i < total && written < max_points; ++i) {
        const rmj_vfx_ribbon_point* rp = &es->ribbon_ring[(start + i) % es->ribbon_cap];
        if (rp->life <= 0.0f || rp->age >= rp->life) continue;
        out_points[written++] = *rp;
    }
    *out_count = written;
    return RMJ_OK;
}

void rmj_vfx_runtime_get_stats(const rmj_vfx_runtime* rt, rmj_vfx_stats* out_stats) {
    if (!rt || !out_stats) return;
    *out_stats = rt->stats;
}
