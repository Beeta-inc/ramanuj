#include "ramanuj/vfx/vfx.h"

#include <math.h>
#include <stdatomic.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* Strict field-by-field binary layout assertions matching shaders/vfx_sim.comp */
_Static_assert(sizeof(rmj_vfx_particle) == 64U, "rmj_vfx_particle must be 64B");
_Static_assert(_Alignof(rmj_vfx_particle) == 16U, "rmj_vfx_particle must be 16B aligned");
_Static_assert(offsetof(rmj_vfx_particle, pos_age) == 0U, "pos_age");
_Static_assert(offsetof(rmj_vfx_particle, vel_life) == 16U, "vel_life");
_Static_assert(offsetof(rmj_vfx_particle, color) == 32U, "color");
_Static_assert(offsetof(rmj_vfx_particle, size_rot_seed) == 48U, "size_rot_seed");

_Static_assert(sizeof(rmj_vfx_sim_ubo) == 256U, "rmj_vfx_sim_ubo must be 256B");
_Static_assert(_Alignof(rmj_vfx_sim_ubo) == 16U, "rmj_vfx_sim_ubo must be 16B aligned");
_Static_assert(offsetof(rmj_vfx_sim_ubo, emitter_pos_dt) == 0U, "emitter_pos_dt");
_Static_assert(offsetof(rmj_vfx_sim_ubo, gravity_drag) == 16U, "gravity_drag");
_Static_assert(offsetof(rmj_vfx_sim_ubo, shape_ext_type) == 32U, "shape_ext_type");
_Static_assert(offsetof(rmj_vfx_sim_ubo, vel_base_spread) == 48U, "vel_base_spread");
_Static_assert(offsetof(rmj_vfx_sim_ubo, life_noise) == 64U, "life_noise");
_Static_assert(offsetof(rmj_vfx_sim_ubo, size_plane) == 80U, "size_plane");
_Static_assert(offsetof(rmj_vfx_sim_ubo, color_start) == 96U, "color_start");
_Static_assert(offsetof(rmj_vfx_sim_ubo, color_mid) == 112U, "color_mid");
_Static_assert(offsetof(rmj_vfx_sim_ubo, color_end) == 128U, "color_end");
_Static_assert(offsetof(rmj_vfx_sim_ubo, misc_flags) == 144U, "misc_flags");
_Static_assert(offsetof(rmj_vfx_sim_ubo, cone_shell_emissive) == 160U, "cone_shell_emissive");
_Static_assert(offsetof(rmj_vfx_sim_ubo, wind_alpha) == 176U, "wind_alpha");
_Static_assert(offsetof(rmj_vfx_sim_ubo, attractor_pos_str) == 192U, "attractor_pos_str");
_Static_assert(offsetof(rmj_vfx_sim_ubo, attractor_rad_pad) == 208U, "attractor_rad_pad");
_Static_assert(offsetof(rmj_vfx_sim_ubo, vortex_axis_str) == 224U, "vortex_axis_str");
_Static_assert(offsetof(rmj_vfx_sim_ubo, vortex_origin_pad) == 240U, "vortex_origin_pad");

_Static_assert(sizeof(rmj_vfx_gpu_pc) == 16U, "rmj_vfx_gpu_pc must be 16B");
_Static_assert(sizeof(rmj_vfx_draw_indirect_cmd) == 16U, "rmj_vfx_draw_indirect_cmd must be 16B");
_Static_assert(sizeof(rmj_vfx_ribbon_point) == 48U, "rmj_vfx_ribbon_point must be 48B");
_Static_assert(_Alignof(rmj_vfx_ribbon_point) == 16U, "rmj_vfx_ribbon_point must be 16B aligned");

struct rmj_vfx_system_def {
    const rmj_allocator*  alloc;
    rmj_vfx_emitter_desc* emitters;
    rmj_u32               emitter_count;
    _Atomic rmj_u32       ref_count;
};

typedef struct vfx_sub_spawn_req {
    rmj_u32  target_emitter;
    rmj_vec3 pos;
    rmj_u32  count;
} vfx_sub_spawn_req;

typedef struct vfx_emitter_state {
    rmj_vfx_particle*     particles;
    rmj_u32               capacity;
    rmj_u32               alive_count;
    rmj_f32               spawn_accum;
    rmj_u32               pending_burst;
    rmj_u32               rng_state;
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
    const rmj_allocator*  alloc;
    rmj_u32               max_instances;
    rmj_vfx_quality_tier  quality;
    rmj_vfx_collision_fn  collision_fn;
    void*                 collision_user_data;
    rmj_handle_pool       handles;
    vfx_instance_slot*    instances;
    rmj_vfx_event_record* events;
    rmj_u32               event_cap;
    rmj_u32               event_count;
    rmj_vfx_stats         stats;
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

static bool validate_emitter_desc(const rmj_vfx_emitter_desc* e, rmj_u32 emitter_count) {
    if ((rmj_u32)e->renderer > RMJ_VFX_RENDER_MESH ||
        (rmj_u32)e->sim_mode > RMJ_VFX_SIM_GPU_COMPUTE ||
        (rmj_u32)e->shape > RMJ_VFX_SHAPE_RING ||
        e->max_particles == 0U || e->max_particles > 1048576U ||
        !isfinite(e->spawn_rate) || e->spawn_rate < 0.0f ||
        !isfinite(e->duration) || e->duration < 0.0f ||
        !vfx_v3_finite(e->local_offset) || !vfx_v3_finite(e->shape_extents) ||
        ((e->shape == RMJ_VFX_SHAPE_SPHERE || e->shape == RMJ_VFX_SHAPE_RING) && e->shape_extents.x < 0.0f) ||
        (e->shape == RMJ_VFX_SHAPE_RING && e->shape_extents.y < 0.0f) ||
        (e->shape == RMJ_VFX_SHAPE_BOX && (e->shape_extents.x < 0.0f || e->shape_extents.y < 0.0f || e->shape_extents.z < 0.0f)) ||
        !isfinite(e->cone_angle_rad) || e->cone_angle_rad < 0.0f || e->cone_angle_rad > RMJ_PI ||
        !vfx_v3_finite(e->base_velocity) || !isfinite(e->velocity_spread) ||
        !isfinite(e->life_min) || !isfinite(e->life_max) ||
        e->life_min <= 0.0f || e->life_max < e->life_min ||
        !isfinite(e->size_start) || !isfinite(e->size_mid) || !isfinite(e->size_end) ||
        !isfinite(e->stretch_factor) || e->stretch_factor < 0.0f ||
        !isfinite(e->spin_rad_s) ||
        !vfx_v4_finite(e->color_start) || !vfx_v4_finite(e->color_mid) || !vfx_v4_finite(e->color_end) ||
        !isfinite(e->alpha_curve_power) || e->alpha_curve_power < 0.0f ||
        !isfinite(e->emissive_scale) ||
        !vfx_v3_finite(e->gravity) || !vfx_v3_finite(e->wind_accel) ||
        !isfinite(e->drag) || e->drag < 0.0f ||
        !isfinite(e->quadratic_drag) || e->quadratic_drag < 0.0f ||
        !isfinite(e->noise_amp) || !isfinite(e->noise_freq) || e->noise_octaves > 3U ||
        !vfx_v3_finite(e->attractor_pos) || !isfinite(e->attractor_strength) ||
        !isfinite(e->attractor_radius) || e->attractor_radius < 0.0f ||
        !vfx_v3_finite(e->vortex_axis) || !isfinite(e->vortex_strength) ||
        !isfinite(e->ground_plane_y) ||
        !isfinite(e->bounce_restitution) || e->bounce_restitution < 0.0f || e->bounce_restitution > 1.0f ||
        !isfinite(e->ribbon_width) || e->ribbon_width < 0.0f) {
        return false;
    }
    if (emitter_count > 0U) {
        if (e->sub_emitter_on_collide != RMJ_VFX_NO_SUB_EMITTER && e->sub_emitter_on_collide >= emitter_count) {
            return false;
        }
        if (e->sub_emitter_on_death != RMJ_VFX_NO_SUB_EMITTER && e->sub_emitter_on_death >= emitter_count) {
            return false;
        }
    }
    return true;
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
        if (!validate_emitter_desc(&desc->emitters[i], desc->emitter_count)) {
            return RMJ_ERR_INVALID_ARG;
        }
    }

    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_usize eb = sizeof(rmj_vfx_emitter_desc) * (rmj_usize)desc->emitter_count;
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
    /* Normalize zero-initialized sentinel defaults for sub-emitters if caller used memset(0)?
     * Wait: 0 is valid emitter index 0! So caller explicitly sets RMJ_VFX_NO_SUB_EMITTER
     * when unused — preserve exact user values cleanly. */
    *out_def = def;
    return RMJ_OK;
}

void rmj_vfx_system_retain(const rmj_vfx_system_def* def) {
    if (!def) return;
    atomic_fetch_add_explicit(&((rmj_vfx_system_def*)(uintptr_t)def)->ref_count, 1U, memory_order_relaxed);
}
void rmj_vfx_system_release(const rmj_vfx_system_def* def) {
    vfx_def_release((rmj_vfx_system_def*)(uintptr_t)def);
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
    if (!validate_emitter_desc(em, 0U)) return RMJ_ERR_INVALID_ARG;

    rmj_vec3 origin = rmj_v3_add(emitter_world_pos, em->local_offset);
    rmj_f32 smid = em->use_size_mid ? em->size_mid : (0.5f * (em->size_start + em->size_end));
    rmj_f32 alpha_pow = (em->alpha_curve_power > 0.0f) ? em->alpha_curve_power : 1.0f;
    rmj_f32 oct = (rmj_f32)(em->noise_octaves ? em->noise_octaves : 1U);
    rmj_vec3 vaxis = (rmj_v3_len_sq(em->vortex_axis) > 1e-6f)
        ? rmj_v3_norm(em->vortex_axis) : rmj_v3(0.0f, 1.0f, 0.0f);

    out_ubo->emitter_pos_dt      = rmj_v4(origin.x, origin.y, origin.z, dt);
    out_ubo->gravity_drag        = rmj_v4(em->gravity.x, em->gravity.y, em->gravity.z, em->drag);
    out_ubo->shape_ext_type      = rmj_v4(em->shape_extents.x, em->shape_extents.y, em->shape_extents.z,
                                          (rmj_f32)em->shape);
    out_ubo->vel_base_spread     = rmj_v4(em->base_velocity.x, em->base_velocity.y, em->base_velocity.z,
                                          em->velocity_spread);
    out_ubo->life_noise          = rmj_v4(em->life_min, em->life_max, em->noise_amp, em->noise_freq);
    out_ubo->size_plane          = rmj_v4(em->size_start, smid, em->size_end, em->ground_plane_y);
    out_ubo->color_start         = em->color_start;
    out_ubo->color_mid           = em->color_mid;
    out_ubo->color_end           = em->color_end;
    out_ubo->misc_flags          = rmj_v4(em->bounce_restitution, em->spin_rad_s,
                                          em->ground_plane_enabled ? 1.0f : 0.0f,
                                          em->kill_on_collide ? 1.0f : 0.0f);
    out_ubo->cone_shell_emissive = rmj_v4(em->cone_angle_rad, em->shell_only ? 1.0f : 0.0f,
                                          em->emissive_scale, em->stretch_factor);
    out_ubo->wind_alpha          = rmj_v4(em->wind_accel.x, em->wind_accel.y, em->wind_accel.z, alpha_pow);
    out_ubo->attractor_pos_str   = rmj_v4(em->attractor_pos.x, em->attractor_pos.y, em->attractor_pos.z,
                                          em->attractor_enabled ? em->attractor_strength : 0.0f);
    out_ubo->attractor_rad_pad   = rmj_v4(em->attractor_radius, oct, em->quadratic_drag, 0.0f);
    out_ubo->vortex_axis_str     = rmj_v4(vaxis.x, vaxis.y, vaxis.z,
                                          em->vortex_enabled ? em->vortex_strength : 0.0f);
    out_ubo->vortex_origin_pad   = rmj_v4(origin.x, origin.y, origin.z, 0.0f);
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
    if (rt->events && rt->event_cap > 0U) {
        rmj_free_aligned(rt->alloc, rt->events,
                         sizeof(rmj_vfx_event_record) * (rmj_usize)rt->event_cap,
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
    rmj_u32 ecap  = desc->event_cap ? desc->event_cap : 256U;
    if (max_i > (1U << 20U) || ecap > (1U << 20U)) return RMJ_ERR_CAPACITY;
    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_usize ib = 0U, evb = 0U;
    if (!rmj_mul_size_checked((rmj_usize)max_i, sizeof(vfx_instance_slot), &ib) ||
        !rmj_mul_size_checked((rmj_usize)ecap, sizeof(rmj_vfx_event_record), &evb)) {
        return RMJ_ERR_CAPACITY;
    }
    rmj_vfx_runtime* rt = (rmj_vfx_runtime*)rmj_alloc_aligned(
        a, sizeof(*rt), _Alignof(rmj_vfx_runtime), RMJ_ALLOC_PERSISTENT, RMJ_MEM_VFX);
    if (!rt) return RMJ_ERR_OUT_OF_MEMORY;
    memset(rt, 0, sizeof(*rt));
    rt->alloc = a;
    rt->max_instances = max_i;
    rt->event_cap = ecap;
    rt->quality = ((rmj_u32)desc->quality_tier <= RMJ_VFX_QUALITY_ULTRA)
        ? desc->quality_tier : RMJ_VFX_QUALITY_HIGH;
    rt->collision_fn = desc->collision_fn;
    rt->collision_user_data = desc->collision_user_data;

    rt->instances = (vfx_instance_slot*)rmj_alloc_aligned(
        a, ib, _Alignof(vfx_instance_slot), RMJ_ALLOC_PERSISTENT, RMJ_MEM_VFX);
    rt->events = (rmj_vfx_event_record*)rmj_alloc_aligned(
        a, evb, _Alignof(rmj_vfx_event_record), RMJ_ALLOC_PERSISTENT, RMJ_MEM_VFX);
    if (!rt->instances || !rt->events) { rmj_vfx_runtime_destroy(rt); return RMJ_ERR_OUT_OF_MEMORY; }
    memset(rt->instances, 0, ib);
    memset(rt->events, 0, evb);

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
        rmj_usize pb = sizeof(rmj_vfx_particle) * (rmj_usize)em->max_particles;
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

static void push_vfx_event(rmj_vfx_runtime* rt, rmj_vfx_event_kind kind, rmj_u32 ei,
                           rmj_vec3 pos, rmj_vec3 vel, rmj_vec4 color) {
    if (rt->event_count < rt->event_cap) {
        rt->events[rt->event_count++] = (rmj_vfx_event_record){ kind, ei, pos, vel, color };
    } else {
        rt->stats.events_dropped++;
    }
}

static void spawn_one_particle(const rmj_vfx_emitter_desc* em, vfx_emitter_state* es,
                               rmj_vec3 origin, rmj_vfx_particle* p) {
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
        if (em->shell_only) {
            rmj_f32 ax = fabsf(rx), ay = fabsf(ry), az = fabsf(rz);
            if (ax >= ay && ax >= az) off.x = (rx >= 0.0f ? 1.0f : -1.0f) * em->shape_extents.x;
            else if (ay >= az)        off.y = (ry >= 0.0f ? 1.0f : -1.0f) * em->shape_extents.y;
            else                      off.z = (rz >= 0.0f ? 1.0f : -1.0f) * em->shape_extents.z;
        }
    } else if (em->shape == RMJ_VFX_SHAPE_SPHERE) {
        rmj_vec3 d = rmj_v3(rx, ry, rz);
        rmj_f32 l = rmj_v3_len(d);
        rmj_f32 rad = (em->shape_extents.x > 0.0f) ? em->shape_extents.x : 0.0f;
        rmj_f32 r = em->shell_only ? rad : (rad * cbrtf(vfx_rng_f01(&es->rng_state)));
        if (l > 1e-4f) off = rmj_v3_scale(d, r / l);
    } else if (em->shape == RMJ_VFX_SHAPE_CONE) {
        rmj_f32 al = rmj_v3_len(em->shape_extents);
        rmj_vec3 n = (al > 1e-4f) ? rmj_v3_scale(em->shape_extents, 1.0f / al) : rmj_v3(0.0f, 1.0f, 0.0f);
        rmj_vec3 ref = (fabsf(n.y) < 0.99f) ? rmj_v3(0.0f, 1.0f, 0.0f) : rmj_v3(1.0f, 0.0f, 0.0f);
        rmj_vec3 t = rmj_v3_norm(rmj_v3_cross(ref, n));
        rmj_vec3 b = rmj_v3_cross(n, t);
        rmj_f32 phi = vfx_rng_f01(&es->rng_state) * RMJ_TAU;
        rmj_f32 cos_max = cosf(em->cone_angle_rad);
        rmj_f32 cos_th = em->shell_only ? cos_max : (cos_max + (1.0f - cos_max) * vfx_rng_f01(&es->rng_state));
        rmj_f32 sin_th = sqrtf(fmaxf(0.0f, 1.0f - cos_th * cos_th));
        rmj_vec3 dir = rmj_v3_add(
            rmj_v3_add(rmj_v3_scale(t, cosf(phi) * sin_th), rmj_v3_scale(b, sinf(phi) * sin_th)),
            rmj_v3_scale(n, cos_th));
        rmj_f32 base_spd = rmj_v3_len(em->base_velocity);
        if (base_spd > 1e-4f || em->velocity_spread != 0.0f) {
            rmj_f32 spd = fmaxf(0.0f, base_spd + rvx * em->velocity_spread);
            vel = rmj_v3_scale(dir, spd);
        }
    } else if (em->shape == RMJ_VFX_SHAPE_RING) {
        rmj_f32 phi = vfx_rng_f01(&es->rng_state) * RMJ_TAU;
        rmj_f32 rad = em->shell_only ? em->shape_extents.x : (em->shape_extents.x * sqrtf(vfx_rng_f01(&es->rng_state)));
        off = rmj_v3(cosf(phi) * rad, ry * em->shape_extents.y, sinf(phi) * rad);
    }

    rmj_f32 life = em->life_min + (em->life_max - em->life_min) * vfx_rng_f01(&es->rng_state);
    rmj_f32 seed01 = vfx_rng_f01(&es->rng_state);

    p->pos_age = rmj_v4(origin.x + off.x, origin.y + off.y, origin.z + off.z, 0.0f);
    p->vel_life = rmj_v4(vel.x, vel.y, vel.z, life);
    p->color = em->color_start;
    p->size_rot_seed = rmj_v4(em->size_start, seed01 * RMJ_TAU, em->spin_rad_s, seed01);
}

static rmj_vec3 eval_curl_turbulence(rmj_vec3 pos, rmj_f32 phase, rmj_f32 amp, rmj_f32 freq, rmj_u32 octaves) {
    rmj_vec3 acc = rmj_v3(0.0f, 0.0f, 0.0f);
    rmj_f32 o_amp = amp;
    rmj_f32 o_freq = freq * 0.5f;
    for (rmj_u32 o = 0U; o < octaves; ++o) {
        rmj_f32 px = pos.x * o_freq + phase;
        rmj_f32 py = pos.y * o_freq + phase * 1.17f;
        rmj_f32 pz = pos.z * o_freq + phase * 0.83f;
        /* Divergence-free curl of trig potential: (dFz/dy - dFy/dz, dFx/dz - dFz/dx, dFy/dx - dFx/dy) */
        acc.x += (cosf(py) - cosf(pz)) * o_amp;
        acc.y += (cosf(pz) - cosf(px)) * o_amp;
        acc.z += (cosf(px) - cosf(py)) * o_amp;
        o_amp *= 0.5f;
        o_freq *= 2.0f;
    }
    return acc;
}

rmj_result rmj_vfx_runtime_step(rmj_vfx_runtime* rt, rmj_f32 dt) {
    if (!rt || !isfinite(dt) || dt < 0.0f) return RMJ_ERR_INVALID_ARG;
    rmj_f32 qmul = quality_mul(rt->quality);
    bool full_fidelity = (rt->quality >= RMJ_VFX_QUALITY_HIGH);
    rt->stats.live_instances = 0U;
    rt->stats.total_alive_particles = 0U;
    rt->stats.memory_bytes = sizeof(*rt) +
                             sizeof(vfx_instance_slot) * (rmj_usize)rt->max_instances +
                             sizeof(rmj_vfx_event_record) * (rmj_usize)rt->event_cap;

    for (rmj_u32 ii = 0U; ii < rt->max_instances; ++ii) {
        vfx_instance_slot* s = &rt->instances[ii];
        if (!s->active) continue;
        rt->stats.live_instances++;

        for (rmj_u32 ei = 0U; ei < s->emitter_count; ++ei) {
            const rmj_vfx_emitter_desc* em = &s->def->emitters[ei];
            vfx_emitter_state* es = &s->emitters[ei];
            rt->stats.memory_bytes += sizeof(rmj_vfx_particle) * (rmj_usize)es->capacity +
                                      sizeof(rmj_vfx_ribbon_point) * (rmj_usize)es->ribbon_cap;

            if (em->sim_mode == RMJ_VFX_SIM_GPU_COMPUTE) continue;

            es->elapsed += dt;
            rmj_u32 eff_cap = (rmj_u32)((rmj_f32)es->capacity * qmul);
            if (eff_cap == 0U && es->capacity > 0U) eff_cap = 1U;

            rmj_vec3 origin = rmj_v3_add(s->world_pos, em->local_offset);
            rmj_vec3 vaxis = (rmj_v3_len_sq(em->vortex_axis) > 1e-6f)
                ? rmj_v3_norm(em->vortex_axis) : rmj_v3(0.0f, 1.0f, 0.0f);
            rmj_f32 smid = em->use_size_mid ? em->size_mid : (0.5f * (em->size_start + em->size_end));
            rmj_f32 alpha_pow = (em->alpha_curve_power > 0.0f) ? em->alpha_curve_power : 1.0f;
            rmj_u32 octaves = em->noise_octaves ? em->noise_octaves : 1U;
            if (!full_fidelity && octaves > 1U) octaves = 1U;

            bool emitting = em->looping || em->duration == 0.0f || es->elapsed <= em->duration;
            rmj_u32 want_spawn = es->pending_burst;
            es->pending_burst = 0U;
            if (emitting && em->spawn_rate > 0.0f && dt > 0.0f) {
                es->spawn_accum += em->spawn_rate * qmul * dt;
                rmj_u32 rate_n = (rmj_u32)floorf(es->spawn_accum);
                es->spawn_accum -= (rmj_f32)rate_n;
                want_spawn += rate_n;
            }

            if (em->renderer == RMJ_VFX_RENDER_RIBBON && es->ribbon_ring && es->ribbon_cap > 0U && dt > 0.0f) {
                for (rmj_u32 ri = 0U; ri < es->ribbon_cap; ++ri) {
                    if (es->ribbon_ring[ri].age_life.y > 0.0f) es->ribbon_ring[ri].age_life.x += dt;
                }
                rmj_f32 interval = (em->ribbon_sample_hz > 0U) ? (1.0f / (rmj_f32)em->ribbon_sample_hz) : 0.03f;
                es->ribbon_sample_accum += dt;
                if (es->ribbon_sample_accum >= interval) {
                    es->ribbon_sample_accum = 0.0f;
                    rmj_vfx_ribbon_point* rp = &es->ribbon_ring[es->ribbon_head];
                    rp->pos_width = rmj_v4(origin.x, origin.y, origin.z,
                                           (em->ribbon_width > 0.0f) ? em->ribbon_width : em->size_start);
                    rp->color = em->color_start;
                    rp->age_life = rmj_v4(0.0f, em->life_max, es->elapsed, 0.0f);
                    es->ribbon_head = (es->ribbon_head + 1U) % es->ribbon_cap;
                    if (es->ribbon_count < es->ribbon_cap) es->ribbon_count++;
                }
            }

            rmj_u32 alive = 0U;
            for (rmj_u32 pi = 0U; pi < es->capacity; ++pi) {
                rmj_vfx_particle* p = &es->particles[pi];
                if (p->vel_life.w <= 0.0f) {
                    if (want_spawn > 0U && alive < eff_cap) {
                        spawn_one_particle(em, es, origin, p);
                        want_spawn--;
                        rt->stats.total_spawned++;
                    } else {
                        continue;
                    }
                } else if (dt > 0.0f) {
                    p->pos_age.w += dt;
                    rmj_vec3 prev = rmj_v3(p->pos_age.x, p->pos_age.y, p->pos_age.z);
                    rmj_vec3 vel  = rmj_v3(p->vel_life.x, p->vel_life.y, p->vel_life.z);
                    if (p->pos_age.w >= p->vel_life.w) {
                        p->vel_life.w = 0.0f;
                        rt->stats.total_deaths++;
                        push_vfx_event(rt, RMJ_VFX_EVT_DEATH, ei, prev, vel, p->color);
                        if (em->sub_emitter_on_death != RMJ_VFX_NO_SUB_EMITTER &&
                            em->sub_emitter_on_death != ei &&
                            em->sub_emitter_on_death < s->emitter_count &&
                            em->sub_spawn_count > 0U) {
                            vfx_emitter_state* sub = &s->emitters[em->sub_emitter_on_death];
                            const rmj_vfx_emitter_desc* sem = &s->def->emitters[em->sub_emitter_on_death];
                            for (rmj_u32 sc = 0U; sc < em->sub_spawn_count; ++sc) {
                                /* Place directly into first dead slot of child emitter */
                                for (rmj_u32 si = 0U; si < sub->capacity; ++si) {
                                    if (sub->particles[si].vel_life.w <= 0.0f) {
                                        spawn_one_particle(sem, sub, prev, &sub->particles[si]);
                                        rt->stats.total_spawned++;
                                        rt->stats.total_sub_spawns++;
                                        break;
                                    }
                                }
                            }
                        }
                        continue;
                    }

                    rmj_vec3 accel = rmj_v3_add(em->gravity, em->wind_accel);
                    if (em->attractor_enabled && em->attractor_strength != 0.0f) {
                        rmj_vec3 to_a = rmj_v3_sub(em->attractor_pos, prev);
                        rmj_f32 d = rmj_v3_len(to_a);
                        if (d > 1e-3f && (em->attractor_radius <= 0.0f || d < em->attractor_radius)) {
                            rmj_f32 fall = (em->attractor_radius > 0.0f) ? (1.0f - d / em->attractor_radius) : 1.0f;
                            accel = rmj_v3_add(accel, rmj_v3_scale(to_a, (em->attractor_strength * fall) / d));
                        }
                    }
                    if (em->vortex_enabled && em->vortex_strength != 0.0f) {
                        rmj_vec3 rel = rmj_v3_sub(prev, origin);
                        rmj_vec3 tang = rmj_v3_cross(vaxis, rel);
                        rmj_f32 tl = rmj_v3_len(tang);
                        if (tl > 1e-4f) {
                            accel = rmj_v3_add(accel, rmj_v3_scale(tang, em->vortex_strength / tl));
                        }
                    }
                    if (em->noise_amp != 0.0f) {
                        rmj_f32 ph = (p->pos_age.w + p->size_rot_seed.w * 17.3f) * em->noise_freq;
                        accel = rmj_v3_add(accel, eval_curl_turbulence(prev, ph, em->noise_amp, em->noise_freq, octaves));
                    }

                    vel = rmj_v3_add(vel, rmj_v3_scale(accel, dt));
                    rmj_f32 spd = rmj_v3_len(vel);
                    rmj_f32 damp = 1.0f - (em->drag + em->quadratic_drag * spd) * dt;
                    if (damp < 0.0f) damp = 0.0f;
                    vel = rmj_v3_scale(vel, damp);
                    rmj_vec3 next = rmj_v3_add(prev, rmj_v3_scale(vel, dt));

                    bool collided = false;
                    bool killed = false;
                    if (em->ground_plane_enabled && next.y < em->ground_plane_y) {
                        collided = true;
                        rt->stats.total_collisions++;
                        if (em->kill_on_collide) {
                            killed = true;
                        } else {
                            next.y = em->ground_plane_y;
                            if (vel.y < 0.0f) vel.y = -vel.y * em->bounce_restitution;
                        }
                    }
                    if (!killed && rt->collision_fn) {
                        rmj_vfx_collision_hit hit = { 0 };
                        rt->collision_fn(rt->collision_user_data, prev, next, &hit);
                        if (hit.hit) {
                            collided = true;
                            rt->stats.total_collisions++;
                            if (hit.kill || em->kill_on_collide) {
                                killed = true;
                            } else {
                                next = hit.point;
                                rmj_f32 vn = rmj_v3_dot(vel, hit.normal);
                                if (vn < 0.0f) {
                                    rmj_f32 e = (hit.restitution > 0.0f) ? hit.restitution : em->bounce_restitution;
                                    vel = rmj_v3_sub(vel, rmj_v3_scale(hit.normal, (1.0f + e) * vn));
                                }
                            }
                        }
                    }
                    if (collided) {
                        push_vfx_event(rt, RMJ_VFX_EVT_COLLIDE, ei, next, vel, p->color);
                        if (em->sub_emitter_on_collide != RMJ_VFX_NO_SUB_EMITTER &&
                            em->sub_emitter_on_collide != ei &&
                            em->sub_emitter_on_collide < s->emitter_count &&
                            em->sub_spawn_count > 0U) {
                            vfx_emitter_state* sub = &s->emitters[em->sub_emitter_on_collide];
                            const rmj_vfx_emitter_desc* sem = &s->def->emitters[em->sub_emitter_on_collide];
                            for (rmj_u32 sc = 0U; sc < em->sub_spawn_count; ++sc) {
                                for (rmj_u32 si = 0U; si < sub->capacity; ++si) {
                                    if (sub->particles[si].vel_life.w <= 0.0f) {
                                        spawn_one_particle(sem, sub, next, &sub->particles[si]);
                                        rt->stats.total_spawned++;
                                        rt->stats.total_sub_spawns++;
                                        break;
                                    }
                                }
                            }
                        }
                    }
                    if (killed) {
                        p->vel_life.w = 0.0f;
                        rt->stats.total_deaths++;
                        continue;
                    }

                    rmj_f32 tn = p->pos_age.w / p->vel_life.w;
                    p->pos_age = rmj_v4(next.x, next.y, next.z, p->pos_age.w);
                    p->vel_life = rmj_v4(vel.x, vel.y, vel.z, p->vel_life.w);
                    rmj_vec4 col = (tn < 0.5f)
                        ? vfx_lerp4(em->color_start, em->color_mid, tn * 2.0f)
                        : vfx_lerp4(em->color_mid, em->color_end, (tn - 0.5f) * 2.0f);
                    if (alpha_pow != 1.0f && col.w > 0.0f) col.w = powf(col.w, alpha_pow);
                    p->color = col;
                    p->size_rot_seed.x = (tn < 0.5f)
                        ? (em->size_start + (smid - em->size_start) * (tn * 2.0f))
                        : (smid + (em->size_end - smid) * ((tn - 0.5f) * 2.0f));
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

rmj_u32 rmj_vfx_drain_events(rmj_vfx_runtime* rt, rmj_vfx_event_record* out_events, rmj_u32 max_events) {
    if (!rt || rt->event_count == 0U) return 0U;
    rmj_u32 n = (rt->event_count < max_events) ? rt->event_count : max_events;
    if (out_events && n > 0U) {
        memcpy(out_events, rt->events, sizeof(rmj_vfx_event_record) * (rmj_usize)n);
    }
    rt->event_count = 0U;
    return n;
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
    rmj_u32 skip = (total > max_points) ? (total - max_points) : 0U;
    rmj_u32 start = (es->ribbon_head + es->ribbon_cap - total + skip) % es->ribbon_cap;
    rmj_u32 written = 0U;
    for (rmj_u32 i = 0U; i < (total - skip) && written < max_points; ++i) {
        const rmj_vfx_ribbon_point* rp = &es->ribbon_ring[(start + i) % es->ribbon_cap];
        if (rp->age_life.y <= 0.0f || rp->age_life.x >= rp->age_life.y) continue;
        out_points[written++] = *rp;
    }
    *out_count = written;
    return RMJ_OK;
}

rmj_result rmj_vfx_build_sprite_quads(const rmj_vfx_runtime* rt, rmj_vfx_instance_h inst,
                                      rmj_u32 emitter_index, rmj_vec3 cam_right, rmj_vec3 cam_up,
                                      rmj_vfx_vertex* out_verts, rmj_u32 max_verts,
                                      rmj_u32* out_vert_count) {
    if (!rt || !out_verts || !out_vert_count) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&rt->handles, inst.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    const vfx_instance_slot* s = &rt->instances[inst.handle.index];
    if (emitter_index >= s->emitter_count) return RMJ_ERR_INVALID_ARG;
    const rmj_vfx_emitter_desc* em = &s->def->emitters[emitter_index];
    const vfx_emitter_state* es = &s->emitters[emitter_index];

    rmj_vec3 r_base = rmj_v3_norm_fallback(cam_right, rmj_v3(1.0f, 0.0f, 0.0f));
    rmj_vec3 u_base = rmj_v3_norm_fallback(cam_up, rmj_v3(0.0f, 1.0f, 0.0f));
    rmj_vec3 cam_fwd = rmj_v3_cross(r_base, u_base);

    rmj_u32 written = 0U;
    for (rmj_u32 i = 0U; i < es->capacity && written + 6U <= max_verts; ++i) {
        const rmj_vfx_particle* p = &es->particles[i];
        if (p->vel_life.w <= 0.0f) continue;
        rmj_vec3 center = rmj_v3(p->pos_age.x, p->pos_age.y, p->pos_age.z);
        rmj_f32 hs = p->size_rot_seed.x * 0.5f;
        rmj_vec3 rx, ux;
        if (em->renderer == RMJ_VFX_RENDER_SPRITE_STRETCHED) {
            rmj_vec3 v = rmj_v3(p->vel_life.x, p->vel_life.y, p->vel_life.z);
            rmj_f32 spd = rmj_v3_len(v);
            rmj_vec3 dir = (spd > 1e-3f) ? rmj_v3_scale(v, 1.0f / spd) : u_base;
            rmj_vec3 side = rmj_v3_norm_fallback(rmj_v3_cross(dir, cam_fwd), r_base);
            rmj_f32 stretch = hs * (1.0f + spd * em->stretch_factor);
            rx = rmj_v3_scale(side, hs);
            ux = rmj_v3_scale(dir, stretch);
        } else {
            rmj_f32 cs = cosf(p->size_rot_seed.y), sn = sinf(p->size_rot_seed.y);
            rx = rmj_v3_scale(rmj_v3_add(rmj_v3_scale(r_base, cs), rmj_v3_scale(u_base, sn)), hs);
            ux = rmj_v3_scale(rmj_v3_sub(rmj_v3_scale(u_base, cs), rmj_v3_scale(r_base, sn)), hs);
        }
        rmj_vec3 p0 = rmj_v3_sub(rmj_v3_sub(center, rx), ux);
        rmj_vec3 p1 = rmj_v3_sub(rmj_v3_add(center, rx), ux);
        rmj_vec3 p2 = rmj_v3_add(rmj_v3_add(center, rx), ux);
        rmj_vec3 p3 = rmj_v3_add(rmj_v3_sub(center, rx), ux);
        out_verts[written++] = (rmj_vfx_vertex){ p0, rmj_v2(0.0f, 1.0f), p->color };
        out_verts[written++] = (rmj_vfx_vertex){ p1, rmj_v2(1.0f, 1.0f), p->color };
        out_verts[written++] = (rmj_vfx_vertex){ p2, rmj_v2(1.0f, 0.0f), p->color };
        out_verts[written++] = (rmj_vfx_vertex){ p0, rmj_v2(0.0f, 1.0f), p->color };
        out_verts[written++] = (rmj_vfx_vertex){ p2, rmj_v2(1.0f, 0.0f), p->color };
        out_verts[written++] = (rmj_vfx_vertex){ p3, rmj_v2(0.0f, 0.0f), p->color };
    }
    *out_vert_count = written;
    return RMJ_OK;
}

rmj_result rmj_vfx_build_ribbon_mesh(const rmj_vfx_runtime* rt, rmj_vfx_instance_h inst,
                                     rmj_u32 emitter_index, rmj_vec3 cam_pos,
                                     rmj_vfx_vertex* out_verts, rmj_u32 max_verts,
                                     rmj_u32* out_vert_count) {
    if (!rt || !out_verts || !out_vert_count) return RMJ_ERR_INVALID_ARG;
    rmj_vfx_ribbon_point pts[256];
    rmj_u32 cnt = 0U;
    rmj_result r = rmj_vfx_get_ribbon_points(rt, inst, emitter_index, pts, 256U, &cnt);
    if (!rmj_result_is_ok(r)) return r;
    if (cnt < 2U) { *out_vert_count = 0U; return RMJ_OK; }

    rmj_u32 written = 0U;
    for (rmj_u32 i = 0U; i + 1U < cnt && written + 6U <= max_verts; ++i) {
        rmj_vec3 a = rmj_v3(pts[i].pos_width.x, pts[i].pos_width.y, pts[i].pos_width.z);
        rmj_vec3 b = rmj_v3(pts[i + 1U].pos_width.x, pts[i + 1U].pos_width.y, pts[i + 1U].pos_width.z);
        rmj_vec3 tang = rmj_v3_norm_fallback(rmj_v3_sub(b, a), rmj_v3(1.0f, 0.0f, 0.0f));
        rmj_vec3 to_c = rmj_v3_norm_fallback(rmj_v3_sub(cam_pos, a), rmj_v3(0.0f, 0.0f, 1.0f));
        rmj_vec3 side = rmj_v3_norm_fallback(rmj_v3_cross(tang, to_c), rmj_v3(0.0f, 1.0f, 0.0f));
        rmj_f32 wa = pts[i].pos_width.w * 0.5f;
        rmj_f32 wb = pts[i + 1U].pos_width.w * 0.5f;
        rmj_f32 u0 = (rmj_f32)i / (rmj_f32)(cnt - 1U);
        rmj_f32 u1 = (rmj_f32)(i + 1U) / (rmj_f32)(cnt - 1U);
        rmj_vec3 a0 = rmj_v3_sub(a, rmj_v3_scale(side, wa));
        rmj_vec3 a1 = rmj_v3_add(a, rmj_v3_scale(side, wa));
        rmj_vec3 b0 = rmj_v3_sub(b, rmj_v3_scale(side, wb));
        rmj_vec3 b1 = rmj_v3_add(b, rmj_v3_scale(side, wb));
        out_verts[written++] = (rmj_vfx_vertex){ a0, rmj_v2(u0, 0.0f), pts[i].color };
        out_verts[written++] = (rmj_vfx_vertex){ b0, rmj_v2(u1, 0.0f), pts[i + 1U].color };
        out_verts[written++] = (rmj_vfx_vertex){ b1, rmj_v2(u1, 1.0f), pts[i + 1U].color };
        out_verts[written++] = (rmj_vfx_vertex){ a0, rmj_v2(u0, 0.0f), pts[i].color };
        out_verts[written++] = (rmj_vfx_vertex){ b1, rmj_v2(u1, 1.0f), pts[i + 1U].color };
        out_verts[written++] = (rmj_vfx_vertex){ a1, rmj_v2(u0, 1.0f), pts[i].color };
    }
    *out_vert_count = written;
    return RMJ_OK;
}

rmj_result rmj_vfx_build_mesh_instances(const rmj_vfx_runtime* rt, rmj_vfx_instance_h inst,
                                        rmj_u32 emitter_index, rmj_vfx_mesh_instance* out_items,
                                        rmj_u32 max_items, rmj_u32* out_count) {
    if (!rt || !out_items || !out_count) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&rt->handles, inst.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    const vfx_instance_slot* s = &rt->instances[inst.handle.index];
    if (emitter_index >= s->emitter_count) return RMJ_ERR_INVALID_ARG;
    const rmj_vfx_emitter_desc* em = &s->def->emitters[emitter_index];
    const vfx_emitter_state* es = &s->emitters[emitter_index];

    rmj_u32 written = 0U;
    for (rmj_u32 i = 0U; i < es->capacity && written < max_items; ++i) {
        const rmj_vfx_particle* p = &es->particles[i];
        if (p->vel_life.w <= 0.0f) continue;
        rmj_vec3 pos = rmj_v3(p->pos_age.x, p->pos_age.y, p->pos_age.z);
        rmj_quat rot = rmj_quat_from_axis_angle(rmj_v3(0.0f, 1.0f, 0.0f), p->size_rot_seed.y);
        rmj_f32 sc = p->size_rot_seed.x;
        out_items[written++] = (rmj_vfx_mesh_instance){
            rmj_mat4_from_trs(pos, rot, rmj_v3(sc, sc, sc)),
            p->color,
            em->mesh_asset_id,
            em->material_asset_id
        };
    }
    *out_count = written;
    return RMJ_OK;
}

void rmj_vfx_runtime_get_stats(const rmj_vfx_runtime* rt, rmj_vfx_stats* out_stats) {
    if (!rt || !out_stats) return;
    *out_stats = rt->stats;
}
