#ifndef RAMANUJ_VFX_H
#define RAMANUJ_VFX_H

#include "../core/alloc.h"
#include "../core/handle.h"
#include "../core/math.h"
#include "../core/result.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * GPU-Ready Compute VFX System (T2.5).
 *
 * Guarantees:
 *  - Pure C11, zero Vulkan/Qt/OS/ECS/physics dependencies.
 *  - Asset-driven emitter stacks (sprite, ribbon, mesh) with zero hardcoded effect presets.
 *  - Shared immutable rmj_vfx_system_def separated from generation-checked rmj_vfx_instance_h.
 *  - Exact std430/std140 binary layouts matching shaders/vfx_sim.comp (_Static_assert checked).
 *  - Zero per-tick heap allocations across steady-state CPU simulation and GPU packet export.
 *  - Event-driven bursts, caller collision callbacks, ribbon trail rings, and quality tiers.
 */

#define RMJ_VFX_MAX_EMITTERS_PER_SYS 16U

typedef struct rmj_vfx_system_def   rmj_vfx_system_def;
typedef struct rmj_vfx_runtime      rmj_vfx_runtime;
typedef struct rmj_vfx_instance_h   { rmj_handle handle; } rmj_vfx_instance_h;
#define RMJ_VFX_INSTANCE_INVALID    ((rmj_vfx_instance_h){ RMJ_HANDLE_INVALID })

typedef enum rmj_vfx_renderer_type {
    RMJ_VFX_RENDER_SPRITE = 0,
    RMJ_VFX_RENDER_RIBBON = 1,
    RMJ_VFX_RENDER_MESH   = 2
} rmj_vfx_renderer_type;

typedef enum rmj_vfx_sim_mode {
    RMJ_VFX_SIM_AUTO        = 0, /* Prefer GPU compute when available, else CPU fallback */
    RMJ_VFX_SIM_CPU         = 1,
    RMJ_VFX_SIM_GPU_COMPUTE = 2
} rmj_vfx_sim_mode;

typedef enum rmj_vfx_spawn_shape {
    RMJ_VFX_SHAPE_POINT  = 0,
    RMJ_VFX_SHAPE_SPHERE = 1,
    RMJ_VFX_SHAPE_BOX    = 2,
    RMJ_VFX_SHAPE_CONE   = 3
} rmj_vfx_spawn_shape;

typedef enum rmj_vfx_quality_tier {
    RMJ_VFX_QUALITY_LOW    = 0, /* 0.25x spawn & capacity */
    RMJ_VFX_QUALITY_MEDIUM = 1, /* 0.50x spawn & capacity */
    RMJ_VFX_QUALITY_HIGH   = 2, /* 1.00x spawn & capacity */
    RMJ_VFX_QUALITY_ULTRA  = 3  /* 1.00x capacity (full authored density + max fidelity) */
} rmj_vfx_quality_tier;

/* Shared std430 particle payload (exact 64 bytes; matches shaders/vfx_sim.comp). */
typedef struct rmj_vfx_particle {
    rmj_vec4 pos_age;       /* xyz = world position, w = age (sec) */
    rmj_vec4 vel_life;      /* xyz = world velocity, w = lifetime (sec; <= 0 = dead) */
    rmj_vec4 color;         /* linear RGBA */
    rmj_vec4 size_rot_seed; /* x = size, y = rot rad, z = spin rad/s, w = normalized seed */
} rmj_vfx_particle;

/* Shared std140 compute simulation parameters (exact 176 bytes; matches shaders/vfx_sim.comp). */
typedef struct rmj_vfx_sim_ubo {
    rmj_vec4 emitter_pos_dt;       /* xyz = emitter world pos, w = dt (sec) */
    rmj_vec4 gravity_drag;         /* xyz = gravity accel, w = linear drag */
    rmj_vec4 shape_ext_type;       /* xyz = half-extents / sphere r / cone axis, w = shape enum */
    rmj_vec4 vel_base_spread;      /* xyz = initial velocity, w = random speed spread */
    rmj_vec4 life_noise;           /* x = life_min, y = life_max, z = noise_amp, w = noise_freq */
    rmj_vec4 size_plane;           /* x = size_start, y = size_end, z = plane_y, w = bounce_restitution */
    rmj_vec4 color_start;          /* RGBA */
    rmj_vec4 color_mid;            /* RGBA */
    rmj_vec4 color_end;            /* RGBA */
    rmj_vec4 misc_flags;           /* x = emissive_scale, y = spin_rad_s, z = plane_enabled, w = kill_on_collide */
    rmj_vec4 cone_params;          /* x = cone_half_angle_rad, yzw = reserved */
} rmj_vfx_sim_ubo;

typedef struct rmj_vfx_gpu_pc {
    rmj_u32 spawn_budget;
    rmj_u32 frame_seed;
    rmj_u32 particle_cap;
    rmj_u32 flags; /* bit 0 = reset_all */
} rmj_vfx_gpu_pc;

typedef struct rmj_vfx_ribbon_point {
    rmj_vec3 pos;
    rmj_f32  width;
    rmj_vec4 color;
    rmj_f32  age;
    rmj_f32  life;
} rmj_vfx_ribbon_point;

typedef struct rmj_vfx_collision_hit {
    bool     hit;
    bool     kill;
    rmj_vec3 point;
    rmj_vec3 normal;
    rmj_f32  restitution;
} rmj_vfx_collision_hit;

/* Optional CPU collision callback (zero physics header coupling). */
typedef void (*rmj_vfx_collision_fn)(void* user_data,
                                     rmj_vec3 prev_pos,
                                     rmj_vec3 next_pos,
                                     rmj_vfx_collision_hit* out_hit);

typedef struct rmj_vfx_emitter_desc {
    rmj_vfx_renderer_type renderer;
    rmj_vfx_sim_mode      sim_mode;
    rmj_vfx_spawn_shape   shape;
    rmj_u64               material_asset_id;
    rmj_u64               texture_asset_id;
    rmj_u64               mesh_asset_id;     /* Used when renderer == MESH */
    rmj_u32               max_particles;     /* [1..1048576] */
    rmj_f32               spawn_rate;        /* Particles/sec (>= 0) */
    rmj_f32               duration;          /* Seconds (0 = infinite when looping) */
    bool                  looping;
    rmj_vec3              local_offset;
    rmj_vec3              shape_extents;     /* BOX half-extents, SPHERE radius in x, CONE axis */
    rmj_f32               cone_angle_rad;    /* Half-angle [0..pi] for RMJ_VFX_SHAPE_CONE */
    rmj_vec3              base_velocity;
    rmj_f32               velocity_spread;
    rmj_f32               life_min;          /* > 0 */
    rmj_f32               life_max;          /* >= life_min */
    rmj_f32               size_start;
    rmj_f32               size_end;
    rmj_f32               spin_rad_s;
    rmj_vec4              color_start;
    rmj_vec4              color_mid;
    rmj_vec4              color_end;
    rmj_f32               emissive_scale;
    rmj_vec3              gravity;
    rmj_f32               drag;              /* Linear damping >= 0 */
    rmj_f32               noise_amp;
    rmj_f32               noise_freq;
    bool                  ground_plane_enabled;
    rmj_f32               ground_plane_y;
    rmj_f32               bounce_restitution;/* [0..1] */
    bool                  kill_on_collide;
    rmj_f32               ribbon_width;      /* > 0 for RIBBON */
    rmj_u32               ribbon_max_points; /* 0 defaults to 32 for RIBBON */
    rmj_u32               seed;              /* Deterministic PRNG seed */
} rmj_vfx_emitter_desc;

typedef struct rmj_vfx_system_desc {
    rmj_u32                     struct_size;
    rmj_u32                     version;
    const rmj_allocator*        alloc;
    const rmj_vfx_emitter_desc* emitters;
    rmj_u32                     emitter_count; /* [1..RMJ_VFX_MAX_EMITTERS_PER_SYS] */
} rmj_vfx_system_desc;

typedef struct rmj_vfx_runtime_desc {
    rmj_u32              struct_size;
    rmj_u32              version;
    const rmj_allocator* alloc;
    rmj_u32              max_instances; /* 0 defaults to 128 */
    rmj_vfx_quality_tier quality_tier;
    rmj_vfx_collision_fn collision_fn;
    void*                collision_user_data;
} rmj_vfx_runtime_desc;

typedef struct rmj_vfx_stats {
    rmj_u32   live_instances;
    rmj_u32   total_alive_particles;
    rmj_u64   total_spawned;
    rmj_u64   total_collisions;
    rmj_usize memory_bytes;
} rmj_vfx_stats;

RMJ_API rmj_result rmj_vfx_system_create(const rmj_vfx_system_desc* desc, rmj_vfx_system_def** out_def);
RMJ_API void       rmj_vfx_system_destroy(rmj_vfx_system_def* def);
RMJ_API rmj_u32    rmj_vfx_system_emitter_count(const rmj_vfx_system_def* def);
RMJ_API rmj_result rmj_vfx_system_get_emitter_desc(const rmj_vfx_system_def* def,
                                                   rmj_u32 emitter_index,
                                                   rmj_vfx_emitter_desc* out_desc);

/* Build exact std140 UBO matching shaders/vfx_sim.comp for GPU compute dispatch. */
RMJ_API rmj_result rmj_vfx_build_sim_ubo(const rmj_vfx_emitter_desc* em,
                                         rmj_vec3 emitter_world_pos,
                                         rmj_f32 dt,
                                         rmj_vfx_sim_ubo* out_ubo);

RMJ_API rmj_result rmj_vfx_runtime_create(const rmj_vfx_runtime_desc* desc, rmj_vfx_runtime** out_rt);
RMJ_API void       rmj_vfx_runtime_destroy(rmj_vfx_runtime* rt);
RMJ_API void       rmj_vfx_runtime_set_quality(rmj_vfx_runtime* rt, rmj_vfx_quality_tier tier);

RMJ_API rmj_result rmj_vfx_spawn(rmj_vfx_runtime* rt,
                                 const rmj_vfx_system_def* def,
                                 rmj_vec3 world_pos,
                                 rmj_vfx_instance_h* out_inst);
RMJ_API rmj_result rmj_vfx_despawn(rmj_vfx_runtime* rt, rmj_vfx_instance_h inst);
RMJ_API rmj_result rmj_vfx_set_position(rmj_vfx_runtime* rt, rmj_vfx_instance_h inst, rmj_vec3 world_pos);
RMJ_API rmj_result rmj_vfx_emit_burst(rmj_vfx_runtime* rt,
                                      rmj_vfx_instance_h inst,
                                      rmj_u32 emitter_index,
                                      rmj_u32 count);

/* Event-driven one-shot helper: spawns at world_pos and immediately queues burst across all emitters. */
RMJ_API rmj_result rmj_vfx_spawn_event_burst(rmj_vfx_runtime* rt,
                                             const rmj_vfx_system_def* def,
                                             rmj_vec3 world_pos,
                                             rmj_u32 burst_count,
                                             rmj_vfx_instance_h* out_inst);

/* Advances all live CPU-simulated VFX instances deterministically by dt seconds (zero allocs). */
RMJ_API rmj_result rmj_vfx_runtime_step(rmj_vfx_runtime* rt, rmj_f32 dt);

RMJ_API rmj_result rmj_vfx_get_particles(const rmj_vfx_runtime* rt,
                                         rmj_vfx_instance_h inst,
                                         rmj_u32 emitter_index,
                                         const rmj_vfx_particle** out_ptr,
                                         rmj_u32* out_capacity,
                                         rmj_u32* out_alive_count);

RMJ_API rmj_result rmj_vfx_get_ribbon_points(const rmj_vfx_runtime* rt,
                                             rmj_vfx_instance_h inst,
                                             rmj_u32 emitter_index,
                                             rmj_vfx_ribbon_point* out_points,
                                             rmj_u32 max_points,
                                             rmj_u32* out_count);

RMJ_API void rmj_vfx_runtime_get_stats(const rmj_vfx_runtime* rt, rmj_vfx_stats* out_stats);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_VFX_H */
