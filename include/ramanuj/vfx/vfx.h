#ifndef RAMANUJ_VFX_H
#define RAMANUJ_VFX_H

#include "../core/alloc.h"
#include "../core/handle.h"
#include "../core/math.h"
#include "../core/result.h"
#ifndef __cplusplus
#  include <stdalign.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Production GPU-Ready Compute VFX System (T2.5 Upgraded).
 *
 * Guarantees:
 *  - Pure C11, zero Vulkan/Qt/OS/ECS/physics dependencies.
 *  - Zero hardcoded effect presets; 100% data-driven emitter stacks.
 *  - Shared atomic ref-counted immutable rmj_vfx_system_def separated from
 *    generation-checked rmj_vfx_instance_h.
 *  - Strict 16-byte std430/std140 alignment matching shaders/vfx_sim.comp
 *    (every single field offset verified via _Static_assert).
 *  - Force fields: gravity, wind, drag, point attractor/repulsor, axial vortex swirl,
 *    and divergence-free 3D curl-like turbulence (CPU & GPU parity).
 *  - Sub-emitter & gameplay event emission on particle collision / death.
 *  - Camera-facing/velocity-stretched billboard quad, tangent ribbon strip, and
 *    mesh-instance packet builders (zero heap allocations).
 *  - GPU-side alive-index compaction + VkDrawIndirectCommand layout support.
 */

#define RMJ_VFX_MAX_EMITTERS_PER_SYS 16U
#define RMJ_VFX_NO_SUB_EMITTER       0xFFFFFFFFU

typedef struct rmj_vfx_system_def rmj_vfx_system_def;
typedef struct rmj_vfx_runtime    rmj_vfx_runtime;
typedef struct rmj_vfx_instance_h { rmj_handle handle; } rmj_vfx_instance_h;
#define RMJ_VFX_INSTANCE_INVALID  ((rmj_vfx_instance_h){ RMJ_HANDLE_INVALID })

typedef enum rmj_vfx_renderer_type {
    RMJ_VFX_RENDER_SPRITE            = 0, /* Camera-facing billboard quads */
    RMJ_VFX_RENDER_SPRITE_STRETCHED  = 1, /* Velocity-aligned stretched quads */
    RMJ_VFX_RENDER_RIBBON            = 2, /* Continuous camera/up-oriented ribbon strip */
    RMJ_VFX_RENDER_MESH              = 3  /* Instanced 3D mesh transforms */
} rmj_vfx_renderer_type;

typedef enum rmj_vfx_sim_mode {
    RMJ_VFX_SIM_AUTO        = 0,
    RMJ_VFX_SIM_CPU         = 1,
    RMJ_VFX_SIM_GPU_COMPUTE = 2
} rmj_vfx_sim_mode;

typedef enum rmj_vfx_spawn_shape {
    RMJ_VFX_SHAPE_POINT  = 0,
    RMJ_VFX_SHAPE_SPHERE = 1,
    RMJ_VFX_SHAPE_BOX    = 2,
    RMJ_VFX_SHAPE_CONE   = 3,
    RMJ_VFX_SHAPE_RING   = 4
} rmj_vfx_spawn_shape;

typedef enum rmj_vfx_quality_tier {
    RMJ_VFX_QUALITY_LOW    = 0, /* 0.25x spawn & capacity */
    RMJ_VFX_QUALITY_MEDIUM = 1, /* 0.50x spawn & capacity */
    RMJ_VFX_QUALITY_HIGH   = 2, /* 1.00x spawn & capacity */
    RMJ_VFX_QUALITY_ULTRA  = 3  /* 1.00x capacity + full force-field/turbulence fidelity */
} rmj_vfx_quality_tier;

typedef enum rmj_vfx_event_kind {
    RMJ_VFX_EVT_COLLIDE = 0,
    RMJ_VFX_EVT_DEATH   = 1
} rmj_vfx_event_kind;

/* Shared std430 particle payload (exact 64 bytes, 16B-aligned; matches shaders/vfx_sim.comp). */
typedef struct rmj_vfx_particle {
    alignas(16) rmj_vec4 pos_age;       /* [0]  xyz = world pos, w = age (sec) */
    rmj_vec4             vel_life;      /* [16] xyz = world vel, w = lifetime (sec; <= 0 = dead) */
    rmj_vec4             color;         /* [32] linear RGBA */
    rmj_vec4             size_rot_seed; /* [48] x = size, y = rot rad, z = spin rad/s, w = seed [0..1) */
} rmj_vfx_particle;

/* Shared std140 compute simulation parameters (exact 256 bytes, 16B-aligned; matches shaders/vfx_sim.comp). */
typedef struct rmj_vfx_sim_ubo {
    alignas(16) rmj_vec4 emitter_pos_dt;    /* [0]   xyz = origin, w = dt */
    rmj_vec4             gravity_drag;      /* [16]  xyz = gravity, w = linear drag */
    rmj_vec4             shape_ext_type;    /* [32]  xyz = box half-ext / sphere r / cone axis / ring (r,h,0), w = shape */
    rmj_vec4             vel_base_spread;   /* [48]  xyz = base vel, w = random speed spread */
    rmj_vec4             life_noise;        /* [64]  x = life_min, y = life_max, z = turb_amp, w = turb_freq */
    rmj_vec4             size_plane;        /* [80]  x = size_start, y = size_mid, z = size_end, w = plane_y */
    rmj_vec4             color_start;       /* [96]  linear RGBA */
    rmj_vec4             color_mid;         /* [112] linear RGBA */
    rmj_vec4             color_end;         /* [128] linear RGBA */
    rmj_vec4             misc_flags;        /* [144] x = restitution, y = spin_rad_s, z = plane_en, w = kill_on_collide */
    rmj_vec4             cone_shell_emissive;/* [160] x = cone_half_angle_rad, y = shell_only, z = emissive_scale, w = stretch_factor */
    rmj_vec4             wind_alpha;        /* [176] xyz = wind accel, w = alpha_curve_power */
    rmj_vec4             attractor_pos_str; /* [192] xyz = attractor world pos, w = strength (+pull, -repel) */
    rmj_vec4             attractor_rad_pad; /* [208] x = radius, y = turb_octaves (1..3), z = drag_quadratic, w = reserved */
    rmj_vec4             vortex_axis_str;   /* [224] xyz = unit vortex axis, w = swirl accel */
    rmj_vec4             vortex_origin_pad; /* [240] xyz = vortex center offset, w = reserved */
} rmj_vfx_sim_ubo;

/* Exact 16-byte push constant payload matching shaders/vfx_sim.comp. */
typedef struct rmj_vfx_gpu_pc {
    rmj_u32 spawn_budget;
    rmj_u32 frame_seed;
    rmj_u32 particle_cap;
    rmj_u32 flags; /* bit 0 = reset_all, bit 1 = compact_alive_indices */
} rmj_vfx_gpu_pc;

/* Exact 16-byte VkDrawIndirectCommand layout (zero Vulkan header coupling). */
typedef struct rmj_vfx_draw_indirect_cmd {
    rmj_u32 vertex_count;
    rmj_u32 instance_count;
    rmj_u32 first_vertex;
    rmj_u32 first_instance;
} rmj_vfx_draw_indirect_cmd;

/* Exact 48-byte, 16B-aligned ribbon control point for direct GPU strip upload. */
typedef struct rmj_vfx_ribbon_point {
    alignas(16) rmj_vec4 pos_width; /* [0]  xyz = world pos, w = ribbon width */
    rmj_vec4             color;     /* [16] linear RGBA */
    rmj_vec4             age_life;  /* [32] x = age, y = life, z = u_coord, w = reserved */
} rmj_vfx_ribbon_point;

/* CPU render-packet vertices for billboard quads and ribbon strips (zero GPU coupling). */
typedef struct rmj_vfx_vertex {
    rmj_vec3 pos;
    rmj_vec2 uv;
    rmj_vec4 color;
} rmj_vfx_vertex;

typedef struct rmj_vfx_mesh_instance {
    rmj_mat4 world;
    rmj_vec4 color;
    rmj_u64  mesh_asset_id;
    rmj_u64  material_asset_id;
} rmj_vfx_mesh_instance;

typedef struct rmj_vfx_event_record {
    rmj_vfx_event_kind kind;
    rmj_u32            emitter_index;
    rmj_vec3           pos;
    rmj_vec3           vel;
    rmj_vec4           color;
} rmj_vfx_event_record;

typedef struct rmj_vfx_collision_hit {
    bool     hit;
    bool     kill;
    rmj_vec3 point;
    rmj_vec3 normal;
    rmj_f32  restitution;
} rmj_vfx_collision_hit;

typedef void (*rmj_vfx_collision_fn)(void* user_data,
                                     rmj_vec3 prev_pos,
                                     rmj_vec3 next_pos,
                                     rmj_vfx_collision_hit* out_hit);

typedef struct rmj_vfx_emitter_desc {
    rmj_vfx_renderer_type renderer;
    rmj_vfx_sim_mode      sim_mode;
    rmj_vfx_spawn_shape   shape;
    bool                  shell_only;         /* Spawn on surface shell instead of interior */
    rmj_u64               material_asset_id;
    rmj_u64               texture_asset_id;
    rmj_u64               mesh_asset_id;
    rmj_u32               max_particles;      /* [1..1048576] */
    rmj_f32               spawn_rate;         /* Particles/sec (>= 0) */
    rmj_f32               duration;           /* Seconds (0 = infinite when looping) */
    bool                  looping;
    rmj_vec3              local_offset;
    rmj_vec3              shape_extents;      /* BOX half-ext, SPHERE r.x, CONE axis, RING (r.x, h.y) */
    rmj_f32               cone_angle_rad;     /* Half-angle [0..pi] for CONE */
    rmj_vec3              base_velocity;
    rmj_f32               velocity_spread;
    rmj_f32               life_min;           /* > 0 */
    rmj_f32               life_max;           /* >= life_min */
    rmj_f32               size_start;
    rmj_f32               size_mid;           /* 0 defaults to lerp(size_start, size_end, 0.5) if use_size_mid=false */
    bool                  use_size_mid;
    rmj_f32               size_end;
    rmj_f32               stretch_factor;     /* Velocity stretch scale for SPRITE_STRETCHED */
    rmj_f32               spin_rad_s;
    rmj_vec4              color_start;
    rmj_vec4              color_mid;
    rmj_vec4              color_end;
    rmj_f32               alpha_curve_power;  /* 0 defaults to 1.0 (linear) */
    rmj_f32               emissive_scale;
    rmj_vec3              gravity;
    rmj_vec3              wind_accel;
    rmj_f32               drag;               /* Linear damping >= 0 */
    rmj_f32               quadratic_drag;     /* Speed-squared aerodynamic drag >= 0 */
    rmj_f32               noise_amp;          /* Turbulence acceleration */
    rmj_f32               noise_freq;
    rmj_u32               noise_octaves;      /* [1..3], 0 defaults to 1 */
    bool                  attractor_enabled;
    rmj_vec3              attractor_pos;      /* World-space attractor center */
    rmj_f32               attractor_strength; /* +pull, -repel */
    rmj_f32               attractor_radius;   /* > 0 falloff radius */
    bool                  vortex_enabled;
    rmj_vec3              vortex_axis;        /* Axis of swirl (normalized internally) */
    rmj_f32               vortex_strength;    /* Tangential acceleration */
    bool                  ground_plane_enabled;
    rmj_f32               ground_plane_y;
    rmj_f32               bounce_restitution; /* [0..1] */
    bool                  kill_on_collide;
    rmj_f32               ribbon_width;
    rmj_u32               ribbon_max_points;  /* 0 defaults to 32 */
    rmj_u32               ribbon_sample_hz;   /* 0 defaults to 33 Hz */
    rmj_u32               sub_emitter_on_collide; /* RMJ_VFX_NO_SUB_EMITTER or emitter idx */
    rmj_u32               sub_emitter_on_death;   /* RMJ_VFX_NO_SUB_EMITTER or emitter idx */
    rmj_u32               sub_spawn_count;        /* Burst count emitted per trigger */
    rmj_u32               seed;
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
    rmj_u32              event_cap;     /* 0 defaults to 256 */
    rmj_vfx_quality_tier quality_tier;
    rmj_vfx_collision_fn collision_fn;
    void*                collision_user_data;
} rmj_vfx_runtime_desc;

typedef struct rmj_vfx_stats {
    rmj_u32   live_instances;
    rmj_u32   total_alive_particles;
    rmj_u64   total_spawned;
    rmj_u64   total_collisions;
    rmj_u64   total_deaths;
    rmj_u64   total_sub_spawns;
    rmj_u32   events_dropped;
    rmj_usize memory_bytes;
} rmj_vfx_stats;

RMJ_API rmj_result rmj_vfx_system_create(const rmj_vfx_system_desc* desc, rmj_vfx_system_def** out_def);
RMJ_API void       rmj_vfx_system_retain(const rmj_vfx_system_def* def);
RMJ_API void       rmj_vfx_system_release(const rmj_vfx_system_def* def);
RMJ_API void       rmj_vfx_system_destroy(rmj_vfx_system_def* def);
RMJ_API rmj_u32    rmj_vfx_system_emitter_count(const rmj_vfx_system_def* def);
RMJ_API rmj_result rmj_vfx_system_get_emitter_desc(const rmj_vfx_system_def* def,
                                                   rmj_u32 emitter_index,
                                                   rmj_vfx_emitter_desc* out_desc);

/* Build exact 256-byte std140 UBO matching shaders/vfx_sim.comp. */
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
RMJ_API rmj_result rmj_vfx_spawn_event_burst(rmj_vfx_runtime* rt,
                                             const rmj_vfx_system_def* def,
                                             rmj_vec3 world_pos,
                                             rmj_u32 burst_count,
                                             rmj_vfx_instance_h* out_inst);

RMJ_API rmj_result rmj_vfx_runtime_step(rmj_vfx_runtime* rt, rmj_f32 dt);

/* Drain emitted collide/death events produced during the latest step. */
RMJ_API rmj_u32    rmj_vfx_drain_events(rmj_vfx_runtime* rt,
                                        rmj_vfx_event_record* out_events,
                                        rmj_u32 max_events);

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

/* Zero-alloc render packet generators (billboards, stretched sprites, ribbon strip, mesh instances). */
RMJ_API rmj_result rmj_vfx_build_sprite_quads(const rmj_vfx_runtime* rt,
                                              rmj_vfx_instance_h inst,
                                              rmj_u32 emitter_index,
                                              rmj_vec3 cam_right,
                                              rmj_vec3 cam_up,
                                              rmj_vfx_vertex* out_verts,
                                              rmj_u32 max_verts,
                                              rmj_u32* out_vert_count);

RMJ_API rmj_result rmj_vfx_build_ribbon_mesh(const rmj_vfx_runtime* rt,
                                             rmj_vfx_instance_h inst,
                                             rmj_u32 emitter_index,
                                             rmj_vec3 cam_pos,
                                             rmj_vfx_vertex* out_verts,
                                             rmj_u32 max_verts,
                                             rmj_u32* out_vert_count);

RMJ_API rmj_result rmj_vfx_build_mesh_instances(const rmj_vfx_runtime* rt,
                                                rmj_vfx_instance_h inst,
                                                rmj_u32 emitter_index,
                                                rmj_vfx_mesh_instance* out_items,
                                                rmj_u32 max_items,
                                                rmj_u32* out_count);

RMJ_API void rmj_vfx_runtime_get_stats(const rmj_vfx_runtime* rt, rmj_vfx_stats* out_stats);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_VFX_H */
