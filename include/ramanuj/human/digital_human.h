#ifndef RAMANUJ_HUMAN_DIGITAL_HUMAN_H
#define RAMANUJ_HUMAN_DIGITAL_HUMAN_H

#include "../animation/animation_pose.h"
#include "../animation/skeleton.h"
#include "../core/alloc.h"
#include "../core/math.h"
#include "../core/result.h"

#ifndef __cplusplus
#  include <stdalign.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Digital Human Pipeline (T3.2).
 *
 * Guarantees:
 *  - Pure C11, zero Vulkan/Qt/OS/ECS/physics/sequencer dependencies.
 *  - Zero hardcoded character rigs, bone names, meshes, or FACS expression presets;
 *    every topology, Action Unit map, retarget pair, collider, and groom curve is
 *    caller/asset-supplied.
 *  - Zero bare malloc/calloc/realloc/free; all storage goes through rmj_allocator.
 *  - Zero per-frame heap allocations during morph evaluation, FACS solving,
 *    retargeting, and PBD cloth/hair simulation.
 */

#define RMJ_HUMAN_NAME_CAP        64U
#define RMJ_HUMAN_MAX_CORRECTIVES 256U
#define RMJ_HUMAN_MAX_COLLIDERS   32U
#define RMJ_HUMAN_MAX_PARTICLES   65536U
#define RMJ_HUMAN_MAX_CONSTRAINTS 262144U
#define RMJ_HUMAN_MAX_SUBSTEPS    16U
#define RMJ_HUMAN_MAX_ITERATIONS  64U

typedef struct rmj_morph_bank    rmj_morph_bank;
typedef struct rmj_facs_rig      rmj_facs_rig;
typedef struct rmj_retarget_map  rmj_retarget_map;
typedef struct rmj_secondary_sim rmj_secondary_sim;
typedef struct rmj_groom_asset   rmj_groom_asset;

/* ============================================================================
 * 1. Sparse Morph Target / Blendshape Bank
 * ============================================================================ */

typedef struct rmj_morph_delta {
    rmj_u32  vertex_index;
    rmj_vec3 delta_pos;
    rmj_vec3 delta_normal;
    rmj_vec3 delta_tangent;
} rmj_morph_delta;

typedef struct rmj_morph_target_desc {
    const char*            name;        /* Unique non-empty name */
    rmj_u32                target_id;   /* Optional caller/DCC ID */
    const rmj_morph_delta* deltas;      /* Sparse delta array */
    rmj_u32                delta_count;
} rmj_morph_target_desc;

typedef struct rmj_morph_bank_desc {
    rmj_u32                      struct_size;
    rmj_u32                      version;
    const rmj_allocator*         alloc;
    rmj_u32                      base_vertex_count;
    const rmj_morph_target_desc* targets;
    rmj_u32                      target_count;
} rmj_morph_bank_desc;

/* Helper to build a sparse target from dense arrays (skips deltas <= epsilon). */
typedef struct rmj_morph_dense_desc {
    const char*     name;
    rmj_u32         target_id;
    const rmj_vec3* delta_pos;     /* length = base_vertex_count (or NULL) */
    const rmj_vec3* delta_normal;  /* length = base_vertex_count (or NULL) */
    const rmj_vec3* delta_tangent; /* length = base_vertex_count (or NULL) */
    rmj_f32         epsilon;       /* <= 0 defaults to 1e-6f */
} rmj_morph_dense_desc;

RMJ_API rmj_result rmj_morph_bank_create(const rmj_morph_bank_desc* desc, rmj_morph_bank** out_bank);
RMJ_API rmj_result rmj_morph_bank_create_from_dense(const rmj_allocator* alloc,
                                                    rmj_u32 base_vertex_count,
                                                    const rmj_morph_dense_desc* targets,
                                                    rmj_u32 target_count,
                                                    rmj_morph_bank** out_bank);
RMJ_API void       rmj_morph_bank_retain(rmj_morph_bank* bank);
RMJ_API void       rmj_morph_bank_release(rmj_morph_bank* bank);
RMJ_API rmj_u32    rmj_morph_bank_vertex_count(const rmj_morph_bank* bank);
RMJ_API rmj_u32    rmj_morph_bank_target_count(const rmj_morph_bank* bank);
RMJ_API rmj_u32    rmj_morph_bank_target_delta_offset(const rmj_morph_bank* bank, rmj_u32 target_idx);
RMJ_API rmj_u32    rmj_morph_bank_target_delta_count(const rmj_morph_bank* bank, rmj_u32 target_idx);
RMJ_API rmj_u32    rmj_morph_bank_delta_total(const rmj_morph_bank* bank);
RMJ_API const rmj_morph_delta* rmj_morph_bank_deltas(const rmj_morph_bank* bank);
RMJ_API rmj_u32    rmj_morph_bank_find_target(const rmj_morph_bank* bank, const char* name); /* UINT32_MAX if missing */
RMJ_API const char* rmj_morph_bank_target_name(const rmj_morph_bank* bank, rmj_u32 target_idx);

/*
 * Zero-alloc thread-safe sparse blendshape evaluation.
 * Copies base_* into out_* then accumulates active targets (|weight| > 1e-6).
 * out_normals / out_tangents may be NULL (and base_tangents may be NULL).
 */
RMJ_API rmj_result rmj_morph_bank_evaluate(const rmj_morph_bank* bank,
                                           const rmj_f32* weights,
                                           rmj_u32 weight_count,
                                           const rmj_vec3* base_pos,
                                           const rmj_vec3* base_normals,
                                           const rmj_vec4* base_tangents,
                                           rmj_vec3* out_pos,
                                           rmj_vec3* out_normals,
                                           rmj_vec4* out_tangents,
                                           bool renormalize_basis);

/* ============================================================================
 * 2. FACS Action Unit / Expression Rig (with Corrective Combos)
 * ============================================================================ */

typedef struct rmj_facs_binding {
    rmj_u32 au_id;        /* Arbitrary AU / channel ID (e.g. FACS AU01..46, ARKit, Sequencer channel_id) */
    rmj_u32 target_index; /* Index into associated morph bank / target weight buffer */
    rmj_f32 weight_scale; /* Multiplier applied to AU weight */
} rmj_facs_binding;

typedef struct rmj_facs_corrective {
    rmj_u32 au_a;         /* Trigger AU A */
    rmj_u32 au_b;         /* Trigger AU B (drives au_a * au_b) */
    rmj_u32 target_index; /* Corrective morph target index */
    rmj_f32 scale;        /* Multiplier applied to au_a * au_b */
} rmj_facs_corrective;

typedef struct rmj_facs_rig_desc {
    rmj_u32                    struct_size;
    rmj_u32                    version;
    const rmj_allocator*       alloc;
    rmj_u32                    au_count;          /* Max AU slot index + 1 */
    rmj_u32                    target_count;      /* Morph target output array size */
    rmj_f32                    min_weight;        /* Default 0 if min==max==0 */
    rmj_f32                    max_weight;        /* Default 1 if min==max==0 */
    const rmj_facs_binding*    bindings;
    rmj_u32                    binding_count;
    const rmj_facs_corrective* correctives;
    rmj_u32                    corrective_count;
} rmj_facs_rig_desc;

RMJ_API rmj_result rmj_facs_rig_create(const rmj_facs_rig_desc* desc, rmj_facs_rig** out_rig);
RMJ_API void       rmj_facs_rig_destroy(rmj_facs_rig* rig);
RMJ_API rmj_u32    rmj_facs_rig_au_count(const rmj_facs_rig* rig);
RMJ_API rmj_u32    rmj_facs_rig_target_count(const rmj_facs_rig* rig);

/* Zero-alloc evaluation: au_weights[0..au_count-1] -> clamped out_target_weights[0..target_count-1]. */
RMJ_API rmj_result rmj_facs_rig_evaluate(const rmj_facs_rig* rig,
                                         const rmj_f32* au_weights,
                                         rmj_u32 au_count,
                                         rmj_f32* out_target_weights,
                                         rmj_u32 target_cap);

/* Helper feeding (channel_id, weight) pairs (e.g. from T3.1 RMJ_SEQ_TRACK_FACIAL) into AU buffer. */
RMJ_API rmj_result rmj_facs_apply_channel_override(const rmj_facs_rig* rig,
                                                   rmj_u32 channel_id,
                                                   rmj_f32 weight,
                                                   rmj_f32* inout_au_weights,
                                                   rmj_u32 au_cap);

/* ============================================================================
 * 3. Cross-Rig Skeleton Retargeting (Bind-Pose Delta + Height Ratio Scaling)
 * ============================================================================ */

typedef struct rmj_retarget_bone_pair {
    rmj_u32 src_bone;          /* Bone index in source skeleton */
    rmj_u32 dst_bone;          /* Bone index in target skeleton */
    bool    match_translation; /* Retarget scaled local/global translation delta (e.g. hips/root) */
    rmj_f32 weight;            /* Blend weight [0..1] (0 defaults to 1.0f if explicitly unset? Use explicit >0..1) */
} rmj_retarget_bone_pair;

typedef struct rmj_retarget_desc {
    rmj_u32                       struct_size;
    rmj_u32                       version;
    const rmj_allocator*          alloc;
    const rmj_skeleton_registry*  src_reg;
    rmj_skeleton_h                src_skel;
    const rmj_skeleton_registry*  dst_reg;
    rmj_skeleton_h                dst_skel;
    const rmj_retarget_bone_pair* pairs;
    rmj_u32                       pair_count;
    rmj_f32                       height_scale; /* If <= 0, auto-computed from first match_translation pair (else 1.0) */
} rmj_retarget_desc;

RMJ_API rmj_result rmj_retarget_map_create(const rmj_retarget_desc* desc, rmj_retarget_map** out_map);
RMJ_API void       rmj_retarget_map_destroy(rmj_retarget_map* map);
RMJ_API rmj_f32    rmj_retarget_map_height_scale(const rmj_retarget_map* map);

/*
 * Zero-alloc thread-safe cross-rig pose retargeting.
 * Preserves world-space limb rotations across differing rest poses/bone axes
 * and scales root/hips translation deltas by height_scale.
 * Unmapped bones in dst_pose retain their target bind-pose transforms.
 */
RMJ_API rmj_result rmj_retarget_apply(const rmj_retarget_map* map,
                                      const rmj_skeleton_registry* src_reg,
                                      rmj_skeleton_h src_skel,
                                      const rmj_anim_pose* src_pose,
                                      const rmj_skeleton_registry* dst_reg,
                                      rmj_skeleton_h dst_skel,
                                      rmj_anim_pose* dst_pose);

/* ============================================================================
 * 4. Secondary Cloth & Hair Strand PBD / Verlet Physics Solver
 * ============================================================================ */

typedef struct rmj_secondary_particle_desc {
    rmj_vec3 position;
    rmj_f32  inv_mass; /* 0.0f = pinned anchor */
    rmj_f32  radius;   /* Collision thickness >= 0 */
} rmj_secondary_particle_desc;

typedef struct rmj_secondary_constraint_desc {
    rmj_u32 a;
    rmj_u32 b;
    rmj_f32 rest_length; /* If <= 0, auto-computed from initial particle positions */
    rmj_f32 stiffness;   /* (0..1] */
} rmj_secondary_constraint_desc;

typedef enum rmj_human_collider_type {
    RMJ_HUMAN_COLLIDER_SPHERE  = 0,
    RMJ_HUMAN_COLLIDER_CAPSULE = 1
} rmj_human_collider_type;

typedef struct rmj_human_collider {
    rmj_human_collider_type type;
    rmj_vec3                p0;     /* Center (sphere) or segment start (capsule) */
    rmj_vec3                p1;     /* Segment end (capsule) */
    rmj_f32                 radius; /* > 0 */
} rmj_human_collider;

typedef struct rmj_secondary_sim_desc {
    rmj_u32                              struct_size;
    rmj_u32                              version;
    const rmj_allocator*                 alloc;
    const rmj_secondary_particle_desc*   particles;
    rmj_u32                              particle_count;
    const rmj_secondary_constraint_desc* constraints;
    rmj_u32                              constraint_count;
    rmj_u32                              substeps;       /* 0 defaults to 2 */
    rmj_u32                              iterations;     /* 0 defaults to 6 */
    rmj_f32                              damping;        /* [0..1), velocity damping per step */
    rmj_f32                              max_speed;      /* 0 defaults to 25.0 m/s */
    rmj_vec3                             gravity;        /* e.g. (0, -9.81, 0) */
    bool                                 use_ground_y;
    rmj_f32                              ground_y;
} rmj_secondary_sim_desc;

RMJ_API rmj_result rmj_secondary_sim_create(const rmj_secondary_sim_desc* desc, rmj_secondary_sim** out_sim);
RMJ_API void       rmj_secondary_sim_destroy(rmj_secondary_sim* sim);
RMJ_API rmj_u32    rmj_secondary_sim_particle_count(const rmj_secondary_sim* sim);

/* Pins particle at world_pos and sets its inverse mass to 0.0f. */
RMJ_API rmj_result rmj_secondary_sim_set_pin(rmj_secondary_sim* sim, rmj_u32 index, rmj_vec3 world_pos);
/* Explicitly sets particle inverse mass (0 = pinned, > 0 = dynamic). */
RMJ_API rmj_result rmj_secondary_sim_set_inv_mass(rmj_secondary_sim* sim, rmj_u32 index, rmj_f32 inv_mass);
/* Unpins a particle by setting inverse mass > 0. */
RMJ_API rmj_result rmj_secondary_sim_unpin(rmj_secondary_sim* sim, rmj_u32 index, rmj_f32 inv_mass);
RMJ_API rmj_result rmj_secondary_sim_get_inv_mass(const rmj_secondary_sim* sim, rmj_u32 index, rmj_f32* out_inv_mass);
RMJ_API rmj_result rmj_secondary_sim_set_colliders(rmj_secondary_sim* sim,
                                                   const rmj_human_collider* colliders,
                                                   rmj_u32 count);
RMJ_API rmj_result rmj_secondary_sim_set_wind(rmj_secondary_sim* sim, rmj_vec3 wind, rmj_f32 gust_amp, rmj_f32 gust_freq);
/* Shifts all live & previous particle positions uniformly (prevents camera-cut/teleport explosion). */
RMJ_API void       rmj_secondary_sim_teleport(rmj_secondary_sim* sim, rmj_vec3 delta);
/* Zero-alloc PBD step. */
RMJ_API rmj_result rmj_secondary_sim_step(rmj_secondary_sim* sim, rmj_f32 dt);
RMJ_API rmj_result rmj_secondary_sim_get_position(const rmj_secondary_sim* sim, rmj_u32 index, rmj_vec3* out_pos);
RMJ_API const rmj_vec3* rmj_secondary_sim_positions(const rmj_secondary_sim* sim);

/* ============================================================================
 * 5. Groom Hair Strands & GPU-Aligned Skin/Eye/Hair Material Params (std140)
 * ============================================================================ */

typedef struct rmj_groom_desc {
    rmj_u32              struct_size;
    rmj_u32              version;
    const rmj_allocator* alloc;
    const rmj_u32*       curve_offsets;  /* length = strand_count + 1, monotonic starting at 0 */
    rmj_u32              strand_count;
    const rmj_vec4*      control_points; /* xyz = local pos, w = radius >= 0 */
    rmj_u32              point_count;
    const rmj_vec2*      root_uvs;       /* optional length = strand_count */
} rmj_groom_desc;

RMJ_API rmj_result rmj_groom_create(const rmj_groom_desc* desc, rmj_groom_asset** out_groom);
RMJ_API void       rmj_groom_destroy(rmj_groom_asset* groom);
RMJ_API rmj_u32    rmj_groom_strand_count(const rmj_groom_asset* groom);
RMJ_API rmj_u32    rmj_groom_point_count(const rmj_groom_asset* groom);
RMJ_API const rmj_u32*  rmj_groom_curve_offsets(const rmj_groom_asset* groom);
RMJ_API const rmj_vec4* rmj_groom_control_points(const rmj_groom_asset* groom);
RMJ_API rmj_usize  rmj_groom_memory_bytes(const rmj_groom_asset* groom);

/* std140 UBO matching shaders/skin_sss.frag (64 bytes). */
typedef struct rmj_skin_material_params {
    alignas(16) rmj_vec4 albedo_roughness;    /* rgb = base albedo, a = primary roughness */
    alignas(16) rmj_vec4 sss_tint_radius;     /* rgb = scatter color (dermis), a = scatter radius */
    alignas(16) rmj_vec4 spec_dual_lobe;      /* x = lobe1_weight, y = lobe2_rough, z = lobe2_weight, w = oiliness */
    alignas(16) rmj_vec4 translucency_params; /* x = thickness, y = translucency_power, z = melanin, w = normal_atten */
} rmj_skin_material_params;

/* std140 UBO matching shaders/hair_marschner.frag (48 bytes). */
typedef struct rmj_hair_material_params {
    alignas(16) rmj_vec4 melanin_red_rough;   /* x = melanin [0..1], y = redness [0..1], z = roughness, w = radial_rough */
    alignas(16) rmj_vec4 tint_shift;          /* rgb = tint multiplier, w = cuticle shift (deg/rad factor) */
    alignas(16) rmj_vec4 lobe_weights;        /* x = R, y = TT, z = TRT, w = alpha_cutoff */
} rmj_hair_material_params;

/* Physically-based eye/cornea surface descriptor. */
typedef struct rmj_eye_material_params {
    rmj_f32  ior;              /* ~1.376 human cornea */
    rmj_f32  iris_depth;       /* parallax refraction depth */
    rmj_f32  cornea_roughness; /* very low (~0.02..0.06) */
    rmj_f32  sclera_sss;       /* subtle sclera subsurface scatter */
    rmj_vec3 iris_color;
    rmj_vec3 sclera_color;
} rmj_eye_material_params;

/* std140 UBO matching shaders/eye_refract.frag (64 bytes). */
typedef struct rmj_eye_material_gpu_params {
    alignas(16) rmj_vec4 iris_color_radius;    /* rgb = iris albedo, a = iris UV radius (e.g. 0.24) */
    alignas(16) rmj_vec4 sclera_color_sss;     /* rgb = sclera albedo, a = sclera SSS wrap */
    alignas(16) rmj_vec4 refraction_params;    /* x = ior (1.376), y = iris_depth, z = cornea_rough, w = pupil_radius */
    alignas(16) rmj_vec4 eye_forward_limbus;   /* xyz = local gaze forward, w = limbus darkening */
} rmj_eye_material_gpu_params;

RMJ_API rmj_result rmj_skin_material_validate(const rmj_skin_material_params* p);
RMJ_API rmj_result rmj_hair_material_validate(const rmj_hair_material_params* p);
RMJ_API rmj_result rmj_eye_material_validate(const rmj_eye_material_params* p);
RMJ_API rmj_vec3   rmj_hair_melanin_to_rgb(rmj_f32 melanin, rmj_f32 redness);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_HUMAN_DIGITAL_HUMAN_H */
