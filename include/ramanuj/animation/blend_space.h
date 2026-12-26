#ifndef RAMANUJ_ANIMATION_BLEND_SPACE_H
#define RAMANUJ_ANIMATION_BLEND_SPACE_H

#include "animation_clip.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 1D & 2D Parametric Blend Spaces (T2.3-E).
 *
 * Guarantees:
 *  - Pure C11, zero Vulkan/Qt/OS headers; zero hardcoded axis/clip names.
 *  - Generation-checked immutable rmj_blend_space_h definitions backed by
 *    rmj_blend_space_registry, safely shared across concurrent workers.
 *  - 1D blend spaces sort samples automatically and interpolate linearly with
 *    exact boundary clamping.
 *  - 2D blend spaces build a double-precision Bowyer-Watson Delaunay triangulation
 *    over arbitrary scattered sample coordinates, yielding exact barycentric weights
 *    inside the convex hull and continuous closest-boundary-edge projection outside
 *    (plus automatic collinear-line projection fallback when samples share a line).
 *  - Evaluation is stateless, thread-safe, and zero-alloc, using phase-synchronized
 *    normalized clip time and hemisphere-aligned quaternion blending (exact SLERP
 *    when two samples are active).
 */

#define RMJ_BLEND_SPACE_MAX_SAMPLES 256U
#define RMJ_BLEND_SPACE_MAX_ACTIVE  3U
#define RMJ_BLEND_SPACE_NAME_CAP    64U

typedef struct rmj_blend_space_registry rmj_blend_space_registry;

typedef struct rmj_blend_space_h {
    rmj_handle handle;
} rmj_blend_space_h;

#define RMJ_BLEND_SPACE_H_INVALID ((rmj_blend_space_h){ RMJ_HANDLE_INVALID })

typedef enum rmj_blend_space_type {
    RMJ_BLEND_SPACE_1D = 0,
    RMJ_BLEND_SPACE_2D = 1
} rmj_blend_space_type;

typedef struct rmj_blend_sample_desc {
    rmj_anim_clip_h clip;
    rmj_f32         x;           /* First parameter axis coordinate */
    rmj_f32         y;           /* Second parameter axis coordinate (ignored for 1D) */
    rmj_f32         speed_scale; /* Playback rate factor (0 defaults to 1.0f; must be > 0 if set) */
} rmj_blend_sample_desc;

typedef struct rmj_blend_space_desc {
    rmj_u32                      struct_size;
    rmj_u32                      version;
    const char*                  name;      /* Optional name */
    rmj_blend_space_type         type;
    const rmj_anim_clip_registry* clip_reg; /* Validated on creation */
    const rmj_blend_sample_desc* samples;
    rmj_u32                      sample_count; /* [1..RMJ_BLEND_SPACE_MAX_SAMPLES] */
} rmj_blend_space_desc;

typedef struct rmj_blend_space_registry_desc {
    rmj_u32              struct_size;
    rmj_u32              version;
    const rmj_allocator* alloc;            /* NULL uses default allocator */
    rmj_u32              max_blend_spaces; /* 0 defaults to 128 */
} rmj_blend_space_registry_desc;

typedef struct rmj_blend_weights {
    rmj_u32 sample_indices[RMJ_BLEND_SPACE_MAX_ACTIVE]; /* Indices in original desc order */
    rmj_f32 weights[RMJ_BLEND_SPACE_MAX_ACTIVE];        /* Non-negative, normalized sum == 1.0 */
    rmj_u32 active_count;                               /* [1..3] */
} rmj_blend_weights;

RMJ_API rmj_result rmj_blend_space_registry_create(const rmj_blend_space_registry_desc* desc,
                                                   rmj_blend_space_registry** out_reg);
RMJ_API void       rmj_blend_space_registry_destroy(rmj_blend_space_registry* reg);

RMJ_API rmj_result rmj_blend_space_create(rmj_blend_space_registry* reg,
                                          const rmj_blend_space_desc* desc,
                                          rmj_blend_space_h* out_bs);
RMJ_API rmj_result rmj_blend_space_destroy(rmj_blend_space_registry* reg, rmj_blend_space_h bs);
RMJ_API bool       rmj_blend_space_is_valid(const rmj_blend_space_registry* reg, rmj_blend_space_h bs);

RMJ_API rmj_u32    rmj_blend_space_sample_count(const rmj_blend_space_registry* reg, rmj_blend_space_h bs);
RMJ_API rmj_u32    rmj_blend_space_triangle_count(const rmj_blend_space_registry* reg, rmj_blend_space_h bs);
RMJ_API rmj_u32    rmj_blend_space_hull_edge_count(const rmj_blend_space_registry* reg, rmj_blend_space_h bs);
RMJ_API rmj_anim_clip_h rmj_blend_space_get_sample_clip(const rmj_blend_space_registry* reg,
                                                        rmj_blend_space_h bs,
                                                        rmj_u32 sample_index);

/*
 * Compute normalized blending weights at parameter coordinates (param_x, param_y).
 * Zero heap allocations; thread-safe. For 1D blend spaces, param_y is ignored.
 */
RMJ_API rmj_result rmj_blend_space_compute_weights(const rmj_blend_space_registry* reg,
                                                   rmj_blend_space_h bs,
                                                   rmj_f32 param_x,
                                                   rmj_f32 param_y,
                                                   rmj_blend_weights* out_weights);

/* Compute weighted effective cycle duration (seconds) for synchronized phase advancement. */
RMJ_API rmj_result rmj_blend_space_get_cycle_duration(const rmj_blend_space_registry* reg,
                                                      const rmj_anim_clip_registry* clip_reg,
                                                      rmj_blend_space_h bs,
                                                      const rmj_blend_weights* weights,
                                                      rmj_f32* out_duration);

/*
 * Stateless thread-safe zero-alloc pose evaluation at normalized cycle phase norm_time.
 * If looping is true, norm_time wraps into [0, 1); otherwise clamps to [0, 1].
 * scratch_pose must be initialized with the same bone count as out_pose (and != out_pose).
 * If eval_globals is true, evaluates global (and optionally skin) matrices via skel_reg/skel.
 */
RMJ_API rmj_result rmj_blend_space_evaluate(const rmj_blend_space_registry* reg,
                                            rmj_blend_space_h bs,
                                            const rmj_skeleton_registry* skel_reg,
                                            rmj_skeleton_h skel,
                                            const rmj_anim_clip_registry* clip_reg,
                                            rmj_f32 param_x,
                                            rmj_f32 param_y,
                                            rmj_f32 norm_time,
                                            bool looping,
                                            rmj_anim_pose* scratch_pose,
                                            rmj_anim_pose* out_pose,
                                            bool eval_globals,
                                            bool compute_skin);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_ANIMATION_BLEND_SPACE_H */
