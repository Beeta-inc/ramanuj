#ifndef RAMANUJ_ANIMATION_CLIP_H
#define RAMANUJ_ANIMATION_CLIP_H

#include "animation_pose.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Animation Clips & Stateless Sampling (T2.3-B).
 *
 * Guarantees:
 *  - Shared immutable clip assets stored in rmj_anim_clip_registry with generation-checked handles.
 *  - Sampling is pure, thread-safe, zero-alloc, and completely independent of playback instances
 *    (reusable for runtime playback, blending, editor scrubbing, cinematics & replay).
 *  - Validates strictly non-decreasing non-negative finite key timestamps, finite vec3 values,
 *    and finite non-zero quaternions (normalized on ingest).
 */

#define RMJ_ANIM_CLIP_MAX_CHANNELS 65536U

typedef struct rmj_anim_clip_registry rmj_anim_clip_registry;

typedef struct rmj_anim_clip_h {
    rmj_handle handle;
} rmj_anim_clip_h;

#define RMJ_ANIM_CLIP_H_INVALID ((rmj_anim_clip_h){ RMJ_HANDLE_INVALID })

typedef enum rmj_anim_interp {
    RMJ_ANIM_INTERP_STEP = 0,
    RMJ_ANIM_INTERP_LINEAR = 1,
    RMJ_ANIM_INTERP_CUBICSPLINE = 2
} rmj_anim_interp;

typedef struct rmj_vec3_key {
    rmj_f32  time;
    rmj_vec3 value;
} rmj_vec3_key;

typedef struct rmj_quat_key {
    rmj_f32  time;
    rmj_quat value;
} rmj_quat_key;

typedef struct rmj_anim_channel_desc {
    rmj_u32             target_bone;
    rmj_anim_interp     interp;
    const rmj_vec3_key* pos_keys;
    rmj_u32             pos_count;
    const rmj_quat_key* rot_keys;
    rmj_u32             rot_count;
    const rmj_vec3_key* scale_keys;
    rmj_u32             scale_count;
    /* Optional Hermite tangents (required for each populated track when interp == CUBICSPLINE) */
    const rmj_vec3*     pos_in_tangents;
    const rmj_vec3*     pos_out_tangents;
    const rmj_quat*     rot_in_tangents;
    const rmj_quat*     rot_out_tangents;
    const rmj_vec3*     scale_in_tangents;
    const rmj_vec3*     scale_out_tangents;
} rmj_anim_channel_desc;

typedef struct rmj_anim_clip_desc {
    rmj_u32                      struct_size;
    rmj_u32                      version;
    const char*                  name;          /* Optional clip name */
    rmj_f32                      duration;      /* 0 auto-computes max keyframe timestamp */
    const rmj_anim_channel_desc* channels;
    rmj_u32                      channel_count;
} rmj_anim_clip_desc;

typedef struct rmj_anim_clip_registry_desc {
    rmj_u32              struct_size;
    rmj_u32              version;
    const rmj_allocator* alloc;     /* NULL uses default allocator */
    rmj_u32              max_clips; /* 0 defaults to 512 */
} rmj_anim_clip_registry_desc;

RMJ_API rmj_result rmj_anim_clip_registry_create(const rmj_anim_clip_registry_desc* desc,
                                                 rmj_anim_clip_registry** out_reg);
RMJ_API void       rmj_anim_clip_registry_destroy(rmj_anim_clip_registry* reg);

RMJ_API rmj_result rmj_anim_clip_create(rmj_anim_clip_registry* reg,
                                        const rmj_anim_clip_desc* desc,
                                        rmj_anim_clip_h* out_clip);
RMJ_API rmj_result rmj_anim_clip_destroy(rmj_anim_clip_registry* reg, rmj_anim_clip_h clip);
RMJ_API bool       rmj_anim_clip_is_valid(const rmj_anim_clip_registry* reg, rmj_anim_clip_h clip);

RMJ_API const char* rmj_anim_clip_get_name(const rmj_anim_clip_registry* reg, rmj_anim_clip_h clip);
RMJ_API rmj_f32     rmj_anim_clip_get_duration(const rmj_anim_clip_registry* reg, rmj_anim_clip_h clip);
RMJ_API rmj_u32     rmj_anim_clip_get_channel_count(const rmj_anim_clip_registry* reg, rmj_anim_clip_h clip);

/*
 * Stateless thread-safe sampler (zero heap allocations).
 * Only bones/TRS properties that have channels in the clip are overwritten in out_pose;
 * missing channels preserve whatever value is already in out_pose (typically bind pose).
 */
RMJ_API rmj_result rmj_anim_clip_sample(const rmj_anim_clip_registry* reg,
                                        rmj_anim_clip_h clip,
                                        rmj_f32 time_sec,
                                        bool loop,
                                        rmj_anim_pose* out_pose);

RMJ_API rmj_result rmj_anim_clip_sample_normalized(const rmj_anim_clip_registry* reg,
                                                   rmj_anim_clip_h clip,
                                                   rmj_f32 norm_time,
                                                   rmj_anim_pose* out_pose);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_ANIMATION_CLIP_H */
