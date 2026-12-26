#ifndef RAMANUJ_ANIMATION_INTERNAL_H
#define RAMANUJ_ANIMATION_INTERNAL_H

#include "ramanuj/animation/animation_clip.h"

typedef struct rmj_anim_channel_data {
    rmj_u32         target_bone;
    rmj_anim_interp interp;
    rmj_vec3_key*   pos_keys;
    rmj_vec3*       pos_in_tangents;
    rmj_vec3*       pos_out_tangents;
    rmj_u32         pos_count;
    rmj_quat_key*   rot_keys;
    rmj_quat*       rot_in_tangents;
    rmj_quat*       rot_out_tangents;
    rmj_u32         rot_count;
    rmj_vec3_key*   scale_keys;
    rmj_vec3*       scale_in_tangents;
    rmj_vec3*       scale_out_tangents;
    rmj_u32         scale_count;
} rmj_anim_channel_data;

typedef struct rmj_anim_clip_data {
    bool                   active;
    rmj_anim_clip_h        handle;
    char*                  name;
    rmj_usize              name_bytes;
    rmj_f32                duration;
    rmj_anim_channel_data* channels;
    rmj_u32                channel_count;
} rmj_anim_clip_data;

struct rmj_anim_clip_registry {
    const rmj_allocator* alloc;
    rmj_u32              max_clips;
    rmj_handle_pool      handles;
    rmj_anim_clip_data*  slots;
};

const rmj_anim_clip_data* rmj_anim_clip_get_data(const rmj_anim_clip_registry* reg,
                                                 rmj_anim_clip_h clip);

rmj_vec3 rmj_anim_eval_vec3_track(const rmj_vec3_key* keys,
                                  const rmj_vec3* in_tan,
                                  const rmj_vec3* out_tan,
                                  rmj_u32 count,
                                  rmj_f32 t,
                                  rmj_anim_interp interp);

rmj_quat rmj_anim_eval_quat_track(const rmj_quat_key* keys,
                                  const rmj_quat* in_tan,
                                  const rmj_quat* out_tan,
                                  rmj_u32 count,
                                  rmj_f32 t,
                                  rmj_anim_interp interp);

rmj_result rmj_anim_clip_sample_internal(const rmj_anim_clip_registry* reg,
                                         rmj_anim_clip_h clip,
                                         rmj_f32 time_sec,
                                         bool loop,
                                         const rmj_f32* mask_weights,
                                         rmj_u32 mask_count,
                                         rmj_anim_pose* out_pose);

#endif /* RAMANUJ_ANIMATION_INTERNAL_H */
