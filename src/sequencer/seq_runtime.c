#include "ramanuj/sequencer/seq_runtime.h"

#include <string.h>

typedef struct rt_anim_clip_entry {
    bool            active;
    rmj_u64         asset_id;
    rmj_anim_clip_h handle;
} rt_anim_clip_entry;

typedef struct rt_anim_target {
    bool               active;
    rmj_u64            target_id;
    rmj_anim_instance* inst;
    bool               compute_skin;
} rt_anim_target;

typedef struct rt_facial_target {
    bool                active;
    rmj_u64             target_id;
    const rmj_facs_rig* rig;
    rmj_f32*            au_weights;
    rmj_u32             au_cap;
    rmj_f32*            out_morph_weights;
    rmj_u32             morph_cap;
    bool                dirty;
} rt_facial_target;

typedef struct rt_audio_entry {
    bool             active;
    rmj_u64          asset_id;
    rmj_audio_clip_h handle;
} rt_audio_entry;

typedef struct rt_vfx_entry {
    bool                      active;
    rmj_u64                   asset_id;
    const rmj_vfx_system_def* def;
} rt_vfx_entry;

struct rmj_seq_runtime_bridge {
    const rmj_allocator*  alloc;
    rmj_audio_engine*     audio_eng;
    rmj_vfx_runtime*      vfx_rt;
    rt_anim_clip_entry    anim_clips[RMJ_SEQ_RT_MAX_CLIPS];
    rt_anim_target        anim_targets[RMJ_SEQ_RT_MAX_ANIMS];
    rt_facial_target      facial_targets[RMJ_SEQ_RT_MAX_FACIALS];
    rt_audio_entry        audio_clips[RMJ_SEQ_RT_MAX_CLIPS];
    rt_vfx_entry          vfx_systems[RMJ_SEQ_RT_MAX_VFX];
    rmj_seq_runtime_stats stats;
};

static void cb_anim(void* ud, const rmj_seq_anim_eval* anim) {
    rmj_seq_runtime_bridge* br = (rmj_seq_runtime_bridge*)ud;
    if (!br || !anim) return;
    rt_anim_target* tgt = NULL;
    for (rmj_u32 i = 0U; i < RMJ_SEQ_RT_MAX_ANIMS; ++i) {
        if (br->anim_targets[i].active && br->anim_targets[i].target_id == anim->target_id) {
            tgt = &br->anim_targets[i];
            break;
        }
    }
    if (!tgt || !tgt->inst) { br->stats.anim_misses++; return; }

    rmj_anim_clip_h clip = RMJ_ANIM_CLIP_H_INVALID;
    for (rmj_u32 i = 0U; i < RMJ_SEQ_RT_MAX_CLIPS; ++i) {
        if (br->anim_clips[i].active && br->anim_clips[i].asset_id == anim->clip_asset_id) {
            clip = br->anim_clips[i].handle;
            break;
        }
    }
    if (!rmj_handle_is_valid(clip.handle)) { br->stats.anim_misses++; return; }

    if (!rmj_handle_eq(tgt->inst->clip.handle, clip.handle) || !tgt->inst->playing) {
        if (!rmj_result_is_ok(rmj_anim_instance_play(tgt->inst, clip, anim->looping, false))) {
            br->stats.anim_misses++;
            return;
        }
    }
    tgt->inst->looping = anim->looping;
    rmj_f32 st = anim->sample_time;
    if (st < 0.0f) st = 0.0f;
    if (rmj_result_is_ok(rmj_anim_instance_set_time(tgt->inst, st)) &&
        rmj_result_is_ok(rmj_anim_instance_evaluate(tgt->inst, tgt->compute_skin))) {
        br->stats.anim_applied++;
    } else {
        br->stats.anim_misses++;
    }
}

static void cb_facial(void* ud, const rmj_seq_facial_eval* facial) {
    rmj_seq_runtime_bridge* br = (rmj_seq_runtime_bridge*)ud;
    if (!br || !facial) return;
    for (rmj_u32 i = 0U; i < RMJ_SEQ_RT_MAX_FACIALS; ++i) {
        rt_facial_target* ft = &br->facial_targets[i];
        if (!ft->active || ft->target_id != facial->target_id) continue;
        if (rmj_result_is_ok(rmj_facs_apply_channel_override(
                ft->rig, facial->channel_id, facial->weight, ft->au_weights, ft->au_cap))) {
            ft->dirty = true;
            br->stats.facial_applied++;
        } else {
            br->stats.facial_misses++;
        }
        return;
    }
    br->stats.facial_misses++;
}

static void cb_audio(void* ud, const rmj_seq_trigger* trig) {
    rmj_seq_runtime_bridge* br = (rmj_seq_runtime_bridge*)ud;
    if (!br || !trig || !br->audio_eng) { if (br) br->stats.audio_misses++; return; }
    rmj_audio_clip_h clip = RMJ_AUDIO_CLIP_INVALID;
    for (rmj_u32 i = 0U; i < RMJ_SEQ_RT_MAX_CLIPS; ++i) {
        if (br->audio_clips[i].active && br->audio_clips[i].asset_id == trig->asset_or_event_id) {
            clip = br->audio_clips[i].handle;
            break;
        }
    }
    if (!rmj_handle_is_valid(clip.handle)) { br->stats.audio_misses++; return; }

    rmj_audio_voice_desc vd = RMJ_DESC_INIT(rmj_audio_voice_desc);
    vd.clip = clip;
    vd.bus_id = trig->bus_or_burst < RMJ_AUDIO_MAX_BUSES ? trig->bus_or_burst : RMJ_AUDIO_MASTER_BUS;
    vd.gain = trig->gain;
    vd.pitch = 1.0f;
    vd.priority = 1.0f;
    rmj_audio_voice_h vh = RMJ_AUDIO_VOICE_INVALID;
    if (rmj_result_is_ok(rmj_audio_voice_play(br->audio_eng, &vd, &vh))) {
        br->stats.audio_triggered++;
    } else {
        br->stats.audio_misses++;
    }
}

static void cb_vfx(void* ud, const rmj_seq_trigger* trig) {
    rmj_seq_runtime_bridge* br = (rmj_seq_runtime_bridge*)ud;
    if (!br || !trig || !br->vfx_rt) { if (br) br->stats.vfx_misses++; return; }
    const rmj_vfx_system_def* def = NULL;
    for (rmj_u32 i = 0U; i < RMJ_SEQ_RT_MAX_VFX; ++i) {
        if (br->vfx_systems[i].active && br->vfx_systems[i].asset_id == trig->asset_or_event_id) {
            def = br->vfx_systems[i].def;
            break;
        }
    }
    if (!def) { br->stats.vfx_misses++; return; }
    rmj_vfx_instance_h inst = RMJ_VFX_INSTANCE_INVALID;
    if (rmj_result_is_ok(rmj_vfx_spawn_event_burst(
            br->vfx_rt, def, trig->local_offset, trig->bus_or_burst ? trig->bus_or_burst : 1U, &inst))) {
        br->stats.vfx_triggered++;
    } else {
        br->stats.vfx_misses++;
    }
}

rmj_result rmj_seq_runtime_create(const rmj_allocator* alloc,
                                  rmj_audio_engine* audio_eng,
                                  rmj_vfx_runtime* vfx_rt,
                                  rmj_seq_runtime_bridge** out_bridge) {
    if (!out_bridge) return RMJ_ERR_INVALID_ARG;
    *out_bridge = NULL;
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_seq_runtime_bridge* br = (rmj_seq_runtime_bridge*)rmj_alloc_aligned(
        a, sizeof(*br), _Alignof(rmj_seq_runtime_bridge), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!br) return RMJ_ERR_OUT_OF_MEMORY;
    memset(br, 0, sizeof(*br));
    br->alloc = a;
    br->audio_eng = audio_eng;
    br->vfx_rt = vfx_rt;
    *out_bridge = br;
    return RMJ_OK;
}

void rmj_seq_runtime_destroy(rmj_seq_runtime_bridge* br) {
    if (!br) return;
    for (rmj_u32 i = 0U; i < RMJ_SEQ_RT_MAX_VFX; ++i) {
        if (br->vfx_systems[i].active && br->vfx_systems[i].def) {
            rmj_vfx_system_release(br->vfx_systems[i].def);
            br->vfx_systems[i].def = NULL;
            br->vfx_systems[i].active = false;
        }
    }
    rmj_free_aligned(br->alloc, br, sizeof(*br), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
}

rmj_result rmj_seq_runtime_register_anim_clip(rmj_seq_runtime_bridge* br,
                                              rmj_u64 clip_asset_id,
                                              rmj_anim_clip_h clip) {
    if (!br || clip_asset_id == 0ULL || !rmj_handle_is_valid(clip.handle)) return RMJ_ERR_INVALID_ARG;
    for (rmj_u32 i = 0U; i < RMJ_SEQ_RT_MAX_CLIPS; ++i) {
        if (br->anim_clips[i].active && br->anim_clips[i].asset_id == clip_asset_id) {
            br->anim_clips[i].handle = clip; return RMJ_OK;
        }
    }
    for (rmj_u32 i = 0U; i < RMJ_SEQ_RT_MAX_CLIPS; ++i) {
        if (!br->anim_clips[i].active) {
            br->anim_clips[i] = (rt_anim_clip_entry){ true, clip_asset_id, clip }; return RMJ_OK;
        }
    }
    return RMJ_ERR_CAPACITY;
}

rmj_result rmj_seq_runtime_unregister_anim_clip(rmj_seq_runtime_bridge* br,
                                                rmj_u64 clip_asset_id) {
    if (!br || clip_asset_id == 0ULL) return RMJ_ERR_INVALID_ARG;
    for (rmj_u32 i = 0U; i < RMJ_SEQ_RT_MAX_CLIPS; ++i) {
        if (br->anim_clips[i].active && br->anim_clips[i].asset_id == clip_asset_id) {
            memset(&br->anim_clips[i], 0, sizeof(br->anim_clips[i]));
            return RMJ_OK;
        }
    }
    return RMJ_ERR_NOT_FOUND;
}

rmj_result rmj_seq_runtime_bind_anim_target(rmj_seq_runtime_bridge* br,
                                            rmj_u64 target_id,
                                            rmj_anim_instance* inst,
                                            bool compute_skin) {
    if (!br || !inst) return RMJ_ERR_INVALID_ARG;
    for (rmj_u32 i = 0U; i < RMJ_SEQ_RT_MAX_ANIMS; ++i) {
        if (br->anim_targets[i].active && br->anim_targets[i].target_id == target_id) {
            br->anim_targets[i] = (rt_anim_target){ true, target_id, inst, compute_skin }; return RMJ_OK;
        }
    }
    for (rmj_u32 i = 0U; i < RMJ_SEQ_RT_MAX_ANIMS; ++i) {
        if (!br->anim_targets[i].active) {
            br->anim_targets[i] = (rt_anim_target){ true, target_id, inst, compute_skin }; return RMJ_OK;
        }
    }
    return RMJ_ERR_CAPACITY;
}

rmj_result rmj_seq_runtime_unbind_anim_target(rmj_seq_runtime_bridge* br,
                                              rmj_u64 target_id) {
    if (!br) return RMJ_ERR_INVALID_ARG;
    for (rmj_u32 i = 0U; i < RMJ_SEQ_RT_MAX_ANIMS; ++i) {
        if (br->anim_targets[i].active && br->anim_targets[i].target_id == target_id) {
            memset(&br->anim_targets[i], 0, sizeof(br->anim_targets[i]));
            return RMJ_OK;
        }
    }
    return RMJ_ERR_NOT_FOUND;
}

rmj_result rmj_seq_runtime_bind_facial_target(rmj_seq_runtime_bridge* br,
                                              rmj_u64 target_id,
                                              const rmj_facs_rig* rig,
                                              rmj_f32* au_weights,
                                              rmj_u32 au_cap,
                                              rmj_f32* out_morph_weights,
                                              rmj_u32 morph_cap) {
    if (!br || !rig || !au_weights || !out_morph_weights ||
        au_cap == 0U || morph_cap < rmj_facs_rig_target_count(rig)) {
        return RMJ_ERR_INVALID_ARG;
    }
    for (rmj_u32 i = 0U; i < RMJ_SEQ_RT_MAX_FACIALS; ++i) {
        if (br->facial_targets[i].active && br->facial_targets[i].target_id == target_id) {
            br->facial_targets[i] = (rt_facial_target){
                true, target_id, rig, au_weights, au_cap, out_morph_weights, morph_cap, false
            };
            return RMJ_OK;
        }
    }
    for (rmj_u32 i = 0U; i < RMJ_SEQ_RT_MAX_FACIALS; ++i) {
        if (!br->facial_targets[i].active) {
            br->facial_targets[i] = (rt_facial_target){
                true, target_id, rig, au_weights, au_cap, out_morph_weights, morph_cap, false
            };
            return RMJ_OK;
        }
    }
    return RMJ_ERR_CAPACITY;
}

rmj_result rmj_seq_runtime_unbind_facial_target(rmj_seq_runtime_bridge* br,
                                                rmj_u64 target_id) {
    if (!br) return RMJ_ERR_INVALID_ARG;
    for (rmj_u32 i = 0U; i < RMJ_SEQ_RT_MAX_FACIALS; ++i) {
        if (br->facial_targets[i].active && br->facial_targets[i].target_id == target_id) {
            memset(&br->facial_targets[i], 0, sizeof(br->facial_targets[i]));
            return RMJ_OK;
        }
    }
    return RMJ_ERR_NOT_FOUND;
}

rmj_result rmj_seq_runtime_register_audio_clip(rmj_seq_runtime_bridge* br,
                                               rmj_u64 clip_asset_id,
                                               rmj_audio_clip_h clip) {
    if (!br || clip_asset_id == 0ULL || !rmj_handle_is_valid(clip.handle)) return RMJ_ERR_INVALID_ARG;
    for (rmj_u32 i = 0U; i < RMJ_SEQ_RT_MAX_CLIPS; ++i) {
        if (br->audio_clips[i].active && br->audio_clips[i].asset_id == clip_asset_id) {
            br->audio_clips[i].handle = clip; return RMJ_OK;
        }
    }
    for (rmj_u32 i = 0U; i < RMJ_SEQ_RT_MAX_CLIPS; ++i) {
        if (!br->audio_clips[i].active) {
            br->audio_clips[i] = (rt_audio_entry){ true, clip_asset_id, clip }; return RMJ_OK;
        }
    }
    return RMJ_ERR_CAPACITY;
}

rmj_result rmj_seq_runtime_unregister_audio_clip(rmj_seq_runtime_bridge* br,
                                                 rmj_u64 clip_asset_id) {
    if (!br || clip_asset_id == 0ULL) return RMJ_ERR_INVALID_ARG;
    for (rmj_u32 i = 0U; i < RMJ_SEQ_RT_MAX_CLIPS; ++i) {
        if (br->audio_clips[i].active && br->audio_clips[i].asset_id == clip_asset_id) {
            memset(&br->audio_clips[i], 0, sizeof(br->audio_clips[i]));
            return RMJ_OK;
        }
    }
    return RMJ_ERR_NOT_FOUND;
}

rmj_result rmj_seq_runtime_register_vfx_system(rmj_seq_runtime_bridge* br,
                                               rmj_u64 system_asset_id,
                                               const rmj_vfx_system_def* sys_def) {
    if (!br || system_asset_id == 0ULL || !sys_def) return RMJ_ERR_INVALID_ARG;
    for (rmj_u32 i = 0U; i < RMJ_SEQ_RT_MAX_VFX; ++i) {
        if (br->vfx_systems[i].active && br->vfx_systems[i].asset_id == system_asset_id) {
            const rmj_vfx_system_def* old_def = br->vfx_systems[i].def;
            rmj_vfx_system_retain(sys_def);
            br->vfx_systems[i].def = sys_def;
            if (old_def) rmj_vfx_system_release(old_def);
            return RMJ_OK;
        }
    }
    for (rmj_u32 i = 0U; i < RMJ_SEQ_RT_MAX_VFX; ++i) {
        if (!br->vfx_systems[i].active) {
            rmj_vfx_system_retain(sys_def);
            br->vfx_systems[i] = (rt_vfx_entry){ true, system_asset_id, sys_def };
            return RMJ_OK;
        }
    }
    return RMJ_ERR_CAPACITY;
}

rmj_result rmj_seq_runtime_unregister_vfx_system(rmj_seq_runtime_bridge* br,
                                                 rmj_u64 system_asset_id) {
    if (!br || system_asset_id == 0ULL) return RMJ_ERR_INVALID_ARG;
    for (rmj_u32 i = 0U; i < RMJ_SEQ_RT_MAX_VFX; ++i) {
        if (br->vfx_systems[i].active && br->vfx_systems[i].asset_id == system_asset_id) {
            const rmj_vfx_system_def* old_def = br->vfx_systems[i].def;
            memset(&br->vfx_systems[i], 0, sizeof(br->vfx_systems[i]));
            if (old_def) rmj_vfx_system_release(old_def);
            return RMJ_OK;
        }
    }
    return RMJ_ERR_NOT_FOUND;
}

void rmj_seq_runtime_attach_to_binder_desc(rmj_seq_runtime_bridge* br,
                                           rmj_seq_binder_desc* inout_desc) {
    if (!br || !inout_desc) return;
    inout_desc->anim_cb = cb_anim;
    inout_desc->facial_cb = cb_facial;
    inout_desc->audio_cb = cb_audio;
    inout_desc->vfx_cb = cb_vfx;
    inout_desc->user_data = br;
}

rmj_result rmj_seq_runtime_flush_facials(rmj_seq_runtime_bridge* br) {
    if (!br) return RMJ_ERR_INVALID_ARG;
    rmj_result first_err = RMJ_OK;
    for (rmj_u32 i = 0U; i < RMJ_SEQ_RT_MAX_FACIALS; ++i) {
        rt_facial_target* ft = &br->facial_targets[i];
        if (!ft->active || !ft->dirty) continue;
        ft->dirty = false;
        rmj_result r = rmj_facs_rig_evaluate(
            ft->rig, ft->au_weights, ft->au_cap, ft->out_morph_weights, ft->morph_cap);
        if (!rmj_result_is_ok(r) && rmj_result_is_ok(first_err)) first_err = r;
    }
    return first_err;
}

void rmj_seq_runtime_get_stats(const rmj_seq_runtime_bridge* br, rmj_seq_runtime_stats* out_stats) {
    if (!br || !out_stats) return;
    *out_stats = br->stats;
}
