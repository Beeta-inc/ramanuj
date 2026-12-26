#include "animation_internal.h"

#include <math.h>
#include <string.h>

static bool v3_finite(rmj_vec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static bool quat_finite(rmj_quat q) {
    return isfinite(q.x) && isfinite(q.y) && isfinite(q.z) && isfinite(q.w);
}

static void free_clip_data(const rmj_allocator* a, rmj_anim_clip_data* c) {
    if (!c) return;
    if (c->name && c->name_bytes > 0U) {
        rmj_free_aligned(a, c->name, c->name_bytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (c->channels) {
        for (rmj_u32 i = 0U; i < c->channel_count; ++i) {
            rmj_anim_channel_data* ch = &c->channels[i];
            if (ch->pos_keys && ch->pos_count > 0U) {
                rmj_free_aligned(a, ch->pos_keys, sizeof(rmj_vec3_key) * (rmj_usize)ch->pos_count,
                                 RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
            }
            if (ch->pos_in_tangents && ch->pos_count > 0U) {
                rmj_free_aligned(a, ch->pos_in_tangents, sizeof(rmj_vec3) * (rmj_usize)ch->pos_count,
                                 RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
            }
            if (ch->pos_out_tangents && ch->pos_count > 0U) {
                rmj_free_aligned(a, ch->pos_out_tangents, sizeof(rmj_vec3) * (rmj_usize)ch->pos_count,
                                 RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
            }
            if (ch->rot_keys && ch->rot_count > 0U) {
                rmj_free_aligned(a, ch->rot_keys, sizeof(rmj_quat_key) * (rmj_usize)ch->rot_count,
                                 RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
            }
            if (ch->rot_in_tangents && ch->rot_count > 0U) {
                rmj_free_aligned(a, ch->rot_in_tangents, sizeof(rmj_quat) * (rmj_usize)ch->rot_count,
                                 RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
            }
            if (ch->rot_out_tangents && ch->rot_count > 0U) {
                rmj_free_aligned(a, ch->rot_out_tangents, sizeof(rmj_quat) * (rmj_usize)ch->rot_count,
                                 RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
            }
            if (ch->scale_keys && ch->scale_count > 0U) {
                rmj_free_aligned(a, ch->scale_keys, sizeof(rmj_vec3_key) * (rmj_usize)ch->scale_count,
                                 RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
            }
            if (ch->scale_in_tangents && ch->scale_count > 0U) {
                rmj_free_aligned(a, ch->scale_in_tangents, sizeof(rmj_vec3) * (rmj_usize)ch->scale_count,
                                 RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
            }
            if (ch->scale_out_tangents && ch->scale_count > 0U) {
                rmj_free_aligned(a, ch->scale_out_tangents, sizeof(rmj_vec3) * (rmj_usize)ch->scale_count,
                                 RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
            }
        }
        rmj_free_aligned(a, c->channels, sizeof(rmj_anim_channel_data) * (rmj_usize)c->channel_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    memset(c, 0, sizeof(*c));
}

const rmj_anim_clip_data* rmj_anim_clip_get_data(const rmj_anim_clip_registry* reg,
                                                 rmj_anim_clip_h clip) {
    if (!reg || !rmj_result_is_ok(rmj_handle_pool_validate(&reg->handles, clip.handle))) {
        return NULL;
    }
    const rmj_anim_clip_data* c = &reg->slots[clip.handle.index];
    return c->active ? c : NULL;
}

rmj_result rmj_anim_clip_registry_create(const rmj_anim_clip_registry_desc* desc,
                                         rmj_anim_clip_registry** out_reg) {
    if (!desc || !out_reg || desc->struct_size < sizeof(rmj_anim_clip_registry_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_reg = NULL;
    rmj_u32 max_c = desc->max_clips ? desc->max_clips : 512U;
    rmj_usize slots_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)max_c, sizeof(rmj_anim_clip_data), &slots_bytes)) {
        return RMJ_ERR_CAPACITY;
    }
    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_anim_clip_registry* reg = (rmj_anim_clip_registry*)rmj_alloc_aligned(
        a, sizeof(rmj_anim_clip_registry), _Alignof(rmj_anim_clip_registry),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!reg) return RMJ_ERR_OUT_OF_MEMORY;
    memset(reg, 0, sizeof(*reg));
    reg->alloc = a;
    reg->max_clips = max_c;

    rmj_handle_pool_desc hpd = RMJ_DESC_INIT(rmj_handle_pool_desc);
    hpd.alloc = a;
    hpd.initial_capacity = max_c;
    hpd.tag = RMJ_MEM_ANIMATION;
    rmj_result r = rmj_handle_pool_init(&reg->handles, &hpd);
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(a, reg, sizeof(*reg), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        return r;
    }
    reg->slots = (rmj_anim_clip_data*)rmj_alloc_aligned(
        a, slots_bytes, _Alignof(rmj_anim_clip_data), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!reg->slots) {
        rmj_handle_pool_destroy(&reg->handles);
        rmj_free_aligned(a, reg, sizeof(*reg), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(reg->slots, 0, slots_bytes);
    *out_reg = reg;
    return RMJ_OK;
}

void rmj_anim_clip_registry_destroy(rmj_anim_clip_registry* reg) {
    if (!reg) return;
    const rmj_allocator* a = reg->alloc;
    if (reg->slots) {
        for (rmj_u32 i = 0U; i < reg->max_clips; ++i) {
            if (reg->slots[i].active) free_clip_data(a, &reg->slots[i]);
        }
        rmj_free_aligned(a, reg->slots, sizeof(rmj_anim_clip_data) * (rmj_usize)reg->max_clips,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    rmj_handle_pool_destroy(&reg->handles);
    rmj_free_aligned(a, reg, sizeof(*reg), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
}

rmj_result rmj_anim_clip_create(rmj_anim_clip_registry* reg,
                                const rmj_anim_clip_desc* desc,
                                rmj_anim_clip_h* out_clip) {
    if (!reg || !desc || !out_clip || desc->struct_size < sizeof(rmj_anim_clip_desc) ||
        !isfinite(desc->duration) || desc->duration < 0.0f ||
        desc->channel_count > RMJ_ANIM_CLIP_MAX_CHANNELS ||
        (desc->channel_count > 0U && !desc->channels)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_clip = RMJ_ANIM_CLIP_H_INVALID;
    if (rmj_handle_pool_live_count(&reg->handles) >= reg->max_clips) {
        return RMJ_ERR_CAPACITY;
    }

    rmj_f32 max_t = 0.0f;
    for (rmj_u32 i = 0U; i < desc->channel_count; ++i) {
        const rmj_anim_channel_desc* ch = &desc->channels[i];
        if (ch->interp != RMJ_ANIM_INTERP_STEP &&
            ch->interp != RMJ_ANIM_INTERP_LINEAR &&
            ch->interp != RMJ_ANIM_INTERP_CUBICSPLINE) {
            return RMJ_ERR_INVALID_ARG;
        }
        if ((ch->pos_count > 0U && !ch->pos_keys) ||
            (ch->rot_count > 0U && !ch->rot_keys) ||
            (ch->scale_count > 0U && !ch->scale_keys)) {
            return RMJ_ERR_INVALID_ARG;
        }
        bool cubic = (ch->interp == RMJ_ANIM_INTERP_CUBICSPLINE);
        if (cubic) {
            if ((ch->pos_count > 0U && (!ch->pos_in_tangents || !ch->pos_out_tangents)) ||
                (ch->rot_count > 0U && (!ch->rot_in_tangents || !ch->rot_out_tangents)) ||
                (ch->scale_count > 0U && (!ch->scale_in_tangents || !ch->scale_out_tangents))) {
                return RMJ_ERR_INVALID_ARG;
            }
        }
        for (rmj_u32 k = 0U; k < ch->pos_count; ++k) {
            if (!isfinite(ch->pos_keys[k].time) || ch->pos_keys[k].time < 0.0f ||
                !v3_finite(ch->pos_keys[k].value) ||
                (cubic && (!v3_finite(ch->pos_in_tangents[k]) || !v3_finite(ch->pos_out_tangents[k]))) ||
                (k > 0U && ch->pos_keys[k].time < ch->pos_keys[k - 1U].time)) {
                return RMJ_ERR_INVALID_ARG;
            }
            if (ch->pos_keys[k].time > max_t) max_t = ch->pos_keys[k].time;
        }
        for (rmj_u32 k = 0U; k < ch->rot_count; ++k) {
            if (!isfinite(ch->rot_keys[k].time) || ch->rot_keys[k].time < 0.0f ||
                !quat_finite(ch->rot_keys[k].value) ||
                rmj_quat_dot(ch->rot_keys[k].value, ch->rot_keys[k].value) < 1e-8f ||
                (cubic && (!quat_finite(ch->rot_in_tangents[k]) || !quat_finite(ch->rot_out_tangents[k]))) ||
                (k > 0U && ch->rot_keys[k].time < ch->rot_keys[k - 1U].time)) {
                return RMJ_ERR_INVALID_ARG;
            }
            if (ch->rot_keys[k].time > max_t) max_t = ch->rot_keys[k].time;
        }
        for (rmj_u32 k = 0U; k < ch->scale_count; ++k) {
            if (!isfinite(ch->scale_keys[k].time) || ch->scale_keys[k].time < 0.0f ||
                !v3_finite(ch->scale_keys[k].value) ||
                (cubic && (!v3_finite(ch->scale_in_tangents[k]) || !v3_finite(ch->scale_out_tangents[k]))) ||
                (k > 0U && ch->scale_keys[k].time < ch->scale_keys[k - 1U].time)) {
                return RMJ_ERR_INVALID_ARG;
            }
            if (ch->scale_keys[k].time > max_t) max_t = ch->scale_keys[k].time;
        }
    }
    if (desc->duration > 0.0f && desc->duration < max_t) {
        return RMJ_ERR_INVALID_ARG;
    }

    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&reg->handles, &h);
    if (!rmj_result_is_ok(r) || h.index >= reg->max_clips) {
        if (rmj_result_is_ok(r)) (void)rmj_handle_pool_free(&reg->handles, h);
        return rmj_result_is_ok(r) ? RMJ_ERR_CAPACITY : r;
    }

    const rmj_allocator* a = reg->alloc;
    rmj_anim_clip_data cd;
    memset(&cd, 0, sizeof(cd));
    cd.duration = (desc->duration > 0.0f) ? desc->duration : max_t;
    cd.channel_count = desc->channel_count;

    if (desc->name && desc->name[0] != '\0') {
        rmj_usize nlen = strlen(desc->name) + 1U;
        cd.name = (char*)rmj_alloc_aligned(a, nlen, 16U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        if (!cd.name) { r = RMJ_ERR_OUT_OF_MEMORY; goto fail; }
        memcpy(cd.name, desc->name, nlen);
        cd.name_bytes = nlen;
    }

    if (desc->channel_count > 0U) {
        rmj_usize ch_bytes = 0U;
        if (!rmj_mul_size_checked((rmj_usize)desc->channel_count, sizeof(rmj_anim_channel_data), &ch_bytes)) {
            r = RMJ_ERR_CAPACITY; goto fail;
        }
        cd.channels = (rmj_anim_channel_data*)rmj_alloc_aligned(
            a, ch_bytes, _Alignof(rmj_anim_channel_data), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        if (!cd.channels) { r = RMJ_ERR_OUT_OF_MEMORY; goto fail; }
        memset(cd.channels, 0, ch_bytes);

        for (rmj_u32 i = 0U; i < desc->channel_count; ++i) {
            const rmj_anim_channel_desc* src = &desc->channels[i];
            rmj_anim_channel_data* dst = &cd.channels[i];
            bool cubic = (src->interp == RMJ_ANIM_INTERP_CUBICSPLINE);
            dst->target_bone = src->target_bone;
            dst->interp = src->interp;
            if (src->pos_count > 0U) {
                rmj_usize kb = 0U, tb = 0U;
                if (!rmj_mul_size_checked((rmj_usize)src->pos_count, sizeof(rmj_vec3_key), &kb) ||
                    !rmj_mul_size_checked((rmj_usize)src->pos_count, sizeof(rmj_vec3), &tb)) {
                    r = RMJ_ERR_CAPACITY; goto fail;
                }
                dst->pos_keys = (rmj_vec3_key*)rmj_alloc_aligned(
                    a, kb, _Alignof(rmj_vec3_key), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
                if (!dst->pos_keys) { r = RMJ_ERR_OUT_OF_MEMORY; goto fail; }
                memcpy(dst->pos_keys, src->pos_keys, kb);
                dst->pos_count = src->pos_count;
                if (cubic) {
                    dst->pos_in_tangents = (rmj_vec3*)rmj_alloc_aligned(
                        a, tb, _Alignof(rmj_vec3), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
                    dst->pos_out_tangents = (rmj_vec3*)rmj_alloc_aligned(
                        a, tb, _Alignof(rmj_vec3), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
                    if (!dst->pos_in_tangents || !dst->pos_out_tangents) {
                        r = RMJ_ERR_OUT_OF_MEMORY; goto fail;
                    }
                    memcpy(dst->pos_in_tangents, src->pos_in_tangents, tb);
                    memcpy(dst->pos_out_tangents, src->pos_out_tangents, tb);
                }
            }
            if (src->rot_count > 0U) {
                rmj_usize kb = 0U, tb = 0U;
                if (!rmj_mul_size_checked((rmj_usize)src->rot_count, sizeof(rmj_quat_key), &kb) ||
                    !rmj_mul_size_checked((rmj_usize)src->rot_count, sizeof(rmj_quat), &tb)) {
                    r = RMJ_ERR_CAPACITY; goto fail;
                }
                dst->rot_keys = (rmj_quat_key*)rmj_alloc_aligned(
                    a, kb, _Alignof(rmj_quat_key), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
                if (!dst->rot_keys) { r = RMJ_ERR_OUT_OF_MEMORY; goto fail; }
                for (rmj_u32 k = 0U; k < src->rot_count; ++k) {
                    dst->rot_keys[k].time = src->rot_keys[k].time;
                    dst->rot_keys[k].value = rmj_quat_norm(src->rot_keys[k].value);
                }
                dst->rot_count = src->rot_count;
                if (cubic) {
                    dst->rot_in_tangents = (rmj_quat*)rmj_alloc_aligned(
                        a, tb, _Alignof(rmj_quat), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
                    dst->rot_out_tangents = (rmj_quat*)rmj_alloc_aligned(
                        a, tb, _Alignof(rmj_quat), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
                    if (!dst->rot_in_tangents || !dst->rot_out_tangents) {
                        r = RMJ_ERR_OUT_OF_MEMORY; goto fail;
                    }
                    memcpy(dst->rot_in_tangents, src->rot_in_tangents, tb);
                    memcpy(dst->rot_out_tangents, src->rot_out_tangents, tb);
                }
            }
            if (src->scale_count > 0U) {
                rmj_usize kb = 0U, tb = 0U;
                if (!rmj_mul_size_checked((rmj_usize)src->scale_count, sizeof(rmj_vec3_key), &kb) ||
                    !rmj_mul_size_checked((rmj_usize)src->scale_count, sizeof(rmj_vec3), &tb)) {
                    r = RMJ_ERR_CAPACITY; goto fail;
                }
                dst->scale_keys = (rmj_vec3_key*)rmj_alloc_aligned(
                    a, kb, _Alignof(rmj_vec3_key), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
                if (!dst->scale_keys) { r = RMJ_ERR_OUT_OF_MEMORY; goto fail; }
                memcpy(dst->scale_keys, src->scale_keys, kb);
                dst->scale_count = src->scale_count;
                if (cubic) {
                    dst->scale_in_tangents = (rmj_vec3*)rmj_alloc_aligned(
                        a, tb, _Alignof(rmj_vec3), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
                    dst->scale_out_tangents = (rmj_vec3*)rmj_alloc_aligned(
                        a, tb, _Alignof(rmj_vec3), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
                    if (!dst->scale_in_tangents || !dst->scale_out_tangents) {
                        r = RMJ_ERR_OUT_OF_MEMORY; goto fail;
                    }
                    memcpy(dst->scale_in_tangents, src->scale_in_tangents, tb);
                    memcpy(dst->scale_out_tangents, src->scale_out_tangents, tb);
                }
            }
        }
    }

    cd.active = true;
    cd.handle.handle = h;
    reg->slots[h.index] = cd;
    out_clip->handle = h;
    return RMJ_OK;

fail:
    free_clip_data(a, &cd);
    (void)rmj_handle_pool_free(&reg->handles, h);
    return r;
}

rmj_result rmj_anim_clip_destroy(rmj_anim_clip_registry* reg, rmj_anim_clip_h clip) {
    if (!reg) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&reg->handles, clip.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    rmj_anim_clip_data* c = &reg->slots[clip.handle.index];
    if (!c->active) return RMJ_ERR_STALE_HANDLE;
    free_clip_data(reg->alloc, c);
    return rmj_handle_pool_free(&reg->handles, clip.handle);
}

bool rmj_anim_clip_is_valid(const rmj_anim_clip_registry* reg, rmj_anim_clip_h clip) {
    return rmj_anim_clip_get_data(reg, clip) != NULL;
}

const char* rmj_anim_clip_get_name(const rmj_anim_clip_registry* reg, rmj_anim_clip_h clip) {
    const rmj_anim_clip_data* c = rmj_anim_clip_get_data(reg, clip);
    return (c && c->name) ? c->name : "";
}

rmj_f32 rmj_anim_clip_get_duration(const rmj_anim_clip_registry* reg, rmj_anim_clip_h clip) {
    const rmj_anim_clip_data* c = rmj_anim_clip_get_data(reg, clip);
    return c ? c->duration : 0.0f;
}

rmj_u32 rmj_anim_clip_get_channel_count(const rmj_anim_clip_registry* reg, rmj_anim_clip_h clip) {
    const rmj_anim_clip_data* c = rmj_anim_clip_get_data(reg, clip);
    return c ? c->channel_count : 0U;
}
