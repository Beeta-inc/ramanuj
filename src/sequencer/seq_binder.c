#include "ramanuj/sequencer/seq_binder.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/ecs/transform.h"
#include "ramanuj/serialize/codec.h"

#include <math.h>
#include <string.h>

_Static_assert(sizeof(rmj_seq_event_payload) <= RMJ_EVENT_MAX_PAYLOAD,
               "rmj_seq_event_payload exceeds RMJ_EVENT_MAX_PAYLOAD");

#define RMJ_SEQ_AUTHOR_MAX_TRACKS 128U
#define RMJ_SEQ_AUTHOR_MAX_KEYS   256U
#define RMJ_SEQ_EVAL_SCRATCH_CAP  64U
#define RMJ_SEQ_MAX_FILE_BYTES    (16U * 1024U * 1024U)

typedef struct auth_track {
    rmj_seq_track_type type;
    rmj_u64            target_id;
    rmj_u32            channel_id;
    char               name[RMJ_SEQ_NAME_CAP];
    rmj_seq_key*       keys;
    rmj_u32            key_count;
    rmj_u32            key_cap;
} auth_track;

struct rmj_seq_authoring {
    const rmj_allocator* alloc;
    rmj_f32              duration;
    auth_track           tracks[RMJ_SEQ_AUTHOR_MAX_TRACKS];
    rmj_u32              track_count;
};

typedef struct entity_binding {
    bool       active;
    rmj_u64    target_id;
    rmj_entity entity;
} entity_binding;

struct rmj_seq_binder {
    const rmj_allocator*   alloc;
    rmj_ecs_world*         ecs;
    rmj_event_bus*         event_bus;
    rmj_u32                event_phase;
    rmj_seq_camera_cb      camera_cb;
    rmj_seq_anim_cb        anim_cb;
    rmj_seq_facial_cb      facial_cb;
    rmj_seq_trigger_cb     audio_cb;
    rmj_seq_trigger_cb     vfx_cb;
    void*                  user_data;
    entity_binding         bindings[RMJ_SEQ_BINDER_MAX_BINDINGS];
    rmj_seq_transform_eval tf_scratch[RMJ_SEQ_EVAL_SCRATCH_CAP];
    rmj_seq_anim_eval      anim_scratch[RMJ_SEQ_EVAL_SCRATCH_CAP];
    rmj_seq_facial_eval    face_scratch[RMJ_SEQ_EVAL_SCRATCH_CAP];
    rmj_seq_trigger        trig_scratch[RMJ_SEQ_EVAL_SCRATCH_CAP];
};

static void auth_track_free(const rmj_allocator* a, auth_track* t) {
    if (t->keys && t->key_cap > 0U) {
        rmj_free_aligned(a, t->keys, sizeof(rmj_seq_key) * (rmj_usize)t->key_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    memset(t, 0, sizeof(*t));
}

rmj_result rmj_seq_author_create(const rmj_allocator* alloc, rmj_f32 duration, rmj_seq_authoring** out_doc) {
    if (!out_doc || !isfinite(duration) || duration <= 0.0f) return RMJ_ERR_INVALID_ARG;
    *out_doc = NULL;
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_seq_authoring* doc = (rmj_seq_authoring*)rmj_alloc_aligned(
        a, sizeof(*doc), _Alignof(rmj_seq_authoring), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!doc) return RMJ_ERR_OUT_OF_MEMORY;
    memset(doc, 0, sizeof(*doc));
    doc->alloc = a;
    doc->duration = duration;
    *out_doc = doc;
    return RMJ_OK;
}

void rmj_seq_author_destroy(rmj_seq_authoring* doc) {
    if (!doc) return;
    for (rmj_u32 i = 0U; i < doc->track_count; ++i) auth_track_free(doc->alloc, &doc->tracks[i]);
    rmj_free_aligned(doc->alloc, doc, sizeof(*doc), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
}

rmj_result rmj_seq_author_set_duration(rmj_seq_authoring* doc, rmj_f32 duration) {
    if (!doc || !isfinite(duration) || duration <= 0.0f) return RMJ_ERR_INVALID_ARG;
    doc->duration = duration;
    for (rmj_u32 ti = 0U; ti < doc->track_count; ++ti) {
        auth_track* t = &doc->tracks[ti];
        for (rmj_u32 ki = 0U; ki < t->key_count; ++ki) {
            if (t->keys[ki].time > duration) t->keys[ki].time = duration;
        }
    }
    return RMJ_OK;
}

rmj_f32 rmj_seq_author_duration(const rmj_seq_authoring* doc) { return doc ? doc->duration : 0.0f; }
rmj_u32 rmj_seq_author_track_count(const rmj_seq_authoring* doc) { return doc ? doc->track_count : 0U; }

rmj_result rmj_seq_author_get_track_info(const rmj_seq_authoring* doc, rmj_u32 track_idx,
                                         rmj_seq_track_type* out_type, rmj_u64* out_target_id,
                                         rmj_u32* out_channel_id, char out_name[RMJ_SEQ_NAME_CAP],
                                         rmj_u32* out_key_count) {
    if (!doc || track_idx >= doc->track_count) return RMJ_ERR_INVALID_ARG;
    const auth_track* t = &doc->tracks[track_idx];
    if (out_type) *out_type = t->type;
    if (out_target_id) *out_target_id = t->target_id;
    if (out_channel_id) *out_channel_id = t->channel_id;
    if (out_name) memcpy(out_name, t->name, RMJ_SEQ_NAME_CAP);
    if (out_key_count) *out_key_count = t->key_count;
    return RMJ_OK;
}

rmj_result rmj_seq_author_get_key(const rmj_seq_authoring* doc, rmj_u32 track_idx,
                                  rmj_u32 key_idx, rmj_seq_key* out_key) {
    if (!doc || !out_key || track_idx >= doc->track_count) return RMJ_ERR_INVALID_ARG;
    const auth_track* t = &doc->tracks[track_idx];
    if (key_idx >= t->key_count) return RMJ_ERR_INVALID_ARG;
    *out_key = t->keys[key_idx];
    return RMJ_OK;
}

rmj_result rmj_seq_author_add_track(rmj_seq_authoring* doc, rmj_seq_track_type type,
                                    rmj_u64 target_id, rmj_u32 channel_id,
                                    const char* name, rmj_u32* out_track_idx) {
    if (!doc || (rmj_u32)type > RMJ_SEQ_TRACK_EVENT) return RMJ_ERR_INVALID_ARG;
    if (doc->track_count >= RMJ_SEQ_AUTHOR_MAX_TRACKS) return RMJ_ERR_CAPACITY;
    rmj_u32 idx = doc->track_count++;
    auth_track* t = &doc->tracks[idx];
    memset(t, 0, sizeof(*t));
    t->type = type;
    t->target_id = target_id;
    t->channel_id = channel_id;
    if (name && name[0]) {
        rmj_usize nlen = strlen(name);
        if (nlen >= RMJ_SEQ_NAME_CAP) nlen = RMJ_SEQ_NAME_CAP - 1U;
        memcpy(t->name, name, nlen);
        t->name[nlen] = '\0';
    }
    if (out_track_idx) *out_track_idx = idx;
    return RMJ_OK;
}

rmj_result rmj_seq_author_remove_track(rmj_seq_authoring* doc, rmj_u32 track_idx) {
    if (!doc || track_idx >= doc->track_count) return RMJ_ERR_INVALID_ARG;
    auth_track_free(doc->alloc, &doc->tracks[track_idx]);
    for (rmj_u32 i = track_idx + 1U; i < doc->track_count; ++i) {
        doc->tracks[i - 1U] = doc->tracks[i];
    }
    doc->track_count--;
    memset(&doc->tracks[doc->track_count], 0, sizeof(auth_track));
    return RMJ_OK;
}

rmj_result rmj_seq_author_insert_key(rmj_seq_authoring* doc, rmj_u32 track_idx,
                                     const rmj_seq_key* key, rmj_u32* out_key_idx) {
    if (!doc || !key || track_idx >= doc->track_count || !isfinite(key->time)) return RMJ_ERR_INVALID_ARG;
    auth_track* t = &doc->tracks[track_idx];
    if (t->key_count >= RMJ_SEQ_AUTHOR_MAX_KEYS) return RMJ_ERR_CAPACITY;

    rmj_seq_key k = *key;
    if (k.time < 0.0f) k.time = 0.0f;
    if (k.time > doc->duration) k.time = doc->duration;

    if (t->key_count == t->key_cap) {
        rmj_u32 new_cap = t->key_cap ? (t->key_cap * 2U) : 16U;
        if (new_cap > RMJ_SEQ_AUTHOR_MAX_KEYS) new_cap = RMJ_SEQ_AUTHOR_MAX_KEYS;
        rmj_seq_key* nk = (rmj_seq_key*)rmj_alloc_aligned(
            doc->alloc, sizeof(rmj_seq_key) * (rmj_usize)new_cap,
            _Alignof(rmj_seq_key), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        if (!nk) return RMJ_ERR_OUT_OF_MEMORY;
        if (t->keys && t->key_count > 0U) {
            memcpy(nk, t->keys, sizeof(rmj_seq_key) * (rmj_usize)t->key_count);
            rmj_free_aligned(doc->alloc, t->keys, sizeof(rmj_seq_key) * (rmj_usize)t->key_cap,
                             RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        }
        t->keys = nk;
        t->key_cap = new_cap;
    }

    rmj_u32 pos = t->key_count;
    while (pos > 0U && t->keys[pos - 1U].time > k.time) {
        t->keys[pos] = t->keys[pos - 1U];
        pos--;
    }
    t->keys[pos] = k;
    t->key_count++;
    if (out_key_idx) *out_key_idx = pos;
    return RMJ_OK;
}

rmj_result rmj_seq_author_remove_key(rmj_seq_authoring* doc, rmj_u32 track_idx, rmj_u32 key_idx) {
    if (!doc || track_idx >= doc->track_count) return RMJ_ERR_INVALID_ARG;
    auth_track* t = &doc->tracks[track_idx];
    if (key_idx >= t->key_count) return RMJ_ERR_INVALID_ARG;
    for (rmj_u32 i = key_idx + 1U; i < t->key_count; ++i) t->keys[i - 1U] = t->keys[i];
    t->key_count--;
    return RMJ_OK;
}

rmj_result rmj_seq_author_move_key(rmj_seq_authoring* doc, rmj_u32 track_idx,
                                   rmj_u32 key_idx, rmj_f32 new_time, rmj_u32* out_new_idx) {
    if (!doc || track_idx >= doc->track_count || !isfinite(new_time)) return RMJ_ERR_INVALID_ARG;
    auth_track* t = &doc->tracks[track_idx];
    if (key_idx >= t->key_count) return RMJ_ERR_INVALID_ARG;
    rmj_seq_key k = t->keys[key_idx];
    k.time = new_time;
    (void)rmj_seq_author_remove_key(doc, track_idx, key_idx);
    return rmj_seq_author_insert_key(doc, track_idx, &k, out_new_idx);
}

rmj_result rmj_seq_author_bake(const rmj_seq_authoring* doc, rmj_seq_asset** out_asset) {
    if (!doc || !out_asset) return RMJ_ERR_INVALID_ARG;
    rmj_seq_track_desc tds[RMJ_SEQ_AUTHOR_MAX_TRACKS];
    memset(tds, 0, sizeof(tds));
    for (rmj_u32 i = 0U; i < doc->track_count; ++i) {
        tds[i].type = doc->tracks[i].type;
        tds[i].target_id = doc->tracks[i].target_id;
        tds[i].channel_id = doc->tracks[i].channel_id;
        memcpy(tds[i].name, doc->tracks[i].name, RMJ_SEQ_NAME_CAP);
        tds[i].keys = doc->tracks[i].keys;
        tds[i].key_count = doc->tracks[i].key_count;
    }
    rmj_seq_asset_desc ad = RMJ_DESC_INIT(rmj_seq_asset_desc);
    ad.alloc = doc->alloc;
    ad.duration = doc->duration;
    ad.tracks = tds;
    ad.track_count = doc->track_count;
    return rmj_seq_asset_create(&ad, out_asset);
}

rmj_result rmj_seq_author_save_file(const rmj_seq_authoring* doc, const char* path) {
    if (!doc || !path || !path[0]) return RMJ_ERR_INVALID_ARG;
    rmj_seq_asset* asset = NULL;
    rmj_result r = rmj_seq_author_bake(doc, &asset);
    if (!rmj_result_is_ok(r)) return r;
    rmj_u8* blob = NULL;
    rmj_usize sz = 0U;
    r = rmj_seq_asset_save_binary(doc->alloc, asset, &blob, &sz);
    rmj_seq_asset_destroy(asset);
    if (!rmj_result_is_ok(r)) return r;
    r = rmj_platform_write_file_atomic(path, blob, sz);
    rmj_free_aligned(doc->alloc, blob, sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_SERIALIZATION);
    return r;
}

rmj_result rmj_seq_author_load_file(const rmj_allocator* alloc, const char* path,
                                    rmj_seq_authoring** out_doc) {
    if (!path || !path[0] || !out_doc) return RMJ_ERR_INVALID_ARG;
    *out_doc = NULL;
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    const rmj_allocator* def_a = rmj_memory_default_allocator();
    rmj_u8* blob = NULL;
    rmj_usize sz = 0U;
    rmj_result r = rmj_platform_read_file_all(path, RMJ_SEQ_MAX_FILE_BYTES, &blob, &sz);
    if (!rmj_result_is_ok(r)) return r;

    rmj_bin_header hdr;
    rmj_bin_reader rd;
    r = rmj_bin_open_container(blob, sz, "RSEQ", 1U, 1U, &hdr, &rd);
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(def_a, blob, sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        return r;
    }
    rmj_f32 dur = 0.0f;
    rmj_u32 tc = 0U;
    rmj_seq_authoring* doc = NULL;
    if (!rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &dur)) ||
        !rmj_result_is_ok(rmj_bin_reader_read_u32(&rd, &tc)) ||
        !isfinite(dur) || dur <= 0.0f || tc > RMJ_SEQ_AUTHOR_MAX_TRACKS) {
        rmj_free_aligned(def_a, blob, sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        return RMJ_ERR_CORRUPT_DATA;
    }
    r = rmj_seq_author_create(a, dur, &doc);
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(def_a, blob, sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        return r;
    }
    for (rmj_u32 ti = 0U; ti < tc; ++ti) {
        rmj_u32 type_u = 0U, ch = 0U, kc = 0U;
        rmj_u64 tid = 0ULL;
        char name[RMJ_SEQ_NAME_CAP];
        if (!rmj_result_is_ok(rmj_bin_reader_read_u32(&rd, &type_u)) || type_u > RMJ_SEQ_TRACK_EVENT ||
            !rmj_result_is_ok(rmj_bin_reader_read_u64(&rd, &tid)) ||
            !rmj_result_is_ok(rmj_bin_reader_read_u32(&rd, &ch)) ||
            !rmj_result_is_ok(rmj_bin_reader_read_str(&rd, name, RMJ_SEQ_NAME_CAP)) ||
            !rmj_result_is_ok(rmj_bin_reader_read_u32(&rd, &kc)) || kc > RMJ_SEQ_AUTHOR_MAX_KEYS) {
            r = RMJ_ERR_CORRUPT_DATA;
            break;
        }
        rmj_u32 out_ti = 0U;
        r = rmj_seq_author_add_track(doc, (rmj_seq_track_type)type_u, tid, ch, name, &out_ti);
        if (!rmj_result_is_ok(r)) break;
        for (rmj_u32 ki = 0U; ki < kc; ++ki) {
            rmj_seq_key k;
            memset(&k, 0, sizeof(k));
            rmj_u32 iu = 0U;
            if (!rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.time)) ||
                !rmj_result_is_ok(rmj_bin_reader_read_u32(&rd, &iu)) ||
                !isfinite(k.time) || k.time < 0.0f || k.time > dur ||
                iu > (rmj_u32)RMJ_SEQ_INTERP_CUBIC) {
                r = RMJ_ERR_CORRUPT_DATA;
                break;
            }
            k.interp = (rmj_seq_interp)iu;
            bool ok = false;
            switch ((rmj_seq_track_type)type_u) {
                case RMJ_SEQ_TRACK_CAMERA_RIG:
                    ok = rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.camera.pos.x)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.camera.pos.y)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.camera.pos.z)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.camera.rot.x)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.camera.rot.y)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.camera.rot.z)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.camera.rot.w)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.camera.fov_y_rad)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.camera.focus_dist)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.camera.aperture));
                    break;
                case RMJ_SEQ_TRACK_CAMERA_CUT:
                    ok = rmj_result_is_ok(rmj_bin_reader_read_u64(&rd, &k.data.camera_cut_id));
                    break;
                case RMJ_SEQ_TRACK_TRANSFORM:
                    ok = rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.transform.pos.x)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.transform.pos.y)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.transform.pos.z)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.transform.rot.x)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.transform.rot.y)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.transform.rot.z)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.transform.rot.w)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.transform.scale.x)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.transform.scale.y)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.transform.scale.z));
                    break;
                case RMJ_SEQ_TRACK_ANIMATION: {
                    rmj_u8 lp = 0U;
                    ok = rmj_result_is_ok(rmj_bin_reader_read_u64(&rd, &k.data.anim.clip_asset_id)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.anim.clip_offset)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.anim.play_rate)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.anim.weight)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_u8(&rd, &lp));
                    k.data.anim.looping = (lp != 0U);
                    break;
                }
                case RMJ_SEQ_TRACK_FACIAL:
                    ok = rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.facial_weight));
                    break;
                case RMJ_SEQ_TRACK_AUDIO:
                    ok = rmj_result_is_ok(rmj_bin_reader_read_u64(&rd, &k.data.audio.clip_asset_id)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_u32(&rd, &k.data.audio.bus_id)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.audio.gain));
                    break;
                case RMJ_SEQ_TRACK_VFX:
                    ok = rmj_result_is_ok(rmj_bin_reader_read_u64(&rd, &k.data.vfx.system_asset_id)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_u32(&rd, &k.data.vfx.burst_count)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.vfx.local_offset.x)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.vfx.local_offset.y)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &k.data.vfx.local_offset.z));
                    break;
                case RMJ_SEQ_TRACK_EVENT:
                    ok = rmj_result_is_ok(rmj_bin_reader_read_u64(&rd, &k.data.event.event_id)) &&
                         rmj_result_is_ok(rmj_bin_reader_read_u64(&rd, &k.data.event.payload));
                    break;
                default:
                    ok = false;
                    break;
            }
            if (!ok) { r = RMJ_ERR_CORRUPT_DATA; break; }
            r = rmj_seq_author_insert_key(doc, out_ti, &k, NULL);
            if (!rmj_result_is_ok(r)) break;
        }
        if (!rmj_result_is_ok(r)) break;
    }
    if (rmj_result_is_ok(r) && rd.cursor != rd.size) {
        r = RMJ_ERR_CORRUPT_DATA;
    }
    rmj_free_aligned(def_a, blob, sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    if (rmj_result_is_ok(r)) {
        rmj_seq_asset* verify = NULL;
        r = rmj_seq_author_bake(doc, &verify);
        if (verify) rmj_seq_asset_destroy(verify);
    }
    if (!rmj_result_is_ok(r)) {
        rmj_seq_author_destroy(doc);
        return r;
    }
    *out_doc = doc;
    return RMJ_OK;
}

/* ---- Live Runtime Binder ---- */
rmj_result rmj_seq_binder_create(const rmj_seq_binder_desc* desc, rmj_seq_binder** out_binder) {
    if (!desc || !out_binder || desc->struct_size < sizeof(rmj_seq_binder_desc)) return RMJ_ERR_INVALID_ARG;
    *out_binder = NULL;
    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_seq_binder* b = (rmj_seq_binder*)rmj_alloc_aligned(
        a, sizeof(*b), _Alignof(rmj_seq_binder), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!b) return RMJ_ERR_OUT_OF_MEMORY;
    memset(b, 0, sizeof(*b));
    b->alloc = a;
    b->ecs = desc->ecs;
    b->event_bus = desc->event_bus;
    b->event_phase = desc->event_phase;
    b->camera_cb = desc->camera_cb;
    b->anim_cb = desc->anim_cb;
    b->facial_cb = desc->facial_cb;
    b->audio_cb = desc->audio_cb;
    b->vfx_cb = desc->vfx_cb;
    b->user_data = desc->user_data;
    *out_binder = b;
    return RMJ_OK;
}

void rmj_seq_binder_destroy(rmj_seq_binder* b) {
    if (!b) return;
    rmj_free_aligned(b->alloc, b, sizeof(*b), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
}

rmj_result rmj_seq_binder_bind_entity(rmj_seq_binder* b, rmj_u64 target_id, rmj_entity entity) {
    if (!b) return RMJ_ERR_INVALID_ARG;
    for (rmj_u32 i = 0U; i < RMJ_SEQ_BINDER_MAX_BINDINGS; ++i) {
        if (b->bindings[i].active && b->bindings[i].target_id == target_id) {
            b->bindings[i].entity = entity;
            return RMJ_OK;
        }
    }
    for (rmj_u32 i = 0U; i < RMJ_SEQ_BINDER_MAX_BINDINGS; ++i) {
        if (!b->bindings[i].active) {
            b->bindings[i].active = true;
            b->bindings[i].target_id = target_id;
            b->bindings[i].entity = entity;
            return RMJ_OK;
        }
    }
    return RMJ_ERR_CAPACITY;
}

rmj_result rmj_seq_binder_unbind(rmj_seq_binder* b, rmj_u64 target_id) {
    if (!b) return RMJ_ERR_INVALID_ARG;
    for (rmj_u32 i = 0U; i < RMJ_SEQ_BINDER_MAX_BINDINGS; ++i) {
        if (b->bindings[i].active && b->bindings[i].target_id == target_id) {
            b->bindings[i].active = false;
            return RMJ_OK;
        }
    }
    return RMJ_ERR_NOT_FOUND;
}

static bool lookup_entity(const rmj_seq_binder* b, rmj_u64 target_id, rmj_entity* out_e) {
    for (rmj_u32 i = 0U; i < RMJ_SEQ_BINDER_MAX_BINDINGS; ++i) {
        if (b->bindings[i].active && b->bindings[i].target_id == target_id) {
            *out_e = b->bindings[i].entity;
            return true;
        }
    }
    return false;
}

static void dispatch_eval(rmj_seq_binder* b, const rmj_seq_eval_out* out) {
    if ((out->has_camera || out->active_camera_id != 0ULL) && b->camera_cb) {
        b->camera_cb(b->user_data, out->active_camera_id, out->has_camera ? &out->camera : NULL);
    }
    if (b->ecs) {
        bool dirty = false;
        for (rmj_u32 i = 0U; i < out->transform_count; ++i) {
            rmj_entity e;
            if (lookup_entity(b, out->transforms[i].target_id, &e) && rmj_ecs_entity_is_alive(b->ecs, e)) {
                if (rmj_result_is_ok(rmj_ecs_set_local_transform(b->ecs, e, out->transforms[i].transform))) {
                    dirty = true;
                }
            }
        }
        if (dirty) (void)rmj_ecs_propagate_transforms(b->ecs);
    }
    if (b->anim_cb) {
        for (rmj_u32 i = 0U; i < out->anim_count; ++i) b->anim_cb(b->user_data, &out->anims[i]);
    }
    if (b->facial_cb) {
        for (rmj_u32 i = 0U; i < out->facial_count; ++i) b->facial_cb(b->user_data, &out->facials[i]);
    }
    for (rmj_u32 i = 0U; i < out->trigger_count; ++i) {
        const rmj_seq_trigger* tr = &out->triggers[i];
        if (tr->type == RMJ_SEQ_TRACK_AUDIO && b->audio_cb) b->audio_cb(b->user_data, tr);
        else if (tr->type == RMJ_SEQ_TRACK_VFX && b->vfx_cb) b->vfx_cb(b->user_data, tr);
        else if (tr->type == RMJ_SEQ_TRACK_EVENT && b->event_bus) {
            rmj_seq_event_payload p = { tr->target_id, tr->asset_or_event_id, tr->payload, tr->time, 0U };
            (void)rmj_event_publish(b->event_bus, RMJ_SEQ_EVENT_TYPE_CUSTOM, b->event_phase, &p, sizeof(p));
        }
    }
}

rmj_result rmj_seq_binder_apply_step(rmj_seq_binder* b, rmj_seq_player* player, rmj_f32 dt) {
    if (!b || !player) return RMJ_ERR_INVALID_ARG;
    rmj_seq_eval_out out = {
        .transforms = b->tf_scratch, .transform_cap = RMJ_SEQ_EVAL_SCRATCH_CAP,
        .anims = b->anim_scratch, .anim_cap = RMJ_SEQ_EVAL_SCRATCH_CAP,
        .facials = b->face_scratch, .facial_cap = RMJ_SEQ_EVAL_SCRATCH_CAP,
        .triggers = b->trig_scratch, .trigger_cap = RMJ_SEQ_EVAL_SCRATCH_CAP
    };
    rmj_result r = rmj_seq_player_step(player, dt, &out);
    if (!rmj_result_is_ok(r)) return r;
    dispatch_eval(b, &out);
    return RMJ_OK;
}

rmj_result rmj_seq_binder_apply_at(rmj_seq_binder* b, const rmj_seq_asset* asset, rmj_f32 time_sec) {
    if (!b || !asset) return RMJ_ERR_INVALID_ARG;
    rmj_seq_eval_out out = {
        .transforms = b->tf_scratch, .transform_cap = RMJ_SEQ_EVAL_SCRATCH_CAP,
        .anims = b->anim_scratch, .anim_cap = RMJ_SEQ_EVAL_SCRATCH_CAP,
        .facials = b->face_scratch, .facial_cap = RMJ_SEQ_EVAL_SCRATCH_CAP
    };
    rmj_result r = rmj_seq_evaluate_at(asset, time_sec, &out);
    if (!rmj_result_is_ok(r)) return r;
    dispatch_eval(b, &out);
    return RMJ_OK;
}
