#ifndef RAMANUJ_ANIMATION_EVENTS_H
#define RAMANUJ_ANIMATION_EVENTS_H

#include "../core/alloc.h"
#include "../core/result.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Animation Events / Notifies (T2.3-J).
 *
 * Guarantees:
 *  - Pure C11, zero Vulkan/Qt/OS/audio/VFX/physics coupling.
 *  - Zero hardcoded event names (callers author arbitrary names, IDs, tags & payloads).
 *  - Zero heap allocations during event collection.
 *  - Exact half-open interval semantics across forward, reverse, loop-seam wrap, and
 *    multi-loop steps so boundary notifies never double-fire or get skipped.
 *  - rmj_anim_event_fired is <= 128 bytes so callers can publish it directly onto
 *    rmj_event_bus without wrapping or allocating.
 */

#define RMJ_ANIM_EVENT_NAME_CAP     48U
#define RMJ_ANIM_EVENT_MAX_PER_CLIP 1024U

typedef struct rmj_anim_event_id {
    rmj_u64 value;
} rmj_anim_event_id;

typedef struct rmj_anim_event_key {
    rmj_f32     time_sec;   /* Validated in [0 .. duration] */
    const char* name;       /* Optional name (hashed into event_id when non-empty) */
    rmj_u32     tag;        /* Caller-defined numeric category/event code */
    rmj_f32     f32_param;
    rmj_i32     i32_param;
    rmj_u64     u64_param;
} rmj_anim_event_key;

/* Self-contained value payload safe for direct copy into rmj_event_bus (<= 128 bytes). */
typedef struct rmj_anim_event_fired {
    rmj_anim_event_id event_id;
    char              name[RMJ_ANIM_EVENT_NAME_CAP];
    rmj_u32           tag;
    rmj_u32           source_state; /* State index or UINT32_MAX if standalone clip */
    rmj_f32           time_sec;     /* Authored key timestamp */
    rmj_f32           f32_param;
    rmj_i32           i32_param;
    rmj_u64           u64_param;
    rmj_u64           instance_id;  /* Caller-assigned character/entity ID */
} rmj_anim_event_fired;

_Static_assert(sizeof(rmj_anim_event_fired) <= 128U, "rmj_anim_event_fired must fit RMJ_EVENT_MAX_PAYLOAD");

typedef void (*rmj_anim_event_emit_fn)(const rmj_anim_event_fired* ev, void* user_data);

typedef struct rmj_anim_event_track_entry {
    rmj_anim_event_id event_id;
    char              name[RMJ_ANIM_EVENT_NAME_CAP];
    rmj_f32           time_sec;
    rmj_u32           tag;
    rmj_f32           f32_param;
    rmj_i32           i32_param;
    rmj_u64           u64_param;
} rmj_anim_event_track_entry;

typedef struct rmj_anim_event_track {
    const rmj_allocator*        alloc;
    rmj_f32                     duration;
    rmj_anim_event_track_entry* events;      /* Sorted ascending by time_sec */
    rmj_u32                     event_count;
} rmj_anim_event_track;

typedef struct rmj_anim_event_track_desc {
    rmj_u32                   struct_size;
    rmj_u32                   version;
    const rmj_allocator*      alloc;       /* NULL uses default allocator */
    rmj_f32                   duration;    /* Must be >= max key timestamp and finite */
    const rmj_anim_event_key* keys;
    rmj_u32                   key_count;   /* [0 .. RMJ_ANIM_EVENT_MAX_PER_CLIP] */
} rmj_anim_event_track_desc;

RMJ_API rmj_anim_event_id rmj_anim_event_id_hash(const char* name);

RMJ_API rmj_result rmj_anim_event_track_init(rmj_anim_event_track* track,
                                             const rmj_anim_event_track_desc* desc);
RMJ_API void       rmj_anim_event_track_destroy(rmj_anim_event_track* track);

/*
 * Stateless thread-safe zero-alloc collector over [prev_time -> prev_time + signed_dt].
 * Emits into optional out_events (up to max_out) and/or optional emit_cb.
 * Counts any events dropped due to buffer capacity or multi-loop storm cap in out_dropped.
 */
RMJ_API rmj_result rmj_anim_event_collect(const rmj_anim_event_track* track,
                                          rmj_f32 prev_time,
                                          rmj_f32 signed_dt,
                                          bool looping,
                                          bool include_start,
                                          rmj_u32 source_state,
                                          rmj_u64 instance_id,
                                          rmj_anim_event_fired* out_events,
                                          rmj_u32 max_out,
                                          rmj_u32* out_count,
                                          rmj_u32* out_dropped,
                                          rmj_anim_event_emit_fn emit_cb,
                                          void* user_data);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_ANIMATION_EVENTS_H */
