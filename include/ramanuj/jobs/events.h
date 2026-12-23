#ifndef RAMANUJ_JOBS_EVENTS_H
#define RAMANUJ_JOBS_EVENTS_H

#include "../core/alloc.h"
#include "../core/handle.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Phase-Delivered Event Bus (architecture/02_module_dependency_graph.md & 06).
 *
 * Events carry copied value payloads (not persistent world truth).
 * Publishing is thread-safe; dispatching happens at declared frame/sim phases
 * using double-buffered queues so listeners may safely publish new events.
 */

typedef struct rmj_event_bus rmj_event_bus;
typedef struct rmj_event_sub_h { rmj_handle handle; } rmj_event_sub_h;

#define RMJ_EVENT_SUB_INVALID ((rmj_event_sub_h){ RMJ_HANDLE_INVALID })
#define RMJ_EVENT_MAX_PAYLOAD 128U

typedef void (*rmj_event_handler_fn)(
    rmj_u32 event_type,
    rmj_u32 phase,
    const void* payload,
    rmj_usize payload_size,
    void* user_data
);

typedef struct rmj_event_bus_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    const rmj_allocator* alloc; /* NULL uses default allocator */
    rmj_u32 max_events;         /* 0 = default (2048) */
    rmj_u32 max_listeners;      /* 0 = default (256) */
} rmj_event_bus_desc;

RMJ_API rmj_result rmj_event_bus_create(const rmj_event_bus_desc* desc, rmj_event_bus** out_bus);
RMJ_API void       rmj_event_bus_destroy(rmj_event_bus* bus);

RMJ_API rmj_result rmj_event_subscribe(
    rmj_event_bus* bus,
    rmj_u32 event_type,
    rmj_u32 phase,
    rmj_event_handler_fn handler,
    void* user_data,
    rmj_event_sub_h* out_sub
);

RMJ_API rmj_result rmj_event_unsubscribe(rmj_event_bus* bus, rmj_event_sub_h sub);

/* Thread-safe publish: payload bytes are copied (payload_size <= RMJ_EVENT_MAX_PAYLOAD). */
RMJ_API rmj_result rmj_event_publish(
    rmj_event_bus* bus,
    rmj_u32 event_type,
    rmj_u32 phase,
    const void* payload,
    rmj_usize payload_size
);

/* Drain and deliver all events queued for phase. Returns number of events dispatched. */
RMJ_API rmj_u32 rmj_event_dispatch_phase(rmj_event_bus* bus, rmj_u32 phase);

/* Drop all pending queued events across all phases. */
RMJ_API void rmj_event_clear(rmj_event_bus* bus);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_JOBS_EVENTS_H */
