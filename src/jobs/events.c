#include "ramanuj/jobs/events.h"
#include "ramanuj/core/platform.h"

#include <string.h>

typedef struct rmj_event_record {
    rmj_u32 event_type;
    rmj_u32 phase;
    rmj_usize size;
    rmj_u8 payload[RMJ_EVENT_MAX_PAYLOAD];
} rmj_event_record;

typedef struct rmj_listener_slot {
    rmj_u32 event_type;
    rmj_u32 phase;
    rmj_event_handler_fn handler;
    void* user_data;
    bool active;
} rmj_listener_slot;

struct rmj_event_bus {
    const rmj_allocator* alloc;
    rmj_mutex lock;

    rmj_handle_pool sub_handles;
    rmj_listener_slot* listeners;
    rmj_u32 max_listeners;

    rmj_event_record* queue;
    rmj_event_record* dispatch_buf;
    rmj_u32 max_events;
    rmj_u32 queue_count;
};

rmj_result rmj_event_bus_create(const rmj_event_bus_desc* desc, rmj_event_bus** out_bus) {
    if (!desc || !out_bus || desc->struct_size < sizeof(rmj_event_bus_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_bus = NULL;

    const rmj_allocator* alloc = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_event_bus* bus = (rmj_event_bus*)rmj_alloc_aligned(
        alloc, sizeof(rmj_event_bus), _Alignof(rmj_event_bus), RMJ_ALLOC_PERSISTENT, RMJ_MEM_EVENTS
    );
    if (!bus) return RMJ_ERR_OUT_OF_MEMORY;
    memset(bus, 0, sizeof(*bus));
    bus->alloc = alloc;
    bus->max_events = desc->max_events ? desc->max_events : 2048U;
    bus->max_listeners = desc->max_listeners ? desc->max_listeners : 256U;

    if (!rmj_result_is_ok(rmj_mutex_init(&bus->lock))) {
        rmj_free_aligned(alloc, bus, sizeof(*bus), RMJ_ALLOC_PERSISTENT, RMJ_MEM_EVENTS);
        return RMJ_ERR_INTERNAL;
    }

    rmj_handle_pool_desc hpd = RMJ_DESC_INIT(rmj_handle_pool_desc);
    hpd.alloc = alloc;
    hpd.initial_capacity = bus->max_listeners;
    hpd.tag = RMJ_MEM_EVENTS;
    rmj_result r = rmj_handle_pool_init(&bus->sub_handles, &hpd);
    if (!rmj_result_is_ok(r)) {
        rmj_event_bus_destroy(bus);
        return r;
    }

    bus->listeners = (rmj_listener_slot*)rmj_alloc_aligned(
        alloc, sizeof(rmj_listener_slot) * (rmj_usize)bus->max_listeners,
        _Alignof(rmj_listener_slot), RMJ_ALLOC_PERSISTENT, RMJ_MEM_EVENTS
    );
    bus->queue = (rmj_event_record*)rmj_alloc_aligned(
        alloc, sizeof(rmj_event_record) * (rmj_usize)bus->max_events,
        _Alignof(rmj_event_record), RMJ_ALLOC_PERSISTENT, RMJ_MEM_EVENTS
    );
    bus->dispatch_buf = (rmj_event_record*)rmj_alloc_aligned(
        alloc, sizeof(rmj_event_record) * (rmj_usize)bus->max_events,
        _Alignof(rmj_event_record), RMJ_ALLOC_PERSISTENT, RMJ_MEM_EVENTS
    );
    if (!bus->listeners || !bus->queue || !bus->dispatch_buf) {
        rmj_event_bus_destroy(bus);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(bus->listeners, 0, sizeof(rmj_listener_slot) * (rmj_usize)bus->max_listeners);
    *out_bus = bus;
    return RMJ_OK;
}

void rmj_event_bus_destroy(rmj_event_bus* bus) {
    if (!bus) return;
    const rmj_allocator* alloc = bus->alloc;
    if (bus->listeners) {
        rmj_free_aligned(alloc, bus->listeners, sizeof(rmj_listener_slot) * (rmj_usize)bus->max_listeners,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_EVENTS);
    }
    if (bus->queue) {
        rmj_free_aligned(alloc, bus->queue, sizeof(rmj_event_record) * (rmj_usize)bus->max_events,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_EVENTS);
    }
    if (bus->dispatch_buf) {
        rmj_free_aligned(alloc, bus->dispatch_buf, sizeof(rmj_event_record) * (rmj_usize)bus->max_events,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_EVENTS);
    }
    rmj_handle_pool_destroy(&bus->sub_handles);
    rmj_mutex_destroy(&bus->lock);
    rmj_free_aligned(alloc, bus, sizeof(*bus), RMJ_ALLOC_PERSISTENT, RMJ_MEM_EVENTS);
}

rmj_result rmj_event_subscribe(
    rmj_event_bus* bus,
    rmj_u32 event_type,
    rmj_u32 phase,
    rmj_event_handler_fn handler,
    void* user_data,
    rmj_event_sub_h* out_sub
) {
    if (!bus || !handler || !out_sub) return RMJ_ERR_INVALID_ARG;
    *out_sub = RMJ_EVENT_SUB_INVALID;

    rmj_mutex_lock(&bus->lock);
    if (rmj_handle_pool_live_count(&bus->sub_handles) >= bus->max_listeners) {
        rmj_mutex_unlock(&bus->lock);
        return RMJ_ERR_CAPACITY;
    }
    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&bus->sub_handles, &h);
    if (rmj_result_is_ok(r)) {
        bus->listeners[h.index] = (rmj_listener_slot){
            .event_type = event_type,
            .phase = phase,
            .handler = handler,
            .user_data = user_data,
            .active = true
        };
        out_sub->handle = h;
    }
    rmj_mutex_unlock(&bus->lock);
    return r;
}

rmj_result rmj_event_unsubscribe(rmj_event_bus* bus, rmj_event_sub_h sub) {
    if (!bus) return RMJ_ERR_INVALID_ARG;
    rmj_mutex_lock(&bus->lock);
    rmj_result vr = rmj_handle_pool_validate(&bus->sub_handles, sub.handle);
    if (!rmj_result_is_ok(vr)) {
        rmj_mutex_unlock(&bus->lock);
        return vr;
    }
    bus->listeners[sub.handle.index].active = false;
    bus->listeners[sub.handle.index].handler = NULL;
    rmj_result r = rmj_handle_pool_free(&bus->sub_handles, sub.handle);
    rmj_mutex_unlock(&bus->lock);
    return r;
}

rmj_result rmj_event_publish(
    rmj_event_bus* bus,
    rmj_u32 event_type,
    rmj_u32 phase,
    const void* payload,
    rmj_usize payload_size
) {
    if (!bus || payload_size > RMJ_EVENT_MAX_PAYLOAD || (payload_size > 0U && !payload)) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_mutex_lock(&bus->lock);
    if (bus->queue_count >= bus->max_events) {
        rmj_mutex_unlock(&bus->lock);
        return RMJ_ERR_CAPACITY;
    }
    rmj_event_record* rec = &bus->queue[bus->queue_count++];
    rec->event_type = event_type;
    rec->phase = phase;
    rec->size = payload_size;
    if (payload_size > 0U) {
        memcpy(rec->payload, payload, payload_size);
    }
    rmj_mutex_unlock(&bus->lock);
    return RMJ_OK;
}

rmj_u32 rmj_event_dispatch_phase(rmj_event_bus* bus, rmj_u32 phase) {
    if (!bus) return 0U;

    rmj_mutex_lock(&bus->lock);
    rmj_u32 disp_count = 0U;
    rmj_u32 keep_count = 0U;
    for (rmj_u32 i = 0U; i < bus->queue_count; ++i) {
        if (bus->queue[i].phase == phase) {
            bus->dispatch_buf[disp_count++] = bus->queue[i];
        } else {
            if (keep_count != i) bus->queue[keep_count] = bus->queue[i];
            keep_count++;
        }
    }
    bus->queue_count = keep_count;
    rmj_mutex_unlock(&bus->lock);

    for (rmj_u32 i = 0U; i < disp_count; ++i) {
        const rmj_event_record* rec = &bus->dispatch_buf[i];
        /* Snapshot active matching listeners so callbacks may safely subscribe/unsubscribe/publish */
        for (rmj_u32 li = 0U; li < bus->max_listeners; ++li) {
            rmj_event_handler_fn fn = NULL;
            void* ud = NULL;
            rmj_mutex_lock(&bus->lock);
            if (bus->listeners[li].active &&
                bus->listeners[li].phase == phase &&
                bus->listeners[li].event_type == rec->event_type) {
                fn = bus->listeners[li].handler;
                ud = bus->listeners[li].user_data;
            }
            rmj_mutex_unlock(&bus->lock);
            if (fn) {
                fn(rec->event_type, rec->phase, rec->payload, rec->size, ud);
            }
        }
    }
    return disp_count;
}

void rmj_event_clear(rmj_event_bus* bus) {
    if (!bus) return;
    rmj_mutex_lock(&bus->lock);
    bus->queue_count = 0U;
    rmj_mutex_unlock(&bus->lock);
}
