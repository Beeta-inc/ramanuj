#include "ramanuj/jobs/events.h"
#include "ramanuj/core/log.h"
#include "ramanuj/core/platform.h"

#include <string.h>

typedef struct rmj_event_record {
    rmj_u32 event_type;
    rmj_u32 phase;
    rmj_usize size;
    alignas(16) rmj_u8 payload[RMJ_EVENT_MAX_PAYLOAD];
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
    rmj_cond dispatch_idle;
    rmj_u32 active_dispatches;

    rmj_handle_pool sub_handles;
    rmj_listener_slot* listeners;
    rmj_u32 max_listeners;

    rmj_event_record* queue;
    rmj_u32 max_events;
    rmj_u32 queue_count;
};

#define RMJ_EVENT_TLS_DEPTH 16U
static _Thread_local rmj_event_bus* t_dispatch_stack[RMJ_EVENT_TLS_DEPTH];
static _Thread_local rmj_u32 t_dispatch_depth = 0U;

static bool is_current_thread_dispatching(const rmj_event_bus* bus) {
    for (rmj_u32 i = 0U; i < t_dispatch_depth; ++i) {
        if (t_dispatch_stack[i] == bus) return true;
    }
    return false;
}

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
    if (!rmj_mul_size_checked((rmj_usize)bus->max_listeners, sizeof(rmj_listener_slot), NULL) ||
        !rmj_mul_size_checked((rmj_usize)bus->max_events, sizeof(rmj_event_record), NULL)) {
        rmj_free_aligned(alloc, bus, sizeof(*bus), RMJ_ALLOC_PERSISTENT, RMJ_MEM_EVENTS);
        return RMJ_ERR_CAPACITY;
    }

    if (!rmj_result_is_ok(rmj_mutex_init(&bus->lock))) {
        rmj_free_aligned(alloc, bus, sizeof(*bus), RMJ_ALLOC_PERSISTENT, RMJ_MEM_EVENTS);
        return RMJ_ERR_INTERNAL;
    }
    if (!rmj_result_is_ok(rmj_cond_init(&bus->dispatch_idle))) {
        rmj_mutex_destroy(&bus->lock);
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
    if (!bus->listeners || !bus->queue) {
        rmj_event_bus_destroy(bus);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(bus->listeners, 0, sizeof(rmj_listener_slot) * (rmj_usize)bus->max_listeners);
    *out_bus = bus;
    return RMJ_OK;
}

void rmj_event_bus_destroy(rmj_event_bus* bus) {
    if (!bus) return;
    rmj_mutex_lock(&bus->lock);
    if (!is_current_thread_dispatching(bus)) {
        while (bus->active_dispatches > 0U) {
            rmj_cond_wait(&bus->dispatch_idle, &bus->lock);
        }
    }
    rmj_mutex_unlock(&bus->lock);
    const rmj_allocator* alloc = bus->alloc;
    if (bus->listeners) {
        rmj_free_aligned(alloc, bus->listeners, sizeof(rmj_listener_slot) * (rmj_usize)bus->max_listeners,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_EVENTS);
    }
    if (bus->queue) {
        rmj_free_aligned(alloc, bus->queue, sizeof(rmj_event_record) * (rmj_usize)bus->max_events,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_EVENTS);
    }
    rmj_handle_pool_destroy(&bus->sub_handles);
    rmj_cond_destroy(&bus->dispatch_idle);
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
        if (h.index >= bus->max_listeners) {
            (void)rmj_handle_pool_free(&bus->sub_handles, h);
            r = RMJ_ERR_CAPACITY;
        } else {
            bus->listeners[h.index] = (rmj_listener_slot){
                .event_type = event_type,
                .phase = phase,
                .handler = handler,
                .user_data = user_data,
                .active = true
            };
            out_sub->handle = h;
        }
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
    /* Wait for in-flight cross-thread dispatches to finish so caller can safely free user_data */
    if (!is_current_thread_dispatching(bus)) {
        while (bus->active_dispatches > 0U) {
            rmj_cond_wait(&bus->dispatch_idle, &bus->lock);
        }
    }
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

    rmj_event_record stack_evs[16];
    rmj_event_record* evs = stack_evs;
    rmj_u32 ev_cap = (rmj_u32)RMJ_ARRAY_COUNT(stack_evs);
    bool evs_heap = false;
    rmj_u32 disp_count = 0U;

    rmj_mutex_lock(&bus->lock);
    rmj_u32 match_count = 0U;
    for (rmj_u32 i = 0U; i < bus->queue_count; ++i) {
        if (bus->queue[i].phase == phase) match_count++;
    }
    if (match_count == 0U) {
        rmj_mutex_unlock(&bus->lock);
        return 0U;
    }
    if (match_count > ev_cap) {
        rmj_event_record* heap_evs = (rmj_event_record*)rmj_alloc_aligned(
            bus->alloc, sizeof(rmj_event_record) * (rmj_usize)match_count,
            _Alignof(rmj_event_record), RMJ_ALLOC_SCRATCH, RMJ_MEM_EVENTS
        );
        if (!heap_evs) {
            rmj_mutex_unlock(&bus->lock);
            RMJ_LOGE("events", "OOM allocating dispatch buffer for %u events", match_count);
            return 0U;
        }
        evs = heap_evs;
        ev_cap = match_count;
        evs_heap = true;
    }

    typedef struct listener_call {
        rmj_handle sub_handle;
        rmj_event_handler_fn handler;
        void* user_data;
        rmj_u32 event_type;
    } listener_call;

    listener_call stack_ls[32];
    listener_call* lcalls = stack_ls;
    bool ls_heap = false;
    rmj_u32 lcount = 0U;

    rmj_u32 active_count = 0U;
    for (rmj_u32 li = 0U; li < bus->max_listeners; ++li) {
        if (bus->listeners[li].active && bus->listeners[li].phase == phase) {
            active_count++;
        }
    }
    if (active_count > (rmj_u32)RMJ_ARRAY_COUNT(stack_ls)) {
        listener_call* heap_ls = (listener_call*)rmj_alloc_aligned(
            bus->alloc, sizeof(listener_call) * (rmj_usize)active_count,
            _Alignof(listener_call), RMJ_ALLOC_SCRATCH, RMJ_MEM_EVENTS
        );
        if (!heap_ls) {
            rmj_mutex_unlock(&bus->lock);
            if (evs_heap) {
                rmj_free_aligned(bus->alloc, evs, sizeof(rmj_event_record) * (rmj_usize)ev_cap,
                                 RMJ_ALLOC_SCRATCH, RMJ_MEM_EVENTS);
            }
            RMJ_LOGE("events", "OOM allocating listener snapshot for %u listeners; leaving events queued",
                     active_count);
            return 0U;
        }
        lcalls = heap_ls;
        ls_heap = true;
    }
    for (rmj_u32 li = 0U; li < bus->max_listeners && lcount < active_count; ++li) {
        if (bus->listeners[li].active && bus->listeners[li].phase == phase) {
            lcalls[lcount++] = (listener_call){
                .sub_handle = { .index = li, .generation = bus->sub_handles.generations[li] },
                .handler = bus->listeners[li].handler,
                .user_data = bus->listeners[li].user_data,
                .event_type = bus->listeners[li].event_type
            };
        }
    }

    /* Drain matching events only after both buffers are ready so OOM never loses events */
    rmj_u32 keep_count = 0U;
    for (rmj_u32 i = 0U; i < bus->queue_count; ++i) {
        if (bus->queue[i].phase == phase) {
            evs[disp_count++] = bus->queue[i];
        } else {
            if (keep_count != i) bus->queue[keep_count] = bus->queue[i];
            keep_count++;
        }
    }
    bus->queue_count = keep_count;
    bus->active_dispatches++;
    rmj_mutex_unlock(&bus->lock);

    bool pushed_tls = false;
    if (t_dispatch_depth < RMJ_EVENT_TLS_DEPTH) {
        t_dispatch_stack[t_dispatch_depth++] = bus;
        pushed_tls = true;
    }
    for (rmj_u32 i = 0U; i < disp_count; ++i) {
        const rmj_event_record* rec = &evs[i];
        for (rmj_u32 li = 0U; li < lcount; ++li) {
            if (lcalls[li].event_type != rec->event_type) continue;
            rmj_mutex_lock(&bus->lock);
            bool still_alive = rmj_handle_pool_is_alive(&bus->sub_handles, lcalls[li].sub_handle);
            rmj_mutex_unlock(&bus->lock);
            if (!still_alive) continue;
            lcalls[li].handler(rec->event_type, rec->phase, rec->payload, rec->size, lcalls[li].user_data);
        }
    }
    if (pushed_tls && t_dispatch_depth > 0U) t_dispatch_depth--;

    rmj_mutex_lock(&bus->lock);
    if (bus->active_dispatches > 0U) bus->active_dispatches--;
    if (bus->active_dispatches == 0U) rmj_cond_broadcast(&bus->dispatch_idle);
    rmj_mutex_unlock(&bus->lock);

    if (ls_heap) {
        rmj_free_aligned(bus->alloc, lcalls, sizeof(listener_call) * (rmj_usize)active_count,
                         RMJ_ALLOC_SCRATCH, RMJ_MEM_EVENTS);
    }
    if (evs_heap) {
        rmj_free_aligned(bus->alloc, evs, sizeof(rmj_event_record) * (rmj_usize)ev_cap,
                         RMJ_ALLOC_SCRATCH, RMJ_MEM_EVENTS);
    }
    return disp_count;
}

void rmj_event_clear(rmj_event_bus* bus) {
    if (!bus) return;
    rmj_mutex_lock(&bus->lock);
    bus->queue_count = 0U;
    rmj_mutex_unlock(&bus->lock);
}
