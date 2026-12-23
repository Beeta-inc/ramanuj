#include "ramanuj/runtime/runtime.h"
#include "ramanuj/core/log.h"
#include "ramanuj/core/platform.h"

#include <string.h>

#define RMJ_SYS_NAME_CAP 64U

typedef struct rmj_system_entry {
    char name[RMJ_SYS_NAME_CAP];
    rmj_sim_phase phase;
    rmj_i32 priority;
    rmj_u32 reg_order;
    rmj_system_fn fn;
    void* user_data;
} rmj_system_entry;

struct rmj_runtime {
    const rmj_allocator* alloc;
    bool owns_log;
    bool owns_mem;
    bool headless;
    bool should_quit;

    rmj_job_system* jobs;
    rmj_event_bus* events;
    rmj_ecs_world* ecs;
    rmj_arena frame_arena;
    bool frame_arena_ready;

    rmj_system_entry* systems;
    rmj_u32 system_count;
    rmj_u32 max_systems;

    rmj_f32 fixed_dt;
    rmj_f32 max_frame_dt;
    rmj_u32 max_ticks_per_frame;
    rmj_f64 accumulator;
    rmj_u64 last_time_ns;

    rmj_runtime_stats stats;
};

static void run_phase_systems(rmj_runtime* rt, rmj_sim_phase phase, rmj_f32 dt) {
    (void)rmj_event_dispatch_phase(rt->events, (rmj_u32)phase);

    /* Collect matching indices sorted stably by (priority, reg_order) */
    rmj_u32 stack_idx[128];
    rmj_u32* indices = stack_idx;
    rmj_u32 cap = (rmj_u32)RMJ_ARRAY_COUNT(stack_idx);
    bool heap = false;
    if (rt->system_count > cap) {
        rmj_u32* grown = (rmj_u32*)rmj_alloc_aligned(
            rt->alloc, sizeof(rmj_u32) * (rmj_usize)rt->system_count,
            _Alignof(rmj_u32), RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE
        );
        if (grown) {
            indices = grown;
            cap = rt->system_count;
            heap = true;
        }
    }

    rmj_u32 count = 0U;
    for (rmj_u32 i = 0U; i < rt->system_count && count < cap; ++i) {
        if (rt->systems[i].phase == phase && rt->systems[i].fn) {
            indices[count++] = i;
        }
    }
    for (rmj_u32 i = 1U; i < count; ++i) {
        rmj_u32 key = indices[i];
        rmj_i32 kp = rt->systems[key].priority;
        rmj_u32 ko = rt->systems[key].reg_order;
        rmj_u32 j = i;
        while (j > 0U) {
            rmj_u32 prev = indices[j - 1U];
            if (rt->systems[prev].priority < kp ||
                (rt->systems[prev].priority == kp && rt->systems[prev].reg_order <= ko)) {
                break;
            }
            indices[j] = prev;
            j--;
        }
        indices[j] = key;
    }

    for (rmj_u32 i = 0U; i < count; ++i) {
        const rmj_system_entry* s = &rt->systems[indices[i]];
        s->fn(rt, dt, s->user_data);
    }

    if (heap) {
        rmj_free_aligned(rt->alloc, indices, sizeof(rmj_u32) * (rmj_usize)cap,
                         RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    }

    if (phase == RMJ_SIM_PHASE_TRANSFORM_SYNC && rt->ecs) {
        (void)rmj_ecs_propagate_transforms(rt->ecs);
    }
}

rmj_result rmj_runtime_create(const rmj_runtime_desc* desc, rmj_runtime** out_rt) {
    if (!desc || !out_rt || desc->struct_size < sizeof(rmj_runtime_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_rt = NULL;

    rmj_result lr = rmj_log_init();
    if (!rmj_result_is_ok(lr)) return lr;
    rmj_result mr = rmj_memory_init();
    if (!rmj_result_is_ok(mr)) {
        rmj_log_shutdown();
        return mr;
    }

    const rmj_allocator* alloc = rmj_memory_default_allocator();
    rmj_runtime* rt = (rmj_runtime*)rmj_alloc_aligned(
        alloc, sizeof(rmj_runtime), _Alignof(rmj_runtime), RMJ_ALLOC_PERSISTENT, RMJ_MEM_CORE
    );
    if (!rt) return RMJ_ERR_OUT_OF_MEMORY;
    memset(rt, 0, sizeof(*rt));
    rt->alloc = alloc;
    rt->owns_log = false; /* Caller or app owns global log/mem lifecycle cleanly */
    rt->owns_mem = false;
    rt->headless = desc->headless;
    rt->fixed_dt = desc->fixed_dt > 0.0f ? desc->fixed_dt : (1.0f / 60.0f);
    rt->max_frame_dt = desc->max_frame_dt > 0.0f ? desc->max_frame_dt : 0.25f;
    rt->max_ticks_per_frame = desc->max_ticks_per_frame ? desc->max_ticks_per_frame : 5U;
    rt->max_systems = desc->max_systems ? desc->max_systems : 128U;

    rmj_job_system_desc jd = RMJ_DESC_INIT(rmj_job_system_desc);
    jd.alloc = alloc;
    jd.worker_count = desc->worker_count;
    rmj_result r = rmj_job_system_create(&jd, &rt->jobs);
    if (!rmj_result_is_ok(r)) {
        rmj_runtime_destroy(rt);
        return r;
    }

    rmj_event_bus_desc bd = RMJ_DESC_INIT(rmj_event_bus_desc);
    bd.alloc = alloc;
    r = rmj_event_bus_create(&bd, &rt->events);
    if (!rmj_result_is_ok(r)) {
        rmj_runtime_destroy(rt);
        return r;
    }

    rmj_ecs_world_desc ed = RMJ_DESC_INIT(rmj_ecs_world_desc);
    ed.alloc = alloc;
    r = rmj_ecs_world_create(&ed, &rt->ecs);
    if (!rmj_result_is_ok(r)) {
        rmj_runtime_destroy(rt);
        return r;
    }
    r = rmj_ecs_register_transform_components(rt->ecs, NULL, NULL);
    if (!rmj_result_is_ok(r)) {
        rmj_runtime_destroy(rt);
        return r;
    }

    rmj_arena_desc ad = RMJ_DESC_INIT(rmj_arena_desc);
    ad.parent = alloc;
    ad.capacity = desc->frame_arena_bytes ? desc->frame_arena_bytes : (4U * 1024U * 1024U);
    ad.cls = RMJ_ALLOC_FRAME;
    ad.tag = RMJ_MEM_CORE;
    r = rmj_arena_init(&rt->frame_arena, &ad);
    if (!rmj_result_is_ok(r)) {
        rmj_runtime_destroy(rt);
        return r;
    }
    rt->frame_arena_ready = true;

    rt->systems = (rmj_system_entry*)rmj_alloc_aligned(
        alloc, sizeof(rmj_system_entry) * (rmj_usize)rt->max_systems,
        _Alignof(rmj_system_entry), RMJ_ALLOC_PERSISTENT, RMJ_MEM_CORE
    );
    if (!rt->systems) {
        rmj_runtime_destroy(rt);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(rt->systems, 0, sizeof(rmj_system_entry) * (rmj_usize)rt->max_systems);
    rt->last_time_ns = rmj_platform_time_ns();

    *out_rt = rt;
    return RMJ_OK;
}

void rmj_runtime_destroy(rmj_runtime* rt) {
    if (!rt) return;
    const rmj_allocator* alloc = rt->alloc;
    /* Reverse dependency teardown (architecture/07_runtime_lifecycle.md) */
    if (rt->systems) {
        rmj_free_aligned(alloc, rt->systems, sizeof(rmj_system_entry) * (rmj_usize)rt->max_systems,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_CORE);
    }
    if (rt->frame_arena_ready) {
        rmj_arena_destroy(&rt->frame_arena);
    }
    if (rt->ecs) {
        rmj_ecs_world_destroy(rt->ecs);
    }
    if (rt->events) {
        rmj_event_bus_destroy(rt->events);
    }
    if (rt->jobs) {
        rmj_job_system_destroy(rt->jobs);
    }
    rmj_free_aligned(alloc, rt, sizeof(*rt), RMJ_ALLOC_PERSISTENT, RMJ_MEM_CORE);
}

rmj_result rmj_runtime_register_system(rmj_runtime* rt, const rmj_system_desc* desc) {
    if (!rt || !desc || desc->struct_size < sizeof(rmj_system_desc) ||
        !desc->fn || (rmj_u32)desc->phase >= (rmj_u32)RMJ_SIM_PHASE_COUNT) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (rt->system_count >= rt->max_systems) return RMJ_ERR_CAPACITY;

    rmj_system_entry* e = &rt->systems[rt->system_count];
    memset(e, 0, sizeof(*e));
    if (desc->name) strncpy(e->name, desc->name, RMJ_SYS_NAME_CAP - 1U);
    e->phase = desc->phase;
    e->priority = desc->priority;
    e->reg_order = rt->system_count;
    e->fn = desc->fn;
    e->user_data = desc->user_data;
    rt->system_count++;
    return RMJ_OK;
}

rmj_result rmj_runtime_step(rmj_runtime* rt, rmj_f32 dt_override) {
    if (!rt) return RMJ_ERR_INVALID_ARG;

    rmj_u64 frame_start_ns = rmj_platform_time_ns();
    rmj_f64 dt = 0.0;
    if (dt_override > 0.0f) {
        dt = (rmj_f64)dt_override;
    } else {
        rmj_u64 now_ns = frame_start_ns;
        dt = (now_ns >= rt->last_time_ns)
            ? (rmj_f64)(now_ns - rt->last_time_ns) * 1e-9
            : 0.0;
        rt->last_time_ns = now_ns;
    }

    if (dt > (rmj_f64)rt->max_frame_dt) {
        rt->stats.dropped_sim_time_sec += (dt - (rmj_f64)rt->max_frame_dt);
        rt->stats.clamped_frames++;
        dt = (rmj_f64)rt->max_frame_dt;
    }
    rt->accumulator += dt;

    /* Phase 0: frame input commands */
    run_phase_systems(rt, RMJ_SIM_PHASE_INPUT_COMMANDS, (rmj_f32)dt);

    /* Fixed-timestep simulation loop with bounded catch-up */
    rmj_u64 sim_start_ns = rmj_platform_time_ns();
    rmj_u32 ticks = 0U;
    const rmj_f64 fdt = (rmj_f64)rt->fixed_dt;
    while (rt->accumulator + 1e-9 >= fdt && ticks < rt->max_ticks_per_frame) {
        run_phase_systems(rt, RMJ_SIM_PHASE_PRE_SIM, rt->fixed_dt);
        run_phase_systems(rt, RMJ_SIM_PHASE_AI_MOVEMENT, rt->fixed_dt);
        run_phase_systems(rt, RMJ_SIM_PHASE_ANIMATION, rt->fixed_dt);
        run_phase_systems(rt, RMJ_SIM_PHASE_PHYSICS, rt->fixed_dt);
        run_phase_systems(rt, RMJ_SIM_PHASE_POST_SIM, rt->fixed_dt);
        run_phase_systems(rt, RMJ_SIM_PHASE_TRANSFORM_SYNC, rt->fixed_dt);

        rt->accumulator -= fdt;
        if (rt->accumulator < 0.0) rt->accumulator = 0.0;
        ticks++;
        rt->stats.tick_count++;
    }
    if (rt->accumulator >= fdt) {
        /* Bounded catch-up hit max_ticks_per_frame: drop excess to avoid spiral of death */
        rmj_f64 excess = rt->accumulator - fdt * 0.5;
        if (excess > 0.0) {
            rt->stats.dropped_sim_time_sec += excess;
            rt->stats.clamped_frames++;
            rt->accumulator -= excess;
        }
    }
    rmj_u64 sim_end_ns = rmj_platform_time_ns();

    /* Snapshot phase receives interpolation alpha in [0, 1) */
    rmj_f32 alpha = (rmj_f32)RMJ_CLAMP(rt->accumulator / fdt, 0.0, 1.0);
    rt->stats.last_alpha = alpha;
    rt->stats.last_ticks_run = ticks;
    rt->stats.accumulator_sec = rt->accumulator;
    run_phase_systems(rt, RMJ_SIM_PHASE_SNAPSHOT, alpha);

    /* Reset frame arena strictly after all frame consumers finish */
    rt->stats.frame_arena_peak = rt->frame_arena.peak;
    rmj_arena_reset(&rt->frame_arena);

    rmj_u64 frame_end_ns = rmj_platform_time_ns();
    rt->stats.frame_count++;
    rt->stats.last_frame_ns = (frame_end_ns >= frame_start_ns) ? (frame_end_ns - frame_start_ns) : 0U;
    rt->stats.last_sim_ns = (sim_end_ns >= sim_start_ns) ? (sim_end_ns - sim_start_ns) : 0U;
    return RMJ_OK;
}

void rmj_runtime_request_quit(rmj_runtime* rt) {
    if (rt) rt->should_quit = true;
}

bool rmj_runtime_should_quit(const rmj_runtime* rt) {
    return rt ? rt->should_quit : true;
}

bool rmj_runtime_is_headless(const rmj_runtime* rt) {
    return rt ? rt->headless : true;
}

rmj_job_system* rmj_runtime_jobs(rmj_runtime* rt) {
    return rt ? rt->jobs : NULL;
}

rmj_event_bus* rmj_runtime_events(rmj_runtime* rt) {
    return rt ? rt->events : NULL;
}

rmj_ecs_world* rmj_runtime_ecs(rmj_runtime* rt) {
    return rt ? rt->ecs : NULL;
}

rmj_arena* rmj_runtime_frame_arena(rmj_runtime* rt) {
    return (rt && rt->frame_arena_ready) ? &rt->frame_arena : NULL;
}

void rmj_runtime_get_stats(const rmj_runtime* rt, rmj_runtime_stats* out_stats) {
    if (!out_stats) return;
    if (!rt) {
        memset(out_stats, 0, sizeof(*out_stats));
        return;
    }
    *out_stats = rt->stats;
}
