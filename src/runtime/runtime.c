#include "ramanuj/runtime/runtime.h"
#include "ramanuj/core/log.h"
#include "ramanuj/core/platform.h"

#include <math.h>
#include <string.h>

#define RMJ_SYS_NAME_CAP 64U

typedef struct rmj_system_entry {
    char name[RMJ_SYS_NAME_CAP];
    rmj_sim_phase phase;
    rmj_i32 priority;
    rmj_u64 reg_order;
    rmj_system_fn fn;
    rmj_system_ex_fn fn_ex;
    void* user_data;
    rmj_comp_id read_comps[RMJ_ECS_MAX_QUERY_COMPS];
    rmj_u32 read_count;
    rmj_comp_id write_comps[RMJ_ECS_MAX_QUERY_COMPS];
    rmj_u32 write_count;
} rmj_system_entry;

struct rmj_runtime {
    const rmj_allocator* alloc;
    bool headless;
    bool should_quit;
    bool in_step;

    rmj_job_system* jobs;
    rmj_event_bus* events;
    rmj_ecs_world* ecs;
    rmj_arena frame_arena;
    bool frame_arena_ready;

    rmj_system_entry* systems;
    rmj_u32 system_count;
    rmj_u32 max_systems;
    rmj_u64 next_reg_order;

    /* Pre-sorted index lists per simulation phase (zero per-frame alloc, zero cap truncation) */
    rmj_u32* phase_order[RMJ_SIM_PHASE_COUNT];
    rmj_u32 phase_counts[RMJ_SIM_PHASE_COUNT];

    rmj_f32 fixed_dt;
    rmj_f32 max_frame_dt;
    rmj_f32 time_scale;
    bool paused;
    rmj_u32 max_ticks_per_frame;
    rmj_f64 accumulator;
    rmj_u64 last_time_ns;

    rmj_runtime_stats stats;
};

static rmj_result run_phase_systems(rmj_runtime* rt, rmj_sim_phase phase, rmj_f32 dt) {
    /* rmj_event_dispatch_phase returns event count, NOT rmj_result */
    (void)rmj_event_dispatch_phase(rt->events, (rmj_u32)phase);

    rmj_result first_err = RMJ_OK;
    const rmj_u32* order = rt->phase_order[phase];
    rmj_u32 count = rt->phase_counts[phase];
    for (rmj_u32 i = 0U; i < count; ++i) {
        if (rt->should_quit) break;
        const rmj_system_entry* s = &rt->systems[order[i]];
        if (s->fn_ex) {
            rmj_result sr = s->fn_ex(rt, dt, s->user_data);
            if (!rmj_result_is_ok(sr) && rmj_result_is_ok(first_err)) first_err = sr;
        } else if (s->fn) {
            s->fn(rt, dt, s->user_data);
        }
    }

    if (phase == RMJ_SIM_PHASE_TRANSFORM_SYNC && rt->ecs && !rt->should_quit) {
        rmj_result tr = rmj_ecs_propagate_transforms(rt->ecs);
        if (!rmj_result_is_ok(tr) && rmj_result_is_ok(first_err)) first_err = tr;
    }
    return first_err;
}

rmj_result rmj_runtime_create(const rmj_runtime_desc* desc, rmj_runtime** out_rt) {
    if (!desc || !out_rt || desc->struct_size < sizeof(rmj_runtime_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_rt = NULL;

    /* Validate timing parameters strictly before allocating resources */
    if (!isfinite(desc->fixed_dt) || desc->fixed_dt < 0.0f) return RMJ_ERR_INVALID_ARG;
    if (!isfinite(desc->max_frame_dt) || desc->max_frame_dt < 0.0f) return RMJ_ERR_INVALID_ARG;
    rmj_f32 fixed_dt = desc->fixed_dt > 0.0f ? desc->fixed_dt : (1.0f / 60.0f);
    rmj_f32 max_frame_dt = desc->max_frame_dt > 0.0f ? desc->max_frame_dt : 0.25f;
    rmj_u32 max_systems = desc->max_systems ? desc->max_systems : 128U;

    rmj_usize sys_bytes = 0U, ord_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)max_systems, sizeof(rmj_system_entry), &sys_bytes) ||
        !rmj_mul_size_checked((rmj_usize)max_systems, sizeof(rmj_u32), &ord_bytes)) {
        return RMJ_ERR_CAPACITY;
    }

    rmj_result lr = rmj_log_init();
    if (!rmj_result_is_ok(lr)) return lr;
    rmj_result mr = rmj_memory_init();
    if (!rmj_result_is_ok(mr)) {
        return mr;
    }

    const rmj_allocator* alloc = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_runtime* rt = (rmj_runtime*)rmj_alloc_aligned(
        alloc, sizeof(rmj_runtime), _Alignof(rmj_runtime), RMJ_ALLOC_PERSISTENT, RMJ_MEM_CORE
    );
    if (!rt) return RMJ_ERR_OUT_OF_MEMORY;
    memset(rt, 0, sizeof(*rt));
    rt->alloc = alloc;
    rt->headless = desc->headless;
    rt->fixed_dt = fixed_dt;
    rt->max_frame_dt = max_frame_dt;
    rt->time_scale = 1.0f;
    rt->paused = false;
    rt->max_ticks_per_frame = desc->max_ticks_per_frame ? desc->max_ticks_per_frame : 5U;
    rt->max_systems = max_systems;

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
        alloc, sys_bytes, _Alignof(rmj_system_entry), RMJ_ALLOC_PERSISTENT, RMJ_MEM_CORE
    );
    if (!rt->systems) {
        rmj_runtime_destroy(rt);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(rt->systems, 0, sys_bytes);

    for (rmj_u32 p = 0U; p < (rmj_u32)RMJ_SIM_PHASE_COUNT; ++p) {
        rt->phase_order[p] = (rmj_u32*)rmj_alloc_aligned(
            alloc, ord_bytes, _Alignof(rmj_u32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_CORE
        );
        if (!rt->phase_order[p]) {
            rmj_runtime_destroy(rt);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        memset(rt->phase_order[p], 0, ord_bytes);
    }

    rt->last_time_ns = rmj_platform_time_ns();
    *out_rt = rt;
    return RMJ_OK;
}

void rmj_runtime_destroy(rmj_runtime* rt) {
    if (!rt) return;
    const rmj_allocator* alloc = rt->alloc;
    /* Reverse dependency teardown (architecture/07_runtime_lifecycle.md) */
    for (rmj_u32 p = 0U; p < (rmj_u32)RMJ_SIM_PHASE_COUNT; ++p) {
        if (rt->phase_order[p]) {
            rmj_free_aligned(alloc, rt->phase_order[p], sizeof(rmj_u32) * (rmj_usize)rt->max_systems,
                             RMJ_ALLOC_PERSISTENT, RMJ_MEM_CORE);
        }
    }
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

static bool comps_has(const rmj_comp_id* arr, rmj_u32 count, rmj_comp_id cid) {
    for (rmj_u32 i = 0U; i < count; ++i) {
        if (arr[i] == cid) return true;
    }
    return false;
}

rmj_result rmj_runtime_register_system(rmj_runtime* rt, const rmj_system_desc* desc) {
    if (!rt || !desc || desc->struct_size < sizeof(rmj_system_desc) ||
        (!desc->fn && !desc->fn_ex) || (rmj_u32)desc->phase >= (rmj_u32)RMJ_SIM_PHASE_COUNT) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (rt->in_step) return RMJ_ERR_INVALID_STATE;
    if (desc->name) {
        if (strlen(desc->name) >= RMJ_SYS_NAME_CAP) return RMJ_ERR_INVALID_ARG;
        if (desc->name[0]) {
            for (rmj_u32 i = 0U; i < rt->system_count; ++i) {
                if (strcmp(rt->systems[i].name, desc->name) == 0) {
                    return RMJ_ERR_INVALID_STATE;
                }
            }
        }
    }
    if (desc->read_count > RMJ_ECS_MAX_QUERY_COMPS || desc->write_count > RMJ_ECS_MAX_QUERY_COMPS) {
        return RMJ_ERR_INVALID_ARG;
    }
    if ((desc->read_count > 0U && !desc->read_comps) ||
        (desc->write_count > 0U && !desc->write_comps)) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_u32 comp_limit = rt->ecs ? rmj_ecs_component_count(rt->ecs) : 0U;
    for (rmj_u32 i = 0U; i < desc->read_count; ++i) {
        if (desc->read_comps[i] >= comp_limit) return RMJ_ERR_INVALID_ARG;
        if (comps_has(desc->write_comps, desc->write_count, desc->read_comps[i])) {
            return RMJ_ERR_INVALID_ARG; /* self read+write conflict */
        }
    }
    for (rmj_u32 i = 0U; i < desc->write_count; ++i) {
        if (desc->write_comps[i] >= comp_limit) return RMJ_ERR_INVALID_ARG;
        if (comps_has(desc->write_comps + i + 1U, desc->write_count - (i + 1U), desc->write_comps[i])) {
            return RMJ_ERR_INVALID_ARG; /* duplicate write */
        }
    }
    if (rt->system_count >= rt->max_systems) return RMJ_ERR_CAPACITY;

    rmj_u32 idx = rt->system_count;
    rmj_system_entry* e = &rt->systems[idx];
    memset(e, 0, sizeof(*e));
    if (desc->name) {
        rmj_usize nlen = strlen(desc->name);
        memcpy(e->name, desc->name, nlen + 1U);
    }
    e->phase = desc->phase;
    e->priority = desc->priority;
    e->reg_order = rt->next_reg_order++;
    e->fn = desc->fn;
    e->fn_ex = desc->fn_ex;
    e->user_data = desc->user_data;
    e->read_count = desc->read_count;
    e->write_count = desc->write_count;
    if (desc->read_count > 0U) {
        memcpy(e->read_comps, desc->read_comps, sizeof(rmj_comp_id) * (rmj_usize)desc->read_count);
    }
    if (desc->write_count > 0U) {
        memcpy(e->write_comps, desc->write_comps, sizeof(rmj_comp_id) * (rmj_usize)desc->write_count);
    }
    rt->system_count++;

    /* Insert stably into pre-sorted phase array by (priority, reg_order) */
    rmj_u32* order = rt->phase_order[desc->phase];
    rmj_u32 pos = rt->phase_counts[desc->phase]++;
    while (pos > 0U) {
        rmj_u32 prev = order[pos - 1U];
        if (rt->systems[prev].priority < e->priority ||
            (rt->systems[prev].priority == e->priority && rt->systems[prev].reg_order <= e->reg_order)) {
            break;
        }
        order[pos] = prev;
        pos--;
    }
    order[pos] = idx;
    return RMJ_OK;
}

rmj_result rmj_runtime_unregister_system(rmj_runtime* rt, const char* name) {
    if (!rt || !name || !name[0]) return RMJ_ERR_INVALID_ARG;
    if (rt->in_step) return RMJ_ERR_INVALID_STATE;

    rmj_u32 found = rt->system_count;
    for (rmj_u32 i = 0U; i < rt->system_count; ++i) {
        if (strcmp(rt->systems[i].name, name) == 0) {
            found = i;
            break;
        }
    }
    if (found == rt->system_count) return RMJ_ERR_NOT_FOUND;

    for (rmj_u32 i = found + 1U; i < rt->system_count; ++i) {
        rt->systems[i - 1U] = rt->systems[i];
    }
    rt->system_count--;
    memset(&rt->systems[rt->system_count], 0, sizeof(rmj_system_entry));

    /* Rebuild sorted phase_order arrays stably by (priority, reg_order) */
    for (rmj_u32 p = 0U; p < (rmj_u32)RMJ_SIM_PHASE_COUNT; ++p) {
        rt->phase_counts[p] = 0U;
    }
    for (rmj_u32 i = 0U; i < rt->system_count; ++i) {
        rmj_system_entry* e = &rt->systems[i];
        rmj_u32* order = rt->phase_order[e->phase];
        rmj_u32 pos = rt->phase_counts[e->phase]++;
        while (pos > 0U) {
            rmj_u32 prev = order[pos - 1U];
            if (rt->systems[prev].priority < e->priority ||
                (rt->systems[prev].priority == e->priority && rt->systems[prev].reg_order <= e->reg_order)) {
                break;
            }
            order[pos] = prev;
            pos--;
        }
        order[pos] = i;
    }
    return RMJ_OK;
}

rmj_u32 rmj_runtime_system_count(const rmj_runtime* rt) {
    return rt ? rt->system_count : 0U;
}

bool rmj_runtime_systems_conflict(const rmj_runtime* rt, rmj_u32 idx_a, rmj_u32 idx_b) {
    if (!rt || idx_a >= rt->system_count || idx_b >= rt->system_count) return false;
    const rmj_system_entry* a = &rt->systems[idx_a];
    const rmj_system_entry* b = &rt->systems[idx_b];
    for (rmj_u32 i = 0U; i < a->write_count; ++i) {
        rmj_comp_id w = a->write_comps[i];
        if (comps_has(b->write_comps, b->write_count, w) ||
            comps_has(b->read_comps, b->read_count, w)) {
            return true;
        }
    }
    for (rmj_u32 i = 0U; i < b->write_count; ++i) {
        if (comps_has(a->read_comps, a->read_count, b->write_comps[i])) {
            return true;
        }
    }
    return false;
}

rmj_result rmj_runtime_step(rmj_runtime* rt, rmj_f32 dt_override) {
    if (!rt) return RMJ_ERR_INVALID_ARG;
    if (rt->in_step) return RMJ_ERR_INVALID_STATE;
    if (!isfinite(dt_override) || dt_override < 0.0f) return RMJ_ERR_INVALID_ARG;

    rmj_u64 frame_start_ns = rmj_platform_time_ns();
    rmj_f64 dt = 0.0;
    if (dt_override > 0.0f) {
        dt = (rmj_f64)dt_override;
        rt->last_time_ns = frame_start_ns; /* Prevent wall-clock jump if switching back to live dt */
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
    if (!rt->paused) {
        rt->accumulator += dt * (rmj_f64)rt->time_scale;
    }

    rt->in_step = true;
    rmj_result first_err = RMJ_OK;
    rmj_result pr = run_phase_systems(rt, RMJ_SIM_PHASE_INPUT_COMMANDS, (rmj_f32)dt);
    if (!rmj_result_is_ok(pr) && rmj_result_is_ok(first_err)) first_err = pr;

    /* Fixed-timestep simulation loop with bounded catch-up */
    rmj_u64 sim_start_ns = rmj_platform_time_ns();
    rmj_u32 ticks = 0U;
    const rmj_f64 fdt = (rmj_f64)rt->fixed_dt;
    static const rmj_sim_phase sim_phases[] = {
        RMJ_SIM_PHASE_PRE_SIM,
        RMJ_SIM_PHASE_AI_MOVEMENT,
        RMJ_SIM_PHASE_ANIMATION,
        RMJ_SIM_PHASE_PHYSICS,
        RMJ_SIM_PHASE_POST_SIM,
        RMJ_SIM_PHASE_TRANSFORM_SYNC
    };
    while (!rt->should_quit && !rt->paused && rt->accumulator + 1e-9 >= fdt && ticks < rt->max_ticks_per_frame) {
        if (rt->ecs) {
            pr = rmj_ecs_capture_prev_transforms(rt->ecs);
            if (!rmj_result_is_ok(pr) && rmj_result_is_ok(first_err)) first_err = pr;
        }
        for (rmj_usize i = 0U; i < RMJ_ARRAY_COUNT(sim_phases) && !rt->should_quit; ++i) {
            pr = run_phase_systems(rt, sim_phases[i], rt->fixed_dt);
            if (!rmj_result_is_ok(pr) && rmj_result_is_ok(first_err)) first_err = pr;
        }

        rt->accumulator -= fdt;
        if (rt->accumulator < 0.0) rt->accumulator = 0.0;
        ticks++;
        rt->stats.tick_count++;
    }
    if (!rt->should_quit && !rt->paused && rt->accumulator >= fdt) {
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
    if (!rt->should_quit) {
        pr = run_phase_systems(rt, RMJ_SIM_PHASE_SNAPSHOT, alpha);
        if (!rmj_result_is_ok(pr) && rmj_result_is_ok(first_err)) first_err = pr;
    }

    /* Reset frame arena strictly after all frame consumers finish */
    rt->stats.frame_arena_peak = rt->frame_arena.peak;
    rmj_arena_reset(&rt->frame_arena);
    rt->in_step = false;

    rmj_u64 frame_end_ns = rmj_platform_time_ns();
    rt->stats.frame_count++;
    rt->stats.last_frame_ns = (frame_end_ns >= frame_start_ns) ? (frame_end_ns - frame_start_ns) : 0U;
    rt->stats.last_sim_ns = (sim_end_ns >= sim_start_ns) ? (sim_end_ns - sim_start_ns) : 0U;
    return first_err;
}

rmj_result rmj_runtime_step_once(rmj_runtime* rt) {
    if (!rt) return RMJ_ERR_INVALID_ARG;
    if (rt->in_step) return RMJ_ERR_INVALID_STATE;
    static const rmj_sim_phase sim_phases[] = {
        RMJ_SIM_PHASE_PRE_SIM,
        RMJ_SIM_PHASE_AI_MOVEMENT,
        RMJ_SIM_PHASE_ANIMATION,
        RMJ_SIM_PHASE_PHYSICS,
        RMJ_SIM_PHASE_POST_SIM,
        RMJ_SIM_PHASE_TRANSFORM_SYNC
    };
    rt->in_step = true;
    rmj_result first_err = RMJ_OK;
    if (rt->ecs) {
        rmj_result cr = rmj_ecs_capture_prev_transforms(rt->ecs);
        if (!rmj_result_is_ok(cr) && rmj_result_is_ok(first_err)) first_err = cr;
    }
    for (rmj_usize i = 0U; i < RMJ_ARRAY_COUNT(sim_phases) && !rt->should_quit; ++i) {
        rmj_result pr = run_phase_systems(rt, sim_phases[i], rt->fixed_dt);
        if (!rmj_result_is_ok(pr) && rmj_result_is_ok(first_err)) first_err = pr;
    }
    rt->stats.tick_count++;
    if (!rt->should_quit) {
        rmj_result sr = run_phase_systems(rt, RMJ_SIM_PHASE_SNAPSHOT, 1.0f);
        if (!rmj_result_is_ok(sr) && rmj_result_is_ok(first_err)) first_err = sr;
    }
    rt->stats.frame_arena_peak = rt->frame_arena.peak;
    rmj_arena_reset(&rt->frame_arena);
    rt->in_step = false;
    return first_err;
}

void rmj_runtime_set_paused(rmj_runtime* rt, bool paused) {
    if (rt) rt->paused = paused;
}

bool rmj_runtime_is_paused(const rmj_runtime* rt) {
    return rt ? rt->paused : true;
}

rmj_result rmj_runtime_set_time_scale(rmj_runtime* rt, rmj_f32 scale) {
    if (!rt || !isfinite(scale) || scale < 0.0f) return RMJ_ERR_INVALID_ARG;
    rt->time_scale = scale;
    return RMJ_OK;
}

rmj_f32 rmj_runtime_get_time_scale(const rmj_runtime* rt) {
    return rt ? rt->time_scale : 0.0f;
}

rmj_result rmj_runtime_reset_clock(rmj_runtime* rt) {
    if (!rt) return RMJ_ERR_INVALID_ARG;
    if (rt->in_step) return RMJ_ERR_INVALID_STATE;
    rt->accumulator = 0.0;
    rt->stats.accumulator_sec = 0.0;
    rt->stats.last_alpha = 0.0f;
    rt->stats.last_ticks_run = 0U;
    rt->stats.tick_count = 0U;
    rt->last_time_ns = rmj_platform_time_ns();
    return RMJ_OK;
}

void rmj_runtime_request_quit(rmj_runtime* rt) {
    if (rt) rt->should_quit = true;
}

void rmj_runtime_clear_quit(rmj_runtime* rt) {
    if (rt) rt->should_quit = false;
}

bool rmj_runtime_should_quit(const rmj_runtime* rt) {
    return rt ? rt->should_quit : true;
}

bool rmj_runtime_is_in_step(const rmj_runtime* rt) {
    return rt ? rt->in_step : false;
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
