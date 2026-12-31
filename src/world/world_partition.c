#include "ramanuj/world/world_partition.h"
#include "ramanuj/core/log.h"
#include "ramanuj/core/platform.h"

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define RMJ_WORLD_HASH_EMPTY UINT32_MAX
#define RMJ_WORLD_HASH_TOMB  (UINT32_MAX - 1U)

typedef struct rmj_sector_job_ctx {
    rmj_sector_coord  coord;
    rmj_sector_id     id;
    rmj_sector_domain domain;
    const void*       cpu_payload;
    rmj_sector_loader_vtable loader;
    rmj_f64           elapsed_ms;
    _Atomic bool      cancel_flag;
    rmj_result        result;
    void*             out_domain_data;
    rmj_u64           out_cpu_bytes;
    rmj_u64           out_gpu_bytes;
} rmj_sector_job_ctx;

typedef struct rmj_sector_slot {
    bool                active;
    rmj_sector_h        handle;
    rmj_sector_coord    coord;
    rmj_sector_id       id;
    rmj_sector_state    state[RMJ_SECTOR_DOMAIN_COUNT];
    rmj_result          last_error[RMJ_SECTOR_DOMAIN_COUNT];
    rmj_f64             retry_at_sec[RMJ_SECTOR_DOMAIN_COUNT];
    rmj_u32             pin_count[RMJ_SECTOR_DOMAIN_COUNT];
    void*               domain_data[RMJ_SECTOR_DOMAIN_COUNT];
    rmj_job_fence       load_fence[RMJ_SECTOR_DOMAIN_COUNT];
    rmj_sector_job_ctx* job_ctx[RMJ_SECTOR_DOMAIN_COUNT];
    bool                cancel_requested[RMJ_SECTOR_DOMAIN_COUNT];
    bool                evicted_this_tick[RMJ_SECTOR_DOMAIN_COUNT];
    rmj_u64             cpu_bytes;
    rmj_u64             gpu_bytes;
    rmj_u64             reserved_cpu_bytes;
    rmj_u64             reserved_gpu_bytes;
    rmj_f64             last_distance;
    rmj_f64             last_load_ms;
} rmj_sector_slot;

typedef struct rmj_stream_candidate {
    rmj_u32           slot_idx;
    rmj_sector_domain domain;
    rmj_f64           dist;
    rmj_sector_coord  coord;
} rmj_stream_candidate;

struct rmj_world_partition {
    const rmj_allocator*     alloc;
    rmj_job_system*          jobs;
    rmj_f64                  cell_size;
    rmj_u32                  max_sectors;
    rmj_u32                  enabled_domains;
    rmj_f64                  load_radius[RMJ_SECTOR_DOMAIN_COUNT];
    rmj_f64                  unload_radius[RMJ_SECTOR_DOMAIN_COUNT];
    rmj_f64                  lookahead_sec;
    rmj_f64                  max_lookahead_dist;
    rmj_u32                  max_loads_per_tick;
    rmj_u32                  max_unloads_per_tick;
    rmj_u64                  cpu_budget_bytes;
    rmj_u64                  gpu_budget_bytes;
    rmj_f64                  retry_cooldown_sec;
    rmj_f64                  now_sec;
    rmj_f64                  origin_x;
    rmj_f64                  origin_y;
    rmj_f64                  origin_z;
    rmj_sector_loader_vtable loader;
    rmj_sector_estimate_fn   estimate_fn;
    rmj_u64                  est_cpu_bytes_per_sector;
    rmj_u64                  est_gpu_bytes_per_sector;

    rmj_handle_pool          handles;
    rmj_sector_slot*         slots;
    rmj_u64*                 hash_keys;
    rmj_u32*                 hash_vals;
    rmj_u32                  hash_cap;
    rmj_u32                  tomb_count;

    rmj_stream_candidate*    cands;
    rmj_u32                  cands_cap;

    rmj_streaming_anchor     anchors[RMJ_WORLD_MAX_ANCHORS];
    rmj_u32                  anchor_count;

    rmj_world_partition_stats stats;
};

static rmj_u32 next_pow2_u32(rmj_u32 v) {
    if (v <= 8U) return 8U;
    v--;
    v |= v >> 1U;
    v |= v >> 2U;
    v |= v >> 4U;
    v |= v >> 8U;
    v |= v >> 16U;
    return v + 1U;
}

static rmj_u64 hash_u64(rmj_u64 x) {
    x ^= x >> 30U;
    x *= 0xbf58476d1ce4e5b9ULL;
    x ^= x >> 27U;
    x *= 0x94d049bb133111ebULL;
    x ^= x >> 31U;
    return x;
}

static bool is_valid_domain_mask(rmj_u32 mask) {
    return mask != 0U && (mask & ~(rmj_u32)RMJ_SECTOR_MASK_ALL) == 0U;
}

rmj_sector_id rmj_world_sector_id_from_coord(rmj_sector_coord coord) {
    rmj_u64 hi = (rmj_u64)(rmj_u32)coord.x;
    rmj_u64 lo = (rmj_u64)(rmj_u32)coord.z;
    return (rmj_sector_id){ (hi << 32U) | lo };
}

rmj_sector_coord rmj_world_coord_from_sector_id(rmj_sector_id id) {
    rmj_sector_coord c;
    c.x = (rmj_i32)(rmj_u32)(id.value >> 32U);
    c.z = (rmj_i32)(rmj_u32)(id.value & 0xffffffffULL);
    return c;
}

rmj_result rmj_world_coord_from_pos(rmj_f64 cell_size, rmj_f64 x, rmj_f64 z,
                                    rmj_sector_coord* out_coord) {
    if (!out_coord || !isfinite(cell_size) || cell_size <= 0.0 ||
        !isfinite(x) || !isfinite(z)) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_f64 fx = floor(x / cell_size);
    rmj_f64 fz = floor(z / cell_size);
    if (!isfinite(fx) || !isfinite(fz) ||
        fx < (rmj_f64)INT32_MIN || fx > (rmj_f64)INT32_MAX ||
        fz < (rmj_f64)INT32_MIN || fz > (rmj_f64)INT32_MAX) {
        return RMJ_ERR_INVALID_ARG;
    }
    out_coord->x = (rmj_i32)fx;
    out_coord->z = (rmj_i32)fz;
    return RMJ_OK;
}

rmj_result rmj_world_coord_from_pos_origin(rmj_f64 cell_size,
                                            rmj_f64 origin_x, rmj_f64 origin_z,
                                            rmj_f64 local_x, rmj_f64 local_z,
                                            rmj_sector_coord* out_coord) {
    if (!isfinite(origin_x) || !isfinite(origin_z) || !isfinite(local_x) || !isfinite(local_z)) {
        return RMJ_ERR_INVALID_ARG;
    }
    return rmj_world_coord_from_pos(cell_size, local_x + origin_x, local_z + origin_z, out_coord);
}

static rmj_u64 add_sat_u64(rmj_u64 a, rmj_u64 b) {
    return (UINT64_MAX - a < b) ? UINT64_MAX : (a + b);
}

static void recompute_byte_totals(rmj_world_partition* wp) {
    rmj_u64 cpu_u = 0ULL, gpu_u = 0ULL, cpu_r = 0ULL, gpu_r = 0ULL;
    for (rmj_u32 i = 0U; i < wp->max_sectors; ++i) {
        const rmj_sector_slot* s = &wp->slots[i];
        if (!s->active) continue;
        if (s->state[RMJ_SECTOR_DOMAIN_CPU] == RMJ_SECTOR_STATE_READY) cpu_u = add_sat_u64(cpu_u, s->cpu_bytes);
        if (s->state[RMJ_SECTOR_DOMAIN_GPU] == RMJ_SECTOR_STATE_READY) gpu_u = add_sat_u64(gpu_u, s->gpu_bytes);
        if (s->state[RMJ_SECTOR_DOMAIN_CPU] == RMJ_SECTOR_STATE_LOADING) cpu_r = add_sat_u64(cpu_r, s->reserved_cpu_bytes);
        if (s->state[RMJ_SECTOR_DOMAIN_GPU] == RMJ_SECTOR_STATE_LOADING) gpu_r = add_sat_u64(gpu_r, s->reserved_gpu_bytes);
    }
    wp->stats.cpu_bytes_used = cpu_u;
    wp->stats.gpu_bytes_used = gpu_u;
    wp->stats.cpu_bytes_reserved = cpu_r;
    wp->stats.gpu_bytes_reserved = gpu_r;
}

static void update_byte_peaks(rmj_world_partition* wp) {
    rmj_u64 cpu_tot = add_sat_u64(wp->stats.cpu_bytes_used, wp->stats.cpu_bytes_reserved);
    rmj_u64 gpu_tot = add_sat_u64(wp->stats.gpu_bytes_used, wp->stats.gpu_bytes_reserved);
    if (cpu_tot > wp->stats.cpu_bytes_peak) wp->stats.cpu_bytes_peak = cpu_tot;
    if (gpu_tot > wp->stats.gpu_bytes_peak) wp->stats.gpu_bytes_peak = gpu_tot;
}

static rmj_u64 estimate_domain_bytes(const rmj_world_partition* wp, const rmj_sector_slot* s,
                                     rmj_sector_domain d) {
    if (d != RMJ_SECTOR_DOMAIN_CPU && d != RMJ_SECTOR_DOMAIN_GPU) return 0ULL;
    if (wp->estimate_fn) {
        return wp->estimate_fn(s->coord, s->id, d, wp->loader.user_data);
    }
    return (d == RMJ_SECTOR_DOMAIN_CPU) ? wp->est_cpu_bytes_per_sector : wp->est_gpu_bytes_per_sector;
}

static void release_domain_reservation(rmj_world_partition* wp, rmj_sector_slot* s, rmj_sector_domain d) {
    if (d == RMJ_SECTOR_DOMAIN_CPU) {
        bool was_sat = (wp->stats.cpu_bytes_reserved == UINT64_MAX);
        if (wp->stats.cpu_bytes_reserved >= s->reserved_cpu_bytes) {
            wp->stats.cpu_bytes_reserved -= s->reserved_cpu_bytes;
        } else {
            wp->stats.cpu_bytes_reserved = 0ULL;
        }
        s->reserved_cpu_bytes = 0ULL;
        if (was_sat) recompute_byte_totals(wp);
    } else if (d == RMJ_SECTOR_DOMAIN_GPU) {
        bool was_sat = (wp->stats.gpu_bytes_reserved == UINT64_MAX);
        if (wp->stats.gpu_bytes_reserved >= s->reserved_gpu_bytes) {
            wp->stats.gpu_bytes_reserved -= s->reserved_gpu_bytes;
        } else {
            wp->stats.gpu_bytes_reserved = 0ULL;
        }
        s->reserved_gpu_bytes = 0ULL;
        if (was_sat) recompute_byte_totals(wp);
    }
}

static bool domain_budget_allows(rmj_u64 budget, rmj_u64 used, rmj_u64 reserved, rmj_u64 est) {
    if (budget == 0ULL) return true;
    rmj_u64 total = add_sat_u64(used, reserved);
    if (total > budget) return false;
    if (est == 0ULL) return total < budget;
    return est <= (budget - total);
}

static bool hash_find_slot(const rmj_world_partition* wp, rmj_u64 key, rmj_u32* out_slot) {
    rmj_u32 mask = wp->hash_cap - 1U;
    rmj_u32 idx = (rmj_u32)(hash_u64(key) & (rmj_u64)mask);
    for (rmj_u32 probe = 0U; probe < wp->hash_cap; ++probe) {
        rmj_u32 val = wp->hash_vals[idx];
        if (val == RMJ_WORLD_HASH_EMPTY) return false;
        if (val != RMJ_WORLD_HASH_TOMB && wp->hash_keys[idx] == key) {
            if (out_slot) *out_slot = val;
            return true;
        }
        idx = (idx + 1U) & mask;
    }
    return false;
}

static rmj_result hash_insert_slot(rmj_world_partition* wp, rmj_u64 key, rmj_u32 slot_idx) {
    rmj_u32 mask = wp->hash_cap - 1U;
    rmj_u32 idx = (rmj_u32)(hash_u64(key) & (rmj_u64)mask);
    rmj_u32 first_tomb = UINT32_MAX;
    for (rmj_u32 probe = 0U; probe < wp->hash_cap; ++probe) {
        rmj_u32 val = wp->hash_vals[idx];
        if (val == RMJ_WORLD_HASH_EMPTY) {
            rmj_u32 dst = (first_tomb != UINT32_MAX) ? first_tomb : idx;
            wp->hash_keys[dst] = key;
            wp->hash_vals[dst] = slot_idx;
            if (first_tomb != UINT32_MAX && wp->tomb_count > 0U) wp->tomb_count--;
            return RMJ_OK;
        }
        if (val == RMJ_WORLD_HASH_TOMB) {
            if (first_tomb == UINT32_MAX) first_tomb = idx;
        } else if (wp->hash_keys[idx] == key) {
            return RMJ_ERR_INVALID_STATE;
        }
        idx = (idx + 1U) & mask;
    }
    if (first_tomb != UINT32_MAX) {
        wp->hash_keys[first_tomb] = key;
        wp->hash_vals[first_tomb] = slot_idx;
        if (wp->tomb_count > 0U) wp->tomb_count--;
        return RMJ_OK;
    }
    return RMJ_ERR_CAPACITY;
}

static void hash_rebuild(rmj_world_partition* wp) {
    for (rmj_u32 i = 0U; i < wp->hash_cap; ++i) {
        wp->hash_keys[i] = 0ULL;
        wp->hash_vals[i] = RMJ_WORLD_HASH_EMPTY;
    }
    wp->tomb_count = 0U;
    for (rmj_u32 s = 0U; s < wp->max_sectors; ++s) {
        if (!wp->slots[s].active) continue;
        (void)hash_insert_slot(wp, wp->slots[s].id.value, s);
    }
}

static void hash_remove_key(rmj_world_partition* wp, rmj_u64 key) {
    rmj_u32 mask = wp->hash_cap - 1U;
    rmj_u32 idx = (rmj_u32)(hash_u64(key) & (rmj_u64)mask);
    for (rmj_u32 probe = 0U; probe < wp->hash_cap; ++probe) {
        rmj_u32 val = wp->hash_vals[idx];
        if (val == RMJ_WORLD_HASH_EMPTY) return;
        if (val != RMJ_WORLD_HASH_TOMB && wp->hash_keys[idx] == key) {
            wp->hash_vals[idx] = RMJ_WORLD_HASH_TOMB;
            wp->hash_keys[idx] = 0ULL;
            wp->tomb_count++;
            if (wp->tomb_count > wp->hash_cap / 4U) {
                hash_rebuild(wp);
            }
            return;
        }
        idx = (idx + 1U) & mask;
    }
}

static rmj_f64 sector_min_distance(const rmj_world_partition* wp, rmj_sector_coord coord) {
    if (wp->anchor_count == 0U) return INFINITY;
    rmj_f64 min_x = (rmj_f64)coord.x * wp->cell_size;
    rmj_f64 max_x = min_x + wp->cell_size;
    rmj_f64 min_z = (rmj_f64)coord.z * wp->cell_size;
    rmj_f64 max_z = min_z + wp->cell_size;
    rmj_f64 best = INFINITY;

    for (rmj_u32 i = 0U; i < wp->anchor_count; ++i) {
        const rmj_streaming_anchor* a = &wp->anchors[i];
        /* Convert local anchor to f64 world space so rebasing keeps distances exact */
        rmj_f64 px = a->x + wp->origin_x;
        rmj_f64 pz = a->z + wp->origin_z;
        if (wp->lookahead_sec > 0.0) {
            rmj_f64 ox = a->vel_x * wp->lookahead_sec;
            rmj_f64 oz = a->vel_z * wp->lookahead_sec;
            if (!isfinite(ox) || !isfinite(oz)) {
                ox = 0.0;
                oz = 0.0;
            } else {
                rmj_f64 len = hypot(ox, oz);
                if (!isfinite(len) || len <= 0.0) {
                    ox = 0.0;
                    oz = 0.0;
                } else if (len > wp->max_lookahead_dist) {
                    rmj_f64 s = wp->max_lookahead_dist / len;
                    ox *= s;
                    oz *= s;
                }
            }
            px += ox;
            pz += oz;
        }
        rmj_f64 dx = 0.0;
        if (px < min_x) dx = min_x - px;
        else if (px > max_x) dx = px - max_x;
        rmj_f64 dz = 0.0;
        if (pz < min_z) dz = min_z - pz;
        else if (pz > max_z) dz = pz - max_z;
        rmj_f64 d = hypot(dx, dz);
        if (isfinite(d) && d < best) best = d;
    }
    return best;
}

static void sector_job_entry(void* user_data, rmj_u32 worker_index) {
    rmj_sector_job_ctx* ctx = (rmj_sector_job_ctx*)user_data;
    if (atomic_load_explicit(&ctx->cancel_flag, memory_order_acquire)) {
        ctx->result = RMJ_ERR_INVALID_STATE;
        ctx->out_domain_data = NULL;
        ctx->out_cpu_bytes = 0ULL;
        ctx->out_gpu_bytes = 0ULL;
        return;
    }
    rmj_sector_load_request req;
    memset(&req, 0, sizeof(req));
    req.coord = ctx->coord;
    req.id = ctx->id;
    req.domain = ctx->domain;
    req.worker_index = worker_index;
    req.cpu_payload = ctx->cpu_payload;
    req.cancel_flag = &ctx->cancel_flag;

    rmj_u64 t0 = rmj_platform_time_ns();
    rmj_result r = ctx->loader.load_fn(&req, ctx->loader.user_data);
    rmj_u64 t1 = rmj_platform_time_ns();
    ctx->elapsed_ms = (t1 >= t0) ? ((rmj_f64)(t1 - t0) * 1e-6) : 0.0;
    ctx->result = r;
    if (rmj_result_is_ok(r)) {
        ctx->out_domain_data = req.out_domain_data;
        ctx->out_cpu_bytes = (ctx->domain == RMJ_SECTOR_DOMAIN_CPU) ? req.out_cpu_bytes : 0ULL;
        ctx->out_gpu_bytes = (ctx->domain == RMJ_SECTOR_DOMAIN_GPU) ? req.out_gpu_bytes : 0ULL;
    } else {
        ctx->out_domain_data = NULL;
        ctx->out_cpu_bytes = 0ULL;
        ctx->out_gpu_bytes = 0ULL;
    }
}

static void apply_completed_job(rmj_world_partition* wp, rmj_sector_slot* s, rmj_sector_domain d, bool force_discard) {
    rmj_sector_job_ctx* ctx = s->job_ctx[d];
    s->job_ctx[d] = NULL;
    if (wp->stats.in_flight_loads > 0U) wp->stats.in_flight_loads--;
    release_domain_reservation(wp, s, d);
    if (rmj_handle_is_valid(s->load_fence[d].handle)) {
        (void)rmj_job_fence_release(wp->jobs, s->load_fence[d]);
        s->load_fence[d] = RMJ_JOB_FENCE_INVALID;
    }
    if (!ctx) {
        s->state[d] = RMJ_SECTOR_STATE_UNLOADED;
        s->cancel_requested[d] = false;
        return;
    }

    bool discard = force_discard || s->cancel_requested[d];
    s->cancel_requested[d] = false;

    if (discard) {
        if (rmj_result_is_ok(ctx->result) && ctx->out_domain_data && wp->loader.unload_fn) {
            wp->loader.unload_fn(s->coord, s->id, d, ctx->out_domain_data, wp->loader.user_data);
        }
        s->state[d] = RMJ_SECTOR_STATE_UNLOADED;
        s->last_error[d] = RMJ_OK;
        wp->stats.cancelled_loads++;
    } else if (rmj_result_is_ok(ctx->result)) {
        s->last_load_ms = ctx->elapsed_ms;
        wp->stats.total_load_time_ms += ctx->elapsed_ms;
        if (ctx->elapsed_ms > wp->stats.max_load_time_ms) {
            wp->stats.max_load_time_ms = ctx->elapsed_ms;
        }
        s->domain_data[d] = ctx->out_domain_data;
        if (d == RMJ_SECTOR_DOMAIN_CPU) {
            s->cpu_bytes = ctx->out_cpu_bytes;
            wp->stats.cpu_bytes_used = add_sat_u64(wp->stats.cpu_bytes_used, ctx->out_cpu_bytes);
            if (wp->cpu_budget_bytes > 0ULL) {
                if (wp->stats.cpu_bytes_used > wp->cpu_budget_bytes) {
                    wp->stats.budget_overshoots++;
                    RMJ_LOGW("world", "CPU budget overshoot after load (%llu > %llu) sector (%d,%d)",
                             (unsigned long long)wp->stats.cpu_bytes_used,
                             (unsigned long long)wp->cpu_budget_bytes, s->coord.x, s->coord.z);
                } else if (add_sat_u64(wp->stats.cpu_bytes_used, wp->stats.cpu_bytes_reserved) >
                           wp->cpu_budget_bytes) {
                    wp->stats.projected_overshoots++;
                }
            }
        } else if (d == RMJ_SECTOR_DOMAIN_GPU) {
            s->gpu_bytes = ctx->out_gpu_bytes;
            wp->stats.gpu_bytes_used = add_sat_u64(wp->stats.gpu_bytes_used, ctx->out_gpu_bytes);
            if (wp->gpu_budget_bytes > 0ULL) {
                if (wp->stats.gpu_bytes_used > wp->gpu_budget_bytes) {
                    wp->stats.budget_overshoots++;
                    RMJ_LOGW("world", "GPU budget overshoot after load (%llu > %llu) sector (%d,%d)",
                             (unsigned long long)wp->stats.gpu_bytes_used,
                             (unsigned long long)wp->gpu_budget_bytes, s->coord.x, s->coord.z);
                } else if (add_sat_u64(wp->stats.gpu_bytes_used, wp->stats.gpu_bytes_reserved) >
                           wp->gpu_budget_bytes) {
                    wp->stats.projected_overshoots++;
                }
            }
        }
        update_byte_peaks(wp);
        s->state[d] = RMJ_SECTOR_STATE_READY;
        s->last_error[d] = RMJ_OK;
        s->retry_at_sec[d] = 0.0;
        wp->stats.ready_count[d]++;
        wp->stats.total_loads_completed++;
    } else {
        s->state[d] = RMJ_SECTOR_STATE_FAILED;
        s->last_error[d] = ctx->result;
        s->retry_at_sec[d] = wp->now_sec + wp->retry_cooldown_sec;
        wp->stats.failed_count[d]++;
        wp->stats.total_loads_failed++;
    }

    rmj_free_aligned(wp->alloc, ctx, sizeof(*ctx), RMJ_ALLOC_STREAMING, RMJ_MEM_WORLD);
}

static void unload_ready_domain(rmj_world_partition* wp, rmj_sector_slot* s, rmj_sector_domain d) {
    if (s->state[d] != RMJ_SECTOR_STATE_READY) return;
    s->state[d] = RMJ_SECTOR_STATE_UNLOADING;
    if (wp->loader.unload_fn && s->domain_data[d]) {
        wp->loader.unload_fn(s->coord, s->id, d, s->domain_data[d], wp->loader.user_data);
    }
    s->domain_data[d] = NULL;
    if (d == RMJ_SECTOR_DOMAIN_CPU) {
        bool was_sat = (wp->stats.cpu_bytes_used == UINT64_MAX);
        if (wp->stats.cpu_bytes_used >= s->cpu_bytes) wp->stats.cpu_bytes_used -= s->cpu_bytes;
        else wp->stats.cpu_bytes_used = 0ULL;
        s->cpu_bytes = 0ULL;
        if (was_sat) recompute_byte_totals(wp);
    } else if (d == RMJ_SECTOR_DOMAIN_GPU) {
        bool was_sat = (wp->stats.gpu_bytes_used == UINT64_MAX);
        if (wp->stats.gpu_bytes_used >= s->gpu_bytes) wp->stats.gpu_bytes_used -= s->gpu_bytes;
        else wp->stats.gpu_bytes_used = 0ULL;
        s->gpu_bytes = 0ULL;
        if (was_sat) recompute_byte_totals(wp);
    }
    if (wp->stats.ready_count[d] > 0U) wp->stats.ready_count[d]--;
    s->state[d] = RMJ_SECTOR_STATE_UNLOADED;
    s->last_error[d] = RMJ_OK;
    wp->stats.total_unloads_completed++;
}

static bool sector_has_any_pin(const rmj_sector_slot* s) {
    for (rmj_u32 d = 0U; d < RMJ_SECTOR_DOMAIN_COUNT; ++d) {
        if (s->pin_count[d] > 0U) return true;
    }
    return false;
}

static bool cpu_has_live_dependents(const rmj_sector_slot* s) {
    for (rmj_u32 d = RMJ_SECTOR_DOMAIN_PHYSICS; d < RMJ_SECTOR_DOMAIN_COUNT; ++d) {
        if (s->state[d] == RMJ_SECTOR_STATE_READY ||
            s->state[d] == RMJ_SECTOR_STATE_LOADING ||
            s->state[d] == RMJ_SECTOR_STATE_UNLOADING ||
            s->pin_count[d] > 0U) {
            return true;
        }
    }
    return false;
}

static bool can_unload_domain(const rmj_sector_slot* s, rmj_sector_domain d) {
    if (s->state[d] != RMJ_SECTOR_STATE_READY) return false;
    if (s->pin_count[d] > 0U) return false;
    if (d == RMJ_SECTOR_DOMAIN_CPU && cpu_has_live_dependents(s)) return false;
    return true;
}

static bool can_start_load_domain(const rmj_world_partition* wp, const rmj_sector_slot* s, rmj_sector_domain d) {
    if ((wp->enabled_domains & (1U << (rmj_u32)d)) == 0U) return false;
    if (d != RMJ_SECTOR_DOMAIN_CPU && s->state[RMJ_SECTOR_DOMAIN_CPU] != RMJ_SECTOR_STATE_READY) {
        return false;
    }
    if (s->state[d] == RMJ_SECTOR_STATE_UNLOADED) return true;
    if (s->state[d] == RMJ_SECTOR_STATE_FAILED && wp->now_sec >= s->retry_at_sec[d]) return true;
    return false;
}

static int cmp_load_cand(const void* a, const void* b) {
    const rmj_stream_candidate* ca = (const rmj_stream_candidate*)a;
    const rmj_stream_candidate* cb = (const rmj_stream_candidate*)b;
    if (ca->dist < cb->dist) return -1;
    if (ca->dist > cb->dist) return 1;
    if (ca->coord.x != cb->coord.x) return (ca->coord.x < cb->coord.x) ? -1 : 1;
    if (ca->coord.z != cb->coord.z) return (ca->coord.z < cb->coord.z) ? -1 : 1;
    if (ca->domain != cb->domain) return (ca->domain < cb->domain) ? -1 : 1;
    return 0;
}

static int cmp_unload_cand(const void* a, const void* b) {
    const rmj_stream_candidate* ca = (const rmj_stream_candidate*)a;
    const rmj_stream_candidate* cb = (const rmj_stream_candidate*)b;
    /* Unload dependents before CPU, and farthest sectors first */
    bool ca_dep = (ca->domain != RMJ_SECTOR_DOMAIN_CPU);
    bool cb_dep = (cb->domain != RMJ_SECTOR_DOMAIN_CPU);
    if (ca_dep != cb_dep) return ca_dep ? -1 : 1;
    if (ca->dist > cb->dist) return -1;
    if (ca->dist < cb->dist) return 1;
    if (ca->coord.x != cb->coord.x) return (ca->coord.x < cb->coord.x) ? -1 : 1;
    if (ca->coord.z != cb->coord.z) return (ca->coord.z < cb->coord.z) ? -1 : 1;
    if (ca->domain != cb->domain) return (ca->domain > cb->domain) ? -1 : 1;
    return 0;
}

static rmj_result start_domain_load(rmj_world_partition* wp, rmj_sector_slot* s,
                                    rmj_sector_domain d, rmj_u64 est_bytes) {
    rmj_sector_job_ctx* ctx = (rmj_sector_job_ctx*)rmj_alloc_aligned(
        wp->alloc, sizeof(rmj_sector_job_ctx), _Alignof(rmj_sector_job_ctx),
        RMJ_ALLOC_STREAMING, RMJ_MEM_WORLD);
    if (!ctx) return RMJ_ERR_OUT_OF_MEMORY;
    if (s->state[d] == RMJ_SECTOR_STATE_FAILED && wp->stats.failed_count[d] > 0U) {
        wp->stats.failed_count[d]--;
    }
    memset(ctx, 0, sizeof(*ctx));
    ctx->coord = s->coord;
    ctx->id = s->id;
    ctx->domain = d;
    ctx->cpu_payload = (d == RMJ_SECTOR_DOMAIN_CPU) ? NULL : s->domain_data[RMJ_SECTOR_DOMAIN_CPU];
    ctx->loader = wp->loader;
    atomic_init(&ctx->cancel_flag, false);

    if (d == RMJ_SECTOR_DOMAIN_CPU) {
        s->reserved_cpu_bytes = est_bytes;
        wp->stats.cpu_bytes_reserved = add_sat_u64(wp->stats.cpu_bytes_reserved, est_bytes);
    } else if (d == RMJ_SECTOR_DOMAIN_GPU) {
        s->reserved_gpu_bytes = est_bytes;
        wp->stats.gpu_bytes_reserved = add_sat_u64(wp->stats.gpu_bytes_reserved, est_bytes);
    }
    update_byte_peaks(wp);

    s->job_ctx[d] = ctx;
    s->cancel_requested[d] = false;
    s->state[d] = RMJ_SECTOR_STATE_LOADING;
    s->load_fence[d] = RMJ_JOB_FENCE_INVALID;
    wp->stats.in_flight_loads++;
    wp->stats.total_loads_started++;

    if (wp->jobs) {
        rmj_job_fence fence = RMJ_JOB_FENCE_INVALID;
        rmj_result r = rmj_job_fence_create(wp->jobs, &fence);
        if (!rmj_result_is_ok(r)) {
            release_domain_reservation(wp, s, d);
            s->job_ctx[d] = NULL;
            s->state[d] = RMJ_SECTOR_STATE_FAILED;
            s->last_error[d] = r;
            s->retry_at_sec[d] = wp->now_sec + wp->retry_cooldown_sec;
            wp->stats.failed_count[d]++;
            wp->stats.total_loads_failed++;
            if (wp->stats.in_flight_loads > 0U) wp->stats.in_flight_loads--;
            rmj_free_aligned(wp->alloc, ctx, sizeof(*ctx), RMJ_ALLOC_STREAMING, RMJ_MEM_WORLD);
            return r;
        }
        rmj_job_desc jd = RMJ_DESC_INIT(rmj_job_desc);
        jd.fn = sector_job_entry;
        jd.user_data = ctx;
        jd.wait_for = RMJ_JOB_FENCE_INVALID;
        jd.signal_fence = fence;
        jd.cancellable = true;
        r = rmj_job_submit(wp->jobs, &jd);
        if (!rmj_result_is_ok(r)) {
            (void)rmj_job_fence_release(wp->jobs, fence);
            release_domain_reservation(wp, s, d);
            s->job_ctx[d] = NULL;
            s->state[d] = RMJ_SECTOR_STATE_FAILED;
            s->last_error[d] = r;
            s->retry_at_sec[d] = wp->now_sec + wp->retry_cooldown_sec;
            wp->stats.failed_count[d]++;
            wp->stats.total_loads_failed++;
            if (wp->stats.in_flight_loads > 0U) wp->stats.in_flight_loads--;
            rmj_free_aligned(wp->alloc, ctx, sizeof(*ctx), RMJ_ALLOC_STREAMING, RMJ_MEM_WORLD);
            return r;
        }
        s->load_fence[d] = fence;
        return RMJ_OK;
    }

    /* Synchronous fallback (no job system attached) */
    sector_job_entry(ctx, 0U);
    apply_completed_job(wp, s, d, false);
    return RMJ_OK;
}

rmj_result rmj_world_partition_create(const rmj_world_partition_desc* desc,
                                      rmj_world_partition** out_wp) {
    if (!desc || !out_wp || desc->struct_size < sizeof(rmj_world_partition_desc) ||
        !desc->loader.load_fn) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_wp = NULL;

    rmj_f64 cell_size = (desc->cell_size == 0.0) ? 256.0 : desc->cell_size;
    if (!isfinite(cell_size) || cell_size <= 0.0) return RMJ_ERR_INVALID_ARG;
    if (!isfinite(desc->lookahead_sec) || desc->lookahead_sec < 0.0) return RMJ_ERR_INVALID_ARG;
    rmj_f64 max_la = (desc->max_lookahead_dist == 0.0) ? (cell_size * 2.0) : desc->max_lookahead_dist;
    if (!isfinite(max_la) || max_la < 0.0) return RMJ_ERR_INVALID_ARG;
    rmj_f64 retry_cd = (desc->retry_cooldown_sec == 0.0) ? 5.0 : desc->retry_cooldown_sec;
    if (!isfinite(retry_cd) || retry_cd < 0.0) return RMJ_ERR_INVALID_ARG;

    rmj_u32 enabled = desc->enabled_domains ? desc->enabled_domains : (rmj_u32)RMJ_SECTOR_MASK_ALL;
    if (!is_valid_domain_mask(enabled)) return RMJ_ERR_INVALID_ARG;

    rmj_f64 lrad[RMJ_SECTOR_DOMAIN_COUNT];
    rmj_f64 urad[RMJ_SECTOR_DOMAIN_COUNT];
    static const rmj_f64 k_default_load[RMJ_SECTOR_DOMAIN_COUNT] = { 512.0, 384.0, 384.0, 512.0 };
    for (rmj_u32 d = 0U; d < RMJ_SECTOR_DOMAIN_COUNT; ++d) {
        lrad[d] = (desc->load_radius[d] == 0.0) ? k_default_load[d] : desc->load_radius[d];
        urad[d] = (desc->unload_radius[d] == 0.0) ? (lrad[d] + cell_size) : desc->unload_radius[d];
        if (!isfinite(lrad[d]) || lrad[d] < 0.0 || !isfinite(urad[d]) || urad[d] <= lrad[d]) {
            return RMJ_ERR_INVALID_ARG;
        }
    }

    rmj_u32 max_sec = desc->max_sectors ? desc->max_sectors : 1024U;
    if (max_sec > (1U << 20U)) return RMJ_ERR_CAPACITY;
    rmj_u32 hash_cap = next_pow2_u32(max_sec * 2U);

    rmj_u32 cands_cap = max_sec * (rmj_u32)RMJ_SECTOR_DOMAIN_COUNT;
    rmj_usize slots_bytes = 0U, hkeys_bytes = 0U, hvals_bytes = 0U, cands_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)max_sec, sizeof(rmj_sector_slot), &slots_bytes) ||
        !rmj_mul_size_checked((rmj_usize)hash_cap, sizeof(rmj_u64), &hkeys_bytes) ||
        !rmj_mul_size_checked((rmj_usize)hash_cap, sizeof(rmj_u32), &hvals_bytes) ||
        !rmj_mul_size_checked((rmj_usize)cands_cap, sizeof(rmj_stream_candidate), &cands_bytes)) {
        return RMJ_ERR_CAPACITY;
    }

    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_world_partition* wp = (rmj_world_partition*)rmj_alloc_aligned(
        a, sizeof(rmj_world_partition), _Alignof(rmj_world_partition),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
    if (!wp) return RMJ_ERR_OUT_OF_MEMORY;
    memset(wp, 0, sizeof(*wp));
    wp->alloc = a;
    wp->jobs = desc->jobs;
    wp->cell_size = cell_size;
    wp->max_sectors = max_sec;
    wp->enabled_domains = enabled;
    memcpy(wp->load_radius, lrad, sizeof(lrad));
    memcpy(wp->unload_radius, urad, sizeof(urad));
    wp->lookahead_sec = desc->lookahead_sec;
    wp->max_lookahead_dist = max_la;
    wp->max_loads_per_tick = desc->max_loads_per_tick ? desc->max_loads_per_tick : 4U;
    wp->max_unloads_per_tick = desc->max_unloads_per_tick ? desc->max_unloads_per_tick : 8U;
    wp->cpu_budget_bytes = desc->cpu_budget_bytes;
    wp->gpu_budget_bytes = desc->gpu_budget_bytes;
    wp->retry_cooldown_sec = retry_cd;
    wp->loader = desc->loader;
    wp->estimate_fn = desc->estimate_fn;
    wp->est_cpu_bytes_per_sector = desc->est_cpu_bytes_per_sector;
    wp->est_gpu_bytes_per_sector = desc->est_gpu_bytes_per_sector;
    wp->hash_cap = hash_cap;
    wp->cands_cap = cands_cap;

    rmj_handle_pool_desc hpd = RMJ_DESC_INIT(rmj_handle_pool_desc);
    hpd.alloc = a;
    hpd.initial_capacity = max_sec;
    hpd.tag = RMJ_MEM_WORLD;
    rmj_result r = rmj_handle_pool_init(&wp->handles, &hpd);
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(a, wp, sizeof(*wp), RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
        return r;
    }

    wp->slots = (rmj_sector_slot*)rmj_alloc_aligned(
        a, slots_bytes, _Alignof(rmj_sector_slot), RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
    wp->hash_keys = (rmj_u64*)rmj_alloc_aligned(
        a, hkeys_bytes, _Alignof(rmj_u64), RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
    wp->hash_vals = (rmj_u32*)rmj_alloc_aligned(
        a, hvals_bytes, _Alignof(rmj_u32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
    wp->cands = (rmj_stream_candidate*)rmj_alloc_aligned(
        a, cands_bytes, _Alignof(rmj_stream_candidate), RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
    if (!wp->slots || !wp->hash_keys || !wp->hash_vals || !wp->cands) {
        if (wp->slots) rmj_free_aligned(a, wp->slots, slots_bytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
        if (wp->hash_keys) rmj_free_aligned(a, wp->hash_keys, hkeys_bytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
        if (wp->hash_vals) rmj_free_aligned(a, wp->hash_vals, hvals_bytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
        if (wp->cands) rmj_free_aligned(a, wp->cands, cands_bytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
        rmj_handle_pool_destroy(&wp->handles);
        rmj_free_aligned(a, wp, sizeof(*wp), RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(wp->slots, 0, slots_bytes);
    memset(wp->hash_keys, 0, hkeys_bytes);
    for (rmj_u32 i = 0U; i < hash_cap; ++i) wp->hash_vals[i] = RMJ_WORLD_HASH_EMPTY;

    *out_wp = wp;
    return RMJ_OK;
}

void rmj_world_partition_destroy(rmj_world_partition* wp) {
    if (!wp) return;
    /* 1) Cancel all in-flight jobs cooperatively first */
    for (rmj_u32 i = 0U; i < wp->max_sectors; ++i) {
        rmj_sector_slot* s = &wp->slots[i];
        if (!s->active) continue;
        for (rmj_u32 d = 0U; d < RMJ_SECTOR_DOMAIN_COUNT; ++d) {
            if (s->state[d] == RMJ_SECTOR_STATE_LOADING && s->job_ctx[d]) {
                s->cancel_requested[d] = true;
                atomic_store_explicit(&s->job_ctx[d]->cancel_flag, true, memory_order_release);
                if (wp->jobs && rmj_handle_is_valid(s->load_fence[d].handle)) {
                    (void)rmj_job_cancel(wp->jobs, s->load_fence[d]);
                }
            }
        }
    }
    /* 2) Drain/wait every in-flight worker job before touching any domain payloads */
    for (rmj_u32 i = 0U; i < wp->max_sectors; ++i) {
        rmj_sector_slot* s = &wp->slots[i];
        if (!s->active) continue;
        for (rmj_u32 d = 0U; d < RMJ_SECTOR_DOMAIN_COUNT; ++d) {
            if (s->state[d] == RMJ_SECTOR_STATE_LOADING) {
                if (wp->jobs && rmj_handle_is_valid(s->load_fence[d].handle)) {
                    (void)rmj_job_wait(wp->jobs, s->load_fence[d]);
                }
                apply_completed_job(wp, s, (rmj_sector_domain)d, true);
            }
        }
    }
    /* 3) Unload dependent domains (PHYSICS/AI/GPU) before CPU */
    for (rmj_u32 i = 0U; i < wp->max_sectors; ++i) {
        rmj_sector_slot* s = &wp->slots[i];
        if (!s->active) continue;
        for (rmj_u32 d = RMJ_SECTOR_DOMAIN_PHYSICS; d < RMJ_SECTOR_DOMAIN_COUNT; ++d) {
            unload_ready_domain(wp, s, (rmj_sector_domain)d);
        }
        unload_ready_domain(wp, s, RMJ_SECTOR_DOMAIN_CPU);
    }

    const rmj_allocator* a = wp->alloc;
    rmj_free_aligned(a, wp->slots, sizeof(rmj_sector_slot) * (rmj_usize)wp->max_sectors,
                     RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
    rmj_free_aligned(a, wp->hash_keys, sizeof(rmj_u64) * (rmj_usize)wp->hash_cap,
                     RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
    rmj_free_aligned(a, wp->hash_vals, sizeof(rmj_u32) * (rmj_usize)wp->hash_cap,
                     RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
    rmj_free_aligned(a, wp->cands, sizeof(rmj_stream_candidate) * (rmj_usize)wp->cands_cap,
                     RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
    rmj_handle_pool_destroy(&wp->handles);
    rmj_free_aligned(a, wp, sizeof(*wp), RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
}

rmj_result rmj_world_register_sector(rmj_world_partition* wp, rmj_sector_coord coord,
                                     rmj_sector_h* out_handle) {
    if (!wp || !out_handle) return RMJ_ERR_INVALID_ARG;
    *out_handle = RMJ_SECTOR_H_INVALID;
    rmj_sector_id id = rmj_world_sector_id_from_coord(coord);
    if (hash_find_slot(wp, id.value, NULL)) return RMJ_ERR_INVALID_STATE;
    if (rmj_handle_pool_live_count(&wp->handles) >= wp->max_sectors) return RMJ_ERR_CAPACITY;

    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&wp->handles, &h);
    if (!rmj_result_is_ok(r) || h.index >= wp->max_sectors) {
        if (rmj_result_is_ok(r)) (void)rmj_handle_pool_free(&wp->handles, h);
        return rmj_result_is_ok(r) ? RMJ_ERR_CAPACITY : r;
    }
    r = hash_insert_slot(wp, id.value, h.index);
    if (!rmj_result_is_ok(r)) {
        (void)rmj_handle_pool_free(&wp->handles, h);
        return r;
    }

    rmj_sector_slot* s = &wp->slots[h.index];
    memset(s, 0, sizeof(*s));
    s->active = true;
    s->handle.handle = h;
    s->coord = coord;
    s->id = id;
    s->last_distance = sector_min_distance(wp, coord);
    for (rmj_u32 d = 0U; d < RMJ_SECTOR_DOMAIN_COUNT; ++d) {
        s->load_fence[d] = RMJ_JOB_FENCE_INVALID;
    }
    wp->stats.registered_sectors++;
    *out_handle = s->handle;
    return RMJ_OK;
}

rmj_result rmj_world_unregister_sector(rmj_world_partition* wp, rmj_sector_h handle) {
    if (!wp) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&wp->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    rmj_sector_slot* s = &wp->slots[handle.handle.index];
    if (!s->active) return RMJ_ERR_STALE_HANDLE;
    if (sector_has_any_pin(s)) return RMJ_ERR_INVALID_STATE;
    for (rmj_u32 d = 0U; d < RMJ_SECTOR_DOMAIN_COUNT; ++d) {
        if (s->state[d] == RMJ_SECTOR_STATE_READY ||
            s->state[d] == RMJ_SECTOR_STATE_LOADING ||
            s->state[d] == RMJ_SECTOR_STATE_UNLOADING) {
            return RMJ_ERR_INVALID_STATE;
        }
    }
    for (rmj_u32 d = 0U; d < RMJ_SECTOR_DOMAIN_COUNT; ++d) {
        if (s->state[d] == RMJ_SECTOR_STATE_FAILED && wp->stats.failed_count[d] > 0U) {
            wp->stats.failed_count[d]--;
        }
    }
    hash_remove_key(wp, s->id.value);
    memset(s, 0, sizeof(*s));
    if (wp->stats.registered_sectors > 0U) wp->stats.registered_sectors--;
    return rmj_handle_pool_free(&wp->handles, handle.handle);
}

bool rmj_world_find_sector(const rmj_world_partition* wp, rmj_sector_coord coord,
                           rmj_sector_h* out_handle) {
    if (!wp) return false;
    rmj_sector_id id = rmj_world_sector_id_from_coord(coord);
    rmj_u32 slot_idx = 0U;
    if (!hash_find_slot(wp, id.value, &slot_idx)) return false;
    if (slot_idx >= wp->max_sectors || !wp->slots[slot_idx].active) return false;
    if (out_handle) *out_handle = wp->slots[slot_idx].handle;
    return true;
}

rmj_result rmj_world_set_anchors(rmj_world_partition* wp,
                                 const rmj_streaming_anchor* anchors,
                                 rmj_u32 count) {
    if (!wp || count > RMJ_WORLD_MAX_ANCHORS || (count > 0U && !anchors)) {
        return RMJ_ERR_INVALID_ARG;
    }
    for (rmj_u32 i = 0U; i < count; ++i) {
        if (!isfinite(anchors[i].x) || !isfinite(anchors[i].z) ||
            !isfinite(anchors[i].vel_x) || !isfinite(anchors[i].vel_z)) {
            return RMJ_ERR_INVALID_ARG;
        }
    }
    if (count > 0U) memcpy(wp->anchors, anchors, sizeof(rmj_streaming_anchor) * (rmj_usize)count);
    wp->anchor_count = count;
    return RMJ_OK;
}

void rmj_world_get_origin(const rmj_world_partition* wp,
                          rmj_f64* out_ox, rmj_f64* out_oy, rmj_f64* out_oz) {
    if (!wp) {
        if (out_ox) *out_ox = 0.0;
        if (out_oy) *out_oy = 0.0;
        if (out_oz) *out_oz = 0.0;
        return;
    }
    if (out_ox) *out_ox = wp->origin_x;
    if (out_oy) *out_oy = wp->origin_y;
    if (out_oz) *out_oz = wp->origin_z;
}

bool rmj_world_can_rebase_origin(const rmj_world_partition* wp,
                                 rmj_f64 dx, rmj_f64 dy, rmj_f64 dz) {
    if (!wp || !isfinite(dx) || !isfinite(dy) || !isfinite(dz)) {
        return false;
    }
    if (!isfinite(wp->origin_x + dx) || !isfinite(wp->origin_y + dy) || !isfinite(wp->origin_z + dz)) {
        return false;
    }
    for (rmj_u32 i = 0U; i < wp->anchor_count; ++i) {
        if (!isfinite(wp->anchors[i].x - dx) || !isfinite(wp->anchors[i].z - dz)) {
            return false;
        }
    }
    return true;
}

rmj_result rmj_world_rebase_origin(rmj_world_partition* wp,
                                   rmj_f64 dx, rmj_f64 dy, rmj_f64 dz) {
    if (!rmj_world_can_rebase_origin(wp, dx, dy, dz)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (dx == 0.0 && dy == 0.0 && dz == 0.0) return RMJ_OK;
    wp->origin_x += dx;
    wp->origin_y += dy;
    wp->origin_z += dz;
    for (rmj_u32 i = 0U; i < wp->anchor_count; ++i) {
        wp->anchors[i].x -= dx;
        wp->anchors[i].z -= dz;
    }
    for (rmj_u32 i = 0U; i < wp->max_sectors; ++i) {
        if (wp->slots[i].active) {
            wp->slots[i].last_distance = sector_min_distance(wp, wp->slots[i].coord);
        }
    }
    wp->stats.origin_rebase_count++;
    return RMJ_OK;
}

rmj_result rmj_world_sector_local_origin(const rmj_world_partition* wp,
                                         rmj_sector_coord coord,
                                         rmj_f64* out_lx, rmj_f64* out_ly, rmj_f64* out_lz) {
    if (!wp || !out_lx || !out_ly || !out_lz) return RMJ_ERR_INVALID_ARG;
    rmj_f64 wx = (rmj_f64)coord.x * wp->cell_size;
    rmj_f64 wz = (rmj_f64)coord.z * wp->cell_size;
    rmj_f64 lx = wx - wp->origin_x;
    rmj_f64 ly = -wp->origin_y;
    rmj_f64 lz = wz - wp->origin_z;
    if (!isfinite(lx) || !isfinite(ly) || !isfinite(lz)) return RMJ_ERR_INVALID_ARG;
    *out_lx = lx;
    *out_ly = ly;
    *out_lz = lz;
    return RMJ_OK;
}

bool rmj_world_check_rebase(const rmj_world_partition* wp,
                            rmj_f64 local_x, rmj_f64 local_y, rmj_f64 local_z,
                            rmj_f64 threshold,
                            rmj_f64* out_dx, rmj_f64* out_dy, rmj_f64* out_dz) {
    if (!wp || !isfinite(local_x) || !isfinite(local_y) || !isfinite(local_z) ||
        !isfinite(threshold) || threshold <= 0.0) {
        return false;
    }
    rmj_f64 d = hypot(hypot(local_x, local_y), local_z);
    if (!isfinite(d) || d <= threshold) return false;
    /* Use trunc() so snapping always moves strictly toward origin (no oscillation on negatives) */
    rmj_f64 dx = trunc(local_x / wp->cell_size) * wp->cell_size;
    rmj_f64 dy = local_y;
    rmj_f64 dz = trunc(local_z / wp->cell_size) * wp->cell_size;
    if (!isfinite(dx)) dx = local_x;
    if (!isfinite(dz)) dz = local_z;
    if (dx == 0.0 && dz == 0.0) {
        dx = local_x;
        dz = local_z;
    }
    if (out_dx) *out_dx = dx;
    if (out_dy) *out_dy = dy;
    if (out_dz) *out_dz = dz;
    return true;
}

rmj_result rmj_world_sector_pin(rmj_world_partition* wp, rmj_sector_h handle, rmj_u32 domain_mask) {
    if (!wp || !is_valid_domain_mask(domain_mask)) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&wp->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    rmj_sector_slot* s = &wp->slots[handle.handle.index];
    if (!s->active) return RMJ_ERR_STALE_HANDLE;

    /* Pre-check all masked domains before mutating so overflow never leaves partial pins */
    for (rmj_u32 d = 0U; d < RMJ_SECTOR_DOMAIN_COUNT; ++d) {
        if ((domain_mask & (1U << d)) != 0U && s->pin_count[d] == UINT32_MAX) {
            return RMJ_ERR_CAPACITY;
        }
    }
    bool was_pinned = sector_has_any_pin(s);
    for (rmj_u32 d = 0U; d < RMJ_SECTOR_DOMAIN_COUNT; ++d) {
        if ((domain_mask & (1U << d)) != 0U) s->pin_count[d]++;
    }
    if (!was_pinned) wp->stats.pinned_sectors++;
    return RMJ_OK;
}

rmj_result rmj_world_sector_unpin(rmj_world_partition* wp, rmj_sector_h handle, rmj_u32 domain_mask) {
    if (!wp || !is_valid_domain_mask(domain_mask)) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&wp->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    rmj_sector_slot* s = &wp->slots[handle.handle.index];
    if (!s->active) return RMJ_ERR_STALE_HANDLE;

    for (rmj_u32 d = 0U; d < RMJ_SECTOR_DOMAIN_COUNT; ++d) {
        if ((domain_mask & (1U << d)) != 0U && s->pin_count[d] == 0U) {
            return RMJ_ERR_INVALID_STATE;
        }
    }
    for (rmj_u32 d = 0U; d < RMJ_SECTOR_DOMAIN_COUNT; ++d) {
        if ((domain_mask & (1U << d)) != 0U) s->pin_count[d]--;
    }
    if (!sector_has_any_pin(s) && wp->stats.pinned_sectors > 0U) {
        wp->stats.pinned_sectors--;
    }
    return RMJ_OK;
}

rmj_result rmj_world_sector_retry_failed(rmj_world_partition* wp, rmj_sector_h handle, rmj_u32 domain_mask) {
    if (!wp || !is_valid_domain_mask(domain_mask)) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&wp->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    rmj_sector_slot* s = &wp->slots[handle.handle.index];
    if (!s->active) return RMJ_ERR_STALE_HANDLE;
    for (rmj_u32 d = 0U; d < RMJ_SECTOR_DOMAIN_COUNT; ++d) {
        if ((domain_mask & (1U << d)) != 0U && s->state[d] == RMJ_SECTOR_STATE_FAILED) {
            s->retry_at_sec[d] = wp->now_sec;
        }
    }
    return RMJ_OK;
}

static bool can_evict_cpu_sector(const rmj_sector_slot* s) {
    if (s->cpu_bytes == 0ULL || s->state[RMJ_SECTOR_DOMAIN_CPU] != RMJ_SECTOR_STATE_READY ||
        s->pin_count[RMJ_SECTOR_DOMAIN_CPU] > 0U) {
        return false;
    }
    for (rmj_u32 dep = RMJ_SECTOR_DOMAIN_PHYSICS; dep < RMJ_SECTOR_DOMAIN_COUNT; ++dep) {
        if (s->pin_count[dep] > 0U ||
            s->state[dep] == RMJ_SECTOR_STATE_LOADING ||
            s->state[dep] == RMJ_SECTOR_STATE_UNLOADING) {
            return false;
        }
    }
    return true;
}

rmj_result rmj_world_partition_tick(rmj_world_partition* wp, rmj_f64 dt_sec) {
    if (!wp || !isfinite(dt_sec) || dt_sec < 0.0 || !isfinite(wp->now_sec + dt_sec)) {
        return RMJ_ERR_INVALID_ARG;
    }
    wp->now_sec += dt_sec;

    /* Step 1: Poll completed async jobs, clear per-tick eviction flags, update distances */
    for (rmj_u32 i = 0U; i < wp->max_sectors; ++i) {
        rmj_sector_slot* s = &wp->slots[i];
        if (!s->active) continue;
        memset(s->evicted_this_tick, 0, sizeof(s->evicted_this_tick));
        s->last_distance = sector_min_distance(wp, s->coord);
        for (rmj_u32 d = 0U; d < RMJ_SECTOR_DOMAIN_COUNT; ++d) {
            if (s->state[d] == RMJ_SECTOR_STATE_LOADING && wp->jobs &&
                rmj_handle_is_valid(s->load_fence[d].handle) &&
                rmj_job_fence_is_done(wp->jobs, s->load_fence[d])) {
                apply_completed_job(wp, s, (rmj_sector_domain)d, false);
            }
        }
    }

    /* Step 2: Cooperatively cancel in-flight loads outside unload_radius */
    for (rmj_u32 i = 0U; i < wp->max_sectors; ++i) {
        rmj_sector_slot* s = &wp->slots[i];
        if (!s->active) continue;
        for (rmj_u32 d = 0U; d < RMJ_SECTOR_DOMAIN_COUNT; ++d) {
            if (s->state[d] != RMJ_SECTOR_STATE_LOADING) continue;
            if (s->pin_count[d] > 0U) continue;
            if (d == RMJ_SECTOR_DOMAIN_CPU && cpu_has_live_dependents(s)) continue;
            if (s->last_distance > wp->unload_radius[d] && !s->cancel_requested[d]) {
                s->cancel_requested[d] = true;
                if (s->job_ctx[d]) {
                    atomic_store_explicit(&s->job_ctx[d]->cancel_flag, true, memory_order_release);
                }
                if (wp->jobs && rmj_handle_is_valid(s->load_fence[d].handle)) {
                    (void)rmj_job_cancel(wp->jobs, s->load_fence[d]);
                }
            }
        }
    }

    rmj_stream_candidate* cands = wp->cands;

    /* Step 3: Collect and execute unloads outside unload_radius (dependents before CPU, farthest first) */
    rmj_u32 ucount = 0U;
    for (rmj_u32 i = 0U; i < wp->max_sectors; ++i) {
        rmj_sector_slot* s = &wp->slots[i];
        if (!s->active) continue;
        for (rmj_u32 d = 0U; d < RMJ_SECTOR_DOMAIN_COUNT; ++d) {
            if (s->state[d] != RMJ_SECTOR_STATE_READY) continue;
            if (s->last_distance <= wp->unload_radius[d]) continue;
            bool pinned_block = (s->pin_count[d] > 0U);
            if (!pinned_block && d == RMJ_SECTOR_DOMAIN_CPU) {
                for (rmj_u32 dep = RMJ_SECTOR_DOMAIN_PHYSICS; dep < RMJ_SECTOR_DOMAIN_COUNT; ++dep) {
                    if (s->pin_count[dep] > 0U) { pinned_block = true; break; }
                }
            }
            if (pinned_block) {
                wp->stats.evictions_blocked_by_pin++;
                continue;
            }
            cands[ucount++] = (rmj_stream_candidate){ i, (rmj_sector_domain)d, s->last_distance, s->coord };
        }
    }
    if (ucount > 1U) qsort(cands, (size_t)ucount, sizeof(*cands), cmp_unload_cand);
    rmj_u32 unloads_done = 0U;
    for (rmj_u32 k = 0U; k < ucount && unloads_done < wp->max_unloads_per_tick; ++k) {
        rmj_sector_slot* s = &wp->slots[cands[k].slot_idx];
        if (can_unload_domain(s, cands[k].domain)) {
            unload_ready_domain(wp, s, cands[k].domain);
            unloads_done++;
        }
    }

    /* Step 3b: Memory budget eviction accounting for used + in-flight reserved bytes */
    bool hot_cpu_waiting = false;
    bool hot_gpu_waiting = false;
    rmj_u64 hot_cpu_est = UINT64_MAX;
    rmj_u64 hot_gpu_est = UINT64_MAX;
    if (wp->cpu_budget_bytes > 0ULL) {
        for (rmj_u32 i = 0U; i < wp->max_sectors; ++i) {
            const rmj_sector_slot* s = &wp->slots[i];
            if (s->active && s->last_distance <= wp->load_radius[RMJ_SECTOR_DOMAIN_CPU] &&
                can_start_load_domain(wp, s, RMJ_SECTOR_DOMAIN_CPU)) {
                rmj_u64 est = estimate_domain_bytes(wp, s, RMJ_SECTOR_DOMAIN_CPU);
                if (!domain_budget_allows(wp->cpu_budget_bytes, wp->stats.cpu_bytes_used,
                                          wp->stats.cpu_bytes_reserved, est) &&
                    est <= wp->cpu_budget_bytes) {
                    hot_cpu_waiting = true;
                    if (est < hot_cpu_est) hot_cpu_est = est;
                }
            }
        }
    }
    if (wp->gpu_budget_bytes > 0ULL) {
        for (rmj_u32 i = 0U; i < wp->max_sectors; ++i) {
            const rmj_sector_slot* s = &wp->slots[i];
            if (s->active && s->last_distance <= wp->load_radius[RMJ_SECTOR_DOMAIN_GPU] &&
                can_start_load_domain(wp, s, RMJ_SECTOR_DOMAIN_GPU)) {
                rmj_u64 est = estimate_domain_bytes(wp, s, RMJ_SECTOR_DOMAIN_GPU);
                if (!domain_budget_allows(wp->gpu_budget_bytes, wp->stats.gpu_bytes_used,
                                          wp->stats.gpu_bytes_reserved, est) &&
                    est <= wp->gpu_budget_bytes) {
                    hot_gpu_waiting = true;
                    if (est < hot_gpu_est) hot_gpu_est = est;
                }
            }
        }
    }
    rmj_u64 cpu_total = add_sat_u64(wp->stats.cpu_bytes_used, wp->stats.cpu_bytes_reserved);
    rmj_u64 gpu_total = add_sat_u64(wp->stats.gpu_bytes_used, wp->stats.gpu_bytes_reserved);
    bool evict_cpu = (wp->cpu_budget_bytes > 0ULL) &&
                     (cpu_total > wp->cpu_budget_bytes || hot_cpu_waiting);
    bool evict_gpu = (wp->gpu_budget_bytes > 0ULL) &&
                     (gpu_total > wp->gpu_budget_bytes || hot_gpu_waiting);
    if (evict_cpu || evict_gpu) {
        rmj_u32 ecount = 0U;
        for (rmj_u32 i = 0U; i < wp->max_sectors; ++i) {
            rmj_sector_slot* s = &wp->slots[i];
            if (!s->active) continue;
            bool cpu_cand = evict_cpu && (s->last_distance > wp->load_radius[RMJ_SECTOR_DOMAIN_CPU]) &&
                            can_evict_cpu_sector(s);
            bool gpu_cand = evict_gpu && (s->last_distance > wp->load_radius[RMJ_SECTOR_DOMAIN_GPU]) &&
                            s->gpu_bytes > 0ULL && can_unload_domain(s, RMJ_SECTOR_DOMAIN_GPU);
            if (gpu_cand) {
                cands[ecount++] = (rmj_stream_candidate){ i, RMJ_SECTOR_DOMAIN_GPU, s->last_distance, s->coord };
            }
            if (cpu_cand) {
                /* All dependents are guaranteed unpinned and idle; enqueue them before CPU */
                for (rmj_u32 dep = RMJ_SECTOR_DOMAIN_PHYSICS; dep < RMJ_SECTOR_DOMAIN_COUNT; ++dep) {
                    if (dep == RMJ_SECTOR_DOMAIN_GPU && gpu_cand) continue;
                    if (can_unload_domain(s, (rmj_sector_domain)dep)) {
                        cands[ecount++] = (rmj_stream_candidate){ i, (rmj_sector_domain)dep, s->last_distance, s->coord };
                    }
                }
                cands[ecount++] = (rmj_stream_candidate){ i, RMJ_SECTOR_DOMAIN_CPU, s->last_distance, s->coord };
            }
        }
        if (ecount > 1U) qsort(cands, (size_t)ecount, sizeof(*cands), cmp_unload_cand);
        for (rmj_u32 k = 0U; k < ecount && unloads_done < wp->max_unloads_per_tick; ++k) {
            rmj_sector_domain d = cands[k].domain;
            cpu_total = add_sat_u64(wp->stats.cpu_bytes_used, wp->stats.cpu_bytes_reserved);
            gpu_total = add_sat_u64(wp->stats.gpu_bytes_used, wp->stats.gpu_bytes_reserved);
            bool need_gpu = (wp->gpu_budget_bytes > 0ULL) &&
                            (gpu_total > wp->gpu_budget_bytes ||
                             (hot_gpu_waiting && !domain_budget_allows(wp->gpu_budget_bytes,
                                                                       wp->stats.gpu_bytes_used,
                                                                       wp->stats.gpu_bytes_reserved,
                                                                       hot_gpu_est)));
            bool need_cpu = (wp->cpu_budget_bytes > 0ULL) &&
                            (cpu_total > wp->cpu_budget_bytes ||
                             (hot_cpu_waiting && !domain_budget_allows(wp->cpu_budget_bytes,
                                                                       wp->stats.cpu_bytes_used,
                                                                       wp->stats.cpu_bytes_reserved,
                                                                       hot_cpu_est)));
            if (!need_gpu && !need_cpu) break;
            rmj_sector_slot* s = &wp->slots[cands[k].slot_idx];
            if (can_unload_domain(s, d)) {
                rmj_u64 freed = (d == RMJ_SECTOR_DOMAIN_CPU) ? s->cpu_bytes
                              : (d == RMJ_SECTOR_DOMAIN_GPU) ? s->gpu_bytes : 0ULL;
                unload_ready_domain(wp, s, d);
                s->evicted_this_tick[d] = true;
                if (freed > 0ULL) wp->stats.budget_evictions++;
                unloads_done++;
            }
        }
    }

    /* Step 4: Collect and start highest-priority loads inside load_radius */
    rmj_u32 lcount = 0U;
    for (rmj_u32 i = 0U; i < wp->max_sectors; ++i) {
        rmj_sector_slot* s = &wp->slots[i];
        if (!s->active) continue;
        for (rmj_u32 d = 0U; d < RMJ_SECTOR_DOMAIN_COUNT; ++d) {
            if (s->evicted_this_tick[d]) continue;
            if (s->last_distance > wp->load_radius[d]) continue;
            if (!can_start_load_domain(wp, s, (rmj_sector_domain)d)) continue;
            cands[lcount++] = (rmj_stream_candidate){ i, (rmj_sector_domain)d, s->last_distance, s->coord };
        }
    }
    if (lcount > 1U) qsort(cands, (size_t)lcount, sizeof(*cands), cmp_load_cand);

    rmj_u32 loads_started = 0U;
    rmj_result first_err = RMJ_OK;
    for (rmj_u32 k = 0U; k < lcount && loads_started < wp->max_loads_per_tick; ++k) {
        rmj_sector_domain d = cands[k].domain;
        rmj_sector_slot* s = &wp->slots[cands[k].slot_idx];
        rmj_u64 est_bytes = estimate_domain_bytes(wp, s, d);
        if (d == RMJ_SECTOR_DOMAIN_CPU &&
            !domain_budget_allows(wp->cpu_budget_bytes, wp->stats.cpu_bytes_used,
                                  wp->stats.cpu_bytes_reserved, est_bytes)) {
            wp->stats.budget_deferred_loads++;
            continue;
        }
        if (d == RMJ_SECTOR_DOMAIN_GPU &&
            !domain_budget_allows(wp->gpu_budget_bytes, wp->stats.gpu_bytes_used,
                                  wp->stats.gpu_bytes_reserved, est_bytes)) {
            wp->stats.budget_deferred_loads++;
            continue;
        }
        rmj_result lr = start_domain_load(wp, s, d, est_bytes);
        if (!rmj_result_is_ok(lr)) {
            if (rmj_result_is_ok(first_err)) first_err = lr;
            continue;
        }
        loads_started++;
    }

    return first_err;
}

bool rmj_world_sector_is_ready(const rmj_world_partition* wp, rmj_sector_h handle, rmj_u32 domain_mask) {
    if (!wp || !is_valid_domain_mask(domain_mask)) return false;
    if (!rmj_result_is_ok(rmj_handle_pool_validate(&wp->handles, handle.handle))) return false;
    const rmj_sector_slot* s = &wp->slots[handle.handle.index];
    if (!s->active) return false;
    for (rmj_u32 d = 0U; d < RMJ_SECTOR_DOMAIN_COUNT; ++d) {
        if ((domain_mask & (1U << d)) != 0U && s->state[d] != RMJ_SECTOR_STATE_READY) {
            return false;
        }
    }
    return true;
}

rmj_result rmj_world_sector_get_info(const rmj_world_partition* wp, rmj_sector_h handle,
                                     rmj_sector_info* out_info) {
    if (!wp || !out_info) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&wp->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    const rmj_sector_slot* s = &wp->slots[handle.handle.index];
    if (!s->active) return RMJ_ERR_STALE_HANDLE;

    out_info->handle = s->handle;
    out_info->coord = s->coord;
    out_info->id = s->id;
    memcpy(out_info->state, s->state, sizeof(s->state));
    memcpy(out_info->last_error, s->last_error, sizeof(s->last_error));
    memcpy(out_info->pin_count, s->pin_count, sizeof(s->pin_count));
    out_info->cpu_bytes = s->cpu_bytes;
    out_info->gpu_bytes = s->gpu_bytes;
    out_info->reserved_cpu_bytes = s->reserved_cpu_bytes;
    out_info->reserved_gpu_bytes = s->reserved_gpu_bytes;
    out_info->last_distance = s->last_distance;
    out_info->last_load_ms = s->last_load_ms;
    return RMJ_OK;
}

void* rmj_world_sector_get_domain_data(const rmj_world_partition* wp, rmj_sector_h handle,
                                       rmj_sector_domain domain) {
    if (!wp || (rmj_u32)domain >= RMJ_SECTOR_DOMAIN_COUNT) return NULL;
    if (!rmj_result_is_ok(rmj_handle_pool_validate(&wp->handles, handle.handle))) return NULL;
    const rmj_sector_slot* s = &wp->slots[handle.handle.index];
    if (!s->active || s->state[domain] != RMJ_SECTOR_STATE_READY) return NULL;
    return s->domain_data[domain];
}

void rmj_world_get_stats(const rmj_world_partition* wp, rmj_world_partition_stats* out_stats) {
    if (!out_stats) return;
    if (!wp) { memset(out_stats, 0, sizeof(*out_stats)); return; }
    *out_stats = wp->stats;
}

rmj_u32 rmj_world_copy_sectors(const rmj_world_partition* wp, rmj_sector_info* out_infos,
                               rmj_u32 capacity) {
    if (!wp || !out_infos || capacity == 0U) return 0U;
    rmj_u32 n = 0U;
    for (rmj_u32 i = 0U; i < wp->max_sectors && n < capacity; ++i) {
        const rmj_sector_slot* s = &wp->slots[i];
        if (!s->active) continue;
        rmj_sector_info* dst = &out_infos[n++];
        dst->handle = s->handle;
        dst->coord = s->coord;
        dst->id = s->id;
        memcpy(dst->state, s->state, sizeof(s->state));
        memcpy(dst->last_error, s->last_error, sizeof(s->last_error));
        memcpy(dst->pin_count, s->pin_count, sizeof(s->pin_count));
        dst->cpu_bytes = s->cpu_bytes;
        dst->gpu_bytes = s->gpu_bytes;
        dst->reserved_cpu_bytes = s->reserved_cpu_bytes;
        dst->reserved_gpu_bytes = s->reserved_gpu_bytes;
        dst->last_distance = s->last_distance;
        dst->last_load_ms = s->last_load_ms;
    }
    return n;
}
