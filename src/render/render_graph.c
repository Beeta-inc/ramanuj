#include "ramanuj/render/render_graph.h"

#include <string.h>

#define RMJ_RG_NAME_CAP   64U
#define RMJ_RG_MAX_RES    256U
#define RMJ_RG_MAX_PASSES 128U
#define RMJ_RG_MAX_ACCESS 32U

typedef struct rmj_rg_access {
    rmj_u32 res_idx;
    rmj_u32 usage;
    bool    is_write;
} rmj_rg_access;

typedef struct rmj_rg_resource {
    rmj_rg_res_kind kind;
    char name[RMJ_RG_NAME_CAP];
    bool is_imported;
    bool is_output;
    bool is_depth;
    rmj_u32 width;
    rmj_u32 height;
    rmj_u32 format_id;
    rmj_usize size;
    rmj_u32 writer_pass; /* last declared writer pass index during build */
    rmj_u32 last_usage;
    rmj_u32 last_order;
    rmj_u32 first_order;
    bool    alive;
} rmj_rg_resource;

typedef struct rmj_rg_pass {
    char name[RMJ_RG_NAME_CAP];
    rmj_rg_exec_fn exec_fn;
    void* user_data;
    rmj_rg_access accesses[RMJ_RG_MAX_ACCESS];
    rmj_u32 access_count;
    rmj_u32 deps[RMJ_RG_MAX_PASSES];
    rmj_u32 dep_count;
    bool pinned;
    bool alive;
    rmj_rg_queue_kind queue;
} rmj_rg_pass;

struct rmj_rg_graph {
    const rmj_allocator* alloc;
    rmj_rg_resource resources[RMJ_RG_MAX_RES];
    rmj_u32 res_count;
    rmj_rg_pass passes[RMJ_RG_MAX_PASSES];
    rmj_u32 pass_count;

    rmj_u32 exec_order[RMJ_RG_MAX_PASSES];
    rmj_u32 exec_count;

    rmj_rg_barrier* barriers;
    rmj_u32 barrier_count;
    rmj_u32 barrier_cap;

    bool compiled;
    rmj_rg_stats stats;
};

static void copy_name(char dst[RMJ_RG_NAME_CAP], const char* src) {
    if (!src) { dst[0] = '\0'; return; }
    rmj_usize n = strlen(src);
    if (n >= RMJ_RG_NAME_CAP) n = RMJ_RG_NAME_CAP - 1U;
    memcpy(dst, src, n);
    dst[n] = '\0';
}

rmj_result rmj_rg_create(const rmj_allocator* alloc, rmj_rg_graph** out_graph) {
    if (!out_graph) return RMJ_ERR_INVALID_ARG;
    *out_graph = NULL;
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_rg_graph* g = (rmj_rg_graph*)rmj_alloc_aligned(a, sizeof(rmj_rg_graph), _Alignof(rmj_rg_graph),
                                                       RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    if (!g) return RMJ_ERR_OUT_OF_MEMORY;
    memset(g, 0, sizeof(*g));
    g->alloc = a;
    *out_graph = g;
    return RMJ_OK;
}

void rmj_rg_destroy(rmj_rg_graph* g) {
    if (!g) return;
    if (g->barriers && g->barrier_cap > 0U) {
        rmj_free_aligned(g->alloc, g->barriers, sizeof(rmj_rg_barrier) * (rmj_usize)g->barrier_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    }
    rmj_free_aligned(g->alloc, g, sizeof(*g), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
}

void rmj_rg_reset(rmj_rg_graph* g) {
    if (!g) return;
    g->res_count = 0U;
    g->pass_count = 0U;
    g->exec_count = 0U;
    g->barrier_count = 0U;
    g->compiled = false;
    memset(&g->stats, 0, sizeof(g->stats));
}

rmj_result rmj_rg_add_image(rmj_rg_graph* g, const rmj_rg_image_desc* desc, rmj_rg_res_h* out_res) {
    if (!g || !desc || !out_res) return RMJ_ERR_INVALID_ARG;
    *out_res = RMJ_RG_RES_INVALID;
    if (g->res_count >= RMJ_RG_MAX_RES) return RMJ_ERR_CAPACITY;
    rmj_u32 id = g->res_count++;
    rmj_rg_resource* r = &g->resources[id];
    memset(r, 0, sizeof(*r));
    r->kind = RMJ_RG_RES_IMAGE;
    copy_name(r->name, desc->name);
    r->is_imported = desc->is_imported;
    r->is_depth = desc->is_depth;
    r->width = desc->width;
    r->height = desc->height;
    r->format_id = desc->format_id;
    r->writer_pass = RMJ_RG_INVALID_INDEX;
    r->first_order = RMJ_RG_INVALID_INDEX;
    g->compiled = false;
    out_res->index = id;
    return RMJ_OK;
}

rmj_result rmj_rg_add_buffer(rmj_rg_graph* g, const rmj_rg_buffer_desc* desc, rmj_rg_res_h* out_res) {
    if (!g || !desc || !out_res) return RMJ_ERR_INVALID_ARG;
    *out_res = RMJ_RG_RES_INVALID;
    if (g->res_count >= RMJ_RG_MAX_RES) return RMJ_ERR_CAPACITY;
    rmj_u32 id = g->res_count++;
    rmj_rg_resource* r = &g->resources[id];
    memset(r, 0, sizeof(*r));
    r->kind = RMJ_RG_RES_BUFFER;
    copy_name(r->name, desc->name);
    r->is_imported = desc->is_imported;
    r->size = desc->size;
    r->writer_pass = RMJ_RG_INVALID_INDEX;
    r->first_order = RMJ_RG_INVALID_INDEX;
    g->compiled = false;
    out_res->index = id;
    return RMJ_OK;
}

rmj_result rmj_rg_add_pass(rmj_rg_graph* g, const char* name, rmj_rg_exec_fn exec_fn,
                           void* user_data, rmj_rg_pass_h* out_pass) {
    if (!g || !out_pass) return RMJ_ERR_INVALID_ARG;
    *out_pass = RMJ_RG_PASS_INVALID;
    if (g->pass_count >= RMJ_RG_MAX_PASSES) return RMJ_ERR_CAPACITY;
    rmj_u32 id = g->pass_count++;
    rmj_rg_pass* p = &g->passes[id];
    memset(p, 0, sizeof(*p));
    copy_name(p->name, name);
    p->exec_fn = exec_fn;
    p->user_data = user_data;
    g->compiled = false;
    out_pass->index = id;
    return RMJ_OK;
}

static rmj_result add_access(rmj_rg_graph* g, rmj_rg_pass_h pass, rmj_rg_res_h res, rmj_u32 usage, bool is_write) {
    if (!g || pass.index >= g->pass_count || res.index >= g->res_count) return RMJ_ERR_INVALID_ARG;
    rmj_rg_pass* p = &g->passes[pass.index];
    if (p->access_count >= RMJ_RG_MAX_ACCESS) return RMJ_ERR_CAPACITY;
    p->accesses[p->access_count++] = (rmj_rg_access){ res.index, usage, is_write };
    g->compiled = false;
    return RMJ_OK;
}

rmj_result rmj_rg_pass_read(rmj_rg_graph* g, rmj_rg_pass_h pass, rmj_rg_res_h res, rmj_u32 usage) {
    return add_access(g, pass, res, usage, false);
}

rmj_result rmj_rg_pass_write(rmj_rg_graph* g, rmj_rg_pass_h pass, rmj_rg_res_h res, rmj_u32 usage) {
    return add_access(g, pass, res, usage, true);
}

rmj_result rmj_rg_mark_output(rmj_rg_graph* g, rmj_rg_res_h res) {
    if (!g || res.index >= g->res_count) return RMJ_ERR_INVALID_ARG;
    g->resources[res.index].is_output = true;
    g->compiled = false;
    return RMJ_OK;
}

rmj_result rmj_rg_pin_pass(rmj_rg_graph* g, rmj_rg_pass_h pass) {
    if (!g || pass.index >= g->pass_count) return RMJ_ERR_INVALID_ARG;
    g->passes[pass.index].pinned = true;
    g->compiled = false;
    return RMJ_OK;
}

static void add_dep_unique(rmj_rg_pass* consumer, rmj_u32 producer_idx) {
    for (rmj_u32 i = 0U; i < consumer->dep_count; ++i) {
        if (consumer->deps[i] == producer_idx) return;
    }
    if (consumer->dep_count < RMJ_RG_MAX_PASSES) {
        consumer->deps[consumer->dep_count++] = producer_idx;
    }
}

rmj_result rmj_rg_compile(rmj_rg_graph* g) {
    if (!g) return RMJ_ERR_INVALID_ARG;
    g->exec_count = 0U;
    g->barrier_count = 0U;
    g->compiled = false;

    for (rmj_u32 r = 0U; r < g->res_count; ++r) {
        g->resources[r].writer_pass = RMJ_RG_INVALID_INDEX;
        g->resources[r].last_usage = RMJ_RG_USAGE_NONE;
        g->resources[r].last_order = 0U;
        g->resources[r].first_order = RMJ_RG_INVALID_INDEX;
        g->resources[r].alive = false;
    }
    for (rmj_u32 p = 0U; p < g->pass_count; ++p) {
        g->passes[p].dep_count = 0U;
        g->passes[p].alive = g->passes[p].pinned;
    }

    /* 1a. Count writers per resource to support both out-of-order single-writer & multi-writer hazards */
    rmj_u32 writer_counts[RMJ_RG_MAX_RES];
    rmj_u32 single_writer[RMJ_RG_MAX_RES];
    memset(writer_counts, 0, sizeof(writer_counts));
    for (rmj_u32 r = 0U; r < g->res_count; ++r) single_writer[r] = RMJ_RG_INVALID_INDEX;

    for (rmj_u32 p = 0U; p < g->pass_count; ++p) {
        const rmj_rg_pass* pass = &g->passes[p];
        for (rmj_u32 a = 0U; a < pass->access_count; ++a) {
            rmj_rg_access ac = pass->accesses[a];
            if (!ac.is_write) continue;
            rmj_rg_resource* res = &g->resources[ac.res_idx];
            if (single_writer[ac.res_idx] != p) {
                writer_counts[ac.res_idx]++;
                single_writer[ac.res_idx] = p;
            }
            if (res->is_output) g->passes[p].alive = true;
        }
    }

    /* 1b. Wire exact producer-consumer dependencies:
     *  - Single-writer resources: order-independent (all readers wait on the unique writer).
     *  - Multi-writer resources: declaration-order RAW, WAR, and WAW hazard edges (no 8-reader drop cap).
     */
    rmj_usize lr_bytes = (rmj_usize)RMJ_RG_MAX_RES * (rmj_usize)RMJ_RG_MAX_PASSES;
    rmj_u8* reader_flags = (rmj_u8*)rmj_alloc_aligned(
        g->alloc, lr_bytes, 1U, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
    if (!reader_flags) return RMJ_ERR_OUT_OF_MEMORY;
    memset(reader_flags, 0, lr_bytes);

    for (rmj_u32 p = 0U; p < g->pass_count; ++p) {
        rmj_rg_pass* pass = &g->passes[p];
        /* Reject same-pass read+write self-cycle */
        for (rmj_u32 a = 0U; a < pass->access_count; ++a) {
            if (!pass->accesses[a].is_write) continue;
            for (rmj_u32 b = 0U; b < pass->access_count; ++b) {
                if (!pass->accesses[b].is_write && pass->accesses[b].res_idx == pass->accesses[a].res_idx) {
                    rmj_free_aligned(g->alloc, reader_flags, lr_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
                    return RMJ_ERR_INVALID_ARG;
                }
            }
        }
        for (rmj_u32 a = 0U; a < pass->access_count; ++a) {
            rmj_rg_access ac = pass->accesses[a];
            rmj_u32 ri = ac.res_idx;
            rmj_rg_resource* res = &g->resources[ri];
            if (writer_counts[ri] == 1U && !res->is_imported) {
                if (!ac.is_write && single_writer[ri] != p) {
                    add_dep_unique(pass, single_writer[ri]);
                }
                continue;
            }
            /* Multi-writer (or imported) logical order: RAW / WAW / WAR */
            rmj_u8* rrow = reader_flags + (rmj_usize)ri * (rmj_usize)RMJ_RG_MAX_PASSES;
            if (!ac.is_write) {
                if (res->writer_pass != RMJ_RG_INVALID_INDEX && res->writer_pass != p) {
                    add_dep_unique(pass, res->writer_pass);
                }
                rrow[p] = 1U;
            } else {
                if (res->writer_pass != RMJ_RG_INVALID_INDEX && res->writer_pass != p) {
                    add_dep_unique(pass, res->writer_pass);
                }
                for (rmj_u32 rp = 0U; rp < p; ++rp) {
                    if (rrow[rp]) add_dep_unique(pass, rp);
                }
                memset(rrow, 0, (rmj_usize)g->pass_count);
                res->writer_pass = p;
            }
        }
    }
    rmj_free_aligned(g->alloc, reader_flags, lr_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);

    /* 2. Backward liveness propagation for dead-pass culling */
    bool changed = true;
    while (changed) {
        changed = false;
        for (rmj_u32 p = 0U; p < g->pass_count; ++p) {
            if (!g->passes[p].alive) continue;
            for (rmj_u32 d = 0U; d < g->passes[p].dep_count; ++d) {
                rmj_u32 dep = g->passes[p].deps[d];
                if (!g->passes[dep].alive) {
                    g->passes[dep].alive = true;
                    changed = true;
                }
            }
        }
    }

    /* 3. Kahn's topological sort over live passes (detects cycles cleanly) */
    rmj_u32 in_deg[RMJ_RG_MAX_PASSES];
    memset(in_deg, 0, sizeof(in_deg));
    rmj_u32 live_total = 0U;
    for (rmj_u32 p = 0U; p < g->pass_count; ++p) {
        if (!g->passes[p].alive) continue;
        live_total++;
        for (rmj_u32 d = 0U; d < g->passes[p].dep_count; ++d) {
            if (g->passes[g->passes[p].deps[d]].alive) in_deg[p]++;
        }
    }

    rmj_u32 queue[RMJ_RG_MAX_PASSES];
    rmj_u32 qh = 0U, qt = 0U;
    for (rmj_u32 p = 0U; p < g->pass_count; ++p) {
        if (g->passes[p].alive && in_deg[p] == 0U) queue[qt++] = p;
    }

    while (qh < qt) {
        rmj_u32 cur = queue[qh++];
        g->exec_order[g->exec_count++] = cur;
        for (rmj_u32 p = 0U; p < g->pass_count; ++p) {
            if (!g->passes[p].alive) continue;
            for (rmj_u32 d = 0U; d < g->passes[p].dep_count; ++d) {
                if (g->passes[p].deps[d] == cur) {
                    if (--in_deg[p] == 0U) queue[qt++] = p;
                }
            }
        }
    }
    if (g->exec_count != live_total) {
        g->exec_count = 0U;
        g->barrier_count = 0U;
        g->compiled = false;
        memset(&g->stats, 0, sizeof(g->stats));
        return RMJ_ERR_INVALID_ARG; /* Cycle detected in render graph */
    }

    /* 4. Emit automatic resource transition & WAW barriers (growable, zero silent drops) */
    rmj_u32 max_needed_barriers = 0U;
    for (rmj_u32 order = 0U; order < g->exec_count; ++order) {
        max_needed_barriers += g->passes[g->exec_order[order]].access_count;
    }
    if (max_needed_barriers > g->barrier_cap) {
        rmj_u32 ncap = max_needed_barriers;
        rmj_usize ob = (rmj_usize)g->barrier_cap * sizeof(rmj_rg_barrier);
        rmj_usize nb = (rmj_usize)ncap * sizeof(rmj_rg_barrier);
        rmj_rg_barrier* nb_ptr = (rmj_rg_barrier*)rmj_realloc_aligned(
            g->alloc, g->barriers, ob, nb, _Alignof(rmj_rg_barrier),
            RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
        if (!nb_ptr) {
            g->exec_count = 0U;
            g->barrier_count = 0U;
            g->compiled = false;
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        g->barriers = nb_ptr;
        g->barrier_cap = ncap;
    }

    for (rmj_u32 order = 0U; order < g->exec_count; ++order) {
        const rmj_rg_pass* pass = &g->passes[g->exec_order[order]];
        for (rmj_u32 a = 0U; a < pass->access_count; ++a) {
            rmj_rg_access ac = pass->accesses[a];
            rmj_rg_resource* res = &g->resources[ac.res_idx];
            rmj_u32 prev_order = res->alive ? res->last_order : order;
            bool need_barrier = (res->last_usage != ac.usage) || (res->alive && ac.is_write);
            if (!res->alive) {
                res->alive = true;
                res->first_order = order;
            }
            if (need_barrier) {
                g->barriers[g->barrier_count++] = (rmj_rg_barrier){
                    .resource = { ac.res_idx },
                    .before_usage = res->last_usage,
                    .after_usage = ac.usage,
                    .before_pass_order = (res->last_usage == RMJ_RG_USAGE_NONE) ? order : prev_order,
                    .after_pass_order = order
                };
                res->last_usage = ac.usage;
            }
            res->last_order = order;
        }
    }

    g->stats.total_passes = g->pass_count;
    g->stats.executed_passes = g->exec_count;
    g->stats.culled_passes = g->pass_count - g->exec_count;
    g->stats.total_resources = g->res_count;
    g->stats.barrier_count = g->barrier_count;
    g->compiled = true;
    return RMJ_OK;
}

rmj_result rmj_rg_execute(const rmj_rg_graph* g, void* cmd_ctx) {
    if (!g || !g->compiled) return RMJ_ERR_INVALID_STATE;
    for (rmj_u32 i = 0U; i < g->exec_count; ++i) {
        rmj_u32 pi = g->exec_order[i];
        const rmj_rg_pass* pass = &g->passes[pi];
        if (pass->exec_fn) {
            pass->exec_fn(pi, cmd_ctx, pass->user_data);
        }
    }
    return RMJ_OK;
}

rmj_u32 rmj_rg_get_order(const rmj_rg_graph* g, rmj_rg_pass_h* out_passes, rmj_u32 max_out) {
    if (!g || !g->compiled) return 0U;
    if (out_passes && max_out > 0U) {
        rmj_u32 take = g->exec_count < max_out ? g->exec_count : max_out;
        for (rmj_u32 i = 0U; i < take; ++i) out_passes[i].index = g->exec_order[i];
    }
    return g->exec_count;
}

rmj_u32 rmj_rg_get_barriers(const rmj_rg_graph* g, const rmj_rg_barrier** out_barriers) {
    if (!g || !g->compiled || !out_barriers) return 0U;
    *out_barriers = g->barriers;
    return g->barrier_count;
}

bool rmj_rg_get_lifetime(const rmj_rg_graph* g, rmj_rg_res_h res, rmj_rg_lifetime* out_lt) {
    if (!g || !g->compiled || !out_lt || res.index >= g->res_count) return false;
    const rmj_rg_resource* r = &g->resources[res.index];
    out_lt->resource = res;
    out_lt->alive = r->alive;
    out_lt->is_transient = !r->is_imported && !r->is_output;
    out_lt->first_order = r->first_order;
    out_lt->last_order = r->last_order;
    return r->alive;
}

rmj_result rmj_rg_pass_set_queue(rmj_rg_graph* g, rmj_rg_pass_h pass, rmj_rg_queue_kind queue) {
    if (!g || pass.index >= g->pass_count) return RMJ_ERR_INVALID_ARG;
    g->passes[pass.index].queue = queue;
    return RMJ_OK;
}

rmj_rg_queue_kind rmj_rg_pass_get_queue(const rmj_rg_graph* g, rmj_rg_pass_h pass) {
    if (!g || pass.index >= g->pass_count) return RMJ_RG_QUEUE_GRAPHICS;
    return g->passes[pass.index].queue;
}

rmj_rg_res_kind rmj_rg_res_kind_of(const rmj_rg_graph* g, rmj_rg_res_h res) {
    if (!g || res.index >= g->res_count) return RMJ_RG_RES_BUFFER;
    return g->resources[res.index].kind;
}

const char* rmj_rg_pass_name(const rmj_rg_graph* g, rmj_rg_pass_h pass) {
    if (!g || pass.index >= g->pass_count) return "";
    return g->passes[pass.index].name;
}

void rmj_rg_get_stats(const rmj_rg_graph* g, rmj_rg_stats* out_stats) {
    if (!out_stats) return;
    if (!g) { memset(out_stats, 0, sizeof(*out_stats)); return; }
    *out_stats = g->stats;
}
