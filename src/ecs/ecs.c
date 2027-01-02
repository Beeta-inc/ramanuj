#include "ecs_internal.h"
#include "ramanuj/ecs/transform.h"

#include <string.h>

#define RMJ_ECS_SPARSE_NONE UINT32_MAX
#define RMJ_ECS_NAME_CAP 64U

typedef struct rmj_comp_pool {
    char name[RMJ_ECS_NAME_CAP];
    rmj_usize elem_size;
    rmj_usize elem_align;
    rmj_usize stride;
    rmj_u64 reflect_type_id;
    rmj_comp_destroy_fn on_destroy;
    void* user_data;

    rmj_u32* sparse;
    rmj_u32 sparse_cap;

    rmj_entity* dense_entities;
    rmj_u8* dense_data;
    rmj_u32 dense_count;
    rmj_u32 dense_cap;
} rmj_comp_pool;

struct rmj_ecs_world {
    const rmj_allocator* alloc;
    rmj_handle_pool entities;
    rmj_comp_pool* pools;
    rmj_u32 pool_count;
    rmj_u32 max_pools;
    rmj_u32 query_depth;
    rmj_u32 destroy_depth;
    bool world_destroying;
};

typedef enum rmj_ecs_cmd_kind {
    RMJ_CMD_DESTROY_ENTITY = 0,
    RMJ_CMD_ADD_COMP,
    RMJ_CMD_REMOVE_COMP
} rmj_ecs_cmd_kind;

typedef struct rmj_ecs_cmd_rec {
    rmj_ecs_cmd_kind kind;
    rmj_entity entity;
    rmj_comp_id comp;
    rmj_usize data_offset;
    rmj_usize data_size;
} rmj_ecs_cmd_rec;

struct rmj_ecs_cmd_buf {
    const rmj_allocator* alloc;
    rmj_ecs_cmd_rec* cmds;
    rmj_u32 cmd_count;
    rmj_u32 cmd_cap;
    rmj_u8* payload;
    rmj_usize payload_used;
    rmj_usize payload_cap;
};

static bool comp_valid(const rmj_ecs_world* w, rmj_comp_id comp) {
    return w && comp < w->pool_count;
}

static rmj_result pool_ensure_sparse(rmj_ecs_world* w, rmj_comp_pool* p, rmj_u32 index) {
    if (index < p->sparse_cap) return RMJ_OK;
    rmj_u32 new_cap = p->sparse_cap ? p->sparse_cap : 64U;
    while (new_cap <= index) {
        if (new_cap > UINT32_MAX / 2U) {
            if (index == UINT32_MAX) return RMJ_ERR_CAPACITY;
            new_cap = index + 1U;
            break;
        }
        new_cap *= 2U;
    }
    rmj_usize old_bytes = 0U, new_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)p->sparse_cap, sizeof(rmj_u32), &old_bytes) ||
        !rmj_mul_size_checked((rmj_usize)new_cap, sizeof(rmj_u32), &new_bytes)) {
        return RMJ_ERR_CAPACITY;
    }
    rmj_u32* ns = (rmj_u32*)rmj_alloc_aligned(w->alloc, new_bytes, _Alignof(rmj_u32),
                                              RMJ_ALLOC_PERSISTENT, RMJ_MEM_ECS);
    if (!ns) return RMJ_ERR_OUT_OF_MEMORY;
    if (p->sparse_cap > 0U) {
        memcpy(ns, p->sparse, old_bytes);
        rmj_free_aligned(w->alloc, p->sparse, old_bytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ECS);
    }
    for (rmj_u32 i = p->sparse_cap; i < new_cap; ++i) {
        ns[i] = RMJ_ECS_SPARSE_NONE;
    }
    p->sparse = ns;
    p->sparse_cap = new_cap;
    return RMJ_OK;
}

static rmj_result pool_ensure_dense(rmj_ecs_world* w, rmj_comp_pool* p, rmj_u32 need) {
    if (need <= p->dense_cap) return RMJ_OK;
    rmj_u32 new_cap = p->dense_cap ? p->dense_cap : 64U;
    while (new_cap < need) {
        if (new_cap > UINT32_MAX / 2U) {
            new_cap = need;
            break;
        }
        new_cap *= 2U;
    }
    rmj_usize old_ent_bytes = 0U, new_ent_bytes = 0U;
    rmj_usize old_data_bytes = 0U, new_data_bytes = 0U;
    rmj_usize live_data_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)p->dense_cap, sizeof(rmj_entity), &old_ent_bytes) ||
        !rmj_mul_size_checked((rmj_usize)new_cap, sizeof(rmj_entity), &new_ent_bytes) ||
        !rmj_mul_size_checked((rmj_usize)p->dense_cap, p->stride, &old_data_bytes) ||
        !rmj_mul_size_checked((rmj_usize)new_cap, p->stride, &new_data_bytes) ||
        !rmj_mul_size_checked((rmj_usize)p->dense_count, p->stride, &live_data_bytes)) {
        return RMJ_ERR_CAPACITY;
    }
    rmj_entity* ne = (rmj_entity*)rmj_alloc_aligned(w->alloc, new_ent_bytes, _Alignof(rmj_entity),
                                                    RMJ_ALLOC_PERSISTENT, RMJ_MEM_ECS);
    rmj_u8* nd = NULL;
    if (p->stride > 0U) {
        nd = (rmj_u8*)rmj_alloc_aligned(w->alloc, new_data_bytes, p->elem_align,
                                        RMJ_ALLOC_PERSISTENT, RMJ_MEM_ECS);
    }
    if (!ne || (p->stride > 0U && !nd)) {
        if (ne) rmj_free_aligned(w->alloc, ne, new_ent_bytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ECS);
        if (nd) rmj_free_aligned(w->alloc, nd, new_data_bytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ECS);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    if (p->dense_cap > 0U) {
        memcpy(ne, p->dense_entities, old_ent_bytes);
        rmj_free_aligned(w->alloc, p->dense_entities, old_ent_bytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ECS);
        if (p->stride > 0U) {
            if (live_data_bytes > 0U) memcpy(nd, p->dense_data, live_data_bytes);
            rmj_free_aligned(w->alloc, p->dense_data, old_data_bytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ECS);
        }
    }
    p->dense_entities = ne;
    p->dense_data = nd;
    p->dense_cap = new_cap;
    return RMJ_OK;
}

static void pool_destroy(rmj_ecs_world* w, rmj_comp_pool* p) {
    if (p->on_destroy) {
        w->destroy_depth++;
        for (rmj_u32 i = 0U; i < p->dense_count; ++i) {
            void* ptr = (p->stride > 0U) ? (void*)(p->dense_data + (rmj_usize)i * p->stride) : NULL;
            p->on_destroy(ptr, p->dense_entities[i], p->user_data);
        }
        w->destroy_depth--;
    }
    if (p->sparse) {
        rmj_free_aligned(w->alloc, p->sparse, sizeof(rmj_u32) * (rmj_usize)p->sparse_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ECS);
    }
    if (p->dense_entities) {
        rmj_free_aligned(w->alloc, p->dense_entities, sizeof(rmj_entity) * (rmj_usize)p->dense_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ECS);
    }
    if (p->dense_data) {
        rmj_free_aligned(w->alloc, p->dense_data, p->stride * (rmj_usize)p->dense_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ECS);
    }
    memset(p, 0, sizeof(*p));
}

rmj_result rmj_ecs_world_create(const rmj_ecs_world_desc* desc, rmj_ecs_world** out_world) {
    if (!desc || !out_world || desc->struct_size < sizeof(rmj_ecs_world_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_world = NULL;
    const rmj_allocator* alloc = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_u32 max_pools = desc->max_components ? desc->max_components : 64U;
    rmj_usize pools_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)max_pools, sizeof(rmj_comp_pool), &pools_bytes)) {
        return RMJ_ERR_CAPACITY;
    }

    rmj_ecs_world* w = (rmj_ecs_world*)rmj_alloc_aligned(
        alloc, sizeof(rmj_ecs_world), _Alignof(rmj_ecs_world), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ECS
    );
    if (!w) return RMJ_ERR_OUT_OF_MEMORY;
    memset(w, 0, sizeof(*w));
    w->alloc = alloc;
    w->max_pools = max_pools;

    rmj_handle_pool_desc hpd = RMJ_DESC_INIT(rmj_handle_pool_desc);
    hpd.alloc = alloc;
    hpd.initial_capacity = desc->initial_entities ? desc->initial_entities : 256U;
    hpd.tag = RMJ_MEM_ECS;
    rmj_result r = rmj_handle_pool_init(&w->entities, &hpd);
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(alloc, w, sizeof(*w), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ECS);
        return r;
    }

    w->pools = (rmj_comp_pool*)rmj_alloc_aligned(
        alloc, pools_bytes, _Alignof(rmj_comp_pool), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ECS
    );
    if (!w->pools) {
        rmj_handle_pool_destroy(&w->entities);
        rmj_free_aligned(alloc, w, sizeof(*w), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ECS);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(w->pools, 0, pools_bytes);
    *out_world = w;
    return RMJ_OK;
}

void rmj_ecs_world_destroy(rmj_ecs_world* w) {
    if (!w) return;
    w->world_destroying = true;
    const rmj_allocator* alloc = w->alloc;
    if (w->pools) {
        for (rmj_u32 i = 0U; i < w->pool_count; ++i) {
            pool_destroy(w, &w->pools[i]);
        }
        rmj_free_aligned(alloc, w->pools, sizeof(rmj_comp_pool) * (rmj_usize)w->max_pools,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ECS);
    }
    rmj_handle_pool_destroy(&w->entities);
    rmj_free_aligned(alloc, w, sizeof(*w), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ECS);
}

bool rmj_ecs_world_is_destroying(const rmj_ecs_world* w) {
    return w ? w->world_destroying : false;
}

const rmj_allocator* rmj_ecs_world_allocator(const rmj_ecs_world* w) {
    return (w && w->alloc) ? w->alloc : rmj_memory_default_allocator();
}

rmj_result rmj_ecs_register_component(rmj_ecs_world* w, const rmj_comp_desc* desc, rmj_comp_id* out_id) {
    if (!w || !desc || !out_id || desc->struct_size < sizeof(rmj_comp_desc) || !desc->name || !desc->name[0]) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_id = RMJ_COMP_INVALID;
    if (w->query_depth > 0U || w->destroy_depth > 0U) return RMJ_ERR_INVALID_STATE;
    rmj_usize name_len = strlen(desc->name);
    if (name_len >= RMJ_ECS_NAME_CAP) return RMJ_ERR_INVALID_ARG;
    if (rmj_ecs_find_component(w, desc->name) != RMJ_COMP_INVALID) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (w->pool_count >= w->max_pools) return RMJ_ERR_CAPACITY;

    rmj_usize align = desc->alignment ? desc->alignment : 16U;
    if (!RMJ_IS_POW2(align) || align > SIZE_MAX / 2U) return RMJ_ERR_INVALID_ARG;
    if (align < sizeof(void*)) align = sizeof(void*);
    if (desc->size > 0U && desc->size > SIZE_MAX - (align - 1U)) return RMJ_ERR_CAPACITY;

    rmj_comp_id id = w->pool_count++;
    rmj_comp_pool* p = &w->pools[id];
    memset(p, 0, sizeof(*p));
    memcpy(p->name, desc->name, name_len + 1U);
    p->elem_size = desc->size;
    p->elem_align = align;
    p->stride = (desc->size > 0U) ? (rmj_usize)RMJ_ALIGN_UP(desc->size, align) : 0U;
    p->reflect_type_id = desc->reflect_type_id;
    p->on_destroy = desc->on_destroy;
    p->user_data = desc->user_data;
    *out_id = id;
    return RMJ_OK;
}

rmj_comp_id rmj_ecs_find_component(const rmj_ecs_world* w, const char* name) {
    if (!w || !name || !name[0]) return RMJ_COMP_INVALID;
    for (rmj_u32 i = 0U; i < w->pool_count; ++i) {
        if (strcmp(w->pools[i].name, name) == 0) return i;
    }
    return RMJ_COMP_INVALID;
}

rmj_u32 rmj_ecs_component_count(const rmj_ecs_world* w) {
    return w ? w->pool_count : 0U;
}

const char* rmj_ecs_component_name(const rmj_ecs_world* w, rmj_comp_id comp) {
    return comp_valid(w, comp) ? w->pools[comp].name : NULL;
}

rmj_usize rmj_ecs_component_size(const rmj_ecs_world* w, rmj_comp_id comp) {
    return comp_valid(w, comp) ? w->pools[comp].elem_size : 0U;
}

rmj_u64 rmj_ecs_component_reflect_type(const rmj_ecs_world* w, rmj_comp_id comp) {
    return comp_valid(w, comp) ? w->pools[comp].reflect_type_id : 0ULL;
}

rmj_result rmj_ecs_entity_create(rmj_ecs_world* w, rmj_entity* out_entity) {
    if (!w || !out_entity) return RMJ_ERR_INVALID_ARG;
    *out_entity = RMJ_ENTITY_INVALID;
    if (w->query_depth > 0U || w->destroy_depth > 0U) return RMJ_ERR_INVALID_STATE;
    return rmj_handle_pool_alloc(&w->entities, &out_entity->handle);
}

static rmj_result pool_remove_internal(rmj_ecs_world* w, rmj_comp_pool* p, rmj_entity entity, bool invoke_hook) {
    if (entity.handle.index >= p->sparse_cap) return RMJ_ERR_NOT_FOUND;
    rmj_u32 di = p->sparse[entity.handle.index];
    if (di == RMJ_ECS_SPARSE_NONE || di >= p->dense_count || !rmj_entity_eq(p->dense_entities[di], entity)) {
        return RMJ_ERR_NOT_FOUND;
    }
    if (invoke_hook && p->on_destroy) {
        void* ptr = (p->stride > 0U) ? (void*)(p->dense_data + (rmj_usize)di * p->stride) : NULL;
        w->destroy_depth++;
        p->on_destroy(ptr, entity, p->user_data);
        w->destroy_depth--;
    }

    rmj_u32 last = p->dense_count - 1U;
    if (di != last) {
        rmj_entity moved = p->dense_entities[last];
        p->dense_entities[di] = moved;
        if (p->stride > 0U) {
            memcpy(p->dense_data + (rmj_usize)di * p->stride,
                   p->dense_data + (rmj_usize)last * p->stride,
                   p->elem_size);
        }
        p->sparse[moved.handle.index] = di;
    }
    p->sparse[entity.handle.index] = RMJ_ECS_SPARSE_NONE;
    p->dense_count--;
    return RMJ_OK;
}

rmj_result rmj_ecs_entity_destroy(rmj_ecs_world* w, rmj_entity entity) {
    if (!w) return RMJ_ERR_INVALID_ARG;
    if (w->query_depth > 0U || w->destroy_depth > 0U) return RMJ_ERR_INVALID_STATE;
    rmj_result vr = rmj_handle_pool_validate(&w->entities, entity.handle);
    if (!rmj_result_is_ok(vr)) return vr;

    /* Run destroy hooks while entity handle is still valid */
    for (rmj_u32 i = 0U; i < w->pool_count; ++i) {
        (void)pool_remove_internal(w, &w->pools[i], entity, true);
    }
    return rmj_handle_pool_free(&w->entities, entity.handle);
}

bool rmj_ecs_entity_is_alive(const rmj_ecs_world* w, rmj_entity entity) {
    return w ? rmj_handle_pool_is_alive(&w->entities, entity.handle) : false;
}

rmj_u32 rmj_ecs_entity_count(const rmj_ecs_world* w) {
    return w ? rmj_handle_pool_live_count(&w->entities) : 0U;
}

rmj_result rmj_ecs_add(rmj_ecs_world* w, rmj_entity entity, rmj_comp_id comp, const void* init_data) {
    if (!w || !comp_valid(w, comp)) return RMJ_ERR_INVALID_ARG;
    if (w->query_depth > 0U || w->destroy_depth > 0U) return RMJ_ERR_INVALID_STATE;
    rmj_result vr = rmj_handle_pool_validate(&w->entities, entity.handle);
    if (!rmj_result_is_ok(vr)) return vr;

    rmj_comp_pool* p = &w->pools[comp];
    if (rmj_ecs_has(w, entity, comp)) {
        if (init_data && p->elem_size > 0U) {
            void* dst = rmj_ecs_get(w, entity, comp);
            if (dst && dst != init_data) {
                /* Safe self-overlap check: only fire on_destroy when source does not alias dst */
                const rmj_u8* d0 = (const rmj_u8*)dst;
                const rmj_u8* s0 = (const rmj_u8*)init_data;
                bool overlaps = (s0 < d0 + p->elem_size) && (d0 < s0 + p->elem_size);
                if (p->on_destroy && !overlaps) {
                    w->destroy_depth++;
                    p->on_destroy(dst, entity, p->user_data);
                    w->destroy_depth--;
                }
                memmove(dst, init_data, p->elem_size);
            }
        }
        return RMJ_OK;
    }

    if (p->dense_count == UINT32_MAX) return RMJ_ERR_CAPACITY;
    rmj_result sr = pool_ensure_sparse(w, p, entity.handle.index);
    if (!rmj_result_is_ok(sr)) return sr;
    rmj_result dr = pool_ensure_dense(w, p, p->dense_count + 1U);
    if (!rmj_result_is_ok(dr)) return dr;

    rmj_u32 di = p->dense_count++;
    p->dense_entities[di] = entity;
    p->sparse[entity.handle.index] = di;
    if (p->stride > 0U) {
        rmj_u8* dst = p->dense_data + (rmj_usize)di * p->stride;
        if (init_data) memcpy(dst, init_data, p->elem_size);
        else memset(dst, 0, p->elem_size);
    }
    return RMJ_OK;
}

rmj_result rmj_ecs_remove(rmj_ecs_world* w, rmj_entity entity, rmj_comp_id comp) {
    if (!w || !comp_valid(w, comp)) return RMJ_ERR_INVALID_ARG;
    if (w->query_depth > 0U || w->destroy_depth > 0U) return RMJ_ERR_INVALID_STATE;
    rmj_result vr = rmj_handle_pool_validate(&w->entities, entity.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    return pool_remove_internal(w, &w->pools[comp], entity, true);
}

bool rmj_ecs_has(const rmj_ecs_world* w, rmj_entity entity, rmj_comp_id comp) {
    if (!w || !comp_valid(w, comp) || !rmj_handle_pool_is_alive(&w->entities, entity.handle)) {
        return false;
    }
    const rmj_comp_pool* p = &w->pools[comp];
    if (entity.handle.index >= p->sparse_cap) return false;
    rmj_u32 di = p->sparse[entity.handle.index];
    return di != RMJ_ECS_SPARSE_NONE && di < p->dense_count && rmj_entity_eq(p->dense_entities[di], entity);
}

void* rmj_ecs_get(rmj_ecs_world* w, rmj_entity entity, rmj_comp_id comp) {
    if (!rmj_ecs_has(w, entity, comp)) return NULL;
    rmj_comp_pool* p = &w->pools[comp];
    if (p->stride == 0U) return NULL;
    rmj_u32 di = p->sparse[entity.handle.index];
    return p->dense_data + (rmj_usize)di * p->stride;
}

const void* rmj_ecs_get_const(const rmj_ecs_world* w, rmj_entity entity, rmj_comp_id comp) {
    if (!rmj_ecs_has(w, entity, comp)) return NULL;
    const rmj_comp_pool* p = &w->pools[comp];
    if (p->stride == 0U) return NULL;
    rmj_u32 di = p->sparse[entity.handle.index];
    return p->dense_data + (rmj_usize)di * p->stride;
}

rmj_u32 rmj_ecs_pool_count(const rmj_ecs_world* w, rmj_comp_id comp) {
    if (!w || !comp_valid(w, comp)) return 0U;
    return w->pools[comp].dense_count;
}

rmj_entity rmj_ecs_pool_entity_at(const rmj_ecs_world* w, rmj_comp_id comp, rmj_u32 dense_index) {
    if (!w || !comp_valid(w, comp)) return RMJ_ENTITY_INVALID;
    const rmj_comp_pool* p = &w->pools[comp];
    if (dense_index >= p->dense_count) return RMJ_ENTITY_INVALID;
    return p->dense_entities[dense_index];
}

/* ---- Query Iteration ---- */

rmj_result rmj_ecs_query_begin(rmj_ecs_world* w, const rmj_ecs_query_desc* desc, rmj_ecs_query_iter* out_it) {
    if (!w || !desc || !out_it || desc->struct_size < sizeof(rmj_ecs_query_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    memset(out_it, 0, sizeof(*out_it));
    if (desc->read_count > RMJ_ECS_MAX_QUERY_COMPS ||
        desc->write_count > RMJ_ECS_MAX_QUERY_COMPS - desc->read_count) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_u32 total = desc->read_count + desc->write_count;
    if (total == 0U) return RMJ_ERR_INVALID_ARG;
    if ((desc->read_count > 0U && !desc->read_comps) ||
        (desc->write_count > 0U && !desc->write_comps)) {
        return RMJ_ERR_INVALID_ARG;
    }

    for (rmj_u32 r = 0U; r < desc->read_count; ++r) {
        if (!comp_valid(w, desc->read_comps[r])) return RMJ_ERR_INVALID_ARG;
        for (rmj_u32 wr = 0U; wr < desc->write_count; ++wr) {
            if (desc->read_comps[r] == desc->write_comps[wr]) return RMJ_ERR_INVALID_ARG;
        }
        out_it->all_comps[out_it->all_count++] = desc->read_comps[r];
    }
    for (rmj_u32 wr = 0U; wr < desc->write_count; ++wr) {
        if (!comp_valid(w, desc->write_comps[wr])) return RMJ_ERR_INVALID_ARG;
        for (rmj_u32 wr2 = wr + 1U; wr2 < desc->write_count; ++wr2) {
            if (desc->write_comps[wr] == desc->write_comps[wr2]) return RMJ_ERR_INVALID_ARG;
        }
        out_it->all_comps[out_it->all_count++] = desc->write_comps[wr];
    }

    /* Choose smallest sparse-set pool as iteration driver */
    rmj_comp_id best = out_it->all_comps[0];
    rmj_u32 best_n = w->pools[best].dense_count;
    for (rmj_u32 i = 1U; i < out_it->all_count; ++i) {
        rmj_comp_id cid = out_it->all_comps[i];
        if (w->pools[cid].dense_count < best_n) {
            best = cid;
            best_n = w->pools[cid].dense_count;
        }
    }

    out_it->world = w;
    out_it->driver_comp = best;
    out_it->dense_count = best_n;
    out_it->cursor = 0U;
    out_it->current = RMJ_ENTITY_INVALID;
    out_it->active = true;
    w->query_depth++;
    return RMJ_OK;
}

bool rmj_ecs_query_next(rmj_ecs_query_iter* it) {
    if (!it || !it->active || !it->world) return false;
    const rmj_ecs_world* w = it->world;
    const rmj_comp_pool* drv = &w->pools[it->driver_comp];
    while (it->cursor < it->dense_count) {
        rmj_entity e = drv->dense_entities[it->cursor++];
        bool match = true;
        for (rmj_u32 i = 0U; i < it->all_count; ++i) {
            if (it->all_comps[i] == it->driver_comp) continue;
            if (!rmj_ecs_has(w, e, it->all_comps[i])) {
                match = false;
                break;
            }
        }
        if (match) {
            it->current = e;
            return true;
        }
    }
    it->current = RMJ_ENTITY_INVALID;
    return false;
}

void rmj_ecs_query_end(rmj_ecs_query_iter* it) {
    if (!it || !it->active) return;
    if (it->world && it->world->query_depth > 0U) {
        it->world->query_depth--;
    }
    it->active = false;
}

typedef struct rmj_ecs_par_ctx {
    rmj_ecs_world* world;
    rmj_comp_id driver_comp;
    rmj_comp_id all_comps[RMJ_ECS_MAX_QUERY_COMPS];
    rmj_u32 all_count;
    rmj_ecs_query_batch_fn fn;
    void* user_data;
} rmj_ecs_par_ctx;

static void ecs_par_range_trampoline(rmj_u32 start, rmj_u32 end, void* user_data, rmj_u32 worker_index) {
    rmj_ecs_par_ctx* pc = (rmj_ecs_par_ctx*)user_data;
    rmj_ecs_world* w = pc->world;
    const rmj_comp_pool* drv = &w->pools[pc->driver_comp];
    for (rmj_u32 i = start; i < end; ++i) {
        rmj_entity e = drv->dense_entities[i];
        bool match = true;
        for (rmj_u32 k = 0U; k < pc->all_count; ++k) {
            if (pc->all_comps[k] == pc->driver_comp) continue;
            if (!rmj_ecs_has(w, e, pc->all_comps[k])) {
                match = false;
                break;
            }
        }
        if (match) {
            pc->fn(w, e, pc->user_data, worker_index);
        }
    }
}

rmj_result rmj_ecs_query_for_each_parallel(
    rmj_ecs_world* w,
    const rmj_ecs_query_desc* desc,
    rmj_u32 batch_size,
    rmj_ecs_parallel_for_fn parallel_for,
    void* parallel_ctx,
    rmj_ecs_query_batch_fn fn,
    void* user_data
) {
    if (!w || !desc || !fn) return RMJ_ERR_INVALID_ARG;
    rmj_ecs_query_iter it;
    rmj_result r = rmj_ecs_query_begin(w, desc, &it);
    if (!rmj_result_is_ok(r)) return r;

    if (it.dense_count == 0U) {
        rmj_ecs_query_end(&it);
        return RMJ_OK;
    }

    rmj_ecs_par_ctx pc;
    memset(&pc, 0, sizeof(pc));
    pc.world = w;
    pc.driver_comp = it.driver_comp;
    pc.all_count = it.all_count;
    memcpy(pc.all_comps, it.all_comps, sizeof(rmj_comp_id) * (rmj_usize)it.all_count);
    pc.fn = fn;
    pc.user_data = user_data;

    rmj_u32 bs = batch_size ? batch_size : 64U;
    if (parallel_for && it.dense_count > bs) {
        r = parallel_for(parallel_ctx, it.dense_count, bs, ecs_par_range_trampoline, &pc);
    } else {
        ecs_par_range_trampoline(0U, it.dense_count, &pc, 0U);
        r = RMJ_OK;
    }
    rmj_ecs_query_end(&it);
    return r;
}

/* ---- Entity Hierarchy Prefabs / Sub-Scenes (portable by component name) ---- */

typedef struct rmj_prefab_comp_entry {
    char name[RMJ_ECS_NAME_CAP];
    rmj_usize data_offset;
    rmj_usize data_size;
} rmj_prefab_comp_entry;

typedef struct rmj_prefab_node {
    rmj_u32 parent_idx; /* UINT32_MAX for root */
    rmj_u32 comp_start;
    rmj_u32 comp_count;
} rmj_prefab_node;

struct rmj_ecs_prefab {
    const rmj_allocator* alloc;
    rmj_prefab_node* nodes;
    rmj_u32 node_count;
    rmj_prefab_comp_entry* comps;
    rmj_u32 comp_count;
    rmj_u8* blob;
    rmj_usize blob_size;
};

void rmj_ecs_prefab_destroy(rmj_ecs_prefab* p) {
    if (!p) return;
    const rmj_allocator* a = p->alloc;
    if (p->nodes) rmj_free_aligned(a, p->nodes, sizeof(rmj_prefab_node) * (rmj_usize)p->node_count,
                                   RMJ_ALLOC_ASSET, RMJ_MEM_ECS);
    if (p->comps) rmj_free_aligned(a, p->comps, sizeof(rmj_prefab_comp_entry) * (rmj_usize)p->comp_count,
                                   RMJ_ALLOC_ASSET, RMJ_MEM_ECS);
    if (p->blob) rmj_free_aligned(a, p->blob, p->blob_size, RMJ_ALLOC_ASSET, RMJ_MEM_ECS);
    rmj_free_aligned(a, p, sizeof(*p), RMJ_ALLOC_ASSET, RMJ_MEM_ECS);
}

rmj_result rmj_ecs_prefab_capture(const rmj_ecs_world* w, rmj_entity root, rmj_ecs_prefab** out_prefab) {
    if (!w || !out_prefab) return RMJ_ERR_INVALID_ARG;
    *out_prefab = NULL;
    if (!rmj_ecs_entity_is_alive(w, root)) return RMJ_ERR_STALE_HANDLE;

    const rmj_allocator* a = rmj_ecs_world_allocator(w);
    rmj_comp_id hid = rmj_ecs_hierarchy_comp_id(w);

    /* BFS collect subtree with cycle guard */
    rmj_u32 max_visits = rmj_ecs_entity_count(w);
    if (max_visits == 0U) return RMJ_ERR_STALE_HANDLE;
    rmj_entity* ents = (rmj_entity*)rmj_alloc_aligned(a, sizeof(rmj_entity) * (rmj_usize)max_visits,
                                                      _Alignof(rmj_entity), RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS);
    rmj_u32* parents = (rmj_u32*)rmj_alloc_aligned(a, sizeof(rmj_u32) * (rmj_usize)max_visits,
                                                   _Alignof(rmj_u32), RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS);
    if (!ents || !parents) {
        if (ents) rmj_free_aligned(a, ents, sizeof(rmj_entity) * (rmj_usize)max_visits, RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS);
        if (parents) rmj_free_aligned(a, parents, sizeof(rmj_u32) * (rmj_usize)max_visits, RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS);
        return RMJ_ERR_OUT_OF_MEMORY;
    }

    rmj_u32 node_cnt = 1U;
    ents[0] = root;
    parents[0] = UINT32_MAX;
    rmj_result res = RMJ_OK;
    if (hid != RMJ_COMP_INVALID) {
        for (rmj_u32 head = 0U; head < node_cnt && rmj_result_is_ok(res); ++head) {
            const rmj_comp_hierarchy* hi = (const rmj_comp_hierarchy*)rmj_ecs_get_const(w, ents[head], hid);
            if (!hi) continue;
            rmj_entity ch = hi->first_child;
            rmj_u32 guard = 0U;
            while (rmj_entity_is_valid(ch)) {
                if (guard++ >= max_visits || node_cnt >= max_visits) { res = RMJ_ERR_CORRUPT_DATA; break; }
                const rmj_comp_hierarchy* chi = (const rmj_comp_hierarchy*)rmj_ecs_get_const(w, ch, hid);
                if (!chi) break;
                ents[node_cnt] = ch;
                parents[node_cnt] = head;
                node_cnt++;
                ch = chi->next_sibling;
            }
        }
    }

    if (!rmj_result_is_ok(res)) {
        rmj_free_aligned(a, ents, sizeof(rmj_entity) * (rmj_usize)max_visits, RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS);
        rmj_free_aligned(a, parents, sizeof(rmj_u32) * (rmj_usize)max_visits, RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS);
        return res;
    }

    /* Count non-hierarchy components and raw payload bytes */
    rmj_u32 total_comps = 0U;
    rmj_usize total_bytes = 0U;
    for (rmj_u32 ni = 0U; ni < node_cnt; ++ni) {
        for (rmj_u32 cid = 0U; cid < w->pool_count; ++cid) {
            if (cid == hid) continue; /* rebuilt cleanly from parent_idx on instantiate */
            if (!rmj_ecs_has(w, ents[ni], cid)) continue;
            total_comps++;
            rmj_usize sz = w->pools[cid].elem_size;
            if (sz > SIZE_MAX - total_bytes) { res = RMJ_ERR_CAPACITY; break; }
            total_bytes += sz;
        }
        if (!rmj_result_is_ok(res)) break;
    }

    rmj_ecs_prefab* p = NULL;
    if (rmj_result_is_ok(res)) {
        p = (rmj_ecs_prefab*)rmj_alloc_aligned(a, sizeof(*p), _Alignof(rmj_ecs_prefab), RMJ_ALLOC_ASSET, RMJ_MEM_ECS);
        if (!p) res = RMJ_ERR_OUT_OF_MEMORY;
    }
    if (rmj_result_is_ok(res)) {
        memset(p, 0, sizeof(*p));
        p->alloc = a;
        p->node_count = node_cnt;
        p->comp_count = total_comps;
        p->blob_size = total_bytes;
        p->nodes = (rmj_prefab_node*)rmj_alloc_aligned(a, sizeof(rmj_prefab_node) * (rmj_usize)node_cnt,
                                                       _Alignof(rmj_prefab_node), RMJ_ALLOC_ASSET, RMJ_MEM_ECS);
        if (total_comps > 0U) {
            p->comps = (rmj_prefab_comp_entry*)rmj_alloc_aligned(
                a, sizeof(rmj_prefab_comp_entry) * (rmj_usize)total_comps,
                _Alignof(rmj_prefab_comp_entry), RMJ_ALLOC_ASSET, RMJ_MEM_ECS);
        }
        if (total_bytes > 0U) {
            p->blob = (rmj_u8*)rmj_alloc_aligned(a, total_bytes, 16U, RMJ_ALLOC_ASSET, RMJ_MEM_ECS);
        }
        if (!p->nodes || (total_comps > 0U && !p->comps) || (total_bytes > 0U && !p->blob)) {
            res = RMJ_ERR_OUT_OF_MEMORY;
        }
    }

    if (rmj_result_is_ok(res)) {
        rmj_u32 c_cur = 0U;
        rmj_usize b_cur = 0U;
        for (rmj_u32 ni = 0U; ni < node_cnt; ++ni) {
            p->nodes[ni].parent_idx = parents[ni];
            p->nodes[ni].comp_start = c_cur;
            p->nodes[ni].comp_count = 0U;
            for (rmj_u32 cid = 0U; cid < w->pool_count; ++cid) {
                if (cid == hid) continue;
                if (!rmj_ecs_has(w, ents[ni], cid)) continue;
                rmj_prefab_comp_entry* ce = &p->comps[c_cur++];
                memset(ce->name, 0, sizeof(ce->name));
                memcpy(ce->name, w->pools[cid].name, RMJ_ECS_NAME_CAP);
                ce->data_offset = b_cur;
                ce->data_size = w->pools[cid].elem_size;
                if (ce->data_size > 0U) {
                    const void* src = rmj_ecs_get_const(w, ents[ni], cid);
                    memcpy(p->blob + b_cur, src, ce->data_size);
                    b_cur += ce->data_size;
                }
                p->nodes[ni].comp_count++;
            }
        }
    }

    rmj_free_aligned(a, ents, sizeof(rmj_entity) * (rmj_usize)max_visits, RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS);
    rmj_free_aligned(a, parents, sizeof(rmj_u32) * (rmj_usize)max_visits, RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS);
    if (!rmj_result_is_ok(res)) {
        rmj_ecs_prefab_destroy(p);
        return res;
    }
    *out_prefab = p;
    return RMJ_OK;
}

rmj_result rmj_ecs_prefab_instantiate(rmj_ecs_world* w, const rmj_ecs_prefab* p,
                                      rmj_entity optional_parent, rmj_entity* out_root) {
    if (!w || !p || !out_root || p->node_count == 0U) return RMJ_ERR_INVALID_ARG;
    *out_root = RMJ_ENTITY_INVALID;
    if (w->query_depth > 0U || w->destroy_depth > 0U) return RMJ_ERR_INVALID_STATE;
    if (rmj_entity_is_valid(optional_parent) && !rmj_ecs_entity_is_alive(w, optional_parent)) {
        return RMJ_ERR_STALE_HANDLE;
    }

    const rmj_allocator* a = rmj_ecs_world_allocator(w);
    rmj_entity* spawned = (rmj_entity*)rmj_alloc_aligned(
        a, sizeof(rmj_entity) * (rmj_usize)p->node_count, _Alignof(rmj_entity),
        RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS);
    if (!spawned) return RMJ_ERR_OUT_OF_MEMORY;
    for (rmj_u32 i = 0U; i < p->node_count; ++i) spawned[i] = RMJ_ENTITY_INVALID;

    rmj_result res = RMJ_OK;
    rmj_comp_id tid = rmj_ecs_transform_comp_id(w);
    rmj_comp_id hid = rmj_ecs_hierarchy_comp_id(w);

    for (rmj_u32 ni = 0U; ni < p->node_count && rmj_result_is_ok(res); ++ni) {
        res = rmj_ecs_entity_create(w, &spawned[ni]);
        if (!rmj_result_is_ok(res)) break;
        const rmj_prefab_node* nd = &p->nodes[ni];
        for (rmj_u32 ci = 0U; ci < nd->comp_count && rmj_result_is_ok(res); ++ci) {
            const rmj_prefab_comp_entry* ce = &p->comps[nd->comp_start + ci];
            rmj_comp_id cid = rmj_ecs_find_component(w, ce->name);
            if (cid == RMJ_COMP_INVALID) { res = RMJ_ERR_NOT_FOUND; break; }
            if (w->pools[cid].elem_size != ce->data_size) { res = RMJ_ERR_INVALID_ARG; break; }
            const void* ptr = (ce->data_size > 0U) ? (const void*)(p->blob + ce->data_offset) : NULL;
            res = rmj_ecs_add(w, spawned[ni], cid, ptr);
            if (rmj_result_is_ok(res) && cid == tid) {
                rmj_comp_transform* tr = (rmj_comp_transform*)rmj_ecs_get(w, spawned[ni], tid);
                if (tr) tr->dirty = true;
            }
        }
    }

    /* Rebuild remapped parent-child links if hierarchy component is registered */
    if (rmj_result_is_ok(res) && hid != RMJ_COMP_INVALID) {
        if (rmj_entity_is_valid(optional_parent)) {
            res = rmj_ecs_set_parent(w, spawned[0], optional_parent);
        }
        for (rmj_u32 ni = 1U; ni < p->node_count && rmj_result_is_ok(res); ++ni) {
            rmj_u32 pidx = p->nodes[ni].parent_idx;
            if (pidx < ni) {
                res = rmj_ecs_set_parent(w, spawned[ni], spawned[pidx]);
            }
        }
    }

    if (!rmj_result_is_ok(res)) {
        for (rmj_u32 i = p->node_count; i > 0U; --i) {
            if (rmj_entity_is_valid(spawned[i - 1U])) {
                (void)rmj_ecs_entity_destroy(w, spawned[i - 1U]);
            }
        }
        rmj_free_aligned(a, spawned, sizeof(rmj_entity) * (rmj_usize)p->node_count,
                         RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS);
        return res;
    }

    *out_root = spawned[0];
    rmj_free_aligned(a, spawned, sizeof(rmj_entity) * (rmj_usize)p->node_count,
                     RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS);
    return RMJ_OK;
}

/* ---- Deferred Command Buffer ---- */

static rmj_result cmd_ensure_cap(rmj_ecs_cmd_buf* buf, rmj_u32 need_cmds, rmj_usize need_bytes) {
    if (need_cmds > buf->cmd_cap) {
        rmj_u32 nc = buf->cmd_cap ? buf->cmd_cap : 64U;
        while (nc < need_cmds) {
            if (nc > UINT32_MAX / 2U) {
                nc = need_cmds;
                break;
            }
            nc *= 2U;
        }
        rmj_usize ob = 0U, nb = 0U, live_b = 0U;
        if (!rmj_mul_size_checked((rmj_usize)buf->cmd_cap, sizeof(rmj_ecs_cmd_rec), &ob) ||
            !rmj_mul_size_checked((rmj_usize)nc, sizeof(rmj_ecs_cmd_rec), &nb) ||
            !rmj_mul_size_checked((rmj_usize)buf->cmd_count, sizeof(rmj_ecs_cmd_rec), &live_b)) {
            return RMJ_ERR_CAPACITY;
        }
        rmj_ecs_cmd_rec* arr = (rmj_ecs_cmd_rec*)rmj_alloc_aligned(
            buf->alloc, nb, _Alignof(rmj_ecs_cmd_rec), RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS
        );
        if (!arr) return RMJ_ERR_OUT_OF_MEMORY;
        if (live_b > 0U) memcpy(arr, buf->cmds, live_b);
        if (buf->cmds) rmj_free_aligned(buf->alloc, buf->cmds, ob, RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS);
        buf->cmds = arr;
        buf->cmd_cap = nc;
    }
    if (need_bytes > buf->payload_cap) {
        rmj_usize np = buf->payload_cap ? buf->payload_cap : 1024U;
        while (np < need_bytes) {
            if (np > SIZE_MAX / 2U) {
                np = need_bytes;
                break;
            }
            np *= 2U;
        }
        rmj_u8* pl = (rmj_u8*)rmj_alloc_aligned(buf->alloc, np, 16U, RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS);
        if (!pl) return RMJ_ERR_OUT_OF_MEMORY;
        if (buf->payload_used > 0U) memcpy(pl, buf->payload, buf->payload_used);
        if (buf->payload) rmj_free_aligned(buf->alloc, buf->payload, buf->payload_cap, RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS);
        buf->payload = pl;
        buf->payload_cap = np;
    }
    return RMJ_OK;
}

rmj_result rmj_ecs_cmd_buf_create(const rmj_allocator* alloc, rmj_ecs_cmd_buf** out_buf) {
    if (!out_buf) return RMJ_ERR_INVALID_ARG;
    *out_buf = NULL;
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_ecs_cmd_buf* buf = (rmj_ecs_cmd_buf*)rmj_alloc_aligned(
        a, sizeof(rmj_ecs_cmd_buf), _Alignof(rmj_ecs_cmd_buf), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ECS
    );
    if (!buf) return RMJ_ERR_OUT_OF_MEMORY;
    memset(buf, 0, sizeof(*buf));
    buf->alloc = a;
    *out_buf = buf;
    return RMJ_OK;
}

void rmj_ecs_cmd_buf_destroy(rmj_ecs_cmd_buf* buf) {
    if (!buf) return;
    const rmj_allocator* a = buf->alloc;
    if (buf->cmds) {
        rmj_free_aligned(a, buf->cmds, sizeof(rmj_ecs_cmd_rec) * (rmj_usize)buf->cmd_cap,
                         RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS);
    }
    if (buf->payload) {
        rmj_free_aligned(a, buf->payload, buf->payload_cap, RMJ_ALLOC_SCRATCH, RMJ_MEM_ECS);
    }
    rmj_free_aligned(a, buf, sizeof(*buf), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ECS);
}

void rmj_ecs_cmd_buf_clear(rmj_ecs_cmd_buf* buf) {
    if (!buf) return;
    buf->cmd_count = 0U;
    buf->payload_used = 0U;
}

rmj_result rmj_ecs_cmd_destroy_entity(rmj_ecs_cmd_buf* buf, rmj_entity entity) {
    if (!buf) return RMJ_ERR_INVALID_ARG;
    if (buf->cmd_count == UINT32_MAX) return RMJ_ERR_CAPACITY;
    rmj_result r = cmd_ensure_cap(buf, buf->cmd_count + 1U, buf->payload_used);
    if (!rmj_result_is_ok(r)) return r;
    buf->cmds[buf->cmd_count++] = (rmj_ecs_cmd_rec){
        .kind = RMJ_CMD_DESTROY_ENTITY,
        .entity = entity,
        .comp = RMJ_COMP_INVALID
    };
    return RMJ_OK;
}

rmj_result rmj_ecs_cmd_add(
    rmj_ecs_cmd_buf* buf,
    rmj_entity entity,
    rmj_comp_id comp,
    const void* data,
    rmj_usize data_size
) {
    if (!buf || (data_size > 0U && !data)) return RMJ_ERR_INVALID_ARG;
    if (buf->cmd_count == UINT32_MAX) return RMJ_ERR_CAPACITY;
    if (buf->payload_used > SIZE_MAX - 15U) return RMJ_ERR_CAPACITY;
    rmj_usize aligned_off = (rmj_usize)RMJ_ALIGN_UP(buf->payload_used, 16U);
    if (data_size > SIZE_MAX - aligned_off) return RMJ_ERR_CAPACITY;
    rmj_usize need_bytes = aligned_off + data_size;
    rmj_result r = cmd_ensure_cap(buf, buf->cmd_count + 1U, need_bytes);
    if (!rmj_result_is_ok(r)) return r;
    if (data_size > 0U) {
        memcpy(buf->payload + aligned_off, data, data_size);
        buf->payload_used = need_bytes;
    }
    buf->cmds[buf->cmd_count++] = (rmj_ecs_cmd_rec){
        .kind = RMJ_CMD_ADD_COMP,
        .entity = entity,
        .comp = comp,
        .data_offset = aligned_off,
        .data_size = data_size
    };
    return RMJ_OK;
}

rmj_result rmj_ecs_cmd_remove(rmj_ecs_cmd_buf* buf, rmj_entity entity, rmj_comp_id comp) {
    if (!buf) return RMJ_ERR_INVALID_ARG;
    if (buf->cmd_count == UINT32_MAX) return RMJ_ERR_CAPACITY;
    rmj_result r = cmd_ensure_cap(buf, buf->cmd_count + 1U, buf->payload_used);
    if (!rmj_result_is_ok(r)) return r;
    buf->cmds[buf->cmd_count++] = (rmj_ecs_cmd_rec){
        .kind = RMJ_CMD_REMOVE_COMP,
        .entity = entity,
        .comp = comp
    };
    return RMJ_OK;
}

rmj_result rmj_ecs_cmd_flush(rmj_ecs_world* w, rmj_ecs_cmd_buf* buf) {
    if (!w || !buf) return RMJ_ERR_INVALID_ARG;
    if (w->query_depth > 0U || w->destroy_depth > 0U) return RMJ_ERR_INVALID_STATE;

    rmj_result first_err = RMJ_OK;
    for (rmj_u32 i = 0U; i < buf->cmd_count; ++i) {
        const rmj_ecs_cmd_rec* rec = &buf->cmds[i];
        rmj_result cr = RMJ_OK;
        switch (rec->kind) {
            case RMJ_CMD_DESTROY_ENTITY:
                cr = rmj_ecs_entity_destroy(w, rec->entity);
                break;
            case RMJ_CMD_ADD_COMP: {
                if (!comp_valid(w, rec->comp)) {
                    cr = RMJ_ERR_INVALID_ARG;
                    break;
                }
                rmj_usize expected = w->pools[rec->comp].elem_size;
                if (rec->data_size != 0U && rec->data_size != expected) {
                    cr = RMJ_ERR_INVALID_ARG;
                    break;
                }
                if (rec->data_size > 0U &&
                    (rec->data_offset > buf->payload_cap || rec->data_size > buf->payload_cap - rec->data_offset)) {
                    cr = RMJ_ERR_CORRUPT_DATA;
                    break;
                }
                const void* data = (rec->data_size > 0U) ? (const void*)(buf->payload + rec->data_offset) : NULL;
                cr = rmj_ecs_add(w, rec->entity, rec->comp, data);
                break;
            }
            case RMJ_CMD_REMOVE_COMP:
                cr = rmj_ecs_remove(w, rec->entity, rec->comp);
                break;
        }
        if (!rmj_result_is_ok(cr) && rmj_result_is_ok(first_err)) {
            first_err = cr;
        }
    }
    rmj_ecs_cmd_buf_clear(buf);
    return first_err;
}
