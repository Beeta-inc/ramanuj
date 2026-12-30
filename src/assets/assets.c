#include "ramanuj/assets/assets.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/serialize/codec.h"
#include "ramanuj/serialize/reflect.h"

#include <math.h>
#include <string.h>

#define RMJ_ASSET_MAX_DEPS     16U
#define RMJ_MAX_COOKED_VERTS   1048576U
#define RMJ_MAX_COOKED_INDICES 3145728U
/* Wire size per vertex v1: 3+3+2+4+4 f32 (64B) + 4 u8 joints (4B) = 68B */
#define RMJ_COOKED_VERT_WIRE_BYTES_V1 68U
/* Wire size per vertex v2: 3+3+4+2+2+4+4 f32 (88B) + 4 u16 joints (8B) = 96B */
#define RMJ_COOKED_VERT_WIRE_BYTES_V2 96U
/* Wire header after vc/ic: u64 mat_id (8B) + 6 f32 bounds (24B) = 32B */
#define RMJ_COOKED_HDR_TAIL_BYTES  32U

typedef struct rmj_asset_hash_slot {
    rmj_u64 key;
    rmj_u32 index;
    rmj_u8 state; /* 0 = empty, 1 = occupied, 2 = tombstone */
} rmj_asset_hash_slot;

typedef struct rmj_asset_slot {
    rmj_asset_id id;
    rmj_asset_h handle;
    rmj_asset_type type;
    rmj_asset_state state;
    char name[RMJ_ASSET_NAME_CAP];
    void* payload;
    rmj_asset_payload_destroy_fn destroy_fn;
    rmj_u32 ref_count;
    rmj_asset_id deps[RMJ_ASSET_MAX_DEPS];
    rmj_u32 dep_count;
    bool active;
} rmj_asset_slot;

struct rmj_asset_manager {
    const rmj_allocator* alloc;
    rmj_mutex lock;
    bool lock_ready;
    rmj_handle_pool handles;
    rmj_asset_slot* slots;
    rmj_u32 max_assets;
    rmj_asset_hash_slot* id_map;
    rmj_u32 id_map_cap;
    rmj_u32 tombstones;
};

static bool f32s_all_finite(const rmj_f32* p, rmj_u32 n) {
    for (rmj_u32 i = 0U; i < n; ++i) {
        if (!isfinite(p[i])) return false;
    }
    return true;
}

static rmj_u32 next_pow2_u32(rmj_u32 v) {
    if (v > (1U << 31U)) return 0U;
    rmj_u32 p = 16U;
    while (p < v) {
        if (p >= (1U << 31U)) return 0U;
        p *= 2U;
    }
    return p;
}

static bool amap_find(const rmj_asset_hash_slot* map, rmj_u32 cap, rmj_u64 key, rmj_u32* out_idx) {
    if (!map || cap == 0U || !RMJ_IS_POW2(cap)) return false;
    rmj_u32 mask = cap - 1U;
    rmj_u32 pos = (rmj_u32)(key & (rmj_u64)mask);
    for (rmj_u32 i = 0U; i < cap; ++i) {
        const rmj_asset_hash_slot* s = &map[pos];
        if (s->state == 0U) return false;
        if (s->state == 1U && s->key == key) { *out_idx = s->index; return true; }
        pos = (pos + 1U) & mask;
    }
    return false;
}

static bool amap_insert(rmj_asset_hash_slot* map, rmj_u32 cap, rmj_u64 key, rmj_u32 index, rmj_u32* tombs) {
    if (!map || cap == 0U || !RMJ_IS_POW2(cap)) return false;
    rmj_u32 mask = cap - 1U;
    rmj_u32 pos = (rmj_u32)(key & (rmj_u64)mask);
    rmj_u32 first_tomb = UINT32_MAX;
    for (rmj_u32 i = 0U; i < cap; ++i) {
        rmj_asset_hash_slot* s = &map[pos];
        if (s->state == 0U) {
            if (first_tomb != UINT32_MAX) {
                s = &map[first_tomb];
                if (tombs && *tombs > 0U) (*tombs)--;
            }
            s->key = key; s->index = index; s->state = 1U;
            return true;
        }
        if (s->state == 2U && first_tomb == UINT32_MAX) first_tomb = pos;
        if (s->state == 1U && s->key == key) { s->index = index; return true; }
        pos = (pos + 1U) & mask;
    }
    if (first_tomb != UINT32_MAX) {
        rmj_asset_hash_slot* s = &map[first_tomb];
        if (tombs && *tombs > 0U) (*tombs)--;
        s->key = key; s->index = index; s->state = 1U;
        return true;
    }
    return false;
}

static void amap_remove(rmj_asset_hash_slot* map, rmj_u32 cap, rmj_u64 key, rmj_u32* tombs) {
    if (!map || cap == 0U || !RMJ_IS_POW2(cap)) return;
    rmj_u32 mask = cap - 1U;
    rmj_u32 pos = (rmj_u32)(key & (rmj_u64)mask);
    for (rmj_u32 i = 0U; i < cap; ++i) {
        rmj_asset_hash_slot* s = &map[pos];
        if (s->state == 0U) return;
        if (s->state == 1U && s->key == key) {
            s->state = 2U;
            if (tombs) (*tombs)++;
            return;
        }
        pos = (pos + 1U) & mask;
    }
}

static void amap_rehash_inplace(rmj_asset_manager* mgr) {
    if (!mgr->id_map || mgr->id_map_cap == 0U) return;
    rmj_usize bytes = sizeof(rmj_asset_hash_slot) * (rmj_usize)mgr->id_map_cap;
    memset(mgr->id_map, 0, bytes);
    mgr->tombstones = 0U;
    for (rmj_u32 i = 0U; i < mgr->max_assets; ++i) {
        if (mgr->slots[i].active) {
            (void)amap_insert(mgr->id_map, mgr->id_map_cap, mgr->slots[i].id.value, i, NULL);
        }
    }
}

rmj_asset_id rmj_asset_id_from_key(const char* logical_key) {
    rmj_asset_id id = { rmj_hash_cstr_64(logical_key) };
    return id;
}

rmj_result rmj_asset_manager_create(const rmj_asset_manager_desc* desc, rmj_asset_manager** out_mgr) {
    if (!desc || !out_mgr || desc->struct_size < sizeof(rmj_asset_manager_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_mgr = NULL;
    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_u32 cap = desc->max_assets ? desc->max_assets : 1024U;
    if (cap > UINT32_MAX / 2U) return RMJ_ERR_CAPACITY;
    rmj_u32 mcap = next_pow2_u32(cap * 2U);
    if (mcap == 0U) return RMJ_ERR_CAPACITY;

    rmj_usize slots_bytes = 0U, map_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)cap, sizeof(rmj_asset_slot), &slots_bytes) ||
        !rmj_mul_size_checked((rmj_usize)mcap, sizeof(rmj_asset_hash_slot), &map_bytes)) {
        return RMJ_ERR_CAPACITY;
    }

    rmj_asset_manager* mgr = (rmj_asset_manager*)rmj_alloc_aligned(
        a, sizeof(rmj_asset_manager), _Alignof(rmj_asset_manager),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS
    );
    if (!mgr) return RMJ_ERR_OUT_OF_MEMORY;
    memset(mgr, 0, sizeof(*mgr));
    mgr->alloc = a;
    mgr->max_assets = cap;
    mgr->id_map_cap = mcap;

    rmj_result r = rmj_mutex_init(&mgr->lock);
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(a, mgr, sizeof(*mgr), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
        return r;
    }
    mgr->lock_ready = true;

    rmj_handle_pool_desc hpd = RMJ_DESC_INIT(rmj_handle_pool_desc);
    hpd.alloc = a;
    hpd.initial_capacity = cap;
    hpd.tag = RMJ_MEM_ASSETS;
    r = rmj_handle_pool_init(&mgr->handles, &hpd);
    if (!rmj_result_is_ok(r)) {
        rmj_mutex_destroy(&mgr->lock);
        rmj_free_aligned(a, mgr, sizeof(*mgr), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
        return r;
    }

    mgr->slots = (rmj_asset_slot*)rmj_alloc_aligned(
        a, slots_bytes, _Alignof(rmj_asset_slot), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS
    );
    if (!mgr->slots) {
        rmj_asset_manager_destroy(mgr);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(mgr->slots, 0, slots_bytes);

    mgr->id_map = (rmj_asset_hash_slot*)rmj_alloc_aligned(
        a, map_bytes, _Alignof(rmj_asset_hash_slot), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS
    );
    if (!mgr->id_map) {
        rmj_asset_manager_destroy(mgr);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(mgr->id_map, 0, map_bytes);
    *out_mgr = mgr;
    return RMJ_OK;
}

static void free_slot_payload(rmj_asset_manager* mgr, rmj_asset_slot* s) {
    if (s->payload && s->destroy_fn) {
        s->destroy_fn(s->payload, mgr->alloc);
    }
    s->payload = NULL;
    s->destroy_fn = NULL;
}

void rmj_asset_manager_destroy(rmj_asset_manager* mgr) {
    if (!mgr) return;
    const rmj_allocator* a = mgr->alloc;
    if (mgr->slots) {
        for (rmj_u32 i = 0U; i < mgr->max_assets; ++i) {
            if (mgr->slots[i].active) {
                free_slot_payload(mgr, &mgr->slots[i]);
            }
        }
        rmj_free_aligned(a, mgr->slots, sizeof(rmj_asset_slot) * (rmj_usize)mgr->max_assets,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
    }
    if (mgr->id_map) {
        rmj_free_aligned(a, mgr->id_map, sizeof(rmj_asset_hash_slot) * (rmj_usize)mgr->id_map_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
    }
    rmj_handle_pool_destroy(&mgr->handles);
    if (mgr->lock_ready) rmj_mutex_destroy(&mgr->lock);
    rmj_free_aligned(a, mgr, sizeof(*mgr), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
}

static rmj_asset_h find_by_id_locked(const rmj_asset_manager* mgr, rmj_asset_id id) {
    if (!mgr || id.value == 0ULL) return RMJ_ASSET_H_INVALID;
    rmj_u32 idx = 0U;
    if (!amap_find(mgr->id_map, mgr->id_map_cap, id.value, &idx)) return RMJ_ASSET_H_INVALID;
    if (idx >= mgr->max_assets || !mgr->slots[idx].active) return RMJ_ASSET_H_INVALID;
    rmj_asset_h h = mgr->slots[idx].handle;
    return rmj_handle_pool_is_alive(&mgr->handles, h.handle) ? h : RMJ_ASSET_H_INVALID;
}

rmj_asset_h rmj_asset_find_by_id(const rmj_asset_manager* mgr, rmj_asset_id id) {
    if (!mgr || id.value == 0ULL) return RMJ_ASSET_H_INVALID;
    rmj_mutex_lock(&((rmj_asset_manager*)mgr)->lock);
    rmj_asset_h h = find_by_id_locked(mgr, id);
    rmj_mutex_unlock(&((rmj_asset_manager*)mgr)->lock);
    return h;
}

rmj_result rmj_asset_register(
    rmj_asset_manager* mgr,
    rmj_asset_id id,
    rmj_asset_type type,
    const char* name,
    rmj_asset_h* out_handle
) {
    if (!mgr || id.value == 0ULL || type == RMJ_ASSET_NONE || !out_handle) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_handle = RMJ_ASSET_H_INVALID;
    rmj_usize nlen = 0U;
    if (name) {
        nlen = strlen(name);
        if (nlen >= RMJ_ASSET_NAME_CAP) return RMJ_ERR_INVALID_ARG;
    }
    rmj_mutex_lock(&mgr->lock);
    if (rmj_handle_is_valid(find_by_id_locked(mgr, id).handle)) {
        rmj_mutex_unlock(&mgr->lock);
        return RMJ_ERR_INVALID_ARG;
    }
    if (rmj_handle_pool_live_count(&mgr->handles) >= mgr->max_assets) {
        rmj_mutex_unlock(&mgr->lock);
        return RMJ_ERR_CAPACITY;
    }
    if (mgr->tombstones > mgr->id_map_cap / 4U) {
        amap_rehash_inplace(mgr);
    }

    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&mgr->handles, &h);
    if (!rmj_result_is_ok(r)) {
        rmj_mutex_unlock(&mgr->lock);
        return r;
    }

    if (h.index >= mgr->max_assets) {
        (void)rmj_handle_pool_free(&mgr->handles, h);
        rmj_mutex_unlock(&mgr->lock);
        return RMJ_ERR_CAPACITY;
    }
    rmj_asset_slot* s = &mgr->slots[h.index];
    memset(s, 0, sizeof(*s));
    s->id = id;
    s->handle.handle = h;
    s->type = type;
    s->state = RMJ_ASSET_STATE_UNLOADED;
    if (name && nlen > 0U) {
        memcpy(s->name, name, nlen + 1U);
    }
    if (!amap_insert(mgr->id_map, mgr->id_map_cap, id.value, h.index, &mgr->tombstones)) {
        memset(s, 0, sizeof(*s));
        (void)rmj_handle_pool_free(&mgr->handles, h);
        rmj_mutex_unlock(&mgr->lock);
        return RMJ_ERR_CAPACITY;
    }
    s->active = true;
    out_handle->handle = h;
    rmj_mutex_unlock(&mgr->lock);
    return RMJ_OK;
}

static rmj_result dep_would_cycle_locked(const rmj_asset_manager* mgr, rmj_asset_id root_id,
                                         rmj_asset_id start_dep, bool* out_cycle) {
    *out_cycle = false;
    if (root_id.value == start_dep.value) { *out_cycle = true; return RMJ_OK; }

    rmj_u8* visited = (rmj_u8*)rmj_alloc_aligned(
        mgr->alloc, (rmj_usize)mgr->max_assets, 1U, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    rmj_u32* stack = (rmj_u32*)rmj_alloc_aligned(
        mgr->alloc, sizeof(rmj_u32) * (rmj_usize)mgr->max_assets, _Alignof(rmj_u32),
        RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    if (!visited || !stack) {
        if (visited) rmj_free_aligned(mgr->alloc, visited, (rmj_usize)mgr->max_assets, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        if (stack) rmj_free_aligned(mgr->alloc, stack, sizeof(rmj_u32) * (rmj_usize)mgr->max_assets, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(visited, 0, (rmj_usize)mgr->max_assets);

    rmj_asset_h sh = find_by_id_locked(mgr, start_dep);
    rmj_u32 top = 0U;
    if (rmj_handle_is_valid(sh.handle)) {
        visited[sh.handle.index] = 1U;
        stack[top++] = sh.handle.index;
    }
    while (top > 0U && !*out_cycle) {
        rmj_u32 ci = stack[--top];
        const rmj_asset_slot* cs = &mgr->slots[ci];
        for (rmj_u32 i = 0U; i < cs->dep_count; ++i) {
            if (cs->deps[i].value == root_id.value) { *out_cycle = true; break; }
            rmj_asset_h nh = find_by_id_locked(mgr, cs->deps[i]);
            if (!rmj_handle_is_valid(nh.handle)) continue;
            rmj_u32 ni = nh.handle.index;
            if (!visited[ni]) {
                visited[ni] = 1U;
                stack[top++] = ni;
            }
        }
    }
    rmj_free_aligned(mgr->alloc, stack, sizeof(rmj_u32) * (rmj_usize)mgr->max_assets, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    rmj_free_aligned(mgr->alloc, visited, (rmj_usize)mgr->max_assets, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    return RMJ_OK;
}

rmj_result rmj_asset_add_dependency(rmj_asset_manager* mgr, rmj_asset_h asset, rmj_asset_id dep_id) {
    if (!mgr || dep_id.value == 0ULL) return RMJ_ERR_INVALID_ARG;
    rmj_mutex_lock(&mgr->lock);
    rmj_result vr = rmj_handle_pool_validate(&mgr->handles, asset.handle);
    if (!rmj_result_is_ok(vr)) { rmj_mutex_unlock(&mgr->lock); return vr; }
    rmj_asset_slot* s = &mgr->slots[asset.handle.index];
    if (s->id.value == dep_id.value) { rmj_mutex_unlock(&mgr->lock); return RMJ_ERR_INVALID_ARG; }
    for (rmj_u32 i = 0U; i < s->dep_count; ++i) {
        if (s->deps[i].value == dep_id.value) { rmj_mutex_unlock(&mgr->lock); return RMJ_OK; }
    }
    if (s->dep_count >= RMJ_ASSET_MAX_DEPS) { rmj_mutex_unlock(&mgr->lock); return RMJ_ERR_CAPACITY; }
    bool cycle = false;
    rmj_result cr = dep_would_cycle_locked(mgr, s->id, dep_id, &cycle);
    if (!rmj_result_is_ok(cr)) { rmj_mutex_unlock(&mgr->lock); return cr; }
    if (cycle) { rmj_mutex_unlock(&mgr->lock); return RMJ_ERR_INVALID_ARG; }
    s->deps[s->dep_count++] = dep_id;
    rmj_mutex_unlock(&mgr->lock);
    return RMJ_OK;
}

rmj_result rmj_asset_set_payload(
    rmj_asset_manager* mgr,
    rmj_asset_h handle,
    void* payload,
    rmj_asset_payload_destroy_fn destroy_fn
) {
    if (!mgr) return RMJ_ERR_INVALID_ARG;
    rmj_mutex_lock(&mgr->lock);
    rmj_result vr = rmj_handle_pool_validate(&mgr->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) { rmj_mutex_unlock(&mgr->lock); return vr; }
    rmj_asset_slot* s = &mgr->slots[handle.handle.index];
    if (s->ref_count > 0U) { rmj_mutex_unlock(&mgr->lock); return RMJ_ERR_INVALID_STATE; }
    void* old_payload = s->payload;
    rmj_asset_payload_destroy_fn old_fn = s->destroy_fn;
    s->payload = payload;
    s->destroy_fn = destroy_fn;
    s->state = payload ? RMJ_ASSET_STATE_READY : RMJ_ASSET_STATE_FAILED;
    rmj_mutex_unlock(&mgr->lock);
    if (old_payload && old_fn) old_fn(old_payload, mgr->alloc);
    return RMJ_OK;
}

rmj_result rmj_asset_set_state(rmj_asset_manager* mgr, rmj_asset_h handle, rmj_asset_state state) {
    if (!mgr) return RMJ_ERR_INVALID_ARG;
    rmj_mutex_lock(&mgr->lock);
    rmj_result vr = rmj_handle_pool_validate(&mgr->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) { rmj_mutex_unlock(&mgr->lock); return vr; }
    mgr->slots[handle.handle.index].state = state;
    rmj_mutex_unlock(&mgr->lock);
    return RMJ_OK;
}

rmj_result rmj_asset_acquire(rmj_asset_manager* mgr, rmj_asset_h handle) {
    if (!mgr) return RMJ_ERR_INVALID_ARG;
    rmj_mutex_lock(&mgr->lock);
    rmj_result vr = rmj_handle_pool_validate(&mgr->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) { rmj_mutex_unlock(&mgr->lock); return vr; }
    rmj_asset_slot* s = &mgr->slots[handle.handle.index];
    if (s->ref_count == UINT32_MAX) { rmj_mutex_unlock(&mgr->lock); return RMJ_ERR_CAPACITY; }
    s->ref_count++;
    rmj_mutex_unlock(&mgr->lock);
    return RMJ_OK;
}

rmj_result rmj_asset_release(rmj_asset_manager* mgr, rmj_asset_h handle) {
    if (!mgr) return RMJ_ERR_INVALID_ARG;
    rmj_mutex_lock(&mgr->lock);
    rmj_result vr = rmj_handle_pool_validate(&mgr->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) { rmj_mutex_unlock(&mgr->lock); return vr; }
    rmj_asset_slot* s = &mgr->slots[handle.handle.index];
    if (s->ref_count == 0U) { rmj_mutex_unlock(&mgr->lock); return RMJ_ERR_INVALID_STATE; }
    s->ref_count--;
    rmj_mutex_unlock(&mgr->lock);
    return RMJ_OK;
}

rmj_result rmj_asset_unload(rmj_asset_manager* mgr, rmj_asset_h handle) {
    if (!mgr) return RMJ_ERR_INVALID_ARG;
    rmj_mutex_lock(&mgr->lock);
    rmj_result vr = rmj_handle_pool_validate(&mgr->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) { rmj_mutex_unlock(&mgr->lock); return vr; }
    rmj_asset_slot* s = &mgr->slots[handle.handle.index];
    if (s->ref_count > 0U) { rmj_mutex_unlock(&mgr->lock); return RMJ_ERR_INVALID_STATE; }

    /* Reverse-dependency guard: cannot unload while another active asset depends on it */
    for (rmj_u32 i = 0U; i < mgr->max_assets; ++i) {
        if (i == handle.handle.index || !mgr->slots[i].active) continue;
        const rmj_asset_slot* other = &mgr->slots[i];
        for (rmj_u32 d = 0U; d < other->dep_count; ++d) {
            if (other->deps[d].value == s->id.value) {
                rmj_mutex_unlock(&mgr->lock);
                return RMJ_ERR_INVALID_STATE;
            }
        }
    }

    amap_remove(mgr->id_map, mgr->id_map_cap, s->id.value, &mgr->tombstones);
    void* old_payload = s->payload;
    rmj_asset_payload_destroy_fn old_fn = s->destroy_fn;
    memset(s, 0, sizeof(*s));
    rmj_result fr = rmj_handle_pool_free(&mgr->handles, handle.handle);
    rmj_mutex_unlock(&mgr->lock);
    if (old_payload && old_fn) old_fn(old_payload, mgr->alloc);
    return fr;
}

rmj_result rmj_asset_validate(const rmj_asset_manager* mgr, rmj_asset_h handle) {
    if (!mgr) return RMJ_ERR_INVALID_ARG;
    rmj_mutex_lock(&((rmj_asset_manager*)mgr)->lock);
    rmj_result r = rmj_handle_pool_validate(&mgr->handles, handle.handle);
    rmj_mutex_unlock(&((rmj_asset_manager*)mgr)->lock);
    return r;
}

rmj_asset_state rmj_asset_get_state(const rmj_asset_manager* mgr, rmj_asset_h handle) {
    if (!mgr) return RMJ_ASSET_STATE_UNLOADED;
    rmj_mutex_lock(&((rmj_asset_manager*)mgr)->lock);
    rmj_asset_state st = rmj_result_is_ok(rmj_handle_pool_validate(&mgr->handles, handle.handle))
        ? mgr->slots[handle.handle.index].state : RMJ_ASSET_STATE_UNLOADED;
    rmj_mutex_unlock(&((rmj_asset_manager*)mgr)->lock);
    return st;
}

rmj_asset_type rmj_asset_get_type(const rmj_asset_manager* mgr, rmj_asset_h handle) {
    if (!mgr) return RMJ_ASSET_NONE;
    rmj_mutex_lock(&((rmj_asset_manager*)mgr)->lock);
    rmj_asset_type ty = rmj_result_is_ok(rmj_handle_pool_validate(&mgr->handles, handle.handle))
        ? mgr->slots[handle.handle.index].type : RMJ_ASSET_NONE;
    rmj_mutex_unlock(&((rmj_asset_manager*)mgr)->lock);
    return ty;
}

const void* rmj_asset_get_payload(const rmj_asset_manager* mgr, rmj_asset_h handle) {
    if (!mgr) return NULL;
    rmj_mutex_lock(&((rmj_asset_manager*)mgr)->lock);
    const void* p = rmj_result_is_ok(rmj_handle_pool_validate(&mgr->handles, handle.handle))
        ? mgr->slots[handle.handle.index].payload : NULL;
    rmj_mutex_unlock(&((rmj_asset_manager*)mgr)->lock);
    return p;
}

rmj_u32 rmj_asset_get_ref_count(const rmj_asset_manager* mgr, rmj_asset_h handle) {
    if (!mgr) return 0U;
    rmj_mutex_lock(&((rmj_asset_manager*)mgr)->lock);
    rmj_u32 rc = rmj_result_is_ok(rmj_handle_pool_validate(&mgr->handles, handle.handle))
        ? mgr->slots[handle.handle.index].ref_count : 0U;
    rmj_mutex_unlock(&((rmj_asset_manager*)mgr)->lock);
    return rc;
}

rmj_u32 rmj_asset_get_dep_count(const rmj_asset_manager* mgr, rmj_asset_h handle) {
    if (!mgr) return 0U;
    rmj_mutex_lock(&((rmj_asset_manager*)mgr)->lock);
    rmj_u32 dc = rmj_result_is_ok(rmj_handle_pool_validate(&mgr->handles, handle.handle))
        ? mgr->slots[handle.handle.index].dep_count : 0U;
    rmj_mutex_unlock(&((rmj_asset_manager*)mgr)->lock);
    return dc;
}

/* ---- Mesh Payload & Cooked .rmjmesh v2 Codec (auto-migrates v1) ---- */

void rmj_mesh_payload_destroy(rmj_mesh_payload* mesh, const rmj_allocator* alloc) {
    if (!mesh) return;
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    if (mesh->vertices) {
        rmj_free_aligned(a, mesh->vertices, sizeof(rmj_vertex) * (rmj_usize)mesh->vertex_count,
                         RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    }
    if (mesh->indices) {
        rmj_free_aligned(a, mesh->indices, sizeof(rmj_u32) * (rmj_usize)mesh->index_count,
                         RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    }
    if (mesh->morph_targets && mesh->morph_target_count > 0U) {
        for (rmj_u32 ti = 0U; ti < mesh->morph_target_count; ++ti) {
            rmj_morph_target_payload* mt = &mesh->morph_targets[ti];
            rmj_usize mv = (rmj_usize)mt->vertex_count;
            if (mt->delta_pos && mv > 0U) {
                rmj_free_aligned(a, mt->delta_pos, sizeof(rmj_vec3) * mv, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            }
            if (mt->delta_normal && mv > 0U) {
                rmj_free_aligned(a, mt->delta_normal, sizeof(rmj_vec3) * mv, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            }
            if (mt->delta_tangent && mv > 0U) {
                rmj_free_aligned(a, mt->delta_tangent, sizeof(rmj_vec3) * mv, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            }
        }
        rmj_free_aligned(a, mesh->morph_targets,
                         sizeof(rmj_morph_target_payload) * (rmj_usize)mesh->morph_target_count,
                         RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    }
    memset(mesh, 0, sizeof(*mesh));
}

void rmj_mesh_payload_recompute_bounds(rmj_mesh_payload* mesh) {
    if (!mesh) return;
    if (!mesh->vertices || mesh->vertex_count == 0U) {
        mesh->bounds = (rmj_aabb){ { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f } };
        return;
    }
    rmj_aabb b = rmj_aabb_empty();
    bool any = false;
    for (rmj_u32 i = 0U; i < mesh->vertex_count; ++i) {
        rmj_vec3 p = mesh->vertices[i].pos;
        if (!f32s_all_finite(&p.x, 3U)) continue;
        b = rmj_aabb_expand_point(b, p);
        any = true;
    }
    mesh->bounds = any ? b : (rmj_aabb){ { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f } };
}

static bool vertex_is_finite(const rmj_vertex* v) {
    return f32s_all_finite(&v->pos.x, 3U) &&
           f32s_all_finite(&v->normal.x, 3U) &&
           f32s_all_finite(&v->tangent.x, 4U) &&
           f32s_all_finite(&v->uv.x, 2U) &&
           f32s_all_finite(&v->uv1.x, 2U) &&
           f32s_all_finite(&v->color.x, 4U) &&
           f32s_all_finite(v->weights, 4U);
}

rmj_result rmj_mesh_cook_binary(
    const rmj_mesh_payload* mesh,
    const rmj_allocator* alloc,
    rmj_u8** out_buf,
    rmj_usize* out_size
) {
    if (!mesh || !out_buf || !out_size ||
        (mesh->vertex_count > 0U && !mesh->vertices) ||
        (mesh->index_count > 0U && (!mesh->indices || mesh->vertex_count == 0U)) ||
        (mesh->index_count % 3U) != 0U ||
        mesh->vertex_count > RMJ_MAX_COOKED_VERTS ||
        mesh->index_count > RMJ_MAX_COOKED_INDICES ||
        (mesh->morph_target_count > 0U && !mesh->morph_targets) ||
        mesh->morph_target_count > 256U) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!f32s_all_finite(&mesh->bounds.min.x, 3U) || !f32s_all_finite(&mesh->bounds.max.x, 3U)) {
        return RMJ_ERR_INVALID_ARG;
    }
    for (rmj_u32 i = 0U; i < mesh->vertex_count; ++i) {
        if (!vertex_is_finite(&mesh->vertices[i])) return RMJ_ERR_INVALID_ARG;
    }
    for (rmj_u32 i = 0U; i < mesh->index_count; ++i) {
        if (mesh->indices[i] >= mesh->vertex_count) {
            return RMJ_ERR_INVALID_ARG;
        }
    }

    for (rmj_u32 ti = 0U; ti < mesh->morph_target_count; ++ti) {
        const rmj_morph_target_payload* mt = &mesh->morph_targets[ti];
        if (mt->vertex_count != 0U && mt->vertex_count != mesh->vertex_count) {
            return RMJ_ERR_INVALID_ARG;
        }
        for (rmj_u32 v = 0U; v < mesh->vertex_count; ++v) {
            if (mt->delta_pos && !f32s_all_finite(&mt->delta_pos[v].x, 3U)) return RMJ_ERR_INVALID_ARG;
            if (mt->delta_normal && !f32s_all_finite(&mt->delta_normal[v].x, 3U)) return RMJ_ERR_INVALID_ARG;
            if (mt->delta_tangent && !f32s_all_finite(&mt->delta_tangent[v].x, 3U)) return RMJ_ERR_INVALID_ARG;
        }
    }

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_bin_writer w;
    rmj_result r = rmj_bin_writer_init(&w, a, 256U);
    if (!rmj_result_is_ok(r)) return r;

    (void)rmj_bin_writer_write_u32(&w, mesh->vertex_count);
    (void)rmj_bin_writer_write_u32(&w, mesh->index_count);
    (void)rmj_bin_writer_write_u64(&w, mesh->material_id.value);
    (void)rmj_bin_writer_write_f32(&w, mesh->bounds.min.x);
    (void)rmj_bin_writer_write_f32(&w, mesh->bounds.min.y);
    (void)rmj_bin_writer_write_f32(&w, mesh->bounds.min.z);
    (void)rmj_bin_writer_write_f32(&w, mesh->bounds.max.x);
    (void)rmj_bin_writer_write_f32(&w, mesh->bounds.max.y);
    (void)rmj_bin_writer_write_f32(&w, mesh->bounds.max.z);

    for (rmj_u32 i = 0U; i < mesh->vertex_count; ++i) {
        const rmj_vertex* v = &mesh->vertices[i];
        (void)rmj_bin_writer_write_f32(&w, v->pos.x);
        (void)rmj_bin_writer_write_f32(&w, v->pos.y);
        (void)rmj_bin_writer_write_f32(&w, v->pos.z);
        (void)rmj_bin_writer_write_f32(&w, v->normal.x);
        (void)rmj_bin_writer_write_f32(&w, v->normal.y);
        (void)rmj_bin_writer_write_f32(&w, v->normal.z);
        (void)rmj_bin_writer_write_f32(&w, v->tangent.x);
        (void)rmj_bin_writer_write_f32(&w, v->tangent.y);
        (void)rmj_bin_writer_write_f32(&w, v->tangent.z);
        (void)rmj_bin_writer_write_f32(&w, v->tangent.w);
        (void)rmj_bin_writer_write_f32(&w, v->uv.x);
        (void)rmj_bin_writer_write_f32(&w, v->uv.y);
        (void)rmj_bin_writer_write_f32(&w, v->uv1.x);
        (void)rmj_bin_writer_write_f32(&w, v->uv1.y);
        (void)rmj_bin_writer_write_f32(&w, v->color.x);
        (void)rmj_bin_writer_write_f32(&w, v->color.y);
        (void)rmj_bin_writer_write_f32(&w, v->color.z);
        (void)rmj_bin_writer_write_f32(&w, v->color.w);
        for (rmj_u32 k = 0U; k < 4U; ++k) {
            (void)rmj_bin_writer_write_u16(&w, v->joints[k]);
        }
        (void)rmj_bin_writer_write_f32(&w, v->weights[0]);
        (void)rmj_bin_writer_write_f32(&w, v->weights[1]);
        (void)rmj_bin_writer_write_f32(&w, v->weights[2]);
        (void)rmj_bin_writer_write_f32(&w, v->weights[3]);
    }
    for (rmj_u32 i = 0U; i < mesh->index_count; ++i) {
        (void)rmj_bin_writer_write_u32(&w, mesh->indices[i]);
    }
    /* RMJM v3 tail: morph targets */
    (void)rmj_bin_writer_write_u32(&w, mesh->morph_target_count);
    for (rmj_u32 ti = 0U; ti < mesh->morph_target_count; ++ti) {
        const rmj_morph_target_payload* mt = &mesh->morph_targets[ti];
        (void)rmj_bin_writer_write_str(&w, mt->name);
        rmj_u8 flags = (rmj_u8)((mt->delta_pos ? 1U : 0U) |
                                (mt->delta_normal ? 2U : 0U) |
                                (mt->delta_tangent ? 4U : 0U));
        (void)rmj_bin_writer_write_u8(&w, flags);
        if (mt->delta_pos) {
            for (rmj_u32 v = 0U; v < mesh->vertex_count; ++v) {
                (void)rmj_bin_writer_write_f32(&w, mt->delta_pos[v].x);
                (void)rmj_bin_writer_write_f32(&w, mt->delta_pos[v].y);
                (void)rmj_bin_writer_write_f32(&w, mt->delta_pos[v].z);
            }
        }
        if (mt->delta_normal) {
            for (rmj_u32 v = 0U; v < mesh->vertex_count; ++v) {
                (void)rmj_bin_writer_write_f32(&w, mt->delta_normal[v].x);
                (void)rmj_bin_writer_write_f32(&w, mt->delta_normal[v].y);
                (void)rmj_bin_writer_write_f32(&w, mt->delta_normal[v].z);
            }
        }
        if (mt->delta_tangent) {
            for (rmj_u32 v = 0U; v < mesh->vertex_count; ++v) {
                (void)rmj_bin_writer_write_f32(&w, mt->delta_tangent[v].x);
                (void)rmj_bin_writer_write_f32(&w, mt->delta_tangent[v].y);
                (void)rmj_bin_writer_write_f32(&w, mt->delta_tangent[v].z);
            }
        }
    }

    if (!rmj_result_is_ok(w.error)) {
        rmj_result err = w.error;
        rmj_bin_writer_destroy(&w);
        return err;
    }

    r = rmj_bin_pack_container(a, RMJ_COOKED_MESH_MAGIC, RMJ_COOKED_MESH_VERSION,
                               w.data, w.size, out_buf, out_size);
    rmj_bin_writer_destroy(&w);
    return r;
}

rmj_result rmj_mesh_load_cooked_binary(
    const rmj_u8* buf,
    rmj_usize buf_size,
    const rmj_allocator* alloc,
    rmj_mesh_payload* out_mesh
) {
    if (!buf || !out_mesh) return RMJ_ERR_INVALID_ARG;
    memset(out_mesh, 0, sizeof(*out_mesh));

    rmj_bin_header hdr;
    rmj_bin_reader rd;
    rmj_result r = rmj_bin_open_container(
        buf, buf_size, RMJ_COOKED_MESH_MAGIC,
        1U, RMJ_COOKED_MESH_VERSION, &hdr, &rd
    );
    if (!rmj_result_is_ok(r)) return r;

    rmj_u32 vc = 0U, ic = 0U;
    (void)rmj_bin_reader_read_u32(&rd, &vc);
    (void)rmj_bin_reader_read_u32(&rd, &ic);
    if (!rmj_result_is_ok(rd.error)) return rd.error;
    if (vc > RMJ_MAX_COOKED_VERTS || ic > RMJ_MAX_COOKED_INDICES ||
        (ic % 3U) != 0U || (ic > 0U && vc == 0U)) {
        return RMJ_ERR_CORRUPT_DATA;
    }

    /* Validate minimum payload byte size BEFORE allocating vertices/indices (blocks alloc DoS) */
    rmj_usize vert_wire_bytes = (hdr.version == 1U) ? RMJ_COOKED_VERT_WIRE_BYTES_V1 : RMJ_COOKED_VERT_WIRE_BYTES_V2;
    rmj_usize vert_wire = 0U, idx_wire = 0U;
    rmj_usize vert_mem = 0U, idx_mem = 0U;
    if (!rmj_mul_size_checked((rmj_usize)vc, vert_wire_bytes, &vert_wire) ||
        !rmj_mul_size_checked((rmj_usize)ic, sizeof(rmj_u32), &idx_wire) ||
        !rmj_mul_size_checked((rmj_usize)vc, sizeof(rmj_vertex), &vert_mem) ||
        !rmj_mul_size_checked((rmj_usize)ic, sizeof(rmj_u32), &idx_mem) ||
        RMJ_COOKED_HDR_TAIL_BYTES > SIZE_MAX - vert_wire ||
        (RMJ_COOKED_HDR_TAIL_BYTES + vert_wire) > SIZE_MAX - idx_wire) {
        return RMJ_ERR_CORRUPT_DATA;
    }
    rmj_usize base_rem = RMJ_COOKED_HDR_TAIL_BYTES + vert_wire + idx_wire;
    if (hdr.version <= 2U) {
        if (rd.size - rd.cursor != base_rem) return RMJ_ERR_CORRUPT_DATA;
    } else {
        if (rd.size - rd.cursor < base_rem + 4U) return RMJ_ERR_CORRUPT_DATA;
    }

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    (void)rmj_bin_reader_read_u64(&rd, &out_mesh->material_id.value);
    (void)rmj_bin_reader_read_f32(&rd, &out_mesh->bounds.min.x);
    (void)rmj_bin_reader_read_f32(&rd, &out_mesh->bounds.min.y);
    (void)rmj_bin_reader_read_f32(&rd, &out_mesh->bounds.min.z);
    (void)rmj_bin_reader_read_f32(&rd, &out_mesh->bounds.max.x);
    (void)rmj_bin_reader_read_f32(&rd, &out_mesh->bounds.max.y);
    (void)rmj_bin_reader_read_f32(&rd, &out_mesh->bounds.max.z);
    if (!rmj_result_is_ok(rd.error)) return rd.error;
    if (!f32s_all_finite(&out_mesh->bounds.min.x, 3U) || !f32s_all_finite(&out_mesh->bounds.max.x, 3U)) {
        memset(out_mesh, 0, sizeof(*out_mesh));
        return RMJ_ERR_CORRUPT_DATA;
    }

    if (vc > 0U) {
        out_mesh->vertices = (rmj_vertex*)rmj_alloc_aligned(
            a, vert_mem, _Alignof(rmj_vertex),
            RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS
        );
        if (!out_mesh->vertices) { memset(out_mesh, 0, sizeof(*out_mesh)); return RMJ_ERR_OUT_OF_MEMORY; }
        out_mesh->vertex_count = vc;
    }
    if (ic > 0U) {
        out_mesh->indices = (rmj_u32*)rmj_alloc_aligned(
            a, idx_mem, _Alignof(rmj_u32),
            RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS
        );
        if (!out_mesh->indices) {
            rmj_mesh_payload_destroy(out_mesh, a);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        out_mesh->index_count = ic;
    }

    for (rmj_u32 i = 0U; i < vc; ++i) {
        rmj_vertex* v = &out_mesh->vertices[i];
        (void)rmj_bin_reader_read_f32(&rd, &v->pos.x);
        (void)rmj_bin_reader_read_f32(&rd, &v->pos.y);
        (void)rmj_bin_reader_read_f32(&rd, &v->pos.z);
        (void)rmj_bin_reader_read_f32(&rd, &v->normal.x);
        (void)rmj_bin_reader_read_f32(&rd, &v->normal.y);
        (void)rmj_bin_reader_read_f32(&rd, &v->normal.z);
        if (hdr.version >= 2U) {
            (void)rmj_bin_reader_read_f32(&rd, &v->tangent.x);
            (void)rmj_bin_reader_read_f32(&rd, &v->tangent.y);
            (void)rmj_bin_reader_read_f32(&rd, &v->tangent.z);
            (void)rmj_bin_reader_read_f32(&rd, &v->tangent.w);
            (void)rmj_bin_reader_read_f32(&rd, &v->uv.x);
            (void)rmj_bin_reader_read_f32(&rd, &v->uv.y);
            (void)rmj_bin_reader_read_f32(&rd, &v->uv1.x);
            (void)rmj_bin_reader_read_f32(&rd, &v->uv1.y);
            (void)rmj_bin_reader_read_f32(&rd, &v->color.x);
            (void)rmj_bin_reader_read_f32(&rd, &v->color.y);
            (void)rmj_bin_reader_read_f32(&rd, &v->color.z);
            (void)rmj_bin_reader_read_f32(&rd, &v->color.w);
            for (rmj_u32 k = 0U; k < 4U; ++k) {
                (void)rmj_bin_reader_read_u16(&rd, &v->joints[k]);
            }
        } else {
            /* Auto-migrate .rmjmesh v1 -> v3 */
            v->tangent = rmj_v4(1.0f, 0.0f, 0.0f, 1.0f);
            (void)rmj_bin_reader_read_f32(&rd, &v->uv.x);
            (void)rmj_bin_reader_read_f32(&rd, &v->uv.y);
            v->uv1 = rmj_v2(0.0f, 0.0f);
            (void)rmj_bin_reader_read_f32(&rd, &v->color.x);
            (void)rmj_bin_reader_read_f32(&rd, &v->color.y);
            (void)rmj_bin_reader_read_f32(&rd, &v->color.z);
            (void)rmj_bin_reader_read_f32(&rd, &v->color.w);
            rmj_u8 j8[4] = { 0U, 0U, 0U, 0U };
            (void)rmj_bin_reader_read_bytes(&rd, j8, 4U);
            for (rmj_u32 k = 0U; k < 4U; ++k) v->joints[k] = (rmj_u16)j8[k];
        }
        (void)rmj_bin_reader_read_f32(&rd, &v->weights[0]);
        (void)rmj_bin_reader_read_f32(&rd, &v->weights[1]);
        (void)rmj_bin_reader_read_f32(&rd, &v->weights[2]);
        (void)rmj_bin_reader_read_f32(&rd, &v->weights[3]);
        if (!rmj_result_is_ok(rd.error) || !vertex_is_finite(v)) {
            rmj_mesh_payload_destroy(out_mesh, a);
            return RMJ_ERR_CORRUPT_DATA;
        }
    }
    for (rmj_u32 i = 0U; i < ic; ++i) {
        rmj_u32 idx = 0U;
        (void)rmj_bin_reader_read_u32(&rd, &idx);
        if (!rmj_result_is_ok(rd.error) || idx >= vc) {
            rmj_mesh_payload_destroy(out_mesh, a);
            return RMJ_ERR_CORRUPT_DATA;
        }
        out_mesh->indices[i] = idx;
    }

    if (hdr.version >= 3U) {
        rmj_u32 mtc = 0U;
        (void)rmj_bin_reader_read_u32(&rd, &mtc);
        if (!rmj_result_is_ok(rd.error) || mtc > 256U) {
            rmj_mesh_payload_destroy(out_mesh, a);
            return RMJ_ERR_CORRUPT_DATA;
        }
        if (mtc > 0U) {
            out_mesh->morph_targets = (rmj_morph_target_payload*)rmj_alloc_aligned(
                a, sizeof(rmj_morph_target_payload) * (rmj_usize)mtc,
                _Alignof(rmj_morph_target_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            if (!out_mesh->morph_targets) {
                rmj_mesh_payload_destroy(out_mesh, a);
                return RMJ_ERR_OUT_OF_MEMORY;
            }
            memset(out_mesh->morph_targets, 0, sizeof(rmj_morph_target_payload) * (rmj_usize)mtc);
            out_mesh->morph_target_count = mtc;
            for (rmj_u32 ti = 0U; ti < mtc; ++ti) {
                rmj_morph_target_payload* mt = &out_mesh->morph_targets[ti];
                mt->vertex_count = vc;
                rmj_u8 flags = 0U;
                if (!rmj_result_is_ok(rmj_bin_reader_read_str(&rd, mt->name, RMJ_ASSET_NAME_CAP)) ||
                    !rmj_result_is_ok(rmj_bin_reader_read_u8(&rd, &flags)) || (flags & ~7U) != 0U) {
                    rmj_mesh_payload_destroy(out_mesh, a);
                    return RMJ_ERR_CORRUPT_DATA;
                }
                for (int slot = 0; slot < 3; ++slot) {
                    if ((flags & (1U << slot)) == 0U || vc == 0U) continue;
                    rmj_usize need_bytes = 0U;
                    if (!rmj_mul_size_checked((rmj_usize)vc, 12U, &need_bytes) ||
                        need_bytes > (rd.size - rd.cursor)) {
                        rmj_mesh_payload_destroy(out_mesh, a);
                        return RMJ_ERR_CORRUPT_DATA;
                    }
                    rmj_vec3* arr = (rmj_vec3*)rmj_alloc_aligned(
                        a, sizeof(rmj_vec3) * (rmj_usize)vc, _Alignof(rmj_vec3),
                        RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    if (!arr) { rmj_mesh_payload_destroy(out_mesh, a); return RMJ_ERR_OUT_OF_MEMORY; }
                    if (slot == 0) mt->delta_pos = arr;
                    else if (slot == 1) mt->delta_normal = arr;
                    else mt->delta_tangent = arr;
                    for (rmj_u32 v = 0U; v < vc; ++v) {
                        (void)rmj_bin_reader_read_f32(&rd, &arr[v].x);
                        (void)rmj_bin_reader_read_f32(&rd, &arr[v].y);
                        (void)rmj_bin_reader_read_f32(&rd, &arr[v].z);
                        if (!rmj_result_is_ok(rd.error) || !f32s_all_finite(&arr[v].x, 3U)) {
                            rmj_mesh_payload_destroy(out_mesh, a);
                            return RMJ_ERR_CORRUPT_DATA;
                        }
                    }
                }
            }
        }
    }

    if (rd.cursor != rd.size) {
        rmj_mesh_payload_destroy(out_mesh, a);
        return RMJ_ERR_CORRUPT_DATA;
    }
    return RMJ_OK;
}

#define RMJ_MAX_COOKED_TEX_DIM 8192U
#define RMJ_COOKED_TEX_HDR_BYTES 12U /* u32 width, u32 height, u32 flags */

void rmj_texture_payload_destroy(rmj_texture_payload* tex, const rmj_allocator* alloc) {
    if (!tex) return;
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_usize bytes = 0U;
    if (tex->pixels &&
        rmj_mul_size_checked((rmj_usize)tex->width, (rmj_usize)tex->height, &bytes) &&
        rmj_mul_size_checked(bytes, 4U, &bytes) && bytes > 0U) {
        rmj_free_aligned(a, tex->pixels, bytes, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    }
    memset(tex, 0, sizeof(*tex));
}

rmj_result rmj_texture_cook_binary(const rmj_texture_payload* tex, const rmj_allocator* alloc,
                                   rmj_u8** out_buf, rmj_usize* out_size) {
    if (!tex || !out_buf || !out_size || !tex->pixels ||
        tex->width == 0U || tex->height == 0U ||
        tex->width > RMJ_MAX_COOKED_TEX_DIM || tex->height > RMJ_MAX_COOKED_TEX_DIM) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_buf = NULL;
    *out_size = 0U;
    rmj_usize px_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)tex->width, (rmj_usize)tex->height, &px_bytes) ||
        !rmj_mul_size_checked(px_bytes, 4U, &px_bytes) ||
        px_bytes > SIZE_MAX - RMJ_COOKED_TEX_HDR_BYTES) {
        return RMJ_ERR_CAPACITY;
    }

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_bin_writer w;
    rmj_result r = rmj_bin_writer_init(&w, a, RMJ_COOKED_TEX_HDR_BYTES + px_bytes);
    if (!rmj_result_is_ok(r)) return r;

    (void)rmj_bin_writer_write_u32(&w, tex->width);
    (void)rmj_bin_writer_write_u32(&w, tex->height);
    (void)rmj_bin_writer_write_u32(&w, tex->is_srgb ? 1U : 0U);
    (void)rmj_bin_writer_write_bytes(&w, tex->pixels, px_bytes);
    if (!rmj_result_is_ok(w.error)) {
        rmj_result err = w.error;
        rmj_bin_writer_destroy(&w);
        return err;
    }
    r = rmj_bin_pack_container(a, RMJ_COOKED_TEX_MAGIC, RMJ_COOKED_TEX_VERSION,
                               w.data, w.size, out_buf, out_size);
    rmj_bin_writer_destroy(&w);
    return r;
}

rmj_result rmj_texture_load_cooked_binary(const rmj_u8* buf, rmj_usize buf_size,
                                          const rmj_allocator* alloc,
                                          rmj_texture_payload* out_tex) {
    if (!buf || !out_tex) return RMJ_ERR_INVALID_ARG;
    memset(out_tex, 0, sizeof(*out_tex));

    rmj_bin_header hdr;
    rmj_bin_reader rd;
    rmj_result r = rmj_bin_open_container(
        buf, buf_size, RMJ_COOKED_TEX_MAGIC,
        1U, RMJ_COOKED_TEX_VERSION, &hdr, &rd
    );
    if (!rmj_result_is_ok(r)) return r;

    rmj_u32 w = 0U, h = 0U, flags = 0U;
    (void)rmj_bin_reader_read_u32(&rd, &w);
    (void)rmj_bin_reader_read_u32(&rd, &h);
    (void)rmj_bin_reader_read_u32(&rd, &flags);
    if (!rmj_result_is_ok(rd.error)) return rd.error;
    if (w == 0U || h == 0U || w > RMJ_MAX_COOKED_TEX_DIM || h > RMJ_MAX_COOKED_TEX_DIM ||
        (flags & ~1U) != 0U) {
        return RMJ_ERR_CORRUPT_DATA;
    }

    rmj_usize px_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)w, (rmj_usize)h, &px_bytes) ||
        !rmj_mul_size_checked(px_bytes, 4U, &px_bytes) ||
        (rd.size - rd.cursor) != px_bytes) {
        return RMJ_ERR_CORRUPT_DATA;
    }

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_u8* pixels = (rmj_u8*)rmj_alloc_aligned(a, px_bytes, 16U, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    if (!pixels) return RMJ_ERR_OUT_OF_MEMORY;
    (void)rmj_bin_reader_read_bytes(&rd, pixels, px_bytes);
    if (!rmj_result_is_ok(rd.error) || rd.cursor != rd.size) {
        rmj_free_aligned(a, pixels, px_bytes, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        return RMJ_ERR_CORRUPT_DATA;
    }
    out_tex->pixels = pixels;
    out_tex->width = w;
    out_tex->height = h;
    out_tex->is_srgb = (flags & 1U) != 0U;
    return RMJ_OK;
}
