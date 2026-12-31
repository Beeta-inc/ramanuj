#include "reflect_internal.h"

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define RMJ_REFLECT_STR_MAX 256U

typedef struct rmj_hash_slot {
    rmj_u64 key;
    rmj_u32 index;
    rmj_u8 state; /* 0 = empty, 1 = occupied, 2 = tombstone */
} rmj_hash_slot;

typedef struct rmj_enum_entry_owned {
    rmj_type_id type_id;
    rmj_module_id module_id;
    bool alive;
    char* name;
    rmj_enum_entry* entries;
    char** entry_strs; /* 4 strings per entry: name, display, tooltip, alias */
    rmj_enum_desc desc;
} rmj_enum_entry_owned;

typedef struct rmj_type_entry_owned {
    rmj_type_id type_id;
    rmj_module_id module_id;
    bool alive;
    char* name;
    char* category;
    char* tooltip;
    void* default_instance;
    rmj_usize default_size;
    rmj_field_desc* fields;
    char** field_strs; /* 8 strings per field */
    rmj_method_desc* methods;
    char** method_strs; /* 3 strings per method */
    rmj_param_desc** method_params;
    char*** method_param_names;
    rmj_type_desc desc;
} rmj_type_entry_owned;

struct rmj_reflect_registry {
    const rmj_allocator* alloc;
    rmj_type_entry_owned* types;
    rmj_u32 type_count;
    rmj_u32 type_cap;
    rmj_u32 live_types;
    rmj_u32 type_tombstones;

    rmj_enum_entry_owned* enums;
    rmj_u32 enum_count;
    rmj_u32 enum_cap;
    rmj_u32 live_enums;
    rmj_u32 enum_tombstones;

    rmj_hash_slot* type_map;
    rmj_u32 type_map_cap;
    rmj_hash_slot* enum_map;
    rmj_u32 enum_map_cap;
};

/* ---- Deterministic FNV-1a 64-bit ---- */

rmj_u64 rmj_hash_fnv1a_64(const void* data, rmj_usize size) {
    if (!data && size > 0U) return 0ULL;
    const rmj_u8* bytes = (const rmj_u8*)data;
    rmj_u64 h = 14695981039346656037ULL;
    for (rmj_usize i = 0U; i < size; ++i) {
        h ^= (rmj_u64)bytes[i];
        h *= 1099511628211ULL;
    }
    return h;
}

rmj_u64 rmj_hash_cstr_64(const char* str) {
    if (!str) return 0ULL;
    return rmj_hash_fnv1a_64(str, strlen(str));
}

/* ---- Allocation Helpers ---- */

static bool dup_opt_str(const rmj_allocator* a, const char* src, char** out_str) {
    *out_str = NULL;
    if (!src) return true;
    rmj_usize len = strlen(src) + 1U;
    char* p = (char*)rmj_alloc_aligned(a, len, 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    if (!p) return false;
    memcpy(p, src, len);
    *out_str = p;
    return true;
}

static void free_str(const rmj_allocator* a, char* s) {
    if (!s) return;
    rmj_free_aligned(a, s, strlen(s) + 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
}

static rmj_u32 next_pow2(rmj_u32 v) {
    if (v > (1U << 31U)) return 0U; /* overflow */
    rmj_u32 p = 16U;
    while (p < v) {
        if (p >= (1U << 31U)) return 0U;
        p *= 2U;
    }
    return p;
}

static bool hmap_insert(rmj_hash_slot* map, rmj_u32 cap, rmj_u64 key, rmj_u32 index, rmj_u32* tomb_counter) {
    if (!map || cap == 0U || !RMJ_IS_POW2(cap)) return false;
    rmj_u32 mask = cap - 1U;
    rmj_u32 pos = (rmj_u32)(key & (rmj_u64)mask);
    rmj_u32 first_tomb = UINT32_MAX;
    for (rmj_u32 i = 0U; i < cap; ++i) {
        rmj_hash_slot* s = &map[pos];
        if (s->state == 0U) {
            if (first_tomb != UINT32_MAX) {
                s = &map[first_tomb];
                if (tomb_counter && *tomb_counter > 0U) (*tomb_counter)--;
            }
            s->key = key; s->index = index; s->state = 1U;
            return true;
        }
        if (s->state == 2U && first_tomb == UINT32_MAX) first_tomb = pos;
        if (s->state == 1U && s->key == key) { s->index = index; return true; }
        pos = (pos + 1U) & mask;
    }
    if (first_tomb != UINT32_MAX) {
        rmj_hash_slot* s = &map[first_tomb];
        if (tomb_counter && *tomb_counter > 0U) (*tomb_counter)--;
        s->key = key; s->index = index; s->state = 1U;
        return true;
    }
    return false;
}

static bool hmap_find(const rmj_hash_slot* map, rmj_u32 cap, rmj_u64 key, rmj_u32* out_idx) {
    if (!map || cap == 0U || !RMJ_IS_POW2(cap)) return false;
    rmj_u32 mask = cap - 1U;
    rmj_u32 pos = (rmj_u32)(key & (rmj_u64)mask);
    for (rmj_u32 i = 0U; i < cap; ++i) {
        const rmj_hash_slot* s = &map[pos];
        if (s->state == 0U) return false;
        if (s->state == 1U && s->key == key) { *out_idx = s->index; return true; }
        pos = (pos + 1U) & mask;
    }
    return false;
}

static void hmap_remove(rmj_hash_slot* map, rmj_u32 cap, rmj_u64 key, rmj_u32* tomb_counter) {
    if (!map || cap == 0U || !RMJ_IS_POW2(cap)) return;
    rmj_u32 mask = cap - 1U;
    rmj_u32 pos = (rmj_u32)(key & (rmj_u64)mask);
    for (rmj_u32 i = 0U; i < cap; ++i) {
        rmj_hash_slot* s = &map[pos];
        if (s->state == 0U) return;
        if (s->state == 1U && s->key == key) {
            s->state = 2U;
            if (tomb_counter) (*tomb_counter)++;
            return;
        }
        pos = (pos + 1U) & mask;
    }
}

static rmj_result rehash_type_map(rmj_reflect_registry* reg, rmj_u32 new_mcap) {
    if (new_mcap == 0U || !RMJ_IS_POW2(new_mcap)) return RMJ_ERR_CAPACITY;
    rmj_usize bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)new_mcap, sizeof(rmj_hash_slot), &bytes)) return RMJ_ERR_CAPACITY;
    rmj_hash_slot* nm = (rmj_hash_slot*)rmj_alloc_aligned(
        reg->alloc, bytes, _Alignof(rmj_hash_slot), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
    );
    if (!nm) return RMJ_ERR_OUT_OF_MEMORY;
    memset(nm, 0, bytes);
    for (rmj_u32 i = 0U; i < reg->type_count; ++i) {
        if (reg->types[i].alive) {
            (void)hmap_insert(nm, new_mcap, reg->types[i].type_id, i, NULL);
        }
    }
    if (reg->type_map) {
        rmj_free_aligned(reg->alloc, reg->type_map, sizeof(rmj_hash_slot) * (rmj_usize)reg->type_map_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    }
    reg->type_map = nm;
    reg->type_map_cap = new_mcap;
    reg->type_tombstones = 0U;
    return RMJ_OK;
}

static rmj_result rehash_enum_map(rmj_reflect_registry* reg, rmj_u32 new_mcap) {
    if (new_mcap == 0U || !RMJ_IS_POW2(new_mcap)) return RMJ_ERR_CAPACITY;
    rmj_usize bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)new_mcap, sizeof(rmj_hash_slot), &bytes)) return RMJ_ERR_CAPACITY;
    rmj_hash_slot* nm = (rmj_hash_slot*)rmj_alloc_aligned(
        reg->alloc, bytes, _Alignof(rmj_hash_slot), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
    );
    if (!nm) return RMJ_ERR_OUT_OF_MEMORY;
    memset(nm, 0, bytes);
    for (rmj_u32 i = 0U; i < reg->enum_count; ++i) {
        if (reg->enums[i].alive) {
            (void)hmap_insert(nm, new_mcap, reg->enums[i].type_id, i, NULL);
        }
    }
    if (reg->enum_map) {
        rmj_free_aligned(reg->alloc, reg->enum_map, sizeof(rmj_hash_slot) * (rmj_usize)reg->enum_map_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    }
    reg->enum_map = nm;
    reg->enum_map_cap = new_mcap;
    reg->enum_tombstones = 0U;
    return RMJ_OK;
}

static rmj_result grow_type_storage(rmj_reflect_registry* reg) {
    if (reg->type_cap > UINT32_MAX / 2U) return RMJ_ERR_CAPACITY;
    rmj_u32 new_cap = reg->type_cap ? reg->type_cap * 2U : 64U;
    if (new_cap > UINT32_MAX / 2U) return RMJ_ERR_CAPACITY;
    rmj_u32 new_mcap = next_pow2(new_cap * 2U);
    if (new_mcap == 0U) return RMJ_ERR_CAPACITY;

    rmj_usize old_b = 0U, new_b = 0U, map_b = 0U;
    if (!rmj_mul_size_checked((rmj_usize)reg->type_cap, sizeof(rmj_type_entry_owned), &old_b) ||
        !rmj_mul_size_checked((rmj_usize)new_cap, sizeof(rmj_type_entry_owned), &new_b) ||
        !rmj_mul_size_checked((rmj_usize)new_mcap, sizeof(rmj_hash_slot), &map_b)) {
        return RMJ_ERR_CAPACITY;
    }
    rmj_type_entry_owned* nt = (rmj_type_entry_owned*)rmj_realloc_aligned(
        reg->alloc, reg->types, old_b, new_b,
        _Alignof(rmj_type_entry_owned), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
    );
    if (!nt) return RMJ_ERR_OUT_OF_MEMORY;
    memset(nt + reg->type_cap, 0, sizeof(rmj_type_entry_owned) * (rmj_usize)(new_cap - reg->type_cap));
    reg->types = nt;
    reg->type_cap = new_cap;
    return rehash_type_map(reg, new_mcap);
}

static rmj_result grow_enum_storage(rmj_reflect_registry* reg) {
    if (reg->enum_cap > UINT32_MAX / 2U) return RMJ_ERR_CAPACITY;
    rmj_u32 new_cap = reg->enum_cap ? reg->enum_cap * 2U : 32U;
    if (new_cap > UINT32_MAX / 2U) return RMJ_ERR_CAPACITY;
    rmj_u32 new_mcap = next_pow2(new_cap * 2U);
    if (new_mcap == 0U) return RMJ_ERR_CAPACITY;

    rmj_usize old_b = 0U, new_b = 0U, map_b = 0U;
    if (!rmj_mul_size_checked((rmj_usize)reg->enum_cap, sizeof(rmj_enum_entry_owned), &old_b) ||
        !rmj_mul_size_checked((rmj_usize)new_cap, sizeof(rmj_enum_entry_owned), &new_b) ||
        !rmj_mul_size_checked((rmj_usize)new_mcap, sizeof(rmj_hash_slot), &map_b)) {
        return RMJ_ERR_CAPACITY;
    }
    rmj_enum_entry_owned* ne = (rmj_enum_entry_owned*)rmj_realloc_aligned(
        reg->alloc, reg->enums, old_b, new_b,
        _Alignof(rmj_enum_entry_owned), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
    );
    if (!ne) return RMJ_ERR_OUT_OF_MEMORY;
    memset(ne + reg->enum_cap, 0, sizeof(rmj_enum_entry_owned) * (rmj_usize)(new_cap - reg->enum_cap));
    reg->enums = ne;
    reg->enum_cap = new_cap;
    return rehash_enum_map(reg, new_mcap);
}

static void destroy_enum_owned(const rmj_allocator* a, rmj_enum_entry_owned* e) {
    free_str(a, e->name);
    if (e->entry_strs) {
        rmj_usize n = (rmj_usize)e->desc.entry_count * 4U;
        for (rmj_usize i = 0U; i < n; ++i) free_str(a, e->entry_strs[i]);
        rmj_free_aligned(a, e->entry_strs, sizeof(char*) * n,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    }
    if (e->entries) {
        rmj_free_aligned(a, e->entries, sizeof(rmj_enum_entry) * (rmj_usize)e->desc.entry_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    }
    memset(e, 0, sizeof(*e));
}

static void destroy_type_owned(const rmj_allocator* a, rmj_type_entry_owned* t) {
    free_str(a, t->name);
    free_str(a, t->category);
    free_str(a, t->tooltip);
    if (t->default_instance) {
        if (t->desc.destruct) t->desc.destruct(t->default_instance);
        rmj_free_aligned(a, t->default_instance, t->default_size,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    }
    if (t->field_strs) {
        rmj_usize n = (rmj_usize)t->desc.field_count * 8U;
        for (rmj_usize i = 0U; i < n; ++i) free_str(a, t->field_strs[i]);
        rmj_free_aligned(a, t->field_strs, sizeof(char*) * n,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    }
    if (t->fields) {
        rmj_free_aligned(a, t->fields, sizeof(rmj_field_desc) * (rmj_usize)t->desc.field_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    }
    if (t->methods) {
        for (rmj_u32 i = 0U; i < t->desc.method_count; ++i) {
            rmj_u32 pc = t->methods[i].param_count;
            if (t->method_param_names && t->method_param_names[i]) {
                for (rmj_u32 p = 0U; p < pc; ++p) free_str(a, t->method_param_names[i][p]);
                rmj_free_aligned(a, t->method_param_names[i], sizeof(char*) * (rmj_usize)pc,
                                 RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
            }
            if (t->method_params && t->method_params[i]) {
                rmj_free_aligned(a, t->method_params[i], sizeof(rmj_param_desc) * (rmj_usize)pc,
                                 RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
            }
        }
        if (t->method_param_names) {
            rmj_free_aligned(a, t->method_param_names, sizeof(char**) * (rmj_usize)t->desc.method_count,
                             RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
        }
        if (t->method_params) {
            rmj_free_aligned(a, t->method_params, sizeof(rmj_param_desc*) * (rmj_usize)t->desc.method_count,
                             RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
        }
        if (t->method_strs) {
            rmj_usize n = (rmj_usize)t->desc.method_count * 3U;
            for (rmj_usize i = 0U; i < n; ++i) free_str(a, t->method_strs[i]);
            rmj_free_aligned(a, t->method_strs, sizeof(char*) * n,
                             RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
        }
        rmj_free_aligned(a, t->methods, sizeof(rmj_method_desc) * (rmj_usize)t->desc.method_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    }
    memset(t, 0, sizeof(*t));
}

/* ---- Registry Lifecycle ---- */

rmj_result rmj_reflect_create(const rmj_allocator* alloc, rmj_u32 initial_capacity,
                              rmj_reflect_registry** out_reg) {
    if (!out_reg) return RMJ_ERR_INVALID_ARG;
    *out_reg = NULL;
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_reflect_registry* reg = (rmj_reflect_registry*)rmj_alloc_aligned(
        a, sizeof(rmj_reflect_registry), _Alignof(rmj_reflect_registry),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
    );
    if (!reg) return RMJ_ERR_OUT_OF_MEMORY;
    memset(reg, 0, sizeof(*reg));
    reg->alloc = a;

    rmj_u32 tcap = initial_capacity ? initial_capacity : 64U;
    if (tcap > UINT32_MAX / 2U) { rmj_reflect_destroy(reg); return RMJ_ERR_CAPACITY; }
    rmj_u32 tmcap = next_pow2(tcap * 2U);
    if (tmcap == 0U) { rmj_reflect_destroy(reg); return RMJ_ERR_CAPACITY; }
    rmj_usize tb = 0U, tmb = 0U;
    if (!rmj_mul_size_checked((rmj_usize)tcap, sizeof(rmj_type_entry_owned), &tb) ||
        !rmj_mul_size_checked((rmj_usize)tmcap, sizeof(rmj_hash_slot), &tmb)) {
        rmj_reflect_destroy(reg);
        return RMJ_ERR_CAPACITY;
    }
    reg->types = (rmj_type_entry_owned*)rmj_alloc_aligned(
        a, tb, _Alignof(rmj_type_entry_owned), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
    );
    reg->type_map = (rmj_hash_slot*)rmj_alloc_aligned(
        a, tmb, _Alignof(rmj_hash_slot), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
    );
    if (!reg->types || !reg->type_map) { rmj_reflect_destroy(reg); return RMJ_ERR_OUT_OF_MEMORY; }
    memset(reg->types, 0, tb);
    memset(reg->type_map, 0, tmb);
    reg->type_cap = tcap;
    reg->type_map_cap = tmcap;

    rmj_u32 ecap = 32U;
    rmj_u32 emcap = next_pow2(ecap * 2U);
    reg->enums = (rmj_enum_entry_owned*)rmj_alloc_aligned(
        a, sizeof(rmj_enum_entry_owned) * (rmj_usize)ecap,
        _Alignof(rmj_enum_entry_owned), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
    );
    reg->enum_map = (rmj_hash_slot*)rmj_alloc_aligned(
        a, sizeof(rmj_hash_slot) * (rmj_usize)emcap,
        _Alignof(rmj_hash_slot), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
    );
    if (!reg->enums || !reg->enum_map) { rmj_reflect_destroy(reg); return RMJ_ERR_OUT_OF_MEMORY; }
    memset(reg->enums, 0, sizeof(rmj_enum_entry_owned) * (rmj_usize)ecap);
    memset(reg->enum_map, 0, sizeof(rmj_hash_slot) * (rmj_usize)emcap);
    reg->enum_cap = ecap;
    reg->enum_map_cap = emcap;

    *out_reg = reg;
    return RMJ_OK;
}

void rmj_reflect_destroy(rmj_reflect_registry* reg) {
    if (!reg) return;
    const rmj_allocator* a = reg->alloc;
    if (reg->types) {
        for (rmj_u32 i = 0U; i < reg->type_count; ++i) {
            if (reg->types[i].alive) destroy_type_owned(a, &reg->types[i]);
        }
        rmj_free_aligned(a, reg->types, sizeof(rmj_type_entry_owned) * (rmj_usize)reg->type_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    }
    if (reg->type_map) {
        rmj_free_aligned(a, reg->type_map, sizeof(rmj_hash_slot) * (rmj_usize)reg->type_map_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    }
    if (reg->enums) {
        for (rmj_u32 i = 0U; i < reg->enum_count; ++i) {
            if (reg->enums[i].alive) destroy_enum_owned(a, &reg->enums[i]);
        }
        rmj_free_aligned(a, reg->enums, sizeof(rmj_enum_entry_owned) * (rmj_usize)reg->enum_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    }
    if (reg->enum_map) {
        rmj_free_aligned(a, reg->enum_map, sizeof(rmj_hash_slot) * (rmj_usize)reg->enum_map_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    }
    rmj_free_aligned(a, reg, sizeof(*reg), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
}

/* ---- Enum Registration ---- */

static bool valid_enum_size(rmj_usize sz) {
    return sz == 1U || sz == 2U || sz == 4U || sz == 8U;
}

rmj_result rmj_reflect_register_enum(rmj_reflect_registry* reg, const rmj_enum_desc* desc,
                                     rmj_type_id* out_type_id) {
    if (!reg || !desc || desc->struct_size < sizeof(rmj_enum_desc) ||
        !desc->name || !desc->name[0] || strlen(desc->name) >= RMJ_REFLECT_STR_MAX ||
        (desc->entry_count > 0U && !desc->entries)) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_usize usz = desc->underlying_size ? desc->underlying_size : 4U;
    if (!valid_enum_size(usz)) return RMJ_ERR_INVALID_ARG;

    rmj_type_id tid = rmj_hash_cstr_64(desc->name);
    if (tid == RMJ_TYPE_ID_INVALID) return RMJ_ERR_INVALID_ARG;
    rmj_u32 existing = 0U;
    if (hmap_find(reg->enum_map, reg->enum_map_cap, tid, &existing)) return RMJ_ERR_INVALID_ARG;

    /* Find reusable dead slot or append */
    rmj_u32 slot = UINT32_MAX;
    for (rmj_u32 i = 0U; i < reg->enum_count; ++i) {
        if (!reg->enums[i].alive) { slot = i; break; }
    }
    if (slot == UINT32_MAX) {
        if (reg->enum_count >= reg->enum_cap) {
            rmj_result gr = grow_enum_storage(reg);
            if (!rmj_result_is_ok(gr)) return gr;
        }
        slot = reg->enum_count;
    }
    if (reg->enum_tombstones > reg->enum_map_cap / 4U) {
        rmj_result rr = rehash_enum_map(reg, reg->enum_map_cap);
        if (!rmj_result_is_ok(rr)) return rr;
    }

    rmj_enum_entry_owned* e = &reg->enums[slot];
    memset(e, 0, sizeof(*e));
    e->type_id = tid;
    e->module_id = desc->module_id ? desc->module_id : RMJ_MODULE_ENGINE;
    e->desc = *desc;
    e->desc.underlying_size = usz;
    e->desc.module_id = e->module_id;
    e->desc.entries = NULL;
    if (!dup_opt_str(reg->alloc, desc->name, &e->name)) return RMJ_ERR_OUT_OF_MEMORY;
    e->desc.name = e->name;

    if (desc->entry_count > 0U) {
        rmj_usize ent_b = 0U, str_cnt = 0U, str_b = 0U;
        if (!rmj_mul_size_checked((rmj_usize)desc->entry_count, sizeof(rmj_enum_entry), &ent_b) ||
            !rmj_mul_size_checked((rmj_usize)desc->entry_count, 4U, &str_cnt) ||
            !rmj_mul_size_checked(str_cnt, sizeof(char*), &str_b)) {
            destroy_enum_owned(reg->alloc, e);
            return RMJ_ERR_CAPACITY;
        }
        e->entries = (rmj_enum_entry*)rmj_alloc_aligned(
            reg->alloc, ent_b, _Alignof(rmj_enum_entry), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
        );
        if (!e->entries) {
            destroy_enum_owned(reg->alloc, e);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        memset(e->entries, 0, ent_b);
        e->entry_strs = (char**)rmj_alloc_aligned(
            reg->alloc, str_b, _Alignof(char*), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
        );
        if (!e->entry_strs) {
            destroy_enum_owned(reg->alloc, e);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        memset(e->entry_strs, 0, str_b);
        for (rmj_u32 i = 0U; i < desc->entry_count; ++i) {
            const rmj_enum_entry* se = &desc->entries[i];
            if (!se->name || !se->name[0]) {
                destroy_enum_owned(reg->alloc, e);
                return RMJ_ERR_INVALID_ARG;
            }
            for (rmj_u32 j = 0U; j < i; ++j) {
                if (strcmp(desc->entries[j].name, se->name) == 0) {
                    destroy_enum_owned(reg->alloc, e);
                    return RMJ_ERR_INVALID_ARG;
                }
            }
            rmj_u32 base = i * 4U;
            if (!dup_opt_str(reg->alloc, se->name, &e->entry_strs[base + 0U]) ||
                !dup_opt_str(reg->alloc, se->display_name, &e->entry_strs[base + 1U]) ||
                !dup_opt_str(reg->alloc, se->tooltip, &e->entry_strs[base + 2U]) ||
                !dup_opt_str(reg->alloc, se->deprecated_alias, &e->entry_strs[base + 3U])) {
                destroy_enum_owned(reg->alloc, e);
                return RMJ_ERR_OUT_OF_MEMORY;
            }
            e->entries[i].name = e->entry_strs[base + 0U];
            e->entries[i].display_name = e->entry_strs[base + 1U];
            e->entries[i].tooltip = e->entry_strs[base + 2U];
            e->entries[i].deprecated_alias = e->entry_strs[base + 3U];
            e->entries[i].value = se->value;
        }
        e->desc.entries = e->entries;
    }

    if (!hmap_insert(reg->enum_map, reg->enum_map_cap, tid, slot, &reg->enum_tombstones)) {
        destroy_enum_owned(reg->alloc, e);
        return RMJ_ERR_CAPACITY;
    }
    e->alive = true;
    if (slot == reg->enum_count) reg->enum_count++;
    reg->live_enums++;
    if (out_type_id) *out_type_id = tid;
    return RMJ_OK;
}

/* ---- Type Registration ---- */

rmj_result rmj_reflect_register(rmj_reflect_registry* reg, const rmj_type_desc* desc,
                                rmj_type_id* out_type_id) {
    if (!reg || !desc || desc->struct_size < sizeof(rmj_type_desc) ||
        !desc->name || !desc->name[0] || strlen(desc->name) >= RMJ_REFLECT_STR_MAX ||
        (desc->field_count > 0U && !desc->fields) ||
        (desc->method_count > 0U && !desc->methods)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (desc->alignment != 0U && (!RMJ_IS_POW2(desc->alignment) || desc->alignment > RMJ_MAX_ALLOC_ALIGN)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (desc->size == 0U && desc->field_count > 0U) return RMJ_ERR_INVALID_ARG;
    /* Prevent shallow-copy double-free when type owns destructible resources */
    if (desc->default_instance && desc->size > 0U && desc->destruct && !desc->copy) {
        return RMJ_ERR_INVALID_ARG;
    }

    rmj_type_id tid = rmj_hash_cstr_64(desc->name);
    if (tid == RMJ_TYPE_ID_INVALID) return RMJ_ERR_INVALID_ARG;
    rmj_u32 existing = 0U;
    if (hmap_find(reg->type_map, reg->type_map_cap, tid, &existing)) return RMJ_ERR_INVALID_ARG;
    if (desc->base_type_id != RMJ_TYPE_ID_INVALID) {
        if (desc->base_type_id == tid) return RMJ_ERR_INVALID_ARG;
        if (!rmj_reflect_find_by_id(reg, desc->base_type_id)) return RMJ_ERR_NOT_FOUND;
    }

    /* Find reusable dead slot or append */
    rmj_u32 slot = UINT32_MAX;
    for (rmj_u32 i = 0U; i < reg->type_count; ++i) {
        if (!reg->types[i].alive) { slot = i; break; }
    }
    if (slot == UINT32_MAX) {
        if (reg->type_count >= reg->type_cap) {
            rmj_result gr = grow_type_storage(reg);
            if (!rmj_result_is_ok(gr)) return gr;
        }
        slot = reg->type_count;
    }
    if (reg->type_tombstones > reg->type_map_cap / 4U) {
        rmj_result rr = rehash_type_map(reg, reg->type_map_cap);
        if (!rmj_result_is_ok(rr)) return rr;
    }

    rmj_type_entry_owned* t = &reg->types[slot];
    memset(t, 0, sizeof(*t));
    t->type_id = tid;
    t->module_id = desc->module_id ? desc->module_id : RMJ_MODULE_ENGINE;
    t->desc = *desc;
    t->desc.module_id = t->module_id;
    t->desc.fields = NULL;
    t->desc.methods = NULL;
    t->desc.default_instance = NULL;

    if (!dup_opt_str(reg->alloc, desc->name, &t->name) ||
        !dup_opt_str(reg->alloc, desc->category, &t->category) ||
        !dup_opt_str(reg->alloc, desc->tooltip, &t->tooltip)) {
        destroy_type_owned(reg->alloc, t);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    t->desc.name = t->name;
    t->desc.category = t->category;
    t->desc.tooltip = t->tooltip;

    if (desc->default_instance && desc->size > 0U) {
        rmj_usize al = desc->alignment ? desc->alignment : 16U;
        if (al < sizeof(void*)) al = sizeof(void*);
        t->default_instance = rmj_alloc_aligned(reg->alloc, desc->size, al,
                                                RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
        if (!t->default_instance) { destroy_type_owned(reg->alloc, t); return RMJ_ERR_OUT_OF_MEMORY; }
        t->default_size = desc->size;
        if (desc->copy) {
            if (desc->construct) desc->construct(t->default_instance);
            desc->copy(t->default_instance, desc->default_instance);
        } else {
            memcpy(t->default_instance, desc->default_instance, desc->size);
        }
        t->desc.default_instance = t->default_instance;
    }

    if (desc->field_count > 0U) {
        rmj_usize fb = 0U, str_cnt = 0U, str_b = 0U;
        if (!rmj_mul_size_checked((rmj_usize)desc->field_count, sizeof(rmj_field_desc), &fb) ||
            !rmj_mul_size_checked((rmj_usize)desc->field_count, 8U, &str_cnt) ||
            !rmj_mul_size_checked(str_cnt, sizeof(char*), &str_b)) {
            destroy_type_owned(reg->alloc, t);
            return RMJ_ERR_CAPACITY;
        }
        t->fields = (rmj_field_desc*)rmj_alloc_aligned(
            reg->alloc, fb, _Alignof(rmj_field_desc), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
        );
        if (!t->fields) {
            destroy_type_owned(reg->alloc, t);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        memset(t->fields, 0, fb);
        t->field_strs = (char**)rmj_alloc_aligned(
            reg->alloc, str_b, _Alignof(char*), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
        );
        if (!t->field_strs) {
            destroy_type_owned(reg->alloc, t);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        memset(t->field_strs, 0, str_b);

        for (rmj_u32 i = 0U; i < desc->field_count; ++i) {
            const rmj_field_desc* sf = &desc->fields[i];
            if (!sf->name || !sf->name[0]) {
                destroy_type_owned(reg->alloc, t);
                return RMJ_ERR_INVALID_ARG;
            }
            if ((rmj_u32)sf->type > (rmj_u32)RMJ_FIELD_STRUCT ||
                (rmj_u32)sf->container > (rmj_u32)RMJ_CONTAINER_DYNAMIC_ARRAY) {
                destroy_type_owned(reg->alloc, t);
                return RMJ_ERR_INVALID_ARG;
            }
            if (sf->offset > desc->size || sf->size > desc->size - sf->offset) {
                destroy_type_owned(reg->alloc, t);
                return RMJ_ERR_INVALID_ARG;
            }
            if ((sf->flags & RMJ_FIELD_FLAG_CLAMPED) != 0U) {
                if (!isfinite(sf->meta.clamp_min) || !isfinite(sf->meta.clamp_max) ||
                    sf->meta.clamp_min > sf->meta.clamp_max) {
                    destroy_type_owned(reg->alloc, t);
                    return RMJ_ERR_INVALID_ARG;
                }
            }
            rmj_usize esz = sf->elem_size;
            if (sf->container == RMJ_CONTAINER_FIXED_ARRAY) {
                if (sf->array_len == 0U) {
                    destroy_type_owned(reg->alloc, t);
                    return RMJ_ERR_INVALID_ARG;
                }
                if (esz == 0U) esz = sf->size / sf->array_len;
                rmj_usize arr_bytes = 0U;
                if (esz == 0U ||
                    !rmj_mul_size_checked((rmj_usize)sf->array_len, esz, &arr_bytes) ||
                    arr_bytes > sf->size) {
                    destroy_type_owned(reg->alloc, t);
                    return RMJ_ERR_INVALID_ARG;
                }
            } else if (sf->container == RMJ_CONTAINER_DYNAMIC_ARRAY) {
                if (!sf->array_ops ||
                    !sf->array_ops->get_count ||
                    !sf->array_ops->get_elem ||
                    !sf->array_ops->get_elem_const ||
                    !sf->array_ops->resize) {
                    destroy_type_owned(reg->alloc, t);
                    return RMJ_ERR_INVALID_ARG;
                }
            } else {
                if (esz == 0U) esz = sf->size;
            }
            if (sf->type == RMJ_FIELD_ENUM || sf->type == RMJ_FIELD_BITFLAGS) {
                if (sf->container != RMJ_CONTAINER_DYNAMIC_ARRAY) {
                    rmj_usize ebytes = esz ? esz : 4U;
                    if (!valid_enum_size(ebytes)) {
                        destroy_type_owned(reg->alloc, t);
                        return RMJ_ERR_INVALID_ARG;
                    }
                }
            } else if (sf->type != RMJ_FIELD_STRING && sf->type != RMJ_FIELD_STRUCT) {
                rmj_usize expected_sz = 0U;
                switch (sf->type) {
                    case RMJ_FIELD_BOOL:      expected_sz = sizeof(bool); break;
                    case RMJ_FIELD_I8:        expected_sz = sizeof(rmj_i8); break;
                    case RMJ_FIELD_U8:        expected_sz = sizeof(rmj_u8); break;
                    case RMJ_FIELD_I16:       expected_sz = sizeof(rmj_i16); break;
                    case RMJ_FIELD_U16:       expected_sz = sizeof(rmj_u16); break;
                    case RMJ_FIELD_I32:       expected_sz = sizeof(rmj_i32); break;
                    case RMJ_FIELD_U32:       expected_sz = sizeof(rmj_u32); break;
                    case RMJ_FIELD_I64:       expected_sz = sizeof(rmj_i64); break;
                    case RMJ_FIELD_U64:       expected_sz = sizeof(rmj_u64); break;
                    case RMJ_FIELD_F32:       expected_sz = sizeof(rmj_f32); break;
                    case RMJ_FIELD_F64:       expected_sz = sizeof(rmj_f64); break;
                    case RMJ_FIELD_VEC2:      expected_sz = sizeof(rmj_vec2); break;
                    case RMJ_FIELD_VEC3:      expected_sz = sizeof(rmj_vec3); break;
                    case RMJ_FIELD_VEC4:      expected_sz = sizeof(rmj_vec4); break;
                    case RMJ_FIELD_COLOR_RGBA:expected_sz = sizeof(rmj_vec4); break;
                    case RMJ_FIELD_QUAT:      expected_sz = sizeof(rmj_quat); break;
                    case RMJ_FIELD_MAT4:      expected_sz = sizeof(rmj_mat4); break;
                    case RMJ_FIELD_TRANSFORM: expected_sz = sizeof(rmj_transform); break;
                    case RMJ_FIELD_AABB:      expected_sz = sizeof(rmj_aabb); break;
                    case RMJ_FIELD_ASSET_ID:  expected_sz = sizeof(rmj_u64); break;
                    case RMJ_FIELD_TYPE_ID:   expected_sz = sizeof(rmj_type_id); break;
                    case RMJ_FIELD_ENTITY:    expected_sz = sizeof(rmj_u64); break;
                    default: break;
                }
                if (expected_sz > 0U &&
                    ((esz > 0U && esz < expected_sz) ||
                     (sf->container != RMJ_CONTAINER_DYNAMIC_ARRAY && esz < expected_sz))) {
                    destroy_type_owned(reg->alloc, t);
                    return RMJ_ERR_INVALID_ARG;
                }
            }
            if (sf->type == RMJ_FIELD_STRUCT && sf->container != RMJ_CONTAINER_DYNAMIC_ARRAY) {
                if (sf->sub_type_id == tid) {
                    destroy_type_owned(reg->alloc, t);
                    return RMJ_ERR_INVALID_ARG;
                }
                const rmj_type_desc* sub_td = rmj_reflect_find_by_id(reg, sf->sub_type_id);
                if (sub_td && esz < sub_td->size) {
                    destroy_type_owned(reg->alloc, t);
                    return RMJ_ERR_INVALID_ARG;
                }
            }

            rmj_u64 nh = rmj_hash_cstr_64(sf->name);
            rmj_u64 dh = (sf->meta.deprecated_name && sf->meta.deprecated_name[0])
                ? rmj_hash_cstr_64(sf->meta.deprecated_name) : 0ULL;
            for (rmj_u32 j = 0U; j < i; ++j) {
                if (t->fields[j].name_hash == nh ||
                    (dh != 0ULL && (t->fields[j].name_hash == dh || t->fields[j].deprecated_hash == dh)) ||
                    (t->fields[j].deprecated_hash != 0ULL && t->fields[j].deprecated_hash == nh)) {
                    destroy_type_owned(reg->alloc, t);
                    return RMJ_ERR_INVALID_ARG;
                }
            }

            rmj_u32 b = i * 8U;
            if (!dup_opt_str(reg->alloc, sf->name, &t->field_strs[b + 0U]) ||
                !dup_opt_str(reg->alloc, sf->meta.display_name, &t->field_strs[b + 1U]) ||
                !dup_opt_str(reg->alloc, sf->meta.category, &t->field_strs[b + 2U]) ||
                !dup_opt_str(reg->alloc, sf->meta.tooltip, &t->field_strs[b + 3U]) ||
                !dup_opt_str(reg->alloc, sf->meta.units, &t->field_strs[b + 4U]) ||
                !dup_opt_str(reg->alloc, sf->meta.edit_condition, &t->field_strs[b + 5U]) ||
                !dup_opt_str(reg->alloc, sf->meta.asset_filter, &t->field_strs[b + 6U]) ||
                !dup_opt_str(reg->alloc, sf->meta.deprecated_name, &t->field_strs[b + 7U])) {
                destroy_type_owned(reg->alloc, t);
                return RMJ_ERR_OUT_OF_MEMORY;
            }
            t->fields[i] = *sf;
            t->fields[i].name = t->field_strs[b + 0U];
            t->fields[i].name_hash = nh;
            t->fields[i].deprecated_hash = dh;
            t->fields[i].elem_size = esz;
            t->fields[i].meta.display_name = t->field_strs[b + 1U];
            t->fields[i].meta.category = t->field_strs[b + 2U];
            t->fields[i].meta.tooltip = t->field_strs[b + 3U];
            t->fields[i].meta.units = t->field_strs[b + 4U];
            t->fields[i].meta.edit_condition = t->field_strs[b + 5U];
            t->fields[i].meta.asset_filter = t->field_strs[b + 6U];
            t->fields[i].meta.deprecated_name = t->field_strs[b + 7U];
        }
        t->desc.fields = t->fields;
    }

    if (desc->method_count > 0U) {
        rmj_usize mb = 0U, ms_cnt = 0U, ms_b = 0U, mp_b = 0U, mpn_b = 0U;
        if (!rmj_mul_size_checked((rmj_usize)desc->method_count, sizeof(rmj_method_desc), &mb) ||
            !rmj_mul_size_checked((rmj_usize)desc->method_count, 3U, &ms_cnt) ||
            !rmj_mul_size_checked(ms_cnt, sizeof(char*), &ms_b) ||
            !rmj_mul_size_checked((rmj_usize)desc->method_count, sizeof(rmj_param_desc*), &mp_b) ||
            !rmj_mul_size_checked((rmj_usize)desc->method_count, sizeof(char**), &mpn_b)) {
            destroy_type_owned(reg->alloc, t);
            return RMJ_ERR_CAPACITY;
        }
        t->methods = (rmj_method_desc*)rmj_alloc_aligned(
            reg->alloc, mb, _Alignof(rmj_method_desc), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
        );
        if (!t->methods) { destroy_type_owned(reg->alloc, t); return RMJ_ERR_OUT_OF_MEMORY; }
        memset(t->methods, 0, mb);
        t->method_strs = (char**)rmj_alloc_aligned(
            reg->alloc, ms_b, _Alignof(char*), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
        );
        if (!t->method_strs) { destroy_type_owned(reg->alloc, t); return RMJ_ERR_OUT_OF_MEMORY; }
        memset(t->method_strs, 0, ms_b);
        t->method_params = (rmj_param_desc**)rmj_alloc_aligned(
            reg->alloc, mp_b, _Alignof(rmj_param_desc*), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
        );
        if (!t->method_params) { destroy_type_owned(reg->alloc, t); return RMJ_ERR_OUT_OF_MEMORY; }
        memset(t->method_params, 0, mp_b);
        t->method_param_names = (char***)rmj_alloc_aligned(
            reg->alloc, mpn_b, _Alignof(char**), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
        );
        if (!t->method_param_names) { destroy_type_owned(reg->alloc, t); return RMJ_ERR_OUT_OF_MEMORY; }
        memset(t->method_param_names, 0, mpn_b);

        for (rmj_u32 i = 0U; i < desc->method_count; ++i) {
            const rmj_method_desc* sm = &desc->methods[i];
            if (!sm->name || !sm->name[0] || !sm->invoke || (sm->param_count > 0U && !sm->params)) {
                destroy_type_owned(reg->alloc, t);
                return RMJ_ERR_INVALID_ARG;
            }
            rmj_u32 b = i * 3U;
            if (!dup_opt_str(reg->alloc, sm->name, &t->method_strs[b + 0U]) ||
                !dup_opt_str(reg->alloc, sm->category, &t->method_strs[b + 1U]) ||
                !dup_opt_str(reg->alloc, sm->tooltip, &t->method_strs[b + 2U])) {
                destroy_type_owned(reg->alloc, t);
                return RMJ_ERR_OUT_OF_MEMORY;
            }
            t->methods[i] = *sm;
            t->methods[i].name = t->method_strs[b + 0U];
            t->methods[i].category = t->method_strs[b + 1U];
            t->methods[i].tooltip = t->method_strs[b + 2U];
            t->methods[i].params = NULL;
            if (sm->param_count > 0U) {
                rmj_usize pb = 0U, pnb = 0U;
                if (!rmj_mul_size_checked((rmj_usize)sm->param_count, sizeof(rmj_param_desc), &pb) ||
                    !rmj_mul_size_checked((rmj_usize)sm->param_count, sizeof(char*), &pnb)) {
                    destroy_type_owned(reg->alloc, t);
                    return RMJ_ERR_CAPACITY;
                }
                t->method_params[i] = (rmj_param_desc*)rmj_alloc_aligned(
                    reg->alloc, pb, _Alignof(rmj_param_desc), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
                );
                if (!t->method_params[i]) {
                    destroy_type_owned(reg->alloc, t);
                    return RMJ_ERR_OUT_OF_MEMORY;
                }
                memset(t->method_params[i], 0, pb);
                t->method_param_names[i] = (char**)rmj_alloc_aligned(
                    reg->alloc, pnb, _Alignof(char*), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
                );
                if (!t->method_param_names[i]) {
                    destroy_type_owned(reg->alloc, t);
                    return RMJ_ERR_OUT_OF_MEMORY;
                }
                memset(t->method_param_names[i], 0, pnb);
                for (rmj_u32 p = 0U; p < sm->param_count; ++p) {
                    if (!dup_opt_str(reg->alloc, sm->params[p].name, &t->method_param_names[i][p])) {
                        destroy_type_owned(reg->alloc, t);
                        return RMJ_ERR_OUT_OF_MEMORY;
                    }
                    t->method_params[i][p] = sm->params[p];
                    t->method_params[i][p].name = t->method_param_names[i][p];
                }
                t->methods[i].params = t->method_params[i];
            }
        }
        t->desc.methods = t->methods;
    }

    if (!hmap_insert(reg->type_map, reg->type_map_cap, tid, slot, &reg->type_tombstones)) {
        destroy_type_owned(reg->alloc, t);
        return RMJ_ERR_CAPACITY;
    }
    t->alive = true;
    if (slot == reg->type_count) reg->type_count++;
    reg->live_types++;
    if (out_type_id) *out_type_id = tid;
    return RMJ_OK;
}

static bool type_belongs_to_module(const rmj_reflect_registry* reg, rmj_type_id tid, rmj_module_id mod) {
    if (tid == RMJ_TYPE_ID_INVALID) return false;
    rmj_u32 idx = 0U;
    if (!hmap_find(reg->type_map, reg->type_map_cap, tid, &idx)) return false;
    return reg->types[idx].alive && reg->types[idx].module_id == mod;
}

static bool enum_belongs_to_module(const rmj_reflect_registry* reg, rmj_type_id tid, rmj_module_id mod) {
    if (tid == RMJ_TYPE_ID_INVALID) return false;
    rmj_u32 idx = 0U;
    if (!hmap_find(reg->enum_map, reg->enum_map_cap, tid, &idx)) return false;
    return reg->enums[idx].alive && reg->enums[idx].module_id == mod;
}

bool rmj_reflect_module_has_dependents(const rmj_reflect_registry* reg, rmj_module_id module_id) {
    if (!reg || module_id == 0ULL) return false;
    for (rmj_u32 i = 0U; i < reg->type_count; ++i) {
        const rmj_type_entry_owned* t = &reg->types[i];
        if (!t->alive || t->module_id == module_id) continue;
        if (type_belongs_to_module(reg, t->desc.base_type_id, module_id)) return true;
        for (rmj_u32 f = 0U; f < t->desc.field_count; ++f) {
            const rmj_field_desc* fd = &t->fields[f];
            if (fd->type == RMJ_FIELD_STRUCT && type_belongs_to_module(reg, fd->sub_type_id, module_id)) {
                return true;
            }
            if ((fd->type == RMJ_FIELD_ENUM || fd->type == RMJ_FIELD_BITFLAGS) &&
                enum_belongs_to_module(reg, fd->sub_type_id, module_id)) {
                return true;
            }
        }
    }
    return false;
}

rmj_u32 rmj_reflect_module_entry_count(const rmj_reflect_registry* reg, rmj_module_id module_id) {
    if (!reg || module_id == 0ULL) return 0U;
    rmj_u32 count = 0U;
    for (rmj_u32 i = 0U; i < reg->type_count; ++i) {
        if (reg->types[i].alive && reg->types[i].module_id == module_id) count++;
    }
    for (rmj_u32 i = 0U; i < reg->enum_count; ++i) {
        if (reg->enums[i].alive && reg->enums[i].module_id == module_id) count++;
    }
    return count;
}

rmj_u32 rmj_reflect_unregister_module(rmj_reflect_registry* reg, rmj_module_id module_id) {
    if (!reg || module_id == 0ULL) return 0U;

    /* Dependency guard: refuse unload if any surviving type references a type/enum in module_id */
    if (rmj_reflect_module_has_dependents(reg, module_id)) return 0U;

    rmj_u32 removed = 0U;
    for (rmj_u32 i = 0U; i < reg->type_count; ++i) {
        if (reg->types[i].alive && reg->types[i].module_id == module_id) {
            hmap_remove(reg->type_map, reg->type_map_cap, reg->types[i].type_id, &reg->type_tombstones);
            destroy_type_owned(reg->alloc, &reg->types[i]);
            reg->live_types--;
            removed++;
        }
    }
    for (rmj_u32 i = 0U; i < reg->enum_count; ++i) {
        if (reg->enums[i].alive && reg->enums[i].module_id == module_id) {
            hmap_remove(reg->enum_map, reg->enum_map_cap, reg->enums[i].type_id, &reg->enum_tombstones);
            destroy_enum_owned(reg->alloc, &reg->enums[i]);
            reg->live_enums--;
            removed++;
        }
    }
    if (reg->type_tombstones > reg->type_map_cap / 2U) {
        (void)rehash_type_map(reg, reg->type_map_cap);
    }
    if (reg->enum_tombstones > reg->enum_map_cap / 2U) {
        (void)rehash_enum_map(reg, reg->enum_map_cap);
    }
    return removed;
}

/* ---- Lookup & Inheritance ---- */

const rmj_type_desc* rmj_reflect_find_by_id(const rmj_reflect_registry* reg, rmj_type_id type_id) {
    if (!reg || type_id == RMJ_TYPE_ID_INVALID) return NULL;
    rmj_u32 idx = 0U;
    if (!hmap_find(reg->type_map, reg->type_map_cap, type_id, &idx)) return NULL;
    return reg->types[idx].alive ? &reg->types[idx].desc : NULL;
}

const rmj_type_desc* rmj_reflect_find_by_name(const rmj_reflect_registry* reg, const char* name) {
    if (!reg || !name || !name[0]) return NULL;
    return rmj_reflect_find_by_id(reg, rmj_hash_cstr_64(name));
}

const rmj_enum_desc* rmj_reflect_find_enum_by_id(const rmj_reflect_registry* reg, rmj_type_id type_id) {
    if (!reg || type_id == RMJ_TYPE_ID_INVALID) return NULL;
    rmj_u32 idx = 0U;
    if (!hmap_find(reg->enum_map, reg->enum_map_cap, type_id, &idx)) return NULL;
    return reg->enums[idx].alive ? &reg->enums[idx].desc : NULL;
}

const rmj_enum_desc* rmj_reflect_find_enum_by_name(const rmj_reflect_registry* reg, const char* name) {
    if (!reg || !name || !name[0]) return NULL;
    return rmj_reflect_find_enum_by_id(reg, rmj_hash_cstr_64(name));
}

bool rmj_reflect_is_derived_from(const rmj_reflect_registry* reg, rmj_type_id type_id, rmj_type_id base_id) {
    if (!reg || type_id == RMJ_TYPE_ID_INVALID || base_id == RMJ_TYPE_ID_INVALID) return false;
    rmj_type_id cur = type_id;
    for (rmj_u32 depth = 0U; depth < RMJ_REFLECT_MAX_DEPTH && cur != RMJ_TYPE_ID_INVALID; ++depth) {
        if (cur == base_id) return true;
        const rmj_type_desc* td = rmj_reflect_find_by_id(reg, cur);
        if (!td) break;
        cur = td->base_type_id;
    }
    return false;
}

rmj_u32 rmj_reflect_type_count(const rmj_reflect_registry* reg) { return reg ? reg->live_types : 0U; }
rmj_u32 rmj_reflect_enum_count(const rmj_reflect_registry* reg) { return reg ? reg->live_enums : 0U; }

const char* rmj_enum_name_from_value(const rmj_enum_desc* ed, rmj_i64 value) {
    if (!ed) return NULL;
    for (rmj_u32 i = 0U; i < ed->entry_count; ++i) {
        if (ed->entries[i].value == value) return ed->entries[i].name;
    }
    return NULL;
}

bool rmj_enum_value_from_name(const rmj_enum_desc* ed, const char* name, rmj_i64* out_val) {
    if (!ed || !name || !name[0]) return false;
    for (rmj_u32 i = 0U; i < ed->entry_count; ++i) {
        if (strcmp(ed->entries[i].name, name) == 0 ||
            (ed->entries[i].deprecated_alias && strcmp(ed->entries[i].deprecated_alias, name) == 0)) {
            if (out_val) *out_val = ed->entries[i].value;
            return true;
        }
    }
    return false;
}

rmj_result rmj_reflect_collect_fields(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                      const rmj_field_desc** out_fields, rmj_u32 max_out,
                                      rmj_u32* out_count) {
    if (!reg || !out_count || (max_out > 0U && !out_fields)) return RMJ_ERR_INVALID_ARG;
    *out_count = 0U;
    const rmj_type_desc* chain[RMJ_REFLECT_MAX_DEPTH];
    rmj_u32 chain_len = 0U;
    rmj_type_id cur = type_id;
    while (cur != RMJ_TYPE_ID_INVALID) {
        if (chain_len >= RMJ_REFLECT_MAX_DEPTH) return RMJ_ERR_CAPACITY;
        const rmj_type_desc* td = rmj_reflect_find_by_id(reg, cur);
        if (!td) return RMJ_ERR_NOT_FOUND;
        chain[chain_len++] = td;
        cur = td->base_type_id;
    }
    rmj_u32 n = 0U;
    for (rmj_u32 ci = chain_len; ci > 0U; --ci) {
        const rmj_type_desc* td = chain[ci - 1U];
        for (rmj_u32 i = 0U; i < td->field_count; ++i) {
            if (n < max_out) out_fields[n] = &td->fields[i];
            n++;
        }
    }
    *out_count = n;
    return RMJ_OK;
}

const rmj_field_desc* rmj_reflect_find_field(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                             const char* field_name) {
    if (!reg || !field_name || !field_name[0]) return NULL;
    rmj_u64 h = rmj_hash_cstr_64(field_name);
    rmj_type_id cur = type_id;
    for (rmj_u32 depth = 0U; depth < RMJ_REFLECT_MAX_DEPTH && cur != RMJ_TYPE_ID_INVALID; ++depth) {
        const rmj_type_desc* td = rmj_reflect_find_by_id(reg, cur);
        if (!td) return NULL;
        for (rmj_u32 i = 0U; i < td->field_count; ++i) {
            if (td->fields[i].name_hash == h ||
                (td->fields[i].deprecated_hash != 0ULL && td->fields[i].deprecated_hash == h)) {
                return &td->fields[i];
            }
        }
        cur = td->base_type_id;
    }
    return NULL;
}

const rmj_method_desc* rmj_reflect_find_method(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                               const char* method_name) {
    if (!reg || !method_name || !method_name[0]) return NULL;
    rmj_type_id cur = type_id;
    for (rmj_u32 depth = 0U; depth < RMJ_REFLECT_MAX_DEPTH && cur != RMJ_TYPE_ID_INVALID; ++depth) {
        const rmj_type_desc* td = rmj_reflect_find_by_id(reg, cur);
        if (!td) return NULL;
        for (rmj_u32 i = 0U; i < td->method_count; ++i) {
            if (td->methods[i].name && strcmp(td->methods[i].name, method_name) == 0) return &td->methods[i];
        }
        cur = td->base_type_id;
    }
    return NULL;
}

/* ---- Type-Aware Equality & CDO Defaults ---- */

bool rmj_reflect_scalar_equal(const rmj_reflect_registry* reg, const rmj_field_desc* f,
                              const void* ap, const void* bp, rmj_u32 depth) {
    if (depth > RMJ_REFLECT_MAX_DEPTH) return false;
    switch (f->type) {
        case RMJ_FIELD_BOOL: {
            bool a = false, b = false;
            memcpy(&a, ap, sizeof(a));
            memcpy(&b, bp, sizeof(b));
            return a == b;
        }
        case RMJ_FIELD_I8:
        case RMJ_FIELD_U8:
            return memcmp(ap, bp, 1U) == 0;
        case RMJ_FIELD_I16:
        case RMJ_FIELD_U16:
            return memcmp(ap, bp, 2U) == 0;
        case RMJ_FIELD_I32:
        case RMJ_FIELD_U32:
            return memcmp(ap, bp, 4U) == 0;
        case RMJ_FIELD_I64:
        case RMJ_FIELD_U64:
        case RMJ_FIELD_ASSET_ID:
        case RMJ_FIELD_TYPE_ID:
        case RMJ_FIELD_ENTITY:
            return memcmp(ap, bp, 8U) == 0;
        case RMJ_FIELD_F32:
        case RMJ_FIELD_VEC2:
        case RMJ_FIELD_VEC3:
        case RMJ_FIELD_VEC4:
        case RMJ_FIELD_COLOR_RGBA:
        case RMJ_FIELD_QUAT:
        case RMJ_FIELD_MAT4:
        case RMJ_FIELD_TRANSFORM:
        case RMJ_FIELD_AABB: {
            rmj_usize n = 0U;
            switch (f->type) {
                case RMJ_FIELD_F32:        n = 1U;  break;
                case RMJ_FIELD_VEC2:       n = 2U;  break;
                case RMJ_FIELD_VEC3:       n = 3U;  break;
                case RMJ_FIELD_VEC4:
                case RMJ_FIELD_COLOR_RGBA:
                case RMJ_FIELD_QUAT:       n = 4U;  break;
                case RMJ_FIELD_AABB:       n = 6U;  break;
                case RMJ_FIELD_TRANSFORM:  n = 10U; break;
                case RMJ_FIELD_MAT4:       n = 16U; break;
                default:                   n = f->elem_size / sizeof(rmj_f32); break;
            }
            if (n == 0U) return memcmp(ap, bp, f->elem_size) == 0;
            rmj_f32 fa, fb;
            for (rmj_usize i = 0U; i < n; ++i) {
                memcpy(&fa, (const rmj_u8*)ap + i * 4U, 4U);
                memcpy(&fb, (const rmj_u8*)bp + i * 4U, 4U);
                if (isnan(fa) && isnan(fb)) continue;
                if (fa != fb) return false; /* treats +0.0f == -0.0f properly */
            }
            return true;
        }
        case RMJ_FIELD_F64: {
            rmj_f64 a = 0.0, b = 0.0;
            memcpy(&a, ap, 8U);
            memcpy(&b, bp, 8U);
            if (isnan(a) && isnan(b)) return true;
            return a == b;
        }
        case RMJ_FIELD_STRING: {
            rmj_usize cap = f->elem_size ? f->elem_size : f->size;
            return strncmp((const char*)ap, (const char*)bp, cap) == 0;
        }
        case RMJ_FIELD_ENUM:
        case RMJ_FIELD_BITFLAGS: {
            rmj_usize esz = f->elem_size ? f->elem_size : 4U;
            return memcmp(ap, bp, esz) == 0;
        }
        case RMJ_FIELD_STRUCT: {
            const rmj_field_desc* sfields[RMJ_REFLECT_MAX_FIELDS_FLAT];
            rmj_u32 scnt = 0U;
            if (!rmj_result_is_ok(rmj_reflect_collect_fields(reg, f->sub_type_id, sfields,
                                                             RMJ_REFLECT_MAX_FIELDS_FLAT, &scnt)) ||
                scnt > RMJ_REFLECT_MAX_FIELDS_FLAT) {
                return false;
            }
            for (rmj_u32 i = 0U; i < scnt; ++i) {
                if (!rmj_reflect_field_equal(reg, sfields[i], ap, bp, depth + 1U)) return false;
            }
            return true;
        }
    }
    return false;
}

bool rmj_reflect_field_equal(const rmj_reflect_registry* reg, const rmj_field_desc* f,
                             const void* inst_a, const void* inst_b, rmj_u32 depth) {
    if (!inst_a || !inst_b || !f || depth > RMJ_REFLECT_MAX_DEPTH) return false;
    const rmj_u8* ap = (const rmj_u8*)inst_a + f->offset;
    const rmj_u8* bp = (const rmj_u8*)inst_b + f->offset;
    if (f->container == RMJ_CONTAINER_NONE) {
        return rmj_reflect_scalar_equal(reg, f, ap, bp, depth);
    }
    if (f->container == RMJ_CONTAINER_FIXED_ARRAY) {
        for (rmj_u32 i = 0U; i < f->array_len; ++i) {
            if (!rmj_reflect_scalar_equal(reg, f,
                                          ap + (rmj_usize)i * f->elem_size,
                                          bp + (rmj_usize)i * f->elem_size, depth)) {
                return false;
            }
        }
        return true;
    }
    if (f->container == RMJ_CONTAINER_DYNAMIC_ARRAY) {
        if (!f->array_ops) return false;
        rmj_u32 na = f->array_ops->get_count(ap);
        rmj_u32 nb = f->array_ops->get_count(bp);
        if (na != nb) return false;
        for (rmj_u32 i = 0U; i < na; ++i) {
            const void* ea = f->array_ops->get_elem_const(ap, i);
            const void* eb = f->array_ops->get_elem_const(bp, i);
            if (!ea || !eb || !rmj_reflect_scalar_equal(reg, f, ea, eb, depth)) return false;
        }
        return true;
    }
    return false;
}

const void* rmj_reflect_get_default(const rmj_reflect_registry* reg, rmj_type_id type_id) {
    const rmj_type_desc* td = rmj_reflect_find_by_id(reg, type_id);
    return td ? td->default_instance : NULL;
}

const void* rmj_reflect_find_default_for_field(const rmj_reflect_registry* reg,
                                               rmj_type_id type_id,
                                               const rmj_field_desc* field) {
    if (!reg || !field) return NULL;
    rmj_type_id cur = type_id;
    for (rmj_u32 depth = 0U; depth < RMJ_REFLECT_MAX_DEPTH && cur != RMJ_TYPE_ID_INVALID; ++depth) {
        const rmj_type_desc* td = rmj_reflect_find_by_id(reg, cur);
        if (!td) break;
        if (td->default_instance && field->offset <= td->size && field->size <= td->size - field->offset) {
            return td->default_instance;
        }
        cur = td->base_type_id;
    }
    return NULL;
}

rmj_result rmj_reflect_construct_default(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                         void* out_instance) {
    if (!reg || !out_instance) return RMJ_ERR_INVALID_ARG;
    const rmj_type_desc* td = rmj_reflect_find_by_id(reg, type_id);
    if (!td) return RMJ_ERR_NOT_FOUND;
    if (td->default_instance) {
        if (td->copy) {
            if (td->construct) td->construct(out_instance);
            td->copy(out_instance, td->default_instance);
        } else {
            memcpy(out_instance, td->default_instance, td->size);
        }
        return RMJ_OK;
    }
    if (td->construct) {
        td->construct(out_instance);
        return RMJ_OK;
    }
    if (td->size > 0U) {
        memset(out_instance, 0, td->size);
        /* Seed base CDO prefix if present */
        rmj_type_id cur = td->base_type_id;
        for (rmj_u32 depth = 0U; depth < RMJ_REFLECT_MAX_DEPTH && cur != RMJ_TYPE_ID_INVALID; ++depth) {
            const rmj_type_desc* btd = rmj_reflect_find_by_id(reg, cur);
            if (!btd) break;
            if (btd->default_instance && btd->size <= td->size) {
                if (btd->copy) {
                    if (btd->construct) btd->construct(out_instance);
                    btd->copy(out_instance, btd->default_instance);
                } else {
                    memcpy(out_instance, btd->default_instance, btd->size);
                }
                break;
            }
            cur = btd->base_type_id;
        }
    }
    return RMJ_OK;
}

bool rmj_reflect_field_is_default(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                  const void* instance, const rmj_field_desc* field) {
    if (!reg || !instance || !field) return false;
    const void* def = rmj_reflect_find_default_for_field(reg, type_id, field);
    if (!def) return false;
    return rmj_reflect_field_equal(reg, field, instance, def, 0U);
}

/* ---- Typed Property Get / Set ---- */

static void* resolve_elem_ptr(void* instance, const rmj_field_desc* field, rmj_u32 array_index) {
    rmj_u8* base = (rmj_u8*)instance + field->offset;
    if (field->container == RMJ_CONTAINER_NONE) return (array_index == 0U) ? base : NULL;
    if (field->container == RMJ_CONTAINER_FIXED_ARRAY) {
        if (array_index >= field->array_len) return NULL;
        return base + (rmj_usize)array_index * field->elem_size;
    }
    if (field->container == RMJ_CONTAINER_DYNAMIC_ARRAY) {
        if (!field->array_ops || array_index >= field->array_ops->get_count(base)) return NULL;
        return field->array_ops->get_elem(base, array_index);
    }
    return NULL;
}

static const void* resolve_elem_ptr_const(const void* instance, const rmj_field_desc* field, rmj_u32 array_index) {
    const rmj_u8* base = (const rmj_u8*)instance + field->offset;
    if (field->container == RMJ_CONTAINER_NONE) return (array_index == 0U) ? base : NULL;
    if (field->container == RMJ_CONTAINER_FIXED_ARRAY) {
        if (array_index >= field->array_len) return NULL;
        return base + (rmj_usize)array_index * field->elem_size;
    }
    if (field->container == RMJ_CONTAINER_DYNAMIC_ARRAY) {
        if (!field->array_ops || array_index >= field->array_ops->get_count(base)) return NULL;
        return field->array_ops->get_elem_const(base, array_index);
    }
    return NULL;
}

rmj_result rmj_reflect_get_field(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                 const void* instance, const rmj_field_desc* field,
                                 rmj_u32 array_index, rmj_variant* out_val) {
    (void)reg; (void)type_id;
    if (!instance || !field || !out_val) return RMJ_ERR_INVALID_ARG;
    const void* p = resolve_elem_ptr_const(instance, field, array_index);
    if (!p) return RMJ_ERR_INVALID_ARG;
    memset(out_val, 0, sizeof(*out_val));
    out_val->type = field->type;

    switch (field->type) {
        case RMJ_FIELD_BOOL: { bool v = false; memcpy(&v, p, sizeof(v)); out_val->val.b = v; return RMJ_OK; }
        case RMJ_FIELD_I8:   { rmj_i8 v; memcpy(&v, p, sizeof(v)); out_val->val.i64 = v; return RMJ_OK; }
        case RMJ_FIELD_I16:  { rmj_i16 v; memcpy(&v, p, sizeof(v)); out_val->val.i64 = v; return RMJ_OK; }
        case RMJ_FIELD_I32:  { rmj_i32 v; memcpy(&v, p, sizeof(v)); out_val->val.i64 = v; return RMJ_OK; }
        case RMJ_FIELD_I64:  { rmj_i64 v; memcpy(&v, p, sizeof(v)); out_val->val.i64 = v; return RMJ_OK; }
        case RMJ_FIELD_U8:   { rmj_u8 v; memcpy(&v, p, sizeof(v)); out_val->val.u64 = v; return RMJ_OK; }
        case RMJ_FIELD_U16:  { rmj_u16 v; memcpy(&v, p, sizeof(v)); out_val->val.u64 = v; return RMJ_OK; }
        case RMJ_FIELD_U32:  { rmj_u32 v; memcpy(&v, p, sizeof(v)); out_val->val.u64 = v; return RMJ_OK; }
        case RMJ_FIELD_U64:
        case RMJ_FIELD_ASSET_ID:
        case RMJ_FIELD_TYPE_ID:
        case RMJ_FIELD_ENTITY: { rmj_u64 v = 0ULL; memcpy(&v, p, sizeof(v)); out_val->val.u64 = v; return RMJ_OK; }
        case RMJ_FIELD_F32:  { rmj_f32 v; memcpy(&v, p, sizeof(v)); out_val->val.f64 = v; return RMJ_OK; }
        case RMJ_FIELD_F64:  { rmj_f64 v; memcpy(&v, p, sizeof(v)); out_val->val.f64 = v; return RMJ_OK; }
        case RMJ_FIELD_VEC2: { memcpy(&out_val->val.v2, p, sizeof(rmj_vec2)); return RMJ_OK; }
        case RMJ_FIELD_VEC3: { memcpy(&out_val->val.v3, p, sizeof(rmj_vec3)); return RMJ_OK; }
        case RMJ_FIELD_VEC4:
        case RMJ_FIELD_COLOR_RGBA: { memcpy(&out_val->val.v4, p, sizeof(rmj_vec4)); return RMJ_OK; }
        case RMJ_FIELD_QUAT: { memcpy(&out_val->val.quat, p, sizeof(rmj_quat)); return RMJ_OK; }
        case RMJ_FIELD_MAT4: { memcpy(&out_val->val.mat4, p, sizeof(rmj_mat4)); return RMJ_OK; }
        case RMJ_FIELD_TRANSFORM: { memcpy(&out_val->val.tr, p, sizeof(rmj_transform)); return RMJ_OK; }
        case RMJ_FIELD_AABB: { memcpy(&out_val->val.aabb, p, sizeof(rmj_aabb)); return RMJ_OK; }
        case RMJ_FIELD_STRING: { out_val->val.str = (const char*)p; return RMJ_OK; }
        case RMJ_FIELD_ENUM: {
            rmj_usize esz = field->elem_size ? field->elem_size : 4U;
            if (!rmj_reflect_read_enum_val(p, esz, false, &out_val->val.i64, NULL)) return RMJ_ERR_INVALID_ARG;
            return RMJ_OK;
        }
        case RMJ_FIELD_BITFLAGS: {
            rmj_usize esz = field->elem_size ? field->elem_size : 4U;
            if (!rmj_reflect_read_enum_val(p, esz, true, NULL, &out_val->val.u64)) return RMJ_ERR_INVALID_ARG;
            return RMJ_OK;
        }
        case RMJ_FIELD_STRUCT:
            return RMJ_ERR_INVALID_ARG;
    }
    return RMJ_ERR_INVALID_ARG;
}

static rmj_f64 clamp_f64(const rmj_field_desc* f, rmj_f64 v) {
    if ((f->flags & RMJ_FIELD_FLAG_CLAMPED) != 0U) {
        if (v < f->meta.clamp_min) v = f->meta.clamp_min;
        if (v > f->meta.clamp_max) v = f->meta.clamp_max;
    }
    return v;
}

static rmj_i64 clamp_i64(const rmj_field_desc* f, rmj_i64 v, rmj_i64 tmin, rmj_i64 tmax) {
    if ((f->flags & RMJ_FIELD_FLAG_CLAMPED) != 0U) {
        rmj_f64 cmin = f->meta.clamp_min;
        rmj_f64 cmax = f->meta.clamp_max;
        if (cmin > (rmj_f64)tmin) {
            if (tmax == INT64_MAX && cmin >= 9223372036854775808.0) {
                v = tmax;
            } else if (cmin <= (rmj_f64)tmax) {
                rmj_i64 lo = (rmj_i64)ceil(cmin);
                if (v < lo) v = lo;
            } else {
                v = tmax;
            }
        }
        if (cmax < (rmj_f64)tmin) {
            v = tmin;
        } else if (cmax >= (rmj_f64)tmin) {
            if (tmax == INT64_MAX && cmax >= 9223372036854775808.0) {
                /* upper bound >= INT64_MAX: no clamp below tmax needed */
            } else if (cmax < (rmj_f64)tmax) {
                rmj_i64 hi = (rmj_i64)floor(cmax);
                if (v > hi) v = hi;
            }
        }
    }
    if (v < tmin) v = tmin;
    if (v > tmax) v = tmax;
    return v;
}

static rmj_u64 clamp_u64(const rmj_field_desc* f, rmj_u64 v, rmj_u64 tmax) {
    if ((f->flags & RMJ_FIELD_FLAG_CLAMPED) != 0U) {
        rmj_f64 cmin = f->meta.clamp_min;
        rmj_f64 cmax = f->meta.clamp_max;
        if (cmin > 0.0) {
            if (cmin >= 18446744073709551616.0) v = tmax;
            else {
                rmj_u64 lo = (rmj_u64)ceil(cmin);
                if (v < lo) v = lo;
            }
        }
        if (cmax < 0.0) {
            v = 0ULL;
        } else if (cmax < 18446744073709551616.0) {
            rmj_u64 hi = (rmj_u64)floor(cmax);
            if (v > hi) v = hi;
        }
    }
    if (v > tmax) v = tmax;
    return v;
}

static void notify_property_chain(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                  void* instance, const rmj_field_desc* field, void* notify_ctx) {
    rmj_type_id cur = type_id;
    for (rmj_u32 depth = 0U; depth < RMJ_REFLECT_MAX_DEPTH && cur != RMJ_TYPE_ID_INVALID; ++depth) {
        const rmj_type_desc* td = rmj_reflect_find_by_id(reg, cur);
        if (!td) break;
        if (td->on_property_changed) {
            td->on_property_changed(instance, field, notify_ctx);
        }
        cur = td->base_type_id;
    }
}

rmj_result rmj_reflect_set_field(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                 void* instance, const rmj_field_desc* field,
                                 rmj_u32 array_index, const rmj_variant* val,
                                 void* notify_ctx) {
    if (!reg || !instance || !field || !val) return RMJ_ERR_INVALID_ARG;
    if ((field->flags & RMJ_FIELD_FLAG_READ_ONLY) != 0U) return RMJ_ERR_INVALID_STATE;
    if (val->type != field->type) return RMJ_ERR_INVALID_ARG;
    void* p = resolve_elem_ptr(instance, field, array_index);
    if (!p) return RMJ_ERR_INVALID_ARG;

    switch (field->type) {
        case RMJ_FIELD_BOOL: { bool v = val->val.b; memcpy(p, &v, sizeof(v)); break; }
        case RMJ_FIELD_I8:   { rmj_i8 v = (rmj_i8)clamp_i64(field, val->val.i64, INT8_MIN, INT8_MAX); memcpy(p, &v, 1U); break; }
        case RMJ_FIELD_I16:  { rmj_i16 v = (rmj_i16)clamp_i64(field, val->val.i64, INT16_MIN, INT16_MAX); memcpy(p, &v, 2U); break; }
        case RMJ_FIELD_I32:  { rmj_i32 v = (rmj_i32)clamp_i64(field, val->val.i64, INT32_MIN, INT32_MAX); memcpy(p, &v, 4U); break; }
        case RMJ_FIELD_I64:  { rmj_i64 v = clamp_i64(field, val->val.i64, INT64_MIN, INT64_MAX); memcpy(p, &v, 8U); break; }
        case RMJ_FIELD_U8:   { rmj_u8 v = (rmj_u8)clamp_u64(field, val->val.u64, UINT8_MAX); memcpy(p, &v, 1U); break; }
        case RMJ_FIELD_U16:  { rmj_u16 v = (rmj_u16)clamp_u64(field, val->val.u64, UINT16_MAX); memcpy(p, &v, 2U); break; }
        case RMJ_FIELD_U32:  { rmj_u32 v = (rmj_u32)clamp_u64(field, val->val.u64, UINT32_MAX); memcpy(p, &v, 4U); break; }
        case RMJ_FIELD_U64:  { rmj_u64 v = clamp_u64(field, val->val.u64, UINT64_MAX); memcpy(p, &v, 8U); break; }
        case RMJ_FIELD_ASSET_ID:
        case RMJ_FIELD_TYPE_ID:
        case RMJ_FIELD_ENTITY: { rmj_u64 v = val->val.u64; memcpy(p, &v, 8U); break; }
        case RMJ_FIELD_F32: {
            if (!isfinite(val->val.f64)) return RMJ_ERR_INVALID_ARG;
            rmj_f32 v = (rmj_f32)clamp_f64(field, val->val.f64);
            if (!isfinite(v)) return RMJ_ERR_INVALID_ARG;
            memcpy(p, &v, 4U);
            break;
        }
        case RMJ_FIELD_F64: {
            if (!isfinite(val->val.f64)) return RMJ_ERR_INVALID_ARG;
            rmj_f64 v = clamp_f64(field, val->val.f64);
            memcpy(p, &v, 8U);
            break;
        }
        case RMJ_FIELD_VEC2:
            if (!rmj_reflect_f32s_finite(&val->val.v2.x, 2U)) return RMJ_ERR_INVALID_ARG;
            memcpy(p, &val->val.v2, sizeof(rmj_vec2)); break;
        case RMJ_FIELD_VEC3:
            if (!rmj_reflect_f32s_finite(&val->val.v3.x, 3U)) return RMJ_ERR_INVALID_ARG;
            memcpy(p, &val->val.v3, sizeof(rmj_vec3)); break;
        case RMJ_FIELD_VEC4:
        case RMJ_FIELD_COLOR_RGBA:
            if (!rmj_reflect_f32s_finite(&val->val.v4.x, 4U)) return RMJ_ERR_INVALID_ARG;
            memcpy(p, &val->val.v4, sizeof(rmj_vec4)); break;
        case RMJ_FIELD_QUAT:
            if (!rmj_reflect_f32s_finite(&val->val.quat.x, 4U)) return RMJ_ERR_INVALID_ARG;
            memcpy(p, &val->val.quat, sizeof(rmj_quat)); break;
        case RMJ_FIELD_MAT4:
            if (!rmj_reflect_f32s_finite(val->val.mat4.m, 16U)) return RMJ_ERR_INVALID_ARG;
            memcpy(p, &val->val.mat4, sizeof(rmj_mat4)); break;
        case RMJ_FIELD_TRANSFORM:
            if (!rmj_reflect_f32s_finite(&val->val.tr.pos.x, 10U)) return RMJ_ERR_INVALID_ARG;
            memcpy(p, &val->val.tr, sizeof(rmj_transform)); break;
        case RMJ_FIELD_AABB:
            if (!rmj_reflect_f32s_finite(&val->val.aabb.min.x, 6U)) return RMJ_ERR_INVALID_ARG;
            memcpy(p, &val->val.aabb, sizeof(rmj_aabb)); break;
        case RMJ_FIELD_STRING: {
            rmj_usize cap = field->elem_size ? field->elem_size : field->size;
            if (cap == 0U) return RMJ_ERR_INVALID_ARG;
            const char* s = val->val.str ? val->val.str : "";
            rmj_usize n = strnlen(s, cap - 1U);
            memmove(p, s, n);
            ((char*)p)[n] = '\0';
            break;
        }
        case RMJ_FIELD_ENUM: {
            const rmj_enum_desc* ed = rmj_reflect_find_enum_by_id(reg, field->sub_type_id);
            if (ed && !ed->is_bitflags && !rmj_enum_name_from_value(ed, val->val.i64)) {
                return RMJ_ERR_INVALID_ARG;
            }
            rmj_usize esz = field->elem_size ? field->elem_size : 4U;
            if (esz == 1U) { rmj_i8 v = (rmj_i8)val->val.i64; memcpy(p, &v, 1U); }
            else if (esz == 2U) { rmj_i16 v = (rmj_i16)val->val.i64; memcpy(p, &v, 2U); }
            else if (esz == 4U) { rmj_i32 v = (rmj_i32)val->val.i64; memcpy(p, &v, 4U); }
            else if (esz == 8U) { rmj_i64 v = val->val.i64; memcpy(p, &v, 8U); }
            else return RMJ_ERR_INVALID_ARG;
            break;
        }
        case RMJ_FIELD_BITFLAGS: {
            rmj_usize esz = field->elem_size ? field->elem_size : 4U;
            rmj_u64 uv = val->val.u64;
            if (esz == 1U) { rmj_u8 v = (rmj_u8)uv; memcpy(p, &v, 1U); }
            else if (esz == 2U) { rmj_u16 v = (rmj_u16)uv; memcpy(p, &v, 2U); }
            else if (esz == 4U) { rmj_u32 v = (rmj_u32)uv; memcpy(p, &v, 4U); }
            else if (esz == 8U) { memcpy(p, &uv, 8U); }
            else return RMJ_ERR_INVALID_ARG;
            break;
        }
        case RMJ_FIELD_STRUCT:
            return RMJ_ERR_INVALID_ARG;
    }

    notify_property_chain(reg, type_id, instance, field, notify_ctx);
    return RMJ_OK;
}

/* ---- Nested Path Access ("engine.wheels[2].stiffness") ---- */

static bool parse_path_segment(const char** p, char* name_out, rmj_usize cap, rmj_u32* out_idx, bool* out_has_idx) {
    const char* s = *p;
    if (*s == '.') {
        s++;
        if (*s == '\0') return false;
    }
    rmj_usize n = 0U;
    while (*s && *s != '.' && *s != '[') {
        if (*s == ']') return false;
        if (n + 1U >= cap) return false;
        name_out[n++] = *s++;
    }
    if (n == 0U) return false;
    name_out[n] = '\0';
    *out_has_idx = false;
    *out_idx = 0U;
    if (*s == '[') {
        s++;
        if (!isdigit((unsigned char)*s)) return false;
        errno = 0;
        char* endp = NULL;
        unsigned long iv = strtoul(s, &endp, 10);
        if (errno != 0 || !endp || *endp != ']' || iv > UINT32_MAX) return false;
        *out_idx = (rmj_u32)iv;
        *out_has_idx = true;
        s = endp + 1;
        if (*s != '\0' && *s != '.') return false; /* reject "foo[0]bar" or "foo[0][1]" */
    }
    *p = s;
    return true;
}

rmj_result rmj_reflect_get_by_path(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                   const void* instance, const char* path, rmj_variant* out_val) {
    if (!reg || !instance || !path || !path[0] || !out_val) return RMJ_ERR_INVALID_ARG;
    const char* cur = path;
    rmj_type_id cur_tid = type_id;
    const void* cur_inst = instance;
    for (rmj_u32 depth = 0U; depth < RMJ_REFLECT_MAX_DEPTH; ++depth) {
        char seg[128];
        rmj_u32 idx = 0U;
        bool has_idx = false;
        if (!parse_path_segment(&cur, seg, sizeof(seg), &idx, &has_idx)) return RMJ_ERR_INVALID_ARG;
        const rmj_field_desc* f = rmj_reflect_find_field(reg, cur_tid, seg);
        if (!f) return RMJ_ERR_NOT_FOUND;
        if (f->container == RMJ_CONTAINER_NONE && has_idx) return RMJ_ERR_INVALID_ARG;
        if (f->container != RMJ_CONTAINER_NONE && !has_idx) return RMJ_ERR_INVALID_ARG;
        if (*cur == '\0') {
            return rmj_reflect_get_field(reg, cur_tid, cur_inst, f, has_idx ? idx : 0U, out_val);
        }
        if (f->type != RMJ_FIELD_STRUCT) return RMJ_ERR_INVALID_ARG;
        const void* next_p = resolve_elem_ptr_const(cur_inst, f, has_idx ? idx : 0U);
        if (!next_p) return RMJ_ERR_INVALID_ARG;
        cur_tid = f->sub_type_id;
        cur_inst = next_p;
    }
    return RMJ_ERR_CAPACITY;
}

rmj_result rmj_reflect_set_by_path(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                   void* instance, const char* path,
                                   const rmj_variant* val, void* notify_ctx) {
    if (!reg || !instance || !path || !path[0] || !val) return RMJ_ERR_INVALID_ARG;
    typedef struct ancestor_ref {
        rmj_type_id tid;
        void* inst;
        const rmj_field_desc* field;
    } ancestor_ref;

    ancestor_ref ancestors[RMJ_REFLECT_MAX_DEPTH];
    rmj_u32 anc_count = 0U;

    const char* cur = path;
    rmj_type_id cur_tid = type_id;
    void* cur_inst = instance;
    for (rmj_u32 depth = 0U; depth < RMJ_REFLECT_MAX_DEPTH; ++depth) {
        char seg[128];
        rmj_u32 idx = 0U;
        bool has_idx = false;
        if (!parse_path_segment(&cur, seg, sizeof(seg), &idx, &has_idx)) return RMJ_ERR_INVALID_ARG;
        const rmj_field_desc* f = rmj_reflect_find_field(reg, cur_tid, seg);
        if (!f) return RMJ_ERR_NOT_FOUND;
        if (f->container == RMJ_CONTAINER_NONE && has_idx) return RMJ_ERR_INVALID_ARG;
        if (f->container != RMJ_CONTAINER_NONE && !has_idx) return RMJ_ERR_INVALID_ARG;
        if (*cur == '\0') {
            rmj_result sr = rmj_reflect_set_field(reg, cur_tid, cur_inst, f, has_idx ? idx : 0U, val, notify_ctx);
            if (!rmj_result_is_ok(sr)) return sr;
            /* Bubble property-changed notifications up to owning ancestor/root objects */
            for (rmj_u32 ai = anc_count; ai > 0U; --ai) {
                const ancestor_ref* a = &ancestors[ai - 1U];
                notify_property_chain(reg, a->tid, a->inst, a->field, notify_ctx);
            }
            return RMJ_OK;
        }
        if ((f->flags & RMJ_FIELD_FLAG_READ_ONLY) != 0U) return RMJ_ERR_INVALID_STATE;
        if (f->type != RMJ_FIELD_STRUCT) return RMJ_ERR_INVALID_ARG;
        void* next_p = resolve_elem_ptr(cur_inst, f, has_idx ? idx : 0U);
        if (!next_p) return RMJ_ERR_INVALID_ARG;
        ancestors[anc_count++] = (ancestor_ref){ cur_tid, cur_inst, f };
        cur_tid = f->sub_type_id;
        cur_inst = next_p;
    }
    return RMJ_ERR_CAPACITY;
}

/* ---- Method Invocation ---- */

rmj_result rmj_reflect_invoke(const rmj_reflect_registry* reg, rmj_type_id type_id,
                              void* instance, const char* method_name,
                              const rmj_variant* args, rmj_u32 arg_count,
                              rmj_variant* out_return) {
    if (!reg || !method_name || (arg_count > 0U && !args)) return RMJ_ERR_INVALID_ARG;
    const rmj_method_desc* m = rmj_reflect_find_method(reg, type_id, method_name);
    if (!m || !m->invoke) return RMJ_ERR_NOT_FOUND;
    if (arg_count != m->param_count) return RMJ_ERR_INVALID_ARG;
    for (rmj_u32 i = 0U; i < arg_count; ++i) {
        if (args[i].type != m->params[i].type) return RMJ_ERR_INVALID_ARG;
    }
    return m->invoke(instance, args, arg_count, out_return, m->user_data);
}
