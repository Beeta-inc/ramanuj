#include "ramanuj/serialize/reflect.h"

#include <string.h>

#define RMJ_REFLECT_NAME_CAP 64U

typedef struct rmj_type_entry {
    rmj_u64 type_id;
    char name[RMJ_REFLECT_NAME_CAP];
    char** field_names;
    rmj_field_desc* fields;
    rmj_type_desc desc;
} rmj_type_entry;

struct rmj_reflect_registry {
    const rmj_allocator* alloc;
    rmj_type_entry* entries;
    rmj_u32 count;
    rmj_u32 max_types;
};

rmj_u64 rmj_hash_fnv1a_64(const void* data, rmj_usize size) {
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

rmj_result rmj_reflect_create(const rmj_allocator* alloc, rmj_u32 max_types, rmj_reflect_registry** out_reg) {
    if (!out_reg) return RMJ_ERR_INVALID_ARG;
    *out_reg = NULL;
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_u32 cap = max_types ? max_types : 128U;

    rmj_reflect_registry* reg = (rmj_reflect_registry*)rmj_alloc_aligned(
        a, sizeof(rmj_reflect_registry), _Alignof(rmj_reflect_registry),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
    );
    if (!reg) return RMJ_ERR_OUT_OF_MEMORY;
    memset(reg, 0, sizeof(*reg));
    reg->alloc = a;
    reg->max_types = cap;

    reg->entries = (rmj_type_entry*)rmj_alloc_aligned(
        a, sizeof(rmj_type_entry) * (rmj_usize)cap, _Alignof(rmj_type_entry),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
    );
    if (!reg->entries) {
        rmj_free_aligned(a, reg, sizeof(*reg), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(reg->entries, 0, sizeof(rmj_type_entry) * (rmj_usize)cap);
    *out_reg = reg;
    return RMJ_OK;
}

static void destroy_entry(const rmj_allocator* a, rmj_type_entry* e) {
    if (e->field_names) {
        for (rmj_u32 i = 0U; i < e->desc.field_count; ++i) {
            if (e->field_names[i]) {
                rmj_free_aligned(a, e->field_names[i], strlen(e->field_names[i]) + 1U,
                                 RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
            }
        }
        rmj_free_aligned(a, e->field_names, sizeof(char*) * (rmj_usize)e->desc.field_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    }
    if (e->fields) {
        rmj_free_aligned(a, e->fields, sizeof(rmj_field_desc) * (rmj_usize)e->desc.field_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    }
    memset(e, 0, sizeof(*e));
}

void rmj_reflect_destroy(rmj_reflect_registry* reg) {
    if (!reg) return;
    const rmj_allocator* a = reg->alloc;
    if (reg->entries) {
        for (rmj_u32 i = 0U; i < reg->count; ++i) {
            destroy_entry(a, &reg->entries[i]);
        }
        rmj_free_aligned(a, reg->entries, sizeof(rmj_type_entry) * (rmj_usize)reg->max_types,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    }
    rmj_free_aligned(a, reg, sizeof(*reg), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
}

rmj_result rmj_reflect_register(rmj_reflect_registry* reg, const rmj_type_desc* desc, rmj_u64* out_type_id) {
    if (!reg || !desc || desc->struct_size < sizeof(rmj_type_desc) ||
        !desc->name || !desc->name[0] || (desc->field_count > 0U && !desc->fields)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (strlen(desc->name) >= RMJ_REFLECT_NAME_CAP) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_u64 tid = rmj_hash_cstr_64(desc->name);
    if (rmj_reflect_find_by_id(reg, tid) != NULL) return RMJ_ERR_INVALID_ARG;
    if (reg->count >= reg->max_types) return RMJ_ERR_CAPACITY;

    rmj_type_entry* e = &reg->entries[reg->count];
    memset(e, 0, sizeof(*e));
    e->type_id = tid;
    memcpy(e->name, desc->name, strlen(desc->name) + 1U);
    e->desc = *desc;
    e->desc.name = e->name;
    e->desc.fields = NULL;

    if (desc->field_count > 0U) {
        e->fields = (rmj_field_desc*)rmj_alloc_aligned(
            reg->alloc, sizeof(rmj_field_desc) * (rmj_usize)desc->field_count,
            _Alignof(rmj_field_desc), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
        );
        e->field_names = (char**)rmj_alloc_aligned(
            reg->alloc, sizeof(char*) * (rmj_usize)desc->field_count,
            _Alignof(char*), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
        );
        if (!e->fields || !e->field_names) {
            destroy_entry(reg->alloc, e);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        memset(e->field_names, 0, sizeof(char*) * (rmj_usize)desc->field_count);

        for (rmj_u32 i = 0U; i < desc->field_count; ++i) {
            const rmj_field_desc* sf = &desc->fields[i];
            if (!sf->name || !sf->name[0]) {
                destroy_entry(reg->alloc, e);
                return RMJ_ERR_INVALID_ARG;
            }
            if (desc->size > 0U && (sf->offset > desc->size || sf->size > desc->size - sf->offset)) {
                destroy_entry(reg->alloc, e);
                return RMJ_ERR_INVALID_ARG;
            }
            rmj_usize nlen = strlen(sf->name) + 1U;
            char* dup = (char*)rmj_alloc_aligned(
                reg->alloc, nlen, 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
            );
            if (!dup) {
                destroy_entry(reg->alloc, e);
                return RMJ_ERR_OUT_OF_MEMORY;
            }
            memcpy(dup, sf->name, nlen);
            e->field_names[i] = dup;
            e->fields[i] = *sf;
            e->fields[i].name = dup;
        }
        e->desc.fields = e->fields;
    }

    reg->count++;
    if (out_type_id) *out_type_id = tid;
    return RMJ_OK;
}

const rmj_type_desc* rmj_reflect_find_by_id(const rmj_reflect_registry* reg, rmj_u64 type_id) {
    if (!reg) return NULL;
    for (rmj_u32 i = 0U; i < reg->count; ++i) {
        if (reg->entries[i].type_id == type_id) return &reg->entries[i].desc;
    }
    return NULL;
}

const rmj_type_desc* rmj_reflect_find_by_name(const rmj_reflect_registry* reg, const char* name) {
    if (!reg || !name || !name[0]) return NULL;
    return rmj_reflect_find_by_id(reg, rmj_hash_cstr_64(name));
}

rmj_u32 rmj_reflect_type_count(const rmj_reflect_registry* reg) {
    return reg ? reg->count : 0U;
}
