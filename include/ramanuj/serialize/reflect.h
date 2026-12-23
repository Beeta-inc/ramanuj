#ifndef RAMANUJ_SERIALIZE_REFLECT_H
#define RAMANUJ_SERIALIZE_REFLECT_H

#include "../core/alloc.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Minimal C Type & Field Reflection Registry (architecture/02 & 11).
 *
 * Drives deterministic serialization and editor inspector UI without
 * hardcoded per-component UI or codec switch tables.
 */

typedef struct rmj_reflect_registry rmj_reflect_registry;

typedef enum rmj_field_type {
    RMJ_FIELD_BOOL = 0,
    RMJ_FIELD_U32,
    RMJ_FIELD_I32,
    RMJ_FIELD_U64,
    RMJ_FIELD_F32,
    RMJ_FIELD_VEC2,
    RMJ_FIELD_VEC3,
    RMJ_FIELD_VEC4,
    RMJ_FIELD_QUAT,
    RMJ_FIELD_TRANSFORM,
    RMJ_FIELD_STRING,
    RMJ_FIELD_ASSET_ID
} rmj_field_type;

enum rmj_field_flags {
    RMJ_FIELD_FLAG_NONE      = 0U,
    RMJ_FIELD_FLAG_READ_ONLY = 1U << 0,
    RMJ_FIELD_FLAG_HIDDEN    = 1U << 1,
    RMJ_FIELD_FLAG_SERIALIZE = 1U << 2
};

typedef struct rmj_field_desc {
    const char* name;
    rmj_field_type type;
    rmj_usize offset;
    rmj_usize size;
    rmj_f32 min_val;
    rmj_f32 max_val;
    rmj_u32 flags;
} rmj_field_desc;

typedef struct rmj_type_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    const char* name;
    rmj_usize size;
    const rmj_field_desc* fields;
    rmj_u32 field_count;
} rmj_type_desc;

/* Deterministic FNV-1a 64-bit hash used for stable type/asset IDs. */
RMJ_API rmj_u64 rmj_hash_fnv1a_64(const void* data, rmj_usize size);
RMJ_API rmj_u64 rmj_hash_cstr_64(const char* str);

RMJ_API rmj_result rmj_reflect_create(const rmj_allocator* alloc, rmj_u32 max_types,
                                      rmj_reflect_registry** out_reg);
RMJ_API void       rmj_reflect_destroy(rmj_reflect_registry* reg);

/* Register a type description (copies name and field metadata). */
RMJ_API rmj_result rmj_reflect_register(rmj_reflect_registry* reg, const rmj_type_desc* desc,
                                        rmj_u64* out_type_id);

/* Borrowed type pointer valid for the lifetime of reg. */
RMJ_API const rmj_type_desc* rmj_reflect_find_by_id(const rmj_reflect_registry* reg, rmj_u64 type_id);
RMJ_API const rmj_type_desc* rmj_reflect_find_by_name(const rmj_reflect_registry* reg, const char* name);
RMJ_API rmj_u32              rmj_reflect_type_count(const rmj_reflect_registry* reg);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_SERIALIZE_REFLECT_H */
