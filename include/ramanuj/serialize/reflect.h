#ifndef RAMANUJ_SERIALIZE_REFLECT_H
#define RAMANUJ_SERIALIZE_REFLECT_H

#include "../core/alloc.h"
#include "../core/math.h"
#include "codec.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Production Type, Property, Enum, Method & Delta-Serialization Reflection System
 * (architecture/02_layering_and_abi.md, 10_asset_and_serialization.md, 11_editor_architecture.md).
 *
 * Designed as the single authoritative metadata backbone driving:
 *  - Versioned binary & delta serialization (CDO diff, renames, unknown-field skip, coercion)
 *  - Prefab/instance overrides & network delta replication
 *  - Editor reflected inspector, metadata, clamp/validation & Undo/Redo property patches
 *  - Dynamic .so gameplay module registration & clean unload (module-scoped teardown)
 *  - Generic path-based property access & invokable method reflection (Sequencer/scripting/RPC)
 */

typedef struct rmj_reflect_registry rmj_reflect_registry;
typedef struct rmj_type_desc rmj_type_desc;
typedef struct rmj_field_desc rmj_field_desc;

typedef rmj_u64 rmj_type_id;
typedef rmj_u64 rmj_module_id;

#define RMJ_TYPE_ID_INVALID   0ULL
#define RMJ_MODULE_ENGINE     1ULL
#define RMJ_REFLECT_MAX_DEPTH 16U

typedef enum rmj_type_kind {
    RMJ_TYPE_PRIMITIVE = 0,
    RMJ_TYPE_STRUCT,
    RMJ_TYPE_CLASS,
    RMJ_TYPE_ENUM,
    RMJ_TYPE_BITFLAGS
} rmj_type_kind;

typedef enum rmj_field_type {
    RMJ_FIELD_BOOL = 0,
    RMJ_FIELD_I8,
    RMJ_FIELD_I16,
    RMJ_FIELD_I32,
    RMJ_FIELD_I64,
    RMJ_FIELD_U8,
    RMJ_FIELD_U16,
    RMJ_FIELD_U32,
    RMJ_FIELD_U64,
    RMJ_FIELD_F32,
    RMJ_FIELD_F64,
    RMJ_FIELD_VEC2,
    RMJ_FIELD_VEC3,
    RMJ_FIELD_VEC4,
    RMJ_FIELD_QUAT,
    RMJ_FIELD_MAT4,
    RMJ_FIELD_TRANSFORM,
    RMJ_FIELD_AABB,
    RMJ_FIELD_COLOR_RGBA,
    RMJ_FIELD_STRING,       /* Fixed-size inline char[field.size] */
    RMJ_FIELD_ASSET_ID,     /* rmj_u64 stable asset ID */
    RMJ_FIELD_ENTITY,       /* {rmj_u32 index, rmj_u32 generation} */
    RMJ_FIELD_TYPE_ID,      /* rmj_type_id */
    RMJ_FIELD_ENUM,         /* Uses field.sub_type_id pointing to registered enum */
    RMJ_FIELD_BITFLAGS,     /* Uses field.sub_type_id pointing to registered bitflags enum */
    RMJ_FIELD_STRUCT        /* Nested struct/class via field.sub_type_id */
} rmj_field_type;

typedef enum rmj_container_kind {
    RMJ_CONTAINER_NONE = 0,
    RMJ_CONTAINER_FIXED_ARRAY,  /* Inline T[array_len], elem size = field.elem_size */
    RMJ_CONTAINER_DYNAMIC_ARRAY /* Custom vector/array driven by field.array_ops */
} rmj_container_kind;

enum rmj_field_flags {
    RMJ_FIELD_FLAG_NONE             = 0U,
    RMJ_FIELD_FLAG_READ_ONLY        = 1U << 0,
    RMJ_FIELD_FLAG_HIDDEN           = 1U << 1,
    RMJ_FIELD_FLAG_SERIALIZE        = 1U << 2,
    RMJ_FIELD_FLAG_SAVE_GAME        = 1U << 3,
    RMJ_FIELD_FLAG_REPLICATED       = 1U << 4,
    RMJ_FIELD_FLAG_TRANSIENT        = 1U << 5,
    RMJ_FIELD_FLAG_EDITOR_ONLY      = 1U << 6,
    RMJ_FIELD_FLAG_ADVANCED         = 1U << 7,
    RMJ_FIELD_FLAG_NON_UNDOABLE     = 1U << 8,
    RMJ_FIELD_FLAG_CLAMPED          = 1U << 9,
    RMJ_FIELD_FLAG_COLOR_SRGB       = 1U << 10,
    RMJ_FIELD_FLAG_HDR              = 1U << 11,
    RMJ_FIELD_FLAG_NO_RESET_DEFAULT = 1U << 12
};

enum rmj_method_flags {
    RMJ_METHOD_FLAG_NONE            = 0U,
    RMJ_METHOD_FLAG_CONST           = 1U << 0,
    RMJ_METHOD_FLAG_PURE            = 1U << 1,
    RMJ_METHOD_FLAG_EDITOR_CALLABLE = 1U << 2,
    RMJ_METHOD_FLAG_RPC_SERVER      = 1U << 3,
    RMJ_METHOD_FLAG_RPC_CLIENT      = 1U << 4
};

/* Dynamic array adapter so any C container works with reflection & serialization. */
typedef struct rmj_array_vtable {
    rmj_u32 (*get_count)(const void* container_ptr);
    void*   (*get_elem)(void* container_ptr, rmj_u32 index);
    const void* (*get_elem_const)(const void* container_ptr, rmj_u32 index);
    rmj_result (*resize)(void* container_ptr, rmj_u32 new_count);
    void    (*clear)(void* container_ptr);
} rmj_array_vtable;

/* Generic value carrier for typed get/set, path editing, Undo/Redo, and method calls. */
typedef struct rmj_variant {
    rmj_field_type type;
    union {
        bool b;
        rmj_i64 i64;
        rmj_u64 u64;
        rmj_f64 f64;
        rmj_vec2 v2;
        rmj_vec3 v3;
        rmj_vec4 v4;
        rmj_quat quat;
        rmj_mat4 mat4;
        rmj_transform tr;
        rmj_aabb aabb;
        const char* str;
    } val;
} rmj_variant;

typedef struct rmj_enum_entry {
    const char* name;
    const char* display_name;
    const char* tooltip;
    const char* deprecated_alias; /* optional old name for migration */
    rmj_i64 value;
} rmj_enum_entry;

typedef struct rmj_enum_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    rmj_module_id module_id; /* 0 defaults to RMJ_MODULE_ENGINE */
    const char* name;
    bool is_bitflags;
    rmj_usize underlying_size; /* 1, 2, 4, or 8 bytes (0 defaults to 4) */
    const rmj_enum_entry* entries;
    rmj_u32 entry_count;
} rmj_enum_desc;

typedef struct rmj_field_meta {
    const char* display_name;
    const char* category;
    const char* tooltip;
    const char* units;          /* e.g. "m", "m/s", "deg", "kg", "N" */
    const char* edit_condition; /* e.g. "enable_ccd == true" */
    const char* asset_filter;   /* e.g. "mesh", "material", "texture" */
    const char* deprecated_name;/* optional former field name for seamless migration */
    rmj_f64 ui_min;
    rmj_f64 ui_max;
    rmj_f64 clamp_min;
    rmj_f64 clamp_max;
    rmj_f64 step;
} rmj_field_meta;

struct rmj_field_desc {
    const char* name;
    rmj_u64 name_hash;          /* auto-computed by rmj_reflect_register */
    rmj_u64 deprecated_hash;    /* auto-computed if meta.deprecated_name != NULL */
    rmj_field_type type;
    rmj_type_id sub_type_id;    /* required for ENUM, BITFLAGS, STRUCT */
    rmj_container_kind container;
    rmj_u32 array_len;          /* element count for FIXED_ARRAY */
    rmj_usize offset;           /* byte offset within owning type */
    rmj_usize size;             /* total field size in bytes (or container struct size) */
    rmj_usize elem_size;        /* single element size (for arrays; 0 defaults to size) */
    const rmj_array_vtable* array_ops; /* required for DYNAMIC_ARRAY */
    rmj_u32 flags;
    rmj_field_meta meta;
};

typedef struct rmj_param_desc {
    const char* name;
    rmj_field_type type;
    rmj_type_id sub_type_id;
} rmj_param_desc;

typedef rmj_result (*rmj_method_invoke_fn)(
    void* instance,
    const rmj_variant* args,
    rmj_u32 arg_count,
    rmj_variant* out_return,
    void* user_data
);

typedef struct rmj_method_desc {
    const char* name;
    const char* category;
    const char* tooltip;
    rmj_u32 flags;
    const rmj_param_desc* params;
    rmj_u32 param_count;
    rmj_field_type return_type;
    bool has_return;
    rmj_method_invoke_fn invoke;
    void* user_data;
} rmj_method_desc;

/* Optional lifecycle, validation, property-change & migration callbacks */
typedef void (*rmj_type_construct_fn)(void* instance);
typedef void (*rmj_type_destruct_fn)(void* instance);
typedef void (*rmj_type_copy_fn)(void* dst, const void* src);
typedef void (*rmj_type_prop_changed_fn)(void* instance, const rmj_field_desc* field, void* ctx);
typedef rmj_result (*rmj_type_validate_fn)(const void* instance, char* out_err, rmj_usize err_cap);
typedef rmj_result (*rmj_type_migrate_fn)(rmj_u32 from_version, rmj_u32 to_version, void* instance);

struct rmj_type_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    rmj_module_id module_id;    /* 0 defaults to RMJ_MODULE_ENGINE */
    rmj_type_kind kind;
    rmj_type_id base_type_id;   /* 0 = no base; otherwise parent class/struct */
    const char* name;
    const char* category;
    const char* tooltip;
    rmj_usize size;
    rmj_usize alignment;
    const void* default_instance; /* optional CDO snapshot copied & owned by registry */
    const rmj_field_desc* fields;
    rmj_u32 field_count;
    const rmj_method_desc* methods;
    rmj_u32 method_count;
    rmj_type_construct_fn construct;
    rmj_type_destruct_fn destruct;
    rmj_type_copy_fn copy;
    rmj_type_prop_changed_fn on_property_changed;
    rmj_type_validate_fn on_validate;
    rmj_type_migrate_fn on_migrate;
};

typedef struct rmj_reflect_serde_opts {
    rmj_u32 required_flags;     /* 0 defaults to RMJ_FIELD_FLAG_SERIALIZE */
    rmj_u32 excluded_flags;     /* e.g. RMJ_FIELD_FLAG_TRANSIENT */
    bool delta_against_default; /* skip fields equal to CDO default_instance */
    bool validate_after_load;   /* call type.on_validate if registered */
} rmj_reflect_serde_opts;

#define RMJ_REFLECT_SERDE_MAGIC   "RMJR"
#define RMJ_REFLECT_SERDE_VERSION 1U

/* Deterministic FNV-1a 64-bit hashing */
RMJ_API rmj_u64 rmj_hash_fnv1a_64(const void* data, rmj_usize size);
RMJ_API rmj_u64 rmj_hash_cstr_64(const char* str);

/* Registry lifecycle (hash-indexed, dynamically growing, module-unload safe) */
RMJ_API rmj_result rmj_reflect_create(const rmj_allocator* alloc, rmj_u32 initial_capacity,
                                      rmj_reflect_registry** out_reg);
RMJ_API void       rmj_reflect_destroy(rmj_reflect_registry* reg);

/* Registration & hot-reload module teardown */
RMJ_API rmj_result rmj_reflect_register_enum(rmj_reflect_registry* reg, const rmj_enum_desc* desc,
                                             rmj_type_id* out_type_id);
RMJ_API rmj_result rmj_reflect_register(rmj_reflect_registry* reg, const rmj_type_desc* desc,
                                        rmj_type_id* out_type_id);
RMJ_API bool       rmj_reflect_module_has_dependents(const rmj_reflect_registry* reg, rmj_module_id module_id);
RMJ_API rmj_u32    rmj_reflect_module_entry_count(const rmj_reflect_registry* reg, rmj_module_id module_id);
RMJ_API rmj_u32    rmj_reflect_unregister_module(rmj_reflect_registry* reg, rmj_module_id module_id);

/* Queries (O(1) hash lookup) */
RMJ_API const rmj_type_desc*  rmj_reflect_find_by_id(const rmj_reflect_registry* reg, rmj_type_id type_id);
RMJ_API const rmj_type_desc*  rmj_reflect_find_by_name(const rmj_reflect_registry* reg, const char* name);
RMJ_API const rmj_enum_desc*  rmj_reflect_find_enum_by_id(const rmj_reflect_registry* reg, rmj_type_id type_id);
RMJ_API const rmj_enum_desc*  rmj_reflect_find_enum_by_name(const rmj_reflect_registry* reg, const char* name);
RMJ_API bool                  rmj_reflect_is_derived_from(const rmj_reflect_registry* reg,
                                                          rmj_type_id type_id, rmj_type_id base_id);
RMJ_API rmj_u32               rmj_reflect_type_count(const rmj_reflect_registry* reg);
RMJ_API rmj_u32               rmj_reflect_enum_count(const rmj_reflect_registry* reg);

/* Enum helpers */
RMJ_API const char* rmj_enum_name_from_value(const rmj_enum_desc* ed, rmj_i64 value);
RMJ_API bool        rmj_enum_value_from_name(const rmj_enum_desc* ed, const char* name, rmj_i64* out_val);

/* Flattened inheritance field & method listing (base -> derived order) */
RMJ_API rmj_result rmj_reflect_collect_fields(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                              const rmj_field_desc** out_fields, rmj_u32 max_out,
                                              rmj_u32* out_count);
RMJ_API const rmj_field_desc*  rmj_reflect_find_field(const rmj_reflect_registry* reg,
                                                      rmj_type_id type_id, const char* field_name);
RMJ_API const rmj_method_desc* rmj_reflect_find_method(const rmj_reflect_registry* reg,
                                                       rmj_type_id type_id, const char* method_name);

/* CDO default instance helpers */
RMJ_API rmj_result rmj_reflect_construct_default(const rmj_reflect_registry* reg,
                                                 rmj_type_id type_id, void* out_instance);
RMJ_API const void* rmj_reflect_get_default(const rmj_reflect_registry* reg, rmj_type_id type_id);
RMJ_API bool       rmj_reflect_field_is_default(const rmj_reflect_registry* reg,
                                                rmj_type_id type_id, const void* instance,
                                                const rmj_field_desc* field);

/* Typed property get/set (enforces READ_ONLY, CLAMPED, finite floats, enum checks, notifies change) */
RMJ_API rmj_result rmj_reflect_get_field(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                         const void* instance, const rmj_field_desc* field,
                                         rmj_u32 array_index, rmj_variant* out_val);
RMJ_API rmj_result rmj_reflect_set_field(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                         void* instance, const rmj_field_desc* field,
                                         rmj_u32 array_index, const rmj_variant* val,
                                         void* notify_ctx);

/* Nested path access: e.g. "engine.wheels[2].stiffness" */
RMJ_API rmj_result rmj_reflect_get_by_path(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                           const void* instance, const char* path,
                                           rmj_variant* out_val);
RMJ_API rmj_result rmj_reflect_set_by_path(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                           void* instance, const char* path,
                                           const rmj_variant* val, void* notify_ctx);

/* Generic method invocation */
RMJ_API rmj_result rmj_reflect_invoke(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                      void* instance, const char* method_name,
                                      const rmj_variant* args, rmj_u32 arg_count,
                                      rmj_variant* out_return);

/* Reflection-driven versioned binary serialization, delta, diff/patch & text dump */
RMJ_API rmj_result rmj_reflect_serialize_binary(
    const rmj_reflect_registry* reg, rmj_type_id type_id, const void* instance,
    const rmj_reflect_serde_opts* opts, rmj_bin_writer* writer
);
RMJ_API rmj_result rmj_reflect_deserialize_binary(
    const rmj_reflect_registry* reg, rmj_type_id type_id, void* instance,
    const rmj_reflect_serde_opts* opts, rmj_bin_reader* reader
);
/* Frame into CRC-32 RMJR container / unpack & deserialize */
RMJ_API rmj_result rmj_reflect_pack_binary(
    const rmj_reflect_registry* reg, const rmj_allocator* alloc, rmj_type_id type_id,
    const void* instance, const rmj_reflect_serde_opts* opts,
    rmj_u8** out_buf, rmj_usize* out_size
);
RMJ_API rmj_result rmj_reflect_unpack_binary(
    const rmj_reflect_registry* reg, rmj_type_id type_id, void* instance,
    const rmj_reflect_serde_opts* opts, const rmj_u8* buf, rmj_usize buf_size
);
/* Emit compact binary patch containing only fields differing between old_inst and new_inst */
RMJ_API rmj_result rmj_reflect_diff_binary(
    const rmj_reflect_registry* reg, rmj_type_id type_id,
    const void* base_inst, const void* target_inst,
    const rmj_reflect_serde_opts* opts, rmj_bin_writer* writer
);
/* Apply a diff patch produced by rmj_reflect_diff_binary onto instance (Undo/Redo / replication) */
RMJ_API rmj_result rmj_reflect_patch_binary(
    const rmj_reflect_registry* reg, rmj_type_id type_id,
    void* instance, const rmj_reflect_serde_opts* opts,
    rmj_bin_reader* reader
);
/* Human-readable structured text dump (for Git diffs, inspector debugging & logging) */
RMJ_API rmj_result rmj_reflect_dump_text(
    const rmj_reflect_registry* reg, rmj_type_id type_id, const void* instance,
    char* out_buf, rmj_usize buf_cap, rmj_usize* out_len
);
/* Matching structured text parser (all 26 types, containers, migration & unknown-field skip) */
RMJ_API rmj_result rmj_reflect_parse_text(
    const rmj_reflect_registry* reg, rmj_type_id type_id, void* instance,
    const char* text, rmj_usize text_len
);
/* Convenience variant that default-constructs instance (CDO) before parsing. */
RMJ_API rmj_result rmj_reflect_parse_text_default(
    const rmj_reflect_registry* reg, rmj_type_id type_id, void* instance,
    const char* text, rmj_usize text_len
);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_SERIALIZE_REFLECT_H */
