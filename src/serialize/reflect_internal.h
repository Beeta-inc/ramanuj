#ifndef RAMANUJ_SERIALIZE_REFLECT_INTERNAL_H
#define RAMANUJ_SERIALIZE_REFLECT_INTERNAL_H

#include "ramanuj/serialize/reflect.h"

#include <math.h>
#include <string.h>

static inline bool rmj_reflect_f32s_finite(const rmj_f32* arr, rmj_u32 n) {
    for (rmj_u32 i = 0U; i < n; ++i) {
        if (!isfinite(arr[i])) return false;
    }
    return true;
}

static inline bool rmj_reflect_read_enum_val(const void* p, rmj_usize esz, bool is_unsigned, rmj_i64* out_i, rmj_u64* out_u) {
    switch (esz) {
        case 1U:
            if (is_unsigned) { rmj_u8 v; memcpy(&v, p, 1U); if (out_u) *out_u = v; if (out_i) *out_i = (rmj_i64)v; }
            else             { rmj_i8 v; memcpy(&v, p, 1U); if (out_i) *out_i = v; if (out_u) *out_u = (rmj_u64)(rmj_u8)v; }
            return true;
        case 2U:
            if (is_unsigned) { rmj_u16 v; memcpy(&v, p, 2U); if (out_u) *out_u = v; if (out_i) *out_i = (rmj_i64)v; }
            else             { rmj_i16 v; memcpy(&v, p, 2U); if (out_i) *out_i = v; if (out_u) *out_u = (rmj_u64)(rmj_u16)v; }
            return true;
        case 4U:
            if (is_unsigned) { rmj_u32 v; memcpy(&v, p, 4U); if (out_u) *out_u = v; if (out_i) *out_i = (rmj_i64)v; }
            else             { rmj_i32 v; memcpy(&v, p, 4U); if (out_i) *out_i = v; if (out_u) *out_u = (rmj_u64)(rmj_u32)v; }
            return true;
        case 8U:
            if (is_unsigned) { rmj_u64 v; memcpy(&v, p, 8U); if (out_u) *out_u = v; if (out_i) *out_i = (rmj_i64)v; }
            else             { rmj_i64 v; memcpy(&v, p, 8U); if (out_i) *out_i = v; if (out_u) *out_u = (rmj_u64)v; }
            return true;
        default:
            return false;
    }
}

/* Type-aware recursive equality (no padding-byte memcmp false positives, handles strings & nested structs) */
bool rmj_reflect_scalar_equal(
    const rmj_reflect_registry* reg,
    const rmj_field_desc* f,
    const void* a_ptr,
    const void* b_ptr,
    rmj_u32 depth
);

bool rmj_reflect_field_equal(
    const rmj_reflect_registry* reg,
    const rmj_field_desc* f,
    const void* inst_a,
    const void* inst_b,
    rmj_u32 depth
);

/* Resolve CDO pointer for a specific field on type_id (falls back up base_type_id chain) */
const void* rmj_reflect_find_default_for_field(
    const rmj_reflect_registry* reg,
    rmj_type_id type_id,
    const rmj_field_desc* field
);

/* Internal field collection cap shared across reflect.c and reflect_serde.c */
#define RMJ_REFLECT_MAX_FIELDS_FLAT 512U

#endif /* RAMANUJ_SERIALIZE_REFLECT_INTERNAL_H */
