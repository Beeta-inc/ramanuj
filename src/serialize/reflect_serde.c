#include "reflect_internal.h"

#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define RMJ_REFLECT_MAX_ARRAY_ELEMS 1048576U

static rmj_u32 effective_req_flags(const rmj_reflect_serde_opts* opts) {
    if (opts && opts->required_flags != 0U) return opts->required_flags;
    return RMJ_FIELD_FLAG_SERIALIZE;
}

static bool field_passes_filter(const rmj_field_desc* f, const rmj_reflect_serde_opts* opts) {
    rmj_u32 req = effective_req_flags(opts);
    rmj_u32 excl = opts ? opts->excluded_flags : RMJ_FIELD_FLAG_TRANSIENT;
    if ((f->flags & req) == 0U) return false;
    if ((f->flags & excl) != 0U) return false;
    return true;
}

static rmj_result write_scalar_bin(const rmj_reflect_registry* reg, const rmj_field_desc* f,
                                   const void* p, const void* diff_p,
                                   const rmj_reflect_serde_opts* opts,
                                   rmj_bin_writer* w, rmj_u32 depth);
static rmj_result read_scalar_bin(const rmj_reflect_registry* reg, const rmj_field_desc* f,
                                  rmj_u8 wire_type, void* p, const rmj_reflect_serde_opts* opts,
                                  bool reject_unfiltered_dyn, rmj_bin_reader* r, rmj_u32 depth);
static rmj_result ser_object_impl(const rmj_reflect_registry* reg, rmj_type_id tid,
                                  const void* inst, const void* diff_base,
                                  const rmj_reflect_serde_opts* opts,
                                  rmj_bin_writer* w, rmj_u32 depth);
static rmj_result deser_object_impl(const rmj_reflect_registry* reg, rmj_type_id tid,
                                    void* inst, bool reset_to_default,
                                    const rmj_reflect_serde_opts* opts,
                                    bool reject_unfiltered_dyn,
                                    rmj_bin_reader* r, rmj_u32 depth);

static void patch_u32_le(rmj_u8* dst, rmj_u32 v) {
    dst[0] = (rmj_u8)(v & 0xFFU);
    dst[1] = (rmj_u8)((v >> 8U) & 0xFFU);
    dst[2] = (rmj_u8)((v >> 16U) & 0xFFU);
    dst[3] = (rmj_u8)((v >> 24U) & 0xFFU);
}

static rmj_result write_u64_pair(rmj_bin_writer* w, const void* p) {
    rmj_u64 v = 0ULL; memcpy(&v, p, 8U);
    return rmj_bin_writer_write_u64(w, v);
}

static rmj_result write_i64_raw(rmj_bin_writer* w, rmj_i64 v) {
    rmj_u64 u = 0ULL; memcpy(&u, &v, 8U);
    return rmj_bin_writer_write_u64(w, u);
}

static rmj_result write_f64_raw(rmj_bin_writer* w, rmj_f64 v) {
    rmj_u64 u = 0ULL; memcpy(&u, &v, 8U);
    return rmj_bin_writer_write_u64(w, u);
}

static rmj_result read_i64_raw(rmj_bin_reader* r, rmj_i64* out_v) {
    rmj_u64 u = 0ULL;
    rmj_result res = rmj_bin_reader_read_u64(r, &u);
    if (!rmj_result_is_ok(res)) return res;
    memcpy(out_v, &u, 8U);
    return RMJ_OK;
}

static rmj_result read_f64_raw(rmj_bin_reader* r, rmj_f64* out_v) {
    rmj_u64 u = 0ULL;
    rmj_result res = rmj_bin_reader_read_u64(r, &u);
    if (!rmj_result_is_ok(res)) return res;
    memcpy(out_v, &u, 8U);
    return RMJ_OK;
}

static rmj_result write_f32_arr(rmj_bin_writer* w, const rmj_f32* arr, rmj_u32 n) {
    for (rmj_u32 i = 0U; i < n; ++i) (void)rmj_bin_writer_write_f32(w, arr[i]);
    return w->error;
}

static rmj_result read_f32_arr(rmj_bin_reader* r, rmj_f32* arr, rmj_u32 n) {
    for (rmj_u32 i = 0U; i < n; ++i) {
        rmj_result res = rmj_bin_reader_read_f32(r, &arr[i]);
        if (!rmj_result_is_ok(res)) return res;
        if (!isfinite(arr[i])) return RMJ_ERR_CORRUPT_DATA;
    }
    return RMJ_OK;
}

static rmj_usize min_wire_bytes(rmj_u8 wire_type) {
    switch ((rmj_field_type)wire_type) {
        case RMJ_FIELD_BOOL:
        case RMJ_FIELD_I8:
        case RMJ_FIELD_U8:       return 1U;
        case RMJ_FIELD_I16:
        case RMJ_FIELD_U16:      return 2U;
        case RMJ_FIELD_I32:
        case RMJ_FIELD_U32:
        case RMJ_FIELD_F32:
        case RMJ_FIELD_STRING:   return 4U;
        case RMJ_FIELD_I64:
        case RMJ_FIELD_U64:
        case RMJ_FIELD_F64:
        case RMJ_FIELD_ASSET_ID:
        case RMJ_FIELD_TYPE_ID:
        case RMJ_FIELD_ENTITY:
        case RMJ_FIELD_ENUM:
        case RMJ_FIELD_BITFLAGS:
        case RMJ_FIELD_VEC2:
        case RMJ_FIELD_STRUCT:   return 8U;
        case RMJ_FIELD_VEC3:     return 12U;
        case RMJ_FIELD_VEC4:
        case RMJ_FIELD_COLOR_RGBA:
        case RMJ_FIELD_QUAT:     return 16U;
        case RMJ_FIELD_AABB:     return 24U;
        case RMJ_FIELD_TRANSFORM:return 40U;
        case RMJ_FIELD_MAT4:     return 64U;
    }
    return 0U;
}

static rmj_result write_scalar_bin(const rmj_reflect_registry* reg, const rmj_field_desc* f,
                                   const void* p, const void* diff_p,
                                   const rmj_reflect_serde_opts* opts,
                                   rmj_bin_writer* w, rmj_u32 depth) {
    switch (f->type) {
        case RMJ_FIELD_BOOL: { bool v = false; memcpy(&v, p, sizeof(v)); return rmj_bin_writer_write_u8(w, v ? 1U : 0U); }
        case RMJ_FIELD_I8:   { rmj_i8 v; memcpy(&v, p, 1U); return rmj_bin_writer_write_u8(w, (rmj_u8)v); }
        case RMJ_FIELD_I16:  { rmj_i16 v; memcpy(&v, p, 2U); return rmj_bin_writer_write_u16(w, (rmj_u16)v); }
        case RMJ_FIELD_I32:  { rmj_i32 v; memcpy(&v, p, 4U); return rmj_bin_writer_write_i32(w, v); }
        case RMJ_FIELD_I64:  { rmj_i64 v; memcpy(&v, p, 8U); return write_i64_raw(w, v); }
        case RMJ_FIELD_U8:   { rmj_u8 v; memcpy(&v, p, 1U); return rmj_bin_writer_write_u8(w, v); }
        case RMJ_FIELD_U16:  { rmj_u16 v; memcpy(&v, p, 2U); return rmj_bin_writer_write_u16(w, v); }
        case RMJ_FIELD_U32:  { rmj_u32 v; memcpy(&v, p, 4U); return rmj_bin_writer_write_u32(w, v); }
        case RMJ_FIELD_U64:
        case RMJ_FIELD_ASSET_ID:
        case RMJ_FIELD_TYPE_ID:
        case RMJ_FIELD_ENTITY: return write_u64_pair(w, p);
        case RMJ_FIELD_F32:  { rmj_f32 v; memcpy(&v, p, 4U); return rmj_bin_writer_write_f32(w, v); }
        case RMJ_FIELD_F64:  { rmj_f64 v; memcpy(&v, p, 8U); return write_f64_raw(w, v); }
        case RMJ_FIELD_VEC2: return write_f32_arr(w, (const rmj_f32*)p, 2U);
        case RMJ_FIELD_VEC3: return write_f32_arr(w, (const rmj_f32*)p, 3U);
        case RMJ_FIELD_VEC4:
        case RMJ_FIELD_COLOR_RGBA:
        case RMJ_FIELD_QUAT: return write_f32_arr(w, (const rmj_f32*)p, 4U);
        case RMJ_FIELD_MAT4: return write_f32_arr(w, (const rmj_f32*)p, 16U);
        case RMJ_FIELD_TRANSFORM: return write_f32_arr(w, (const rmj_f32*)p, 10U);
        case RMJ_FIELD_AABB: return write_f32_arr(w, (const rmj_f32*)p, 6U);
        case RMJ_FIELD_STRING: {
            rmj_usize cap = f->elem_size ? f->elem_size : f->size;
            const char* s = (const char*)p;
            rmj_usize n = strnlen(s, cap);
            if (n > UINT32_MAX) return RMJ_ERR_CAPACITY;
            rmj_result res = rmj_bin_writer_write_u32(w, (rmj_u32)n);
            if (!rmj_result_is_ok(res)) return res;
            if (n > 0U) res = rmj_bin_writer_write_bytes(w, s, n);
            return res;
        }
        case RMJ_FIELD_ENUM: {
            rmj_i64 iv = 0;
            rmj_usize esz = f->elem_size ? f->elem_size : 4U;
            if (!rmj_reflect_read_enum_val(p, esz, false, &iv, NULL)) return RMJ_ERR_INVALID_ARG;
            return write_i64_raw(w, iv);
        }
        case RMJ_FIELD_BITFLAGS: {
            rmj_u64 uv = 0ULL;
            rmj_usize esz = f->elem_size ? f->elem_size : 4U;
            if (!rmj_reflect_read_enum_val(p, esz, true, NULL, &uv)) return RMJ_ERR_INVALID_ARG;
            return rmj_bin_writer_write_u64(w, uv);
        }
        case RMJ_FIELD_STRUCT:
            return ser_object_impl(reg, f->sub_type_id, p, diff_p, opts, w, depth + 1U);
    }
    return RMJ_ERR_INVALID_ARG;
}

/* Exact tagged numeric carrier for lossless, UB-free schema coercion */
typedef enum num_tag {
    NUM_SIGNED = 0,
    NUM_UNSIGNED,
    NUM_FLOAT
} num_tag;

typedef struct tagged_num {
    num_tag tag;
    union {
        rmj_i64 i;
        rmj_u64 u;
        rmj_f64 f;
    } v;
} tagged_num;

static bool read_tagged_num(rmj_u8 wire_type, rmj_bin_reader* r, tagged_num* out) {
    switch ((rmj_field_type)wire_type) {
        case RMJ_FIELD_I8:  { rmj_u8 b;  if (!rmj_result_is_ok(rmj_bin_reader_read_u8(r, &b))) return false; out->tag = NUM_SIGNED; out->v.i = (rmj_i8)b; return true; }
        case RMJ_FIELD_I16: { rmj_u16 b; if (!rmj_result_is_ok(rmj_bin_reader_read_u16(r, &b))) return false; out->tag = NUM_SIGNED; out->v.i = (rmj_i16)b; return true; }
        case RMJ_FIELD_I32: { rmj_i32 v; if (!rmj_result_is_ok(rmj_bin_reader_read_i32(r, &v))) return false; out->tag = NUM_SIGNED; out->v.i = v; return true; }
        case RMJ_FIELD_I64: { rmj_i64 v; if (!rmj_result_is_ok(read_i64_raw(r, &v))) return false; out->tag = NUM_SIGNED; out->v.i = v; return true; }
        case RMJ_FIELD_U8:  { rmj_u8 v;  if (!rmj_result_is_ok(rmj_bin_reader_read_u8(r, &v))) return false; out->tag = NUM_UNSIGNED; out->v.u = v; return true; }
        case RMJ_FIELD_U16: { rmj_u16 v; if (!rmj_result_is_ok(rmj_bin_reader_read_u16(r, &v))) return false; out->tag = NUM_UNSIGNED; out->v.u = v; return true; }
        case RMJ_FIELD_U32: { rmj_u32 v; if (!rmj_result_is_ok(rmj_bin_reader_read_u32(r, &v))) return false; out->tag = NUM_UNSIGNED; out->v.u = v; return true; }
        case RMJ_FIELD_U64: { rmj_u64 v; if (!rmj_result_is_ok(rmj_bin_reader_read_u64(r, &v))) return false; out->tag = NUM_UNSIGNED; out->v.u = v; return true; }
        case RMJ_FIELD_F32: { rmj_f32 v; if (!rmj_result_is_ok(rmj_bin_reader_read_f32(r, &v)) || !isfinite(v)) return false; out->tag = NUM_FLOAT; out->v.f = (rmj_f64)v; return true; }
        case RMJ_FIELD_F64: { rmj_f64 v; if (!rmj_result_is_ok(read_f64_raw(r, &v)) || !isfinite(v)) return false; out->tag = NUM_FLOAT; out->v.f = v; return true; }
        default: return false;
    }
}

static bool num_to_i64(tagged_num n, rmj_i64 lo, rmj_i64 hi, rmj_i64* out) {
    rmj_i64 v = 0;
    if (n.tag == NUM_SIGNED) {
        v = n.v.i;
    } else if (n.tag == NUM_UNSIGNED) {
        if (n.v.u > (rmj_u64)INT64_MAX) return false;
        v = (rmj_i64)n.v.u;
    } else {
        if (!isfinite(n.v.f) || n.v.f < -9223372036854775808.0 || n.v.f >= 9223372036854775808.0) return false;
        v = (rmj_i64)n.v.f;
    }
    if (v < lo || v > hi) return false;
    *out = v;
    return true;
}

static bool num_to_u64(tagged_num n, rmj_u64 hi, rmj_u64* out) {
    rmj_u64 v = 0ULL;
    if (n.tag == NUM_UNSIGNED) {
        v = n.v.u;
    } else if (n.tag == NUM_SIGNED) {
        if (n.v.i < 0) return false;
        v = (rmj_u64)n.v.i;
    } else {
        if (!isfinite(n.v.f) || n.v.f < 0.0 || n.v.f >= 18446744073709551616.0) return false;
        v = (rmj_u64)n.v.f;
    }
    if (v > hi) return false;
    *out = v;
    return true;
}

static bool num_to_f64(tagged_num n, rmj_f64* out) {
    if (n.tag == NUM_SIGNED) *out = (rmj_f64)n.v.i;
    else if (n.tag == NUM_UNSIGNED) *out = (rmj_f64)n.v.u;
    else *out = n.v.f;
    return isfinite(*out);
}

static rmj_result read_scalar_bin(const rmj_reflect_registry* reg, const rmj_field_desc* f,
                                  rmj_u8 wire_type, void* p, const rmj_reflect_serde_opts* opts,
                                  bool reject_unfiltered_dyn, rmj_bin_reader* r, rmj_u32 depth) {
    /* Exact range-checked numeric coercion path when schema changed integer/float width */
    if (wire_type != (rmj_u8)f->type) {
        tagged_num tn;
        if (!read_tagged_num(wire_type, r, &tn)) return RMJ_ERR_CORRUPT_DATA;
        switch (f->type) {
            case RMJ_FIELD_I8:  { rmj_i64 iv; if (!num_to_i64(tn, INT8_MIN, INT8_MAX, &iv)) return RMJ_ERR_CORRUPT_DATA; rmj_i8 v = (rmj_i8)iv; memcpy(p, &v, 1U); return RMJ_OK; }
            case RMJ_FIELD_I16: { rmj_i64 iv; if (!num_to_i64(tn, INT16_MIN, INT16_MAX, &iv)) return RMJ_ERR_CORRUPT_DATA; rmj_i16 v = (rmj_i16)iv; memcpy(p, &v, 2U); return RMJ_OK; }
            case RMJ_FIELD_I32: { rmj_i64 iv; if (!num_to_i64(tn, INT32_MIN, INT32_MAX, &iv)) return RMJ_ERR_CORRUPT_DATA; rmj_i32 v = (rmj_i32)iv; memcpy(p, &v, 4U); return RMJ_OK; }
            case RMJ_FIELD_I64: { rmj_i64 iv; if (!num_to_i64(tn, INT64_MIN, INT64_MAX, &iv)) return RMJ_ERR_CORRUPT_DATA; memcpy(p, &iv, 8U); return RMJ_OK; }
            case RMJ_FIELD_U8:  { rmj_u64 uv; if (!num_to_u64(tn, UINT8_MAX, &uv)) return RMJ_ERR_CORRUPT_DATA; rmj_u8 v = (rmj_u8)uv; memcpy(p, &v, 1U); return RMJ_OK; }
            case RMJ_FIELD_U16: { rmj_u64 uv; if (!num_to_u64(tn, UINT16_MAX, &uv)) return RMJ_ERR_CORRUPT_DATA; rmj_u16 v = (rmj_u16)uv; memcpy(p, &v, 2U); return RMJ_OK; }
            case RMJ_FIELD_U32: { rmj_u64 uv; if (!num_to_u64(tn, UINT32_MAX, &uv)) return RMJ_ERR_CORRUPT_DATA; rmj_u32 v = (rmj_u32)uv; memcpy(p, &v, 4U); return RMJ_OK; }
            case RMJ_FIELD_U64: { rmj_u64 uv; if (!num_to_u64(tn, UINT64_MAX, &uv)) return RMJ_ERR_CORRUPT_DATA; memcpy(p, &uv, 8U); return RMJ_OK; }
            case RMJ_FIELD_F32: { rmj_f64 fv; if (!num_to_f64(tn, &fv)) return RMJ_ERR_CORRUPT_DATA; rmj_f32 v = (rmj_f32)fv; if (!isfinite(v)) return RMJ_ERR_CORRUPT_DATA; memcpy(p, &v, 4U); return RMJ_OK; }
            case RMJ_FIELD_F64: { rmj_f64 fv; if (!num_to_f64(tn, &fv)) return RMJ_ERR_CORRUPT_DATA; memcpy(p, &fv, 8U); return RMJ_OK; }
            default: return RMJ_ERR_CORRUPT_DATA;
        }
    }

    switch (f->type) {
        case RMJ_FIELD_BOOL: { rmj_u8 b = 0U; rmj_result res = rmj_bin_reader_read_u8(r, &b); if (!rmj_result_is_ok(res)) return res; bool v = (b != 0U); memcpy(p, &v, sizeof(v)); return RMJ_OK; }
        case RMJ_FIELD_I8:   { rmj_u8 b = 0U; rmj_result res = rmj_bin_reader_read_u8(r, &b); if (!rmj_result_is_ok(res)) return res; rmj_i8 v = (rmj_i8)b; memcpy(p, &v, 1U); return RMJ_OK; }
        case RMJ_FIELD_I16:  { rmj_u16 b = 0U; rmj_result res = rmj_bin_reader_read_u16(r, &b); if (!rmj_result_is_ok(res)) return res; rmj_i16 v = (rmj_i16)b; memcpy(p, &v, 2U); return RMJ_OK; }
        case RMJ_FIELD_I32:  { rmj_i32 v = 0; rmj_result res = rmj_bin_reader_read_i32(r, &v); if (!rmj_result_is_ok(res)) return res; memcpy(p, &v, 4U); return RMJ_OK; }
        case RMJ_FIELD_I64:  { rmj_i64 v = 0; rmj_result res = read_i64_raw(r, &v); if (!rmj_result_is_ok(res)) return res; memcpy(p, &v, 8U); return RMJ_OK; }
        case RMJ_FIELD_U8:   { rmj_u8 v = 0U; rmj_result res = rmj_bin_reader_read_u8(r, &v); if (!rmj_result_is_ok(res)) return res; memcpy(p, &v, 1U); return RMJ_OK; }
        case RMJ_FIELD_U16:  { rmj_u16 v = 0U; rmj_result res = rmj_bin_reader_read_u16(r, &v); if (!rmj_result_is_ok(res)) return res; memcpy(p, &v, 2U); return RMJ_OK; }
        case RMJ_FIELD_U32:  { rmj_u32 v = 0U; rmj_result res = rmj_bin_reader_read_u32(r, &v); if (!rmj_result_is_ok(res)) return res; memcpy(p, &v, 4U); return RMJ_OK; }
        case RMJ_FIELD_U64:
        case RMJ_FIELD_ASSET_ID:
        case RMJ_FIELD_TYPE_ID:
        case RMJ_FIELD_ENTITY: { rmj_u64 v = 0ULL; rmj_result res = rmj_bin_reader_read_u64(r, &v); if (!rmj_result_is_ok(res)) return res; memcpy(p, &v, 8U); return RMJ_OK; }
        case RMJ_FIELD_F32:  { rmj_f32 v = 0.0f; rmj_result res = rmj_bin_reader_read_f32(r, &v); if (!rmj_result_is_ok(res)) return res; if (!isfinite(v)) return RMJ_ERR_CORRUPT_DATA; memcpy(p, &v, 4U); return RMJ_OK; }
        case RMJ_FIELD_F64:  { rmj_f64 v = 0.0; rmj_result res = read_f64_raw(r, &v); if (!rmj_result_is_ok(res)) return res; if (!isfinite(v)) return RMJ_ERR_CORRUPT_DATA; memcpy(p, &v, 8U); return RMJ_OK; }
        case RMJ_FIELD_VEC2: return read_f32_arr(r, (rmj_f32*)p, 2U);
        case RMJ_FIELD_VEC3: return read_f32_arr(r, (rmj_f32*)p, 3U);
        case RMJ_FIELD_VEC4:
        case RMJ_FIELD_COLOR_RGBA:
        case RMJ_FIELD_QUAT: return read_f32_arr(r, (rmj_f32*)p, 4U);
        case RMJ_FIELD_MAT4: return read_f32_arr(r, (rmj_f32*)p, 16U);
        case RMJ_FIELD_TRANSFORM: return read_f32_arr(r, (rmj_f32*)p, 10U);
        case RMJ_FIELD_AABB: return read_f32_arr(r, (rmj_f32*)p, 6U);
        case RMJ_FIELD_STRING: {
            rmj_usize cap = f->elem_size ? f->elem_size : f->size;
            return rmj_bin_reader_read_str(r, (char*)p, cap);
        }
        case RMJ_FIELD_ENUM: {
            rmj_i64 iv = 0;
            rmj_result res = read_i64_raw(r, &iv);
            if (!rmj_result_is_ok(res)) return res;
            rmj_usize esz = f->elem_size ? f->elem_size : 4U;
            if (esz == 1U) {
                if (iv < INT8_MIN || iv > INT8_MAX) return RMJ_ERR_CORRUPT_DATA;
                rmj_i8 v = (rmj_i8)iv; memcpy(p, &v, 1U);
            } else if (esz == 2U) {
                if (iv < INT16_MIN || iv > INT16_MAX) return RMJ_ERR_CORRUPT_DATA;
                rmj_i16 v = (rmj_i16)iv; memcpy(p, &v, 2U);
            } else if (esz == 4U) {
                if (iv < INT32_MIN || iv > INT32_MAX) return RMJ_ERR_CORRUPT_DATA;
                rmj_i32 v = (rmj_i32)iv; memcpy(p, &v, 4U);
            } else if (esz == 8U) {
                memcpy(p, &iv, 8U);
            } else return RMJ_ERR_CORRUPT_DATA;
            return RMJ_OK;
        }
        case RMJ_FIELD_BITFLAGS: {
            rmj_u64 uv = 0ULL;
            rmj_result res = rmj_bin_reader_read_u64(r, &uv);
            if (!rmj_result_is_ok(res)) return res;
            rmj_usize esz = f->elem_size ? f->elem_size : 4U;
            if (esz == 1U) {
                if (uv > UINT8_MAX) return RMJ_ERR_CORRUPT_DATA;
                rmj_u8 v = (rmj_u8)uv; memcpy(p, &v, 1U);
            } else if (esz == 2U) {
                if (uv > UINT16_MAX) return RMJ_ERR_CORRUPT_DATA;
                rmj_u16 v = (rmj_u16)uv; memcpy(p, &v, 2U);
            } else if (esz == 4U) {
                if (uv > UINT32_MAX) return RMJ_ERR_CORRUPT_DATA;
                rmj_u32 v = (rmj_u32)uv; memcpy(p, &v, 4U);
            } else if (esz == 8U) {
                memcpy(p, &uv, 8U);
            } else return RMJ_ERR_CORRUPT_DATA;
            return RMJ_OK;
        }
        case RMJ_FIELD_STRUCT:
            return deser_object_impl(reg, f->sub_type_id, p, false, opts, reject_unfiltered_dyn, r, depth + 1U);
    }
    return RMJ_ERR_CORRUPT_DATA;
}

static rmj_result ser_object_impl(const rmj_reflect_registry* reg, rmj_type_id tid,
                                  const void* inst, const void* diff_base,
                                  const rmj_reflect_serde_opts* opts,
                                  rmj_bin_writer* w, rmj_u32 depth) {
    if (depth > RMJ_REFLECT_MAX_DEPTH) return RMJ_ERR_CAPACITY;
    const rmj_type_desc* td = rmj_reflect_find_by_id(reg, tid);
    if (!td) return RMJ_ERR_NOT_FOUND;

    const void* base = diff_base ? diff_base : ((opts && opts->delta_against_default) ? td->default_instance : NULL);
    const rmj_field_desc* fields[RMJ_REFLECT_MAX_FIELDS_FLAT];
    rmj_u32 fcount = 0U;
    rmj_result r = rmj_reflect_collect_fields(reg, tid, fields, RMJ_REFLECT_MAX_FIELDS_FLAT, &fcount);
    if (!rmj_result_is_ok(r)) return r;
    if (fcount > RMJ_REFLECT_MAX_FIELDS_FLAT) return RMJ_ERR_CAPACITY;

    /* Count eligible fields */
    rmj_u32 write_cnt = 0U;
    for (rmj_u32 i = 0U; i < fcount; ++i) {
        if (!field_passes_filter(fields[i], opts)) continue;
        if (base && rmj_reflect_field_equal(reg, fields[i], inst, base, depth)) continue;
        write_cnt++;
    }

    (void)rmj_bin_writer_write_u32(w, td->version);
    (void)rmj_bin_writer_write_u32(w, write_cnt);

    for (rmj_u32 i = 0U; i < fcount; ++i) {
        const rmj_field_desc* f = fields[i];
        if (!field_passes_filter(f, opts)) continue;
        if (base && rmj_reflect_field_equal(reg, f, inst, base, depth)) continue;

        /* Write field header in-place and backpatch psize after payload (zero temp allocs) */
        (void)rmj_bin_writer_write_u64(w, f->name_hash);
        (void)rmj_bin_writer_write_u8(w, (rmj_u8)f->type);
        (void)rmj_bin_writer_write_u8(w, (rmj_u8)f->container);
        rmj_usize psize_off = w->size;
        (void)rmj_bin_writer_write_u32(w, 0U);
        if (!rmj_result_is_ok(w->error)) return w->error;
        rmj_usize payload_start = w->size;

        const rmj_u8* fp = (const rmj_u8*)inst + f->offset;
        const rmj_u8* bp = base ? ((const rmj_u8*)base + f->offset) : NULL;

        if (f->container == RMJ_CONTAINER_NONE) {
            r = write_scalar_bin(reg, f, fp, bp, opts, w, depth);
        } else if (f->container == RMJ_CONTAINER_FIXED_ARRAY) {
            (void)rmj_bin_writer_write_u32(w, f->array_len);
            for (rmj_u32 e = 0U; e < f->array_len && rmj_result_is_ok(r); ++e) {
                const void* dep = bp ? (const void*)(bp + (rmj_usize)e * f->elem_size) : NULL;
                r = write_scalar_bin(reg, f, fp + (rmj_usize)e * f->elem_size, dep, opts, w, depth);
            }
        } else if (f->container == RMJ_CONTAINER_DYNAMIC_ARRAY) {
            rmj_u32 cnt = f->array_ops->get_count(fp);
            if (cnt > RMJ_REFLECT_MAX_ARRAY_ELEMS) return RMJ_ERR_CAPACITY;
            rmj_u32 bcnt = bp ? f->array_ops->get_count(bp) : 0U;
            bool can_diff_elems = (bp != NULL && cnt == bcnt);
            (void)rmj_bin_writer_write_u32(w, cnt);
            for (rmj_u32 e = 0U; e < cnt && rmj_result_is_ok(r); ++e) {
                const void* ep = f->array_ops->get_elem_const(fp, e);
                if (!ep) return RMJ_ERR_INVALID_ARG;
                const void* dep = can_diff_elems ? f->array_ops->get_elem_const(bp, e) : NULL;
                r = write_scalar_bin(reg, f, ep, dep, opts, w, depth);
            }
        }

        if (!rmj_result_is_ok(r)) return r;
        if (!rmj_result_is_ok(w->error)) return w->error;
        rmj_usize payload_len = w->size - payload_start;
        if (payload_len > UINT32_MAX) return RMJ_ERR_CAPACITY;
        patch_u32_le(w->data + psize_off, (rmj_u32)payload_len);
    }
    return w->error;
}

static void clear_dynamic_arrays_filtered(const rmj_reflect_registry* reg, rmj_type_id tid,
                                          void* inst, const rmj_reflect_serde_opts* filter,
                                          rmj_u32 depth);

static void clear_dyn_array_field(const rmj_reflect_registry* reg, const rmj_field_desc* f,
                                  void* fp, rmj_u32 depth) {
    if (!f->array_ops) return;
    if (f->type == RMJ_FIELD_STRUCT && f->array_ops->get_count && f->array_ops->get_elem &&
        depth < RMJ_REFLECT_MAX_DEPTH) {
        rmj_u32 cnt = f->array_ops->get_count(fp);
        for (rmj_u32 e = 0U; e < cnt; ++e) {
            void* ep = f->array_ops->get_elem(fp, e);
            if (ep) clear_dynamic_arrays_filtered(reg, f->sub_type_id, ep, NULL, depth + 1U);
        }
    }
    if (f->array_ops->clear) f->array_ops->clear(fp);
    else if (f->array_ops->resize) (void)f->array_ops->resize(fp, 0U);
}

static void clear_dynamic_arrays_filtered(const rmj_reflect_registry* reg, rmj_type_id tid,
                                          void* inst, const rmj_reflect_serde_opts* filter,
                                          rmj_u32 depth) {
    if (!reg || !inst || depth > RMJ_REFLECT_MAX_DEPTH) return;
    const rmj_field_desc* fields[RMJ_REFLECT_MAX_FIELDS_FLAT];
    rmj_u32 fcount = 0U;
    if (!rmj_result_is_ok(rmj_reflect_collect_fields(reg, tid, fields, RMJ_REFLECT_MAX_FIELDS_FLAT, &fcount))) {
        return;
    }
    if (fcount > RMJ_REFLECT_MAX_FIELDS_FLAT) return;
    for (rmj_u32 k = 0U; k < fcount; ++k) {
        const rmj_field_desc* f = fields[k];
        if (filter && !field_passes_filter(f, filter)) continue;
        rmj_u8* fp = (rmj_u8*)inst + f->offset;
        if (f->container == RMJ_CONTAINER_NONE) {
            if (f->type == RMJ_FIELD_STRUCT && depth < RMJ_REFLECT_MAX_DEPTH) {
                clear_dynamic_arrays_filtered(reg, f->sub_type_id, fp, filter, depth + 1U);
            }
        } else if (f->container == RMJ_CONTAINER_FIXED_ARRAY) {
            if (f->type == RMJ_FIELD_STRUCT && depth < RMJ_REFLECT_MAX_DEPTH) {
                for (rmj_u32 e = 0U; e < f->array_len; ++e) {
                    clear_dynamic_arrays_filtered(reg, f->sub_type_id,
                                                  fp + (rmj_usize)e * f->elem_size, filter, depth + 1U);
                }
            }
        } else if (f->container == RMJ_CONTAINER_DYNAMIC_ARRAY) {
            clear_dyn_array_field(reg, f, fp, depth);
        }
    }
}

static void clear_dynamic_arrays_recursive(const rmj_reflect_registry* reg, rmj_type_id tid,
                                           void* inst, rmj_u32 depth) {
    clear_dynamic_arrays_filtered(reg, tid, inst, NULL, depth);
}

static void zero_dynamic_arrays_filtered(const rmj_reflect_registry* reg, rmj_type_id tid,
                                         void* inst, const rmj_reflect_serde_opts* filter,
                                         rmj_u32 depth) {
    if (!reg || !inst || depth > RMJ_REFLECT_MAX_DEPTH) return;
    const rmj_field_desc* fields[RMJ_REFLECT_MAX_FIELDS_FLAT];
    rmj_u32 fcount = 0U;
    if (!rmj_result_is_ok(rmj_reflect_collect_fields(reg, tid, fields, RMJ_REFLECT_MAX_FIELDS_FLAT, &fcount))) {
        return;
    }
    if (fcount > RMJ_REFLECT_MAX_FIELDS_FLAT) return;
    for (rmj_u32 k = 0U; k < fcount; ++k) {
        const rmj_field_desc* f = fields[k];
        if (filter && !field_passes_filter(f, filter)) continue;
        rmj_u8* fp = (rmj_u8*)inst + f->offset;
        if (f->container == RMJ_CONTAINER_NONE) {
            if (f->type == RMJ_FIELD_STRUCT && depth < RMJ_REFLECT_MAX_DEPTH) {
                zero_dynamic_arrays_filtered(reg, f->sub_type_id, fp, filter, depth + 1U);
            }
        } else if (f->container == RMJ_CONTAINER_FIXED_ARRAY) {
            if (f->type == RMJ_FIELD_STRUCT && depth < RMJ_REFLECT_MAX_DEPTH) {
                for (rmj_u32 e = 0U; e < f->array_len; ++e) {
                    zero_dynamic_arrays_filtered(reg, f->sub_type_id,
                                                 fp + (rmj_usize)e * f->elem_size, filter, depth + 1U);
                }
            }
        } else if (f->container == RMJ_CONTAINER_DYNAMIC_ARRAY && f->size > 0U) {
            memset(fp, 0, f->size);
        }
    }
}

static rmj_result deser_object_impl(const rmj_reflect_registry* reg, rmj_type_id tid,
                                    void* inst, bool reset_to_default,
                                    const rmj_reflect_serde_opts* opts,
                                    bool reject_unfiltered_dyn,
                                    rmj_bin_reader* r, rmj_u32 depth) {
    if (depth > RMJ_REFLECT_MAX_DEPTH) return RMJ_ERR_CORRUPT_DATA;
    const rmj_type_desc* td = rmj_reflect_find_by_id(reg, tid);
    if (!td) return RMJ_ERR_NOT_FOUND;

    if (reset_to_default) {
        rmj_result dr = rmj_reflect_construct_default(reg, tid, inst);
        if (!rmj_result_is_ok(dr)) return dr;
    }

    rmj_u32 file_ver = 0U, fcount = 0U;
    (void)rmj_bin_reader_read_u32(r, &file_ver);
    (void)rmj_bin_reader_read_u32(r, &fcount);
    if (!rmj_result_is_ok(r->error)) return r->error;
    if (file_ver > td->version) return RMJ_ERR_UNSUPPORTED_VERSION;
    if (file_ver != td->version && !td->on_migrate) return RMJ_ERR_UNSUPPORTED_VERSION;
    if (fcount > RMJ_REFLECT_MAX_FIELDS_FLAT) return RMJ_ERR_CORRUPT_DATA;

    const rmj_field_desc* fields[RMJ_REFLECT_MAX_FIELDS_FLAT];
    rmj_u32 local_cnt = 0U;
    rmj_result cr = rmj_reflect_collect_fields(reg, tid, fields, RMJ_REFLECT_MAX_FIELDS_FLAT, &local_cnt);
    if (!rmj_result_is_ok(cr)) return cr;
    if (local_cnt > RMJ_REFLECT_MAX_FIELDS_FLAT) return RMJ_ERR_CAPACITY;

    rmj_result fail_r = RMJ_OK;
    for (rmj_u32 i = 0U; i < fcount; ++i) {
        rmj_u64 hash = 0ULL;
        rmj_u8 wtype = 0U, wcont = 0U;
        rmj_u32 psize = 0U;
        (void)rmj_bin_reader_read_u64(r, &hash);
        (void)rmj_bin_reader_read_u8(r, &wtype);
        (void)rmj_bin_reader_read_u8(r, &wcont);
        (void)rmj_bin_reader_read_u32(r, &psize);
        if (!rmj_result_is_ok(r->error)) { fail_r = r->error; break; }
        if (psize > r->size - r->cursor) { fail_r = RMJ_ERR_CORRUPT_DATA; break; }

        /* Slice exact field window for guaranteed bounds safety and unknown-field skip */
        rmj_bin_reader fr = { r->data + r->cursor, psize, 0U, RMJ_OK };
        r->cursor += psize;

        /* Search derived-to-base so derived fields shadow base fields of the same name */
        const rmj_field_desc* match = NULL;
        for (rmj_u32 k = local_cnt; k > 0U; --k) {
            const rmj_field_desc* cand = fields[k - 1U];
            if (cand->name_hash == hash ||
                (cand->deprecated_hash != 0ULL && cand->deprecated_hash == hash)) {
                match = cand;
                break;
            }
        }
        /* Skip unknown/removed fields cleanly for forward compatibility */
        if (!match || (rmj_container_kind)wcont != match->container) continue;
        if (reject_unfiltered_dyn && match->container == RMJ_CONTAINER_DYNAMIC_ARRAY &&
            !field_passes_filter(match, opts)) {
            fail_r = RMJ_ERR_INVALID_ARG;
            break;
        }

        rmj_u8* fp = (rmj_u8*)inst + match->offset;
        rmj_result lr = RMJ_OK;
        if (match->container == RMJ_CONTAINER_NONE) {
            lr = read_scalar_bin(reg, match, wtype, fp, opts, reject_unfiltered_dyn, &fr, depth);
        } else if (match->container == RMJ_CONTAINER_FIXED_ARRAY) {
            rmj_u32 cnt = 0U;
            lr = rmj_bin_reader_read_u32(&fr, &cnt);
            if (rmj_result_is_ok(lr) && cnt > RMJ_REFLECT_MAX_ARRAY_ELEMS) lr = RMJ_ERR_CORRUPT_DATA;
            if (rmj_result_is_ok(lr)) {
                rmj_usize min_eb = min_wire_bytes(wtype);
                rmj_usize rem = fr.size - fr.cursor;
                if (min_eb == 0U || (rmj_usize)cnt > rem / min_eb) lr = RMJ_ERR_CORRUPT_DATA;
            }
            for (rmj_u32 e = 0U; e < cnt && rmj_result_is_ok(lr); ++e) {
                if (e < match->array_len) {
                    lr = read_scalar_bin(reg, match, wtype, fp + (rmj_usize)e * match->elem_size,
                                         opts, reject_unfiltered_dyn, &fr, depth);
                } else {
                    break; /* trailing elems truncated safely inside sliced reader */
                }
            }
        } else if (match->container == RMJ_CONTAINER_DYNAMIC_ARRAY) {
            if (!match->array_ops || !match->array_ops->resize || !match->array_ops->get_elem) {
                lr = RMJ_ERR_INVALID_STATE;
            } else {
                rmj_u32 cnt = 0U;
                lr = rmj_bin_reader_read_u32(&fr, &cnt);
                if (rmj_result_is_ok(lr) && cnt > RMJ_REFLECT_MAX_ARRAY_ELEMS) lr = RMJ_ERR_CORRUPT_DATA;
                if (rmj_result_is_ok(lr)) {
                    /* Validate minimum wire bytes BEFORE calling resize (blocks OOM DoS) */
                    rmj_usize min_eb = min_wire_bytes(wtype);
                    rmj_usize rem = fr.size - fr.cursor;
                    if (min_eb == 0U || (rmj_usize)cnt > rem / min_eb) lr = RMJ_ERR_CORRUPT_DATA;
                }
                if (rmj_result_is_ok(lr)) {
                    rmj_u32 old_cnt = match->array_ops->get_count ? match->array_ops->get_count(fp) : 0U;
                    if (match->type == RMJ_FIELD_STRUCT && cnt < old_cnt && depth < RMJ_REFLECT_MAX_DEPTH) {
                        for (rmj_u32 e = cnt; e < old_cnt; ++e) {
                            void* ep = match->array_ops->get_elem(fp, e);
                            if (ep) clear_dynamic_arrays_recursive(reg, match->sub_type_id, ep, depth + 1U);
                        }
                    }
                    lr = match->array_ops->resize(fp, cnt);
                    if (rmj_result_is_ok(lr)) {
                        for (rmj_u32 e = 0U; e < cnt && rmj_result_is_ok(lr); ++e) {
                            void* ep = match->array_ops->get_elem(fp, e);
                            if (!ep) { lr = RMJ_ERR_INTERNAL; break; }
                            if (match->type == RMJ_FIELD_STRUCT && e >= old_cnt) {
                                lr = rmj_reflect_construct_default(reg, match->sub_type_id, ep);
                                if (!rmj_result_is_ok(lr)) break;
                            }
                            lr = read_scalar_bin(reg, match, wtype, ep, opts, reject_unfiltered_dyn, &fr, depth);
                        }
                    }
                }
            }
        }
        if (!rmj_result_is_ok(lr)) { fail_r = lr; break; }
    }

    if (rmj_result_is_ok(fail_r) && file_ver != td->version && td->on_migrate) {
        fail_r = td->on_migrate(file_ver, td->version, inst);
    }
    if (rmj_result_is_ok(fail_r) && opts && opts->validate_after_load && td->on_validate) {
        char err_buf[256];
        fail_r = td->on_validate(inst, err_buf, sizeof(err_buf));
    }
    if (!rmj_result_is_ok(fail_r)) {
        if (reset_to_default) {
            clear_dynamic_arrays_recursive(reg, tid, inst, depth);
        }
        return fail_r;
    }
    return RMJ_OK;
}

rmj_result rmj_reflect_serialize_binary(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                        const void* instance, const rmj_reflect_serde_opts* opts,
                                        rmj_bin_writer* writer) {
    if (!reg || !instance || !writer) return RMJ_ERR_INVALID_ARG;
    return ser_object_impl(reg, type_id, instance, NULL, opts, writer, 0U);
}

rmj_result rmj_reflect_deserialize_binary(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                          void* instance, const rmj_reflect_serde_opts* opts,
                                          rmj_bin_reader* reader) {
    if (!reg || !instance || !reader) return RMJ_ERR_INVALID_ARG;
    return deser_object_impl(reg, type_id, instance, true, opts, false, reader, 0U);
}

rmj_result rmj_reflect_pack_binary(const rmj_reflect_registry* reg, const rmj_allocator* alloc,
                                   rmj_type_id type_id, const void* instance,
                                   const rmj_reflect_serde_opts* opts,
                                   rmj_u8** out_buf, rmj_usize* out_size) {
    if (!reg || !instance || !out_buf || !out_size) return RMJ_ERR_INVALID_ARG;
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_bin_writer w;
    rmj_result r = rmj_bin_writer_init(&w, a, 256U);
    if (!rmj_result_is_ok(r)) return r;
    r = rmj_reflect_serialize_binary(reg, type_id, instance, opts, &w);
    if (!rmj_result_is_ok(r)) { rmj_bin_writer_destroy(&w); return r; }
    r = rmj_bin_pack_container(a, RMJ_REFLECT_SERDE_MAGIC, RMJ_REFLECT_SERDE_VERSION,
                               w.data, w.size, out_buf, out_size);
    rmj_bin_writer_destroy(&w);
    return r;
}

rmj_result rmj_reflect_unpack_binary(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                     void* instance, const rmj_reflect_serde_opts* opts,
                                     const rmj_u8* buf, rmj_usize buf_size) {
    if (!reg || !instance || !buf) return RMJ_ERR_INVALID_ARG;
    rmj_bin_header hdr;
    rmj_bin_reader rd;
    rmj_result r = rmj_bin_open_container(buf, buf_size, RMJ_REFLECT_SERDE_MAGIC,
                                          RMJ_REFLECT_SERDE_VERSION, RMJ_REFLECT_SERDE_VERSION,
                                          &hdr, &rd);
    if (!rmj_result_is_ok(r)) return r;
    r = rmj_reflect_deserialize_binary(reg, type_id, instance, opts, &rd);
    if (!rmj_result_is_ok(r)) return r;
    if (rd.cursor != rd.size) {
        clear_dynamic_arrays_recursive(reg, type_id, instance, 0U);
        return RMJ_ERR_CORRUPT_DATA;
    }
    return RMJ_OK;
}

rmj_result rmj_reflect_diff_binary(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                   const void* base_inst, const void* target_inst,
                                   const rmj_reflect_serde_opts* opts, rmj_bin_writer* writer) {
    if (!reg || !base_inst || !target_inst || !writer) return RMJ_ERR_INVALID_ARG;
    return ser_object_impl(reg, type_id, target_inst, base_inst, opts, writer, 0U);
}

rmj_result rmj_reflect_patch_binary(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                    void* instance, const rmj_reflect_serde_opts* opts,
                                    rmj_bin_reader* reader) {
    if (!reg || !instance || !reader) return RMJ_ERR_INVALID_ARG;
    const rmj_type_desc* td = rmj_reflect_find_by_id(reg, type_id);
    if (!td) return RMJ_ERR_NOT_FOUND;

    /* Snapshot eligible fields into an isolated copy while preserving all non-serialized /
     * transient bytes verbatim so a mid-patch failure rolls back cleanly without clobbering. */
    const rmj_allocator* a = rmj_memory_default_allocator();
    rmj_u8* tmp_inst = (rmj_u8*)rmj_alloc_aligned(a, td->size ? td->size : 1U,
                                                  td->alignment ? td->alignment : 16U,
                                                  RMJ_ALLOC_SCRATCH, RMJ_MEM_SERIALIZATION);
    if (!tmp_inst) return RMJ_ERR_OUT_OF_MEMORY;

    rmj_reflect_serde_opts snap_opts = {
        effective_req_flags(opts),
        opts ? opts->excluded_flags : RMJ_FIELD_FLAG_TRANSIENT,
        false,
        false
    };
    rmj_bin_writer snap;
    rmj_result r = rmj_bin_writer_init(&snap, a, 256U);
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(a, tmp_inst, td->size ? td->size : 1U, RMJ_ALLOC_SCRATCH, RMJ_MEM_SERIALIZATION);
        return r;
    }
    r = ser_object_impl(reg, type_id, instance, NULL, &snap_opts, &snap, 0U);
    if (!rmj_result_is_ok(r)) {
        rmj_bin_writer_destroy(&snap);
        rmj_free_aligned(a, tmp_inst, td->size ? td->size : 1U, RMJ_ALLOC_SCRATCH, RMJ_MEM_SERIALIZATION);
        return r;
    }

    memcpy(tmp_inst, instance, td->size);
    /* Detach only snapshotted dynamic-array handles before deserializing fresh copies */
    zero_dynamic_arrays_filtered(reg, type_id, tmp_inst, &snap_opts, 0U);
    rmj_bin_reader snap_rd = { snap.data, snap.size, 0U, RMJ_OK };
    r = deser_object_impl(reg, type_id, tmp_inst, false, &snap_opts, true, &snap_rd, 0U);
    rmj_bin_writer_destroy(&snap);
    if (!rmj_result_is_ok(r)) {
        clear_dynamic_arrays_filtered(reg, type_id, tmp_inst, &snap_opts, 0U);
        rmj_free_aligned(a, tmp_inst, td->size ? td->size : 1U, RMJ_ALLOC_SCRATCH, RMJ_MEM_SERIALIZATION);
        return r;
    }

    /* Apply patch cleanly to isolated snapshot (reject un-snapshotted dynamic arrays) */
    r = deser_object_impl(reg, type_id, tmp_inst, false, opts, true, reader, 0U);
    if (!rmj_result_is_ok(r)) {
        clear_dynamic_arrays_filtered(reg, type_id, tmp_inst, &snap_opts, 0U);
        rmj_free_aligned(a, tmp_inst, td->size ? td->size : 1U, RMJ_ALLOC_SCRATCH, RMJ_MEM_SERIALIZATION);
        return r;
    }

    /* Commit: release old instance's owned snapshotted dynamic arrays and swap bytes in */
    clear_dynamic_arrays_filtered(reg, type_id, instance, &snap_opts, 0U);
    memcpy(instance, tmp_inst, td->size);
    rmj_free_aligned(a, tmp_inst, td->size ? td->size : 1U, RMJ_ALLOC_SCRATCH, RMJ_MEM_SERIALIZATION);
    return RMJ_OK;
}

/* ---- Structured Text Dump (All 26 Types, Containers, Nested Structs & Escaping) ---- */

typedef struct text_buf {
    char* data;
    rmj_usize cap;
    rmj_usize off;
} text_buf;

static rmj_result tb_append_raw(text_buf* tb, const char* s, rmj_usize n) {
    if (n >= tb->cap - tb->off) return RMJ_ERR_CAPACITY;
    memcpy(tb->data + tb->off, s, n);
    tb->off += n;
    tb->data[tb->off] = '\0';
    return RMJ_OK;
}

static rmj_result tb_append_cstr(text_buf* tb, const char* s) {
    return tb_append_raw(tb, s, strlen(s));
}

static rmj_result tb_append_indent(text_buf* tb, rmj_u32 indent) {
    for (rmj_u32 i = 0U; i < indent; ++i) {
        rmj_result r = tb_append_raw(tb, "  ", 2U);
        if (!rmj_result_is_ok(r)) return r;
    }
    return RMJ_OK;
}

static rmj_result tb_append_escaped_str(text_buf* tb, const char* s, rmj_usize max_len) {
    rmj_result r = tb_append_raw(tb, "\"", 1U);
    if (!rmj_result_is_ok(r)) return r;
    for (rmj_usize i = 0U; i < max_len && s[i] != '\0'; ++i) {
        unsigned char c = (unsigned char)s[i];
        char esc[8];
        if (c == '\\')      r = tb_append_raw(tb, "\\\\", 2U);
        else if (c == '\"') r = tb_append_raw(tb, "\\\"", 2U);
        else if (c == '\n') r = tb_append_raw(tb, "\\n", 2U);
        else if (c == '\r') r = tb_append_raw(tb, "\\r", 2U);
        else if (c == '\t') r = tb_append_raw(tb, "\\t", 2U);
        else if (c < 0x20U || c == 0x7FU) {
            int n = snprintf(esc, sizeof(esc), "\\x%02X", (unsigned)c);
            r = (n > 0) ? tb_append_raw(tb, esc, (rmj_usize)n) : RMJ_ERR_INTERNAL;
        } else {
            char ch = (char)c;
            r = tb_append_raw(tb, &ch, 1U);
        }
        if (!rmj_result_is_ok(r)) return r;
    }
    return tb_append_raw(tb, "\"", 1U);
}

static rmj_result dump_object_impl(const rmj_reflect_registry* reg, rmj_type_id tid,
                                   const void* instance, text_buf* tb, rmj_u32 indent, rmj_u32 depth);

static rmj_result dump_scalar_text(const rmj_reflect_registry* reg, const rmj_field_desc* f,
                                   const void* p, text_buf* tb, rmj_u32 indent, rmj_u32 depth) {
    char tmp[512];
    int n = 0;
    switch (f->type) {
        case RMJ_FIELD_BOOL: { bool v = false; memcpy(&v, p, sizeof(v)); return tb_append_cstr(tb, v ? "true" : "false"); }
        case RMJ_FIELD_I8:   { rmj_i8 v; memcpy(&v, p, 1U); n = snprintf(tmp, sizeof(tmp), "%d", (int)v); break; }
        case RMJ_FIELD_I16:  { rmj_i16 v; memcpy(&v, p, 2U); n = snprintf(tmp, sizeof(tmp), "%d", (int)v); break; }
        case RMJ_FIELD_I32:  { rmj_i32 v; memcpy(&v, p, 4U); n = snprintf(tmp, sizeof(tmp), "%d", (int)v); break; }
        case RMJ_FIELD_I64:  { rmj_i64 v; memcpy(&v, p, 8U); n = snprintf(tmp, sizeof(tmp), "%lld", (long long)v); break; }
        case RMJ_FIELD_U8:   { rmj_u8 v; memcpy(&v, p, 1U); n = snprintf(tmp, sizeof(tmp), "%u", (unsigned)v); break; }
        case RMJ_FIELD_U16:  { rmj_u16 v; memcpy(&v, p, 2U); n = snprintf(tmp, sizeof(tmp), "%u", (unsigned)v); break; }
        case RMJ_FIELD_U32:  { rmj_u32 v; memcpy(&v, p, 4U); n = snprintf(tmp, sizeof(tmp), "%u", (unsigned)v); break; }
        case RMJ_FIELD_U64:
        case RMJ_FIELD_ASSET_ID:
        case RMJ_FIELD_TYPE_ID: { rmj_u64 v; memcpy(&v, p, 8U); n = snprintf(tmp, sizeof(tmp), "%llu", (unsigned long long)v); break; }
        case RMJ_FIELD_ENTITY: {
            rmj_u32 idx = 0U, gen = 0U;
            memcpy(&idx, p, 4U);
            memcpy(&gen, (const rmj_u8*)p + 4U, 4U);
            n = snprintf(tmp, sizeof(tmp), "entity(%u:%u)", idx, gen);
            break;
        }
        case RMJ_FIELD_F32: { rmj_f32 v; memcpy(&v, p, 4U); n = snprintf(tmp, sizeof(tmp), "%.9g", (double)v); break; }
        case RMJ_FIELD_F64: { rmj_f64 v; memcpy(&v, p, 8U); n = snprintf(tmp, sizeof(tmp), "%.17g", v); break; }
        case RMJ_FIELD_VEC2: {
            rmj_vec2 v; memcpy(&v, p, sizeof(v));
            n = snprintf(tmp, sizeof(tmp), "(%.9g, %.9g)", (double)v.x, (double)v.y); break;
        }
        case RMJ_FIELD_VEC3: {
            rmj_vec3 v; memcpy(&v, p, sizeof(v));
            n = snprintf(tmp, sizeof(tmp), "(%.9g, %.9g, %.9g)", (double)v.x, (double)v.y, (double)v.z); break;
        }
        case RMJ_FIELD_VEC4:
        case RMJ_FIELD_COLOR_RGBA: {
            rmj_vec4 v; memcpy(&v, p, sizeof(v));
            n = snprintf(tmp, sizeof(tmp), "(%.9g, %.9g, %.9g, %.9g)",
                         (double)v.x, (double)v.y, (double)v.z, (double)v.w); break;
        }
        case RMJ_FIELD_QUAT: {
            rmj_quat q; memcpy(&q, p, sizeof(q));
            n = snprintf(tmp, sizeof(tmp), "quat(%.9g, %.9g, %.9g, %.9g)",
                         (double)q.x, (double)q.y, (double)q.z, (double)q.w); break;
        }
        case RMJ_FIELD_MAT4: {
            rmj_mat4 m; memcpy(&m, p, sizeof(m));
            rmj_result r = tb_append_cstr(tb, "mat4[");
            if (!rmj_result_is_ok(r)) return r;
            for (int i = 0; i < 16; ++i) {
                n = snprintf(tmp, sizeof(tmp), "%s%.9g", i ? ", " : "", (double)m.m[i]);
                if (n < 0 || (rmj_usize)n >= sizeof(tmp)) return RMJ_ERR_INTERNAL;
                r = tb_append_raw(tb, tmp, (rmj_usize)n);
                if (!rmj_result_is_ok(r)) return r;
            }
            return tb_append_raw(tb, "]", 1U);
        }
        case RMJ_FIELD_TRANSFORM: {
            rmj_transform tr; memcpy(&tr, p, sizeof(tr));
            n = snprintf(tmp, sizeof(tmp),
                         "transform(pos=(%.9g, %.9g, %.9g), rot=(%.9g, %.9g, %.9g, %.9g), scale=(%.9g, %.9g, %.9g))",
                         (double)tr.pos.x, (double)tr.pos.y, (double)tr.pos.z,
                         (double)tr.rot.x, (double)tr.rot.y, (double)tr.rot.z, (double)tr.rot.w,
                         (double)tr.scale.x, (double)tr.scale.y, (double)tr.scale.z);
            break;
        }
        case RMJ_FIELD_AABB: {
            rmj_aabb b; memcpy(&b, p, sizeof(b));
            n = snprintf(tmp, sizeof(tmp), "aabb(min=(%.9g, %.9g, %.9g), max=(%.9g, %.9g, %.9g))",
                         (double)b.min.x, (double)b.min.y, (double)b.min.z,
                         (double)b.max.x, (double)b.max.y, (double)b.max.z);
            break;
        }
        case RMJ_FIELD_STRING: {
            rmj_usize cap = f->elem_size ? f->elem_size : f->size;
            return tb_append_escaped_str(tb, (const char*)p, cap);
        }
        case RMJ_FIELD_ENUM: {
            rmj_i64 iv = 0;
            rmj_usize esz = f->elem_size ? f->elem_size : 4U;
            if (!rmj_reflect_read_enum_val(p, esz, false, &iv, NULL)) return RMJ_ERR_INTERNAL;
            const rmj_enum_desc* ed = rmj_reflect_find_enum_by_id(reg, f->sub_type_id);
            const char* en = ed ? rmj_enum_name_from_value(ed, iv) : NULL;
            if (en) return tb_append_cstr(tb, en);
            n = snprintf(tmp, sizeof(tmp), "%lld", (long long)iv);
            break;
        }
        case RMJ_FIELD_BITFLAGS: {
            rmj_u64 uv = 0ULL;
            rmj_usize esz = f->elem_size ? f->elem_size : 4U;
            if (!rmj_reflect_read_enum_val(p, esz, true, NULL, &uv)) return RMJ_ERR_INTERNAL;
            const rmj_enum_desc* ed = rmj_reflect_find_enum_by_id(reg, f->sub_type_id);
            if (!ed || uv == 0ULL) {
                n = snprintf(tmp, sizeof(tmp), "0x%llX", (unsigned long long)uv);
                break;
            }
            rmj_u64 remaining = uv;
            bool first = true;
            for (rmj_u32 ei = 0U; ei < ed->entry_count; ++ei) {
                rmj_u64 ev = (rmj_u64)ed->entries[ei].value;
                if (ev != 0ULL && (remaining & ev) == ev) {
                    if (!first) {
                        rmj_result r = tb_append_raw(tb, " | ", 3U);
                        if (!rmj_result_is_ok(r)) return r;
                    }
                    rmj_result r = tb_append_cstr(tb, ed->entries[ei].name);
                    if (!rmj_result_is_ok(r)) return r;
                    remaining &= ~ev;
                    first = false;
                }
            }
            if (remaining != 0ULL) {
                n = snprintf(tmp, sizeof(tmp), "%s0x%llX", first ? "" : " | ", (unsigned long long)remaining);
                break;
            }
            return RMJ_OK;
        }
        case RMJ_FIELD_STRUCT:
            return dump_object_impl(reg, f->sub_type_id, p, tb, indent, depth + 1U);
    }
    if (n < 0 || (rmj_usize)n >= sizeof(tmp)) return RMJ_ERR_INTERNAL;
    return tb_append_raw(tb, tmp, (rmj_usize)n);
}

static rmj_result dump_object_impl(const rmj_reflect_registry* reg, rmj_type_id tid,
                                   const void* instance, text_buf* tb, rmj_u32 indent, rmj_u32 depth) {
    if (depth > RMJ_REFLECT_MAX_DEPTH) return RMJ_ERR_CAPACITY;
    const rmj_type_desc* td = rmj_reflect_find_by_id(reg, tid);
    if (!td) return RMJ_ERR_NOT_FOUND;

    const rmj_field_desc* fields[RMJ_REFLECT_MAX_FIELDS_FLAT];
    rmj_u32 fcount = 0U;
    rmj_result r = rmj_reflect_collect_fields(reg, tid, fields, RMJ_REFLECT_MAX_FIELDS_FLAT, &fcount);
    if (!rmj_result_is_ok(r)) return r;
    if (fcount > RMJ_REFLECT_MAX_FIELDS_FLAT) return RMJ_ERR_CAPACITY;

    char hdr[320];
    int n = snprintf(hdr, sizeof(hdr), "%s (v%u) {\n", td->name, td->version);
    if (n < 0 || (rmj_usize)n >= sizeof(hdr)) return RMJ_ERR_INTERNAL;
    r = tb_append_raw(tb, hdr, (rmj_usize)n);
    if (!rmj_result_is_ok(r)) return r;

    for (rmj_u32 i = 0U; i < fcount; ++i) {
        const rmj_field_desc* f = fields[i];
        const rmj_u8* fp = (const rmj_u8*)instance + f->offset;
        r = tb_append_indent(tb, indent + 1U);
        if (!rmj_result_is_ok(r)) return r;
        r = tb_append_cstr(tb, f->name);
        if (!rmj_result_is_ok(r)) return r;
        r = tb_append_raw(tb, " = ", 3U);
        if (!rmj_result_is_ok(r)) return r;

        if (f->container == RMJ_CONTAINER_NONE) {
            r = dump_scalar_text(reg, f, fp, tb, indent + 1U, depth);
        } else {
            rmj_u32 cnt = (f->container == RMJ_CONTAINER_FIXED_ARRAY)
                ? f->array_len : f->array_ops->get_count(fp);
            r = tb_append_raw(tb, "[", 1U);
            if (!rmj_result_is_ok(r)) return r;
            if (cnt > 0U && f->type == RMJ_FIELD_STRUCT) {
                r = tb_append_raw(tb, "\n", 1U);
                if (!rmj_result_is_ok(r)) return r;
            }
            for (rmj_u32 e = 0U; e < cnt; ++e) {
                const void* ep = (f->container == RMJ_CONTAINER_FIXED_ARRAY)
                    ? (const void*)(fp + (rmj_usize)e * f->elem_size)
                    : f->array_ops->get_elem_const(fp, e);
                if (!ep) return RMJ_ERR_INTERNAL;
                if (f->type == RMJ_FIELD_STRUCT) {
                    r = tb_append_indent(tb, indent + 2U);
                } else if (e > 0U) {
                    r = tb_append_raw(tb, ", ", 2U);
                }
                if (!rmj_result_is_ok(r)) return r;
                r = dump_scalar_text(reg, f, ep, tb, indent + 2U, depth);
                if (!rmj_result_is_ok(r)) return r;
                if (f->type == RMJ_FIELD_STRUCT) {
                    r = tb_append_raw(tb, (e + 1U < cnt) ? ",\n" : "\n", (e + 1U < cnt) ? 2U : 1U);
                    if (!rmj_result_is_ok(r)) return r;
                }
            }
            if (cnt > 0U && f->type == RMJ_FIELD_STRUCT) {
                r = tb_append_indent(tb, indent + 1U);
                if (!rmj_result_is_ok(r)) return r;
            }
            r = tb_append_raw(tb, "]", 1U);
        }
        if (!rmj_result_is_ok(r)) return r;
        r = tb_append_raw(tb, "\n", 1U);
        if (!rmj_result_is_ok(r)) return r;
    }

    r = tb_append_indent(tb, indent);
    if (!rmj_result_is_ok(r)) return r;
    return tb_append_raw(tb, "}", 1U);
}

rmj_result rmj_reflect_dump_text(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                 const void* instance, char* out_buf, rmj_usize buf_cap,
                                 rmj_usize* out_len) {
    if (!reg || !instance || !out_buf || buf_cap == 0U) return RMJ_ERR_INVALID_ARG;
    out_buf[0] = '\0';
    text_buf tb = { out_buf, buf_cap, 0U };
    rmj_result r = dump_object_impl(reg, type_id, instance, &tb, 0U, 0U);
    if (!rmj_result_is_ok(r)) return r;
    r = tb_append_raw(&tb, "\n", 1U);
    if (!rmj_result_is_ok(r)) return r;
    if (out_len) *out_len = tb.off;
    return RMJ_OK;
}

/* ---- Matching Structured Text Parser (All 26 Types, Containers, Migration & Unknown-Field Skip) ---- */

typedef struct text_parser {
    const char* s;
    rmj_usize len;
    rmj_usize pos;
} text_parser;

static void tp_skip_ws(text_parser* tp) {
    while (tp->pos < tp->len) {
        char c = tp->s[tp->pos];
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') tp->pos++;
        else break;
    }
}

static bool tp_eat_char(text_parser* tp, char ch) {
    tp_skip_ws(tp);
    if (tp->pos < tp->len && tp->s[tp->pos] == ch) { tp->pos++; return true; }
    return false;
}

static bool tp_eat_lit(text_parser* tp, const char* lit) {
    tp_skip_ws(tp);
    rmj_usize n = strlen(lit);
    if (tp->len - tp->pos >= n && memcmp(tp->s + tp->pos, lit, n) == 0) {
        tp->pos += n;
        return true;
    }
    return false;
}

static bool tp_read_ident(text_parser* tp, char* out, rmj_usize cap) {
    tp_skip_ws(tp);
    rmj_usize start = tp->pos;
    while (tp->pos < tp->len) {
        unsigned char c = (unsigned char)tp->s[tp->pos];
        if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
            (c >= '0' && c <= '9') || c == '_' || c == '.' || c == ':' || c == '-') {
            tp->pos++;
        } else {
            break;
        }
    }
    rmj_usize n = tp->pos - start;
    if (n == 0U || n >= cap) return false;
    memcpy(out, tp->s + start, n);
    out[n] = '\0';
    return true;
}

static bool tp_read_i64(text_parser* tp, rmj_i64* out) {
    tp_skip_ws(tp);
    char buf[64];
    rmj_usize i = 0U;
    while (tp->pos < tp->len && i + 1U < sizeof(buf)) {
        char c = tp->s[tp->pos];
        if ((c >= '0' && c <= '9') || (i == 0U && (c == '-' || c == '+'))) { buf[i++] = c; tp->pos++; }
        else break;
    }
    if (i == 0U) return false;
    buf[i] = '\0';
    char* end = NULL;
    errno = 0;
    long long v = strtoll(buf, &end, 10);
    if (errno == ERANGE || end != buf + i) return false;
    *out = (rmj_i64)v;
    return true;
}

static bool tp_read_u64(text_parser* tp, rmj_u64* out) {
    tp_skip_ws(tp);
    char buf[64];
    rmj_usize i = 0U;
    while (tp->pos < tp->len && i + 1U < sizeof(buf)) {
        char c = tp->s[tp->pos];
        if ((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F') || c == 'x' || c == 'X') {
            buf[i++] = c; tp->pos++;
        } else break;
    }
    if (i == 0U) return false;
    buf[i] = '\0';
    char* end = NULL;
    errno = 0;
    int base = (i >= 2U && buf[0] == '0' && (buf[1] == 'x' || buf[1] == 'X')) ? 16 : 10;
    unsigned long long v = strtoull(buf, &end, base);
    if (errno == ERANGE || end != buf + i) return false;
    *out = (rmj_u64)v;
    return true;
}

static bool tp_read_f64(text_parser* tp, rmj_f64* out) {
    tp_skip_ws(tp);
    char buf[96];
    rmj_usize i = 0U;
    while (tp->pos < tp->len && i + 1U < sizeof(buf)) {
        char c = tp->s[tp->pos];
        if ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.' || c == 'e' || c == 'E') {
            buf[i++] = c; tp->pos++;
        } else break;
    }
    if (i == 0U) return false;
    buf[i] = '\0';
    char* end = NULL;
    errno = 0;
    double v = strtod(buf, &end);
    if (errno == ERANGE || end != buf + i || !isfinite(v)) return false;
    *out = v;
    return true;
}

static bool tp_read_f32_tuple(text_parser* tp, rmj_f32* out, rmj_u32 count) {
    if (!tp_eat_char(tp, '(')) return false;
    for (rmj_u32 i = 0U; i < count; ++i) {
        if (i > 0U && !tp_eat_char(tp, ',')) return false;
        rmj_f64 v = 0.0;
        if (!tp_read_f64(tp, &v) || !isfinite((rmj_f32)v)) return false;
        out[i] = (rmj_f32)v;
    }
    return tp_eat_char(tp, ')');
}

static int tp_hex_val(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    return -1;
}

static bool tp_read_escaped_str(text_parser* tp, char* dst, rmj_usize cap) {
    if (!tp_eat_char(tp, '"') || cap == 0U) return false;
    rmj_usize out_i = 0U;
    while (tp->pos < tp->len) {
        char c = tp->s[tp->pos++];
        if (c == '"') {
            dst[out_i] = '\0';
            return true;
        }
        if (c == '\0') return false;
        if (c == '\\') {
            if (tp->pos >= tp->len) return false;
            char esc = tp->s[tp->pos++];
            if (esc == '\\')      c = '\\';
            else if (esc == '"')  c = '"';
            else if (esc == 'n')  c = '\n';
            else if (esc == 'r')  c = '\r';
            else if (esc == 't')  c = '\t';
            else if (esc == 'x') {
                if (tp->len - tp->pos < 2U) return false;
                int h1 = tp_hex_val(tp->s[tp->pos++]);
                int h2 = tp_hex_val(tp->s[tp->pos++]);
                if (h1 < 0 || h2 < 0) return false;
                int code = (h1 << 4) | h2;
                if (code == 0) return false; /* reject embedded NUL escape */
                c = (char)code;
            } else {
                return false;
            }
        }
        if (out_i + 1U >= cap) return false;
        dst[out_i++] = c;
    }
    return false;
}

static bool tp_skip_value(text_parser* tp) {
    tp_skip_ws(tp);
    if (tp->pos >= tp->len) return false;
    char first = tp->s[tp->pos];
    if (first == '}' || first == ']' || first == ')' || first == ',' || first == '\n' || first == '\0') {
        return false;
    }

    char stack[64];
    int depth = 0;
    bool in_str = false;
    while (tp->pos < tp->len) {
        char c = tp->s[tp->pos];
        if (c == '\0') return false;
        if (in_str) {
            tp->pos++;
            if (c == '\\') {
                if (tp->pos >= tp->len || tp->s[tp->pos] == '\0') return false;
                tp->pos++;
            } else if (c == '"') {
                in_str = false;
            }
            continue;
        }
        if (c == '"') { in_str = true; tp->pos++; continue; }
        if (c == '{' || c == '[' || c == '(') {
            if (depth >= (int)sizeof(stack)) return false;
            stack[depth++] = (c == '{') ? '}' : ((c == '[') ? ']' : ')');
            tp->pos++;
            continue;
        }
        if (c == '}' || c == ']' || c == ')') {
            if (depth == 0) return true;
            if (stack[depth - 1] != c) return false;
            depth--;
            tp->pos++;
            continue;
        }
        if (depth == 0 && (c == '\n' || c == ',')) {
            if (c == '\n') tp->pos++;
            return true;
        }
        tp->pos++;
    }
    return !in_str && depth == 0;
}

static rmj_result parse_object_impl(const rmj_reflect_registry* reg, rmj_type_id tid,
                                    void* instance, text_parser* tp, rmj_u32 depth);

static rmj_result write_enum_bytes(void* p, rmj_usize esz, rmj_u64 uv, rmj_i64 iv, bool is_unsigned) {
    switch (esz) {
        case 1U:
            if (is_unsigned) {
                if (uv > UINT8_MAX) return RMJ_ERR_CORRUPT_DATA;
                rmj_u8 v = (rmj_u8)uv; memcpy(p, &v, 1U);
            } else {
                if (iv < INT8_MIN || iv > INT8_MAX) return RMJ_ERR_CORRUPT_DATA;
                rmj_i8 v = (rmj_i8)iv; memcpy(p, &v, 1U);
            }
            return RMJ_OK;
        case 2U:
            if (is_unsigned) {
                if (uv > UINT16_MAX) return RMJ_ERR_CORRUPT_DATA;
                rmj_u16 v = (rmj_u16)uv; memcpy(p, &v, 2U);
            } else {
                if (iv < INT16_MIN || iv > INT16_MAX) return RMJ_ERR_CORRUPT_DATA;
                rmj_i16 v = (rmj_i16)iv; memcpy(p, &v, 2U);
            }
            return RMJ_OK;
        case 4U:
            if (is_unsigned) {
                if (uv > UINT32_MAX) return RMJ_ERR_CORRUPT_DATA;
                rmj_u32 v = (rmj_u32)uv; memcpy(p, &v, 4U);
            } else {
                if (iv < INT32_MIN || iv > INT32_MAX) return RMJ_ERR_CORRUPT_DATA;
                rmj_i32 v = (rmj_i32)iv; memcpy(p, &v, 4U);
            }
            return RMJ_OK;
        case 8U:
            if (is_unsigned) { memcpy(p, &uv, 8U); } else { memcpy(p, &iv, 8U); }
            return RMJ_OK;
        default: return RMJ_ERR_INTERNAL;
    }
}

static rmj_result parse_scalar_text(const rmj_reflect_registry* reg, const rmj_field_desc* f,
                                    void* p, text_parser* tp, rmj_u32 depth) {
    switch (f->type) {
        case RMJ_FIELD_BOOL: {
            bool v = false;
            if (tp_eat_lit(tp, "true")) v = true;
            else if (tp_eat_lit(tp, "false")) v = false;
            else return RMJ_ERR_CORRUPT_DATA;
            memcpy(p, &v, sizeof(v));
            return RMJ_OK;
        }
        case RMJ_FIELD_I8:
        case RMJ_FIELD_I16:
        case RMJ_FIELD_I32:
        case RMJ_FIELD_I64: {
            rmj_i64 iv = 0;
            if (!tp_read_i64(tp, &iv)) return RMJ_ERR_CORRUPT_DATA;
            if (f->type == RMJ_FIELD_I8  && (iv < INT8_MIN  || iv > INT8_MAX))  return RMJ_ERR_CORRUPT_DATA;
            if (f->type == RMJ_FIELD_I16 && (iv < INT16_MIN || iv > INT16_MAX)) return RMJ_ERR_CORRUPT_DATA;
            if (f->type == RMJ_FIELD_I32 && (iv < INT32_MIN || iv > INT32_MAX)) return RMJ_ERR_CORRUPT_DATA;
            if (f->type == RMJ_FIELD_I8)  { rmj_i8 v = (rmj_i8)iv; memcpy(p, &v, 1U); }
            if (f->type == RMJ_FIELD_I16) { rmj_i16 v = (rmj_i16)iv; memcpy(p, &v, 2U); }
            if (f->type == RMJ_FIELD_I32) { rmj_i32 v = (rmj_i32)iv; memcpy(p, &v, 4U); }
            if (f->type == RMJ_FIELD_I64) { memcpy(p, &iv, 8U); }
            return RMJ_OK;
        }
        case RMJ_FIELD_U8:
        case RMJ_FIELD_U16:
        case RMJ_FIELD_U32:
        case RMJ_FIELD_U64:
        case RMJ_FIELD_ASSET_ID:
        case RMJ_FIELD_TYPE_ID: {
            rmj_u64 uv = 0ULL;
            if (!tp_read_u64(tp, &uv)) return RMJ_ERR_CORRUPT_DATA;
            if (f->type == RMJ_FIELD_U8  && uv > UINT8_MAX)  return RMJ_ERR_CORRUPT_DATA;
            if (f->type == RMJ_FIELD_U16 && uv > UINT16_MAX) return RMJ_ERR_CORRUPT_DATA;
            if (f->type == RMJ_FIELD_U32 && uv > UINT32_MAX) return RMJ_ERR_CORRUPT_DATA;
            if (f->type == RMJ_FIELD_U8)  { rmj_u8 v = (rmj_u8)uv; memcpy(p, &v, 1U); }
            else if (f->type == RMJ_FIELD_U16) { rmj_u16 v = (rmj_u16)uv; memcpy(p, &v, 2U); }
            else if (f->type == RMJ_FIELD_U32) { rmj_u32 v = (rmj_u32)uv; memcpy(p, &v, 4U); }
            else memcpy(p, &uv, 8U);
            return RMJ_OK;
        }
        case RMJ_FIELD_ENTITY: {
            if (!tp_eat_lit(tp, "entity(")) return RMJ_ERR_CORRUPT_DATA;
            rmj_u64 idx = 0ULL, gen = 0ULL;
            if (!tp_read_u64(tp, &idx) || !tp_eat_char(tp, ':') || !tp_read_u64(tp, &gen) || !tp_eat_char(tp, ')')) {
                return RMJ_ERR_CORRUPT_DATA;
            }
            if (idx > UINT32_MAX || gen > UINT32_MAX) return RMJ_ERR_CORRUPT_DATA;
            rmj_u32 u0 = (rmj_u32)idx, u1 = (rmj_u32)gen;
            memcpy(p, &u0, 4U);
            memcpy((rmj_u8*)p + 4U, &u1, 4U);
            return RMJ_OK;
        }
        case RMJ_FIELD_F32: {
            rmj_f64 dv = 0.0;
            if (!tp_read_f64(tp, &dv) || !isfinite((rmj_f32)dv)) return RMJ_ERR_CORRUPT_DATA;
            rmj_f32 v = (rmj_f32)dv;
            memcpy(p, &v, 4U);
            return RMJ_OK;
        }
        case RMJ_FIELD_F64: {
            rmj_f64 dv = 0.0;
            if (!tp_read_f64(tp, &dv)) return RMJ_ERR_CORRUPT_DATA;
            memcpy(p, &dv, 8U);
            return RMJ_OK;
        }
        case RMJ_FIELD_VEC2: {
            rmj_f32 a[2];
            if (!tp_read_f32_tuple(tp, a, 2U)) return RMJ_ERR_CORRUPT_DATA;
            memcpy(p, a, sizeof(a));
            return RMJ_OK;
        }
        case RMJ_FIELD_VEC3: {
            rmj_f32 a[3];
            if (!tp_read_f32_tuple(tp, a, 3U)) return RMJ_ERR_CORRUPT_DATA;
            memcpy(p, a, sizeof(a));
            return RMJ_OK;
        }
        case RMJ_FIELD_VEC4:
        case RMJ_FIELD_COLOR_RGBA: {
            rmj_f32 a[4];
            if (!tp_read_f32_tuple(tp, a, 4U)) return RMJ_ERR_CORRUPT_DATA;
            memcpy(p, a, sizeof(a));
            return RMJ_OK;
        }
        case RMJ_FIELD_QUAT: {
            if (!tp_eat_lit(tp, "quat")) return RMJ_ERR_CORRUPT_DATA;
            rmj_f32 a[4];
            if (!tp_read_f32_tuple(tp, a, 4U)) return RMJ_ERR_CORRUPT_DATA;
            memcpy(p, a, sizeof(a));
            return RMJ_OK;
        }
        case RMJ_FIELD_MAT4: {
            if (!tp_eat_lit(tp, "mat4[")) return RMJ_ERR_CORRUPT_DATA;
            rmj_mat4 m;
            for (int i = 0; i < 16; ++i) {
                if (i > 0 && !tp_eat_char(tp, ',')) return RMJ_ERR_CORRUPT_DATA;
                rmj_f64 dv = 0.0;
                if (!tp_read_f64(tp, &dv) || !isfinite((rmj_f32)dv)) return RMJ_ERR_CORRUPT_DATA;
                m.m[i] = (rmj_f32)dv;
            }
            if (!tp_eat_char(tp, ']')) return RMJ_ERR_CORRUPT_DATA;
            memcpy(p, &m, sizeof(m));
            return RMJ_OK;
        }
        case RMJ_FIELD_TRANSFORM: {
            rmj_transform tr;
            if (!tp_eat_lit(tp, "transform(") ||
                !tp_eat_lit(tp, "pos=") || !tp_read_f32_tuple(tp, &tr.pos.x, 3U) || !tp_eat_char(tp, ',') ||
                !tp_eat_lit(tp, "rot=") || !tp_read_f32_tuple(tp, &tr.rot.x, 4U) || !tp_eat_char(tp, ',') ||
                !tp_eat_lit(tp, "scale=") || !tp_read_f32_tuple(tp, &tr.scale.x, 3U) || !tp_eat_char(tp, ')')) {
                return RMJ_ERR_CORRUPT_DATA;
            }
            memcpy(p, &tr, sizeof(tr));
            return RMJ_OK;
        }
        case RMJ_FIELD_AABB: {
            rmj_aabb b;
            if (!tp_eat_lit(tp, "aabb(") ||
                !tp_eat_lit(tp, "min=") || !tp_read_f32_tuple(tp, &b.min.x, 3U) || !tp_eat_char(tp, ',') ||
                !tp_eat_lit(tp, "max=") || !tp_read_f32_tuple(tp, &b.max.x, 3U) || !tp_eat_char(tp, ')')) {
                return RMJ_ERR_CORRUPT_DATA;
            }
            memcpy(p, &b, sizeof(b));
            return RMJ_OK;
        }
        case RMJ_FIELD_STRING: {
            rmj_usize cap = f->elem_size ? f->elem_size : f->size;
            return tp_read_escaped_str(tp, (char*)p, cap) ? RMJ_OK : RMJ_ERR_CORRUPT_DATA;
        }
        case RMJ_FIELD_ENUM: {
            rmj_usize esz = f->elem_size ? f->elem_size : 4U;
            const rmj_enum_desc* ed = rmj_reflect_find_enum_by_id(reg, f->sub_type_id);
            tp_skip_ws(tp);
            rmj_i64 iv = 0;
            char tok[128];
            if (tp->pos < tp->len && ((tp->s[tp->pos] >= '0' && tp->s[tp->pos] <= '9') || tp->s[tp->pos] == '-')) {
                if (!tp_read_i64(tp, &iv)) return RMJ_ERR_CORRUPT_DATA;
            } else {
                if (!tp_read_ident(tp, tok, sizeof(tok))) return RMJ_ERR_CORRUPT_DATA;
                if (!ed || !rmj_enum_value_from_name(ed, tok, &iv)) return RMJ_ERR_CORRUPT_DATA;
            }
            return write_enum_bytes(p, esz, (rmj_u64)iv, iv, false);
        }
        case RMJ_FIELD_BITFLAGS: {
            rmj_usize esz = f->elem_size ? f->elem_size : 4U;
            const rmj_enum_desc* ed = rmj_reflect_find_enum_by_id(reg, f->sub_type_id);
            rmj_u64 combined = 0ULL;
            for (;;) {
                tp_skip_ws(tp);
                if (tp->pos < tp->len && (tp->s[tp->pos] >= '0' && tp->s[tp->pos] <= '9')) {
                    rmj_u64 bits = 0ULL;
                    if (!tp_read_u64(tp, &bits)) return RMJ_ERR_CORRUPT_DATA;
                    combined |= bits;
                } else {
                    char tok[128];
                    if (!tp_read_ident(tp, tok, sizeof(tok))) return RMJ_ERR_CORRUPT_DATA;
                    rmj_i64 iv = 0;
                    if (!ed || !rmj_enum_value_from_name(ed, tok, &iv)) return RMJ_ERR_CORRUPT_DATA;
                    combined |= (rmj_u64)iv;
                }
                if (!tp_eat_char(tp, '|')) break;
            }
            return write_enum_bytes(p, esz, combined, (rmj_i64)combined, true);
        }
        case RMJ_FIELD_STRUCT:
            return parse_object_impl(reg, f->sub_type_id, p, tp, depth + 1U);
    }
    return RMJ_ERR_CORRUPT_DATA;
}

static const rmj_field_desc* find_field_or_deprecated(const rmj_reflect_registry* reg, rmj_type_id tid, const char* name) {
    const rmj_field_desc* f = rmj_reflect_find_field(reg, tid, name);
    if (f) return f;
    const rmj_field_desc* fields[RMJ_REFLECT_MAX_FIELDS_FLAT];
    rmj_u32 fcount = 0U;
    if (!rmj_result_is_ok(rmj_reflect_collect_fields(reg, tid, fields, RMJ_REFLECT_MAX_FIELDS_FLAT, &fcount))) return NULL;
    for (rmj_u32 i = fcount; i > 0U; --i) {
        const rmj_field_desc* cand = fields[i - 1U];
        if (cand->meta.deprecated_name && strcmp(cand->meta.deprecated_name, name) == 0) return cand;
    }
    return NULL;
}

static rmj_result parse_object_impl(const rmj_reflect_registry* reg, rmj_type_id tid,
                                    void* instance, text_parser* tp, rmj_u32 depth) {
    if (depth > RMJ_REFLECT_MAX_DEPTH) return RMJ_ERR_CORRUPT_DATA;
    const rmj_type_desc* td = rmj_reflect_find_by_id(reg, tid);
    if (!td) return RMJ_ERR_NOT_FOUND;

    char tname[256];
    if (!tp_read_ident(tp, tname, sizeof(tname))) return RMJ_ERR_CORRUPT_DATA;
    if (strcmp(tname, td->name) != 0) return RMJ_ERR_CORRUPT_DATA;
    if (!tp_eat_lit(tp, "(v")) return RMJ_ERR_CORRUPT_DATA;
    rmj_u64 file_ver = 0ULL;
    if (!tp_read_u64(tp, &file_ver) || !tp_eat_char(tp, ')') || !tp_eat_char(tp, '{')) {
        return RMJ_ERR_CORRUPT_DATA;
    }
    if (file_ver > UINT32_MAX) return RMJ_ERR_CORRUPT_DATA;
    if ((rmj_u32)file_ver > td->version) {
        return RMJ_ERR_UNSUPPORTED_VERSION;
    }
    if ((rmj_u32)file_ver != td->version && !td->on_migrate) {
        return RMJ_ERR_UNSUPPORTED_VERSION;
    }

    const rmj_field_desc* all_fields[RMJ_REFLECT_MAX_FIELDS_FLAT];
    rmj_u32 all_cnt = 0U;
    rmj_result cr = rmj_reflect_collect_fields(reg, tid, all_fields, RMJ_REFLECT_MAX_FIELDS_FLAT, &all_cnt);
    if (!rmj_result_is_ok(cr)) return cr;

    rmj_result fail_r = RMJ_OK;
    for (;;) {
        tp_skip_ws(tp);
        if (tp->pos >= tp->len) { fail_r = RMJ_ERR_CORRUPT_DATA; break; }
        if (tp->s[tp->pos] == '}') { tp->pos++; break; }

        char fname[256];
        if (!tp_read_ident(tp, fname, sizeof(fname)) || !tp_eat_char(tp, '=')) {
            fail_r = RMJ_ERR_CORRUPT_DATA;
            break;
        }
        const rmj_field_desc* f = find_field_or_deprecated(reg, tid, fname);
        if (!f) {
            if (!tp_skip_value(tp)) { fail_r = RMJ_ERR_CORRUPT_DATA; break; }
            continue;
        }

        rmj_u8* fp = (rmj_u8*)instance + f->offset;
        if (f->container == RMJ_CONTAINER_NONE) {
            rmj_result r = parse_scalar_text(reg, f, fp, tp, depth);
            if (!rmj_result_is_ok(r)) { fail_r = r; break; }
        } else if (f->container == RMJ_CONTAINER_FIXED_ARRAY) {
            if (!tp_eat_char(tp, '[')) { fail_r = RMJ_ERR_CORRUPT_DATA; break; }
            rmj_u32 idx = 0U;
            tp_skip_ws(tp);
            if (tp->pos < tp->len && tp->s[tp->pos] == ']') { tp->pos++; }
            else {
                for (;;) {
                    if (idx < f->array_len) {
                        void* ep = fp + (rmj_usize)idx * f->elem_size;
                        rmj_result r = parse_scalar_text(reg, f, ep, tp, depth);
                        if (!rmj_result_is_ok(r)) { fail_r = r; break; }
                    } else {
                        if (!tp_skip_value(tp)) { fail_r = RMJ_ERR_CORRUPT_DATA; break; }
                    }
                    idx++;
                    if (tp_eat_char(tp, ',')) continue;
                    if (tp_eat_char(tp, ']')) break;
                    fail_r = RMJ_ERR_CORRUPT_DATA;
                    break;
                }
            }
            if (!rmj_result_is_ok(fail_r)) break;
        } else if (f->container == RMJ_CONTAINER_DYNAMIC_ARRAY) {
            if (!f->array_ops || !f->array_ops->resize || !f->array_ops->get_elem) {
                fail_r = RMJ_ERR_INVALID_STATE;
                break;
            }
            if (!tp_eat_char(tp, '[')) { fail_r = RMJ_ERR_CORRUPT_DATA; break; }
            clear_dyn_array_field(reg, f, fp, depth);
            rmj_u32 idx = 0U;
            tp_skip_ws(tp);
            if (tp->pos < tp->len && tp->s[tp->pos] == ']') { tp->pos++; }
            else {
                for (;;) {
                    if (idx >= RMJ_REFLECT_MAX_ARRAY_ELEMS) { fail_r = RMJ_ERR_CORRUPT_DATA; break; }
                    rmj_result rr = f->array_ops->resize(fp, idx + 1U);
                    if (!rmj_result_is_ok(rr)) { fail_r = rr; break; }
                    void* ep = f->array_ops->get_elem(fp, idx);
                    if (!ep) { fail_r = RMJ_ERR_INTERNAL; break; }
                    if (f->type == RMJ_FIELD_STRUCT) {
                        rmj_result dr = rmj_reflect_construct_default(reg, f->sub_type_id, ep);
                        if (!rmj_result_is_ok(dr)) { fail_r = dr; break; }
                    }
                    rmj_result r = parse_scalar_text(reg, f, ep, tp, depth);
                    if (!rmj_result_is_ok(r)) { fail_r = r; break; }
                    idx++;
                    if (tp_eat_char(tp, ',')) continue;
                    if (tp_eat_char(tp, ']')) break;
                    fail_r = RMJ_ERR_CORRUPT_DATA;
                    break;
                }
            }
            if (!rmj_result_is_ok(fail_r)) break;
        }
    }

    if (rmj_result_is_ok(fail_r) && (rmj_u32)file_ver != td->version && td->on_migrate) {
        fail_r = td->on_migrate((rmj_u32)file_ver, td->version, instance);
    }
    if (!rmj_result_is_ok(fail_r)) {
        clear_dynamic_arrays_recursive(reg, tid, instance, depth);
        return fail_r;
    }
    return RMJ_OK;
}

rmj_result rmj_reflect_parse_text(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                  void* instance, const char* text, rmj_usize text_len) {
    if (!reg || !instance || !text) return RMJ_ERR_INVALID_ARG;
    text_parser tp = { text, text_len, 0U };
    rmj_result r = parse_object_impl(reg, type_id, instance, &tp, 0U);
    if (!rmj_result_is_ok(r)) return r;
    tp_skip_ws(&tp);
    if (tp.pos != tp.len) {
        clear_dynamic_arrays_recursive(reg, type_id, instance, 0U);
        return RMJ_ERR_CORRUPT_DATA;
    }
    return RMJ_OK;
}

rmj_result rmj_reflect_parse_text_default(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                          void* instance, const char* text, rmj_usize text_len) {
    if (!reg || !instance || !text) return RMJ_ERR_INVALID_ARG;
    rmj_result dr = rmj_reflect_construct_default(reg, type_id, instance);
    if (!rmj_result_is_ok(dr)) return dr;
    return rmj_reflect_parse_text(reg, type_id, instance, text, text_len);
}
