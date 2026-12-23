#include "ramanuj/serialize/reflect.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define RMJ_REFLECT_MAX_FIELDS_FLAT 512U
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
                                   const void* p, const rmj_reflect_serde_opts* opts,
                                   rmj_bin_writer* w, rmj_u32 depth);
static rmj_result read_scalar_bin(const rmj_reflect_registry* reg, const rmj_field_desc* f,
                                  rmj_u8 wire_type, void* p, const rmj_reflect_serde_opts* opts,
                                  rmj_bin_reader* r, rmj_u32 depth);
static rmj_result ser_object_impl(const rmj_reflect_registry* reg, rmj_type_id tid,
                                  const void* inst, const void* diff_base,
                                  const rmj_reflect_serde_opts* opts,
                                  rmj_bin_writer* w, rmj_u32 depth);
static rmj_result deser_object_impl(const rmj_reflect_registry* reg, rmj_type_id tid,
                                    void* inst, bool reset_to_default,
                                    const rmj_reflect_serde_opts* opts,
                                    rmj_bin_reader* r, rmj_u32 depth);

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
    for (rmj_u32 i = 0U; i < n; ++i) (void)rmj_bin_reader_read_f32(r, &arr[i]);
    return r->error;
}

static rmj_result write_scalar_bin(const rmj_reflect_registry* reg, const rmj_field_desc* f,
                                   const void* p, const rmj_reflect_serde_opts* opts,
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
            char tmp[1024];
            const char* s = (const char*)p;
            rmj_usize n = 0U;
            while (n < cap && n + 1U < sizeof(tmp) && s[n] != '\0') { tmp[n] = s[n]; n++; }
            tmp[n] = '\0';
            return rmj_bin_writer_write_str(w, tmp);
        }
        case RMJ_FIELD_ENUM:
        case RMJ_FIELD_BITFLAGS: {
            rmj_i64 iv = 0;
            rmj_usize esz = f->elem_size ? f->elem_size : 4U;
            if (esz == 1U) { rmj_i8 v; memcpy(&v, p, 1U); iv = v; }
            else if (esz == 2U) { rmj_i16 v; memcpy(&v, p, 2U); iv = v; }
            else if (esz == 4U) { rmj_i32 v; memcpy(&v, p, 4U); iv = v; }
            else { memcpy(&iv, p, 8U); }
            return write_i64_raw(w, iv);
        }
        case RMJ_FIELD_STRUCT:
            return ser_object_impl(reg, f->sub_type_id, p, NULL, opts, w, depth + 1U);
    }
    return RMJ_ERR_INVALID_ARG;
}

static bool read_numeric_as_f64(rmj_u8 wire_type, rmj_bin_reader* r, rmj_f64* out_v) {
    switch ((rmj_field_type)wire_type) {
        case RMJ_FIELD_I8:  { rmj_u8 b; if (!rmj_result_is_ok(rmj_bin_reader_read_u8(r, &b))) return false; *out_v = (rmj_f64)(rmj_i8)b; return true; }
        case RMJ_FIELD_I16: { rmj_u16 b; if (!rmj_result_is_ok(rmj_bin_reader_read_u16(r, &b))) return false; *out_v = (rmj_f64)(rmj_i16)b; return true; }
        case RMJ_FIELD_I32: { rmj_i32 v; if (!rmj_result_is_ok(rmj_bin_reader_read_i32(r, &v))) return false; *out_v = (rmj_f64)v; return true; }
        case RMJ_FIELD_I64: { rmj_i64 v; if (!rmj_result_is_ok(read_i64_raw(r, &v))) return false; *out_v = (rmj_f64)v; return true; }
        case RMJ_FIELD_U8:  { rmj_u8 v; if (!rmj_result_is_ok(rmj_bin_reader_read_u8(r, &v))) return false; *out_v = (rmj_f64)v; return true; }
        case RMJ_FIELD_U16: { rmj_u16 v; if (!rmj_result_is_ok(rmj_bin_reader_read_u16(r, &v))) return false; *out_v = (rmj_f64)v; return true; }
        case RMJ_FIELD_U32: { rmj_u32 v; if (!rmj_result_is_ok(rmj_bin_reader_read_u32(r, &v))) return false; *out_v = (rmj_f64)v; return true; }
        case RMJ_FIELD_U64: { rmj_u64 v; if (!rmj_result_is_ok(rmj_bin_reader_read_u64(r, &v))) return false; *out_v = (rmj_f64)v; return true; }
        case RMJ_FIELD_F32: { rmj_f32 v; if (!rmj_result_is_ok(rmj_bin_reader_read_f32(r, &v))) return false; *out_v = (rmj_f64)v; return true; }
        case RMJ_FIELD_F64: return rmj_result_is_ok(read_f64_raw(r, out_v));
        default: return false;
    }
}

static rmj_result read_scalar_bin(const rmj_reflect_registry* reg, const rmj_field_desc* f,
                                  rmj_u8 wire_type, void* p, const rmj_reflect_serde_opts* opts,
                                  rmj_bin_reader* r, rmj_u32 depth) {
    /* Safe numeric coercion path when schema changed integer/float width */
    if (wire_type != (rmj_u8)f->type) {
        rmj_f64 cv = 0.0;
        if (!read_numeric_as_f64(wire_type, r, &cv) || !isfinite(cv)) return RMJ_ERR_CORRUPT_DATA;
        switch (f->type) {
            case RMJ_FIELD_I8:  { rmj_i8 v = (rmj_i8)cv; memcpy(p, &v, 1U); return RMJ_OK; }
            case RMJ_FIELD_I16: { rmj_i16 v = (rmj_i16)cv; memcpy(p, &v, 2U); return RMJ_OK; }
            case RMJ_FIELD_I32: { rmj_i32 v = (rmj_i32)cv; memcpy(p, &v, 4U); return RMJ_OK; }
            case RMJ_FIELD_I64: { rmj_i64 v = (rmj_i64)cv; memcpy(p, &v, 8U); return RMJ_OK; }
            case RMJ_FIELD_U8:  { rmj_u8 v = (rmj_u8)(cv < 0.0 ? 0.0 : cv); memcpy(p, &v, 1U); return RMJ_OK; }
            case RMJ_FIELD_U16: { rmj_u16 v = (rmj_u16)(cv < 0.0 ? 0.0 : cv); memcpy(p, &v, 2U); return RMJ_OK; }
            case RMJ_FIELD_U32: { rmj_u32 v = (rmj_u32)(cv < 0.0 ? 0.0 : cv); memcpy(p, &v, 4U); return RMJ_OK; }
            case RMJ_FIELD_U64: { rmj_u64 v = (rmj_u64)(cv < 0.0 ? 0.0 : cv); memcpy(p, &v, 8U); return RMJ_OK; }
            case RMJ_FIELD_F32: { rmj_f32 v = (rmj_f32)cv; memcpy(p, &v, 4U); return RMJ_OK; }
            case RMJ_FIELD_F64: { memcpy(p, &cv, 8U); return RMJ_OK; }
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
        case RMJ_FIELD_F32:  { rmj_f32 v = 0.0f; rmj_result res = rmj_bin_reader_read_f32(r, &v); if (!rmj_result_is_ok(res)) return res; memcpy(p, &v, 4U); return RMJ_OK; }
        case RMJ_FIELD_F64:  { rmj_f64 v = 0.0; rmj_result res = read_f64_raw(r, &v); if (!rmj_result_is_ok(res)) return res; memcpy(p, &v, 8U); return RMJ_OK; }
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
        case RMJ_FIELD_ENUM:
        case RMJ_FIELD_BITFLAGS: {
            rmj_i64 iv = 0;
            rmj_result res = read_i64_raw(r, &iv);
            if (!rmj_result_is_ok(res)) return res;
            rmj_usize esz = f->elem_size ? f->elem_size : 4U;
            if (esz == 1U) { rmj_i8 v = (rmj_i8)iv; memcpy(p, &v, 1U); }
            else if (esz == 2U) { rmj_i16 v = (rmj_i16)iv; memcpy(p, &v, 2U); }
            else if (esz == 4U) { rmj_i32 v = (rmj_i32)iv; memcpy(p, &v, 4U); }
            else { memcpy(p, &iv, 8U); }
            return RMJ_OK;
        }
        case RMJ_FIELD_STRUCT:
            return deser_object_impl(reg, f->sub_type_id, p, false, opts, r, depth + 1U);
    }
    return RMJ_ERR_CORRUPT_DATA;
}

static bool fields_equal_vs_base(const rmj_field_desc* f, const void* inst, const void* base) {
    if (!base) return false;
    const rmj_u8* ap = (const rmj_u8*)inst + f->offset;
    const rmj_u8* bp = (const rmj_u8*)base + f->offset;
    if (f->container == RMJ_CONTAINER_DYNAMIC_ARRAY) {
        rmj_u32 na = f->array_ops->get_count(ap);
        rmj_u32 nb = f->array_ops->get_count(bp);
        if (na != nb) return false;
        for (rmj_u32 i = 0U; i < na; ++i) {
            if (memcmp(f->array_ops->get_elem_const(ap, i),
                       f->array_ops->get_elem_const(bp, i), f->elem_size) != 0) {
                return false;
            }
        }
        return true;
    }
    return memcmp(ap, bp, f->size) == 0;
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
        if (base && fields_equal_vs_base(fields[i], inst, base)) continue;
        write_cnt++;
    }

    (void)rmj_bin_writer_write_u32(w, td->version);
    (void)rmj_bin_writer_write_u32(w, write_cnt);

    for (rmj_u32 i = 0U; i < fcount; ++i) {
        const rmj_field_desc* f = fields[i];
        if (!field_passes_filter(f, opts)) continue;
        if (base && fields_equal_vs_base(f, inst, base)) continue;

        /* Stage field payload in a temp writer so we record exact byte size for skip-on-load */
        rmj_bin_writer fw;
        r = rmj_bin_writer_init(&fw, w->alloc, 64U);
        if (!rmj_result_is_ok(r)) return r;

        const rmj_u8* fp = (const rmj_u8*)inst + f->offset;
        if (f->container == RMJ_CONTAINER_NONE) {
            r = write_scalar_bin(reg, f, fp, opts, &fw, depth);
        } else if (f->container == RMJ_CONTAINER_FIXED_ARRAY) {
            (void)rmj_bin_writer_write_u32(&fw, f->array_len);
            for (rmj_u32 e = 0U; e < f->array_len && rmj_result_is_ok(r); ++e) {
                r = write_scalar_bin(reg, f, fp + (rmj_usize)e * f->elem_size, opts, &fw, depth);
            }
        } else if (f->container == RMJ_CONTAINER_DYNAMIC_ARRAY) {
            rmj_u32 cnt = f->array_ops->get_count(fp);
            if (cnt > RMJ_REFLECT_MAX_ARRAY_ELEMS) { rmj_bin_writer_destroy(&fw); return RMJ_ERR_CAPACITY; }
            (void)rmj_bin_writer_write_u32(&fw, cnt);
            for (rmj_u32 e = 0U; e < cnt && rmj_result_is_ok(r); ++e) {
                r = write_scalar_bin(reg, f, f->array_ops->get_elem_const(fp, e), opts, &fw, depth);
            }
        }

        if (!rmj_result_is_ok(r) || !rmj_result_is_ok(fw.error)) {
            rmj_result err = !rmj_result_is_ok(r) ? r : fw.error;
            rmj_bin_writer_destroy(&fw);
            return err;
        }

        (void)rmj_bin_writer_write_u64(w, f->name_hash);
        (void)rmj_bin_writer_write_u8(w, (rmj_u8)f->type);
        (void)rmj_bin_writer_write_u8(w, (rmj_u8)f->container);
        (void)rmj_bin_writer_write_u32(w, (rmj_u32)fw.size);
        if (fw.size > 0U) (void)rmj_bin_writer_write_bytes(w, fw.data, fw.size);
        rmj_bin_writer_destroy(&fw);
    }
    return w->error;
}

static rmj_result deser_object_impl(const rmj_reflect_registry* reg, rmj_type_id tid,
                                    void* inst, bool reset_to_default,
                                    const rmj_reflect_serde_opts* opts,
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
    if (fcount > RMJ_REFLECT_MAX_FIELDS_FLAT) return RMJ_ERR_CORRUPT_DATA;

    const rmj_field_desc* fields[RMJ_REFLECT_MAX_FIELDS_FLAT];
    rmj_u32 local_cnt = 0U;
    rmj_result cr = rmj_reflect_collect_fields(reg, tid, fields, RMJ_REFLECT_MAX_FIELDS_FLAT, &local_cnt);
    if (!rmj_result_is_ok(cr)) return cr;

    for (rmj_u32 i = 0U; i < fcount; ++i) {
        rmj_u64 hash = 0ULL;
        rmj_u8 wtype = 0U, wcont = 0U;
        rmj_u32 psize = 0U;
        (void)rmj_bin_reader_read_u64(r, &hash);
        (void)rmj_bin_reader_read_u8(r, &wtype);
        (void)rmj_bin_reader_read_u8(r, &wcont);
        (void)rmj_bin_reader_read_u32(r, &psize);
        if (!rmj_result_is_ok(r->error)) return r->error;
        if (psize > r->size - r->cursor) return RMJ_ERR_CORRUPT_DATA;

        /* Slice exact field window for guaranteed bounds safety and unknown-field skip */
        rmj_bin_reader fr = { r->data + r->cursor, psize, 0U, RMJ_OK };
        r->cursor += psize;

        const rmj_field_desc* match = NULL;
        for (rmj_u32 k = 0U; k < local_cnt; ++k) {
            if (fields[k]->name_hash == hash ||
                (fields[k]->deprecated_hash != 0ULL && fields[k]->deprecated_hash == hash)) {
                match = fields[k];
                break;
            }
        }
        /* Skip unknown/removed fields cleanly for forward compatibility */
        if (!match || (rmj_container_kind)wcont != match->container) continue;

        rmj_u8* fp = (rmj_u8*)inst + match->offset;
        rmj_result lr = RMJ_OK;
        if (match->container == RMJ_CONTAINER_NONE) {
            lr = read_scalar_bin(reg, match, wtype, fp, opts, &fr, depth);
        } else if (match->container == RMJ_CONTAINER_FIXED_ARRAY) {
            rmj_u32 cnt = 0U;
            lr = rmj_bin_reader_read_u32(&fr, &cnt);
            if (rmj_result_is_ok(lr) && cnt > RMJ_REFLECT_MAX_ARRAY_ELEMS) lr = RMJ_ERR_CORRUPT_DATA;
            for (rmj_u32 e = 0U; e < cnt && rmj_result_is_ok(lr); ++e) {
                if (e < match->array_len) {
                    lr = read_scalar_bin(reg, match, wtype, fp + (rmj_usize)e * match->elem_size, opts, &fr, depth);
                } else {
                    break; /* trailing elems truncated safely inside sliced reader */
                }
            }
        } else if (match->container == RMJ_CONTAINER_DYNAMIC_ARRAY) {
            rmj_u32 cnt = 0U;
            lr = rmj_bin_reader_read_u32(&fr, &cnt);
            if (rmj_result_is_ok(lr) && cnt > RMJ_REFLECT_MAX_ARRAY_ELEMS) lr = RMJ_ERR_CORRUPT_DATA;
            if (rmj_result_is_ok(lr)) lr = match->array_ops->resize(fp, cnt);
            for (rmj_u32 e = 0U; e < cnt && rmj_result_is_ok(lr); ++e) {
                lr = read_scalar_bin(reg, match, wtype, match->array_ops->get_elem(fp, e), opts, &fr, depth);
            }
        }
        if (!rmj_result_is_ok(lr)) return lr;
    }

    if (file_ver != td->version && td->on_migrate) {
        rmj_result mr = td->on_migrate(file_ver, td->version, inst);
        if (!rmj_result_is_ok(mr)) return mr;
    }
    if (opts && opts->validate_after_load && td->on_validate) {
        char err_buf[256];
        rmj_result vr = td->on_validate(inst, err_buf, sizeof(err_buf));
        if (!rmj_result_is_ok(vr)) return vr;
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
    return deser_object_impl(reg, type_id, instance, true, opts, reader, 0U);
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
    return rmj_reflect_deserialize_binary(reg, type_id, instance, opts, &rd);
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
    return deser_object_impl(reg, type_id, instance, false, opts, reader, 0U);
}

/* ---- Structured Text Dump ---- */

rmj_result rmj_reflect_dump_text(const rmj_reflect_registry* reg, rmj_type_id type_id,
                                 const void* instance, char* out_buf, rmj_usize buf_cap,
                                 rmj_usize* out_len) {
    if (!reg || !instance || !out_buf || buf_cap == 0U) return RMJ_ERR_INVALID_ARG;
    const rmj_type_desc* td = rmj_reflect_find_by_id(reg, type_id);
    if (!td) return RMJ_ERR_NOT_FOUND;

    const rmj_field_desc* fields[RMJ_REFLECT_MAX_FIELDS_FLAT];
    rmj_u32 fcount = 0U;
    rmj_result r = rmj_reflect_collect_fields(reg, type_id, fields, RMJ_REFLECT_MAX_FIELDS_FLAT, &fcount);
    if (!rmj_result_is_ok(r)) return r;

    rmj_usize off = 0U;
    int n = snprintf(out_buf + off, buf_cap - off, "%s (v%u) {\n", td->name, td->version);
    if (n < 0 || (rmj_usize)n >= buf_cap - off) return RMJ_ERR_CAPACITY;
    off += (rmj_usize)n;

    for (rmj_u32 i = 0U; i < fcount; ++i) {
        const rmj_field_desc* f = fields[i];
        if (f->container != RMJ_CONTAINER_NONE || f->type == RMJ_FIELD_STRUCT) continue;
        rmj_variant v;
        if (!rmj_result_is_ok(rmj_reflect_get_field(reg, type_id, instance, f, 0U, &v))) continue;
        switch (f->type) {
            case RMJ_FIELD_BOOL: n = snprintf(out_buf + off, buf_cap - off, "  %s = %s\n", f->name, v.val.b ? "true" : "false"); break;
            case RMJ_FIELD_I8: case RMJ_FIELD_I16: case RMJ_FIELD_I32: case RMJ_FIELD_I64:
                n = snprintf(out_buf + off, buf_cap - off, "  %s = %lld\n", f->name, (long long)v.val.i64); break;
            case RMJ_FIELD_U8: case RMJ_FIELD_U16: case RMJ_FIELD_U32: case RMJ_FIELD_U64:
            case RMJ_FIELD_ASSET_ID: case RMJ_FIELD_TYPE_ID: case RMJ_FIELD_ENTITY:
                n = snprintf(out_buf + off, buf_cap - off, "  %s = %llu\n", f->name, (unsigned long long)v.val.u64); break;
            case RMJ_FIELD_F32: case RMJ_FIELD_F64:
                n = snprintf(out_buf + off, buf_cap - off, "  %s = %.6g\n", f->name, v.val.f64); break;
            case RMJ_FIELD_VEC3:
                n = snprintf(out_buf + off, buf_cap - off, "  %s = (%.4g, %.4g, %.4g)\n", f->name,
                             (double)v.val.v3.x, (double)v.val.v3.y, (double)v.val.v3.z); break;
            case RMJ_FIELD_STRING:
                n = snprintf(out_buf + off, buf_cap - off, "  %s = \"%s\"\n", f->name, v.val.str ? v.val.str : ""); break;
            case RMJ_FIELD_ENUM: {
                const rmj_enum_desc* ed = rmj_reflect_find_enum_by_id(reg, f->sub_type_id);
                const char* en = ed ? rmj_enum_name_from_value(ed, v.val.i64) : NULL;
                n = snprintf(out_buf + off, buf_cap - off, "  %s = %s\n", f->name, en ? en : "<unknown>");
                break;
            }
            default: n = 0; break;
        }
        if (n < 0 || (rmj_usize)n >= buf_cap - off) return RMJ_ERR_CAPACITY;
        off += (rmj_usize)n;
    }

    n = snprintf(out_buf + off, buf_cap - off, "}\n");
    if (n < 0 || (rmj_usize)n >= buf_cap - off) return RMJ_ERR_CAPACITY;
    off += (rmj_usize)n;
    if (out_len) *out_len = off;
    return RMJ_OK;
}
