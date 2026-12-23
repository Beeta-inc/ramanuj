#include "ramanuj/serialize/codec.h"

#include <stdatomic.h>
#include <string.h>

static rmj_u32 g_crc32_s8[8][256];
static _Atomic int g_crc32_state = 0; /* 0=uninit, 1=initing, 2=ready */

static void crc32_init_s8(void) {
    if (atomic_load_explicit(&g_crc32_state, memory_order_acquire) == 2) return;
    int expected = 0;
    if (atomic_compare_exchange_strong_explicit(&g_crc32_state, &expected, 1,
                                                memory_order_acq_rel, memory_order_acquire)) {
        for (rmj_u32 i = 0U; i < 256U; ++i) {
            rmj_u32 c = i;
            for (int k = 0; k < 8; ++k) {
                c = (c & 1U) ? ((c >> 1U) ^ 0xEDB88320U) : (c >> 1U);
            }
            g_crc32_s8[0][i] = c;
        }
        for (int t = 1; t < 8; ++t) {
            for (rmj_u32 i = 0U; i < 256U; ++i) {
                rmj_u32 prev = g_crc32_s8[t - 1][i];
                g_crc32_s8[t][i] = (prev >> 8U) ^ g_crc32_s8[0][prev & 0xFFU];
            }
        }
        atomic_store_explicit(&g_crc32_state, 2, memory_order_release);
    } else {
        while (atomic_load_explicit(&g_crc32_state, memory_order_acquire) != 2) {
            /* brief spin during one-time 8KB table init */
        }
    }
}

rmj_u32 rmj_crc32(const void* data, rmj_usize size) {
    if (!data && size > 0U) return 0U;
    crc32_init_s8();
    const rmj_u8* p = (const rmj_u8*)data;
    rmj_u32 crc = 0xFFFFFFFFU;
    rmj_usize i = 0U;
    while (i + 8U <= size) {
        rmj_u8 b[8];
        memcpy(b, p + i, 8U);
        rmj_u32 lo = (rmj_u32)b[0] | ((rmj_u32)b[1] << 8U) | ((rmj_u32)b[2] << 16U) | ((rmj_u32)b[3] << 24U);
        rmj_u32 hi = (rmj_u32)b[4] | ((rmj_u32)b[5] << 8U) | ((rmj_u32)b[6] << 16U) | ((rmj_u32)b[7] << 24U);
        lo ^= crc;
        crc = g_crc32_s8[7][lo & 0xFFU] ^
              g_crc32_s8[6][(lo >> 8U) & 0xFFU] ^
              g_crc32_s8[5][(lo >> 16U) & 0xFFU] ^
              g_crc32_s8[4][(lo >> 24U) & 0xFFU] ^
              g_crc32_s8[3][hi & 0xFFU] ^
              g_crc32_s8[2][(hi >> 8U) & 0xFFU] ^
              g_crc32_s8[1][(hi >> 16U) & 0xFFU] ^
              g_crc32_s8[0][(hi >> 24U) & 0xFFU];
        i += 8U;
    }
    while (i < size) {
        crc = (crc >> 8U) ^ g_crc32_s8[0][(crc ^ (rmj_u32)p[i]) & 0xFFU];
        i++;
    }
    return ~crc;
}

static rmj_result writer_reserve(rmj_bin_writer* w, rmj_usize add_bytes) {
    if (!w) return RMJ_ERR_INVALID_ARG;
    if (!rmj_result_is_ok(w->error)) return w->error;
    if (add_bytes > SIZE_MAX - w->size) {
        w->error = RMJ_ERR_OUT_OF_MEMORY;
        return w->error;
    }
    rmj_usize need = w->size + add_bytes;
    if (need <= w->capacity) return RMJ_OK;

    rmj_usize new_cap = w->capacity ? w->capacity : 256U;
    while (new_cap < need) {
        if (new_cap > SIZE_MAX / 2U) {
            new_cap = need;
            break;
        }
        new_cap *= 2U;
    }
    rmj_u8* nd = (rmj_u8*)rmj_realloc_aligned(
        w->alloc, w->data, w->capacity, new_cap, 16U,
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION
    );
    if (!nd) {
        w->error = RMJ_ERR_OUT_OF_MEMORY;
        return w->error;
    }
    w->data = nd;
    w->capacity = new_cap;
    return RMJ_OK;
}

rmj_result rmj_bin_writer_init(rmj_bin_writer* w, const rmj_allocator* alloc, rmj_usize initial_cap) {
    if (!w) return RMJ_ERR_INVALID_ARG;
    memset(w, 0, sizeof(*w));
    w->alloc = alloc ? alloc : rmj_memory_default_allocator();
    w->error = RMJ_OK;
    if (initial_cap > 0U) {
        return writer_reserve(w, initial_cap);
    }
    return RMJ_OK;
}

void rmj_bin_writer_destroy(rmj_bin_writer* w) {
    if (!w) return;
    if (w->data) {
        rmj_free_aligned(w->alloc, w->data, w->capacity, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    }
    memset(w, 0, sizeof(*w));
}

rmj_result rmj_bin_writer_write_u8(rmj_bin_writer* w, rmj_u8 v) {
    rmj_result r = writer_reserve(w, 1U);
    if (!rmj_result_is_ok(r)) return r;
    w->data[w->size++] = v;
    return RMJ_OK;
}

rmj_result rmj_bin_writer_write_u16(rmj_bin_writer* w, rmj_u16 v) {
    rmj_u8 b[2] = { (rmj_u8)(v & 0xFFU), (rmj_u8)((v >> 8U) & 0xFFU) };
    return rmj_bin_writer_write_bytes(w, b, sizeof(b));
}

rmj_result rmj_bin_writer_write_u32(rmj_bin_writer* w, rmj_u32 v) {
    rmj_u8 b[4] = {
        (rmj_u8)(v & 0xFFU),
        (rmj_u8)((v >> 8U) & 0xFFU),
        (rmj_u8)((v >> 16U) & 0xFFU),
        (rmj_u8)((v >> 24U) & 0xFFU)
    };
    return rmj_bin_writer_write_bytes(w, b, sizeof(b));
}

rmj_result rmj_bin_writer_write_u64(rmj_bin_writer* w, rmj_u64 v) {
    rmj_u8 b[8];
    for (int i = 0; i < 8; ++i) b[i] = (rmj_u8)((v >> (rmj_u64)(i * 8)) & 0xFFU);
    return rmj_bin_writer_write_bytes(w, b, sizeof(b));
}

rmj_result rmj_bin_writer_write_i32(rmj_bin_writer* w, rmj_i32 v) {
    rmj_u32 u = 0U;
    memcpy(&u, &v, sizeof(u));
    return rmj_bin_writer_write_u32(w, u);
}

rmj_result rmj_bin_writer_write_f32(rmj_bin_writer* w, rmj_f32 v) {
    rmj_u32 u = 0U;
    memcpy(&u, &v, sizeof(u));
    return rmj_bin_writer_write_u32(w, u);
}

rmj_result rmj_bin_writer_write_bytes(rmj_bin_writer* w, const void* bytes, rmj_usize count) {
    if (!w) return RMJ_ERR_INVALID_ARG;
    if (count == 0U) return w->error;
    if (!bytes) {
        if (rmj_result_is_ok(w->error)) w->error = RMJ_ERR_INVALID_ARG;
        return w->error;
    }
    rmj_result r = writer_reserve(w, count);
    if (!rmj_result_is_ok(r)) return r;
    memcpy(w->data + w->size, bytes, count);
    w->size += count;
    return RMJ_OK;
}

rmj_result rmj_bin_writer_write_str(rmj_bin_writer* w, const char* str) {
    if (!w) return RMJ_ERR_INVALID_ARG;
    rmj_usize len = str ? strlen(str) : 0U;
    if (len > UINT32_MAX) {
        if (rmj_result_is_ok(w->error)) w->error = RMJ_ERR_INVALID_ARG;
        return w->error;
    }
    rmj_result r = rmj_bin_writer_write_u32(w, (rmj_u32)len);
    if (!rmj_result_is_ok(r)) return r;
    if (len > 0U) return rmj_bin_writer_write_bytes(w, str, len);
    return RMJ_OK;
}

static void write_u32_le_raw(rmj_u8* dst, rmj_u32 v) {
    dst[0] = (rmj_u8)(v & 0xFFU);
    dst[1] = (rmj_u8)((v >> 8U) & 0xFFU);
    dst[2] = (rmj_u8)((v >> 16U) & 0xFFU);
    dst[3] = (rmj_u8)((v >> 24U) & 0xFFU);
}

static rmj_u32 read_u32_le_raw(const rmj_u8* src) {
    return ((rmj_u32)src[0]) |
           ((rmj_u32)src[1] << 8U) |
           ((rmj_u32)src[2] << 16U) |
           ((rmj_u32)src[3] << 24U);
}

rmj_result rmj_bin_pack_container(
    const rmj_allocator* alloc,
    const char magic[4],
    rmj_u32 version,
    const void* payload,
    rmj_usize payload_size,
    rmj_u8** out_buf,
    rmj_usize* out_size
) {
    if (!magic || !out_buf || !out_size || (payload_size > 0U && !payload) ||
        payload_size > UINT32_MAX || payload_size > SIZE_MAX - RMJ_BIN_HEADER_SIZE) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_buf = NULL;
    *out_size = 0U;
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_usize total = RMJ_BIN_HEADER_SIZE + payload_size;
    rmj_u8* buf = (rmj_u8*)rmj_alloc_aligned(a, total, 16U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    if (!buf) return RMJ_ERR_OUT_OF_MEMORY;

    rmj_u32 crc = (payload_size > 0U) ? rmj_crc32(payload, payload_size) : rmj_crc32("", 0U);
    memcpy(buf, magic, 4U);
    write_u32_le_raw(buf + 4U, version);
    write_u32_le_raw(buf + 8U, (rmj_u32)payload_size);
    write_u32_le_raw(buf + 12U, crc);
    if (payload_size > 0U) {
        memcpy(buf + RMJ_BIN_HEADER_SIZE, payload, payload_size);
    }

    *out_buf = buf;
    *out_size = total;
    return RMJ_OK;
}

rmj_result rmj_bin_open_container(
    const rmj_u8* buf,
    rmj_usize buf_size,
    const char expected_magic[4],
    rmj_u32 min_version,
    rmj_u32 max_version,
    rmj_bin_header* out_header,
    rmj_bin_reader* out_payload_reader
) {
    if (!buf || !expected_magic || !out_payload_reader) return RMJ_ERR_INVALID_ARG;
    if (buf_size < RMJ_BIN_HEADER_SIZE) return RMJ_ERR_CORRUPT_DATA;

    rmj_bin_header hdr;
    memcpy(hdr.magic, buf, 4U);
    hdr.version = read_u32_le_raw(buf + 4U);
    hdr.payload_size = read_u32_le_raw(buf + 8U);
    hdr.payload_crc32 = read_u32_le_raw(buf + 12U);

    if (memcmp(hdr.magic, expected_magic, 4U) != 0) return RMJ_ERR_CORRUPT_DATA;
    if (hdr.version < min_version || hdr.version > max_version) return RMJ_ERR_UNSUPPORTED_VERSION;
    if ((rmj_usize)hdr.payload_size > buf_size - RMJ_BIN_HEADER_SIZE) return RMJ_ERR_CORRUPT_DATA;
    if (RMJ_BIN_HEADER_SIZE + (rmj_usize)hdr.payload_size != buf_size) return RMJ_ERR_CORRUPT_DATA;

    const rmj_u8* pl = buf + RMJ_BIN_HEADER_SIZE;
    rmj_u32 actual_crc = (hdr.payload_size > 0U) ? rmj_crc32(pl, hdr.payload_size) : rmj_crc32("", 0U);
    if (actual_crc != hdr.payload_crc32) return RMJ_ERR_CORRUPT_DATA;

    if (out_header) *out_header = hdr;
    out_payload_reader->data = pl;
    out_payload_reader->size = hdr.payload_size;
    out_payload_reader->cursor = 0U;
    out_payload_reader->error = RMJ_OK;
    return RMJ_OK;
}

static rmj_result reader_take(rmj_bin_reader* r, rmj_usize count, const rmj_u8** out_ptr) {
    if (!r || !out_ptr) return RMJ_ERR_INVALID_ARG;
    if (!rmj_result_is_ok(r->error)) return r->error;
    if (count > r->size - r->cursor) {
        r->error = RMJ_ERR_CORRUPT_DATA;
        return r->error;
    }
    *out_ptr = r->data + r->cursor;
    r->cursor += count;
    return RMJ_OK;
}

rmj_result rmj_bin_reader_read_u8(rmj_bin_reader* r, rmj_u8* out_v) {
    const rmj_u8* p = NULL;
    rmj_result res = reader_take(r, 1U, &p);
    if (!rmj_result_is_ok(res)) return res;
    if (out_v) *out_v = p[0];
    return RMJ_OK;
}

rmj_result rmj_bin_reader_read_u16(rmj_bin_reader* r, rmj_u16* out_v) {
    const rmj_u8* p = NULL;
    rmj_result res = reader_take(r, 2U, &p);
    if (!rmj_result_is_ok(res)) return res;
    if (out_v) *out_v = (rmj_u16)((rmj_u16)p[0] | ((rmj_u16)p[1] << 8U));
    return RMJ_OK;
}

rmj_result rmj_bin_reader_read_u32(rmj_bin_reader* r, rmj_u32* out_v) {
    const rmj_u8* p = NULL;
    rmj_result res = reader_take(r, 4U, &p);
    if (!rmj_result_is_ok(res)) return res;
    if (out_v) *out_v = read_u32_le_raw(p);
    return RMJ_OK;
}

rmj_result rmj_bin_reader_read_u64(rmj_bin_reader* r, rmj_u64* out_v) {
    const rmj_u8* p = NULL;
    rmj_result res = reader_take(r, 8U, &p);
    if (!rmj_result_is_ok(res)) return res;
    if (out_v) {
        rmj_u64 v = 0ULL;
        for (int i = 0; i < 8; ++i) v |= ((rmj_u64)p[i] << (rmj_u64)(i * 8));
        *out_v = v;
    }
    return RMJ_OK;
}

rmj_result rmj_bin_reader_read_i32(rmj_bin_reader* r, rmj_i32* out_v) {
    rmj_u32 u = 0U;
    rmj_result res = rmj_bin_reader_read_u32(r, &u);
    if (!rmj_result_is_ok(res)) return res;
    if (out_v) memcpy(out_v, &u, sizeof(u));
    return RMJ_OK;
}

rmj_result rmj_bin_reader_read_f32(rmj_bin_reader* r, rmj_f32* out_v) {
    rmj_u32 u = 0U;
    rmj_result res = rmj_bin_reader_read_u32(r, &u);
    if (!rmj_result_is_ok(res)) return res;
    if (out_v) memcpy(out_v, &u, sizeof(u));
    return RMJ_OK;
}

rmj_result rmj_bin_reader_read_bytes(rmj_bin_reader* r, void* out_bytes, rmj_usize count) {
    if (!r) return RMJ_ERR_INVALID_ARG;
    if (!rmj_result_is_ok(r->error)) return r->error;
    if (count == 0U) return r->error;
    const rmj_u8* p = NULL;
    rmj_result res = reader_take(r, count, &p);
    if (!rmj_result_is_ok(res)) return res;
    if (out_bytes) memcpy(out_bytes, p, count);
    return RMJ_OK;
}

rmj_result rmj_bin_reader_read_str(rmj_bin_reader* r, char* out_str, rmj_usize max_cap) {
    if (!r) return RMJ_ERR_INVALID_ARG;
    if (!out_str || max_cap == 0U) {
        if (rmj_result_is_ok(r->error)) r->error = RMJ_ERR_INVALID_ARG;
        return r->error;
    }
    rmj_u32 len = 0U;
    rmj_result res = rmj_bin_reader_read_u32(r, &len);
    if (!rmj_result_is_ok(res)) return res;
    if ((rmj_usize)len >= max_cap) {
        r->error = RMJ_ERR_CORRUPT_DATA;
        return r->error;
    }
    if (len > 0U) {
        res = rmj_bin_reader_read_bytes(r, out_str, len);
        if (!rmj_result_is_ok(res)) return res;
        if (memchr(out_str, '\0', len) != NULL) {
            out_str[0] = '\0';
            r->error = RMJ_ERR_CORRUPT_DATA;
            return r->error;
        }
    }
    out_str[len] = '\0';
    return RMJ_OK;
}
