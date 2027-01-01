#include "ramanuj/audio/audio_codec.h"
#include "ramanuj/core/platform.h"

#include <math.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define RMJ_AUDIO_MAX_DECODE_BYTES (256U * 1024U * 1024U)
#define RMJ_FLAC_MAX_BLOCK_SIZE    65535U
#define RMJ_OGG_VF_STORAGE_BYTES   4096U /* generous margin over OggVorbis_File (~840B on x86_64) */

/* ============================================================================
 * Format Probing
 * ============================================================================ */

rmj_audio_format rmj_audio_probe_format(const rmj_u8* bytes, rmj_usize size) {
    if (!bytes || size < 4U) return RMJ_AUDIO_FMT_UNKNOWN;
    if (size >= 12U && memcmp(bytes, "RIFF", 4) == 0 && memcmp(bytes + 8, "WAVE", 4) == 0) {
        return RMJ_AUDIO_FMT_WAV;
    }
    if (memcmp(bytes, "fLaC", 4) == 0) return RMJ_AUDIO_FMT_FLAC;
    if (memcmp(bytes, "OggS", 4) == 0) return RMJ_AUDIO_FMT_OGG;
    return RMJ_AUDIO_FMT_UNKNOWN;
}

/* ============================================================================
 * Dynamic libvorbisfile.so.3 loader (zero mandatory -dev headers)
 * ============================================================================ */

typedef struct rmj_ov_callbacks {
    size_t (*read_func)(void* ptr, size_t size, size_t nmemb, void* datasource);
    int    (*seek_func)(void* datasource, int64_t offset, int whence);
    int    (*close_func)(void* datasource);
    long   (*tell_func)(void* datasource);
} rmj_ov_callbacks;

typedef struct rmj_vorbis_info {
    int   version;
    int   channels;
    long  rate;
    long  bitrate_upper;
    long  bitrate_nominal;
    long  bitrate_lower;
    long  bitrate_window;
    void* codec_setup;
} rmj_vorbis_info;

typedef struct ov_api {
    rmj_dynlib lib;
    int (*open_callbacks)(void* datasource, void* vf, const char* initial, long ibytes, rmj_ov_callbacks cb);
    rmj_vorbis_info* (*info)(void* vf, int link);
    long (*read_float)(void* vf, float*** pcm_channels, int samples, int* bitstream);
    int (*pcm_seek)(void* vf, int64_t pos);
    int (*clear)(void* vf);
} ov_api;

static _Atomic int g_ov_state = 0; /* 0 = uninit, 1 = loading, 2 = ready, -1 = unavailable */
static ov_api g_ov;

static bool load_vorbisfile(void) {
    int st = atomic_load_explicit(&g_ov_state, memory_order_acquire);
    if (st == 2) return true;
    if (st == -1) return false;
    int expected = 0;
    while (!atomic_compare_exchange_weak_explicit(&g_ov_state, &expected, 1,
                                                  memory_order_acq_rel, memory_order_acquire)) {
        if (expected == 2) return true;
        if (expected == -1) return false;
        rmj_platform_sleep_ms(0U);
        expected = 0;
    }

    static const char* const k_names[] = { "libvorbisfile.so.3", "libvorbisfile.so" };
    rmj_dynlib lib = { NULL };
    for (rmj_usize i = 0U; i < RMJ_ARRAY_COUNT(k_names); ++i) {
        if (rmj_result_is_ok(rmj_dynlib_open(k_names[i], &lib))) break;
    }
    if (!lib.handle) {
        atomic_store_explicit(&g_ov_state, -1, memory_order_release);
        return false;
    }

    void* s_open = rmj_dynlib_symbol(lib, "ov_open_callbacks");
    void* s_info = rmj_dynlib_symbol(lib, "ov_info");
    void* s_read = rmj_dynlib_symbol(lib, "ov_read_float");
    void* s_seek = rmj_dynlib_symbol(lib, "ov_pcm_seek");
    void* s_clr  = rmj_dynlib_symbol(lib, "ov_clear");
    if (!s_open || !s_info || !s_read || !s_seek || !s_clr) {
        rmj_dynlib_close(&lib);
        atomic_store_explicit(&g_ov_state, -1, memory_order_release);
        return false;
    }
    g_ov.lib = lib;
    memcpy(&g_ov.open_callbacks, &s_open, sizeof(s_open));
    memcpy(&g_ov.info, &s_info, sizeof(s_info));
    memcpy(&g_ov.read_float, &s_read, sizeof(s_read));
    memcpy(&g_ov.pcm_seek, &s_seek, sizeof(s_seek));
    memcpy(&g_ov.clear, &s_clr, sizeof(s_clr));
    atomic_store_explicit(&g_ov_state, 2, memory_order_release);
    return true;
}

bool rmj_audio_codec_available(rmj_audio_format fmt) {
    if (fmt == RMJ_AUDIO_FMT_WAV || fmt == RMJ_AUDIO_FMT_FLAC) return true;
    if (fmt == RMJ_AUDIO_FMT_OGG) return load_vorbisfile();
    return false;
}

/* Shared memory/file reader source for OGG/FLAC/WAV streaming & full decode */
typedef struct audio_src {
    const rmj_u8* mem;
    rmj_usize     mem_size;
    rmj_usize     mem_pos;
    FILE*         fp;
    rmj_i64       file_size;
} audio_src;

static size_t src_read(void* dst, size_t elem_sz, size_t count, void* ud) {
    audio_src* s = (audio_src*)ud;
    if (!s || elem_sz == 0U || count == 0U) return 0U;
    if (s->fp) return fread(dst, elem_sz, count, s->fp);
    if (!s->mem || s->mem_pos >= s->mem_size) return 0U;
    rmj_usize avail = s->mem_size - s->mem_pos;
    rmj_usize req = 0U;
    if (!rmj_mul_size_checked(elem_sz, count, &req)) req = avail;
    if (req > avail) req = avail;
    rmj_usize n = req / elem_sz;
    rmj_usize bytes = n * elem_sz;
    if (bytes > 0U) {
        memcpy(dst, s->mem + s->mem_pos, bytes);
        s->mem_pos += bytes;
    }
    return n;
}

static int src_seek(void* ud, int64_t off, int whence) {
    audio_src* s = (audio_src*)ud;
    if (!s) return -1;
    if (s->fp) return fseeko(s->fp, (off_t)off, whence);
    int64_t base = 0;
    if (whence == SEEK_SET) base = 0;
    else if (whence == SEEK_CUR) base = (int64_t)s->mem_pos;
    else if (whence == SEEK_END) base = (int64_t)s->mem_size;
    else return -1;
    if (off == INT64_MIN) return -1;
    if (off < 0 && base < -off) return -1;
    if (off > 0 && base > INT64_MAX - off) return -1;
    int64_t np = base + off;
    if (np < 0 || (rmj_u64)np > (rmj_u64)s->mem_size) return -1;
    s->mem_pos = (rmj_usize)np;
    return 0;
}

static long src_tell(void* ud) {
    audio_src* s = (audio_src*)ud;
    if (!s) return -1L;
    if (s->fp) return (long)ftello(s->fp);
    return (long)s->mem_pos;
}

static int src_close_noop(void* ud) {
    (void)ud;
    return 0;
}

/* ============================================================================
 * Pure C11 RFC 9639 FLAC Subset Decoder (Full & Frame-by-Frame Streaming)
 * ============================================================================ */

static rmj_u8 flac_crc8_update(rmj_u8 crc, rmj_u8 b) {
    rmj_u32 c = (rmj_u32)(crc ^ b);
    for (int i = 0; i < 8; ++i) {
        c = (c & 0x80U) ? ((c << 1U) ^ 0x07U) : (c << 1U);
    }
    return (rmj_u8)(c & 0xFFU);
}

static rmj_u16 flac_crc16_update(rmj_u16 crc, rmj_u8 b) {
    rmj_u32 c = (rmj_u32)(crc ^ (rmj_u16)((rmj_u16)b << 8U));
    for (int i = 0; i < 8; ++i) {
        c = (c & 0x8000U) ? ((c << 1U) ^ 0x8005U) : (c << 1U);
    }
    return (rmj_u16)(c & 0xFFFFU);
}

typedef struct flac_br {
    const rmj_u8* data;
    rmj_usize     size;
    rmj_usize     byte_pos;
    rmj_u64       bit_buf;
    rmj_u32       bit_cnt;
    bool          eof;
    bool          err;
    /* CRC tracking over bytes consumed from frame start */
    rmj_u8        crc8;
    rmj_u16       crc16;
    bool          track_crc;
} flac_br;

static void flac_br_init(flac_br* br, const rmj_u8* data, rmj_usize size) {
    memset(br, 0, sizeof(*br));
    br->data = data;
    br->size = size;
}

static bool flac_br_pull_byte(flac_br* br, rmj_u8* out_b) {
    if (br->byte_pos >= br->size) { br->eof = true; return false; }
    rmj_u8 b = br->data[br->byte_pos++];
    if (br->track_crc) {
        br->crc8 = flac_crc8_update(br->crc8, b);
        br->crc16 = flac_crc16_update(br->crc16, b);
    }
    *out_b = b;
    return true;
}

static bool flac_br_read_u(flac_br* br, rmj_u32 nbits, rmj_u64* out_v) {
    if (nbits == 0U) { *out_v = 0ULL; return true; }
    if (nbits > 56U) { br->err = true; return false; }
    while (br->bit_cnt < nbits) {
        rmj_u8 b = 0U;
        if (!flac_br_pull_byte(br, &b)) { br->err = true; return false; }
        br->bit_buf = (br->bit_buf << 8U) | (rmj_u64)b;
        br->bit_cnt += 8U;
    }
    br->bit_cnt -= nbits;
    rmj_u64 mask = (nbits == 64U) ? UINT64_MAX : ((1ULL << nbits) - 1ULL);
    *out_v = (br->bit_buf >> br->bit_cnt) & mask;
    return true;
}

static bool flac_br_read_s(flac_br* br, rmj_u32 nbits, rmj_i64* out_v) {
    if (nbits == 0U || nbits > 56U) { br->err = true; return false; }
    rmj_u64 u = 0ULL;
    if (!flac_br_read_u(br, nbits, &u)) return false;
    rmj_u64 sign = 1ULL << (nbits - 1U);
    if (u & sign) *out_v = (rmj_i64)(u - (1ULL << nbits));
    else *out_v = (rmj_i64)u;
    return true;
}

static bool flac_br_read_unary(flac_br* br, rmj_u32 max_zeros, rmj_u32* out_q) {
    rmj_u32 q = 0U;
    for (;;) {
        if (br->bit_cnt == 0U) {
            rmj_u8 b = 0U;
            if (!flac_br_pull_byte(br, &b)) { br->err = true; return false; }
            br->bit_buf = (rmj_u64)b;
            br->bit_cnt = 8U;
        }
        br->bit_cnt--;
        if (((br->bit_buf >> br->bit_cnt) & 1ULL) != 0ULL) {
            *out_q = q;
            return true;
        }
        q++;
        if (q > max_zeros) { br->err = true; return false; }
    }
}

static void flac_br_align_byte(flac_br* br) {
    rmj_u32 drop = br->bit_cnt & 7U;
    br->bit_cnt -= drop;
}

/* Rewind byte_pos by any unused buffered full bytes (after CRC16 alignment) */
static rmj_usize flac_br_exact_byte_pos(const flac_br* br) {
    return br->byte_pos - (rmj_usize)(br->bit_cnt / 8U);
}

static inline rmj_i64 arith_rshift_i64(rmj_i64 v, rmj_u32 shift) {
    if (shift == 0U) return v;
    if (shift >= 64U) return (v < 0) ? -1 : 0;
    rmj_u64 u = (rmj_u64)v;
    rmj_u64 sign_fill = (v < 0) ? (~0ULL << (64U - shift)) : 0ULL;
    return (rmj_i64)((u >> shift) | sign_fill);
}

static bool flac_read_utf8_num(flac_br* br, rmj_u64* out_v) {
    rmj_u64 b0 = 0ULL;
    if (!flac_br_read_u(br, 8U, &b0)) return false;
    if ((b0 & 0x80ULL) == 0ULL) { *out_v = b0; return true; }
    int extra = 0;
    rmj_u64 v = 0ULL;
    if ((b0 & 0xE0ULL) == 0xC0ULL)      { extra = 1; v = b0 & 0x1FULL; }
    else if ((b0 & 0xF0ULL) == 0xE0ULL) { extra = 2; v = b0 & 0x0FULL; }
    else if ((b0 & 0xF8ULL) == 0xF0ULL) { extra = 3; v = b0 & 0x07ULL; }
    else if ((b0 & 0xFCULL) == 0xF8ULL) { extra = 4; v = b0 & 0x03ULL; }
    else if ((b0 & 0xFEULL) == 0xFCULL) { extra = 5; v = b0 & 0x01ULL; }
    else if (b0 == 0xFEULL)             { extra = 6; v = 0ULL; }
    else { br->err = true; return false; }
    for (int i = 0; i < extra; ++i) {
        rmj_u64 c = 0ULL;
        if (!flac_br_read_u(br, 8U, &c) || (c & 0xC0ULL) != 0x80ULL) {
            br->err = true;
            return false;
        }
        v = (v << 6U) | (c & 0x3FULL);
    }
    static const rmj_u64 k_min[7] = {
        0ULL, 0x80ULL, 0x800ULL, 0x10000ULL, 0x200000ULL, 0x4000000ULL, 0x80000000ULL
    };
    if (v < k_min[extra]) { br->err = true; return false; }
    *out_v = v;
    return true;
}

typedef struct flac_decoder {
    const rmj_allocator* alloc;
    rmj_u32              min_block;
    rmj_u32              max_block;
    rmj_u32              sample_rate;
    rmj_u32              channels;
    rmj_u32              bps;
    rmj_u64              total_samples;
    rmj_usize            first_frame_off;
    rmj_i64*             ch_buf[2];
    rmj_u32              ch_cap;
    rmj_u32              frame_len;
    rmj_u32              frame_pos;
    /* Backing source (borrowed memory or owned FILE* read buffer) */
    audio_src            src;
    rmj_u8*              io_buf;
    rmj_usize            io_cap;
    rmj_usize            io_pos;
    rmj_usize            io_len;
    bool                 io_eof;
} flac_decoder;

static void flac_dec_destroy(flac_decoder* d) {
    if (!d) return;
    if (d->ch_buf[0]) rmj_free_aligned(d->alloc, d->ch_buf[0], sizeof(rmj_i64) * (rmj_usize)d->ch_cap, RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    if (d->ch_buf[1]) rmj_free_aligned(d->alloc, d->ch_buf[1], sizeof(rmj_i64) * (rmj_usize)d->ch_cap, RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    if (d->io_buf) rmj_free_aligned(d->alloc, d->io_buf, d->io_cap, RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    d->ch_buf[0] = d->ch_buf[1] = NULL;
    d->io_buf = NULL;
    d->ch_cap = 0U;
    d->io_cap = 0U;
}

static bool flac_decode_residuals(flac_br* br, rmj_u32 block_size, rmj_u32 order, rmj_i64* out_res) {
    rmj_u64 method = 0ULL, part_order = 0ULL;
    if (!flac_br_read_u(br, 2U, &method) || method > 1ULL) return false;
    if (!flac_br_read_u(br, 4U, &part_order)) return false;
    rmj_u32 parts = 1U << (rmj_u32)part_order;
    if (parts == 0U || (block_size % parts) != 0U) return false;
    rmj_u32 part_samples = block_size / parts;
    if (part_samples < order) return false;

    rmj_u32 param_bits = (method == 0ULL) ? 4U : 5U;
    rmj_u64 esc_val = (method == 0ULL) ? 15ULL : 31ULL;
    rmj_u32 sample_idx = order;

    for (rmj_u32 p = 0U; p < parts; ++p) {
        rmj_u32 n = (p == 0U) ? (part_samples - order) : part_samples;
        rmj_u64 param = 0ULL;
        if (!flac_br_read_u(br, param_bits, &param)) return false;
        if (param == esc_val) {
            rmj_u64 raw_bits = 0ULL;
            if (!flac_br_read_u(br, 5U, &raw_bits)) return false;
            for (rmj_u32 i = 0U; i < n; ++i) {
                rmj_i64 sv = 0;
                if (raw_bits > 0U && !flac_br_read_s(br, (rmj_u32)raw_bits, &sv)) return false;
                out_res[sample_idx++] = sv;
            }
        } else {
            rmj_u32 k = (rmj_u32)param;
            for (rmj_u32 i = 0U; i < n; ++i) {
                rmj_u32 q = 0U;
                if (!flac_br_read_unary(br, 65536U, &q)) return false;
                rmj_u64 r = 0ULL;
                if (k > 0U && !flac_br_read_u(br, k, &r)) return false;
                rmj_u64 zigzag = ((rmj_u64)q << k) | r;
                rmj_i64 sv = (zigzag & 1ULL) ? (rmj_i64)(~(zigzag >> 1U)) : (rmj_i64)(zigzag >> 1U);
                out_res[sample_idx++] = sv;
            }
        }
    }
    return sample_idx == block_size;
}

static bool flac_decode_subframe(flac_br* br, rmj_u32 block_size, rmj_u32 bps, rmj_i64* out_s) {
    rmj_u64 pad = 0ULL, type = 0ULL, wasted_flag = 0ULL;
    if (!flac_br_read_u(br, 1U, &pad) || pad != 0ULL) return false;
    if (!flac_br_read_u(br, 6U, &type)) return false;
    if (!flac_br_read_u(br, 1U, &wasted_flag)) return false;
    rmj_u32 wasted = 0U;
    if (wasted_flag) {
        if (!flac_br_read_unary(br, bps > 1U ? (bps - 1U) : 0U, &wasted)) return false;
        wasted += 1U;
        if (wasted >= bps) return false;
    }
    rmj_u32 sub_bps = bps - wasted;

    if (type == 0ULL) { /* CONSTANT */
        rmj_i64 v = 0;
        if (!flac_br_read_s(br, sub_bps, &v)) return false;
        for (rmj_u32 i = 0U; i < block_size; ++i) out_s[i] = v;
    } else if (type == 1ULL) { /* VERBATIM */
        for (rmj_u32 i = 0U; i < block_size; ++i) {
            if (!flac_br_read_s(br, sub_bps, &out_s[i])) return false;
        }
    } else if (type >= 8ULL && type <= 12ULL) { /* FIXED order 0..4 */
        rmj_u32 order = (rmj_u32)(type - 8ULL);
        if (order > block_size) return false;
        for (rmj_u32 i = 0U; i < order; ++i) {
            if (!flac_br_read_s(br, sub_bps, &out_s[i])) return false;
        }
        if (!flac_decode_residuals(br, block_size, order, out_s)) return false;
        for (rmj_u32 i = order; i < block_size; ++i) {
            rmj_u64 pred = 0ULL;
            rmj_u64 s1 = (order >= 1U) ? (rmj_u64)out_s[i - 1U] : 0ULL;
            rmj_u64 s2 = (order >= 2U) ? (rmj_u64)out_s[i - 2U] : 0ULL;
            rmj_u64 s3 = (order >= 3U) ? (rmj_u64)out_s[i - 3U] : 0ULL;
            rmj_u64 s4 = (order >= 4U) ? (rmj_u64)out_s[i - 4U] : 0ULL;
            if (order == 1U) pred = s1;
            else if (order == 2U) pred = 2ULL * s1 - s2;
            else if (order == 3U) pred = 3ULL * s1 - 3ULL * s2 + s3;
            else if (order == 4U) pred = 4ULL * s1 - 6ULL * s2 + 4ULL * s3 - s4;
            out_s[i] = (rmj_i64)((rmj_u64)out_s[i] + pred);
        }
    } else if (type >= 32ULL && type <= 63ULL) { /* LPC order 1..32 */
        rmj_u32 order = (rmj_u32)(type - 31ULL);
        if (order > block_size) return false;
        for (rmj_u32 i = 0U; i < order; ++i) {
            if (!flac_br_read_s(br, sub_bps, &out_s[i])) return false;
        }
        rmj_u64 prec_raw = 0ULL;
        rmj_i64 shift = 0;
        if (!flac_br_read_u(br, 4U, &prec_raw) || prec_raw == 15ULL) return false;
        rmj_u32 prec = (rmj_u32)prec_raw + 1U;
        if (!flac_br_read_s(br, 5U, &shift) || shift < 0) return false;
        rmj_i64 coef[32];
        for (rmj_u32 c = 0U; c < order; ++c) {
            if (!flac_br_read_s(br, prec, &coef[c])) return false;
        }
        if (!flac_decode_residuals(br, block_size, order, out_s)) return false;
        for (rmj_u32 i = order; i < block_size; ++i) {
            rmj_u64 acc = 0ULL;
            for (rmj_u32 c = 0U; c < order; ++c) {
                acc += (rmj_u64)coef[c] * (rmj_u64)out_s[i - 1U - c];
            }
            rmj_i64 pred = arith_rshift_i64((rmj_i64)acc, (rmj_u32)shift);
            out_s[i] = (rmj_i64)((rmj_u64)out_s[i] + (rmj_u64)pred);
        }
    } else {
        return false;
    }
    if (wasted > 0U) {
        for (rmj_u32 i = 0U; i < block_size; ++i) {
            out_s[i] = (rmj_i64)((rmj_u64)out_s[i] << wasted);
        }
    }
    return true;
}

static rmj_result flac_parse_metadata(flac_decoder* d) {
    rmj_u8 magic[4];
    if (src_read(magic, 1U, 4U, &d->src) != 4U || memcmp(magic, "fLaC", 4) != 0) {
        return RMJ_ERR_CORRUPT_DATA;
    }
    bool have_info = false;
    for (;;) {
        rmj_u8 hdr[4];
        if (src_read(hdr, 1U, 4U, &d->src) != 4U) return RMJ_ERR_CORRUPT_DATA;
        bool is_last = (hdr[0] & 0x80U) != 0U;
        rmj_u32 btype = hdr[0] & 0x7FU;
        rmj_u32 blen = ((rmj_u32)hdr[1] << 16U) | ((rmj_u32)hdr[2] << 8U) | (rmj_u32)hdr[3];
        if (btype == 127U) return RMJ_ERR_CORRUPT_DATA;
        if (btype == 0U) {
            if (have_info || blen != 34U) return RMJ_ERR_CORRUPT_DATA;
            rmj_u8 si[34];
            if (src_read(si, 1U, 34U, &d->src) != 34U) return RMJ_ERR_CORRUPT_DATA;
            d->min_block = ((rmj_u32)si[0] << 8U) | (rmj_u32)si[1];
            d->max_block = ((rmj_u32)si[2] << 8U) | (rmj_u32)si[3];
            d->sample_rate = ((rmj_u32)si[10] << 12U) | ((rmj_u32)si[11] << 4U) | ((rmj_u32)si[12] >> 4U);
            d->channels = (((rmj_u32)si[12] >> 1U) & 0x07U) + 1U;
            d->bps = ((((rmj_u32)si[12] & 0x01U) << 4U) | ((rmj_u32)si[13] >> 4U)) + 1U;
            d->total_samples = (((rmj_u64)(si[13] & 0x0FU)) << 32U) |
                               ((rmj_u64)si[14] << 24U) | ((rmj_u64)si[15] << 16U) |
                               ((rmj_u64)si[16] << 8U)  | (rmj_u64)si[17];
            if (d->sample_rate < 8000U || d->sample_rate > 192000U) return RMJ_ERR_CORRUPT_DATA;
            if (d->channels != 1U && d->channels != 2U) return RMJ_ERR_UNSUPPORTED_VERSION;
            if (d->bps < 8U || d->bps > 32U) return RMJ_ERR_UNSUPPORTED_VERSION;
            if (d->min_block < 16U || d->max_block < 16U ||
                d->min_block > d->max_block || d->max_block > RMJ_FLAC_MAX_BLOCK_SIZE) {
                return RMJ_ERR_CORRUPT_DATA;
            }
            have_info = true;
        } else {
            if (!have_info) return RMJ_ERR_CORRUPT_DATA;
            if (src_seek(&d->src, (int64_t)blen, SEEK_CUR) != 0) return RMJ_ERR_CORRUPT_DATA;
        }
        if (is_last) break;
    }
    if (!have_info) return RMJ_ERR_CORRUPT_DATA;
    long off = src_tell(&d->src);
    if (off < 0) return RMJ_ERR_IO;
    d->first_frame_off = (rmj_usize)off;
    d->ch_cap = d->max_block;
    d->ch_buf[0] = (rmj_i64*)rmj_alloc_aligned(d->alloc, sizeof(rmj_i64) * (rmj_usize)d->ch_cap, _Alignof(rmj_i64), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    if (d->channels == 2U) {
        d->ch_buf[1] = (rmj_i64*)rmj_alloc_aligned(d->alloc, sizeof(rmj_i64) * (rmj_usize)d->ch_cap, _Alignof(rmj_i64), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    }
    if (!d->ch_buf[0] || (d->channels == 2U && !d->ch_buf[1])) return RMJ_ERR_OUT_OF_MEMORY;
    return RMJ_OK;
}

static rmj_result flac_decode_frame_from_buf(flac_decoder* d, const rmj_u8* buf, rmj_usize len, rmj_usize* out_consumed) {
    *out_consumed = 0U;
    if (len < 6U) return RMJ_ERR_CORRUPT_DATA;

    flac_br br;
    flac_br_init(&br, buf, len);
    br.track_crc = true;

    rmj_u64 sync_raw = 0ULL;
    if (!flac_br_read_u(&br, 16U, &sync_raw) || (sync_raw & 0xFFFEULL) != 0xFFF8ULL) {
        return RMJ_ERR_CORRUPT_DATA;
    }
    rmj_u64 bs_code = 0ULL, sr_code = 0ULL, ch_code = 0ULL, bps_code = 0ULL, rsv = 0ULL;
    if (!flac_br_read_u(&br, 4U, &bs_code) || !flac_br_read_u(&br, 4U, &sr_code) ||
        !flac_br_read_u(&br, 4U, &ch_code) || !flac_br_read_u(&br, 3U, &bps_code) ||
        !flac_br_read_u(&br, 1U, &rsv) || rsv != 0ULL) {
        return RMJ_ERR_CORRUPT_DATA;
    }
    rmj_u64 frame_or_sample_no = 0ULL;
    if (!flac_read_utf8_num(&br, &frame_or_sample_no)) return RMJ_ERR_CORRUPT_DATA;

    rmj_u32 bs = 0U;
    if (bs_code == 1U) bs = 192U;
    else if (bs_code >= 2U && bs_code <= 5U) bs = 576U << (rmj_u32)(bs_code - 2U);
    else if (bs_code == 6U) { rmj_u64 v = 0ULL; if (!flac_br_read_u(&br, 8U, &v)) return RMJ_ERR_CORRUPT_DATA; bs = (rmj_u32)v + 1U; }
    else if (bs_code == 7U) { rmj_u64 v = 0ULL; if (!flac_br_read_u(&br, 16U, &v)) return RMJ_ERR_CORRUPT_DATA; bs = (rmj_u32)v + 1U; }
    else if (bs_code >= 8U && bs_code <= 15U) bs = 256U << (rmj_u32)(bs_code - 8U);
    else return RMJ_ERR_CORRUPT_DATA;
    if (bs == 0U || bs > d->ch_cap) return RMJ_ERR_CORRUPT_DATA;

    static const rmj_u32 k_sr_tbl[12] = { 0U, 88200U, 176400U, 192000U, 8000U, 16000U, 22050U, 24000U, 32000U, 44100U, 48000U, 96000U };
    rmj_u32 sr = d->sample_rate;
    if (sr_code < 12U) { if (sr_code > 0U) sr = k_sr_tbl[sr_code]; }
    else if (sr_code == 12U) { rmj_u64 v = 0ULL; if (!flac_br_read_u(&br, 8U, &v)) return RMJ_ERR_CORRUPT_DATA; sr = (rmj_u32)v * 1000U; }
    else if (sr_code == 13U) { rmj_u64 v = 0ULL; if (!flac_br_read_u(&br, 16U, &v)) return RMJ_ERR_CORRUPT_DATA; sr = (rmj_u32)v; }
    else if (sr_code == 14U) { rmj_u64 v = 0ULL; if (!flac_br_read_u(&br, 16U, &v)) return RMJ_ERR_CORRUPT_DATA; sr = (rmj_u32)v * 10U; }
    else return RMJ_ERR_CORRUPT_DATA;
    if (sr != d->sample_rate) return RMJ_ERR_CORRUPT_DATA;

    static const rmj_u32 k_bps_tbl[8] = { 0U, 8U, 12U, 0U, 16U, 20U, 24U, 32U };
    rmj_u32 bps = d->bps;
    if (bps_code > 0U) {
        bps = k_bps_tbl[bps_code];
        if (bps == 0U || bps != d->bps) return RMJ_ERR_CORRUPT_DATA;
    }

    rmj_u8 computed_crc8 = br.crc8;
    rmj_u64 file_crc8 = 0ULL;
    if (!flac_br_read_u(&br, 8U, &file_crc8) || (rmj_u8)file_crc8 != computed_crc8) {
        return RMJ_ERR_CORRUPT_DATA;
    }

    rmj_u32 ch0_bps = bps, ch1_bps = bps;
    if (ch_code < 8U) {
        if ((rmj_u32)ch_code + 1U != d->channels) return RMJ_ERR_CORRUPT_DATA;
    } else if (ch_code == 8U || ch_code == 10U) {
        if (d->channels != 2U) return RMJ_ERR_CORRUPT_DATA;
        ch1_bps = bps + 1U;
    } else if (ch_code == 9U) {
        if (d->channels != 2U) return RMJ_ERR_CORRUPT_DATA;
        ch0_bps = bps + 1U;
    } else {
        return RMJ_ERR_CORRUPT_DATA;
    }

    if (!flac_decode_subframe(&br, bs, ch0_bps, d->ch_buf[0])) return RMJ_ERR_CORRUPT_DATA;
    if (d->channels == 2U) {
        if (!flac_decode_subframe(&br, bs, ch1_bps, d->ch_buf[1])) return RMJ_ERR_CORRUPT_DATA;
    }
    flac_br_align_byte(&br);

    rmj_u16 computed_crc16 = br.crc16;
    br.track_crc = false;
    rmj_u64 file_crc16 = 0ULL;
    if (!flac_br_read_u(&br, 16U, &file_crc16) || (rmj_u16)file_crc16 != computed_crc16) {
        return RMJ_ERR_CORRUPT_DATA;
    }

    if (d->channels == 2U) {
        if (ch_code == 8U) { /* left-side */
            for (rmj_u32 i = 0U; i < bs; ++i) {
                d->ch_buf[1][i] = (rmj_i64)((rmj_u64)d->ch_buf[0][i] - (rmj_u64)d->ch_buf[1][i]);
            }
        } else if (ch_code == 9U) { /* right-side */
            for (rmj_u32 i = 0U; i < bs; ++i) {
                d->ch_buf[0][i] = (rmj_i64)((rmj_u64)d->ch_buf[0][i] + (rmj_u64)d->ch_buf[1][i]);
            }
        } else if (ch_code == 10U) { /* mid-side */
            for (rmj_u32 i = 0U; i < bs; ++i) {
                rmj_u64 mid = (rmj_u64)d->ch_buf[0][i];
                rmj_u64 side = (rmj_u64)d->ch_buf[1][i];
                mid = (mid << 1U) | (side & 1ULL);
                d->ch_buf[0][i] = arith_rshift_i64((rmj_i64)(mid + side), 1U);
                d->ch_buf[1][i] = arith_rshift_i64((rmj_i64)(mid - side), 1U);
            }
        }
    }

    d->frame_len = bs;
    d->frame_pos = 0U;
    *out_consumed = flac_br_exact_byte_pos(&br);
    return RMJ_OK;
}

static void flac_emit_samples(flac_decoder* d, rmj_f32* out, rmj_u32 n) {
    rmj_f64 scale = 1.0 / (rmj_f64)(1ULL << (d->bps - 1U));
    for (rmj_u32 i = 0U; i < n; ++i) {
        rmj_u32 idx = d->frame_pos + i;
        if (d->channels == 1U) {
            rmj_f32 v = (rmj_f32)((rmj_f64)d->ch_buf[0][idx] * scale);
            out[i] = isfinite(v) ? v : 0.0f;
        } else {
            rmj_f32 l = (rmj_f32)((rmj_f64)d->ch_buf[0][idx] * scale);
            rmj_f32 r = (rmj_f32)((rmj_f64)d->ch_buf[1][idx] * scale);
            out[i * 2U] = isfinite(l) ? l : 0.0f;
            out[i * 2U + 1U] = isfinite(r) ? r : 0.0f;
        }
    }
    d->frame_pos += n;
}

static rmj_f32* shrink_pcm_exact(const rmj_allocator* a, rmj_f32* pcm, rmj_usize old_bytes, rmj_usize final_bytes) {
    if (final_bytes == old_bytes) return pcm;
    rmj_f32* shrunk = (rmj_f32*)rmj_realloc_aligned(a, pcm, old_bytes, final_bytes,
                                                    _Alignof(rmj_f32), RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);
    if (shrunk) return shrunk;
    rmj_f32* exact = (rmj_f32*)rmj_alloc_aligned(a, final_bytes, _Alignof(rmj_f32), RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);
    if (!exact) {
        rmj_free_aligned(a, pcm, old_bytes, RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);
        return NULL;
    }
    memcpy(exact, pcm, final_bytes);
    rmj_free_aligned(a, pcm, old_bytes, RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);
    return exact;
}

rmj_result rmj_audio_decode_flac(const rmj_allocator* alloc, const rmj_u8* bytes, rmj_usize size,
                                 rmj_f32** out_pcm, rmj_u32* out_frames, rmj_u32* out_sr, rmj_u32* out_ch) {
    if (!bytes || size == 0U || !out_pcm || !out_frames || !out_sr || !out_ch) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_pcm = NULL; *out_frames = 0U; *out_sr = 0U; *out_ch = 0U;
    if (size < 8U) return RMJ_ERR_CORRUPT_DATA;
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();

    flac_decoder dec;
    memset(&dec, 0, sizeof(dec));
    dec.alloc = a;
    dec.src.mem = bytes;
    dec.src.mem_size = size;

    rmj_result r = flac_parse_metadata(&dec);
    if (!rmj_result_is_ok(r)) { flac_dec_destroy(&dec); return r; }

    rmj_usize cap_frames = (dec.total_samples > 0ULL && dec.total_samples <= RMJ_AUDIO_MAX_DECODE_FRAMES)
        ? (rmj_usize)dec.total_samples : 4096U;
    rmj_usize out_bytes = 0U;
    if (!rmj_mul_size_checked(cap_frames, (rmj_usize)dec.channels * sizeof(rmj_f32), &out_bytes) ||
        out_bytes > RMJ_AUDIO_MAX_DECODE_BYTES) {
        flac_dec_destroy(&dec);
        return RMJ_ERR_CAPACITY;
    }
    rmj_f32* pcm = (rmj_f32*)rmj_alloc_aligned(a, out_bytes, _Alignof(rmj_f32), RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);
    if (!pcm) { flac_dec_destroy(&dec); return RMJ_ERR_OUT_OF_MEMORY; }

    rmj_usize pos = dec.first_frame_off;
    rmj_usize total = 0U;
    while (pos < size) {
        rmj_usize consumed = 0U;
        r = flac_decode_frame_from_buf(&dec, bytes + pos, size - pos, &consumed);
        if (!rmj_result_is_ok(r) || consumed == 0U) {
            rmj_free_aligned(a, pcm, out_bytes, RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);
            flac_dec_destroy(&dec);
            return RMJ_ERR_CORRUPT_DATA;
        }
        pos += consumed;
        if (dec.frame_len > RMJ_AUDIO_MAX_DECODE_FRAMES - total) {
            rmj_free_aligned(a, pcm, out_bytes, RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);
            flac_dec_destroy(&dec);
            return RMJ_ERR_CAPACITY;
        }
        if (total + dec.frame_len > cap_frames) {
            rmj_usize ncap = cap_frames * 2U;
            while (ncap < total + dec.frame_len) ncap *= 2U;
            rmj_usize nbytes = 0U;
            if (!rmj_mul_size_checked(ncap, (rmj_usize)dec.channels * sizeof(rmj_f32), &nbytes) ||
                nbytes > RMJ_AUDIO_MAX_DECODE_BYTES) {
                rmj_free_aligned(a, pcm, out_bytes, RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);
                flac_dec_destroy(&dec);
                return RMJ_ERR_CAPACITY;
            }
            rmj_f32* np = (rmj_f32*)rmj_realloc_aligned(a, pcm, out_bytes, nbytes, _Alignof(rmj_f32), RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);
            if (!np) {
                rmj_free_aligned(a, pcm, out_bytes, RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);
                flac_dec_destroy(&dec);
                return RMJ_ERR_OUT_OF_MEMORY;
            }
            pcm = np; cap_frames = ncap; out_bytes = nbytes;
        }
        flac_emit_samples(&dec, pcm + total * (rmj_usize)dec.channels, dec.frame_len);
        total += dec.frame_len;
    }

    if (total == 0U) {
        rmj_free_aligned(a, pcm, out_bytes, RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);
        flac_dec_destroy(&dec);
        return RMJ_ERR_CORRUPT_DATA;
    }
    rmj_usize final_bytes = total * (rmj_usize)dec.channels * sizeof(rmj_f32);
    pcm = shrink_pcm_exact(a, pcm, out_bytes, final_bytes);
    if (!pcm) {
        flac_dec_destroy(&dec);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    *out_pcm = pcm;
    *out_frames = (rmj_u32)total;
    *out_sr = dec.sample_rate;
    *out_ch = dec.channels;
    flac_dec_destroy(&dec);
    return RMJ_OK;
}

/* ============================================================================
 * OGG Vorbis Full Decode (via dynamic libvorbisfile.so.3)
 * ============================================================================ */

rmj_result rmj_audio_decode_ogg(const rmj_allocator* alloc, const rmj_u8* bytes, rmj_usize size,
                                rmj_f32** out_pcm, rmj_u32* out_frames, rmj_u32* out_sr, rmj_u32* out_ch) {
    if (!bytes || size == 0U || !out_pcm || !out_frames || !out_sr || !out_ch) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_pcm = NULL; *out_frames = 0U; *out_sr = 0U; *out_ch = 0U;
    if (size < 28U || memcmp(bytes, "OggS", 4) != 0) return RMJ_ERR_CORRUPT_DATA;
    if (!load_vorbisfile()) return RMJ_ERR_CAPABILITY_MISSING;

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_u8* vf = (rmj_u8*)rmj_alloc_aligned(a, RMJ_OGG_VF_STORAGE_BYTES, 16U, RMJ_ALLOC_SCRATCH, RMJ_MEM_AUDIO);
    if (!vf) return RMJ_ERR_OUT_OF_MEMORY;
    memset(vf, 0, RMJ_OGG_VF_STORAGE_BYTES);

    audio_src src = { .mem = bytes, .mem_size = size };
    rmj_ov_callbacks cb = { src_read, src_seek, src_close_noop, src_tell };
    if (g_ov.open_callbacks(&src, vf, NULL, 0, cb) != 0) {
        rmj_free_aligned(a, vf, RMJ_OGG_VF_STORAGE_BYTES, RMJ_ALLOC_SCRATCH, RMJ_MEM_AUDIO);
        return RMJ_ERR_CORRUPT_DATA;
    }

    rmj_vorbis_info* vi = g_ov.info(vf, -1);
    if (!vi || (vi->channels != 1 && vi->channels != 2) || vi->rate < 8000L || vi->rate > 192000L) {
        (void)g_ov.clear(vf);
        rmj_free_aligned(a, vf, RMJ_OGG_VF_STORAGE_BYTES, RMJ_ALLOC_SCRATCH, RMJ_MEM_AUDIO);
        return RMJ_ERR_UNSUPPORTED_VERSION;
    }
    rmj_u32 ch = (rmj_u32)vi->channels;
    rmj_u32 sr = (rmj_u32)vi->rate;

    rmj_usize cap_frames = 4096U;
    rmj_usize out_bytes = cap_frames * (rmj_usize)ch * sizeof(rmj_f32);
    rmj_f32* pcm = (rmj_f32*)rmj_alloc_aligned(a, out_bytes, _Alignof(rmj_f32), RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);
    if (!pcm) {
        (void)g_ov.clear(vf);
        rmj_free_aligned(a, vf, RMJ_OGG_VF_STORAGE_BYTES, RMJ_ALLOC_SCRATCH, RMJ_MEM_AUDIO);
        return RMJ_ERR_OUT_OF_MEMORY;
    }

    rmj_usize total = 0U;
    int sec = 0;
    rmj_result res = RMJ_OK;
    for (;;) {
        float** planar = NULL;
        long got = g_ov.read_float(vf, &planar, 1024, &sec);
        if (got == 0) break;
        if (got < 0) { res = RMJ_ERR_CORRUPT_DATA; break; }
        /* Reject mid-stream format change in chained bitstreams */
        rmj_vorbis_info* cur_vi = g_ov.info(vf, sec);
        if (!cur_vi || (rmj_u32)cur_vi->channels != ch || (rmj_u32)cur_vi->rate != sr) {
            res = RMJ_ERR_UNSUPPORTED_VERSION;
            break;
        }
        rmj_u32 n = (rmj_u32)got;
        if (n > RMJ_AUDIO_MAX_DECODE_FRAMES - total) { res = RMJ_ERR_CAPACITY; break; }
        if (total + n > cap_frames) {
            rmj_usize ncap = cap_frames * 2U;
            while (ncap < total + n) ncap *= 2U;
            rmj_usize nbytes = 0U;
            if (!rmj_mul_size_checked(ncap, (rmj_usize)ch * sizeof(rmj_f32), &nbytes) ||
                nbytes > RMJ_AUDIO_MAX_DECODE_BYTES) {
                res = RMJ_ERR_CAPACITY;
                break;
            }
            rmj_f32* np = (rmj_f32*)rmj_realloc_aligned(a, pcm, out_bytes, nbytes, _Alignof(rmj_f32), RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);
            if (!np) { res = RMJ_ERR_OUT_OF_MEMORY; break; }
            pcm = np; cap_frames = ncap; out_bytes = nbytes;
        }
        rmj_f32* dst = pcm + total * (rmj_usize)ch;
        for (rmj_u32 i = 0U; i < n; ++i) {
            for (rmj_u32 c = 0U; c < ch; ++c) {
                rmj_f32 v = planar[c][i];
                dst[i * ch + c] = isfinite(v) ? v : 0.0f;
            }
        }
        total += n;
    }

    (void)g_ov.clear(vf);
    rmj_free_aligned(a, vf, RMJ_OGG_VF_STORAGE_BYTES, RMJ_ALLOC_SCRATCH, RMJ_MEM_AUDIO);
    if (!rmj_result_is_ok(res) || total == 0U) {
        rmj_free_aligned(a, pcm, out_bytes, RMJ_ALLOC_ASSET, RMJ_MEM_AUDIO);
        return rmj_result_is_ok(res) ? RMJ_ERR_CORRUPT_DATA : res;
    }
    rmj_usize final_bytes = total * (rmj_usize)ch * sizeof(rmj_f32);
    pcm = shrink_pcm_exact(a, pcm, out_bytes, final_bytes);
    if (!pcm) return RMJ_ERR_OUT_OF_MEMORY;
    *out_pcm = pcm; *out_frames = (rmj_u32)total; *out_sr = sr; *out_ch = ch;
    return RMJ_OK;
}

rmj_result rmj_audio_decode_memory(const rmj_allocator* alloc, const rmj_u8* bytes, rmj_usize size,
                                   rmj_f32** out_pcm, rmj_u32* out_frames, rmj_u32* out_sr,
                                   rmj_u32* out_ch, rmj_audio_format* out_fmt) {
    rmj_audio_format fmt = rmj_audio_probe_format(bytes, size);
    if (out_fmt) *out_fmt = fmt;
    if (fmt == RMJ_AUDIO_FMT_WAV)  return rmj_audio_decode_wav(alloc, bytes, size, out_pcm, out_frames, out_sr, out_ch);
    if (fmt == RMJ_AUDIO_FMT_FLAC) return rmj_audio_decode_flac(alloc, bytes, size, out_pcm, out_frames, out_sr, out_ch);
    if (fmt == RMJ_AUDIO_FMT_OGG)  return rmj_audio_decode_ogg(alloc, bytes, size, out_pcm, out_frames, out_sr, out_ch);
    return RMJ_ERR_CORRUPT_DATA;
}

/* ============================================================================
 * Pull-Based Streaming Readers (WAV, FLAC, OGG) — Memory & Disk File
 * ============================================================================ */

struct rmj_audio_stream_reader {
    const rmj_allocator* alloc;
    rmj_audio_clip_h     clip;
    rmj_audio_format     format;
    rmj_u32              sample_rate;
    rmj_u32              channels;
    FILE*                owned_fp;
    /* WAV state */
    audio_src            wav_src;
    rmj_usize            wav_data_off;
    rmj_u32              wav_data_bytes;
    rmj_u32              wav_pos_bytes;
    rmj_u16              wav_fmt_tag;
    rmj_u16              wav_bits;
    rmj_u8               wav_raw[2048];
    /* FLAC state */
    flac_decoder         flac;
    /* OGG state */
    audio_src            ogg_src;
    rmj_u8*              ogg_vf;
    bool                 ogg_open;
    float**              ogg_planar;
    rmj_u32              ogg_pos;
    rmj_u32              ogg_len;
};

static rmj_u32 wav_stream_read(void* ud, rmj_f32* out, rmj_u32 frames, rmj_u32 ch, bool loop, bool* out_eof) {
    (void)loop;
    rmj_audio_stream_reader* r = (rmj_audio_stream_reader*)ud;
    rmj_u32 bps = (rmj_u32)r->wav_bits / 8U;
    rmj_u32 fb = bps * ch;
    rmj_u32 done = 0U;
    while (done < frames) {
        rmj_u32 rem_bytes = (r->wav_pos_bytes < r->wav_data_bytes) ? (r->wav_data_bytes - r->wav_pos_bytes) : 0U;
        rmj_u32 rem_frames = rem_bytes / fb;
        if (rem_frames == 0U) { *out_eof = true; break; }
        rmj_u32 max_chunk = (rmj_u32)(sizeof(r->wav_raw) / fb);
        rmj_u32 want = frames - done;
        if (want > rem_frames) want = rem_frames;
        if (want > max_chunk) want = max_chunk;
        rmj_usize got_f = src_read(r->wav_raw, fb, want, &r->wav_src);
        if (got_f == 0U) { *out_eof = true; break; }
        r->wav_pos_bytes += (rmj_u32)got_f * fb;
        for (rmj_usize i = 0U; i < got_f * (rmj_usize)ch; ++i) {
            const rmj_u8* sp = r->wav_raw + i * bps;
            rmj_f32 s = 0.0f;
            if (r->wav_fmt_tag == 3U && r->wav_bits == 32U) {
                memcpy(&s, sp, 4U);
                if (!isfinite(s)) s = 0.0f;
            } else if (r->wav_bits == 8U) {
                s = ((rmj_f32)sp[0] - 128.0f) * (1.0f / 128.0f);
            } else if (r->wav_bits == 16U) {
                int16_t s16 = (int16_t)((rmj_u32)sp[0] | ((rmj_u32)sp[1] << 8U));
                s = (rmj_f32)s16 * (1.0f / 32768.0f);
            } else if (r->wav_bits == 24U) {
                int32_t s24 = (int32_t)((rmj_u32)sp[0] | ((rmj_u32)sp[1] << 8U) | ((rmj_u32)sp[2] << 16U));
                if (s24 & 0x00800000) s24 |= (int32_t)0xFF000000U;
                s = (rmj_f32)s24 * (1.0f / 8388608.0f);
            } else {
                int32_t s32 = (int32_t)((rmj_u32)sp[0] | ((rmj_u32)sp[1] << 8U) | ((rmj_u32)sp[2] << 16U) | ((rmj_u32)sp[3] << 24U));
                s = (rmj_f32)((rmj_f64)s32 / 2147483648.0);
            }
            out[(rmj_usize)done * (rmj_usize)ch + i] = s;
        }
        done += (rmj_u32)got_f;
    }
    if (r->wav_pos_bytes >= r->wav_data_bytes) *out_eof = true;
    return done;
}

static void wav_stream_seek0(void* ud) {
    rmj_audio_stream_reader* r = (rmj_audio_stream_reader*)ud;
    (void)src_seek(&r->wav_src, (int64_t)r->wav_data_off, SEEK_SET);
    r->wav_pos_bytes = 0U;
}

static rmj_u32 flac_stream_read(void* ud, rmj_f32* out, rmj_u32 frames, rmj_u32 ch, bool loop, bool* out_eof) {
    (void)loop;
    rmj_audio_stream_reader* r = (rmj_audio_stream_reader*)ud;
    flac_decoder* d = &r->flac;
    rmj_u32 done = 0U;
    while (done < frames) {
        if (d->frame_pos < d->frame_len) {
            rmj_u32 take = d->frame_len - d->frame_pos;
            if (take > frames - done) take = frames - done;
            flac_emit_samples(d, out + (rmj_usize)done * (rmj_usize)ch, take);
            done += take;
            continue;
        }
        /* Compact and refill sliding I/O buffer */
        if (d->io_pos > 0U && d->io_pos < d->io_len) {
            memmove(d->io_buf, d->io_buf + d->io_pos, d->io_len - d->io_pos);
            d->io_len -= d->io_pos;
            d->io_pos = 0U;
        } else if (d->io_pos >= d->io_len) {
            d->io_pos = 0U;
            d->io_len = 0U;
        }
        if (!d->io_eof && d->io_len < d->io_cap) {
            rmj_usize rd = src_read(d->io_buf + d->io_len, 1U, d->io_cap - d->io_len, &d->src);
            if (rd == 0U) d->io_eof = true;
            else d->io_len += rd;
        }
        if (d->io_len == 0U) { *out_eof = true; break; }
        rmj_usize consumed = 0U;
        rmj_result fr = flac_decode_frame_from_buf(d, d->io_buf, d->io_len, &consumed);
        if (!rmj_result_is_ok(fr) || consumed == 0U) { *out_eof = true; break; }
        d->io_pos += consumed;
    }
    return done;
}

static void flac_stream_seek0(void* ud) {
    rmj_audio_stream_reader* r = (rmj_audio_stream_reader*)ud;
    flac_decoder* d = &r->flac;
    (void)src_seek(&d->src, (int64_t)d->first_frame_off, SEEK_SET);
    d->io_pos = 0U; d->io_len = 0U; d->io_eof = false;
    d->frame_pos = 0U; d->frame_len = 0U;
}

static rmj_u32 ogg_stream_read(void* ud, rmj_f32* out, rmj_u32 frames, rmj_u32 ch, bool loop, bool* out_eof) {
    (void)loop;
    rmj_audio_stream_reader* r = (rmj_audio_stream_reader*)ud;
    rmj_u32 done = 0U;
    int sec = 0;
    int holes = 0;
    while (done < frames) {
        if (r->ogg_pos < r->ogg_len) {
            rmj_u32 take = r->ogg_len - r->ogg_pos;
            if (take > frames - done) take = frames - done;
            rmj_f32* dst = out + (rmj_usize)done * (rmj_usize)ch;
            for (rmj_u32 i = 0U; i < take; ++i) {
                for (rmj_u32 c = 0U; c < ch; ++c) {
                    rmj_f32 v = r->ogg_planar[c][r->ogg_pos + i];
                    dst[i * ch + c] = isfinite(v) ? v : 0.0f;
                }
            }
            r->ogg_pos += take;
            done += take;
            continue;
        }
        long got = g_ov.read_float(r->ogg_vf, &r->ogg_planar, 1024, &sec);
        if (got == -3) { /* OV_HOLE: benign page gap/corrupt packet skip */
            if (++holes > 64) { *out_eof = true; break; }
            continue;
        }
        if (got <= 0) { *out_eof = true; break; }
        holes = 0;
        rmj_vorbis_info* cur_vi = g_ov.info(r->ogg_vf, sec);
        if (!cur_vi || (rmj_u32)cur_vi->channels != ch || (rmj_u32)cur_vi->rate != r->sample_rate) {
            *out_eof = true;
            break;
        }
        r->ogg_pos = 0U;
        r->ogg_len = (rmj_u32)got;
    }
    return done;
}

static void ogg_stream_seek0(void* ud) {
    rmj_audio_stream_reader* r = (rmj_audio_stream_reader*)ud;
    if (r->ogg_open) (void)g_ov.pcm_seek(r->ogg_vf, 0);
    r->ogg_pos = 0U; r->ogg_len = 0U; r->ogg_planar = NULL;
}

static void free_reader_resources(rmj_audio_stream_reader* r) {
    if (!r) return;
    if (r->ogg_open) { (void)g_ov.clear(r->ogg_vf); r->ogg_open = false; }
    if (r->ogg_vf) rmj_free_aligned(r->alloc, r->ogg_vf, RMJ_OGG_VF_STORAGE_BYTES, RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    flac_dec_destroy(&r->flac);
    if (r->owned_fp) { fclose(r->owned_fp); r->owned_fp = NULL; }
    rmj_free_aligned(r->alloc, r, sizeof(*r), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
}

static rmj_u16 rd_u16(const rmj_u8* p) { return (rmj_u16)((rmj_u32)p[0] | ((rmj_u32)p[1] << 8U)); }
static rmj_u32 rd_u32(const rmj_u8* p) {
    return (rmj_u32)p[0] | ((rmj_u32)p[1] << 8U) | ((rmj_u32)p[2] << 16U) | ((rmj_u32)p[3] << 24U);
}

static rmj_result init_wav_stream(rmj_audio_stream_reader* r, audio_src src) {
    r->wav_src = src;
    rmj_u8 riff[12];
    if (src_read(riff, 1U, 12U, &r->wav_src) != 12U ||
        memcmp(riff, "RIFF", 4) != 0 || memcmp(riff + 8, "WAVE", 4) != 0) {
        return RMJ_ERR_CORRUPT_DATA;
    }
    bool have_fmt = false, have_data = false;
    while (!have_fmt || !have_data) {
        rmj_u8 ch_hdr[8];
        if (src_read(ch_hdr, 1U, 8U, &r->wav_src) != 8U) return RMJ_ERR_CORRUPT_DATA;
        rmj_u32 ch_sz = rd_u32(ch_hdr + 4U);
        if (memcmp(ch_hdr, "fmt ", 4) == 0 && ch_sz >= 16U) {
            rmj_u8 fb[16];
            if (src_read(fb, 1U, 16U, &r->wav_src) != 16U) return RMJ_ERR_CORRUPT_DATA;
            r->wav_fmt_tag = rd_u16(fb);
            r->channels = rd_u16(fb + 2U);
            r->sample_rate = rd_u32(fb + 4U);
            r->wav_bits = rd_u16(fb + 14U);
            have_fmt = true;
            rmj_u64 skip = (rmj_u64)(ch_sz - 16U) + (rmj_u64)(ch_sz & 1U);
            if (skip > (rmj_u64)INT64_MAX) return RMJ_ERR_CORRUPT_DATA;
            if (skip > 0ULL && src_seek(&r->wav_src, (int64_t)skip, SEEK_CUR) != 0) return RMJ_ERR_CORRUPT_DATA;
        } else if (memcmp(ch_hdr, "data", 4) == 0) {
            long pos = src_tell(&r->wav_src);
            if (pos < 0) return RMJ_ERR_IO;
            r->wav_data_off = (rmj_usize)pos;
            r->wav_data_bytes = ch_sz;
            have_data = true;
            if (!have_fmt) {
                rmj_u64 skip = (rmj_u64)ch_sz + (rmj_u64)(ch_sz & 1U);
                if (skip > (rmj_u64)INT64_MAX) return RMJ_ERR_CORRUPT_DATA;
                if (skip > 0ULL && src_seek(&r->wav_src, (int64_t)skip, SEEK_CUR) != 0) return RMJ_ERR_CORRUPT_DATA;
            }
        } else {
            rmj_u64 skip = (rmj_u64)ch_sz + (rmj_u64)(ch_sz & 1U);
            if (skip > (rmj_u64)INT64_MAX) return RMJ_ERR_CORRUPT_DATA;
            if (skip > 0ULL && src_seek(&r->wav_src, (int64_t)skip, SEEK_CUR) != 0) return RMJ_ERR_CORRUPT_DATA;
        }
    }
    if (!have_fmt || !have_data || (r->channels != 1U && r->channels != 2U) ||
        r->sample_rate < 8000U || r->sample_rate > 192000U || r->wav_data_bytes == 0U) {
        return RMJ_ERR_CORRUPT_DATA;
    }
    bool is_float = (r->wav_fmt_tag == 3U && r->wav_bits == 32U);
    bool is_pcm = (r->wav_fmt_tag == 1U && (r->wav_bits == 8U || r->wav_bits == 16U || r->wav_bits == 24U || r->wav_bits == 32U));
    if (!is_float && !is_pcm) return RMJ_ERR_UNSUPPORTED_VERSION;
    rmj_u32 frame_bytes = (rmj_u32)(r->wav_bits / 8U) * r->channels;
    if (frame_bytes == 0U || r->wav_data_bytes < frame_bytes) return RMJ_ERR_CORRUPT_DATA;
    if (src_seek(&r->wav_src, (int64_t)r->wav_data_off, SEEK_SET) != 0) return RMJ_ERR_IO;
    r->format = RMJ_AUDIO_FMT_WAV;
    return RMJ_OK;
}

static rmj_result stream_open_from_src(rmj_audio_engine* eng, const rmj_allocator* alloc,
                                        audio_src src, FILE* owned_fp, rmj_audio_format fmt,
                                        rmj_audio_stream_reader** out_reader, rmj_audio_clip_h* out_clip) {
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_audio_stream_reader* r = (rmj_audio_stream_reader*)rmj_alloc_aligned(
        a, sizeof(*r), _Alignof(rmj_audio_stream_reader), RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
    if (!r) { if (owned_fp) fclose(owned_fp); return RMJ_ERR_OUT_OF_MEMORY; }
    memset(r, 0, sizeof(*r));
    r->alloc = a;
    r->owned_fp = owned_fp;

    rmj_audio_stream_read_fn rfn = NULL;
    rmj_audio_stream_seek_zero_fn sfn = NULL;
    rmj_result res = RMJ_ERR_CORRUPT_DATA;

    if (fmt == RMJ_AUDIO_FMT_WAV) {
        res = init_wav_stream(r, src);
        rfn = wav_stream_read; sfn = wav_stream_seek0;
    } else if (fmt == RMJ_AUDIO_FMT_FLAC) {
        r->flac.alloc = a;
        r->flac.src = src;
        res = flac_parse_metadata(&r->flac);
        if (rmj_result_is_ok(res)) {
            /* Ensure sliding I/O buffer can hold a full max-size worst-case compressed FLAC frame */
            rmj_usize io_cap = (rmj_usize)r->flac.max_block * (rmj_usize)r->flac.channels * 6U + 4096U;
            if (io_cap < 65536U) io_cap = 65536U;
            if (io_cap > 2U * 1024U * 1024U) io_cap = 2U * 1024U * 1024U;
            r->flac.io_buf = (rmj_u8*)rmj_alloc_aligned(a, io_cap, 16U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
            if (!r->flac.io_buf) res = RMJ_ERR_OUT_OF_MEMORY;
            else {
                r->flac.io_cap = io_cap;
                r->format = RMJ_AUDIO_FMT_FLAC;
                r->sample_rate = r->flac.sample_rate;
                r->channels = r->flac.channels;
                rfn = flac_stream_read; sfn = flac_stream_seek0;
            }
        }
    } else if (fmt == RMJ_AUDIO_FMT_OGG) {
        if (!load_vorbisfile()) res = RMJ_ERR_CAPABILITY_MISSING;
        else {
            r->ogg_vf = (rmj_u8*)rmj_alloc_aligned(a, RMJ_OGG_VF_STORAGE_BYTES, 16U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_AUDIO);
            if (!r->ogg_vf) res = RMJ_ERR_OUT_OF_MEMORY;
            else {
                memset(r->ogg_vf, 0, RMJ_OGG_VF_STORAGE_BYTES);
                r->ogg_src = src;
                rmj_ov_callbacks cb = { src_read, src_seek, src_close_noop, src_tell };
                if (g_ov.open_callbacks(&r->ogg_src, r->ogg_vf, NULL, 0, cb) != 0) {
                    res = RMJ_ERR_CORRUPT_DATA;
                } else {
                    r->ogg_open = true;
                    rmj_vorbis_info* vi = g_ov.info(r->ogg_vf, -1);
                    if (!vi || (vi->channels != 1 && vi->channels != 2) || vi->rate < 8000L || vi->rate > 192000L) {
                        res = RMJ_ERR_UNSUPPORTED_VERSION;
                    } else {
                        r->format = RMJ_AUDIO_FMT_OGG;
                        r->sample_rate = (rmj_u32)vi->rate;
                        r->channels = (rmj_u32)vi->channels;
                        rfn = ogg_stream_read; sfn = ogg_stream_seek0;
                        res = RMJ_OK;
                    }
                }
            }
        }
    }

    if (!rmj_result_is_ok(res)) { free_reader_resources(r); return res; }

    rmj_audio_stream_desc sd = RMJ_DESC_INIT(rmj_audio_stream_desc);
    sd.sample_rate = r->sample_rate;
    sd.channels = r->channels;
    sd.read_fn = rfn;
    sd.seek_zero_fn = sfn;
    sd.user_data = r;
    res = rmj_audio_stream_create(eng, &sd, &r->clip);
    if (!rmj_result_is_ok(res)) { free_reader_resources(r); return res; }
    *out_reader = r;
    *out_clip = r->clip;
    return RMJ_OK;
}

rmj_result rmj_audio_stream_open_memory(rmj_audio_engine* eng, const rmj_allocator* alloc,
                                        const rmj_u8* bytes, rmj_usize size,
                                        rmj_audio_stream_reader** out_reader, rmj_audio_clip_h* out_clip) {
    if (!eng || !bytes || size < 12U || !out_reader || !out_clip) return RMJ_ERR_INVALID_ARG;
    *out_reader = NULL; *out_clip = RMJ_AUDIO_CLIP_INVALID;
    rmj_audio_format fmt = rmj_audio_probe_format(bytes, size);
    if (fmt == RMJ_AUDIO_FMT_UNKNOWN) return RMJ_ERR_CORRUPT_DATA;
    audio_src src = { .mem = bytes, .mem_size = size };
    return stream_open_from_src(eng, alloc, src, NULL, fmt, out_reader, out_clip);
}

rmj_result rmj_audio_stream_open_file(rmj_audio_engine* eng, const rmj_allocator* alloc,
                                      const char* filepath, rmj_audio_stream_reader** out_reader,
                                      rmj_audio_clip_h* out_clip) {
    if (!eng || !filepath || !filepath[0] || !out_reader || !out_clip) return RMJ_ERR_INVALID_ARG;
    *out_reader = NULL; *out_clip = RMJ_AUDIO_CLIP_INVALID;
    FILE* fp = fopen(filepath, "rb");
    if (!fp) return RMJ_ERR_NOT_FOUND;
    rmj_u8 hdr[12];
    rmj_usize got = fread(hdr, 1U, sizeof(hdr), fp);
    if (fseeko(fp, 0, SEEK_SET) != 0) { fclose(fp); return RMJ_ERR_IO; }
    rmj_audio_format fmt = rmj_audio_probe_format(hdr, got);
    if (fmt == RMJ_AUDIO_FMT_UNKNOWN) { fclose(fp); return RMJ_ERR_CORRUPT_DATA; }
    audio_src src = { .fp = fp };
    return stream_open_from_src(eng, alloc, src, fp, fmt, out_reader, out_clip);
}

rmj_result rmj_audio_stream_close(rmj_audio_engine* eng, rmj_audio_stream_reader* reader) {
    if (!eng || !reader) return RMJ_ERR_INVALID_ARG;
    rmj_result dr = rmj_audio_clip_destroy(eng, reader->clip);
    if (!rmj_result_is_ok(dr)) return dr;
    free_reader_resources(reader);
    return RMJ_OK;
}

rmj_audio_format rmj_audio_stream_get_format(const rmj_audio_stream_reader* r) {
    return r ? r->format : RMJ_AUDIO_FMT_UNKNOWN;
}
rmj_u32 rmj_audio_stream_get_sample_rate(const rmj_audio_stream_reader* r) {
    return r ? r->sample_rate : 0U;
}
rmj_u32 rmj_audio_stream_get_channels(const rmj_audio_stream_reader* r) {
    return r ? r->channels : 0U;
}
