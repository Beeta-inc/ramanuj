#ifndef RAMANUJ_SERIALIZE_CODEC_H
#define RAMANUJ_SERIALIZE_CODEC_H

#include "../core/alloc.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Versioned Little-Endian Binary Codec (architecture/10_asset_and_serialization.md).
 *
 * Container layout (16-byte header):
 *   [0..3]   magic (4 bytes ASCII)
 *   [4..7]   version (u32 LE)
 *   [8..11]  payload_size (u32 LE)
 *   [12..15] payload_crc32 (u32 LE, IEEE 802.3 CRC-32)
 *
 * Every read performs strict bounds checks, overflow checks, and CRC verification.
 * Truncated, oversized, corrupted, or unsupported-version streams fail explicitly.
 */

#define RMJ_BIN_HEADER_SIZE 16U

typedef struct rmj_bin_header {
    char magic[4];
    rmj_u32 version;
    rmj_u32 payload_size;
    rmj_u32 payload_crc32;
} rmj_bin_header;

typedef struct rmj_bin_writer {
    const rmj_allocator* alloc;
    rmj_u8* data;
    rmj_usize size;
    rmj_usize capacity;
    rmj_result error;
} rmj_bin_writer;

typedef struct rmj_bin_reader {
    const rmj_u8* data;
    rmj_usize size;
    rmj_usize cursor;
    rmj_result error;
} rmj_bin_reader;

RMJ_API rmj_u32 rmj_crc32(const void* data, rmj_usize size);

/* Writer lifecycle & explicit little-endian primitives */
RMJ_API rmj_result rmj_bin_writer_init(rmj_bin_writer* w, const rmj_allocator* alloc, rmj_usize initial_cap);
RMJ_API void       rmj_bin_writer_destroy(rmj_bin_writer* w);
RMJ_API rmj_result rmj_bin_writer_write_u8(rmj_bin_writer* w, rmj_u8 v);
RMJ_API rmj_result rmj_bin_writer_write_u16(rmj_bin_writer* w, rmj_u16 v);
RMJ_API rmj_result rmj_bin_writer_write_u32(rmj_bin_writer* w, rmj_u32 v);
RMJ_API rmj_result rmj_bin_writer_write_u64(rmj_bin_writer* w, rmj_u64 v);
RMJ_API rmj_result rmj_bin_writer_write_i32(rmj_bin_writer* w, rmj_i32 v);
RMJ_API rmj_result rmj_bin_writer_write_f32(rmj_bin_writer* w, rmj_f32 v);
RMJ_API rmj_result rmj_bin_writer_write_bytes(rmj_bin_writer* w, const void* bytes, rmj_usize count);
RMJ_API rmj_result rmj_bin_writer_write_str(rmj_bin_writer* w, const char* str);

/* Wrap payload bytes into a framed [header + payload] container (caller owns out_buf). */
RMJ_API rmj_result rmj_bin_pack_container(
    const rmj_allocator* alloc,
    const char magic[4],
    rmj_u32 version,
    const void* payload,
    rmj_usize payload_size,
    rmj_u8** out_buf,
    rmj_usize* out_size
);

/* Validate container magic, version range, exact bounds, and CRC-32; return reader over payload slice. */
RMJ_API rmj_result rmj_bin_open_container(
    const rmj_u8* buf,
    rmj_usize buf_size,
    const char expected_magic[4],
    rmj_u32 min_version,
    rmj_u32 max_version,
    rmj_bin_header* out_header,
    rmj_bin_reader* out_payload_reader
);

/* Bounds-checked little-endian reader primitives */
RMJ_API rmj_result rmj_bin_reader_read_u8(rmj_bin_reader* r, rmj_u8* out_v);
RMJ_API rmj_result rmj_bin_reader_read_u16(rmj_bin_reader* r, rmj_u16* out_v);
RMJ_API rmj_result rmj_bin_reader_read_u32(rmj_bin_reader* r, rmj_u32* out_v);
RMJ_API rmj_result rmj_bin_reader_read_u64(rmj_bin_reader* r, rmj_u64* out_v);
RMJ_API rmj_result rmj_bin_reader_read_i32(rmj_bin_reader* r, rmj_i32* out_v);
RMJ_API rmj_result rmj_bin_reader_read_f32(rmj_bin_reader* r, rmj_f32* out_v);
RMJ_API rmj_result rmj_bin_reader_read_bytes(rmj_bin_reader* r, void* out_bytes, rmj_usize count);
/* Reads length-prefixed string into caller buffer, enforcing NUL termination and max_cap. */
RMJ_API rmj_result rmj_bin_reader_read_str(rmj_bin_reader* r, char* out_str, rmj_usize max_cap);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_SERIALIZE_CODEC_H */
