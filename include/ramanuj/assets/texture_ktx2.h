#ifndef RAMANUJ_ASSETS_TEXTURE_KTX2_H
#define RAMANUJ_ASSETS_TEXTURE_KTX2_H

#include "assets.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Production Texture Formats, Mipmaps, Streaming & KTX2 Container Support (B1).
 *
 * Guarantees:
 *  - Pure C11, zero Vulkan/Qt/OS header leaks.
 *  - Zero mandatory external dependencies:
 *      * Uncompressed KTX2 (supercompressionScheme == 0) works out of the box
 *        for RGBA8, BC1, BC3, BC4, BC5, BC7, ASTC 4x4, and ETC2 RGBA8.
 *      * ZSTD-supercompressed KTX2 (scheme == 2) decompresses automatically when
 *        built with RMJ_HAVE_ZSTD (otherwise returns RMJ_ERR_CAPABILITY_MISSING).
 *      * BasisLZ / UASTC transcoding (scheme == 1 or BasisU DFD) is probed honestly
 *        and reports needs_basisu_transcode = true (transcode requires RMJ_HAVE_BASISU).
 *  - .rmjtex v2 extends v1 with explicit format, full mip chain offsets/sizes,
 *    and CRC-32 container integrity; rmj_tex_load_image() auto-migrates v1 -> v2.
 *  - Strict overflow-safe bounds checks block malformed/truncated/DoS inputs.
 */

#define RMJ_COOKED_TEX_VERSION_V2 2U
#define RMJ_TEX_MAX_MIPS          16U
#define RMJ_TEX_MAX_DIM           8192U
#define RMJ_KTX2_MAX_KVD_BYTES    (1024U * 1024U)
#define RMJ_KTX2_MAX_FILE_BYTES   (128U * 1024U * 1024U)

typedef enum rmj_tex_format {
    RMJ_TEX_FMT_UNKNOWN = 0,
    RMJ_TEX_FMT_RGBA8_UNORM,
    RMJ_TEX_FMT_RGBA8_SRGB,
    RMJ_TEX_FMT_BC1_UNORM,       /* DXT1 RGBA1  (4x4, 8B/block) */
    RMJ_TEX_FMT_BC1_SRGB,
    RMJ_TEX_FMT_BC3_UNORM,       /* DXT5 RGBA   (4x4, 16B/block) */
    RMJ_TEX_FMT_BC3_SRGB,
    RMJ_TEX_FMT_BC4_UNORM,       /* RGTC1 R     (4x4, 8B/block) */
    RMJ_TEX_FMT_BC5_UNORM,       /* RGTC2 RG    (4x4, 16B/block, normals) */
    RMJ_TEX_FMT_BC7_UNORM,       /* BPTC RGBA   (4x4, 16B/block) */
    RMJ_TEX_FMT_BC7_SRGB,
    RMJ_TEX_FMT_ASTC_4X4_UNORM,  /* ASTC 4x4    (4x4, 16B/block) */
    RMJ_TEX_FMT_ASTC_4X4_SRGB,
    RMJ_TEX_FMT_ETC2_RGBA8_UNORM,/* ETC2 RGBA8  (4x4, 16B/block) */
    RMJ_TEX_FMT_ETC2_RGBA8_SRGB,
    /* Append-only: serialized directly in .rmjtex v2 headers. */
    RMJ_TEX_FMT_BC1_RGB_UNORM,   /* DXT1 RGB    (4x4, 8B/block, no alpha punchthrough) */
    RMJ_TEX_FMT_BC1_RGB_SRGB
} rmj_tex_format;

typedef enum rmj_ktx2_supercomp {
    RMJ_KTX2_SC_NONE    = 0,
    RMJ_KTX2_SC_BASISLZ = 1,
    RMJ_KTX2_SC_ZSTD    = 2,
    RMJ_KTX2_SC_ZLIB    = 3
} rmj_ktx2_supercomp;

typedef struct rmj_tex_mip_level {
    rmj_u32 width;
    rmj_u32 height;
    rmj_u64 data_offset; /* Byte offset inside rmj_tex_image::data */
    rmj_u64 data_size;   /* Byte length of this mip level */
} rmj_tex_mip_level;

typedef struct rmj_tex_image {
    rmj_tex_format    format;
    rmj_u32           width;
    rmj_u32           height;
    rmj_u32           mip_count;
    rmj_tex_mip_level mips[RMJ_TEX_MAX_MIPS];
    rmj_u8*           data;      /* Caller-owned contiguous buffer for all mips */
    rmj_usize         data_size;
} rmj_tex_image;

typedef struct rmj_ktx2_info {
    rmj_u32        vk_format;
    rmj_tex_format mapped_format;
    rmj_u32        width;
    rmj_u32        height;
    rmj_u32        depth;
    rmj_u32        layer_count;
    rmj_u32        face_count;
    rmj_u32        level_count;
    rmj_u32        supercompression; /* rmj_ktx2_supercomp */
    bool           needs_basisu_transcode;
    bool           has_zstd_support;
    bool           has_zlib_support;
    bool           has_basisu_support;
    rmj_u32        kvd_byte_length;
} rmj_ktx2_info;

/* ---- Format Helpers ---- */
RMJ_API bool      rmj_tex_format_is_block_compressed(rmj_tex_format fmt);
RMJ_API bool      rmj_tex_format_is_srgb(rmj_tex_format fmt);
RMJ_API rmj_u32   rmj_tex_format_block_bytes(rmj_tex_format fmt);
RMJ_API rmj_u32   rmj_tex_format_to_vk(rmj_tex_format fmt);
RMJ_API rmj_tex_format rmj_tex_format_from_vk(rmj_u32 vk_format);
RMJ_API rmj_usize rmj_tex_mip_size_bytes(rmj_tex_format fmt, rmj_u32 width, rmj_u32 height);
RMJ_API rmj_u32   rmj_tex_calc_mip_count(rmj_u32 width, rmj_u32 height);

/* ---- Mipmapped / Compressed Image Lifecycle & .rmjtex v2 Codec ---- */
RMJ_API void       rmj_tex_image_destroy(rmj_tex_image* img, const rmj_allocator* alloc);
RMJ_API rmj_result rmj_tex_generate_mips_rgba8(const rmj_allocator* alloc,
                                               const rmj_texture_payload* src,
                                               rmj_tex_image* out_img);
/*
 * Offline pure-C11 block encoder for RGBA8 mip chains -> BC1/BC3/BC4/BC5/BC7 (Mode 6).
 * Returns RMJ_ERR_CAPABILITY_MISSING for ASTC/ETC2 (requires external encoder).
 */
RMJ_API rmj_result rmj_tex_encode_rgba8(const rmj_allocator* alloc,
                                        const rmj_tex_image* src_rgba8,
                                        rmj_tex_format target_fmt,
                                        rmj_tex_image* out_img);
RMJ_API rmj_result rmj_tex_cook_image(const rmj_tex_image* img,
                                      const rmj_allocator* alloc,
                                      rmj_u8** out_buf,
                                      rmj_usize* out_size);
RMJ_API rmj_result rmj_tex_load_image(const rmj_u8* buf,
                                      rmj_usize buf_size,
                                      const rmj_allocator* alloc,
                                      rmj_tex_image* out_img);

/* Streaming LOD selection: returns first mip index with max(w, h) <= max_dim. */
RMJ_API rmj_u32    rmj_tex_select_base_mip(const rmj_tex_image* img, rmj_u32 max_dim);
RMJ_API rmj_result rmj_tex_extract_mip_tail(const rmj_allocator* alloc,
                                            const rmj_tex_image* src,
                                            rmj_u32 start_mip,
                                            rmj_tex_image* out_tail);

/* ---- KTX2 v2.0 Container Probe, Parse & Write ---- */
RMJ_API rmj_result rmj_ktx2_probe_memory(const rmj_u8* data,
                                         rmj_usize size,
                                         rmj_ktx2_info* out_info);
RMJ_API rmj_result rmj_ktx2_parse_memory(const rmj_u8* data,
                                         rmj_usize size,
                                         const rmj_allocator* alloc,
                                         rmj_tex_image* out_img,
                                         rmj_ktx2_info* out_info);
RMJ_API rmj_result rmj_ktx2_parse_file(const char* filepath,
                                       const rmj_allocator* alloc,
                                       rmj_tex_image* out_img,
                                       rmj_ktx2_info* out_info);
/* Serializes a 2D single-layer, single-face uncompressed KTX2 v2.0 file (optionally ZSTD-compressed). */
RMJ_API rmj_result rmj_ktx2_write_memory(const rmj_allocator* alloc,
                                         const rmj_tex_image* img,
                                         bool use_zstd,
                                         rmj_u8** out_buf,
                                         rmj_usize* out_size);
/* Extended serializer supporting RMJ_KTX2_SC_NONE, RMJ_KTX2_SC_ZSTD, or RMJ_KTX2_SC_ZLIB. */
RMJ_API rmj_result rmj_ktx2_write_memory_ex(const rmj_allocator* alloc,
                                            const rmj_tex_image* img,
                                            rmj_ktx2_supercomp sc,
                                            rmj_u8** out_buf,
                                            rmj_usize* out_size);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_ASSETS_TEXTURE_KTX2_H */
