#include "ramanuj/assets/asset_db.h"
#include "ramanuj/assets/texture_ktx2.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/serialize/codec.h"

#include <fcntl.h>
#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

static void wr_u32_le(rmj_u8* p, rmj_u32 v) {
    p[0] = (rmj_u8)(v & 0xFFU);
    p[1] = (rmj_u8)((v >> 8U) & 0xFFU);
    p[2] = (rmj_u8)((v >> 16U) & 0xFFU);
    p[3] = (rmj_u8)((v >> 24U) & 0xFFU);
}

static void wr_u64_le(rmj_u8* p, rmj_u64 v) {
    wr_u32_le(p, (rmj_u32)(v & 0xFFFFFFFFULL));
    wr_u32_le(p + 4U, (rmj_u32)(v >> 32U));
}

static void make_temp_dir(char out_dir[256], const char* tag) {
    (void)snprintf(out_dir, 256U, "/tmp/rmj_b1_%.32s_XXXXXX", tag);
    char* res = mkdtemp(out_dir);
    if (!res) out_dir[0] = '\0';
}

static bool rm_tree_visit(const rmj_dir_entry* e, void* ud);
static void rm_tree(const char* path) {
    if (!path || !path[0]) return;
    (void)rmj_platform_list_dir(path, rm_tree_visit, (void*)(uintptr_t)path);
    (void)rmdir(path);
}
static bool rm_tree_visit(const rmj_dir_entry* e, void* ud) {
    const char* parent = (const char*)ud;
    char child[512];
    int n = snprintf(child, sizeof(child), "%s/%s", parent, e->name);
    if (n <= 0 || (rmj_usize)n >= sizeof(child)) return true;
    if (e->is_dir) rm_tree(child);
    else (void)unlink(child);
    return true;
}

static int test_tex_formats_and_mips(void) {
    /* Lock .rmjtex v2 enum wire stability (BC1_RGB must remain appended at end). */
    ASSERT_TRUE((rmj_u32)RMJ_TEX_FMT_RGBA8_UNORM == 1U);
    ASSERT_TRUE((rmj_u32)RMJ_TEX_FMT_BC1_SRGB == 4U);
    ASSERT_TRUE((rmj_u32)RMJ_TEX_FMT_BC3_UNORM == 5U);
    ASSERT_TRUE((rmj_u32)RMJ_TEX_FMT_BC5_UNORM == 8U);
    ASSERT_TRUE((rmj_u32)RMJ_TEX_FMT_BC7_UNORM == 9U);
    ASSERT_TRUE((rmj_u32)RMJ_TEX_FMT_ETC2_RGBA8_SRGB == 14U);
    ASSERT_TRUE((rmj_u32)RMJ_TEX_FMT_BC1_RGB_UNORM == 15U);
    ASSERT_TRUE((rmj_u32)RMJ_TEX_FMT_BC1_RGB_SRGB == 16U);

    static const rmj_tex_format fmts[] = {
        RMJ_TEX_FMT_RGBA8_UNORM,
        RMJ_TEX_FMT_RGBA8_SRGB,
        RMJ_TEX_FMT_BC1_UNORM,
        RMJ_TEX_FMT_BC1_SRGB,
        RMJ_TEX_FMT_BC3_UNORM,
        RMJ_TEX_FMT_BC3_SRGB,
        RMJ_TEX_FMT_BC4_UNORM,
        RMJ_TEX_FMT_BC5_UNORM,
        RMJ_TEX_FMT_BC7_UNORM,
        RMJ_TEX_FMT_BC7_SRGB,
        RMJ_TEX_FMT_ASTC_4X4_UNORM,
        RMJ_TEX_FMT_ASTC_4X4_SRGB,
        RMJ_TEX_FMT_ETC2_RGBA8_UNORM,
        RMJ_TEX_FMT_ETC2_RGBA8_SRGB,
        RMJ_TEX_FMT_BC1_RGB_UNORM,
        RMJ_TEX_FMT_BC1_RGB_SRGB
    };
    for (rmj_usize i = 0U; i < RMJ_ARRAY_COUNT(fmts); ++i) {
        rmj_u32 vk = rmj_tex_format_to_vk(fmts[i]);
        ASSERT_TRUE(vk != 0U);
        ASSERT_TRUE(rmj_tex_format_from_vk(vk) == fmts[i]);
        ASSERT_TRUE(rmj_tex_format_block_bytes(fmts[i]) > 0U);
    }
    ASSERT_TRUE(!rmj_tex_format_is_block_compressed(RMJ_TEX_FMT_RGBA8_SRGB));
    ASSERT_TRUE(rmj_tex_format_is_block_compressed(RMJ_TEX_FMT_BC7_SRGB));
    ASSERT_TRUE(rmj_tex_format_is_block_compressed(RMJ_TEX_FMT_ASTC_4X4_UNORM));
    ASSERT_TRUE(rmj_tex_format_is_srgb(RMJ_TEX_FMT_BC7_SRGB));
    ASSERT_TRUE(!rmj_tex_format_is_srgb(RMJ_TEX_FMT_BC5_UNORM));
    ASSERT_TRUE(rmj_tex_format_block_bytes(RMJ_TEX_FMT_BC1_UNORM) == 8U);
    ASSERT_TRUE(rmj_tex_format_block_bytes(RMJ_TEX_FMT_BC4_UNORM) == 8U);
    ASSERT_TRUE(rmj_tex_format_block_bytes(RMJ_TEX_FMT_BC7_UNORM) == 16U);
    ASSERT_TRUE(rmj_tex_format_block_bytes(RMJ_TEX_FMT_ASTC_4X4_UNORM) == 16U);

    /* NPOT block-compressed mip sizes: 5x3 -> 2x1 blocks */
    ASSERT_TRUE(rmj_tex_mip_size_bytes(RMJ_TEX_FMT_BC1_UNORM, 5U, 3U) == 16U);
    ASSERT_TRUE(rmj_tex_mip_size_bytes(RMJ_TEX_FMT_BC7_SRGB, 5U, 3U) == 32U);
    ASSERT_TRUE(rmj_tex_mip_size_bytes(RMJ_TEX_FMT_RGBA8_UNORM, 5U, 3U) == 60U);
    ASSERT_TRUE(rmj_tex_calc_mip_count(16U, 8U) == 5U);
    ASSERT_TRUE(rmj_tex_calc_mip_count(5U, 3U) == 3U);
    ASSERT_TRUE(rmj_tex_calc_mip_count(1U, 1U) == 1U);

    /* Gamma-aware sRGB mip generation: 4x4 checkerboard of (255,0,0,255) and (0,0,0,255) */
    rmj_u8 px[4U * 4U * 4U];
    for (rmj_u32 y = 0U; y < 4U; ++y) {
        for (rmj_u32 x = 0U; x < 4U; ++x) {
            rmj_u8* p = px + (y * 4U + x) * 4U;
            bool hi = ((x + y) & 1U) == 0U;
            p[0] = hi ? 255U : 0U;
            p[1] = 0U;
            p[2] = 0U;
            p[3] = 255U;
        }
    }
    rmj_texture_payload src_srgb = { .width = 4U, .height = 4U, .is_srgb = true, .pixels = px };
    rmj_tex_image srgb_img;
    ASSERT_TRUE(rmj_result_is_ok(rmj_tex_generate_mips_rgba8(NULL, &src_srgb, &srgb_img)));
    ASSERT_TRUE(srgb_img.format == RMJ_TEX_FMT_RGBA8_SRGB);
    ASSERT_TRUE(srgb_img.mip_count == 3U);
    const rmj_u8* mip1_srgb = srgb_img.data + (rmj_usize)srgb_img.mips[1].data_offset;
    /* Linear average of 1.0 and 0.0 is 0.5 -> sRGB ~188 (not 128) */
    ASSERT_TRUE(mip1_srgb[0] >= 186U && mip1_srgb[0] <= 190U);
    ASSERT_TRUE(mip1_srgb[3] == 255U);

    /* Linear mip generation: average of 255 and 0 is 128 */
    rmj_texture_payload src_lin = { .width = 4U, .height = 4U, .is_srgb = false, .pixels = px };
    rmj_tex_image lin_img;
    ASSERT_TRUE(rmj_result_is_ok(rmj_tex_generate_mips_rgba8(NULL, &src_lin, &lin_img)));
    ASSERT_TRUE(lin_img.format == RMJ_TEX_FMT_RGBA8_UNORM);
    const rmj_u8* mip1_lin = lin_img.data + (rmj_usize)lin_img.mips[1].data_offset;
    ASSERT_TRUE(mip1_lin[0] >= 127U && mip1_lin[0] <= 128U);
    rmj_tex_image_destroy(&lin_img, NULL);

    /* .rmjtex v2 cook/load round-trip */
    rmj_u8* cooked_v2 = NULL;
    rmj_usize cooked_v2_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_tex_cook_image(&srgb_img, NULL, &cooked_v2, &cooked_v2_sz)));
    rmj_tex_image loaded_v2;
    ASSERT_TRUE(rmj_result_is_ok(rmj_tex_load_image(cooked_v2, cooked_v2_sz, NULL, &loaded_v2)));
    ASSERT_TRUE(loaded_v2.format == srgb_img.format);
    ASSERT_TRUE(loaded_v2.mip_count == srgb_img.mip_count);
    ASSERT_TRUE(loaded_v2.data_size == srgb_img.data_size);
    ASSERT_TRUE(memcmp(loaded_v2.data, srgb_img.data, srgb_img.data_size) == 0);
    rmj_tex_image_destroy(&loaded_v2, NULL);

    /* Reject corrupt CRC and truncated v2 buffer */
    cooked_v2[cooked_v2_sz - 1U] ^= 0x5AU;
    ASSERT_TRUE(rmj_tex_load_image(cooked_v2, cooked_v2_sz, NULL, &loaded_v2) == RMJ_ERR_CORRUPT_DATA);
    ASSERT_TRUE(rmj_tex_load_image(cooked_v2, cooked_v2_sz - 4U, NULL, &loaded_v2) == RMJ_ERR_CORRUPT_DATA);
    rmj_free_aligned(NULL, cooked_v2, cooked_v2_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);

    /* Reject mismatched mip[0] dimensions on cook */
    rmj_tex_image bad_img = srgb_img;
    bad_img.mips[0].width = 2U;
    ASSERT_TRUE(rmj_tex_cook_image(&bad_img, NULL, &cooked_v2, &cooked_v2_sz) == RMJ_ERR_INVALID_ARG);

    /* Auto-migrate .rmjtex v1 -> v2 */
    rmj_u8* cooked_v1 = NULL;
    rmj_usize cooked_v1_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_texture_cook_binary(&src_srgb, NULL, &cooked_v1, &cooked_v1_sz)));
    rmj_tex_image migrated;
    ASSERT_TRUE(rmj_result_is_ok(rmj_tex_load_image(cooked_v1, cooked_v1_sz, NULL, &migrated)));
    ASSERT_TRUE(migrated.format == RMJ_TEX_FMT_RGBA8_SRGB);
    ASSERT_TRUE(migrated.width == 4U && migrated.height == 4U && migrated.mip_count == 1U);
    ASSERT_TRUE(migrated.data_size == sizeof(px));
    ASSERT_TRUE(memcmp(migrated.data, px, sizeof(px)) == 0);
    rmj_tex_image_destroy(&migrated, NULL);
    rmj_free_aligned(NULL, cooked_v1, cooked_v1_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);

    /* Streaming LOD selection & mip-tail extraction */
    rmj_u32 base = rmj_tex_select_base_mip(&srgb_img, 2U);
    ASSERT_TRUE(base == 1U);
    ASSERT_TRUE(rmj_tex_select_base_mip(&srgb_img, 1U) == 2U);
    rmj_tex_image tail;
    ASSERT_TRUE(rmj_result_is_ok(rmj_tex_extract_mip_tail(NULL, &srgb_img, base, &tail)));
    ASSERT_TRUE(tail.mip_count == 2U && tail.width == 2U && tail.height == 2U);
    ASSERT_TRUE(memcmp(tail.data, srgb_img.data + (rmj_usize)srgb_img.mips[1].data_offset,
                       (rmj_usize)tail.mips[0].data_size) == 0);
    rmj_tex_image_destroy(&tail, NULL);

    rmj_tex_image_destroy(&srgb_img, NULL);
    return 0;
}

static int test_ktx2_containers(void) {
    /* Synthetic 8x8 BC7 SRGB texture with 2 mip levels (8x8 = 64B, 4x4 = 16B) */
    rmj_u8 bc7_data[80];
    for (rmj_usize i = 0U; i < sizeof(bc7_data); ++i) bc7_data[i] = (rmj_u8)(i * 3U + 11U);
    rmj_tex_image src;
    memset(&src, 0, sizeof(src));
    src.format = RMJ_TEX_FMT_BC7_SRGB;
    src.width = 8U;
    src.height = 8U;
    src.mip_count = 2U;
    src.mips[0] = (rmj_tex_mip_level){ 8U, 8U, 0ULL, 64ULL };
    src.mips[1] = (rmj_tex_mip_level){ 4U, 4U, 64ULL, 16ULL };
    src.data = bc7_data;
    src.data_size = sizeof(bc7_data);

    /* Uncompressed KTX2 v2.0 write -> probe -> parse */
    rmj_u8* ktx_buf = NULL;
    rmj_usize ktx_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ktx2_write_memory(NULL, &src, false, &ktx_buf, &ktx_sz)));
    /* Verify mandatory Basic DFD block & 16-byte level alignment for BC7 */
    rmj_u32 dfd_off = (rmj_u32)ktx_buf[48] | ((rmj_u32)ktx_buf[49] << 8U) |
                      ((rmj_u32)ktx_buf[50] << 16U) | ((rmj_u32)ktx_buf[51] << 24U);
    rmj_u32 dfd_len = (rmj_u32)ktx_buf[52] | ((rmj_u32)ktx_buf[53] << 8U) |
                      ((rmj_u32)ktx_buf[54] << 16U) | ((rmj_u32)ktx_buf[55] << 24U);
    ASSERT_TRUE(dfd_off == 80U + 2U * 24U && dfd_len == 44U);
    ASSERT_TRUE(ktx_buf[dfd_off + 12U] == 134U); /* KHR_DF_MODEL_BC7 */
    rmj_u32 lvl0_off = (rmj_u32)ktx_buf[80] | ((rmj_u32)ktx_buf[81] << 8U) |
                       ((rmj_u32)ktx_buf[82] << 16U) | ((rmj_u32)ktx_buf[83] << 24U);
    rmj_u32 lvl1_off = (rmj_u32)ktx_buf[104] | ((rmj_u32)ktx_buf[105] << 8U) |
                       ((rmj_u32)ktx_buf[106] << 16U) | ((rmj_u32)ktx_buf[107] << 24U);
    ASSERT_TRUE((lvl0_off % 16U) == 0U && (lvl1_off % 16U) == 0U);
    rmj_ktx2_info info;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ktx2_probe_memory(ktx_buf, ktx_sz, &info)));
    ASSERT_TRUE(info.mapped_format == RMJ_TEX_FMT_BC7_SRGB);
    ASSERT_TRUE(info.width == 8U && info.height == 8U && info.level_count == 2U);
    ASSERT_TRUE(info.supercompression == RMJ_KTX2_SC_NONE);
    ASSERT_TRUE(!info.needs_basisu_transcode);

    rmj_tex_image parsed;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ktx2_parse_memory(ktx_buf, ktx_sz, NULL, &parsed, NULL)));
    ASSERT_TRUE(parsed.format == RMJ_TEX_FMT_BC7_SRGB && parsed.mip_count == 2U);
    ASSERT_TRUE(parsed.data_size == sizeof(bc7_data));
    ASSERT_TRUE(memcmp(parsed.data, bc7_data, sizeof(bc7_data)) == 0);
    rmj_tex_image_destroy(&parsed, NULL);

    /* Parse from file round-trip */
    char path[256];
    (void)snprintf(path, sizeof(path), "/tmp/rmj_b1_test_%llu.ktx2",
                   (unsigned long long)rmj_platform_time_ns());
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_write_file_atomic(path, ktx_buf, ktx_sz)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ktx2_parse_file(path, NULL, &parsed, &info)));
    ASSERT_TRUE(memcmp(parsed.data, bc7_data, sizeof(bc7_data)) == 0);
    rmj_tex_image_destroy(&parsed, NULL);
    (void)remove(path);

    /* Reject payload offset overlapping header/levelIndex */
    rmj_u8* bad_off = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ktx2_write_memory(NULL, &src, false, &bad_off, &ktx_sz)));
    wr_u64_le(bad_off + 80U, 16ULL);
    ASSERT_TRUE(rmj_ktx2_parse_memory(bad_off, ktx_sz, NULL, &parsed, NULL) == RMJ_ERR_CORRUPT_DATA);
    rmj_free_aligned(NULL, bad_off, ktx_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);

    /* Reject bad magic & truncated */
    ktx_buf[0] ^= 0xFFU;
    ASSERT_TRUE(rmj_ktx2_probe_memory(ktx_buf, ktx_sz, &info) == RMJ_ERR_CORRUPT_DATA);
    ASSERT_TRUE(rmj_ktx2_probe_memory(ktx_buf, 32U, &info) == RMJ_ERR_CORRUPT_DATA);
    rmj_free_aligned(NULL, ktx_buf, ktx_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);

    /* ASTC 4x4 UNORM round-trip */
    src.format = RMJ_TEX_FMT_ASTC_4X4_UNORM;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ktx2_write_memory(NULL, &src, false, &ktx_buf, &ktx_sz)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ktx2_parse_memory(ktx_buf, ktx_sz, NULL, &parsed, &info)));
    ASSERT_TRUE(info.mapped_format == RMJ_TEX_FMT_ASTC_4X4_UNORM);
    ASSERT_TRUE(memcmp(parsed.data, bc7_data, sizeof(bc7_data)) == 0);
    rmj_tex_image_destroy(&parsed, NULL);
    rmj_free_aligned(NULL, ktx_buf, ktx_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);

    /* ZSTD supercompression (optional) */
    src.format = RMJ_TEX_FMT_BC7_SRGB;
    rmj_result zr = rmj_ktx2_write_memory(NULL, &src, true, &ktx_buf, &ktx_sz);
#ifdef RMJ_HAVE_ZSTD
    ASSERT_TRUE(rmj_result_is_ok(zr));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ktx2_parse_memory(ktx_buf, ktx_sz, NULL, &parsed, &info)));
    ASSERT_TRUE(info.has_zstd_support);
    ASSERT_TRUE(info.supercompression == RMJ_KTX2_SC_ZSTD);
    ASSERT_TRUE(memcmp(parsed.data, bc7_data, sizeof(bc7_data)) == 0);
    rmj_tex_image_destroy(&parsed, NULL);
    rmj_free_aligned(NULL, ktx_buf, ktx_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
#else
    ASSERT_TRUE(zr == RMJ_ERR_CAPABILITY_MISSING);
#endif

    /* ZLIB supercompression (optional, scheme == 3) */
    rmj_result zlr = rmj_ktx2_write_memory_ex(NULL, &src, RMJ_KTX2_SC_ZLIB, &ktx_buf, &ktx_sz);
#ifdef RMJ_HAVE_ZLIB
    ASSERT_TRUE(rmj_result_is_ok(zlr));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ktx2_parse_memory(ktx_buf, ktx_sz, NULL, &parsed, &info)));
    ASSERT_TRUE(info.has_zlib_support);
    ASSERT_TRUE(info.supercompression == RMJ_KTX2_SC_ZLIB);
    ASSERT_TRUE(memcmp(parsed.data, bc7_data, sizeof(bc7_data)) == 0);
    rmj_tex_image_destroy(&parsed, NULL);
    rmj_free_aligned(NULL, ktx_buf, ktx_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
#else
    ASSERT_TRUE(zlr == RMJ_ERR_CAPABILITY_MISSING);
#endif

    /* BasisLZ probe honesty (scheme == 1, vkFormat == 0) */
    static const rmj_u8 ktx2_id[12] = {
        0xABU, 0x4BU, 0x54U, 0x58U, 0x20U, 0x32U,
        0x30U, 0xBBU, 0x0DU, 0x0AU, 0x1AU, 0x0AU
    };
    rmj_u8 basis_hdr[104];
    memset(basis_hdr, 0, sizeof(basis_hdr));
    memcpy(basis_hdr, ktx2_id, sizeof(ktx2_id));
    wr_u32_le(basis_hdr + 12U, 0U); /* vkFormat = UNDEFINED */
    wr_u32_le(basis_hdr + 16U, 1U); /* typeSize = 1 per KTX2 v2.0 spec */
    wr_u32_le(basis_hdr + 20U, 4U);
    wr_u32_le(basis_hdr + 24U, 4U);
    wr_u32_le(basis_hdr + 36U, 1U);
    wr_u32_le(basis_hdr + 40U, 1U);
    wr_u32_le(basis_hdr + 44U, RMJ_KTX2_SC_BASISLZ);
    ASSERT_TRUE(rmj_result_is_ok(rmj_ktx2_probe_memory(basis_hdr, sizeof(basis_hdr), &info)));
    ASSERT_TRUE(info.needs_basisu_transcode);
    ASSERT_TRUE(rmj_ktx2_parse_memory(basis_hdr, sizeof(basis_hdr), NULL, &parsed, NULL) ==
                RMJ_ERR_CAPABILITY_MISSING);
    return 0;
}

static int test_ddc_cache(void) {
    char dir[256];
    make_temp_dir(dir, "ddc");

    rmj_ddc_key k1 = rmj_ddc_compute_key(101ULL, 1U, RMJ_TEX_FMT_BC7_SRGB, 7ULL);
    rmj_ddc_key k2 = rmj_ddc_compute_key(102ULL, 1U, RMJ_TEX_FMT_BC7_SRGB, 7ULL);
    rmj_ddc_key k3 = rmj_ddc_compute_key(101ULL, 2U, RMJ_TEX_FMT_BC7_SRGB, 7ULL);
    ASSERT_TRUE(k1.hash != 0ULL && k1.hash != k2.hash && k1.hash != k3.hash);

    /* Budget fits 2 packed entries (16B header + 32B payload = 48B each -> max_bytes = 100) */
    rmj_ddc_desc dd = RMJ_DESC_INIT(rmj_ddc_desc);
    dd.cache_dir = dir;
    dd.max_bytes = 100ULL;
    rmj_ddc* ddc = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ddc_create(&dd, &ddc)));

    rmj_u8 p1[32], p2[32], p3[32], big[128];
    memset(p1, 0x11, sizeof(p1));
    memset(p2, 0x22, sizeof(p2));
    memset(p3, 0x33, sizeof(p3));
    memset(big, 0x44, sizeof(big));

    ASSERT_TRUE(rmj_result_is_ok(rmj_ddc_put(ddc, k1, p1, sizeof(p1))));
    rmj_platform_sleep_ms(2U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_ddc_put(ddc, k2, p2, sizeof(p2))));
    ASSERT_TRUE(rmj_ddc_contains(ddc, k1));
    ASSERT_TRUE(rmj_ddc_contains(ddc, k2));

    /* Oversized entry fails cleanly without evicting k1 or k2 */
    ASSERT_TRUE(rmj_ddc_put(ddc, k3, big, sizeof(big)) == RMJ_ERR_CAPACITY);
    rmj_u8* got = NULL;
    rmj_usize got_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ddc_get(ddc, k1, &got, &got_sz)));
    ASSERT_TRUE(got_sz == sizeof(p1) && memcmp(got, p1, sizeof(p1)) == 0);
    rmj_ddc_free_buffer(ddc, got, got_sz);

    /* Putting k3 evicts oldest (k2 since k1 was just touched) */
    rmj_platform_sleep_ms(2U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_ddc_put(ddc, k3, p3, sizeof(p3))));
    ASSERT_TRUE(rmj_ddc_contains(ddc, k1));
    ASSERT_TRUE(!rmj_ddc_contains(ddc, k2));
    ASSERT_TRUE(rmj_ddc_contains(ddc, k3));

    /* Corrupt k3 file on disk -> CRC detection */
    char f3[512], bdir[280];
    (void)snprintf(bdir, sizeof(bdir), "%s/%02x", dir, (unsigned)(k3.hash & 0xFFU));
    (void)snprintf(f3, sizeof(f3), "%s/%016llx.rmjddc", bdir, (unsigned long long)k3.hash);
    rmj_u8 bad[24];
    memset(bad, 0xAA, sizeof(bad));
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_write_file_atomic(f3, bad, sizeof(bad))));
    ASSERT_TRUE(rmj_ddc_get(ddc, k3, &got, &got_sz) == RMJ_ERR_CORRUPT_DATA);

    rmj_ddc_stats st;
    rmj_ddc_get_stats(ddc, &st);
    ASSERT_TRUE(st.corrupt_entries == 1ULL);
    ASSERT_TRUE(st.puts == 3ULL);
    ASSERT_TRUE(st.hits >= 2ULL);

    ASSERT_TRUE(rmj_result_is_ok(rmj_ddc_remove(ddc, k1)));
    /* k3 was already removed & untracked when rmj_ddc_get detected corruption */
    ASSERT_TRUE(rmj_ddc_remove(ddc, k3) == RMJ_ERR_NOT_FOUND);
    rmj_ddc_destroy(ddc);

    /* Cleanup bucket dirs and root temp dir */
    char bd1[512], bd2[512];
    (void)snprintf(bd1, sizeof(bd1), "%s/%02x", dir, (unsigned)(k1.hash & 0xFFU));
    (void)snprintf(bd2, sizeof(bd2), "%s/%02x", dir, (unsigned)(k2.hash & 0xFFU));
    (void)remove(bdir);
    (void)remove(bd1);
    (void)remove(bd2);
    (void)remove(dir);
    return 0;
}

static int test_asset_db(void) {
    rmj_asset_db_desc desc = RMJ_DESC_INIT(rmj_asset_db_desc);
    desc.max_records = 16U;
    rmj_asset_db* db = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_db_create(&desc, &db)));

    rmj_asset_id id_scene = { 10ULL };
    rmj_asset_id id_mat   = { 20ULL };
    rmj_asset_id id_tex   = { 30ULL };

    rmj_asset_db_record_desc rscene = {
        .id = id_scene, .type = RMJ_ASSET_MESH, .logical_key = "hero/mesh",
        .source_path = "hero.glb", .source_hash = 0xAAA1ULL, .settings_hash = 1ULL, .cook_version = 2U,
        .provenance = { .license = "MIT", .author = "Artist", .origin = "Internal", .redistributable = true }
    };
    rmj_asset_db_record_desc rmat = {
        .id = id_mat, .type = RMJ_ASSET_MATERIAL, .logical_key = "hero/mat",
        .source_path = "hero.glb", .source_hash = 0xBBB2ULL, .settings_hash = 1ULL, .cook_version = 2U,
        .provenance = { .license = "CC-BY-4.0", .author = "Studio", .origin = "Scan", .redistributable = true }
    };
    rmj_asset_db_record_desc rtex = {
        .id = id_tex, .type = RMJ_ASSET_TEXTURE, .logical_key = "hero/albedo",
        .source_path = "albedo.png", .source_hash = 0xCCC3ULL, .settings_hash = 4ULL, .cook_version = 2U,
        .provenance = { .license = "Proprietary", .author = "Vendor", .origin = "Pack", .redistributable = false }
    };
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_db_upsert(db, &rscene)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_db_upsert(db, &rmat)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_db_upsert(db, &rtex)));
    ASSERT_TRUE(rmj_asset_db_count(db) == 3U);

    /* Dependencies & cycle rejection */
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_db_add_dependency(db, id_scene, id_mat)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_db_add_dependency(db, id_mat, id_tex)));
    ASSERT_TRUE(rmj_asset_db_add_dependency(db, id_tex, id_tex) == RMJ_ERR_INVALID_STATE);
    ASSERT_TRUE(rmj_asset_db_add_dependency(db, id_mat, id_scene) == RMJ_ERR_INVALID_STATE);
    ASSERT_TRUE(rmj_asset_db_add_dependency(db, id_tex, id_scene) == RMJ_ERR_INVALID_STATE);

    /* Reverse dependents & delete protection */
    rmj_asset_id deps[4];
    rmj_u32 dep_n = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_db_get_dependents(db, id_tex, deps, 4U, &dep_n)));
    ASSERT_TRUE(dep_n == 1U && deps[0].value == id_mat.value);
    ASSERT_TRUE(rmj_asset_db_get_dependents(db, id_tex, deps, 0U, &dep_n) == RMJ_ERR_CAPACITY);
    ASSERT_TRUE(rmj_asset_db_remove(db, id_tex) == RMJ_ERR_INVALID_STATE);

    /* Incremental reimport detection */
    ASSERT_TRUE(!rmj_asset_db_needs_reimport(db, id_tex, 0xCCC3ULL, 4ULL, 2U));
    ASSERT_TRUE(rmj_asset_db_needs_reimport(db, id_tex, 0xCCC4ULL, 4ULL, 2U));
    ASSERT_TRUE(rmj_asset_db_needs_reimport(db, id_tex, 0xCCC3ULL, 5ULL, 2U));
    ASSERT_TRUE(rmj_asset_db_needs_reimport(db, id_tex, 0xCCC3ULL, 4ULL, 3U));
    ASSERT_TRUE(rmj_asset_db_needs_reimport(db, (rmj_asset_id){ 999ULL }, 0ULL, 0ULL, 0U));

    /* Atomic save/load round-trip */
    char db_path[256];
    (void)snprintf(db_path, sizeof(db_path), "/tmp/rmj_b1_db_%llu.rmjdb",
                   (unsigned long long)rmj_platform_time_ns());
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_db_save_file(db, db_path)));

    rmj_asset_db* db2 = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_db_create(&desc, &db2)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_db_load_file(db2, db_path)));
    ASSERT_TRUE(rmj_asset_db_count(db2) == 3U);
    rmj_asset_db_record loaded;
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_db_get(db2, id_tex, &loaded)));
    ASSERT_TRUE(strcmp(loaded.provenance.license, "Proprietary") == 0);
    ASSERT_TRUE(!loaded.provenance.redistributable);

    /* Crafted 2-node cycle file must fail load and leave live db2 intact */
    rmj_bin_writer cw;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_init(&cw, NULL, 256U)));
    (void)rmj_bin_writer_write_u32(&cw, 2U);
    for (int i = 0; i < 2; ++i) {
        (void)rmj_bin_writer_write_u64(&cw, (i == 0) ? 1ULL : 2ULL);
        (void)rmj_bin_writer_write_u32(&cw, (rmj_u32)RMJ_ASSET_MESH);
        (void)rmj_bin_writer_write_str(&cw, (i == 0) ? "a" : "b");
        (void)rmj_bin_writer_write_str(&cw, "");
        (void)rmj_bin_writer_write_u64(&cw, 1ULL);
        (void)rmj_bin_writer_write_u64(&cw, 1ULL);
        (void)rmj_bin_writer_write_u32(&cw, 1U);
        (void)rmj_bin_writer_write_str(&cw, "");
        (void)rmj_bin_writer_write_str(&cw, "");
        (void)rmj_bin_writer_write_str(&cw, "");
        (void)rmj_bin_writer_write_u8(&cw, 1U);
        (void)rmj_bin_writer_write_u32(&cw, 1U);
        (void)rmj_bin_writer_write_u64(&cw, (i == 0) ? 2ULL : 1ULL);
    }
    rmj_u8* cyc_buf = NULL;
    rmj_usize cyc_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_pack_container(NULL, RMJ_ASSET_DB_MAGIC,
                                                        RMJ_ASSET_DB_VERSION,
                                                        cw.data, cw.size, &cyc_buf, &cyc_sz)));
    rmj_bin_writer_destroy(&cw);
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_write_file_atomic(db_path, cyc_buf, cyc_sz)));
    rmj_free_aligned(NULL, cyc_buf, cyc_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    ASSERT_TRUE(rmj_asset_db_load_file(db2, db_path) == RMJ_ERR_CORRUPT_DATA);
    ASSERT_TRUE(rmj_asset_db_count(db2) == 3U);

    (void)remove(db_path);
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_db_clear_dependencies(db, id_mat)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_db_remove(db, id_tex)));
    rmj_asset_db_destroy(db2);
    rmj_asset_db_destroy(db);
    return 0;
}

typedef struct import_ctx {
    _Atomic int ran_count;
    bool        should_fail;
    bool        wait_cancel;
} import_ctx;

static rmj_result sample_import_fn(void* user_data, const rmj_allocator* alloc,
                                   rmj_asset_cancel_fn is_cancelled, const void* cancel_ctx) {
    (void)alloc;
    import_ctx* ctx = (import_ctx*)user_data;
    if (ctx->wait_cancel) {
        for (int i = 0; i < 200; ++i) {
            if (is_cancelled && is_cancelled(cancel_ctx)) return RMJ_ERR_INVALID_STATE;
            rmj_platform_sleep_ms(1U);
        }
    }
    atomic_fetch_add_explicit(&ctx->ran_count, 1, memory_order_relaxed);
    if (ctx->should_fail) return RMJ_ERR_IO;
    return RMJ_OK;
}

static int test_bg_import_queue(void) {
    rmj_job_system_desc jd = RMJ_DESC_INIT(rmj_job_system_desc);
    jd.worker_count = 2U;
    rmj_job_system* jobs = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_system_create(&jd, &jobs)));

    rmj_asset_import_queue_desc qd = RMJ_DESC_INIT(rmj_asset_import_queue_desc);
    qd.jobs = jobs;
    qd.max_tasks = 16U;
    rmj_asset_import_queue* q = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_import_queue_create(&qd, &q)));

    /* Parallel batch of 8 succeeding tasks */
    import_ctx ok_ctx;
    atomic_init(&ok_ctx.ran_count, 0);
    ok_ctx.should_fail = false;
    ok_ctx.wait_cancel = false;

    rmj_asset_import_h handles[8];
    for (int i = 0; i < 8; ++i) {
        rmj_asset_import_task_desc td = { .logical_key = "tex", .fn = sample_import_fn, .user_data = &ok_ctx };
        ASSERT_TRUE(rmj_result_is_ok(rmj_asset_import_submit(q, &td, &handles[i])));
    }
    for (int i = 0; i < 8; ++i) {
        rmj_result tr = RMJ_ERR_IO;
        ASSERT_TRUE(rmj_result_is_ok(rmj_asset_import_wait(q, handles[i], &tr)));
        ASSERT_TRUE(rmj_result_is_ok(tr));
        rmj_asset_import_status st = RMJ_IMPORT_PENDING;
        ASSERT_TRUE(rmj_result_is_ok(rmj_asset_import_poll(q, handles[i], &st, &tr)));
        ASSERT_TRUE(st == RMJ_IMPORT_DONE && rmj_result_is_ok(tr));
        ASSERT_TRUE(rmj_result_is_ok(rmj_asset_import_release(q, handles[i])));
    }
    ASSERT_TRUE(atomic_load(&ok_ctx.ran_count) == 8);

    /* Failing task */
    import_ctx fail_ctx;
    atomic_init(&fail_ctx.ran_count, 0);
    fail_ctx.should_fail = true;
    fail_ctx.wait_cancel = false;
    rmj_asset_import_h hf = RMJ_ASSET_IMPORT_H_INVALID;
    rmj_asset_import_task_desc td_fail = { .logical_key = "bad", .fn = sample_import_fn, .user_data = &fail_ctx };
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_import_submit(q, &td_fail, &hf)));
    rmj_result fr = RMJ_OK;
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_import_wait(q, hf, &fr)));
    ASSERT_TRUE(fr == RMJ_ERR_IO);
    rmj_asset_import_status fst = RMJ_IMPORT_PENDING;
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_import_poll(q, hf, &fst, NULL)));
    ASSERT_TRUE(fst == RMJ_IMPORT_FAILED);
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_import_release(q, hf)));

    /* Cooperative cancel */
    import_ctx can_ctx;
    atomic_init(&can_ctx.ran_count, 0);
    can_ctx.should_fail = false;
    can_ctx.wait_cancel = true;
    rmj_asset_import_h hc = RMJ_ASSET_IMPORT_H_INVALID;
    rmj_asset_import_task_desc td_can = { .logical_key = "slow", .fn = sample_import_fn, .user_data = &can_ctx };
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_import_submit(q, &td_can, &hc)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_import_cancel(q, hc)));
    rmj_result cr = RMJ_OK;
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_import_wait(q, hc, &cr)));
    rmj_asset_import_status cst = RMJ_IMPORT_PENDING;
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_import_poll(q, hc, &cst, &cr)));
    ASSERT_TRUE(cst == RMJ_IMPORT_CANCELLED && !rmj_result_is_ok(cr));
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_import_release(q, hc)));

    /* Destroy queue while a slow task is active (tests safe cancel+drain) */
    rmj_asset_import_h hd = RMJ_ASSET_IMPORT_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_import_submit(q, &td_can, &hd)));
    rmj_asset_import_queue_destroy(q);
    rmj_job_system_destroy(jobs);
    return 0;
}

static void ref_decode_bc4(const rmj_u8 blk[8], rmj_u8 out[16]) {
    rmj_u8 e0 = blk[0], e1 = blk[1], pal[8];
    pal[0] = e0; pal[1] = e1;
    if (e0 > e1) {
        for (int k = 1; k <= 6; ++k) pal[k + 1] = (rmj_u8)(((7 - k) * (int)e0 + k * (int)e1) / 7);
    } else {
        for (int k = 1; k <= 4; ++k) pal[k + 1] = (rmj_u8)(((5 - k) * (int)e0 + k * (int)e1) / 5);
        pal[6] = 0U; pal[7] = 255U;
    }
    rmj_u64 bits = 0ULL;
    for (int b = 0; b < 6; ++b) bits |= ((rmj_u64)blk[2 + b]) << (rmj_u64)(8 * b);
    for (int i = 0; i < 16; ++i) out[i] = pal[(bits >> (rmj_u64)(3 * i)) & 7ULL];
}

static void ref_decode_bc1(const rmj_u8 blk[8], rmj_u8 out_rgba[64]) {
    rmj_u16 c0 = (rmj_u16)((rmj_u16)blk[0] | ((rmj_u16)blk[1] << 8U));
    rmj_u16 c1 = (rmj_u16)((rmj_u16)blk[2] | ((rmj_u16)blk[3] << 8U));
    rmj_u8 pal[4][4];
    rmj_u16 cs[2] = { c0, c1 };
    for (int k = 0; k < 2; ++k) {
        rmj_u32 r5 = (cs[k] >> 11U) & 0x1FU, g6 = (cs[k] >> 5U) & 0x3FU, b5 = cs[k] & 0x1FU;
        pal[k][0] = (rmj_u8)((r5 << 3U) | (r5 >> 2U));
        pal[k][1] = (rmj_u8)((g6 << 2U) | (g6 >> 4U));
        pal[k][2] = (rmj_u8)((b5 << 3U) | (b5 >> 2U));
        pal[k][3] = 255U;
    }
    if (c0 > c1) {
        for (int c = 0; c < 3; ++c) {
            pal[2][c] = (rmj_u8)((2U * pal[0][c] + pal[1][c]) / 3U);
            pal[3][c] = (rmj_u8)((pal[0][c] + 2U * pal[1][c]) / 3U);
        }
        pal[2][3] = pal[3][3] = 255U;
    } else {
        for (int c = 0; c < 3; ++c) {
            pal[2][c] = (rmj_u8)((pal[0][c] + pal[1][c]) / 2U);
            pal[3][c] = 0U;
        }
        pal[2][3] = 255U;
        pal[3][3] = 0U;
    }
    rmj_u32 idx = (rmj_u32)blk[4] | ((rmj_u32)blk[5] << 8U) |
                  ((rmj_u32)blk[6] << 16U) | ((rmj_u32)blk[7] << 24U);
    for (int i = 0; i < 16; ++i) {
        rmj_u32 k = (idx >> (rmj_u32)(2 * i)) & 3U;
        memcpy(out_rgba + i * 4, pal[k], 4U);
    }
}

static rmj_u32 ref_read_bits(const rmj_u8 blk[16], int* io_pos, int nbits) {
    rmj_u32 v = 0U;
    for (int b = 0; b < nbits; ++b) {
        int p = (*io_pos)++;
        if ((blk[p >> 3] >> (p & 7)) & 1U) v |= (1U << b);
    }
    return v;
}

static int ref_decode_bc7_mode6(const rmj_u8 blk[16], rmj_u8 out_rgba[64]) {
    static const rmj_u32 W4[16] = {
        0U, 4U, 9U, 13U, 17U, 21U, 26U, 30U,
        34U, 38U, 43U, 47U, 51U, 55U, 60U, 64U
    };
    int pos = 0;
    if (ref_read_bits(blk, &pos, 7) != 0x40U) return 1;
    rmj_u32 e0[4], e1[4];
    for (int c = 0; c < 4; ++c) {
        e0[c] = ref_read_bits(blk, &pos, 7);
        e1[c] = ref_read_bits(blk, &pos, 7);
    }
    rmj_u32 p0 = ref_read_bits(blk, &pos, 1);
    rmj_u32 p1 = ref_read_bits(blk, &pos, 1);
    for (int c = 0; c < 4; ++c) {
        e0[c] = (e0[c] << 1U) | p0;
        e1[c] = (e1[c] << 1U) | p1;
    }
    rmj_u32 idx[16];
    idx[0] = ref_read_bits(blk, &pos, 3);
    if (idx[0] >= 8U) return 1;
    for (int i = 1; i < 16; ++i) idx[i] = ref_read_bits(blk, &pos, 4);
    if (pos != 128) return 1;
    for (int i = 0; i < 16; ++i) {
        rmj_u32 w = W4[idx[i]];
        for (int c = 0; c < 4; ++c) {
            out_rgba[i * 4 + c] = (rmj_u8)(((64U - w) * e0[c] + w * e1[c] + 32U) >> 6U);
        }
    }
    return 0;
}

static int test_bc_block_encoders(void) {
    /* 4x4 smooth RGBA gradient + explicit 0/255 alpha endpoints */
    rmj_u8 src_px[4U * 4U * 4U];
    for (int i = 0; i < 16; ++i) {
        src_px[i * 4 + 0] = (rmj_u8)(i * 16);
        src_px[i * 4 + 1] = (rmj_u8)(240 - i * 12);
        src_px[i * 4 + 2] = (rmj_u8)(20 + i * 10);
        src_px[i * 4 + 3] = (i == 0) ? 0U : (i == 15) ? 255U : (rmj_u8)(i * 15);
    }
    rmj_texture_payload tp = { .width = 4U, .height = 4U, .is_srgb = false, .pixels = src_px };
    rmj_tex_image rgba_img;
    ASSERT_TRUE(rmj_result_is_ok(rmj_tex_generate_mips_rgba8(NULL, &tp, &rgba_img)));

    /* BC4 (6-value + explicit 0/255 mode since pixel 0 == 0, interior 16..240) */
    rmj_tex_image enc;
    ASSERT_TRUE(rmj_result_is_ok(rmj_tex_encode_rgba8(NULL, &rgba_img, RMJ_TEX_FMT_BC4_UNORM, &enc)));
    ASSERT_TRUE(enc.mip_count == 3U && enc.mips[0].data_size == 8ULL);
    rmj_u8 d4[16];
    ref_decode_bc4(enc.data, d4);
    ASSERT_TRUE(d4[0] == 0U); /* explicit 0 endpoint preserved exactly */
    int max_err = 0;
    for (int i = 0; i < 16; ++i) {
        int e = (int)d4[i] - (int)src_px[i * 4 + 0];
        if (e < 0) e = -e;
        if (e > max_err) max_err = e;
    }
    /* Interior range 16..240 with 6 steps -> step ~44.8 -> max error <= 23 */
    ASSERT_TRUE(max_err <= 23);
    rmj_tex_image_destroy(&enc, NULL);

    /* BC5 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_tex_encode_rgba8(NULL, &rgba_img, RMJ_TEX_FMT_BC5_UNORM, &enc)));
    ASSERT_TRUE(enc.mips[0].data_size == 16ULL);
    rmj_u8 d5r[16], d5g[16];
    ref_decode_bc4(enc.data, d5r);
    ref_decode_bc4(enc.data + 8, d5g);
    for (int i = 0; i < 16; ++i) {
        int er = (int)d5r[i] - (int)src_px[i * 4 + 0]; if (er < 0) er = -er;
        int eg = (int)d5g[i] - (int)src_px[i * 4 + 1]; if (eg < 0) eg = -eg;
        /* G spans 60..240 in 8-value mode -> step ~25.7 -> max error <= 13 */
        ASSERT_TRUE(er <= 23 && eg <= 13);
    }
    rmj_tex_image_destroy(&enc, NULL);

    /* BC1 (1-bit cutout alpha on pixel 0) */
    ASSERT_TRUE(rmj_result_is_ok(rmj_tex_encode_rgba8(NULL, &rgba_img, RMJ_TEX_FMT_BC1_UNORM, &enc)));
    rmj_u8 d1[64];
    ref_decode_bc1(enc.data, d1);
    ASSERT_TRUE(d1[3] == 0U);
    for (int i = 1; i < 16; ++i) {
        if (src_px[i * 4 + 3] >= 128U) {
            ASSERT_TRUE(d1[i * 4 + 3] == 255U);
        }
    }
    rmj_tex_image_destroy(&enc, NULL);

    /* BC3 (smooth alpha + RGB) */
    ASSERT_TRUE(rmj_result_is_ok(rmj_tex_encode_rgba8(NULL, &rgba_img, RMJ_TEX_FMT_BC3_UNORM, &enc)));
    rmj_u8 d3a[16], d3rgb[64];
    ref_decode_bc4(enc.data, d3a);
    ref_decode_bc1(enc.data + 8, d3rgb);
    ASSERT_TRUE(d3a[0] == 0U && d3a[15] == 255U);
    for (int i = 0; i < 16; ++i) {
        int ea = (int)d3a[i] - (int)src_px[i * 4 + 3]; if (ea < 0) ea = -ea;
        /* Interior alpha 15..210 with 6 steps -> step 39 -> max error <= 20 */
        ASSERT_TRUE(ea <= 20);
    }
    rmj_tex_image_destroy(&enc, NULL);

    /* BC7 Mode 6 + KTX2 round-trip */
    ASSERT_TRUE(rmj_result_is_ok(rmj_tex_encode_rgba8(NULL, &rgba_img, RMJ_TEX_FMT_BC7_UNORM, &enc)));
    rmj_u8 d7[64];
    ASSERT_TRUE(ref_decode_bc7_mode6(enc.data, d7) == 0);
    int max_e7 = 0;
    double sq7 = 0.0;
    for (int i = 0; i < 64; ++i) {
        int e = (int)d7[i] - (int)src_px[i]; if (e < 0) e = -e;
        if (e > max_e7) max_e7 = e;
        sq7 += (double)(e * e);
    }
    double rmse7 = sqrt(sq7 / 64.0);
    if (max_e7 > 20 || rmse7 > 6.0) {
        fprintf(stderr, "BC7 err: max=%d rmse=%.2f\n", max_e7, rmse7);
        return 1;
    }

    rmj_u8* ktx_buf = NULL;
    rmj_usize ktx_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ktx2_write_memory_ex(NULL, &enc, RMJ_KTX2_SC_NONE, &ktx_buf, &ktx_sz)));
    rmj_tex_image parsed;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ktx2_parse_memory(ktx_buf, ktx_sz, NULL, &parsed, NULL)));
    ASSERT_TRUE(parsed.data_size == enc.data_size && memcmp(parsed.data, enc.data, enc.data_size) == 0);
    rmj_tex_image_destroy(&parsed, NULL);
    rmj_free_aligned(NULL, ktx_buf, ktx_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    rmj_tex_image_destroy(&enc, NULL);

    /* ASTC/ETC2 encoders honestly report missing external encoder */
    ASSERT_TRUE(rmj_tex_encode_rgba8(NULL, &rgba_img, RMJ_TEX_FMT_ASTC_4X4_UNORM, &enc) ==
                RMJ_ERR_CAPABILITY_MISSING);
    ASSERT_TRUE(rmj_tex_encode_rgba8(NULL, &rgba_img, RMJ_TEX_FMT_ETC2_RGBA8_SRGB, &enc) ==
                RMJ_ERR_CAPABILITY_MISSING);

    /* NPOT 5x3 check (2x1 blocks = 32B BC7 mip 0) */
    rmj_u8 npot[5U * 3U * 4U];
    memset(npot, 0x80, sizeof(npot));
    rmj_texture_payload ntp = { .width = 5U, .height = 3U, .is_srgb = true, .pixels = npot };
    rmj_tex_image nimg;
    ASSERT_TRUE(rmj_result_is_ok(rmj_tex_generate_mips_rgba8(NULL, &ntp, &nimg)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_tex_encode_rgba8(NULL, &nimg, RMJ_TEX_FMT_BC7_SRGB, &enc)));
    ASSERT_TRUE(enc.mips[0].data_size == 32ULL);
    rmj_tex_image_destroy(&enc, NULL);
    rmj_tex_image_destroy(&nimg, NULL);

    /* BC4 lossless {0, 128, 255} block */
    rmj_u8 tri_px[4U * 4U * 4U];
    memset(tri_px, 128, sizeof(tri_px));
    tri_px[0] = 0U; tri_px[4] = 255U;
    rmj_texture_payload tri_tp = { .width = 4U, .height = 4U, .is_srgb = false, .pixels = tri_px };
    rmj_tex_image tri_img, tri_enc;
    ASSERT_TRUE(rmj_result_is_ok(rmj_tex_generate_mips_rgba8(NULL, &tri_tp, &tri_img)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_tex_encode_rgba8(NULL, &tri_img, RMJ_TEX_FMT_BC4_UNORM, &tri_enc)));
    rmj_u8 tri_dec[16];
    ref_decode_bc4(tri_enc.data, tri_dec);
    for (int i = 0; i < 16; ++i) ASSERT_TRUE(tri_dec[i] == tri_px[i * 4]);
    rmj_tex_image_destroy(&tri_enc, NULL);
    rmj_tex_image_destroy(&tri_img, NULL);

    /* extract_mip_tail rejects mip_count > RMJ_TEX_MAX_MIPS and zero-size total */
    rmj_tex_image bad_tail = rgba_img;
    bad_tail.mip_count = RMJ_TEX_MAX_MIPS + 1U;
    rmj_tex_image out_tail;
    ASSERT_TRUE(rmj_tex_extract_mip_tail(NULL, &bad_tail, 0U, &out_tail) == RMJ_ERR_INVALID_ARG);
    rmj_tex_image zero_tail = rgba_img;
    zero_tail.mips[zero_tail.mip_count - 1U].data_size = 0ULL;
    ASSERT_TRUE(rmj_tex_extract_mip_tail(NULL, &zero_tail, zero_tail.mip_count - 1U, &out_tail) ==
                RMJ_ERR_CORRUPT_DATA);

    rmj_tex_image_destroy(&rgba_img, NULL);

    /* Distinct BC1_RGB_UNORM preserves VkFormat 131 and uses opaque 4-color mode */
    rmj_u8 rgb_px[16 * 4];
    for (int i = 0; i < 16; ++i) {
        rgb_px[i * 4 + 0] = (rmj_u8)(i * 16);
        rgb_px[i * 4 + 1] = 128U;
        rgb_px[i * 4 + 2] = 64U;
        rgb_px[i * 4 + 3] = 0U; /* alpha ignored in BC1_RGB */
    }
    rmj_tex_image rgb_img = { 0 }, rgb_enc = { 0 };
    rgb_img.format = RMJ_TEX_FMT_RGBA8_UNORM;
    rgb_img.width = 4U;
    rgb_img.height = 4U;
    rgb_img.mip_count = 1U;
    rgb_img.data = rgb_px;
    rgb_img.data_size = sizeof(rgb_px);
    rgb_img.mips[0].width = 4U;
    rgb_img.mips[0].height = 4U;
    rgb_img.mips[0].data_offset = 0U;
    rgb_img.mips[0].data_size = sizeof(rgb_px);
    ASSERT_TRUE(rmj_result_is_ok(rmj_tex_encode_rgba8(NULL, &rgb_img, RMJ_TEX_FMT_BC1_RGB_UNORM, &rgb_enc)));
    ASSERT_TRUE(rmj_tex_format_to_vk(rgb_enc.format) == 131U);
    ASSERT_TRUE(rmj_tex_format_from_vk(131U) == RMJ_TEX_FMT_BC1_RGB_UNORM);
    rmj_u16 c0 = (rmj_u16)rgb_enc.data[0] | ((rmj_u16)rgb_enc.data[1] << 8U);
    rmj_u16 c1 = (rmj_u16)rgb_enc.data[2] | ((rmj_u16)rgb_enc.data[3] << 8U);
    ASSERT_TRUE(c0 > c1); /* opaque 4-color block */
    rmj_u8* rmj_buf = NULL;
    rmj_usize rmj_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_tex_cook_image(&rgb_enc, NULL, &rmj_buf, &rmj_sz)));
    rmj_tex_image rgb_loaded = { 0 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_tex_load_image(rmj_buf, rmj_sz, NULL, &rgb_loaded)));
    ASSERT_TRUE(rgb_loaded.format == RMJ_TEX_FMT_BC1_RGB_UNORM &&
                rgb_loaded.data_size == rgb_enc.data_size &&
                memcmp(rgb_loaded.data, rgb_enc.data, rgb_enc.data_size) == 0);
    rmj_tex_image_destroy(&rgb_loaded, NULL);
    rmj_free_aligned(NULL, rmj_buf, rmj_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    rmj_u8* ktx_rgb = NULL;
    rmj_usize ktx_rgb_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ktx2_write_memory_ex(NULL, &rgb_enc, RMJ_KTX2_SC_NONE, &ktx_rgb, &ktx_rgb_sz)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ktx2_parse_memory(ktx_rgb, ktx_rgb_sz, NULL, &rgb_loaded, NULL)));
    ASSERT_TRUE(rgb_loaded.format == RMJ_TEX_FMT_BC1_RGB_UNORM &&
                rgb_loaded.data_size == rgb_enc.data_size &&
                memcmp(rgb_loaded.data, rgb_enc.data, rgb_enc.data_size) == 0);
    rmj_tex_image_destroy(&rgb_loaded, NULL);
    rmj_free_aligned(NULL, ktx_rgb, ktx_rgb_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    rmj_tex_image_destroy(&rgb_enc, NULL);

    /* BC1_RGB_SRGB round-trip & constant block with alpha=0 does not emit punchthrough index 3 */
    rmj_tex_image srgb_enc = { 0 };
    rgb_img.format = RMJ_TEX_FMT_RGBA8_SRGB;
    ASSERT_TRUE(rmj_result_is_ok(rmj_tex_encode_rgba8(NULL, &rgb_img, RMJ_TEX_FMT_BC1_RGB_SRGB, &srgb_enc)));
    ASSERT_TRUE(rmj_tex_format_to_vk(srgb_enc.format) == 132U);
    ASSERT_TRUE(rmj_tex_format_from_vk(132U) == RMJ_TEX_FMT_BC1_RGB_SRGB);
    rmj_tex_image_destroy(&srgb_enc, NULL);

    rmj_u8 const_px[16 * 4];
    for (int i = 0; i < 16; ++i) {
        const_px[i * 4 + 0] = 90U; const_px[i * 4 + 1] = 120U;
        const_px[i * 4 + 2] = 150U; const_px[i * 4 + 3] = 0U;
    }
    rgb_img.format = RMJ_TEX_FMT_RGBA8_UNORM;
    rgb_img.data = const_px;
    ASSERT_TRUE(rmj_result_is_ok(rmj_tex_encode_rgba8(NULL, &rgb_img, RMJ_TEX_FMT_BC1_RGB_UNORM, &rgb_enc)));
    rmj_u32 idx_bits = (rmj_u32)rgb_enc.data[4] | ((rmj_u32)rgb_enc.data[5] << 8U) |
                       ((rmj_u32)rgb_enc.data[6] << 16U) | ((rmj_u32)rgb_enc.data[7] << 24U);
    ASSERT_TRUE(idx_bits == 0U); /* all texels select c0, never punchthrough index 3 */
    rmj_tex_image_destroy(&rgb_enc, NULL);
    return 0;
}

static int set_file_mtime_sec(const char* path, time_t sec) {
    struct timespec ts[2];
    ts[0].tv_sec = sec; ts[0].tv_nsec = 0;
    ts[1].tv_sec = sec; ts[1].tv_nsec = 0;
    return utimensat(AT_FDCWD, path, ts, 0);
}

static int test_ddc_cross_session_lru(void) {
    char dir[256];
    make_temp_dir(dir, "xsession");
    ASSERT_TRUE(dir[0] != '\0');

    rmj_ddc_desc d = RMJ_DESC_INIT(rmj_ddc_desc);
    d.cache_dir = dir;
    d.max_bytes = 200ULL;
    rmj_ddc* ddc = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ddc_create(&d, &ddc)));
    rmj_ddc_key k1 = rmj_ddc_compute_key(1ULL, 1U, 1U, 0ULL);
    rmj_ddc_key k2 = rmj_ddc_compute_key(2ULL, 1U, 1U, 0ULL);
    rmj_u8 p1[64], p2[64];
    memset(p1, 0x11, sizeof(p1));
    memset(p2, 0x22, sizeof(p2));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ddc_put(ddc, k1, p1, sizeof(p1))));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ddc_put(ddc, k2, p2, sizeof(p2))));
    rmj_ddc_destroy(ddc);

    /* Ensure k1 is strictly older than k2, and drop an invalid uppercase/wrong-bucket stray file */
    char f1[512], f2[512], bad_dir[280], bad_file[320];
    snprintf(f1, sizeof(f1), "%s/%02x/%016llx.rmjddc", dir, (unsigned)(k1.hash & 0xFFU), (unsigned long long)k1.hash);
    snprintf(f2, sizeof(f2), "%s/%02x/%016llx.rmjddc", dir, (unsigned)(k2.hash & 0xFFU), (unsigned long long)k2.hash);
    ASSERT_TRUE(set_file_mtime_sec(f1, 1700000100) == 0);
    ASSERT_TRUE(set_file_mtime_sec(f2, 1700000200) == 0);
    snprintf(bad_dir, sizeof(bad_dir), "%s/00", dir);
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_mkdir_p(bad_dir)));
    snprintf(bad_file, sizeof(bad_file), "%s/00000000000000FF.rmjddc", bad_dir);
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_write_file_atomic(bad_file, "junk", 4U)));

    /* Reopen with tighter budget (100B): must ignore stray file, evict older k1, keep newer k2 */
    d.max_bytes = 100ULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ddc_create(&d, &ddc)));
    rmj_ddc_stats st;
    rmj_ddc_get_stats(ddc, &st);
    ASSERT_TRUE(st.entry_count == 1U && st.total_bytes_stored <= 100ULL);
    ASSERT_TRUE(rmj_ddc_contains(ddc, k2));
    ASSERT_TRUE(!rmj_ddc_contains(ddc, k1));
    rmj_ddc_destroy(ddc);
    rm_tree(dir);

    /* Overwriting oldest key k1 with a larger payload must never evict itself and exceed max_bytes */
    make_temp_dir(dir, "overwrite");
    ASSERT_TRUE(dir[0] != '\0');
    d.cache_dir = dir;
    d.max_bytes = 180ULL; /* header (24B) + 64B = 88B each; two entries = 176B <= 180B */
    ASSERT_TRUE(rmj_result_is_ok(rmj_ddc_create(&d, &ddc)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ddc_put(ddc, k1, p1, 64U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ddc_put(ddc, k2, p2, 64U)));
    rmj_u8 big[100];
    memset(big, 0x33, sizeof(big));
    /* Overwrite older k1 (88B) -> 124B: must evict k2 and end at 124B <= 180B (not 212B!) */
    ASSERT_TRUE(rmj_result_is_ok(rmj_ddc_put(ddc, k1, big, sizeof(big))));
    rmj_ddc_get_stats(ddc, &st);
    ASSERT_TRUE(st.total_bytes_stored <= 180ULL && st.entry_count == 1U);
    ASSERT_TRUE(rmj_ddc_contains(ddc, k1));
    ASSERT_TRUE(!rmj_ddc_contains(ddc, k2));

    /* Corrupt file & externally deleted file get untracked on rmj_ddc_get */
    snprintf(f1, sizeof(f1), "%s/%02x/%016llx.rmjddc", dir, (unsigned)(k1.hash & 0xFFU), (unsigned long long)k1.hash);
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_write_file_atomic(f1, "bad!", 4U)));
    rmj_u8* got = NULL;
    rmj_usize got_sz = 0U;
    ASSERT_TRUE(!rmj_result_is_ok(rmj_ddc_get(ddc, k1, &got, &got_sz)));
    rmj_ddc_get_stats(ddc, &st);
    ASSERT_TRUE(st.entry_count == 0U && st.total_bytes_stored == 0ULL && st.corrupt_entries == 1ULL);

    ASSERT_TRUE(rmj_result_is_ok(rmj_ddc_put(ddc, k2, p2, 64U)));
    snprintf(f2, sizeof(f2), "%s/%02x/%016llx.rmjddc", dir, (unsigned)(k2.hash & 0xFFU), (unsigned long long)k2.hash);
    ASSERT_TRUE(unlink(f2) == 0);
    ASSERT_TRUE(rmj_ddc_get(ddc, k2, &got, &got_sz) == RMJ_ERR_NOT_FOUND);
    rmj_ddc_get_stats(ddc, &st);
    ASSERT_TRUE(st.entry_count == 0U && st.total_bytes_stored == 0ULL);
    rmj_ddc_destroy(ddc);
    rm_tree(dir);

    /* >2048 scan eviction order: strictly older file in later bucket must not evict newer entries */
    make_temp_dir(dir, "scan2k");
    ASSERT_TRUE(dir[0] != '\0');
    rmj_ddc_key k_old = { 0x00000000000001FFULL }; /* bucket ff (visited after 00..fe) */
    snprintf(bad_dir, sizeof(bad_dir), "%s/00", dir);
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_mkdir_p(bad_dir)));
    for (rmj_u32 i = 0U; i < 2048U; ++i) {
        rmj_u64 kh = ((rmj_u64)(i + 1U) << 8U); /* bucket 00 */
        char fp[320];
        snprintf(fp, sizeof(fp), "%s/%016llx.rmjddc", bad_dir, (unsigned long long)kh);
        rmj_u8* packed = NULL; rmj_usize psz = 0U;
        ASSERT_TRUE(rmj_result_is_ok(rmj_bin_pack_container(NULL, RMJ_DDC_MAGIC, RMJ_DDC_VERSION, "x", 1U, &packed, &psz)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_platform_write_file_atomic(fp, packed, psz)));
        rmj_free_aligned(NULL, packed, psz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
        ASSERT_TRUE(set_file_mtime_sec(fp, 1700001000) == 0);
    }
    snprintf(bad_dir, sizeof(bad_dir), "%s/ff", dir);
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_mkdir_p(bad_dir)));
    char fp_old[320];
    snprintf(fp_old, sizeof(fp_old), "%s/%016llx.rmjddc", bad_dir, (unsigned long long)k_old.hash);
    rmj_u8* packed = NULL; rmj_usize psz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_pack_container(NULL, RMJ_DDC_MAGIC, RMJ_DDC_VERSION, "y", 1U, &packed, &psz)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_write_file_atomic(fp_old, packed, psz)));
    rmj_free_aligned(NULL, packed, psz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    ASSERT_TRUE(set_file_mtime_sec(fp_old, 1700000001) == 0);

    d.cache_dir = dir;
    d.max_bytes = 1024ULL * 1024ULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ddc_create(&d, &ddc)));
    rmj_ddc_get_stats(ddc, &st);
    ASSERT_TRUE(st.entry_count == 2048U);
    ASSERT_TRUE(!rmj_ddc_contains(ddc, k_old));
    rmj_ddc_key k_new0 = { 0x0000000000000100ULL };
    ASSERT_TRUE(rmj_ddc_contains(ddc, k_new0));
    rmj_ddc_destroy(ddc);
    rm_tree(dir);
    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));
    if (test_tex_formats_and_mips() != 0) return 1;
    if (test_bc_block_encoders() != 0) return 1;
    if (test_ktx2_containers() != 0) return 1;
    if (test_ddc_cache() != 0) return 1;
    if (test_ddc_cross_session_lru() != 0) return 1;
    if (test_asset_db() != 0) return 1;
    if (test_bg_import_queue() != 0) return 1;
    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0ULL);
    ASSERT_TRUE(rmj_memory_validation_errors() == 0ULL);
    rmj_memory_shutdown();
    printf("asset_pipeline_b1.unit PASS\n");
    return 0;
}
