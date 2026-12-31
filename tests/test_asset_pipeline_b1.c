#include "ramanuj/assets/asset_db.h"
#include "ramanuj/assets/texture_ktx2.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/serialize/codec.h"

#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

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
    rmj_u64 ts = rmj_platform_time_ns();
    (void)snprintf(out_dir, 256U, "/tmp/rmj_b1_%s_%llu", tag, (unsigned long long)ts);
}

static int test_tex_formats_and_mips(void) {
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
        RMJ_TEX_FMT_ETC2_RGBA8_SRGB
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

    /* BasisLZ probe honesty (scheme == 1, vkFormat == 0) */
    static const rmj_u8 ktx2_id[12] = {
        0xABU, 0x4BU, 0x54U, 0x58U, 0x20U, 0x32U,
        0x30U, 0xBBU, 0x0DU, 0x0AU, 0x1AU, 0x0AU
    };
    rmj_u8 basis_hdr[104];
    memset(basis_hdr, 0, sizeof(basis_hdr));
    memcpy(basis_hdr, ktx2_id, sizeof(ktx2_id));
    wr_u32_le(basis_hdr + 12U, 0U); /* vkFormat = UNDEFINED */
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
    ASSERT_TRUE(rmj_result_is_ok(rmj_ddc_remove(ddc, k3)));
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

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));
    if (test_tex_formats_and_mips() != 0) return 1;
    if (test_ktx2_containers() != 0) return 1;
    if (test_ddc_cache() != 0) return 1;
    if (test_asset_db() != 0) return 1;
    if (test_bg_import_queue() != 0) return 1;
    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0ULL);
    ASSERT_TRUE(rmj_memory_validation_errors() == 0ULL);
    rmj_memory_shutdown();
    printf("asset_pipeline_b1.unit PASS\n");
    return 0;
}
