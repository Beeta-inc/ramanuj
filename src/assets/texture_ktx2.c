#include "ramanuj/assets/texture_ktx2.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/serialize/codec.h"

#include <math.h>
#include <string.h>

#ifdef RMJ_HAVE_ZSTD
#  include <zstd.h>
#endif

/* Khronos KTX2 v2.0 12-byte identifier & fixed 80-byte header layout */
static const rmj_u8 RMJ_KTX2_ID[12] = {
    0xABU, 0x4BU, 0x54U, 0x58U, 0x20U, 0x32U,
    0x30U, 0xBBU, 0x0DU, 0x0AU, 0x1AU, 0x0AU
};
#define RMJ_KTX2_HEADER_BYTES 80U
#define RMJ_KTX2_LEVEL_BYTES  24U

/* Standard Khronos VkFormat numeric values (no vulkan.h include!) */
#define RMJ_VK_FMT_R8G8B8A8_UNORM      37U
#define RMJ_VK_FMT_R8G8B8A8_SRGB       43U
#define RMJ_VK_FMT_BC1_RGBA_UNORM      133U
#define RMJ_VK_FMT_BC1_RGBA_SRGB       134U
#define RMJ_VK_FMT_BC3_UNORM           137U
#define RMJ_VK_FMT_BC3_SRGB            138U
#define RMJ_VK_FMT_BC4_UNORM           139U
#define RMJ_VK_FMT_BC5_UNORM           141U
#define RMJ_VK_FMT_BC7_UNORM           145U
#define RMJ_VK_FMT_BC7_SRGB            146U
#define RMJ_VK_FMT_ETC2_R8G8B8A8_UNORM 151U
#define RMJ_VK_FMT_ETC2_R8G8B8A8_SRGB  152U
#define RMJ_VK_FMT_ASTC_4X4_UNORM      157U
#define RMJ_VK_FMT_ASTC_4X4_SRGB       158U

static rmj_u32 rd_u32_le(const rmj_u8* p) {
    return ((rmj_u32)p[0]) |
           ((rmj_u32)p[1] << 8U) |
           ((rmj_u32)p[2] << 16U) |
           ((rmj_u32)p[3] << 24U);
}

static rmj_u64 rd_u64_le(const rmj_u8* p) {
    return ((rmj_u64)rd_u32_le(p)) | ((rmj_u64)rd_u32_le(p + 4U) << 32U);
}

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

bool rmj_tex_format_is_block_compressed(rmj_tex_format fmt) {
    switch (fmt) {
        case RMJ_TEX_FMT_BC1_UNORM:
        case RMJ_TEX_FMT_BC1_SRGB:
        case RMJ_TEX_FMT_BC3_UNORM:
        case RMJ_TEX_FMT_BC3_SRGB:
        case RMJ_TEX_FMT_BC4_UNORM:
        case RMJ_TEX_FMT_BC5_UNORM:
        case RMJ_TEX_FMT_BC7_UNORM:
        case RMJ_TEX_FMT_BC7_SRGB:
        case RMJ_TEX_FMT_ASTC_4X4_UNORM:
        case RMJ_TEX_FMT_ASTC_4X4_SRGB:
        case RMJ_TEX_FMT_ETC2_RGBA8_UNORM:
        case RMJ_TEX_FMT_ETC2_RGBA8_SRGB:
            return true;
        default:
            return false;
    }
}

bool rmj_tex_format_is_srgb(rmj_tex_format fmt) {
    switch (fmt) {
        case RMJ_TEX_FMT_RGBA8_SRGB:
        case RMJ_TEX_FMT_BC1_SRGB:
        case RMJ_TEX_FMT_BC3_SRGB:
        case RMJ_TEX_FMT_BC7_SRGB:
        case RMJ_TEX_FMT_ASTC_4X4_SRGB:
        case RMJ_TEX_FMT_ETC2_RGBA8_SRGB:
            return true;
        default:
            return false;
    }
}

rmj_u32 rmj_tex_format_block_bytes(rmj_tex_format fmt) {
    switch (fmt) {
        case RMJ_TEX_FMT_BC1_UNORM:
        case RMJ_TEX_FMT_BC1_SRGB:
        case RMJ_TEX_FMT_BC4_UNORM:
            return 8U;
        case RMJ_TEX_FMT_BC3_UNORM:
        case RMJ_TEX_FMT_BC3_SRGB:
        case RMJ_TEX_FMT_BC5_UNORM:
        case RMJ_TEX_FMT_BC7_UNORM:
        case RMJ_TEX_FMT_BC7_SRGB:
        case RMJ_TEX_FMT_ASTC_4X4_UNORM:
        case RMJ_TEX_FMT_ASTC_4X4_SRGB:
        case RMJ_TEX_FMT_ETC2_RGBA8_UNORM:
        case RMJ_TEX_FMT_ETC2_RGBA8_SRGB:
            return 16U;
        case RMJ_TEX_FMT_RGBA8_UNORM:
        case RMJ_TEX_FMT_RGBA8_SRGB:
            return 4U;
        default:
            return 0U;
    }
}

rmj_u32 rmj_tex_format_to_vk(rmj_tex_format fmt) {
    switch (fmt) {
        case RMJ_TEX_FMT_RGBA8_UNORM:      return RMJ_VK_FMT_R8G8B8A8_UNORM;
        case RMJ_TEX_FMT_RGBA8_SRGB:       return RMJ_VK_FMT_R8G8B8A8_SRGB;
        case RMJ_TEX_FMT_BC1_UNORM:        return RMJ_VK_FMT_BC1_RGBA_UNORM;
        case RMJ_TEX_FMT_BC1_SRGB:         return RMJ_VK_FMT_BC1_RGBA_SRGB;
        case RMJ_TEX_FMT_BC3_UNORM:        return RMJ_VK_FMT_BC3_UNORM;
        case RMJ_TEX_FMT_BC3_SRGB:         return RMJ_VK_FMT_BC3_SRGB;
        case RMJ_TEX_FMT_BC4_UNORM:        return RMJ_VK_FMT_BC4_UNORM;
        case RMJ_TEX_FMT_BC5_UNORM:        return RMJ_VK_FMT_BC5_UNORM;
        case RMJ_TEX_FMT_BC7_UNORM:        return RMJ_VK_FMT_BC7_UNORM;
        case RMJ_TEX_FMT_BC7_SRGB:         return RMJ_VK_FMT_BC7_SRGB;
        case RMJ_TEX_FMT_ASTC_4X4_UNORM:   return RMJ_VK_FMT_ASTC_4X4_UNORM;
        case RMJ_TEX_FMT_ASTC_4X4_SRGB:    return RMJ_VK_FMT_ASTC_4X4_SRGB;
        case RMJ_TEX_FMT_ETC2_RGBA8_UNORM: return RMJ_VK_FMT_ETC2_R8G8B8A8_UNORM;
        case RMJ_TEX_FMT_ETC2_RGBA8_SRGB:  return RMJ_VK_FMT_ETC2_R8G8B8A8_SRGB;
        default:                           return 0U;
    }
}

rmj_tex_format rmj_tex_format_from_vk(rmj_u32 vk_format) {
    switch (vk_format) {
        case RMJ_VK_FMT_R8G8B8A8_UNORM:      return RMJ_TEX_FMT_RGBA8_UNORM;
        case RMJ_VK_FMT_R8G8B8A8_SRGB:       return RMJ_TEX_FMT_RGBA8_SRGB;
        case 131U: /* BC1_RGB_UNORM */
        case RMJ_VK_FMT_BC1_RGBA_UNORM:      return RMJ_TEX_FMT_BC1_UNORM;
        case 132U: /* BC1_RGB_SRGB */
        case RMJ_VK_FMT_BC1_RGBA_SRGB:       return RMJ_TEX_FMT_BC1_SRGB;
        case RMJ_VK_FMT_BC3_UNORM:           return RMJ_TEX_FMT_BC3_UNORM;
        case RMJ_VK_FMT_BC3_SRGB:            return RMJ_TEX_FMT_BC3_SRGB;
        case RMJ_VK_FMT_BC4_UNORM:           return RMJ_TEX_FMT_BC4_UNORM;
        case RMJ_VK_FMT_BC5_UNORM:           return RMJ_TEX_FMT_BC5_UNORM;
        case RMJ_VK_FMT_BC7_UNORM:           return RMJ_TEX_FMT_BC7_UNORM;
        case RMJ_VK_FMT_BC7_SRGB:            return RMJ_TEX_FMT_BC7_SRGB;
        case RMJ_VK_FMT_ETC2_R8G8B8A8_UNORM: return RMJ_TEX_FMT_ETC2_RGBA8_UNORM;
        case RMJ_VK_FMT_ETC2_R8G8B8A8_SRGB:  return RMJ_TEX_FMT_ETC2_RGBA8_SRGB;
        case RMJ_VK_FMT_ASTC_4X4_UNORM:      return RMJ_TEX_FMT_ASTC_4X4_UNORM;
        case RMJ_VK_FMT_ASTC_4X4_SRGB:       return RMJ_TEX_FMT_ASTC_4X4_SRGB;
        default:                             return RMJ_TEX_FMT_UNKNOWN;
    }
}

rmj_usize rmj_tex_mip_size_bytes(rmj_tex_format fmt, rmj_u32 width, rmj_u32 height) {
    if (width == 0U || height == 0U) return 0U;
    rmj_u32 bbytes = rmj_tex_format_block_bytes(fmt);
    if (bbytes == 0U) return 0U;
    rmj_usize total = 0U;
    if (rmj_tex_format_is_block_compressed(fmt)) {
        rmj_usize bx = ((rmj_usize)width + 3U) / 4U;
        rmj_usize by = ((rmj_usize)height + 3U) / 4U;
        if (!rmj_mul_size_checked(bx, by, &total) ||
            !rmj_mul_size_checked(total, (rmj_usize)bbytes, &total)) {
            return 0U;
        }
        return total;
    }
    if (!rmj_mul_size_checked((rmj_usize)width, (rmj_usize)height, &total) ||
        !rmj_mul_size_checked(total, (rmj_usize)bbytes, &total)) {
        return 0U;
    }
    return total;
}

rmj_u32 rmj_tex_calc_mip_count(rmj_u32 width, rmj_u32 height) {
    if (width == 0U || height == 0U) return 0U;
    rmj_u32 mips = 1U;
    rmj_u32 w = width, h = height;
    while ((w > 1U || h > 1U) && mips < RMJ_TEX_MAX_MIPS) {
        w = (w > 1U) ? (w >> 1U) : 1U;
        h = (h > 1U) ? (h >> 1U) : 1U;
        mips++;
    }
    return mips;
}

void rmj_tex_image_destroy(rmj_tex_image* img, const rmj_allocator* alloc) {
    if (!img) return;
    if (img->data && img->data_size > 0U) {
        const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
        rmj_free_aligned(a, img->data, img->data_size, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    }
    memset(img, 0, sizeof(*img));
}

static rmj_f32 srgb_to_linear_u8(rmj_u8 c) {
    rmj_f32 s = (rmj_f32)c / 255.0f;
    return (s <= 0.04045f) ? (s / 12.92f) : powf((s + 0.055f) / 1.055f, 2.4f);
}

static rmj_u8 linear_to_srgb_u8(rmj_f32 v) {
    if (!(v > 0.0f)) return 0U;
    if (v >= 1.0f) return 255U;
    rmj_f32 s = (v <= 0.0031308f) ? (v * 12.92f) : (1.055f * powf(v, 1.0f / 2.4f) - 0.055f);
    rmj_i32 q = (rmj_i32)lroundf(s * 255.0f);
    if (q < 0) q = 0;
    if (q > 255) q = 255;
    return (rmj_u8)q;
}

static rmj_u8 linear_to_unorm_u8(rmj_f32 v) {
    if (!(v > 0.0f)) return 0U;
    if (v >= 1.0f) return 255U;
    rmj_i32 q = (rmj_i32)lroundf(v * 255.0f);
    if (q < 0) q = 0;
    if (q > 255) q = 255;
    return (rmj_u8)q;
}

rmj_result rmj_tex_generate_mips_rgba8(const rmj_allocator* alloc,
                                       const rmj_texture_payload* src,
                                       rmj_tex_image* out_img) {
    if (!src || !out_img || !src->pixels ||
        src->width == 0U || src->height == 0U ||
        src->width > RMJ_TEX_MAX_DIM || src->height > RMJ_TEX_MAX_DIM) {
        return RMJ_ERR_INVALID_ARG;
    }
    memset(out_img, 0, sizeof(*out_img));

    rmj_tex_format fmt = src->is_srgb ? RMJ_TEX_FMT_RGBA8_SRGB : RMJ_TEX_FMT_RGBA8_UNORM;
    rmj_u32 mips = rmj_tex_calc_mip_count(src->width, src->height);
    rmj_usize total_bytes = 0U;
    rmj_u32 w = src->width, h = src->height;
    for (rmj_u32 m = 0U; m < mips; ++m) {
        rmj_usize sz = rmj_tex_mip_size_bytes(fmt, w, h);
        if (sz == 0U || total_bytes > SIZE_MAX - sz) return RMJ_ERR_CAPACITY;
        out_img->mips[m].width = w;
        out_img->mips[m].height = h;
        out_img->mips[m].data_offset = (rmj_u64)total_bytes;
        out_img->mips[m].data_size = (rmj_u64)sz;
        total_bytes += sz;
        w = (w > 1U) ? (w >> 1U) : 1U;
        h = (h > 1U) ? (h >> 1U) : 1U;
    }

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_u8* buf = (rmj_u8*)rmj_alloc_aligned(a, total_bytes, 16U, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    if (!buf) {
        memset(out_img, 0, sizeof(*out_img));
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memcpy(buf, src->pixels, (rmj_usize)out_img->mips[0].data_size);

    for (rmj_u32 m = 1U; m < mips; ++m) {
        const rmj_u32 pw = out_img->mips[m - 1U].width;
        const rmj_u32 ph = out_img->mips[m - 1U].height;
        const rmj_u32 cw = out_img->mips[m].width;
        const rmj_u32 ch = out_img->mips[m].height;
        const rmj_u8* prev = buf + (rmj_usize)out_img->mips[m - 1U].data_offset;
        rmj_u8* dst = buf + (rmj_usize)out_img->mips[m].data_offset;

        for (rmj_u32 y = 0U; y < ch; ++y) {
            rmj_u32 y0 = y * 2U;
            rmj_u32 y1 = (y0 + 1U < ph) ? (y0 + 1U) : y0;
            for (rmj_u32 x = 0U; x < cw; ++x) {
                rmj_u32 x0 = x * 2U;
                rmj_u32 x1 = (x0 + 1U < pw) ? (x0 + 1U) : x0;
                const rmj_u8* p00 = prev + ((rmj_usize)y0 * pw + x0) * 4U;
                const rmj_u8* p10 = prev + ((rmj_usize)y0 * pw + x1) * 4U;
                const rmj_u8* p01 = prev + ((rmj_usize)y1 * pw + x0) * 4U;
                const rmj_u8* p11 = prev + ((rmj_usize)y1 * pw + x1) * 4U;
                rmj_u8* o = dst + ((rmj_usize)y * cw + x) * 4U;

                if (src->is_srgb) {
                    rmj_f32 r = 0.25f * (srgb_to_linear_u8(p00[0]) + srgb_to_linear_u8(p10[0]) +
                                         srgb_to_linear_u8(p01[0]) + srgb_to_linear_u8(p11[0]));
                    rmj_f32 g = 0.25f * (srgb_to_linear_u8(p00[1]) + srgb_to_linear_u8(p10[1]) +
                                         srgb_to_linear_u8(p01[1]) + srgb_to_linear_u8(p11[1]));
                    rmj_f32 b = 0.25f * (srgb_to_linear_u8(p00[2]) + srgb_to_linear_u8(p10[2]) +
                                         srgb_to_linear_u8(p01[2]) + srgb_to_linear_u8(p11[2]));
                    rmj_f32 al = 0.25f * ((rmj_f32)p00[3] + (rmj_f32)p10[3] +
                                          (rmj_f32)p01[3] + (rmj_f32)p11[3]) / 255.0f;
                    o[0] = linear_to_srgb_u8(r);
                    o[1] = linear_to_srgb_u8(g);
                    o[2] = linear_to_srgb_u8(b);
                    o[3] = linear_to_unorm_u8(al);
                } else {
                    for (rmj_u32 c = 0U; c < 4U; ++c) {
                        o[c] = (rmj_u8)(((rmj_u32)p00[c] + (rmj_u32)p10[c] +
                                         (rmj_u32)p01[c] + (rmj_u32)p11[c] + 2U) >> 2U);
                    }
                }
            }
        }
    }

    out_img->format = fmt;
    out_img->width = src->width;
    out_img->height = src->height;
    out_img->mip_count = mips;
    out_img->data = buf;
    out_img->data_size = total_bytes;
    return RMJ_OK;
}

rmj_result rmj_tex_cook_image(const rmj_tex_image* img, const rmj_allocator* alloc,
                              rmj_u8** out_buf, rmj_usize* out_size) {
    if (!img || !out_buf || !out_size || !img->data || img->data_size == 0U ||
        img->width == 0U || img->height == 0U ||
        img->width > RMJ_TEX_MAX_DIM || img->height > RMJ_TEX_MAX_DIM ||
        img->mip_count == 0U || img->mip_count > RMJ_TEX_MAX_MIPS ||
        rmj_tex_format_block_bytes(img->format) == 0U) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_buf = NULL;
    *out_size = 0U;

    if (img->mips[0].width != img->width || img->mips[0].height != img->height) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_usize hdr_bytes = 16U + (rmj_usize)img->mip_count * 24U;
    for (rmj_u32 m = 0U; m < img->mip_count; ++m) {
        const rmj_tex_mip_level* ml = &img->mips[m];
        rmj_usize exp_sz = rmj_tex_mip_size_bytes(img->format, ml->width, ml->height);
        if (exp_sz == 0U || ml->data_size != (rmj_u64)exp_sz ||
            ml->data_offset > (rmj_u64)img->data_size ||
            ml->data_size > (rmj_u64)img->data_size - ml->data_offset) {
            return RMJ_ERR_INVALID_ARG;
        }
    }
    if (hdr_bytes > SIZE_MAX - img->data_size) return RMJ_ERR_CAPACITY;

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_bin_writer w;
    rmj_result r = rmj_bin_writer_init(&w, a, hdr_bytes + img->data_size);
    if (!rmj_result_is_ok(r)) return r;

    (void)rmj_bin_writer_write_u32(&w, (rmj_u32)img->format);
    (void)rmj_bin_writer_write_u32(&w, img->width);
    (void)rmj_bin_writer_write_u32(&w, img->height);
    (void)rmj_bin_writer_write_u32(&w, img->mip_count);
    for (rmj_u32 m = 0U; m < img->mip_count; ++m) {
        (void)rmj_bin_writer_write_u32(&w, img->mips[m].width);
        (void)rmj_bin_writer_write_u32(&w, img->mips[m].height);
        (void)rmj_bin_writer_write_u64(&w, img->mips[m].data_offset);
        (void)rmj_bin_writer_write_u64(&w, img->mips[m].data_size);
    }
    (void)rmj_bin_writer_write_bytes(&w, img->data, img->data_size);
    if (!rmj_result_is_ok(w.error)) {
        rmj_result err = w.error;
        rmj_bin_writer_destroy(&w);
        return err;
    }

    r = rmj_bin_pack_container(a, RMJ_COOKED_TEX_MAGIC, RMJ_COOKED_TEX_VERSION_V2,
                               w.data, w.size, out_buf, out_size);
    rmj_bin_writer_destroy(&w);
    return r;
}

rmj_result rmj_tex_load_image(const rmj_u8* buf, rmj_usize buf_size,
                              const rmj_allocator* alloc, rmj_tex_image* out_img) {
    if (!buf || !out_img) return RMJ_ERR_INVALID_ARG;
    memset(out_img, 0, sizeof(*out_img));

    rmj_bin_header hdr;
    rmj_bin_reader rd;
    rmj_result r = rmj_bin_open_container(
        buf, buf_size, RMJ_COOKED_TEX_MAGIC,
        1U, RMJ_COOKED_TEX_VERSION_V2, &hdr, &rd);
    if (!rmj_result_is_ok(r)) return r;

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    if (hdr.version == 1U) {
        rmj_texture_payload v1;
        r = rmj_texture_load_cooked_binary(buf, buf_size, a, &v1);
        if (!rmj_result_is_ok(r)) return r;
        rmj_usize px_bytes = (rmj_usize)v1.width * (rmj_usize)v1.height * 4U;
        out_img->format = v1.is_srgb ? RMJ_TEX_FMT_RGBA8_SRGB : RMJ_TEX_FMT_RGBA8_UNORM;
        out_img->width = v1.width;
        out_img->height = v1.height;
        out_img->mip_count = 1U;
        out_img->mips[0].width = v1.width;
        out_img->mips[0].height = v1.height;
        out_img->mips[0].data_offset = 0ULL;
        out_img->mips[0].data_size = (rmj_u64)px_bytes;
        out_img->data = v1.pixels;
        out_img->data_size = px_bytes;
        return RMJ_OK;
    }

    rmj_u32 fmt_u = 0U, w = 0U, h = 0U, mips = 0U;
    (void)rmj_bin_reader_read_u32(&rd, &fmt_u);
    (void)rmj_bin_reader_read_u32(&rd, &w);
    (void)rmj_bin_reader_read_u32(&rd, &h);
    (void)rmj_bin_reader_read_u32(&rd, &mips);
    if (!rmj_result_is_ok(rd.error)) return rd.error;

    rmj_tex_format fmt = (rmj_tex_format)fmt_u;
    if (rmj_tex_format_block_bytes(fmt) == 0U ||
        w == 0U || h == 0U || w > RMJ_TEX_MAX_DIM || h > RMJ_TEX_MAX_DIM ||
        mips == 0U || mips > RMJ_TEX_MAX_MIPS) {
        return RMJ_ERR_CORRUPT_DATA;
    }

    rmj_u64 max_end = 0ULL;
    for (rmj_u32 m = 0U; m < mips; ++m) {
        rmj_tex_mip_level* ml = &out_img->mips[m];
        (void)rmj_bin_reader_read_u32(&rd, &ml->width);
        (void)rmj_bin_reader_read_u32(&rd, &ml->height);
        (void)rmj_bin_reader_read_u64(&rd, &ml->data_offset);
        (void)rmj_bin_reader_read_u64(&rd, &ml->data_size);
        if (!rmj_result_is_ok(rd.error)) {
            memset(out_img, 0, sizeof(*out_img));
            return RMJ_ERR_CORRUPT_DATA;
        }
        rmj_usize exp_sz = rmj_tex_mip_size_bytes(fmt, ml->width, ml->height);
        if (exp_sz == 0U || ml->data_size != (rmj_u64)exp_sz ||
            ml->data_offset > UINT64_MAX - ml->data_size) {
            memset(out_img, 0, sizeof(*out_img));
            return RMJ_ERR_CORRUPT_DATA;
        }
        rmj_u64 end = ml->data_offset + ml->data_size;
        if (end > max_end) max_end = end;
    }

    rmj_usize rem = rd.size - rd.cursor;
    if (out_img->mips[0].width != w || out_img->mips[0].height != h ||
        max_end == 0ULL || max_end != (rmj_u64)rem) {
        memset(out_img, 0, sizeof(*out_img));
        return RMJ_ERR_CORRUPT_DATA;
    }

    rmj_u8* data = (rmj_u8*)rmj_alloc_aligned(a, rem, 16U, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    if (!data) {
        memset(out_img, 0, sizeof(*out_img));
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    (void)rmj_bin_reader_read_bytes(&rd, data, rem);
    if (!rmj_result_is_ok(rd.error) || rd.cursor != rd.size) {
        rmj_free_aligned(a, data, rem, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        memset(out_img, 0, sizeof(*out_img));
        return RMJ_ERR_CORRUPT_DATA;
    }
    out_img->format = fmt;
    out_img->width = w;
    out_img->height = h;
    out_img->mip_count = mips;
    out_img->data = data;
    out_img->data_size = rem;
    return RMJ_OK;
}

rmj_u32 rmj_tex_select_base_mip(const rmj_tex_image* img, rmj_u32 max_dim) {
    if (!img || img->mip_count == 0U) return 0U;
    if (max_dim == 0U) return 0U;
    for (rmj_u32 m = 0U; m < img->mip_count; ++m) {
        rmj_u32 d = (img->mips[m].width > img->mips[m].height)
            ? img->mips[m].width : img->mips[m].height;
        if (d <= max_dim) return m;
    }
    return img->mip_count - 1U;
}

rmj_result rmj_tex_extract_mip_tail(const rmj_allocator* alloc,
                                    const rmj_tex_image* src,
                                    rmj_u32 start_mip,
                                    rmj_tex_image* out_tail) {
    if (!src || !out_tail || !src->data || start_mip >= src->mip_count) {
        return RMJ_ERR_INVALID_ARG;
    }
    memset(out_tail, 0, sizeof(*out_tail));
    rmj_u32 cnt = src->mip_count - start_mip;
    rmj_usize total = 0U;
    for (rmj_u32 i = 0U; i < cnt; ++i) {
        const rmj_tex_mip_level* sm = &src->mips[start_mip + i];
        if (sm->data_offset > (rmj_u64)src->data_size ||
            sm->data_size > (rmj_u64)src->data_size - sm->data_offset ||
            total > SIZE_MAX - (rmj_usize)sm->data_size) {
            return RMJ_ERR_CORRUPT_DATA;
        }
        out_tail->mips[i].width = sm->width;
        out_tail->mips[i].height = sm->height;
        out_tail->mips[i].data_offset = (rmj_u64)total;
        out_tail->mips[i].data_size = sm->data_size;
        total += (rmj_usize)sm->data_size;
    }

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_u8* buf = (rmj_u8*)rmj_alloc_aligned(a, total, 16U, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    if (!buf) {
        memset(out_tail, 0, sizeof(*out_tail));
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    for (rmj_u32 i = 0U; i < cnt; ++i) {
        const rmj_tex_mip_level* sm = &src->mips[start_mip + i];
        memcpy(buf + (rmj_usize)out_tail->mips[i].data_offset,
               src->data + (rmj_usize)sm->data_offset,
               (rmj_usize)sm->data_size);
    }
    out_tail->format = src->format;
    out_tail->width = out_tail->mips[0].width;
    out_tail->height = out_tail->mips[0].height;
    out_tail->mip_count = cnt;
    out_tail->data = buf;
    out_tail->data_size = total;
    return RMJ_OK;
}

rmj_result rmj_ktx2_probe_memory(const rmj_u8* data, rmj_usize size, rmj_ktx2_info* out_info) {
    if (!data || !out_info) return RMJ_ERR_INVALID_ARG;
    memset(out_info, 0, sizeof(*out_info));
    if (size < RMJ_KTX2_HEADER_BYTES || size > RMJ_KTX2_MAX_FILE_BYTES) {
        return RMJ_ERR_CORRUPT_DATA;
    }
    if (memcmp(data, RMJ_KTX2_ID, sizeof(RMJ_KTX2_ID)) != 0) {
        return RMJ_ERR_CORRUPT_DATA;
    }

    rmj_u32 vk_fmt = rd_u32_le(data + 12U);
    rmj_u32 width  = rd_u32_le(data + 20U);
    rmj_u32 height = rd_u32_le(data + 24U);
    rmj_u32 depth  = rd_u32_le(data + 28U);
    rmj_u32 layers = rd_u32_le(data + 32U);
    rmj_u32 faces  = rd_u32_le(data + 36U);
    rmj_u32 levels = rd_u32_le(data + 40U);
    rmj_u32 sc     = rd_u32_le(data + 44U);
    rmj_u32 dfd_off = rd_u32_le(data + 48U);
    rmj_u32 dfd_len = rd_u32_le(data + 52U);
    rmj_u32 kvd_off = rd_u32_le(data + 56U);
    rmj_u32 kvd_len = rd_u32_le(data + 60U);
    rmj_u64 sgd_off = rd_u64_le(data + 64U);
    rmj_u64 sgd_len = rd_u64_le(data + 72U);

    if (width == 0U || height == 0U || width > RMJ_TEX_MAX_DIM || height > RMJ_TEX_MAX_DIM) {
        return RMJ_ERR_CORRUPT_DATA;
    }
    rmj_u32 eff_levels = (levels == 0U) ? 1U : levels;
    if (eff_levels > RMJ_TEX_MAX_MIPS || faces == 0U || faces > 6U || kvd_len > RMJ_KTX2_MAX_KVD_BYTES) {
        return RMJ_ERR_CORRUPT_DATA;
    }
    rmj_usize li_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)eff_levels, RMJ_KTX2_LEVEL_BYTES, &li_bytes) ||
        li_bytes > size - RMJ_KTX2_HEADER_BYTES) {
        return RMJ_ERR_CORRUPT_DATA;
    }
    if ((rmj_usize)dfd_off > size || (rmj_usize)dfd_len > size - (rmj_usize)dfd_off ||
        (rmj_usize)kvd_off > size || (rmj_usize)kvd_len > size - (rmj_usize)kvd_off ||
        sgd_off > (rmj_u64)size || sgd_len > (rmj_u64)size - sgd_off) {
        return RMJ_ERR_CORRUPT_DATA;
    }

    out_info->vk_format = vk_fmt;
    out_info->mapped_format = rmj_tex_format_from_vk(vk_fmt);
    out_info->width = width;
    out_info->height = height;
    out_info->depth = depth ? depth : 1U;
    out_info->layer_count = layers ? layers : 1U;
    out_info->face_count = faces;
    out_info->level_count = eff_levels;
    out_info->supercompression = sc;
    out_info->needs_basisu_transcode = (sc == RMJ_KTX2_SC_BASISLZ || vk_fmt == 0U);
#ifdef RMJ_HAVE_ZSTD
    out_info->has_zstd_support = true;
#else
    out_info->has_zstd_support = false;
#endif
#ifdef RMJ_HAVE_BASISU
    out_info->has_basisu_support = true;
#else
    out_info->has_basisu_support = false;
#endif
    out_info->kvd_byte_length = kvd_len;
    return RMJ_OK;
}

rmj_result rmj_ktx2_parse_memory(const rmj_u8* data, rmj_usize size,
                                 const rmj_allocator* alloc,
                                 rmj_tex_image* out_img, rmj_ktx2_info* out_info) {
    if (!data || !out_img) return RMJ_ERR_INVALID_ARG;
    memset(out_img, 0, sizeof(*out_img));

    rmj_ktx2_info info;
    rmj_result r = rmj_ktx2_probe_memory(data, size, &info);
    if (!rmj_result_is_ok(r)) return r;
    if (out_info) *out_info = info;

    if (info.needs_basisu_transcode) {
        return RMJ_ERR_CAPABILITY_MISSING;
    }
    if (info.mapped_format == RMJ_TEX_FMT_UNKNOWN) {
        return RMJ_ERR_UNSUPPORTED_VERSION;
    }
    if (info.depth > 1U || info.layer_count > 1U || info.face_count != 1U) {
        return RMJ_ERR_UNSUPPORTED_VERSION;
    }
    if (info.supercompression != RMJ_KTX2_SC_NONE &&
        info.supercompression != RMJ_KTX2_SC_ZSTD) {
        return RMJ_ERR_UNSUPPORTED_VERSION;
    }
#ifndef RMJ_HAVE_ZSTD
    if (info.supercompression == RMJ_KTX2_SC_ZSTD) {
        return RMJ_ERR_CAPABILITY_MISSING;
    }
#endif

    rmj_usize hdr_and_li = RMJ_KTX2_HEADER_BYTES + (rmj_usize)info.level_count * RMJ_KTX2_LEVEL_BYTES;
    rmj_usize total = 0U;
    rmj_u32 mw = info.width, mh = info.height;
    for (rmj_u32 m = 0U; m < info.level_count; ++m) {
        const rmj_u8* li = data + RMJ_KTX2_HEADER_BYTES + (rmj_usize)m * RMJ_KTX2_LEVEL_BYTES;
        rmj_u64 boff = rd_u64_le(li + 0U);
        rmj_u64 blen = rd_u64_le(li + 8U);
        rmj_u64 ulen = rd_u64_le(li + 16U);
        rmj_usize exp_sz = rmj_tex_mip_size_bytes(info.mapped_format, mw, mh);
        if (exp_sz == 0U || boff < (rmj_u64)hdr_and_li || boff > (rmj_u64)size ||
            blen > (rmj_u64)size - boff || ulen != (rmj_u64)exp_sz || total > SIZE_MAX - exp_sz) {
            return RMJ_ERR_CORRUPT_DATA;
        }
        if (info.supercompression == RMJ_KTX2_SC_NONE && blen != ulen) {
            return RMJ_ERR_CORRUPT_DATA;
        }
        out_img->mips[m].width = mw;
        out_img->mips[m].height = mh;
        out_img->mips[m].data_offset = (rmj_u64)total;
        out_img->mips[m].data_size = (rmj_u64)exp_sz;
        total += exp_sz;
        mw = (mw > 1U) ? (mw >> 1U) : 1U;
        mh = (mh > 1U) ? (mh >> 1U) : 1U;
    }

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_u8* buf = (rmj_u8*)rmj_alloc_aligned(a, total, 16U, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    if (!buf) {
        memset(out_img, 0, sizeof(*out_img));
        return RMJ_ERR_OUT_OF_MEMORY;
    }

    for (rmj_u32 m = 0U; m < info.level_count; ++m) {
        const rmj_u8* li = data + RMJ_KTX2_HEADER_BYTES + (rmj_usize)m * RMJ_KTX2_LEVEL_BYTES;
        rmj_u64 boff = rd_u64_le(li + 0U);
        rmj_u64 blen = rd_u64_le(li + 8U);
        rmj_u8* dst = buf + (rmj_usize)out_img->mips[m].data_offset;
        rmj_usize dst_sz = (rmj_usize)out_img->mips[m].data_size;
        if (info.supercompression == RMJ_KTX2_SC_NONE) {
            memcpy(dst, data + (rmj_usize)boff, dst_sz);
        }
#ifdef RMJ_HAVE_ZSTD
        else if (info.supercompression == RMJ_KTX2_SC_ZSTD) {
            size_t got = ZSTD_decompress(dst, dst_sz, data + (rmj_usize)boff, (size_t)blen);
            if (ZSTD_isError(got) || got != dst_sz) {
                rmj_free_aligned(a, buf, total, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                memset(out_img, 0, sizeof(*out_img));
                return RMJ_ERR_CORRUPT_DATA;
            }
        }
#endif
    }

    out_img->format = info.mapped_format;
    out_img->width = info.width;
    out_img->height = info.height;
    out_img->mip_count = info.level_count;
    out_img->data = buf;
    out_img->data_size = total;
    return RMJ_OK;
}

rmj_result rmj_ktx2_parse_file(const char* filepath, const rmj_allocator* alloc,
                               rmj_tex_image* out_img, rmj_ktx2_info* out_info) {
    if (!filepath || !filepath[0] || !out_img) return RMJ_ERR_INVALID_ARG;
    rmj_u8* raw = NULL;
    rmj_usize sz = 0U;
    rmj_result r = rmj_platform_read_file_all(filepath, RMJ_KTX2_MAX_FILE_BYTES, &raw, &sz);
    if (!rmj_result_is_ok(r)) return r;
    r = rmj_ktx2_parse_memory(raw, sz, alloc, out_img, out_info);
    rmj_free_aligned(NULL, raw, sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    return r;
}

rmj_result rmj_ktx2_write_memory(const rmj_allocator* alloc, const rmj_tex_image* img,
                                 bool use_zstd, rmj_u8** out_buf, rmj_usize* out_size) {
    if (!img || !out_buf || !out_size || !img->data ||
        img->width == 0U || img->height == 0U ||
        img->width > RMJ_TEX_MAX_DIM || img->height > RMJ_TEX_MAX_DIM ||
        img->mip_count == 0U || img->mip_count > RMJ_TEX_MAX_MIPS) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_u32 vk_fmt = rmj_tex_format_to_vk(img->format);
    if (vk_fmt == 0U) return RMJ_ERR_INVALID_ARG;
    *out_buf = NULL;
    *out_size = 0U;

#ifndef RMJ_HAVE_ZSTD
    if (use_zstd) return RMJ_ERR_CAPABILITY_MISSING;
#endif

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_u8* comp_bufs[RMJ_TEX_MAX_MIPS];
    rmj_usize comp_caps[RMJ_TEX_MAX_MIPS];
    rmj_usize comp_sizes[RMJ_TEX_MAX_MIPS];
    memset(comp_bufs, 0, sizeof(comp_bufs));
    memset(comp_caps, 0, sizeof(comp_caps));
    memset(comp_sizes, 0, sizeof(comp_sizes));

    rmj_result res = RMJ_OK;
    rmj_usize payload_bytes = 0U;
    for (rmj_u32 m = 0U; m < img->mip_count; ++m) {
        const rmj_tex_mip_level* ml = &img->mips[m];
        rmj_usize exp_sz = rmj_tex_mip_size_bytes(img->format, ml->width, ml->height);
        if (exp_sz == 0U || ml->data_size != (rmj_u64)exp_sz ||
            ml->data_offset > (rmj_u64)img->data_size ||
            ml->data_size > (rmj_u64)img->data_size - ml->data_offset) {
            res = RMJ_ERR_INVALID_ARG;
            break;
        }
        if (use_zstd) {
#ifdef RMJ_HAVE_ZSTD
            rmj_usize bound = ZSTD_compressBound(exp_sz);
            comp_bufs[m] = (rmj_u8*)rmj_alloc_aligned(a, bound, 16U, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
            if (!comp_bufs[m]) { res = RMJ_ERR_OUT_OF_MEMORY; break; }
            comp_caps[m] = bound;
            size_t csz = ZSTD_compress(comp_bufs[m], bound,
                                       img->data + (rmj_usize)ml->data_offset, exp_sz, 3);
            if (ZSTD_isError(csz)) { res = RMJ_ERR_CORRUPT_DATA; break; }
            comp_sizes[m] = (rmj_usize)csz;
#endif
        } else {
            comp_sizes[m] = exp_sz;
        }
        if (payload_bytes > SIZE_MAX - comp_sizes[m]) { res = RMJ_ERR_CAPACITY; break; }
        payload_bytes += comp_sizes[m];
    }

    rmj_usize hdr_and_li = RMJ_KTX2_HEADER_BYTES + (rmj_usize)img->mip_count * RMJ_KTX2_LEVEL_BYTES;
    rmj_u8* out = NULL;
    rmj_usize total = 0U;
    if (rmj_result_is_ok(res)) {
        if (hdr_and_li > SIZE_MAX - payload_bytes) {
            res = RMJ_ERR_CAPACITY;
        } else {
            total = hdr_and_li + payload_bytes;
            out = (rmj_u8*)rmj_alloc_aligned(a, total, 16U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
            if (!out) res = RMJ_ERR_OUT_OF_MEMORY;
        }
    }

    if (rmj_result_is_ok(res)) {
        memset(out, 0, hdr_and_li);
        memcpy(out, RMJ_KTX2_ID, sizeof(RMJ_KTX2_ID));
        wr_u32_le(out + 12U, vk_fmt);
        wr_u32_le(out + 16U, 1U); /* typeSize */
        wr_u32_le(out + 20U, img->width);
        wr_u32_le(out + 24U, img->height);
        wr_u32_le(out + 28U, 0U); /* 2D */
        wr_u32_le(out + 32U, 0U); /* non-array */
        wr_u32_le(out + 36U, 1U); /* faces */
        wr_u32_le(out + 40U, img->mip_count);
        wr_u32_le(out + 44U, use_zstd ? (rmj_u32)RMJ_KTX2_SC_ZSTD : (rmj_u32)RMJ_KTX2_SC_NONE);

        /* Write mip payloads smallest-first per KTX2 spec */
        rmj_usize cur = hdr_and_li;
        for (rmj_u32 i = img->mip_count; i > 0U; --i) {
            rmj_u32 m = i - 1U;
            const rmj_u8* src_p = use_zstd ? comp_bufs[m] : (img->data + (rmj_usize)img->mips[m].data_offset);
            memcpy(out + cur, src_p, comp_sizes[m]);
            rmj_u8* li = out + RMJ_KTX2_HEADER_BYTES + (rmj_usize)m * RMJ_KTX2_LEVEL_BYTES;
            wr_u64_le(li + 0U, (rmj_u64)cur);
            wr_u64_le(li + 8U, (rmj_u64)comp_sizes[m]);
            wr_u64_le(li + 16U, img->mips[m].data_size);
            cur += comp_sizes[m];
        }
        *out_buf = out;
        *out_size = total;
    }

    for (rmj_u32 m = 0U; m < img->mip_count; ++m) {
        if (comp_bufs[m]) {
            rmj_free_aligned(a, comp_bufs[m], comp_caps[m], RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        }
    }
    return res;
}
