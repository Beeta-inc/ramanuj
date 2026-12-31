#include "ramanuj/assets/texture_ktx2.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/serialize/codec.h"

#include <math.h>
#include <string.h>

#ifdef RMJ_HAVE_ZSTD
#  include <zstd.h>
#endif
#ifdef RMJ_HAVE_ZLIB
#  include <zlib.h>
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
        case RMJ_TEX_FMT_BC1_RGB_UNORM:
        case RMJ_TEX_FMT_BC1_RGB_SRGB:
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
        case RMJ_TEX_FMT_BC1_RGB_SRGB:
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
        case RMJ_TEX_FMT_BC1_RGB_UNORM:
        case RMJ_TEX_FMT_BC1_RGB_SRGB:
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
        case RMJ_TEX_FMT_BC1_RGB_UNORM:    return 131U;
        case RMJ_TEX_FMT_BC1_RGB_SRGB:     return 132U;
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
        case 131U:                           return RMJ_TEX_FMT_BC1_RGB_UNORM;
        case RMJ_VK_FMT_BC1_RGBA_UNORM:      return RMJ_TEX_FMT_BC1_UNORM;
        case 132U:                           return RMJ_TEX_FMT_BC1_RGB_SRGB;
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

static rmj_u8 clamp_u8_f32(rmj_f32 v) {
    if (!(v > 0.0f)) return 0U;
    if (v >= 255.0f) return 255U;
    return (rmj_u8)lroundf(v);
}

static void bc4_encode_block(const rmj_u8 vals[16], rmj_u8 out[8]) {
    rmj_u8 min_all = 255U, max_all = 0U;
    rmj_u8 min_in = 255U, max_in = 0U;
    bool has_ext = false, has_in = false;
    for (int i = 0; i < 16; ++i) {
        rmj_u8 v = vals[i];
        if (v < min_all) min_all = v;
        if (v > max_all) max_all = v;
        if (v == 0U || v == 255U) {
            has_ext = true;
        } else {
            has_in = true;
            if (v < min_in) min_in = v;
            if (v > max_in) max_in = v;
        }
    }

    rmj_u8 e0, e1;
    rmj_u8 pal[8];
    if (has_ext && has_in) {
        /* 6-value + explicit 0/255 mode (e0 <= e1) */
        e0 = min_in;
        e1 = max_in;
        pal[0] = e0;
        pal[1] = e1;
        pal[2] = (rmj_u8)((4U * e0 + 1U * e1) / 5U);
        pal[3] = (rmj_u8)((3U * e0 + 2U * e1) / 5U);
        pal[4] = (rmj_u8)((2U * e0 + 3U * e1) / 5U);
        pal[5] = (rmj_u8)((1U * e0 + 4U * e1) / 5U);
        pal[6] = 0U;
        pal[7] = 255U;
    } else {
        /* 8-value mode (e0 > e1), or constant block when min_all == max_all */
        e0 = max_all;
        e1 = min_all;
        pal[0] = e0;
        pal[1] = e1;
        if (e0 > e1) {
            for (int k = 1; k <= 6; ++k) {
                pal[k + 1] = (rmj_u8)(((7 - k) * (int)e0 + k * (int)e1) / 7);
            }
        } else {
            for (int k = 2; k <= 5; ++k) pal[k] = e0;
            pal[6] = 0U;
            pal[7] = 255U;
        }
    }

    out[0] = e0;
    out[1] = e1;
    rmj_u64 bits = 0ULL;
    for (int i = 0; i < 16; ++i) {
        int best_idx = 0;
        int best_err = 1000000;
        int v = (int)vals[i];
        int max_k = (e0 == e1 && !(has_ext && has_in)) ? 1 : 8;
        for (int k = 0; k < max_k; ++k) {
            int d = v - (int)pal[k];
            int err = d * d;
            if (err < best_err) { best_err = err; best_idx = k; }
        }
        bits |= ((rmj_u64)(best_idx & 7)) << (rmj_u64)(3 * i);
    }
    for (int b = 0; b < 6; ++b) out[2 + b] = (rmj_u8)((bits >> (rmj_u64)(8 * b)) & 0xFFULL);
}

static rmj_u16 pack_rgb565(rmj_u8 r, rmj_u8 g, rmj_u8 b) {
    rmj_u32 r5 = ((rmj_u32)r * 31U + 127U) / 255U;
    rmj_u32 g6 = ((rmj_u32)g * 63U + 127U) / 255U;
    rmj_u32 b5 = ((rmj_u32)b * 31U + 127U) / 255U;
    return (rmj_u16)((r5 << 11U) | (g6 << 5U) | b5);
}

static void unpack_rgb565(rmj_u16 c, rmj_u8 out_rgb[3]) {
    rmj_u32 r5 = (c >> 11U) & 0x1FU;
    rmj_u32 g6 = (c >> 5U) & 0x3FU;
    rmj_u32 b5 = c & 0x1FU;
    out_rgb[0] = (rmj_u8)((r5 << 3U) | (r5 >> 2U));
    out_rgb[1] = (rmj_u8)((g6 << 2U) | (g6 >> 4U));
    out_rgb[2] = (rmj_u8)((b5 << 3U) | (b5 >> 2U));
}

static void fit_principal_axis_rgb(const rmj_u8 rgba[64], const bool mask[16], int cnt,
                                   rmj_u8 out_e0[3], rmj_u8 out_e1[3]) {
    if (cnt <= 0) {
        out_e0[0] = out_e0[1] = out_e0[2] = 0U;
        out_e1[0] = out_e1[1] = out_e1[2] = 0U;
        return;
    }
    rmj_f32 mean[3] = { 0.0f, 0.0f, 0.0f };
    rmj_u8 bmin[3] = { 255U, 255U, 255U };
    rmj_u8 bmax[3] = { 0U, 0U, 0U };
    for (int i = 0; i < 16; ++i) {
        if (!mask[i]) continue;
        for (int c = 0; c < 3; ++c) {
            rmj_u8 v = rgba[i * 4 + c];
            mean[c] += (rmj_f32)v;
            if (v < bmin[c]) bmin[c] = v;
            if (v > bmax[c]) bmax[c] = v;
        }
    }
    for (int c = 0; c < 3; ++c) mean[c] /= (rmj_f32)cnt;

    rmj_f32 cov[6] = { 0 }; /* xx, xy, xz, yy, yz, zz */
    for (int i = 0; i < 16; ++i) {
        if (!mask[i]) continue;
        rmj_f32 dx = (rmj_f32)rgba[i * 4 + 0] - mean[0];
        rmj_f32 dy = (rmj_f32)rgba[i * 4 + 1] - mean[1];
        rmj_f32 dz = (rmj_f32)rgba[i * 4 + 2] - mean[2];
        cov[0] += dx * dx; cov[1] += dx * dy; cov[2] += dx * dz;
        cov[3] += dy * dy; cov[4] += dy * dz; cov[5] += dz * dz;
    }
    rmj_f32 axis[3] = { (rmj_f32)(bmax[0] - bmin[0]), (rmj_f32)(bmax[1] - bmin[1]), (rmj_f32)(bmax[2] - bmin[2]) };
    rmj_f32 alen = sqrtf(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
    if (alen <= 1e-4f) {
        for (int c = 0; c < 3; ++c) { out_e0[c] = bmax[c]; out_e1[c] = bmin[c]; }
        return;
    }
    axis[0] /= alen; axis[1] /= alen; axis[2] /= alen;
    for (int it = 0; it < 6; ++it) {
        rmj_f32 nx = cov[0] * axis[0] + cov[1] * axis[1] + cov[2] * axis[2];
        rmj_f32 ny = cov[1] * axis[0] + cov[3] * axis[1] + cov[4] * axis[2];
        rmj_f32 nz = cov[2] * axis[0] + cov[4] * axis[1] + cov[5] * axis[2];
        rmj_f32 nl = sqrtf(nx * nx + ny * ny + nz * nz);
        if (nl <= 1e-5f) break;
        axis[0] = nx / nl; axis[1] = ny / nl; axis[2] = nz / nl;
    }

    rmj_f32 min_p = 1e30f, max_p = -1e30f;
    for (int i = 0; i < 16; ++i) {
        if (!mask[i]) continue;
        rmj_f32 proj = ((rmj_f32)rgba[i * 4 + 0] - mean[0]) * axis[0] +
                       ((rmj_f32)rgba[i * 4 + 1] - mean[1]) * axis[1] +
                       ((rmj_f32)rgba[i * 4 + 2] - mean[2]) * axis[2];
        if (proj < min_p) min_p = proj;
        if (proj > max_p) max_p = proj;
    }
    for (int c = 0; c < 3; ++c) {
        out_e0[c] = clamp_u8_f32(mean[c] + max_p * axis[c]);
        out_e1[c] = clamp_u8_f32(mean[c] + min_p * axis[c]);
    }
}

static void bc1_encode_block(const rmj_u8 rgba[64], bool allow_alpha_1bit, rmj_u8 out[8]) {
    bool mask[16];
    int opaque_cnt = 0;
    bool has_trans = false;
    for (int i = 0; i < 16; ++i) {
        if (allow_alpha_1bit && rgba[i * 4 + 3] < 128U) {
            mask[i] = false;
            has_trans = true;
        } else {
            mask[i] = true;
            opaque_cnt++;
        }
    }
    rmj_u8 e0[3], e1[3];
    fit_principal_axis_rgb(rgba, mask, opaque_cnt, e0, e1);
    rmj_u16 c0 = pack_rgb565(e0[0], e0[1], e0[2]);
    rmj_u16 c1 = pack_rgb565(e1[0], e1[1], e1[2]);

    if (has_trans) {
        if (c0 > c1) { rmj_u16 t = c0; c0 = c1; c1 = t; }
    } else {
        if (c0 < c1) { rmj_u16 t = c0; c0 = c1; c1 = t; }
    }

    rmj_u8 pal[4][3];
    unpack_rgb565(c0, pal[0]);
    unpack_rgb565(c1, pal[1]);
    int n_cols = 4;
    if (c0 > c1) {
        for (int c = 0; c < 3; ++c) {
            pal[2][c] = (rmj_u8)((2U * pal[0][c] + pal[1][c]) / 3U);
            pal[3][c] = (rmj_u8)((pal[0][c] + 2U * pal[1][c]) / 3U);
        }
    } else {
        n_cols = 3;
        for (int c = 0; c < 3; ++c) {
            pal[2][c] = (rmj_u8)((pal[0][c] + pal[1][c]) / 2U);
            pal[3][c] = 0U;
        }
    }

    rmj_u32 idx_bits = 0U;
    for (int i = 0; i < 16; ++i) {
        rmj_u32 best_k = 0U;
        if (!mask[i]) {
            best_k = 3U;
        } else if (c0 == c1) {
            best_k = 0U;
        } else {
            int best_err = 1 << 30;
            for (int k = 0; k < n_cols; ++k) {
                int dr = (int)rgba[i * 4 + 0] - (int)pal[k][0];
                int dg = (int)rgba[i * 4 + 1] - (int)pal[k][1];
                int db = (int)rgba[i * 4 + 2] - (int)pal[k][2];
                int err = dr * dr + dg * dg + db * db;
                if (err < best_err) { best_err = err; best_k = (rmj_u32)k; }
            }
        }
        idx_bits |= (best_k << (rmj_u32)(2 * i));
    }

    out[0] = (rmj_u8)(c0 & 0xFFU);
    out[1] = (rmj_u8)(c0 >> 8U);
    out[2] = (rmj_u8)(c1 & 0xFFU);
    out[3] = (rmj_u8)(c1 >> 8U);
    wr_u32_le(out + 4, idx_bits);
}

static void bc7_write_bits(rmj_u8 out[16], int* io_pos, rmj_u32 val, int nbits) {
    for (int b = 0; b < nbits; ++b) {
        int bit_pos = (*io_pos)++;
        if ((val >> b) & 1U) {
            out[bit_pos >> 3] |= (rmj_u8)(1U << (bit_pos & 7));
        }
    }
}

static rmj_u8 bc7_quant7(rmj_u8 v, rmj_u8 pbit) {
    int q = (v > pbit) ? (((int)v - (int)pbit + 1) / 2) : 0;
    if (q > 127) q = 127;
    return (rmj_u8)q;
}

static void bc7_encode_mode6_block(const rmj_u8 rgba[64], rmj_u8 out[16]) {
    static const rmj_u32 W4[16] = {
        0U, 4U, 9U, 13U, 17U, 21U, 26U, 30U,
        34U, 38U, 43U, 47U, 51U, 55U, 60U, 64U
    };
    rmj_f32 mean[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    rmj_u8 bmin[4] = { 255U, 255U, 255U, 255U };
    rmj_u8 bmax[4] = { 0U, 0U, 0U, 0U };
    for (int i = 0; i < 16; ++i) {
        for (int c = 0; c < 4; ++c) {
            rmj_u8 v = rgba[i * 4 + c];
            mean[c] += (rmj_f32)v;
            if (v < bmin[c]) bmin[c] = v;
            if (v > bmax[c]) bmax[c] = v;
        }
    }
    for (int c = 0; c < 4; ++c) mean[c] *= (1.0f / 16.0f);

    rmj_f32 axis[4] = {
        (rmj_f32)(bmax[0] - bmin[0]), (rmj_f32)(bmax[1] - bmin[1]),
        (rmj_f32)(bmax[2] - bmin[2]), (rmj_f32)(bmax[3] - bmin[3])
    };
    rmj_f32 alen = sqrtf(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2] + axis[3] * axis[3]);
    rmj_u8 f0[4], f1[4];
    if (alen <= 1e-4f) {
        for (int c = 0; c < 4; ++c) { f0[c] = bmin[c]; f1[c] = bmax[c]; }
    } else {
        for (int c = 0; c < 4; ++c) axis[c] /= alen;
        for (int it = 0; it < 6; ++it) {
            rmj_f32 n[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
            for (int i = 0; i < 16; ++i) {
                rmj_f32 d[4];
                rmj_f32 dot = 0.0f;
                for (int c = 0; c < 4; ++c) {
                    d[c] = (rmj_f32)rgba[i * 4 + c] - mean[c];
                    dot += d[c] * axis[c];
                }
                for (int c = 0; c < 4; ++c) n[c] += d[c] * dot;
            }
            rmj_f32 nl = sqrtf(n[0] * n[0] + n[1] * n[1] + n[2] * n[2] + n[3] * n[3]);
            if (nl <= 1e-5f) break;
            for (int c = 0; c < 4; ++c) axis[c] = n[c] / nl;
        }
        rmj_f32 min_p = 1e30f, max_p = -1e30f;
        for (int i = 0; i < 16; ++i) {
            rmj_f32 p = 0.0f;
            for (int c = 0; c < 4; ++c) p += ((rmj_f32)rgba[i * 4 + c] - mean[c]) * axis[c];
            if (p < min_p) min_p = p;
            if (p > max_p) max_p = p;
        }
        for (int c = 0; c < 4; ++c) {
            f0[c] = clamp_u8_f32(mean[c] + min_p * axis[c]);
            f1[c] = clamp_u8_f32(mean[c] + max_p * axis[c]);
        }
    }

    rmj_u8 best_e0[4] = { 0 }, best_e1[4] = { 0 };
    rmj_u8 best_p0 = 0U, best_p1 = 0U;
    rmj_u8 best_idx[16] = { 0 };
    rmj_u64 best_total = UINT64_MAX;

    for (rmj_u8 p0 = 0U; p0 <= 1U; ++p0) {
        for (rmj_u8 p1 = 0U; p1 <= 1U; ++p1) {
            rmj_u8 e0[4], e1[4], ep0[4], ep1[4];
            for (int c = 0; c < 4; ++c) {
                e0[c] = bc7_quant7(f0[c], p0);
                e1[c] = bc7_quant7(f1[c], p1);
                ep0[c] = (rmj_u8)((e0[c] << 1U) | p0);
                ep1[c] = (rmj_u8)((e1[c] << 1U) | p1);
            }
            rmj_u8 idx[16];
            rmj_u64 total = 0ULL;
            for (int i = 0; i < 16; ++i) {
                rmj_u32 bi = 0U;
                rmj_u32 be = UINT32_MAX;
                for (rmj_u32 k = 0U; k < 16U; ++k) {
                    rmj_u32 err = 0U;
                    for (int c = 0; c < 4; ++c) {
                        rmj_u32 interp = ((64U - W4[k]) * (rmj_u32)ep0[c] + W4[k] * (rmj_u32)ep1[c] + 32U) >> 6U;
                        int d = (int)rgba[i * 4 + c] - (int)interp;
                        err += (rmj_u32)(d * d);
                    }
                    if (err < be) { be = err; bi = k; }
                }
                idx[i] = (rmj_u8)bi;
                total += be;
            }
            if (total < best_total) {
                best_total = total;
                best_p0 = p0;
                best_p1 = p1;
                memcpy(best_e0, e0, 4U);
                memcpy(best_e1, e1, 4U);
                memcpy(best_idx, idx, 16U);
            }
        }
    }

    /* Anchor index 0 MSB must be 0 (index 0 in 0..7) */
    if (best_idx[0] >= 8U) {
        for (int c = 0; c < 4; ++c) {
            rmj_u8 t = best_e0[c]; best_e0[c] = best_e1[c]; best_e1[c] = t;
        }
        rmj_u8 tp = best_p0; best_p0 = best_p1; best_p1 = tp;
        for (int i = 0; i < 16; ++i) best_idx[i] = (rmj_u8)(15U - best_idx[i]);
    }

    memset(out, 0, 16U);
    int pos = 0;
    bc7_write_bits(out, &pos, 0x40U, 7); /* Mode 6 tag: bit 6 set */
    for (int c = 0; c < 4; ++c) {
        bc7_write_bits(out, &pos, best_e0[c], 7);
        bc7_write_bits(out, &pos, best_e1[c], 7);
    }
    bc7_write_bits(out, &pos, best_p0, 1);
    bc7_write_bits(out, &pos, best_p1, 1);
    bc7_write_bits(out, &pos, best_idx[0], 3);
    for (int i = 1; i < 16; ++i) {
        bc7_write_bits(out, &pos, best_idx[i], 4);
    }
}

rmj_result rmj_tex_encode_rgba8(const rmj_allocator* alloc, const rmj_tex_image* src_rgba8,
                                rmj_tex_format target_fmt, rmj_tex_image* out_img) {
    if (!src_rgba8 || !out_img || !src_rgba8->data ||
        src_rgba8->width == 0U || src_rgba8->height == 0U ||
        src_rgba8->width > RMJ_TEX_MAX_DIM || src_rgba8->height > RMJ_TEX_MAX_DIM ||
        src_rgba8->mip_count == 0U || src_rgba8->mip_count > RMJ_TEX_MAX_MIPS ||
        src_rgba8->mips[0].width != src_rgba8->width ||
        src_rgba8->mips[0].height != src_rgba8->height ||
        (src_rgba8->format != RMJ_TEX_FMT_RGBA8_UNORM &&
         src_rgba8->format != RMJ_TEX_FMT_RGBA8_SRGB)) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_u32 exp_w = src_rgba8->width, exp_h = src_rgba8->height;
    for (rmj_u32 m = 0U; m < src_rgba8->mip_count; ++m) {
        if (src_rgba8->mips[m].width != exp_w || src_rgba8->mips[m].height != exp_h) {
            return RMJ_ERR_INVALID_ARG;
        }
        exp_w = (exp_w > 1U) ? (exp_w >> 1U) : 1U;
        exp_h = (exp_h > 1U) ? (exp_h >> 1U) : 1U;
    }
    memset(out_img, 0, sizeof(*out_img));

    switch (target_fmt) {
        case RMJ_TEX_FMT_BC1_UNORM:
        case RMJ_TEX_FMT_BC1_SRGB:
        case RMJ_TEX_FMT_BC1_RGB_UNORM:
        case RMJ_TEX_FMT_BC1_RGB_SRGB:
        case RMJ_TEX_FMT_BC3_UNORM:
        case RMJ_TEX_FMT_BC3_SRGB:
        case RMJ_TEX_FMT_BC4_UNORM:
        case RMJ_TEX_FMT_BC5_UNORM:
        case RMJ_TEX_FMT_BC7_UNORM:
        case RMJ_TEX_FMT_BC7_SRGB:
            break;
        case RMJ_TEX_FMT_ASTC_4X4_UNORM:
        case RMJ_TEX_FMT_ASTC_4X4_SRGB:
        case RMJ_TEX_FMT_ETC2_RGBA8_UNORM:
        case RMJ_TEX_FMT_ETC2_RGBA8_SRGB:
            return RMJ_ERR_CAPABILITY_MISSING;
        default:
            return RMJ_ERR_INVALID_ARG;
    }

    rmj_usize total_bytes = 0U;
    for (rmj_u32 m = 0U; m < src_rgba8->mip_count; ++m) {
        const rmj_tex_mip_level* sm = &src_rgba8->mips[m];
        rmj_usize exp_src = rmj_tex_mip_size_bytes(src_rgba8->format, sm->width, sm->height);
        rmj_usize dst_sz = rmj_tex_mip_size_bytes(target_fmt, sm->width, sm->height);
        if (exp_src == 0U || dst_sz == 0U || sm->data_size != (rmj_u64)exp_src ||
            sm->data_offset > (rmj_u64)src_rgba8->data_size ||
            sm->data_size > (rmj_u64)src_rgba8->data_size - sm->data_offset ||
            total_bytes > SIZE_MAX - dst_sz) {
            return RMJ_ERR_INVALID_ARG;
        }
        out_img->mips[m].width = sm->width;
        out_img->mips[m].height = sm->height;
        out_img->mips[m].data_offset = (rmj_u64)total_bytes;
        out_img->mips[m].data_size = (rmj_u64)dst_sz;
        total_bytes += dst_sz;
    }

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_u8* buf = (rmj_u8*)rmj_alloc_aligned(a, total_bytes, 16U, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    if (!buf) {
        memset(out_img, 0, sizeof(*out_img));
        return RMJ_ERR_OUT_OF_MEMORY;
    }

    const rmj_u32 bbytes = rmj_tex_format_block_bytes(target_fmt);
    for (rmj_u32 m = 0U; m < src_rgba8->mip_count; ++m) {
        const rmj_tex_mip_level* sm = &src_rgba8->mips[m];
        const rmj_u8* src_px = src_rgba8->data + (rmj_usize)sm->data_offset;
        rmj_u8* dst = buf + (rmj_usize)out_img->mips[m].data_offset;
        const rmj_u32 bw = (sm->width + 3U) / 4U;
        const rmj_u32 bh = (sm->height + 3U) / 4U;

        for (rmj_u32 by = 0U; by < bh; ++by) {
            for (rmj_u32 bx = 0U; bx < bw; ++bx) {
                rmj_u8 block[64];
                rmj_u8 rvals[16], gvals[16], avals[16];
                for (rmj_u32 py = 0U; py < 4U; ++py) {
                    rmj_u32 sy = by * 4U + py;
                    if (sy >= sm->height) sy = sm->height - 1U;
                    for (rmj_u32 px = 0U; px < 4U; ++px) {
                        rmj_u32 sx = bx * 4U + px;
                        if (sx >= sm->width) sx = sm->width - 1U;
                        const rmj_u8* sp = src_px + ((rmj_usize)sy * sm->width + sx) * 4U;
                        rmj_u32 idx = py * 4U + px;
                        memcpy(block + idx * 4U, sp, 4U);
                        rvals[idx] = sp[0];
                        gvals[idx] = sp[1];
                        avals[idx] = sp[3];
                    }
                }
                rmj_u8* bo = dst + ((rmj_usize)by * bw + bx) * bbytes;
                switch (target_fmt) {
                    case RMJ_TEX_FMT_BC1_UNORM:
                    case RMJ_TEX_FMT_BC1_SRGB:
                        bc1_encode_block(block, true, bo);
                        break;
                    case RMJ_TEX_FMT_BC1_RGB_UNORM:
                    case RMJ_TEX_FMT_BC1_RGB_SRGB:
                        bc1_encode_block(block, false, bo);
                        break;
                    case RMJ_TEX_FMT_BC3_UNORM:
                    case RMJ_TEX_FMT_BC3_SRGB:
                        bc4_encode_block(avals, bo);
                        bc1_encode_block(block, false, bo + 8);
                        break;
                    case RMJ_TEX_FMT_BC4_UNORM:
                        bc4_encode_block(rvals, bo);
                        break;
                    case RMJ_TEX_FMT_BC5_UNORM:
                        bc4_encode_block(rvals, bo);
                        bc4_encode_block(gvals, bo + 8);
                        break;
                    case RMJ_TEX_FMT_BC7_UNORM:
                    case RMJ_TEX_FMT_BC7_SRGB:
                        bc7_encode_mode6_block(block, bo);
                        break;
                    default:
                        break;
                }
            }
        }
    }

    out_img->format = target_fmt;
    out_img->width = src_rgba8->width;
    out_img->height = src_rgba8->height;
    out_img->mip_count = src_rgba8->mip_count;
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
    rmj_u32 ew = img->width, eh = img->height;
    for (rmj_u32 m = 0U; m < img->mip_count; ++m) {
        const rmj_tex_mip_level* ml = &img->mips[m];
        rmj_usize exp_sz = rmj_tex_mip_size_bytes(img->format, ml->width, ml->height);
        if (ml->width != ew || ml->height != eh || exp_sz == 0U ||
            ml->data_size != (rmj_u64)exp_sz ||
            ml->data_offset > (rmj_u64)img->data_size ||
            ml->data_size > (rmj_u64)img->data_size - ml->data_offset) {
            return RMJ_ERR_INVALID_ARG;
        }
        for (rmj_u32 p = 0U; p < m; ++p) {
            rmj_u64 a0 = img->mips[p].data_offset, a1 = a0 + img->mips[p].data_size;
            rmj_u64 b0 = ml->data_offset, b1 = b0 + ml->data_size;
            if (a0 < b1 && b0 < a1) return RMJ_ERR_INVALID_ARG;
        }
        ew = (ew > 1U) ? (ew >> 1U) : 1U;
        eh = (eh > 1U) ? (eh >> 1U) : 1U;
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
        mips == 0U || mips > RMJ_TEX_MAX_MIPS ||
        mips > rmj_tex_calc_mip_count(w, h)) {
        return RMJ_ERR_CORRUPT_DATA;
    }

    rmj_u64 max_end = 0ULL;
    rmj_u32 ew = w, eh = h;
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
        if (ml->width != ew || ml->height != eh || exp_sz == 0U ||
            ml->data_size != (rmj_u64)exp_sz ||
            ml->data_offset > UINT64_MAX - ml->data_size) {
            memset(out_img, 0, sizeof(*out_img));
            return RMJ_ERR_CORRUPT_DATA;
        }
        rmj_u64 end = ml->data_offset + ml->data_size;
        for (rmj_u32 p = 0U; p < m; ++p) {
            rmj_u64 a0 = out_img->mips[p].data_offset, a1 = a0 + out_img->mips[p].data_size;
            if (a0 < end && ml->data_offset < a1) {
                memset(out_img, 0, sizeof(*out_img));
                return RMJ_ERR_CORRUPT_DATA;
            }
        }
        if (end > max_end) max_end = end;
        ew = (ew > 1U) ? (ew >> 1U) : 1U;
        eh = (eh > 1U) ? (eh >> 1U) : 1U;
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
    if (!src || !out_tail || !src->data ||
        src->mip_count == 0U || src->mip_count > RMJ_TEX_MAX_MIPS ||
        start_mip >= src->mip_count) {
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
    if (total == 0U) {
        memset(out_tail, 0, sizeof(*out_tail));
        return RMJ_ERR_CORRUPT_DATA;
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

    rmj_u32 vk_fmt    = rd_u32_le(data + 12U);
    rmj_u32 type_size = rd_u32_le(data + 16U);
    rmj_u32 width     = rd_u32_le(data + 20U);
    rmj_u32 height    = rd_u32_le(data + 24U);
    rmj_u32 depth     = rd_u32_le(data + 28U);
    rmj_u32 layers    = rd_u32_le(data + 32U);
    rmj_u32 faces     = rd_u32_le(data + 36U);
    rmj_u32 levels    = rd_u32_le(data + 40U);
    rmj_u32 sc        = rd_u32_le(data + 44U);
    rmj_u32 dfd_off   = rd_u32_le(data + 48U);
    rmj_u32 dfd_len   = rd_u32_le(data + 52U);
    rmj_u32 kvd_off   = rd_u32_le(data + 56U);
    rmj_u32 kvd_len   = rd_u32_le(data + 60U);
    rmj_u64 sgd_off   = rd_u64_le(data + 64U);
    rmj_u64 sgd_len   = rd_u64_le(data + 72U);

    if (type_size == 0U || width == 0U || height == 0U ||
        width > RMJ_TEX_MAX_DIM || height > RMJ_TEX_MAX_DIM) {
        return RMJ_ERR_CORRUPT_DATA;
    }
    rmj_u32 eff_levels = (levels == 0U) ? 1U : levels;
    if (eff_levels > RMJ_TEX_MAX_MIPS || eff_levels > rmj_tex_calc_mip_count(width, height) ||
        (faces != 1U && faces != 6U) || kvd_len > RMJ_KTX2_MAX_KVD_BYTES) {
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

    bool dfd_is_basisu = false;
    if (dfd_len >= 13U) {
        rmj_u8 color_model = data[(rmj_usize)dfd_off + 12U];
        dfd_is_basisu = (color_model == 163U /* ETC1S */ || color_model == 166U /* UASTC */);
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
    out_info->needs_basisu_transcode = (sc == RMJ_KTX2_SC_BASISLZ || (vk_fmt == 0U && dfd_is_basisu));
#ifdef RMJ_HAVE_ZSTD
    out_info->has_zstd_support = true;
#else
    out_info->has_zstd_support = false;
#endif
#ifdef RMJ_HAVE_ZLIB
    out_info->has_zlib_support = true;
#else
    out_info->has_zlib_support = false;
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
        info.supercompression != RMJ_KTX2_SC_ZSTD &&
        info.supercompression != RMJ_KTX2_SC_ZLIB) {
        return RMJ_ERR_UNSUPPORTED_VERSION;
    }
#ifndef RMJ_HAVE_ZSTD
    if (info.supercompression == RMJ_KTX2_SC_ZSTD) {
        return RMJ_ERR_CAPABILITY_MISSING;
    }
#endif
#ifndef RMJ_HAVE_ZLIB
    if (info.supercompression == RMJ_KTX2_SC_ZLIB) {
        return RMJ_ERR_CAPABILITY_MISSING;
    }
#endif

    if (rd_u32_le(data + 16U) != 1U) {
        return RMJ_ERR_CORRUPT_DATA;
    }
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
#ifdef RMJ_HAVE_ZLIB
        else if (info.supercompression == RMJ_KTX2_SC_ZLIB) {
            uLongf got = (uLongf)dst_sz;
            int zrc = uncompress(dst, &got, data + (rmj_usize)boff, (uLong)blen);
            if (zrc != Z_OK || (rmj_usize)got != dst_sz) {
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

static rmj_u32 ktx2_color_model(rmj_tex_format fmt) {
    switch (fmt) {
        case RMJ_TEX_FMT_RGBA8_UNORM:
        case RMJ_TEX_FMT_RGBA8_SRGB:       return 1U;   /* KHR_DF_MODEL_RGBSDA */
        case RMJ_TEX_FMT_BC1_UNORM:
        case RMJ_TEX_FMT_BC1_SRGB:
        case RMJ_TEX_FMT_BC1_RGB_UNORM:
        case RMJ_TEX_FMT_BC1_RGB_SRGB:     return 128U; /* KHR_DF_MODEL_BC1A */
        case RMJ_TEX_FMT_BC3_UNORM:
        case RMJ_TEX_FMT_BC3_SRGB:         return 130U; /* KHR_DF_MODEL_BC3 */
        case RMJ_TEX_FMT_BC4_UNORM:        return 131U; /* KHR_DF_MODEL_BC4 */
        case RMJ_TEX_FMT_BC5_UNORM:        return 132U; /* KHR_DF_MODEL_BC5 */
        case RMJ_TEX_FMT_BC7_UNORM:
        case RMJ_TEX_FMT_BC7_SRGB:         return 134U; /* KHR_DF_MODEL_BC7 */
        case RMJ_TEX_FMT_ETC2_RGBA8_UNORM:
        case RMJ_TEX_FMT_ETC2_RGBA8_SRGB:  return 161U; /* KHR_DF_MODEL_ETC2 */
        case RMJ_TEX_FMT_ASTC_4X4_UNORM:
        case RMJ_TEX_FMT_ASTC_4X4_SRGB:    return 162U; /* KHR_DF_MODEL_ASTC */
        default:                           return 0U;
    }
}

static rmj_usize ktx2_dfd_size(rmj_tex_format fmt) {
    rmj_usize nsamples = 1U;
    if (fmt == RMJ_TEX_FMT_RGBA8_UNORM || fmt == RMJ_TEX_FMT_RGBA8_SRGB) nsamples = 4U;
    else if (fmt == RMJ_TEX_FMT_BC3_UNORM || fmt == RMJ_TEX_FMT_BC3_SRGB ||
             fmt == RMJ_TEX_FMT_BC5_UNORM ||
             fmt == RMJ_TEX_FMT_ETC2_RGBA8_UNORM || fmt == RMJ_TEX_FMT_ETC2_RGBA8_SRGB) nsamples = 2U;
    return 4U + 24U + nsamples * 16U;
}

static void ktx2_write_dfd_sample(rmj_u8* s, rmj_u32 bit_off, rmj_u32 bit_len_minus1,
                                  rmj_u8 chan_id, rmj_u32 sample_upper) {
    memset(s, 0, 16U);
    s[0] = (rmj_u8)(bit_off & 0xFFU);
    s[1] = (rmj_u8)((bit_off >> 8U) & 0xFFU);
    s[2] = (rmj_u8)bit_len_minus1;
    s[3] = chan_id;
    wr_u32_le(s + 8U, 0U);
    wr_u32_le(s + 12U, sample_upper);
}

static void ktx2_build_basic_dfd(rmj_tex_format fmt, rmj_u8* dst) {
    const rmj_usize total = ktx2_dfd_size(fmt);
    const rmj_u32 blk_sz = (rmj_u32)(total - 4U);
    const rmj_u32 bbytes = rmj_tex_format_block_bytes(fmt);
    const bool is_bc = rmj_tex_format_is_block_compressed(fmt);

    memset(dst, 0, total);
    wr_u32_le(dst + 0U, (rmj_u32)total);
    wr_u32_le(dst + 4U, 0U); /* vendorId=0, descriptorType=BASICFORMAT(0) */
    wr_u32_le(dst + 8U, 2U | (blk_sz << 16U)); /* version=2, blockSize */
    dst[12] = (rmj_u8)ktx2_color_model(fmt);
    dst[13] = 1U; /* KHR_DF_PRIMARIES_BT709 */
    dst[14] = rmj_tex_format_is_srgb(fmt) ? 2U : 1U; /* SRGB / LINEAR */
    dst[15] = 0U; /* ALPHA_STRAIGHT */
    dst[16] = is_bc ? 3U : 0U; /* texelBlockDimension0 - 1 */
    dst[17] = is_bc ? 3U : 0U; /* texelBlockDimension1 - 1 */
    dst[20] = (rmj_u8)bbytes;  /* bytesPlane[0] */

    rmj_u8* sp = dst + 28U;
    if (fmt == RMJ_TEX_FMT_RGBA8_UNORM || fmt == RMJ_TEX_FMT_RGBA8_SRGB) {
        ktx2_write_dfd_sample(sp + 0U,  0U,  7U, 0U,  255U);
        ktx2_write_dfd_sample(sp + 16U, 8U,  7U, 1U,  255U);
        ktx2_write_dfd_sample(sp + 32U, 16U, 7U, 2U,  255U);
        ktx2_write_dfd_sample(sp + 48U, 24U, 7U, 15U, 255U);
    } else if (fmt == RMJ_TEX_FMT_BC3_UNORM || fmt == RMJ_TEX_FMT_BC3_SRGB ||
               fmt == RMJ_TEX_FMT_ETC2_RGBA8_UNORM || fmt == RMJ_TEX_FMT_ETC2_RGBA8_SRGB) {
        ktx2_write_dfd_sample(sp + 0U,  0U,  63U, 15U, UINT32_MAX); /* alpha */
        ktx2_write_dfd_sample(sp + 16U, 64U, 63U, 0U,  UINT32_MAX); /* color */
    } else if (fmt == RMJ_TEX_FMT_BC5_UNORM) {
        ktx2_write_dfd_sample(sp + 0U,  0U,  63U, 0U, UINT32_MAX);  /* R */
        ktx2_write_dfd_sample(sp + 16U, 64U, 63U, 1U, UINT32_MAX);  /* G */
    } else {
        ktx2_write_dfd_sample(sp + 0U, 0U, bbytes * 8U - 1U, 0U, UINT32_MAX);
    }
}

static rmj_usize align_up_sz(rmj_usize v, rmj_usize align) {
    if (align <= 1U) return v;
    rmj_usize rem = v % align;
    return rem ? (v + (align - rem)) : v;
}

rmj_result rmj_ktx2_write_memory_ex(const rmj_allocator* alloc, const rmj_tex_image* img,
                                    rmj_ktx2_supercomp sc, rmj_u8** out_buf, rmj_usize* out_size) {
    if (!img || !out_buf || !out_size || !img->data ||
        img->width == 0U || img->height == 0U ||
        img->width > RMJ_TEX_MAX_DIM || img->height > RMJ_TEX_MAX_DIM ||
        img->mip_count == 0U || img->mip_count > RMJ_TEX_MAX_MIPS ||
        img->mips[0].width != img->width || img->mips[0].height != img->height) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (sc != RMJ_KTX2_SC_NONE && sc != RMJ_KTX2_SC_ZSTD && sc != RMJ_KTX2_SC_ZLIB) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_u32 vk_fmt = rmj_tex_format_to_vk(img->format);
    if (vk_fmt == 0U) return RMJ_ERR_INVALID_ARG;
    *out_buf = NULL;
    *out_size = 0U;

#ifndef RMJ_HAVE_ZSTD
    if (sc == RMJ_KTX2_SC_ZSTD) return RMJ_ERR_CAPABILITY_MISSING;
#endif
#ifndef RMJ_HAVE_ZLIB
    if (sc == RMJ_KTX2_SC_ZLIB) return RMJ_ERR_CAPABILITY_MISSING;
#endif

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_u8* comp_bufs[RMJ_TEX_MAX_MIPS];
    rmj_usize comp_caps[RMJ_TEX_MAX_MIPS];
    rmj_usize comp_sizes[RMJ_TEX_MAX_MIPS];
    memset(comp_bufs, 0, sizeof(comp_bufs));
    memset(comp_caps, 0, sizeof(comp_caps));
    memset(comp_sizes, 0, sizeof(comp_sizes));

    rmj_result res = RMJ_OK;
    rmj_u32 ew = img->width, eh = img->height;
    for (rmj_u32 m = 0U; m < img->mip_count; ++m) {
        const rmj_tex_mip_level* ml = &img->mips[m];
        rmj_usize exp_sz = rmj_tex_mip_size_bytes(img->format, ml->width, ml->height);
        if (ml->width != ew || ml->height != eh || exp_sz == 0U ||
            ml->data_size != (rmj_u64)exp_sz ||
            ml->data_offset > (rmj_u64)img->data_size ||
            ml->data_size > (rmj_u64)img->data_size - ml->data_offset) {
            res = RMJ_ERR_INVALID_ARG;
            break;
        }
        ew = (ew > 1U) ? (ew >> 1U) : 1U;
        eh = (eh > 1U) ? (eh >> 1U) : 1U;
        if (sc == RMJ_KTX2_SC_ZSTD) {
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
        } else if (sc == RMJ_KTX2_SC_ZLIB) {
#ifdef RMJ_HAVE_ZLIB
            uLongf bound = compressBound((uLong)exp_sz);
            comp_bufs[m] = (rmj_u8*)rmj_alloc_aligned(a, (rmj_usize)bound, 16U, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
            if (!comp_bufs[m]) { res = RMJ_ERR_OUT_OF_MEMORY; break; }
            comp_caps[m] = (rmj_usize)bound;
            int zrc = compress2(comp_bufs[m], &bound,
                                img->data + (rmj_usize)ml->data_offset, (uLong)exp_sz, 6);
            if (zrc != Z_OK) { res = RMJ_ERR_CORRUPT_DATA; break; }
            comp_sizes[m] = (rmj_usize)bound;
#endif
        } else {
            comp_sizes[m] = exp_sz;
        }
    }

    const rmj_usize hdr_and_li = RMJ_KTX2_HEADER_BYTES + (rmj_usize)img->mip_count * RMJ_KTX2_LEVEL_BYTES;
    const rmj_usize dfd_off = hdr_and_li;
    const rmj_usize dfd_len = ktx2_dfd_size(img->format);
    const rmj_u32 bbytes = rmj_tex_format_block_bytes(img->format);
    const rmj_usize lvl_align = (sc == RMJ_KTX2_SC_NONE)
        ? ((bbytes == 4U) ? 4U : (bbytes == 8U) ? 8U : 16U)
        : 1U;

    rmj_usize total = dfd_off + dfd_len;
    rmj_usize level_offsets[RMJ_TEX_MAX_MIPS];
    memset(level_offsets, 0, sizeof(level_offsets));
    if (rmj_result_is_ok(res)) {
        for (rmj_u32 i = img->mip_count; i > 0U; --i) {
            rmj_u32 m = i - 1U;
            rmj_usize aligned = align_up_sz(total, lvl_align);
            if (aligned < total || aligned > RMJ_KTX2_MAX_FILE_BYTES ||
                comp_sizes[m] > RMJ_KTX2_MAX_FILE_BYTES - aligned) {
                res = RMJ_ERR_CAPACITY;
                break;
            }
            level_offsets[m] = aligned;
            total = aligned + comp_sizes[m];
        }
    }

    rmj_u8* out = NULL;
    if (rmj_result_is_ok(res)) {
        out = (rmj_u8*)rmj_alloc_aligned(a, total, 16U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
        if (!out) res = RMJ_ERR_OUT_OF_MEMORY;
    }

    if (rmj_result_is_ok(res)) {
        memset(out, 0, total);
        memcpy(out, RMJ_KTX2_ID, sizeof(RMJ_KTX2_ID));
        wr_u32_le(out + 12U, vk_fmt);
        wr_u32_le(out + 16U, 1U); /* typeSize */
        wr_u32_le(out + 20U, img->width);
        wr_u32_le(out + 24U, img->height);
        wr_u32_le(out + 28U, 0U); /* 2D */
        wr_u32_le(out + 32U, 0U); /* non-array */
        wr_u32_le(out + 36U, 1U); /* faces */
        wr_u32_le(out + 40U, img->mip_count);
        wr_u32_le(out + 44U, (rmj_u32)sc);
        wr_u32_le(out + 48U, (rmj_u32)dfd_off);
        wr_u32_le(out + 52U, (rmj_u32)dfd_len);

        ktx2_build_basic_dfd(img->format, out + dfd_off);

        for (rmj_u32 m = 0U; m < img->mip_count; ++m) {
            const rmj_u8* src_p = (sc != RMJ_KTX2_SC_NONE)
                ? comp_bufs[m] : (img->data + (rmj_usize)img->mips[m].data_offset);
            memcpy(out + level_offsets[m], src_p, comp_sizes[m]);
            rmj_u8* li = out + RMJ_KTX2_HEADER_BYTES + (rmj_usize)m * RMJ_KTX2_LEVEL_BYTES;
            wr_u64_le(li + 0U, (rmj_u64)level_offsets[m]);
            wr_u64_le(li + 8U, (rmj_u64)comp_sizes[m]);
            wr_u64_le(li + 16U, img->mips[m].data_size);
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

rmj_result rmj_ktx2_write_memory(const rmj_allocator* alloc, const rmj_tex_image* img,
                                 bool use_zstd, rmj_u8** out_buf, rmj_usize* out_size) {
    return rmj_ktx2_write_memory_ex(
        alloc, img, use_zstd ? RMJ_KTX2_SC_ZSTD : RMJ_KTX2_SC_NONE, out_buf, out_size);
}
