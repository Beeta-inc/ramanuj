#include "ramanuj/render/texture.h"
#include "ramanuj/core/alloc.h"
#include "ramanuj/core/log.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <zlib.h>

#define RMJ_TEX_MAX_FILE_BYTES (64ULL * 1024ULL * 1024ULL)

const char* rmj_tex_preset_name(rmj_tex_preset preset) {
    switch (preset) {
    case RMJ_TEX_PRESET_CHECKER_STUDIO:   return "CheckerStudio";
    case RMJ_TEX_PRESET_SLATE_STONE:      return "SlateStone";
    case RMJ_TEX_PRESET_BRUSHED_STEEL:    return "BrushedSteel";
    case RMJ_TEX_PRESET_OAK_TIMBER:       return "OakTimber";
    case RMJ_TEX_PRESET_TERRA_GRASS_ROCK: return "TerraGrassRock";
    case RMJ_TEX_PRESET_RED_BRICK:        return "RedBrick";
    case RMJ_TEX_PRESET_NONE:
    default:                              return "None";
    }
}

static inline u8 clamp_u8(f32 v) {
    i32 iv = (i32)(RMJ_CLAMP(v, 0.0f, 1.0f) * 255.0f + 0.5f);
    return (u8)RMJ_CLAMP(iv, 0, 255);
}

static inline f32 hash_periodic(i32 ix, i32 iy, i32 period, u32 seed) {
    i32 px = ((ix % period) + period) % period;
    i32 py = ((iy % period) + period) % period;
    u32 h = (u32)px * 374761393U + (u32)py * 668265263U + seed * 1442695041U;
    h = (h ^ (h >> 13)) * 1274126177U;
    h ^= (h >> 16);
    return (f32)(h & 0x00FFFFFFU) / 16777215.0f;
}

static f32 smooth_noise_periodic(f32 u, f32 v, i32 period, u32 seed) {
    f32 x = u * (f32)period;
    f32 y = v * (f32)period;
    i32 x0 = (i32)floorf(x);
    i32 y0 = (i32)floorf(y);
    f32 fx = x - (f32)x0;
    f32 fy = y - (f32)y0;
    f32 sx = fx * fx * (3.0f - 2.0f * fx);
    f32 sy = fy * fy * (3.0f - 2.0f * fy);

    f32 n00 = hash_periodic(x0,     y0,     period, seed);
    f32 n10 = hash_periodic(x0 + 1, y0,     period, seed);
    f32 n01 = hash_periodic(x0,     y0 + 1, period, seed);
    f32 n11 = hash_periodic(x0 + 1, y0 + 1, period, seed);
    f32 nx0 = n00 + (n10 - n00) * sx;
    f32 nx1 = n01 + (n11 - n01) * sx;
    return nx0 + (nx1 - nx0) * sy;
}

static f32 fbm_periodic(f32 u, f32 v, i32 base_period, u32 octaves, u32 seed) {
    f32 sum = 0.0f;
    f32 amp = 0.5f;
    f32 norm = 0.0f;
    i32 per = base_period;
    for (u32 o = 0; o < octaves; ++o) {
        sum += amp * smooth_noise_periodic(u, v, per, seed + o * 97U);
        norm += amp;
        amp *= 0.5f;
        per *= 2;
    }
    return norm > 0.0f ? (sum / norm) : 0.0f;
}

typedef struct pbr_sample_px {
    f32 r, g, b;
    f32 height;
    f32 roughness;
    f32 metallic;
    f32 ao;
    f32 er, eg, eb;
} pbr_sample_px;

static pbr_sample_px eval_preset_pixel(rmj_tex_preset preset, f32 u, f32 v) {
    pbr_sample_px p;
    memset(&p, 0, sizeof(p));
    p.ao = 1.0f;
    p.roughness = 0.65f;

    switch (preset) {
    case RMJ_TEX_PRESET_CHECKER_STUDIO: {
        i32 tx = (i32)floorf(u * 4.0f);
        i32 ty = (i32)floorf(v * 4.0f);
        f32 lx = fmodf(u * 4.0f, 1.0f);
        f32 ly = fmodf(v * 4.0f, 1.0f);
        f32 edge = RMJ_MIN(RMJ_MIN(lx, 1.0f - lx), RMJ_MIN(ly, 1.0f - ly));
        f32 bevel = RMJ_CLAMP(edge / 0.055f, 0.0f, 1.0f);
        bool light_sq = ((tx + ty) & 1) == 0;
        f32 micro = fbm_periodic(u, v, 8, 3, 101U);
        f32 c = (light_sq ? 0.80f : 0.24f) + (micro - 0.5f) * 0.05f;
        c *= (0.45f + 0.55f * bevel);
        p.r = c; p.g = c * 1.01f; p.b = c * 1.03f;
        p.height = 0.25f + 0.65f * bevel + micro * 0.08f;
        p.roughness = light_sq ? 0.34f : 0.58f;
        p.roughness = RMJ_CLAMP(p.roughness + (1.0f - bevel) * 0.25f, 0.08f, 0.95f);
        p.metallic = 0.02f;
        p.ao = 0.50f + 0.50f * bevel;
    } break;

    case RMJ_TEX_PRESET_SLATE_STONE: {
        f32 n_broad = fbm_periodic(u, v, 6, 3, 211U);
        f32 n_fine  = fbm_periodic(u, v, 16, 2, 503U);
        i32 ty = (i32)floorf(v * 2.0f);
        f32 tu = fmodf(u * 2.0f + ((ty & 1) ? 0.5f : 0.0f), 1.0f);
        f32 tv = fmodf(v * 2.0f, 1.0f);
        f32 edge = RMJ_MIN(RMJ_MIN(tu, 1.0f - tu), RMJ_MIN(tv, 1.0f - tv));
        f32 tile = RMJ_CLAMP((edge - 0.014f) / 0.022f, 0.0f, 1.0f);
        f32 tone = 0.24f + 0.09f * n_broad + 0.04f * n_fine;
        f32 grout = 0.14f + 0.03f * n_fine;
        f32 base = grout + (tone - grout) * tile;
        p.r = RMJ_CLAMP(base * 0.96f, 0.06f, 0.85f);
        p.g = RMJ_CLAMP(base * 1.00f, 0.06f, 0.88f);
        p.b = RMJ_CLAMP(base * 1.08f, 0.07f, 0.92f);
        p.height = 0.25f + 0.55f * tile + 0.12f * n_broad + 0.06f * n_fine;
        p.roughness = RMJ_CLAMP(0.56f + 0.18f * (1.0f - n_broad) + 0.18f * (1.0f - tile), 0.30f, 0.94f);
        p.metallic = 0.04f;
        p.ao = 0.55f + 0.45f * tile;
    } break;

    case RMJ_TEX_PRESET_BRUSHED_STEEL: {
        f32 streak_a = smooth_noise_periodic(u * 0.25f, v, 24, 907U);
        f32 streak_b = smooth_noise_periodic(u * 0.50f, v, 14, 919U);
        f32 patina   = fbm_periodic(u, v, 4, 2, 941U);
        f32 br = 0.50f * streak_a + 0.35f * streak_b + 0.15f * patina;
        p.r = RMJ_CLAMP(0.72f + 0.14f * br, 0.2f, 0.96f);
        p.g = RMJ_CLAMP(0.74f + 0.14f * br, 0.2f, 0.96f);
        p.b = RMJ_CLAMP(0.78f + 0.14f * br, 0.2f, 0.98f);
        p.height = 0.46f + 0.14f * streak_a + 0.10f * streak_b;
        p.roughness = RMJ_CLAMP(0.24f + 0.16f * (1.0f - br), 0.16f, 0.50f);
        p.metallic = 0.90f;
        p.ao = 0.86f + 0.14f * br;
    } break;

    case RMJ_TEX_PRESET_OAK_TIMBER: {
        f32 plank = fmodf(v * 4.0f, 1.0f);
        i32 plank_id = (i32)floorf(v * 4.0f);
        f32 seam = RMJ_CLAMP(RMJ_MIN(plank, 1.0f - plank) / 0.045f, 0.0f, 1.0f);
        f32 u_off = u + (f32)(plank_id & 3) * 0.37f;
        f32 warp = fbm_periodic(u_off, v, 4, 3, 1103U);
        f32 rings = sinf((v * 22.0f + warp * 5.2f + smooth_noise_periodic(u_off * 0.5f, v, 8, 1117U) * 1.6f) * RMJ_PI);
        f32 grain = 0.5f + 0.5f * rings;
        f32 plank_tint = 0.88f + 0.22f * hash_periodic(plank_id, 0, 8, 1151U);
        p.r = RMJ_CLAMP((0.36f + 0.24f * grain) * plank_tint * (0.35f + 0.65f * seam), 0.04f, 0.9f);
        p.g = RMJ_CLAMP((0.22f + 0.16f * grain) * plank_tint * (0.35f + 0.65f * seam), 0.03f, 0.8f);
        p.b = RMJ_CLAMP((0.11f + 0.08f * grain) * plank_tint * (0.35f + 0.65f * seam), 0.02f, 0.6f);
        p.height = (0.35f + 0.45f * grain + 0.15f * warp) * (0.3f + 0.7f * seam);
        p.roughness = RMJ_CLAMP(0.48f + 0.25f * (1.0f - grain) + 0.2f * (1.0f - seam), 0.25f, 0.95f);
        p.metallic = 0.0f;
        p.ao = 0.35f + 0.65f * seam;
    } break;

    case RMJ_TEX_PRESET_TERRA_GRASS_ROCK: {
        f32 macro = fbm_periodic(u, v, 4, 4, 1301U);
        f32 tuft  = fbm_periodic(u, v, 16, 3, 1327U);
        f32 rock_mask = RMJ_CLAMP((macro - 0.56f) / 0.24f, 0.0f, 1.0f);
        f32 grass_r = 0.17f + 0.14f * tuft;
        f32 grass_g = 0.38f + 0.22f * tuft;
        f32 grass_b = 0.13f + 0.08f * tuft;
        f32 rock_r  = 0.36f + 0.18f * tuft;
        f32 rock_g  = 0.34f + 0.16f * tuft;
        f32 rock_b  = 0.31f + 0.14f * tuft;
        p.r = grass_r + (rock_r - grass_r) * rock_mask;
        p.g = grass_g + (rock_g - grass_g) * rock_mask;
        p.b = grass_b + (rock_b - grass_b) * rock_mask;
        p.height = 0.30f + 0.45f * macro + 0.25f * tuft;
        p.roughness = RMJ_CLAMP(0.78f - 0.14f * rock_mask + 0.12f * (1.0f - tuft), 0.35f, 0.96f);
        p.metallic = 0.0f;
        p.ao = 0.55f + 0.45f * tuft;
    } break;

    case RMJ_TEX_PRESET_RED_BRICK: {
        f32 rows = 6.0f;
        f32 cols = 3.0f;
        i32 row_i = (i32)floorf(v * rows);
        f32 u_shifted = u * cols + ((row_i & 1) ? 0.5f : 0.0f);
        i32 col_i = (i32)floorf(u_shifted);
        f32 lu = fmodf(u_shifted, 1.0f);
        f32 lv = fmodf(v * rows, 1.0f);
        f32 mu = RMJ_MIN(lu, 1.0f - lu);
        f32 mv = RMJ_MIN(lv, 1.0f - lv);
        f32 brick_u = RMJ_CLAMP((mu - 0.045f) / 0.03f, 0.0f, 1.0f);
        f32 brick_v = RMJ_CLAMP((mv - 0.085f) / 0.04f, 0.0f, 1.0f);
        f32 brick_mask = brick_u * brick_v;
        f32 clay_var = hash_periodic(col_i, row_i, 12, 1601U);
        f32 grit = fbm_periodic(u, v, 12, 3, 1621U);
        f32 br_r = 0.52f + 0.18f * clay_var + 0.08f * grit;
        f32 br_g = 0.19f + 0.08f * clay_var + 0.05f * grit;
        f32 br_b = 0.14f + 0.06f * clay_var + 0.04f * grit;
        f32 mort = 0.56f + 0.12f * grit;
        p.r = mort + (br_r - mort) * brick_mask;
        p.g = mort * 0.98f + (br_g - mort * 0.98f) * brick_mask;
        p.b = mort * 0.93f + (br_b - mort * 0.93f) * brick_mask;
        p.height = 0.20f + 0.65f * brick_mask + 0.15f * grit;
        p.roughness = RMJ_CLAMP(0.88f - 0.16f * brick_mask + 0.08f * grit, 0.4f, 0.96f);
        p.metallic = 0.0f;
        p.ao = 0.42f + 0.58f * brick_mask;
    } break;

    case RMJ_TEX_PRESET_NONE:
    default:
        p.r = 1.0f; p.g = 1.0f; p.b = 1.0f;
        p.height = 0.5f;
        p.roughness = 1.0f;
        p.metallic = 1.0f;
        p.ao = 1.0f;
        break;
    }
    return p;
}

bool rmj_tex_synthesize_preset(
    rmj_tex_preset preset,
    rmj_tex_channel_kind channel,
    u32 width,
    u32 height,
    u8** out_rgba8
) {
    if (!out_rgba8 || width == 0 || height == 0 || width > RMJ_TEX_MAX_DIM || height > RMJ_TEX_MAX_DIM) {
        return false;
    }
    size_t px_count = (size_t)width * (size_t)height;
    u8* rgba = (u8*)rmj_alloc(RMJ_MEM_RENDER, px_count * 4U);
    if (!rgba) return false;

    f32* heights = NULL;
    if (channel == RMJ_TEX_CHAN_NORMAL) {
        heights = (f32*)rmj_alloc(RMJ_MEM_RENDER, px_count * sizeof(f32));
        if (!heights) {
            rmj_free(RMJ_MEM_RENDER, rgba);
            return false;
        }
    }

    for (u32 y = 0; y < height; ++y) {
        f32 v = ((f32)y + 0.5f) / (f32)height;
        for (u32 x = 0; x < width; ++x) {
            f32 u = ((f32)x + 0.5f) / (f32)width;
            pbr_sample_px s = eval_preset_pixel(preset, u, v);
            size_t idx = ((size_t)y * (size_t)width + (size_t)x);
            if (heights) {
                heights[idx] = s.height;
                continue;
            }
            size_t off = idx * 4U;
            switch (channel) {
            case RMJ_TEX_CHAN_ALBEDO:
                rgba[off + 0] = clamp_u8(s.r);
                rgba[off + 1] = clamp_u8(s.g);
                rgba[off + 2] = clamp_u8(s.b);
                rgba[off + 3] = 255;
                break;
            case RMJ_TEX_CHAN_MR:
                rgba[off + 0] = 255;
                rgba[off + 1] = clamp_u8(s.roughness);
                rgba[off + 2] = clamp_u8(s.metallic);
                rgba[off + 3] = 255;
                break;
            case RMJ_TEX_CHAN_AO: {
                u8 aov = clamp_u8(s.ao);
                rgba[off + 0] = aov;
                rgba[off + 1] = aov;
                rgba[off + 2] = aov;
                rgba[off + 3] = 255;
            } break;
            case RMJ_TEX_CHAN_EMISSIVE:
                rgba[off + 0] = clamp_u8(s.er);
                rgba[off + 1] = clamp_u8(s.eg);
                rgba[off + 2] = clamp_u8(s.eb);
                rgba[off + 3] = 255;
                break;
            case RMJ_TEX_CHAN_NORMAL:
            default:
                rgba[off + 0] = 128;
                rgba[off + 1] = 128;
                rgba[off + 2] = 255;
                rgba[off + 3] = 255;
                break;
            }
        }
    }

    if (heights) {
        f32 strength = 1.15f;
        if (preset == RMJ_TEX_PRESET_BRUSHED_STEEL) strength = 0.40f;
        else if (preset == RMJ_TEX_PRESET_SLATE_STONE) strength = 0.85f;
        for (u32 y = 0; y < height; ++y) {
            u32 ym = (y + height - 1U) % height;
            u32 yp = (y + 1U) % height;
            for (u32 x = 0; x < width; ++x) {
                u32 xm = (x + width - 1U) % width;
                u32 xp = (x + 1U) % width;
                f32 tl = heights[(size_t)ym * width + xm];
                f32 t  = heights[(size_t)ym * width + x];
                f32 tr = heights[(size_t)ym * width + xp];
                f32 l  = heights[(size_t)y  * width + xm];
                f32 r  = heights[(size_t)y  * width + xp];
                f32 bl = heights[(size_t)yp * width + xm];
                f32 b  = heights[(size_t)yp * width + x];
                f32 br = heights[(size_t)yp * width + xp];

                f32 dX = (tr + 2.0f * r + br) - (tl + 2.0f * l + bl);
                f32 dY = (bl + 2.0f * b + br) - (tl + 2.0f * t + tr);
                rmj_vec3 n = rmj_v3_norm(rmj_v3(-dX * strength, -dY * strength, 1.0f));
                size_t off = ((size_t)y * (size_t)width + (size_t)x) * 4U;
                rgba[off + 0] = clamp_u8(n.x * 0.5f + 0.5f);
                rgba[off + 1] = clamp_u8(n.y * 0.5f + 0.5f);
                rgba[off + 2] = clamp_u8(n.z * 0.5f + 0.5f);
                rgba[off + 3] = 255;
            }
        }
        rmj_free(RMJ_MEM_RENDER, heights);
    }

    *out_rgba8 = rgba;
    return true;
}

static bool read_entire_file_bounded(const char* filepath, u8** out_buf, size_t* out_size) {
    FILE* f = fopen(filepath, "rb");
    if (!f) return false;
    if (fseek(f, 0, SEEK_END) != 0) {
        fclose(f);
        return false;
    }
    long fsz = ftell(f);
    if (fsz <= 0 || (u64)fsz > RMJ_TEX_MAX_FILE_BYTES) {
        fclose(f);
        return false;
    }
    rewind(f);
    u8* buf = (u8*)rmj_alloc(RMJ_MEM_RENDER, (size_t)fsz);
    if (!buf) {
        fclose(f);
        return false;
    }
    if (fread(buf, 1, (size_t)fsz, f) != (size_t)fsz) {
        rmj_free(RMJ_MEM_RENDER, buf);
        fclose(f);
        return false;
    }
    fclose(f);
    *out_buf = buf;
    *out_size = (size_t)fsz;
    return true;
}

static inline u32 read_be32(const u8* p) {
    return ((u32)p[0] << 24) | ((u32)p[1] << 16) | ((u32)p[2] << 8) | (u32)p[3];
}

static inline u16 read_le16(const u8* p) {
    return (u16)((u16)p[0] | ((u16)p[1] << 8));
}

static inline u32 read_le32(const u8* p) {
    return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

static inline u8 paeth_predictor(u8 a, u8 b, u8 c) {
    i32 p = (i32)a + (i32)b - (i32)c;
    i32 pa = abs(p - (i32)a);
    i32 pb = abs(p - (i32)b);
    i32 pc = abs(p - (i32)c);
    if (pa <= pb && pa <= pc) return a;
    if (pb <= pc) return b;
    return c;
}

static bool decode_png_mem(const u8* data, size_t len, u32* out_w, u32* out_h, u8** out_rgba8) {
    static const u8 sig[8] = {137, 80, 78, 71, 13, 10, 26, 10};
    if (len < 33 || memcmp(data, sig, 8) != 0) return false;

    u32 w = 0, h = 0;
    u8 bit_depth = 0, color_type = 0, interlace = 0;
    bool got_ihdr = false;

    u8 palette[256 * 4];
    memset(palette, 255, sizeof(palette));
    u32 palette_cnt = 0;

    u8* idat = NULL;
    size_t idat_len = 0, idat_cap = 0;

    size_t pos = 8;
    while (pos + 12 <= len) {
        u32 clen = read_be32(data + pos);
        const u8* ctype = data + pos + 4;
        if ((u64)pos + 12ULL + (u64)clen > (u64)len) {
            rmj_free(RMJ_MEM_RENDER, idat);
            return false;
        }
        const u8* cdata = data + pos + 8;

        if (memcmp(ctype, "IHDR", 4) == 0 && clen == 13) {
            w = read_be32(cdata + 0);
            h = read_be32(cdata + 4);
            bit_depth = cdata[8];
            color_type = cdata[9];
            interlace = cdata[12];
            got_ihdr = true;
            if (w == 0 || h == 0 || w > RMJ_TEX_MAX_DIM || h > RMJ_TEX_MAX_DIM ||
                bit_depth != 8 || interlace != 0) {
                rmj_free(RMJ_MEM_RENDER, idat);
                return false;
            }
        } else if (memcmp(ctype, "PLTE", 4) == 0 && (clen % 3) == 0) {
            palette_cnt = RMJ_MIN(clen / 3U, 256U);
            for (u32 i = 0; i < palette_cnt; ++i) {
                palette[i * 4 + 0] = cdata[i * 3 + 0];
                palette[i * 4 + 1] = cdata[i * 3 + 1];
                palette[i * 4 + 2] = cdata[i * 3 + 2];
            }
        } else if (memcmp(ctype, "tRNS", 4) == 0 && color_type == 3) {
            u32 tr_cnt = RMJ_MIN(clen, palette_cnt);
            for (u32 i = 0; i < tr_cnt; ++i) {
                palette[i * 4 + 3] = cdata[i];
            }
        } else if (memcmp(ctype, "IDAT", 4) == 0 && clen > 0) {
            if (idat_len + clen > idat_cap) {
                size_t new_cap = idat_cap ? idat_cap * 2U : 4096U;
                while (new_cap < idat_len + clen) new_cap *= 2U;
                if (new_cap > RMJ_TEX_MAX_FILE_BYTES) {
                    rmj_free(RMJ_MEM_RENDER, idat);
                    return false;
                }
                u8* nb = (u8*)rmj_realloc(RMJ_MEM_RENDER, idat, new_cap);
                if (!nb) {
                    rmj_free(RMJ_MEM_RENDER, idat);
                    return false;
                }
                idat = nb;
                idat_cap = new_cap;
            }
            memcpy(idat + idat_len, cdata, clen);
            idat_len += clen;
        } else if (memcmp(ctype, "IEND", 4) == 0) {
            break;
        }
        pos += 12U + clen;
    }

    if (!got_ihdr || !idat || idat_len == 0) {
        rmj_free(RMJ_MEM_RENDER, idat);
        return false;
    }

    u32 spp = 0;
    switch (color_type) {
    case 0: spp = 1; break; /* Gray */
    case 2: spp = 3; break; /* RGB */
    case 3: spp = 1; break; /* Indexed */
    case 4: spp = 2; break; /* Gray+Alpha */
    case 6: spp = 4; break; /* RGBA */
    default:
        rmj_free(RMJ_MEM_RENDER, idat);
        return false;
    }

    size_t row_bytes = (size_t)w * spp;
    size_t raw_size = ((size_t)row_bytes + 1U) * (size_t)h;
    u8* raw = (u8*)rmj_alloc(RMJ_MEM_RENDER, raw_size);
    if (!raw) {
        rmj_free(RMJ_MEM_RENDER, idat);
        return false;
    }

    uLongf dest_len = (uLongf)raw_size;
    int zrc = uncompress(raw, &dest_len, idat, (uLong)idat_len);
    rmj_free(RMJ_MEM_RENDER, idat);
    if (zrc != Z_OK || dest_len != (uLongf)raw_size) {
        rmj_free(RMJ_MEM_RENDER, raw);
        return false;
    }

    u8* rgba = (u8*)rmj_alloc(RMJ_MEM_RENDER, (size_t)w * h * 4U);
    u8* prev_row = (u8*)rmj_calloc(RMJ_MEM_RENDER, 1, row_bytes);
    u8* cur_row  = (u8*)rmj_alloc(RMJ_MEM_RENDER, row_bytes);
    if (!rgba || !prev_row || !cur_row) {
        rmj_free(RMJ_MEM_RENDER, raw);
        rmj_free(RMJ_MEM_RENDER, rgba);
        rmj_free(RMJ_MEM_RENDER, prev_row);
        rmj_free(RMJ_MEM_RENDER, cur_row);
        return false;
    }

    for (u32 y = 0; y < h; ++y) {
        const u8* scan = raw + (size_t)y * (row_bytes + 1U);
        u8 ftype = scan[0];
        const u8* src = scan + 1;
        for (size_t x = 0; x < row_bytes; ++x) {
            u8 a = (x >= spp) ? cur_row[x - spp] : 0;
            u8 b = prev_row[x];
            u8 c = (x >= spp) ? prev_row[x - spp] : 0;
            u8 val = src[x];
            switch (ftype) {
            case 0: cur_row[x] = val; break;
            case 1: cur_row[x] = (u8)(val + a); break;
            case 2: cur_row[x] = (u8)(val + b); break;
            case 3: cur_row[x] = (u8)(val + (u8)(((u32)a + (u32)b) >> 1)); break;
            case 4: cur_row[x] = (u8)(val + paeth_predictor(a, b, c)); break;
            default:
                rmj_free(RMJ_MEM_RENDER, raw);
                rmj_free(RMJ_MEM_RENDER, rgba);
                rmj_free(RMJ_MEM_RENDER, prev_row);
                rmj_free(RMJ_MEM_RENDER, cur_row);
                return false;
            }
        }
        u8* dst = rgba + (size_t)y * (size_t)w * 4U;
        for (u32 x = 0; x < w; ++x) {
            if (color_type == 0) {
                dst[x * 4 + 0] = dst[x * 4 + 1] = dst[x * 4 + 2] = cur_row[x];
                dst[x * 4 + 3] = 255;
            } else if (color_type == 2) {
                dst[x * 4 + 0] = cur_row[x * 3 + 0];
                dst[x * 4 + 1] = cur_row[x * 3 + 1];
                dst[x * 4 + 2] = cur_row[x * 3 + 2];
                dst[x * 4 + 3] = 255;
            } else if (color_type == 3) {
                u8 pi = cur_row[x];
                dst[x * 4 + 0] = palette[pi * 4 + 0];
                dst[x * 4 + 1] = palette[pi * 4 + 1];
                dst[x * 4 + 2] = palette[pi * 4 + 2];
                dst[x * 4 + 3] = palette[pi * 4 + 3];
            } else if (color_type == 4) {
                dst[x * 4 + 0] = dst[x * 4 + 1] = dst[x * 4 + 2] = cur_row[x * 2 + 0];
                dst[x * 4 + 3] = cur_row[x * 2 + 1];
            } else {
                dst[x * 4 + 0] = cur_row[x * 4 + 0];
                dst[x * 4 + 1] = cur_row[x * 4 + 1];
                dst[x * 4 + 2] = cur_row[x * 4 + 2];
                dst[x * 4 + 3] = cur_row[x * 4 + 3];
            }
        }
        memcpy(prev_row, cur_row, row_bytes);
    }

    rmj_free(RMJ_MEM_RENDER, raw);
    rmj_free(RMJ_MEM_RENDER, prev_row);
    rmj_free(RMJ_MEM_RENDER, cur_row);
    *out_w = w;
    *out_h = h;
    *out_rgba8 = rgba;
    return true;
}

static bool decode_tga_mem(const u8* data, size_t len, u32* out_w, u32* out_h, u8** out_rgba8) {
    if (len < 18) return false;
    u8 id_len = data[0];
    u8 cmap_type = data[1];
    u8 img_type = data[2];
    if (cmap_type != 0 || (img_type != 2 && img_type != 3 && img_type != 10 && img_type != 11)) {
        return false;
    }
    u32 w = read_le16(data + 12);
    u32 h = read_le16(data + 14);
    u8 bpp = data[16];
    u8 desc = data[17];
    if (w == 0 || h == 0 || w > RMJ_TEX_MAX_DIM || h > RMJ_TEX_MAX_DIM) return false;
    if (bpp != 8 && bpp != 24 && bpp != 32) return false;

    size_t hdr = 18U + id_len;
    if (hdr > len) return false;

    size_t px_cnt = (size_t)w * (size_t)h;
    u8* rgba = (u8*)rmj_alloc(RMJ_MEM_RENDER, px_cnt * 4U);
    if (!rgba) return false;

    const u8* src = data + hdr;
    const u8* end = data + len;
    u32 step = (u32)(bpp / 8U);
    bool rle = (img_type == 10 || img_type == 11);
    bool top_down = (desc & 0x20U) != 0;

    size_t done = 0;
    while (done < px_cnt && src < end) {
        u32 run = 1;
        bool is_pkt_rle = false;
        if (rle) {
            u8 hdr_b = *src++;
            is_pkt_rle = (hdr_b & 0x80U) != 0;
            run = (u32)(hdr_b & 0x7FU) + 1U;
        }
        if (done + run > px_cnt) run = (u32)(px_cnt - done);

        u8 px4[4] = {0, 0, 0, 255};
        if (is_pkt_rle) {
            if (src + step > end) { rmj_free(RMJ_MEM_RENDER, rgba); return false; }
            if (step == 1) { px4[0] = px4[1] = px4[2] = src[0]; }
            else { px4[0] = src[2]; px4[1] = src[1]; px4[2] = src[0]; if (step == 4) px4[3] = src[3]; }
            src += step;
        }
        for (u32 k = 0; k < run; ++k) {
            if (!is_pkt_rle) {
                if (src + step > end) { rmj_free(RMJ_MEM_RENDER, rgba); return false; }
                if (step == 1) { px4[0] = px4[1] = px4[2] = src[0]; px4[3] = 255; }
                else { px4[0] = src[2]; px4[1] = src[1]; px4[2] = src[0]; px4[3] = (step == 4) ? src[3] : 255; }
                src += step;
            }
            size_t row = done / w;
            size_t col = done % w;
            size_t dst_y = top_down ? row : (size_t)(h - 1U - row);
            size_t dst_off = (dst_y * w + col) * 4U;
            memcpy(rgba + dst_off, px4, 4);
            done++;
        }
    }
    if (done != px_cnt) {
        rmj_free(RMJ_MEM_RENDER, rgba);
        return false;
    }
    *out_w = w;
    *out_h = h;
    *out_rgba8 = rgba;
    return true;
}

static bool decode_bmp_mem(const u8* data, size_t len, u32* out_w, u32* out_h, u8** out_rgba8) {
    if (len < 54 || data[0] != 'B' || data[1] != 'M') return false;
    u32 px_off = read_le32(data + 10);
    i32 iw = (i32)read_le32(data + 18);
    i32 ih = (i32)read_le32(data + 22);
    u16 bpp = read_le16(data + 28);
    u32 comp = read_le32(data + 30);
    bool top_down = ih < 0;
    u32 w = (iw > 0) ? (u32)iw : 0;
    u32 h = (ih != 0) ? (top_down ? (0U - (u32)ih) : (u32)ih) : 0;
    if (w == 0 || h == 0 || w > RMJ_TEX_MAX_DIM || h > RMJ_TEX_MAX_DIM) return false;
    if (comp != 0 || (bpp != 24 && bpp != 32)) return false;

    size_t row_stride = (((size_t)w * (bpp / 8U)) + 3U) & ~3U;
    if ((u64)px_off + (u64)row_stride * h > (u64)len) return false;

    u8* rgba = (u8*)rmj_alloc(RMJ_MEM_RENDER, (size_t)w * h * 4U);
    if (!rgba) return false;
    u32 step = bpp / 8U;
    for (u32 y = 0; y < h; ++y) {
        u32 src_y = top_down ? y : (h - 1U - y);
        const u8* row = data + px_off + (size_t)src_y * row_stride;
        u8* dst = rgba + (size_t)y * w * 4U;
        for (u32 x = 0; x < w; ++x) {
            dst[x * 4 + 0] = row[x * step + 2];
            dst[x * 4 + 1] = row[x * step + 1];
            dst[x * 4 + 2] = row[x * step + 0];
            dst[x * 4 + 3] = (step == 4) ? row[x * 4 + 3] : 255;
        }
    }
    *out_w = w;
    *out_h = h;
    *out_rgba8 = rgba;
    return true;
}

static bool pnm_next_int(const u8* data, size_t len, size_t* io_pos, u32* out_val) {
    size_t pos = *io_pos;
    while (pos < len) {
        if (isspace(data[pos])) { pos++; continue; }
        if (data[pos] == '#') {
            while (pos < len && data[pos] != '\n') pos++;
            continue;
        }
        break;
    }
    if (pos >= len || !isdigit(data[pos])) return false;
    u32 v = 0;
    while (pos < len && isdigit(data[pos])) {
        u32 d = (u32)(data[pos] - '0');
        if (v > (0xFFFFFFFFU - d) / 10U) return false;
        v = v * 10U + d;
        pos++;
    }
    *io_pos = pos;
    *out_val = v;
    return true;
}

static bool decode_pnm_mem(const u8* data, size_t len, u32* out_w, u32* out_h, u8** out_rgba8) {
    if (len < 10 || data[0] != 'P') return false;
    char kind = (char)data[1];
    if (kind != '2' && kind != '3' && kind != '5' && kind != '6') return false;

    size_t pos = 2;
    u32 w = 0, h = 0, maxval = 0;
    if (!pnm_next_int(data, len, &pos, &w) ||
        !pnm_next_int(data, len, &pos, &h) ||
        !pnm_next_int(data, len, &pos, &maxval)) {
        return false;
    }
    if (w == 0 || h == 0 || w > RMJ_TEX_MAX_DIM || h > RMJ_TEX_MAX_DIM || maxval == 0 || maxval > 255U) {
        return false;
    }
    if (pos >= len || !isspace(data[pos])) return false;
    pos++;

    size_t px_cnt = (size_t)w * (size_t)h;
    u8* rgba = (u8*)rmj_alloc(RMJ_MEM_RENDER, px_cnt * 4U);
    if (!rgba) return false;

    if (kind == '6') {
        if (pos + px_cnt * 3U > len) { rmj_free(RMJ_MEM_RENDER, rgba); return false; }
        for (size_t i = 0; i < px_cnt; ++i) {
            rgba[i * 4 + 0] = (u8)RMJ_MIN(((u32)data[pos + i * 3 + 0] * 255U) / maxval, 255U);
            rgba[i * 4 + 1] = (u8)RMJ_MIN(((u32)data[pos + i * 3 + 1] * 255U) / maxval, 255U);
            rgba[i * 4 + 2] = (u8)RMJ_MIN(((u32)data[pos + i * 3 + 2] * 255U) / maxval, 255U);
            rgba[i * 4 + 3] = 255;
        }
    } else if (kind == '5') {
        if (pos + px_cnt > len) { rmj_free(RMJ_MEM_RENDER, rgba); return false; }
        for (size_t i = 0; i < px_cnt; ++i) {
            u8 g = (u8)RMJ_MIN(((u32)data[pos + i] * 255U) / maxval, 255U);
            rgba[i * 4 + 0] = rgba[i * 4 + 1] = rgba[i * 4 + 2] = g;
            rgba[i * 4 + 3] = 255;
        }
    } else if (kind == '3') {
        for (size_t i = 0; i < px_cnt; ++i) {
            u32 r = 0, g = 0, b = 0;
            if (!pnm_next_int(data, len, &pos, &r) ||
                !pnm_next_int(data, len, &pos, &g) ||
                !pnm_next_int(data, len, &pos, &b)) {
                rmj_free(RMJ_MEM_RENDER, rgba);
                return false;
            }
            rgba[i * 4 + 0] = (u8)RMJ_MIN((r * 255U) / maxval, 255U);
            rgba[i * 4 + 1] = (u8)RMJ_MIN((g * 255U) / maxval, 255U);
            rgba[i * 4 + 2] = (u8)RMJ_MIN((b * 255U) / maxval, 255U);
            rgba[i * 4 + 3] = 255;
        }
    } else {
        for (size_t i = 0; i < px_cnt; ++i) {
            u32 g = 0;
            if (!pnm_next_int(data, len, &pos, &g)) {
                rmj_free(RMJ_MEM_RENDER, rgba);
                return false;
            }
            u8 gv = (u8)RMJ_MIN((g * 255U) / maxval, 255U);
            rgba[i * 4 + 0] = rgba[i * 4 + 1] = rgba[i * 4 + 2] = gv;
            rgba[i * 4 + 3] = 255;
        }
    }

    *out_w = w;
    *out_h = h;
    *out_rgba8 = rgba;
    return true;
}

static bool has_ext_ci(const char* path, const char* ext) {
    size_t plen = strlen(path);
    size_t elen = strlen(ext);
    if (plen < elen) return false;
    const char* tail = path + plen - elen;
    for (size_t i = 0; i < elen; ++i) {
        if (tolower((unsigned char)tail[i]) != tolower((unsigned char)ext[i])) return false;
    }
    return true;
}

bool rmj_tex_load_file(const char* filepath, u32* out_w, u32* out_h, u8** out_rgba8) {
    if (!filepath || !out_w || !out_h || !out_rgba8) return false;
    u8* file_buf = NULL;
    size_t file_len = 0;
    if (!read_entire_file_bounded(filepath, &file_buf, &file_len)) return false;

    bool ok = false;
    if (file_len >= 8 && file_buf[0] == 137 && file_buf[1] == 80 && file_buf[2] == 78 && file_buf[3] == 71) {
        ok = decode_png_mem(file_buf, file_len, out_w, out_h, out_rgba8);
    } else if (file_len >= 2 && file_buf[0] == 'B' && file_buf[1] == 'M') {
        ok = decode_bmp_mem(file_buf, file_len, out_w, out_h, out_rgba8);
    } else if (file_len >= 2 && file_buf[0] == 'P' &&
               (file_buf[1] == '2' || file_buf[1] == '3' || file_buf[1] == '5' || file_buf[1] == '6')) {
        ok = decode_pnm_mem(file_buf, file_len, out_w, out_h, out_rgba8);
    } else if (has_ext_ci(filepath, ".tga") || file_len >= 18) {
        ok = decode_tga_mem(file_buf, file_len, out_w, out_h, out_rgba8);
    }

    rmj_free(RMJ_MEM_RENDER, file_buf);
    if (!ok) {
        RMJ_LOGW("render", "Failed to decode texture image '%s'", filepath);
    }
    return ok;
}

bool rmj_tex_save_ppm(const char* filepath, u32 w, u32 h, const u8* rgba8) {
    if (!filepath || !rgba8 || w == 0 || h == 0) return false;
    FILE* f = fopen(filepath, "wb");
    if (!f) return false;
    fprintf(f, "P6\n%u %u\n255\n", w, h);
    size_t px_cnt = (size_t)w * (size_t)h;
    u8* rgb = (u8*)rmj_alloc(RMJ_MEM_RENDER, px_cnt * 3U);
    if (!rgb) { fclose(f); return false; }
    for (size_t i = 0; i < px_cnt; ++i) {
        rgb[i * 3 + 0] = rgba8[i * 4 + 0];
        rgb[i * 3 + 1] = rgba8[i * 4 + 1];
        rgb[i * 3 + 2] = rgba8[i * 4 + 2];
    }
    bool ok = fwrite(rgb, 3, px_cnt, f) == px_cnt;
    rmj_free(RMJ_MEM_RENDER, rgb);
    fclose(f);
    return ok;
}

void rmj_tex_asset_free(rmj_texture_asset* asset) {
    if (!asset) return;
    rmj_free(RMJ_MEM_RENDER, asset->rgba8);
    memset(asset, 0, sizeof(*asset));
}

bool rmj_tex_asset_clone(rmj_texture_asset* dst, const rmj_texture_asset* src) {
    if (!dst || !src) return false;
    *dst = *src;
    dst->rgba8 = NULL;
    if (src->rgba8 && src->width > 0 && src->height > 0 &&
        src->width <= RMJ_TEX_MAX_DIM && src->height <= RMJ_TEX_MAX_DIM) {
        size_t bytes = (size_t)src->width * (size_t)src->height * 4U;
        dst->rgba8 = (u8*)rmj_alloc(RMJ_MEM_RENDER, bytes);
        if (!dst->rgba8) return false;
        memcpy(dst->rgba8, src->rgba8, bytes);
    }
    return true;
}
