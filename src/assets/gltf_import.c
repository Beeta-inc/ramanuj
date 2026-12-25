#include "ramanuj/assets/gltf_import.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef RMJ_HAVE_LIBPNG
#  include <png.h>
#endif

#define GLB_MAGIC   0x46546C67U /* "glTF" */
#define GLB_CHUNK_JSON 0x4E4F534AU /* "JSON" */
#define GLB_CHUNK_BIN  0x004E4942U /* "BIN\0" */
#define GLTF_MAX_FILE_BYTES (64U * 1024U * 1024U)
#define GLTF_MAX_VIEWS 256U
#define GLTF_MAX_ACCESSORS 512U
#define GLTF_MAX_IMAGES 128U
#define GLTF_MAX_TEXTURES 128U
#define GLTF_MAX_TEX_DIM 8192U

static bool json_double_to_u32(double dv, rmj_u32* out) {
    if (!isfinite(dv) || dv < 0.0 || dv > (double)UINT32_MAX || trunc(dv) != dv) return false;
    *out = (rmj_u32)dv;
    return true;
}

static bool json_double_to_i32(double dv, rmj_i32* out) {
    if (!isfinite(dv) || dv < (double)INT32_MIN || dv > (double)INT32_MAX || trunc(dv) != dv) return false;
    *out = (rmj_i32)dv;
    return true;
}

static bool json_double_to_f32(double dv, rmj_f32* out) {
    if (!isfinite(dv)) return false;
    rmj_f32 fv = (rmj_f32)dv;
    if (!isfinite(fv)) return false;
    *out = fv;
    return true;
}

static rmj_u32 read_u32_le(const rmj_u8* p) {
    return ((rmj_u32)p[0]) |
           ((rmj_u32)p[1] << 8U) |
           ((rmj_u32)p[2] << 16U) |
           ((rmj_u32)p[3] << 24U);
}

static rmj_u16 read_u16_le(const rmj_u8* p) {
    return (rmj_u16)((rmj_u16)p[0] | ((rmj_u16)p[1] << 8U));
}

static rmj_f32 read_f32_le(const rmj_u8* p) {
    rmj_u32 u = read_u32_le(p);
    rmj_f32 f = 0.0f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

typedef struct json_cur {
    const char* s;
    rmj_usize len;
    rmj_usize pos;
    int depth;
} json_cur;

static void j_ws(json_cur* j) {
    while (j->pos < j->len) {
        char c = j->s[j->pos];
        if (c == ' ' || c == '\t' || c == '\n' || c == '\r') j->pos++;
        else break;
    }
}

static bool j_consume(json_cur* j, char ch) {
    j_ws(j);
    if (j->pos < j->len && j->s[j->pos] == ch) { j->pos++; return true; }
    return false;
}

static bool parse_hex4(const char* p, rmj_u32* out) {
    rmj_u32 v = 0U;
    for (int i = 0; i < 4; ++i) {
        unsigned char c = (unsigned char)p[i];
        rmj_u32 d = 0U;
        if (c >= '0' && c <= '9') d = (rmj_u32)(c - '0');
        else if (c >= 'a' && c <= 'f') d = (rmj_u32)(c - 'a' + 10);
        else if (c >= 'A' && c <= 'F') d = (rmj_u32)(c - 'A' + 10);
        else return false;
        v = (v << 4U) | d;
    }
    *out = v;
    return true;
}

static bool append_utf8(char* out, rmj_usize cap, rmj_usize* io_o, rmj_u32 cp) {
    if (!out || cap == 0U) return true;
    char tmp[4];
    rmj_usize n = 0U;
    if (cp <= 0x7FU) {
        tmp[0] = (char)cp; n = 1U;
    } else if (cp <= 0x7FFU) {
        tmp[0] = (char)(0xC0U | (cp >> 6U));
        tmp[1] = (char)(0x80U | (cp & 0x3FU));
        n = 2U;
    } else if (cp <= 0xFFFFU) {
        tmp[0] = (char)(0xE0U | (cp >> 12U));
        tmp[1] = (char)(0x80U | ((cp >> 6U) & 0x3FU));
        tmp[2] = (char)(0x80U | (cp & 0x3FU));
        n = 3U;
    } else if (cp <= 0x10FFFFU) {
        tmp[0] = (char)(0xF0U | (cp >> 18U));
        tmp[1] = (char)(0x80U | ((cp >> 12U) & 0x3FU));
        tmp[2] = (char)(0x80U | ((cp >> 6U) & 0x3FU));
        tmp[3] = (char)(0x80U | (cp & 0x3FU));
        n = 4U;
    } else {
        return false;
    }
    if (*io_o + n >= cap) return false;
    memcpy(out + *io_o, tmp, n);
    *io_o += n;
    return true;
}

/* Strict RFC 8259 string reader with \uXXXX + UTF-16 surrogate pair decoding */
static bool j_read_str(json_cur* j, char* out, rmj_usize cap) {
    j_ws(j);
    if (j->pos >= j->len || j->s[j->pos] != '"') return false;
    j->pos++;
    rmj_usize o = 0U;
    while (j->pos < j->len && j->s[j->pos] != '"') {
        unsigned char uch = (unsigned char)j->s[j->pos++];
        if (uch < 0x20U) return false; /* unescaped control character forbidden by RFC 8259 */
        if (uch == '\\') {
            if (j->pos >= j->len) return false;
            char esc = j->s[j->pos++];
            rmj_u32 cp = 0U;
            switch (esc) {
                case '"':  cp = '"';  break;
                case '\\': cp = '\\'; break;
                case '/':  cp = '/';  break;
                case 'b':  cp = '\b'; break;
                case 'f':  cp = '\f'; break;
                case 'n':  cp = '\n'; break;
                case 'r':  cp = '\r'; break;
                case 't':  cp = '\t'; break;
                case 'u': {
                    if (j->pos + 4U > j->len) return false;
                    rmj_u32 hi = 0U;
                    if (!parse_hex4(j->s + j->pos, &hi)) return false;
                    j->pos += 4U;
                    if (hi >= 0xD800U && hi <= 0xDBFFU) {
                        if (j->pos + 6U > j->len || j->s[j->pos] != '\\' || j->s[j->pos + 1U] != 'u') {
                            return false;
                        }
                        rmj_u32 lo = 0U;
                        if (!parse_hex4(j->s + j->pos + 2U, &lo) || lo < 0xDC00U || lo > 0xDFFFU) {
                            return false;
                        }
                        j->pos += 6U;
                        cp = 0x10000U + (((hi - 0xD800U) << 10U) | (lo - 0xDC00U));
                    } else if (hi >= 0xDC00U && hi <= 0xDFFFU) {
                        return false; /* unpaired low surrogate */
                    } else {
                        cp = hi;
                    }
                    break;
                }
                default: return false;
            }
            if (!append_utf8(out, cap, &o, cp)) return false;
        } else {
            if (out) {
                if (o + 1U >= cap) return false;
                out[o++] = (char)uch;
            }
        }
    }
    if (j->pos >= j->len || j->s[j->pos] != '"') return false;
    j->pos++;
    if (out && cap > 0U) out[o] = '\0';
    return true;
}

/* Strict RFC 8259 number parser: -?(0|[1-9][0-9]*)(\.[0-9]+)?([eE][+-]?[0-9]+)? */
static bool j_read_number(json_cur* j, double* out) {
    j_ws(j);
    if (j->pos >= j->len) return false;
    rmj_usize start = j->pos;
    if (j->s[j->pos] == '-') j->pos++;
    if (j->pos >= j->len) return false;
    if (j->s[j->pos] == '0') {
        j->pos++;
    } else if (j->s[j->pos] >= '1' && j->s[j->pos] <= '9') {
        while (j->pos < j->len && j->s[j->pos] >= '0' && j->s[j->pos] <= '9') j->pos++;
    } else {
        return false;
    }
    if (j->pos < j->len && j->s[j->pos] == '.') {
        j->pos++;
        if (j->pos >= j->len || j->s[j->pos] < '0' || j->s[j->pos] > '9') return false;
        while (j->pos < j->len && j->s[j->pos] >= '0' && j->s[j->pos] <= '9') j->pos++;
    }
    if (j->pos < j->len && (j->s[j->pos] == 'e' || j->s[j->pos] == 'E')) {
        j->pos++;
        if (j->pos < j->len && (j->s[j->pos] == '+' || j->s[j->pos] == '-')) j->pos++;
        if (j->pos >= j->len || j->s[j->pos] < '0' || j->s[j->pos] > '9') return false;
        while (j->pos < j->len && j->s[j->pos] >= '0' && j->s[j->pos] <= '9') j->pos++;
    }
    rmj_usize n = j->pos - start;
    if (n == 0U || n >= 64U) return false;
    char tmp[64];
    memcpy(tmp, j->s + start, n);
    tmp[n] = '\0';
    char* endp = NULL;
    double v = strtod(tmp, &endp);
    if (!endp || *endp != '\0' || !isfinite(v)) return false;
    if (out) *out = v;
    return true;
}

static bool j_skip_value(json_cur* j) {
    j_ws(j);
    if (j->pos >= j->len || j->depth > 32) return false;
    char c = j->s[j->pos];
    if (c == '"') {
        return j_read_str(j, NULL, 0U);
    } else if (c == '{') {
        j->pos++;
        j->depth++;
        j_ws(j);
        if (j_consume(j, '}')) { j->depth--; return true; }
        for (;;) {
            if (!j_read_str(j, NULL, 0U)) return false;
            if (!j_consume(j, ':')) return false;
            if (!j_skip_value(j)) return false;
            if (j_consume(j, '}')) { j->depth--; return true; }
            if (!j_consume(j, ',')) return false;
        }
    } else if (c == '[') {
        j->pos++;
        j->depth++;
        j_ws(j);
        if (j_consume(j, ']')) { j->depth--; return true; }
        for (;;) {
            if (!j_skip_value(j)) return false;
            if (j_consume(j, ']')) { j->depth--; return true; }
            if (!j_consume(j, ',')) return false;
        }
    } else if (c == 't' && j->pos + 4U <= j->len && memcmp(j->s + j->pos, "true", 4U) == 0) {
        j->pos += 4U;
        return true;
    } else if (c == 'f' && j->pos + 5U <= j->len && memcmp(j->s + j->pos, "false", 5U) == 0) {
        j->pos += 5U;
        return true;
    } else if (c == 'n' && j->pos + 4U <= j->len && memcmp(j->s + j->pos, "null", 4U) == 0) {
        j->pos += 4U;
        return true;
    }
    return j_read_number(j, NULL);
}

static bool j_read_bool(json_cur* j, bool* out) {
    j_ws(j);
    if (j->pos + 4U <= j->len && memcmp(j->s + j->pos, "true", 4U) == 0) {
        j->pos += 4U; *out = true; return true;
    }
    if (j->pos + 5U <= j->len && memcmp(j->s + j->pos, "false", 5U) == 0) {
        j->pos += 5U; *out = false; return true;
    }
    return false;
}

typedef struct gltf_buf_view {
    rmj_u32 buffer;
    rmj_u32 byte_offset;
    rmj_u32 byte_length;
    rmj_u32 byte_stride;
} gltf_buf_view;

typedef struct gltf_accessor {
    rmj_i32 buffer_view;
    rmj_u32 byte_offset;
    rmj_u32 component_type;
    rmj_u32 count;
    bool normalized;
    bool is_sparse;
    char type[16];
} gltf_accessor;

typedef struct gltf_prim {
    rmj_i32 pos_acc;
    rmj_i32 norm_acc;
    rmj_i32 tangent_acc;
    rmj_i32 uv_acc;
    rmj_i32 uv1_acc;
    rmj_i32 col_acc;
    rmj_i32 joints_acc;
    rmj_i32 weights_acc;
    rmj_i32 idx_acc;
    rmj_i32 mat_idx;
    rmj_i32 mode;
    bool valid;
} gltf_prim;

static bool parse_buffer_views(json_cur* j, gltf_buf_view* views, rmj_u32* out_count) {
    if (!j_consume(j, '[')) return false;
    rmj_u32 cnt = 0U;
    if (j_consume(j, ']')) { *out_count = 0U; return true; }
    for (;;) {
        if (!j_consume(j, '{')) return false;
        gltf_buf_view bv = { 0U, 0U, 0U, 0U };
        if (!j_consume(j, '}')) {
            for (;;) {
                char key[64];
                if (!j_read_str(j, key, sizeof(key)) || !j_consume(j, ':')) return false;
                double dv = 0.0;
                if (strcmp(key, "buffer") == 0) {
                    if (!j_read_number(j, &dv) || !json_double_to_u32(dv, &bv.buffer)) return false;
                } else if (strcmp(key, "byteOffset") == 0) {
                    if (!j_read_number(j, &dv) || !json_double_to_u32(dv, &bv.byte_offset)) return false;
                } else if (strcmp(key, "byteLength") == 0) {
                    if (!j_read_number(j, &dv) || !json_double_to_u32(dv, &bv.byte_length)) return false;
                } else if (strcmp(key, "byteStride") == 0) {
                    if (!j_read_number(j, &dv) || !json_double_to_u32(dv, &bv.byte_stride)) return false;
                } else {
                    if (!j_skip_value(j)) return false;
                }
                if (j_consume(j, '}')) break;
                if (!j_consume(j, ',')) return false;
            }
        }
        if (cnt >= GLTF_MAX_VIEWS) return false;
        views[cnt++] = bv;
        if (j_consume(j, ']')) break;
        if (!j_consume(j, ',')) return false;
    }
    *out_count = cnt;
    return true;
}

static bool parse_accessors(json_cur* j, gltf_accessor* accs, rmj_u32* out_count) {
    if (!j_consume(j, '[')) return false;
    rmj_u32 cnt = 0U;
    if (j_consume(j, ']')) { *out_count = 0U; return true; }
    for (;;) {
        if (!j_consume(j, '{')) return false;
        gltf_accessor ac;
        memset(&ac, 0, sizeof(ac));
        ac.buffer_view = -1;
        if (!j_consume(j, '}')) {
            for (;;) {
                char key[64];
                if (!j_read_str(j, key, sizeof(key)) || !j_consume(j, ':')) return false;
                double dv = 0.0;
                if (strcmp(key, "bufferView") == 0) {
                    if (!j_read_number(j, &dv) || !json_double_to_i32(dv, &ac.buffer_view)) return false;
                } else if (strcmp(key, "byteOffset") == 0) {
                    if (!j_read_number(j, &dv) || !json_double_to_u32(dv, &ac.byte_offset)) return false;
                } else if (strcmp(key, "componentType") == 0) {
                    if (!j_read_number(j, &dv) || !json_double_to_u32(dv, &ac.component_type)) return false;
                } else if (strcmp(key, "count") == 0) {
                    if (!j_read_number(j, &dv) || !json_double_to_u32(dv, &ac.count)) return false;
                } else if (strcmp(key, "normalized") == 0) {
                    if (!j_read_bool(j, &ac.normalized)) return false;
                } else if (strcmp(key, "sparse") == 0) {
                    ac.is_sparse = true;
                    if (!j_skip_value(j)) return false;
                } else if (strcmp(key, "type") == 0) {
                    if (!j_read_str(j, ac.type, sizeof(ac.type))) return false;
                } else {
                    if (!j_skip_value(j)) return false;
                }
                if (j_consume(j, '}')) break;
                if (!j_consume(j, ',')) return false;
            }
        }
        if (cnt >= GLTF_MAX_ACCESSORS) return false;
        accs[cnt++] = ac;
        if (j_consume(j, ']')) break;
        if (!j_consume(j, ',')) return false;
    }
    *out_count = cnt;
    return true;
}

typedef struct gltf_image {
    rmj_i32 buffer_view;
    char    mime_type[32];
} gltf_image;

typedef struct gltf_texture {
    rmj_i32 source;
} gltf_texture;

typedef struct gltf_mat_tex_refs {
    rmj_i32 albedo_tex;
    rmj_i32 mr_tex;
    rmj_i32 normal_tex;
    rmj_i32 emissive_tex;
} gltf_mat_tex_refs;

static bool parse_tex_info_index(json_cur* j, rmj_i32* out_idx, rmj_f32* out_scale) {
    if (!j_consume(j, '{')) return false;
    rmj_i32 idx = -1;
    if (!j_consume(j, '}')) {
        for (;;) {
            char tk[64];
            if (!j_read_str(j, tk, sizeof(tk)) || !j_consume(j, ':')) return false;
            double dv = 0.0;
            if (strcmp(tk, "index") == 0) {
                if (!j_read_number(j, &dv) || !json_double_to_i32(dv, &idx)) return false;
            } else if (out_scale && strcmp(tk, "scale") == 0) {
                if (!j_read_number(j, &dv) || !json_double_to_f32(dv, out_scale)) return false;
            } else {
                if (!j_skip_value(j)) return false;
            }
            if (j_consume(j, '}')) break;
            if (!j_consume(j, ',')) return false;
        }
    }
    *out_idx = idx;
    return true;
}

static bool parse_images(json_cur* j, gltf_image* imgs, rmj_u32* out_count) {
    if (!j_consume(j, '[')) return false;
    rmj_u32 cnt = 0U;
    if (j_consume(j, ']')) { *out_count = 0U; return true; }
    for (;;) {
        if (!j_consume(j, '{')) return false;
        gltf_image im;
        memset(&im, 0, sizeof(im));
        im.buffer_view = -1;
        if (!j_consume(j, '}')) {
            for (;;) {
                char key[64];
                if (!j_read_str(j, key, sizeof(key)) || !j_consume(j, ':')) return false;
                double dv = 0.0;
                if (strcmp(key, "bufferView") == 0) {
                    if (!j_read_number(j, &dv) || !json_double_to_i32(dv, &im.buffer_view)) return false;
                } else if (strcmp(key, "mimeType") == 0) {
                    if (!j_read_str(j, im.mime_type, sizeof(im.mime_type))) return false;
                } else {
                    if (!j_skip_value(j)) return false;
                }
                if (j_consume(j, '}')) break;
                if (!j_consume(j, ',')) return false;
            }
        }
        if (cnt >= GLTF_MAX_IMAGES) return false;
        imgs[cnt++] = im;
        if (j_consume(j, ']')) break;
        if (!j_consume(j, ',')) return false;
    }
    *out_count = cnt;
    return true;
}

static bool parse_textures(json_cur* j, gltf_texture* texs, rmj_u32* out_count) {
    if (!j_consume(j, '[')) return false;
    rmj_u32 cnt = 0U;
    if (j_consume(j, ']')) { *out_count = 0U; return true; }
    for (;;) {
        if (!j_consume(j, '{')) return false;
        gltf_texture tx = { -1 };
        if (!j_consume(j, '}')) {
            for (;;) {
                char key[64];
                if (!j_read_str(j, key, sizeof(key)) || !j_consume(j, ':')) return false;
                double dv = 0.0;
                if (strcmp(key, "source") == 0) {
                    if (!j_read_number(j, &dv) || !json_double_to_i32(dv, &tx.source)) return false;
                } else {
                    if (!j_skip_value(j)) return false;
                }
                if (j_consume(j, '}')) break;
                if (!j_consume(j, ',')) return false;
            }
        }
        if (cnt >= GLTF_MAX_TEXTURES) return false;
        texs[cnt++] = tx;
        if (j_consume(j, ']')) break;
        if (!j_consume(j, ',')) return false;
    }
    *out_count = cnt;
    return true;
}

#ifdef RMJ_HAVE_LIBPNG
typedef struct rmj_png_mem_ctx {
    const rmj_u8* data;
    rmj_usize size;
    rmj_usize pos;
} rmj_png_mem_ctx;

static void rmj_png_read_mem(png_structp png_ptr, png_bytep out, size_t count) {
    rmj_png_mem_ctx* ctx = (rmj_png_mem_ctx*)png_get_io_ptr(png_ptr);
    if (!ctx || count > ctx->size - ctx->pos) {
        png_error(png_ptr, "PNG buffer truncated");
        return;
    }
    memcpy(out, ctx->data + ctx->pos, count);
    ctx->pos += count;
}

typedef struct rmj_png_decode_state {
    const rmj_allocator* alloc;
    rmj_u8* pixels;
    rmj_usize px_bytes;
    png_bytep* rows;
    rmj_usize row_ptrs_bytes;
} rmj_png_decode_state;

static bool decode_png_memory(const rmj_u8* data, rmj_usize size, const rmj_allocator* alloc,
                              bool is_srgb, rmj_texture_payload* out_tex) {
    memset(out_tex, 0, sizeof(*out_tex));
    if (!data || size < 8U || png_sig_cmp(data, 0, 8) != 0) return false;

    png_structp png_ptr = png_create_read_struct(PNG_LIBPNG_VER_STRING, NULL, NULL, NULL);
    if (!png_ptr) return false;
    png_infop info_ptr = png_create_info_struct(png_ptr);
    if (!info_ptr) {
        png_destroy_read_struct(&png_ptr, NULL, NULL);
        return false;
    }

    rmj_png_decode_state st;
    memset(&st, 0, sizeof(st));
    st.alloc = alloc;
    rmj_png_mem_ctx ctx = { data, size, 0U };

    if (setjmp(png_jmpbuf(png_ptr)) != 0) {
        if (st.rows) rmj_free_aligned(st.alloc, st.rows, st.row_ptrs_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        if (st.pixels) rmj_free_aligned(st.alloc, st.pixels, st.px_bytes, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        png_destroy_read_struct(&png_ptr, &info_ptr, NULL);
        memset(out_tex, 0, sizeof(*out_tex));
        return false;
    }

    png_set_read_fn(png_ptr, &ctx, rmj_png_read_mem);
    png_read_info(png_ptr, info_ptr);

    png_uint_32 w = png_get_image_width(png_ptr, info_ptr);
    png_uint_32 h = png_get_image_height(png_ptr, info_ptr);
    int bit_depth = png_get_bit_depth(png_ptr, info_ptr);
    int color_type = png_get_color_type(png_ptr, info_ptr);

    if (w == 0U || h == 0U || w > GLTF_MAX_TEX_DIM || h > GLTF_MAX_TEX_DIM) {
        png_error(png_ptr, "PNG dimensions out of range");
    }

    if (bit_depth == 16) png_set_strip_16(png_ptr);
    if (color_type == PNG_COLOR_TYPE_PALETTE) png_set_palette_to_rgb(png_ptr);
    if (color_type == PNG_COLOR_TYPE_GRAY && bit_depth < 8) png_set_expand_gray_1_2_4_to_8(png_ptr);
    if (png_get_valid(png_ptr, info_ptr, PNG_INFO_tRNS)) png_set_tRNS_to_alpha(png_ptr);
    if (color_type == PNG_COLOR_TYPE_RGB ||
        color_type == PNG_COLOR_TYPE_GRAY ||
        color_type == PNG_COLOR_TYPE_PALETTE) {
        png_set_filler(png_ptr, 0xFFU, PNG_FILLER_AFTER);
    }
    if (color_type == PNG_COLOR_TYPE_GRAY || color_type == PNG_COLOR_TYPE_GRAY_ALPHA) {
        png_set_gray_to_rgb(png_ptr);
    }
    png_read_update_info(png_ptr, info_ptr);

    rmj_usize rowbytes = png_get_rowbytes(png_ptr, info_ptr);
    rmj_usize px_bytes = 0U;
    rmj_usize row_ptrs_bytes = 0U;
    if (rowbytes != (rmj_usize)w * 4U ||
        !rmj_mul_size_checked(rowbytes, (rmj_usize)h, &px_bytes) ||
        !rmj_mul_size_checked((rmj_usize)h, sizeof(png_bytep), &row_ptrs_bytes)) {
        png_error(png_ptr, "PNG rowbytes mismatch");
    }
    st.px_bytes = px_bytes;
    st.row_ptrs_bytes = row_ptrs_bytes;
    st.pixels = (rmj_u8*)rmj_alloc_aligned(st.alloc, px_bytes, 16U, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    st.rows = (png_bytep*)rmj_alloc_aligned(st.alloc, row_ptrs_bytes, _Alignof(png_bytep), RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    if (!st.pixels || !st.rows) {
        png_error(png_ptr, "PNG OOM");
    }
    for (png_uint_32 y = 0U; y < h; ++y) {
        st.rows[y] = st.pixels + (rmj_usize)y * rowbytes;
    }
    png_read_image(png_ptr, st.rows);
    png_read_end(png_ptr, NULL);

    rmj_free_aligned(st.alloc, st.rows, st.row_ptrs_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    st.rows = NULL;
    png_destroy_read_struct(&png_ptr, &info_ptr, NULL);

    out_tex->pixels = st.pixels;
    out_tex->width = (rmj_u32)w;
    out_tex->height = (rmj_u32)h;
    out_tex->is_srgb = is_srgb;
    return true;
}
#endif

static bool parse_material_obj(json_cur* j, rmj_material_payload* out_mat, gltf_mat_tex_refs* out_refs) {
    if (!j_consume(j, '{')) return false;
    memset(out_mat, 0, sizeof(*out_mat));
    out_mat->base_color = rmj_v4(1.0f, 1.0f, 1.0f, 1.0f);
    out_mat->metallic = 1.0f;
    out_mat->roughness = 1.0f;
    out_mat->normal_scale = 1.0f;
    out_refs->albedo_tex = -1;
    out_refs->mr_tex = -1;
    out_refs->normal_tex = -1;
    out_refs->emissive_tex = -1;
    if (j_consume(j, '}')) return true;
    for (;;) {
        char key[64];
        if (!j_read_str(j, key, sizeof(key)) || !j_consume(j, ':')) return false;
        if (strcmp(key, "pbrMetallicRoughness") == 0) {
            if (!j_consume(j, '{')) return false;
            if (!j_consume(j, '}')) {
                for (;;) {
                    char pk[64];
                    if (!j_read_str(j, pk, sizeof(pk)) || !j_consume(j, ':')) return false;
                    double dv = 0.0;
                    if (strcmp(pk, "baseColorFactor") == 0) {
                        if (!j_consume(j, '[')) return false;
                        rmj_f32 fvals[4] = { 1.0f, 1.0f, 1.0f, 1.0f };
                        for (int c = 0; c < 4; ++c) {
                            if (!j_read_number(j, &dv) || !json_double_to_f32(dv, &fvals[c])) return false;
                            if (c < 3 && !j_consume(j, ',')) return false;
                        }
                        if (!j_consume(j, ']')) return false;
                        out_mat->base_color = rmj_v4(fvals[0], fvals[1], fvals[2], fvals[3]);
                    } else if (strcmp(pk, "metallicFactor") == 0) {
                        if (!j_read_number(j, &dv) || !json_double_to_f32(dv, &out_mat->metallic)) return false;
                    } else if (strcmp(pk, "roughnessFactor") == 0) {
                        if (!j_read_number(j, &dv) || !json_double_to_f32(dv, &out_mat->roughness)) return false;
                    } else if (strcmp(pk, "baseColorTexture") == 0) {
                        if (!parse_tex_info_index(j, &out_refs->albedo_tex, NULL)) return false;
                    } else if (strcmp(pk, "metallicRoughnessTexture") == 0) {
                        if (!parse_tex_info_index(j, &out_refs->mr_tex, NULL)) return false;
                    } else {
                        if (!j_skip_value(j)) return false;
                    }
                    if (j_consume(j, '}')) break;
                    if (!j_consume(j, ',')) return false;
                }
            }
        } else if (strcmp(key, "normalTexture") == 0) {
            if (!parse_tex_info_index(j, &out_refs->normal_tex, &out_mat->normal_scale)) return false;
        } else if (strcmp(key, "emissiveTexture") == 0) {
            if (!parse_tex_info_index(j, &out_refs->emissive_tex, NULL)) return false;
        } else if (strcmp(key, "emissiveFactor") == 0) {
            if (!j_consume(j, '[')) return false;
            rmj_f32 ev[3] = { 0.0f, 0.0f, 0.0f };
            double dv = 0.0;
            for (int c = 0; c < 3; ++c) {
                if (!j_read_number(j, &dv) || !json_double_to_f32(dv, &ev[c])) return false;
                if (c < 2 && !j_consume(j, ',')) return false;
            }
            if (!j_consume(j, ']')) return false;
            out_mat->emissive = rmj_v3(ev[0], ev[1], ev[2]);
        } else {
            if (!j_skip_value(j)) return false;
        }
        if (j_consume(j, '}')) break;
        if (!j_consume(j, ',')) return false;
    }
    return true;
}

static bool parse_material_at_index(const char* json_ptr, rmj_usize json_len, rmj_i32 target_idx,
                                    rmj_material_payload* out_mat, gltf_mat_tex_refs* out_refs,
                                    bool* out_found) {
    *out_found = false;
    out_refs->albedo_tex = -1;
    out_refs->mr_tex = -1;
    out_refs->normal_tex = -1;
    out_refs->emissive_tex = -1;
    if (target_idx < 0) return true;
    json_cur jc = { json_ptr, json_len, 0U, 0 };
    if (!j_consume(&jc, '{')) return false;
    if (j_consume(&jc, '}')) return false;
    for (;;) {
        char key[64];
        if (!j_read_str(&jc, key, sizeof(key)) || !j_consume(&jc, ':')) return false;
        if (strcmp(key, "materials") == 0) {
            if (!j_consume(&jc, '[')) return false;
            if (j_consume(&jc, ']')) return false;
            rmj_i32 idx = 0;
            for (;;) {
                if (idx == target_idx) {
                    if (!parse_material_obj(&jc, out_mat, out_refs)) return false;
                    *out_found = true;
                } else {
                    if (!j_skip_value(&jc)) return false;
                }
                idx++;
                if (j_consume(&jc, ']')) break;
                if (!j_consume(&jc, ',')) return false;
            }
            return *out_found;
        } else {
            if (!j_skip_value(&jc)) return false;
        }
        if (j_consume(&jc, '}')) break;
        if (!j_consume(&jc, ',')) return false;
    }
    return false;
}

static bool parse_first_mesh(json_cur* j, gltf_prim* out_prim) {
    if (!j_consume(j, '[')) return false;
    if (j_consume(j, ']')) return true;
    if (!j_consume(j, '{')) return false;
    if (!j_consume(j, '}')) {
        for (;;) {
            char key[64];
            if (!j_read_str(j, key, sizeof(key)) || !j_consume(j, ':')) return false;
            if (strcmp(key, "primitives") == 0 && !out_prim->valid) {
                if (!j_consume(j, '[')) return false;
                if (!j_consume(j, ']')) {
                    if (!j_consume(j, '{')) return false;
                    out_prim->valid = true;
                    if (!j_consume(j, '}')) {
                        for (;;) {
                            char pk[64];
                            if (!j_read_str(j, pk, sizeof(pk)) || !j_consume(j, ':')) return false;
                            double dv = 0.0;
                            if (strcmp(pk, "attributes") == 0) {
                                if (!j_consume(j, '{')) return false;
                                if (!j_consume(j, '}')) {
                                    for (;;) {
                                        char ak[64];
                                        if (!j_read_str(j, ak, sizeof(ak)) || !j_consume(j, ':')) return false;
                                        if (!j_read_number(j, &dv)) return false;
                                        rmj_i32 ai = -1;
                                        if (!json_double_to_i32(dv, &ai)) return false;
                                        if (strcmp(ak, "POSITION") == 0) out_prim->pos_acc = ai;
                                        else if (strcmp(ak, "NORMAL") == 0) out_prim->norm_acc = ai;
                                        else if (strcmp(ak, "TANGENT") == 0) out_prim->tangent_acc = ai;
                                        else if (strcmp(ak, "TEXCOORD_0") == 0) out_prim->uv_acc = ai;
                                        else if (strcmp(ak, "TEXCOORD_1") == 0) out_prim->uv1_acc = ai;
                                        else if (strcmp(ak, "COLOR_0") == 0) out_prim->col_acc = ai;
                                        else if (strcmp(ak, "JOINTS_0") == 0) out_prim->joints_acc = ai;
                                        else if (strcmp(ak, "WEIGHTS_0") == 0) out_prim->weights_acc = ai;
                                        if (j_consume(j, '}')) break;
                                        if (!j_consume(j, ',')) return false;
                                    }
                                }
                            } else if (strcmp(pk, "indices") == 0) {
                                if (!j_read_number(j, &dv) || !json_double_to_i32(dv, &out_prim->idx_acc)) return false;
                            } else if (strcmp(pk, "material") == 0) {
                                if (!j_read_number(j, &dv) || !json_double_to_i32(dv, &out_prim->mat_idx)) return false;
                            } else if (strcmp(pk, "mode") == 0) {
                                if (!j_read_number(j, &dv) || !json_double_to_i32(dv, &out_prim->mode)) return false;
                            } else {
                                if (!j_skip_value(j)) return false;
                            }
                            if (j_consume(j, '}')) break;
                            if (!j_consume(j, ',')) return false;
                        }
                    }
                    while (!j_consume(j, ']')) {
                        if (!j_consume(j, ',')) return false;
                        if (!j_skip_value(j)) return false;
                    }
                }
            } else {
                if (!j_skip_value(j)) return false;
            }
            if (j_consume(j, '}')) break;
            if (!j_consume(j, ',')) return false;
        }
    }
    while (!j_consume(j, ']')) {
        if (!j_consume(j, ',')) return false;
        if (!j_skip_value(j)) return false;
    }
    return true;
}

static rmj_u32 comp_byte_size(rmj_u32 comp_type) {
    switch (comp_type) {
        case 5120U: case 5121U: return 1U;
        case 5122U: case 5123U: return 2U;
        case 5125U: case 5126U: return 4U;
        default: return 0U;
    }
}

static rmj_u32 type_comp_count(const char* type) {
    if (strcmp(type, "SCALAR") == 0) return 1U;
    if (strcmp(type, "VEC2") == 0) return 2U;
    if (strcmp(type, "VEC3") == 0) return 3U;
    if (strcmp(type, "VEC4") == 0) return 4U;
    return 0U;
}

static const rmj_u8* get_accessor_elem(
    const rmj_u8* bin, rmj_usize bin_size,
    const gltf_buf_view* views, rmj_u32 view_cnt,
    const gltf_accessor* acc, rmj_u32 idx, rmj_u32* out_elem_size
) {
    if (!acc || acc->is_sparse || acc->normalized || acc->buffer_view < 0 ||
        (rmj_u32)acc->buffer_view >= view_cnt || idx >= acc->count) {
        return NULL;
    }
    const gltf_buf_view* bv = &views[acc->buffer_view];
    if (bv->buffer != 0U) return NULL;
    rmj_u32 csize = comp_byte_size(acc->component_type);
    rmj_u32 ccnt = type_comp_count(acc->type);
    if (csize == 0U || ccnt == 0U) return NULL;
    rmj_u32 esize = csize * ccnt;
    rmj_u32 stride = bv->byte_stride ? bv->byte_stride : esize;
    if (stride == 0U || stride < esize) return NULL;
    if (bv->byte_stride != 0U && (bv->byte_stride % 4U) != 0U) return NULL;
    if ((rmj_usize)idx > bv->byte_length / (rmj_usize)stride) return NULL;
    rmj_usize scaled = (rmj_usize)idx * (rmj_usize)stride;
    if ((rmj_usize)acc->byte_offset > bv->byte_length - scaled) return NULL;
    rmj_usize rel = (rmj_usize)acc->byte_offset + scaled;
    if (esize > bv->byte_length - rel) return NULL;
    if ((rmj_usize)bv->byte_offset > bin_size || rel > bin_size - (rmj_usize)bv->byte_offset) return NULL;
    rmj_usize abs_off = (rmj_usize)bv->byte_offset + rel;
    if (esize > bin_size - abs_off) return NULL;

    if (out_elem_size) *out_elem_size = esize;
    return bin + abs_off;
}

static bool f32s_finite(const rmj_f32* arr, rmj_u32 n) {
    for (rmj_u32 i = 0U; i < n; ++i) {
        if (!isfinite(arr[i])) return false;
    }
    return true;
}

static void decode_gltf_tex_slot(
    const rmj_u8* bin_ptr, rmj_usize bin_len,
    const gltf_buf_view* views, rmj_u32 view_cnt,
    const gltf_image* imgs, rmj_u32 img_cnt,
    const gltf_texture* texs, rmj_u32 tex_cnt,
    rmj_i32 tex_idx, bool is_srgb, const rmj_allocator* alloc,
    rmj_texture_payload* out_tex, bool* out_has
) {
    *out_has = false;
#ifdef RMJ_HAVE_LIBPNG
    if (tex_idx < 0 || (rmj_u32)tex_idx >= tex_cnt) return;
    rmj_i32 src = texs[tex_idx].source;
    if (src < 0 || (rmj_u32)src >= img_cnt) return;
    const gltf_image* im = &imgs[src];
    if (im->buffer_view < 0 || (rmj_u32)im->buffer_view >= view_cnt) return;
    if (im->mime_type[0] && strcmp(im->mime_type, "image/png") != 0) return;
    const gltf_buf_view* bv = &views[im->buffer_view];
    if (bv->buffer != 0U || (rmj_usize)bv->byte_offset > bin_len ||
        (rmj_usize)bv->byte_length > bin_len - (rmj_usize)bv->byte_offset) {
        return;
    }
    if (decode_png_memory(bin_ptr + bv->byte_offset, (rmj_usize)bv->byte_length, alloc, is_srgb, out_tex)) {
        *out_has = true;
    }
#else
    (void)bin_ptr; (void)bin_len; (void)views; (void)view_cnt;
    (void)imgs; (void)img_cnt; (void)texs; (void)tex_cnt;
    (void)tex_idx; (void)is_srgb; (void)alloc; (void)out_tex;
#endif
}

rmj_result rmj_gltf_import_glb_memory(
    const rmj_u8* glb_data,
    rmj_usize glb_size,
    const rmj_allocator* alloc,
    rmj_gltf_import_result* out_result
) {
    if (!glb_data || !out_result || glb_size < 20U) return RMJ_ERR_INVALID_ARG;
    memset(out_result, 0, sizeof(*out_result));

    rmj_u32 magic = read_u32_le(glb_data + 0U);
    rmj_u32 ver   = read_u32_le(glb_data + 4U);
    rmj_u32 total = read_u32_le(glb_data + 8U);
    if (magic != GLB_MAGIC) return RMJ_ERR_CORRUPT_DATA;
    if (ver != 2U) return RMJ_ERR_UNSUPPORTED_VERSION;
    if (total != glb_size || total < 20U) return RMJ_ERR_CORRUPT_DATA;

    const char* json_ptr = NULL;
    rmj_usize json_len = 0U;
    const rmj_u8* bin_ptr = NULL;
    rmj_usize bin_len = 0U;

    rmj_usize off = 12U;
    rmj_u32 chunk_idx = 0U;
    while (off < total) {
        if (total - off < 8U) return RMJ_ERR_CORRUPT_DATA;
        rmj_u32 clen = read_u32_le(glb_data + off);
        rmj_u32 ctype = read_u32_le(glb_data + off + 4U);
        off += 8U;
        if ((clen % 4U) != 0U || clen > total - off) return RMJ_ERR_CORRUPT_DATA;
        if (chunk_idx == 0U && ctype != GLB_CHUNK_JSON) return RMJ_ERR_CORRUPT_DATA;
        if (ctype == GLB_CHUNK_JSON && !json_ptr) {
            json_ptr = (const char*)(glb_data + off);
            json_len = clen;
        } else if (ctype == GLB_CHUNK_BIN && !bin_ptr) {
            bin_ptr = glb_data + off;
            bin_len = clen;
        }
        off += clen;
        chunk_idx++;
    }
    if (off != total || !json_ptr || json_len == 0U || !bin_ptr || bin_len == 0U) {
        return RMJ_ERR_CORRUPT_DATA;
    }

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    gltf_buf_view* views = (gltf_buf_view*)rmj_alloc_aligned(
        a, sizeof(gltf_buf_view) * GLTF_MAX_VIEWS, _Alignof(gltf_buf_view),
        RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS
    );
    gltf_accessor* accs = (gltf_accessor*)rmj_alloc_aligned(
        a, sizeof(gltf_accessor) * GLTF_MAX_ACCESSORS, _Alignof(gltf_accessor),
        RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS
    );
    gltf_image* imgs = (gltf_image*)rmj_alloc_aligned(
        a, sizeof(gltf_image) * GLTF_MAX_IMAGES, _Alignof(gltf_image),
        RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS
    );
    gltf_texture* texs = (gltf_texture*)rmj_alloc_aligned(
        a, sizeof(gltf_texture) * GLTF_MAX_TEXTURES, _Alignof(gltf_texture),
        RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS
    );
    if (!views || !accs || !imgs || !texs) {
        if (views) rmj_free_aligned(a, views, sizeof(gltf_buf_view) * GLTF_MAX_VIEWS, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        if (accs) rmj_free_aligned(a, accs, sizeof(gltf_accessor) * GLTF_MAX_ACCESSORS, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        if (imgs) rmj_free_aligned(a, imgs, sizeof(gltf_image) * GLTF_MAX_IMAGES, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        if (texs) rmj_free_aligned(a, texs, sizeof(gltf_texture) * GLTF_MAX_TEXTURES, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        return RMJ_ERR_OUT_OF_MEMORY;
    }

    rmj_u32 view_cnt = 0U, acc_cnt = 0U, img_cnt = 0U, tex_cnt = 0U;
    gltf_prim prim = { -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, 4, false }; /* mode defaults to 4 (TRIANGLES) */
    gltf_mat_tex_refs trefs = { -1, -1, -1, -1 };
    json_cur jc = { json_ptr, json_len, 0U, 0 };

    rmj_result res = RMJ_ERR_CORRUPT_DATA;
    if (j_consume(&jc, '{')) {
        bool ok = true;
        if (!j_consume(&jc, '}')) {
            for (;;) {
                char key[64];
                if (!j_read_str(&jc, key, sizeof(key)) || !j_consume(&jc, ':')) { ok = false; break; }
                if (strcmp(key, "bufferViews") == 0) ok = parse_buffer_views(&jc, views, &view_cnt);
                else if (strcmp(key, "accessors") == 0) ok = parse_accessors(&jc, accs, &acc_cnt);
                else if (strcmp(key, "images") == 0) ok = parse_images(&jc, imgs, &img_cnt);
                else if (strcmp(key, "textures") == 0) ok = parse_textures(&jc, texs, &tex_cnt);
                else if (strcmp(key, "meshes") == 0) ok = parse_first_mesh(&jc, &prim);
                else ok = j_skip_value(&jc);
                if (!ok) break;
                if (j_consume(&jc, '}')) break;
                if (!j_consume(&jc, ',')) { ok = false; break; }
            }
        }
        if (ok && prim.valid && prim.mode == 4 && prim.pos_acc >= 0 && (rmj_u32)prim.pos_acc < acc_cnt) {
            const gltf_accessor* p_acc = &accs[prim.pos_acc];
            rmj_u32 vc = p_acc->count;
            bool attrs_valid = (vc > 0U && vc <= 1048576U &&
                                !p_acc->is_sparse && !p_acc->normalized &&
                                p_acc->component_type == 5126U && strcmp(p_acc->type, "VEC3") == 0);
            if (attrs_valid && prim.idx_acc >= 0) {
                if ((rmj_u32)prim.idx_acc >= acc_cnt || accs[prim.idx_acc].is_sparse ||
                    accs[prim.idx_acc].normalized || strcmp(accs[prim.idx_acc].type, "SCALAR") != 0) {
                    attrs_valid = false;
                }
            }
            if (attrs_valid && prim.norm_acc >= 0) {
                if ((rmj_u32)prim.norm_acc >= acc_cnt || accs[prim.norm_acc].count != vc ||
                    accs[prim.norm_acc].is_sparse || accs[prim.norm_acc].normalized ||
                    accs[prim.norm_acc].component_type != 5126U || strcmp(accs[prim.norm_acc].type, "VEC3") != 0) {
                    attrs_valid = false;
                }
            }
            if (attrs_valid && prim.tangent_acc >= 0) {
                if ((rmj_u32)prim.tangent_acc >= acc_cnt || accs[prim.tangent_acc].count != vc ||
                    accs[prim.tangent_acc].is_sparse || accs[prim.tangent_acc].normalized ||
                    accs[prim.tangent_acc].component_type != 5126U || strcmp(accs[prim.tangent_acc].type, "VEC4") != 0) {
                    attrs_valid = false;
                }
            }
            if (attrs_valid && prim.uv_acc >= 0) {
                if ((rmj_u32)prim.uv_acc >= acc_cnt || accs[prim.uv_acc].count != vc ||
                    accs[prim.uv_acc].is_sparse || accs[prim.uv_acc].normalized ||
                    accs[prim.uv_acc].component_type != 5126U || strcmp(accs[prim.uv_acc].type, "VEC2") != 0) {
                    attrs_valid = false;
                }
            }
            if (attrs_valid && prim.uv1_acc >= 0) {
                if ((rmj_u32)prim.uv1_acc >= acc_cnt || accs[prim.uv1_acc].count != vc ||
                    accs[prim.uv1_acc].is_sparse || accs[prim.uv1_acc].normalized ||
                    accs[prim.uv1_acc].component_type != 5126U || strcmp(accs[prim.uv1_acc].type, "VEC2") != 0) {
                    attrs_valid = false;
                }
            }
            if (attrs_valid && prim.col_acc >= 0) {
                if ((rmj_u32)prim.col_acc >= acc_cnt || accs[prim.col_acc].count != vc ||
                    accs[prim.col_acc].is_sparse || accs[prim.col_acc].normalized ||
                    accs[prim.col_acc].component_type != 5126U ||
                    (strcmp(accs[prim.col_acc].type, "VEC3") != 0 && strcmp(accs[prim.col_acc].type, "VEC4") != 0)) {
                    attrs_valid = false;
                }
            }
            if (attrs_valid && prim.joints_acc >= 0) {
                if ((rmj_u32)prim.joints_acc >= acc_cnt || accs[prim.joints_acc].count != vc ||
                    accs[prim.joints_acc].is_sparse || accs[prim.joints_acc].normalized ||
                    strcmp(accs[prim.joints_acc].type, "VEC4") != 0 ||
                    (accs[prim.joints_acc].component_type != 5121U && accs[prim.joints_acc].component_type != 5123U)) {
                    attrs_valid = false;
                }
            }
            if (attrs_valid && prim.weights_acc >= 0) {
                if ((rmj_u32)prim.weights_acc >= acc_cnt || accs[prim.weights_acc].count != vc ||
                    accs[prim.weights_acc].is_sparse || accs[prim.weights_acc].normalized ||
                    accs[prim.weights_acc].component_type != 5126U || strcmp(accs[prim.weights_acc].type, "VEC4") != 0) {
                    attrs_valid = false;
                }
            }
            if (attrs_valid && prim.mat_idx >= 0) {
                if (!parse_material_at_index(json_ptr, json_len, prim.mat_idx,
                                             &out_result->material, &trefs, &out_result->has_material)) {
                    attrs_valid = false;
                }
            }
            if (attrs_valid) {
                rmj_u32 ic = (prim.idx_acc >= 0) ? accs[prim.idx_acc].count : vc;
                if (ic == 0U || ic > 3145728U || (ic % 3U) != 0U) {
                    res = RMJ_ERR_CORRUPT_DATA;
                } else {
                    rmj_vertex* verts = (rmj_vertex*)rmj_alloc_aligned(
                        a, sizeof(rmj_vertex) * (rmj_usize)vc, _Alignof(rmj_vertex),
                        RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS
                    );
                    rmj_u32* idxs = (rmj_u32*)rmj_alloc_aligned(
                        a, sizeof(rmj_u32) * (rmj_usize)ic, _Alignof(rmj_u32),
                        RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS
                    );
                    if (!verts || !idxs) {
                        if (verts) rmj_free_aligned(a, verts, sizeof(rmj_vertex) * (rmj_usize)vc, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                        if (idxs) rmj_free_aligned(a, idxs, sizeof(rmj_u32) * (rmj_usize)ic, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                        res = RMJ_ERR_OUT_OF_MEMORY;
                    } else {
                        memset(verts, 0, sizeof(rmj_vertex) * (rmj_usize)vc);
                        bool data_ok = true;
                        for (rmj_u32 i = 0U; i < vc; ++i) {
                            verts[i].color = rmj_v4(1.0f, 1.0f, 1.0f, 1.0f);
                            verts[i].normal = rmj_v3(0.0f, 1.0f, 0.0f);
                            verts[i].tangent = rmj_v4(1.0f, 0.0f, 0.0f, 1.0f);
                            const rmj_u8* pp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, p_acc, i, NULL);
                            if (!pp) { data_ok = false; break; }
                            verts[i].pos = rmj_v3(read_f32_le(pp), read_f32_le(pp + 4), read_f32_le(pp + 8));
                            if (!f32s_finite(&verts[i].pos.x, 3U)) { data_ok = false; break; }

                            if (prim.norm_acc >= 0) {
                                const gltf_accessor* na = &accs[prim.norm_acc];
                                const rmj_u8* np = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, na, i, NULL);
                                if (!np) { data_ok = false; break; }
                                verts[i].normal = rmj_v3(read_f32_le(np), read_f32_le(np + 4), read_f32_le(np + 8));
                                if (!f32s_finite(&verts[i].normal.x, 3U)) { data_ok = false; break; }
                            }
                            if (prim.tangent_acc >= 0) {
                                const gltf_accessor* ta = &accs[prim.tangent_acc];
                                const rmj_u8* tp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, ta, i, NULL);
                                if (!tp) { data_ok = false; break; }
                                verts[i].tangent = rmj_v4(read_f32_le(tp), read_f32_le(tp + 4), read_f32_le(tp + 8), read_f32_le(tp + 12));
                                if (!f32s_finite(&verts[i].tangent.x, 4U)) { data_ok = false; break; }
                            }
                            if (prim.uv_acc >= 0) {
                                const gltf_accessor* ua = &accs[prim.uv_acc];
                                const rmj_u8* up = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, ua, i, NULL);
                                if (!up) { data_ok = false; break; }
                                verts[i].uv = rmj_v2(read_f32_le(up), read_f32_le(up + 4));
                                if (!f32s_finite(&verts[i].uv.x, 2U)) { data_ok = false; break; }
                            }
                            if (prim.uv1_acc >= 0) {
                                const gltf_accessor* u1a = &accs[prim.uv1_acc];
                                const rmj_u8* u1p = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, u1a, i, NULL);
                                if (!u1p) { data_ok = false; break; }
                                verts[i].uv1 = rmj_v2(read_f32_le(u1p), read_f32_le(u1p + 4));
                                if (!f32s_finite(&verts[i].uv1.x, 2U)) { data_ok = false; break; }
                            }
                            if (prim.col_acc >= 0) {
                                const gltf_accessor* ca = &accs[prim.col_acc];
                                const rmj_u8* cp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, ca, i, NULL);
                                if (!cp) { data_ok = false; break; }
                                if (strcmp(ca->type, "VEC4") == 0) {
                                    verts[i].color = rmj_v4(read_f32_le(cp), read_f32_le(cp + 4), read_f32_le(cp + 8), read_f32_le(cp + 12));
                                } else {
                                    verts[i].color = rmj_v4(read_f32_le(cp), read_f32_le(cp + 4), read_f32_le(cp + 8), 1.0f);
                                }
                                if (!f32s_finite(&verts[i].color.x, 4U)) { data_ok = false; break; }
                            }
                            if (prim.joints_acc >= 0) {
                                const gltf_accessor* ja = &accs[prim.joints_acc];
                                const rmj_u8* jp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, ja, i, NULL);
                                if (!jp) { data_ok = false; break; }
                                if (ja->component_type == 5121U) {
                                    for (int k = 0; k < 4; ++k) verts[i].joints[k] = (rmj_u16)jp[k];
                                } else {
                                    for (int k = 0; k < 4; ++k) {
                                        verts[i].joints[k] = read_u16_le(jp + (rmj_usize)k * 2U);
                                    }
                                }
                            }
                            if (prim.weights_acc >= 0) {
                                const gltf_accessor* wa = &accs[prim.weights_acc];
                                const rmj_u8* wp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, wa, i, NULL);
                                if (!wp) { data_ok = false; break; }
                                for (int k = 0; k < 4; ++k) verts[i].weights[k] = read_f32_le(wp + (rmj_usize)k * 4U);
                                if (!f32s_finite(verts[i].weights, 4U)) { data_ok = false; break; }
                            }
                        }

                        if (data_ok) {
                            if (prim.idx_acc >= 0) {
                                const gltf_accessor* ia = &accs[prim.idx_acc];
                                for (rmj_u32 i = 0U; i < ic; ++i) {
                                    const rmj_u8* ip = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, ia, i, NULL);
                                    if (!ip) { data_ok = false; break; }
                                    rmj_u32 val = 0U;
                                    if (ia->component_type == 5121U) val = ip[0];
                                    else if (ia->component_type == 5123U) val = read_u16_le(ip);
                                    else if (ia->component_type == 5125U) val = read_u32_le(ip);
                                    else { data_ok = false; break; }
                                    if (val >= vc) { data_ok = false; break; }
                                    idxs[i] = val;
                                }
                            } else {
                                for (rmj_u32 i = 0U; i < ic; ++i) idxs[i] = i;
                            }
                        }

                        if (data_ok) {
                            out_result->mesh.vertices = verts;
                            out_result->mesh.vertex_count = vc;
                            out_result->mesh.indices = idxs;
                            out_result->mesh.index_count = ic;
                            if (prim.norm_acc < 0) {
                                for (rmj_u32 i = 0U; i < vc; ++i) verts[i].normal = rmj_v3(0.0f, 0.0f, 0.0f);
                                for (rmj_u32 t = 0U; t + 2U < ic; t += 3U) {
                                    rmj_vec3 p0 = verts[idxs[t]].pos;
                                    rmj_vec3 p1 = verts[idxs[t + 1U]].pos;
                                    rmj_vec3 p2 = verts[idxs[t + 2U]].pos;
                                    rmj_vec3 fn = rmj_v3_cross(rmj_v3_sub(p1, p0), rmj_v3_sub(p2, p0));
                                    verts[idxs[t]].normal = rmj_v3_add(verts[idxs[t]].normal, fn);
                                    verts[idxs[t + 1U]].normal = rmj_v3_add(verts[idxs[t + 1U]].normal, fn);
                                    verts[idxs[t + 2U]].normal = rmj_v3_add(verts[idxs[t + 2U]].normal, fn);
                                }
                                for (rmj_u32 i = 0U; i < vc; ++i) {
                                    verts[i].normal = rmj_v3_norm_fallback(verts[i].normal, rmj_v3(0.0f, 1.0f, 0.0f));
                                }
                            }
                            if (prim.tangent_acc < 0) {
                                for (rmj_u32 i = 0U; i < vc; ++i) {
                                    rmj_vec3 n = verts[i].normal;
                                    rmj_vec3 ref = (fabsf(n.x) > 0.9f) ? rmj_v3(0.0f, 1.0f, 0.0f) : rmj_v3(1.0f, 0.0f, 0.0f);
                                    rmj_vec3 t = rmj_v3_norm_fallback(rmj_v3_cross(ref, n), rmj_v3(1.0f, 0.0f, 0.0f));
                                    verts[i].tangent = rmj_v4(t.x, t.y, t.z, 1.0f);
                                }
                            }
                            rmj_mesh_payload_recompute_bounds(&out_result->mesh);
                            if (out_result->has_material) {
                                decode_gltf_tex_slot(bin_ptr, bin_len, views, view_cnt, imgs, img_cnt, texs, tex_cnt,
                                                     trefs.albedo_tex, true, a, &out_result->albedo_tex, &out_result->has_albedo_tex);
                                decode_gltf_tex_slot(bin_ptr, bin_len, views, view_cnt, imgs, img_cnt, texs, tex_cnt,
                                                     trefs.normal_tex, false, a, &out_result->normal_tex, &out_result->has_normal_tex);
                                decode_gltf_tex_slot(bin_ptr, bin_len, views, view_cnt, imgs, img_cnt, texs, tex_cnt,
                                                     trefs.mr_tex, false, a, &out_result->mr_tex, &out_result->has_mr_tex);
                                decode_gltf_tex_slot(bin_ptr, bin_len, views, view_cnt, imgs, img_cnt, texs, tex_cnt,
                                                     trefs.emissive_tex, true, a, &out_result->emissive_tex, &out_result->has_emissive_tex);
                            }
                            res = RMJ_OK;
                        } else {
                            rmj_free_aligned(a, verts, sizeof(rmj_vertex) * (rmj_usize)vc, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                            rmj_free_aligned(a, idxs, sizeof(rmj_u32) * (rmj_usize)ic, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                            res = RMJ_ERR_CORRUPT_DATA;
                        }
                    }
                }
            }
        }
    }

    if (!rmj_result_is_ok(res)) {
        rmj_gltf_import_result_destroy(out_result, a);
    }
    rmj_free_aligned(a, views, sizeof(gltf_buf_view) * GLTF_MAX_VIEWS, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    rmj_free_aligned(a, accs, sizeof(gltf_accessor) * GLTF_MAX_ACCESSORS, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    rmj_free_aligned(a, imgs, sizeof(gltf_image) * GLTF_MAX_IMAGES, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    rmj_free_aligned(a, texs, sizeof(gltf_texture) * GLTF_MAX_TEXTURES, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    return res;
}

rmj_result rmj_gltf_import_glb_file(
    const char* filepath,
    const rmj_allocator* alloc,
    rmj_gltf_import_result* out_result
) {
    if (!filepath || !filepath[0] || !out_result) return RMJ_ERR_INVALID_ARG;
    FILE* f = fopen(filepath, "rb");
    if (!f) return RMJ_ERR_IO;
    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return RMJ_ERR_IO; }
    long sz = ftell(f);
    if (sz <= 0 || (rmj_u64)sz > GLTF_MAX_FILE_BYTES) { fclose(f); return RMJ_ERR_CORRUPT_DATA; }
    if (fseek(f, 0, SEEK_SET) != 0) { fclose(f); return RMJ_ERR_IO; }

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_u8* buf = (rmj_u8*)rmj_alloc_aligned(a, (rmj_usize)sz, 16U, RMJ_ALLOC_STREAMING, RMJ_MEM_ASSETS);
    if (!buf) { fclose(f); return RMJ_ERR_OUT_OF_MEMORY; }
    rmj_usize nread = fread(buf, 1U, (rmj_usize)sz, f);
    fclose(f);
    if (nread != (rmj_usize)sz) {
        rmj_free_aligned(a, buf, (rmj_usize)sz, RMJ_ALLOC_STREAMING, RMJ_MEM_ASSETS);
        return RMJ_ERR_IO;
    }

    rmj_result r = rmj_gltf_import_glb_memory(buf, nread, a, out_result);
    rmj_free_aligned(a, buf, (rmj_usize)sz, RMJ_ALLOC_STREAMING, RMJ_MEM_ASSETS);
    return r;
}

void rmj_gltf_import_result_destroy(rmj_gltf_import_result* res, const rmj_allocator* alloc) {
    if (!res) return;
    rmj_mesh_payload_destroy(&res->mesh, alloc);
    rmj_texture_payload_destroy(&res->albedo_tex, alloc);
    rmj_texture_payload_destroy(&res->normal_tex, alloc);
    rmj_texture_payload_destroy(&res->mr_tex, alloc);
    rmj_texture_payload_destroy(&res->emissive_tex, alloc);
    memset(res, 0, sizeof(*res));
}
