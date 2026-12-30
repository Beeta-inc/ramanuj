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
#define GLTF_MAX_VIEWS 1024U
#define GLTF_MAX_ACCESSORS 4096U
#define GLTF_MAX_IMAGES 128U
#define GLTF_MAX_TEXTURES 128U
#define GLTF_MAX_TEX_DIM 8192U
#define GLTF_MAX_NODES 4096U
#define GLTF_MAX_MESHES 512U
#define GLTF_MAX_PRIMS_PER_MESH 64U
#define GLTF_MAX_MATERIALS 256U
#define GLTF_MAX_SCENES 64U
#define GLTF_MAX_SKINS 64U
#define GLTF_MAX_JOINTS_PER_SKIN 1024U
#define GLTF_MAX_ANIMS 256U
#define GLTF_MAX_SAMPLERS_PER_ANIM 2048U
#define GLTF_MAX_CHANNELS_PER_ANIM 2048U
#define GLTF_MAX_KEYS_PER_CHANNEL 262144U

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

typedef struct gltf_morph_acc {
    rmj_i32 pos_acc;
    rmj_i32 norm_acc;
    rmj_i32 tangent_acc;
} gltf_morph_acc;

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
    gltf_morph_acc targets[RMJ_GLTF_MAX_MORPH_TARGETS];
    rmj_u32 target_count;
} gltf_prim;

typedef struct gltf_mesh_parse {
    char       name[RMJ_GLTF_NAME_CAP];
    gltf_prim* prims;
    rmj_u32    prim_count;
    char       target_names[RMJ_GLTF_MAX_MORPH_TARGETS][RMJ_ASSET_NAME_CAP];
    rmj_u32    target_name_count;
} gltf_mesh_parse;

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
    volatile rmj_png_decode_state* vst = &st;
    rmj_png_mem_ctx ctx = { data, size, 0U };

    if (setjmp(png_jmpbuf(png_ptr)) != 0) {
        if (vst->rows) rmj_free_aligned(vst->alloc, vst->rows, vst->row_ptrs_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        if (vst->pixels) rmj_free_aligned(vst->alloc, vst->pixels, vst->px_bytes, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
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

typedef struct gltf_material_parse {
    char                 name[RMJ_GLTF_NAME_CAP];
    rmj_material_payload mat;
    gltf_mat_tex_refs    trefs;
} gltf_material_parse;

static bool count_json_array_items(json_cur j, rmj_u32* out_cnt);

static bool parse_material_obj(json_cur* j, gltf_material_parse* out_mp) {
    if (!j_consume(j, '{')) return false;
    memset(out_mp, 0, sizeof(*out_mp));
    out_mp->mat.base_color = rmj_v4(1.0f, 1.0f, 1.0f, 1.0f);
    out_mp->mat.metallic = 1.0f;
    out_mp->mat.roughness = 1.0f;
    out_mp->mat.normal_scale = 1.0f;
    out_mp->trefs.albedo_tex = -1;
    out_mp->trefs.mr_tex = -1;
    out_mp->trefs.normal_tex = -1;
    out_mp->trefs.emissive_tex = -1;
    if (j_consume(j, '}')) return true;
    for (;;) {
        char key[64];
        if (!j_read_str(j, key, sizeof(key)) || !j_consume(j, ':')) return false;
        if (strcmp(key, "name") == 0) {
            if (!j_read_str(j, out_mp->name, sizeof(out_mp->name))) return false;
        } else if (strcmp(key, "pbrMetallicRoughness") == 0) {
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
                        out_mp->mat.base_color = rmj_v4(fvals[0], fvals[1], fvals[2], fvals[3]);
                    } else if (strcmp(pk, "metallicFactor") == 0) {
                        if (!j_read_number(j, &dv) || !json_double_to_f32(dv, &out_mp->mat.metallic)) return false;
                    } else if (strcmp(pk, "roughnessFactor") == 0) {
                        if (!j_read_number(j, &dv) || !json_double_to_f32(dv, &out_mp->mat.roughness)) return false;
                    } else if (strcmp(pk, "baseColorTexture") == 0) {
                        if (!parse_tex_info_index(j, &out_mp->trefs.albedo_tex, NULL)) return false;
                    } else if (strcmp(pk, "metallicRoughnessTexture") == 0) {
                        if (!parse_tex_info_index(j, &out_mp->trefs.mr_tex, NULL)) return false;
                    } else {
                        if (!j_skip_value(j)) return false;
                    }
                    if (j_consume(j, '}')) break;
                    if (!j_consume(j, ',')) return false;
                }
            }
        } else if (strcmp(key, "normalTexture") == 0) {
            if (!parse_tex_info_index(j, &out_mp->trefs.normal_tex, &out_mp->mat.normal_scale)) return false;
        } else if (strcmp(key, "emissiveTexture") == 0) {
            if (!parse_tex_info_index(j, &out_mp->trefs.emissive_tex, NULL)) return false;
        } else if (strcmp(key, "emissiveFactor") == 0) {
            if (!j_consume(j, '[')) return false;
            rmj_f32 ev[3] = { 0.0f, 0.0f, 0.0f };
            double dv = 0.0;
            for (int c = 0; c < 3; ++c) {
                if (!j_read_number(j, &dv) || !json_double_to_f32(dv, &ev[c])) return false;
                if (c < 2 && !j_consume(j, ',')) return false;
            }
            if (!j_consume(j, ']')) return false;
            out_mp->mat.emissive = rmj_v3(ev[0], ev[1], ev[2]);
        } else {
            if (!j_skip_value(j)) return false;
        }
        if (j_consume(j, '}')) break;
        if (!j_consume(j, ',')) return false;
    }
    return true;
}

static bool parse_materials_array(json_cur* j, const rmj_allocator* a,
                                  gltf_material_parse** out_mats, rmj_u32* out_count) {
    *out_mats = NULL;
    *out_count = 0U;
    rmj_u32 cnt = 0U;
    if (!count_json_array_items(*j, &cnt) || cnt > GLTF_MAX_MATERIALS) return false;
    if (cnt == 0U) return j_consume(j, '[') && j_consume(j, ']');

    rmj_usize bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)cnt, sizeof(gltf_material_parse), &bytes)) return false;
    gltf_material_parse* mats = (gltf_material_parse*)rmj_alloc_aligned(
        a, bytes, _Alignof(gltf_material_parse), RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    if (!mats) return false;
    memset(mats, 0, bytes);

    bool ok = j_consume(j, '[');
    for (rmj_u32 i = 0U; ok && i < cnt; ++i) {
        ok = parse_material_obj(j, &mats[i]);
        if (ok && i + 1U < cnt) ok = j_consume(j, ',');
    }
    if (ok) ok = j_consume(j, ']');
    if (!ok) {
        rmj_free_aligned(a, mats, bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        return false;
    }
    *out_mats = mats;
    *out_count = cnt;
    return true;
}

static void free_parsed_meshes(const rmj_allocator* a, gltf_mesh_parse* meshes, rmj_u32 count) {
    if (!meshes) return;
    for (rmj_u32 mi = 0U; mi < count; ++mi) {
        if (meshes[mi].prims && meshes[mi].prim_count > 0U) {
            rmj_free_aligned(a, meshes[mi].prims,
                             sizeof(gltf_prim) * (rmj_usize)meshes[mi].prim_count,
                             RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        }
    }
    if (count > 0U) {
        rmj_free_aligned(a, meshes, sizeof(gltf_mesh_parse) * (rmj_usize)count,
                         RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    }
}

static bool parse_prim_obj(json_cur* j, gltf_prim* out_prim) {
    memset(out_prim, 0, sizeof(*out_prim));
    out_prim->pos_acc = out_prim->norm_acc = out_prim->tangent_acc = -1;
    out_prim->uv_acc = out_prim->uv1_acc = out_prim->col_acc = -1;
    out_prim->joints_acc = out_prim->weights_acc = out_prim->idx_acc = out_prim->mat_idx = -1;
    out_prim->mode = 4; /* glTF default mode: TRIANGLES */
    out_prim->valid = true;

    if (!j_consume(j, '{')) return false;
    if (j_consume(j, '}')) return true;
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
        } else if (strcmp(pk, "targets") == 0) {
            if (!j_consume(j, '[')) return false;
            if (!j_consume(j, ']')) {
                for (;;) {
                    if (out_prim->target_count >= RMJ_GLTF_MAX_MORPH_TARGETS) return false;
                    gltf_morph_acc* mt = &out_prim->targets[out_prim->target_count++];
                    mt->pos_acc = -1;
                    mt->norm_acc = -1;
                    mt->tangent_acc = -1;
                    if (!j_consume(j, '{')) return false;
                    if (!j_consume(j, '}')) {
                        for (;;) {
                            char mk[64];
                            if (!j_read_str(j, mk, sizeof(mk)) || !j_consume(j, ':')) return false;
                            if (!j_read_number(j, &dv)) return false;
                            rmj_i32 mai = -1;
                            if (!json_double_to_i32(dv, &mai)) return false;
                            if (strcmp(mk, "POSITION") == 0) mt->pos_acc = mai;
                            else if (strcmp(mk, "NORMAL") == 0) mt->norm_acc = mai;
                            else if (strcmp(mk, "TANGENT") == 0) mt->tangent_acc = mai;
                            if (j_consume(j, '}')) break;
                            if (!j_consume(j, ',')) return false;
                        }
                    }
                    if (j_consume(j, ']')) break;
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
    return true;
}

static bool parse_meshes_array(json_cur* j, const rmj_allocator* a,
                               gltf_mesh_parse** out_meshes, rmj_u32* out_count) {
    *out_meshes = NULL;
    *out_count = 0U;
    rmj_u32 mcnt = 0U;
    if (!count_json_array_items(*j, &mcnt) || mcnt > GLTF_MAX_MESHES) return false;
    if (mcnt == 0U) return j_consume(j, '[') && j_consume(j, ']');

    rmj_usize mbytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)mcnt, sizeof(gltf_mesh_parse), &mbytes)) return false;
    gltf_mesh_parse* meshes = (gltf_mesh_parse*)rmj_alloc_aligned(
        a, mbytes, _Alignof(gltf_mesh_parse), RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    if (!meshes) return false;
    memset(meshes, 0, mbytes);

    bool ok = j_consume(j, '[');
    for (rmj_u32 mi = 0U; ok && mi < mcnt; ++mi) {
        gltf_mesh_parse* mp = &meshes[mi];
        if (!j_consume(j, '{')) { ok = false; break; }
        if (!j_consume(j, '}')) {
            for (;;) {
                char key[64];
                if (!j_read_str(j, key, sizeof(key)) || !j_consume(j, ':')) { ok = false; break; }
                if (strcmp(key, "name") == 0) {
                    if (!j_read_str(j, mp->name, sizeof(mp->name))) { ok = false; break; }
                } else if (strcmp(key, "primitives") == 0) {
                    if (mp->prims) { ok = false; break; }
                    rmj_u32 pcnt = 0U;
                    if (!count_json_array_items(*j, &pcnt) || pcnt > GLTF_MAX_PRIMS_PER_MESH) {
                        ok = false; break;
                    }
                    if (pcnt == 0U) {
                        if (!j_consume(j, '[') || !j_consume(j, ']')) { ok = false; break; }
                    } else {
                        rmj_usize pbytes = 0U;
                        if (!rmj_mul_size_checked((rmj_usize)pcnt, sizeof(gltf_prim), &pbytes)) {
                            ok = false; break;
                        }
                        mp->prims = (gltf_prim*)rmj_alloc_aligned(
                            a, pbytes, _Alignof(gltf_prim), RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
                        if (!mp->prims) { ok = false; break; }
                        mp->prim_count = pcnt;
                        memset(mp->prims, 0, pbytes);
                        if (!j_consume(j, '[')) { ok = false; break; }
                        for (rmj_u32 pi = 0U; ok && pi < pcnt; ++pi) {
                            ok = parse_prim_obj(j, &mp->prims[pi]);
                            if (ok && pi + 1U < pcnt) ok = j_consume(j, ',');
                        }
                        if (ok && !j_consume(j, ']')) ok = false;
                        if (!ok) break;
                    }
                } else if (strcmp(key, "extras") == 0) {
                    if (!j_consume(j, '{')) {
                        if (!j_skip_value(j)) { ok = false; break; }
                    } else if (!j_consume(j, '}')) {
                        for (;;) {
                            char ek[64];
                            if (!j_read_str(j, ek, sizeof(ek)) || !j_consume(j, ':')) { ok = false; break; }
                            if (strcmp(ek, "targetNames") == 0) {
                                if (!j_consume(j, '[')) { ok = false; break; }
                                if (!j_consume(j, ']')) {
                                    for (;;) {
                                        if (mp->target_name_count < RMJ_GLTF_MAX_MORPH_TARGETS) {
                                            if (!j_read_str(j, mp->target_names[mp->target_name_count++],
                                                            RMJ_ASSET_NAME_CAP)) {
                                                ok = false; break;
                                            }
                                        } else {
                                            if (!j_read_str(j, NULL, 0U)) { ok = false; break; }
                                        }
                                        if (j_consume(j, ']')) break;
                                        if (!j_consume(j, ',')) { ok = false; break; }
                                    }
                                    if (!ok) break;
                                }
                            } else {
                                if (!j_skip_value(j)) { ok = false; break; }
                            }
                            if (j_consume(j, '}')) break;
                            if (!j_consume(j, ',')) { ok = false; break; }
                        }
                        if (!ok) break;
                    }
                } else {
                    if (!j_skip_value(j)) { ok = false; break; }
                }
                if (j_consume(j, '}')) break;
                if (!j_consume(j, ',')) { ok = false; break; }
            }
        }
        if (!ok) break;
        if (mi + 1U < mcnt && !j_consume(j, ',')) { ok = false; break; }
    }
    if (ok && !j_consume(j, ']')) ok = false;
    if (!ok) {
        free_parsed_meshes(a, meshes, mcnt);
        return false;
    }
    *out_meshes = meshes;
    *out_count = mcnt;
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
    if (strcmp(type, "MAT4") == 0) return 16U;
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

typedef struct gltf_node_info {
    char          name[RMJ_GLTF_NAME_CAP];
    rmj_i32       parent;
    rmj_i32       mesh;
    rmj_i32       skin;
    rmj_transform local_trs;
    bool          has_trs;
    bool          has_matrix;
} gltf_node_info;

static bool count_json_array_items(json_cur j, rmj_u32* out_cnt) {
    if (!j_consume(&j, '[')) return false;
    rmj_u32 cnt = 0U;
    if (j_consume(&j, ']')) { *out_cnt = 0U; return true; }
    for (;;) {
        if (!j_skip_value(&j)) return false;
        cnt++;
        if (j_consume(&j, ']')) break;
        if (!j_consume(&j, ',')) return false;
    }
    *out_cnt = cnt;
    return true;
}

static bool parse_f32_array(json_cur* j, rmj_f32* out, rmj_u32 count) {
    if (!j_consume(j, '[')) return false;
    for (rmj_u32 i = 0U; i < count; ++i) {
        double dv = 0.0;
        if (!j_read_number(j, &dv) || !json_double_to_f32(dv, &out[i])) return false;
        if (i + 1U < count && !j_consume(j, ',')) return false;
    }
    return j_consume(j, ']');
}

static bool decompose_gltf_mat4(const rmj_f32 m[16], rmj_transform* out_trs) {
    if (!f32s_finite(m, 16U)) return false;
    if (fabsf(m[3]) > 1e-3f || fabsf(m[7]) > 1e-3f ||
        fabsf(m[11]) > 1e-3f || fabsf(m[15] - 1.0f) > 1e-3f) {
        return false;
    }
    rmj_vec3 pos = rmj_v3(m[12], m[13], m[14]);
    rmj_vec3 c0 = rmj_v3(m[0], m[1], m[2]);
    rmj_vec3 c1 = rmj_v3(m[4], m[5], m[6]);
    rmj_vec3 c2 = rmj_v3(m[8], m[9], m[10]);

    rmj_f32 sx = rmj_v3_len(c0);
    rmj_f32 sy = rmj_v3_len(c1);
    rmj_f32 sz = rmj_v3_len(c2);
    if (sx < 1e-7f || sy < 1e-7f || sz < 1e-7f) return false;

    rmj_f32 det = rmj_v3_dot(c0, rmj_v3_cross(c1, c2));
    if (!isfinite(det) || fabsf(det) < 1e-12f) return false;
    if (det < 0.0f) {
        sx = -sx;
    }

    c0 = rmj_v3_scale(c0, 1.0f / sx);
    c1 = rmj_v3_scale(c1, 1.0f / sy);
    c2 = rmj_v3_scale(c2, 1.0f / sz);
    if (fabsf(rmj_v3_dot(c0, c1)) > 1e-2f ||
        fabsf(rmj_v3_dot(c0, c2)) > 1e-2f ||
        fabsf(rmj_v3_dot(c1, c2)) > 1e-2f) {
        return false;
    }

    rmj_mat4 rot_m = rmj_mat4_id();
    rot_m.m[0] = c0.x; rot_m.m[1] = c0.y; rot_m.m[2] = c0.z;
    rot_m.m[4] = c1.x; rot_m.m[5] = c1.y; rot_m.m[6] = c1.z;
    rot_m.m[8] = c2.x; rot_m.m[9] = c2.y; rot_m.m[10] = c2.z;

    rmj_quat q = rmj_mat4_to_quat(rot_m);
    if (!isfinite(q.x) || !isfinite(q.y) || !isfinite(q.z) || !isfinite(q.w) ||
        rmj_quat_dot(q, q) < 1e-8f) {
        return false;
    }
    out_trs->pos = pos;
    out_trs->rot = rmj_quat_norm(q);
    out_trs->scale = rmj_v3(sx, sy, sz);
    return true;
}

static bool parse_nodes_array(json_cur* j, const rmj_allocator* a,
                              gltf_node_info** out_nodes, rmj_u32* out_count) {
    *out_nodes = NULL;
    *out_count = 0U;
    rmj_u32 cnt = 0U;
    if (!count_json_array_items(*j, &cnt)) return false;
    if (cnt > GLTF_MAX_NODES) return false;
    if (cnt == 0U) {
        return j_consume(j, '[') && j_consume(j, ']');
    }

    rmj_usize nbytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)cnt, sizeof(gltf_node_info), &nbytes)) return false;
    gltf_node_info* nodes = (gltf_node_info*)rmj_alloc_aligned(
        a, nbytes, _Alignof(gltf_node_info), RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    if (!nodes) return false;
    memset(nodes, 0, nbytes);
    for (rmj_u32 i = 0U; i < cnt; ++i) {
        nodes[i].parent = -1;
        nodes[i].mesh = -1;
        nodes[i].skin = -1;
        nodes[i].local_trs = rmj_transform_id();
    }

    bool ok = j_consume(j, '[');
    for (rmj_u32 ni = 0U; ok && ni < cnt; ++ni) {
        if (!j_consume(j, '{')) { ok = false; break; }
        if (!j_consume(j, '}')) {
            for (;;) {
                char key[64];
                if (!j_read_str(j, key, sizeof(key)) || !j_consume(j, ':')) { ok = false; break; }
                if (strcmp(key, "name") == 0) {
                    if (!j_read_str(j, nodes[ni].name, sizeof(nodes[ni].name))) { ok = false; break; }
                } else if (strcmp(key, "mesh") == 0) {
                    double dv = 0.0;
                    rmj_i32 mi = -1;
                    if (nodes[ni].mesh != -1 || !j_read_number(j, &dv) ||
                        !json_double_to_i32(dv, &mi) || mi < 0) {
                        ok = false; break;
                    }
                    nodes[ni].mesh = mi;
                } else if (strcmp(key, "skin") == 0) {
                    double dv = 0.0;
                    rmj_i32 si = -1;
                    if (nodes[ni].skin != -1 || !j_read_number(j, &dv) ||
                        !json_double_to_i32(dv, &si) || si < 0) {
                        ok = false; break;
                    }
                    nodes[ni].skin = si;
                } else if (strcmp(key, "translation") == 0) {
                    rmj_f32 t[3];
                    if (nodes[ni].has_matrix || !parse_f32_array(j, t, 3U)) { ok = false; break; }
                    nodes[ni].local_trs.pos = rmj_v3(t[0], t[1], t[2]);
                    nodes[ni].has_trs = true;
                } else if (strcmp(key, "rotation") == 0) {
                    rmj_f32 r[4];
                    if (nodes[ni].has_matrix || !parse_f32_array(j, r, 4U)) { ok = false; break; }
                    rmj_quat q = { r[0], r[1], r[2], r[3] };
                    if (rmj_quat_dot(q, q) < 1e-8f) { ok = false; break; }
                    nodes[ni].local_trs.rot = rmj_quat_norm(q);
                    nodes[ni].has_trs = true;
                } else if (strcmp(key, "scale") == 0) {
                    rmj_f32 s[3];
                    if (nodes[ni].has_matrix || !parse_f32_array(j, s, 3U)) { ok = false; break; }
                    nodes[ni].local_trs.scale = rmj_v3(s[0], s[1], s[2]);
                    nodes[ni].has_trs = true;
                } else if (strcmp(key, "matrix") == 0) {
                    rmj_f32 mat[16];
                    if (nodes[ni].has_trs || !parse_f32_array(j, mat, 16U) ||
                        !decompose_gltf_mat4(mat, &nodes[ni].local_trs)) {
                        ok = false; break;
                    }
                    nodes[ni].has_matrix = true;
                } else if (strcmp(key, "children") == 0) {
                    if (!j_consume(j, '[')) { ok = false; break; }
                    if (!j_consume(j, ']')) {
                        for (;;) {
                            double dv = 0.0;
                            rmj_i32 ci = -1;
                            if (!j_read_number(j, &dv) || !json_double_to_i32(dv, &ci) ||
                                ci < 0 || (rmj_u32)ci >= cnt || (rmj_u32)ci == ni ||
                                nodes[ci].parent != -1) {
                                ok = false; break;
                            }
                            nodes[ci].parent = (rmj_i32)ni;
                            if (j_consume(j, ']')) break;
                            if (!j_consume(j, ',')) { ok = false; break; }
                        }
                    }
                } else {
                    if (!j_skip_value(j)) { ok = false; break; }
                }
                if (j_consume(j, '}')) break;
                if (!j_consume(j, ',')) { ok = false; break; }
            }
        }
        if (!ok) break;
        if (ni + 1U < cnt && !j_consume(j, ',')) { ok = false; break; }
    }
    if (ok && !j_consume(j, ']')) ok = false;

    /* Reject cycles in the node hierarchy */
    if (ok) {
        for (rmj_u32 i = 0U; i < cnt; ++i) {
            rmj_i32 cur = nodes[i].parent;
            rmj_u32 hops = 0U;
            while (cur >= 0) {
                if ((rmj_u32)cur == i || ++hops >= cnt) { ok = false; break; }
                cur = nodes[cur].parent;
            }
            if (!ok) break;
        }
    }

    if (!ok) {
        rmj_free_aligned(a, nodes, nbytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        return false;
    }
    *out_nodes = nodes;
    *out_count = cnt;
    return true;
}

static rmj_result parse_skins_pass(
    const char* json_ptr, rmj_usize json_len,
    const rmj_u8* bin_ptr, rmj_usize bin_len,
    const gltf_buf_view* views, rmj_u32 view_cnt,
    const gltf_accessor* accs, rmj_u32 acc_cnt,
    const gltf_node_info* nodes, rmj_u32 node_cnt,
    const rmj_allocator* a,
    rmj_gltf_skin_payload** out_skins, rmj_u32* out_count
) {
    *out_skins = NULL;
    *out_count = 0U;
    json_cur jc = { json_ptr, json_len, 0U, 0 };
    if (!j_consume(&jc, '{')) return RMJ_ERR_CORRUPT_DATA;
    if (j_consume(&jc, '}')) return RMJ_OK;

    for (;;) {
        char key[64];
        if (!j_read_str(&jc, key, sizeof(key)) || !j_consume(&jc, ':')) {
            return RMJ_ERR_CORRUPT_DATA;
        }
        if (strcmp(key, "skins") == 0) {
            rmj_u32 scnt = 0U;
            if (!count_json_array_items(jc, &scnt) || scnt > GLTF_MAX_SKINS) {
                return RMJ_ERR_CORRUPT_DATA;
            }
            if (scnt == 0U) {
                return (j_consume(&jc, '[') && j_consume(&jc, ']')) ? RMJ_OK : RMJ_ERR_CORRUPT_DATA;
            }
            rmj_usize sbytes = 0U;
            if (!rmj_mul_size_checked((rmj_usize)scnt, sizeof(rmj_gltf_skin_payload), &sbytes)) {
                return RMJ_ERR_CAPACITY;
            }
            rmj_gltf_skin_payload* skins = (rmj_gltf_skin_payload*)rmj_alloc_aligned(
                a, sbytes, _Alignof(rmj_gltf_skin_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            if (!skins) return RMJ_ERR_OUT_OF_MEMORY;
            memset(skins, 0, sbytes);
            *out_skins = skins;
            *out_count = scnt;

            if (!j_consume(&jc, '[')) return RMJ_ERR_CORRUPT_DATA;
            for (rmj_u32 si = 0U; si < scnt; ++si) {
                if (!j_consume(&jc, '{')) return RMJ_ERR_CORRUPT_DATA;
                rmj_i32 ibm_acc = -1;
                bool has_ibm = false;
                rmj_i32* joint_nodes = NULL;
                rmj_u32 jcnt = 0U;
                rmj_result sres = RMJ_OK;

                if (!j_consume(&jc, '}')) {
                    for (;;) {
                        char sk[64];
                        if (!j_read_str(&jc, sk, sizeof(sk)) || !j_consume(&jc, ':')) {
                            sres = RMJ_ERR_CORRUPT_DATA; break;
                        }
                        if (strcmp(sk, "name") == 0) {
                            if (!j_read_str(&jc, skins[si].name, sizeof(skins[si].name))) {
                                sres = RMJ_ERR_CORRUPT_DATA; break;
                            }
                        } else if (strcmp(sk, "inverseBindMatrices") == 0) {
                            double dv = 0.0;
                            if (has_ibm || !j_read_number(&jc, &dv) || !json_double_to_i32(dv, &ibm_acc)) {
                                sres = RMJ_ERR_CORRUPT_DATA; break;
                            }
                            has_ibm = true;
                        } else if (strcmp(sk, "joints") == 0) {
                            if (joint_nodes) { sres = RMJ_ERR_CORRUPT_DATA; break; }
                            if (!count_json_array_items(jc, &jcnt) || jcnt == 0U ||
                                jcnt > GLTF_MAX_JOINTS_PER_SKIN) {
                                sres = RMJ_ERR_CORRUPT_DATA; break;
                            }
                            rmj_usize jn_bytes = 0U;
                            if (!rmj_mul_size_checked((rmj_usize)jcnt, sizeof(rmj_i32), &jn_bytes)) {
                                sres = RMJ_ERR_CAPACITY; break;
                            }
                            joint_nodes = (rmj_i32*)rmj_alloc_aligned(
                                a, jn_bytes, _Alignof(rmj_i32), RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
                            if (!joint_nodes) { sres = RMJ_ERR_OUT_OF_MEMORY; break; }
                            if (!j_consume(&jc, '[')) { sres = RMJ_ERR_CORRUPT_DATA; break; }
                            for (rmj_u32 ji = 0U; ji < jcnt; ++ji) {
                                double dv = 0.0;
                                if (!j_read_number(&jc, &dv) || !json_double_to_i32(dv, &joint_nodes[ji]) ||
                                    joint_nodes[ji] < 0 || (rmj_u32)joint_nodes[ji] >= node_cnt) {
                                    sres = RMJ_ERR_CORRUPT_DATA; break;
                                }
                                if (ji + 1U < jcnt && !j_consume(&jc, ',')) {
                                    sres = RMJ_ERR_CORRUPT_DATA; break;
                                }
                            }
                            if (rmj_result_is_ok(sres) && !j_consume(&jc, ']')) {
                                sres = RMJ_ERR_CORRUPT_DATA;
                            }
                        } else {
                            if (!j_skip_value(&jc)) { sres = RMJ_ERR_CORRUPT_DATA; break; }
                        }
                        if (!rmj_result_is_ok(sres)) break;
                        if (j_consume(&jc, '}')) break;
                        if (!j_consume(&jc, ',')) { sres = RMJ_ERR_CORRUPT_DATA; break; }
                    }
                }

                if (rmj_result_is_ok(sres) && (!joint_nodes || jcnt == 0U || !nodes)) {
                    sres = RMJ_ERR_CORRUPT_DATA;
                }
                /* Reject duplicate joint node indices in a single skin */
                if (rmj_result_is_ok(sres)) {
                    for (rmj_u32 i = 0U; i < jcnt && rmj_result_is_ok(sres); ++i) {
                        for (rmj_u32 j = i + 1U; j < jcnt; ++j) {
                            if (joint_nodes[i] == joint_nodes[j]) {
                                sres = RMJ_ERR_CORRUPT_DATA; break;
                            }
                        }
                    }
                }
                /* Validate optional inverseBindMatrices accessor */
                if (rmj_result_is_ok(sres) && ibm_acc >= 0) {
                    if ((rmj_u32)ibm_acc >= acc_cnt || accs[ibm_acc].is_sparse ||
                        accs[ibm_acc].normalized || accs[ibm_acc].component_type != 5126U ||
                        strcmp(accs[ibm_acc].type, "MAT4") != 0 ||
                        accs[ibm_acc].count != jcnt) {
                        sres = RMJ_ERR_CORRUPT_DATA;
                    }
                }

                if (rmj_result_is_ok(sres)) {
                    rmj_usize jbytes = 0U;
                    if (!rmj_mul_size_checked((rmj_usize)jcnt, sizeof(rmj_gltf_joint_payload), &jbytes)) {
                        sres = RMJ_ERR_CAPACITY;
                    } else {
                        rmj_gltf_joint_payload* joints = (rmj_gltf_joint_payload*)rmj_alloc_aligned(
                            a, jbytes, _Alignof(rmj_gltf_joint_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                        if (!joints) {
                            sres = RMJ_ERR_OUT_OF_MEMORY;
                        } else {
                            memset(joints, 0, jbytes);
                            skins[si].joints = joints;
                            skins[si].joint_count = jcnt;

                            for (rmj_u32 ji = 0U; ji < jcnt; ++ji) {
                                rmj_i32 ni = joint_nodes[ji];
                                memcpy(joints[ji].name, nodes[ni].name, sizeof(joints[ji].name));
                                joints[ji].node_index = ni;
                                joints[ji].local_bind_pose = nodes[ni].local_trs;
                                joints[ji].parent_index = UINT32_MAX;
                                joints[ji].inverse_bind_matrix = rmj_mat4_id();

                                /* Walk node ancestors to find nearest parent joint inside this skin,
                                 * baking any intermediate non-joint ancestor transforms along the way */
                                rmj_transform baked_local = nodes[ni].local_trs;
                                rmj_i32 anc = nodes[ni].parent;
                                rmj_u32 hops = 0U;
                                while (anc >= 0 && hops < node_cnt) {
                                    bool matched = false;
                                    for (rmj_u32 pj = 0U; pj < jcnt; ++pj) {
                                        if (joint_nodes[pj] == anc) {
                                            joints[ji].parent_index = pj;
                                            matched = true;
                                            break;
                                        }
                                    }
                                    if (matched) break;
                                    baked_local = rmj_transform_mul(nodes[anc].local_trs, baked_local);
                                    anc = nodes[anc].parent;
                                    hops++;
                                }
                                joints[ji].local_bind_pose = baked_local;

                                if (ibm_acc >= 0) {
                                    const rmj_u8* mp = get_accessor_elem(
                                        bin_ptr, bin_len, views, view_cnt, &accs[ibm_acc], ji, NULL);
                                    if (!mp) { sres = RMJ_ERR_CORRUPT_DATA; break; }
                                    for (rmj_u32 e = 0U; e < 16U; ++e) {
                                        joints[ji].inverse_bind_matrix.m[e] =
                                            read_f32_le(mp + (rmj_usize)e * 4U);
                                    }
                                    if (!f32s_finite(joints[ji].inverse_bind_matrix.m, 16U)) {
                                        sres = RMJ_ERR_CORRUPT_DATA; break;
                                    }
                                    joints[ji].has_inverse_bind = true;
                                }
                            }
                        }
                    }
                }

                if (joint_nodes) {
                    rmj_free_aligned(a, joint_nodes, sizeof(rmj_i32) * (rmj_usize)jcnt,
                                     RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
                }
                if (!rmj_result_is_ok(sres)) return sres;
                if (si + 1U < scnt && !j_consume(&jc, ',')) return RMJ_ERR_CORRUPT_DATA;
            }
            return j_consume(&jc, ']') ? RMJ_OK : RMJ_ERR_CORRUPT_DATA;
        }
        if (!j_skip_value(&jc)) return RMJ_ERR_CORRUPT_DATA;
        if (j_consume(&jc, '}')) break;
        if (!j_consume(&jc, ',')) return RMJ_ERR_CORRUPT_DATA;
    }
    return RMJ_OK;
}

typedef struct gltf_anim_sampler_desc {
    rmj_i32              input_acc;
    rmj_i32              output_acc;
    rmj_gltf_anim_interp interp;
} gltf_anim_sampler_desc;

typedef struct gltf_anim_channel_raw {
    rmj_i32            sampler_idx;
    rmj_i32            target_node;
    rmj_gltf_anim_path path;
} gltf_anim_channel_raw;

static rmj_result parse_animations_pass(
    const char* json_ptr, rmj_usize json_len,
    const rmj_u8* bin_ptr, rmj_usize bin_len,
    const gltf_buf_view* views, rmj_u32 view_cnt,
    const gltf_accessor* accs, rmj_u32 acc_cnt,
    rmj_u32 node_cnt,
    rmj_u32 morph_target_count,
    const rmj_gltf_skin_payload* skin0,
    const rmj_allocator* a,
    rmj_gltf_anim_clip_payload** out_anims, rmj_u32* out_count
) {
    *out_anims = NULL;
    *out_count = 0U;
    json_cur jc = { json_ptr, json_len, 0U, 0 };
    if (!j_consume(&jc, '{')) return RMJ_ERR_CORRUPT_DATA;
    if (j_consume(&jc, '}')) return RMJ_OK;

    for (;;) {
        char key[64];
        if (!j_read_str(&jc, key, sizeof(key)) || !j_consume(&jc, ':')) {
            return RMJ_ERR_CORRUPT_DATA;
        }
        if (strcmp(key, "animations") == 0) {
            rmj_u32 acnt = 0U;
            if (!count_json_array_items(jc, &acnt) || acnt > GLTF_MAX_ANIMS) {
                return RMJ_ERR_CORRUPT_DATA;
            }
            if (acnt == 0U) {
                return (j_consume(&jc, '[') && j_consume(&jc, ']')) ? RMJ_OK : RMJ_ERR_CORRUPT_DATA;
            }
            rmj_usize abytes = 0U;
            if (!rmj_mul_size_checked((rmj_usize)acnt, sizeof(rmj_gltf_anim_clip_payload), &abytes)) {
                return RMJ_ERR_CAPACITY;
            }
            rmj_gltf_anim_clip_payload* anims = (rmj_gltf_anim_clip_payload*)rmj_alloc_aligned(
                a, abytes, _Alignof(rmj_gltf_anim_clip_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            if (!anims) return RMJ_ERR_OUT_OF_MEMORY;
            memset(anims, 0, abytes);
            *out_anims = anims;
            *out_count = acnt;

            if (!j_consume(&jc, '[')) return RMJ_ERR_CORRUPT_DATA;
            for (rmj_u32 ai = 0U; ai < acnt; ++ai) {
                if (!j_consume(&jc, '{')) return RMJ_ERR_CORRUPT_DATA;
                gltf_anim_sampler_desc* samplers = NULL;
                rmj_u32 samp_cnt = 0U;
                gltf_anim_channel_raw* raw_chs = NULL;
                rmj_u32 ch_cnt = 0U;
                rmj_result ares = RMJ_OK;

                if (!j_consume(&jc, '}')) {
                    for (;;) {
                        char ak[64];
                        if (!j_read_str(&jc, ak, sizeof(ak)) || !j_consume(&jc, ':')) {
                            ares = RMJ_ERR_CORRUPT_DATA; break;
                        }
                        if (strcmp(ak, "name") == 0) {
                            if (!j_read_str(&jc, anims[ai].name, sizeof(anims[ai].name))) {
                                ares = RMJ_ERR_CORRUPT_DATA; break;
                            }
                        } else if (strcmp(ak, "samplers") == 0) {
                            if (samplers) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                            if (!count_json_array_items(jc, &samp_cnt) ||
                                samp_cnt > GLTF_MAX_SAMPLERS_PER_ANIM) {
                                ares = RMJ_ERR_CORRUPT_DATA; break;
                            }
                            if (samp_cnt == 0U) {
                                if (!j_consume(&jc, '[') || !j_consume(&jc, ']')) {
                                    ares = RMJ_ERR_CORRUPT_DATA; break;
                                }
                            } else {
                                rmj_usize sb = 0U;
                                if (!rmj_mul_size_checked((rmj_usize)samp_cnt, sizeof(gltf_anim_sampler_desc), &sb)) {
                                    ares = RMJ_ERR_CAPACITY; break;
                                }
                                samplers = (gltf_anim_sampler_desc*)rmj_alloc_aligned(
                                    a, sb, _Alignof(gltf_anim_sampler_desc), RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
                                if (!samplers) { ares = RMJ_ERR_OUT_OF_MEMORY; break; }
                                if (!j_consume(&jc, '[')) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                                for (rmj_u32 si = 0U; si < samp_cnt; ++si) {
                                    samplers[si].input_acc = -1;
                                    samplers[si].output_acc = -1;
                                    samplers[si].interp = RMJ_GLTF_ANIM_INTERP_LINEAR;
                                    if (!j_consume(&jc, '{')) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                                    if (!j_consume(&jc, '}')) {
                                        for (;;) {
                                            char sk[64];
                                            if (!j_read_str(&jc, sk, sizeof(sk)) || !j_consume(&jc, ':')) {
                                                ares = RMJ_ERR_CORRUPT_DATA; break;
                                            }
                                            double dv = 0.0;
                                            if (strcmp(sk, "input") == 0) {
                                                if (!j_read_number(&jc, &dv) || !json_double_to_i32(dv, &samplers[si].input_acc)) {
                                                    ares = RMJ_ERR_CORRUPT_DATA; break;
                                                }
                                            } else if (strcmp(sk, "output") == 0) {
                                                if (!j_read_number(&jc, &dv) || !json_double_to_i32(dv, &samplers[si].output_acc)) {
                                                    ares = RMJ_ERR_CORRUPT_DATA; break;
                                                }
                                            } else if (strcmp(sk, "interpolation") == 0) {
                                                char mode[32];
                                                if (!j_read_str(&jc, mode, sizeof(mode))) {
                                                    ares = RMJ_ERR_CORRUPT_DATA; break;
                                                }
                                                if (strcmp(mode, "LINEAR") == 0) {
                                                    samplers[si].interp = RMJ_GLTF_ANIM_INTERP_LINEAR;
                                                } else if (strcmp(mode, "STEP") == 0) {
                                                    samplers[si].interp = RMJ_GLTF_ANIM_INTERP_STEP;
                                                } else if (strcmp(mode, "CUBICSPLINE") == 0) {
                                                    samplers[si].interp = RMJ_GLTF_ANIM_INTERP_CUBICSPLINE;
                                                } else {
                                                    ares = RMJ_ERR_CORRUPT_DATA; break;
                                                }
                                            } else {
                                                if (!j_skip_value(&jc)) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                                            }
                                            if (!rmj_result_is_ok(ares)) break;
                                            if (j_consume(&jc, '}')) break;
                                            if (!j_consume(&jc, ',')) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                                        }
                                    }
                                    if (!rmj_result_is_ok(ares)) break;
                                    if (si + 1U < samp_cnt && !j_consume(&jc, ',')) {
                                        ares = RMJ_ERR_CORRUPT_DATA; break;
                                    }
                                }
                                if (rmj_result_is_ok(ares) && !j_consume(&jc, ']')) {
                                    ares = RMJ_ERR_CORRUPT_DATA;
                                }
                            }
                        } else if (strcmp(ak, "channels") == 0) {
                            if (raw_chs) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                            if (!count_json_array_items(jc, &ch_cnt) ||
                                ch_cnt > GLTF_MAX_CHANNELS_PER_ANIM) {
                                ares = RMJ_ERR_CORRUPT_DATA; break;
                            }
                            if (ch_cnt == 0U) {
                                if (!j_consume(&jc, '[') || !j_consume(&jc, ']')) {
                                    ares = RMJ_ERR_CORRUPT_DATA; break;
                                }
                            } else {
                                rmj_usize cb = 0U;
                                if (!rmj_mul_size_checked((rmj_usize)ch_cnt, sizeof(gltf_anim_channel_raw), &cb)) {
                                    ares = RMJ_ERR_CAPACITY; break;
                                }
                                raw_chs = (gltf_anim_channel_raw*)rmj_alloc_aligned(
                                    a, cb, _Alignof(gltf_anim_channel_raw), RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
                                if (!raw_chs) { ares = RMJ_ERR_OUT_OF_MEMORY; break; }
                                if (!j_consume(&jc, '[')) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                                for (rmj_u32 ci = 0U; ci < ch_cnt; ++ci) {
                                    raw_chs[ci].sampler_idx = -1;
                                    raw_chs[ci].target_node = -1;
                                    raw_chs[ci].path = RMJ_GLTF_ANIM_PATH_TRANSLATION;
                                    bool has_path = false;
                                    if (!j_consume(&jc, '{')) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                                    if (!j_consume(&jc, '}')) {
                                        for (;;) {
                                            char ck[64];
                                            if (!j_read_str(&jc, ck, sizeof(ck)) || !j_consume(&jc, ':')) {
                                                ares = RMJ_ERR_CORRUPT_DATA; break;
                                            }
                                            double dv = 0.0;
                                            if (strcmp(ck, "sampler") == 0) {
                                                if (!j_read_number(&jc, &dv) || !json_double_to_i32(dv, &raw_chs[ci].sampler_idx)) {
                                                    ares = RMJ_ERR_CORRUPT_DATA; break;
                                                }
                                            } else if (strcmp(ck, "target") == 0) {
                                                if (!j_consume(&jc, '{')) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                                                if (!j_consume(&jc, '}')) {
                                                    for (;;) {
                                                        char tk[64];
                                                        if (!j_read_str(&jc, tk, sizeof(tk)) || !j_consume(&jc, ':')) {
                                                            ares = RMJ_ERR_CORRUPT_DATA; break;
                                                        }
                                                        if (strcmp(tk, "node") == 0) {
                                                            if (!j_read_number(&jc, &dv) || !json_double_to_i32(dv, &raw_chs[ci].target_node)) {
                                                                ares = RMJ_ERR_CORRUPT_DATA; break;
                                                            }
                                                        } else if (strcmp(tk, "path") == 0) {
                                                            char pstr[32];
                                                            if (!j_read_str(&jc, pstr, sizeof(pstr))) {
                                                                ares = RMJ_ERR_CORRUPT_DATA; break;
                                                            }
                                                            has_path = true;
                                                            if (strcmp(pstr, "translation") == 0) {
                                                                raw_chs[ci].path = RMJ_GLTF_ANIM_PATH_TRANSLATION;
                                                            } else if (strcmp(pstr, "rotation") == 0) {
                                                                raw_chs[ci].path = RMJ_GLTF_ANIM_PATH_ROTATION;
                                                            } else if (strcmp(pstr, "scale") == 0) {
                                                                raw_chs[ci].path = RMJ_GLTF_ANIM_PATH_SCALE;
                                                            } else if (strcmp(pstr, "weights") == 0) {
                                                                if (morph_target_count == 0U) {
                                                                    ares = RMJ_ERR_UNSUPPORTED_VERSION; break;
                                                                }
                                                                raw_chs[ci].path = RMJ_GLTF_ANIM_PATH_WEIGHTS;
                                                            } else {
                                                                ares = RMJ_ERR_CORRUPT_DATA; break;
                                                            }
                                                        } else {
                                                            if (!j_skip_value(&jc)) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                                                        }
                                                        if (!rmj_result_is_ok(ares)) break;
                                                        if (j_consume(&jc, '}')) break;
                                                        if (!j_consume(&jc, ',')) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                                                    }
                                                }
                                            } else {
                                                if (!j_skip_value(&jc)) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                                            }
                                            if (!rmj_result_is_ok(ares)) break;
                                            if (j_consume(&jc, '}')) break;
                                            if (!j_consume(&jc, ',')) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                                        }
                                    }
                                    if (rmj_result_is_ok(ares) && !has_path) ares = RMJ_ERR_CORRUPT_DATA;
                                    if (!rmj_result_is_ok(ares)) break;
                                    if (ci + 1U < ch_cnt && !j_consume(&jc, ',')) {
                                        ares = RMJ_ERR_CORRUPT_DATA; break;
                                    }
                                }
                                if (rmj_result_is_ok(ares) && !j_consume(&jc, ']')) {
                                    ares = RMJ_ERR_CORRUPT_DATA;
                                }
                            }
                        } else {
                            if (!j_skip_value(&jc)) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                        }
                        if (!rmj_result_is_ok(ares)) break;
                        if (j_consume(&jc, '}')) break;
                        if (!j_consume(&jc, ',')) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                    }
                }

                /* Decode validated channel keyframes after both samplers and channels are read */
                if (rmj_result_is_ok(ares) && ch_cnt > 0U) {
                    if (!samplers || samp_cnt == 0U || !raw_chs) {
                        ares = RMJ_ERR_CORRUPT_DATA;
                    } else {
                        rmj_usize cbytes = 0U;
                        if (!rmj_mul_size_checked((rmj_usize)ch_cnt, sizeof(rmj_gltf_anim_channel_payload), &cbytes)) {
                            ares = RMJ_ERR_CAPACITY;
                        } else {
                            rmj_gltf_anim_channel_payload* dst_chs =
                                (rmj_gltf_anim_channel_payload*)rmj_alloc_aligned(
                                    a, cbytes, _Alignof(rmj_gltf_anim_channel_payload),
                                    RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                            if (!dst_chs) {
                                ares = RMJ_ERR_OUT_OF_MEMORY;
                            } else {
                                memset(dst_chs, 0, cbytes);
                                anims[ai].channels = dst_chs;
                                anims[ai].channel_count = ch_cnt;
                                rmj_f32 max_t = 0.0f;

                                for (rmj_u32 ci = 0U; ci < ch_cnt && rmj_result_is_ok(ares); ++ci) {
                                    const gltf_anim_channel_raw* rc = &raw_chs[ci];
                                    if (rc->sampler_idx < 0 || (rmj_u32)rc->sampler_idx >= samp_cnt ||
                                        rc->target_node < 0 || (rmj_u32)rc->target_node >= node_cnt) {
                                        ares = RMJ_ERR_CORRUPT_DATA; break;
                                    }
                                    const gltf_anim_sampler_desc* sp = &samplers[rc->sampler_idx];
                                    if (sp->input_acc < 0 || (rmj_u32)sp->input_acc >= acc_cnt ||
                                        sp->output_acc < 0 || (rmj_u32)sp->output_acc >= acc_cnt) {
                                        ares = RMJ_ERR_CORRUPT_DATA; break;
                                    }
                                    const gltf_accessor* ia = &accs[sp->input_acc];
                                    const gltf_accessor* oa = &accs[sp->output_acc];
                                    bool is_weights = (rc->path == RMJ_GLTF_ANIM_PATH_WEIGHTS);
                                    const char* expect_type = is_weights ? "SCALAR" :
                                        ((rc->path == RMJ_GLTF_ANIM_PATH_ROTATION) ? "VEC4" : "VEC3");
                                    bool cubic = (sp->interp == RMJ_GLTF_ANIM_INTERP_CUBICSPLINE);
                                    rmj_usize per_key = is_weights ? (rmj_usize)morph_target_count : 1U;
                                    rmj_usize expect_out = 0U;
                                    if (!rmj_mul_size_checked((rmj_usize)ia->count, per_key, &expect_out) ||
                                        (cubic && !rmj_mul_size_checked(expect_out, 3U, &expect_out))) {
                                        ares = RMJ_ERR_CAPACITY; break;
                                    }
                                    if (ia->is_sparse || ia->normalized || ia->component_type != 5126U ||
                                        strcmp(ia->type, "SCALAR") != 0 || ia->count == 0U ||
                                        ia->count > GLTF_MAX_KEYS_PER_CHANNEL ||
                                        oa->is_sparse || oa->normalized || oa->component_type != 5126U ||
                                        strcmp(oa->type, expect_type) != 0 || (rmj_usize)oa->count != expect_out) {
                                        ares = RMJ_ERR_CORRUPT_DATA; break;
                                    }

                                    rmj_u32 kc = ia->count;
                                    rmj_gltf_anim_channel_payload* dc = &dst_chs[ci];
                                    dc->target_node = rc->target_node;
                                    dc->target_joint = UINT32_MAX;
                                    dc->path = rc->path;
                                    dc->interp = sp->interp;
                                    if (skin0) {
                                        for (rmj_u32 ji = 0U; ji < skin0->joint_count; ++ji) {
                                            if (skin0->joints[ji].node_index == rc->target_node) {
                                                dc->target_joint = ji;
                                                break;
                                            }
                                        }
                                    }

                                    if (is_weights) {
                                        rmj_usize t_bytes = 0U, v_count = 0U, v_bytes = 0U;
                                        if (!rmj_mul_size_checked((rmj_usize)kc, sizeof(rmj_f32), &t_bytes) ||
                                            !rmj_mul_size_checked((rmj_usize)kc, (rmj_usize)morph_target_count, &v_count) ||
                                            !rmj_mul_size_checked(v_count, sizeof(rmj_f32), &v_bytes)) {
                                            ares = RMJ_ERR_CAPACITY; break;
                                        }
                                        dc->weight_times = (rmj_f32*)rmj_alloc_aligned(
                                            a, t_bytes, _Alignof(rmj_f32), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                                        dc->weight_values = (rmj_f32*)rmj_alloc_aligned(
                                            a, v_bytes, _Alignof(rmj_f32), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                                        dc->weight_target_count = morph_target_count;
                                        dc->key_count = kc;
                                        if (!dc->weight_times || !dc->weight_values) {
                                            ares = RMJ_ERR_OUT_OF_MEMORY; break;
                                        }
                                        if (cubic) {
                                            dc->weight_in_tangents = (rmj_f32*)rmj_alloc_aligned(
                                                a, v_bytes, _Alignof(rmj_f32), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                                            dc->weight_out_tangents = (rmj_f32*)rmj_alloc_aligned(
                                                a, v_bytes, _Alignof(rmj_f32), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                                            if (!dc->weight_in_tangents || !dc->weight_out_tangents) {
                                                ares = RMJ_ERR_OUT_OF_MEMORY; break;
                                            }
                                        }
                                        for (rmj_u32 k = 0U; k < kc && rmj_result_is_ok(ares); ++k) {
                                            const rmj_u8* tp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, ia, k, NULL);
                                            if (!tp) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                                            rmj_f32 t = read_f32_le(tp);
                                            if (!isfinite(t) || t < 0.0f ||
                                                (k > 0U && t < dc->weight_times[k - 1U])) {
                                                ares = RMJ_ERR_CORRUPT_DATA; break;
                                            }
                                            dc->weight_times[k] = t;
                                            if (t > max_t) max_t = t;
                                            rmj_u32 dst_base = k * morph_target_count;
                                            rmj_u32 src_base = cubic ? (k * 3U * morph_target_count) : dst_base;
                                            for (rmj_u32 mt = 0U; mt < morph_target_count; ++mt) {
                                                rmj_u32 val_idx = cubic ? (src_base + morph_target_count + mt) : (src_base + mt);
                                                const rmj_u8* vp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, oa, val_idx, NULL);
                                                if (!vp) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                                                rmj_f32 wv = read_f32_le(vp);
                                                if (!isfinite(wv)) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                                                dc->weight_values[dst_base + mt] = wv;
                                                if (cubic) {
                                                    const rmj_u8* inp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, oa, src_base + mt, NULL);
                                                    const rmj_u8* outp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, oa, src_base + 2U * morph_target_count + mt, NULL);
                                                    if (!inp || !outp) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                                                    rmj_f32 wi = read_f32_le(inp);
                                                    rmj_f32 wo = read_f32_le(outp);
                                                    if (!isfinite(wi) || !isfinite(wo)) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                                                    dc->weight_in_tangents[dst_base + mt] = wi;
                                                    dc->weight_out_tangents[dst_base + mt] = wo;
                                                }
                                            }
                                        }
                                    } else if (rc->path == RMJ_GLTF_ANIM_PATH_ROTATION) {
                                        rmj_usize kb = 0U, tb = 0U;
                                        if (!rmj_mul_size_checked((rmj_usize)kc, sizeof(rmj_gltf_quat_key), &kb) ||
                                            !rmj_mul_size_checked((rmj_usize)kc, sizeof(rmj_quat), &tb)) {
                                            ares = RMJ_ERR_CAPACITY; break;
                                        }
                                        dc->quat_keys = (rmj_gltf_quat_key*)rmj_alloc_aligned(
                                            a, kb, _Alignof(rmj_gltf_quat_key),
                                            RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                                        if (!dc->quat_keys) { ares = RMJ_ERR_OUT_OF_MEMORY; break; }
                                        if (cubic) {
                                            dc->quat_in_tangents = (rmj_quat*)rmj_alloc_aligned(
                                                a, tb, _Alignof(rmj_quat), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                                            dc->quat_out_tangents = (rmj_quat*)rmj_alloc_aligned(
                                                a, tb, _Alignof(rmj_quat), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                                            if (!dc->quat_in_tangents || !dc->quat_out_tangents) {
                                                ares = RMJ_ERR_OUT_OF_MEMORY;
                                                dc->key_count = kc;
                                                break;
                                            }
                                        }
                                        dc->key_count = kc;
                                        for (rmj_u32 k = 0U; k < kc; ++k) {
                                            const rmj_u8* tp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, ia, k, NULL);
                                            const rmj_u8* vp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, oa,
                                                                                 cubic ? (k * 3U + 1U) : k, NULL);
                                            if (!tp || !vp) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                                            rmj_f32 t = read_f32_le(tp);
                                            rmj_quat q = {
                                                read_f32_le(vp + 0U),
                                                read_f32_le(vp + 4U),
                                                read_f32_le(vp + 8U),
                                                read_f32_le(vp + 12U)
                                            };
                                            if (!isfinite(t) || t < 0.0f ||
                                                (k > 0U && t < dc->quat_keys[k - 1U].time) ||
                                                !f32s_finite(&q.x, 4U) ||
                                                rmj_quat_dot(q, q) < 1e-8f) {
                                                ares = RMJ_ERR_CORRUPT_DATA; break;
                                            }
                                            if (cubic) {
                                                const rmj_u8* inp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, oa, k * 3U, NULL);
                                                const rmj_u8* outp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, oa, k * 3U + 2U, NULL);
                                                if (!inp || !outp) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                                                rmj_quat qi = { read_f32_le(inp), read_f32_le(inp + 4U), read_f32_le(inp + 8U), read_f32_le(inp + 12U) };
                                                rmj_quat qo = { read_f32_le(outp), read_f32_le(outp + 4U), read_f32_le(outp + 8U), read_f32_le(outp + 12U) };
                                                if (!f32s_finite(&qi.x, 4U) || !f32s_finite(&qo.x, 4U)) {
                                                    ares = RMJ_ERR_CORRUPT_DATA; break;
                                                }
                                                dc->quat_in_tangents[k] = qi;
                                                dc->quat_out_tangents[k] = qo;
                                            }
                                            dc->quat_keys[k].time = t;
                                            dc->quat_keys[k].value = rmj_quat_norm(q);
                                            if (t > max_t) max_t = t;
                                        }
                                    } else {
                                        rmj_usize kb = 0U, tb = 0U;
                                        if (!rmj_mul_size_checked((rmj_usize)kc, sizeof(rmj_gltf_vec3_key), &kb) ||
                                            !rmj_mul_size_checked((rmj_usize)kc, sizeof(rmj_vec3), &tb)) {
                                            ares = RMJ_ERR_CAPACITY; break;
                                        }
                                        dc->vec3_keys = (rmj_gltf_vec3_key*)rmj_alloc_aligned(
                                            a, kb, _Alignof(rmj_gltf_vec3_key),
                                            RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                                        if (!dc->vec3_keys) { ares = RMJ_ERR_OUT_OF_MEMORY; break; }
                                        if (cubic) {
                                            dc->vec3_in_tangents = (rmj_vec3*)rmj_alloc_aligned(
                                                a, tb, _Alignof(rmj_vec3), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                                            dc->vec3_out_tangents = (rmj_vec3*)rmj_alloc_aligned(
                                                a, tb, _Alignof(rmj_vec3), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                                            if (!dc->vec3_in_tangents || !dc->vec3_out_tangents) {
                                                ares = RMJ_ERR_OUT_OF_MEMORY;
                                                dc->key_count = kc;
                                                break;
                                            }
                                        }
                                        dc->key_count = kc;
                                        for (rmj_u32 k = 0U; k < kc; ++k) {
                                            const rmj_u8* tp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, ia, k, NULL);
                                            const rmj_u8* vp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, oa,
                                                                                 cubic ? (k * 3U + 1U) : k, NULL);
                                            if (!tp || !vp) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                                            rmj_f32 t = read_f32_le(tp);
                                            rmj_vec3 v = rmj_v3(
                                                read_f32_le(vp + 0U),
                                                read_f32_le(vp + 4U),
                                                read_f32_le(vp + 8U)
                                            );
                                            if (!isfinite(t) || t < 0.0f ||
                                                (k > 0U && t < dc->vec3_keys[k - 1U].time) ||
                                                !f32s_finite(&v.x, 3U)) {
                                                ares = RMJ_ERR_CORRUPT_DATA; break;
                                            }
                                            if (cubic) {
                                                const rmj_u8* inp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, oa, k * 3U, NULL);
                                                const rmj_u8* outp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, oa, k * 3U + 2U, NULL);
                                                if (!inp || !outp) { ares = RMJ_ERR_CORRUPT_DATA; break; }
                                                rmj_vec3 vi = rmj_v3(read_f32_le(inp), read_f32_le(inp + 4U), read_f32_le(inp + 8U));
                                                rmj_vec3 vo = rmj_v3(read_f32_le(outp), read_f32_le(outp + 4U), read_f32_le(outp + 8U));
                                                if (!f32s_finite(&vi.x, 3U) || !f32s_finite(&vo.x, 3U)) {
                                                    ares = RMJ_ERR_CORRUPT_DATA; break;
                                                }
                                                dc->vec3_in_tangents[k] = vi;
                                                dc->vec3_out_tangents[k] = vo;
                                            }
                                            dc->vec3_keys[k].time = t;
                                            dc->vec3_keys[k].value = v;
                                            if (t > max_t) max_t = t;
                                        }
                                    }
                                }
                                anims[ai].duration = max_t;
                            }
                        }
                    }
                }

                if (samplers) {
                    rmj_free_aligned(a, samplers, sizeof(gltf_anim_sampler_desc) * (rmj_usize)samp_cnt,
                                     RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
                }
                if (raw_chs) {
                    rmj_free_aligned(a, raw_chs, sizeof(gltf_anim_channel_raw) * (rmj_usize)ch_cnt,
                                     RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
                }
                if (!rmj_result_is_ok(ares)) return ares;
                if (ai + 1U < acnt && !j_consume(&jc, ',')) return RMJ_ERR_CORRUPT_DATA;
            }
            return j_consume(&jc, ']') ? RMJ_OK : RMJ_ERR_CORRUPT_DATA;
        }
        if (!j_skip_value(&jc)) return RMJ_ERR_CORRUPT_DATA;
        if (j_consume(&jc, '}')) break;
        if (!j_consume(&jc, ',')) return RMJ_ERR_CORRUPT_DATA;
    }
    return RMJ_OK;
}

static bool clone_texture_payload(const rmj_texture_payload* src, bool is_srgb,
                                  const rmj_allocator* a, rmj_texture_payload* out_tex) {
    memset(out_tex, 0, sizeof(*out_tex));
    if (!src || !src->pixels || src->width == 0U || src->height == 0U) return false;
    rmj_usize row = 0U, total = 0U;
    if (!rmj_mul_size_checked((rmj_usize)src->width, 4U, &row) ||
        !rmj_mul_size_checked(row, (rmj_usize)src->height, &total)) {
        return false;
    }
    rmj_u8* px = (rmj_u8*)rmj_alloc_aligned(a, total, 16U, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    if (!px) return false;
    memcpy(px, src->pixels, total);
    out_tex->pixels = px;
    out_tex->width = src->width;
    out_tex->height = src->height;
    out_tex->is_srgb = is_srgb;
    return true;
}

static rmj_result parse_scenes_pass(const char* json_ptr, rmj_usize json_len,
                                    rmj_i32 scene_idx, rmj_u32 node_cnt,
                                    const rmj_allocator* a,
                                    rmj_i32** out_roots, rmj_u32* out_root_count) {
    *out_roots = NULL;
    *out_root_count = 0U;
    json_cur jc = { json_ptr, json_len, 0U, 0 };
    if (!j_consume(&jc, '{')) return RMJ_ERR_CORRUPT_DATA;
    if (j_consume(&jc, '}')) return RMJ_OK;

    for (;;) {
        char key[64];
        if (!j_read_str(&jc, key, sizeof(key)) || !j_consume(&jc, ':')) {
            return RMJ_ERR_CORRUPT_DATA;
        }
        if (strcmp(key, "scenes") == 0) {
            rmj_u32 scnt = 0U;
            if (!count_json_array_items(jc, &scnt) || scnt > GLTF_MAX_SCENES) {
                return RMJ_ERR_CORRUPT_DATA;
            }
            if (scnt == 0U) {
                return (j_consume(&jc, '[') && j_consume(&jc, ']')) ? RMJ_OK : RMJ_ERR_CORRUPT_DATA;
            }
            if (scene_idx < 0 || (rmj_u32)scene_idx >= scnt) return RMJ_ERR_CORRUPT_DATA;
            if (!j_consume(&jc, '[')) return RMJ_ERR_CORRUPT_DATA;
            for (rmj_u32 si = 0U; si < scnt; ++si) {
                if ((rmj_i32)si != scene_idx) {
                    if (!j_skip_value(&jc)) return RMJ_ERR_CORRUPT_DATA;
                } else {
                    if (!j_consume(&jc, '{')) return RMJ_ERR_CORRUPT_DATA;
                    if (!j_consume(&jc, '}')) {
                        for (;;) {
                            char sk[64];
                            if (!j_read_str(&jc, sk, sizeof(sk)) || !j_consume(&jc, ':')) {
                                return RMJ_ERR_CORRUPT_DATA;
                            }
                            if (strcmp(sk, "nodes") == 0) {
                                if (*out_roots) return RMJ_ERR_CORRUPT_DATA;
                                rmj_u32 rcnt = 0U;
                                if (!count_json_array_items(jc, &rcnt) || rcnt > GLTF_MAX_NODES) {
                                    return RMJ_ERR_CORRUPT_DATA;
                                }
                                if (rcnt == 0U) {
                                    if (!j_consume(&jc, '[') || !j_consume(&jc, ']')) return RMJ_ERR_CORRUPT_DATA;
                                } else {
                                    rmj_usize rbytes = 0U;
                                    if (!rmj_mul_size_checked((rmj_usize)rcnt, sizeof(rmj_i32), &rbytes)) {
                                        return RMJ_ERR_CAPACITY;
                                    }
                                    rmj_i32* roots = (rmj_i32*)rmj_alloc_aligned(
                                        a, rbytes, _Alignof(rmj_i32), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                                    if (!roots) return RMJ_ERR_OUT_OF_MEMORY;
                                    *out_roots = roots;
                                    *out_root_count = rcnt;
                                    if (!j_consume(&jc, '[')) return RMJ_ERR_CORRUPT_DATA;
                                    for (rmj_u32 ri = 0U; ri < rcnt; ++ri) {
                                        double dv = 0.0;
                                        if (!j_read_number(&jc, &dv) || !json_double_to_i32(dv, &roots[ri]) ||
                                            roots[ri] < 0 || (rmj_u32)roots[ri] >= node_cnt) {
                                            return RMJ_ERR_CORRUPT_DATA;
                                        }
                                        if (ri + 1U < rcnt && !j_consume(&jc, ',')) return RMJ_ERR_CORRUPT_DATA;
                                    }
                                    if (!j_consume(&jc, ']')) return RMJ_ERR_CORRUPT_DATA;
                                }
                            } else {
                                if (!j_skip_value(&jc)) return RMJ_ERR_CORRUPT_DATA;
                            }
                            if (j_consume(&jc, '}')) break;
                            if (!j_consume(&jc, ',')) return RMJ_ERR_CORRUPT_DATA;
                        }
                    }
                }
                if (si + 1U < scnt && !j_consume(&jc, ',')) return RMJ_ERR_CORRUPT_DATA;
            }
            if (!j_consume(&jc, ']')) return RMJ_ERR_CORRUPT_DATA;
            return RMJ_OK;
        } else {
            if (!j_skip_value(&jc)) return RMJ_ERR_CORRUPT_DATA;
        }
        if (j_consume(&jc, '}')) break;
        if (!j_consume(&jc, ',')) return RMJ_ERR_CORRUPT_DATA;
    }
    return RMJ_OK;
}

static void compute_node_world(rmj_gltf_node_payload* out_nodes, rmj_u8* visited, rmj_u32 idx) {
    if (visited[idx]) return;
    rmj_mat4 local = rmj_transform_to_mat4(out_nodes[idx].local_transform);
    rmj_i32 p = out_nodes[idx].parent_index;
    if (p >= 0) {
        compute_node_world(out_nodes, visited, (rmj_u32)p);
        out_nodes[idx].world_matrix = rmj_mat4_mul(out_nodes[(rmj_u32)p].world_matrix, local);
    } else {
        out_nodes[idx].world_matrix = local;
    }
    visited[idx] = 1U;
}

static rmj_result decode_gltf_primitive(
    const gltf_prim* prim,
    const gltf_mesh_parse* owner_mesh,
    const rmj_u8* bin_ptr, rmj_usize bin_len,
    const gltf_buf_view* views, rmj_u32 view_cnt,
    const gltf_accessor* accs, rmj_u32 acc_cnt,
    rmj_u32 mat_cnt,
    const rmj_allocator* a,
    rmj_gltf_primitive_payload* out_prim
) {
    memset(out_prim, 0, sizeof(*out_prim));
    out_prim->material_index = prim->mat_idx;
    out_prim->mode = prim->mode;
    if (!prim->valid || prim->mode != 4 || prim->pos_acc < 0 || (rmj_u32)prim->pos_acc >= acc_cnt) {
        return RMJ_ERR_CORRUPT_DATA;
    }
    if (prim->mat_idx >= 0 && (rmj_u32)prim->mat_idx >= mat_cnt) {
        return RMJ_ERR_CORRUPT_DATA;
    }
    const gltf_accessor* p_acc = &accs[prim->pos_acc];
    rmj_u32 vc = p_acc->count;
    bool attrs_valid = (vc > 0U && vc <= 1048576U &&
                        !p_acc->is_sparse && !p_acc->normalized &&
                        p_acc->component_type == 5126U && strcmp(p_acc->type, "VEC3") == 0);
    if (attrs_valid && prim->idx_acc >= 0) {
        if ((rmj_u32)prim->idx_acc >= acc_cnt || accs[prim->idx_acc].is_sparse ||
            accs[prim->idx_acc].normalized || strcmp(accs[prim->idx_acc].type, "SCALAR") != 0) {
            attrs_valid = false;
        }
    }
    if (attrs_valid && prim->norm_acc >= 0) {
        if ((rmj_u32)prim->norm_acc >= acc_cnt || accs[prim->norm_acc].count != vc ||
            accs[prim->norm_acc].is_sparse || accs[prim->norm_acc].normalized ||
            accs[prim->norm_acc].component_type != 5126U || strcmp(accs[prim->norm_acc].type, "VEC3") != 0) {
            attrs_valid = false;
        }
    }
    if (attrs_valid && prim->tangent_acc >= 0) {
        if ((rmj_u32)prim->tangent_acc >= acc_cnt || accs[prim->tangent_acc].count != vc ||
            accs[prim->tangent_acc].is_sparse || accs[prim->tangent_acc].normalized ||
            accs[prim->tangent_acc].component_type != 5126U || strcmp(accs[prim->tangent_acc].type, "VEC4") != 0) {
            attrs_valid = false;
        }
    }
    if (attrs_valid && prim->uv_acc >= 0) {
        if ((rmj_u32)prim->uv_acc >= acc_cnt || accs[prim->uv_acc].count != vc ||
            accs[prim->uv_acc].is_sparse || accs[prim->uv_acc].normalized ||
            accs[prim->uv_acc].component_type != 5126U || strcmp(accs[prim->uv_acc].type, "VEC2") != 0) {
            attrs_valid = false;
        }
    }
    if (attrs_valid && prim->uv1_acc >= 0) {
        if ((rmj_u32)prim->uv1_acc >= acc_cnt || accs[prim->uv1_acc].count != vc ||
            accs[prim->uv1_acc].is_sparse || accs[prim->uv1_acc].normalized ||
            accs[prim->uv1_acc].component_type != 5126U || strcmp(accs[prim->uv1_acc].type, "VEC2") != 0) {
            attrs_valid = false;
        }
    }
    if (attrs_valid && prim->col_acc >= 0) {
        if ((rmj_u32)prim->col_acc >= acc_cnt || accs[prim->col_acc].count != vc ||
            accs[prim->col_acc].is_sparse || accs[prim->col_acc].normalized ||
            accs[prim->col_acc].component_type != 5126U ||
            (strcmp(accs[prim->col_acc].type, "VEC3") != 0 && strcmp(accs[prim->col_acc].type, "VEC4") != 0)) {
            attrs_valid = false;
        }
    }
    if (attrs_valid && prim->joints_acc >= 0) {
        if ((rmj_u32)prim->joints_acc >= acc_cnt || accs[prim->joints_acc].count != vc ||
            accs[prim->joints_acc].is_sparse || accs[prim->joints_acc].normalized ||
            strcmp(accs[prim->joints_acc].type, "VEC4") != 0 ||
            (accs[prim->joints_acc].component_type != 5121U && accs[prim->joints_acc].component_type != 5123U)) {
            attrs_valid = false;
        }
    }
    if (attrs_valid && prim->weights_acc >= 0) {
        if ((rmj_u32)prim->weights_acc >= acc_cnt || accs[prim->weights_acc].count != vc ||
            accs[prim->weights_acc].is_sparse || accs[prim->weights_acc].normalized ||
            accs[prim->weights_acc].component_type != 5126U || strcmp(accs[prim->weights_acc].type, "VEC4") != 0) {
            attrs_valid = false;
        }
    }
    for (rmj_u32 mt = 0U; attrs_valid && mt < prim->target_count; ++mt) {
        const gltf_morph_acc* ma = &prim->targets[mt];
        if (ma->pos_acc >= 0) {
            if ((rmj_u32)ma->pos_acc >= acc_cnt || accs[ma->pos_acc].count != vc ||
                accs[ma->pos_acc].is_sparse || accs[ma->pos_acc].normalized ||
                accs[ma->pos_acc].component_type != 5126U || strcmp(accs[ma->pos_acc].type, "VEC3") != 0) {
                attrs_valid = false;
            }
        }
        if (ma->norm_acc >= 0) {
            if ((rmj_u32)ma->norm_acc >= acc_cnt || accs[ma->norm_acc].count != vc ||
                accs[ma->norm_acc].is_sparse || accs[ma->norm_acc].normalized ||
                accs[ma->norm_acc].component_type != 5126U || strcmp(accs[ma->norm_acc].type, "VEC3") != 0) {
                attrs_valid = false;
            }
        }
        if (ma->tangent_acc >= 0) {
            if ((rmj_u32)ma->tangent_acc >= acc_cnt || accs[ma->tangent_acc].count != vc ||
                accs[ma->tangent_acc].is_sparse || accs[ma->tangent_acc].normalized ||
                accs[ma->tangent_acc].component_type != 5126U || strcmp(accs[ma->tangent_acc].type, "VEC3") != 0) {
                attrs_valid = false;
            }
        }
    }
    if (!attrs_valid) return RMJ_ERR_CORRUPT_DATA;

    rmj_u32 ic = (prim->idx_acc >= 0) ? accs[prim->idx_acc].count : vc;
    if (ic == 0U || ic > 3145728U || (ic % 3U) != 0U) return RMJ_ERR_CORRUPT_DATA;

    rmj_vertex* verts = (rmj_vertex*)rmj_alloc_aligned(
        a, sizeof(rmj_vertex) * (rmj_usize)vc, _Alignof(rmj_vertex), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    rmj_u32* idxs = (rmj_u32*)rmj_alloc_aligned(
        a, sizeof(rmj_u32) * (rmj_usize)ic, _Alignof(rmj_u32), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    if (!verts || !idxs) {
        if (verts) rmj_free_aligned(a, verts, sizeof(rmj_vertex) * (rmj_usize)vc, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        if (idxs) rmj_free_aligned(a, idxs, sizeof(rmj_u32) * (rmj_usize)ic, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(verts, 0, sizeof(rmj_vertex) * (rmj_usize)vc);

    bool data_ok = true;
    bool morph_oom = false;
    for (rmj_u32 i = 0U; i < vc; ++i) {
        verts[i].color = rmj_v4(1.0f, 1.0f, 1.0f, 1.0f);
        verts[i].normal = rmj_v3(0.0f, 1.0f, 0.0f);
        verts[i].tangent = rmj_v4(1.0f, 0.0f, 0.0f, 1.0f);
        const rmj_u8* pp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, p_acc, i, NULL);
        if (!pp) { data_ok = false; break; }
        verts[i].pos = rmj_v3(read_f32_le(pp), read_f32_le(pp + 4), read_f32_le(pp + 8));
        if (!f32s_finite(&verts[i].pos.x, 3U)) { data_ok = false; break; }

        if (prim->norm_acc >= 0) {
            const rmj_u8* np = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, &accs[prim->norm_acc], i, NULL);
            if (!np) { data_ok = false; break; }
            verts[i].normal = rmj_v3(read_f32_le(np), read_f32_le(np + 4), read_f32_le(np + 8));
            if (!f32s_finite(&verts[i].normal.x, 3U)) { data_ok = false; break; }
        }
        if (prim->tangent_acc >= 0) {
            const rmj_u8* tp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, &accs[prim->tangent_acc], i, NULL);
            if (!tp) { data_ok = false; break; }
            verts[i].tangent = rmj_v4(read_f32_le(tp), read_f32_le(tp + 4), read_f32_le(tp + 8), read_f32_le(tp + 12));
            if (!f32s_finite(&verts[i].tangent.x, 4U)) { data_ok = false; break; }
        }
        if (prim->uv_acc >= 0) {
            const rmj_u8* up = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, &accs[prim->uv_acc], i, NULL);
            if (!up) { data_ok = false; break; }
            verts[i].uv = rmj_v2(read_f32_le(up), read_f32_le(up + 4));
            if (!f32s_finite(&verts[i].uv.x, 2U)) { data_ok = false; break; }
        }
        if (prim->uv1_acc >= 0) {
            const rmj_u8* u1p = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, &accs[prim->uv1_acc], i, NULL);
            if (!u1p) { data_ok = false; break; }
            verts[i].uv1 = rmj_v2(read_f32_le(u1p), read_f32_le(u1p + 4));
            if (!f32s_finite(&verts[i].uv1.x, 2U)) { data_ok = false; break; }
        }
        if (prim->col_acc >= 0) {
            const gltf_accessor* ca = &accs[prim->col_acc];
            const rmj_u8* cp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, ca, i, NULL);
            if (!cp) { data_ok = false; break; }
            if (strcmp(ca->type, "VEC4") == 0) {
                verts[i].color = rmj_v4(read_f32_le(cp), read_f32_le(cp + 4), read_f32_le(cp + 8), read_f32_le(cp + 12));
            } else {
                verts[i].color = rmj_v4(read_f32_le(cp), read_f32_le(cp + 4), read_f32_le(cp + 8), 1.0f);
            }
            if (!f32s_finite(&verts[i].color.x, 4U)) { data_ok = false; break; }
        }
        if (prim->joints_acc >= 0) {
            const gltf_accessor* ja = &accs[prim->joints_acc];
            const rmj_u8* jp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, ja, i, NULL);
            if (!jp) { data_ok = false; break; }
            if (ja->component_type == 5121U) {
                for (int k = 0; k < 4; ++k) verts[i].joints[k] = (rmj_u16)jp[k];
            } else {
                for (int k = 0; k < 4; ++k) verts[i].joints[k] = read_u16_le(jp + (rmj_usize)k * 2U);
            }
        }
        if (prim->weights_acc >= 0) {
            const rmj_u8* wp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, &accs[prim->weights_acc], i, NULL);
            if (!wp) { data_ok = false; break; }
            for (int k = 0; k < 4; ++k) verts[i].weights[k] = read_f32_le(wp + (rmj_usize)k * 4U);
            if (!f32s_finite(verts[i].weights, 4U)) { data_ok = false; break; }
        }
    }

    if (data_ok) {
        if (prim->idx_acc >= 0) {
            const gltf_accessor* ia = &accs[prim->idx_acc];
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

    if (!data_ok) {
        rmj_free_aligned(a, verts, sizeof(rmj_vertex) * (rmj_usize)vc, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        rmj_free_aligned(a, idxs, sizeof(rmj_u32) * (rmj_usize)ic, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        return RMJ_ERR_CORRUPT_DATA;
    }

    out_prim->mesh.vertices = verts;
    out_prim->mesh.vertex_count = vc;
    out_prim->mesh.indices = idxs;
    out_prim->mesh.index_count = ic;

    if (prim->norm_acc < 0) {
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
    if (prim->tangent_acc < 0) {
        for (rmj_u32 i = 0U; i < vc; ++i) {
            rmj_vec3 n = verts[i].normal;
            rmj_vec3 ref = (fabsf(n.x) > 0.9f) ? rmj_v3(0.0f, 1.0f, 0.0f) : rmj_v3(1.0f, 0.0f, 0.0f);
            rmj_vec3 t = rmj_v3_norm_fallback(rmj_v3_cross(ref, n), rmj_v3(1.0f, 0.0f, 0.0f));
            verts[i].tangent = rmj_v4(t.x, t.y, t.z, 1.0f);
        }
    }

    if (prim->target_count > 0U) {
        rmj_usize mt_bytes = sizeof(rmj_morph_target_payload) * (rmj_usize)prim->target_count;
        rmj_morph_target_payload* mts = (rmj_morph_target_payload*)rmj_alloc_aligned(
            a, mt_bytes, _Alignof(rmj_morph_target_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        if (!mts) {
            data_ok = false;
            morph_oom = true;
        } else {
            memset(mts, 0, mt_bytes);
            out_prim->mesh.morph_targets = mts;
            out_prim->mesh.morph_target_count = prim->target_count;
            for (rmj_u32 mt = 0U; data_ok && mt < prim->target_count; ++mt) {
                const gltf_morph_acc* ma = &prim->targets[mt];
                mts[mt].vertex_count = vc;
                if (owner_mesh && mt < owner_mesh->target_name_count &&
                    owner_mesh->target_names[mt][0] != '\0') {
                    memcpy(mts[mt].name, owner_mesh->target_names[mt], RMJ_ASSET_NAME_CAP);
                } else {
                    snprintf(mts[mt].name, RMJ_ASSET_NAME_CAP, "target_%u", mt);
                }
                rmj_usize v3_bytes = sizeof(rmj_vec3) * (rmj_usize)vc;
                if (ma->pos_acc >= 0) {
                    mts[mt].delta_pos = (rmj_vec3*)rmj_alloc_aligned(
                        a, v3_bytes, _Alignof(rmj_vec3), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    if (!mts[mt].delta_pos) { data_ok = false; morph_oom = true; break; }
                    for (rmj_u32 i = 0U; i < vc; ++i) {
                        const rmj_u8* dp = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, &accs[ma->pos_acc], i, NULL);
                        if (!dp) { data_ok = false; break; }
                        mts[mt].delta_pos[i] = rmj_v3(read_f32_le(dp), read_f32_le(dp + 4), read_f32_le(dp + 8));
                        if (!f32s_finite(&mts[mt].delta_pos[i].x, 3U)) { data_ok = false; break; }
                    }
                }
                if (data_ok && ma->norm_acc >= 0) {
                    mts[mt].delta_normal = (rmj_vec3*)rmj_alloc_aligned(
                        a, v3_bytes, _Alignof(rmj_vec3), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    if (!mts[mt].delta_normal) { data_ok = false; morph_oom = true; break; }
                    for (rmj_u32 i = 0U; i < vc; ++i) {
                        const rmj_u8* dn = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, &accs[ma->norm_acc], i, NULL);
                        if (!dn) { data_ok = false; break; }
                        mts[mt].delta_normal[i] = rmj_v3(read_f32_le(dn), read_f32_le(dn + 4), read_f32_le(dn + 8));
                        if (!f32s_finite(&mts[mt].delta_normal[i].x, 3U)) { data_ok = false; break; }
                    }
                }
                if (data_ok && ma->tangent_acc >= 0) {
                    mts[mt].delta_tangent = (rmj_vec3*)rmj_alloc_aligned(
                        a, v3_bytes, _Alignof(rmj_vec3), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    if (!mts[mt].delta_tangent) { data_ok = false; morph_oom = true; break; }
                    for (rmj_u32 i = 0U; i < vc; ++i) {
                        const rmj_u8* dt = get_accessor_elem(bin_ptr, bin_len, views, view_cnt, &accs[ma->tangent_acc], i, NULL);
                        if (!dt) { data_ok = false; break; }
                        mts[mt].delta_tangent[i] = rmj_v3(read_f32_le(dt), read_f32_le(dt + 4), read_f32_le(dt + 8));
                        if (!f32s_finite(&mts[mt].delta_tangent[i].x, 3U)) { data_ok = false; break; }
                    }
                }
            }
        }
    }

    if (!data_ok) {
        rmj_mesh_payload_destroy(&out_prim->mesh, a);
        return morph_oom ? RMJ_ERR_OUT_OF_MEMORY : RMJ_ERR_CORRUPT_DATA;
    }
    rmj_mesh_payload_recompute_bounds(&out_prim->mesh);
    return RMJ_OK;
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
    gltf_node_info* nodes = NULL;
    rmj_u32 node_cnt = 0U;
    gltf_mesh_parse* parsed_meshes = NULL;
    rmj_u32 mesh_cnt = 0U;
    gltf_material_parse* parsed_mats = NULL;
    rmj_u32 mat_cnt = 0U;
    bool has_meshes_key = false;
    bool has_mats_key = false;
    bool has_skins_key = false;
    bool has_anims_key = false;
    bool has_scenes_key = false;
    bool has_scene_idx = false;
    rmj_i32 scene_idx = 0;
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
                else if (strcmp(key, "materials") == 0) {
                    if (has_mats_key) ok = false;
                    else { has_mats_key = true; ok = parse_materials_array(&jc, a, &parsed_mats, &mat_cnt); }
                } else if (strcmp(key, "meshes") == 0) {
                    if (has_meshes_key) ok = false;
                    else { has_meshes_key = true; ok = parse_meshes_array(&jc, a, &parsed_meshes, &mesh_cnt); }
                } else if (strcmp(key, "nodes") == 0) {
                    if (nodes) ok = false;
                    else ok = parse_nodes_array(&jc, a, &nodes, &node_cnt);
                } else if (strcmp(key, "scene") == 0) {
                    double dv = 0.0;
                    if (has_scene_idx || !j_read_number(&jc, &dv) || !json_double_to_i32(dv, &scene_idx) || scene_idx < 0) {
                        ok = false;
                    } else {
                        has_scene_idx = true;
                    }
                } else if (strcmp(key, "scenes") == 0) {
                    if (has_scenes_key) ok = false;
                    else { has_scenes_key = true; ok = j_skip_value(&jc); }
                } else if (strcmp(key, "skins") == 0) {
                    if (has_skins_key) ok = false;
                    else { has_skins_key = true; ok = j_skip_value(&jc); }
                } else if (strcmp(key, "animations") == 0) {
                    if (has_anims_key) ok = false;
                    else { has_anims_key = true; ok = j_skip_value(&jc); }
                } else ok = j_skip_value(&jc);
                if (!ok) break;
                if (j_consume(&jc, '}')) break;
                if (!j_consume(&jc, ',')) { ok = false; break; }
            }
        }
        if (ok) {
            j_ws(&jc);
            if (jc.pos != jc.len) ok = false;
        }
        if (ok && has_scene_idx && !has_scenes_key) ok = false;

        if (ok) {
            res = RMJ_OK;
        }

        /* 1) Copy material metadata & decode every referenced embedded texture once */
        if (ok && rmj_result_is_ok(res) && mat_cnt > 0U) {
            rmj_usize mbytes = sizeof(rmj_gltf_material_payload) * (rmj_usize)mat_cnt;
            out_result->materials = (rmj_gltf_material_payload*)rmj_alloc_aligned(
                a, mbytes, _Alignof(rmj_gltf_material_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            if (!out_result->materials) {
                res = RMJ_ERR_OUT_OF_MEMORY;
            } else {
                memset(out_result->materials, 0, mbytes);
                out_result->material_count = mat_cnt;
                for (rmj_u32 mi = 0U; mi < mat_cnt; ++mi) {
                    rmj_gltf_material_payload* dm = &out_result->materials[mi];
                    memcpy(dm->name, parsed_mats[mi].name, RMJ_GLTF_NAME_CAP);
                    dm->material = parsed_mats[mi].mat;
                    dm->albedo_tex_index = parsed_mats[mi].trefs.albedo_tex;
                    dm->normal_tex_index = parsed_mats[mi].trefs.normal_tex;
                    dm->mr_tex_index = parsed_mats[mi].trefs.mr_tex;
                    dm->emissive_tex_index = parsed_mats[mi].trefs.emissive_tex;
                }
            }
        }
        if (ok && rmj_result_is_ok(res) && tex_cnt > 0U && mat_cnt > 0U) {
            rmj_usize tbytes = sizeof(rmj_gltf_texture_payload) * (rmj_usize)tex_cnt;
            out_result->textures = (rmj_gltf_texture_payload*)rmj_alloc_aligned(
                a, tbytes, _Alignof(rmj_gltf_texture_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            rmj_u8* tex_used = (rmj_u8*)rmj_alloc_aligned(
                a, (rmj_usize)tex_cnt, 1U, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
            if (!out_result->textures || !tex_used) {
                if (tex_used) rmj_free_aligned(a, tex_used, (rmj_usize)tex_cnt, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
                res = RMJ_ERR_OUT_OF_MEMORY;
            } else {
                memset(out_result->textures, 0, tbytes);
                memset(tex_used, 0, (rmj_usize)tex_cnt);
                out_result->texture_count = tex_cnt;
                for (rmj_u32 mi = 0U; mi < mat_cnt; ++mi) {
                    const gltf_mat_tex_refs* tr = &parsed_mats[mi].trefs;
                    if (tr->albedo_tex >= 0 && (rmj_u32)tr->albedo_tex < tex_cnt) tex_used[tr->albedo_tex] |= 3U;
                    if (tr->emissive_tex >= 0 && (rmj_u32)tr->emissive_tex < tex_cnt) tex_used[tr->emissive_tex] |= 3U;
                    if (tr->normal_tex >= 0 && (rmj_u32)tr->normal_tex < tex_cnt) tex_used[tr->normal_tex] |= 1U;
                    if (tr->mr_tex >= 0 && (rmj_u32)tr->mr_tex < tex_cnt) tex_used[tr->mr_tex] |= 1U;
                }
                for (rmj_u32 ti = 0U; ti < tex_cnt; ++ti) {
                    if (tex_used[ti] == 0U) continue;
                    bool srgb = (tex_used[ti] & 2U) != 0U;
                    decode_gltf_tex_slot(bin_ptr, bin_len, views, view_cnt, imgs, img_cnt, texs, tex_cnt,
                                         (rmj_i32)ti, srgb, a,
                                         &out_result->textures[ti].texture,
                                         &out_result->textures[ti].decoded);
                }
                rmj_free_aligned(a, tex_used, (rmj_usize)tex_cnt, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
            }
        }

        /* 2) Decode every mesh and every primitive */
        rmj_u32 max_morph_targets = 0U;
        if (ok && rmj_result_is_ok(res) && mesh_cnt > 0U) {
            rmj_usize mbytes = sizeof(rmj_gltf_mesh_payload) * (rmj_usize)mesh_cnt;
            out_result->meshes = (rmj_gltf_mesh_payload*)rmj_alloc_aligned(
                a, mbytes, _Alignof(rmj_gltf_mesh_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            if (!out_result->meshes) {
                res = RMJ_ERR_OUT_OF_MEMORY;
            } else {
                memset(out_result->meshes, 0, mbytes);
                out_result->mesh_count = mesh_cnt;
                for (rmj_u32 mi = 0U; rmj_result_is_ok(res) && mi < mesh_cnt; ++mi) {
                    const gltf_mesh_parse* src_m = &parsed_meshes[mi];
                    rmj_gltf_mesh_payload* dst_m = &out_result->meshes[mi];
                    memcpy(dst_m->name, src_m->name, RMJ_GLTF_NAME_CAP);
                    if (src_m->prim_count == 0U) continue;
                    rmj_usize pbytes = sizeof(rmj_gltf_primitive_payload) * (rmj_usize)src_m->prim_count;
                    dst_m->primitives = (rmj_gltf_primitive_payload*)rmj_alloc_aligned(
                        a, pbytes, _Alignof(rmj_gltf_primitive_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    if (!dst_m->primitives) {
                        res = RMJ_ERR_OUT_OF_MEMORY;
                        break;
                    }
                    memset(dst_m->primitives, 0, pbytes);
                    dst_m->primitive_count = src_m->prim_count;
                    for (rmj_u32 pi = 0U; pi < src_m->prim_count; ++pi) {
                        rmj_result pr = decode_gltf_primitive(
                            &src_m->prims[pi], src_m,
                            bin_ptr, bin_len, views, view_cnt, accs, acc_cnt,
                            mat_cnt, a, &dst_m->primitives[pi]);
                        if (!rmj_result_is_ok(pr)) {
                            res = pr;
                            break;
                        }
                        if (dst_m->primitives[pi].mesh.morph_target_count > max_morph_targets) {
                            max_morph_targets = dst_m->primitives[pi].mesh.morph_target_count;
                        }
                    }
                }
            }
        }

        /* 3) Mirror meshes[0].primitives[0] into legacy single-primitive fields */
        if (ok && rmj_result_is_ok(res) && out_result->mesh_count > 0U &&
            out_result->meshes[0].primitive_count > 0U) {
            const rmj_gltf_primitive_payload* p0 = &out_result->meshes[0].primitives[0];
            out_result->mesh = p0->mesh; /* non-owning alias; freed via out_result->meshes */
            out_result->has_mesh = true;
            if (p0->material_index >= 0 && (rmj_u32)p0->material_index < out_result->material_count) {
                const rmj_gltf_material_payload* m0 = &out_result->materials[p0->material_index];
                out_result->material = m0->material;
                out_result->has_material = true;
                if (m0->albedo_tex_index >= 0 && (rmj_u32)m0->albedo_tex_index < out_result->texture_count &&
                    out_result->textures[m0->albedo_tex_index].decoded) {
                    if (!clone_texture_payload(&out_result->textures[m0->albedo_tex_index].texture, true, a,
                                               &out_result->albedo_tex)) {
                        res = RMJ_ERR_OUT_OF_MEMORY;
                    } else {
                        out_result->has_albedo_tex = true;
                    }
                }
                if (rmj_result_is_ok(res) && m0->normal_tex_index >= 0 &&
                    (rmj_u32)m0->normal_tex_index < out_result->texture_count &&
                    out_result->textures[m0->normal_tex_index].decoded) {
                    if (!clone_texture_payload(&out_result->textures[m0->normal_tex_index].texture, false, a,
                                               &out_result->normal_tex)) {
                        res = RMJ_ERR_OUT_OF_MEMORY;
                    } else {
                        out_result->has_normal_tex = true;
                    }
                }
                if (rmj_result_is_ok(res) && m0->mr_tex_index >= 0 &&
                    (rmj_u32)m0->mr_tex_index < out_result->texture_count &&
                    out_result->textures[m0->mr_tex_index].decoded) {
                    if (!clone_texture_payload(&out_result->textures[m0->mr_tex_index].texture, false, a,
                                               &out_result->mr_tex)) {
                        res = RMJ_ERR_OUT_OF_MEMORY;
                    } else {
                        out_result->has_mr_tex = true;
                    }
                }
                if (rmj_result_is_ok(res) && m0->emissive_tex_index >= 0 &&
                    (rmj_u32)m0->emissive_tex_index < out_result->texture_count &&
                    out_result->textures[m0->emissive_tex_index].decoded) {
                    if (!clone_texture_payload(&out_result->textures[m0->emissive_tex_index].texture, true, a,
                                               &out_result->emissive_tex)) {
                        res = RMJ_ERR_OUT_OF_MEMORY;
                    } else {
                        out_result->has_emissive_tex = true;
                    }
                }
            }
        }

        /* 4) Parse skins & animations */
        if (ok && rmj_result_is_ok(res) && has_skins_key) {
            res = parse_skins_pass(json_ptr, json_len, bin_ptr, bin_len,
                                   views, view_cnt, accs, acc_cnt,
                                   nodes, node_cnt, a,
                                   &out_result->skins, &out_result->skin_count);
        }
        if (ok && rmj_result_is_ok(res) && has_anims_key) {
            const rmj_gltf_skin_payload* skin0 =
                (out_result->skin_count > 0U) ? &out_result->skins[0] : NULL;
            res = parse_animations_pass(json_ptr, json_len, bin_ptr, bin_len,
                                        views, view_cnt, accs, acc_cnt,
                                        node_cnt, max_morph_targets,
                                        skin0, a,
                                        &out_result->animations, &out_result->animation_count);
        }

        /* 5) Populate node hierarchy payloads with validated mesh/skin refs and world matrices */
        if (ok && rmj_result_is_ok(res) && node_cnt > 0U) {
            for (rmj_u32 ni = 0U; ni < node_cnt; ++ni) {
                if (nodes[ni].mesh >= 0 && (rmj_u32)nodes[ni].mesh >= out_result->mesh_count) {
                    res = RMJ_ERR_CORRUPT_DATA;
                    break;
                }
                if (nodes[ni].skin >= 0 && (rmj_u32)nodes[ni].skin >= out_result->skin_count) {
                    res = RMJ_ERR_CORRUPT_DATA;
                    break;
                }
            }
            if (rmj_result_is_ok(res)) {
                rmj_usize nbytes = sizeof(rmj_gltf_node_payload) * (rmj_usize)node_cnt;
                out_result->nodes = (rmj_gltf_node_payload*)rmj_alloc_aligned(
                    a, nbytes, _Alignof(rmj_gltf_node_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                rmj_u8* visited = (rmj_u8*)rmj_alloc_aligned(
                    a, (rmj_usize)node_cnt, 1U, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
                if (!out_result->nodes || !visited) {
                    if (visited) rmj_free_aligned(a, visited, (rmj_usize)node_cnt, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
                    res = RMJ_ERR_OUT_OF_MEMORY;
                } else {
                    memset(out_result->nodes, 0, nbytes);
                    memset(visited, 0, (rmj_usize)node_cnt);
                    out_result->node_count = node_cnt;
                    for (rmj_u32 ni = 0U; ni < node_cnt; ++ni) {
                        rmj_gltf_node_payload* dn = &out_result->nodes[ni];
                        memcpy(dn->name, nodes[ni].name, RMJ_GLTF_NAME_CAP);
                        dn->parent_index = nodes[ni].parent;
                        dn->local_transform = nodes[ni].local_trs;
                        dn->world_matrix = rmj_mat4_id();
                        dn->mesh_index = nodes[ni].mesh;
                        dn->skin_index = nodes[ni].skin;
                    }
                    for (rmj_u32 ni = 0U; ni < node_cnt; ++ni) {
                        compute_node_world(out_result->nodes, visited, ni);
                    }
                    rmj_free_aligned(a, visited, (rmj_usize)node_cnt, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
                }
            }
        }

        /* 6) Parse default scene root node list */
        if (ok && rmj_result_is_ok(res) && has_scenes_key) {
            res = parse_scenes_pass(json_ptr, json_len, scene_idx, node_cnt, a,
                                    &out_result->scene_root_nodes, &out_result->scene_root_count);
        }

        if (rmj_result_is_ok(res) && !out_result->has_mesh &&
            out_result->skin_count == 0U && out_result->animation_count == 0U) {
            res = RMJ_ERR_CORRUPT_DATA;
        }
    }

    if (!rmj_result_is_ok(res)) {
        rmj_gltf_import_result_destroy(out_result, a);
    }
    if (parsed_meshes) free_parsed_meshes(a, parsed_meshes, mesh_cnt);
    if (parsed_mats && mat_cnt > 0U) {
        rmj_free_aligned(a, parsed_mats, sizeof(gltf_material_parse) * (rmj_usize)mat_cnt,
                         RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    }
    if (nodes) {
        rmj_free_aligned(a, nodes, sizeof(gltf_node_info) * (rmj_usize)node_cnt,
                         RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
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
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    if (res->meshes) {
        for (rmj_u32 mi = 0U; mi < res->mesh_count; ++mi) {
            rmj_gltf_mesh_payload* mp = &res->meshes[mi];
            if (mp->primitives) {
                for (rmj_u32 pi = 0U; pi < mp->primitive_count; ++pi) {
                    rmj_mesh_payload_destroy(&mp->primitives[pi].mesh, a);
                }
                if (mp->primitive_count > 0U) {
                    rmj_free_aligned(a, mp->primitives,
                                     sizeof(rmj_gltf_primitive_payload) * (rmj_usize)mp->primitive_count,
                                     RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                }
            }
        }
        if (res->mesh_count > 0U) {
            rmj_free_aligned(a, res->meshes,
                             sizeof(rmj_gltf_mesh_payload) * (rmj_usize)res->mesh_count,
                             RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        }
    } else {
        rmj_mesh_payload_destroy(&res->mesh, a);
    }
    if (res->materials && res->material_count > 0U) {
        rmj_free_aligned(a, res->materials,
                         sizeof(rmj_gltf_material_payload) * (rmj_usize)res->material_count,
                         RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    }
    if (res->textures) {
        for (rmj_u32 ti = 0U; ti < res->texture_count; ++ti) {
            if (res->textures[ti].decoded) {
                rmj_texture_payload_destroy(&res->textures[ti].texture, a);
            }
        }
        if (res->texture_count > 0U) {
            rmj_free_aligned(a, res->textures,
                             sizeof(rmj_gltf_texture_payload) * (rmj_usize)res->texture_count,
                             RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        }
    }
    if (res->nodes && res->node_count > 0U) {
        rmj_free_aligned(a, res->nodes,
                         sizeof(rmj_gltf_node_payload) * (rmj_usize)res->node_count,
                         RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    }
    if (res->scene_root_nodes && res->scene_root_count > 0U) {
        rmj_free_aligned(a, res->scene_root_nodes,
                         sizeof(rmj_i32) * (rmj_usize)res->scene_root_count,
                         RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    }
    rmj_texture_payload_destroy(&res->albedo_tex, a);
    rmj_texture_payload_destroy(&res->normal_tex, a);
    rmj_texture_payload_destroy(&res->mr_tex, a);
    rmj_texture_payload_destroy(&res->emissive_tex, a);
    if (res->skins) {
        for (rmj_u32 si = 0U; si < res->skin_count; ++si) {
            rmj_gltf_skin_payload* sk = &res->skins[si];
            if (sk->joints && sk->joint_count > 0U) {
                rmj_free_aligned(a, sk->joints,
                                 sizeof(rmj_gltf_joint_payload) * (rmj_usize)sk->joint_count,
                                 RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            }
        }
        if (res->skin_count > 0U) {
            rmj_free_aligned(a, res->skins,
                             sizeof(rmj_gltf_skin_payload) * (rmj_usize)res->skin_count,
                             RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        }
    }
    if (res->animations) {
        for (rmj_u32 ai = 0U; ai < res->animation_count; ++ai) {
            rmj_gltf_anim_clip_payload* an = &res->animations[ai];
            if (an->channels) {
                for (rmj_u32 ci = 0U; ci < an->channel_count; ++ci) {
                    rmj_gltf_anim_channel_payload* ch = &an->channels[ci];
                    if (ch->vec3_keys && ch->key_count > 0U) {
                        rmj_free_aligned(a, ch->vec3_keys,
                                         sizeof(rmj_gltf_vec3_key) * (rmj_usize)ch->key_count,
                                         RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    }
                    if (ch->vec3_in_tangents && ch->key_count > 0U) {
                        rmj_free_aligned(a, ch->vec3_in_tangents,
                                         sizeof(rmj_vec3) * (rmj_usize)ch->key_count,
                                         RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    }
                    if (ch->vec3_out_tangents && ch->key_count > 0U) {
                        rmj_free_aligned(a, ch->vec3_out_tangents,
                                         sizeof(rmj_vec3) * (rmj_usize)ch->key_count,
                                         RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    }
                    if (ch->quat_keys && ch->key_count > 0U) {
                        rmj_free_aligned(a, ch->quat_keys,
                                         sizeof(rmj_gltf_quat_key) * (rmj_usize)ch->key_count,
                                         RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    }
                    if (ch->quat_in_tangents && ch->key_count > 0U) {
                        rmj_free_aligned(a, ch->quat_in_tangents,
                                         sizeof(rmj_quat) * (rmj_usize)ch->key_count,
                                         RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    }
                    if (ch->quat_out_tangents && ch->key_count > 0U) {
                        rmj_free_aligned(a, ch->quat_out_tangents,
                                         sizeof(rmj_quat) * (rmj_usize)ch->key_count,
                                         RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    }
                    if (ch->weight_times && ch->key_count > 0U) {
                        rmj_free_aligned(a, ch->weight_times,
                                         sizeof(rmj_f32) * (rmj_usize)ch->key_count,
                                         RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    }
                    if (ch->weight_values && ch->key_count > 0U && ch->weight_target_count > 0U) {
                        rmj_free_aligned(a, ch->weight_values,
                                         sizeof(rmj_f32) * (rmj_usize)ch->key_count * (rmj_usize)ch->weight_target_count,
                                         RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    }
                    if (ch->weight_in_tangents && ch->key_count > 0U && ch->weight_target_count > 0U) {
                        rmj_free_aligned(a, ch->weight_in_tangents,
                                         sizeof(rmj_f32) * (rmj_usize)ch->key_count * (rmj_usize)ch->weight_target_count,
                                         RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    }
                    if (ch->weight_out_tangents && ch->key_count > 0U && ch->weight_target_count > 0U) {
                        rmj_free_aligned(a, ch->weight_out_tangents,
                                         sizeof(rmj_f32) * (rmj_usize)ch->key_count * (rmj_usize)ch->weight_target_count,
                                         RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    }
                }
                if (an->channel_count > 0U) {
                    rmj_free_aligned(a, an->channels,
                                     sizeof(rmj_gltf_anim_channel_payload) * (rmj_usize)an->channel_count,
                                     RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                }
            }
        }
        if (res->animation_count > 0U) {
            rmj_free_aligned(a, res->animations,
                             sizeof(rmj_gltf_anim_clip_payload) * (rmj_usize)res->animation_count,
                             RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        }
    }
    memset(res, 0, sizeof(*res));
}
