#include "ramanuj/human/human_import.h"

#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

static void skip_ws_comments(const char* s, rmj_usize len, rmj_usize* pos) {
    while (*pos < len) {
        char c = s[*pos];
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
            (*pos)++;
        } else if (c == '#') {
            while (*pos < len && s[*pos] != '\n') (*pos)++;
        } else {
            break;
        }
    }
}

static bool parse_float(const char* s, rmj_usize len, rmj_usize* pos, rmj_f32* out) {
    skip_ws_comments(s, len, pos);
    if (*pos >= len) return false;
    char buf[64];
    rmj_usize n = 0U;
    while (*pos < len && n + 1U < sizeof(buf)) {
        char c = s[*pos];
        if (isdigit((unsigned char)c) || c == '-' || c == '+' || c == '.' || c == 'e' || c == 'E') {
            buf[n++] = c;
            (*pos)++;
        } else {
            break;
        }
    }
    if (n == 0U) return false;
    buf[n] = '\0';
    char* endp = NULL;
    float v = strtof(buf, &endp);
    if (endp == buf || !isfinite(v)) return false;
    *out = v;
    return true;
}

static bool parse_u32(const char* s, rmj_usize len, rmj_usize* pos, rmj_u32* out) {
    skip_ws_comments(s, len, pos);
    rmj_u64 val = 0ULL;
    rmj_usize digits = 0U;
    while (*pos < len && isdigit((unsigned char)s[*pos])) {
        val = val * 10ULL + (rmj_u64)(s[*pos] - '0');
        if (val > UINT32_MAX) return false;
        (*pos)++;
        digits++;
    }
    if (digits == 0U) return false;
    *out = (rmj_u32)val;
    return true;
}

static bool parse_quoted_str(const char* s, rmj_usize len, rmj_usize* pos, char* out, rmj_usize cap) {
    skip_ws_comments(s, len, pos);
    if (*pos >= len || s[*pos] != '"') return false;
    (*pos)++;
    rmj_usize n = 0U;
    while (*pos < len && s[*pos] != '"') {
        char c = s[(*pos)++];
        if (c == '\\' && *pos < len) c = s[(*pos)++];
        if (n + 1U < cap) out[n++] = c;
    }
    if (*pos >= len || s[*pos] != '"') return false;
    (*pos)++;
    if (cap > 0U) out[n] = '\0';
    return true;
}

static bool find_token_after(const char* s, rmj_usize len, rmj_usize start, const char* needle, rmj_usize* out_pos) {
    rmj_usize nlen = strlen(needle);
    if (nlen == 0U || start + nlen > len) return false;
    for (rmj_usize i = start; i + nlen <= len; ++i) {
        if (memcmp(s + i, needle, nlen) == 0) {
            *out_pos = i + nlen;
            return true;
        }
    }
    return false;
}

static bool parse_vec3_list(const char* s, rmj_usize len, rmj_usize* pos,
                            const rmj_allocator* a, rmj_vec3** out_arr, rmj_u32* out_cnt) {
    *out_arr = NULL; *out_cnt = 0U;
    skip_ws_comments(s, len, pos);
    if (*pos >= len || s[*pos] != '[') return false;
    (*pos)++;
    rmj_u32 cap = 16U, cnt = 0U;
    rmj_vec3* arr = (rmj_vec3*)rmj_alloc_aligned(a, sizeof(rmj_vec3) * (rmj_usize)cap,
                                                 _Alignof(rmj_vec3), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    if (!arr) return false;

    for (;;) {
        skip_ws_comments(s, len, pos);
        if (*pos >= len) { rmj_free_aligned(a, arr, sizeof(rmj_vec3) * (rmj_usize)cap, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS); return false; }
        if (s[*pos] == ']') { (*pos)++; break; }
        if (s[*pos] == ',') { (*pos)++; continue; }
        if (s[*pos] != '(') { rmj_free_aligned(a, arr, sizeof(rmj_vec3) * (rmj_usize)cap, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS); return false; }
        (*pos)++;
        rmj_f32 x = 0, y = 0, z = 0;
        if (!parse_float(s, len, pos, &x)) goto fail;
        skip_ws_comments(s, len, pos); if (*pos < len && s[*pos] == ',') (*pos)++;
        if (!parse_float(s, len, pos, &y)) goto fail;
        skip_ws_comments(s, len, pos); if (*pos < len && s[*pos] == ',') (*pos)++;
        if (!parse_float(s, len, pos, &z)) goto fail;
        skip_ws_comments(s, len, pos);
        if (*pos >= len || s[*pos] != ')') goto fail;
        (*pos)++;
        if (cnt == cap) {
            rmj_u32 ncap = cap * 2U;
            if (ncap > 1048576U) goto fail;
            rmj_vec3* na = (rmj_vec3*)rmj_alloc_aligned(a, sizeof(rmj_vec3) * (rmj_usize)ncap,
                                                        _Alignof(rmj_vec3), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            if (!na) goto fail;
            memcpy(na, arr, sizeof(rmj_vec3) * (rmj_usize)cnt);
            rmj_free_aligned(a, arr, sizeof(rmj_vec3) * (rmj_usize)cap, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            arr = na; cap = ncap;
        }
        arr[cnt++] = rmj_v3(x, y, z);
    }
    if (cnt == 0U) {
        rmj_free_aligned(a, arr, sizeof(rmj_vec3) * (rmj_usize)cap, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        return true;
    }
    rmj_vec3* exact = (rmj_vec3*)rmj_alloc_aligned(a, sizeof(rmj_vec3) * (rmj_usize)cnt,
                                                   _Alignof(rmj_vec3), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    if (!exact) goto fail;
    memcpy(exact, arr, sizeof(rmj_vec3) * (rmj_usize)cnt);
    rmj_free_aligned(a, arr, sizeof(rmj_vec3) * (rmj_usize)cap, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    *out_arr = exact;
    *out_cnt = cnt;
    return true;
fail:
    rmj_free_aligned(a, arr, sizeof(rmj_vec3) * (rmj_usize)cap, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    return false;
}

static bool parse_u32_list(const char* s, rmj_usize len, rmj_usize* pos,
                           const rmj_allocator* a, rmj_u32** out_arr, rmj_u32* out_cnt) {
    *out_arr = NULL; *out_cnt = 0U;
    skip_ws_comments(s, len, pos);
    if (*pos >= len || s[*pos] != '[') return false;
    (*pos)++;
    rmj_u32 cap = 16U, cnt = 0U;
    rmj_u32* arr = (rmj_u32*)rmj_alloc_aligned(a, sizeof(rmj_u32) * (rmj_usize)cap,
                                               _Alignof(rmj_u32), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    if (!arr) return false;
    for (;;) {
        skip_ws_comments(s, len, pos);
        if (*pos >= len) goto fail;
        if (s[*pos] == ']') { (*pos)++; break; }
        if (s[*pos] == ',') { (*pos)++; continue; }
        rmj_u32 v = 0U;
        if (!parse_u32(s, len, pos, &v)) goto fail;
        if (cnt == cap) {
            rmj_u32 ncap = cap * 2U;
            if (ncap > 3145728U) goto fail;
            rmj_u32* na = (rmj_u32*)rmj_alloc_aligned(a, sizeof(rmj_u32) * (rmj_usize)ncap,
                                                      _Alignof(rmj_u32), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            if (!na) goto fail;
            memcpy(na, arr, sizeof(rmj_u32) * (rmj_usize)cnt);
            rmj_free_aligned(a, arr, sizeof(rmj_u32) * (rmj_usize)cap, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            arr = na; cap = ncap;
        }
        arr[cnt++] = v;
    }
    if (cnt == 0U) {
        rmj_free_aligned(a, arr, sizeof(rmj_u32) * (rmj_usize)cap, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        return true;
    }
    rmj_u32* exact = (rmj_u32*)rmj_alloc_aligned(a, sizeof(rmj_u32) * (rmj_usize)cnt,
                                                 _Alignof(rmj_u32), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    if (!exact) goto fail;
    memcpy(exact, arr, sizeof(rmj_u32) * (rmj_usize)cnt);
    rmj_free_aligned(a, arr, sizeof(rmj_u32) * (rmj_usize)cap, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    *out_arr = exact;
    *out_cnt = cnt;
    return true;
fail:
    rmj_free_aligned(a, arr, sizeof(rmj_u32) * (rmj_usize)cap, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    return false;
}

rmj_result rmj_human_import_usda_memory(const char* text, rmj_usize len,
                                        const rmj_allocator* alloc,
                                        rmj_human_import_asset* out_asset) {
    if (!text || len == 0U || !out_asset) return RMJ_ERR_INVALID_ARG;
    memset(out_asset, 0, sizeof(*out_asset));
    /* Reject binary OpenUSD Crate (.usdc) loudly. */
    if (len >= 8U && memcmp(text, "PXR-USDC", 8U) == 0) {
        return RMJ_ERR_UNSUPPORTED_VERSION;
    }
    if (len < 5U || memcmp(text, "#usda", 5U) != 0) {
        return RMJ_ERR_CORRUPT_DATA;
    }

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_usize p = 0U;

    /* Parse optional Mesh attributes */
    if (find_token_after(text, len, 0U, "points = ", &p)) {
        rmj_vec3* pts = NULL; rmj_u32 vc = 0U;
        if (!parse_vec3_list(text, len, &p, a, &pts, &vc)) {
            rmj_human_import_asset_destroy(out_asset, a);
            return RMJ_ERR_CORRUPT_DATA;
        }
        out_asset->mesh.positions = pts;
        out_asset->mesh.vertex_count = vc;
        out_asset->has_mesh = (vc > 0U);
    }

    if (out_asset->has_mesh && find_token_after(text, len, 0U, "normals = ", &p)) {
        rmj_vec3* ns = NULL; rmj_u32 nc = 0U;
        if (parse_vec3_list(text, len, &p, a, &ns, &nc)) {
            if (nc == out_asset->mesh.vertex_count) out_asset->mesh.normals = ns;
            else if (ns && nc > 0U) rmj_free_aligned(a, ns, sizeof(rmj_vec3) * (rmj_usize)nc, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        }
    }

    rmj_u32* fvc = NULL; rmj_u32 fvc_n = 0U;
    rmj_u32* fvi = NULL; rmj_u32 fvi_n = 0U;
    if (out_asset->has_mesh &&
        find_token_after(text, len, 0U, "faceVertexCounts = ", &p) &&
        parse_u32_list(text, len, &p, a, &fvc, &fvc_n) &&
        find_token_after(text, len, 0U, "faceVertexIndices = ", &p) &&
        parse_u32_list(text, len, &p, a, &fvi, &fvi_n)) {
        /* Fan-triangulate arbitrary convex polygons with overflow-safe bounds */
        rmj_u32 tri_count = 0U;
        rmj_u32 total_fvi = 0U;
        bool counts_ok = true;
        for (rmj_u32 fi = 0U; fi < fvc_n; ++fi) {
            rmj_u32 cnt = fvc[fi];
            if (cnt > fvi_n - total_fvi) { counts_ok = false; break; }
            total_fvi += cnt;
            if (cnt >= 3U) {
                rmj_u32 add_t = cnt - 2U;
                if (add_t > (UINT32_MAX / 3U) - tri_count) { counts_ok = false; break; }
                tri_count += add_t;
            }
        }
        if (!counts_ok) {
            rmj_free_aligned(a, fvc, sizeof(rmj_u32) * (rmj_usize)fvc_n, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            rmj_free_aligned(a, fvi, sizeof(rmj_u32) * (rmj_usize)fvi_n, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            rmj_human_import_asset_destroy(out_asset, a);
            return RMJ_ERR_CORRUPT_DATA;
        }
        if (tri_count > 0U) {
            rmj_u32 ic = tri_count * 3U;
            rmj_usize ibytes = 0U;
            if (!rmj_mul_size_checked((rmj_usize)ic, sizeof(rmj_u32), &ibytes)) {
                rmj_free_aligned(a, fvc, sizeof(rmj_u32) * (rmj_usize)fvc_n, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                rmj_free_aligned(a, fvi, sizeof(rmj_u32) * (rmj_usize)fvi_n, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                rmj_human_import_asset_destroy(out_asset, a);
                return RMJ_ERR_CAPACITY;
            }
            rmj_u32* idxs = (rmj_u32*)rmj_alloc_aligned(a, ibytes,
                                                        _Alignof(rmj_u32), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            if (!idxs) {
                rmj_free_aligned(a, fvc, sizeof(rmj_u32) * (rmj_usize)fvc_n, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                rmj_free_aligned(a, fvi, sizeof(rmj_u32) * (rmj_usize)fvi_n, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                rmj_human_import_asset_destroy(out_asset, a);
                return RMJ_ERR_OUT_OF_MEMORY;
            }
            rmj_u32 cur = 0U, o = 0U;
            bool ok = true;
            for (rmj_u32 fi = 0U; fi < fvc_n && ok; ++fi) {
                rmj_u32 cnt = fvc[fi];
                if (cnt > fvi_n - cur) { ok = false; break; }
                for (rmj_u32 k = 1U; k + 1U < cnt; ++k) {
                    rmj_u32 i0 = fvi[cur], i1 = fvi[cur + k], i2 = fvi[cur + k + 1U];
                    if (i0 >= out_asset->mesh.vertex_count || i1 >= out_asset->mesh.vertex_count ||
                        i2 >= out_asset->mesh.vertex_count) { ok = false; break; }
                    idxs[o++] = i0; idxs[o++] = i1; idxs[o++] = i2;
                }
                cur += cnt;
            }
            if (ok) {
                out_asset->mesh.indices = idxs;
                out_asset->mesh.index_count = o;
            } else {
                rmj_free_aligned(a, idxs, ibytes, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                rmj_free_aligned(a, fvc, sizeof(rmj_u32) * (rmj_usize)fvc_n, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                rmj_free_aligned(a, fvi, sizeof(rmj_u32) * (rmj_usize)fvi_n, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                rmj_human_import_asset_destroy(out_asset, a);
                return RMJ_ERR_CORRUPT_DATA;
            }
        }
    }
    if (fvc && fvc_n > 0U) rmj_free_aligned(a, fvc, sizeof(rmj_u32) * (rmj_usize)fvc_n, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    if (fvi && fvi_n > 0U) rmj_free_aligned(a, fvi, sizeof(rmj_u32) * (rmj_usize)fvi_n, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);

    /* Parse optional Skeleton joints = ["root", "root/spine", ...] */
    if (find_token_after(text, len, 0U, "joints = ", &p)) {
        skip_ws_comments(text, len, &p);
        if (p < len && text[p] == '[') {
            p++;
            rmj_u32 cap = 16U, jc = 0U;
            rmj_human_import_joint* js = (rmj_human_import_joint*)rmj_alloc_aligned(
                a, sizeof(*js) * (rmj_usize)cap, _Alignof(rmj_human_import_joint),
                RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            if (!js) { rmj_human_import_asset_destroy(out_asset, a); return RMJ_ERR_OUT_OF_MEMORY; }
            for (;;) {
                skip_ws_comments(text, len, &p);
                if (p >= len) break;
                if (text[p] == ']') { p++; break; }
                if (text[p] == ',') { p++; continue; }
                char path_buf[RMJ_HUMAN_NAME_CAP * 2U];
                if (!parse_quoted_str(text, len, &p, path_buf, sizeof(path_buf))) break;
                if (jc == cap) {
                    rmj_u32 ncap = cap * 2U;
                    rmj_human_import_joint* nj = (rmj_human_import_joint*)rmj_alloc_aligned(
                        a, sizeof(*nj) * (rmj_usize)ncap, _Alignof(rmj_human_import_joint),
                        RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    if (!nj) break;
                    memcpy(nj, js, sizeof(*js) * (rmj_usize)jc);
                    rmj_free_aligned(a, js, sizeof(*js) * (rmj_usize)cap, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    js = nj; cap = ncap;
                }
                memset(&js[jc], 0, sizeof(js[jc]));
                js[jc].parent_index = -1;
                js[jc].local_bind = rmj_transform_id();
                js[jc].bind_matrix = rmj_mat4_id();
                const char* slash = strrchr(path_buf, '/');
                const char* leaf = slash ? (slash + 1) : path_buf;
                rmj_usize llen = strlen(leaf);
                if (llen >= RMJ_HUMAN_NAME_CAP) llen = RMJ_HUMAN_NAME_CAP - 1U;
                memcpy(js[jc].name, leaf, llen);
                if (slash) {
                    rmj_usize plen = (rmj_usize)(slash - path_buf);
                    const char* pslash = slash;
                    while (pslash > path_buf && pslash[-1] != '/') pslash--;
                    rmj_usize pnamelen = (rmj_usize)(slash - pslash);
                    (void)plen;
                    for (rmj_u32 k = 0U; k < jc; ++k) {
                        if (strlen(js[k].name) == pnamelen && strncmp(js[k].name, pslash, pnamelen) == 0) {
                            js[jc].parent_index = (rmj_i32)k;
                            break;
                        }
                    }
                }
                jc++;
            }
            if (jc > 0U) {
                rmj_human_import_joint* exact = (rmj_human_import_joint*)rmj_alloc_aligned(
                    a, sizeof(*exact) * (rmj_usize)jc, _Alignof(rmj_human_import_joint),
                    RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                if (exact) {
                    memcpy(exact, js, sizeof(*exact) * (rmj_usize)jc);
                    out_asset->joints = exact;
                    out_asset->joint_count = jc;
                }
            }
            rmj_free_aligned(a, js, sizeof(*js) * (rmj_usize)cap, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        }
    }

    /* Parse optional BlendShape block (def BlendShape "Name" { pointIndices = [...]; offsets = [(...)]; }) */
    rmj_usize bs_search = 0U;
    rmj_human_import_blendshape bs_tmp[64];
    rmj_u32 bs_cnt = 0U;
    while (bs_cnt < 64U && find_token_after(text, len, bs_search, "BlendShape ", &p)) {
        char bname[RMJ_HUMAN_NAME_CAP] = "";
        if (!parse_quoted_str(text, len, &p, bname, sizeof(bname))) { bs_search = p; continue; }
        memset(&bs_tmp[bs_cnt], 0, sizeof(bs_tmp[bs_cnt]));
        memcpy(bs_tmp[bs_cnt].name, bname, RMJ_HUMAN_NAME_CAP);
        rmj_usize block_end = len;
        (void)find_token_after(text, len, p, "}", &block_end);
        rmj_usize ip = 0U, op = 0U;
        rmj_u32* pidx = NULL; rmj_u32 pidx_n = 0U;
        rmj_vec3* offs = NULL; rmj_u32 offs_n = 0U;
        if (find_token_after(text, block_end, p, "pointIndices = ", &ip)) {
            (void)parse_u32_list(text, block_end, &ip, a, &pidx, &pidx_n);
        }
        if (find_token_after(text, block_end, p, "offsets = ", &op)) {
            (void)parse_vec3_list(text, block_end, &op, a, &offs, &offs_n);
        }
        bool pidx_ok = (pidx && offs && pidx_n == offs_n && offs_n > 0U);
        if (pidx_ok && out_asset->has_mesh) {
            for (rmj_u32 k = 0U; k < pidx_n; ++k) {
                if (pidx[k] >= out_asset->mesh.vertex_count) { pidx_ok = false; break; }
            }
        }
        if (pidx_ok) {
            bs_tmp[bs_cnt].point_indices = pidx;
            bs_tmp[bs_cnt].delta_pos = offs;
            bs_tmp[bs_cnt].delta_count = offs_n;
            bs_cnt++;
        } else {
            if (pidx && pidx_n > 0U) rmj_free_aligned(a, pidx, sizeof(rmj_u32) * (rmj_usize)pidx_n, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            if (offs && offs_n > 0U) rmj_free_aligned(a, offs, sizeof(rmj_vec3) * (rmj_usize)offs_n, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        }
        bs_search = block_end;
    }
    if (bs_cnt > 0U) {
        out_asset->blendshapes = (rmj_human_import_blendshape*)rmj_alloc_aligned(
            a, sizeof(rmj_human_import_blendshape) * (rmj_usize)bs_cnt,
            _Alignof(rmj_human_import_blendshape), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        if (!out_asset->blendshapes) {
            for (rmj_u32 bi = 0U; bi < bs_cnt; ++bi) {
                if (bs_tmp[bi].point_indices && bs_tmp[bi].delta_count > 0U) {
                    rmj_free_aligned(a, bs_tmp[bi].point_indices,
                                     sizeof(rmj_u32) * (rmj_usize)bs_tmp[bi].delta_count,
                                     RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                }
                if (bs_tmp[bi].delta_pos && bs_tmp[bi].delta_count > 0U) {
                    rmj_free_aligned(a, bs_tmp[bi].delta_pos,
                                     sizeof(rmj_vec3) * (rmj_usize)bs_tmp[bi].delta_count,
                                     RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                }
            }
            rmj_human_import_asset_destroy(out_asset, a);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        memcpy(out_asset->blendshapes, bs_tmp, sizeof(rmj_human_import_blendshape) * (rmj_usize)bs_cnt);
        out_asset->blendshape_count = bs_cnt;
    }

    if (!out_asset->has_mesh && out_asset->joint_count == 0U && out_asset->blendshape_count == 0U) {
        return RMJ_ERR_CORRUPT_DATA;
    }
    return RMJ_OK;
}

static rmj_u16 read_u16_be(const rmj_u8* p) { return (rmj_u16)(((rmj_u16)p[0] << 8) | (rmj_u16)p[1]); }
static rmj_u32 read_u32_be(const rmj_u8* p) {
    return ((rmj_u32)p[0] << 24) | ((rmj_u32)p[1] << 16) | ((rmj_u32)p[2] << 8) | (rmj_u32)p[3];
}

rmj_result rmj_human_import_dna_binary(const rmj_u8* data, rmj_usize size,
                                       const rmj_allocator* alloc,
                                       rmj_human_import_asset* out_asset) {
    (void)alloc;
    if (!data || !out_asset) return RMJ_ERR_INVALID_ARG;
    memset(out_asset, 0, sizeof(*out_asset));
    /* Epic RigLogic DNA binary signature: "DNA" + version(u16BE gen, u16BE ver) + 4+ section offsets. */
    if (size < 24U) return RMJ_ERR_CORRUPT_DATA;
    if (memcmp(data, "DNA", 3U) != 0) return RMJ_ERR_CORRUPT_DATA;

    rmj_u16 gen = read_u16_be(data + 3);
    rmj_u16 ver = read_u16_be(data + 5);
    /* Support documented DNA v2.x layout; reject proprietary/unknown generations honestly. */
    if (gen != 2U) return RMJ_ERR_UNSUPPORTED_VERSION;

    rmj_u32 desc_off = read_u32_be(data + 7);
    rmj_u32 def_off  = read_u32_be(data + 11);
    rmj_u32 beh_off  = read_u32_be(data + 15);
    rmj_u32 geo_off  = read_u32_be(data + 19);
    if (desc_off < 23U || desc_off > size || def_off > size || beh_off > size || geo_off > size) {
        return RMJ_ERR_CORRUPT_DATA;
    }
    if (def_off < desc_off || beh_off < def_off || geo_off < beh_off) {
        return RMJ_ERR_CORRUPT_DATA;
    }
    out_asset->has_dna_header = true;
    out_asset->dna_header = (rmj_human_dna_header){ gen, ver, desc_off, def_off, beh_off, geo_off };
    return RMJ_OK;
}

rmj_result rmj_human_import_dna_json(const char* json, rmj_usize len,
                                     const rmj_allocator* alloc,
                                     rmj_human_import_asset* out_asset) {
    if (!json || len == 0U || !out_asset) return RMJ_ERR_INVALID_ARG;
    memset(out_asset, 0, sizeof(*out_asset));
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_usize p = 0U;

    /* Extract rawControls: ["AU01", "AU02", ...] */
    if (find_token_after(json, len, 0U, "\"rawControls\"", &p)) {
        if (find_token_after(json, len, p, "[", &p)) {
            while (out_asset->raw_control_count < 64U) {
                skip_ws_comments(json, len, &p);
                if (p >= len || json[p] == ']') break;
                if (json[p] == ',') { p++; continue; }
                if (!parse_quoted_str(json, len, &p,
                                      out_asset->raw_control_names[out_asset->raw_control_count],
                                      RMJ_HUMAN_NAME_CAP)) {
                    break;
                }
                out_asset->raw_control_count++;
            }
        }
    }

    /* Extract joints: ["root", "neck", ...] */
    if (find_token_after(json, len, 0U, "\"joints\"", &p) && find_token_after(json, len, p, "[", &p)) {
        rmj_human_import_joint tmp[256];
        rmj_u32 jc = 0U;
        while (jc < 256U) {
            skip_ws_comments(json, len, &p);
            if (p >= len || json[p] == ']') break;
            if (json[p] == ',') { p++; continue; }
            memset(&tmp[jc], 0, sizeof(tmp[jc]));
            tmp[jc].parent_index = (jc == 0U) ? -1 : (rmj_i32)(jc - 1U);
            tmp[jc].local_bind = rmj_transform_id();
            tmp[jc].bind_matrix = rmj_mat4_id();
            if (!parse_quoted_str(json, len, &p, tmp[jc].name, RMJ_HUMAN_NAME_CAP)) break;
            jc++;
        }
        if (jc > 0U) {
            out_asset->joints = (rmj_human_import_joint*)rmj_alloc_aligned(
                a, sizeof(rmj_human_import_joint) * (rmj_usize)jc,
                _Alignof(rmj_human_import_joint), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            if (out_asset->joints) {
                memcpy(out_asset->joints, tmp, sizeof(rmj_human_import_joint) * (rmj_usize)jc);
                out_asset->joint_count = jc;
            }
        }
    }

    if (out_asset->raw_control_count == 0U && out_asset->joint_count == 0U) {
        return RMJ_ERR_CORRUPT_DATA;
    }
    return RMJ_OK;
}

void rmj_human_import_asset_destroy(rmj_human_import_asset* asset, const rmj_allocator* alloc) {
    if (!asset) return;
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    if (asset->mesh.positions && asset->mesh.vertex_count > 0U) {
        rmj_free_aligned(a, asset->mesh.positions, sizeof(rmj_vec3) * (rmj_usize)asset->mesh.vertex_count, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    }
    if (asset->mesh.normals && asset->mesh.vertex_count > 0U) {
        rmj_free_aligned(a, asset->mesh.normals, sizeof(rmj_vec3) * (rmj_usize)asset->mesh.vertex_count, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    }
    if (asset->mesh.uvs && asset->mesh.vertex_count > 0U) {
        rmj_free_aligned(a, asset->mesh.uvs, sizeof(rmj_vec2) * (rmj_usize)asset->mesh.vertex_count, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    }
    if (asset->mesh.indices && asset->mesh.index_count > 0U) {
        rmj_free_aligned(a, asset->mesh.indices, sizeof(rmj_u32) * (rmj_usize)asset->mesh.index_count, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    }
    if (asset->joints && asset->joint_count > 0U) {
        rmj_free_aligned(a, asset->joints, sizeof(rmj_human_import_joint) * (rmj_usize)asset->joint_count, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    }
    if (asset->blendshapes && asset->blendshape_count > 0U) {
        for (rmj_u32 i = 0U; i < asset->blendshape_count; ++i) {
            rmj_human_import_blendshape* bs = &asset->blendshapes[i];
            if (bs->point_indices && bs->delta_count > 0U) {
                rmj_free_aligned(a, bs->point_indices, sizeof(rmj_u32) * (rmj_usize)bs->delta_count, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            }
            if (bs->delta_pos && bs->delta_count > 0U) {
                rmj_free_aligned(a, bs->delta_pos, sizeof(rmj_vec3) * (rmj_usize)bs->delta_count, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            }
            if (bs->delta_normal && bs->delta_count > 0U) {
                rmj_free_aligned(a, bs->delta_normal, sizeof(rmj_vec3) * (rmj_usize)bs->delta_count, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            }
        }
        rmj_free_aligned(a, asset->blendshapes, sizeof(rmj_human_import_blendshape) * (rmj_usize)asset->blendshape_count, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    }
    memset(asset, 0, sizeof(*asset));
}
