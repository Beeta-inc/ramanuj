#include "ramanuj/render/mesh.h"
#include "ramanuj/core/alloc.h"
#include "ramanuj/core/log.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define RMJ_MESH_MAX_FILE_BYTES (64ULL * 1024ULL * 1024ULL)

void rmj_mesh_asset_free(rmj_mesh_asset* mesh) {
    if (!mesh) return;
    rmj_free(RMJ_MEM_RENDER, mesh->vertices);
    rmj_free(RMJ_MEM_RENDER, mesh->indices);
    memset(mesh, 0, sizeof(*mesh));
}

bool rmj_mesh_asset_clone(rmj_mesh_asset* dst, const rmj_mesh_asset* src) {
    if (!dst || !src) return false;
    *dst = *src;
    dst->vertices = NULL;
    dst->indices = NULL;
    if (src->vertices && src->vertex_count > 0 && src->vertex_count <= RMJ_MAX_MESH_VERTS) {
        dst->vertices = (rmj_vertex*)rmj_alloc(RMJ_MEM_RENDER, sizeof(rmj_vertex) * src->vertex_count);
        if (!dst->vertices) return false;
        memcpy(dst->vertices, src->vertices, sizeof(rmj_vertex) * src->vertex_count);
    }
    if (src->indices && src->index_count > 0 && src->index_count <= RMJ_MAX_MESH_INDICES) {
        dst->indices = (u32*)rmj_alloc(RMJ_MEM_RENDER, sizeof(u32) * src->index_count);
        if (!dst->indices) {
            rmj_free(RMJ_MEM_RENDER, dst->vertices);
            dst->vertices = NULL;
            return false;
        }
        memcpy(dst->indices, src->indices, sizeof(u32) * src->index_count);
    }
    return true;
}

void rmj_mesh_recompute_bounds(rmj_mesh_asset* mesh) {
    if (!mesh) return;
    rmj_aabb box = rmj_aabb_empty();
    for (u32 i = 0; i < mesh->vertex_count; ++i) {
        box = rmj_aabb_expand_pt(box, mesh->vertices[i].pos);
    }
    if (mesh->vertex_count == 0) {
        box = (rmj_aabb){{-0.5f, -0.5f, -0.5f}, {0.5f, 0.5f, 0.5f}};
    }
    mesh->bounds = box;
}

static void recompute_missing_normals(rmj_vertex* verts, u32 vcnt, const u32* idxs, u32 icnt) {
    for (u32 i = 0; i < vcnt; ++i) {
        verts[i].normal = rmj_v3(0.0f, 0.0f, 0.0f);
    }
    for (u32 k = 0; k + 2 < icnt; k += 3) {
        u32 i0 = idxs[k + 0], i1 = idxs[k + 1], i2 = idxs[k + 2];
        if (i0 >= vcnt || i1 >= vcnt || i2 >= vcnt) continue;
        rmj_vec3 e1 = rmj_v3_sub(verts[i1].pos, verts[i0].pos);
        rmj_vec3 e2 = rmj_v3_sub(verts[i2].pos, verts[i0].pos);
        rmj_vec3 fn = rmj_v3_cross(e1, e2);
        verts[i0].normal = rmj_v3_add(verts[i0].normal, fn);
        verts[i1].normal = rmj_v3_add(verts[i1].normal, fn);
        verts[i2].normal = rmj_v3_add(verts[i2].normal, fn);
    }
    for (u32 i = 0; i < vcnt; ++i) {
        if (rmj_v3_len_sq(verts[i].normal) < 1e-8f) {
            verts[i].normal = rmj_v3(0.0f, 1.0f, 0.0f);
        } else {
            verts[i].normal = rmj_v3_norm(verts[i].normal);
        }
    }
}

static bool read_file_bytes(const char* path, u8** out_buf, size_t* out_size) {
    FILE* f = fopen(path, "rb");
    if (!f) return false;
    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return false; }
    long lsz = ftell(f);
    if (lsz <= 0 || (u64)lsz > RMJ_MESH_MAX_FILE_BYTES) { fclose(f); return false; }
    rewind(f);
    u8* buf = (u8*)rmj_alloc(RMJ_MEM_RENDER, (size_t)lsz + 1U);
    if (!buf) { fclose(f); return false; }
    if (fread(buf, 1, (size_t)lsz, f) != (size_t)lsz) {
        rmj_free(RMJ_MEM_RENDER, buf);
        fclose(f);
        return false;
    }
    buf[lsz] = '\0';
    fclose(f);
    *out_buf = buf;
    *out_size = (size_t)lsz;
    return true;
}

static void extract_basename(const char* path, char* out_name, size_t cap) {
    const char* slash = strrchr(path, '/');
    const char* base = slash ? slash + 1 : path;
    snprintf(out_name, cap, "%s", base);
    char* dot = strrchr(out_name, '.');
    if (dot && dot != out_name) *dot = '\0';
}

/* ============================================================================
 * Wavefront .OBJ Importer
 * ============================================================================ */

typedef struct obj_key {
    i32 vi, ti, ni;
    u32 out_idx;
} obj_key;

static u32 resolve_obj_idx(i32 raw, u32 total) {
    if (raw > 0) return (u32)(raw - 1);
    if (raw < 0) {
        i32 mapped = (i32)total + raw;
        return mapped >= 0 ? (u32)mapped : 0U;
    }
    return UINT32_MAX;
}

static bool parse_obj_triplet(const char* tok, i32* vi, i32* ti, i32* ni) {
    *vi = 0; *ti = 0; *ni = 0;
    char* endp = NULL;
    long v = strtol(tok, &endp, 10);
    if (endp == tok) return false;
    *vi = (i32)v;
    if (*endp == '/') {
        endp++;
        if (*endp != '/' && *endp != '\0') {
            *ti = (i32)strtol(endp, &endp, 10);
        }
        if (*endp == '/') {
            endp++;
            if (*endp != '\0') {
                *ni = (i32)strtol(endp, &endp, 10);
            }
        }
    }
    return true;
}

bool rmj_mesh_load_obj(const char* filepath, rmj_mesh_asset* out_mesh) {
    if (!filepath || !out_mesh) return false;
    memset(out_mesh, 0, sizeof(*out_mesh));

    u8* text_raw = NULL;
    size_t text_len = 0;
    if (!read_file_bytes(filepath, &text_raw, &text_len)) return false;

    u32 pos_cap = 1024, uv_cap = 1024, nrm_cap = 1024;
    u32 v_cap = 1024, i_cap = 2048;
    u32 pos_cnt = 0, uv_cnt = 0, nrm_cnt = 0, v_cnt = 0, i_cnt = 0;

    rmj_vec3* pos_arr = (rmj_vec3*)rmj_alloc(RMJ_MEM_RENDER, sizeof(rmj_vec3) * pos_cap);
    rmj_vec2* uv_arr  = (rmj_vec2*)rmj_alloc(RMJ_MEM_RENDER, sizeof(rmj_vec2) * uv_cap);
    rmj_vec3* nrm_arr = (rmj_vec3*)rmj_alloc(RMJ_MEM_RENDER, sizeof(rmj_vec3) * nrm_cap);
    rmj_vertex* verts = (rmj_vertex*)rmj_alloc(RMJ_MEM_RENDER, sizeof(rmj_vertex) * v_cap);
    u32* idxs         = (u32*)rmj_alloc(RMJ_MEM_RENDER, sizeof(u32) * i_cap);

    u32 hash_cap = 4096;
    u32* buckets = (u32*)rmj_alloc(RMJ_MEM_RENDER, sizeof(u32) * hash_cap);
    obj_key* entries = (obj_key*)rmj_alloc(RMJ_MEM_RENDER, sizeof(obj_key) * v_cap);
    if (!pos_arr || !uv_arr || !nrm_arr || !verts || !idxs || !buckets || !entries) {
        rmj_free(RMJ_MEM_RENDER, text_raw);
        rmj_free(RMJ_MEM_RENDER, pos_arr); rmj_free(RMJ_MEM_RENDER, uv_arr);
        rmj_free(RMJ_MEM_RENDER, nrm_arr); rmj_free(RMJ_MEM_RENDER, verts);
        rmj_free(RMJ_MEM_RENDER, idxs);    rmj_free(RMJ_MEM_RENDER, buckets);
        rmj_free(RMJ_MEM_RENDER, entries);
        return false;
    }
    memset(buckets, 0xFF, sizeof(u32) * hash_cap);

    bool had_normals = false;
    char* cur = (char*)text_raw;
    char* end = (char*)text_raw + text_len;
    while (cur < end) {
        char* nl = memchr(cur, '\n', (size_t)(end - cur));
        if (nl) *nl = '\0';
        char* line = cur;
        cur = nl ? (nl + 1) : end;
        while (*line && isspace((unsigned char)*line)) line++;
        if (*line == '\0' || *line == '#') continue;

        if (line[0] == 'v' && isspace((unsigned char)line[1])) {
            rmj_vec3 p = {0};
            if (sscanf(line + 2, "%f %f %f", &p.x, &p.y, &p.z) == 3 && pos_cnt < RMJ_MAX_MESH_VERTS) {
                if (pos_cnt >= pos_cap) {
                    u32 nc = pos_cap * 2U;
                    rmj_vec3* np = (rmj_vec3*)rmj_realloc(RMJ_MEM_RENDER, pos_arr, sizeof(rmj_vec3) * nc);
                    if (!np) continue;
                    pos_arr = np;
                    pos_cap = nc;
                }
                pos_arr[pos_cnt++] = p;
            }
        } else if (line[0] == 'v' && line[1] == 't' && isspace((unsigned char)line[2])) {
            rmj_vec2 uv = {0};
            if (sscanf(line + 3, "%f %f", &uv.x, &uv.y) == 2 && uv_cnt < RMJ_MAX_MESH_VERTS) {
                if (uv_cnt >= uv_cap) {
                    u32 nc = uv_cap * 2U;
                    rmj_vec2* nu = (rmj_vec2*)rmj_realloc(RMJ_MEM_RENDER, uv_arr, sizeof(rmj_vec2) * nc);
                    if (!nu) continue;
                    uv_arr = nu;
                    uv_cap = nc;
                }
                uv_arr[uv_cnt++] = uv;
            }
        } else if (line[0] == 'v' && line[1] == 'n' && isspace((unsigned char)line[2])) {
            rmj_vec3 n = {0};
            if (sscanf(line + 3, "%f %f %f", &n.x, &n.y, &n.z) == 3 && nrm_cnt < RMJ_MAX_MESH_VERTS) {
                if (nrm_cnt >= nrm_cap) {
                    u32 nc = nrm_cap * 2U;
                    rmj_vec3* nn = (rmj_vec3*)rmj_realloc(RMJ_MEM_RENDER, nrm_arr, sizeof(rmj_vec3) * nc);
                    if (!nn) continue;
                    nrm_arr = nn;
                    nrm_cap = nc;
                }
                nrm_arr[nrm_cnt++] = rmj_v3_norm(n);
                had_normals = true;
            }
        } else if (line[0] == 'f' && isspace((unsigned char)line[1])) {
            u32 face_verts[32];
            u32 fv_cnt = 0;
            char* p = line + 2;
            while (*p && fv_cnt < 32U) {
                while (*p && isspace((unsigned char)*p)) p++;
                if (!*p) break;
                char* tok = p;
                while (*p && !isspace((unsigned char)*p)) p++;
                if (*p) { *p = '\0'; p++; }

                i32 rvi = 0, rti = 0, rni = 0;
                if (!parse_obj_triplet(tok, &rvi, &rti, &rni)) continue;
                u32 vi = resolve_obj_idx(rvi, pos_cnt);
                if (vi >= pos_cnt) continue;
                u32 ti = (rti != 0) ? resolve_obj_idx(rti, uv_cnt) : UINT32_MAX;
                u32 ni = (rni != 0) ? resolve_obj_idx(rni, nrm_cnt) : UINT32_MAX;

                u32 h = ((u32)vi * 73856093U) ^ ((u32)ti * 19349663U) ^ ((u32)ni * 83492791U);
                u32 bidx = h & (hash_cap - 1U);
                u32 found = UINT32_MAX;
                /* Linear probe in flat key table via slot index stored in bucket? Keep simple direct linear scan in bucket slot or small chained array */
                for (u32 probe = 0; probe < 16U; ++probe) {
                    u32 slot = (bidx + probe) & (hash_cap - 1U);
                    u32 ei = buckets[slot];
                    if (ei == UINT32_MAX) break;
                    if (entries[ei].vi == (i32)vi && entries[ei].ti == (i32)ti && entries[ei].ni == (i32)ni) {
                        found = entries[ei].out_idx;
                        break;
                    }
                }
                if (found == UINT32_MAX) {
                    if (v_cnt >= RMJ_MAX_MESH_VERTS) break;
                    if (v_cnt >= v_cap) {
                        u32 nc = v_cap * 2U;
                        rmj_vertex* nv = (rmj_vertex*)rmj_realloc(RMJ_MEM_RENDER, verts, sizeof(rmj_vertex) * nc);
                        if (!nv) break;
                        verts = nv;
                        obj_key* ne = (obj_key*)rmj_realloc(RMJ_MEM_RENDER, entries, sizeof(obj_key) * nc);
                        if (!ne) break;
                        entries = ne;
                        v_cap = nc;
                    }
                    rmj_vertex vtx;
                    memset(&vtx, 0, sizeof(vtx));
                    vtx.pos = pos_arr[vi];
                    vtx.normal = (ni < nrm_cnt) ? nrm_arr[ni] : rmj_v3(0.0f, 1.0f, 0.0f);
                    vtx.uv = (ti < uv_cnt) ? uv_arr[ti] : (rmj_vec2){0.0f, 0.0f};
                    vtx.color = rmj_v4(1.0f, 1.0f, 1.0f, 1.0f);
                    found = v_cnt;
                    verts[v_cnt] = vtx;
                    entries[v_cnt] = (obj_key){(i32)vi, (i32)ti, (i32)ni, found};
                    /* Insert into hash if empty slot available */
                    if ((v_cnt + 1U) * 2U >= hash_cap) {
                        u32 new_hc = hash_cap * 2U;
                        u32* nb = (u32*)rmj_alloc(RMJ_MEM_RENDER, sizeof(u32) * new_hc);
                        if (nb) {
                            memset(nb, 0xFF, sizeof(u32) * new_hc);
                            for (u32 e = 0; e < v_cnt; ++e) {
                                u32 eh = ((u32)entries[e].vi * 73856093U) ^
                                         ((u32)entries[e].ti * 19349663U) ^
                                         ((u32)entries[e].ni * 83492791U);
                                u32 bs = eh & (new_hc - 1U);
                                for (u32 pr = 0; pr < new_hc; ++pr) {
                                    u32 sl = (bs + pr) & (new_hc - 1U);
                                    if (nb[sl] == UINT32_MAX) { nb[sl] = e; break; }
                                }
                            }
                            rmj_free(RMJ_MEM_RENDER, buckets);
                            buckets = nb;
                            hash_cap = new_hc;
                            bidx = h & (hash_cap - 1U);
                        }
                    }
                    for (u32 probe = 0; probe < hash_cap; ++probe) {
                        u32 slot = (bidx + probe) & (hash_cap - 1U);
                        if (buckets[slot] == UINT32_MAX) { buckets[slot] = v_cnt; break; }
                    }
                    v_cnt++;
                }
                face_verts[fv_cnt++] = found;
            }
            for (u32 k = 1; k + 1 < fv_cnt; ++k) {
                if (i_cnt + 3U > RMJ_MAX_MESH_INDICES) break;
                if (i_cnt + 3U > i_cap) {
                    u32 nc = i_cap * 2U;
                    u32* ni_buf = (u32*)rmj_realloc(RMJ_MEM_RENDER, idxs, sizeof(u32) * nc);
                    if (!ni_buf) break;
                    idxs = ni_buf;
                    i_cap = nc;
                }
                idxs[i_cnt++] = face_verts[0];
                idxs[i_cnt++] = face_verts[k];
                idxs[i_cnt++] = face_verts[k + 1];
            }
        }
    }

    rmj_free(RMJ_MEM_RENDER, text_raw);
    rmj_free(RMJ_MEM_RENDER, pos_arr);
    rmj_free(RMJ_MEM_RENDER, uv_arr);
    rmj_free(RMJ_MEM_RENDER, nrm_arr);
    rmj_free(RMJ_MEM_RENDER, buckets);
    rmj_free(RMJ_MEM_RENDER, entries);

    if (v_cnt == 0 || i_cnt == 0) {
        rmj_free(RMJ_MEM_RENDER, verts);
        rmj_free(RMJ_MEM_RENDER, idxs);
        return false;
    }

    if (!had_normals) recompute_missing_normals(verts, v_cnt, idxs, i_cnt);

    rmj_vertex* shrunk_v = (rmj_vertex*)rmj_realloc(RMJ_MEM_RENDER, verts, sizeof(rmj_vertex) * v_cnt);
    u32* shrunk_i = (u32*)rmj_realloc(RMJ_MEM_RENDER, idxs, sizeof(u32) * i_cnt);
    out_mesh->vertices = shrunk_v ? shrunk_v : verts;
    out_mesh->indices = shrunk_i ? shrunk_i : idxs;
    out_mesh->vertex_count = v_cnt;
    out_mesh->index_count = i_cnt;
    extract_basename(filepath, out_mesh->name, sizeof(out_mesh->name));
    snprintf(out_mesh->source_path, sizeof(out_mesh->source_path), "%s", filepath);
    rmj_mesh_recompute_bounds(out_mesh);
    return true;
}

/* ============================================================================
 * Minimal Native C11 glTF 2.0 (.glb / .gltf + .bin) Importer
 * ============================================================================ */

static inline u32 gltf_le32(const u8* p) {
    return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}
static inline u16 gltf_le16(const u8* p) {
    return (u16)((u16)p[0] | ((u16)p[1] << 8));
}

static const char* skip_ws(const char* p, const char* end) {
    while (p < end && isspace((unsigned char)*p)) p++;
    return p;
}

static const char* skip_json_val(const char* p, const char* end) {
    p = skip_ws(p, end);
    if (p >= end) return end;
    if (*p == '"') {
        p++;
        while (p < end) {
            if (*p == '\\' && p + 1 < end) { p += 2; continue; }
            if (*p == '"') return p + 1;
            p++;
        }
        return end;
    }
    if (*p == '{' || *p == '[') {
        char open = *p;
        char close = (open == '{') ? '}' : ']';
        int depth = 1;
        p++;
        while (p < end && depth > 0) {
            if (*p == '"') { p = skip_json_val(p, end); continue; }
            if (*p == open) depth++;
            else if (*p == close) depth--;
            p++;
        }
        return p;
    }
    while (p < end && *p != ',' && *p != '}' && *p != ']' && !isspace((unsigned char)*p)) p++;
    return p;
}

static bool json_find_key(const char* obj, const char* obj_end, const char* key, const char** out_val, const char** out_end) {
    const char* p = skip_ws(obj, obj_end);
    if (p >= obj_end || *p != '{') return false;
    p++;
    size_t klen = strlen(key);
    while (p < obj_end) {
        p = skip_ws(p, obj_end);
        if (p >= obj_end || *p == '}') return false;
        if (*p == ',') { p++; continue; }
        if (*p != '"') return false;
        const char* ks = p + 1;
        const char* ke = ks;
        while (ke < obj_end && *ke != '"') {
            if (*ke == '\\' && ke + 1 < obj_end) ke += 2;
            else ke++;
        }
        if (ke >= obj_end) return false;
        const char* after_k = skip_ws(ke + 1, obj_end);
        if (after_k >= obj_end || *after_k != ':') return false;
        const char* vs = skip_ws(after_k + 1, obj_end);
        const char* ve = skip_json_val(vs, obj_end);
        if ((size_t)(ke - ks) == klen && memcmp(ks, key, klen) == 0) {
            *out_val = vs;
            *out_end = ve;
            return true;
        }
        p = ve;
    }
    return false;
}

static bool json_array_elem(const char* arr, const char* arr_end, u32 target_idx, const char** out_val, const char** out_end) {
    const char* p = skip_ws(arr, arr_end);
    if (p >= arr_end || *p != '[') return false;
    p++;
    u32 idx = 0;
    while (p < arr_end) {
        p = skip_ws(p, arr_end);
        if (p >= arr_end || *p == ']') return false;
        if (*p == ',') { p++; continue; }
        const char* vs = p;
        const char* ve = skip_json_val(vs, arr_end);
        if (idx == target_idx) {
            *out_val = vs;
            *out_end = ve;
            return true;
        }
        idx++;
        p = ve;
    }
    return false;
}

static i32 json_int(const char* s, const char* e, i32 def) {
    s = skip_ws(s, e);
    if (s >= e) return def;
    char* endp = NULL;
    long v = strtol(s, &endp, 10);
    return (endp > s) ? (i32)v : def;
}

static bool json_str(const char* s, const char* e, char* out, size_t cap) {
    s = skip_ws(s, e);
    if (s >= e || *s != '"') return false;
    s++;
    size_t len = 0;
    while (s < e && *s != '"' && len + 1 < cap) {
        if (*s == '\\' && s + 1 < e) s++;
        out[len++] = *s++;
    }
    out[len] = '\0';
    return true;
}

typedef struct gltf_accessor_info {
    i32 buf_view;
    u32 byte_offset;
    u32 component_type;
    u32 count;
    u32 num_comps;
} gltf_accessor_info;

typedef struct gltf_bv_info {
    u32 buffer;
    u32 byte_offset;
    u32 byte_length;
    u32 byte_stride;
} gltf_bv_info;

static bool parse_accessor_info(const char* json, const char* jend, i32 idx, gltf_accessor_info* out) {
    const char* acc_arr = NULL, *acc_arr_e = NULL;
    if (idx < 0 || !json_find_key(json, jend, "accessors", &acc_arr, &acc_arr_e)) return false;
    const char* a = NULL, *ae = NULL;
    if (!json_array_elem(acc_arr, acc_arr_e, (u32)idx, &a, &ae)) return false;

    const char* vs, *ve;
    memset(out, 0, sizeof(*out));
    out->buf_view = json_find_key(a, ae, "bufferView", &vs, &ve) ? json_int(vs, ve, -1) : -1;
    out->byte_offset = json_find_key(a, ae, "byteOffset", &vs, &ve) ? (u32)RMJ_MAX(0, json_int(vs, ve, 0)) : 0U;
    out->component_type = json_find_key(a, ae, "componentType", &vs, &ve) ? (u32)json_int(vs, ve, 0) : 0U;
    out->count = json_find_key(a, ae, "count", &vs, &ve) ? (u32)RMJ_MAX(0, json_int(vs, ve, 0)) : 0U;
    out->num_comps = 1;
    if (json_find_key(a, ae, "type", &vs, &ve)) {
        char tb[32] = {0};
        if (json_str(vs, ve, tb, sizeof(tb))) {
            if (strcmp(tb, "VEC2") == 0) out->num_comps = 2;
            else if (strcmp(tb, "VEC3") == 0) out->num_comps = 3;
            else if (strcmp(tb, "VEC4") == 0) out->num_comps = 4;
        }
    }
    return out->buf_view >= 0 && out->count > 0;
}

static bool parse_bv_info(const char* json, const char* jend, u32 idx, gltf_bv_info* out) {
    const char* bv_arr = NULL, *bv_arr_e = NULL;
    if (!json_find_key(json, jend, "bufferViews", &bv_arr, &bv_arr_e)) return false;
    const char* bv = NULL, *bve = NULL;
    if (!json_array_elem(bv_arr, bv_arr_e, idx, &bv, &bve)) return false;

    const char* vs, *ve;
    memset(out, 0, sizeof(*out));
    out->buffer = json_find_key(bv, bve, "buffer", &vs, &ve) ? (u32)RMJ_MAX(0, json_int(vs, ve, 0)) : 0U;
    out->byte_offset = json_find_key(bv, bve, "byteOffset", &vs, &ve) ? (u32)RMJ_MAX(0, json_int(vs, ve, 0)) : 0U;
    out->byte_length = json_find_key(bv, bve, "byteLength", &vs, &ve) ? (u32)RMJ_MAX(0, json_int(vs, ve, 0)) : 0U;
    out->byte_stride = json_find_key(bv, bve, "byteStride", &vs, &ve) ? (u32)RMJ_MAX(0, json_int(vs, ve, 0)) : 0U;
    return out->byte_length > 0;
}

static u32 gltf_comp_size(u32 comp_type) {
    switch (comp_type) {
    case 5120: case 5121: return 1; /* BYTE / UBYTE */
    case 5122: case 5123: return 2; /* SHORT / USHORT */
    case 5125: case 5126: return 4; /* UINT / FLOAT */
    default: return 0;
    }
}

static const u8* gltf_elem_ptr(
    const u8* bin, size_t bin_len,
    const gltf_accessor_info* acc, const gltf_bv_info* bv,
    u32 idx, u32* out_stride
) {
    u32 csz = gltf_comp_size(acc->component_type);
    u32 elem_bytes = csz * acc->num_comps;
    if (csz == 0 || elem_bytes == 0) return NULL;
    u32 stride = (bv->byte_stride >= elem_bytes) ? bv->byte_stride : elem_bytes;
    u64 rel_off = (u64)acc->byte_offset + (u64)idx * (u64)stride;
    if (bv->byte_length > 0 && rel_off + elem_bytes > (u64)bv->byte_length) return NULL;
    u64 off = (u64)bv->byte_offset + rel_off;
    if (off + elem_bytes > (u64)bin_len) return NULL;
    if (out_stride) *out_stride = stride;
    return bin + off;
}

static f32 read_norm_comp(const u8* p, u32 comp_type) {
    if (comp_type == 5126) {
        f32 v = 0.0f;
        memcpy(&v, p, 4);
        return v;
    }
    if (comp_type == 5121) return (f32)p[0] / 255.0f;
    if (comp_type == 5123) return (f32)gltf_le16(p) / 65535.0f;
    return 0.0f;
}

bool rmj_mesh_load_gltf(const char* filepath, rmj_mesh_asset* out_mesh) {
    if (!filepath || !out_mesh) return false;
    memset(out_mesh, 0, sizeof(*out_mesh));

    u8* file_buf = NULL;
    size_t file_len = 0;
    if (!read_file_bytes(filepath, &file_buf, &file_len)) return false;

    const char* json_str_ptr = NULL;
    size_t json_len = 0;
    u8* ext_bin = NULL;
    const u8* bin_ptr = NULL;
    size_t bin_len = 0;

    if (file_len >= 12 && gltf_le32(file_buf) == 0x46546C67U) { /* .glb binary */
        u32 ver = gltf_le32(file_buf + 4);
        u32 total = gltf_le32(file_buf + 8);
        if (ver != 2U || total > file_len) {
            rmj_free(RMJ_MEM_RENDER, file_buf);
            return false;
        }
        size_t pos = 12;
        while (pos + 8 <= total) {
            u32 clen = gltf_le32(file_buf + pos);
            u32 ctype = gltf_le32(file_buf + pos + 4);
            if ((u64)pos + 8ULL + (u64)clen > total) break;
            if (ctype == 0x4E4F534AU && !json_str_ptr) { /* "JSON" */
                json_str_ptr = (const char*)(file_buf + pos + 8);
                json_len = clen;
            } else if (ctype == 0x004E4942U && !bin_ptr) { /* "BIN\0" */
                bin_ptr = file_buf + pos + 8;
                bin_len = clen;
            }
            pos += 8U + ((clen + 3U) & ~3U);
        }
    } else {
        json_str_ptr = (const char*)file_buf;
        json_len = file_len;
        /* Load buffer[0].uri relative to .gltf directory (strictly rejecting absolute / traversal paths) */
        const char* bs, *be, *b0, *b0e, *us, *ue;
        if (json_find_key(json_str_ptr, json_str_ptr + json_len, "buffers", &bs, &be) &&
            json_array_elem(bs, be, 0, &b0, &b0e) &&
            json_find_key(b0, b0e, "uri", &us, &ue)) {
            char uri[RMJ_MESH_PATH_LEN] = {0};
            if (json_str(us, ue, uri, sizeof(uri)) && strncmp(uri, "data:", 5) != 0) {
                bool unsafe_uri = (uri[0] == '/' || uri[0] == '\\' || strchr(uri, '\\') != NULL);
                if (!unsafe_uri) {
                    const char* p = uri;
                    while (*p) {
                        if (p[0] == '.' && p[1] == '.' && (p[2] == '/' || p[2] == '\0') &&
                            (p == uri || p[-1] == '/')) {
                            unsafe_uri = true;
                            break;
                        }
                        p++;
                    }
                }
                if (!unsafe_uri) {
                    char full[RMJ_MESH_PATH_LEN * 2] = {0};
                    const char* slash = strrchr(filepath, '/');
                    if (slash) {
                        size_t dir_len = (size_t)(slash - filepath + 1);
                        if (dir_len < RMJ_MESH_PATH_LEN) {
                            memcpy(full, filepath, dir_len);
                            snprintf(full + dir_len, sizeof(full) - dir_len, "%s", uri);
                        }
                    } else {
                        snprintf(full, sizeof(full), "%s", uri);
                    }
                    if (full[0] && read_file_bytes(full, &ext_bin, &bin_len)) {
                        bin_ptr = ext_bin;
                    }
                }
            }
        }
    }

    const char* jend = json_str_ptr ? (json_str_ptr + json_len) : NULL;
    const char* meshes_s = NULL, *meshes_e = NULL;
    const char* m0_s = NULL, *m0_e = NULL;
    const char* prims_s = NULL, *prims_e = NULL;
    const char* p0_s = NULL, *p0_e = NULL;
    const char* atts_s = NULL, *atts_e = NULL;
    if (!json_str_ptr || !bin_ptr ||
        !json_find_key(json_str_ptr, jend, "meshes", &meshes_s, &meshes_e) ||
        !json_array_elem(meshes_s, meshes_e, 0, &m0_s, &m0_e) ||
        !json_find_key(m0_s, m0_e, "primitives", &prims_s, &prims_e) ||
        !json_array_elem(prims_s, prims_e, 0, &p0_s, &p0_e) ||
        !json_find_key(p0_s, p0_e, "attributes", &atts_s, &atts_e)) {
        rmj_free(RMJ_MEM_RENDER, ext_bin);
        rmj_free(RMJ_MEM_RENDER, file_buf);
        return false;
    }

    const char* vs, *ve;
    i32 acc_pos = json_find_key(atts_s, atts_e, "POSITION",   &vs, &ve) ? json_int(vs, ve, -1) : -1;
    i32 acc_nrm = json_find_key(atts_s, atts_e, "NORMAL",     &vs, &ve) ? json_int(vs, ve, -1) : -1;
    i32 acc_uv  = json_find_key(atts_s, atts_e, "TEXCOORD_0", &vs, &ve) ? json_int(vs, ve, -1) : -1;
    i32 acc_col = json_find_key(atts_s, atts_e, "COLOR_0",    &vs, &ve) ? json_int(vs, ve, -1) : -1;
    i32 acc_jnt = json_find_key(atts_s, atts_e, "JOINTS_0",   &vs, &ve) ? json_int(vs, ve, -1) : -1;
    i32 acc_wgt = json_find_key(atts_s, atts_e, "WEIGHTS_0",  &vs, &ve) ? json_int(vs, ve, -1) : -1;
    i32 acc_idx = json_find_key(p0_s, p0_e, "indices",        &vs, &ve) ? json_int(vs, ve, -1) : -1;

    gltf_accessor_info ap, an, au, ac, aj, aw, ai;
    gltf_bv_info bp, bn, bu, bc, bj, bw, bi;
    if (!parse_accessor_info(json_str_ptr, jend, acc_pos, &ap) ||
        !parse_bv_info(json_str_ptr, jend, (u32)ap.buf_view, &bp) ||
        ap.component_type != 5126 || ap.num_comps != 3 ||
        ap.count == 0 || ap.count > RMJ_MAX_MESH_VERTS) {
        rmj_free(RMJ_MEM_RENDER, ext_bin);
        rmj_free(RMJ_MEM_RENDER, file_buf);
        return false;
    }

    bool has_nrm = parse_accessor_info(json_str_ptr, jend, acc_nrm, &an) &&
                   parse_bv_info(json_str_ptr, jend, (u32)an.buf_view, &bn) &&
                   an.component_type == 5126 && an.num_comps == 3 && an.count == ap.count;
    bool has_uv  = parse_accessor_info(json_str_ptr, jend, acc_uv, &au) &&
                   parse_bv_info(json_str_ptr, jend, (u32)au.buf_view, &bu) &&
                   au.component_type == 5126 && au.num_comps == 2 && au.count == ap.count;
    bool has_col = parse_accessor_info(json_str_ptr, jend, acc_col, &ac) &&
                   parse_bv_info(json_str_ptr, jend, (u32)ac.buf_view, &bc) &&
                   ac.num_comps >= 3 && ac.count == ap.count;
    bool has_jnt = parse_accessor_info(json_str_ptr, jend, acc_jnt, &aj) &&
                   parse_bv_info(json_str_ptr, jend, (u32)aj.buf_view, &bj) &&
                   aj.count == ap.count && aj.num_comps == 4;
    bool has_wgt = parse_accessor_info(json_str_ptr, jend, acc_wgt, &aw) &&
                   parse_bv_info(json_str_ptr, jend, (u32)aw.buf_view, &bw) &&
                   aw.count == ap.count && aw.num_comps == 4;
    bool has_idx = parse_accessor_info(json_str_ptr, jend, acc_idx, &ai) &&
                   parse_bv_info(json_str_ptr, jend, (u32)ai.buf_view, &bi) &&
                   ai.count <= RMJ_MAX_MESH_INDICES;

    u32 v_cnt = ap.count;
    u32 i_cnt = has_idx ? ai.count : v_cnt;
    if (i_cnt == 0 || i_cnt > RMJ_MAX_MESH_INDICES) {
        rmj_free(RMJ_MEM_RENDER, ext_bin);
        rmj_free(RMJ_MEM_RENDER, file_buf);
        return false;
    }

    rmj_vertex* verts = (rmj_vertex*)rmj_calloc(RMJ_MEM_RENDER, v_cnt, sizeof(rmj_vertex));
    u32* idxs = (u32*)rmj_alloc(RMJ_MEM_RENDER, sizeof(u32) * i_cnt);
    if (!verts || !idxs) {
        rmj_free(RMJ_MEM_RENDER, verts); rmj_free(RMJ_MEM_RENDER, idxs);
        rmj_free(RMJ_MEM_RENDER, ext_bin); rmj_free(RMJ_MEM_RENDER, file_buf);
        return false;
    }

    for (u32 i = 0; i < v_cnt; ++i) {
        const u8* pp = gltf_elem_ptr(bin_ptr, bin_len, &ap, &bp, i, NULL);
        if (!pp) {
            rmj_free(RMJ_MEM_RENDER, verts); rmj_free(RMJ_MEM_RENDER, idxs);
            rmj_free(RMJ_MEM_RENDER, ext_bin); rmj_free(RMJ_MEM_RENDER, file_buf);
            return false;
        }
        memcpy(&verts[i].pos, pp, 12);
        verts[i].color = rmj_v4(1.0f, 1.0f, 1.0f, 1.0f);
        verts[i].normal = rmj_v3(0.0f, 1.0f, 0.0f);

        if (has_nrm) {
            const u8* pn = gltf_elem_ptr(bin_ptr, bin_len, &an, &bn, i, NULL);
            if (pn) { memcpy(&verts[i].normal, pn, 12); verts[i].normal = rmj_v3_norm(verts[i].normal); }
        }
        if (has_uv) {
            const u8* pu = gltf_elem_ptr(bin_ptr, bin_len, &au, &bu, i, NULL);
            if (pu) memcpy(&verts[i].uv, pu, 8);
        }
        if (has_col) {
            const u8* pc = gltf_elem_ptr(bin_ptr, bin_len, &ac, &bc, i, NULL);
            if (pc) {
                u32 csz = gltf_comp_size(ac.component_type);
                verts[i].color.x = read_norm_comp(pc + 0 * csz, ac.component_type);
                verts[i].color.y = read_norm_comp(pc + 1 * csz, ac.component_type);
                verts[i].color.z = read_norm_comp(pc + 2 * csz, ac.component_type);
                verts[i].color.w = (ac.num_comps >= 4) ? read_norm_comp(pc + 3 * csz, ac.component_type) : 1.0f;
            }
        }
        if (has_jnt) {
            const u8* pj = gltf_elem_ptr(bin_ptr, bin_len, &aj, &bj, i, NULL);
            if (pj) {
                for (u32 k = 0; k < 4; ++k) {
                    u32 jv = (aj.component_type == 5123) ? gltf_le16(pj + k * 2) : (u32)pj[k];
                    verts[i].joints[k] = (u8)RMJ_MIN(jv, 255U);
                }
            }
        }
        if (has_wgt) {
            const u8* pw = gltf_elem_ptr(bin_ptr, bin_len, &aw, &bw, i, NULL);
            if (pw) {
                u32 wsz = gltf_comp_size(aw.component_type);
                verts[i].weights.x = read_norm_comp(pw + 0 * wsz, aw.component_type);
                verts[i].weights.y = read_norm_comp(pw + 1 * wsz, aw.component_type);
                verts[i].weights.z = read_norm_comp(pw + 2 * wsz, aw.component_type);
                verts[i].weights.w = read_norm_comp(pw + 3 * wsz, aw.component_type);
            }
        }
    }

    if (has_idx) {
        for (u32 i = 0; i < i_cnt; ++i) {
            const u8* pi = gltf_elem_ptr(bin_ptr, bin_len, &ai, &bi, i, NULL);
            if (!pi) {
                rmj_free(RMJ_MEM_RENDER, verts); rmj_free(RMJ_MEM_RENDER, idxs);
                rmj_free(RMJ_MEM_RENDER, ext_bin); rmj_free(RMJ_MEM_RENDER, file_buf);
                return false;
            }
            u32 idx_val = 0;
            if (ai.component_type == 5121) idx_val = pi[0];
            else if (ai.component_type == 5123) idx_val = gltf_le16(pi);
            else if (ai.component_type == 5125) idx_val = gltf_le32(pi);
            idxs[i] = RMJ_MIN(idx_val, v_cnt - 1U);
        }
    } else {
        for (u32 i = 0; i < i_cnt; ++i) idxs[i] = i;
    }

    rmj_free(RMJ_MEM_RENDER, ext_bin);
    rmj_free(RMJ_MEM_RENDER, file_buf);

    if (!has_nrm) recompute_missing_normals(verts, v_cnt, idxs, i_cnt);

    out_mesh->vertices = verts;
    out_mesh->vertex_count = v_cnt;
    out_mesh->indices = idxs;
    out_mesh->index_count = i_cnt;
    extract_basename(filepath, out_mesh->name, sizeof(out_mesh->name));
    snprintf(out_mesh->source_path, sizeof(out_mesh->source_path), "%s", filepath);
    rmj_mesh_recompute_bounds(out_mesh);
    return true;
}

static bool str_ends_ci(const char* path, const char* ext) {
    size_t pl = strlen(path), el = strlen(ext);
    if (pl < el) return false;
    const char* t = path + pl - el;
    for (size_t i = 0; i < el; ++i) {
        if (tolower((unsigned char)t[i]) != tolower((unsigned char)ext[i])) return false;
    }
    return true;
}

bool rmj_mesh_load_file(const char* filepath, rmj_mesh_asset* out_mesh) {
    if (!filepath || !out_mesh) return false;
    if (str_ends_ci(filepath, ".obj")) return rmj_mesh_load_obj(filepath, out_mesh);
    if (str_ends_ci(filepath, ".glb") || str_ends_ci(filepath, ".gltf")) {
        return rmj_mesh_load_gltf(filepath, out_mesh);
    }
    if (rmj_mesh_load_gltf(filepath, out_mesh)) return true;
    return rmj_mesh_load_obj(filepath, out_mesh);
}

/* ============================================================================
 * Post-Transform Vertex Cache FIFO Optimizer + Spatial LOD Decimator
 * ============================================================================ */

void rmj_mesh_optimize_vertex_cache(rmj_mesh_asset* mesh) {
    if (!mesh || !mesh->vertices || !mesh->indices || mesh->vertex_count == 0 || mesh->index_count < 3) {
        return;
    }
    u32 tri_cnt = mesh->index_count / 3U;
    u8* emitted = (u8*)rmj_calloc(RMJ_MEM_RENDER, tri_cnt, 1);
    u32* opt_idx = (u32*)rmj_alloc(RMJ_MEM_RENDER, sizeof(u32) * mesh->index_count);
    u32* remap   = (u32*)rmj_alloc(RMJ_MEM_RENDER, sizeof(u32) * mesh->vertex_count);
    rmj_vertex* opt_v = (rmj_vertex*)rmj_alloc(RMJ_MEM_RENDER, sizeof(rmj_vertex) * mesh->vertex_count);
    if (!emitted || !opt_idx || !remap || !opt_v) {
        rmj_free(RMJ_MEM_RENDER, emitted); rmj_free(RMJ_MEM_RENDER, opt_idx);
        rmj_free(RMJ_MEM_RENDER, remap);   rmj_free(RMJ_MEM_RENDER, opt_v);
        return;
    }

    /* 32-entry FIFO cache greedy score */
    u32 fifo[32];
    for (u32 i = 0; i < 32; ++i) fifo[i] = UINT32_MAX;
    u32 fifo_cursor = 0;

    for (u32 step = 0; step < tri_cnt; ++step) {
        u32 best_t = UINT32_MAX;
        i32 best_hits = -1;
        for (u32 t = 0; t < tri_cnt; ++t) {
            if (emitted[t]) continue;
            i32 hits = 0;
            for (u32 c = 0; c < 3; ++c) {
                u32 vi = mesh->indices[t * 3 + c];
                for (u32 f = 0; f < 32; ++f) {
                    if (fifo[f] == vi) { hits++; break; }
                }
            }
            if (hits > best_hits) {
                best_hits = hits;
                best_t = t;
                if (hits == 3) break;
            }
        }
        if (best_t == UINT32_MAX) break;
        emitted[best_t] = 1;
        for (u32 c = 0; c < 3; ++c) {
            u32 vi = mesh->indices[best_t * 3 + c];
            opt_idx[step * 3 + c] = vi;
            bool in_fifo = false;
            for (u32 f = 0; f < 32; ++f) {
                if (fifo[f] == vi) { in_fifo = true; break; }
            }
            if (!in_fifo) {
                fifo[fifo_cursor] = vi;
                fifo_cursor = (fifo_cursor + 1U) & 31U;
            }
        }
    }

    /* Compact vertex buffer in first-use order */
    memset(remap, 0xFF, sizeof(u32) * mesh->vertex_count);
    u32 next_v = 0;
    for (u32 i = 0; i < tri_cnt * 3U; ++i) {
        u32 old_v = opt_idx[i];
        if (old_v >= mesh->vertex_count) continue;
        if (remap[old_v] == UINT32_MAX) {
            remap[old_v] = next_v;
            opt_v[next_v++] = mesh->vertices[old_v];
        }
        mesh->indices[i] = remap[old_v];
    }
    if (next_v > 0) {
        memcpy(mesh->vertices, opt_v, sizeof(rmj_vertex) * next_v);
        mesh->vertex_count = next_v;
    }

    rmj_free(RMJ_MEM_RENDER, emitted);
    rmj_free(RMJ_MEM_RENDER, opt_idx);
    rmj_free(RMJ_MEM_RENDER, remap);
    rmj_free(RMJ_MEM_RENDER, opt_v);
}

bool rmj_mesh_generate_lod(const rmj_mesh_asset* src, f32 target_ratio, rmj_mesh_asset* out_lod) {
    if (!src || !out_lod || !src->vertices || !src->indices || src->vertex_count == 0 || src->index_count < 3) {
        return false;
    }
    memset(out_lod, 0, sizeof(*out_lod));
    f32 ratio = RMJ_CLAMP(target_ratio, 0.15f, 0.90f);
    u32 grid_dim = (u32)RMJ_CLAMP((i32)roundf(cbrtf((f32)src->vertex_count * ratio)), 4, 96);

    rmj_vec3 bmin = src->bounds.min;
    rmj_vec3 bsize = rmj_v3_sub(src->bounds.max, src->bounds.min);
    f32 max_ext = RMJ_MAX(RMJ_MAX(bsize.x, bsize.y), RMJ_MAX(bsize.z, 1e-3f));

    u32 cell_cap = 2048;
    while (cell_cap < src->vertex_count * 2U) cell_cap *= 2U;
    u32* hash_slots = (u32*)rmj_alloc(RMJ_MEM_RENDER, sizeof(u32) * cell_cap);
    u64* cell_keys  = (u64*)rmj_alloc(RMJ_MEM_RENDER, sizeof(u64) * src->vertex_count);
    rmj_vertex* lod_v = (rmj_vertex*)rmj_calloc(RMJ_MEM_RENDER, src->vertex_count, sizeof(rmj_vertex));
    u32* counts = (u32*)rmj_calloc(RMJ_MEM_RENDER, src->vertex_count, sizeof(u32));
    u32* remap  = (u32*)rmj_alloc(RMJ_MEM_RENDER, sizeof(u32) * src->vertex_count);
    u32* lod_i  = (u32*)rmj_alloc(RMJ_MEM_RENDER, sizeof(u32) * src->index_count);
    if (!hash_slots || !cell_keys || !lod_v || !counts || !remap || !lod_i) {
        rmj_free(RMJ_MEM_RENDER, hash_slots); rmj_free(RMJ_MEM_RENDER, cell_keys);
        rmj_free(RMJ_MEM_RENDER, lod_v);      rmj_free(RMJ_MEM_RENDER, counts);
        rmj_free(RMJ_MEM_RENDER, remap);      rmj_free(RMJ_MEM_RENDER, lod_i);
        return false;
    }
    memset(hash_slots, 0xFF, sizeof(u32) * cell_cap);

    u32 out_vcnt = 0;
    f32 inv_step = (f32)grid_dim / max_ext;
    for (u32 i = 0; i < src->vertex_count; ++i) {
        rmj_vec3 p = src->vertices[i].pos;
        u32 gx = (u32)RMJ_CLAMP((i32)floorf((p.x - bmin.x) * inv_step), 0, (i32)grid_dim - 1);
        u32 gy = (u32)RMJ_CLAMP((i32)floorf((p.y - bmin.y) * inv_step), 0, (i32)grid_dim - 1);
        u32 gz = (u32)RMJ_CLAMP((i32)floorf((p.z - bmin.z) * inv_step), 0, (i32)grid_dim - 1);
        u64 key = ((u64)gx << 40) | ((u64)gy << 20) | (u64)gz;
        u32 h = (u32)((key ^ (key >> 23)) * 2654435761ULL) & (cell_cap - 1U);

        u32 slot_v = UINT32_MAX;
        for (u32 pr = 0; pr < cell_cap; ++pr) {
            u32 s = (h + pr) & (cell_cap - 1U);
            u32 cand = hash_slots[s];
            if (cand == UINT32_MAX) {
                slot_v = out_vcnt++;
                cell_keys[slot_v] = key;
                hash_slots[s] = slot_v;
                lod_v[slot_v] = src->vertices[i];
                counts[slot_v] = 1;
                break;
            }
            if (cell_keys[cand] == key) {
                slot_v = cand;
                lod_v[slot_v].pos = rmj_v3_add(lod_v[slot_v].pos, p);
                lod_v[slot_v].normal = rmj_v3_add(lod_v[slot_v].normal, src->vertices[i].normal);
                lod_v[slot_v].uv.x += src->vertices[i].uv.x;
                lod_v[slot_v].uv.y += src->vertices[i].uv.y;
                counts[slot_v]++;
                break;
            }
        }
        remap[i] = slot_v;
    }

    for (u32 i = 0; i < out_vcnt; ++i) {
        if (counts[i] > 1U) {
            f32 inv_c = 1.0f / (f32)counts[i];
            lod_v[i].pos = rmj_v3_scale(lod_v[i].pos, inv_c);
            lod_v[i].normal = rmj_v3_norm(lod_v[i].normal);
            lod_v[i].uv.x *= inv_c;
            lod_v[i].uv.y *= inv_c;
        }
    }

    u32 out_icnt = 0;
    for (u32 k = 0; k + 2 < src->index_count; k += 3) {
        u32 i0 = src->indices[k + 0], i1 = src->indices[k + 1], i2 = src->indices[k + 2];
        if (i0 >= src->vertex_count || i1 >= src->vertex_count || i2 >= src->vertex_count) continue;
        u32 a = remap[i0], b = remap[i1], c = remap[i2];
        if (a == b || b == c || a == c || a >= out_vcnt || b >= out_vcnt || c >= out_vcnt) continue;
        lod_i[out_icnt++] = a;
        lod_i[out_icnt++] = b;
        lod_i[out_icnt++] = c;
    }

    rmj_free(RMJ_MEM_RENDER, hash_slots);
    rmj_free(RMJ_MEM_RENDER, cell_keys);
    rmj_free(RMJ_MEM_RENDER, counts);
    rmj_free(RMJ_MEM_RENDER, remap);

    if (out_icnt < 3 || out_vcnt < 3) {
        rmj_free(RMJ_MEM_RENDER, lod_v);
        rmj_free(RMJ_MEM_RENDER, lod_i);
        return rmj_mesh_asset_clone(out_lod, src);
    }

    rmj_vertex* sv = (rmj_vertex*)rmj_realloc(RMJ_MEM_RENDER, lod_v, sizeof(rmj_vertex) * out_vcnt);
    u32* si = (u32*)rmj_realloc(RMJ_MEM_RENDER, lod_i, sizeof(u32) * out_icnt);
    out_lod->vertices = sv ? sv : lod_v;
    out_lod->vertex_count = out_vcnt;
    out_lod->indices = si ? si : lod_i;
    out_lod->index_count = out_icnt;
    snprintf(out_lod->name, sizeof(out_lod->name), "%.59s_LOD", src->name);
    rmj_mesh_recompute_bounds(out_lod);
    rmj_mesh_optimize_vertex_cache(out_lod);
    return true;
}

/* ============================================================================
 * Parametric Procedural Mesh Generators (UV-mapped, Normals, FIFO Optimized)
 * ============================================================================ */

static bool alloc_mesh_arrays(u32 vcap, u32 icap, rmj_vertex** out_v, u32** out_i) {
    rmj_vertex* v = (rmj_vertex*)rmj_calloc(RMJ_MEM_RENDER, vcap, sizeof(rmj_vertex));
    u32* idx = (u32*)rmj_alloc(RMJ_MEM_RENDER, sizeof(u32) * icap);
    if (!v || !idx) {
        rmj_free(RMJ_MEM_RENDER, v);
        rmj_free(RMJ_MEM_RENDER, idx);
        return false;
    }
    *out_v = v;
    *out_i = idx;
    return true;
}

static void push_quad_indices(u32* idxs, u32* io_i, u32 a, u32 b, u32 c, u32 d) {
    idxs[(*io_i)++] = a; idxs[(*io_i)++] = b; idxs[(*io_i)++] = c;
    idxs[(*io_i)++] = a; idxs[(*io_i)++] = c; idxs[(*io_i)++] = d;
}

static void append_box_part(
    rmj_vertex* verts, u32* io_v,
    u32* idxs, u32* io_i,
    rmj_vec3 box_min, rmj_vec3 box_max
) {
    static const rmj_vec3 nrms[6] = {
        { 0,  0,  1}, { 0,  0, -1},
        { 1,  0,  0}, {-1,  0,  0},
        { 0,  1,  0}, { 0, -1,  0}
    };
    rmj_vec3 ctr = rmj_v3_scale(rmj_v3_add(box_min, box_max), 0.5f);
    rmj_vec3 he  = rmj_v3_scale(rmj_v3_sub(box_max, box_min), 0.5f);
    static const rmj_vec3 tans[6] = {
        { 1, 0, 0}, {-1, 0, 0}, {0, 0,-1}, {0, 0, 1}, {1, 0, 0}, {1, 0, 0}
    };
    static const rmj_vec3 bits[6] = {
        { 0, 1, 0}, { 0, 1, 0}, {0, 1, 0}, {0, 1, 0}, {0, 0,-1}, {0, 0, 1}
    };
    static const rmj_vec2 uvs[4] = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
    for (u32 f = 0; f < 6U; ++f) {
        u32 base = *io_v;
        rmj_vec3 n = nrms[f];
        rmj_vec3 t = tans[f];
        rmj_vec3 b = bits[f];
        f32 sx[4] = {-1.0f, 1.0f, 1.0f, -1.0f};
        f32 sy[4] = {-1.0f, -1.0f, 1.0f, 1.0f};
        for (u32 k = 0; k < 4U; ++k) {
            rmj_vec3 dir = rmj_v3_add(n, rmj_v3_add(rmj_v3_scale(t, sx[k]), rmj_v3_scale(b, sy[k])));
            rmj_vec3 p = {ctr.x + dir.x * he.x, ctr.y + dir.y * he.y, ctr.z + dir.z * he.z};
            verts[(*io_v)++] = (rmj_vertex){
                .pos = p, .normal = n, .uv = uvs[k], .color = rmj_v4(1, 1, 1, 1)
            };
        }
        push_quad_indices(idxs, io_i, base + 0U, base + 1U, base + 2U, base + 3U);
    }
}

bool rmj_mesh_build_cylinder(f32 radius, f32 height, u32 segments, rmj_mesh_asset* out_mesh) {
    if (!out_mesh) return false;
    memset(out_mesh, 0, sizeof(*out_mesh));
    radius = RMJ_CLAMP(radius, 0.05f, 100.0f);
    height = RMJ_CLAMP(height, 0.05f, 100.0f);
    u32 seg = (u32)RMJ_CLAMP((i32)segments, 6, 64);
    f32 hh = height * 0.5f;

    u32 vcap = (seg + 1U) * 4U + 2U;
    u32 icap = seg * 12U;
    rmj_vertex* verts = NULL;
    u32* idxs = NULL;
    if (!alloc_mesh_arrays(vcap, icap, &verts, &idxs)) return false;

    u32 vc = 0, ic = 0;
    /* Side wall */
    for (u32 y = 0; y <= 1U; ++y) {
        f32 py = y ? hh : -hh;
        for (u32 i = 0; i <= seg; ++i) {
            f32 u = (f32)i / (f32)seg;
            f32 th = u * 2.0f * RMJ_PI;
            f32 cx = cosf(th), sz = sinf(th);
            verts[vc++] = (rmj_vertex){
                .pos = {cx * radius, py, sz * radius},
                .normal = {cx, 0.0f, sz},
                .uv = {u, (f32)y},
                .color = {1, 1, 1, 1}
            };
        }
    }
    for (u32 i = 0; i < seg; ++i) {
        u32 a = i, b = i + 1U, c = (seg + 1U) + i + 1U, d = (seg + 1U) + i;
        push_quad_indices(idxs, &ic, a, d, c, b);
    }

    /* Top & Bottom Caps */
    for (u32 cap = 0; cap < 2U; ++cap) {
        f32 ny = cap ? 1.0f : -1.0f;
        f32 py = ny * hh;
        u32 center_v = vc;
        verts[vc++] = (rmj_vertex){.pos = {0, py, 0}, .normal = {0, ny, 0}, .uv = {0.5f, 0.5f}, .color = {1,1,1,1}};
        u32 ring_v = vc;
        for (u32 i = 0; i <= seg; ++i) {
            f32 th = ((f32)i / (f32)seg) * 2.0f * RMJ_PI;
            f32 cx = cosf(th), sz = sinf(th);
            verts[vc++] = (rmj_vertex){
                .pos = {cx * radius, py, sz * radius},
                .normal = {0, ny, 0},
                .uv = {cx * 0.5f + 0.5f, sz * 0.5f + 0.5f},
                .color = {1, 1, 1, 1}
            };
        }
        for (u32 i = 0; i < seg; ++i) {
            if (cap == 1U) {
                idxs[ic++] = center_v; idxs[ic++] = ring_v + i + 1U; idxs[ic++] = ring_v + i;
            } else {
                idxs[ic++] = center_v; idxs[ic++] = ring_v + i; idxs[ic++] = ring_v + i + 1U;
            }
        }
    }

    out_mesh->vertices = verts;
    out_mesh->vertex_count = vc;
    out_mesh->indices = idxs;
    out_mesh->index_count = ic;
    snprintf(out_mesh->name, sizeof(out_mesh->name), "ProcCylinder");
    rmj_mesh_recompute_bounds(out_mesh);
    rmj_mesh_optimize_vertex_cache(out_mesh);
    return true;
}

bool rmj_mesh_build_cone(f32 radius, f32 height, u32 segments, rmj_mesh_asset* out_mesh) {
    if (!out_mesh) return false;
    memset(out_mesh, 0, sizeof(*out_mesh));
    radius = RMJ_CLAMP(radius, 0.05f, 100.0f);
    height = RMJ_CLAMP(height, 0.05f, 100.0f);
    u32 seg = (u32)RMJ_CLAMP((i32)segments, 6, 64);
    f32 hh = height * 0.5f;

    u32 vcap = (seg + 1U) * 3U + 1U;
    u32 icap = seg * 6U;
    rmj_vertex* verts = NULL;
    u32* idxs = NULL;
    if (!alloc_mesh_arrays(vcap, icap, &verts, &idxs)) return false;

    u32 vc = 0, ic = 0;
    f32 slope = radius / RMJ_MAX(0.05f, height);
    for (u32 i = 0; i <= seg; ++i) {
        f32 u = (f32)i / (f32)seg;
        f32 th = u * 2.0f * RMJ_PI;
        f32 cx = cosf(th), sz = sinf(th);
        rmj_vec3 n = rmj_v3_norm(rmj_v3(cx, slope, sz));
        verts[vc++] = (rmj_vertex){.pos = {cx * radius, -hh, sz * radius}, .normal = n, .uv = {u, 0.0f}, .color = {1,1,1,1}};
        verts[vc++] = (rmj_vertex){.pos = {0.0f, hh, 0.0f}, .normal = n, .uv = {u, 1.0f}, .color = {1,1,1,1}};
    }
    for (u32 i = 0; i < seg; ++i) {
        u32 a = i * 2U, b = a + 2U, apex = a + 1U;
        idxs[ic++] = a; idxs[ic++] = apex; idxs[ic++] = b;
    }

    u32 cbot = vc;
    verts[vc++] = (rmj_vertex){.pos = {0, -hh, 0}, .normal = {0, -1, 0}, .uv = {0.5f, 0.5f}, .color = {1,1,1,1}};
    u32 rbot = vc;
    for (u32 i = 0; i <= seg; ++i) {
        f32 th = ((f32)i / (f32)seg) * 2.0f * RMJ_PI;
        f32 cx = cosf(th), sz = sinf(th);
        verts[vc++] = (rmj_vertex){.pos = {cx * radius, -hh, sz * radius}, .normal = {0, -1, 0}, .uv = {cx*0.5f+0.5f, sz*0.5f+0.5f}, .color = {1,1,1,1}};
    }
    for (u32 i = 0; i < seg; ++i) {
        idxs[ic++] = cbot; idxs[ic++] = rbot + i; idxs[ic++] = rbot + i + 1U;
    }

    out_mesh->vertices = verts;
    out_mesh->vertex_count = vc;
    out_mesh->indices = idxs;
    out_mesh->index_count = ic;
    snprintf(out_mesh->name, sizeof(out_mesh->name), "ProcCone");
    rmj_mesh_recompute_bounds(out_mesh);
    rmj_mesh_optimize_vertex_cache(out_mesh);
    return true;
}

bool rmj_mesh_build_torus(f32 major_r, f32 minor_r, u32 major_seg, u32 minor_seg, rmj_mesh_asset* out_mesh) {
    if (!out_mesh) return false;
    memset(out_mesh, 0, sizeof(*out_mesh));
    major_r = RMJ_CLAMP(major_r, 0.1f, 50.0f);
    minor_r = RMJ_CLAMP(minor_r, 0.02f, major_r * 0.85f);
    u32 maj = (u32)RMJ_CLAMP((i32)major_seg, 8, 64);
    u32 mnr = (u32)RMJ_CLAMP((i32)minor_seg, 6, 48);

    u32 vcap = (maj + 1U) * (mnr + 1U);
    u32 icap = maj * mnr * 6U;
    rmj_vertex* verts = NULL;
    u32* idxs = NULL;
    if (!alloc_mesh_arrays(vcap, icap, &verts, &idxs)) return false;

    u32 vc = 0, ic = 0;
    for (u32 i = 0; i <= maj; ++i) {
        f32 u = (f32)i / (f32)maj;
        f32 phi = u * 2.0f * RMJ_PI;
        f32 cphi = cosf(phi), sphi = sinf(phi);
        for (u32 j = 0; j <= mnr; ++j) {
            f32 v = (f32)j / (f32)mnr;
            f32 th = v * 2.0f * RMJ_PI;
            f32 cth = cosf(th), sth = sinf(th);
            f32 ring = major_r + minor_r * cth;
            rmj_vec3 p = {ring * cphi, minor_r * sth, ring * sphi};
            rmj_vec3 n = rmj_v3_norm(rmj_v3(cth * cphi, sth, cth * sphi));
            verts[vc++] = (rmj_vertex){.pos = p, .normal = n, .uv = {u * 3.0f, v}, .color = {1,1,1,1}};
        }
    }
    for (u32 i = 0; i < maj; ++i) {
        for (u32 j = 0; j < mnr; ++j) {
            u32 a = i * (mnr + 1U) + j;
            u32 b = (i + 1U) * (mnr + 1U) + j;
            u32 c = (i + 1U) * (mnr + 1U) + j + 1U;
            u32 d = i * (mnr + 1U) + j + 1U;
            push_quad_indices(idxs, &ic, a, d, c, b);
        }
    }

    out_mesh->vertices = verts;
    out_mesh->vertex_count = vc;
    out_mesh->indices = idxs;
    out_mesh->index_count = ic;
    snprintf(out_mesh->name, sizeof(out_mesh->name), "ProcTorus");
    rmj_mesh_recompute_bounds(out_mesh);
    rmj_mesh_optimize_vertex_cache(out_mesh);
    return true;
}

bool rmj_mesh_build_stairs(f32 width, f32 height, f32 depth, u32 steps, rmj_mesh_asset* out_mesh) {
    if (!out_mesh) return false;
    memset(out_mesh, 0, sizeof(*out_mesh));
    width  = RMJ_CLAMP(width, 0.4f, 40.0f);
    height = RMJ_CLAMP(height, 0.2f, 40.0f);
    depth  = RMJ_CLAMP(depth, 0.4f, 40.0f);
    u32 st = (u32)RMJ_CLAMP((i32)steps, 2, 32);

    u32 vcap = st * 24U;
    u32 icap = st * 36U;
    rmj_vertex* verts = NULL;
    u32* idxs = NULL;
    if (!alloc_mesh_arrays(vcap, icap, &verts, &idxs)) return false;

    u32 vc = 0, ic = 0;
    f32 hw = width * 0.5f;
    f32 hd = depth * 0.5f;
    f32 step_h = height / (f32)st;
    f32 step_d = depth / (f32)st;
    for (u32 s = 0; s < st; ++s) {
        f32 y0 = (f32)s * step_h;
        f32 y1 = (f32)(s + 1U) * step_h;
        f32 z0 = hd - (f32)s * step_d;
        f32 z1 = z0 - step_d;
        append_box_part(verts, &vc, idxs, &ic, rmj_v3(-hw, y0, z1), rmj_v3(hw, y1, z0));
    }

    out_mesh->vertices = verts;
    out_mesh->vertex_count = vc;
    out_mesh->indices = idxs;
    out_mesh->index_count = ic;
    snprintf(out_mesh->name, sizeof(out_mesh->name), "ProcStairs");
    rmj_mesh_recompute_bounds(out_mesh);
    rmj_mesh_optimize_vertex_cache(out_mesh);
    return true;
}

bool rmj_mesh_build_arch(f32 width, f32 height, f32 thickness, u32 segments, rmj_mesh_asset* out_mesh) {
    if (!out_mesh) return false;
    memset(out_mesh, 0, sizeof(*out_mesh));
    width     = RMJ_CLAMP(width, 1.0f, 50.0f);
    height    = RMJ_CLAMP(height, 1.0f, 50.0f);
    thickness = RMJ_CLAMP(thickness, 0.15f, width * 0.4f);
    u32 seg = (u32)RMJ_CLAMP((i32)segments, 6, 32);

    /* 2 pillar jambs + seg radial arch voussoir segments */
    u32 box_cnt = 2U + seg;
    u32 vcap = box_cnt * 24U;
    u32 icap = box_cnt * 36U;
    rmj_vertex* verts = NULL;
    u32* idxs = NULL;
    if (!alloc_mesh_arrays(vcap, icap, &verts, &idxs)) return false;

    u32 vc = 0, ic = 0;
    f32 hw = width * 0.5f;
    f32 ht = thickness * 0.5f;
    f32 jamb_w = RMJ_CLAMP(thickness, 0.15f, hw * 0.45f);
    f32 inner_r = RMJ_MAX(0.25f, hw - jamb_w);
    f32 spring_y = RMJ_MAX(0.25f, height - hw);

    /* Left & Right Jamb Pillars */
    append_box_part(verts, &vc, idxs, &ic, rmj_v3(-hw, 0.0f, -ht), rmj_v3(-inner_r, spring_y, ht));
    append_box_part(verts, &vc, idxs, &ic, rmj_v3(inner_r, 0.0f, -ht), rmj_v3(hw, spring_y, ht));

    /* Radial Arch Crown Segments from 0..PI */
    for (u32 s = 0; s < seg; ++s) {
        f32 a0 = ((f32)s / (f32)seg) * RMJ_PI;
        f32 a1 = ((f32)(s + 1U) / (f32)seg) * RMJ_PI;
        rmj_vec3 p_in0  = {cosf(a0) * inner_r, spring_y + sinf(a0) * inner_r, 0.0f};
        rmj_vec3 p_in1  = {cosf(a1) * inner_r, spring_y + sinf(a1) * inner_r, 0.0f};
        rmj_vec3 p_out0 = {cosf(a0) * hw,      spring_y + sinf(a0) * hw,      0.0f};
        rmj_vec3 p_out1 = {cosf(a1) * hw,      spring_y + sinf(a1) * hw,      0.0f};

        rmj_vec3 c[8] = {
            {p_in0.x,  p_in0.y,  -ht}, {p_out0.x, p_out0.y, -ht},
            {p_out1.x, p_out1.y, -ht}, {p_in1.x,  p_in1.y,  -ht},
            {p_in0.x,  p_in0.y,   ht}, {p_out0.x, p_out0.y,  ht},
            {p_out1.x, p_out1.y,  ht}, {p_in1.x,  p_in1.y,   ht}
        };
        static const int qf[6][4] = {
            {4,5,6,7}, {1,0,3,2}, {1,2,6,5}, {3,0,4,7}, {0,1,5,4}, {2,3,7,6}
        };
        for (int f = 0; f < 6; ++f) {
            u32 base = vc;
            rmj_vec3 v0 = c[qf[f][0]], v1 = c[qf[f][1]], v2 = c[qf[f][2]], v3 = c[qf[f][3]];
            rmj_vec3 n = rmj_v3_norm(rmj_v3_cross(rmj_v3_sub(v1, v0), rmj_v3_sub(v2, v0)));
            verts[vc++] = (rmj_vertex){.pos = v0, .normal = n, .uv = {0, 0}, .color = {1,1,1,1}};
            verts[vc++] = (rmj_vertex){.pos = v1, .normal = n, .uv = {1, 0}, .color = {1,1,1,1}};
            verts[vc++] = (rmj_vertex){.pos = v2, .normal = n, .uv = {1, 1}, .color = {1,1,1,1}};
            verts[vc++] = (rmj_vertex){.pos = v3, .normal = n, .uv = {0, 1}, .color = {1,1,1,1}};
            push_quad_indices(idxs, &ic, base + 0U, base + 1U, base + 2U, base + 3U);
        }
    }

    out_mesh->vertices = verts;
    out_mesh->vertex_count = vc;
    out_mesh->indices = idxs;
    out_mesh->index_count = ic;
    snprintf(out_mesh->name, sizeof(out_mesh->name), "ProcArch");
    rmj_mesh_recompute_bounds(out_mesh);
    rmj_mesh_optimize_vertex_cache(out_mesh);
    return true;
}

/* ============================================================================
 * Articulated 7-Bone MetaHuman / Stylized Digital Human Generator
 * Bind pose bone origins aligned with npc.c:
 *   0:Pelvis(0,0,0), 1:Spine(0,0.38,0), 2:Head(0,0.80,0),
 *   3:ArmL(-0.36,0.35,0), 4:ArmR(+0.36,0.35,0), 5:LegL(-0.16,-0.45,0), 6:LegR(+0.16,-0.45,0)
 * ============================================================================ */

static void append_limb_segment(
    rmj_vertex* verts, u32* io_v,
    u32* idxs, u32* io_i,
    rmj_vec3 center, f32 rx, f32 ry, f32 rz,
    u8 primary_bone, u8 secondary_bone, f32 blend_alpha,
    rmj_vec4 tint
) {
    const int stacks = 6;
    const int slices = 10;
    u32 base = *io_v;
    for (int y = 0; y <= stacks; ++y) {
        f32 v = (f32)y / (f32)stacks;
        f32 phi = v * RMJ_PI;
        f32 sy = cosf(phi);
        f32 sr = sinf(phi);
        f32 sec_w = blend_alpha * RMJ_CLAMP(1.0f - v * 1.8f, 0.0f, 1.0f);
        f32 pri_w = 1.0f - sec_w;
        for (int x = 0; x <= slices; ++x) {
            f32 u = (f32)x / (f32)slices;
            f32 th = u * 2.0f * RMJ_PI;
            rmj_vec3 dir = {sr * cosf(th), sy, sr * sinf(th)};
            rmj_vec3 p = {center.x + dir.x * rx, center.y + dir.y * ry, center.z + dir.z * rz};
            rmj_vertex vtx;
            memset(&vtx, 0, sizeof(vtx));
            vtx.pos = p;
            vtx.normal = rmj_v3_norm(rmj_v3(dir.x / rx, dir.y / ry, dir.z / rz));
            vtx.uv = (rmj_vec2){u, v};
            vtx.color = tint;
            vtx.joints[0] = primary_bone;
            vtx.joints[1] = secondary_bone;
            vtx.weights = rmj_v4(pri_w, sec_w, 0.0f, 0.0f);
            verts[(*io_v)++] = vtx;
        }
    }
    for (int y = 0; y < stacks; ++y) {
        for (int x = 0; x < slices; ++x) {
            u32 a = base + (u32)(y * (slices + 1) + x);
            u32 b = base + (u32)((y + 1) * (slices + 1) + x);
            u32 c = base + (u32)((y + 1) * (slices + 1) + x + 1);
            u32 d = base + (u32)(y * (slices + 1) + x + 1);
            idxs[(*io_i)++] = a; idxs[(*io_i)++] = d; idxs[(*io_i)++] = b;
            idxs[(*io_i)++] = d; idxs[(*io_i)++] = c; idxs[(*io_i)++] = b;
        }
    }
}

rmj_metahuman_dna rmj_metahuman_default_dna(void) {
    rmj_metahuman_dna d;
    memset(&d, 0, sizeof(d));
    d.height_scale = 1.0f;
    d.shoulder_width = 1.0f;
    d.torso_bulk = 1.0f;
    d.head_scale = 1.0f;
    d.limb_thickness = 1.0f;
    d.groom_style = 1U;
    d.skin_color    = rmj_v4(0.92f, 0.76f, 0.66f, 1.0f);
    d.jacket_color  = rmj_v4(0.24f, 0.34f, 0.48f, 1.0f);
    d.trouser_color = rmj_v4(0.18f, 0.21f, 0.26f, 1.0f);
    d.hair_color    = rmj_v4(0.16f, 0.13f, 0.11f, 1.0f);
    d.accent_color  = rmj_v4(0.32f, 0.70f, 0.96f, 1.0f);
    snprintf(d.name, sizeof(d.name), "MetaHuman_Hero");
    return d;
}

bool rmj_mesh_build_metahuman(const rmj_metahuman_dna* in_dna, rmj_mesh_asset* out_mesh) {
    if (!out_mesh) return false;
    memset(out_mesh, 0, sizeof(*out_mesh));
    rmj_metahuman_dna dna = in_dna ? *in_dna : rmj_metahuman_default_dna();

    const f32 hs = RMJ_CLAMP(dna.height_scale,   0.75f, 1.30f);
    const f32 sw = RMJ_CLAMP(dna.shoulder_width, 0.75f, 1.40f);
    const f32 tb = RMJ_CLAMP(dna.torso_bulk,     0.75f, 1.45f);
    const f32 hd = RMJ_CLAMP(dna.head_scale,     0.80f, 1.30f);
    const f32 lt = RMJ_CLAMP(dna.limb_thickness, 0.75f, 1.40f);

    /* 16 articulated anatomical segments across 7 bones */
    const u32 segs  = 16U;
    const u32 v_per = 7U * 11U;
    const u32 i_per = 6U * 10U * 6U;
    rmj_vertex* verts = NULL;
    u32* idxs = NULL;
    if (!alloc_mesh_arrays(segs * v_per, segs * i_per, &verts, &idxs)) return false;

    u32 vc = 0, ic = 0;
    f32 arm_x = 0.31f * sw;
    f32 hip_x = 0.14f * RMJ_CLAMP(0.85f + tb * 0.15f, 0.8f, 1.25f);

    /* 0: Pelvis + Belt Accent */
    append_limb_segment(verts, &vc, idxs, &ic, rmj_v3(0.00f, 0.00f * hs, 0.0f), 0.18f * tb, 0.15f * hs, 0.14f * tb, 0, 1, 0.20f, dna.trouser_color);
    append_limb_segment(verts, &vc, idxs, &ic, rmj_v3(0.00f, 0.12f * hs, 0.0f), 0.17f * tb, 0.06f * hs, 0.13f * tb, 0, 1, 0.45f, dna.accent_color);

    /* 1: Ribcage + Shoulders + Neck */
    append_limb_segment(verts, &vc, idxs, &ic, rmj_v3(0.00f, 0.39f * hs, 0.01f), 0.22f * sw, 0.24f * hs, 0.15f * tb, 1, 0, 0.30f, dna.jacket_color);
    append_limb_segment(verts, &vc, idxs, &ic, rmj_v3(0.00f, 0.62f * hs, 0.00f), 0.075f * lt, 0.09f * hs, 0.075f * lt, 2, 1, 0.45f, dna.skin_color);

    /* 2: Sculpted Cranium + Jaw + Groom/Visor */
    append_limb_segment(verts, &vc, idxs, &ic, rmj_v3(0.00f, 0.80f * hs, 0.01f), 0.125f * hd, 0.15f * hd, 0.135f * hd, 2, 1, 0.10f, dna.skin_color);
    if (dna.groom_style == 3U) {
        /* Tactical Visor + Helmet Dome */
        append_limb_segment(verts, &vc, idxs, &ic, rmj_v3(0.00f, 0.83f * hs, 0.00f), 0.145f * hd, 0.145f * hd, 0.155f * hd, 2, 1, 0.05f, dna.hair_color);
        append_limb_segment(verts, &vc, idxs, &ic, rmj_v3(0.00f, 0.80f * hs, 0.09f * hd), 0.115f * hd, 0.045f * hd, 0.08f * hd, 2, 1, 0.0f, dna.accent_color);
    } else if (dna.groom_style == 2U) {
        /* Sculpted Crest Hair */
        append_limb_segment(verts, &vc, idxs, &ic, rmj_v3(0.00f, 0.94f * hs, 0.01f), 0.055f * hd, 0.095f * hd, 0.155f * hd, 2, 1, 0.0f, dna.hair_color);
        append_limb_segment(verts, &vc, idxs, &ic, rmj_v3(0.00f, 0.86f * hs, -0.02f), 0.125f * hd, 0.10f * hd, 0.13f * hd, 2, 1, 0.05f, dna.hair_color);
    } else if (dna.groom_style == 1U) {
        /* Swept Studio Hair */
        append_limb_segment(verts, &vc, idxs, &ic, rmj_v3(0.00f, 0.88f * hs, -0.01f), 0.138f * hd, 0.11f * hd, 0.152f * hd, 2, 1, 0.05f, dna.hair_color);
        append_limb_segment(verts, &vc, idxs, &ic, rmj_v3(0.00f, 0.79f * hs, 0.12f * hd), 0.085f * hd, 0.032f * hd, 0.04f * hd, 2, 1, 0.0f, dna.accent_color);
    } else {
        /* Short Crop Hair */
        append_limb_segment(verts, &vc, idxs, &ic, rmj_v3(0.00f, 0.87f * hs, -0.01f), 0.132f * hd, 0.09f * hd, 0.14f * hd, 2, 1, 0.05f, dna.hair_color);
        append_limb_segment(verts, &vc, idxs, &ic, rmj_v3(0.00f, 0.79f * hs, 0.12f * hd), 0.08f * hd, 0.028f * hd, 0.035f * hd, 2, 1, 0.0f, dna.accent_color);
    }

    /* 3 & 4: Arms (Upper Arm Jacket + Forearm + Hand) */
    append_limb_segment(verts, &vc, idxs, &ic, rmj_v3(-arm_x, 0.45f * hs, 0.0f), 0.082f * lt, 0.15f * hs, 0.082f * lt, 3, 1, 0.30f, dna.jacket_color);
    append_limb_segment(verts, &vc, idxs, &ic, rmj_v3(-arm_x - 0.02f, 0.21f * hs, 0.03f), 0.064f * lt, 0.14f * hs, 0.064f * lt, 3, 1, 0.10f, dna.skin_color);
    append_limb_segment(verts, &vc, idxs, &ic, rmj_v3( arm_x, 0.45f * hs, 0.0f), 0.082f * lt, 0.15f * hs, 0.082f * lt, 4, 1, 0.30f, dna.jacket_color);
    append_limb_segment(verts, &vc, idxs, &ic, rmj_v3( arm_x + 0.02f, 0.21f * hs, 0.03f), 0.064f * lt, 0.14f * hs, 0.064f * lt, 4, 1, 0.10f, dna.skin_color);

    /* 5 & 6: Legs (Thighs + Boots) */
    append_limb_segment(verts, &vc, idxs, &ic, rmj_v3(-hip_x, -0.26f * hs, 0.0f), 0.095f * lt, 0.20f * hs, 0.095f * lt, 5, 0, 0.28f, dna.trouser_color);
    append_limb_segment(verts, &vc, idxs, &ic, rmj_v3(-hip_x, -0.62f * hs, 0.02f), 0.078f * lt, 0.18f * hs, 0.105f * lt, 5, 0, 0.08f, dna.accent_color);
    append_limb_segment(verts, &vc, idxs, &ic, rmj_v3( hip_x, -0.26f * hs, 0.0f), 0.095f * lt, 0.20f * hs, 0.095f * lt, 6, 0, 0.28f, dna.trouser_color);
    append_limb_segment(verts, &vc, idxs, &ic, rmj_v3( hip_x, -0.62f * hs, 0.02f), 0.078f * lt, 0.18f * hs, 0.105f * lt, 6, 0, 0.08f, dna.accent_color);

    out_mesh->vertices = verts;
    out_mesh->vertex_count = vc;
    out_mesh->indices = idxs;
    out_mesh->index_count = ic;
    snprintf(out_mesh->name, sizeof(out_mesh->name), "%s", dna.name[0] ? dna.name : "SkinnedBiped");
    rmj_mesh_recompute_bounds(out_mesh);
    rmj_mesh_optimize_vertex_cache(out_mesh);
    return true;
}

bool rmj_mesh_build_skinned_biped(rmj_mesh_asset* out_mesh) {
    rmj_metahuman_dna def = rmj_metahuman_default_dna();
    snprintf(def.name, sizeof(def.name), "SkinnedBiped");
    return rmj_mesh_build_metahuman(&def, out_mesh);
}

static void append_colored_box(
    rmj_vertex* verts, u32* io_v,
    u32* idxs, u32* io_i,
    rmj_vec3 box_min, rmj_vec3 box_max,
    rmj_vec4 color
) {
    u32 v_start = *io_v;
    append_box_part(verts, io_v, idxs, io_i, box_min, box_max);
    for (u32 v = v_start; v < *io_v; ++v) verts[v].color = color;
}

static void finalize_custom_mesh(rmj_mesh_asset* out_mesh, const char* name, rmj_vertex* verts, u32 vc, u32* idxs, u32 ic) {
    rmj_vertex* sv = (rmj_vertex*)rmj_realloc(RMJ_MEM_RENDER, verts, sizeof(rmj_vertex) * vc);
    u32* si = (u32*)rmj_realloc(RMJ_MEM_RENDER, idxs, sizeof(u32) * ic);
    out_mesh->vertices = sv ? sv : verts;
    out_mesh->vertex_count = vc;
    out_mesh->indices = si ? si : idxs;
    out_mesh->index_count = ic;
    snprintf(out_mesh->name, sizeof(out_mesh->name), "%s", name);
    rmj_mesh_recompute_bounds(out_mesh);
    rmj_mesh_optimize_vertex_cache(out_mesh);
}

bool rmj_mesh_build_car_body(bool truck_mode, rmj_mesh_asset* out_mesh) {
    if (!out_mesh) return false;
    memset(out_mesh, 0, sizeof(*out_mesh));
    rmj_vertex* verts = NULL;
    u32* idxs = NULL;
    if (!alloc_mesh_arrays(384, 576, &verts, &idxs)) return false;

    u32 vc = 0, ic = 0;
    rmj_vec4 bodyCol = truck_mode ? rmj_v4(0.18f, 0.42f, 0.68f, 1.0f) : rmj_v4(0.86f, 0.16f, 0.18f, 1.0f);
    rmj_vec4 trimCol = rmj_v4(0.10f, 0.11f, 0.13f, 1.0f);
    rmj_vec4 glassCol = rmj_v4(0.24f, 0.36f, 0.48f, 1.0f);
    rmj_vec4 headCol = rmj_v4(1.0f, 0.96f, 0.80f, 1.0f);
    rmj_vec4 tailCol = rmj_v4(1.0f, 0.14f, 0.12f, 1.0f);

    if (truck_mode) {
        /* 4x4 Lifted Truck Chassis, Cab, Bed, Bullbar & Lights (forward = -Z) */
        append_colored_box(verts, &vc, idxs, &ic, rmj_v3(-0.98f, -0.18f, -2.35f), rmj_v3(0.98f,  0.42f,  2.35f), bodyCol);
        append_colored_box(verts, &vc, idxs, &ic, rmj_v3(-0.90f,  0.42f, -1.10f), rmj_v3(0.90f,  1.15f,  0.45f), bodyCol);
        append_colored_box(verts, &vc, idxs, &ic, rmj_v3(-0.84f,  0.48f, -1.12f), rmj_v3(0.84f,  1.06f, -0.60f), glassCol);
        append_colored_box(verts, &vc, idxs, &ic, rmj_v3(-0.86f,  0.42f,  0.50f), rmj_v3(0.86f,  0.52f,  2.25f), trimCol);
        append_colored_box(verts, &vc, idxs, &ic, rmj_v3(-1.02f, -0.26f, -2.44f), rmj_v3(1.02f, -0.05f, -2.26f), trimCol);
        append_colored_box(verts, &vc, idxs, &ic, rmj_v3(-1.02f, -0.26f,  2.26f), rmj_v3(1.02f, -0.05f,  2.44f), trimCol);
    } else {
        /* Sleek Sports Coupe: Low Splitter, Sculpted Hull, Teardrop Canopy, Wing Spoiler */
        append_colored_box(verts, &vc, idxs, &ic, rmj_v3(-0.96f, -0.22f, -2.28f), rmj_v3(0.96f, -0.06f,  2.24f), trimCol);
        append_colored_box(verts, &vc, idxs, &ic, rmj_v3(-0.94f, -0.06f, -2.22f), rmj_v3(0.94f,  0.34f,  2.18f), bodyCol);
        append_colored_box(verts, &vc, idxs, &ic, rmj_v3(-0.82f,  0.34f, -0.82f), rmj_v3(0.82f,  0.80f,  0.95f), glassCol);
        append_colored_box(verts, &vc, idxs, &ic, rmj_v3(-0.76f,  0.76f, -0.45f), rmj_v3(0.76f,  0.84f,  0.65f), bodyCol);
        /* Rear GT Wing + Pylons */
        append_colored_box(verts, &vc, idxs, &ic, rmj_v3(-0.92f,  0.54f,  1.88f), rmj_v3(0.92f,  0.62f,  2.20f), trimCol);
        append_colored_box(verts, &vc, idxs, &ic, rmj_v3(-0.48f,  0.34f,  1.95f), rmj_v3(-0.40f, 0.54f,  2.10f), trimCol);
        append_colored_box(verts, &vc, idxs, &ic, rmj_v3( 0.40f,  0.34f,  1.95f), rmj_v3( 0.48f, 0.54f,  2.10f), trimCol);
    }
    /* Headlights (-Z) & Taillights (+Z) */
    append_colored_box(verts, &vc, idxs, &ic, rmj_v3(-0.84f, 0.06f, -2.25f), rmj_v3(-0.50f, 0.22f, -2.19f), headCol);
    append_colored_box(verts, &vc, idxs, &ic, rmj_v3( 0.50f, 0.06f, -2.25f), rmj_v3( 0.84f, 0.22f, -2.19f), headCol);
    append_colored_box(verts, &vc, idxs, &ic, rmj_v3(-0.84f, 0.12f,  2.18f), rmj_v3(-0.44f, 0.26f,  2.24f), tailCol);
    append_colored_box(verts, &vc, idxs, &ic, rmj_v3( 0.44f, 0.12f,  2.18f), rmj_v3( 0.84f, 0.26f,  2.24f), tailCol);

    finalize_custom_mesh(out_mesh, truck_mode ? "SM_OffroadTruck" : "SM_SportsCar", verts, vc, idxs, ic);
    return true;
}

bool rmj_mesh_build_wheel(f32 radius, f32 width, rmj_mesh_asset* out_mesh) {
    if (!out_mesh) return false;
    memset(out_mesh, 0, sizeof(*out_mesh));
    radius = RMJ_CLAMP(radius, 0.15f, 3.0f);
    width = RMJ_CLAMP(width, 0.10f, 2.0f);
    const u32 seg = 20U;
    rmj_vertex* verts = NULL;
    u32* idxs = NULL;
    if (!alloc_mesh_arrays((seg + 1U) * 6U + 4U, seg * 18U, &verts, &idxs)) return false;

    u32 vc = 0, ic = 0;
    f32 hw = width * 0.5f;
    rmj_vec4 tireCol = rmj_v4(0.11f, 0.12f, 0.14f, 1.0f);
    rmj_vec4 rimCol  = rmj_v4(0.76f, 0.78f, 0.82f, 1.0f);

    /* Wheel rolls around local X axis (axle along X) */
    for (u32 s = 0; s <= 1U; ++s) {
        f32 px = s ? hw : -hw;
        for (u32 i = 0; i <= seg; ++i) {
            f32 u = (f32)i / (f32)seg;
            f32 th = u * 2.0f * RMJ_PI;
            f32 cy = cosf(th), cz = sinf(th);
            verts[vc++] = (rmj_vertex){
                .pos = {px, cy * radius, cz * radius},
                .normal = {0.0f, cy, cz},
                .uv = {u, (f32)s},
                .color = tireCol
            };
        }
    }
    for (u32 i = 0; i < seg; ++i) {
        u32 a = i, b = i + 1U, c = (seg + 1U) + i + 1U, d = (seg + 1U) + i;
        push_quad_indices(idxs, &ic, a, b, c, d);
    }
    for (u32 cap = 0; cap < 2U; ++cap) {
        f32 nx = cap ? 1.0f : -1.0f;
        f32 px = nx * hw;
        u32 ctr = vc;
        verts[vc++] = (rmj_vertex){.pos = {px, 0, 0}, .normal = {nx, 0, 0}, .uv = {0.5f, 0.5f}, .color = rimCol};
        u32 ring = vc;
        for (u32 i = 0; i <= seg; ++i) {
            f32 th = ((f32)i / (f32)seg) * 2.0f * RMJ_PI;
            f32 cy = cosf(th), cz = sinf(th);
            verts[vc++] = (rmj_vertex){
                .pos = {px, cy * radius, cz * radius},
                .normal = {nx, 0, 0},
                .uv = {0.5f + 0.5f * cy, 0.5f + 0.5f * cz},
                .color = (i % 2U == 0) ? rimCol : tireCol
            };
        }
        for (u32 i = 0; i < seg; ++i) {
            idxs[ic++] = ctr;
            idxs[ic++] = cap ? (ring + i) : (ring + i + 1U);
            idxs[ic++] = cap ? (ring + i + 1U) : (ring + i);
        }
    }
    finalize_custom_mesh(out_mesh, "SM_CarWheel", verts, vc, idxs, ic);
    return true;
}

static void append_tapered_ring(
    rmj_vertex* verts, u32* io_v,
    u32* idxs, u32* io_i,
    f32 y0, f32 y1, f32 r0, f32 r1, u32 seg, rmj_vec4 col
) {
    u32 base = *io_v;
    for (u32 y = 0; y <= 1U; ++y) {
        f32 py = y ? y1 : y0;
        f32 rr = y ? r1 : r0;
        for (u32 i = 0; i <= seg; ++i) {
            f32 u = (f32)i / (f32)seg;
            f32 th = u * 2.0f * RMJ_PI;
            f32 cx = cosf(th), cz = sinf(th);
            rmj_vec3 n = rmj_v3_norm(rmj_v3(cx, (r0 - r1) / RMJ_MAX(y1 - y0, 0.1f), cz));
            verts[(*io_v)++] = (rmj_vertex){
                .pos = {cx * rr, py, cz * rr},
                .normal = n,
                .uv = {u, (f32)y},
                .color = col
            };
        }
    }
    for (u32 i = 0; i < seg; ++i) {
        u32 a = base + i, b = base + i + 1U, c = base + (seg + 1U) + i + 1U, d = base + (seg + 1U) + i;
        push_quad_indices(idxs, io_i, a, d, c, b);
    }
    if (r1 <= 0.02f) return;
    /* Cap underside or top nicely */
    u32 ctr = *io_v;
    verts[(*io_v)++] = (rmj_vertex){.pos = {0.0f, y0, 0.0f}, .normal = {0, -1, 0}, .uv = {0.5f, 0.5f}, .color = col};
    u32 ring = *io_v;
    for (u32 i = 0; i <= seg; ++i) {
        f32 th = ((f32)i / (f32)seg) * 2.0f * RMJ_PI;
        verts[(*io_v)++] = (rmj_vertex){
            .pos = {cosf(th) * r0, y0, sinf(th) * r0}, .normal = {0, -1, 0}, .uv = {0.5f, 0.5f}, .color = col
        };
    }
    for (u32 i = 0; i < seg; ++i) {
        idxs[(*io_i)++] = ctr;
        idxs[(*io_i)++] = ring + i;
        idxs[(*io_i)++] = ring + i + 1U;
    }
}

bool rmj_mesh_build_tree(bool pine_mode, f32 height, rmj_mesh_asset* out_mesh) {
    if (!out_mesh) return false;
    memset(out_mesh, 0, sizeof(*out_mesh));
    height = RMJ_CLAMP(height, 2.0f, 30.0f);
    const u32 seg = 10U;
    rmj_vertex* verts = NULL;
    u32* idxs = NULL;
    if (!alloc_mesh_arrays(260, 480, &verts, &idxs)) return false;

    u32 vc = 0, ic = 0;
    rmj_vec4 barkCol = rmj_v4(0.32f, 0.20f, 0.12f, 1.0f);
    rmj_vec4 leafA   = pine_mode ? rmj_v4(0.11f, 0.34f, 0.16f, 1.0f) : rmj_v4(0.16f, 0.45f, 0.18f, 1.0f);
    rmj_vec4 leafB   = pine_mode ? rmj_v4(0.14f, 0.42f, 0.20f, 1.0f) : rmj_v4(0.22f, 0.52f, 0.22f, 1.0f);

    f32 tr_r = height * 0.045f;
    f32 tr_h = pine_mode ? height * 0.38f : height * 0.52f;
    append_tapered_ring(verts, &vc, idxs, &ic, 0.0f, tr_h, tr_r * 1.35f, tr_r * 0.72f, seg, barkCol);

    if (pine_mode) {
        append_tapered_ring(verts, &vc, idxs, &ic, height * 0.24f, height * 0.56f, height * 0.28f, 0.01f, seg, leafA);
        append_tapered_ring(verts, &vc, idxs, &ic, height * 0.44f, height * 0.78f, height * 0.22f, 0.01f, seg, leafB);
        append_tapered_ring(verts, &vc, idxs, &ic, height * 0.66f, height,         height * 0.15f, 0.005f, seg, leafA);
    } else {
        /* Multi-tiered organic Oak crown */
        f32 cy = height * 0.68f;
        f32 r = height * 0.30f;
        append_tapered_ring(verts, &vc, idxs, &ic, cy - r * 0.65f, cy, r * 0.65f, r, seg, leafA);
        append_tapered_ring(verts, &vc, idxs, &ic, cy, cy + r * 0.75f, r, r * 0.25f, seg, leafB);
    }
    finalize_custom_mesh(out_mesh, pine_mode ? "SM_PineTree" : "SM_OakTree", verts, vc, idxs, ic);
    return true;
}

bool rmj_mesh_build_boulder(f32 radius, u32 seed, rmj_mesh_asset* out_mesh) {
    if (!out_mesh) return false;
    memset(out_mesh, 0, sizeof(*out_mesh));
    radius = RMJ_CLAMP(radius, 0.25f, 20.0f);
    const u32 slices = 12U, stacks = 8U;
    rmj_vertex* verts = NULL;
    u32* idxs = NULL;
    if (!alloc_mesh_arrays((slices + 1U) * (stacks + 1U), slices * stacks * 6U, &verts, &idxs)) return false;

    u32 vc = 0, ic = 0;
    f32 s1 = (f32)(seed % 97U) * 0.37f;
    for (u32 y = 0; y <= stacks; ++y) {
        f32 v = (f32)y / (f32)stacks;
        f32 phi = v * RMJ_PI;
        for (u32 x = 0; x <= slices; ++x) {
            f32 u = (f32)x / (f32)slices;
            f32 th = u * 2.0f * RMJ_PI;
            rmj_vec3 n = {sinf(phi) * cosf(th), cosf(phi), sinf(phi) * sinf(th)};
            f32 disp = 0.78f + 0.24f * sinf(n.x * 3.7f + s1) * cosf(n.z * 4.1f - s1) + 0.14f * cosf(n.y * 5.3f + s1);
            rmj_vec3 p = {n.x * radius * disp, n.y * radius * disp * 0.78f, n.z * radius * disp};
            verts[vc++] = (rmj_vertex){
                .pos = p, .normal = n, .uv = {u, v},
                .color = rmj_v4(0.46f + 0.08f * n.y, 0.44f + 0.06f * n.y, 0.42f + 0.05f * n.y, 1.0f)
            };
        }
    }
    for (u32 y = 0; y < stacks; ++y) {
        for (u32 x = 0; x < slices; ++x) {
            u32 a = y * (slices + 1U) + x, b = a + slices + 1U;
            idxs[ic++] = a; idxs[ic++] = a + 1U; idxs[ic++] = b;
            idxs[ic++] = a + 1U; idxs[ic++] = b + 1U; idxs[ic++] = b;
        }
    }
    finalize_custom_mesh(out_mesh, "SM_Boulder", verts, vc, idxs, ic);
    return true;
}

bool rmj_mesh_build_ramp(f32 width, f32 height, f32 length, rmj_mesh_asset* out_mesh) {
    if (!out_mesh) return false;
    memset(out_mesh, 0, sizeof(*out_mesh));
    width = RMJ_CLAMP(width, 1.0f, 30.0f);
    height = RMJ_CLAMP(height, 0.4f, 15.0f);
    length = RMJ_CLAMP(length, 2.0f, 60.0f);
    const u32 seg = 10U;
    rmj_vertex* verts = NULL;
    u32* idxs = NULL;
    if (!alloc_mesh_arrays(seg * 72U + 64U, seg * 108U + 96U, &verts, &idxs)) return false;

    u32 vc = 0, ic = 0;
    f32 hw = width * 0.5f, hl = length * 0.5f;
    rmj_vec4 roadCol = rmj_v4(0.24f, 0.26f, 0.30f, 1.0f);
    rmj_vec4 stripeCol = rmj_v4(0.95f, 0.62f, 0.14f, 1.0f);
    for (u32 s = 0; s < seg; ++s) {
        f32 t0 = (f32)s / (f32)seg;
        f32 t1 = (f32)(s + 1U) / (f32)seg;
        f32 z0 = hl - t0 * length;
        f32 z1 = hl - t1 * length;
        f32 h0 = t0 * t0 * height;
        f32 h1 = t1 * t1 * height;
        f32 ym = 0.5f * (h0 + h1);
        append_colored_box(verts, &vc, idxs, &ic, rmj_v3(-hw, 0.0f, z1), rmj_v3(hw, RMJ_MAX(ym, 0.15f), z0), roadCol);
        append_colored_box(verts, &vc, idxs, &ic, rmj_v3(-hw - 0.15f, 0.0f, z1), rmj_v3(-hw, ym + 0.35f, z0), stripeCol);
        append_colored_box(verts, &vc, idxs, &ic, rmj_v3(hw, 0.0f, z1), rmj_v3(hw + 0.15f, ym + 0.35f, z0), stripeCol);
    }
    finalize_custom_mesh(out_mesh, "SM_JumpRamp", verts, vc, idxs, ic);
    return true;
}

bool rmj_mesh_build_bridge(f32 width, f32 length, rmj_mesh_asset* out_mesh) {
    if (!out_mesh) return false;
    memset(out_mesh, 0, sizeof(*out_mesh));
    width = RMJ_CLAMP(width, 2.0f, 30.0f);
    length = RMJ_CLAMP(length, 6.0f, 80.0f);
    rmj_vertex* verts = NULL;
    u32* idxs = NULL;
    if (!alloc_mesh_arrays(320, 480, &verts, &idxs)) return false;

    u32 vc = 0, ic = 0;
    f32 hw = width * 0.5f, hl = length * 0.5f;
    rmj_vec4 deckCol = rmj_v4(0.38f, 0.40f, 0.44f, 1.0f);
    rmj_vec4 railCol = rmj_v4(0.68f, 0.72f, 0.78f, 1.0f);
    /* Main Deck + Guardrails + Support Piers */
    append_colored_box(verts, &vc, idxs, &ic, rmj_v3(-hw, 2.2f, -hl), rmj_v3(hw, 2.75f, hl), deckCol);
    append_colored_box(verts, &vc, idxs, &ic, rmj_v3(-hw, 2.75f, -hl), rmj_v3(-hw + 0.28f, 3.65f, hl), railCol);
    append_colored_box(verts, &vc, idxs, &ic, rmj_v3(hw - 0.28f, 2.75f, -hl), rmj_v3(hw, 3.65f, hl), railCol);
    for (int p = -1; p <= 1; p += 2) {
        f32 pz = (f32)p * (hl * 0.65f);
        append_colored_box(verts, &vc, idxs, &ic, rmj_v3(-hw * 0.85f, 0.0f, pz - 0.6f), rmj_v3(-hw * 0.45f, 2.2f, pz + 0.6f), deckCol);
        append_colored_box(verts, &vc, idxs, &ic, rmj_v3( hw * 0.45f, 0.0f, pz - 0.6f), rmj_v3( hw * 0.85f, 2.2f, pz + 0.6f), deckCol);
    }
    finalize_custom_mesh(out_mesh, "SM_Bridge", verts, vc, idxs, ic);
    return true;
}

bool rmj_mesh_build_tower(f32 width, f32 height, u32 floors, rmj_mesh_asset* out_mesh) {
    if (!out_mesh) return false;
    memset(out_mesh, 0, sizeof(*out_mesh));
    width = RMJ_CLAMP(width, 2.0f, 40.0f);
    height = RMJ_CLAMP(height, 4.0f, 120.0f);
    u32 tiers = (u32)RMJ_CLAMP((i32)floors, 2, 6);
    rmj_vertex* verts = NULL;
    u32* idxs = NULL;
    if (!alloc_mesh_arrays(320, 480, &verts, &idxs)) return false;

    u32 vc = 0, ic = 0;
    f32 curH = 0.0f;
    f32 tierH = height / (f32)tiers;
    for (u32 t = 0; t < tiers; ++t) {
        f32 shrink = 1.0f - (f32)t * 0.12f;
        f32 hw = width * 0.5f * shrink;
        rmj_vec4 wallCol = (t % 2U == 0) ? rmj_v4(0.24f, 0.28f, 0.36f, 1.0f) : rmj_v4(0.32f, 0.42f, 0.54f, 1.0f);
        append_colored_box(verts, &vc, idxs, &ic, rmj_v3(-hw, curH, -hw), rmj_v3(hw, curH + tierH, hw), wallCol);
        curH += tierH;
    }
    append_colored_box(verts, &vc, idxs, &ic, rmj_v3(-0.2f, curH, -0.2f), rmj_v3(0.2f, curH + height * 0.18f, 0.2f), rmj_v4(0.8f, 0.9f, 1.0f, 1.0f));
    finalize_custom_mesh(out_mesh, "SM_Tower", verts, vc, idxs, ic);
    return true;
}
