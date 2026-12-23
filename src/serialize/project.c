#include "ramanuj/serialize/project.h"
#include "ramanuj/core/alloc.h"
#include "ramanuj/core/platform.h"

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool has_line_break(const char* s) {
    if (!s) return false;
    for (; *s; ++s) {
        if (*s == '\n' || *s == '\r') return true;
    }
    return false;
}

static void copy_str_safe(char* dst, rmj_usize cap, const char* src) {
    if (!dst || cap == 0U) return;
    if (!src) { dst[0] = '\0'; return; }
    rmj_usize n = strlen(src);
    if (n >= cap) n = cap - 1U;
    memcpy(dst, src, n);
    dst[n] = '\0';
}

void rmj_project_set_defaults(rmj_project_desc* out_desc, const char* project_name) {
    if (!out_desc) return;
    memset(out_desc, 0, sizeof(*out_desc));
    out_desc->format_version = RMJ_PROJECT_FORMAT_VERSION;
    copy_str_safe(out_desc->project_name, sizeof(out_desc->project_name),
                  (project_name && project_name[0]) ? project_name : "Untitled");
    copy_str_safe(out_desc->asset_dir, sizeof(out_desc->asset_dir), "assets");
    copy_str_safe(out_desc->cooked_dir, sizeof(out_desc->cooked_dir), "cooked");
    copy_str_safe(out_desc->startup_scene, sizeof(out_desc->startup_scene), "scenes/main.rmjscene");
    copy_str_safe(out_desc->renderer_tier, sizeof(out_desc->renderer_tier), "auto");
    out_desc->fixed_dt = 1.0f / 60.0f;
}

rmj_result rmj_project_serialize(const rmj_project_desc* desc, char* out_buf, rmj_usize buf_cap,
                                 rmj_usize* out_len) {
    if (!desc || !out_buf || buf_cap == 0U) return RMJ_ERR_INVALID_ARG;
    if (desc->format_version > RMJ_PROJECT_FORMAT_VERSION) return RMJ_ERR_UNSUPPORTED_VERSION;
    if (has_line_break(desc->project_name) || has_line_break(desc->asset_dir) ||
        has_line_break(desc->cooked_dir) || has_line_break(desc->startup_scene) ||
        has_line_break(desc->renderer_tier)) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_f32 dt = (desc->fixed_dt == 0.0f) ? (1.0f / 60.0f) : desc->fixed_dt;
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.5f) return RMJ_ERR_INVALID_ARG;

    int n = snprintf(
        out_buf, buf_cap,
        "format_version = %u\n"
        "project_name = %s\n"
        "asset_dir = %s\n"
        "cooked_dir = %s\n"
        "startup_scene = %s\n"
        "renderer_tier = %s\n"
        "fixed_dt = %.9g\n",
        desc->format_version ? desc->format_version : RMJ_PROJECT_FORMAT_VERSION,
        desc->project_name,
        desc->asset_dir,
        desc->cooked_dir,
        desc->startup_scene,
        desc->renderer_tier,
        (double)dt
    );
    if (n < 0 || (rmj_usize)n >= buf_cap) return RMJ_ERR_CAPACITY;
    if (out_len) *out_len = (rmj_usize)n;
    return RMJ_OK;
}

static char* trim_ws(char* s) {
    while (*s && isspace((unsigned char)*s)) s++;
    rmj_usize len = strlen(s);
    while (len > 0U && isspace((unsigned char)s[len - 1U])) {
        s[--len] = '\0';
    }
    return s;
}

enum {
    PROJ_KEY_VERSION       = 1U << 0,
    PROJ_KEY_NAME          = 1U << 1,
    PROJ_KEY_ASSET_DIR     = 1U << 2,
    PROJ_KEY_COOKED_DIR    = 1U << 3,
    PROJ_KEY_STARTUP_SCENE = 1U << 4,
    PROJ_KEY_RENDERER_TIER = 1U << 5,
    PROJ_KEY_FIXED_DT      = 1U << 6
};

rmj_result rmj_project_parse(const char* text, rmj_usize text_len, rmj_project_desc* out_desc) {
    if (!text || !out_desc || text_len == 0U) return RMJ_ERR_INVALID_ARG;
    if (memchr(text, '\0', text_len) != NULL) return RMJ_ERR_CORRUPT_DATA;

    rmj_project_set_defaults(out_desc, "Untitled");
    rmj_u32 seen = 0U;

    rmj_usize pos = 0U;
    char line[640];
    while (pos < text_len) {
        rmj_usize start = pos;
        while (pos < text_len && text[pos] != '\n' && text[pos] != '\r') pos++;
        rmj_usize llen = pos - start;
        if (llen >= sizeof(line)) return RMJ_ERR_CORRUPT_DATA;
        memcpy(line, text + start, llen);
        line[llen] = '\0';
        while (pos < text_len && (text[pos] == '\n' || text[pos] == '\r')) pos++;

        char* t = trim_ws(line);
        if (t[0] == '\0' || t[0] == '#' || t[0] == ';') continue;

        char* eq = strchr(t, '=');
        if (!eq) return RMJ_ERR_CORRUPT_DATA;
        *eq = '\0';
        char* key = trim_ws(t);
        char* val = trim_ws(eq + 1);

        if (strcmp(key, "format_version") == 0) {
            if (seen & PROJ_KEY_VERSION) return RMJ_ERR_CORRUPT_DATA;
            if (!isdigit((unsigned char)val[0])) return RMJ_ERR_CORRUPT_DATA;
            errno = 0;
            char* endp = NULL;
            unsigned long ver = strtoul(val, &endp, 10);
            if (errno != 0 || !endp || *endp != '\0') return RMJ_ERR_CORRUPT_DATA;
            if (ver == 0UL || ver > RMJ_PROJECT_FORMAT_VERSION) return RMJ_ERR_UNSUPPORTED_VERSION;
            out_desc->format_version = (rmj_u32)ver;
            seen |= PROJ_KEY_VERSION;
        } else if (strcmp(key, "project_name") == 0) {
            if (seen & PROJ_KEY_NAME) return RMJ_ERR_CORRUPT_DATA;
            if (strlen(val) >= RMJ_PROJECT_STR_CAP) return RMJ_ERR_CORRUPT_DATA;
            copy_str_safe(out_desc->project_name, sizeof(out_desc->project_name), val);
            seen |= PROJ_KEY_NAME;
        } else if (strcmp(key, "asset_dir") == 0) {
            if (seen & PROJ_KEY_ASSET_DIR) return RMJ_ERR_CORRUPT_DATA;
            if (strlen(val) >= RMJ_PROJECT_STR_CAP) return RMJ_ERR_CORRUPT_DATA;
            copy_str_safe(out_desc->asset_dir, sizeof(out_desc->asset_dir), val);
            seen |= PROJ_KEY_ASSET_DIR;
        } else if (strcmp(key, "cooked_dir") == 0) {
            if (seen & PROJ_KEY_COOKED_DIR) return RMJ_ERR_CORRUPT_DATA;
            if (strlen(val) >= RMJ_PROJECT_STR_CAP) return RMJ_ERR_CORRUPT_DATA;
            copy_str_safe(out_desc->cooked_dir, sizeof(out_desc->cooked_dir), val);
            seen |= PROJ_KEY_COOKED_DIR;
        } else if (strcmp(key, "startup_scene") == 0) {
            if (seen & PROJ_KEY_STARTUP_SCENE) return RMJ_ERR_CORRUPT_DATA;
            if (strlen(val) >= RMJ_PROJECT_STR_CAP) return RMJ_ERR_CORRUPT_DATA;
            copy_str_safe(out_desc->startup_scene, sizeof(out_desc->startup_scene), val);
            seen |= PROJ_KEY_STARTUP_SCENE;
        } else if (strcmp(key, "renderer_tier") == 0) {
            if (seen & PROJ_KEY_RENDERER_TIER) return RMJ_ERR_CORRUPT_DATA;
            if (strlen(val) >= sizeof(out_desc->renderer_tier)) return RMJ_ERR_CORRUPT_DATA;
            copy_str_safe(out_desc->renderer_tier, sizeof(out_desc->renderer_tier), val);
            seen |= PROJ_KEY_RENDERER_TIER;
        } else if (strcmp(key, "fixed_dt") == 0) {
            if (seen & PROJ_KEY_FIXED_DT) return RMJ_ERR_CORRUPT_DATA;
            if (val[0] == '\0' || isspace((unsigned char)val[0])) return RMJ_ERR_CORRUPT_DATA;
            errno = 0;
            char* endp = NULL;
            double dt = strtod(val, &endp);
            if (errno != 0 || !endp || *endp != '\0' || !isfinite(dt)) {
                return RMJ_ERR_CORRUPT_DATA;
            }
            rmj_f32 fdt = (rmj_f32)dt;
            if (!isfinite(fdt) || fdt <= 0.0f || fdt > 0.5f) {
                return RMJ_ERR_CORRUPT_DATA;
            }
            out_desc->fixed_dt = fdt;
            seen |= PROJ_KEY_FIXED_DT;
        } else {
            return RMJ_ERR_CORRUPT_DATA;
        }
    }
    return (seen & PROJ_KEY_VERSION) ? RMJ_OK : RMJ_ERR_CORRUPT_DATA;
}

rmj_result rmj_project_save_file(const rmj_project_desc* desc, const char* filepath) {
    if (!desc || !filepath || !filepath[0]) return RMJ_ERR_INVALID_ARG;
    char buf[2048];
    rmj_usize len = 0U;
    rmj_result r = rmj_project_serialize(desc, buf, sizeof(buf), &len);
    if (!rmj_result_is_ok(r)) return r;
    return rmj_platform_write_file_atomic(filepath, buf, len);
}

rmj_result rmj_project_load_file(const char* filepath, rmj_project_desc* out_desc) {
    if (!filepath || !filepath[0] || !out_desc) return RMJ_ERR_INVALID_ARG;
    FILE* f = fopen(filepath, "rb");
    if (!f) return RMJ_ERR_IO;
    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return RMJ_ERR_IO; }
    long sz = ftell(f);
    if (sz <= 0 || sz > 65536) { fclose(f); return RMJ_ERR_CORRUPT_DATA; }
    if (fseek(f, 0, SEEK_SET) != 0) { fclose(f); return RMJ_ERR_IO; }

    rmj_usize usz = (rmj_usize)sz;
    const rmj_allocator* alloc = rmj_memory_default_allocator();
    char* buf = (char*)rmj_alloc_aligned(alloc, usz, 8U, RMJ_ALLOC_SCRATCH, RMJ_MEM_SERIALIZATION);
    if (!buf) { fclose(f); return RMJ_ERR_OUT_OF_MEMORY; }

    rmj_usize nread = fread(buf, 1U, usz, f);
    fclose(f);
    rmj_result res = (nread == usz) ? rmj_project_parse(buf, nread, out_desc) : RMJ_ERR_IO;
    rmj_free_aligned(alloc, buf, usz, RMJ_ALLOC_SCRATCH, RMJ_MEM_SERIALIZATION);
    return res;
}
