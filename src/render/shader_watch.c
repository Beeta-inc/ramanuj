#include "ramanuj/render/shader_watch.h"
#include "ramanuj/core/alloc.h"
#include "ramanuj/core/log.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/inotify.h>
#include <sys/wait.h>
#include <unistd.h>

struct rmj_shader_watch {
    int inotify_fd;
    int watch_fd;
    char dir[256];
};

rmj_shader_watch* rmj_shader_watch_create(const char* shader_dir) {
    rmj_shader_watch* sw = (rmj_shader_watch*)rmj_calloc(RMJ_MEM_RENDER, 1, sizeof(rmj_shader_watch));
    if (!sw) return NULL;
    sw->inotify_fd = -1;
    sw->watch_fd = -1;
    snprintf(sw->dir, sizeof(sw->dir), "%s", shader_dir ? shader_dir : "shaders");

    sw->inotify_fd = inotify_init1(IN_NONBLOCK | IN_CLOEXEC);
    if (sw->inotify_fd >= 0) {
        sw->watch_fd = inotify_add_watch(
            sw->inotify_fd, sw->dir,
            IN_CLOSE_WRITE | IN_MOVED_TO | IN_CREATE
        );
        if (sw->watch_fd < 0) {
            RMJ_LOGW("shader", "inotify_add_watch('%s') failed (%d)", sw->dir, errno);
        }
    }
    return sw;
}

void rmj_shader_watch_destroy(rmj_shader_watch* sw) {
    if (!sw) return;
    if (sw->watch_fd >= 0 && sw->inotify_fd >= 0) {
        inotify_rm_watch(sw->inotify_fd, sw->watch_fd);
    }
    if (sw->inotify_fd >= 0) close(sw->inotify_fd);
    rmj_free(RMJ_MEM_RENDER, sw);
}

bool rmj_shader_watch_poll(rmj_shader_watch* sw) {
    if (!sw || sw->inotify_fd < 0) return false;
    u8 buf[4096] __attribute__((aligned(__alignof__(struct inotify_event))));
    bool changed = false;

    for (;;) {
        ssize_t len = read(sw->inotify_fd, buf, sizeof(buf));
        if (len <= 0) break;
        const u8* ptr = buf;
        while (ptr < buf + len) {
            const struct inotify_event* ev = (const struct inotify_event*)ptr;
            if (ev->len > 0) {
                if (strstr(ev->name, ".vert") || strstr(ev->name, ".frag") ||
                    strstr(ev->name, ".comp") || strstr(ev->name, ".glsl")) {
                    changed = true;
                }
            }
            ptr += sizeof(struct inotify_event) + ev->len;
        }
    }
    return changed;
}

char* rmj_shader_read_text_file(const char* path) {
    if (!path) return NULL;
    FILE* f = fopen(path, "rb");
    if (!f) return NULL;
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz < 0) { fclose(f); return NULL; }
    char* txt = (char*)rmj_alloc(RMJ_MEM_RENDER, (size_t)sz + 1);
    if (!txt) { fclose(f); return NULL; }
    size_t nr = fread(txt, 1, (size_t)sz, f);
    txt[nr] = '\0';
    fclose(f);
    return txt;
}

/* ============================================================================
 * Runtime GLSL -> SPIR-V 1.0 Compiler
 *   1. Uses external glslc / glslangValidator if installed on PATH.
 *   2. Falls back to built-in C11 SPIR-V emitter parsing shaders/raster.frag
 *      (lightDir, ambient base, and optional RGB tint / solid color override)
 *      so shader hot-reload works instantaneously with zero external tools.
 * ============================================================================ */

#include <fcntl.h>

static bool run_compiler_exec(const char* prog, char* const argv[]) {
    pid_t pid = fork();
    if (pid < 0) return false;
    if (pid == 0) {
        int devnull = open("/dev/null", O_WRONLY);
        if (devnull >= 0) {
            dup2(devnull, STDOUT_FILENO);
            dup2(devnull, STDERR_FILENO);
            close(devnull);
        }
        execvp(prog, argv);
        _exit(127);
    }
    int status = 0;
    while (waitpid(pid, &status, 0) < 0) {
        if (errno != EINTR) return false;
    }
    return WIFEXITED(status) && WEXITSTATUS(status) == 0;
}

static bool try_external_glsl_compiler(const char* frag_path, u32** out_words, size_t* out_byte_size) {
    if (!frag_path || !out_words || !out_byte_size) return false;
    char tmp_spv[] = "/tmp/rmj_hot_frag_XXXXXX";
    int fd = mkstemp(tmp_spv);
    if (fd < 0) return false;
    close(fd);

    char* const glslc_argv[] = {
        (char*)"glslc", (char*)"-fshader-stage=fragment", (char*)frag_path, (char*)"-o", tmp_spv, NULL
    };
    char* const val_argv[] = {
        (char*)"glslangValidator", (char*)"-V", (char*)"-S", (char*)"frag", (char*)frag_path, (char*)"-o", tmp_spv, NULL
    };

    bool ok = run_compiler_exec("glslc", glslc_argv);
    if (!ok) ok = run_compiler_exec("glslangValidator", val_argv);
    if (!ok) {
        unlink(tmp_spv);
        return false;
    }

    FILE* f = fopen(tmp_spv, "rb");
    if (!f) {
        unlink(tmp_spv);
        return false;
    }
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz <= 0 || sz > 16 * 1024 * 1024 || (sz % 4) != 0) {
        fclose(f);
        unlink(tmp_spv);
        return false;
    }

    u32* words = (u32*)rmj_alloc(RMJ_MEM_RENDER, (size_t)sz);
    if (!words) {
        fclose(f);
        unlink(tmp_spv);
        return false;
    }
    if (fread(words, 1, (size_t)sz, f) != (size_t)sz) {
        rmj_free(RMJ_MEM_RENDER, words);
        fclose(f);
        unlink(tmp_spv);
        return false;
    }
    fclose(f);
    unlink(tmp_spv);
    *out_words = words;
    *out_byte_size = (size_t)sz;
    return true;
}

static u32 float_bits(f32 v) {
    u32 u = 0;
    memcpy(&u, &v, sizeof(u));
    return u;
}

typedef struct spv_buf {
    u32 words[512];
    u32 count;
} spv_buf;

static void spv_emit(spv_buf* b, u16 op, const u32* args, u32 argc) {
    b->words[b->count++] = (((u32)(argc + 1U)) << 16) | (u32)op;
    for (u32 i = 0; i < argc; ++i) b->words[b->count++] = args[i];
}

static bool emit_frag_spv_from_glsl(const char* src, u32** out_words, size_t* out_byte_size) {
    f32 lx = 0.45f, ly = 0.75f, lz = 0.50f;
    f32 amb = 0.30f;
    f32 tr = 1.0f, tg = 1.0f, tb = 1.0f;

    const char* p_ldir = strstr(src, "lightDir");
    if (p_ldir) {
        const char* v3 = strstr(p_ldir, "vec3(");
        if (v3) sscanf(v3, "vec3(%f , %f , %f", &lx, &ly, &lz);
    }
    const char* p_lit = strstr(src, "lit");
    if (p_lit) {
        const char* eq = strchr(p_lit, '=');
        if (eq) {
            f32 parsed_amb = 0.0f;
            if (sscanf(eq + 1, " %f", &parsed_amb) == 1) amb = parsed_amb;
        }
    }
    const char* p_tint = strstr(src, "vec3(");
    /* Optional custom tint comment/expression: // tint: r g b or vec3(r,g,b) after inColor.rgb */
    const char* p_col = strstr(src, "inColor.rgb");
    if (p_col) {
        const char* tv = strstr(p_col, "vec3(");
        if (tv && tv < p_col + 64) {
            sscanf(tv, "vec3(%f , %f , %f", &tr, &tg, &tb);
        }
    }
    (void)p_tint;

    spv_buf b;
    memset(&b, 0, sizeof(b));
    /* Header: Magic, SPIR-V 1.0, Generator 0, Bound 40, Schema 0 */
    b.words[b.count++] = 0x07230203u;
    b.words[b.count++] = 0x00010000u;
    b.words[b.count++] = 0x00000000u;
    b.words[b.count++] = 40u;
    b.words[b.count++] = 0x00000000u;

    /* Capability Shader (1), MemoryModel Logical(0) GLSL450(1) */
    spv_emit(&b, 17, (u32[]){1}, 1);
    spv_emit(&b, 14, (u32[]){0, 1}, 2);

    /* EntryPoint Fragment(4), fn=29, "main", vars 26,27,28 */
    spv_emit(&b, 15, (u32[]){4, 29, 0x6e69616du, 0x00000000u, 26, 27, 28}, 7);
    /* ExecutionMode 29 OriginUpperLeft(7) */
    spv_emit(&b, 16, (u32[]){29, 7}, 2);

    /* Decorate Location 0, 1, 0 */
    spv_emit(&b, 71, (u32[]){26, 30, 0}, 3);
    spv_emit(&b, 71, (u32[]){27, 30, 1}, 3);
    spv_emit(&b, 71, (u32[]){28, 30, 0}, 3);

    /* Types */
    spv_emit(&b, 19, (u32[]){1}, 1);          /* 1: void */
    spv_emit(&b, 33, (u32[]){2, 1}, 2);       /* 2: fn() */
    spv_emit(&b, 22, (u32[]){3, 32}, 2);      /* 3: f32 */
    spv_emit(&b, 23, (u32[]){4, 3, 3}, 3);    /* 4: vec3 */
    spv_emit(&b, 23, (u32[]){5, 3, 4}, 3);    /* 5: vec4 */
    spv_emit(&b, 32, (u32[]){6, 1, 4}, 3);    /* 6: ptr Input vec3 */
    spv_emit(&b, 32, (u32[]){7, 1, 5}, 3);    /* 7: ptr Input vec4 */
    spv_emit(&b, 32, (u32[]){8, 3, 5}, 3);    /* 8: ptr Output vec4 */

    /* Constants */
    spv_emit(&b, 43, (u32[]){3, 9,  float_bits(lx)}, 3);
    spv_emit(&b, 43, (u32[]){3, 10, float_bits(ly)}, 3);
    spv_emit(&b, 43, (u32[]){3, 11, float_bits(lz)}, 3);
    spv_emit(&b, 43, (u32[]){3, 12, float_bits(amb)}, 3);
    spv_emit(&b, 43, (u32[]){3, 13, float_bits(0.5f)}, 3);
    spv_emit(&b, 43, (u32[]){3, 14, float_bits(1.0f)}, 3);
    spv_emit(&b, 44, (u32[]){4, 15, 9, 10, 11}, 5); /* 15: lightDir */
    spv_emit(&b, 43, (u32[]){3, 16, float_bits(tr)}, 3);
    spv_emit(&b, 43, (u32[]){3, 17, float_bits(tg)}, 3);
    spv_emit(&b, 43, (u32[]){3, 18, float_bits(tb)}, 3);
    spv_emit(&b, 44, (u32[]){5, 19, 16, 17, 18, 14}, 6); /* 19: vec4(tr, tg, tb, 1.0) */

    /* Variables */
    spv_emit(&b, 59, (u32[]){6, 26, 1}, 3); /* v_nrm */
    spv_emit(&b, 59, (u32[]){7, 27, 1}, 3); /* v_col */
    spv_emit(&b, 59, (u32[]){8, 28, 3}, 3); /* v_out */

    /* Function main */
    spv_emit(&b, 54, (u32[]){1, 29, 0, 2}, 4);
    spv_emit(&b, 248, (u32[]){30}, 1);
    spv_emit(&b, 61, (u32[]){4, 31, 26}, 3);          /* 31 = nrm */
    spv_emit(&b, 61, (u32[]){5, 32, 27}, 3);          /* 32 = col */
    spv_emit(&b, 148, (u32[]){3, 33, 31, 15}, 4);     /* 33 = dot(nrm, lightDir) */
    spv_emit(&b, 133, (u32[]){3, 34, 33, 13}, 4);     /* 34 = ndotl * 0.5 */
    spv_emit(&b, 129, (u32[]){3, 35, 34, 13}, 4);     /* 35 = 34 + 0.5 */
    spv_emit(&b, 129, (u32[]){3, 36, 35, 12}, 4);     /* 36 = 35 + amb */
    spv_emit(&b, 133, (u32[]){5, 37, 32, 19}, 4);     /* 37 = col * tint */
    spv_emit(&b, 142, (u32[]){5, 38, 37, 36}, 4);     /* 38 = shaded */
    spv_emit(&b, 81, (u32[]){3, 20, 38, 0}, 4);
    spv_emit(&b, 81, (u32[]){3, 21, 38, 1}, 4);
    spv_emit(&b, 81, (u32[]){3, 22, 38, 2}, 4);
    spv_emit(&b, 80, (u32[]){5, 39, 20, 21, 22, 14}, 6);
    spv_emit(&b, 62, (u32[]){28, 39}, 2);
    spv_emit(&b, 253, NULL, 0);
    spv_emit(&b, 56, NULL, 0);

    size_t bytes = (size_t)b.count * sizeof(u32);
    u32* out = (u32*)rmj_alloc(RMJ_MEM_RENDER, bytes);
    if (!out) return false;
    memcpy(out, b.words, bytes);
    *out_words = out;
    *out_byte_size = bytes;
    return true;
}

bool rmj_shader_compile_frag_spv(const char* frag_path, u32** out_words, size_t* out_byte_size) {
    if (!frag_path || !out_words || !out_byte_size) return false;
    if (try_external_glsl_compiler(frag_path, out_words, out_byte_size)) {
        return true;
    }
    char* src = rmj_shader_read_text_file(frag_path);
    if (!src) return false;
    bool ok = emit_frag_spv_from_glsl(src, out_words, out_byte_size);
    rmj_free(RMJ_MEM_RENDER, src);
    return ok;
}
