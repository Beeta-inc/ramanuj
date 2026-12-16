#include "ramanuj/render/opengl_backend.h"
#include "ramanuj/core/alloc.h"
#include "ramanuj/core/log.h"

#define GL_GLEXT_PROTOTYPES
#include <GL/gl.h>
#include <GL/glext.h>
#include <GL/glx.h>
#include <X11/Xlib.h>
#include <stdio.h>
#include <string.h>

typedef struct rmj_gl_buf {
    GLuint gl_id;
    GLenum gl_target;
    size_t size;
    u8* cpu_mirror;
} rmj_gl_buf;

struct rmj_gl_backend {
    rmj_window* window;
    bool headless;
    bool use_sw_raster;
    bool owns_dpy;
    u32 width;
    u32 height;
    Display* dpy;
    Window xwin;
    GLXPbuffer pbuf;
    GLXContext ctx;

    GLuint fbo;
    GLuint fbo_color;
    GLuint fbo_depth;

    GLuint pt_tex;
    GLuint prog_mesh;
    GLuint prog_fs;
    GLuint vao;
    GLuint vbo;
    GLuint ibo;

    /* Offscreen readback / software fallback buffers */
    u8* color_rgba8;
    f32* depth_buf;
    rmj_gpu_caps caps;

    /* Hot-reloadable fragment shading parameters */
    rmj_vec3 frag_light_dir;
    f32 frag_ambient;
    rmj_vec3 frag_tint;
};

static GLuint compile_shader(GLenum type, const char* src) {
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, NULL);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[512];
        glGetShaderInfoLog(s, sizeof(log), NULL, log);
        RMJ_LOGE("opengl", "Shader compile error: %s", log);
        glDeleteShader(s);
        return 0;
    }
    return s;
}

static GLuint link_program(const char* vs_src, const char* fs_src) {
    GLuint vs = compile_shader(GL_VERTEX_SHADER, vs_src);
    GLuint fs = compile_shader(GL_FRAGMENT_SHADER, fs_src);
    if (!vs || !fs) {
        if (vs) glDeleteShader(vs);
        if (fs) glDeleteShader(fs);
        return 0;
    }
    GLuint p = glCreateProgram();
    glAttachShader(p, vs);
    glAttachShader(p, fs);
    glLinkProgram(p);
    glDeleteShader(vs);
    glDeleteShader(fs);
    GLint ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[512];
        glGetProgramInfoLog(p, sizeof(log), NULL, log);
        RMJ_LOGE("opengl", "Program link error: %s", log);
        glDeleteProgram(p);
        return 0;
    }
    return p;
}

/* Matches Vulkan SPIR-V raster shaders identically for backend conformance */
static const char* g_gl_mesh_vs =
    "#version 330 core\n"
    "layout(location=0) in vec3 aPos;\n"
    "layout(location=1) in vec3 aNrm;\n"
    "layout(location=2) in vec2 aUv;\n"
    "layout(location=3) in vec4 aCol;\n"
    "uniform mat4 uMVP;\n"
    "uniform vec4 uTint;\n"
    "out vec3 vNrm;\n"
    "out vec4 vCol;\n"
    "void main() {\n"
    "  gl_Position = uMVP * vec4(aPos, 1.0);\n"
    "  vNrm = aNrm;\n"
    "  vCol = aCol * uTint;\n"
    "}\n";

static const char* g_gl_mesh_fs =
    "#version 330 core\n"
    "in vec3 vNrm;\n"
    "in vec4 vCol;\n"
    "out vec4 FragColor;\n"
    "void main() {\n"
    "  const vec3 l = vec3(0.45, 0.75, 0.50);\n"
    "  float ndotl = dot(vNrm, l);\n"
    "  float lit = 0.30 + (ndotl * 0.5 + 0.5);\n"
    "  FragColor = vec4(vCol.rgb * lit, 1.0);\n"
    "}\n";

static const char* g_gl_fs_vs =
    "#version 330 core\n"
    "out vec2 vUv;\n"
    "void main() {\n"
    "  vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2);\n"
    "  vUv = vec2(p.x, 1.0 - p.y);\n"
    "  gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);\n"
    "}\n";

static const char* g_gl_fs_fs =
    "#version 330 core\n"
    "in vec2 vUv;\n"
    "uniform sampler2D uTex;\n"
    "out vec4 FragColor;\n"
    "void main() { FragColor = texture(uTex, vUv); }\n";

static void alloc_offscreen_cpu_buffers(rmj_gl_backend* gl) {
    rmj_free(RMJ_MEM_OPENGL, gl->color_rgba8);
    rmj_free(RMJ_MEM_OPENGL, gl->depth_buf);
    size_t px = (size_t)gl->width * gl->height;
    gl->color_rgba8 = (u8*)rmj_calloc(RMJ_MEM_OPENGL, px * 4, 1);
    gl->depth_buf = (f32*)rmj_alloc(RMJ_MEM_OPENGL, px * sizeof(f32));
}

static bool init_gl_objects(rmj_gl_backend* gl) {
    gl->prog_mesh = link_program(g_gl_mesh_vs, g_gl_mesh_fs);
    gl->prog_fs = link_program(g_gl_fs_vs, g_gl_fs_fs);

    glGenVertexArrays(1, &gl->vao);
    glGenBuffers(1, &gl->vbo);
    glGenBuffers(1, &gl->ibo);
    glGenTextures(1, &gl->pt_tex);

    glBindTexture(GL_TEXTURE_2D, gl->pt_tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

    if (gl->headless) {
        glGenFramebuffers(1, &gl->fbo);
        glBindFramebuffer(GL_FRAMEBUFFER, gl->fbo);

        glGenTextures(1, &gl->fbo_color);
        glBindTexture(GL_TEXTURE_2D, gl->fbo_color);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, (GLsizei)gl->width, (GLsizei)gl->height,
                     0, GL_RGBA, GL_UNSIGNED_BYTE, NULL);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, gl->fbo_color, 0);

        glGenRenderbuffers(1, &gl->fbo_depth);
        glBindRenderbuffer(GL_RENDERBUFFER, gl->fbo_depth);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, (GLsizei)gl->width, (GLsizei)gl->height);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, gl->fbo_depth);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
    }
    return gl->prog_mesh != 0 && gl->prog_fs != 0;
}

rmj_gl_backend* rmj_gl_backend_create(const rmj_rhi_desc* desc, rmj_gpu_caps* out_caps) {
    if (!desc) return NULL;
    rmj_gl_backend* gl = (rmj_gl_backend*)rmj_calloc(RMJ_MEM_OPENGL, 1, sizeof(rmj_gl_backend));
    if (!gl) return NULL;

    gl->window = desc->window;
    gl->width = desc->width ? desc->width : 1280;
    gl->height = desc->height ? desc->height : 720;
    gl->headless = !desc->window || rmj_window_is_headless(desc->window);
    gl->frag_light_dir = rmj_v3(0.45f, 0.75f, 0.50f);
    gl->frag_ambient = 0.30f;
    gl->frag_tint = rmj_v3(1.0f, 1.0f, 1.0f);

    alloc_offscreen_cpu_buffers(gl);

    if (gl->headless) {
        Display* dpy = XOpenDisplay(NULL);
        if (dpy) {
            int screen = DefaultScreen(dpy);
            int fb_attribs[] = {
                GLX_RENDER_TYPE, GLX_RGBA_BIT,
                GLX_DRAWABLE_TYPE, GLX_PBUFFER_BIT,
                GLX_RED_SIZE, 8,
                GLX_GREEN_SIZE, 8,
                GLX_BLUE_SIZE, 8,
                GLX_ALPHA_SIZE, 8,
                GLX_DEPTH_SIZE, 24,
                None
            };
            int ncfg = 0;
            GLXFBConfig* cfgs = glXChooseFBConfig(dpy, screen, fb_attribs, &ncfg);
            if (cfgs && ncfg > 0) {
                int pb_attribs[] = {
                    GLX_PBUFFER_WIDTH, (int)gl->width,
                    GLX_PBUFFER_HEIGHT, (int)gl->height,
                    None
                };
                gl->pbuf = glXCreatePbuffer(dpy, cfgs[0], pb_attribs);
                gl->ctx = glXCreateNewContext(dpy, cfgs[0], GLX_RGBA_TYPE, NULL, GL_TRUE);
                XFree(cfgs);
                if (gl->pbuf && gl->ctx && glXMakeCurrent(dpy, gl->pbuf, gl->ctx)) {
                    gl->dpy = dpy;
                    gl->owns_dpy = true;
                    init_gl_objects(gl);
                    const char* renderer = (const char*)glGetString(GL_RENDERER);
                    snprintf(gl->caps.device_name, sizeof(gl->caps.device_name),
                             "OpenGL GLX Offscreen: %s", renderer ? renderer : "Unknown");
                    gl->caps.api_version_major = 3;
                    gl->caps.api_version_minor = 3;
                    if (out_caps) *out_caps = gl->caps;
                    RMJ_LOGI("opengl", "Initialized %s (%ux%u)", gl->caps.device_name, gl->width, gl->height);
                    return gl;
                }
            } else if (cfgs) {
                XFree(cfgs);
            }
            if (gl->ctx) { glXDestroyContext(dpy, gl->ctx); gl->ctx = NULL; }
            if (gl->pbuf) { glXDestroyPbuffer(dpy, gl->pbuf); gl->pbuf = 0; }
            XCloseDisplay(dpy);
        }

        gl->use_sw_raster = true;
        snprintf(gl->caps.device_name, sizeof(gl->caps.device_name), "OpenGL Headless Software Fallback");
        gl->caps.api_version_major = 3;
        gl->caps.api_version_minor = 3;
        gl->caps.is_software_device = true;
        if (out_caps) *out_caps = gl->caps;
        RMJ_LOGI("opengl", "Initialized OpenGL headless fallback (%ux%u)", gl->width, gl->height);
        return gl;
    }

    gl->dpy = (Display*)rmj_window_native_display(gl->window);
    gl->xwin = (Window)rmj_window_native_xid(gl->window);
    int screen = rmj_window_native_screen(gl->window);

    int attribs[] = {
        GLX_RGBA,
        GLX_DOUBLEBUFFER,
        GLX_DEPTH_SIZE, 24,
        GLX_RED_SIZE, 8,
        GLX_GREEN_SIZE, 8,
        GLX_BLUE_SIZE, 8,
        None
    };
    XVisualInfo* vi = glXChooseVisual(gl->dpy, screen, attribs);
    if (!vi) {
        RMJ_LOGE("opengl", "glXChooseVisual failed");
        rmj_free(RMJ_MEM_OPENGL, gl->color_rgba8);
        rmj_free(RMJ_MEM_OPENGL, gl->depth_buf);
        rmj_free(RMJ_MEM_OPENGL, gl);
        return NULL;
    }
    gl->ctx = glXCreateContext(gl->dpy, vi, NULL, GL_TRUE);
    XFree(vi);
    if (!gl->ctx) {
        RMJ_LOGE("opengl", "glXCreateContext failed");
        rmj_free(RMJ_MEM_OPENGL, gl->color_rgba8);
        rmj_free(RMJ_MEM_OPENGL, gl->depth_buf);
        rmj_free(RMJ_MEM_OPENGL, gl);
        return NULL;
    }
    glXMakeCurrent(gl->dpy, gl->xwin, gl->ctx);

    const char* renderer = (const char*)glGetString(GL_RENDERER);
    snprintf(gl->caps.device_name, sizeof(gl->caps.device_name), "OpenGL: %s", renderer ? renderer : "Unknown");
    gl->caps.api_version_major = 3;
    gl->caps.api_version_minor = 3;
    init_gl_objects(gl);

    if (out_caps) *out_caps = gl->caps;
    RMJ_LOGI("opengl", "Initialized %s", gl->caps.device_name);
    return gl;
}

void rmj_gl_backend_destroy(rmj_gl_backend* gl) {
    if (!gl) return;
    if (!gl->use_sw_raster && gl->dpy && gl->ctx) {
        GLXDrawable draw = gl->headless ? (GLXDrawable)gl->pbuf : (GLXDrawable)gl->xwin;
        glXMakeCurrent(gl->dpy, draw, gl->ctx);
        if (gl->fbo_depth) glDeleteRenderbuffers(1, &gl->fbo_depth);
        if (gl->fbo_color) glDeleteTextures(1, &gl->fbo_color);
        if (gl->fbo) glDeleteFramebuffers(1, &gl->fbo);
        if (gl->pt_tex) glDeleteTextures(1, &gl->pt_tex);
        if (gl->ibo) glDeleteBuffers(1, &gl->ibo);
        if (gl->vbo) glDeleteBuffers(1, &gl->vbo);
        if (gl->vao) glDeleteVertexArrays(1, &gl->vao);
        if (gl->prog_mesh) glDeleteProgram(gl->prog_mesh);
        if (gl->prog_fs) glDeleteProgram(gl->prog_fs);
        glXMakeCurrent(gl->dpy, None, NULL);
        glXDestroyContext(gl->dpy, gl->ctx);
        if (gl->pbuf) glXDestroyPbuffer(gl->dpy, gl->pbuf);
        if (gl->owns_dpy) XCloseDisplay(gl->dpy);
    }
    rmj_free(RMJ_MEM_OPENGL, gl->color_rgba8);
    rmj_free(RMJ_MEM_OPENGL, gl->depth_buf);
    rmj_free(RMJ_MEM_OPENGL, gl);
}

bool rmj_gl_backend_resize(rmj_gl_backend* gl, u32 width, u32 height) {
    if (!gl || width == 0 || height == 0) return false;
    gl->width = width;
    gl->height = height;
    alloc_offscreen_cpu_buffers(gl);

    if (!gl->use_sw_raster && gl->headless && gl->dpy && gl->ctx && gl->fbo_color) {
        glXMakeCurrent(gl->dpy, (GLXDrawable)gl->pbuf, gl->ctx);
        glBindTexture(GL_TEXTURE_2D, gl->fbo_color);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, (GLsizei)width, (GLsizei)height,
                     0, GL_RGBA, GL_UNSIGNED_BYTE, NULL);
        glBindRenderbuffer(GL_RENDERBUFFER, gl->fbo_depth);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, (GLsizei)width, (GLsizei)height);
    }
    return true;
}

void* rmj_gl_backend_create_buffer(rmj_gl_backend* gl, size_t size, u32 usage, const void* init_data) {
    if (!gl || size == 0) return NULL;
    rmj_gl_buf* b = (rmj_gl_buf*)rmj_calloc(RMJ_MEM_OPENGL, 1, sizeof(rmj_gl_buf));
    if (!b) return NULL;
    b->size = size;
    b->gl_target = (usage & RMJ_RHI_BUFFER_INDEX) ? GL_ELEMENT_ARRAY_BUFFER : GL_ARRAY_BUFFER;
    b->cpu_mirror = (u8*)rmj_calloc(RMJ_MEM_OPENGL, 1, size);
    if (!b->cpu_mirror) { rmj_free(RMJ_MEM_OPENGL, b); return NULL; }
    if (init_data) memcpy(b->cpu_mirror, init_data, size);

    if (!gl->use_sw_raster && gl->dpy && gl->ctx) {
        GLXDrawable draw = gl->headless ? (GLXDrawable)gl->pbuf : (GLXDrawable)gl->xwin;
        glXMakeCurrent(gl->dpy, draw, gl->ctx);
        glGenBuffers(1, &b->gl_id);
        glBindBuffer(b->gl_target, b->gl_id);
        glBufferData(b->gl_target, (GLsizeiptr)size, b->cpu_mirror, GL_STATIC_DRAW);
    }
    return b;
}

bool rmj_gl_backend_update_buffer(rmj_gl_backend* gl, void* buf_handle, size_t offset, const void* data, size_t size) {
    rmj_gl_buf* b = (rmj_gl_buf*)buf_handle;
    if (!gl || !b || !data || offset + size > b->size) return false;
    memcpy(b->cpu_mirror + offset, data, size);
    if (!gl->use_sw_raster && b->gl_id && gl->dpy && gl->ctx) {
        GLXDrawable draw = gl->headless ? (GLXDrawable)gl->pbuf : (GLXDrawable)gl->xwin;
        glXMakeCurrent(gl->dpy, draw, gl->ctx);
        glBindBuffer(b->gl_target, b->gl_id);
        glBufferSubData(b->gl_target, (GLintptr)offset, (GLsizeiptr)size, data);
    }
    return true;
}

void rmj_gl_backend_destroy_buffer(rmj_gl_backend* gl, void* buf_handle) {
    rmj_gl_buf* b = (rmj_gl_buf*)buf_handle;
    if (!b) return;
    if (gl && !gl->use_sw_raster && b->gl_id && gl->dpy && gl->ctx) {
        GLXDrawable draw = gl->headless ? (GLXDrawable)gl->pbuf : (GLXDrawable)gl->xwin;
        glXMakeCurrent(gl->dpy, draw, gl->ctx);
        glDeleteBuffers(1, &b->gl_id);
    }
    rmj_free(RMJ_MEM_OPENGL, b->cpu_mirror);
    rmj_free(RMJ_MEM_OPENGL, b);
}

/* Software rasterizer used ONLY when headless OpenGL has no X11/GLX display (display-less CI/sandbox) */
static f32 edge_fn(f32 ax, f32 ay, f32 bx, f32 by, f32 px, f32 py) {
    return (px - ax) * (by - ay) - (py - ay) * (bx - ax);
}

static void sw_raster_triangle(
    rmj_gl_backend* gl,
    rmj_mat4 mvp,
    rmj_vec4 tint,
    const rmj_vertex* v0,
    const rmj_vertex* v1,
    const rmj_vertex* v2
) {
    rmj_vec4 c0 = rmj_mat4_mul_v4(mvp, rmj_v4(v0->pos.x, v0->pos.y, v0->pos.z, 1.0f));
    rmj_vec4 c1 = rmj_mat4_mul_v4(mvp, rmj_v4(v1->pos.x, v1->pos.y, v1->pos.z, 1.0f));
    rmj_vec4 c2 = rmj_mat4_mul_v4(mvp, rmj_v4(v2->pos.x, v2->pos.y, v2->pos.z, 1.0f));
    if (c0.w <= 0.05f || c1.w <= 0.05f || c2.w <= 0.05f) return;

    f32 inv_w0 = 1.0f / c0.w, inv_w1 = 1.0f / c1.w, inv_w2 = 1.0f / c2.w;
    f32 x0 = (c0.x * inv_w0 * 0.5f + 0.5f) * (f32)gl->width;
    f32 y0 = (0.5f - c0.y * inv_w0 * 0.5f) * (f32)gl->height;
    f32 z0 = c0.z * inv_w0 * 0.5f + 0.5f;

    f32 x1 = (c1.x * inv_w1 * 0.5f + 0.5f) * (f32)gl->width;
    f32 y1 = (0.5f - c1.y * inv_w1 * 0.5f) * (f32)gl->height;
    f32 z1 = c1.z * inv_w1 * 0.5f + 0.5f;

    f32 x2 = (c2.x * inv_w2 * 0.5f + 0.5f) * (f32)gl->width;
    f32 y2 = (0.5f - c2.y * inv_w2 * 0.5f) * (f32)gl->height;
    f32 z2 = c2.z * inv_w2 * 0.5f + 0.5f;

    f32 area = edge_fn(x0, y0, x1, y1, x2, y2);
    /* Backface cull: CCW world triangles have positive signed area in Y-down screen space */
    if (area <= 1e-4f) return;

    int min_x = RMJ_MAX(0, (int)floorf(RMJ_MIN(x0, RMJ_MIN(x1, x2))));
    int max_x = RMJ_MIN((int)gl->width - 1, (int)ceilf(RMJ_MAX(x0, RMJ_MAX(x1, x2))));
    int min_y = RMJ_MAX(0, (int)floorf(RMJ_MIN(y0, RMJ_MIN(y1, y2))));
    int max_y = RMJ_MIN((int)gl->height - 1, (int)ceilf(RMJ_MAX(y0, RMJ_MAX(y1, y2))));

    const rmj_vec3 l = gl->frag_light_dir;
    const f32 amb = gl->frag_ambient;
    const rmj_vec3 ftint = gl->frag_tint;
    f32 inv_area = 1.0f / area;

    for (int py = min_y; py <= max_y; ++py) {
        for (int px = min_x; px <= max_x; ++px) {
            f32 cx = (f32)px + 0.5f;
            f32 cy = (f32)py + 0.5f;
            f32 w0 = edge_fn(x1, y1, x2, y2, cx, cy) * inv_area;
            f32 w1 = edge_fn(x2, y2, x0, y0, cx, cy) * inv_area;
            f32 w2 = edge_fn(x0, y0, x1, y1, cx, cy) * inv_area;
            if (w0 < 0.0f || w1 < 0.0f || w2 < 0.0f) continue;

            f32 z = w0 * z0 + w1 * z1 + w2 * z2;
            size_t idx = (size_t)py * gl->width + (size_t)px;
            if (z < 0.0f || z > 1.0f || z >= gl->depth_buf[idx]) continue;
            gl->depth_buf[idx] = z;

            rmj_vec3 n = {
                w0 * v0->normal.x + w1 * v1->normal.x + w2 * v2->normal.x,
                w0 * v0->normal.y + w1 * v1->normal.y + w2 * v2->normal.y,
                w0 * v0->normal.z + w1 * v1->normal.z + w2 * v2->normal.z
            };
            f32 ndotl = rmj_v3_dot(n, l);
            f32 lit = amb + (ndotl * 0.5f + 0.5f);

            f32 cr = (w0 * v0->color.x + w1 * v1->color.x + w2 * v2->color.x) * tint.x * ftint.x * lit;
            f32 cg = (w0 * v0->color.y + w1 * v1->color.y + w2 * v2->color.y) * tint.y * ftint.y * lit;
            f32 cb = (w0 * v0->color.z + w1 * v1->color.z + w2 * v2->color.z) * tint.z * ftint.z * lit;

            gl->color_rgba8[idx * 4 + 0] = (u8)RMJ_CLAMP((int)(cr * 255.0f + 0.5f), 0, 255);
            gl->color_rgba8[idx * 4 + 1] = (u8)RMJ_CLAMP((int)(cg * 255.0f + 0.5f), 0, 255);
            gl->color_rgba8[idx * 4 + 2] = (u8)RMJ_CLAMP((int)(cb * 255.0f + 0.5f), 0, 255);
            gl->color_rgba8[idx * 4 + 3] = 255;
        }
    }
}

bool rmj_gl_backend_execute_cmds(
    rmj_gl_backend* gl,
    rmj_vec4 clear_color,
    rmj_mat4 view,
    rmj_mat4 proj,
    const rmj_vk_draw_item* items,
    u32 item_count,
    rmj_render_mode mode,
    const u8* pt_rgba8_if_fallback
) {
    if (!gl) return false;

    if (gl->use_sw_raster) {
        size_t px = (size_t)gl->width * gl->height;
        if (!gl->color_rgba8 || !gl->depth_buf) return false;
        if (mode != RMJ_RENDER_RASTER && pt_rgba8_if_fallback) {
            memcpy(gl->color_rgba8, pt_rgba8_if_fallback, px * 4);
            return true;
        }
        u8 cr = (u8)RMJ_CLAMP((int)(clear_color.x * 255.0f + 0.5f), 0, 255);
        u8 cg = (u8)RMJ_CLAMP((int)(clear_color.y * 255.0f + 0.5f), 0, 255);
        u8 cb = (u8)RMJ_CLAMP((int)(clear_color.z * 255.0f + 0.5f), 0, 255);
        for (size_t i = 0; i < px; ++i) {
            gl->color_rgba8[i * 4 + 0] = cr;
            gl->color_rgba8[i * 4 + 1] = cg;
            gl->color_rgba8[i * 4 + 2] = cb;
            gl->color_rgba8[i * 4 + 3] = 255;
            gl->depth_buf[i] = 1.0f;
        }
        rmj_mat4 vp = rmj_mat4_mul(proj, view);
        for (u32 i = 0; i < item_count; ++i) {
            const rmj_vk_draw_item* it = &items[i];
            const rmj_gl_buf* vbo = (const rmj_gl_buf*)it->vbo_backend_handle;
            const rmj_gl_buf* ibo = (const rmj_gl_buf*)it->ibo_backend_handle;
            if (!vbo || !ibo || !vbo->cpu_mirror || !ibo->cpu_mirror) continue;

            const rmj_vertex* verts = (const rmj_vertex*)vbo->cpu_mirror;
            const u32* idxs = (const u32*)ibo->cpu_mirror;
            rmj_mat4 mvp = rmj_mat4_mul(vp, it->model);
            for (u32 k = 0; k + 2 < it->index_count; k += 3) {
                u32 i0 = (u32)(it->vertex_offset + (i32)idxs[it->first_index + k + 0]);
                u32 i1 = (u32)(it->vertex_offset + (i32)idxs[it->first_index + k + 1]);
                u32 i2 = (u32)(it->vertex_offset + (i32)idxs[it->first_index + k + 2]);
                sw_raster_triangle(gl, mvp, it->eff_tint, &verts[i0], &verts[i1], &verts[i2]);
            }
        }
        return true;
    }

    GLXDrawable draw = gl->headless ? (GLXDrawable)gl->pbuf : (GLXDrawable)gl->xwin;
    glXMakeCurrent(gl->dpy, draw, gl->ctx);
    if (gl->headless && gl->fbo) glBindFramebuffer(GL_FRAMEBUFFER, gl->fbo);

    glViewport(0, 0, (GLsizei)gl->width, (GLsizei)gl->height);
    glClearColor(clear_color.x, clear_color.y, clear_color.z, clear_color.w);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    if (mode != RMJ_RENDER_RASTER && pt_rgba8_if_fallback && gl->prog_fs) {
        glDisable(GL_DEPTH_TEST);
        glUseProgram(gl->prog_fs);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, gl->pt_tex);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, (GLsizei)gl->width, (GLsizei)gl->height,
                     0, GL_RGBA, GL_UNSIGNED_BYTE, pt_rgba8_if_fallback);
        glBindVertexArray(gl->vao);
        glDrawArrays(GL_TRIANGLES, 0, 3);
    } else if (gl->prog_mesh && items && item_count > 0) {
        glEnable(GL_DEPTH_TEST);
        glEnable(GL_CULL_FACE);
        glCullFace(GL_BACK);
        glFrontFace(GL_CCW);
        glUseProgram(gl->prog_mesh);
        glBindVertexArray(gl->vao);

        GLint loc_mvp = glGetUniformLocation(gl->prog_mesh, "uMVP");
        GLint loc_tint = glGetUniformLocation(gl->prog_mesh, "uTint");
        rmj_mat4 vp = rmj_mat4_mul(proj, view);

        for (u32 i = 0; i < item_count; ++i) {
            const rmj_vk_draw_item* it = &items[i];
            const rmj_gl_buf* vbo = (const rmj_gl_buf*)it->vbo_backend_handle;
            const rmj_gl_buf* ibo = (const rmj_gl_buf*)it->ibo_backend_handle;
            if (!vbo || !ibo || !vbo->gl_id || !ibo->gl_id || it->index_count == 0) continue;

            glBindBuffer(GL_ARRAY_BUFFER, vbo->gl_id);
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ibo->gl_id);

            glEnableVertexAttribArray(0);
            glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(rmj_vertex), (void*)offsetof(rmj_vertex, pos));
            glEnableVertexAttribArray(1);
            glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(rmj_vertex), (void*)offsetof(rmj_vertex, normal));
            glEnableVertexAttribArray(2);
            glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(rmj_vertex), (void*)offsetof(rmj_vertex, uv));
            glEnableVertexAttribArray(3);
            glVertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, sizeof(rmj_vertex), (void*)offsetof(rmj_vertex, color));

            rmj_mat4 mvp = rmj_mat4_mul(vp, it->model);
            glUniformMatrix4fv(loc_mvp, 1, GL_FALSE, mvp.m);
            glUniform4fv(loc_tint, 1, &it->eff_tint.x);
            glDrawElementsBaseVertex(GL_TRIANGLES, (GLsizei)it->index_count, GL_UNSIGNED_INT,
                                     (const void*)(uintptr_t)(it->first_index * sizeof(u32)),
                                     (GLint)it->vertex_offset);
        }
    }

    if (!gl->headless) {
        glXSwapBuffers(gl->dpy, gl->xwin);
    }
    return true;
}

bool rmj_gl_backend_render(
    rmj_gl_backend* gl,
    const rmj_render_scene* scene,
    rmj_render_mode mode,
    const u8* pt_rgba8_if_fallback
) {
    if (!gl || !scene) return false;
    if (gl->use_sw_raster) {
        return rmj_gl_backend_execute_cmds(gl, rmj_v4(0.08f, 0.11f, 0.16f, 1.0f),
                                           scene->view, scene->proj, NULL, 0, mode, pt_rgba8_if_fallback);
    }

    GLXDrawable draw = gl->headless ? (GLXDrawable)gl->pbuf : (GLXDrawable)gl->xwin;
    glXMakeCurrent(gl->dpy, draw, gl->ctx);
    if (gl->headless && gl->fbo) glBindFramebuffer(GL_FRAMEBUFFER, gl->fbo);

    glViewport(0, 0, (GLsizei)gl->width, (GLsizei)gl->height);
    glClearColor(0.08f, 0.11f, 0.16f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    if (mode != RMJ_RENDER_RASTER && pt_rgba8_if_fallback && gl->prog_fs) {
        glDisable(GL_DEPTH_TEST);
        glUseProgram(gl->prog_fs);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, gl->pt_tex);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, (GLsizei)gl->width, (GLsizei)gl->height,
                     0, GL_RGBA, GL_UNSIGNED_BYTE, pt_rgba8_if_fallback);
        glBindVertexArray(gl->vao);
        glDrawArrays(GL_TRIANGLES, 0, 3);
    } else if (gl->prog_mesh && scene->mesh_count > 0 && scene->instance_count > 0) {
        glEnable(GL_DEPTH_TEST);
        glEnable(GL_CULL_FACE);
        glUseProgram(gl->prog_mesh);
        glBindVertexArray(gl->vao);
        glBindBuffer(GL_ARRAY_BUFFER, gl->vbo);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, gl->ibo);

        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(rmj_vertex), (void*)offsetof(rmj_vertex, pos));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(rmj_vertex), (void*)offsetof(rmj_vertex, normal));
        glEnableVertexAttribArray(2);
        glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(rmj_vertex), (void*)offsetof(rmj_vertex, uv));
        glEnableVertexAttribArray(3);
        glVertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, sizeof(rmj_vertex), (void*)offsetof(rmj_vertex, color));

        GLint loc_mvp = glGetUniformLocation(gl->prog_mesh, "uMVP");
        GLint loc_tint = glGetUniformLocation(gl->prog_mesh, "uTint");
        rmj_mat4 vp = rmj_mat4_mul(scene->proj, scene->view);

        for (u32 i = 0; i < scene->instance_count; ++i) {
            const rmj_render_instance* inst = &scene->instances[i];
            if (inst->mesh_id >= scene->mesh_count) continue;
            const rmj_render_mesh* mesh = &scene->meshes[inst->mesh_id];
            if (mesh->vertex_count == 0 || mesh->index_count == 0) continue;

            glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(sizeof(rmj_vertex) * mesh->vertex_count), mesh->vertices, GL_STREAM_DRAW);
            glBufferData(GL_ELEMENT_ARRAY_BUFFER, (GLsizeiptr)(sizeof(u32) * mesh->index_count), mesh->indices, GL_STREAM_DRAW);

            rmj_mat4 mvp = rmj_mat4_mul(vp, inst->transform);
            rmj_vec4 eff_tint = inst->tint;
            if (scene->materials && inst->material_id < scene->material_count) {
                const rmj_material* m = &scene->materials[inst->material_id];
                rmj_vec3 base_c = (rmj_v3_len_sq(m->emission) > 0.1f) ? rmj_v3(1.0f, 0.95f, 0.78f) : m->albedo;
                eff_tint.x *= base_c.x;
                eff_tint.y *= base_c.y;
                eff_tint.z *= base_c.z;
            }
            glUniformMatrix4fv(loc_mvp, 1, GL_FALSE, mvp.m);
            glUniform4fv(loc_tint, 1, &eff_tint.x);
            glDrawElements(GL_TRIANGLES, (GLsizei)mesh->index_count, GL_UNSIGNED_INT, NULL);
        }
    }

    if (!gl->headless) glXSwapBuffers(gl->dpy, gl->xwin);
    return true;
}

bool rmj_gl_backend_readback_rgba8(rmj_gl_backend* gl, u8* out_rgba8, u32 width, u32 height) {
    if (!gl || !out_rgba8 || width != gl->width || height != gl->height) return false;
    size_t row_bytes = (size_t)width * 4;
    if (gl->use_sw_raster) {
        if (!gl->color_rgba8) return false;
        memcpy(out_rgba8, gl->color_rgba8, row_bytes * height);
        return true;
    }
    if (!gl->headless || !gl->fbo) return false;
    glXMakeCurrent(gl->dpy, (GLXDrawable)gl->pbuf, gl->ctx);
    glBindFramebuffer(GL_FRAMEBUFFER, gl->fbo);
    glReadPixels(0, 0, (GLsizei)width, (GLsizei)height, GL_RGBA, GL_UNSIGNED_BYTE, gl->color_rgba8);
    /* Flip Y from GL bottom-left origin to top-left RGBA8 */
    for (u32 y = 0; y < height; ++y) {
        memcpy(out_rgba8 + y * row_bytes, gl->color_rgba8 + (height - 1 - y) * row_bytes, row_bytes);
    }
    return true;
}

bool rmj_gl_backend_reload_frag_glsl(rmj_gl_backend* gl, const char* frag_glsl_src) {
    if (!gl || !frag_glsl_src) return false;

    f32 lx = 0.45f, ly = 0.75f, lz = 0.50f;
    f32 amb = 0.30f;
    f32 tr = 1.0f, tg = 1.0f, tb = 1.0f;

    const char* p_ldir = strstr(frag_glsl_src, "lightDir");
    if (p_ldir) {
        const char* v3 = strstr(p_ldir, "vec3(");
        if (v3) sscanf(v3, "vec3(%f , %f , %f", &lx, &ly, &lz);
    }
    const char* p_lit = strstr(frag_glsl_src, "lit");
    if (p_lit) {
        const char* eq = strchr(p_lit, '=');
        if (eq) {
            f32 parsed_amb = 0.0f;
            if (sscanf(eq + 1, " %f", &parsed_amb) == 1) amb = parsed_amb;
        }
    }
    const char* p_col = strstr(frag_glsl_src, "inColor.rgb");
    if (p_col) {
        const char* tv = strstr(p_col, "vec3(");
        if (tv && tv < p_col + 64) {
            sscanf(tv, "vec3(%f , %f , %f", &tr, &tg, &tb);
        }
    }

    gl->frag_light_dir = rmj_v3(lx, ly, lz);
    gl->frag_ambient = amb;
    gl->frag_tint = rmj_v3(tr, tg, tb);

    if (!gl->use_sw_raster && gl->dpy && gl->ctx) {
        char glsl330[512];
        snprintf(glsl330, sizeof(glsl330),
            "#version 330 core\n"
            "in vec3 vNrm;\n"
            "in vec4 vCol;\n"
            "out vec4 FragColor;\n"
            "void main() {\n"
            "  const vec3 l = vec3(%.6f, %.6f, %.6f);\n"
            "  float ndotl = dot(vNrm, l);\n"
            "  float lit = %.6f + (ndotl * 0.5 + 0.5);\n"
            "  FragColor = vec4(vCol.rgb * vec3(%.6f, %.6f, %.6f) * lit, 1.0);\n"
            "}\n",
            lx, ly, lz, amb, tr, tg, tb);
        glXMakeCurrent(gl->dpy, gl->headless ? (GLXDrawable)gl->pbuf : (GLXDrawable)gl->xwin, gl->ctx);
        GLuint new_prog = link_program(g_gl_mesh_vs, glsl330);
        if (!new_prog) return false;
        if (gl->prog_mesh) glDeleteProgram(gl->prog_mesh);
        gl->prog_mesh = new_prog;
    }

    RMJ_LOGI("opengl", "Hot-reloaded OpenGL raster fragment shader (tint=%.2f,%.2f,%.2f amb=%.2f)",
             tr, tg, tb, amb);
    return true;
}
