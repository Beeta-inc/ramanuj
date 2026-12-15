#include "ramanuj/render/opengl_backend.h"
#include "ramanuj/core/log.h"

#define GL_GLEXT_PROTOTYPES
#include <GL/gl.h>
#include <GL/glext.h>
#include <GL/glx.h>
#include <X11/Xlib.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

struct rmj_gl_backend {
    rmj_window* window;
    bool headless;
    u32 width;
    u32 height;
    Display* dpy;
    Window xwin;
    GLXContext ctx;
    GLuint pt_tex;
    GLuint prog_mesh;
    GLuint prog_fs;
    GLuint vao;
    GLuint vbo;
    GLuint ibo;
    rmj_gpu_caps caps;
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
    "  vec3 l = normalize(vec3(0.45, 0.75, 0.50));\n"
    "  float ndotl = dot(normalize(vNrm), l) * 0.5 + 0.5;\n"
    "  FragColor = vec4(vCol.rgb * (0.25 + 0.75 * ndotl), 1.0);\n"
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

rmj_gl_backend* rmj_gl_backend_create(const rmj_rhi_desc* desc, rmj_gpu_caps* out_caps) {
    if (!desc) return NULL;
    rmj_gl_backend* gl = (rmj_gl_backend*)calloc(1, sizeof(rmj_gl_backend));
    if (!gl) return NULL;

    gl->window = desc->window;
    gl->width = desc->width ? desc->width : 1280;
    gl->height = desc->height ? desc->height : 720;
    gl->headless = !desc->window || rmj_window_is_headless(desc->window);

    if (gl->headless) {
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
        free(gl);
        return NULL;
    }
    gl->ctx = glXCreateContext(gl->dpy, vi, NULL, GL_TRUE);
    XFree(vi);
    if (!gl->ctx) {
        RMJ_LOGE("opengl", "glXCreateContext failed");
        free(gl);
        return NULL;
    }
    glXMakeCurrent(gl->dpy, gl->xwin, gl->ctx);

    const char* renderer = (const char*)glGetString(GL_RENDERER);
    snprintf(gl->caps.device_name, sizeof(gl->caps.device_name), "OpenGL: %s", renderer ? renderer : "Unknown");
    gl->caps.api_version_major = 3;
    gl->caps.api_version_minor = 3;

    gl->prog_mesh = link_program(g_gl_mesh_vs, g_gl_mesh_fs);
    gl->prog_fs = link_program(g_gl_fs_vs, g_gl_fs_fs);

    glGenVertexArrays(1, &gl->vao);
    glGenBuffers(1, &gl->vbo);
    glGenBuffers(1, &gl->ibo);
    glGenTextures(1, &gl->pt_tex);

    glBindTexture(GL_TEXTURE_2D, gl->pt_tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

    if (out_caps) *out_caps = gl->caps;
    RMJ_LOGI("opengl", "Initialized %s", gl->caps.device_name);
    return gl;
}

void rmj_gl_backend_destroy(rmj_gl_backend* gl) {
    if (!gl) return;
    if (!gl->headless && gl->dpy && gl->ctx) {
        glXMakeCurrent(gl->dpy, gl->xwin, gl->ctx);
        if (gl->pt_tex) glDeleteTextures(1, &gl->pt_tex);
        if (gl->ibo) glDeleteBuffers(1, &gl->ibo);
        if (gl->vbo) glDeleteBuffers(1, &gl->vbo);
        if (gl->vao) glDeleteVertexArrays(1, &gl->vao);
        if (gl->prog_mesh) glDeleteProgram(gl->prog_mesh);
        if (gl->prog_fs) glDeleteProgram(gl->prog_fs);
        glXMakeCurrent(gl->dpy, None, NULL);
        glXDestroyContext(gl->dpy, gl->ctx);
    }
    free(gl);
}

bool rmj_gl_backend_resize(rmj_gl_backend* gl, u32 width, u32 height) {
    if (!gl || width == 0 || height == 0) return false;
    gl->width = width;
    gl->height = height;
    return true;
}

bool rmj_gl_backend_render(
    rmj_gl_backend* gl,
    const rmj_render_scene* scene,
    rmj_render_mode mode,
    const u8* pt_rgba8_if_fallback
) {
    if (!gl || !scene) return false;
    if (gl->headless) return true;

    glXMakeCurrent(gl->dpy, gl->xwin, gl->ctx);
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

    glXSwapBuffers(gl->dpy, gl->xwin);
    return true;
}
