#include "ramanuj/render/opengl_backend.h"
#include "ramanuj/render/spirv_embed.h"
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

#define RMJ_GL_TEX_CACHE_CAP 128U

typedef struct rmj_gl_cached_tex {
    bool used;
    u32 id;
    u64 version;
    u32 width;
    u32 height;
    GLuint gl_tex;
} rmj_gl_cached_tex;

typedef struct rmj_gl_frame_ubo {
    rmj_mat4 view;
    rmj_mat4 proj;
    rmj_vec4 cam_pos_near;
    rmj_vec4 sun_dir_int;
    rmj_vec4 sun_col_far;
    rmj_vec4 csm_meta;
    rmj_vec4 csm_splits;
    rmj_mat4 csm_vp[4];
    i32 pt_shadow_idx[4];
    rmj_vec4 pt_shadow_meta;
    rmj_vec4 pt_shadow_pos_rad[4];
    rmj_mat4 pt_shadow_vp[24];
    rmj_mat4 skin_bones[RMJ_MAX_SKIN_BONES];
} rmj_gl_frame_ubo;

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

    /* Y2 GPU HDR + CSM + Point-Light 6x4 Atlas + Clustered TBO + Multi-Texture PBR resources */
    GLuint shadow_fbo;
    GLuint shadow_tex;
    GLuint pt_shadow_fbo;
    GLuint pt_shadow_tex;
    GLuint hdr_fbo;
    GLuint hdr_tex;
    GLuint hdr_depth_rb;

    GLuint ubo_frame;
    GLuint tbo_lights_buf;
    GLuint tbo_lights_tex;
    GLuint tbo_cells_buf;
    GLuint tbo_cells_tex;
    GLuint tbo_indices_buf;
    GLuint tbo_indices_tex;

    GLuint tex_default_white;
    GLuint tex_default_normal;
    rmj_gl_cached_tex tex_cache[RMJ_GL_TEX_CACHE_CAP];

    GLuint pt_tex;
    GLuint prog_mesh;
    GLuint prog_fs;
    GLuint prog_shadow;
    GLuint prog_pbr;
    GLuint prog_tonemap;
    GLuint prog_particle_cs;
    GLuint ssbo_particles;
    size_t ssbo_particles_cap;
    GLuint prog_pathtrace_cs;
    GLuint pt_ssbos[6];
    size_t pt_ssbo_caps[6];
    GLuint prog_erode_cs;
    GLuint erode_ssbos[2];
    size_t erode_ssbo_caps[2];
    rmj_vec4* pt_ml_scratch;
    size_t pt_ml_scratch_cap;
    PFNGLDISPATCHCOMPUTEPROC pfn_dispatch_compute;
    PFNGLMEMORYBARRIERPROC pfn_memory_barrier;
    GLuint vao;
    GLuint vbo;
    GLuint ibo;

    /* Offscreen readback / software HDR+CSM+PtShadow buffers */
    u8* color_rgba8;
    f32* hdr_rgb;
    f32* hdr_rgba_readback;
    f32* depth_buf;
    u32 shadow_res;
    u32 pt_shadow_res;
    f32* shadow_depths[RMJ_CSM_MAX_CASCADES];
    f32* pt_shadow_atlas_cpu;
    rmj_hdr_stats last_hdr_stats;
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

static GLuint link_compute_program(const char* cs_src) {
    GLuint cs = compile_shader(GL_COMPUTE_SHADER, cs_src);
    if (!cs) return 0;
    GLuint p = glCreateProgram();
    glAttachShader(p, cs);
    glLinkProgram(p);
    glDeleteShader(cs);
    GLint ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[512];
        glGetProgramInfoLog(p, sizeof(log), NULL, log);
        RMJ_LOGE("opengl", "Compute program link error: %s", log);
        glDeleteProgram(p);
        return 0;
    }
    return p;
}

/* Matches Vulkan SPIR-V legacy/hot-reload raster shaders identically */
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

static const char* g_gl_shadow_vs =
    "#version 330 core\n"
    "layout(location=0) in vec3 aPos;\n"
    "layout(location=4) in uvec4 aJoints;\n"
    "layout(location=5) in vec4 aWeights;\n"
    "layout(std140) uniform FrameUBO {\n"
    "  mat4 view;\n"
    "  mat4 proj;\n"
    "  vec4 cam_pos_near;\n"
    "  vec4 sun_dir_int;\n"
    "  vec4 sun_col_far;\n"
    "  vec4 csm_meta;\n"
    "  vec4 csm_splits;\n"
    "  mat4 csm_vp[4];\n"
    "  ivec4 pt_shadow_idx;\n"
    "  vec4 pt_shadow_meta;\n"
    "  vec4 pt_shadow_pos_rad[4];\n"
    "  mat4 pt_shadow_vp[24];\n"
    "  mat4 skin_bones[128];\n"
    "};\n"
    "uniform mat4 uMVP;\n"
    "uniform uint uSkinOffset;\n"
    "uniform uint uSkinCount;\n"
    "void main() {\n"
    "  vec4 p4 = vec4(aPos, 1.0);\n"
    "  float wsum = aWeights.x + aWeights.y + aWeights.z + aWeights.w;\n"
    "  if (uSkinCount > 0u && wsum > 0.001) {\n"
    "    float invw = 1.0 / wsum;\n"
    "    vec4 sp = vec4(0.0);\n"
    "    for (int k = 0; k < 4; ++k) {\n"
    "      uint bi = min(uSkinOffset + aJoints[k], 127u);\n"
    "      sp += (skin_bones[bi] * p4) * (aWeights[k] * invw);\n"
    "    }\n"
    "    p4 = vec4(sp.xyz, 1.0);\n"
    "  }\n"
    "  vec4 c = uMVP * p4;\n"
    "  c.z = c.z * 2.0 - c.w;\n"
    "  gl_Position = c;\n"
    "}\n";

static const char* g_gl_shadow_fs =
    "#version 330 core\n"
    "void main() {}\n";

static const char* g_gl_tonemap_vs =
    "#version 330 core\n"
    "out vec2 vUv;\n"
    "void main() {\n"
    "  vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2);\n"
    "  vUv = p;\n"
    "  gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);\n"
    "}\n";

static const char* g_gl_tonemap_fs =
    "#version 330 core\n"
    "in vec2 vUv;\n"
    "uniform sampler2D uHdrTex;\n"
    "uniform vec4 uP0;\n"
    "uniform vec4 uP1;\n"
    "uniform vec4 uP2;\n"
    "uniform vec4 uP3;\n"
    "uniform vec4 uP4;\n"
    "uniform vec4 uP5;\n"
    "out vec4 FragColor;\n"
    "float sky_hash21(float x, float z) {\n"
    "  float h = sin(x * 127.1 + z * 311.7) * 43758.5453;\n"
    "  return h - floor(h);\n"
    "}\n"
    "float sky_vnoise(float x, float z) {\n"
    "  float ix = floor(x), iz = floor(z);\n"
    "  float fx = x - ix, fz = z - iz;\n"
    "  float ux = fx * fx * (3.0 - 2.0 * fx);\n"
    "  float uz = fz * fz * (3.0 - 2.0 * fz);\n"
    "  float a = sky_hash21(ix, iz);\n"
    "  float b = sky_hash21(ix + 1.0, iz);\n"
    "  float c = sky_hash21(ix, iz + 1.0);\n"
    "  float d = sky_hash21(ix + 1.0, iz + 1.0);\n"
    "  return a + (b - a) * ux + (c - a) * uz + (a - b - c + d) * ux * uz;\n"
    "}\n"
    "float sky_fbm(float x, float z) {\n"
    "  float v = 0.0; float amp = 0.5;\n"
    "  for (int i = 0; i < 3; ++i) {\n"
    "    v += amp * sky_vnoise(x, z);\n"
    "    x = x * 2.03 + 13.1; z = z * 2.07 - 7.7; amp *= 0.5;\n"
    "  }\n"
    "  return v;\n"
    "}\n"
    "vec3 eval_atmosphere(vec3 ray_dir, vec3 sun_dir, vec3 sun_color, float sun_intensity, float fog_density, float cloud_coverage, float time_sec) {\n"
    "  vec3 d = dot(ray_dir, ray_dir) > 1e-6 ? normalize(ray_dir) : vec3(0.0, 1.0, 0.0);\n"
    "  vec3 sd = dot(sun_dir, sun_dir) > 1e-6 ? normalize(sun_dir) : vec3(0.45, 0.72, 0.52);\n"
    "  float sun_y = sd.y;\n"
    "  float day = clamp((sun_y + 0.08) / 0.42, 0.0, 1.0);\n"
    "  float sunset = clamp(1.0 - abs(sun_y - 0.06) * 3.8, 0.0, 1.0) * clamp((sun_y + 0.18) * 5.0, 0.0, 1.0);\n"
    "  vec3 zenith = mix(vec3(0.008, 0.015, 0.045), vec3(0.11, 0.30, 0.72), day);\n"
    "  zenith = mix(zenith, vec3(0.06, 0.09, 0.24), sunset * 0.65);\n"
    "  vec3 horizon = mix(vec3(0.025, 0.038, 0.085), vec3(0.56, 0.75, 0.94), day);\n"
    "  horizon = mix(horizon, vec3(0.96, 0.46, 0.18), sunset * 0.85);\n"
    "  vec3 col = mix(horizon, zenith, pow(max(clamp(d.y, 0.0, 1.0), 1e-6), 0.52));\n"
    "  if (d.y < 0.0) col = mix(horizon, horizon * 0.62, clamp(-d.y * 3.5, 0.0, 1.0));\n"
    "  float haze = clamp(fog_density, 0.0, 1.0);\n"
    "  if (haze > 0.005) {\n"
    "    float mist = exp(-max(d.y, 0.0) * (6.0 - haze * 3.5));\n"
    "    col = mix(col, mix(horizon, sun_color, 0.18 * day), clamp(mist * haze * 0.9, 0.0, 0.92));\n"
    "  }\n"
    "  float sun_cos = max(0.0, dot(d, sd));\n"
    "  float vis_sun = clamp((sun_y + 0.06) * 10.0, 0.0, 1.0);\n"
    "  if (vis_sun > 0.001 && sun_intensity > 0.01) {\n"
    "    float sc_safe = max(sun_cos, 1e-6);\n"
    "    float mie = pow(sc_safe, 10.0) * (0.28 + 0.55 * sunset) + pow(sc_safe, 96.0) * 1.15;\n"
    "    col += mix(sun_color, vec3(1.0, 0.52, 0.20), sunset * 0.7) * (mie * vis_sun * clamp(sun_intensity * 0.45, 0.2, 2.0));\n"
    "    if (sun_cos > 0.9982) {\n"
    "      float disc_t = clamp((sun_cos - 0.9982) / (0.9994 - 0.9982), 0.0, 1.0);\n"
    "      disc_t = disc_t * disc_t * (3.0 - 2.0 * disc_t);\n"
    "      col += sun_color * ((4.5 + sun_intensity * 3.5) * disc_t * vis_sun);\n"
    "    }\n"
    "  }\n"
    "  float ccov = clamp(cloud_coverage, 0.0, 1.0);\n"
    "  if (ccov > 0.02 && d.y > 0.03) {\n"
    "    float pd = d.y + 0.16;\n"
    "    float n = sky_fbm((d.x / pd) * 1.65 + time_sec * 0.035, (d.z / pd) * 1.65 + time_sec * 0.018);\n"
    "    float ca = clamp((n - (0.68 - ccov * 0.36)) * 4.0, 0.0, 0.88) * clamp((d.y - 0.03) * 8.0, 0.0, 1.0);\n"
    "    if (ca > 0.01) {\n"
    "      vec3 cb = mix(vec3(0.06, 0.08, 0.13), vec3(0.92, 0.95, 1.0), day);\n"
    "      cb = mix(cb, vec3(1.0, 0.62, 0.34), sunset * 0.78) + sun_color * (pow(max(sun_cos, 1e-6), 14.0) * 0.9 * vis_sun);\n"
    "      col = mix(col, cb, ca);\n"
    "    }\n"
    "  }\n"
    "  float night_vis = clamp(1.0 - day * 1.6, 0.0, 1.0);\n"
    "  if (night_vis > 0.02 && d.y > 0.02) {\n"
    "    float sx = floor(d.x * 260.0), sy = floor(d.y * 260.0), sz = floor(d.z * 260.0);\n"
    "    float st = sky_hash21(sx * 1.37 + sy * 2.13, sz * 1.91 - sy * 0.73);\n"
    "    if (st > 0.9965) {\n"
    "      float br = ((st - 0.9965) / 0.0035) * 1.8 * night_vis;\n"
    "      col += vec3(br * 0.90, br * 0.94, br);\n"
    "    }\n"
    "    vec3 md = -sd;\n"
    "    float mc = max(0.0, dot(d, md));\n"
    "    if (mc > 0.9985 && md.y > 0.02) {\n"
    "      float mt = clamp((mc - 0.9985) / 0.0012, 0.0, 1.0);\n"
    "      col += vec3(1.1 * mt * night_vis, 1.18 * mt * night_vis, 1.35 * mt * night_vis);\n"
    "    }\n"
    "  }\n"
    "  return col;\n"
    "}\n"
    "void main() {\n"
    "  vec4 raw4 = texture(uHdrTex, vUv);\n"
    "  vec3 hdr = raw4.rgb;\n"
    "  float out_a = raw4.a;\n"
    "  if (uP0.z > 0.5 && raw4.a < 0.5) {\n"
    "    float ndc_x = 2.0 * vUv.x - 1.0;\n"
    "    float ndc_y = 2.0 * vUv.y - 1.0;\n"
    "    vec3 ray_dir = normalize(uP1.xyz + uP2.xyz * (ndc_x * uP0.w * uP1.w) + uP3.xyz * (ndc_y * uP0.w));\n"
    "    hdr = eval_atmosphere(ray_dir, uP4.xyz, uP5.xyz, uP5.w, uP2.w, uP3.w, uP4.w);\n"
    "    out_a = 1.0;\n"
    "  }\n"
    "  int op = int(uP0.y + 0.5);\n"
    "  if (op == 2) {\n"
    "    FragColor = vec4(clamp(hdr, 0.0, 1.0), out_a);\n"
    "    return;\n"
    "  }\n"
    "  vec3 x = max(hdr, vec3(0.0)) * uP0.x;\n"
    "  vec3 tm;\n"
    "  if (op == 1) {\n"
    "    tm = x / (vec3(1.0) + x);\n"
    "  } else {\n"
    "    tm = clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);\n"
    "  }\n"
    "  vec3 srgb = pow(clamp(tm, vec3(1e-6), vec3(1.0)), vec3(1.0 / 2.2));\n"
    "  FragColor = vec4(srgb, out_a);\n"
    "}\n";

static const char* g_gl_particle_sim_cs =
    "#version 430 core\n"
    "layout(local_size_x = 64, local_size_y = 1, local_size_z = 1) in;\n"
    "layout(std430, binding = 0) buffer Particles { vec4 data[]; };\n"
    "uniform vec4 uP0;\n"
    "uniform vec4 uP1;\n"
    "uniform vec4 uP2;\n"
    "uniform vec4 uP3;\n"
    "void main() {\n"
    "  uint idx = gl_GlobalInvocationID.x;\n"
    "  float idx_f = float(idx);\n"
    "  if (idx_f >= uP1.z) return;\n"
    "  uint base = idx * 3u;\n"
    "  vec4 pv = data[base + 0u];\n"
    "  vec4 vv = data[base + 1u];\n"
    "  vec4 cv = data[base + 2u];\n"
    "  float dt = uP0.x;\n"
    "  float sim_time = uP0.y;\n"
    "  float new_age = pv.w + dt;\n"
    "  if (new_age >= vv.w) {\n"
    "    if (uP3.y > 0.0) {\n"
    "      float s1 = idx_f + sim_time * 13.7;\n"
    "      float s2 = idx_f + sim_time * 7.3 + 1.9;\n"
    "      float s3 = idx_f + sim_time * 19.1 + 4.3;\n"
    "      float r1_01 = fract(sin(s1 * 12.9898) * 4375.5453);\n"
    "      float r2_01 = fract(sin(s2 * 78.2330) * 1234.6789);\n"
    "      float r3_01 = fract(sin(s3 * 39.4250) * 2987.5432);\n"
    "      float r1 = r1_01 * 2.0 - 1.0;\n"
    "      float r3 = r3_01 * 2.0 - 1.0;\n"
    "      vec3 np = vec3(uP2.x + r1 * 0.25, uP2.y + r2_01 * 0.18, uP2.z + r3 * 0.25);\n"
    "      float lat_s = uP3.x * uP2.w * 0.45;\n"
    "      vec3 nv = vec3(r1 * lat_s, (0.55 + r2_01 * 0.65) * uP2.w, r3 * lat_s);\n"
    "      float nlife = max(0.15, uP3.y * (0.7 + r2_01 * 0.6));\n"
    "      data[base + 0u] = vec4(np, 0.0);\n"
    "      data[base + 1u] = vec4(nv, nlife);\n"
    "      data[base + 2u] = vec4(cv.rgb, uP3.z);\n"
    "    } else {\n"
    "      data[base + 0u] = vec4(pv.xyz, vv.w);\n"
    "    }\n"
    "    return;\n"
    "  }\n"
    "  float gravity = uP0.z;\n"
    "  float drag = uP0.w;\n"
    "  float vortex = uP1.x;\n"
    "  float bounce = uP1.y;\n"
    "  float floor_y = uP1.w;\n"
    "  float turb = uP3.w;\n"
    "  vec3 vel = vv.xyz;\n"
    "  vel.y += gravity * dt;\n"
    "  float tx = sin(pv.y * 2.3 + sim_time * 3.7 + pv.z);\n"
    "  float ty = cos(pv.x * 2.1 - sim_time * 2.9 + pv.z * 1.4);\n"
    "  float tz = cos(pv.y * 2.5 + sim_time * 3.3 - pv.x);\n"
    "  float t_scale = turb * dt;\n"
    "  vel += vec3(tx * 2.4, ty * 1.4, tz * 2.4) * t_scale;\n"
    "  float dx = pv.x - uP2.x;\n"
    "  float dz = pv.z - uP2.z;\n"
    "  float dist_xz = max(0.45, sqrt(dx * dx + dz * dz));\n"
    "  float inv_r = 1.0 / dist_xz;\n"
    "  float v_sc = vortex * dt * 1.8;\n"
    "  vel.x += (-dz * inv_r) * v_sc;\n"
    "  vel.z += (dx * inv_r) * v_sc;\n"
    "  float damp = max(0.0, 1.0 - drag * dt);\n"
    "  vel *= damp;\n"
    "  vec3 pos = pv.xyz + vel * dt;\n"
    "  if (bounce > 0.01 && pos.y < floor_y && vel.y < 0.0) {\n"
    "    pos.y = floor_y;\n"
    "    vel.y = -vel.y * bounce;\n"
    "    vel.x *= 0.85;\n"
    "    vel.z *= 0.85;\n"
    "  }\n"
    "  data[base + 0u] = vec4(pos, new_age);\n"
    "  data[base + 1u] = vec4(vel, vv.w);\n"
    "}\n";

static const char* g_gl_pbr_vs =
    "#version 330 core\n"
    "layout(location=0) in vec3 aPos;\n"
    "layout(location=1) in vec3 aNrm;\n"
    "layout(location=2) in vec2 aUv;\n"
    "layout(location=3) in vec4 aCol;\n"
    "layout(location=4) in uvec4 aJoints;\n"
    "layout(location=5) in vec4 aWeights;\n"
    "layout(std140) uniform FrameUBO {\n"
    "  mat4 view;\n"
    "  mat4 proj;\n"
    "  vec4 cam_pos_near;\n"
    "  vec4 sun_dir_int;\n"
    "  vec4 sun_col_far;\n"
    "  vec4 csm_meta;\n"
    "  vec4 csm_splits;\n"
    "  mat4 csm_vp[4];\n"
    "  ivec4 pt_shadow_idx;\n"
    "  vec4 pt_shadow_meta;\n"
    "  vec4 pt_shadow_pos_rad[4];\n"
    "  mat4 pt_shadow_vp[24];\n"
    "  mat4 skin_bones[128];\n"
    "};\n"
    "uniform mat4 uModel;\n"
    "uniform vec4 uAlbedoRough;\n"
    "uniform vec2 uUvScale;\n"
    "uniform uint uSkinOffset;\n"
    "uniform uint uSkinCount;\n"
    "out vec3 vWorldPos;\n"
    "out vec3 vWorldNormal;\n"
    "out vec2 vUv;\n"
    "out vec4 vCol;\n"
    "out float vViewZ;\n"
    "void main() {\n"
    "  vec4 p4 = vec4(aPos, 1.0);\n"
    "  vec3 n3 = aNrm;\n"
    "  float wsum = aWeights.x + aWeights.y + aWeights.z + aWeights.w;\n"
    "  if (uSkinCount > 0u && wsum > 0.001) {\n"
    "    float invw = 1.0 / wsum;\n"
    "    vec4 sp = vec4(0.0);\n"
    "    vec4 sn = vec4(0.0);\n"
    "    vec4 n4 = vec4(aNrm, 0.0);\n"
    "    for (int k = 0; k < 4; ++k) {\n"
    "      uint bi = min(uSkinOffset + aJoints[k], 127u);\n"
    "      float wk = aWeights[k] * invw;\n"
    "      sp += (skin_bones[bi] * p4) * wk;\n"
    "      sn += (skin_bones[bi] * n4) * wk;\n"
    "    }\n"
    "    p4 = vec4(sp.xyz, 1.0);\n"
    "    n3 = normalize(sn.xyz);\n"
    "  }\n"
    "  vec4 wp4 = uModel * p4;\n"
    "  vWorldPos = wp4.xyz;\n"
    "  vec4 vp4 = view * wp4;\n"
    "  gl_Position = proj * vp4;\n"
    "  vViewZ = -vp4.z;\n"
    "  vec3 m0 = uModel[0].xyz;\n"
    "  vec3 m1 = uModel[1].xyz;\n"
    "  vec3 m2 = uModel[2].xyz;\n"
    "  vec3 cf0 = cross(m1, m2);\n"
    "  vec3 cf1 = cross(m2, m0);\n"
    "  vec3 cf2 = cross(m0, m1);\n"
    "  float det_s = (dot(m0, cf0) < 0.0) ? -1.0 : 1.0;\n"
    "  vWorldNormal = normalize((cf0 * n3.x + cf1 * n3.y + cf2 * n3.z) * det_s);\n"
    "  vUv = vec2(aUv.x * (uUvScale.x > 0.0 ? uUvScale.x : 1.0),\n"
    "             aUv.y * (uUvScale.y > 0.0 ? uUvScale.y : 1.0));\n"
    "  vCol = vec4(aCol.rgb * uAlbedoRough.rgb, aCol.a);\n"
    "}\n";

static const char* g_gl_pbr_fs =
    "#version 330 core\n"
    "in vec3 vWorldPos;\n"
    "in vec3 vWorldNormal;\n"
    "in vec2 vUv;\n"
    "in vec4 vCol;\n"
    "in float vViewZ;\n"
    "layout(std140) uniform FrameUBO {\n"
    "  mat4 view;\n"
    "  mat4 proj;\n"
    "  vec4 cam_pos_near;\n"
    "  vec4 sun_dir_int;\n"
    "  vec4 sun_col_far;\n"
    "  vec4 csm_meta;\n"
    "  vec4 csm_splits;\n"
    "  mat4 csm_vp[4];\n"
    "  ivec4 pt_shadow_idx;\n"
    "  vec4 pt_shadow_meta;\n"
    "  vec4 pt_shadow_pos_rad[4];\n"
    "  mat4 pt_shadow_vp[24];\n"
    "  mat4 skin_bones[128];\n"
    "};\n"
    "uniform vec4 uAlbedoRough;\n"
    "uniform vec4 uEmitMetal;\n"
    "uniform float uAo;\n"
    "uniform int uHasNormalMap;\n"
    "uniform int uGeoView;\n"
    "uniform ivec4 uClusterMeta;\n"
    "uniform vec2 uClusterNearFar;\n"
    "uniform samplerBuffer uClusterLights;\n"
    "uniform usamplerBuffer uClusterCells;\n"
    "uniform usamplerBuffer uClusterIndices;\n"
    "uniform sampler2D uShadowAtlas;\n"
    "uniform sampler2D uPtShadowAtlas;\n"
    "uniform sampler2D uTexAlbedo;\n"
    "uniform sampler2D uTexNormal;\n"
    "uniform sampler2D uTexMR;\n"
    "uniform sampler2D uTexAO;\n"
    "uniform sampler2D uTexEmissive;\n"
    "out vec4 FragColor;\n"
    "vec3 evalBrdf(vec3 n, vec3 v, vec3 l, vec3 rad, vec3 alb, float rough, float metal, vec3 f0, float ndotv) {\n"
    "  float ndotl = max(dot(n, l), 0.0);\n"
    "  if (ndotl <= 0.0) return vec3(0.0);\n"
    "  vec3 h = normalize(v + l);\n"
    "  float ndoth = max(dot(n, h), 0.0);\n"
    "  float hdotv = max(dot(h, v), 0.0);\n"
    "  float a = rough * rough;\n"
    "  float a2 = a * a;\n"
    "  float dt = ndoth * ndoth * (a2 - 1.0) + 1.0;\n"
    "  float ndf = a2 / max(3.14159265 * dt * dt, 1e-6);\n"
    "  float rp1 = rough + 1.0;\n"
    "  float k = (rp1 * rp1) * 0.125;\n"
    "  float omk = 1.0 - k;\n"
    "  float g1 = ndotv / max(ndotv * omk + k, 1e-6);\n"
    "  float g2 = ndotl / max(ndotl * omk + k, 1e-6);\n"
    "  float geom = g1 * g2;\n"
    "  float fb = clamp(1.0 - hdotv, 0.0, 1.0);\n"
    "  float fb2 = fb * fb;\n"
    "  float fb5 = fb2 * fb2 * fb;\n"
    "  vec3 F = f0 + (vec3(1.0) - f0) * fb5;\n"
    "  vec3 spec = F * ((ndf * geom) / max(4.0 * ndotv * ndotl, 1e-4));\n"
    "  vec3 kD = (vec3(1.0) - F) * (1.0 - metal);\n"
    "  vec3 diff = (kD * alb) * (1.0 / 3.14159265);\n"
    "  return (diff + spec) * rad * ndotl;\n"
    "}\n"
    "void main() {\n"
    "  vec3 wn_raw = normalize(vWorldNormal);\n"
    "  vec3 dp1 = dFdx(vWorldPos);\n"
    "  vec3 dp2 = dFdy(vWorldPos);\n"
    "  vec3 dnx = dFdx(wn_raw);\n"
    "  vec3 dny = dFdy(wn_raw);\n"
    "  vec2 duv1 = dFdx(vUv);\n"
    "  vec2 duv2 = dFdy(vUv);\n"
    "  vec4 t_alb = texture(uTexAlbedo, vUv);\n"
    "  vec4 t_nrm = texture(uTexNormal, vUv);\n"
    "  vec4 t_mr  = texture(uTexMR, vUv);\n"
    "  vec4 t_ao  = texture(uTexAO, vUv);\n"
    "  vec4 t_em  = texture(uTexEmissive, vUv);\n"
    "  vec3 albedo = vCol.rgb * t_alb.rgb;\n"
    "  float rough = clamp(uAlbedoRough.w * t_mr.g, 0.045, 1.0);\n"
    "  float metal = clamp(uEmitMetal.w * t_mr.b, 0.0, 1.0);\n"
    "  float ao = clamp(uAo * t_ao.r, 0.0, 1.0);\n"
    "  vec3 emission = uEmitMetal.rgb * t_em.rgb;\n"
    "  vec3 n = wn_raw;\n"
    "  if (uHasNormalMap != 0) {\n"
    "    vec3 dp2perp = cross(dp2, wn_raw);\n"
    "    vec3 dp1perp = cross(wn_raw, dp1);\n"
    "    vec3 T_raw = dp2perp * duv1.x + dp1perp * duv2.x;\n"
    "    vec3 B_raw = dp2perp * duv1.y + dp1perp * duv2.y;\n"
    "    float invmax = max(max(dot(T_raw, T_raw), dot(B_raw, B_raw)), 1e-8);\n"
    "    float inv_len = 1.0 / sqrt(invmax);\n"
    "    vec3 T = T_raw * inv_len;\n"
    "    vec3 B = B_raw * inv_len;\n"
    "    vec3 nm_ts = t_nrm.rgb * 2.0 - vec3(1.0);\n"
    "    n = normalize(T * nm_ts.x + B * nm_ts.y + wn_raw * nm_ts.z);\n"
    "  }\n"
    "  vec3 v = normalize(cam_pos_near.xyz - vWorldPos);\n"
    "  float ndotv = max(dot(n, v), 1e-4);\n"
    "  vec3 f0 = mix(vec3(0.04), albedo, metal);\n"
    "  vec3 sun_dir = normalize(sun_dir_int.xyz);\n"
    "  float sun_int = sun_dir_int.w;\n"
    "  vec3 sun_col = sun_col_far.rgb;\n"
    "  float sres = max(csm_meta.x, 1.0);\n"
    "  float dbias = csm_meta.y;\n"
    "  int c_idx = 3;\n"
    "  if (vViewZ <= csm_splits.z) c_idx = 2;\n"
    "  if (vViewZ <= csm_splits.y) c_idx = 1;\n"
    "  if (vViewZ <= csm_splits.x) c_idx = 0;\n"
    "  float ndotl_sun = clamp(dot(n, sun_dir), 0.0, 1.0);\n"
    "  float norm_off = 0.03 * (1.0 - ndotl_sun) + 0.01;\n"
    "  vec3 wp_biased = vWorldPos + n * norm_off;\n"
    "  vec4 lclip = csm_vp[c_idx] * vec4(wp_biased, 1.0);\n"
    "  float lu = lclip.x * 0.5 + 0.5;\n"
    "  float lv = lclip.y * 0.5 + 0.5;\n"
    "  float lz = lclip.z;\n"
    "  float vis = 1.0;\n"
    "  if (lu >= 0.0 && lu <= 1.0 && lv >= 0.0 && lv <= 1.0 && lz > 0.0 && lz < 1.0) {\n"
    "    float qx = ((c_idx & 1) == 1) ? 0.5 : 0.0;\n"
    "    float qy = (c_idx > 1) ? 0.5 : 0.0;\n"
    "    float atlas_u = qx + lu * 0.5;\n"
    "    float atlas_v = qy + lv * 0.5;\n"
    "    float texel_step = 0.5 / sres;\n"
    "    float bias = max(dbias * (1.0 - ndotl_sun), 0.0008);\n"
    "    float sum = 0.0;\n"
    "    for (int dy = -1; dy <= 1; ++dy) {\n"
    "      for (int dx = -1; dx <= 1; ++dx) {\n"
    "        float su = clamp(atlas_u + float(dx) * texel_step, qx + 0.5 * texel_step, qx + 0.5 - 0.5 * texel_step);\n"
    "        float sv = clamp(atlas_v + float(dy) * texel_step, qy + 0.5 * texel_step, qy + 0.5 - 0.5 * texel_step);\n"
    "        float map_d = textureLod(uShadowAtlas, vec2(su, sv), 0.0).r;\n"
    "        sum += ((lz - bias) <= map_d) ? (1.0 / 9.0) : 0.0;\n"
    "      }\n"
    "    }\n"
    "    vis = sum;\n"
    "  }\n"
    "  vec3 lo = evalBrdf(n, v, sun_dir, sun_col * (sun_int * vis), albedo, rough, metal, f0, ndotv);\n"
    "  if (uClusterMeta.x > 0) {\n"
    "    float sw = max(csm_meta.z, 1.0);\n"
    "    float sh = max(csm_meta.w, 1.0);\n"
    "    float nx = clamp(gl_FragCoord.x / sw, 0.0, 0.999);\n"
    "    float ny = clamp((sh - gl_FragCoord.y) / sh, 0.0, 0.999);\n"
    "    float near_z = max(uClusterNearFar.x, 0.05);\n"
    "    float far_z  = max(uClusterNearFar.y, 1.0);\n"
    "    float zt = clamp(log(max(vViewZ, near_z) / near_z) / log(far_z / near_z), 0.0, 0.999);\n"
    "    int icx = int(floor(nx * float(uClusterMeta.y)));\n"
    "    int icy = int(floor(ny * float(uClusterMeta.z)));\n"
    "    int icz = int(floor(zt * float(uClusterMeta.w)));\n"
    "    int cell_idx = (icz * uClusterMeta.z + icy) * uClusterMeta.y + icx;\n"
    "    uvec2 cell = texelFetch(uClusterCells, cell_idx).xy;\n"
    "    float pt_fres = max(pt_shadow_meta.x, 1.0);\n"
    "    float pt_dbias = pt_shadow_meta.y;\n"
    "    for (uint i = 0u; i < cell.y; ++i) {\n"
    "      uint lidx = texelFetch(uClusterIndices, int(cell.x + i)).x;\n"
    "      vec4 pr  = texelFetch(uClusterLights, int(lidx * 2u + 0u));\n"
    "      vec4 ci4 = texelFetch(uClusterLights, int(lidx * 2u + 1u));\n"
    "      vec3 delta = pr.xyz - vWorldPos;\n"
    "      float dist2 = dot(delta, delta);\n"
    "      float dist = sqrt(max(dist2, 1e-4));\n"
    "      float lrad_max = max(pr.w, 0.1);\n"
    "      float ratio = dist / lrad_max;\n"
    "      float r2 = ratio * ratio;\n"
    "      float win = max(1.0 - r2 * r2, 0.0);\n"
    "      float atten = (win * win) / (dist2 + 1.0);\n"
    "      vec3 ldir = delta / dist;\n"
    "      int sh_slot = -1;\n"
    "      int li_i = int(lidx);\n"
    "      if (pt_shadow_idx.x == li_i) sh_slot = 0;\n"
    "      else if (pt_shadow_idx.y == li_i) sh_slot = 1;\n"
    "      else if (pt_shadow_idx.z == li_i) sh_slot = 2;\n"
    "      else if (pt_shadow_idx.w == li_i) sh_slot = 3;\n"
    "      float pt_vis = 1.0;\n"
    "      if (sh_slot >= 0) {\n"
    "        float ndotl_pt = clamp(dot(n, ldir), 0.0, 1.0);\n"
    "        vec3 wp_ptb = vWorldPos + n * (0.035 * (1.0 - ndotl_pt) + 0.015);\n"
    "        vec3 d_pt = wp_ptb - pr.xyz;\n"
    "        float ax = abs(d_pt.x), ay = abs(d_pt.y), az = abs(d_pt.z);\n"
    "        int face_i = 0;\n"
    "        if (ax >= ay && ax >= az) face_i = (d_pt.x >= 0.0) ? 0 : 1;\n"
    "        else if (ay >= ax && ay >= az) face_i = (d_pt.y >= 0.0) ? 2 : 3;\n"
    "        else face_i = (d_pt.z >= 0.0) ? 4 : 5;\n"
    "        vec4 pclip = pt_shadow_vp[sh_slot * 6 + face_i] * vec4(wp_ptb, 1.0);\n"
    "        if (pclip.w > 1e-5) {\n"
    "          float piw = 1.0 / pclip.w;\n"
    "          float plu = (pclip.x * piw) * 0.5 + 0.5;\n"
    "          float plv = (pclip.y * piw) * 0.5 + 0.5;\n"
    "          float plz = pclip.z * piw;\n"
    "          if (plu >= 0.0 && plu <= 1.0 && plv >= 0.0 && plv <= 1.0 && plz > 0.0 && plz < 1.0) {\n"
    "            float tile_w = 1.0 / 6.0;\n"
    "            float tile_h = 1.0 / 4.0;\n"
    "            float tx0 = float(face_i) * tile_w;\n"
    "            float ty0 = float(sh_slot) * tile_h;\n"
    "            float pt_au = tx0 + plu * tile_w;\n"
    "            float pt_av = ty0 + plv * tile_h;\n"
    "            float step_u = tile_w / pt_fres;\n"
    "            float step_v = tile_h / pt_fres;\n"
    "            float pt_bias = max(pt_dbias * (1.0 - ndotl_pt), 0.00008);\n"
    "            float psum = 0.0;\n"
    "            for (int dy = -1; dy <= 1; ++dy) {\n"
    "              for (int dx = -1; dx <= 1; ++dx) {\n"
    "                float psu = clamp(pt_au + float(dx) * step_u, tx0 + 0.5 * step_u, tx0 + tile_w - 0.5 * step_u);\n"
    "                float psv = clamp(pt_av + float(dy) * step_v, ty0 + 0.5 * step_v, ty0 + tile_h - 0.5 * step_v);\n"
    "                float pmap_d = textureLod(uPtShadowAtlas, vec2(psu, psv), 0.0).r;\n"
    "                psum += ((plz - pt_bias) <= pmap_d) ? (1.0 / 9.0) : 0.0;\n"
    "              }\n"
    "            }\n"
    "            pt_vis = psum;\n"
    "          }\n"
    "        }\n"
    "      }\n"
    "      vec3 lrad = ci4.rgb * (ci4.a * atten * pt_vis);\n"
    "      lo += evalBrdf(n, v, ldir, lrad, albedo, rough, metal, f0, ndotv);\n"
    "    }\n"
    "  }\n"
    "  float hemi = n.y * 0.5 + 0.5;\n"
    "  vec3 sky = mix(vec3(0.05, 0.05, 0.06), vec3(0.14, 0.18, 0.25), hemi);\n"
    "  vec3 amb = sky * albedo * ((1.0 - metal * 0.65) * ao);\n"
    "  vec3 hdr_total = amb + lo + emission;\n"
    "  vec3 final_hdr = hdr_total;\n"
    "  if (uGeoView == 1) {\n"
    "    vec3 clay_k = vec3(0.453459, 0.786000, 0.423228);\n"
    "    float clay_d = clamp(dot(n, clay_k), 0.0, 1.0);\n"
    "    float clay_l = 0.22 + clay_d * 0.65 + (n.y * 0.5 + 0.5) * 0.20;\n"
    "    final_hdr = vec3(0.46, 0.45, 0.44) * clay_l;\n"
    "  } else if (uGeoView == 2) {\n"
    "    final_hdr = clamp(n * 0.5 + vec3(0.5), 0.0, 1.0);\n"
    "  } else if (uGeoView == 3) {\n"
    "    float slope_v = 1.0 - clamp(n.y, 0.0, 1.0);\n"
    "    float st1 = clamp(slope_v * 2.0, 0.0, 1.0);\n"
    "    float st2 = clamp((slope_v - 0.5) * 2.0, 0.0, 1.0);\n"
    "    vec3 slope_low = mix(vec3(0.10, 0.68, 0.30), vec3(0.92, 0.72, 0.15), st1);\n"
    "    final_hdr = mix(slope_low, vec3(0.90, 0.15, 0.12), st2);\n"
    "  } else if (uGeoView == 4) {\n"
    "    float curv_num = dot(dnx, dp1) + dot(dny, dp2);\n"
    "    float curv_den = max(sqrt(dot(dp1, dp1) + dot(dp2, dp2)), 1e-4);\n"
    "    float curv_k = clamp((curv_num / curv_den) * 2.0, -1.0, 1.0);\n"
    "    vec3 curv_raw = vec3(0.35, 0.35, 0.38) + vec3(0.60, 0.10, -0.26) * max(curv_k, 0.0) + vec3(-0.25, 0.15, 0.57) * max(-curv_k, 0.0);\n"
    "    final_hdr = clamp(curv_raw, 0.0, 1.0);\n"
    "  }\n"
    "  FragColor = vec4(final_hdr, 1.0);\n"
    "}\n";

static void alloc_offscreen_cpu_buffers(rmj_gl_backend* gl) {
    rmj_free(RMJ_MEM_OPENGL, gl->color_rgba8);
    rmj_free(RMJ_MEM_OPENGL, gl->hdr_rgb);
    rmj_free(RMJ_MEM_OPENGL, gl->hdr_rgba_readback);
    rmj_free(RMJ_MEM_OPENGL, gl->depth_buf);
    for (u32 c = 0; c < RMJ_CSM_MAX_CASCADES; ++c) {
        rmj_free(RMJ_MEM_OPENGL, gl->shadow_depths[c]);
        gl->shadow_depths[c] = NULL;
    }
    rmj_free(RMJ_MEM_OPENGL, gl->pt_shadow_atlas_cpu);
    gl->pt_shadow_atlas_cpu = NULL;

    size_t px = (size_t)gl->width * gl->height;
    gl->color_rgba8 = (u8*)rmj_calloc(RMJ_MEM_OPENGL, px * 4, 1);
    gl->hdr_rgb = (f32*)rmj_calloc(RMJ_MEM_OPENGL, px * 3, sizeof(f32));
    gl->hdr_rgba_readback = (f32*)rmj_calloc(RMJ_MEM_OPENGL, px * 4, sizeof(f32));
    gl->depth_buf = (f32*)rmj_alloc(RMJ_MEM_OPENGL, px * sizeof(f32));
    u32 sres = gl->shadow_res ? gl->shadow_res : RMJ_CSM_DEFAULT_RES;
    gl->shadow_res = sres;
    u32 pt_res = gl->pt_shadow_res ? gl->pt_shadow_res : RMJ_CLAMP(sres / 2U, 64U, RMJ_PT_SHADOW_DEFAULT_RES);
    gl->pt_shadow_res = pt_res;
    for (u32 c = 0; c < RMJ_CSM_MAX_CASCADES; ++c) {
        gl->shadow_depths[c] = (f32*)rmj_alloc(RMJ_MEM_OPENGL, (size_t)sres * sres * sizeof(f32));
    }
    gl->pt_shadow_atlas_cpu = (f32*)rmj_alloc(
        RMJ_MEM_OPENGL,
        (size_t)(pt_res * RMJ_PT_SHADOW_FACES) * (size_t)(pt_res * RMJ_PT_SHADOW_MAX_LIGHTS) * sizeof(f32)
    );
}

static GLuint create_solid_gl_tex(u8 r, u8 g, u8 b, u8 a) {
    GLuint tex = 0;
    u8 px[4] = {r, g, b, a};
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
    return tex;
}

static bool init_gl_objects(rmj_gl_backend* gl) {
    gl->prog_mesh = link_program(g_gl_mesh_vs, g_gl_mesh_fs);
    gl->prog_fs = link_program(g_gl_fs_vs, g_gl_fs_fs);
    gl->prog_shadow = link_program(g_gl_shadow_vs, g_gl_shadow_fs);
    gl->prog_pbr = link_program(g_gl_pbr_vs, g_gl_pbr_fs);
    gl->prog_tonemap = link_program(g_gl_tonemap_vs, g_gl_tonemap_fs);

    glGenVertexArrays(1, &gl->vao);
    glGenBuffers(1, &gl->vbo);
    glGenBuffers(1, &gl->ibo);
    glGenTextures(1, &gl->pt_tex);

    glBindTexture(GL_TEXTURE_2D, gl->pt_tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

    gl->tex_default_white = create_solid_gl_tex(255, 255, 255, 255);
    gl->tex_default_normal = create_solid_gl_tex(128, 128, 255, 255);

    /* UBO + Cluster TBOs (Pure OpenGL 3.3 Core) */
    glGenBuffers(1, &gl->ubo_frame);
    glBindBuffer(GL_UNIFORM_BUFFER, gl->ubo_frame);
    glBufferData(GL_UNIFORM_BUFFER, sizeof(rmj_gl_frame_ubo), NULL, GL_DYNAMIC_DRAW);

    glGenBuffers(1, &gl->tbo_lights_buf);
    glBindBuffer(GL_TEXTURE_BUFFER, gl->tbo_lights_buf);
    glBufferData(GL_TEXTURE_BUFFER, sizeof(rmj_gpu_light) * RMJ_MAX_GPU_LIGHTS, NULL, GL_DYNAMIC_DRAW);
    glGenTextures(1, &gl->tbo_lights_tex);
    glBindTexture(GL_TEXTURE_BUFFER, gl->tbo_lights_tex);
    glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA32F, gl->tbo_lights_buf);

    glGenBuffers(1, &gl->tbo_cells_buf);
    glBindBuffer(GL_TEXTURE_BUFFER, gl->tbo_cells_buf);
    glBufferData(GL_TEXTURE_BUFFER, sizeof(rmj_cluster_cell) * RMJ_CLUSTER_COUNT, NULL, GL_DYNAMIC_DRAW);
    glGenTextures(1, &gl->tbo_cells_tex);
    glBindTexture(GL_TEXTURE_BUFFER, gl->tbo_cells_tex);
    glTexBuffer(GL_TEXTURE_BUFFER, GL_RG32UI, gl->tbo_cells_buf);

    glGenBuffers(1, &gl->tbo_indices_buf);
    glBindBuffer(GL_TEXTURE_BUFFER, gl->tbo_indices_buf);
    glBufferData(GL_TEXTURE_BUFFER, sizeof(u32) * RMJ_CLUSTER_MAX_INDICES, NULL, GL_DYNAMIC_DRAW);
    glGenTextures(1, &gl->tbo_indices_tex);
    glBindTexture(GL_TEXTURE_BUFFER, gl->tbo_indices_tex);
    glTexBuffer(GL_TEXTURE_BUFFER, GL_R32UI, gl->tbo_indices_buf);

    /* CSM 2x2 Shadow Atlas FBO */
    u32 sres = gl->shadow_res ? gl->shadow_res : RMJ_CSM_DEFAULT_RES;
    glGenFramebuffers(1, &gl->shadow_fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, gl->shadow_fbo);
    glGenTextures(1, &gl->shadow_tex);
    glBindTexture(GL_TEXTURE_2D, gl->shadow_tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT32F, (GLsizei)(sres * 2U), (GLsizei)(sres * 2U),
                 0, GL_DEPTH_COMPONENT, GL_FLOAT, NULL);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, gl->shadow_tex, 0);
    glDrawBuffer(GL_NONE);
    glReadBuffer(GL_NONE);

    /* Point-Light 6x4 Omnidirectional Shadow Atlas FBO */
    u32 pt_res = gl->pt_shadow_res ? gl->pt_shadow_res : RMJ_CLAMP(sres / 2U, 64U, RMJ_PT_SHADOW_DEFAULT_RES);
    gl->pt_shadow_res = pt_res;
    glGenFramebuffers(1, &gl->pt_shadow_fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, gl->pt_shadow_fbo);
    glGenTextures(1, &gl->pt_shadow_tex);
    glBindTexture(GL_TEXTURE_2D, gl->pt_shadow_tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT32F,
                 (GLsizei)(pt_res * RMJ_PT_SHADOW_FACES),
                 (GLsizei)(pt_res * RMJ_PT_SHADOW_MAX_LIGHTS),
                 0, GL_DEPTH_COMPONENT, GL_FLOAT, NULL);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, gl->pt_shadow_tex, 0);
    glDrawBuffer(GL_NONE);
    glReadBuffer(GL_NONE);

    /* HDR RGBA16F Offscreen Target */
    glGenFramebuffers(1, &gl->hdr_fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, gl->hdr_fbo);
    glGenTextures(1, &gl->hdr_tex);
    glBindTexture(GL_TEXTURE_2D, gl->hdr_tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, (GLsizei)gl->width, (GLsizei)gl->height,
                 0, GL_RGBA, GL_HALF_FLOAT, NULL);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, gl->hdr_tex, 0);

    glGenRenderbuffers(1, &gl->hdr_depth_rb);
    glBindRenderbuffer(GL_RENDERBUFFER, gl->hdr_depth_rb);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, (GLsizei)gl->width, (GLsizei)gl->height);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, gl->hdr_depth_rb);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);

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

    GLint maj = 0, min = 0;
    glGetIntegerv(GL_MAJOR_VERSION, &maj);
    glGetIntegerv(GL_MINOR_VERSION, &min);
    if (glGetError() != GL_NO_ERROR || maj <= 0) {
        maj = 3;
        min = 3;
    }
    gl->caps.api_version_major = (u32)maj;
    gl->caps.api_version_minor = (u32)min;
    gl->pfn_dispatch_compute = (PFNGLDISPATCHCOMPUTEPROC)glXGetProcAddressARB((const GLubyte*)"glDispatchCompute");
    gl->pfn_memory_barrier = (PFNGLMEMORYBARRIERPROC)glXGetProcAddressARB((const GLubyte*)"glMemoryBarrier");
    if ((maj > 4 || (maj == 4 && min >= 3)) && gl->pfn_dispatch_compute && gl->pfn_memory_barrier) {
        gl->prog_particle_cs = link_compute_program(g_gl_particle_sim_cs);
        if (gl->prog_particle_cs != 0) {
            glGenBuffers(1, &gl->ssbo_particles);
            gl->caps.supports_compute = (gl->ssbo_particles != 0);
            if (gl->caps.supports_compute) {
                RMJ_LOGI("opengl", "Created GL %d.%d GPU compute particle pipeline", maj, min);
            }
        }
        gl->prog_pathtrace_cs = link_compute_program(rmj_spv_get_pathtrace_glsl430());
        if (gl->prog_pathtrace_cs != 0) {
            glGenBuffers(6, gl->pt_ssbos);
            RMJ_LOGI("opengl", "Created GL %d.%d GPU compute SAH-BVH path tracer pipeline", maj, min);
        }
        gl->prog_erode_cs = link_compute_program(rmj_spv_get_terrain_erode_glsl430());
        if (gl->prog_erode_cs != 0) {
            glGenBuffers(2, gl->erode_ssbos);
            RMJ_LOGI("opengl", "Created GL %d.%d GPU compute terrain erosion pipeline", maj, min);
        }
    }

    return gl->prog_mesh != 0 && gl->prog_fs != 0 && gl->prog_shadow != 0 &&
           gl->prog_pbr != 0 && gl->prog_tonemap != 0;
}

rmj_gl_backend* rmj_gl_backend_create(const rmj_rhi_desc* desc, rmj_gpu_caps* out_caps) {
    if (!desc) return NULL;
    rmj_gl_backend* gl = (rmj_gl_backend*)rmj_calloc(RMJ_MEM_OPENGL, 1, sizeof(rmj_gl_backend));
    if (!gl) return NULL;

    gl->window = desc->window;
    gl->width = desc->width ? desc->width : 1280;
    gl->height = desc->height ? desc->height : 720;
    gl->shadow_res = desc->shadow_res ? desc->shadow_res : RMJ_CSM_DEFAULT_RES;
    gl->pt_shadow_res = RMJ_CLAMP(gl->shadow_res / 2U, 64U, RMJ_PT_SHADOW_DEFAULT_RES);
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
                    if (out_caps) *out_caps = gl->caps;
                    RMJ_LOGI("opengl", "Initialized %s (%ux%u, compute=%s)", gl->caps.device_name, gl->width, gl->height,
                             gl->caps.supports_compute ? "yes" : "no");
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
        rmj_gl_backend_destroy(gl);
        return NULL;
    }
    gl->ctx = glXCreateContext(gl->dpy, vi, NULL, GL_TRUE);
    XFree(vi);
    if (!gl->ctx) {
        RMJ_LOGE("opengl", "glXCreateContext failed");
        rmj_gl_backend_destroy(gl);
        return NULL;
    }
    glXMakeCurrent(gl->dpy, gl->xwin, gl->ctx);

    const char* renderer = (const char*)glGetString(GL_RENDERER);
    snprintf(gl->caps.device_name, sizeof(gl->caps.device_name), "OpenGL: %s", renderer ? renderer : "Unknown");
    init_gl_objects(gl);

    if (out_caps) *out_caps = gl->caps;
    RMJ_LOGI("opengl", "Initialized %s (compute=%s)", gl->caps.device_name,
             gl->caps.supports_compute ? "yes" : "no");
    return gl;
}

void rmj_gl_backend_destroy(rmj_gl_backend* gl) {
    if (!gl) return;
    if (!gl->use_sw_raster && gl->dpy && gl->ctx) {
        GLXDrawable draw = gl->headless ? (GLXDrawable)gl->pbuf : (GLXDrawable)gl->xwin;
        glXMakeCurrent(gl->dpy, draw, gl->ctx);
        for (u32 i = 0; i < RMJ_GL_TEX_CACHE_CAP; ++i) {
            if (gl->tex_cache[i].used && gl->tex_cache[i].gl_tex) {
                glDeleteTextures(1, &gl->tex_cache[i].gl_tex);
            }
        }
        if (gl->tex_default_white) glDeleteTextures(1, &gl->tex_default_white);
        if (gl->tex_default_normal) glDeleteTextures(1, &gl->tex_default_normal);
        if (gl->hdr_depth_rb) glDeleteRenderbuffers(1, &gl->hdr_depth_rb);
        if (gl->hdr_tex) glDeleteTextures(1, &gl->hdr_tex);
        if (gl->hdr_fbo) glDeleteFramebuffers(1, &gl->hdr_fbo);
        if (gl->pt_shadow_tex) glDeleteTextures(1, &gl->pt_shadow_tex);
        if (gl->pt_shadow_fbo) glDeleteFramebuffers(1, &gl->pt_shadow_fbo);
        if (gl->shadow_tex) glDeleteTextures(1, &gl->shadow_tex);
        if (gl->shadow_fbo) glDeleteFramebuffers(1, &gl->shadow_fbo);
        if (gl->tbo_indices_tex) glDeleteTextures(1, &gl->tbo_indices_tex);
        if (gl->tbo_indices_buf) glDeleteBuffers(1, &gl->tbo_indices_buf);
        if (gl->tbo_cells_tex) glDeleteTextures(1, &gl->tbo_cells_tex);
        if (gl->tbo_cells_buf) glDeleteBuffers(1, &gl->tbo_cells_buf);
        if (gl->tbo_lights_tex) glDeleteTextures(1, &gl->tbo_lights_tex);
        if (gl->tbo_lights_buf) glDeleteBuffers(1, &gl->tbo_lights_buf);
        if (gl->ubo_frame) glDeleteBuffers(1, &gl->ubo_frame);
        if (gl->fbo_depth) glDeleteRenderbuffers(1, &gl->fbo_depth);
        if (gl->fbo_color) glDeleteTextures(1, &gl->fbo_color);
        if (gl->fbo) glDeleteFramebuffers(1, &gl->fbo);
        if (gl->pt_tex) glDeleteTextures(1, &gl->pt_tex);
        for (u32 i = 0; i < 6U; ++i) {
            if (gl->pt_ssbos[i]) glDeleteBuffers(1, &gl->pt_ssbos[i]);
        }
        for (u32 i = 0; i < 2U; ++i) {
            if (gl->erode_ssbos[i]) glDeleteBuffers(1, &gl->erode_ssbos[i]);
        }
        if (gl->ssbo_particles) glDeleteBuffers(1, &gl->ssbo_particles);
        if (gl->ibo) glDeleteBuffers(1, &gl->ibo);
        if (gl->vbo) glDeleteBuffers(1, &gl->vbo);
        if (gl->vao) glDeleteVertexArrays(1, &gl->vao);
        if (gl->prog_erode_cs) glDeleteProgram(gl->prog_erode_cs);
        if (gl->prog_pathtrace_cs) glDeleteProgram(gl->prog_pathtrace_cs);
        if (gl->prog_particle_cs) glDeleteProgram(gl->prog_particle_cs);
        if (gl->prog_tonemap) glDeleteProgram(gl->prog_tonemap);
        if (gl->prog_pbr) glDeleteProgram(gl->prog_pbr);
        if (gl->prog_shadow) glDeleteProgram(gl->prog_shadow);
        if (gl->prog_mesh) glDeleteProgram(gl->prog_mesh);
        if (gl->prog_fs) glDeleteProgram(gl->prog_fs);
        glXMakeCurrent(gl->dpy, None, NULL);
        glXDestroyContext(gl->dpy, gl->ctx);
        if (gl->pbuf) glXDestroyPbuffer(gl->dpy, gl->pbuf);
        if (gl->owns_dpy) XCloseDisplay(gl->dpy);
    }
    rmj_free(RMJ_MEM_OPENGL, gl->pt_ml_scratch);
    rmj_free(RMJ_MEM_OPENGL, gl->color_rgba8);
    rmj_free(RMJ_MEM_OPENGL, gl->hdr_rgb);
    rmj_free(RMJ_MEM_OPENGL, gl->hdr_rgba_readback);
    rmj_free(RMJ_MEM_OPENGL, gl->depth_buf);
    for (u32 c = 0; c < RMJ_CSM_MAX_CASCADES; ++c) {
        rmj_free(RMJ_MEM_OPENGL, gl->shadow_depths[c]);
    }
    rmj_free(RMJ_MEM_OPENGL, gl->pt_shadow_atlas_cpu);
    rmj_free(RMJ_MEM_OPENGL, gl);
}

bool rmj_gl_backend_resize(rmj_gl_backend* gl, u32 width, u32 height) {
    if (!gl || width == 0 || height == 0) return false;
    gl->width = width;
    gl->height = height;
    alloc_offscreen_cpu_buffers(gl);

    if (!gl->use_sw_raster && gl->dpy && gl->ctx) {
        GLXDrawable draw = gl->headless ? (GLXDrawable)gl->pbuf : (GLXDrawable)gl->xwin;
        glXMakeCurrent(gl->dpy, draw, gl->ctx);
        if (gl->hdr_tex) {
            glBindTexture(GL_TEXTURE_2D, gl->hdr_tex);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, (GLsizei)width, (GLsizei)height,
                         0, GL_RGBA, GL_HALF_FLOAT, NULL);
        }
        if (gl->hdr_depth_rb) {
            glBindRenderbuffer(GL_RENDERBUFFER, gl->hdr_depth_rb);
            glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, (GLsizei)width, (GLsizei)height);
        }
        if (gl->headless && gl->fbo_color) {
            glBindTexture(GL_TEXTURE_2D, gl->fbo_color);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, (GLsizei)width, (GLsizei)height,
                         0, GL_RGBA, GL_UNSIGNED_BYTE, NULL);
            glBindRenderbuffer(GL_RENDERBUFFER, gl->fbo_depth);
            glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, (GLsizei)width, (GLsizei)height);
        }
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

static rmj_vertex sw_skin_vertex(
    const rmj_vertex* src,
    const rmj_backend_frame_params* frame,
    const rmj_vk_draw_item* it
) {
    rmj_vertex out = *src;
    if (!frame || !frame->skin_matrices || it->skin_count == 0U || frame->skin_matrix_count == 0U) {
        return out;
    }
    f32 wsum = src->weights.x + src->weights.y + src->weights.z + src->weights.w;
    if (wsum <= 0.001f) return out;
    f32 invw = 1.0f / wsum;
    const f32 w[4] = {
        src->weights.x * invw, src->weights.y * invw,
        src->weights.z * invw, src->weights.w * invw
    };
    rmj_vec3 sp = rmj_v3(0.0f, 0.0f, 0.0f);
    rmj_vec3 sn = rmj_v3(0.0f, 0.0f, 0.0f);
    for (u32 k = 0; k < 4U; ++k) {
        if (w[k] <= 0.0f) continue;
        u32 bi = it->skin_offset + (u32)src->joints[k];
        if (bi >= frame->skin_matrix_count) bi = frame->skin_matrix_count - 1U;
        if (bi >= 128U) bi = 127U;
        const rmj_mat4 m = frame->skin_matrices[bi];
        rmj_vec4 tp = rmj_mat4_mul_v4(m, rmj_v4(src->pos.x, src->pos.y, src->pos.z, 1.0f));
        rmj_vec4 tn = rmj_mat4_mul_v4(m, rmj_v4(src->normal.x, src->normal.y, src->normal.z, 0.0f));
        sp = rmj_v3_add(sp, rmj_v3_scale(rmj_v3(tp.x, tp.y, tp.z), w[k]));
        sn = rmj_v3_add(sn, rmj_v3_scale(rmj_v3(tn.x, tn.y, tn.z), w[k]));
    }
    out.pos = sp;
    if (rmj_v3_len_sq(sn) > 1e-8f) out.normal = rmj_v3_norm(sn);
    return out;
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

            gl->hdr_rgb[idx * 3 + 0] = cr;
            gl->hdr_rgb[idx * 3 + 1] = cg;
            gl->hdr_rgb[idx * 3 + 2] = cb;
        }
    }
}

static const rmj_backend_tex_ref* find_gl_tex(const rmj_backend_frame_params* frame, u32 tex_id) {
    if (!frame || !frame->textures || tex_id == 0) return NULL;
    for (u32 i = 0; i < frame->texture_count; ++i) {
        if (frame->textures[i].id == tex_id) return &frame->textures[i];
    }
    return NULL;
}

static rmj_vec4 sample_gl_tex(const rmj_backend_tex_ref* tr, f32 u, f32 v, rmj_vec4 fallback) {
    if (!tr || !tr->rgba8 || tr->width == 0 || tr->height == 0) return fallback;
    f32 fu = u - floorf(u);
    f32 fv = v - floorf(v);
    f32 fx = fu * (f32)tr->width - 0.5f;
    f32 fy = fv * (f32)tr->height - 0.5f;
    int x0 = (int)floorf(fx);
    int y0 = (int)floorf(fy);
    f32 tx = fx - (f32)x0;
    f32 ty = fy - (f32)y0;
    int w = (int)tr->width;
    int h = (int)tr->height;
    int ix0 = ((x0 % w) + w) % w;
    int iy0 = ((y0 % h) + h) % h;
    int ix1 = (ix0 + 1) % w;
    int iy1 = (iy0 + 1) % h;

    const u8* p00 = tr->rgba8 + ((size_t)iy0 * (size_t)w + (size_t)ix0) * 4;
    const u8* p10 = tr->rgba8 + ((size_t)iy0 * (size_t)w + (size_t)ix1) * 4;
    const u8* p01 = tr->rgba8 + ((size_t)iy1 * (size_t)w + (size_t)ix0) * 4;
    const u8* p11 = tr->rgba8 + ((size_t)iy1 * (size_t)w + (size_t)ix1) * 4;

    rmj_vec4 out;
    f32 w00 = (1.0f - tx) * (1.0f - ty);
    f32 w10 = tx * (1.0f - ty);
    f32 w01 = (1.0f - tx) * ty;
    f32 w11 = tx * ty;
    const f32 inv255 = 1.0f / 255.0f;
    out.x = ((f32)p00[0] * w00 + (f32)p10[0] * w10 + (f32)p01[0] * w01 + (f32)p11[0] * w11) * inv255;
    out.y = ((f32)p00[1] * w00 + (f32)p10[1] * w10 + (f32)p01[1] * w01 + (f32)p11[1] * w11) * inv255;
    out.z = ((f32)p00[2] * w00 + (f32)p10[2] * w10 + (f32)p01[2] * w01 + (f32)p11[2] * w11) * inv255;
    out.w = ((f32)p00[3] * w00 + (f32)p10[3] * w10 + (f32)p01[3] * w01 + (f32)p11[3] * w11) * inv255;
    return out;
}

static void sw_raster_shadow_triangle_tile(
    f32* depth_out,
    u32 stride,
    u32 tx0,
    u32 ty0,
    u32 res,
    rmj_mat4 lmvp,
    const rmj_vertex* v0,
    const rmj_vertex* v1,
    const rmj_vertex* v2
) {
    rmj_vec4 c0 = rmj_mat4_mul_v4(lmvp, rmj_v4(v0->pos.x, v0->pos.y, v0->pos.z, 1.0f));
    rmj_vec4 c1 = rmj_mat4_mul_v4(lmvp, rmj_v4(v1->pos.x, v1->pos.y, v1->pos.z, 1.0f));
    rmj_vec4 c2 = rmj_mat4_mul_v4(lmvp, rmj_v4(v2->pos.x, v2->pos.y, v2->pos.z, 1.0f));
    if (fabsf(c0.w) < 1e-5f || fabsf(c1.w) < 1e-5f || fabsf(c2.w) < 1e-5f) return;
    if (c0.w <= 0.0f && c1.w <= 0.0f && c2.w <= 0.0f) return;

    f32 x0 = (c0.x / c0.w * 0.5f + 0.5f) * (f32)res;
    f32 y0 = (c0.y / c0.w * 0.5f + 0.5f) * (f32)res;
    f32 z0 = c0.z / c0.w;

    f32 x1 = (c1.x / c1.w * 0.5f + 0.5f) * (f32)res;
    f32 y1 = (c1.y / c1.w * 0.5f + 0.5f) * (f32)res;
    f32 z1 = c1.z / c1.w;

    f32 x2 = (c2.x / c2.w * 0.5f + 0.5f) * (f32)res;
    f32 y2 = (c2.y / c2.w * 0.5f + 0.5f) * (f32)res;
    f32 z2 = c2.z / c2.w;

    f32 area = edge_fn(x0, y0, x1, y1, x2, y2);
    if (fabsf(area) <= 1e-4f) return;
    f32 inv_area = 1.0f / area;

    int min_x = RMJ_MAX(0, (int)floorf(RMJ_MIN(x0, RMJ_MIN(x1, x2))));
    int max_x = RMJ_MIN((int)res - 1, (int)ceilf(RMJ_MAX(x0, RMJ_MAX(x1, x2))));
    int min_y = RMJ_MAX(0, (int)floorf(RMJ_MIN(y0, RMJ_MIN(y1, y2))));
    int max_y = RMJ_MIN((int)res - 1, (int)ceilf(RMJ_MAX(y0, RMJ_MAX(y1, y2))));

    for (int py = min_y; py <= max_y; ++py) {
        for (int px = min_x; px <= max_x; ++px) {
            f32 cx = (f32)px + 0.5f;
            f32 cy = (f32)py + 0.5f;
            f32 w0 = edge_fn(x1, y1, x2, y2, cx, cy) * inv_area;
            f32 w1 = edge_fn(x2, y2, x0, y0, cx, cy) * inv_area;
            f32 w2 = edge_fn(x0, y0, x1, y1, cx, cy) * inv_area;
            if (w0 < 0.0f || w1 < 0.0f || w2 < 0.0f) continue;

            f32 z = w0 * z0 + w1 * z1 + w2 * z2;
            if (z < 0.0f || z > 1.0f) continue;
            size_t idx = (size_t)(ty0 + (u32)py) * (size_t)stride + (size_t)(tx0 + (u32)px);
            if (z < depth_out[idx]) depth_out[idx] = z;
        }
    }
}

static void sw_raster_shadow_triangle(
    f32* depth_out,
    u32 res,
    rmj_mat4 lmvp,
    const rmj_vertex* v0,
    const rmj_vertex* v1,
    const rmj_vertex* v2
) {
    sw_raster_shadow_triangle_tile(depth_out, res, 0U, 0U, res, lmvp, v0, v1, v2);
}

static rmj_vertex lerp_vertex(const rmj_vertex* a, const rmj_vertex* b, f32 t) {
    rmj_vertex out;
    memset(&out, 0, sizeof(out));
    out.pos = rmj_v3(a->pos.x + (b->pos.x - a->pos.x) * t,
                     a->pos.y + (b->pos.y - a->pos.y) * t,
                     a->pos.z + (b->pos.z - a->pos.z) * t);
    out.normal = rmj_v3(a->normal.x + (b->normal.x - a->normal.x) * t,
                        a->normal.y + (b->normal.y - a->normal.y) * t,
                        a->normal.z + (b->normal.z - a->normal.z) * t);
    out.uv = (rmj_vec2){a->uv.x + (b->uv.x - a->uv.x) * t,
                        a->uv.y + (b->uv.y - a->uv.y) * t};
    out.color = rmj_v4(a->color.x + (b->color.x - a->color.x) * t,
                       a->color.y + (b->color.y - a->color.y) * t,
                       a->color.z + (b->color.z - a->color.z) * t,
                       a->color.w + (b->color.w - a->color.w) * t);
    return out;
}

static void sw_raster_pbr_triangle_clipped(
    rmj_gl_backend* gl,
    const rmj_backend_frame_params* frame,
    const rmj_vk_draw_item* it,
    rmj_mat4 vp,
    const rmj_vertex* v0,
    const rmj_vertex* v1,
    const rmj_vertex* v2
) {
    rmj_vec4 wp0_4 = rmj_mat4_mul_v4(it->model, rmj_v4(v0->pos.x, v0->pos.y, v0->pos.z, 1.0f));
    rmj_vec4 wp1_4 = rmj_mat4_mul_v4(it->model, rmj_v4(v1->pos.x, v1->pos.y, v1->pos.z, 1.0f));
    rmj_vec4 wp2_4 = rmj_mat4_mul_v4(it->model, rmj_v4(v2->pos.x, v2->pos.y, v2->pos.z, 1.0f));

    rmj_vec4 vp0 = rmj_mat4_mul_v4(frame->view, wp0_4);
    rmj_vec4 vp1 = rmj_mat4_mul_v4(frame->view, wp1_4);
    rmj_vec4 vp2 = rmj_mat4_mul_v4(frame->view, wp2_4);

    rmj_vec4 c0 = rmj_mat4_mul_v4(frame->proj, vp0);
    rmj_vec4 c1 = rmj_mat4_mul_v4(frame->proj, vp1);
    rmj_vec4 c2 = rmj_mat4_mul_v4(frame->proj, vp2);
    (void)vp;
    if (c0.w <= 0.049f || c1.w <= 0.049f || c2.w <= 0.049f) return;

    f32 iw0 = 1.0f / c0.w, iw1 = 1.0f / c1.w, iw2 = 1.0f / c2.w;
    f32 x0 = (c0.x * iw0 * 0.5f + 0.5f) * (f32)gl->width;
    f32 y0 = (0.5f - c0.y * iw0 * 0.5f) * (f32)gl->height;
    f32 z0 = c0.z * iw0 * 0.5f + 0.5f;

    f32 x1 = (c1.x * iw1 * 0.5f + 0.5f) * (f32)gl->width;
    f32 y1 = (0.5f - c1.y * iw1 * 0.5f) * (f32)gl->height;
    f32 z1 = c1.z * iw1 * 0.5f + 0.5f;

    f32 x2 = (c2.x * iw2 * 0.5f + 0.5f) * (f32)gl->width;
    f32 y2 = (0.5f - c2.y * iw2 * 0.5f) * (f32)gl->height;
    f32 z2 = c2.z * iw2 * 0.5f + 0.5f;

    f32 area = edge_fn(x0, y0, x1, y1, x2, y2);
    if (area <= 1e-4f) return;

    rmj_vec3 m0 = rmj_v3(it->model.m[0], it->model.m[1], it->model.m[2]);
    rmj_vec3 m1 = rmj_v3(it->model.m[4], it->model.m[5], it->model.m[6]);
    rmj_vec3 m2 = rmj_v3(it->model.m[8], it->model.m[9], it->model.m[10]);
    rmj_vec3 cof0 = rmj_v3_cross(m1, m2);
    rmj_vec3 cof1 = rmj_v3_cross(m2, m0);
    rmj_vec3 cof2 = rmj_v3_cross(m0, m1);
    f32 det_sign = rmj_v3_dot(m0, cof0) < 0.0f ? -1.0f : 1.0f;
    rmj_vec3 wn0 = rmj_v3_norm(rmj_v3_scale(
        rmj_v3_add(rmj_v3_scale(cof0, v0->normal.x),
                   rmj_v3_add(rmj_v3_scale(cof1, v0->normal.y), rmj_v3_scale(cof2, v0->normal.z))),
        det_sign));
    rmj_vec3 wn1 = rmj_v3_norm(rmj_v3_scale(
        rmj_v3_add(rmj_v3_scale(cof0, v1->normal.x),
                   rmj_v3_add(rmj_v3_scale(cof1, v1->normal.y), rmj_v3_scale(cof2, v1->normal.z))),
        det_sign));
    rmj_vec3 wn2 = rmj_v3_norm(rmj_v3_scale(
        rmj_v3_add(rmj_v3_scale(cof0, v2->normal.x),
                   rmj_v3_add(rmj_v3_scale(cof1, v2->normal.y), rmj_v3_scale(cof2, v2->normal.z))),
        det_sign));

    const rmj_backend_tex_ref* t_alb = find_gl_tex(frame, it->tex_albedo_id);
    const rmj_backend_tex_ref* t_nrm = find_gl_tex(frame, it->tex_normal_id);
    const rmj_backend_tex_ref* t_mr  = find_gl_tex(frame, it->tex_mr_id);
    const rmj_backend_tex_ref* t_ao  = find_gl_tex(frame, it->tex_ao_id);
    const rmj_backend_tex_ref* t_em  = find_gl_tex(frame, it->tex_emissive_id);

    f32 uv_sx = it->uv_scale.x > 0.0f ? it->uv_scale.x : 1.0f;
    f32 uv_sy = it->uv_scale.y > 0.0f ? it->uv_scale.y : 1.0f;

    /* Triangle tangent vectors for optional normal mapping */
    rmj_vec3 tri_T = rmj_v3(1, 0, 0), tri_B = rmj_v3(0, 1, 0);
    if (t_nrm) {
        rmj_vec3 e1 = rmj_v3(wp1_4.x - wp0_4.x, wp1_4.y - wp0_4.y, wp1_4.z - wp0_4.z);
        rmj_vec3 e2 = rmj_v3(wp2_4.x - wp0_4.x, wp2_4.y - wp0_4.y, wp2_4.z - wp0_4.z);
        f32 du1 = (v1->uv.x - v0->uv.x) * uv_sx, dv1 = (v1->uv.y - v0->uv.y) * uv_sy;
        f32 du2 = (v2->uv.x - v0->uv.x) * uv_sx, dv2 = (v2->uv.y - v0->uv.y) * uv_sy;
        f32 det = du1 * dv2 - du2 * dv1;
        if (fabsf(det) > 1e-6f) {
            f32 inv_d = 1.0f / det;
            tri_T = rmj_v3_norm(rmj_v3_scale(rmj_v3_sub(rmj_v3_scale(e1, dv2), rmj_v3_scale(e2, dv1)), inv_d));
            tri_B = rmj_v3_norm(rmj_v3_scale(rmj_v3_sub(rmj_v3_scale(e2, du1), rmj_v3_scale(e1, du2)), inv_d));
        }
    }

    int min_x = RMJ_MAX(0, (int)floorf(RMJ_MIN(x0, RMJ_MIN(x1, x2))));
    int max_x = RMJ_MIN((int)gl->width - 1, (int)ceilf(RMJ_MAX(x0, RMJ_MAX(x1, x2))));
    int min_y = RMJ_MAX(0, (int)floorf(RMJ_MIN(y0, RMJ_MIN(y1, y2))));
    int max_y = RMJ_MIN((int)gl->height - 1, (int)ceilf(RMJ_MAX(y0, RMJ_MAX(y1, y2))));
    f32 inv_area = 1.0f / area;

    for (int py = min_y; py <= max_y; ++py) {
        for (int px = min_x; px <= max_x; ++px) {
            f32 cx = (f32)px + 0.5f;
            f32 cy = (f32)py + 0.5f;
            f32 b0 = edge_fn(x1, y1, x2, y2, cx, cy) * inv_area;
            f32 b1 = edge_fn(x2, y2, x0, y0, cx, cy) * inv_area;
            f32 b2 = edge_fn(x0, y0, x1, y1, cx, cy) * inv_area;
            if (b0 < 0.0f || b1 < 0.0f || b2 < 0.0f) continue;

            f32 z = b0 * z0 + b1 * z1 + b2 * z2;
            size_t idx = (size_t)py * gl->width + (size_t)px;
            if (z < 0.0f || z > 1.0f || z >= gl->depth_buf[idx]) continue;
            gl->depth_buf[idx] = z;

            f32 k0 = b0 * iw0, k1 = b1 * iw1, k2 = b2 * iw2;
            f32 inv_k = 1.0f / RMJ_MAX(k0 + k1 + k2, 1e-8f);
            f32 w0 = k0 * inv_k, w1 = k1 * inv_k, w2 = k2 * inv_k;

            rmj_vec3 wp = {
                w0 * wp0_4.x + w1 * wp1_4.x + w2 * wp2_4.x,
                w0 * wp0_4.y + w1 * wp1_4.y + w2 * wp2_4.y,
                w0 * wp0_4.z + w1 * wp1_4.z + w2 * wp2_4.z
            };
            rmj_vec3 n_ws = rmj_v3_norm((rmj_vec3){
                w0 * wn0.x + w1 * wn1.x + w2 * wn2.x,
                w0 * wn0.y + w1 * wn1.y + w2 * wn2.y,
                w0 * wn0.z + w1 * wn1.z + w2 * wn2.z
            });
            f32 u = (w0 * v0->uv.x + w1 * v1->uv.x + w2 * v2->uv.x) * uv_sx;
            f32 v = (w0 * v0->uv.y + w1 * v1->uv.y + w2 * v2->uv.y) * uv_sy;

            rmj_vec4 tex_alb = sample_gl_tex(t_alb, u, v, rmj_v4(1, 1, 1, 1));
            rmj_vec4 tex_mr  = sample_gl_tex(t_mr,  u, v, rmj_v4(1, 1, 1, 1));
            rmj_vec4 tex_ao  = sample_gl_tex(t_ao,  u, v, rmj_v4(1, 1, 1, 1));
            rmj_vec4 tex_em  = sample_gl_tex(t_em,  u, v, rmj_v4(1, 1, 1, 1));

            if (t_nrm) {
                rmj_vec4 nm = sample_gl_tex(t_nrm, u, v, rmj_v4(0.5f, 0.5f, 1.0f, 1.0f));
                f32 tsx = nm.x * 2.0f - 1.0f;
                f32 tsy = nm.y * 2.0f - 1.0f;
                f32 tsz = nm.z * 2.0f - 1.0f;
                n_ws = rmj_v3_norm(rmj_v3_add(
                    rmj_v3_add(rmj_v3_scale(tri_T, tsx), rmj_v3_scale(tri_B, tsy)),
                    rmj_v3_scale(n_ws, tsz)
                ));
            }

            rmj_pbr_surface surf;
            surf.world_pos = wp;
            surf.world_normal = n_ws;
            surf.albedo = rmj_v3(
                (w0 * v0->color.x + w1 * v1->color.x + w2 * v2->color.x) * it->eff_tint.x * tex_alb.x,
                (w0 * v0->color.y + w1 * v1->color.y + w2 * v2->color.y) * it->eff_tint.y * tex_alb.y,
                (w0 * v0->color.z + w1 * v1->color.z + w2 * v2->color.z) * it->eff_tint.z * tex_alb.z
            );
            f32 base_rough = RMJ_CLAMP(it->roughness, 0.0f, 1.0f);
            surf.roughness = base_rough * tex_mr.y;
            surf.metallic = it->metallic * tex_mr.z;
            surf.ao = (it->ao > 0.0f ? it->ao : 1.0f) * tex_ao.x;
            surf.emission = rmj_v3(it->emission.x * tex_em.x, it->emission.y * tex_em.y, it->emission.z * tex_em.z);

            f32 view_z_pos = -(w0 * vp0.z + w1 * vp1.z + w2 * vp2.z);
            rmj_vec3 vdir = rmj_v3_norm(rmj_v3_sub(frame->cam_pos, wp));
            u32 pt_res = (frame->pt_shadows && frame->pt_shadows->face_res) ? frame->pt_shadows->face_res : gl->pt_shadow_res;
            rmj_vec3 hdr = rmj_pbr_eval_radiance(
                &surf, vdir, view_z_pos,
                cx / (f32)gl->width, cy / (f32)gl->height,
                frame->csm, (const f32* const*)gl->shadow_depths,
                frame->pt_shadows, gl->pt_shadow_atlas_cpu,
                pt_res * RMJ_PT_SHADOW_FACES,
                pt_res * RMJ_PT_SHADOW_MAX_LIGHTS,
                frame->clusters
            );

            gl->hdr_rgb[idx * 3 + 0] = hdr.x;
            gl->hdr_rgb[idx * 3 + 1] = hdr.y;
            gl->hdr_rgb[idx * 3 + 2] = hdr.z;
        }
    }
}

static void sw_raster_pbr_triangle(
    rmj_gl_backend* gl,
    const rmj_backend_frame_params* frame,
    const rmj_vk_draw_item* it,
    rmj_mat4 vp,
    const rmj_vertex* v0,
    const rmj_vertex* v1,
    const rmj_vertex* v2
) {
    const f32 near_w = 0.05f;
    rmj_vertex in_v[3] = {*v0, *v1, *v2};
    f32 in_w[3];
    int inside = 0;
    for (int i = 0; i < 3; ++i) {
        rmj_vec4 wp = rmj_mat4_mul_v4(it->model, rmj_v4(in_v[i].pos.x, in_v[i].pos.y, in_v[i].pos.z, 1.0f));
        rmj_vec4 cp = rmj_mat4_mul_v4(vp, wp);
        in_w[i] = cp.w;
        if (cp.w >= near_w) inside++;
    }
    if (inside == 3) {
        sw_raster_pbr_triangle_clipped(gl, frame, it, vp, v0, v1, v2);
        return;
    }
    if (inside == 0) return;

    rmj_vertex out_v[4];
    int out_n = 0;
    for (int i = 0; i < 3; ++i) {
        int j = (i + 1) % 3;
        bool a_in = in_w[i] >= near_w;
        bool b_in = in_w[j] >= near_w;
        if (a_in && out_n < 4) out_v[out_n++] = in_v[i];
        if (a_in != b_in && out_n < 4) {
            f32 denom = in_w[j] - in_w[i];
            f32 t = (fabsf(denom) > 1e-6f) ? ((near_w - in_w[i]) / denom) : 0.0f;
            t = RMJ_CLAMP(t, 0.0f, 1.0f);
            out_v[out_n++] = lerp_vertex(&in_v[i], &in_v[j], t);
        }
    }
    for (int i = 1; i + 1 < out_n; ++i) {
        sw_raster_pbr_triangle_clipped(gl, frame, it, vp, &out_v[0], &out_v[i], &out_v[i + 1]);
    }
}



static void sync_gl_textures(rmj_gl_backend* gl, const rmj_backend_tex_ref* textures, u32 tex_count) {
    if (!gl || !textures || tex_count == 0) return;
    for (u32 i = 0; i < tex_count; ++i) {
        const rmj_backend_tex_ref* tr = &textures[i];
        if (!tr->rgba8 || tr->width == 0 || tr->height == 0 || tr->id == 0) continue;

        rmj_gl_cached_tex* slot = NULL;
        for (u32 s = 0; s < RMJ_GL_TEX_CACHE_CAP; ++s) {
            if (gl->tex_cache[s].used && gl->tex_cache[s].id == tr->id) {
                slot = &gl->tex_cache[s];
                break;
            }
        }
        if (slot && slot->version == tr->version && slot->width == tr->width && slot->height == tr->height) {
            continue;
        }
        if (!slot) {
            for (u32 s = 0; s < RMJ_GL_TEX_CACHE_CAP; ++s) {
                if (!gl->tex_cache[s].used) {
                    slot = &gl->tex_cache[s];
                    break;
                }
            }
            if (!slot) slot = &gl->tex_cache[tr->id % RMJ_GL_TEX_CACHE_CAP];
        }
        if (!slot->gl_tex) glGenTextures(1, &slot->gl_tex);
        glBindTexture(GL_TEXTURE_2D, slot->gl_tex);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, (GLsizei)tr->width, (GLsizei)tr->height,
                     0, GL_RGBA, GL_UNSIGNED_BYTE, tr->rgba8);
        slot->used = true;
        slot->id = tr->id;
        slot->version = tr->version;
        slot->width = tr->width;
        slot->height = tr->height;
    }
}

static GLuint resolve_gl_tex(const rmj_gl_backend* gl, u32 id, GLuint fallback) {
    if (id == 0) return fallback;
    for (u32 s = 0; s < RMJ_GL_TEX_CACHE_CAP; ++s) {
        if (gl->tex_cache[s].used && gl->tex_cache[s].id == id && gl->tex_cache[s].gl_tex) {
            return gl->tex_cache[s].gl_tex;
        }
    }
    return fallback;
}

static void bind_vertex_layout_gl(const rmj_gl_buf* vbo, const rmj_gl_buf* ibo) {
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
    glEnableVertexAttribArray(4);
    glVertexAttribIPointer(4, 4, GL_UNSIGNED_BYTE, sizeof(rmj_vertex), (void*)offsetof(rmj_vertex, joints));
    glEnableVertexAttribArray(5);
    glVertexAttribPointer(5, 4, GL_FLOAT, GL_FALSE, sizeof(rmj_vertex), (void*)offsetof(rmj_vertex, weights));
}

bool rmj_gl_backend_execute_frame(rmj_gl_backend* gl, const rmj_backend_frame_params* frame) {
    if (!gl || !frame) return false;

    f32 exposure = frame->exposure > 0.0f ? frame->exposure : 1.0f;
    gl->last_hdr_stats.active_op = frame->tonemap_op;
    gl->last_hdr_stats.exposure = exposure;

    if (gl->use_sw_raster) {
        size_t px = (size_t)gl->width * gl->height;
        if (!gl->color_rgba8 || !gl->hdr_rgb || !gl->depth_buf) return false;
        if (frame->mode != RMJ_RENDER_RASTER && frame->pt_rgba8_if_fallback) {
            memcpy(gl->color_rgba8, frame->pt_rgba8_if_fallback, px * 4);
            return true;
        }

        /* Pass 1: CSM 4-cascade shadow depth buffers */
        if (gl->shadow_res > 0) {
            size_t spx = (size_t)gl->shadow_res * (size_t)gl->shadow_res;
            for (u32 c = 0; c < RMJ_CSM_MAX_CASCADES; ++c) {
                f32* sbuf = gl->shadow_depths[c];
                if (sbuf) {
                    for (size_t k = 0; k < spx; ++k) sbuf[k] = 1.0f;
                }
            }
        }
        if (!frame->use_legacy_raster_override && frame->csm && frame->shadow_items && frame->shadow_count > 0) {
            u32 sres = frame->csm->shadow_res ? frame->csm->shadow_res : gl->shadow_res;
            if (sres == gl->shadow_res) {
                for (u32 c = 0; c < RMJ_CSM_MAX_CASCADES; ++c) {
                    f32* sbuf = gl->shadow_depths[c];
                    if (!sbuf) continue;
                    for (u32 i = 0; i < frame->shadow_count; ++i) {
                        const rmj_vk_draw_item* it = &frame->shadow_items[i];
                        const rmj_gl_buf* vbo = (const rmj_gl_buf*)it->vbo_backend_handle;
                        const rmj_gl_buf* ibo = (const rmj_gl_buf*)it->ibo_backend_handle;
                        if (!vbo || !ibo || !vbo->cpu_mirror || !ibo->cpu_mirror) continue;
                        u32 v_cap = (u32)(vbo->size / sizeof(rmj_vertex));
                        u32 i_cap = (u32)(ibo->size / sizeof(u32));
                        if (it->first_index >= i_cap) continue;
                        const rmj_vertex* verts = (const rmj_vertex*)vbo->cpu_mirror;
                        const u32* idxs = (const u32*)ibo->cpu_mirror;
                        u32 draw_ic = RMJ_MIN(it->index_count, i_cap - it->first_index);
                        rmj_mat4 lmvp = rmj_mat4_mul(frame->csm->light_view_proj[c], it->model);
                        for (u32 k = 0; k + 2 < draw_ic; k += 3) {
                            u32 i0 = (u32)(it->vertex_offset + (i32)idxs[it->first_index + k + 0]);
                            u32 i1 = (u32)(it->vertex_offset + (i32)idxs[it->first_index + k + 1]);
                            u32 i2 = (u32)(it->vertex_offset + (i32)idxs[it->first_index + k + 2]);
                            if (i0 >= v_cap || i1 >= v_cap || i2 >= v_cap) continue;
                            rmj_vertex sv0 = sw_skin_vertex(&verts[i0], frame, it);
                            rmj_vertex sv1 = sw_skin_vertex(&verts[i1], frame, it);
                            rmj_vertex sv2 = sw_skin_vertex(&verts[i2], frame, it);
                            sw_raster_shadow_triangle(sbuf, sres, lmvp, &sv0, &sv1, &sv2);
                        }
                    }
                }
            }
        }

        /* Pass 1B: Point-Light 6x4 Shadow Atlas (SW) */
        if (gl->pt_shadow_atlas_cpu && gl->pt_shadow_res > 0) {
            u32 atlas_w = gl->pt_shadow_res * RMJ_PT_SHADOW_FACES;
            u32 atlas_h = gl->pt_shadow_res * RMJ_PT_SHADOW_MAX_LIGHTS;
            size_t ppx = (size_t)atlas_w * (size_t)atlas_h;
            for (size_t k = 0; k < ppx; ++k) gl->pt_shadow_atlas_cpu[k] = 1.0f;
        }
        if (!frame->use_legacy_raster_override && frame->pt_shadows && frame->pt_shadows->count > 0 &&
            gl->pt_shadow_atlas_cpu && gl->pt_shadow_res > 0) {
            u32 pres = frame->pt_shadows->face_res ? frame->pt_shadows->face_res : gl->pt_shadow_res;
            if (pres == gl->pt_shadow_res) {
                u32 atlas_w = pres * RMJ_PT_SHADOW_FACES;
                if (frame->shadow_items && frame->shadow_count > 0) {
                    for (u32 s = 0; s < frame->pt_shadows->count && s < RMJ_PT_SHADOW_MAX_LIGHTS; ++s) {
                        for (u32 f = 0; f < RMJ_PT_SHADOW_FACES; ++f) {
                            rmj_mat4 vp_face = frame->pt_shadows->light_view_proj[s * RMJ_PT_SHADOW_FACES + f];
                            for (u32 i = 0; i < frame->shadow_count; ++i) {
                                const rmj_vk_draw_item* it = &frame->shadow_items[i];
                                const rmj_gl_buf* vbo = (const rmj_gl_buf*)it->vbo_backend_handle;
                                const rmj_gl_buf* ibo = (const rmj_gl_buf*)it->ibo_backend_handle;
                                if (!vbo || !ibo || !vbo->cpu_mirror || !ibo->cpu_mirror) continue;
                                u32 v_cap = (u32)(vbo->size / sizeof(rmj_vertex));
                                u32 i_cap = (u32)(ibo->size / sizeof(u32));
                                if (it->first_index >= i_cap) continue;
                                const rmj_vertex* verts = (const rmj_vertex*)vbo->cpu_mirror;
                                const u32* idxs = (const u32*)ibo->cpu_mirror;
                                u32 draw_ic = RMJ_MIN(it->index_count, i_cap - it->first_index);
                                rmj_mat4 lmvp = rmj_mat4_mul(vp_face, it->model);
                                for (u32 k = 0; k + 2 < draw_ic; k += 3) {
                                    u32 i0 = (u32)(it->vertex_offset + (i32)idxs[it->first_index + k + 0]);
                                    u32 i1 = (u32)(it->vertex_offset + (i32)idxs[it->first_index + k + 1]);
                                    u32 i2 = (u32)(it->vertex_offset + (i32)idxs[it->first_index + k + 2]);
                                    if (i0 >= v_cap || i1 >= v_cap || i2 >= v_cap) continue;
                                    rmj_vertex sv0 = sw_skin_vertex(&verts[i0], frame, it);
                                    rmj_vertex sv1 = sw_skin_vertex(&verts[i1], frame, it);
                                    rmj_vertex sv2 = sw_skin_vertex(&verts[i2], frame, it);
                                    sw_raster_shadow_triangle_tile(
                                        gl->pt_shadow_atlas_cpu, atlas_w, f * pres, s * pres, pres,
                                        lmvp, &sv0, &sv1, &sv2
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }

        /* Pass 2: HDR Geometry + PBR or Hot-Reloaded Raster */
        for (size_t i = 0; i < px; ++i) {
            gl->hdr_rgb[i * 3 + 0] = frame->clear_color.x;
            gl->hdr_rgb[i * 3 + 1] = frame->clear_color.y;
            gl->hdr_rgb[i * 3 + 2] = frame->clear_color.z;
            gl->depth_buf[i] = 1.0f;
        }
        rmj_mat4 vp = rmj_mat4_mul(frame->proj, frame->view);
        for (u32 i = 0; i < frame->visible_count; ++i) {
            const rmj_vk_draw_item* it = &frame->visible_items[i];
            const rmj_gl_buf* vbo = (const rmj_gl_buf*)it->vbo_backend_handle;
            const rmj_gl_buf* ibo = (const rmj_gl_buf*)it->ibo_backend_handle;
            if (!vbo || !ibo || !vbo->cpu_mirror || !ibo->cpu_mirror) continue;
            u32 v_cap = (u32)(vbo->size / sizeof(rmj_vertex));
            u32 i_cap = (u32)(ibo->size / sizeof(u32));
            if (it->first_index >= i_cap) continue;
            const rmj_vertex* verts = (const rmj_vertex*)vbo->cpu_mirror;
            const u32* idxs = (const u32*)ibo->cpu_mirror;
            u32 draw_ic = RMJ_MIN(it->index_count, i_cap - it->first_index);
            rmj_mat4 mvp = rmj_mat4_mul(vp, it->model);

            for (u32 k = 0; k + 2 < draw_ic; k += 3) {
                u32 i0 = (u32)(it->vertex_offset + (i32)idxs[it->first_index + k + 0]);
                u32 i1 = (u32)(it->vertex_offset + (i32)idxs[it->first_index + k + 1]);
                u32 i2 = (u32)(it->vertex_offset + (i32)idxs[it->first_index + k + 2]);
                if (i0 >= v_cap || i1 >= v_cap || i2 >= v_cap) continue;
                rmj_vertex sv0 = sw_skin_vertex(&verts[i0], frame, it);
                rmj_vertex sv1 = sw_skin_vertex(&verts[i1], frame, it);
                rmj_vertex sv2 = sw_skin_vertex(&verts[i2], frame, it);
                if (frame->use_legacy_raster_override) {
                    sw_raster_triangle(gl, mvp, it->eff_tint, &sv0, &sv1, &sv2);
                } else {
                    sw_raster_pbr_triangle(gl, frame, it, vp, &sv0, &sv1, &sv2);
                }
            }
        }

        /* Pass 3: HDR Stats & ACES/Reinhard/Linear Tonemapping -> RGBA8 */
        f64 sum_lum = 0.0;
        f32 max_lum = 0.0f;
        u64 above1 = 0;
        for (size_t i = 0; i < px; ++i) {
            rmj_vec3 hdr = rmj_v3(gl->hdr_rgb[i * 3 + 0], gl->hdr_rgb[i * 3 + 1], gl->hdr_rgb[i * 3 + 2]);
            f32 lum = 0.2126f * hdr.x + 0.7152f * hdr.y + 0.0722f * hdr.z;
            if (lum > max_lum) max_lum = lum;
            if (lum > 1.0f) above1++;
            sum_lum += (f64)lum;

            rmj_vec3 ldr = rmj_tonemap_apply(hdr, frame->tonemap_op, exposure);
            gl->color_rgba8[i * 4 + 0] = (u8)RMJ_CLAMP((int)(ldr.x * 255.0f + 0.5f), 0, 255);
            gl->color_rgba8[i * 4 + 1] = (u8)RMJ_CLAMP((int)(ldr.y * 255.0f + 0.5f), 0, 255);
            gl->color_rgba8[i * 4 + 2] = (u8)RMJ_CLAMP((int)(ldr.z * 255.0f + 0.5f), 0, 255);
            gl->color_rgba8[i * 4 + 3] = (gl->depth_buf[i] < 1.0f)
                ? 255U
                : (u8)RMJ_CLAMP((int)(frame->clear_color.w * 255.0f + 0.5f), 0, 255);
        }
        gl->last_hdr_stats.max_luminance = max_lum;
        gl->last_hdr_stats.avg_luminance = px > 0 ? (f32)(sum_lum / (f64)px) : 0.0f;
        gl->last_hdr_stats.hdr_pixels_above_1 = above1;
        return true;
    }

    GLXDrawable draw = gl->headless ? (GLXDrawable)gl->pbuf : (GLXDrawable)gl->xwin;
    glXMakeCurrent(gl->dpy, draw, gl->ctx);
    glBindVertexArray(gl->vao);

    bool present_pt = (frame->mode != RMJ_RENDER_RASTER) && (frame->pt_rgba8_if_fallback != NULL);
    if (present_pt) {
        if (gl->headless && gl->fbo) glBindFramebuffer(GL_FRAMEBUFFER, gl->fbo);
        else glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glDisable(GL_SCISSOR_TEST);
        glDisable(GL_DEPTH_TEST);
        glDisable(GL_CULL_FACE);
        glViewport(0, 0, (GLsizei)gl->width, (GLsizei)gl->height);
        glClearColor(frame->clear_color.x, frame->clear_color.y, frame->clear_color.z, frame->clear_color.w);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        if (gl->prog_fs) {
            glUseProgram(gl->prog_fs);
            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_2D, gl->pt_tex);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, (GLsizei)gl->width, (GLsizei)gl->height,
                         0, GL_RGBA, GL_UNSIGNED_BYTE, frame->pt_rgba8_if_fallback);
            glUniform1i(glGetUniformLocation(gl->prog_fs, "uTex"), 0);
            glDrawArrays(GL_TRIANGLES, 0, 3);
        }
        if (!gl->headless) glXSwapBuffers(gl->dpy, gl->xwin);
        return true;
    }

    if (frame->textures && frame->texture_count > 0) {
        sync_gl_textures(gl, frame->textures, frame->texture_count);
    }

    if (!frame->use_legacy_raster_override && (gl->prog_shadow || gl->prog_pbr)) {
        rmj_gl_frame_ubo ubo;
        memset(&ubo, 0, sizeof(ubo));
        ubo.view = frame->view;
        ubo.proj = frame->proj;
        ubo.cam_pos_near = rmj_v4(
            frame->cam_pos.x, frame->cam_pos.y, frame->cam_pos.z,
            frame->near_z > 0.0f ? frame->near_z : 0.1f
        );
        if (frame->csm) {
            ubo.sun_dir_int = rmj_v4(
                frame->csm->sun_dir.x, frame->csm->sun_dir.y, frame->csm->sun_dir.z,
                frame->csm->sun_intensity
            );
            ubo.sun_col_far = rmj_v4(
                frame->csm->sun_color.x, frame->csm->sun_color.y, frame->csm->sun_color.z,
                frame->far_z > 1.0f ? frame->far_z : 300.0f
            );
            ubo.csm_meta = rmj_v4(
                (f32)(frame->csm->shadow_res ? frame->csm->shadow_res : gl->shadow_res),
                frame->csm->depth_bias,
                (f32)gl->width,
                (f32)gl->height
            );
            ubo.csm_splits = rmj_v4(
                frame->csm->split_depths[0], frame->csm->split_depths[1],
                frame->csm->split_depths[2], frame->csm->split_depths[3]
            );
            for (u32 c = 0; c < RMJ_CSM_MAX_CASCADES; ++c) ubo.csm_vp[c] = frame->csm->light_view_proj[c];
        } else {
            ubo.sun_dir_int = rmj_v4(0.45f, 0.75f, 0.50f, 0.0f);
            ubo.sun_col_far = rmj_v4(1.0f, 1.0f, 1.0f, frame->far_z > 1.0f ? frame->far_z : 300.0f);
            ubo.csm_meta = rmj_v4((f32)gl->shadow_res, 0.002f, (f32)gl->width, (f32)gl->height);
            ubo.csm_splits = rmj_v4(10.0f, 30.0f, 70.0f, 120.0f);
            for (u32 c = 0; c < RMJ_CSM_MAX_CASCADES; ++c) ubo.csm_vp[c] = rmj_mat4_identity();
        }
        if (frame->pt_shadows) {
            for (u32 s = 0; s < RMJ_PT_SHADOW_MAX_LIGHTS; ++s) {
                ubo.pt_shadow_idx[s] = frame->pt_shadows->light_indices[s];
                ubo.pt_shadow_pos_rad[s] = frame->pt_shadows->pos_rad[s];
            }
            ubo.pt_shadow_meta = rmj_v4(
                (f32)(frame->pt_shadows->face_res ? frame->pt_shadows->face_res : gl->pt_shadow_res),
                frame->pt_shadows->depth_bias,
                (f32)RMJ_PT_SHADOW_MAX_LIGHTS,
                (f32)frame->pt_shadows->count
            );
            for (u32 s = 0; s < RMJ_PT_SHADOW_MAX_LIGHTS * RMJ_PT_SHADOW_FACES; ++s) {
                ubo.pt_shadow_vp[s] = frame->pt_shadows->light_view_proj[s];
            }
        } else {
            for (u32 s = 0; s < RMJ_PT_SHADOW_MAX_LIGHTS; ++s) {
                ubo.pt_shadow_idx[s] = -1;
                ubo.pt_shadow_pos_rad[s] = rmj_v4(0.0f, 0.0f, 0.0f, 1.0f);
            }
            ubo.pt_shadow_meta = rmj_v4((f32)gl->pt_shadow_res, 0.00025f, (f32)RMJ_PT_SHADOW_MAX_LIGHTS, 0.0f);
            for (u32 s = 0; s < RMJ_PT_SHADOW_MAX_LIGHTS * RMJ_PT_SHADOW_FACES; ++s) {
                ubo.pt_shadow_vp[s] = rmj_mat4_identity();
            }
        }
        u32 bone_cnt = (frame->skin_matrices && frame->skin_matrix_count > 0)
                           ? RMJ_MIN(frame->skin_matrix_count, RMJ_MAX_SKIN_BONES)
                           : 0U;
        for (u32 b = 0; b < bone_cnt; ++b) {
            ubo.skin_bones[b] = frame->skin_matrices[b];
        }
        for (u32 b = bone_cnt; b < RMJ_MAX_SKIN_BONES; ++b) {
            ubo.skin_bones[b] = rmj_mat4_identity();
        }
        glBindBuffer(GL_UNIFORM_BUFFER, gl->ubo_frame);
        glBufferSubData(GL_UNIFORM_BUFFER, 0, sizeof(ubo), &ubo);
        glBindBufferBase(GL_UNIFORM_BUFFER, 0, gl->ubo_frame);
    }

    /* Pass 1: CSM 2x2 Shadow Atlas Depth Pass */
    u32 sres = (frame->csm && frame->csm->shadow_res) ? frame->csm->shadow_res : gl->shadow_res;
    if (sres != gl->shadow_res && sres > 0) {
        gl->shadow_res = sres;
        glBindTexture(GL_TEXTURE_2D, gl->shadow_tex);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT32F, (GLsizei)(sres * 2U), (GLsizei)(sres * 2U),
                     0, GL_DEPTH_COMPONENT, GL_FLOAT, NULL);
    }
    glBindFramebuffer(GL_FRAMEBUFFER, gl->shadow_fbo);
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glViewport(0, 0, (GLsizei)(gl->shadow_res * 2U), (GLsizei)(gl->shadow_res * 2U));
    glClear(GL_DEPTH_BUFFER_BIT);

    if (!frame->use_legacy_raster_override && gl->prog_shadow && frame->csm && frame->shadow_items && frame->shadow_count > 0) {
        glUseProgram(gl->prog_shadow);
        GLuint sh_ubo_blk = glGetUniformBlockIndex(gl->prog_shadow, "FrameUBO");
        if (sh_ubo_blk != GL_INVALID_INDEX) glUniformBlockBinding(gl->prog_shadow, sh_ubo_blk, 0);
        GLint loc_smvp = glGetUniformLocation(gl->prog_shadow, "uMVP");
        GLint loc_ssoff = glGetUniformLocation(gl->prog_shadow, "uSkinOffset");
        GLint loc_sscnt = glGetUniformLocation(gl->prog_shadow, "uSkinCount");
        glEnable(GL_SCISSOR_TEST);
        for (u32 c = 0; c < RMJ_CSM_MAX_CASCADES; ++c) {
            GLint qx = (GLint)((c & 1U) * gl->shadow_res);
            GLint qy = (GLint)((c >> 1U) * gl->shadow_res);
            glViewport(qx, qy, (GLsizei)gl->shadow_res, (GLsizei)gl->shadow_res);
            glScissor(qx, qy, (GLsizei)gl->shadow_res, (GLsizei)gl->shadow_res);

            for (u32 i = 0; i < frame->shadow_count; ++i) {
                const rmj_vk_draw_item* it = &frame->shadow_items[i];
                const rmj_gl_buf* vbo = (const rmj_gl_buf*)it->vbo_backend_handle;
                const rmj_gl_buf* ibo = (const rmj_gl_buf*)it->ibo_backend_handle;
                if (!vbo || !ibo || !vbo->gl_id || !ibo->gl_id || it->index_count == 0) continue;
                bind_vertex_layout_gl(vbo, ibo);
                rmj_mat4 lmvp = rmj_mat4_mul(frame->csm->light_view_proj[c], it->model);
                glUniformMatrix4fv(loc_smvp, 1, GL_FALSE, lmvp.m);
                glUniform1ui(loc_ssoff, it->skin_offset);
                glUniform1ui(loc_sscnt, it->skin_count);
                glDrawElementsBaseVertex(GL_TRIANGLES, (GLsizei)it->index_count, GL_UNSIGNED_INT,
                                         (const void*)(uintptr_t)(it->first_index * sizeof(u32)),
                                         (GLint)it->vertex_offset);
            }
        }
        glDisable(GL_SCISSOR_TEST);
    }

    /* Pass 1B: Point-Light 6x4 Shadow Atlas Depth Pass */
    u32 pres = (frame->pt_shadows && frame->pt_shadows->face_res) ? frame->pt_shadows->face_res : gl->pt_shadow_res;
    if (pres != gl->pt_shadow_res && pres > 0) {
        gl->pt_shadow_res = pres;
        glBindTexture(GL_TEXTURE_2D, gl->pt_shadow_tex);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT32F,
                     (GLsizei)(pres * RMJ_PT_SHADOW_FACES),
                     (GLsizei)(pres * RMJ_PT_SHADOW_MAX_LIGHTS),
                     0, GL_DEPTH_COMPONENT, GL_FLOAT, NULL);
    }
    glBindFramebuffer(GL_FRAMEBUFFER, gl->pt_shadow_fbo);
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glViewport(0, 0,
               (GLsizei)(gl->pt_shadow_res * RMJ_PT_SHADOW_FACES),
               (GLsizei)(gl->pt_shadow_res * RMJ_PT_SHADOW_MAX_LIGHTS));
    glClear(GL_DEPTH_BUFFER_BIT);

    if (!frame->use_legacy_raster_override && gl->prog_shadow &&
        frame->pt_shadows && frame->pt_shadows->count > 0 &&
        frame->shadow_items && frame->shadow_count > 0) {
        glUseProgram(gl->prog_shadow);
        GLuint sh_ubo_blk = glGetUniformBlockIndex(gl->prog_shadow, "FrameUBO");
        if (sh_ubo_blk != GL_INVALID_INDEX) glUniformBlockBinding(gl->prog_shadow, sh_ubo_blk, 0);
        GLint loc_smvp = glGetUniformLocation(gl->prog_shadow, "uMVP");
        GLint loc_ssoff = glGetUniformLocation(gl->prog_shadow, "uSkinOffset");
        GLint loc_sscnt = glGetUniformLocation(gl->prog_shadow, "uSkinCount");
        glEnable(GL_SCISSOR_TEST);
        for (u32 s = 0; s < frame->pt_shadows->count && s < RMJ_PT_SHADOW_MAX_LIGHTS; ++s) {
            for (u32 f = 0; f < RMJ_PT_SHADOW_FACES; ++f) {
                GLint tx = (GLint)(f * gl->pt_shadow_res);
                GLint ty = (GLint)(s * gl->pt_shadow_res);
                glViewport(tx, ty, (GLsizei)gl->pt_shadow_res, (GLsizei)gl->pt_shadow_res);
                glScissor(tx, ty, (GLsizei)gl->pt_shadow_res, (GLsizei)gl->pt_shadow_res);
                rmj_mat4 vp_face = frame->pt_shadows->light_view_proj[s * RMJ_PT_SHADOW_FACES + f];
                for (u32 i = 0; i < frame->shadow_count; ++i) {
                    const rmj_vk_draw_item* it = &frame->shadow_items[i];
                    const rmj_gl_buf* vbo = (const rmj_gl_buf*)it->vbo_backend_handle;
                    const rmj_gl_buf* ibo = (const rmj_gl_buf*)it->ibo_backend_handle;
                    if (!vbo || !ibo || !vbo->gl_id || !ibo->gl_id || it->index_count == 0) continue;
                    bind_vertex_layout_gl(vbo, ibo);
                    rmj_mat4 lmvp = rmj_mat4_mul(vp_face, it->model);
                    glUniformMatrix4fv(loc_smvp, 1, GL_FALSE, lmvp.m);
                    glUniform1ui(loc_ssoff, it->skin_offset);
                    glUniform1ui(loc_sscnt, it->skin_count);
                    glDrawElementsBaseVertex(GL_TRIANGLES, (GLsizei)it->index_count, GL_UNSIGNED_INT,
                                             (const void*)(uintptr_t)(it->first_index * sizeof(u32)),
                                             (GLint)it->vertex_offset);
                }
            }
        }
        glDisable(GL_SCISSOR_TEST);
    }

    /* Pass 2: HDR RGBA16F Geometry + Clustered Forward PBR Pass */
    glBindFramebuffer(GL_FRAMEBUFFER, gl->hdr_fbo);
    glViewport(0, 0, (GLsizei)gl->width, (GLsizei)gl->height);
    glClearColor(frame->clear_color.x, frame->clear_color.y, frame->clear_color.z, frame->clear_color.w);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    if (frame->visible_items && frame->visible_count > 0) {
        glEnable(GL_DEPTH_TEST);
        glEnable(GL_CULL_FACE);
        glCullFace(GL_BACK);
        glFrontFace(GL_CCW);

        if (frame->use_legacy_raster_override && gl->prog_mesh) {
            glUseProgram(gl->prog_mesh);
            GLint loc_mvp = glGetUniformLocation(gl->prog_mesh, "uMVP");
            GLint loc_tint = glGetUniformLocation(gl->prog_mesh, "uTint");
            rmj_mat4 vp = rmj_mat4_mul(frame->proj, frame->view);
            for (u32 i = 0; i < frame->visible_count; ++i) {
                const rmj_vk_draw_item* it = &frame->visible_items[i];
                const rmj_gl_buf* vbo = (const rmj_gl_buf*)it->vbo_backend_handle;
                const rmj_gl_buf* ibo = (const rmj_gl_buf*)it->ibo_backend_handle;
                if (!vbo || !ibo || !vbo->gl_id || !ibo->gl_id || it->index_count == 0) continue;
                bind_vertex_layout_gl(vbo, ibo);
                rmj_mat4 mvp = rmj_mat4_mul(vp, it->model);
                glUniformMatrix4fv(loc_mvp, 1, GL_FALSE, mvp.m);
                glUniform4fv(loc_tint, 1, &it->eff_tint.x);
                glDrawElementsBaseVertex(GL_TRIANGLES, (GLsizei)it->index_count, GL_UNSIGNED_INT,
                                         (const void*)(uintptr_t)(it->first_index * sizeof(u32)),
                                         (GLint)it->vertex_offset);
            }
        } else if (gl->prog_pbr) {
            i32 light_cnt = 0;
            i32 cx = (i32)RMJ_CLUSTER_X, cy = (i32)RMJ_CLUSTER_Y, cz = (i32)RMJ_CLUSTER_Z;
            f32 cnear = 0.1f, cfar = 300.0f;
            if (frame->clusters && frame->clusters->light_count > 0) {
                light_cnt = (i32)RMJ_MIN(frame->clusters->light_count, RMJ_MAX_GPU_LIGHTS);
                cx = (i32)frame->clusters->cluster_x;
                cy = (i32)frame->clusters->cluster_y;
                cz = (i32)frame->clusters->cluster_z;
                cnear = frame->clusters->near_z;
                cfar = frame->clusters->far_z;

                glBindBuffer(GL_TEXTURE_BUFFER, gl->tbo_lights_buf);
                glBufferSubData(GL_TEXTURE_BUFFER, 0, (GLsizeiptr)(sizeof(rmj_gpu_light) * (size_t)light_cnt),
                                frame->clusters->lights);
                glBindBuffer(GL_TEXTURE_BUFFER, gl->tbo_cells_buf);
                glBufferSubData(GL_TEXTURE_BUFFER, 0, (GLsizeiptr)(sizeof(rmj_cluster_cell) * RMJ_CLUSTER_COUNT),
                                frame->clusters->cells);
                u32 id_cnt = RMJ_MIN(frame->clusters->total_assigned_indices, RMJ_CLUSTER_MAX_INDICES);
                if (id_cnt > 0) {
                    glBindBuffer(GL_TEXTURE_BUFFER, gl->tbo_indices_buf);
                    glBufferSubData(GL_TEXTURE_BUFFER, 0, (GLsizeiptr)(sizeof(u32) * (size_t)id_cnt),
                                    frame->clusters->light_indices);
                }
            }

            glUseProgram(gl->prog_pbr);
            GLuint ubo_blk = glGetUniformBlockIndex(gl->prog_pbr, "FrameUBO");
            if (ubo_blk != GL_INVALID_INDEX) glUniformBlockBinding(gl->prog_pbr, ubo_blk, 0);

            glUniform4i(glGetUniformLocation(gl->prog_pbr, "uClusterMeta"), light_cnt, cx, cy, cz);
            glUniform2f(glGetUniformLocation(gl->prog_pbr, "uClusterNearFar"), cnear, cfar);

            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_2D, gl->shadow_tex);
            glUniform1i(glGetUniformLocation(gl->prog_pbr, "uShadowAtlas"), 0);

            glActiveTexture(GL_TEXTURE6);
            glBindTexture(GL_TEXTURE_BUFFER, gl->tbo_lights_tex);
            glUniform1i(glGetUniformLocation(gl->prog_pbr, "uClusterLights"), 6);

            glActiveTexture(GL_TEXTURE7);
            glBindTexture(GL_TEXTURE_BUFFER, gl->tbo_cells_tex);
            glUniform1i(glGetUniformLocation(gl->prog_pbr, "uClusterCells"), 7);

            glActiveTexture(GL_TEXTURE8);
            glBindTexture(GL_TEXTURE_BUFFER, gl->tbo_indices_tex);
            glUniform1i(glGetUniformLocation(gl->prog_pbr, "uClusterIndices"), 8);

            glActiveTexture(GL_TEXTURE9);
            glBindTexture(GL_TEXTURE_2D, gl->pt_shadow_tex);
            glUniform1i(glGetUniformLocation(gl->prog_pbr, "uPtShadowAtlas"), 9);

            glUniform1i(glGetUniformLocation(gl->prog_pbr, "uTexAlbedo"), 1);
            glUniform1i(glGetUniformLocation(gl->prog_pbr, "uTexNormal"), 2);
            glUniform1i(glGetUniformLocation(gl->prog_pbr, "uTexMR"), 3);
            glUniform1i(glGetUniformLocation(gl->prog_pbr, "uTexAO"), 4);
            glUniform1i(glGetUniformLocation(gl->prog_pbr, "uTexEmissive"), 5);

            GLint loc_model = glGetUniformLocation(gl->prog_pbr, "uModel");
            GLint loc_ar    = glGetUniformLocation(gl->prog_pbr, "uAlbedoRough");
            GLint loc_em    = glGetUniformLocation(gl->prog_pbr, "uEmitMetal");
            GLint loc_ao    = glGetUniformLocation(gl->prog_pbr, "uAo");
            GLint loc_nm    = glGetUniformLocation(gl->prog_pbr, "uHasNormalMap");
            GLint loc_gv    = glGetUniformLocation(gl->prog_pbr, "uGeoView");
            GLint loc_uvs   = glGetUniformLocation(gl->prog_pbr, "uUvScale");
            GLint loc_soff  = glGetUniformLocation(gl->prog_pbr, "uSkinOffset");
            GLint loc_scnt  = glGetUniformLocation(gl->prog_pbr, "uSkinCount");
            glUniform1i(loc_gv, (GLint)frame->geo_debug_mode);

            for (u32 i = 0; i < frame->visible_count; ++i) {
                const rmj_vk_draw_item* it = &frame->visible_items[i];
                const rmj_gl_buf* vbo = (const rmj_gl_buf*)it->vbo_backend_handle;
                const rmj_gl_buf* ibo = (const rmj_gl_buf*)it->ibo_backend_handle;
                if (!vbo || !ibo || !vbo->gl_id || !ibo->gl_id || it->index_count == 0) continue;
                bind_vertex_layout_gl(vbo, ibo);

                glActiveTexture(GL_TEXTURE1);
                glBindTexture(GL_TEXTURE_2D, resolve_gl_tex(gl, it->tex_albedo_id, gl->tex_default_white));
                glActiveTexture(GL_TEXTURE2);
                glBindTexture(GL_TEXTURE_2D, resolve_gl_tex(gl, it->tex_normal_id, gl->tex_default_normal));
                glActiveTexture(GL_TEXTURE3);
                glBindTexture(GL_TEXTURE_2D, resolve_gl_tex(gl, it->tex_mr_id, gl->tex_default_white));
                glActiveTexture(GL_TEXTURE4);
                glBindTexture(GL_TEXTURE_2D, resolve_gl_tex(gl, it->tex_ao_id, gl->tex_default_white));
                glActiveTexture(GL_TEXTURE5);
                glBindTexture(GL_TEXTURE_2D, resolve_gl_tex(gl, it->tex_emissive_id, gl->tex_default_white));

                glUniformMatrix4fv(loc_model, 1, GL_FALSE, it->model.m);
                glUniform4f(loc_ar, it->eff_tint.x, it->eff_tint.y, it->eff_tint.z,
                            RMJ_CLAMP(it->roughness, 0.0f, 1.0f));
                glUniform4f(loc_em, it->emission.x, it->emission.y, it->emission.z, it->metallic);
                glUniform1f(loc_ao, it->ao > 0.0f ? it->ao : 1.0f);
                glUniform1i(loc_nm, (it->tex_normal_id != 0) ? 1 : 0);
                glUniform2f(loc_uvs,
                            it->uv_scale.x > 0.0f ? it->uv_scale.x : 1.0f,
                            it->uv_scale.y > 0.0f ? it->uv_scale.y : 1.0f);
                glUniform1ui(loc_soff, it->skin_offset);
                glUniform1ui(loc_scnt, it->skin_count);

                glDrawElementsBaseVertex(GL_TRIANGLES, (GLsizei)it->index_count, GL_UNSIGNED_INT,
                                         (const void*)(uintptr_t)(it->first_index * sizeof(u32)),
                                         (GLint)it->vertex_offset);
            }
        }
    }

    /* Pass 3: ACES / Reinhard / Linear Tonemap -> Final Target */
    if (gl->headless && gl->fbo) glBindFramebuffer(GL_FRAMEBUFFER, gl->fbo);
    else glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glViewport(0, 0, (GLsizei)gl->width, (GLsizei)gl->height);
    glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    if (gl->prog_tonemap) {
        rmj_vec4 tp[6];
        rmj_pack_tonemap_sky_params(frame, tp);
        glUseProgram(gl->prog_tonemap);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, gl->hdr_tex);
        glUniform1i(glGetUniformLocation(gl->prog_tonemap, "uHdrTex"), 0);
        glUniform4fv(glGetUniformLocation(gl->prog_tonemap, "uP0"), 1, &tp[0].x);
        glUniform4fv(glGetUniformLocation(gl->prog_tonemap, "uP1"), 1, &tp[1].x);
        glUniform4fv(glGetUniformLocation(gl->prog_tonemap, "uP2"), 1, &tp[2].x);
        glUniform4fv(glGetUniformLocation(gl->prog_tonemap, "uP3"), 1, &tp[3].x);
        glUniform4fv(glGetUniformLocation(gl->prog_tonemap, "uP4"), 1, &tp[4].x);
        glUniform4fv(glGetUniformLocation(gl->prog_tonemap, "uP5"), 1, &tp[5].x);
        glDrawArrays(GL_TRIANGLES, 0, 3);
    }

    if (!gl->headless) {
        glXSwapBuffers(gl->dpy, gl->xwin);
    }
    return true;
}

rmj_hdr_stats rmj_gl_backend_get_hdr_stats(const rmj_gl_backend* c_gl) {
    rmj_gl_backend* gl = (rmj_gl_backend*)c_gl;
    if (!gl) return (rmj_hdr_stats){0};
    if (!gl->use_sw_raster && gl->headless && gl->hdr_fbo && gl->hdr_rgba_readback && gl->dpy && gl->ctx) {
        glXMakeCurrent(gl->dpy, (GLXDrawable)gl->pbuf, gl->ctx);
        glBindFramebuffer(GL_FRAMEBUFFER, gl->hdr_fbo);
        glReadPixels(0, 0, (GLsizei)gl->width, (GLsizei)gl->height, GL_RGBA, GL_FLOAT, gl->hdr_rgba_readback);
        size_t px = (size_t)gl->width * gl->height;
        f64 sum_lum = 0.0;
        f32 max_lum = 0.0f;
        u64 above1 = 0;
        for (size_t i = 0; i < px; ++i) {
            f32 r = gl->hdr_rgba_readback[i * 4 + 0];
            f32 g = gl->hdr_rgba_readback[i * 4 + 1];
            f32 b = gl->hdr_rgba_readback[i * 4 + 2];
            f32 lum = 0.2126f * r + 0.7152f * g + 0.0722f * b;
            if (lum > max_lum) max_lum = lum;
            if (lum > 1.0f) above1++;
            sum_lum += (f64)lum;
        }
        gl->last_hdr_stats.max_luminance = max_lum;
        gl->last_hdr_stats.avg_luminance = px > 0 ? (f32)(sum_lum / (f64)px) : 0.0f;
        gl->last_hdr_stats.hdr_pixels_above_1 = above1;
    }
    return gl->last_hdr_stats;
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
    rmj_backend_frame_params fp;
    memset(&fp, 0, sizeof(fp));
    fp.clear_color = clear_color;
    fp.view = view;
    fp.proj = proj;
    fp.visible_items = items;
    fp.visible_count = item_count;
    fp.shadow_items = items;
    fp.shadow_count = item_count;
    fp.tonemap_op = RMJ_TONEMAP_ACES_FILMIC;
    fp.exposure = 1.0f;
    fp.mode = mode;
    fp.pt_rgba8_if_fallback = pt_rgba8_if_fallback;
    return rmj_gl_backend_execute_frame(gl, &fp);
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

bool rmj_gl_particles_dispatch(
    rmj_gl_backend* gl,
    rmj_gpu_particle* io_particles,
    u32 count,
    const rmj_gpu_particle_params* params
) {
    if (!gl || !io_particles || !params || count == 0U ||
        !gl->caps.supports_compute || gl->use_sw_raster || !gl->dpy || !gl->ctx ||
        !gl->prog_particle_cs || !gl->ssbo_particles ||
        !gl->pfn_dispatch_compute || !gl->pfn_memory_barrier) {
        return false;
    }

    GLXDrawable draw = gl->headless ? (GLXDrawable)gl->pbuf : (GLXDrawable)gl->xwin;
    glXMakeCurrent(gl->dpy, draw, gl->ctx);

    size_t bytes = (size_t)count * sizeof(rmj_gpu_particle);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, gl->ssbo_particles);
    if (bytes > gl->ssbo_particles_cap) {
        glBufferData(GL_SHADER_STORAGE_BUFFER, (GLsizeiptr)bytes, io_particles, GL_DYNAMIC_COPY);
        gl->ssbo_particles_cap = bytes;
    } else {
        glBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, (GLsizeiptr)bytes, io_particles);
    }
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, gl->ssbo_particles);

    glUseProgram(gl->prog_particle_cs);
    glUniform4f(glGetUniformLocation(gl->prog_particle_cs, "uP0"),
                params->dt, params->sim_time, params->gravity, params->drag);
    glUniform4f(glGetUniformLocation(gl->prog_particle_cs, "uP1"),
                params->vortex, params->bounce, (f32)count, params->floor_y);
    glUniform4f(glGetUniformLocation(gl->prog_particle_cs, "uP2"),
                params->emitter_x, params->emitter_y, params->emitter_z, params->speed);
    glUniform4f(glGetUniformLocation(gl->prog_particle_cs, "uP3"),
                params->spread, params->base_life, params->base_size, params->turbulence);

    u32 groups = (count + 63U) / 64U;
    gl->pfn_dispatch_compute(groups, 1U, 1U);
    gl->pfn_memory_barrier(GL_SHADER_STORAGE_BARRIER_BIT | GL_BUFFER_UPDATE_BARRIER_BIT);

    glBindBuffer(GL_SHADER_STORAGE_BUFFER, gl->ssbo_particles);
    glGetBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, (GLsizeiptr)bytes, io_particles);

    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, 0);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
    glUseProgram(0);
    return true;
}

static bool ensure_gl_pt_ssbo(
    rmj_gl_backend* gl,
    u32 binding,
    size_t req_bytes,
    const void* upload_data,
    bool do_upload
) {
    size_t need = req_bytes > 64U ? req_bytes : 64U;
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, gl->pt_ssbos[binding]);
    if (need > gl->pt_ssbo_caps[binding]) {
        size_t alloc_bytes = need < 4096U ? 4096U : need;
        glBufferData(GL_SHADER_STORAGE_BUFFER, (GLsizeiptr)alloc_bytes, NULL, GL_DYNAMIC_COPY);
        gl->pt_ssbo_caps[binding] = alloc_bytes;
        do_upload = true;
    }
    if (do_upload && upload_data && req_bytes > 0U) {
        glBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, (GLsizeiptr)req_bytes, upload_data);
    }
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, binding, gl->pt_ssbos[binding]);
    return true;
}

bool rmj_gl_pathtrace_dispatch(
    rmj_gl_backend* gl,
    const rmj_gpu_pt_dispatch_desc* desc,
    u8* out_rgba8
) {
    if (!gl || !desc || !out_rgba8 || !gl->caps.supports_compute ||
        gl->use_sw_raster || !gl->dpy || !gl->ctx ||
        !gl->prog_pathtrace_cs || !gl->pt_ssbos[0] ||
        !gl->pfn_dispatch_compute || !gl->pfn_memory_barrier ||
        desc->width == 0U || desc->height == 0U) {
        return false;
    }

    GLXDrawable draw = gl->headless ? (GLXDrawable)gl->pbuf : (GLXDrawable)gl->xwin;
    glXMakeCurrent(gl->dpy, draw, gl->ctx);

    const rmj_bvh* bvh = desc->bvh;
    const u32 node_cnt = bvh ? bvh->node_count : 0U;
    const u32 tri_cnt = bvh ? bvh->tri_count : 0U;

    const size_t b_nodes = (size_t)node_cnt * sizeof(rmj_bvh_node);
    const size_t b_idx   = (size_t)tri_cnt * sizeof(u32);
    const size_t b_tris  = (size_t)tri_cnt * sizeof(rmj_rt_triangle);
    const size_t ml_vecs = (size_t)desc->material_count * 3U + (size_t)desc->light_count * 2U;
    const size_t b_ml    = ml_vecs * sizeof(rmj_vec4);
    const size_t px_cnt  = (size_t)desc->width * (size_t)desc->height;
    const size_t b_acc   = px_cnt * sizeof(rmj_vec4);
    const size_t b_out   = px_cnt * 4U;

    if (ml_vecs > gl->pt_ml_scratch_cap) {
        rmj_vec4* grown = (rmj_vec4*)rmj_realloc(
            RMJ_MEM_OPENGL, gl->pt_ml_scratch, ml_vecs * sizeof(rmj_vec4)
        );
        if (!grown) return false;
        gl->pt_ml_scratch = grown;
        gl->pt_ml_scratch_cap = ml_vecs;
    }
    if (ml_vecs > 0U) {
        rmj_pack_pt_ml_data(desc, gl->pt_ml_scratch);
    }

    ensure_gl_pt_ssbo(gl, 0U, b_nodes, bvh ? bvh->nodes : NULL, desc->bvh_dirty);
    ensure_gl_pt_ssbo(gl, 1U, b_idx,   bvh ? bvh->tri_indices : NULL, desc->bvh_dirty);
    ensure_gl_pt_ssbo(gl, 2U, b_tris,  bvh ? bvh->tris : NULL, desc->bvh_dirty);
    ensure_gl_pt_ssbo(gl, 3U, b_ml,    gl->pt_ml_scratch, true);
    ensure_gl_pt_ssbo(gl, 4U, b_acc,   NULL, false);
    ensure_gl_pt_ssbo(gl, 5U, b_out,   NULL, false);

    rmj_vec4 pc[8];
    rmj_pack_pt_push_constants(desc, pc);

    glUseProgram(gl->prog_pathtrace_cs);
    glUniform4fv(glGetUniformLocation(gl->prog_pathtrace_cs, "uPt"), 8, &pc[0].x);
    gl->pfn_dispatch_compute((desc->width + 7U) / 8U, (desc->height + 7U) / 8U, 1U);
    gl->pfn_memory_barrier(GL_SHADER_STORAGE_BARRIER_BIT | GL_BUFFER_UPDATE_BARRIER_BIT);

    glBindBuffer(GL_SHADER_STORAGE_BUFFER, gl->pt_ssbos[5]);
    glGetBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, (GLsizeiptr)b_out, out_rgba8);

    for (u32 i = 0; i < 6U; ++i) {
        glBindBufferBase(GL_SHADER_STORAGE_BUFFER, i, 0);
    }
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
    glUseProgram(0);
    return true;
}

static bool ensure_gl_erode_ssbos(rmj_gl_backend* gl, size_t req_bytes, const f32* init_data) {
    size_t alloc_bytes = req_bytes > 64U ? req_bytes : 64U;
    for (u32 i = 0; i < 2U; ++i) {
        glBindBuffer(GL_SHADER_STORAGE_BUFFER, gl->erode_ssbos[i]);
        if (alloc_bytes > gl->erode_ssbo_caps[i]) {
            glBufferData(GL_SHADER_STORAGE_BUFFER, (GLsizeiptr)alloc_bytes,
                         (i == 0U && init_data) ? init_data : NULL, GL_DYNAMIC_COPY);
            gl->erode_ssbo_caps[i] = alloc_bytes;
        } else if (i == 0U && init_data && req_bytes > 0U) {
            glBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, (GLsizeiptr)req_bytes, init_data);
        }
    }
    return true;
}

bool rmj_gl_terrain_erode_dispatch(
    rmj_gl_backend* gl,
    f32* io_heights,
    const rmj_gpu_terrain_erode_desc* desc
) {
    if (!gl || !io_heights || !desc || !gl->caps.supports_compute ||
        gl->use_sw_raster || !gl->dpy || !gl->ctx ||
        !gl->prog_erode_cs || !gl->erode_ssbos[0] || !gl->erode_ssbos[1] ||
        !gl->pfn_dispatch_compute || !gl->pfn_memory_barrier ||
        desc->grid_x == 0U || desc->grid_z == 0U) {
        return false;
    }

    GLXDrawable draw = gl->headless ? (GLXDrawable)gl->pbuf : (GLXDrawable)gl->xwin;
    glXMakeCurrent(gl->dpy, draw, gl->ctx);

    const u32 iters = desc->iterations ? desc->iterations : 1U;
    const size_t count = (size_t)desc->grid_x * (size_t)desc->grid_z;
    const size_t bytes = count * sizeof(f32);

    ensure_gl_erode_ssbos(gl, bytes, io_heights);

    rmj_vec4 ep[2];
    rmj_pack_terrain_erode_pc(desc, ep);

    glUseProgram(gl->prog_erode_cs);
    glUniform4fv(glGetUniformLocation(gl->prog_erode_cs, "uEp"), 2, &ep[0].x);

    const GLuint wg_x = (desc->grid_x + 15U) / 16U;
    const GLuint wg_z = (desc->grid_z + 15U) / 16U;
    for (u32 it = 0; it < iters; ++it) {
        const u32 src_i = it & 1U;
        const u32 dst_i = src_i ^ 1U;
        glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, gl->erode_ssbos[src_i]);
        glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, gl->erode_ssbos[dst_i]);
        gl->pfn_dispatch_compute(wg_x, wg_z, 1U);
        gl->pfn_memory_barrier(GL_SHADER_STORAGE_BARRIER_BIT | GL_BUFFER_UPDATE_BARRIER_BIT);
    }

    const u32 final_i = iters & 1U;
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, gl->erode_ssbos[final_i]);
    glGetBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, (GLsizeiptr)bytes, io_heights);

    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, 0);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, 0);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
    glUseProgram(0);
    return true;
}
