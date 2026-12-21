#ifndef RAMANUJ_RENDER_RHI_H
#define RAMANUJ_RENDER_RHI_H

#include "../core/types.h"
#include "../core/platform.h"
#include "bvh.h"
#include "texture.h"
#include "culling.h"
#include "csm.h"
#include "clustered.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum rmj_backend_type {
    RMJ_BACKEND_AUTO = 0,
    RMJ_BACKEND_VULKAN,
    RMJ_BACKEND_OPENGL
} rmj_backend_type;

typedef enum rmj_render_mode {
    RMJ_RENDER_RASTER = 0,
    RMJ_RENDER_RAYTRACE,
    RMJ_RENDER_PATHTRACE
} rmj_render_mode;

typedef struct rmj_gpu_caps {
    char device_name[256];
    u32 vendor_id;
    u32 device_id;
    u32 api_version_major;
    u32 api_version_minor;
    bool is_software_device;
    bool supports_compute;
    bool supports_acceleration_structure;
    bool supports_ray_tracing_pipeline;
    bool supports_ray_query;
    u32 max_ray_recursion_depth;
} rmj_gpu_caps;

typedef struct rmj_render_instance {
    u32 mesh_id;
    u32 material_id;
    rmj_mat4 transform;
    rmj_vec4 tint;
    u32 skin_offset; /* offset into rmj_render_scene::skin_matrices */
    u32 skin_count;  /* 0 = rigid mesh, > 0 = skinned */
} rmj_render_instance;

typedef struct rmj_debug_line {
    rmj_vec3 a;
    rmj_vec3 b;
    rmj_vec4 color;
} rmj_debug_line;

typedef struct rmj_render_scene {
    rmj_pt_camera camera;
    rmj_mat4 view;
    rmj_mat4 proj;
    const rmj_render_mesh* meshes;
    u32 mesh_count;
    const rmj_render_instance* instances;
    u32 instance_count;
    const rmj_material* materials;
    u32 material_count;
    const rmj_texture_asset* textures;
    u32 texture_count;
    const rmj_mat4* skin_matrices;
    u32 skin_matrix_count;
    const rmj_pt_light* lights;
    u32 light_count;
    const rmj_debug_line* debug_lines;
    u32 debug_line_count;
    bool scene_dirty;
} rmj_render_scene;

/* ============================================================================
 * RHI v2 — Handle-Based Persistent Resources & Command Encoding
 * ============================================================================ */

typedef struct rmj_rhi_buffer_h   { u32 id; } rmj_rhi_buffer_h;
typedef struct rmj_rhi_texture_h  { u32 id; } rmj_rhi_texture_h;
typedef struct rmj_rhi_material_h { u32 id; } rmj_rhi_material_h;
typedef struct rmj_rhi_pipeline_h { u32 id; } rmj_rhi_pipeline_h;

#define RMJ_RHI_HANDLE_VALID(h) ((h).id != 0)

typedef enum rmj_rhi_buffer_usage {
    RMJ_RHI_BUFFER_VERTEX = 1 << 0,
    RMJ_RHI_BUFFER_INDEX  = 1 << 1,
    RMJ_RHI_BUFFER_UNIFORM = 1 << 2,
    RMJ_RHI_BUFFER_STORAGE = 1 << 3
} rmj_rhi_buffer_usage;

typedef struct rmj_rhi_buffer_desc {
    size_t size;
    u32 usage;
    const void* initial_data;
} rmj_rhi_buffer_desc;

typedef enum rmj_rhi_tex_format {
    RMJ_RHI_TEX_RGBA8 = 0,
    RMJ_RHI_TEX_RGBA16F,
    RMJ_RHI_TEX_D32F
} rmj_rhi_tex_format;

typedef struct rmj_rhi_texture_desc {
    u32 width;
    u32 height;
    rmj_rhi_tex_format format;
    const void* initial_data;
} rmj_rhi_texture_desc;

typedef struct rmj_rhi_material_desc {
    rmj_vec3 albedo;
    f32 roughness;
    rmj_vec3 emission;
    f32 metallic;
    f32 ao; /* <= 0 defaults to 1.0 */
    rmj_vec2 uv_scale; /* <= 0 defaults to 1.0 */
    rmj_rhi_texture_h albedo_tex;
    rmj_rhi_texture_h normal_tex;
    rmj_rhi_texture_h metallic_roughness_tex;
    rmj_rhi_texture_h ao_tex;
    rmj_rhi_texture_h emissive_tex;
} rmj_rhi_material_desc;

typedef struct rmj_rhi_pipeline_desc {
    bool depth_test;
    bool depth_write;
    bool cull_backface;
} rmj_rhi_pipeline_desc;

typedef struct rmj_rhi_draw_cmd {
    rmj_rhi_pipeline_h pipeline;
    rmj_rhi_buffer_h vbo;
    rmj_rhi_buffer_h ibo;
    u32 index_count;
    u32 first_index;
    i32 vertex_offset;
    rmj_mat4 model;
    rmj_rhi_material_h material;
    rmj_vec4 tint;
    u32 skin_offset;
    u32 skin_count;
} rmj_rhi_draw_cmd;

typedef struct rmj_rhi_desc {
    rmj_backend_type backend;
    rmj_render_mode mode;
    rmj_window* window;
    u32 width;
    u32 height;
    bool enable_validation;
    u32 pt_max_bounces;
    rmj_tonemap_op tonemap;
    f32 exposure;
    u32 shadow_res;
} rmj_rhi_desc;

typedef struct rmj_rhi rmj_rhi;

rmj_rhi* rmj_rhi_create(const rmj_rhi_desc* desc);
void rmj_rhi_destroy(rmj_rhi* rhi);
void rmj_rhi_resize(rmj_rhi* rhi, u32 width, u32 height);
void rmj_rhi_set_mode(rmj_rhi* rhi, rmj_render_mode mode);
rmj_render_mode rmj_rhi_get_mode(const rmj_rhi* rhi);
rmj_backend_type rmj_rhi_get_backend(const rmj_rhi* rhi);
const rmj_gpu_caps* rmj_rhi_get_caps(const rmj_rhi* rhi);
u32 rmj_rhi_get_pt_samples(const rmj_rhi* rhi);

void rmj_rhi_set_tonemap(rmj_rhi* rhi, rmj_tonemap_op op, f32 exposure);
void rmj_rhi_set_sun(rmj_rhi* rhi, rmj_vec3 dir_to_sun, rmj_vec3 color, f32 intensity);
rmj_cull_stats rmj_rhi_get_cull_stats(const rmj_rhi* rhi);
rmj_hdr_stats rmj_rhi_get_hdr_stats(const rmj_rhi* rhi);
const rmj_csm_data* rmj_rhi_get_csm(const rmj_rhi* rhi);

/* RHI v2 Resource Management */
rmj_rhi_buffer_h   rmj_rhi_create_buffer(rmj_rhi* rhi, const rmj_rhi_buffer_desc* desc);
bool               rmj_rhi_update_buffer(rmj_rhi* rhi, rmj_rhi_buffer_h h, size_t offset, const void* data, size_t size);
void               rmj_rhi_destroy_buffer(rmj_rhi* rhi, rmj_rhi_buffer_h h);

rmj_rhi_texture_h  rmj_rhi_create_texture(rmj_rhi* rhi, const rmj_rhi_texture_desc* desc);
void               rmj_rhi_destroy_texture(rmj_rhi* rhi, rmj_rhi_texture_h h);

rmj_rhi_material_h rmj_rhi_create_material(rmj_rhi* rhi, const rmj_rhi_material_desc* desc);
bool               rmj_rhi_update_material(rmj_rhi* rhi, rmj_rhi_material_h h, const rmj_rhi_material_desc* desc);
void               rmj_rhi_destroy_material(rmj_rhi* rhi, rmj_rhi_material_h h);

rmj_rhi_pipeline_h rmj_rhi_create_pipeline(rmj_rhi* rhi, const rmj_rhi_pipeline_desc* desc);
void               rmj_rhi_destroy_pipeline(rmj_rhi* rhi, rmj_rhi_pipeline_h h);

/* RHI v2 Command Encoding */
bool rmj_rhi_begin_frame(rmj_rhi* rhi, rmj_vec4 clear_color);
void rmj_rhi_cmd_set_camera(rmj_rhi* rhi, rmj_mat4 view, rmj_mat4 proj);
void rmj_rhi_cmd_draw_indexed(rmj_rhi* rhi, const rmj_rhi_draw_cmd* cmd);
bool rmj_rhi_end_frame(rmj_rhi* rhi);

/* High-level scene helper (caches scene meshes into RHI v2 buffers & encodes draw commands) */
bool rmj_rhi_render_frame(rmj_rhi* rhi, const rmj_render_scene* scene);
const u8* rmj_rhi_get_framebuffer_rgba8(const rmj_rhi* rhi, u32* out_w, u32* out_h);
bool rmj_rhi_hot_reload_shaders(rmj_rhi* rhi, const char* shader_dir);
void rmj_rhi_set_legacy_override(rmj_rhi* rhi, bool enable);
bool rmj_rhi_get_legacy_override(const rmj_rhi* rhi);
void rmj_rhi_set_csm_params(rmj_rhi* rhi, f32 lambda, f32 depth_bias);
void rmj_rhi_set_pt_bounces(rmj_rhi* rhi, u32 bounces);
void rmj_rhi_set_sky_params(rmj_rhi* rhi, rmj_vec3 visual_sun_dir, f32 fog_density, f32 cloud_coverage, f32 time_sec);
rmj_vec3 rmj_rhi_eval_atmosphere(
    rmj_vec3 ray_dir,
    rmj_vec3 sun_dir,
    rmj_vec3 sun_color,
    f32 sun_intensity,
    f32 fog_density,
    f32 cloud_coverage,
    f32 time_sec
);

/* Backend-agnostic GPU Compute Particle Simulation */
typedef struct rmj_gpu_particle {
    f32 px, py, pz, age;
    f32 vx, vy, vz, max_age;
    f32 r, g, b, size;
} rmj_gpu_particle;

typedef struct rmj_gpu_particle_params {
    f32 dt;
    f32 sim_time;
    f32 gravity;
    f32 drag;
    f32 vortex;
    f32 bounce;
    f32 count_f;
    f32 floor_y;
    f32 emitter_x, emitter_y, emitter_z, speed;
    f32 spread, base_life, base_size, turbulence;
} rmj_gpu_particle_params;

bool rmj_rhi_supports_gpu_compute(const rmj_rhi* rhi);
bool rmj_rhi_dispatch_particles(
    rmj_rhi* rhi,
    rmj_gpu_particle* io_particles,
    u32 count,
    const rmj_gpu_particle_params* params
);

/* Backend-agnostic GPU Compute SAH-BVH Raytracer / Progressive Path Tracer */
typedef struct rmj_gpu_pt_dispatch_desc {
    const rmj_bvh* bvh;
    const rmj_material* materials;
    u32 material_count;
    const rmj_pt_light* lights;
    u32 light_count;
    rmj_pt_camera camera;
    rmj_vec3 sun_dir;
    rmj_vec3 sun_color;
    f32 sun_intensity;
    rmj_vec3 sky_sun_dir;
    f32 fog_density;
    f32 cloud_coverage;
    f32 time_sec;
    u32 width;
    u32 height;
    u32 sample_count; /* 1 = reset accumulation, >1 = progressive blend */
    u32 max_bounces;
    bool rt_direct_only;
    bool bvh_dirty;
} rmj_gpu_pt_dispatch_desc;

typedef enum rmj_geo_debug_mode {
    RMJ_GEO_VIEW_LIT = 0,
    RMJ_GEO_VIEW_CLAY = 1,
    RMJ_GEO_VIEW_NORMALS = 2,
    RMJ_GEO_VIEW_SLOPE = 3,
    RMJ_GEO_VIEW_CURVATURE = 4
} rmj_geo_debug_mode;

void rmj_rhi_set_geo_debug_mode(rmj_rhi* rhi, rmj_geo_debug_mode mode);
rmj_geo_debug_mode rmj_rhi_get_geo_debug_mode(const rmj_rhi* rhi);

bool rmj_rhi_dispatch_pathtrace(
    rmj_rhi* rhi,
    const rmj_gpu_pt_dispatch_desc* desc,
    u8* out_rgba8
);

/* Backend-agnostic GPU Compute Terrain Erosion (Hydraulic & Thermal Ping-Pong) */
typedef struct rmj_gpu_terrain_erode_desc {
    u32 grid_x;
    u32 grid_z;
    f32 cell_size;
    u32 mode; /* 0 = hydraulic, 1 = thermal */
    u32 iterations;
    f32 rain_strength;
    f32 talus_tan;
    f32 rate;
    f32 sediment_cap;
} rmj_gpu_terrain_erode_desc;

bool rmj_rhi_dispatch_terrain_erode(
    rmj_rhi* rhi,
    f32* io_heights,
    const rmj_gpu_terrain_erode_desc* desc
);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_RHI_H */
