#ifndef RAMANUJ_RENDER_RHI_H
#define RAMANUJ_RENDER_RHI_H

#include "../core/types.h"
#include "../core/platform.h"
#include "bvh.h"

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

typedef struct rmj_vertex {
    rmj_vec3 pos;
    rmj_vec3 normal;
    rmj_vec2 uv;
    rmj_vec4 color;
} rmj_vertex;

typedef struct rmj_render_mesh {
    const rmj_vertex* vertices;
    u32 vertex_count;
    const u32* indices;
    u32 index_count;
} rmj_render_mesh;

typedef struct rmj_render_instance {
    u32 mesh_id;
    u32 material_id;
    rmj_mat4 transform;
    rmj_vec4 tint;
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
    const rmj_pt_light* lights;
    u32 light_count;
    const rmj_debug_line* debug_lines;
    u32 debug_line_count;
    bool scene_dirty; /* Triggers BVH / TLAS rebuild & PT accumulation reset */
} rmj_render_scene;

typedef struct rmj_rhi_desc {
    rmj_backend_type backend;
    rmj_render_mode mode;
    rmj_window* window;
    u32 width;
    u32 height;
    bool enable_validation;
    u32 pt_max_bounces;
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

bool rmj_rhi_render_frame(rmj_rhi* rhi, const rmj_render_scene* scene);
const u8* rmj_rhi_get_framebuffer_rgba8(const rmj_rhi* rhi, u32* out_w, u32* out_h);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_RHI_H */
