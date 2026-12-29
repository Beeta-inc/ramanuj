#ifndef RAMANUJ_RENDER_VULKAN_BACKEND_H
#define RAMANUJ_RENDER_VULKAN_BACKEND_H

#include "../assets/assets.h"
#include "../core/alloc.h"
#include "../core/handle.h"
#include "../core/math.h"
#include "../core/result.h"
#include "snapshot.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Opaque Vulkan-First Backend Interface (architecture/09_rendering_and_vulkan.md, ADR-003/ADR-007).
 *
 * Strictly zero Vulkan headers appear in any public header. All Vk* types live
 * solely inside src/render/vulkan/.
 */

typedef struct rmj_vk_backend rmj_vk_backend;

typedef struct rmj_vk_mesh_h {
    rmj_handle handle;
} rmj_vk_mesh_h;

typedef struct rmj_vk_tex_h {
    rmj_handle handle;
} rmj_vk_tex_h;

#define RMJ_VK_MESH_H_INVALID ((rmj_vk_mesh_h){ RMJ_HANDLE_INVALID })
#define RMJ_VK_TEX_H_INVALID  ((rmj_vk_tex_h){ RMJ_HANDLE_INVALID })

typedef enum rmj_vk_quality_tier {
    RMJ_VK_QUALITY_NONE = 0,
    RMJ_VK_QUALITY_LOW,
    RMJ_VK_QUALITY_MEDIUM,
    RMJ_VK_QUALITY_HIGH,
    RMJ_VK_QUALITY_ULTRA
} rmj_vk_quality_tier;

typedef struct rmj_vk_caps {
    bool                 available;
    bool                 validation_enabled;
    bool                 is_discrete_gpu;
    bool                 has_timeline_semaphores;
    bool                 has_dynamic_rendering;
    bool                 has_ray_tracing;
    bool                 has_mesh_shaders;
    bool                 has_tessellation;
    rmj_u32              api_version_major;
    rmj_u32              api_version_minor;
    rmj_u32              vendor_id;
    rmj_u32              device_id;
    rmj_u64              device_local_bytes;
    rmj_u32              max_image_dim_2d;
    rmj_u32              max_push_constant_size;
    rmj_vk_quality_tier  recommended_tier;
    char                 device_name[256];
} rmj_vk_caps;

/* Shared std140 UBO/PC structs verified against shaders/pbr.{vert,frag} via _Static_assert */
typedef struct rmj_vk_frame_ubo {
    rmj_mat4 view;
    rmj_mat4 view_proj;
    rmj_vec4 camera_pos;
    rmj_vec4 sun_dir_intensity;  /* xyz = world dir light travels, w = intensity */
    rmj_vec4 sun_color_exposure; /* rgb = linear color, w = exposure */
    rmj_mat4 csm_vp[RMJ_RENDER_MAX_CSM_CASCADES];
    rmj_vec4 csm_splits;         /* split view depths (x,y,z,w) */
    rmj_vec4 params;             /* x=cascade_count, y=shadow_texel_size, z=shadow_bias, w=reserved */
} rmj_vk_frame_ubo;

typedef struct rmj_vk_material_ubo {
    rmj_vec4 base_color;
    rmj_vec4 emissive_pad;
    rmj_f32  metallic;
    rmj_f32  roughness;
    rmj_f32  ao;
    rmj_f32  normal_scale;
} rmj_vk_material_ubo;

typedef struct rmj_vk_material_textures {
    rmj_vk_tex_h albedo;
    rmj_vk_tex_h normal;
    rmj_vk_tex_h mr;
    rmj_vk_tex_h emissive;
} rmj_vk_material_textures;

typedef struct rmj_vk_object_pc {
    rmj_mat4 world;
    rmj_mat4 normal_mat;
} rmj_vk_object_pc;

typedef struct rmj_vk_pipeline_desc {
    rmj_u32      struct_size;
    rmj_u32      version;
    const void*  vert_spv;
    rmj_usize    vert_spv_size;
    const void*  frag_spv;
    rmj_usize    frag_spv_size;
    const void*  shadow_vert_spv;
    rmj_usize    shadow_vert_spv_size;
    rmj_u32      width;             /* offscreen target width (0 defaults to 1280) */
    rmj_u32      height;            /* offscreen target height (0 defaults to 720) */
    rmj_u32      shadow_resolution; /* CSM per-cascade res (0 defaults to 1024; clamped [256..4096]) */
    rmj_u32      max_gpu_meshes;    /* 0 defaults to 1024 */
    rmj_u32      max_gpu_textures;  /* 0 defaults to 1024 */
} rmj_vk_pipeline_desc;

typedef void (*rmj_vk_retire_fn)(void* handle, void* user_data);

typedef struct rmj_vk_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    const rmj_allocator* alloc;
    const char* app_name;
    bool enable_validation;
    rmj_u32 frames_in_flight; /* 0 defaults to 2 (clamped [2..4]) */
} rmj_vk_desc;

typedef struct rmj_vk_mem_stats {
    rmj_u32 block_count;
    rmj_u32 suballoc_count;
    rmj_u32 dedicated_count;
    rmj_u64 live_bytes;
    rmj_u64 block_bytes;
    rmj_u64 peak_live_bytes;
} rmj_vk_mem_stats;

RMJ_API rmj_result rmj_vk_create(const rmj_vk_desc* desc, rmj_vk_backend** out_vk);
RMJ_API void       rmj_vk_destroy(rmj_vk_backend* vk);

RMJ_API void       rmj_vk_get_caps(const rmj_vk_backend* vk, rmj_vk_caps* out_caps);
RMJ_API rmj_u64    rmj_vk_current_timeline_value(const rmj_vk_backend* vk);
RMJ_API rmj_u64    rmj_vk_completed_timeline_value(const rmj_vk_backend* vk);
RMJ_API rmj_u64    rmj_vk_validation_errors(const rmj_vk_backend* vk);
RMJ_API void       rmj_vk_get_mem_stats(const rmj_vk_backend* vk, rmj_vk_mem_stats* out_stats);

/* Initialize/resize the offscreen PBR + 4-cascade CSM graphics pipeline using caller-loaded SPIR-V. */
RMJ_API rmj_result rmj_vk_pipeline_init(rmj_vk_backend* vk, const rmj_vk_pipeline_desc* desc);
RMJ_API rmj_result rmj_vk_pipeline_resize(rmj_vk_backend* vk, rmj_u32 width, rmj_u32 height);

/* Upload a CPU mesh payload into DEVICE_LOCAL VRAM via staging buffer + transfer barrier. */
RMJ_API rmj_result rmj_vk_upload_mesh(rmj_vk_backend* vk, const rmj_mesh_payload* mesh, rmj_vk_mesh_h* out_handle);
RMJ_API rmj_result rmj_vk_destroy_mesh(rmj_vk_backend* vk, rmj_vk_mesh_h handle);

/* Upload a CPU RGBA8 texture into DEVICE_LOCAL VRAM with GPU mipmap generation (vkCmdBlitImage). */
RMJ_API rmj_result rmj_vk_upload_texture(rmj_vk_backend* vk, const rmj_texture_payload* tex, rmj_vk_tex_h* out_handle);
RMJ_API rmj_result rmj_vk_destroy_texture(rmj_vk_backend* vk, rmj_vk_tex_h handle);

/*
 * Record & submit a full GPU frame: CSM shadow pass (snap->cascade_count cascades;
 * 0 disables shadows) -> reverse-Z opaque PBR pass -> optional RGBA8 readback into
 * out_rgba8 (must be >= width * height * 4 bytes).
 * draw_textures may be NULL (binds default 1x1 fallback textures for all draws).
 * Signals the backend timeline semaphore and collects safely completed deferred retirements.
 */
RMJ_API rmj_result rmj_vk_render_offscreen_textured(
    rmj_vk_backend* vk,
    const rmj_render_snapshot* snap,
    const rmj_vk_mesh_h* draw_meshes,
    const rmj_vk_material_ubo* draw_materials,
    const rmj_vk_material_textures* draw_textures,
    rmj_u32 draw_count,
    rmj_vec3 sun_dir,
    rmj_f32 sun_intensity,
    rmj_vec3 sun_color,
    rmj_f32 exposure,
    rmj_u8* out_rgba8,
    rmj_usize out_rgba_bytes
);

RMJ_API rmj_result rmj_vk_render_offscreen(
    rmj_vk_backend* vk,
    const rmj_render_snapshot* snap,
    const rmj_vk_mesh_h* draw_meshes,
    const rmj_vk_material_ubo* draw_materials,
    rmj_u32 draw_count,
    rmj_vec3 sun_dir,
    rmj_f32 sun_intensity,
    rmj_vec3 sun_color,
    rmj_f32 exposure,
    rmj_u8* out_rgba8,
    rmj_usize out_rgba_bytes
);

/*
 * Deferred GPU retirement queue: callbacks run ONLY once the GPU timeline/fence
 * proves the frame value has completed, preventing use-while-in-flight bugs.
 */
RMJ_API rmj_result rmj_vk_defer_retire(rmj_vk_backend* vk, rmj_u64 retire_after_value,
                                       rmj_vk_retire_fn fn, void* handle, void* user_data);
RMJ_API rmj_u32    rmj_vk_collect_retired(rmj_vk_backend* vk, rmj_u64 completed_value);
RMJ_API rmj_result rmj_vk_wait_idle(rmj_vk_backend* vk);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_VULKAN_BACKEND_H */
