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
    /* T3.3-A extended hardware capabilities & queue topology */
    bool                 has_sync2;
    bool                 has_indirect_count;
    bool                 has_multi_draw_indirect;
    bool                 has_bda;
    bool                 has_bindless;
    bool                 has_sampler_anisotropy;
    bool                 has_swapchain;
    bool                 has_async_compute;
    bool                 has_dedicated_transfer;
    rmj_u32              graphics_family;
    rmj_u32              compute_family;
    rmj_u32              transfer_family;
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

/*
 * Platform-neutral Vulkan surface provider (T3.3-A Final Decisions).
 * Allows SDL3 (standalone runtime) and Qt6 QWindow+QVulkanInstance (editor)
 * to supply required WSI extensions and VkSurfaceKHR handles without leaking
 * SDL, Qt, X11, Wayland, or Vulkan types into public engine headers.
 */
typedef struct rmj_vk_surface_provider {
    /* Return array of required Vulkan instance extension names (e.g. VK_KHR_surface, ...). */
    const char* const* (*get_instance_extensions)(void* user_data, rmj_u32* out_count);
    /* Create a VkSurfaceKHR (written as rmj_u64 handle into *out_surface) using raw VkInstance. */
    rmj_result         (*create_surface)(void* user_data, void* raw_vk_instance, rmj_u64* out_surface);
    /* Destroy a surface created by create_surface (single-owner contract; may be NULL if caller owns it). */
    void               (*destroy_surface)(void* user_data, void* raw_vk_instance, rmj_u64 surface);
    /* Query current drawable pixel dimensions (0x0 means minimized). */
    void               (*get_drawable_size)(void* user_data, rmj_u32* out_width, rmj_u32* out_height);
    /* Optional present-support check; if NULL, vkGetPhysicalDeviceSurfaceSupportKHR is used. */
    bool               (*supports_present)(void* user_data, void* raw_vk_phys_device, rmj_u32 queue_family);
    void*              user_data;
} rmj_vk_surface_provider;

typedef enum rmj_vk_mem_tag {
    RMJ_VK_MEM_TAG_GEOMETRY = 0,
    RMJ_VK_MEM_TAG_TEXTURE,
    RMJ_VK_MEM_TAG_RENDER_TARGET,
    RMJ_VK_MEM_TAG_VFX,
    RMJ_VK_MEM_TAG_HUMAN,
    RMJ_VK_MEM_TAG_STAGING,
    RMJ_VK_MEM_TAG_UNIFORM,
    RMJ_VK_MEM_TAG_CLUSTER_CACHE,
    RMJ_VK_MEM_TAG_COUNT
} rmj_vk_mem_tag;

typedef struct rmj_vk_mem_tag_stats {
    rmj_u64 live_bytes;
    rmj_u64 peak_bytes;
    rmj_u64 budget_bytes; /* 0 = unbounded */
    rmj_u32 alloc_count;
} rmj_vk_mem_tag_stats;

typedef struct rmj_vk_mem_stats {
    rmj_u32 block_count;
    rmj_u32 suballoc_count;
    rmj_u32 dedicated_count;
    rmj_u64 live_bytes;
    rmj_u64 block_bytes;
    rmj_u64 peak_live_bytes;
} rmj_vk_mem_stats;

typedef struct rmj_vk_mem_stats_ex {
    rmj_vk_mem_stats     total;
    rmj_vk_mem_tag_stats tags[RMJ_VK_MEM_TAG_COUNT];
    rmj_u64              tlsf_alloc_ops;
    rmj_u64              tlsf_free_ops;
    rmj_u64              tlsf_coalesce_ops;
    rmj_u64              budget_reject_count;
} rmj_vk_mem_stats_ex;

typedef struct rmj_vk_rg_stats {
    rmj_u32 total_passes;
    rmj_u32 executed_passes;
    rmj_u32 culled_passes;
    rmj_u32 barrier_count;
    bool    used_sync2;
    bool    used_dynamic_rendering;
} rmj_vk_rg_stats;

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

typedef struct rmj_vk_vfx_draw_desc {
    rmj_u32     struct_size;
    rmj_u32     version;
    const void* vert_spv;
    rmj_usize   vert_spv_size;
    const void* frag_spv;
    rmj_usize   frag_spv_size;
} rmj_vk_vfx_draw_desc;

typedef struct rmj_vk_vfx_sim rmj_vk_vfx_sim;

struct rmj_vfx_sim_ubo;

typedef struct rmj_vk_vfx_draw_item {
    rmj_vk_vfx_sim*              sim;
    const struct rmj_vfx_sim_ubo* sim_ubo; /* if non-NULL, dispatches compute step in same frame cmdbuf! */
    rmj_u32                      spawn_budget;
    rmj_u32                      frame_seed;
} rmj_vk_vfx_draw_item;

typedef enum rmj_vk_present_mode {
    RMJ_VK_PRESENT_FIFO = 0,
    RMJ_VK_PRESENT_MAILBOX,
    RMJ_VK_PRESENT_IMMEDIATE
} rmj_vk_present_mode;

typedef struct rmj_vk_swapchain rmj_vk_swapchain;

typedef struct rmj_vk_swapchain_desc {
    rmj_u32                        struct_size;
    rmj_u32                        version;
    const rmj_vk_surface_provider* provider;
    rmj_u32                        width;
    rmj_u32                        height;
    rmj_vk_present_mode            present_mode;
    bool                           srgb;
} rmj_vk_swapchain_desc;

typedef void (*rmj_vk_retire_fn)(void* handle, void* user_data);

typedef struct rmj_vk_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    const rmj_allocator* alloc;
    const char* app_name;
    bool enable_validation;
    rmj_u32 frames_in_flight; /* 0 defaults to 2 (clamped [2..4]) */
    /* Optional T3.3-A additions (safe when zero-initialized with struct_size == old size) */
    const rmj_vk_surface_provider* surface_provider;
    bool enable_swapchain;
    bool enable_bda;
} rmj_vk_desc;

RMJ_API rmj_result rmj_vk_create(const rmj_vk_desc* desc, rmj_vk_backend** out_vk);
RMJ_API void       rmj_vk_destroy(rmj_vk_backend* vk);

/* Returns opaque VkInstance pointer for external adapters (e.g. QVulkanInstance::setVkInstance). */
RMJ_API void*      rmj_vk_get_instance_raw(const rmj_vk_backend* vk);

RMJ_API void       rmj_vk_get_caps(const rmj_vk_backend* vk, rmj_vk_caps* out_caps);
RMJ_API rmj_u64    rmj_vk_current_timeline_value(const rmj_vk_backend* vk);
RMJ_API rmj_u64    rmj_vk_completed_timeline_value(const rmj_vk_backend* vk);
RMJ_API rmj_u64    rmj_vk_validation_errors(const rmj_vk_backend* vk);
RMJ_API void       rmj_vk_get_mem_stats(const rmj_vk_backend* vk, rmj_vk_mem_stats* out_stats);
RMJ_API void       rmj_vk_get_mem_stats_ex(const rmj_vk_backend* vk, rmj_vk_mem_stats_ex* out_stats);
RMJ_API rmj_result rmj_vk_set_mem_budget(rmj_vk_backend* vk, rmj_vk_mem_tag tag, rmj_u64 budget_bytes);
RMJ_API void       rmj_vk_get_last_rg_stats(const rmj_vk_backend* vk, rmj_vk_rg_stats* out_stats);

/* Initialize/resize the offscreen PBR + 4-cascade CSM graphics pipeline using caller-loaded SPIR-V. */
RMJ_API rmj_result rmj_vk_pipeline_init(rmj_vk_backend* vk, const rmj_vk_pipeline_desc* desc);
RMJ_API rmj_result rmj_vk_pipeline_resize(rmj_vk_backend* vk, rmj_u32 width, rmj_u32 height);

/* Initialize the zero-readback GPU VFX indirect billboard draw pipeline (shaders/vfx_draw.{vert,frag}). */
RMJ_API rmj_result rmj_vk_vfx_draw_init(rmj_vk_backend* vk, const rmj_vk_vfx_draw_desc* desc);

/* Upload a CPU mesh payload into DEVICE_LOCAL VRAM via staging buffer + explicit transfer->vertex/index barrier. */
RMJ_API rmj_result rmj_vk_upload_mesh(rmj_vk_backend* vk, const rmj_mesh_payload* mesh, rmj_vk_mesh_h* out_handle);
RMJ_API rmj_result rmj_vk_destroy_mesh(rmj_vk_backend* vk, rmj_vk_mesh_h handle);

/* Upload a CPU RGBA8 texture into DEVICE_LOCAL VRAM with GPU mipmap generation (vkCmdBlitImage). */
RMJ_API rmj_result rmj_vk_upload_texture(rmj_vk_backend* vk, const rmj_texture_payload* tex, rmj_vk_tex_h* out_handle);
RMJ_API rmj_result rmj_vk_destroy_texture(rmj_vk_backend* vk, rmj_vk_tex_h handle);

/*
 * Record & submit a full GPU frame through the live Render Graph:
 *   CSM shadow pass -> reverse-Z opaque PBR pass -> optional VFX compute + indirect draw
 *   -> optional RGBA8 readback into out_rgba8.
 * draw_textures may be NULL; vfx_draws may be NULL (vfx_count == 0).
 */
RMJ_API rmj_result rmj_vk_render_offscreen_vfx(
    rmj_vk_backend* vk,
    const rmj_render_snapshot* snap,
    const rmj_vk_mesh_h* draw_meshes,
    const rmj_vk_material_ubo* draw_materials,
    const rmj_vk_material_textures* draw_textures,
    rmj_u32 draw_count,
    const rmj_vk_vfx_draw_item* vfx_draws,
    rmj_u32 vfx_count,
    rmj_vec3 sun_dir,
    rmj_f32 sun_intensity,
    rmj_vec3 sun_color,
    rmj_f32 exposure,
    rmj_u8* out_rgba8,
    rmj_usize out_rgba_bytes
);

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

/* Platform-neutral Vulkan swapchain lifecycle (interactive presentation mode, ENG-011). */
RMJ_API rmj_result rmj_vk_swapchain_create(rmj_vk_backend* vk, const rmj_vk_swapchain_desc* desc,
                                           rmj_vk_swapchain** out_sc);
RMJ_API void       rmj_vk_swapchain_destroy(rmj_vk_swapchain* sc);
RMJ_API rmj_result rmj_vk_swapchain_resize(rmj_vk_swapchain* sc, rmj_u32 width, rmj_u32 height);
RMJ_API void       rmj_vk_swapchain_extent(const rmj_vk_swapchain* sc, rmj_u32* out_w, rmj_u32* out_h);
RMJ_API rmj_u32    rmj_vk_swapchain_image_count(const rmj_vk_swapchain* sc);
RMJ_API rmj_result rmj_vk_swapchain_render_and_present(
    rmj_vk_swapchain* sc,
    const rmj_render_snapshot* snap,
    const rmj_vk_mesh_h* draw_meshes,
    const rmj_vk_material_ubo* draw_materials,
    const rmj_vk_material_textures* draw_textures,
    rmj_u32 draw_count,
    rmj_vec3 sun_dir,
    rmj_f32 sun_intensity,
    rmj_vec3 sun_color,
    rmj_f32 exposure,
    bool* out_needs_recreate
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
