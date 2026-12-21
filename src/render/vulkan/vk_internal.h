#ifndef RAMANUJ_RENDER_VK_INTERNAL_H
#define RAMANUJ_RENDER_VK_INTERNAL_H

#define VK_USE_PLATFORM_XLIB_KHR
#include <X11/Xlib.h>
#include <vulkan/vulkan.h>

#include "ramanuj/render/vulkan_backend.h"
#include "ramanuj/render/spirv_embed.h"
#include "ramanuj/core/log.h"

#define RMJ_VK_SLAB_SIZE (16ULL * 1024ULL * 1024ULL) /* 16 MiB default GPU memory slab */
#define RMJ_VK_MAX_SPANS 256

typedef struct rmj_vk_span {
    VkDeviceSize offset;
    VkDeviceSize size;
    bool used;
} rmj_vk_span;

typedef struct rmj_vk_slab {
    VkDeviceMemory memory;
    VkDeviceSize size;
    uint32_t mem_type_idx;
    bool host_visible;
    bool device_address;
    void* mapped_base;
    rmj_vk_span spans[RMJ_VK_MAX_SPANS];
    u32 span_count;
} rmj_vk_slab;

typedef struct rmj_vk_alloc_handle {
    u32 slab_index;
    VkDeviceSize offset;
    VkDeviceSize size;
    VkDeviceMemory memory;
    void* mapped;
} rmj_vk_alloc_handle;

typedef struct rmj_vk_allocator {
    rmj_vk_slab* slabs;
    u32 slab_count;
    u32 slab_capacity;
    VkDeviceSize total_allocated_bytes;
    VkDeviceSize total_used_bytes;
    VkDeviceSize buffer_image_granularity;
} rmj_vk_allocator;

typedef struct rmj_vk_buffer {
    VkBuffer handle;
    rmj_vk_alloc_handle alloc;
    VkDeviceSize size;
} rmj_vk_buffer;

typedef struct rmj_vk_image {
    VkImage handle;
    VkImageView view;
    rmj_vk_alloc_handle alloc;
    u32 width;
    u32 height;
    VkFormat format;
    VkImageLayout layout;
} rmj_vk_image;

typedef struct rmj_vk_blas_entry {
    VkAccelerationStructureKHR handle;
    rmj_vk_buffer buffer;
    VkDeviceAddress device_addr;
    u32 tri_count;
} rmj_vk_blas_entry;

#define RMJ_VK_TEX_CACHE_CAP 128U
#define RMJ_VK_PBR_SETS_CAP  64U

typedef struct rmj_vk_cached_tex {
    bool used;
    u32 id;
    u64 version;
    u32 width;
    u32 height;
    rmj_vk_image img;
} rmj_vk_cached_tex;

typedef struct rmj_vk_pbr_pc {
    rmj_mat4 model;
    rmj_vec4 albedo_rough;
    rmj_vec4 emit_metal;
    f32 ao;
    u32 has_normal_map;
    f32 uv_scale_x;
    f32 uv_scale_y;
    u32 skin_offset;
    u32 skin_count;
    u32 geo_debug_mode;
    u32 _pad1;
} rmj_vk_pbr_pc;

typedef struct rmj_vk_frame_ubo {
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
} rmj_vk_frame_ubo;

typedef struct rmj_vk_tonemap_pc {
    rmj_vec4 p[6];
} rmj_vk_tonemap_pc;

struct rmj_vk_backend {
    rmj_window* window;
    bool headless;
    u32 width;
    u32 height;
    u32 shadow_res;
    u32 pt_shadow_res;

    VkInstance instance;
    VkPhysicalDevice phys_dev;
    VkDevice device;
    VkQueue graphics_queue;
    u32 graphics_family;

    rmj_vk_allocator gpu_alloc;

    VkSurfaceKHR surface;
    VkSwapchainKHR swapchain;
    VkFormat swap_format;
    VkExtent2D swap_extent;
    VkImage* swap_images;
    VkImageView* swap_views;
    u32 swap_image_count;

    VkRenderPass render_pass;
    VkFramebuffer* framebuffers;

    /* Headless offscreen LDR target when no surface */
    rmj_vk_image offscreen_color;
    VkFramebuffer offscreen_fb;
    rmj_vk_image depth_img;

    /* Y2-H1 CSM Shadow Atlas (2x2) & Point-Light 6x4 Atlas & HDR RGBA16F Target */
    rmj_vk_image shadow_atlas;
    VkRenderPass shadow_render_pass;
    VkFramebuffer shadow_fb;
    rmj_vk_image pt_shadow_atlas;
    VkFramebuffer pt_shadow_fb;
    VkPipeline shadow_pipeline;
    VkSampler shadow_sampler;

    rmj_vk_image hdr_color;
    VkRenderPass hdr_render_pass;
    VkFramebuffer hdr_fb;
    rmj_vk_buffer hdr_readback;
    rmj_hdr_stats last_hdr_stats;

    /* Legacy / Hot-reload raster & HDR PBR & Tonemap pipelines */
    VkPipelineLayout raster_layout;
    VkPipeline raster_pipeline;
    VkPipeline hdr_legacy_pipeline;

    VkDescriptorSetLayout pbr_desc_layout;
    VkDescriptorPool pbr_desc_pool;
    VkDescriptorSet pbr_sets[RMJ_VK_PBR_SETS_CAP];
    VkPipelineLayout pbr_layout;
    VkPipeline pbr_pipeline;

    VkPipelineLayout tonemap_layout;
    VkPipeline tonemap_pipeline;
    VkDescriptorSet tonemap_desc_set;

    VkDescriptorSetLayout fs_desc_layout;
    VkDescriptorPool desc_pool;
    VkDescriptorSet fs_desc_set;
    VkPipelineLayout fs_layout;
    VkPipeline fs_pipeline;
    VkSampler fs_sampler;
    VkSampler pbr_sampler;
    rmj_vk_image pt_image;
    rmj_vk_buffer pt_staging;
    rmj_vk_buffer readback;

    rmj_vk_buffer frame_ubo;
    rmj_vk_buffer cluster_ssbo;
    rmj_vk_buffer tex_staging;
    rmj_vk_image tex_default_white;
    rmj_vk_image tex_default_normal;
    rmj_vk_cached_tex tex_cache[RMJ_VK_TEX_CACHE_CAP];

    VkShaderModule comp_clear_mod;

    /* GPU Compute Particle Simulation Pipeline & SSBO */
    VkDescriptorSetLayout particle_desc_layout;
    VkDescriptorPool particle_desc_pool;
    VkDescriptorSet particle_desc_set;
    VkPipelineLayout particle_layout;
    VkPipeline particle_pipeline;
    rmj_vk_buffer particle_ssbo;
    u32 particle_capacity;

    /* GPU Compute SAH-BVH Raytrace / PathTrace Pipeline & SSBOs */
    VkDescriptorSetLayout pt_comp_desc_layout;
    VkDescriptorPool pt_comp_desc_pool;
    VkDescriptorSet pt_comp_desc_set;
    VkPipelineLayout pt_comp_layout;
    VkPipeline pt_comp_pipeline;
    rmj_vk_buffer pt_ssbos[6];
    VkDeviceSize pt_ssbo_caps[6];

    /* GPU Compute Terrain Erosion Ping-Pong Pipeline & SSBOs */
    VkDescriptorSetLayout erode_desc_layout;
    VkDescriptorPool erode_desc_pool;
    VkDescriptorSet erode_desc_sets[2];
    VkPipelineLayout erode_layout;
    VkPipeline erode_pipeline;
    rmj_vk_buffer erode_ssbos[2];
    VkDeviceSize erode_ssbo_caps[2];

    /* Dynamic geometry buffers */
    rmj_vk_buffer vbo;
    rmj_vk_buffer ibo;
    u32* mesh_v_offsets;
    u32* mesh_i_offsets;
    u32 mesh_offset_capacity;

    VkCommandPool cmd_pool;
    VkCommandBuffer cmd_buf;
    VkSemaphore sem_avail;
    VkSemaphore sem_render;
    VkFence fence_frame;

    /* Hardware Ray Tracing extensions & dispatch table */
    rmj_gpu_caps caps;
    bool rt_enabled;
    PFN_vkGetBufferDeviceAddressKHR pfn_GetBufferDeviceAddress;
    PFN_vkCreateAccelerationStructureKHR pfn_CreateAccelerationStructureKHR;
    PFN_vkDestroyAccelerationStructureKHR pfn_DestroyAccelerationStructureKHR;
    PFN_vkGetAccelerationStructureBuildSizesKHR pfn_GetAccelerationStructureBuildSizesKHR;
    PFN_vkCmdBuildAccelerationStructuresKHR pfn_CmdBuildAccelerationStructuresKHR;
    PFN_vkGetAccelerationStructureDeviceAddressKHR pfn_GetAccelerationStructureDeviceAddressKHR;
    PFN_vkCreateRayTracingPipelinesKHR pfn_CreateRayTracingPipelinesKHR;
    PFN_vkCmdTraceRaysKHR pfn_CmdTraceRaysKHR;

    /* Multi-mesh BLAS array + dynamic TLAS */
    rmj_vk_blas_entry* blas_list;
    u32 blas_count;
    VkAccelerationStructureKHR tlas;
    rmj_vk_buffer tlas_buf;
    bool as_built;
};

/* vk_device.c */
bool rmj_vk_device_init(rmj_vk_backend* vk, bool enable_validation);
void rmj_vk_device_shutdown(rmj_vk_backend* vk);

/* vk_alloc.c */
void rmj_vk_allocator_init(rmj_vk_backend* vk);
void rmj_vk_allocator_destroy(rmj_vk_backend* vk);
bool rmj_vk_alloc_mem(rmj_vk_backend* vk, const VkMemoryRequirements* req, VkMemoryPropertyFlags props, bool dev_addr, rmj_vk_alloc_handle* out);
void rmj_vk_free_mem(rmj_vk_backend* vk, rmj_vk_alloc_handle* handle);
bool rmj_vk_buffer_create(rmj_vk_backend* vk, VkDeviceSize size, VkBufferUsageFlags usage, VkMemoryPropertyFlags props, bool dev_addr, rmj_vk_buffer* out);
void rmj_vk_buffer_destroy(rmj_vk_backend* vk, rmj_vk_buffer* buf);
bool rmj_vk_image_create(rmj_vk_backend* vk, u32 w, u32 h, VkFormat fmt, VkImageUsageFlags usage, VkImageAspectFlags aspect, rmj_vk_image* out);
void rmj_vk_image_destroy(rmj_vk_backend* vk, rmj_vk_image* img);

/* vk_swapchain.c */
bool rmj_vk_swapchain_choose_format(rmj_vk_backend* vk);
bool rmj_vk_targets_create(rmj_vk_backend* vk);
void rmj_vk_targets_destroy(rmj_vk_backend* vk);

/* vk_pipeline.c */
bool rmj_vk_pipelines_create(rmj_vk_backend* vk);
void rmj_vk_pipelines_destroy(rmj_vk_backend* vk);

/* vk_descriptor.c */
bool rmj_vk_pt_resources_create(rmj_vk_backend* vk);
void rmj_vk_pt_resources_destroy(rmj_vk_backend* vk);
void rmj_vk_record_pt_upload(rmj_vk_backend* vk, const u8* rgba8);
void rmj_vk_descriptors_update_hdr_target(rmj_vk_backend* vk);
void rmj_vk_sync_frame_textures(rmj_vk_backend* vk, const rmj_backend_tex_ref* textures, u32 tex_count);
VkDescriptorSet rmj_vk_bind_pbr_material_set(
    rmj_vk_backend* vk,
    u32 set_slot,
    u32 alb_id, u32 nrm_id, u32 mr_id, u32 ao_id, u32 em_id
);

/* vk_raytracing.c */
void rmj_vk_rt_build_scene_as(rmj_vk_backend* vk, const rmj_render_scene* scene);
void rmj_vk_rt_destroy_as(rmj_vk_backend* vk);

#endif /* RAMANUJ_RENDER_VK_INTERNAL_H */
