#ifndef RAMANUJ_VK_BACKEND_INTERNAL_H
#define RAMANUJ_VK_BACKEND_INTERNAL_H

#include "ramanuj/render/vulkan_backend.h"
#include "ramanuj/core/platform.h"

#include <stdatomic.h>
#include <vulkan/vulkan.h>

#define RMJ_VK_MAX_RETIRE 512U

typedef struct rmj_vk_retire_item {
    bool active;
    rmj_u64 after_value;
    rmj_vk_retire_fn fn;
    void* handle;
    void* user_data;
} rmj_vk_retire_item;

typedef struct rmj_vk_gpu_mesh {
    VkBuffer       vbo;
    VkDeviceMemory vbo_mem;
    VkBuffer       ibo;
    VkDeviceMemory ibo_mem;
    rmj_u32        vertex_count;
    rmj_u32        index_count;
    bool           active;
} rmj_vk_gpu_mesh;

typedef struct rmj_vk_gpu_tex {
    VkImage        img;
    VkDeviceMemory mem;
    VkImageView    view;
    VkSampler      sampler;
    rmj_u32        width;
    rmj_u32        height;
    rmj_u32        mip_levels;
    bool           is_srgb;
    bool           active;
} rmj_vk_gpu_tex;

typedef struct rmj_vk_pipeline_state {
    bool ready;
    rmj_u32 width;
    rmj_u32 height;
    rmj_u32 shadow_res;
    VkDeviceSize min_ubo_align;
    VkDeviceSize mat_stride;

    VkCommandPool   cmd_pool;
    VkCommandBuffer cmd_buf;
    VkFence         submit_fence;

    VkDescriptorSetLayout set0_layout; /* FrameUBO + CSM shadow sampler */
    VkDescriptorSetLayout set1_layout; /* MaterialUBO dynamic */
    VkDescriptorSetLayout set2_layout; /* 4 PBR material samplers */
    VkPipelineLayout      pbr_layout;
    VkPipelineLayout      shadow_layout;
    VkDescriptorPool      desc_pool;
    VkDescriptorSet       set0;
    VkDescriptorSet       set1;
    VkDescriptorSet       set2_default;

    VkDescriptorPool      tex_desc_pool;
    VkDescriptorSet*      tex_desc_sets;
    rmj_u32               tex_desc_cap;

    VkRenderPass  shadow_rp;
    VkRenderPass  main_rp;
    VkPipeline    shadow_pipe;
    VkPipeline    pbr_pipe;

    /* Shadow map array (4 cascades, D32_SFLOAT) */
    VkImage        shadow_img;
    VkDeviceMemory shadow_mem;
    VkImageView    shadow_array_view;
    VkImageView    shadow_layer_views[RMJ_RENDER_MAX_CSM_CASCADES];
    VkFramebuffer  shadow_fbs[RMJ_RENDER_MAX_CSM_CASCADES];
    VkSampler      shadow_sampler;

    /* Offscreen color (RGBA8_UNORM) + reverse-Z depth (D32_SFLOAT) */
    VkImage        color_img;
    VkDeviceMemory color_mem;
    VkImageView    color_view;
    VkImage        depth_img;
    VkDeviceMemory depth_mem;
    VkImageView    depth_view;
    VkFramebuffer  main_fb;

    /* Per-frame uniform buffers + optional host-visible readback buffer */
    VkBuffer       frame_ubo_buf;
    VkDeviceMemory frame_ubo_mem;
    void*          frame_ubo_mapped;

    VkBuffer       mat_ubo_buf;
    VkDeviceMemory mat_ubo_mem;
    void*          mat_ubo_mapped;
    rmj_u32        mat_ubo_cap_slots;

    VkBuffer       readback_buf;
    VkDeviceMemory readback_mem;
    void*          readback_mapped;
    VkDeviceSize   readback_bytes;

    /* GPU mesh & texture handle pools + 1x1 fallback textures */
    rmj_handle_pool  mesh_handles;
    rmj_vk_gpu_mesh* meshes;
    rmj_u32          max_meshes;

    rmj_handle_pool  tex_handles;
    rmj_vk_gpu_tex*  textures;
    rmj_u32          max_textures;
    rmj_vk_tex_h     default_white_srgb;
    rmj_vk_tex_h     default_white_unorm;
    rmj_vk_tex_h     default_normal_unorm;
} rmj_vk_pipeline_state;

struct rmj_vk_backend {
    const rmj_allocator* alloc;
    rmj_vk_caps caps;
    VkInstance instance;
    VkDebugUtilsMessengerEXT debug_messenger;
    VkPhysicalDevice phys_device;
    VkDevice device;
    VkQueue graphics_queue;
    rmj_u32 graphics_family;
    VkSemaphore timeline_sem;
    rmj_u64 next_timeline_value;
    rmj_u32 frames_in_flight;

    rmj_mutex retire_lock;
    bool retire_lock_ready;
    rmj_vk_retire_item* retire_queue;
    rmj_u32 retire_cap;
    _Atomic rmj_u64 val_error_count;

    rmj_vk_pipeline_state pipe;
};

void rmj_vk_pipeline_shutdown_internal(rmj_vk_backend* vk);

#endif /* RAMANUJ_VK_BACKEND_INTERNAL_H */
