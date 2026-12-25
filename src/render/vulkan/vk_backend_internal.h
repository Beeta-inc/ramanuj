#ifndef RAMANUJ_VK_BACKEND_INTERNAL_H
#define RAMANUJ_VK_BACKEND_INTERNAL_H

#include "ramanuj/render/vulkan_backend.h"
#include "ramanuj/core/platform.h"

#include <stdatomic.h>
#include <vulkan/vulkan.h>

#define RMJ_VK_MAX_RETIRE 512U
#define RMJ_VK_MAX_FRAMES 4U

typedef enum rmj_vk_mem_class {
    RMJ_VK_MEM_CLASS_BUFFER = 0,
    RMJ_VK_MEM_CLASS_IMAGE_OPTIMAL = 1
} rmj_vk_mem_class;

typedef struct rmj_vk_mem_node {
    VkDeviceSize offset;
    VkDeviceSize size;
    bool         used;
    struct rmj_vk_mem_node* prev;
    struct rmj_vk_mem_node* next;
} rmj_vk_mem_node;

typedef struct rmj_vk_mem_block {
    VkDeviceMemory   memory;
    VkDeviceSize     size;
    uint32_t         mem_type;
    rmj_vk_mem_class mem_class;
    bool             host_visible;
    bool             dedicated;
    void*            mapped;
    rmj_u32          alloc_count;
    rmj_vk_mem_node* head;
    struct rmj_vk_mem_block* next;
} rmj_vk_mem_block;

typedef struct rmj_vk_mem_alloc {
    rmj_vk_mem_block* block;
    rmj_vk_mem_node*  node;
    VkDeviceMemory    memory;
    VkDeviceSize      offset;
    VkDeviceSize      size;
    void*             mapped;
} rmj_vk_mem_alloc;

typedef struct rmj_vk_allocator {
    rmj_mutex         lock;
    bool              lock_ready;
    rmj_vk_mem_block* blocks;
    rmj_vk_mem_stats  stats;
    VkDeviceSize      device_local_block_size;
    VkDeviceSize      host_visible_block_size;
    VkDeviceSize      buffer_image_granularity;
    VkPhysicalDeviceMemoryProperties mem_props;
} rmj_vk_allocator;

typedef struct rmj_vk_retire_item {
    bool active;
    rmj_u64 after_value;
    rmj_vk_retire_fn fn;
    void* handle;
    void* user_data;
} rmj_vk_retire_item;

typedef struct rmj_vk_gpu_mesh {
    VkBuffer         vbo;
    rmj_vk_mem_alloc vbo_mem;
    VkBuffer         ibo;
    rmj_vk_mem_alloc ibo_mem;
    rmj_u32          vertex_count;
    rmj_u32          index_count;
    bool             active;
} rmj_vk_gpu_mesh;

typedef struct rmj_vk_gpu_tex {
    VkImage          img;
    rmj_vk_mem_alloc mem;
    VkImageView      view;
    VkSampler        sampler;
    rmj_u32          width;
    rmj_u32          height;
    rmj_u32          mip_levels;
    bool             is_srgb;
    bool             active;
} rmj_vk_gpu_tex;

typedef struct rmj_vk_frame_slot {
    VkCommandPool    cmd_pool;
    VkCommandBuffer  cmd_buf;
    VkFence          submit_fence;
    rmj_u64          signal_value;
    bool             submitted_once;

    VkDescriptorSet  set0;
    VkDescriptorSet  set1;

    VkDescriptorPool tex_desc_pool;
    VkDescriptorSet* tex_desc_sets;
    rmj_u32          tex_desc_cap;

    VkBuffer         frame_ubo_buf;
    rmj_vk_mem_alloc frame_ubo_mem;

    VkBuffer         mat_ubo_buf;
    rmj_vk_mem_alloc mat_ubo_mem;
    rmj_u32          mat_ubo_cap_slots;

    VkBuffer         readback_buf;
    rmj_vk_mem_alloc readback_mem;
    VkDeviceSize     readback_bytes;
} rmj_vk_frame_slot;

typedef struct rmj_vk_pipeline_state {
    bool ready;
    rmj_u32 width;
    rmj_u32 height;
    rmj_u32 shadow_res;
    VkDeviceSize min_ubo_align;
    VkDeviceSize mat_stride;

    /* Dedicated pool for synchronous staging->VRAM uploads & init barriers */
    VkCommandPool   upload_cmd_pool;
    VkCommandBuffer upload_cmd_buf;
    VkFence         upload_fence;

    VkDescriptorSetLayout set0_layout; /* FrameUBO + CSM shadow sampler */
    VkDescriptorSetLayout set1_layout; /* MaterialUBO dynamic */
    VkDescriptorSetLayout set2_layout; /* 4 PBR material samplers */
    VkPipelineLayout      pbr_layout;
    VkPipelineLayout      shadow_layout;
    VkDescriptorPool      desc_pool;
    VkDescriptorSet       set2_default;

    VkRenderPass  shadow_rp;
    VkRenderPass  main_rp;
    VkPipeline    shadow_pipe;
    VkPipeline    pbr_pipe;

    /* Shadow map array (4 cascades, D32_SFLOAT) */
    VkImage          shadow_img;
    rmj_vk_mem_alloc shadow_mem;
    VkImageView      shadow_array_view;
    VkImageView      shadow_layer_views[RMJ_RENDER_MAX_CSM_CASCADES];
    VkFramebuffer    shadow_fbs[RMJ_RENDER_MAX_CSM_CASCADES];
    VkSampler        shadow_sampler;

    /* Offscreen color (RGBA8_UNORM) + reverse-Z depth (D32_SFLOAT) */
    VkImage          color_img;
    rmj_vk_mem_alloc color_mem;
    VkImageView      color_view;
    VkImage          depth_img;
    rmj_vk_mem_alloc depth_mem;
    VkImageView      depth_view;
    VkFramebuffer    main_fb;

    /* Multi-frame-in-flight command & uniform ring */
    rmj_vk_frame_slot frames[RMJ_VK_MAX_FRAMES];
    rmj_u32           frame_cursor;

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

    rmj_vk_allocator vram;

    rmj_mutex retire_lock;
    bool retire_lock_ready;
    rmj_vk_retire_item* retire_queue;
    rmj_u32 retire_cap;
    _Atomic rmj_u64 val_error_count;

    rmj_vk_pipeline_state pipe;
};

rmj_result rmj_vk_vram_init(rmj_vk_backend* vk);
void       rmj_vk_vram_shutdown(rmj_vk_backend* vk);
rmj_result rmj_vk_vram_alloc(rmj_vk_backend* vk, const VkMemoryRequirements* req,
                             VkMemoryPropertyFlags prop_flags, rmj_vk_mem_class mem_class,
                             bool force_dedicated, rmj_vk_mem_alloc* out_alloc);
void       rmj_vk_vram_free(rmj_vk_backend* vk, rmj_vk_mem_alloc* alloc);

void rmj_vk_pipeline_shutdown_internal(rmj_vk_backend* vk);

#endif /* RAMANUJ_VK_BACKEND_INTERNAL_H */
