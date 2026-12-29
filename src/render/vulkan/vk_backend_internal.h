#ifndef RAMANUJ_VK_BACKEND_INTERNAL_H
#define RAMANUJ_VK_BACKEND_INTERNAL_H

#include "ramanuj/render/render_graph.h"
#include "ramanuj/render/vulkan_backend.h"
#include "ramanuj/core/platform.h"

#include <stdatomic.h>
#include <vulkan/vulkan.h>

#define RMJ_VK_MAX_RETIRE    512U
#define RMJ_VK_MAX_FRAMES    4U
#define RMJ_VK_TLSF_FL_COUNT 24U
#define RMJ_VK_TLSF_SL_COUNT 16U

typedef enum rmj_vk_mem_class {
    RMJ_VK_MEM_CLASS_BUFFER = 0,
    RMJ_VK_MEM_CLASS_IMAGE_OPTIMAL = 1
} rmj_vk_mem_class;

typedef struct rmj_vk_mem_node {
    VkDeviceSize            offset;
    VkDeviceSize            size;
    bool                    used;
    bool                    in_freelist;
    rmj_u8                  fl;
    rmj_u8                  sl;
    struct rmj_vk_mem_node* prev;      /* physical neighbor (coalescing) */
    struct rmj_vk_mem_node* next;      /* physical neighbor (coalescing) */
    struct rmj_vk_mem_node* free_prev; /* TLSF segregated free list */
    struct rmj_vk_mem_node* free_next; /* TLSF segregated free list */
    struct rmj_vk_mem_block* block;
} rmj_vk_mem_node;

typedef struct rmj_vk_mem_block {
    VkDeviceMemory           memory;
    VkDeviceSize             size;
    uint32_t                 mem_type;
    rmj_vk_mem_class         mem_class;
    bool                     host_visible;
    bool                     bda_enabled;
    bool                     dedicated;
    void*                    mapped;
    rmj_u32                  alloc_count;
    rmj_vk_mem_node*         head;
    /* Per-block O(1) Two-Level Segregated Fit (TLSF) directory */
    rmj_u32                  fl_bitmap;
    rmj_u32                  sl_bitmap[RMJ_VK_TLSF_FL_COUNT];
    rmj_vk_mem_node*         free_bins[RMJ_VK_TLSF_FL_COUNT][RMJ_VK_TLSF_SL_COUNT];
    struct rmj_vk_mem_block* next;
} rmj_vk_mem_block;

typedef struct rmj_vk_mem_alloc {
    rmj_vk_mem_block* block;
    rmj_vk_mem_node*  node;
    VkDeviceMemory    memory;
    VkDeviceSize      offset;
    VkDeviceSize      size;
    void*             mapped;
    rmj_vk_mem_tag    tag;
} rmj_vk_mem_alloc;

typedef struct rmj_vk_allocator {
    rmj_mutex                        lock;
    bool                             lock_ready;
    rmj_vk_mem_block*                blocks;
    rmj_vk_mem_stats_ex              stats;
    VkDeviceSize                     device_local_block_size;
    VkDeviceSize                     host_visible_block_size;
    VkDeviceSize                     buffer_image_granularity;
    VkDeviceSize                     non_coherent_atom_size;
    VkPhysicalDeviceMemoryProperties mem_props;
} rmj_vk_allocator;

typedef struct rmj_vk_retire_item {
    bool             active;
    rmj_u64          after_value;
    rmj_vk_retire_fn fn;
    void*            handle;
    void*            user_data;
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

/*
 * Per-frame-in-flight resource slot (T3.3-A / ENG-011):
 * Owns dedicated command pool, attachments (color, depth), framebuffer, UBOs,
 * and readback staging so frames N and N+1 overlap with zero shared-target hazards.
 */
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

    VkDescriptorPool vfx_desc_pool;
    VkDescriptorSet* vfx_desc_sets;
    rmj_u32          vfx_desc_cap;

    VkBuffer         frame_ubo_buf;
    rmj_vk_mem_alloc frame_ubo_mem;

    VkBuffer         mat_ubo_buf;
    rmj_vk_mem_alloc mat_ubo_mem;
    rmj_u32          mat_ubo_cap_slots;

    /* Per-frame color & reverse-Z depth attachments */
    VkImage          color_img;
    rmj_vk_mem_alloc color_mem;
    VkImageView      color_view;
    VkImage          depth_img;
    rmj_vk_mem_alloc depth_mem;
    VkImageView      depth_view;
    VkFramebuffer    main_fb;

    VkBuffer         readback_buf;
    rmj_vk_mem_alloc readback_mem;
    VkDeviceSize     readback_bytes;
} rmj_vk_frame_slot;

typedef struct rmj_vk_pipeline_state {
    bool         ready;
    rmj_u32      width;
    rmj_u32      height;
    rmj_u32      shadow_res;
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

    /* Optional zero-readback GPU VFX indirect billboard draw pipeline (T3.3-A / ENG-020) */
    bool                  vfx_draw_ready;
    VkDescriptorSetLayout vfx_set1_layout; /* ParticleBuffer + AliveIndexBuffer */
    VkPipelineLayout      vfx_draw_layout;
    VkPipeline            vfx_draw_pipe;

    /* Shadow map array (4 cascades, D32_SFLOAT) */
    VkImage          shadow_img;
    rmj_vk_mem_alloc shadow_mem;
    VkImageView      shadow_array_view;
    VkImageView      shadow_layer_views[RMJ_RENDER_MAX_CSM_CASCADES];
    VkFramebuffer    shadow_fbs[RMJ_RENDER_MAX_CSM_CASCADES];
    VkSampler        shadow_sampler;

    /* Multi-frame-in-flight command, attachment & uniform ring */
    rmj_vk_frame_slot frames[RMJ_VK_MAX_FRAMES];
    rmj_u32           frame_cursor;

    /* Persistent render-graph compiler reused every frame (zero per-frame alloc) */
    rmj_rg_graph*   rg;
    rmj_vk_rg_stats last_rg_stats;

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
    rmj_vk_caps          caps;
    VkInstance           instance;
    VkDebugUtilsMessengerEXT debug_messenger;
    VkPhysicalDevice     phys_device;
    VkDevice             device;

    VkQueue graphics_queue;
    VkQueue compute_queue;
    VkQueue transfer_queue;
    rmj_u32 graphics_family;
    rmj_u32 compute_family;
    rmj_u32 transfer_family;

    /* Dynamically loaded VK 1.3 / KHR entry points */
    PFN_vkCmdBeginRendering  fn_cmd_begin_rendering;
    PFN_vkCmdEndRendering    fn_cmd_end_rendering;
    PFN_vkCmdPipelineBarrier2 fn_cmd_pipeline_barrier2;

    VkSemaphore timeline_sem;
    rmj_u64     next_timeline_value;
    rmj_u32     frames_in_flight;
    bool        bda_enabled;

    rmj_vk_allocator vram;

    rmj_mutex           retire_lock;
    bool                retire_lock_ready;
    rmj_vk_retire_item* retire_queue;
    rmj_u32             retire_cap;
    _Atomic rmj_u64     val_error_count;

    rmj_vk_pipeline_state pipe;
};

/* TLSF VRAM allocator */
rmj_result rmj_vk_vram_init(rmj_vk_backend* vk);
void       rmj_vk_vram_shutdown(rmj_vk_backend* vk);
rmj_result rmj_vk_vram_alloc_tagged(rmj_vk_backend* vk, const VkMemoryRequirements* req,
                                    VkMemoryPropertyFlags prop_flags, rmj_vk_mem_class mem_class,
                                    rmj_vk_mem_tag tag, bool force_dedicated, bool want_bda,
                                    rmj_vk_mem_alloc* out_alloc);
rmj_result rmj_vk_vram_alloc(rmj_vk_backend* vk, const VkMemoryRequirements* req,
                             VkMemoryPropertyFlags prop_flags, rmj_vk_mem_class mem_class,
                             bool force_dedicated, rmj_vk_mem_alloc* out_alloc);
void       rmj_vk_vram_free(rmj_vk_backend* vk, rmj_vk_mem_alloc* alloc);

/* Live Vulkan Render Graph barrier emission & execution bridge (vk_render_graph.c) */
typedef struct rmj_vk_rg_binding {
    rmj_rg_res_h res;
    bool         is_image;
    VkImage      image;
    VkImageAspectFlags aspect;
    rmj_u32      mip_count;
    rmj_u32      layer_count;
    VkBuffer     buffer;
    VkDeviceSize buf_size;
} rmj_vk_rg_binding;

void rmj_vk_rg_emit_pass_barriers(
    const rmj_vk_backend* vk,
    VkCommandBuffer cmd,
    const rmj_rg_graph* g,
    rmj_u32 pass_order,
    const rmj_vk_rg_binding* bindings,
    rmj_u32 binding_count
);

void rmj_vk_pipeline_shutdown_internal(rmj_vk_backend* vk);
rmj_result rmj_vk_pipeline_submit_cmd(rmj_vk_backend* vk, VkCommandBuffer cmd, VkFence fence,
                                      bool wait_done, rmj_u64* out_signal_val);
rmj_result rmj_vk_pipeline_wait_slot(rmj_vk_backend* vk, rmj_vk_frame_slot* slot);

#endif /* RAMANUJ_VK_BACKEND_INTERNAL_H */
