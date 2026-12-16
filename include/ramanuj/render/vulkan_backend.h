#ifndef RAMANUJ_RENDER_VULKAN_BACKEND_H
#define RAMANUJ_RENDER_VULKAN_BACKEND_H

#include "rhi.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct rmj_vk_backend rmj_vk_backend;

typedef struct rmj_vk_draw_item {
    void* vbo_backend_handle;
    void* ibo_backend_handle;
    u32 index_count;
    u32 first_index;
    i32 vertex_offset;
    rmj_mat4 model;
    rmj_vec4 eff_tint;
} rmj_vk_draw_item;

rmj_vk_backend* rmj_vk_backend_create(const rmj_rhi_desc* desc, rmj_gpu_caps* out_caps);
void rmj_vk_backend_destroy(rmj_vk_backend* vk);
bool rmj_vk_backend_resize(rmj_vk_backend* vk, u32 width, u32 height);

void* rmj_vk_backend_create_buffer(rmj_vk_backend* vk, size_t size, u32 usage, const void* init_data);
bool  rmj_vk_backend_update_buffer(rmj_vk_backend* vk, void* buf_handle, size_t offset, const void* data, size_t size);
void  rmj_vk_backend_destroy_buffer(rmj_vk_backend* vk, void* buf_handle);

bool rmj_vk_backend_execute_cmds(
    rmj_vk_backend* vk,
    rmj_vec4 clear_color,
    rmj_mat4 view,
    rmj_mat4 proj,
    const rmj_vk_draw_item* items,
    u32 item_count,
    rmj_render_mode mode,
    const u8* pt_rgba8_if_fallback
);

bool rmj_vk_backend_render(
    rmj_vk_backend* vk,
    const rmj_render_scene* scene,
    rmj_render_mode mode,
    const u8* pt_rgba8_if_fallback
);
bool rmj_vk_backend_readback_rgba8(rmj_vk_backend* vk, u8* out_rgba8, u32 width, u32 height);
bool rmj_vk_backend_reload_frag_spv(rmj_vk_backend* vk, const u32* frag_words, size_t frag_bytes);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_VULKAN_BACKEND_H */
