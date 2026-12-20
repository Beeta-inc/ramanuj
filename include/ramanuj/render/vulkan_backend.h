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
    f32 roughness;
    f32 metallic;
    f32 ao;
    rmj_vec3 emission;
    rmj_vec2 uv_scale;
    u32 tex_albedo_id;
    u32 tex_normal_id;
    u32 tex_mr_id;
    u32 tex_ao_id;
    u32 tex_emissive_id;
    u32 skin_offset;
    u32 skin_count;
} rmj_vk_draw_item;

typedef struct rmj_backend_tex_ref {
    u32 id;
    u32 width;
    u32 height;
    const u8* rgba8;
    u64 version;
} rmj_backend_tex_ref;

typedef struct rmj_backend_frame_params {
    rmj_vec4 clear_color;
    rmj_mat4 view;
    rmj_mat4 proj;
    rmj_vec3 cam_pos;
    f32 near_z;
    f32 far_z;
    const rmj_vk_draw_item* visible_items;
    u32 visible_count;
    const rmj_vk_draw_item* shadow_items;
    u32 shadow_count;
    const rmj_csm_data* csm;
    const rmj_pt_shadow_data* pt_shadows;
    const rmj_cluster_ssbo_data* clusters;
    const rmj_backend_tex_ref* textures;
    u32 texture_count;
    const rmj_mat4* skin_matrices;
    u32 skin_matrix_count;
    rmj_tonemap_op tonemap_op;
    f32 exposure;
    rmj_render_mode mode;
    const u8* pt_rgba8_if_fallback;
    bool use_legacy_raster_override;
} rmj_backend_frame_params;

rmj_vk_backend* rmj_vk_backend_create(const rmj_rhi_desc* desc, rmj_gpu_caps* out_caps);
void rmj_vk_backend_destroy(rmj_vk_backend* vk);
bool rmj_vk_backend_resize(rmj_vk_backend* vk, u32 width, u32 height);

void* rmj_vk_backend_create_buffer(rmj_vk_backend* vk, size_t size, u32 usage, const void* init_data);
bool  rmj_vk_backend_update_buffer(rmj_vk_backend* vk, void* buf_handle, size_t offset, const void* data, size_t size);
void  rmj_vk_backend_destroy_buffer(rmj_vk_backend* vk, void* buf_handle);

bool rmj_vk_backend_execute_frame(rmj_vk_backend* vk, const rmj_backend_frame_params* frame);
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
rmj_hdr_stats rmj_vk_backend_get_hdr_stats(const rmj_vk_backend* vk);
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

bool rmj_vk_particles_dispatch(
    rmj_vk_backend* vk,
    rmj_gpu_particle* io_particles,
    u32 count,
    const rmj_gpu_particle_params* params
);

bool rmj_vk_backend_reload_frag_spv(rmj_vk_backend* vk, const u32* frag_words, size_t frag_bytes);
void rmj_vk_backend_invalidate_as(rmj_vk_backend* vk);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_VULKAN_BACKEND_H */
