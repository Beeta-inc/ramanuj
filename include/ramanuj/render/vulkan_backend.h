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
    bool sky_enabled;
    rmj_vec3 sky_cam_fwd;
    rmj_vec3 sky_cam_right;
    rmj_vec3 sky_cam_up;
    f32 sky_tan_half_fov;
    f32 sky_aspect;
    rmj_vec3 sky_sun_dir;
    rmj_vec3 sky_sun_color;
    f32 sky_sun_intensity;
    f32 fog_density;
    f32 cloud_coverage;
    f32 sky_time_sec;
    rmj_geo_debug_mode geo_debug_mode;
} rmj_backend_frame_params;

static inline void rmj_pack_tonemap_sky_params(const rmj_backend_frame_params* frame, rmj_vec4 out_p[6]) {
    const f32 exp_v = frame->exposure > 0.0f ? frame->exposure : 1.0f;
    const f32 sky_en = frame->sky_enabled ? 1.0f : 0.0f;
    const rmj_vec3 sun_d = rmj_v3_len_sq(frame->sky_sun_dir) > 1e-6f ? frame->sky_sun_dir : rmj_v3(0.45f, 0.72f, 0.52f);
    const rmj_vec3 fwd = rmj_v3_len_sq(frame->sky_cam_fwd) > 1e-6f ? frame->sky_cam_fwd : rmj_v3(0.0f, 0.0f, -1.0f);
    const rmj_vec3 rgt = rmj_v3_len_sq(frame->sky_cam_right) > 1e-6f ? frame->sky_cam_right : rmj_v3(1.0f, 0.0f, 0.0f);
    const rmj_vec3 up  = rmj_v3_len_sq(frame->sky_cam_up) > 1e-6f ? frame->sky_cam_up : rmj_v3(0.0f, 1.0f, 0.0f);
    out_p[0] = rmj_v4(exp_v, (f32)(i32)frame->tonemap_op, sky_en, frame->sky_tan_half_fov > 0.01f ? frame->sky_tan_half_fov : 0.57735f);
    out_p[1] = rmj_v4(fwd.x, fwd.y, fwd.z, frame->sky_aspect > 0.01f ? frame->sky_aspect : 1.77778f);
    out_p[2] = rmj_v4(rgt.x, rgt.y, rgt.z, frame->fog_density);
    out_p[3] = rmj_v4(up.x,  up.y,  up.z,  frame->cloud_coverage);
    out_p[4] = rmj_v4(sun_d.x, sun_d.y, sun_d.z, frame->sky_time_sec);
    out_p[5] = rmj_v4(frame->sky_sun_color.x, frame->sky_sun_color.y, frame->sky_sun_color.z, frame->sky_sun_intensity);
}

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

bool rmj_vk_particles_dispatch(
    rmj_vk_backend* vk,
    rmj_gpu_particle* io_particles,
    u32 count,
    const rmj_gpu_particle_params* params
);

static inline f32 rmj_u32_bits_to_f32(u32 bits) {
    union { u32 u; f32 f; } conv = { .u = bits };
    return conv.f;
}

static inline void rmj_pack_pt_push_constants(const rmj_gpu_pt_dispatch_desc* d, rmj_vec4 out_pc[8]) {
    const f32 half_h = tanf((d->camera.fov_y_rad > 0.05f ? d->camera.fov_y_rad : 1.0471975f) * 0.5f);
    const f32 aspect = d->camera.aspect > 0.05f ? d->camera.aspect : ((f32)d->width / (f32)(d->height ? d->height : 1U));
    const f32 half_w = half_h * aspect;
    const rmj_vec3 fwd = rmj_v3_len_sq(d->camera.forward) > 1e-6f ? rmj_v3_norm(d->camera.forward) : rmj_v3(0.0f, 0.0f, -1.0f);
    const rmj_vec3 rgt = rmj_v3_len_sq(d->camera.right) > 1e-6f ? rmj_v3_norm(d->camera.right) : rmj_v3(1.0f, 0.0f, 0.0f);
    const rmj_vec3 up  = rmj_v3_len_sq(d->camera.up) > 1e-6f ? rmj_v3_norm(d->camera.up) : rmj_v3(0.0f, 1.0f, 0.0f);
    const rmj_vec3 sdir = rmj_v3_len_sq(d->sun_dir) > 1e-6f ? rmj_v3_norm(d->sun_dir) : rmj_v3(0.45f, 0.72f, 0.52f);
    const rmj_vec3 sky_sd = rmj_v3_len_sq(d->sky_sun_dir) > 1e-6f ? rmj_v3_norm(d->sky_sun_dir) : sdir;

    const u32 dims = ((d->height & 0xFFFFU) << 16U) | (d->width & 0xFFFFU);
    const u32 bnc = d->max_bounces ? (d->max_bounces > 255U ? 255U : d->max_bounces) : 5U;
    const u32 flags_mat = (d->rt_direct_only ? 0x80000000U : 0U) |
                          ((bnc & 0xFFU) << 20U) |
                          (d->material_count & 0xFFFFFU);
    const u32 node_cnt = d->bvh ? d->bvh->node_count : 0U;
    const u32 sample_cnt = d->sample_count ? d->sample_count : 1U;

    out_pc[0] = rmj_v4(d->camera.pos.x, d->camera.pos.y, d->camera.pos.z, half_w);
    out_pc[1] = rmj_v4(fwd.x, fwd.y, fwd.z, half_h);
    out_pc[2] = rmj_v4(rgt.x, rgt.y, rgt.z, d->sun_intensity);
    out_pc[3] = rmj_v4(up.x,  up.y,  up.z,  d->fog_density);
    out_pc[4] = rmj_v4(sdir.x, sdir.y, sdir.z, d->cloud_coverage);
    out_pc[5] = rmj_v4(d->sun_color.x, d->sun_color.y, d->sun_color.z, d->time_sec);
    out_pc[6] = rmj_v4(sky_sd.x, sky_sd.y, sky_sd.z, rmj_u32_bits_to_f32(sample_cnt));
    out_pc[7] = rmj_v4(
        rmj_u32_bits_to_f32(dims),
        rmj_u32_bits_to_f32(flags_mat),
        rmj_u32_bits_to_f32(node_cnt),
        rmj_u32_bits_to_f32(d->light_count)
    );
}

static inline void rmj_pack_pt_ml_data(const rmj_gpu_pt_dispatch_desc* d, rmj_vec4* out_ml) {
    for (u32 i = 0; i < d->material_count; ++i) {
        const rmj_material* m = &d->materials[i];
        out_ml[i * 3U + 0U] = rmj_v4(m->albedo.x, m->albedo.y, m->albedo.z, m->roughness);
        out_ml[i * 3U + 1U] = rmj_v4(m->emission.x, m->emission.y, m->emission.z, m->metallic);
        out_ml[i * 3U + 2U] = rmj_v4(
            m->ior > 1.01f ? m->ior : 1.5f,
            m->transmission,
            m->uv_scale.x > 0.0f ? m->uv_scale.x : 1.0f,
            m->uv_scale.y > 0.0f ? m->uv_scale.y : 1.0f
        );
    }
    const u32 loff = d->material_count * 3U;
    for (u32 i = 0; i < d->light_count; ++i) {
        const rmj_pt_light* l = &d->lights[i];
        const f32 signed_int = l->disable_shadows ? -l->intensity : l->intensity;
        out_ml[loff + i * 2U + 0U] = rmj_v4(l->pos.x, l->pos.y, l->pos.z, l->radius);
        out_ml[loff + i * 2U + 1U] = rmj_v4(l->color.x, l->color.y, l->color.z, signed_int);
    }
}

bool rmj_vk_pathtrace_dispatch(
    rmj_vk_backend* vk,
    const rmj_gpu_pt_dispatch_desc* desc,
    u8* out_rgba8
);

static inline void rmj_pack_terrain_erode_pc(const rmj_gpu_terrain_erode_desc* d, rmj_vec4 out_ep[2]) {
    out_ep[0] = rmj_v4(
        rmj_u32_bits_to_f32(d->grid_x),
        rmj_u32_bits_to_f32(d->grid_z),
        d->cell_size > 0.01f ? d->cell_size : 1.0f,
        (f32)d->mode
    );
    out_ep[1] = rmj_v4(d->rain_strength, d->talus_tan, d->rate, d->sediment_cap);
}

bool rmj_vk_terrain_erode_dispatch(
    rmj_vk_backend* vk,
    f32* io_heights,
    const rmj_gpu_terrain_erode_desc* desc
);

bool rmj_vk_backend_reload_frag_spv(rmj_vk_backend* vk, const u32* frag_words, size_t frag_bytes);
void rmj_vk_backend_invalidate_as(rmj_vk_backend* vk);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_VULKAN_BACKEND_H */
