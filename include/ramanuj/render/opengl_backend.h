#ifndef RAMANUJ_RENDER_OPENGL_BACKEND_H
#define RAMANUJ_RENDER_OPENGL_BACKEND_H

#include "rhi.h"
#include "vulkan_backend.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct rmj_gl_backend rmj_gl_backend;

rmj_gl_backend* rmj_gl_backend_create(const rmj_rhi_desc* desc, rmj_gpu_caps* out_caps);
void rmj_gl_backend_destroy(rmj_gl_backend* gl);
bool rmj_gl_backend_resize(rmj_gl_backend* gl, u32 width, u32 height);

void* rmj_gl_backend_create_buffer(rmj_gl_backend* gl, size_t size, u32 usage, const void* init_data);
bool  rmj_gl_backend_update_buffer(rmj_gl_backend* gl, void* buf_handle, size_t offset, const void* data, size_t size);
void  rmj_gl_backend_destroy_buffer(rmj_gl_backend* gl, void* buf_handle);

bool rmj_gl_backend_execute_frame(rmj_gl_backend* gl, const rmj_backend_frame_params* frame);
bool rmj_gl_backend_execute_cmds(
    rmj_gl_backend* gl,
    rmj_vec4 clear_color,
    rmj_mat4 view,
    rmj_mat4 proj,
    const rmj_vk_draw_item* items,
    u32 item_count,
    rmj_render_mode mode,
    const u8* pt_rgba8_if_fallback
);

bool rmj_gl_backend_render(
    rmj_gl_backend* gl,
    const rmj_render_scene* scene,
    rmj_render_mode mode,
    const u8* pt_rgba8_if_fallback
);
bool rmj_gl_backend_readback_rgba8(rmj_gl_backend* gl, u8* out_rgba8, u32 width, u32 height);
rmj_hdr_stats rmj_gl_backend_get_hdr_stats(const rmj_gl_backend* gl);
bool rmj_gl_backend_reload_frag_glsl(rmj_gl_backend* gl, const char* frag_glsl_src);

bool rmj_gl_particles_dispatch(
    rmj_gl_backend* gl,
    rmj_gpu_particle* io_particles,
    u32 count,
    const rmj_gpu_particle_params* params
);

bool rmj_gl_pathtrace_dispatch(
    rmj_gl_backend* gl,
    const rmj_gpu_pt_dispatch_desc* desc,
    u8* out_rgba8
);

bool rmj_gl_terrain_erode_dispatch(
    rmj_gl_backend* gl,
    f32* io_heights,
    const rmj_gpu_terrain_erode_desc* desc
);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_OPENGL_BACKEND_H */
