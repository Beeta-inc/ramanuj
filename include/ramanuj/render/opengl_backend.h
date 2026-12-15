#ifndef RAMANUJ_RENDER_OPENGL_BACKEND_H
#define RAMANUJ_RENDER_OPENGL_BACKEND_H

#include "rhi.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct rmj_gl_backend rmj_gl_backend;

rmj_gl_backend* rmj_gl_backend_create(const rmj_rhi_desc* desc, rmj_gpu_caps* out_caps);
void rmj_gl_backend_destroy(rmj_gl_backend* gl);
bool rmj_gl_backend_resize(rmj_gl_backend* gl, u32 width, u32 height);
bool rmj_gl_backend_render(
    rmj_gl_backend* gl,
    const rmj_render_scene* scene,
    rmj_render_mode mode,
    const u8* pt_rgba8_if_fallback
);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_OPENGL_BACKEND_H */
