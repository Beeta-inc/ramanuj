#ifndef RAMANUJ_RENDER_SPIRV_EMBED_H
#define RAMANUJ_RENDER_SPIRV_EMBED_H

#include "../core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct rmj_spv_blob {
    const u32* words;
    size_t word_count;
    size_t byte_size;
} rmj_spv_blob;

/* Embedded zero-dependency SPIR-V 1.0 modules (valid for Vulkan 1.0+ & Lavapipe/hw drivers) */
rmj_spv_blob rmj_spv_get_fullscreen_vert(void);
rmj_spv_blob rmj_spv_get_fullscreen_frag(void);
rmj_spv_blob rmj_spv_get_raster_vert(void);
rmj_spv_blob rmj_spv_get_raster_frag(void);
rmj_spv_blob rmj_spv_get_compute_clear_comp(void);
rmj_spv_blob rmj_spv_get_shadow_vert(void);
rmj_spv_blob rmj_spv_get_shadow_frag(void);
rmj_spv_blob rmj_spv_get_hdr_pbr_vert(void);
rmj_spv_blob rmj_spv_get_hdr_pbr_frag(void);
rmj_spv_blob rmj_spv_get_tonemap_frag(void);
rmj_spv_blob rmj_spv_get_particle_sim_comp(void);
rmj_spv_blob rmj_spv_get_pathtrace_comp(void);
const char* rmj_spv_get_pathtrace_glsl430(void);
rmj_spv_blob rmj_spv_get_terrain_erode_comp(void);
const char* rmj_spv_get_terrain_erode_glsl430(void);

/* Optional: load external .spv file compiled via glslc if present */
bool rmj_spv_load_file(const char* path, u32** out_words, size_t* out_byte_size);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_SPIRV_EMBED_H */
