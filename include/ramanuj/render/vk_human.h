#ifndef RAMANUJ_RENDER_VK_HUMAN_H
#define RAMANUJ_RENDER_VK_HUMAN_H

#include "../assets/assets.h"
#include "../human/digital_human.h"
#include "vulkan_backend.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Vulkan Digital Human Rendering Pipeline (T3.2).
 *
 * Strictly zero Vulkan headers appear in this public header. All Vk* handles
 * live inside src/render/vulkan/vk_human.c.
 *
 * Supports:
 *  - Race-free GPU morph-target evaluation compute dispatch (vertex-CSR)
 *  - Arbitrary-bone-count GPU skeletal skinning (> 64 / > 256 bones via SSBO)
 *  - Skinned CSM shadow pass
 *  - Pre-integrated subsurface scattering skin shader (skin_sss.frag)
 *  - Snell-refraction cornea/iris eye shader (eye_refract.frag)
 *  - GPU-tessellated camera-facing hair-strand Catmull-Rom ribbons
 *    shaded with Marschner R/TT/TRT lobes (hair_strand.{vert,tesc,tese} + hair_marschner.frag)
 */

typedef struct rmj_vk_human_ctx   rmj_vk_human_ctx;
typedef struct rmj_vk_human_mesh  rmj_vk_human_mesh;
typedef struct rmj_vk_human_groom rmj_vk_human_groom;

typedef enum rmj_vk_human_surface {
    RMJ_VK_HUMAN_SURFACE_SKIN = 0,
    RMJ_VK_HUMAN_SURFACE_EYE  = 1
} rmj_vk_human_surface;

typedef struct rmj_vk_human_desc {
    rmj_u32         struct_size;
    rmj_u32         version;
    rmj_vk_backend* vk;

    const void* morph_comp_spv;
    rmj_usize   morph_comp_spv_size;
    const void* skinned_vert_spv;
    rmj_usize   skinned_vert_spv_size;
    const void* skinned_shadow_vert_spv;
    rmj_usize   skinned_shadow_vert_spv_size;
    const void* skin_frag_spv;
    rmj_usize   skin_frag_spv_size;
    const void* eye_frag_spv;
    rmj_usize   eye_frag_spv_size;
    const void* hair_vert_spv;
    rmj_usize   hair_vert_spv_size;
    const void* hair_tesc_spv;
    rmj_usize   hair_tesc_spv_size;
    const void* hair_tese_spv;
    rmj_usize   hair_tese_spv_size;
    const void* hair_frag_spv;
    rmj_usize   hair_frag_spv_size;
} rmj_vk_human_desc;

typedef struct rmj_vk_human_mesh_draw {
    rmj_vk_human_mesh*          mesh;
    rmj_mat4                    world;
    rmj_vk_human_surface        surface;
    const rmj_mat4*             skin_matrices;
    rmj_u32                     skin_matrix_count;
    const rmj_f32*              morph_weights;
    rmj_u32                     morph_weight_count;
    bool                        renormalize_morph_basis;
    rmj_skin_material_params    skin_mat;
    rmj_eye_material_gpu_params eye_mat;
    rmj_vk_tex_h                albedo_tex;
    rmj_vk_tex_h                normal_tex;
    rmj_vk_tex_h                aux_tex; /* thickness map for skin, iris map for eye */
} rmj_vk_human_mesh_draw;

typedef struct rmj_vk_human_hair_draw {
    rmj_vk_human_groom*      groom;
    rmj_mat4                 world;
    rmj_f32                  tess_segments; /* <= 0 defaults to 8.0 */
    rmj_f32                  width_scale;   /* <= 0 defaults to 1.0 */
    rmj_f32                  tip_taper;     /* <= 0 defaults to 0.25 */
    rmj_hair_material_params hair_mat;
    rmj_vk_tex_h             coverage_tex;
} rmj_vk_human_hair_draw;

typedef struct rmj_vk_human_static_draw {
    rmj_vk_mesh_h       mesh;
    rmj_mat4            world;
    rmj_vk_material_ubo mat;
} rmj_vk_human_static_draw;

RMJ_API rmj_result rmj_vk_human_create(const rmj_vk_human_desc* desc, rmj_vk_human_ctx** out_ctx);
RMJ_API void       rmj_vk_human_destroy(rmj_vk_human_ctx* ctx);
RMJ_API bool       rmj_vk_human_has_hair_tessellation(const rmj_vk_human_ctx* ctx);

/*
 * Uploads a CPU mesh, optional sparse morph bank (converted to vertex-CSR for
 * race-free compute evaluation), and bone palette SSBO capacity.
 */
RMJ_API rmj_result rmj_vk_human_upload_mesh(
    rmj_vk_human_ctx* ctx,
    const rmj_mesh_payload* mesh,
    const rmj_morph_bank* morph_bank,
    rmj_u32 max_bones,
    rmj_vk_human_mesh** out_mesh
);
RMJ_API void       rmj_vk_human_destroy_mesh(rmj_vk_human_ctx* ctx, rmj_vk_human_mesh* mesh);

/* Updates base vertices in-place (e.g. from PBD cloth simulation). */
RMJ_API rmj_result rmj_vk_human_update_mesh_vertices(
    rmj_vk_human_ctx* ctx,
    rmj_vk_human_mesh* mesh,
    const rmj_vertex* verts,
    rmj_u32 vertex_count
);

/* Reads back GPU morph-deformed vertices for CPU-vs-GPU parity checks. */
RMJ_API rmj_result rmj_vk_human_readback_deformed_vertices(
    rmj_vk_human_ctx* ctx,
    const rmj_vk_human_mesh* mesh,
    rmj_vertex* out_verts,
    rmj_u32 vertex_cap
);

/* Uploads groom strand curves as 4-control-point Catmull-Rom patch quads. */
RMJ_API rmj_result rmj_vk_human_upload_groom(
    rmj_vk_human_ctx* ctx,
    const rmj_groom_asset* groom,
    rmj_vk_human_groom** out_groom
);
RMJ_API void       rmj_vk_human_destroy_groom(rmj_vk_human_ctx* ctx, rmj_vk_human_groom* groom);

/* Streams updated control point positions (e.g. live PBD hair) into the GPU patch VBO. */
RMJ_API rmj_result rmj_vk_human_update_groom_points(
    rmj_vk_human_ctx* ctx,
    rmj_vk_human_groom* groom,
    const rmj_vec4* control_points,
    rmj_u32 point_count
);

/*
 * Executes one complete GPU frame:
 *   1. GPU morph compute dispatch + compute->vertex barrier for all morphed meshes
 *   2. CSM shadow pass (static + skinned human meshes)
 *   3. Main reverse-Z offscreen pass (static PBR + skin SSS + eye refraction + tessellated hair)
 *   4. Optional RGBA8 readback into out_rgba8
 */
RMJ_API rmj_result rmj_vk_human_render_frame(
    rmj_vk_human_ctx* ctx,
    const rmj_render_snapshot* snap,
    const rmj_vk_human_static_draw* static_draws,
    rmj_u32 static_count,
    const rmj_vk_human_mesh_draw* mesh_draws,
    rmj_u32 mesh_count,
    const rmj_vk_human_hair_draw* hair_draws,
    rmj_u32 hair_count,
    rmj_vec3 sun_dir,
    rmj_f32 sun_intensity,
    rmj_vec3 sun_color,
    rmj_f32 exposure,
    rmj_u8* out_rgba8,
    rmj_usize out_rgba_bytes
);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_VK_HUMAN_H */
