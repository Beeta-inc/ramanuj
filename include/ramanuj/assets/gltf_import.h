#ifndef RAMANUJ_ASSETS_GLTF_IMPORT_H
#define RAMANUJ_ASSETS_GLTF_IMPORT_H

#include "assets.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Zero-dependency glTF 2.0 Binary (.glb) Importer.
 *
 * Decodes:
 *  - All meshes and primitives (POSITION, NORMAL, TANGENT, TEXCOORD_0/1,
 *    COLOR_0, JOINTS_0, WEIGHTS_0, indices U8/U16/U32, morph targets &
 *    extras.targetNames) with per-primitive material indices
 *  - All PBR metallic-roughness materials and (with libpng) embedded PNG textures
 *  - Full node hierarchies (TRS or column-major matrix, parent links, computed
 *    world matrices, mesh/skin attachments) and default scene root node lists
 *  - Skins (joint lists, derived parent indices within each skin, non-joint
 *    ancestor transform baking, MAT4 inverseBindMatrices) and animations (STEP /
 *    LINEAR / CUBICSPLINE translation, rotation, scale, and morph weights)
 *
 * Legacy fields (`mesh`, `material`, `albedo_tex`, `normal_tex`, `mr_tex`,
 * `emissive_tex`) remain populated from meshes[0].primitives[0] for backwards
 * compatibility. When `mesh_count > 0`, `mesh` is a non-owning alias of
 * `meshes[0].primitives[0].mesh`; legacy `*_tex` buffers are independently owned
 * copies with exact per-slot `is_srgb` metadata. Always release via
 * `rmj_gltf_import_result_destroy`.
 *
 * All outputs are caller-owned pure CPU payloads with zero dependency on Vulkan,
 * Qt, or rmj_animation. Meshless skin/animation-only GLBs are accepted.
 * Strict bounds checks reject truncated/malformed/oversized GLB inputs safely.
 */

#define RMJ_GLTF_NAME_CAP 128U
#define RMJ_GLTF_MAX_MORPH_TARGETS 64U

typedef enum rmj_gltf_anim_interp {
    RMJ_GLTF_ANIM_INTERP_STEP = 0,
    RMJ_GLTF_ANIM_INTERP_LINEAR = 1,
    RMJ_GLTF_ANIM_INTERP_CUBICSPLINE = 2
} rmj_gltf_anim_interp;

typedef enum rmj_gltf_anim_path {
    RMJ_GLTF_ANIM_PATH_TRANSLATION = 0,
    RMJ_GLTF_ANIM_PATH_ROTATION = 1,
    RMJ_GLTF_ANIM_PATH_SCALE = 2,
    RMJ_GLTF_ANIM_PATH_WEIGHTS = 3
} rmj_gltf_anim_path;

typedef struct rmj_gltf_vec3_key {
    rmj_f32  time;
    rmj_vec3 value;
} rmj_gltf_vec3_key;

typedef struct rmj_gltf_quat_key {
    rmj_f32  time;
    rmj_quat value;
} rmj_gltf_quat_key;

typedef struct rmj_gltf_joint_payload {
    char          name[RMJ_GLTF_NAME_CAP];
    rmj_i32       node_index;          /* Original glTF node index */
    rmj_u32       parent_index;        /* Index within joints[] or UINT32_MAX for root(s) */
    rmj_transform local_bind_pose;     /* Local bind TRS (with non-joint ancestors baked) */
    bool          has_inverse_bind;
    rmj_mat4      inverse_bind_matrix; /* Column-major IBM if provided */
} rmj_gltf_joint_payload;

typedef struct rmj_gltf_skin_payload {
    char                    name[RMJ_GLTF_NAME_CAP];
    rmj_gltf_joint_payload* joints;
    rmj_u32                 joint_count;
} rmj_gltf_skin_payload;

typedef struct rmj_gltf_anim_channel_payload {
    rmj_i32              target_node;  /* Original glTF node index */
    rmj_u32              target_joint; /* Index in skins[0].joints[] if mapped, else UINT32_MAX */
    rmj_gltf_anim_path   path;
    rmj_gltf_anim_interp interp;
    rmj_gltf_vec3_key*   vec3_keys;           /* Populated for TRANSLATION or SCALE */
    rmj_vec3*            vec3_in_tangents;    /* Populated when CUBICSPLINE */
    rmj_vec3*            vec3_out_tangents;   /* Populated when CUBICSPLINE */
    rmj_gltf_quat_key*   quat_keys;           /* Populated for ROTATION */
    rmj_quat*            quat_in_tangents;    /* Populated when CUBICSPLINE */
    rmj_quat*            quat_out_tangents;   /* Populated when CUBICSPLINE */
    rmj_f32*             weight_times;        /* Populated for WEIGHTS (length = key_count) */
    rmj_f32*             weight_values;       /* Populated for WEIGHTS (key_count * weight_target_count) */
    rmj_f32*             weight_in_tangents;  /* Populated when WEIGHTS + CUBICSPLINE */
    rmj_f32*             weight_out_tangents; /* Populated when WEIGHTS + CUBICSPLINE */
    rmj_u32              weight_target_count; /* Morph target count per keyframe for WEIGHTS */
    rmj_u32              key_count;
} rmj_gltf_anim_channel_payload;

typedef struct rmj_gltf_anim_clip_payload {
    char                           name[RMJ_GLTF_NAME_CAP];
    rmj_f32                        duration;
    rmj_gltf_anim_channel_payload* channels;
    rmj_u32                        channel_count;
} rmj_gltf_anim_clip_payload;

typedef struct rmj_gltf_texture_payload {
    rmj_texture_payload texture;
    bool                decoded;
} rmj_gltf_texture_payload;

typedef struct rmj_gltf_material_payload {
    char                 name[RMJ_GLTF_NAME_CAP];
    rmj_material_payload material;
    rmj_i32              albedo_tex_index;   /* Index into textures[], or -1 */
    rmj_i32              normal_tex_index;   /* Index into textures[], or -1 */
    rmj_i32              mr_tex_index;       /* Index into textures[], or -1 */
    rmj_i32              emissive_tex_index; /* Index into textures[], or -1 */
} rmj_gltf_material_payload;

typedef struct rmj_gltf_primitive_payload {
    rmj_mesh_payload mesh;
    rmj_i32          material_index; /* Index into materials[], or -1 */
    rmj_i32          mode;           /* glTF primitive mode (4 = TRIANGLES) */
} rmj_gltf_primitive_payload;

typedef struct rmj_gltf_mesh_payload {
    char                        name[RMJ_GLTF_NAME_CAP];
    rmj_gltf_primitive_payload* primitives;
    rmj_u32                     primitive_count;
} rmj_gltf_mesh_payload;

typedef struct rmj_gltf_node_payload {
    char          name[RMJ_GLTF_NAME_CAP];
    rmj_i32       parent_index;    /* Index into nodes[], or -1 for root(s) */
    rmj_transform local_transform; /* Local TRS (or decomposed matrix) */
    rmj_mat4      world_matrix;    /* Accumulated column-major world matrix */
    rmj_i32       mesh_index;      /* Index into meshes[], or -1 */
    rmj_i32       skin_index;      /* Index into skins[], or -1 */
} rmj_gltf_node_payload;

typedef struct rmj_gltf_import_result {
    /* Legacy single-primitive view (mirrors meshes[0].primitives[0] when present). */
    rmj_mesh_payload            mesh;
    bool                        has_mesh;
    rmj_material_payload        material;
    bool                        has_material;
    rmj_texture_payload         albedo_tex;
    bool                        has_albedo_tex;
    rmj_texture_payload         normal_tex;
    bool                        has_normal_tex;
    rmj_texture_payload         mr_tex;
    bool                        has_mr_tex;
    rmj_texture_payload         emissive_tex;
    bool                        has_emissive_tex;
    /* Full multi-primitive scene arrays. */
    rmj_gltf_mesh_payload*      meshes;
    rmj_u32                     mesh_count;
    rmj_gltf_material_payload*  materials;
    rmj_u32                     material_count;
    rmj_gltf_texture_payload*   textures;
    rmj_u32                     texture_count;
    rmj_gltf_node_payload*      nodes;
    rmj_u32                     node_count;
    rmj_i32*                    scene_root_nodes;
    rmj_u32                     scene_root_count;
    rmj_gltf_skin_payload*      skins;
    rmj_u32                     skin_count;
    rmj_gltf_anim_clip_payload* animations;
    rmj_u32                     animation_count;
} rmj_gltf_import_result;

RMJ_API rmj_result rmj_gltf_import_glb_memory(
    const rmj_u8* glb_data,
    rmj_usize glb_size,
    const rmj_allocator* alloc,
    rmj_gltf_import_result* out_result
);

RMJ_API rmj_result rmj_gltf_import_glb_file(
    const char* filepath,
    const rmj_allocator* alloc,
    rmj_gltf_import_result* out_result
);

RMJ_API void rmj_gltf_import_result_destroy(rmj_gltf_import_result* res, const rmj_allocator* alloc);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_ASSETS_GLTF_IMPORT_H */
