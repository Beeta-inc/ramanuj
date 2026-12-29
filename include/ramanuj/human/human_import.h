#ifndef RAMANUJ_HUMAN_IMPORT_H
#define RAMANUJ_HUMAN_IMPORT_H

#include "digital_human.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * OpenUSD ASCII (.usda) & MetaHuman RigLogic DNA (.dna / JSON) Importer (T3.2 #17).
 *
 * Guarantees:
 *  - Pure C11, zero external SDK dependencies (no USD/MetaHuman/Maya SDK required).
 *  - Zero bare allocations; all outputs owned via caller's rmj_allocator.
 *  - Honest format boundaries:
 *      * .usda ASCII: parses #usda 1.0 layers with Mesh (points, faceVertexCounts,
 *        faceVertexIndices fan-triangulated, normals, primvars:st), Skeleton
 *        (joints, bindTransforms, restTransforms), and BlendShape (offsets,
 *        normalOffsets). Binary OpenUSD Crate (.usdc) returns RMJ_ERR_UNSUPPORTED_VERSION.
 *      * .dna binary: parses documented RigLogic DNA v2 header/signature/descriptor
 *        sections with strict bounds validation; encrypted or unsupported DNA versions
 *        return RMJ_ERR_UNSUPPORTED_VERSION cleanly.
 *      * DNA JSON: parses exported RigLogic JSON rigs (joints, bind poses, blendShape
 *        channels, raw control mappings) into pure CPU payloads ready for rmj_morph_bank
 *        and rmj_facs_rig creation.
 */

typedef struct rmj_human_import_mesh {
    char       name[RMJ_HUMAN_NAME_CAP];
    rmj_vec3*  positions;
    rmj_vec3*  normals;
    rmj_vec2*  uvs;
    rmj_u32    vertex_count;
    rmj_u32*   indices;
    rmj_u32    index_count;
} rmj_human_import_mesh;

typedef struct rmj_human_import_blendshape {
    char       name[RMJ_HUMAN_NAME_CAP];
    rmj_u32*   point_indices;
    rmj_vec3*  delta_pos;
    rmj_vec3*  delta_normal;
    rmj_u32    delta_count;
} rmj_human_import_blendshape;

typedef struct rmj_human_import_joint {
    char          name[RMJ_HUMAN_NAME_CAP];
    rmj_i32       parent_index;
    rmj_transform local_bind;
    rmj_mat4      bind_matrix;
} rmj_human_import_joint;

typedef struct rmj_human_dna_header {
    rmj_u16 file_version_gen;
    rmj_u16 file_version_ver;
    rmj_u32 descriptor_offset;
    rmj_u32 definition_offset;
    rmj_u32 behavior_offset;
    rmj_u32 geometry_offset;
} rmj_human_dna_header;

typedef struct rmj_human_import_asset {
    rmj_human_import_mesh        mesh;
    bool                         has_mesh;
    rmj_human_import_joint*      joints;
    rmj_u32                      joint_count;
    rmj_human_import_blendshape* blendshapes;
    rmj_u32                      blendshape_count;
    char                         raw_control_names[64][RMJ_HUMAN_NAME_CAP];
    rmj_u32                      raw_control_count;
    rmj_human_dna_header         dna_header;
    bool                         has_dna_header;
} rmj_human_import_asset;

RMJ_API rmj_result rmj_human_import_usda_memory(const char* text, rmj_usize len,
                                                const rmj_allocator* alloc,
                                                rmj_human_import_asset* out_asset);
RMJ_API rmj_result rmj_human_import_dna_binary(const rmj_u8* data, rmj_usize size,
                                               const rmj_allocator* alloc,
                                               rmj_human_import_asset* out_asset);
RMJ_API rmj_result rmj_human_import_dna_json(const char* json, rmj_usize len,
                                             const rmj_allocator* alloc,
                                             rmj_human_import_asset* out_asset);
RMJ_API void       rmj_human_import_asset_destroy(rmj_human_import_asset* asset,
                                                  const rmj_allocator* alloc);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_HUMAN_IMPORT_H */
