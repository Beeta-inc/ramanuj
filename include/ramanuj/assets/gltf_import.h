#ifndef RAMANUJ_ASSETS_GLTF_IMPORT_H
#define RAMANUJ_ASSETS_GLTF_IMPORT_H

#include "assets.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Zero-dependency glTF 2.0 Binary (.glb) Importer (v1: first mesh primitive).
 *
 * Decodes mesh primitive attributes (POSITION, NORMAL, TEXCOORD_0, COLOR_0,
 * JOINTS_0 with indices <= 255, WEIGHTS_0, indices U8/U16/U32) and first PBR
 * metallic-roughness material factors directly into CPU rmj_mesh_payload /
 * rmj_material_payload owned by caller. Multi-mesh / node-TRS scene import
 * and >255-bone skinning are tracked for subsequent asset pipeline upgrades.
 * Strict bounds checks reject truncated/malformed/oversized GLB inputs safely.
 */

typedef struct rmj_gltf_import_result {
    rmj_mesh_payload mesh;
    rmj_material_payload material;
    bool has_material;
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
