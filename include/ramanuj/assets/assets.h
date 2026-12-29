#ifndef RAMANUJ_ASSETS_ASSETS_H
#define RAMANUJ_ASSETS_ASSETS_H

#include "../core/alloc.h"
#include "../core/handle.h"
#include "../core/math.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Asset Manager & Cooked Runtime Formats (architecture/10_asset_and_serialization.md).
 *
 * Ownership:
 *  - Stable 64-bit asset IDs are independent of file paths and memory addresses.
 *  - Runtime handles are generation-checked; unloading invalidates old handles.
 *  - Asset manager owns CPU payloads (allocated under RMJ_ALLOC_ASSET / RMJ_MEM_ASSETS).
 *  - Renderer owns GPU representations separately.
 */

typedef struct rmj_asset_manager rmj_asset_manager;
typedef struct rmj_asset_id { rmj_u64 value; } rmj_asset_id;
typedef struct rmj_asset_h  { rmj_handle handle; } rmj_asset_h;

#define RMJ_ASSET_ID_INVALID ((rmj_asset_id){ 0ULL })
#define RMJ_ASSET_H_INVALID  ((rmj_asset_h){ RMJ_HANDLE_INVALID })
#define RMJ_ASSET_NAME_CAP   128U
#define RMJ_COOKED_MESH_MAGIC "RMJM"
#define RMJ_COOKED_MESH_VERSION 3U
#define RMJ_COOKED_TEX_MAGIC  "RMJT"
#define RMJ_COOKED_TEX_VERSION 1U

typedef enum rmj_asset_type {
    RMJ_ASSET_NONE = 0,
    RMJ_ASSET_MESH,
    RMJ_ASSET_TEXTURE,
    RMJ_ASSET_MATERIAL,
    RMJ_ASSET_SKELETON,
    RMJ_ASSET_ANIMATION,
    RMJ_ASSET_SCENE,
    RMJ_ASSET_AUDIO,
    RMJ_ASSET_VFX
} rmj_asset_type;

typedef enum rmj_asset_state {
    RMJ_ASSET_STATE_UNLOADED = 0,
    RMJ_ASSET_STATE_LOADING,
    RMJ_ASSET_STATE_READY,
    RMJ_ASSET_STATE_FAILED
} rmj_asset_state;

typedef struct rmj_vertex {
    rmj_vec3 pos;       /* location 0 */
    rmj_vec3 normal;    /* location 1 */
    rmj_vec4 tangent;   /* location 2: xyz tangent, w handedness (+1 / -1) */
    rmj_vec2 uv;        /* location 3: TEXCOORD_0 */
    rmj_vec2 uv1;       /* location 4: TEXCOORD_1 */
    rmj_vec4 color;     /* location 5 */
    rmj_u16  joints[4]; /* supports >255 bones (up to 65535) */
    rmj_f32  weights[4];
} rmj_vertex;

typedef struct rmj_morph_target_payload {
    char      name[RMJ_ASSET_NAME_CAP];
    rmj_vec3* delta_pos;     /* length = vertex_count (optional) */
    rmj_vec3* delta_normal;  /* length = vertex_count (optional) */
    rmj_vec3* delta_tangent; /* length = vertex_count (optional) */
    rmj_u32   vertex_count;
} rmj_morph_target_payload;

typedef struct rmj_mesh_payload {
    rmj_vertex*                 vertices;
    rmj_u32                     vertex_count;
    rmj_u32*                    indices;
    rmj_u32                     index_count;
    rmj_aabb                    bounds;
    rmj_asset_id                material_id;
    rmj_morph_target_payload*   morph_targets;
    rmj_u32                     morph_target_count;
} rmj_mesh_payload;

typedef struct rmj_texture_payload {
    rmj_u8* pixels; /* tightly packed RGBA8 (width * height * 4 bytes) */
    rmj_u32 width;
    rmj_u32 height;
    bool    is_srgb;
} rmj_texture_payload;

typedef struct rmj_material_payload {
    rmj_vec4     base_color;
    rmj_f32      metallic;
    rmj_f32      roughness;
    rmj_f32      normal_scale;
    rmj_vec3     emissive;
    rmj_asset_id albedo_tex;
    rmj_asset_id normal_tex;
    rmj_asset_id mr_tex;
    rmj_asset_id emissive_tex;
} rmj_material_payload;

typedef void (*rmj_asset_payload_destroy_fn)(void* payload, const rmj_allocator* alloc);

typedef struct rmj_asset_manager_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    const rmj_allocator* alloc; /* NULL uses default allocator */
    rmj_u32 max_assets;         /* 0 = default (1024) */
} rmj_asset_manager_desc;

/* Compute stable path-independent asset ID from logical asset key (e.g. "meshes/hero.rmjmesh"). */
RMJ_API rmj_asset_id rmj_asset_id_from_key(const char* logical_key);

RMJ_API rmj_result rmj_asset_manager_create(const rmj_asset_manager_desc* desc, rmj_asset_manager** out_mgr);
RMJ_API void       rmj_asset_manager_destroy(rmj_asset_manager* mgr);

/* Register an asset slot with stable ID and type (initially UNLOADED). */
RMJ_API rmj_result rmj_asset_register(
    rmj_asset_manager* mgr,
    rmj_asset_id id,
    rmj_asset_type type,
    const char* name,
    rmj_asset_h* out_handle
);

/* Record that asset depends on dep_id (used for unload guards & dependency tracking). */
RMJ_API rmj_result rmj_asset_add_dependency(rmj_asset_manager* mgr, rmj_asset_h asset, rmj_asset_id dep_id);

/*
 * Transfer ownership of a CPU payload into the asset slot and mark state READY.
 * destroy_fn will be called on unload/manager destroy.
 * Fails with RMJ_ERR_INVALID_STATE if ref_count > 0.
 */
RMJ_API rmj_result rmj_asset_set_payload(
    rmj_asset_manager* mgr,
    rmj_asset_h handle,
    void* payload,
    rmj_asset_payload_destroy_fn destroy_fn
);

RMJ_API rmj_result rmj_asset_set_state(rmj_asset_manager* mgr, rmj_asset_h handle, rmj_asset_state state);
RMJ_API rmj_asset_h rmj_asset_find_by_id(const rmj_asset_manager* mgr, rmj_asset_id id);
RMJ_API rmj_result rmj_asset_acquire(rmj_asset_manager* mgr, rmj_asset_h handle);
RMJ_API rmj_result rmj_asset_release(rmj_asset_manager* mgr, rmj_asset_h handle);

/*
 * Unload asset payload & invalidate existing runtime handle (bumped generation).
 * Fails with RMJ_ERR_INVALID_STATE if ref_count > 0 or another loaded asset depends on it.
 * Caller may subsequently re-register under the same stable asset ID.
 */
RMJ_API rmj_result rmj_asset_unload(rmj_asset_manager* mgr, rmj_asset_h handle);

RMJ_API rmj_result      rmj_asset_validate(const rmj_asset_manager* mgr, rmj_asset_h handle);
RMJ_API rmj_asset_state rmj_asset_get_state(const rmj_asset_manager* mgr, rmj_asset_h handle);
RMJ_API rmj_asset_type  rmj_asset_get_type(const rmj_asset_manager* mgr, rmj_asset_h handle);
RMJ_API const void*     rmj_asset_get_payload(const rmj_asset_manager* mgr, rmj_asset_h handle);
RMJ_API rmj_u32         rmj_asset_get_ref_count(const rmj_asset_manager* mgr, rmj_asset_h handle);
RMJ_API rmj_u32         rmj_asset_get_dep_count(const rmj_asset_manager* mgr, rmj_asset_h handle);

/* Mesh payload lifecycle & cooked .rmjmesh v2 serialization (auto-migrates v1 on load) */
RMJ_API void       rmj_mesh_payload_destroy(rmj_mesh_payload* mesh, const rmj_allocator* alloc);
RMJ_API void       rmj_mesh_payload_recompute_bounds(rmj_mesh_payload* mesh);
RMJ_API rmj_result rmj_mesh_cook_binary(const rmj_mesh_payload* mesh, const rmj_allocator* alloc,
                                        rmj_u8** out_buf, rmj_usize* out_size);
RMJ_API rmj_result rmj_mesh_load_cooked_binary(const rmj_u8* buf, rmj_usize buf_size,
                                               const rmj_allocator* alloc,
                                               rmj_mesh_payload* out_mesh);

/* Texture payload lifecycle & cooked .rmjtex v1 serialization (tightly packed RGBA8) */
RMJ_API void       rmj_texture_payload_destroy(rmj_texture_payload* tex, const rmj_allocator* alloc);
RMJ_API rmj_result rmj_texture_cook_binary(const rmj_texture_payload* tex, const rmj_allocator* alloc,
                                           rmj_u8** out_buf, rmj_usize* out_size);
RMJ_API rmj_result rmj_texture_load_cooked_binary(const rmj_u8* buf, rmj_usize buf_size,
                                                  const rmj_allocator* alloc,
                                                  rmj_texture_payload* out_tex);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_ASSETS_ASSETS_H */
