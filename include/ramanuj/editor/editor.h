#ifndef RAMANUJ_EDITOR_EDITOR_H
#define RAMANUJ_EDITOR_EDITOR_H

#include "../assets/assets.h"
#include "../assets/asset_db.h"
#include "../core/alloc.h"
#include "../core/math.h"
#include "../ecs/ecs.h"
#include "../ecs/transform.h"
#include "../physics/physics.h"
#include "../runtime/runtime.h"
#include "../serialize/project.h"
#include "../serialize/reflect.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Command-Driven Editor & Authoring Session API (architecture/11_editor_architecture.md, ADR-006).
 *
 * Strict separation rules:
 *  - Pure C11 ABI; zero Qt/C++ and zero Vulkan headers leak here.
 *  - Works identically in headless (no GPU / no Vulkan) and graphical builds.
 *  - Single-threaded authoring contract: call all rmj_editor_* APIs from one thread.
 *  - Every authoring edit executes as a validated command/transaction using
 *    stable 64-bit entity UUIDs and serialized reflection payloads (never raw
 *    pointers or stale runtime handles).
 *  - Play-In-Editor (PIE) runs against an isolated physics world & snapshot;
 *    stopping PIE rolls back entity UUIDs, hierarchy, and reflected component data
 *    to authoring state (note: internal ECS handle generations advance on restore).
 *  - Borrowed strings returned by rmj_editor_entity_name() remain valid only until
 *    the next mutating command, undo/redo, project load, PIE stop, or destroy.
 */

typedef struct rmj_editor rmj_editor;
typedef rmj_u64 rmj_entity_uuid;

#define RMJ_ENTITY_UUID_INVALID 0ULL
#define RMJ_EDITOR_NAME_CAP     128U
#define RMJ_EDITOR_PATH_CAP     512U
#define RMJ_EDITOR_COMP_TRANSFORM "rmj_comp_transform"
#define RMJ_EDITOR_COMP_MESH      "rmj_comp_mesh_renderer"
#define RMJ_EDITOR_COMP_BODY      "rmj_comp_rigidbody"

/* Reflected local-transform authoring payload (mirrors rmj_comp_transform::local). */
typedef struct rmj_editor_transform_data {
    rmj_transform local;
} rmj_editor_transform_data;

/* Reflected mesh reference (byte-layout matches rmj_comp_mesh_renderer in snapshot.h). */
typedef struct rmj_editor_mesh_comp {
    rmj_asset_id mesh_id;
    rmj_asset_id material_id;
    rmj_aabb     local_bounds;
    bool         visible;
    bool         casts_shadow;
} rmj_editor_mesh_comp;

typedef enum rmj_editor_body_shape {
    RMJ_EDITOR_SHAPE_SPHERE = 0,
    RMJ_EDITOR_SHAPE_BOX,
    RMJ_EDITOR_SHAPE_PLANE
} rmj_editor_body_shape;

/* Reflected physics body authoring config (spawned into PIE physics world only). */
typedef struct rmj_editor_body_comp {
    rmj_u32  body_type;    /* rmj_phys_body_type enum */
    rmj_u32  shape_type;   /* rmj_editor_body_shape enum */
    rmj_vec3 half_extents; /* BOX */
    rmj_f32  radius;       /* SPHERE */
    rmj_f32  mass;
    rmj_f32  friction;
    rmj_f32  restitution;
    bool     is_trigger;
} rmj_editor_body_comp;

typedef struct rmj_editor_asset_info {
    rmj_asset_id   id;
    rmj_asset_type type;
    char           logical_key[RMJ_ASSET_NAME_CAP];
    char           cooked_rel_path[RMJ_EDITOR_PATH_CAP];
} rmj_editor_asset_info;

typedef struct rmj_editor_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    const rmj_allocator* alloc; /* NULL uses default allocator */
    rmj_u32 max_undo;           /* 0 = default (256) */
} rmj_editor_desc;

RMJ_API rmj_result rmj_editor_create(const rmj_editor_desc* desc, rmj_editor** out_ed);
RMJ_API void       rmj_editor_destroy(rmj_editor* ed);

/* ---- Project, Scene & Asset Pipeline ---- */
RMJ_API rmj_result rmj_editor_new_project(rmj_editor* ed, const char* project_dir, const char* project_name);
RMJ_API rmj_result rmj_editor_open_project(rmj_editor* ed, const char* project_file);
RMJ_API rmj_result rmj_editor_save_project(rmj_editor* ed);
RMJ_API rmj_result rmj_editor_load_scene(rmj_editor* ed, const char* scene_file);
typedef struct rmj_editor_gltf_import_summary {
    rmj_asset_id    primary_mesh_id;
    rmj_u32         meshes_imported;    /* Count of cooked mesh primitives registered in catalog */
    rmj_u32         materials_imported;
    rmj_u32         textures_imported;
    rmj_u32         entities_spawned;
    rmj_entity_uuid root_entity_uuid;   /* First root node entity UUID if spawned */
} rmj_editor_gltf_import_summary;

RMJ_API rmj_result rmj_editor_import_glb(rmj_editor* ed, const char* glb_path, const char* logical_key,
                                         rmj_asset_id* out_asset_id);
RMJ_API rmj_result rmj_editor_import_glb_scene(rmj_editor* ed, const char* glb_path, const char* logical_key,
                                               bool spawn_entities, rmj_editor_gltf_import_summary* out_summary);
/* Non-blocking background glTF parse + authoring-thread commit (TSan-clean via rmj_asset_import_queue). */
RMJ_API rmj_result rmj_editor_import_glb_async(rmj_editor* ed, const char* glb_path, const char* logical_key,
                                               rmj_asset_import_h* out_handle);
RMJ_API rmj_result rmj_editor_import_poll(rmj_editor* ed, rmj_asset_import_h handle,
                                          rmj_asset_import_status* out_status, rmj_result* out_result);
RMJ_API rmj_result rmj_editor_import_cancel(rmj_editor* ed, rmj_asset_import_h handle);
RMJ_API rmj_result rmj_editor_import_commit(rmj_editor* ed, rmj_asset_import_h handle, bool spawn_entities,
                                            rmj_editor_gltf_import_summary* out_summary);
RMJ_API rmj_result rmj_editor_import_discard(rmj_editor* ed, rmj_asset_import_h handle);

/* ---- Authoring Commands (Undo/Redo-tracked; rejected while PIE is active) ---- */
RMJ_API rmj_result rmj_editor_cmd_create_entity(rmj_editor* ed, const char* name,
                                                rmj_entity_uuid parent_uuid,
                                                rmj_entity_uuid* out_uuid);
RMJ_API rmj_result rmj_editor_cmd_destroy_entity(rmj_editor* ed, rmj_entity_uuid uuid);
RMJ_API rmj_result rmj_editor_cmd_set_entity_name(rmj_editor* ed, rmj_entity_uuid uuid, const char* name);
RMJ_API rmj_result rmj_editor_cmd_set_parent(rmj_editor* ed, rmj_entity_uuid child_uuid,
                                             rmj_entity_uuid parent_uuid);
RMJ_API rmj_result rmj_editor_cmd_add_component(rmj_editor* ed, rmj_entity_uuid uuid, const char* comp_name);
RMJ_API rmj_result rmj_editor_cmd_remove_component(rmj_editor* ed, rmj_entity_uuid uuid, const char* comp_name);
RMJ_API rmj_result rmj_editor_cmd_set_property(rmj_editor* ed, rmj_entity_uuid uuid,
                                               const char* comp_name, const char* field_path,
                                               const rmj_variant* value);
RMJ_API rmj_result rmj_editor_cmd_assign_mesh(rmj_editor* ed, rmj_entity_uuid uuid,
                                              rmj_asset_id mesh_id, rmj_asset_id material_id);

/* ---- Undo / Redo ---- */
RMJ_API bool        rmj_editor_can_undo(const rmj_editor* ed);
RMJ_API bool        rmj_editor_can_redo(const rmj_editor* ed);
RMJ_API const char* rmj_editor_undo_label(const rmj_editor* ed);
RMJ_API const char* rmj_editor_redo_label(const rmj_editor* ed);
RMJ_API rmj_result  rmj_editor_undo(rmj_editor* ed);
RMJ_API rmj_result  rmj_editor_redo(rmj_editor* ed);

/* ---- Play-In-Editor (PIE) Snapshot & Exact Rollback ---- */
RMJ_API rmj_result rmj_editor_pie_start(rmj_editor* ed);
RMJ_API rmj_result rmj_editor_pie_step(rmj_editor* ed, rmj_f32 dt);
RMJ_API rmj_result rmj_editor_pie_step_once(rmj_editor* ed);
RMJ_API void       rmj_editor_pie_set_paused(rmj_editor* ed, bool paused);
RMJ_API rmj_result rmj_editor_pie_set_time_scale(rmj_editor* ed, rmj_f32 scale);
RMJ_API rmj_result rmj_editor_pie_stop(rmj_editor* ed);
RMJ_API bool       rmj_editor_is_pie_active(const rmj_editor* ed);

/* ---- Read-Only Introspection (for Qt6 Shell, Viewport, Tools & Headless Server) ---- */
RMJ_API const rmj_project_desc*     rmj_editor_project_desc(const rmj_editor* ed);
RMJ_API const char*                 rmj_editor_project_dir(const rmj_editor* ed);
RMJ_API const rmj_reflect_registry* rmj_editor_reflect(const rmj_editor* ed);
RMJ_API const rmj_asset_manager*    rmj_editor_assets(const rmj_editor* ed);
RMJ_API const rmj_asset_db*         rmj_editor_asset_db(const rmj_editor* ed);
RMJ_API rmj_result                  rmj_editor_ddc_stats(rmj_editor* ed, rmj_ddc_stats* out_stats);
RMJ_API rmj_u32                     rmj_editor_asset_count(const rmj_editor* ed);
RMJ_API bool                        rmj_editor_asset_at(const rmj_editor* ed, rmj_u32 index,
                                                        rmj_editor_asset_info* out_info);

RMJ_API rmj_u32         rmj_editor_entity_count(const rmj_editor* ed);
RMJ_API rmj_entity_uuid rmj_editor_entity_uuid_at(const rmj_editor* ed, rmj_u32 index);
RMJ_API const char*     rmj_editor_entity_name(const rmj_editor* ed, rmj_entity_uuid uuid);
RMJ_API rmj_entity_uuid rmj_editor_entity_parent(const rmj_editor* ed, rmj_entity_uuid uuid);
RMJ_API bool            rmj_editor_entity_has_component(const rmj_editor* ed, rmj_entity_uuid uuid,
                                                        const char* comp_name);
RMJ_API bool            rmj_editor_entity_get_world_matrix(const rmj_editor* ed, rmj_entity_uuid uuid,
                                                           rmj_mat4* out_world);
RMJ_API rmj_result      rmj_editor_entity_get_property(const rmj_editor* ed, rmj_entity_uuid uuid,
                                                       const char* comp_name, const char* field_path,
                                                       rmj_variant* out_val);

/* Deterministic FNV-1a hash of authoring/world state (UUID-sorted entities, hierarchy & components). */
RMJ_API rmj_u64 rmj_editor_world_hash(const rmj_editor* ed);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_EDITOR_EDITOR_H */
