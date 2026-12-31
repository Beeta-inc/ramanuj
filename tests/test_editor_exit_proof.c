#include "ramanuj/core/alloc.h"
#include "ramanuj/core/log.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/editor/editor.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

static void write_u32_le(rmj_u8* dst, rmj_u32 v) {
    dst[0] = (rmj_u8)(v & 0xFFU);
    dst[1] = (rmj_u8)((v >> 8U) & 0xFFU);
    dst[2] = (rmj_u8)((v >> 16U) & 0xFFU);
    dst[3] = (rmj_u8)((v >> 24U) & 0xFFU);
}

static void write_f32_le(rmj_u8* dst, rmj_f32 v) {
    rmj_u32 u = 0U;
    memcpy(&u, &v, sizeof(u));
    write_u32_le(dst, u);
}

static rmj_result write_sample_glb(const char* filepath) {
    const char* json =
        "{"
        "\"asset\":{\"version\":\"2.0\"},"
        "\"bufferViews\":["
        "{\"buffer\":0,\"byteOffset\":0,\"byteLength\":36},"
        "{\"buffer\":0,\"byteOffset\":36,\"byteLength\":36},"
        "{\"buffer\":0,\"byteOffset\":72,\"byteLength\":6}"
        "],"
        "\"accessors\":["
        "{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"},"
        "{\"bufferView\":1,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"},"
        "{\"bufferView\":2,\"componentType\":5123,\"count\":3,\"type\":\"SCALAR\"}"
        "],"
        "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0,\"NORMAL\":1},\"indices\":2}]}]"
        "}";
    rmj_usize jlen = strlen(json);
    rmj_usize jpad = RMJ_ALIGN_UP(jlen, 4U);
    rmj_u8 bin[80];
    memset(bin, 0, sizeof(bin));
    write_f32_le(bin + 0,  -0.5f); write_f32_le(bin + 4,  0.0f); write_f32_le(bin + 8,  0.0f);
    write_f32_le(bin + 12,  0.5f); write_f32_le(bin + 16, 0.0f); write_f32_le(bin + 20, 0.0f);
    write_f32_le(bin + 24,  0.0f); write_f32_le(bin + 28, 1.0f); write_f32_le(bin + 32, 0.0f);
    for (int i = 0; i < 3; ++i) {
        write_f32_le(bin + 36 + (rmj_usize)i * 12U, 0.0f);
        write_f32_le(bin + 40 + (rmj_usize)i * 12U, 0.0f);
        write_f32_le(bin + 44 + (rmj_usize)i * 12U, 1.0f);
    }
    bin[72] = 0U; bin[74] = 1U; bin[76] = 2U;

    rmj_usize total = 12U + 8U + jpad + 8U + sizeof(bin);
    rmj_u8 glb[2048];
    if (total > sizeof(glb)) return RMJ_ERR_CAPACITY;
    memset(glb, 0, total);
    write_u32_le(glb + 0, 0x46546C67U);
    write_u32_le(glb + 4, 2U);
    write_u32_le(glb + 8, (rmj_u32)total);
    write_u32_le(glb + 12, (rmj_u32)jpad);
    write_u32_le(glb + 16, 0x4E4F534AU);
    memcpy(glb + 20, json, jlen);
    for (rmj_usize i = jlen; i < jpad; ++i) glb[20 + i] = ' ';
    rmj_usize boff = 20U + jpad;
    write_u32_le(glb + boff, (rmj_u32)sizeof(bin));
    write_u32_le(glb + boff + 4, 0x004E4942U);
    memcpy(glb + boff + 8, bin, sizeof(bin));
    return rmj_platform_write_file_atomic(filepath, glb, total);
}

static int test_track1_exit_proof(void) {
    char proj_dir[256];
    snprintf(proj_dir, sizeof(proj_dir), "rmj_exit_proof_tmp_%llu", (unsigned long long)rmj_platform_time_ns());
    char proj_file[320];
    snprintf(proj_file, sizeof(proj_file), "%s/project.rmjproj", proj_dir);
    char glb_file[320];
    snprintf(glb_file, sizeof(glb_file), "%s/assets/prism.glb", proj_dir);

    rmj_editor* ed = NULL;
    rmj_editor_desc d = RMJ_DESC_INIT(rmj_editor_desc);
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_create(&d, &ed)));

    /* 1. Create empty project */
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_new_project(ed, proj_dir, "ExitProofProj")));
    ASSERT_TRUE(rmj_editor_entity_count(ed) == 0U);
    ASSERT_TRUE(rmj_editor_asset_count(ed) == 0U);
    rmj_u64 h_empty = rmj_editor_world_hash(ed);

    /* 2. Import real .glb -> cooks .rmjmesh v2 & registers in asset manager */
    ASSERT_TRUE(rmj_result_is_ok(write_sample_glb(glb_file)));
    rmj_asset_id mesh_id = RMJ_ASSET_ID_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_import_glb(ed, glb_file, "meshes/prism.rmjmesh", &mesh_id)));
    ASSERT_TRUE(mesh_id.value != 0ULL && rmj_editor_asset_count(ed) == 1U);
    ASSERT_TRUE(rmj_handle_is_valid(rmj_asset_find_by_id(rmj_editor_assets(ed), mesh_id).handle));

    /* 3. Author hierarchy + mesh + dynamic physics body with Undo/Redo */
    rmj_entity_uuid ground = 0ULL, root = 0ULL, child = 0ULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_cmd_create_entity(ed, "Ground", 0ULL, &ground)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_cmd_add_component(ed, ground, RMJ_EDITOR_COMP_BODY)));
    rmj_variant v_static = { .type = RMJ_FIELD_ENUM, .val = { .i64 = RMJ_PHYS_BODY_STATIC } };
    rmj_variant v_plane  = { .type = RMJ_FIELD_ENUM, .val = { .i64 = RMJ_EDITOR_SHAPE_PLANE } };
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_cmd_set_property(ed, ground, RMJ_EDITOR_COMP_BODY, "body_type", &v_static)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_cmd_set_property(ed, ground, RMJ_EDITOR_COMP_BODY, "shape_type", &v_plane)));

    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_cmd_create_entity(ed, "HeroRig", 0ULL, &root)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_cmd_create_entity(ed, "Prism", root, &child)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_cmd_assign_mesh(ed, child, mesh_id, RMJ_ASSET_ID_INVALID)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_cmd_add_component(ed, root, RMJ_EDITOR_COMP_BODY)));

    rmj_variant v_pos = { .type = RMJ_FIELD_VEC3, .val = { .v3 = rmj_v3(0.0f, 5.0f, 0.0f) } };
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_cmd_set_property(ed, root, RMJ_EDITOR_COMP_TRANSFORM, "local.pos", &v_pos)));
    rmj_u64 h_before_edit = rmj_editor_world_hash(ed);

    /* Edit + invalid edit guards (must NOT alter state or undo history) */
    rmj_variant v_nan = { .type = RMJ_FIELD_VEC3, .val = { .v3 = rmj_v3(0.0f, 0.0f / 0.0f, 0.0f) } };
    ASSERT_TRUE(rmj_editor_cmd_set_property(ed, root, RMJ_EDITOR_COMP_TRANSFORM, "local.pos", &v_nan) == RMJ_ERR_INVALID_ARG);
    rmj_variant v_ro = { .type = RMJ_FIELD_AABB, .val = { .aabb = { rmj_v3(0, 0, 0), rmj_v3(1, 1, 1) } } };
    ASSERT_TRUE(rmj_editor_cmd_set_property(ed, child, RMJ_EDITOR_COMP_MESH, "local_bounds", &v_ro) == RMJ_ERR_INVALID_STATE);
    ASSERT_TRUE(rmj_editor_cmd_set_parent(ed, root, child) == RMJ_ERR_INVALID_ARG); /* cycle rejected */
    ASSERT_TRUE(rmj_editor_world_hash(ed) == h_before_edit);

    rmj_variant v_pos2 = { .type = RMJ_FIELD_VEC3, .val = { .v3 = rmj_v3(2.5f, 8.0f, -1.0f) } };
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_cmd_set_property(ed, root, RMJ_EDITOR_COMP_TRANSFORM, "local.pos", &v_pos2)));
    ASSERT_TRUE(rmj_editor_world_hash(ed) != h_before_edit);
    rmj_u64 h_edited = rmj_editor_world_hash(ed);

    /* Destroy + Undo restores exact UUID & hierarchy */
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_cmd_destroy_entity(ed, child)));
    ASSERT_TRUE(rmj_editor_entity_count(ed) == 2U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_undo(ed)));
    ASSERT_TRUE(rmj_editor_world_hash(ed) == h_edited);
    ASSERT_TRUE(rmj_editor_entity_parent(ed, child) == root);

    /* Undo property edit -> Redo property edit */
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_undo(ed)));
    ASSERT_TRUE(rmj_editor_world_hash(ed) == h_before_edit);
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_redo(ed)));
    ASSERT_TRUE(rmj_editor_world_hash(ed) == h_edited);
    ASSERT_TRUE(h_edited != h_empty);

    /* 4. Save project atomically -> Reload into fresh editor instance */
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_save_project(ed)));
    rmj_u64 h_saved = rmj_editor_world_hash(ed);
    rmj_editor_destroy(ed);

    rmj_editor* ed2 = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_create(&d, &ed2)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_open_project(ed2, proj_file)));
    ASSERT_TRUE(rmj_editor_world_hash(ed2) == h_saved);
    ASSERT_TRUE(rmj_editor_asset_count(ed2) == 1U);
    ASSERT_TRUE(rmj_handle_is_valid(rmj_asset_find_by_id(rmj_editor_assets(ed2), mesh_id).handle));

    /* 5. PIE runs dynamic physics simulation, blocks authoring edits, and rolls back byte-for-byte */
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_pie_start(ed2)));
    ASSERT_TRUE(rmj_editor_is_pie_active(ed2));
    ASSERT_TRUE(rmj_editor_cmd_set_entity_name(ed2, root, "IllegalPIE") == RMJ_ERR_INVALID_STATE);
    for (int f = 0; f < 30; ++f) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_editor_pie_step(ed2, 1.0f / 60.0f)));
    }
    rmj_mat4 w_pie;
    ASSERT_TRUE(rmj_editor_entity_get_world_matrix(ed2, root, &w_pie));
    ASSERT_TRUE(w_pie.m[13] < 7.5f); /* fell dynamically under gravity from y=8.0 */
    rmj_u64 h_pie_end = rmj_editor_world_hash(ed2);
    ASSERT_TRUE(h_pie_end != h_saved);

    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_pie_stop(ed2)));
    ASSERT_TRUE(!rmj_editor_is_pie_active(ed2));
    ASSERT_TRUE(rmj_editor_world_hash(ed2) == h_saved); /* exact rollback! */

    /* 6. Determinism check: identical second PIE run produces identical hash */
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_pie_start(ed2)));
    for (int f = 0; f < 30; ++f) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_editor_pie_step(ed2, 1.0f / 60.0f)));
    }
    ASSERT_TRUE(rmj_editor_world_hash(ed2) == h_pie_end);
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_pie_stop(ed2)));
    ASSERT_TRUE(rmj_editor_world_hash(ed2) == h_saved);

    /* 7. Regression checks: >1024 create/destroy slot reuse, duplicate component rejection, corrupt scene preservation, truncated digit EOF */
    for (int i = 0; i < 1100; ++i) {
        rmj_entity_uuid tmp = 0ULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_editor_cmd_create_entity(ed2, "Temp", 0ULL, &tmp)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_editor_cmd_destroy_entity(ed2, tmp)));
    }
    ASSERT_TRUE(rmj_editor_cmd_add_component(ed2, root, RMJ_EDITOR_COMP_BODY) == RMJ_ERR_INVALID_STATE);
    char bad_scene[320];
    snprintf(bad_scene, sizeof(bad_scene), "%s/scenes/bad.rmjscene", proj_dir);
    const char trunc[] = "RMJSCENE 1\nENTITY 12345"; /* ends in digits with no NUL terminator on read */
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_write_file_atomic(bad_scene, trunc, sizeof(trunc) - 1U)));
    ASSERT_TRUE(rmj_editor_load_scene(ed2, bad_scene) == RMJ_ERR_CORRUPT_DATA);
    ASSERT_TRUE(rmj_editor_world_hash(ed2) == h_saved); /* active scene preserved! */

    /* PA-010: cyclic scene rejected without disturbing active scene */
    const char cyclic[] = "RMJSCENE 1\nENTITY 10 11 A\nEND_ENTITY\nENTITY 11 10 B\nEND_ENTITY\n";
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_write_file_atomic(bad_scene, cyclic, sizeof(cyclic) - 1U)));
    ASSERT_TRUE(rmj_editor_load_scene(ed2, bad_scene) == RMJ_ERR_CORRUPT_DATA);
    ASSERT_TRUE(rmj_editor_world_hash(ed2) == h_saved);

    /* PA-010: failed open_project (corrupt catalog) leaves active project, assets, and scene intact */
    char bad_proj_dir[320], bad_proj_file[360], bad_cat_file[360];
    snprintf(bad_proj_dir, sizeof(bad_proj_dir), "%s/bad_proj", proj_dir);
    snprintf(bad_proj_file, sizeof(bad_proj_file), "%s/project.rmjproj", bad_proj_dir);
    snprintf(bad_cat_file, sizeof(bad_cat_file), "%s/assets/catalog.rmjcat", bad_proj_dir);
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_mkdir_p(bad_proj_dir)));
    char bad_assets_dir[360];
    snprintf(bad_assets_dir, sizeof(bad_assets_dir), "%s/assets", bad_proj_dir);
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_mkdir_p(bad_assets_dir)));
    rmj_project_desc bpd;
    rmj_project_set_defaults(&bpd, "BadProj");
    ASSERT_TRUE(rmj_result_is_ok(rmj_project_save_file(&bpd, bad_proj_file)));
    const char bad_cat[] = "RMJCAT 1\nGARBAGE\n";
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_write_file_atomic(bad_cat_file, bad_cat, sizeof(bad_cat) - 1U)));
    ASSERT_TRUE(rmj_editor_open_project(ed2, bad_proj_file) == RMJ_ERR_CORRUPT_DATA);
    ASSERT_TRUE(rmj_editor_world_hash(ed2) == h_saved);
    ASSERT_TRUE(rmj_editor_asset_count(ed2) == 1U);
    ASSERT_TRUE(rmj_handle_is_valid(rmj_asset_find_by_id(rmj_editor_assets(ed2), mesh_id).handle));

    /* PA-010: PIE rotated plane normal deflects falling body laterally */
    rmj_variant v_tilt = { .type = RMJ_FIELD_QUAT,
                           .val = { .quat = rmj_quat_from_axis_angle(rmj_v3(0.0f, 0.0f, 1.0f), -0.5f) } };
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_cmd_set_property(ed2, ground, RMJ_EDITOR_COMP_TRANSFORM, "local.rot", &v_tilt)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_pie_start(ed2)));
    for (int f = 0; f < 120; ++f) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_editor_pie_step(ed2, 1.0f / 60.0f)));
    }
    rmj_mat4 w_tilt;
    ASSERT_TRUE(rmj_editor_entity_get_world_matrix(ed2, root, &w_tilt));
    ASSERT_TRUE(w_tilt.m[12] > 2.6f); /* slid down tilted plane (+X) from x=2.5 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_pie_stop(ed2)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_undo(ed2)));
    ASSERT_TRUE(rmj_editor_world_hash(ed2) == h_saved);

    /* Null/validation checks */
    ASSERT_TRUE(rmj_editor_pie_step(NULL, 1.0f / 60.0f) == RMJ_ERR_INVALID_ARG);
    ASSERT_TRUE(rmj_editor_pie_stop(NULL) == RMJ_ERR_INVALID_ARG);

    rmj_editor_destroy(ed2);

    /* Clean temp project directory */
    char cmd[384];
    snprintf(cmd, sizeof(cmd), "rm -rf '%s'", proj_dir);
    ASSERT_TRUE(system(cmd) == 0);
    return 0;
}

static int test_multiprim_editor_scene_import(void) {
    char proj_dir[256], proj_file[320], glb_file[320];
    snprintf(proj_dir, sizeof(proj_dir), "rmj_ed_mp_%llu", (unsigned long long)rmj_platform_time_ns());
    snprintf(proj_file, sizeof(proj_file), "%s/project.rmjproj", proj_dir);
    snprintf(glb_file, sizeof(glb_file), "%s/assets/scene.glb", proj_dir);

    rmj_editor* ed = NULL;
    rmj_editor_desc d = RMJ_DESC_INIT(rmj_editor_desc);
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_create(&d, &ed)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_new_project(ed, proj_dir, "MultiPrimProj")));

    /* 2 meshes (3 primitives total), 2 materials, 3-node hierarchy (child listed before parent!) */
    rmj_u8 bin[44];
    memset(bin, 0, sizeof(bin));
    const rmj_f32 pos[9] = { 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f };
    const rmj_u16 idx[3] = { 0U, 1U, 2U };
    memcpy(bin, pos, sizeof(pos));
    memcpy(bin + 36U, idx, sizeof(idx));
    const char* json =
        "{\"asset\":{\"version\":\"2.0\"},"
        "\"scene\":0,\"scenes\":[{\"nodes\":[1]}],"
        "\"bufferViews\":["
        "{\"buffer\":0,\"byteOffset\":0,\"byteLength\":36},"
        "{\"buffer\":0,\"byteOffset\":36,\"byteLength\":6}"
        "],"
        "\"accessors\":["
        "{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"},"
        "{\"bufferView\":1,\"componentType\":5123,\"count\":3,\"type\":\"SCALAR\"}"
        "],"
        "\"materials\":["
        "{\"name\":\"MatA\",\"pbrMetallicRoughness\":{\"baseColorFactor\":[1,0,0,1]}},"
        "{\"name\":\"MatB\",\"pbrMetallicRoughness\":{\"baseColorFactor\":[0,1,0,1]}}"
        "],"
        "\"meshes\":["
        "{\"name\":\"Body\",\"primitives\":["
        "{\"attributes\":{\"POSITION\":0},\"indices\":1,\"material\":0},"
        "{\"attributes\":{\"POSITION\":0},\"indices\":1,\"material\":1}"
        "]},"
        "{\"name\":\"Cap\",\"primitives\":["
        "{\"attributes\":{\"POSITION\":0},\"indices\":1,\"material\":1}"
        "]}"
        "],"
        "\"nodes\":["
        "{\"name\":\"CapNode\",\"translation\":[0,2,0],\"mesh\":1},"
        "{\"name\":\"RootNode\",\"translation\":[5,0,0],\"children\":[2]},"
        "{\"name\":\"BodyNode\",\"translation\":[0,1,0],\"mesh\":0,\"children\":[0]}"
        "]}";

    rmj_usize jlen = strlen(json);
    rmj_usize jpad = (jlen + 3U) & ~3U;
    rmj_usize total = 12U + 8U + jpad + 8U + sizeof(bin);
    rmj_u8 glb[1536];
    ASSERT_TRUE(total <= sizeof(glb));
    memset(glb, 0, total);
    write_u32_le(glb + 0, 0x46546C67U);
    write_u32_le(glb + 4, 2U);
    write_u32_le(glb + 8, (rmj_u32)total);
    write_u32_le(glb + 12, (rmj_u32)jpad);
    write_u32_le(glb + 16, 0x4E4F534AU);
    memcpy(glb + 20, json, jlen);
    for (rmj_usize i = jlen; i < jpad; ++i) glb[20 + i] = ' ';
    rmj_usize boff = 20U + jpad;
    write_u32_le(glb + boff, (rmj_u32)sizeof(bin));
    write_u32_le(glb + boff + 4, 0x004E4942U);
    memcpy(glb + boff + 8, bin, sizeof(bin));
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_write_file_atomic(glb_file, glb, total)));

    rmj_editor_gltf_import_summary sum;
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_import_glb_scene(ed, glb_file, "scenes/bot.rmjmesh", true, &sum)));
    ASSERT_TRUE(sum.meshes_imported == 3U && sum.materials_imported == 2U && sum.textures_imported == 0U);
    /* 3 nodes + 1 extra primitive child (Body_p1) = 4 entities */
    ASSERT_TRUE(sum.entities_spawned == 4U && rmj_editor_entity_count(ed) == 4U);
    ASSERT_TRUE(rmj_editor_asset_count(ed) == 5U); /* 2 materials + 3 mesh primitives */
    ASSERT_TRUE(sum.primary_mesh_id.value == rmj_asset_id_from_key("scenes/bot.rmjmesh").value);

    /* Verify child-before-parent wiring & accumulated world transform: Root(5,0,0) -> Body(0,1,0) -> Cap(0,2,0) */
    rmj_entity_uuid cap_u = RMJ_ENTITY_UUID_INVALID, body_u = RMJ_ENTITY_UUID_INVALID, body_p1_u = RMJ_ENTITY_UUID_INVALID;
    for (rmj_u32 i = 0U; i < rmj_editor_entity_count(ed); ++i) {
        rmj_entity_uuid u = rmj_editor_entity_uuid_at(ed, i);
        const char* nm = rmj_editor_entity_name(ed, u);
        if (strcmp(nm, "CapNode") == 0) cap_u = u;
        else if (strcmp(nm, "BodyNode") == 0) body_u = u;
        else if (strcmp(nm, "BodyNode_p1") == 0) body_p1_u = u;
    }
    ASSERT_TRUE(cap_u != 0ULL && body_u != 0ULL && body_p1_u != 0ULL);
    ASSERT_TRUE(rmj_editor_entity_parent(ed, body_u) == sum.root_entity_uuid);
    ASSERT_TRUE(rmj_editor_entity_parent(ed, cap_u) == body_u);
    ASSERT_TRUE(rmj_editor_entity_parent(ed, body_p1_u) == body_u);
    rmj_mat4 w_cap;
    ASSERT_TRUE(rmj_editor_entity_get_world_matrix(ed, cap_u, &w_cap));
    ASSERT_TRUE(fabsf(w_cap.m[12] - 5.0f) < 1e-4f && fabsf(w_cap.m[13] - 3.0f) < 1e-4f);

    /* Verify distinct material assignments survived into cooked meshes and entities */
    rmj_asset_id m0_id = rmj_asset_id_from_key("scenes/bot.rmjmesh#mat0");
    rmj_asset_id m1_id = rmj_asset_id_from_key("scenes/bot.rmjmesh#mat1");
    rmj_variant vb = { 0 }, vp1 = { 0 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_entity_get_property(ed, body_u, RMJ_EDITOR_COMP_MESH, "material_id", &vb)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_entity_get_property(ed, body_p1_u, RMJ_EDITOR_COMP_MESH, "material_id", &vp1)));
    ASSERT_TRUE(vb.val.u64 == m0_id.value && vp1.val.u64 == m1_id.value);

    /* Verify asset DB provenance & dependency graph (mesh -> mat) */
    const rmj_asset_db* db = rmj_editor_asset_db(ed);
    ASSERT_TRUE(db != NULL && rmj_asset_db_count(db) == 5U);
    rmj_asset_db_record dbrec;
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_db_get(db, sum.primary_mesh_id, &dbrec)));
    ASSERT_TRUE(dbrec.source_hash != 0ULL && strcmp(dbrec.provenance.origin, glb_file) == 0);
    ASSERT_TRUE(dbrec.dep_count == 1U && dbrec.deps[0].value == m0_id.value);
    rmj_asset_id rdeps[4];
    rmj_u32 rdep_n = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_db_get_dependents(db, m0_id, rdeps, 4U, &rdep_n)));
    ASSERT_TRUE(rdep_n == 1U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_db_get_dependents(db, m1_id, rdeps, 4U, &rdep_n)));
    ASSERT_TRUE(rdep_n == 2U); /* BodyNode_p1 and CapNode both reference MatB */

    /* Verify DDC puts on first import and hits on repeated import */
    rmj_ddc_stats ddc1, ddc2;
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_ddc_stats(ed, &ddc1)));
    ASSERT_TRUE(ddc1.puts == 5ULL);
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_import_glb_scene(ed, glb_file, "scenes/bot.rmjmesh", false, &sum)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_ddc_stats(ed, &ddc2)));
    ASSERT_TRUE(ddc2.hits >= ddc1.hits + 5ULL);

    /* Async glTF import -> PIE blocks commit without destroying slot -> stop PIE -> commit succeeds */
    rmj_asset_import_h ah = RMJ_ASSET_IMPORT_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_import_glb_async(ed, glb_file, "scenes/bot_async.rmjmesh", &ah)));
    ASSERT_TRUE(rmj_editor_new_project(ed, proj_dir, "Blocked") == RMJ_ERR_INVALID_STATE);
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_pie_start(ed)));
    rmj_editor_gltf_import_summary asum;
    ASSERT_TRUE(rmj_editor_import_commit(ed, ah, false, &asum) == RMJ_ERR_INVALID_STATE);
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_pie_stop(ed)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_import_commit(ed, ah, false, &asum)));
    ASSERT_TRUE(asum.meshes_imported == 3U && asum.materials_imported == 2U);
    ASSERT_TRUE(rmj_editor_asset_count(ed) == 10U && rmj_asset_db_count(db) == 10U);
    rmj_asset_import_status ast = RMJ_IMPORT_PENDING;
    ASSERT_TRUE(rmj_editor_import_poll(ed, ah, &ast, NULL) == RMJ_ERR_STALE_HANDLE);

    rmj_asset_import_h dh = RMJ_ASSET_IMPORT_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_import_glb_async(ed, glb_file, "scenes/bot_drop.rmjmesh", &dh)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_import_discard(ed, dh)));
    ASSERT_TRUE(rmj_editor_asset_count(ed) == 10U);

    /* Save & reload preserves all 10 catalog assets, 10 DB records, and 4 scene entities */
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_save_project(ed)));
    rmj_u64 h_mp = rmj_editor_world_hash(ed);
    rmj_editor_destroy(ed);

    rmj_editor* ed2 = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_create(&d, &ed2)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_editor_open_project(ed2, proj_file)));
    ASSERT_TRUE(rmj_editor_asset_count(ed2) == 10U && rmj_editor_entity_count(ed2) == 4U);
    ASSERT_TRUE(rmj_asset_db_count(rmj_editor_asset_db(ed2)) == 10U);
    ASSERT_TRUE(rmj_editor_world_hash(ed2) == h_mp);

    /* Failed open_project with broken parent UUID in scene must preserve live scene */
    char bad_dir[300], bad_proj[360], bad_scene[360];
    snprintf(bad_dir, sizeof(bad_dir), "%s/bad_open", proj_dir);
    snprintf(bad_proj, sizeof(bad_proj), "%s/project.rmjproj", bad_dir);
    snprintf(bad_scene, sizeof(bad_scene), "%s/scenes/main.rmjscene", bad_dir);
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_mkdir_p(bad_dir)));
    char bad_sc_dir[360];
    snprintf(bad_sc_dir, sizeof(bad_sc_dir), "%s/scenes", bad_dir);
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_mkdir_p(bad_sc_dir)));
    rmj_project_desc bp;
    rmj_project_set_defaults(&bp, "BadOpen");
    ASSERT_TRUE(rmj_result_is_ok(rmj_project_save_file(&bp, bad_proj)));
    const char* orphan_sc = "RMJSCENE 1\nENTITY 1 999 \"Orphan\"\n";
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_write_file_atomic(bad_scene, orphan_sc, strlen(orphan_sc))));
    ASSERT_TRUE(!rmj_result_is_ok(rmj_editor_open_project(ed2, bad_proj)));
    ASSERT_TRUE(rmj_editor_entity_count(ed2) == 4U && rmj_editor_world_hash(ed2) == h_mp);

    rmj_editor_destroy(ed2);

    char cmd[384];
    snprintf(cmd, sizeof(cmd), "rm -rf '%s'", proj_dir);
    ASSERT_TRUE(system(cmd) == 0);
    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_log_init()));
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));

    ASSERT_TRUE(test_track1_exit_proof() == 0);
    printf("[PASS] Track 1 Exit Proof + deep-scan regressions: .rmjproj -> .glb -> Undo/Redo -> Save/Reload -> PIE rollback -> deterministic replay -> slot reuse -> EOF/corrupt guards\n");
    ASSERT_TRUE(test_multiprim_editor_scene_import() == 0);
    printf("[PASS] ENG-010 editor multi-primitive glTF scene cook -> hierarchy spawn -> save/reload\n");

    rmj_u64 val_errs = rmj_memory_validation_errors();
    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    ASSERT_TRUE(val_errs == 0U);
    ASSERT_TRUE(leaks == 0U);
    return 0;
}
