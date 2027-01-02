#include "ramanuj/assets/assets.h"
#include "ramanuj/assets/gltf_import.h"
#include "ramanuj/core/log.h"
#include "ramanuj/serialize/codec.h"
#include "ramanuj/serialize/project.h"
#include "ramanuj/serialize/reflect.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

typedef struct sample_comp {
    rmj_f32 speed;
    rmj_u32 count;
    char label[32];
} sample_comp;

static int test_reflection_and_codec(void) {
    rmj_reflect_registry* reg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_create(NULL, 16U, &reg)));

    static const rmj_field_desc fields[] = {
        { .name = "speed", .type = RMJ_FIELD_F32,    .offset = offsetof(sample_comp, speed), .size = sizeof(rmj_f32), .flags = RMJ_FIELD_FLAG_SERIALIZE, .meta = { .clamp_min = 0.0, .clamp_max = 100.0 } },
        { .name = "count", .type = RMJ_FIELD_U32,    .offset = offsetof(sample_comp, count), .size = sizeof(rmj_u32), .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "label", .type = RMJ_FIELD_STRING, .offset = offsetof(sample_comp, label), .size = 32U,             .flags = RMJ_FIELD_FLAG_SERIALIZE }
    };
    rmj_type_desc td = RMJ_DESC_INIT(rmj_type_desc);
    td.name = "sample_comp";
    td.size = sizeof(sample_comp);
    td.fields = fields;
    td.field_count = (rmj_u32)RMJ_ARRAY_COUNT(fields);

    rmj_u64 tid = 0ULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register(reg, &td, &tid)));
    ASSERT_TRUE(rmj_reflect_type_count(reg) == 1U);
    const rmj_type_desc* found = rmj_reflect_find_by_name(reg, "sample_comp");
    ASSERT_TRUE(found != NULL && found->field_count == 3U && strcmp(found->fields[0].name, "speed") == 0);
    ASSERT_TRUE(rmj_reflect_find_by_id(reg, tid) == found);
    /* Duplicate name rejected */
    ASSERT_TRUE(rmj_reflect_register(reg, &td, &tid) == RMJ_ERR_INVALID_ARG);
    /* Oversized type name rejected */
    char too_long[300];
    memset(too_long, 'a', sizeof(too_long) - 1U);
    too_long[sizeof(too_long) - 1U] = '\0';
    rmj_type_desc long_td = RMJ_DESC_INIT(rmj_type_desc);
    long_td.name = too_long;
    long_td.size = sizeof(sample_comp);
    ASSERT_TRUE(rmj_reflect_register(reg, &long_td, &tid) == RMJ_ERR_INVALID_ARG);
    /* Out-of-bounds field offset rejected */
    static const rmj_field_desc bad_fields[] = {
        { .name = "overflow", .type = RMJ_FIELD_U32, .offset = sizeof(sample_comp) - 2U, .size = sizeof(rmj_u32), .flags = RMJ_FIELD_FLAG_SERIALIZE }
    };
    rmj_type_desc bad_td = RMJ_DESC_INIT(rmj_type_desc);
    bad_td.name = "bad_comp";
    bad_td.size = sizeof(sample_comp);
    bad_td.fields = bad_fields;
    bad_td.field_count = 1U;
    ASSERT_TRUE(rmj_reflect_register(reg, &bad_td, &tid) == RMJ_ERR_INVALID_ARG);
    rmj_reflect_destroy(reg);

    /* Versioned CRC32 binary codec roundtrip & corruption rejection */
    rmj_bin_writer w;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_init(&w, NULL, 64U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&w, 0x12345678U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u64(&w, 0xCAFEBABEDEADBEEFULL)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_f32(&w, 3.25f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_str(&w, "ramanuj")));

    rmj_u8* pkg = NULL;
    rmj_usize pkg_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_pack_container(NULL, "RMJT", 2U, w.data, w.size, &pkg, &pkg_sz)));
    rmj_bin_writer_destroy(&w);

    rmj_bin_header hdr;
    rmj_bin_reader rd;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_open_container(pkg, pkg_sz, "RMJT", 1U, 2U, &hdr, &rd)));
    rmj_u32 u32v = 0U;
    rmj_u64 u64v = 0ULL;
    rmj_f32 f32v = 0.0f;
    char str[32];
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_reader_read_u32(&rd, &u32v)) && u32v == 0x12345678U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_reader_read_u64(&rd, &u64v)) && u64v == 0xCAFEBABEDEADBEEFULL);
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_reader_read_f32(&rd, &f32v)) && rmj_approx_eqf(f32v, 3.25f, 1e-6f));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_reader_read_str(&rd, str, sizeof(str))) && strcmp(str, "ramanuj") == 0);

    /* Reject bad magic, unsupported version, truncation & CRC bit-flip */
    ASSERT_TRUE(rmj_bin_open_container(pkg, pkg_sz, "NOPE", 1U, 2U, &hdr, &rd) == RMJ_ERR_CORRUPT_DATA);
    ASSERT_TRUE(rmj_bin_open_container(pkg, pkg_sz, "RMJT", 3U, 4U, &hdr, &rd) == RMJ_ERR_UNSUPPORTED_VERSION);
    ASSERT_TRUE(rmj_bin_open_container(pkg, pkg_sz - 1U, "RMJT", 1U, 2U, &hdr, &rd) == RMJ_ERR_CORRUPT_DATA);
    pkg[pkg_sz - 1U] ^= 0x01U;
    ASSERT_TRUE(rmj_bin_open_container(pkg, pkg_sz, "RMJT", 1U, 2U, &hdr, &rd) == RMJ_ERR_CORRUPT_DATA);

    rmj_free_aligned(NULL, pkg, pkg_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    return 0;
}

static int test_project_format(void) {
    rmj_project_desc p;
    rmj_project_set_defaults(&p, "OpenWorldGame");
    p.fixed_dt = 1.0f / 120.0f;
    char text[1024];
    rmj_usize tlen = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_project_serialize(&p, text, sizeof(text), &tlen)));

    rmj_project_desc loaded;
    ASSERT_TRUE(rmj_result_is_ok(rmj_project_parse(text, tlen, &loaded)));
    ASSERT_TRUE(loaded.format_version == RMJ_PROJECT_FORMAT_VERSION);
    ASSERT_TRUE(strcmp(loaded.project_name, "OpenWorldGame") == 0);
    ASSERT_TRUE(rmj_approx_eqf(loaded.fixed_dt, 1.0f / 120.0f, 1e-5f));

    const char* bad_ver = "format_version = 99\nproject_name = Future\n";
    ASSERT_TRUE(rmj_project_parse(bad_ver, strlen(bad_ver), &loaded) == RMJ_ERR_UNSUPPORTED_VERSION);
    const char* neg_ver = "format_version = -1\nproject_name = Neg\n";
    ASSERT_TRUE(rmj_project_parse(neg_ver, strlen(neg_ver), &loaded) == RMJ_ERR_CORRUPT_DATA);
    const char* nan_dt = "format_version = 1\nfixed_dt = nan\n";
    ASSERT_TRUE(rmj_project_parse(nan_dt, strlen(nan_dt), &loaded) == RMJ_ERR_CORRUPT_DATA);
    const char* inf_dt = "format_version = 1\nfixed_dt = inf\n";
    ASSERT_TRUE(rmj_project_parse(inf_dt, strlen(inf_dt), &loaded) == RMJ_ERR_CORRUPT_DATA);
    const char* malformed = "not_a_key_value_line\n";
    ASSERT_TRUE(rmj_project_parse(malformed, strlen(malformed), &loaded) == RMJ_ERR_CORRUPT_DATA);
    const char* unknown_k = "format_version = 1\nunknown_field = 123\n";
    ASSERT_TRUE(rmj_project_parse(unknown_k, strlen(unknown_k), &loaded) == RMJ_ERR_CORRUPT_DATA);
    const char* dup_k = "format_version = 1\nproject_name = A\nproject_name = B\n";
    ASSERT_TRUE(rmj_project_parse(dup_k, strlen(dup_k), &loaded) == RMJ_ERR_CORRUPT_DATA);
    const char* underflow_dt = "format_version = 1\nfixed_dt = 1e-300\n";
    ASSERT_TRUE(rmj_project_parse(underflow_dt, strlen(underflow_dt), &loaded) == RMJ_ERR_CORRUPT_DATA);
    const char embedded_nul[] = "format_version = 1\0project_name = Evil\n";
    ASSERT_TRUE(rmj_project_parse(embedded_nul, sizeof(embedded_nul) - 1U, &loaded) == RMJ_ERR_CORRUPT_DATA);

    rmj_project_desc nl_proj;
    rmj_project_set_defaults(&nl_proj, "Bad\nName");
    ASSERT_TRUE(rmj_project_serialize(&nl_proj, text, sizeof(text), &tlen) == RMJ_ERR_INVALID_ARG);

    /* Atomic save/overwrite safety: failed save leaves prior valid file untouched */
    const char* tmp_path = "rmj_eng009_atomic_test.rmjproj";
    int rc = 1;
    if (!rmj_result_is_ok(rmj_project_save_file(&p, tmp_path))) goto cleanup;
    if (rmj_project_save_file(&nl_proj, tmp_path) != RMJ_ERR_INVALID_ARG) goto cleanup;
    rmj_project_desc reload;
    if (!rmj_result_is_ok(rmj_project_load_file(tmp_path, &reload))) goto cleanup;
    if (strcmp(reload.project_name, "OpenWorldGame") != 0) goto cleanup;
    /* Directory path rejected cleanly via S_ISREG */
    if (rmj_project_load_file(".", &reload) != RMJ_ERR_IO) goto cleanup;
    /* Corrupt/truncated file rejected */
    FILE* cf = fopen(tmp_path, "wb");
    if (!cf) goto cleanup;
    fputs("format_version = 1\nfixed_dt = NaN\n", cf);
    fclose(cf);
    if (rmj_project_load_file(tmp_path, &reload) != RMJ_ERR_CORRUPT_DATA) goto cleanup;
    rc = 0;
cleanup:
    (void)remove(tmp_path);
    ASSERT_TRUE(rc == 0);
    return 0;
}

static void free_mesh_payload_cb(void* payload, const rmj_allocator* alloc) {
    rmj_mesh_payload* m = (rmj_mesh_payload*)payload;
    rmj_mesh_payload_destroy(m, alloc);
    rmj_free_aligned(alloc, m, sizeof(rmj_mesh_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
}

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

static int test_asset_manager_cook_and_glb_import(void) {
    /* Synthesize a spec-compliant GLB v2 triangle with POSITION, NORMAL, TANGENT, UV0, UV1, U16 JOINTS_0 (>255), U16 indices & PBR material */
    const char* json =
        "{"
        "\"asset\":{\"version\":\"2.0\"},"
        "\"bufferViews\":["
        "{\"buffer\":0,\"byteOffset\":0,\"byteLength\":36},"
        "{\"buffer\":0,\"byteOffset\":36,\"byteLength\":36},"
        "{\"buffer\":0,\"byteOffset\":72,\"byteLength\":24},"
        "{\"buffer\":0,\"byteOffset\":96,\"byteLength\":6},"
        "{\"buffer\":0,\"byteOffset\":104,\"byteLength\":48},"
        "{\"buffer\":0,\"byteOffset\":152,\"byteLength\":24},"
        "{\"buffer\":0,\"byteOffset\":176,\"byteLength\":24}"
        "],"
        "\"accessors\":["
        "{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"},"
        "{\"bufferView\":1,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"},"
        "{\"bufferView\":2,\"componentType\":5126,\"count\":3,\"type\":\"VEC2\"},"
        "{\"bufferView\":3,\"componentType\":5123,\"count\":3,\"type\":\"SCALAR\"},"
        "{\"bufferView\":4,\"componentType\":5126,\"count\":3,\"type\":\"VEC4\"},"
        "{\"bufferView\":5,\"componentType\":5126,\"count\":3,\"type\":\"VEC2\"},"
        "{\"bufferView\":6,\"componentType\":5123,\"count\":3,\"type\":\"VEC4\"}"
        "],"
        "\"materials\":[{\"pbrMetallicRoughness\":{\"baseColorFactor\":[0.8,0.2,0.1,1.0],\"metallicFactor\":0.7,\"roughnessFactor\":0.3}}],"
        "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0,\"NORMAL\":1,\"TEXCOORD_0\":2,\"TANGENT\":4,\"TEXCOORD_1\":5,\"JOINTS_0\":6},\"indices\":3,\"material\":0}]}]"
        "}";
    rmj_usize jlen = strlen(json);
    rmj_usize jpad = RMJ_ALIGN_UP(jlen, 4U);
    rmj_u8 bin[200];
    memset(bin, 0, sizeof(bin));
    /* Positions (36B) */
    write_f32_le(bin + 0,  -1.0f); write_f32_le(bin + 4,  0.0f); write_f32_le(bin + 8,  0.0f);
    write_f32_le(bin + 12,  1.0f); write_f32_le(bin + 16, 0.0f); write_f32_le(bin + 20, 0.0f);
    write_f32_le(bin + 24,  0.0f); write_f32_le(bin + 28, 2.0f); write_f32_le(bin + 32, 0.0f);
    /* Normals (36B) */
    for (int i = 0; i < 3; ++i) {
        write_f32_le(bin + 36 + (rmj_usize)i * 12U, 0.0f);
        write_f32_le(bin + 40 + (rmj_usize)i * 12U, 0.0f);
        write_f32_le(bin + 44 + (rmj_usize)i * 12U, 1.0f);
    }
    /* UVs (24B) */
    write_f32_le(bin + 72, 0.0f); write_f32_le(bin + 76, 0.0f);
    write_f32_le(bin + 80, 1.0f); write_f32_le(bin + 84, 0.0f);
    write_f32_le(bin + 88, 0.5f); write_f32_le(bin + 92, 1.0f);
    /* U16 indices (6B + 2B pad) */
    bin[96] = 0U; bin[97] = 0U;
    bin[98] = 1U; bin[99] = 0U;
    bin[100] = 2U; bin[101] = 0U;
    /* Tangents (48B) */
    for (int i = 0; i < 3; ++i) {
        write_f32_le(bin + 104 + (rmj_usize)i * 16U, 0.0f);
        write_f32_le(bin + 108 + (rmj_usize)i * 16U, 1.0f);
        write_f32_le(bin + 112 + (rmj_usize)i * 16U, 0.0f);
        write_f32_le(bin + 116 + (rmj_usize)i * 16U, -1.0f);
    }
    /* UV1 (24B) */
    write_f32_le(bin + 152, 0.25f); write_f32_le(bin + 156, 0.75f);
    write_f32_le(bin + 160, 0.50f); write_f32_le(bin + 164, 0.25f);
    write_f32_le(bin + 168, 0.75f); write_f32_le(bin + 172, 0.50f);
    /* U16 JOINTS_0 (24B): joint 1024 = 0x0400 tests >255 bone support */
    bin[176] = 0x00U; bin[177] = 0x04U; /* v0.joints[0] = 1024 */
    bin[178] = 0x07U; bin[179] = 0x00U; /* v0.joints[1] = 7 */

    rmj_usize total = 12U + 8U + jpad + 8U + sizeof(bin);
    rmj_u8 glb[2048];
    ASSERT_TRUE(total <= sizeof(glb));
    memset(glb, 0, total);
    write_u32_le(glb + 0, 0x46546C67U); /* magic */
    write_u32_le(glb + 4, 2U);          /* version */
    write_u32_le(glb + 8, (rmj_u32)total);
    write_u32_le(glb + 12, (rmj_u32)jpad);
    write_u32_le(glb + 16, 0x4E4F534AU); /* JSON */
    memcpy(glb + 20, json, jlen);
    for (rmj_usize i = jlen; i < jpad; ++i) glb[20 + i] = ' ';
    rmj_usize boff = 20U + jpad;
    write_u32_le(glb + boff, (rmj_u32)sizeof(bin));
    write_u32_le(glb + boff + 4, 0x004E4942U); /* BIN */
    memcpy(glb + boff + 8, bin, sizeof(bin));

    rmj_gltf_import_result imp;
    ASSERT_TRUE(rmj_result_is_ok(rmj_gltf_import_glb_memory(glb, total, NULL, &imp)));
    ASSERT_TRUE(imp.mesh.vertex_count == 3U && imp.mesh.index_count == 3U);
    ASSERT_TRUE(imp.has_material && rmj_approx_eqf(imp.material.metallic, 0.7f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(imp.mesh.vertices[2].pos.y, 2.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(imp.mesh.vertices[0].tangent.y, 1.0f, 1e-5f) &&
                rmj_approx_eqf(imp.mesh.vertices[0].tangent.w, -1.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(imp.mesh.vertices[0].uv1.x, 0.25f, 1e-5f) &&
                rmj_approx_eqf(imp.mesh.vertices[0].uv1.y, 0.75f, 1e-5f));
    ASSERT_TRUE(imp.mesh.vertices[0].joints[0] == 1024U && imp.mesh.vertices[0].joints[1] == 7U);
    ASSERT_TRUE(rmj_approx_eqf(imp.mesh.bounds.max.y, 2.0f, 1e-5f));

    /* Reject truncated GLB safely */
    rmj_gltf_import_result bad_imp;
    ASSERT_TRUE(rmj_gltf_import_glb_memory(glb, total - 10U, NULL, &bad_imp) == RMJ_ERR_CORRUPT_DATA);

    /* Reject cooking mesh with out-of-bounds index */
    rmj_mesh_payload bad_mesh = imp.mesh;
    rmj_u32 saved_idx = bad_mesh.indices[0];
    bad_mesh.indices[0] = 99U;
    rmj_u8* dummy_buf = NULL;
    rmj_usize dummy_sz = 0U;
    ASSERT_TRUE(rmj_mesh_cook_binary(&bad_mesh, NULL, &dummy_buf, &dummy_sz) == RMJ_ERR_INVALID_ARG);
    bad_mesh.indices[0] = saved_idx;

    /* Cook imported mesh -> .rmjmesh v2 -> reload */
    rmj_u8* cooked = NULL;
    rmj_usize cooked_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_mesh_cook_binary(&imp.mesh, NULL, &cooked, &cooked_sz)));
    rmj_gltf_import_result_destroy(&imp, NULL);

    /* Reject trailing payload byte inside valid CRC container */
    rmj_u8* padded_payload = (rmj_u8*)rmj_alloc_aligned(NULL, cooked_sz, 16U, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    ASSERT_TRUE(padded_payload != NULL);
    rmj_usize orig_pl_sz = cooked_sz - RMJ_BIN_HEADER_SIZE;
    memcpy(padded_payload, cooked + RMJ_BIN_HEADER_SIZE, orig_pl_sz);
    padded_payload[orig_pl_sz] = 0xAAU;
    rmj_u8* trailing_pkg = NULL;
    rmj_usize trailing_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_pack_container(
        NULL, RMJ_COOKED_MESH_MAGIC, RMJ_COOKED_MESH_VERSION,
        padded_payload, orig_pl_sz + 1U, &trailing_pkg, &trailing_sz)));
    rmj_mesh_payload trailing_mesh;
    ASSERT_TRUE(rmj_mesh_load_cooked_binary(trailing_pkg, trailing_sz, NULL, &trailing_mesh) == RMJ_ERR_CORRUPT_DATA);
    rmj_free_aligned(NULL, trailing_pkg, trailing_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    rmj_free_aligned(NULL, padded_payload, cooked_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);

    rmj_mesh_payload* loaded = (rmj_mesh_payload*)rmj_alloc_aligned(
        NULL, sizeof(rmj_mesh_payload), _Alignof(rmj_mesh_payload),
        RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS
    );
    ASSERT_TRUE(loaded != NULL);
    ASSERT_TRUE(rmj_result_is_ok(rmj_mesh_load_cooked_binary(cooked, cooked_sz, NULL, loaded)));
    rmj_free_aligned(NULL, cooked, cooked_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    ASSERT_TRUE(loaded->vertex_count == 3U && loaded->index_count == 3U);
    ASSERT_TRUE(rmj_approx_eqf(loaded->vertices[2].pos.y, 2.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(loaded->vertices[0].tangent.y, 1.0f, 1e-5f) &&
                rmj_approx_eqf(loaded->vertices[0].tangent.w, -1.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(loaded->vertices[0].uv1.x, 0.25f, 1e-5f));
    ASSERT_TRUE(loaded->vertices[0].joints[0] == 1024U && loaded->vertices[0].joints[1] == 7U);

    /* Craft legacy .rmjmesh v1 (68B/vertex, u8 joints) and verify automatic migration to v2 */
    rmj_bin_writer v1w;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_init(&v1w, NULL, 128U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&v1w, 1U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&v1w, 0U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u64(&v1w, 99ULL)));
    for (int i = 0; i < 6; ++i) ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_f32(&v1w, 0.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_f32(&v1w, 1.0f))); /* pos.x */
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_f32(&v1w, 2.0f))); /* pos.y */
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_f32(&v1w, 3.0f))); /* pos.z */
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_f32(&v1w, 0.0f))); /* n.x */
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_f32(&v1w, 1.0f))); /* n.y */
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_f32(&v1w, 0.0f))); /* n.z */
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_f32(&v1w, 0.4f))); /* uv.x */
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_f32(&v1w, 0.6f))); /* uv.y */
    for (int i = 0; i < 4; ++i) ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_f32(&v1w, 1.0f))); /* color */
    rmj_u8 j8[4] = { 12U, 200U, 3U, 0U };
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_bytes(&v1w, j8, 4U)));
    for (int i = 0; i < 4; ++i) ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_f32(&v1w, 0.25f))); /* weights */
    rmj_u8* v1_pkg = NULL; rmj_usize v1_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_pack_container(NULL, RMJ_COOKED_MESH_MAGIC, 1U, v1w.data, v1w.size, &v1_pkg, &v1_sz)));
    rmj_bin_writer_destroy(&v1w);
    rmj_mesh_payload v1_migrated;
    ASSERT_TRUE(rmj_result_is_ok(rmj_mesh_load_cooked_binary(v1_pkg, v1_sz, NULL, &v1_migrated)));
    rmj_free_aligned(NULL, v1_pkg, v1_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    ASSERT_TRUE(v1_migrated.vertex_count == 1U && v1_migrated.material_id.value == 99ULL);
    ASSERT_TRUE(rmj_approx_eqf(v1_migrated.vertices[0].tangent.x, 1.0f, 1e-5f) &&
                rmj_approx_eqf(v1_migrated.vertices[0].tangent.w, 1.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(v1_migrated.vertices[0].uv1.x, 0.0f, 1e-5f));
    ASSERT_TRUE(v1_migrated.vertices[0].joints[0] == 12U && v1_migrated.vertices[0].joints[1] == 200U);
    rmj_mesh_payload_destroy(&v1_migrated, NULL);

    /* Asset manager register, dependency, refcount unload guard & stale handle validation */
    rmj_asset_manager* mgr = NULL;
    rmj_asset_manager_desc md = RMJ_DESC_INIT(rmj_asset_manager_desc);
    md.max_assets = 32U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_manager_create(&md, &mgr)));

    rmj_asset_id mesh_id = rmj_asset_id_from_key("meshes/tri.rmjmesh");
    rmj_asset_id mat_id  = rmj_asset_id_from_key("materials/red_metal.rmjmat");
    rmj_asset_h mh;
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_register(mgr, mesh_id, RMJ_ASSET_MESH, "tri", &mh)));
    rmj_asset_h found_mh = rmj_asset_find_by_id(mgr, mesh_id);
    ASSERT_TRUE(found_mh.handle.index == mh.handle.index && found_mh.handle.generation == mh.handle.generation);
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_add_dependency(mgr, mh, mat_id)));
    ASSERT_TRUE(rmj_asset_get_dep_count(mgr, mh) == 1U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_set_payload(mgr, mh, loaded, free_mesh_payload_cb)));
    ASSERT_TRUE(rmj_asset_get_state(mgr, mh) == RMJ_ASSET_STATE_READY);

    /* Refcount prevents premature unload AND prevents set_payload UAF */
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_acquire(mgr, mh)));
    ASSERT_TRUE(rmj_asset_unload(mgr, mh) == RMJ_ERR_INVALID_STATE);
    ASSERT_TRUE(rmj_asset_set_payload(mgr, mh, NULL, NULL) == RMJ_ERR_INVALID_STATE);
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_release(mgr, mh)));

    /* Reverse dependency guard & cycle rejection */
    rmj_asset_h mat_h;
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_register(mgr, mat_id, RMJ_ASSET_MATERIAL, "red_metal", &mat_h)));
    ASSERT_TRUE(rmj_asset_add_dependency(mgr, mat_h, mesh_id) == RMJ_ERR_INVALID_ARG); /* cycle mat->mesh->mat */
    ASSERT_TRUE(rmj_asset_add_dependency(mgr, mh, mesh_id) == RMJ_ERR_INVALID_ARG);    /* self cycle */
    ASSERT_TRUE(rmj_asset_unload(mgr, mat_h) == RMJ_ERR_INVALID_STATE);                /* mesh depends on mat */

    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_unload(mgr, mh)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_asset_unload(mgr, mat_h)));

    /* Unloaded handle is now permanently stale and ID lookup misses */
    ASSERT_TRUE(rmj_asset_validate(mgr, mh) == RMJ_ERR_STALE_HANDLE);
    ASSERT_TRUE(rmj_asset_get_payload(mgr, mh) == NULL);
    ASSERT_TRUE(!rmj_handle_is_valid(rmj_asset_find_by_id(mgr, mesh_id).handle));

    /* Pre-alloc DoS check: crafted .rmjmesh claiming 1,000,000 verts with 0 payload bytes */
    rmj_bin_writer dos_w;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_init(&dos_w, NULL, 16U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&dos_w, 1000000U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&dos_w, 0U)));
    rmj_u8* dos_pkg = NULL; rmj_usize dos_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_pack_container(
        NULL, RMJ_COOKED_MESH_MAGIC, RMJ_COOKED_MESH_VERSION, dos_w.data, dos_w.size, &dos_pkg, &dos_sz)));
    rmj_mesh_payload dos_mesh;
    ASSERT_TRUE(rmj_mesh_load_cooked_binary(dos_pkg, dos_sz, NULL, &dos_mesh) == RMJ_ERR_CORRUPT_DATA);
    rmj_free_aligned(NULL, dos_pkg, dos_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    rmj_bin_writer_destroy(&dos_w);

    rmj_asset_manager_destroy(mgr);
    return 0;
}

static int test_texture_cook_and_gltf_png_import(void) {
    /* 1. .rmjtex v1 cook/load round-trip + invalid/trailing rejection */
    rmj_u8 px[16] = {
        255U, 0U,   0U,   255U,   0U, 255U, 0U,   255U,
        0U,   0U,   255U, 255U, 255U, 255U, 255U, 255U
    };
    rmj_texture_payload src = { px, 2U, 2U, true };
    rmj_u8* cooked = NULL;
    rmj_usize cooked_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_texture_cook_binary(&src, NULL, &cooked, &cooked_sz)));

    rmj_texture_payload dst;
    ASSERT_TRUE(rmj_result_is_ok(rmj_texture_load_cooked_binary(cooked, cooked_sz, NULL, &dst)));
    ASSERT_TRUE(dst.width == 2U && dst.height == 2U && dst.is_srgb && memcmp(dst.pixels, px, sizeof(px)) == 0);
    rmj_texture_payload_destroy(&dst, NULL);

    /* Reject trailing byte inside valid CRC container */
    rmj_usize pl_sz = cooked_sz - RMJ_BIN_HEADER_SIZE;
    rmj_u8* pad = (rmj_u8*)rmj_alloc_aligned(NULL, pl_sz + 1U, 16U, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    ASSERT_TRUE(pad != NULL);
    memcpy(pad, cooked + RMJ_BIN_HEADER_SIZE, pl_sz);
    pad[pl_sz] = 0x5AU;
    rmj_u8* bad_pkg = NULL;
    rmj_usize bad_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_pack_container(NULL, RMJ_COOKED_TEX_MAGIC, RMJ_COOKED_TEX_VERSION,
                                                        pad, pl_sz + 1U, &bad_pkg, &bad_sz)));
    ASSERT_TRUE(rmj_texture_load_cooked_binary(bad_pkg, bad_sz, NULL, &dst) == RMJ_ERR_CORRUPT_DATA);
    rmj_free_aligned(NULL, bad_pkg, bad_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    rmj_free_aligned(NULL, pad, pl_sz + 1U, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    rmj_free_aligned(NULL, cooked, cooked_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);

    rmj_texture_payload zero_t = { px, 0U, 2U, false };
    ASSERT_TRUE(rmj_texture_cook_binary(&zero_t, NULL, &cooked, &cooked_sz) == RMJ_ERR_INVALID_ARG);

    /* 2. Real embedded 2x2 RGBA PNG inside a glTF 2.0 GLB */
    static const rmj_u8 png2x2[75] = {
        0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a, 0x00, 0x00, 0x00, 0x0d,
        0x49, 0x48, 0x44, 0x52, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x02,
        0x08, 0x06, 0x00, 0x00, 0x00, 0x72, 0xb6, 0x0d, 0x24, 0x00, 0x00, 0x00,
        0x12, 0x49, 0x44, 0x41, 0x54, 0x78, 0x9c, 0x63, 0xf8, 0xcf, 0xc0, 0xf0,
        0x1f, 0x0c, 0x81, 0x34, 0x18, 0x00, 0x00, 0x49, 0xc8, 0x09, 0xf7, 0xf9,
        0xab, 0xb6, 0x0d, 0x00, 0x00, 0x00, 0x00, 0x49, 0x45, 0x4e, 0x44, 0xae,
        0x42, 0x60, 0x82
    };
    const rmj_f32 pos[9] = { 0, 0, 0,  1, 0, 0,  0, 1, 0 };
    const rmj_u16 idx[3] = { 0U, 1U, 2U };
    rmj_u8 bin[120];
    memset(bin, 0, sizeof(bin));
    memcpy(bin + 0U, pos, sizeof(pos));
    memcpy(bin + 36U, idx, sizeof(idx));
    memcpy(bin + 44U, png2x2, sizeof(png2x2));

    const char* json =
        "{\"asset\":{\"version\":\"2.0\"},"
        "\"buffers\":[{\"byteLength\":120}],"
        "\"bufferViews\":["
        "{\"buffer\":0,\"byteOffset\":0,\"byteLength\":36},"
        "{\"buffer\":0,\"byteOffset\":36,\"byteLength\":6},"
        "{\"buffer\":0,\"byteOffset\":44,\"byteLength\":75}],"
        "\"accessors\":["
        "{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"},"
        "{\"bufferView\":1,\"componentType\":5123,\"count\":3,\"type\":\"SCALAR\"}],"
        "\"images\":[{\"bufferView\":2,\"mimeType\":\"image/png\"}],"
        "\"textures\":[{\"source\":0}],"
        "\"materials\":[{\"pbrMetallicRoughness\":{\"baseColorTexture\":{\"index\":0},\"metallicRoughnessTexture\":{\"index\":0}},\"normalTexture\":{\"index\":0,\"scale\":0.75},\"emissiveTexture\":{\"index\":0}}],"
        "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"indices\":1,\"material\":0}]}]}";

    rmj_usize jlen = strlen(json);
    rmj_usize jpad = (jlen + 3U) & ~3U;
    rmj_usize total = 12U + 8U + jpad + 8U + sizeof(bin);
    rmj_u8 glb[1024];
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

    rmj_gltf_import_result imp;
    ASSERT_TRUE(rmj_result_is_ok(rmj_gltf_import_glb_memory(glb, total, NULL, &imp)));
    ASSERT_TRUE(imp.has_material && rmj_approx_eqf(imp.material.normal_scale, 0.75f, 1e-5f));
#ifdef RMJ_HAVE_LIBPNG
    ASSERT_TRUE(imp.has_albedo_tex && imp.albedo_tex.width == 2U && imp.albedo_tex.height == 2U && imp.albedo_tex.is_srgb);
    ASSERT_TRUE(memcmp(imp.albedo_tex.pixels, px, sizeof(px)) == 0);
    ASSERT_TRUE(imp.has_normal_tex && !imp.normal_tex.is_srgb);
    ASSERT_TRUE(imp.has_mr_tex && !imp.mr_tex.is_srgb);
    ASSERT_TRUE(imp.has_emissive_tex && imp.emissive_tex.is_srgb);
#endif
    rmj_gltf_import_result_destroy(&imp, NULL);
    return 0;
}

static int test_multiprim_gltf_scene(void) {
    /* Binary buffer: 3 triangle vertices (36B) + 3 u16 indices (6B) + 2B pad = 44B */
    rmj_u8 bin[44];
    memset(bin, 0, sizeof(bin));
    const rmj_f32 pos[9] = {
        0.0f, 0.0f, 0.0f,
        1.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f
    };
    memcpy(bin, pos, sizeof(pos));
    const rmj_u16 idx[3] = { 0U, 1U, 2U };
    memcpy(bin + 36U, idx, sizeof(idx));

    const char* json =
        "{\"asset\":{\"version\":\"2.0\"},"
        "\"scene\":0,\"scenes\":[{\"nodes\":[0]}],"
        "\"bufferViews\":["
        "{\"buffer\":0,\"byteOffset\":0,\"byteLength\":36},"
        "{\"buffer\":0,\"byteOffset\":36,\"byteLength\":6}"
        "],"
        "\"accessors\":["
        "{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"},"
        "{\"bufferView\":1,\"componentType\":5123,\"count\":3,\"type\":\"SCALAR\"}"
        "],"
        "\"materials\":["
        "{\"name\":\"RedMat\",\"pbrMetallicRoughness\":{\"baseColorFactor\":[1,0,0,1],\"metallicFactor\":0.1,\"roughnessFactor\":0.8}},"
        "{\"name\":\"BlueMat\",\"pbrMetallicRoughness\":{\"baseColorFactor\":[0,0,1,1],\"metallicFactor\":0.9,\"roughnessFactor\":0.2}}"
        "],"
        "\"meshes\":["
        "{\"name\":\"Body\",\"primitives\":["
        "{\"attributes\":{\"POSITION\":0},\"indices\":1,\"material\":0},"
        "{\"attributes\":{\"POSITION\":0},\"indices\":1,\"material\":1}"
        "]},"
        "{\"name\":\"Hat\",\"primitives\":["
        "{\"attributes\":{\"POSITION\":0},\"indices\":1,\"material\":1}"
        "]}"
        "],"
        "\"nodes\":["
        "{\"name\":\"Root\",\"translation\":[10,0,0],\"children\":[1]},"
        "{\"name\":\"BodyNode\",\"translation\":[0,2,0],\"mesh\":0,\"children\":[2]},"
        "{\"name\":\"HatNode\",\"translation\":[0,1,0],\"scale\":[2,2,2],\"mesh\":1}"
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

    rmj_gltf_import_result imp;
    ASSERT_TRUE(rmj_result_is_ok(rmj_gltf_import_glb_memory(glb, total, NULL, &imp)));
    ASSERT_TRUE(imp.mesh_count == 2U && strcmp(imp.meshes[0].name, "Body") == 0 && strcmp(imp.meshes[1].name, "Hat") == 0);
    ASSERT_TRUE(imp.meshes[0].primitive_count == 2U && imp.meshes[1].primitive_count == 1U);
    ASSERT_TRUE(imp.meshes[0].primitives[0].material_index == 0);
    ASSERT_TRUE(imp.meshes[0].primitives[1].material_index == 1);
    ASSERT_TRUE(imp.meshes[1].primitives[0].material_index == 1);
    ASSERT_TRUE(imp.material_count == 2U);
    ASSERT_TRUE(strcmp(imp.materials[0].name, "RedMat") == 0 && strcmp(imp.materials[1].name, "BlueMat") == 0);
    ASSERT_TRUE(rmj_approx_eqf(imp.materials[0].material.base_color.x, 1.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(imp.materials[1].material.base_color.z, 1.0f, 1e-5f));
    /* Legacy single-primitive alias matches meshes[0].primitives[0] & material 0 */
    ASSERT_TRUE(imp.has_mesh && imp.mesh.vertex_count == 3U && imp.has_material &&
                rmj_approx_eqf(imp.material.base_color.x, 1.0f, 1e-5f));
    /* Scene roots & node hierarchy world transforms */
    ASSERT_TRUE(imp.scene_root_count == 1U && imp.scene_root_nodes[0] == 0);
    ASSERT_TRUE(imp.node_count == 3U);
    ASSERT_TRUE(imp.nodes[0].parent_index == -1 && imp.nodes[0].mesh_index == -1);
    ASSERT_TRUE(imp.nodes[1].parent_index == 0 && imp.nodes[1].mesh_index == 0);
    ASSERT_TRUE(imp.nodes[2].parent_index == 1 && imp.nodes[2].mesh_index == 1);
    ASSERT_TRUE(rmj_approx_eqf(imp.nodes[1].world_matrix.m[12], 10.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(imp.nodes[1].world_matrix.m[13], 2.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(imp.nodes[2].world_matrix.m[12], 10.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(imp.nodes[2].world_matrix.m[13], 3.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(imp.nodes[2].world_matrix.m[0], 2.0f, 1e-5f));
    rmj_gltf_import_result_destroy(&imp, NULL);

    /* Reject out-of-range node.mesh reference */
    const char* bad_node_json =
        "{\"asset\":{\"version\":\"2.0\"},"
        "\"bufferViews\":[{\"buffer\":0,\"byteOffset\":0,\"byteLength\":36}],"
        "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}],"
        "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0}}]}],"
        "\"nodes\":[{\"mesh\":5}]}";
    rmj_usize bjlen = strlen(bad_node_json);
    rmj_usize bjpad = (bjlen + 3U) & ~3U;
    rmj_usize btotal = 12U + 8U + bjpad + 8U + sizeof(bin);
    ASSERT_TRUE(btotal <= sizeof(glb));
    memset(glb, 0, btotal);
    write_u32_le(glb + 0, 0x46546C67U);
    write_u32_le(glb + 4, 2U);
    write_u32_le(glb + 8, (rmj_u32)btotal);
    write_u32_le(glb + 12, (rmj_u32)bjpad);
    write_u32_le(glb + 16, 0x4E4F534AU);
    memcpy(glb + 20, bad_node_json, bjlen);
    for (rmj_usize i = bjlen; i < bjpad; ++i) glb[20 + i] = ' ';
    boff = 20U + bjpad;
    write_u32_le(glb + boff, (rmj_u32)sizeof(bin));
    write_u32_le(glb + boff + 4, 0x004E4942U);
    memcpy(glb + boff + 8, bin, sizeof(bin));
    ASSERT_TRUE(rmj_gltf_import_glb_memory(glb, btotal, NULL, &imp) == RMJ_ERR_CORRUPT_DATA);

    /* Reject out-of-range primitive.material reference */
    const char* bad_mat_json =
        "{\"asset\":{\"version\":\"2.0\"},"
        "\"bufferViews\":[{\"buffer\":0,\"byteOffset\":0,\"byteLength\":36}],"
        "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}],"
        "\"materials\":[{\"name\":\"Only\"}],"
        "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":3}]}]}";
    bjlen = strlen(bad_mat_json);
    bjpad = (bjlen + 3U) & ~3U;
    btotal = 12U + 8U + bjpad + 8U + sizeof(bin);
    ASSERT_TRUE(btotal <= sizeof(glb));
    memset(glb, 0, btotal);
    write_u32_le(glb + 0, 0x46546C67U);
    write_u32_le(glb + 4, 2U);
    write_u32_le(glb + 8, (rmj_u32)btotal);
    write_u32_le(glb + 12, (rmj_u32)bjpad);
    write_u32_le(glb + 16, 0x4E4F534AU);
    memcpy(glb + 20, bad_mat_json, bjlen);
    for (rmj_usize i = bjlen; i < bjpad; ++i) glb[20 + i] = ' ';
    boff = 20U + bjpad;
    write_u32_le(glb + boff, (rmj_u32)sizeof(bin));
    write_u32_le(glb + boff + 4, 0x004E4942U);
    memcpy(glb + boff + 8, bin, sizeof(bin));
    ASSERT_TRUE(rmj_gltf_import_glb_memory(glb, btotal, NULL, &imp) == RMJ_ERR_CORRUPT_DATA);

    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_log_init()));
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));

    ASSERT_TRUE(test_reflection_and_codec() == 0);
    printf("[PASS] reflection registry & CRC32 versioned binary codec\n");

    ASSERT_TRUE(test_project_format() == 0);
    printf("[PASS] .rmjproj metadata round-trip & malformed rejection\n");

    ASSERT_TRUE(test_asset_manager_cook_and_glb_import() == 0);
    printf("[PASS] GLB import, cooked .rmjmesh v2 (+ v1 migration), asset manager & stale handles\n");

    ASSERT_TRUE(test_texture_cook_and_gltf_png_import() == 0);
    printf("[PASS] .rmjtex v1 cook/load & embedded glTF PNG PBR texture decoding\n");

    ASSERT_TRUE(test_multiprim_gltf_scene() == 0);
    printf("[PASS] ENG-010 multi-primitive glTF scene (meshes, materials, node world hierarchy, roots)\n");

    ASSERT_TRUE(rmj_crc32("123456789", 9U) == 0xCBF43926U);
    ASSERT_TRUE(rmj_crc32("", 0U) == 0x00000000U);
    const char* msg = "Ramanuj Slicing-by-8 IEEE 802.3 CRC32 verification buffer!";
    rmj_usize mlen = strlen(msg);
    rmj_u32 c_s8 = rmj_crc32(msg, mlen);
    /* Independent bitwise IEEE 802.3 reference check */
    rmj_u32 c_ref = 0xFFFFFFFFU;
    for (rmj_usize i = 0U; i < mlen; ++i) {
        c_ref ^= (rmj_u32)(unsigned char)msg[i];
        for (int b = 0; b < 8; ++b) c_ref = (c_ref & 1U) ? ((c_ref >> 1U) ^ 0xEDB88320U) : (c_ref >> 1U);
    }
    ASSERT_TRUE(c_s8 == ~c_ref);
    printf("[PASS] Slicing-by-8 CRC-32 IEEE 802.3 golden vectors\n");

    /* Phase A PA-019: reject morph target vertex_count mismatch and NaN deltas during cook */
    {
        rmj_vertex mv[3];
        memset(mv, 0, sizeof(mv));
        mv[0].pos = rmj_v3(0, 0, 0); mv[0].normal = rmj_v3(0, 1, 0); mv[0].tangent = rmj_v4(1, 0, 0, 1); mv[0].color = rmj_v4(1, 1, 1, 1);
        mv[1].pos = rmj_v3(1, 0, 0); mv[1].normal = rmj_v3(0, 1, 0); mv[1].tangent = rmj_v4(1, 0, 0, 1); mv[1].color = rmj_v4(1, 1, 1, 1);
        mv[2].pos = rmj_v3(0, 1, 0); mv[2].normal = rmj_v3(0, 1, 0); mv[2].tangent = rmj_v4(1, 0, 0, 1); mv[2].color = rmj_v4(1, 1, 1, 1);
        rmj_u32 mi[3] = { 0U, 1U, 2U };
        rmj_vec3 dp[3] = { rmj_v3(0, 0, 0), rmj_v3(NAN, 0, 0), rmj_v3(0, 0, 0) };
        rmj_morph_target_payload mt = { 0 };
        mt.vertex_count = 2U; /* mismatch */
        mt.delta_pos = dp;
        rmj_mesh_payload mp = { 0 };
        mp.vertices = mv; mp.vertex_count = 3U; mp.indices = mi; mp.index_count = 3U;
        mp.morph_targets = &mt; mp.morph_target_count = 1U;
        rmj_u8* outb = NULL; rmj_usize outsz = 0U;
        ASSERT_TRUE(rmj_mesh_cook_binary(&mp, NULL, &outb, &outsz) == RMJ_ERR_INVALID_ARG);
        mt.vertex_count = 3U;
        ASSERT_TRUE(rmj_mesh_cook_binary(&mp, NULL, &outb, &outsz) == RMJ_ERR_INVALID_ARG);
        printf("[PASS] PA-019 morph cook validation (vertex_count mismatch & NaN deltas)\n");
    }

    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    ASSERT_TRUE(leaks == 0U);
    printf("All serialize & assets tests passed!\n");
    return 0;
}
