#include "ramanuj/editor/editor.h"
#include "ramanuj/assets/gltf_import.h"
#include "ramanuj/assets/texture_ktx2.h"
#include "ramanuj/core/log.h"
#include "ramanuj/core/platform.h"

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define RMJ_ED_MAX_ENTITIES      1024U
#define RMJ_ED_MAX_ASSETS        512U
#define RMJ_ED_SCENE_MAX_BYTES   (16U * 1024U * 1024U)
#define RMJ_ED_CAT_MAX_BYTES     (4U * 1024U * 1024U)
#define RMJ_ED_COOKED_MAX_BYTES  (128U * 1024U * 1024U)
#define RMJ_ED_TX_TEXT_INIT      512U
#define RMJ_ED_DDC_MAX_BYTES     (128ULL * 1024ULL * 1024ULL)
#define RMJ_ED_MAX_ASYNC_IMPORTS 16U

typedef struct ed_async_imp_slot {
    bool                   active;
    bool                   has_staged;
    rmj_asset_import_h     handle;
    char                   glb_path[RMJ_EDITOR_PATH_CAP];
    char                   logical_key[RMJ_ASSET_NAME_CAP];
    rmj_u64                source_hash;
    rmj_gltf_import_result staged;
} ed_async_imp_slot;

typedef struct rmj_ed_ent_rec {
    rmj_entity_uuid uuid;
    rmj_entity      entity;
    rmj_entity_uuid parent_uuid;
    char            name[RMJ_EDITOR_NAME_CAP];
    bool            active;
} rmj_ed_ent_rec;

typedef struct rmj_ed_tx {
    char       label[64];
    char*      before_scene;
    rmj_usize  before_len;
    char*      after_scene;
    rmj_usize  after_len;
} rmj_ed_tx;

struct rmj_editor {
    const rmj_allocator*    alloc;
    rmj_runtime*            rt;
    rmj_reflect_registry*   reflect;
    rmj_asset_manager*      assets;
    rmj_asset_db*           asset_db;
    rmj_ddc*                ddc;
    rmj_asset_import_queue* import_queue;
    ed_async_imp_slot       async_imps[RMJ_ED_MAX_ASYNC_IMPORTS];

    rmj_type_id tid_transform;
    rmj_type_id tid_mesh;
    rmj_type_id tid_body;
    rmj_type_id tid_body_type_enum;
    rmj_type_id tid_shape_enum;

    rmj_comp_id cid_transform;
    rmj_comp_id cid_mesh;
    rmj_comp_id cid_body;
    rmj_comp_id cid_phys_binding;

    rmj_project_desc proj;
    char project_dir[RMJ_EDITOR_PATH_CAP];
    char project_file[RMJ_EDITOR_PATH_CAP];
    bool has_project;

    rmj_ed_ent_rec* entities;
    rmj_u32         ent_count;
    rmj_u32         ent_cap;
    rmj_u64         next_uuid;

    rmj_editor_asset_info* catalog;
    rmj_u32                cat_count;
    rmj_u32                cat_cap;

    rmj_ed_tx* undo_stack;
    rmj_u32    undo_count;
    rmj_u32    undo_cursor; /* next redo index; entries [0..undo_cursor) are undoable */
    rmj_u32    max_undo;

    bool               pie_active;
    rmj_physics_world* pie_physics;
    char*              pie_snapshot;
    rmj_usize          pie_snapshot_len;
};

static void copy_str(char* dst, rmj_usize cap, const char* src) {
    if (!dst || cap == 0U) return;
    if (!src) { dst[0] = '\0'; return; }
    rmj_usize n = strlen(src);
    if (n >= cap) n = cap - 1U;
    memcpy(dst, src, n);
    dst[n] = '\0';
}

static bool is_safe_rel_path(const char* rel) {
    if (!rel || !rel[0] || rel[0] == '/' || rel[0] == '\\') return false;
    const char* p = rel;
    while (*p) {
        if (*p == '\\') return false;
        if (p[0] == '.' && p[1] == '.' && (p[2] == '\0' || p[2] == '/')) return false;
        while (*p && *p != '/') p++;
        if (*p == '/') p++;
    }
    return true;
}

static bool join_path(char* dst, rmj_usize cap, const char* a, const char* b) {
    if (!dst || cap == 0U || !a || !b || !is_safe_rel_path(b)) return false;
    rmj_usize la = strlen(a);
    while (la > 1U && a[la - 1U] == '/') la--;
    int n = snprintf(dst, cap, "%.*s/%s", (int)la, a, b);
    return n > 0 && (rmj_usize)n < cap;
}

static bool parse_u64_range(const char** io_p, const char* end, rmj_u64* out_v) {
    const char* p = *io_p;
    while (p < end && (*p == ' ' || *p == '\t')) p++;
    if (p >= end || *p < '0' || *p > '9') return false;
    rmj_u64 val = 0ULL;
    while (p < end && *p >= '0' && *p <= '9') {
        rmj_u64 d = (rmj_u64)(*p - '0');
        if (val > (UINT64_MAX - d) / 10ULL) return false;
        val = val * 10ULL + d;
        p++;
    }
    *io_p = p;
    *out_v = val;
    return true;
}

static bool parse_u32_range(const char** io_p, const char* end, rmj_u32* out_v) {
    rmj_u64 v = 0ULL;
    if (!parse_u64_range(io_p, end, &v) || v > (rmj_u64)UINT32_MAX) return false;
    *out_v = (rmj_u32)v;
    return true;
}

static void dir_of_path(const char* filepath, char* out_dir, rmj_usize cap) {
    copy_str(out_dir, cap, filepath);
    char* slash = strrchr(out_dir, '/');
    if (!slash) {
        copy_str(out_dir, cap, ".");
    } else if (slash == out_dir) {
        out_dir[1] = '\0';
    } else {
        *slash = '\0';
    }
}

static void free_mesh_cb(void* payload, const rmj_allocator* alloc) {
    rmj_mesh_payload* m = (rmj_mesh_payload*)payload;
    rmj_mesh_payload_destroy(m, alloc);
    rmj_free_aligned(alloc, m, sizeof(rmj_mesh_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
}

static void str_escape_append(const char* src, char** io_buf, rmj_usize* io_len, rmj_usize* io_cap,
                              const rmj_allocator* alloc, rmj_result* io_err);

static void buf_append(const void* data, rmj_usize n, char** io_buf, rmj_usize* io_len, rmj_usize* io_cap,
                       const rmj_allocator* alloc, rmj_result* io_err) {
    if (!rmj_result_is_ok(*io_err) || n == 0U) return;
    if (*io_len > SIZE_MAX - n - 1U) { *io_err = RMJ_ERR_CAPACITY; return; }
    rmj_usize need = *io_len + n + 1U;
    if (need > *io_cap) {
        rmj_usize ncap = (*io_cap > 0U) ? *io_cap : RMJ_ED_TX_TEXT_INIT;
        while (ncap < need) {
            if (ncap > SIZE_MAX / 2U) { ncap = need; break; }
            ncap *= 2U;
        }
        char* nb = (char*)rmj_realloc_aligned(alloc, *io_buf, *io_cap, ncap, 8U,
                                              RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
        if (!nb) { *io_err = RMJ_ERR_OUT_OF_MEMORY; return; }
        *io_buf = nb;
        *io_cap = ncap;
    }
    memcpy(*io_buf + *io_len, data, n);
    *io_len += n;
    (*io_buf)[*io_len] = '\0';
}

static void str_escape_append(const char* src, char** io_buf, rmj_usize* io_len, rmj_usize* io_cap,
                              const rmj_allocator* alloc, rmj_result* io_err) {
    buf_append("\"", 1U, io_buf, io_len, io_cap, alloc, io_err);
    for (const char* p = src ? src : ""; *p && rmj_result_is_ok(*io_err); ++p) {
        if (*p == '\\') buf_append("\\\\", 2U, io_buf, io_len, io_cap, alloc, io_err);
        else if (*p == '"') buf_append("\\\"", 2U, io_buf, io_len, io_cap, alloc, io_err);
        else if (*p == '\n') buf_append("\\n", 2U, io_buf, io_len, io_cap, alloc, io_err);
        else if (*p == '\r') buf_append("\\r", 2U, io_buf, io_len, io_cap, alloc, io_err);
        else if (*p == '\t') buf_append("\\t", 2U, io_buf, io_len, io_cap, alloc, io_err);
        else buf_append(p, 1U, io_buf, io_len, io_cap, alloc, io_err);
    }
    buf_append("\"", 1U, io_buf, io_len, io_cap, alloc, io_err);
}

static bool parse_escaped_token(const char** io_p, const char* end, char* dst, rmj_usize cap) {
    const char* p = *io_p;
    while (p < end && (*p == ' ' || *p == '\t')) p++;
    if (p >= end || *p != '"' || cap == 0U) return false;
    p++;
    rmj_usize oi = 0U;
    while (p < end && *p != '"') {
        char c = *p++;
        if (c == '\0') return false;
        if (c == '\\') {
            if (p >= end) return false;
            char e = *p++;
            if (e == '\\') c = '\\';
            else if (e == '"') c = '"';
            else if (e == 'n') c = '\n';
            else if (e == 'r') c = '\r';
            else if (e == 't') c = '\t';
            else return false;
        }
        if (oi + 1U >= cap) return false;
        dst[oi++] = c;
    }
    if (p >= end || *p != '"') return false;
    p++;
    dst[oi] = '\0';
    *io_p = p;
    return true;
}

static rmj_ed_ent_rec* find_ent_rec(rmj_editor* ed, rmj_entity_uuid uuid) {
    if (!ed || uuid == RMJ_ENTITY_UUID_INVALID) return NULL;
    for (rmj_u32 i = 0U; i < ed->ent_count; ++i) {
        if (ed->entities[i].active && ed->entities[i].uuid == uuid) {
            return &ed->entities[i];
        }
    }
    return NULL;
}

static const rmj_ed_ent_rec* find_ent_rec_c(const rmj_editor* ed, rmj_entity_uuid uuid) {
    if (!ed || uuid == RMJ_ENTITY_UUID_INVALID) return NULL;
    for (rmj_u32 i = 0U; i < ed->ent_count; ++i) {
        if (ed->entities[i].active && ed->entities[i].uuid == uuid) {
            return &ed->entities[i];
        }
    }
    return NULL;
}

static rmj_result register_editor_reflection(rmj_editor* ed) {
    static const rmj_enum_entry bt_entries[] = {
        { "Static",    "Static",    "Immovable static collider", NULL, RMJ_PHYS_BODY_STATIC },
        { "Kinematic", "Kinematic", "Animated/scripted body",    NULL, RMJ_PHYS_BODY_KINEMATIC },
        { "Dynamic",   "Dynamic",   "Simulated rigid body",      NULL, RMJ_PHYS_BODY_DYNAMIC }
    };
    rmj_enum_desc btd = RMJ_DESC_INIT(rmj_enum_desc);
    btd.name = "ERmjBodyType";
    btd.underlying_size = sizeof(rmj_u32);
    btd.entries = bt_entries;
    btd.entry_count = (rmj_u32)RMJ_ARRAY_COUNT(bt_entries);
    rmj_result r = rmj_reflect_register_enum(ed->reflect, &btd, &ed->tid_body_type_enum);
    if (!rmj_result_is_ok(r)) return r;

    static const rmj_enum_entry sh_entries[] = {
        { "Sphere", "Sphere", "Sphere collider", NULL, RMJ_EDITOR_SHAPE_SPHERE },
        { "Box",    "Box",    "Box collider",    NULL, RMJ_EDITOR_SHAPE_BOX },
        { "Plane",  "Plane",  "Half-space plane", NULL, RMJ_EDITOR_SHAPE_PLANE }
    };
    rmj_enum_desc shd = RMJ_DESC_INIT(rmj_enum_desc);
    shd.name = "ERmjBodyShape";
    shd.underlying_size = sizeof(rmj_u32);
    shd.entries = sh_entries;
    shd.entry_count = (rmj_u32)RMJ_ARRAY_COUNT(sh_entries);
    r = rmj_reflect_register_enum(ed->reflect, &shd, &ed->tid_shape_enum);
    if (!rmj_result_is_ok(r)) return r;

    static const rmj_field_desc trs_fields[] = {
        { .name = "pos", .type = RMJ_FIELD_VEC3,
          .offset = offsetof(rmj_transform, pos), .size = sizeof(rmj_vec3),
          .flags = RMJ_FIELD_FLAG_SERIALIZE,
          .meta = { .display_name = "Position", .category = "Transform", .units = "m" } },
        { .name = "rot", .type = RMJ_FIELD_QUAT,
          .offset = offsetof(rmj_transform, rot), .size = sizeof(rmj_quat),
          .flags = RMJ_FIELD_FLAG_SERIALIZE,
          .meta = { .display_name = "Rotation", .category = "Transform" } },
        { .name = "scale", .type = RMJ_FIELD_VEC3,
          .offset = offsetof(rmj_transform, scale), .size = sizeof(rmj_vec3),
          .flags = RMJ_FIELD_FLAG_SERIALIZE,
          .meta = { .display_name = "Scale", .category = "Transform" } }
    };
    rmj_transform trs_cdo = rmj_transform_id();
    rmj_type_desc trsd = RMJ_DESC_INIT(rmj_type_desc);
    trsd.name = "rmj_transform";
    trsd.version = 1U;
    trsd.kind = RMJ_TYPE_STRUCT;
    trsd.size = sizeof(rmj_transform);
    trsd.default_instance = &trs_cdo;
    trsd.fields = trs_fields;
    trsd.field_count = (rmj_u32)RMJ_ARRAY_COUNT(trs_fields);
    rmj_type_id tid_trs = 0U;
    r = rmj_reflect_register(ed->reflect, &trsd, &tid_trs);
    if (!rmj_result_is_ok(r)) return r;

    rmj_field_desc tr_fields[] = {
        { .name = "local", .type = RMJ_FIELD_STRUCT, .sub_type_id = tid_trs,
          .offset = offsetof(rmj_editor_transform_data, local),
          .size = sizeof(rmj_transform),
          .flags = RMJ_FIELD_FLAG_SERIALIZE,
          .meta = { .display_name = "Local Transform", .category = "Transform" } }
    };
    rmj_editor_transform_data tr_cdo = { rmj_transform_id() };
    rmj_type_desc trd = RMJ_DESC_INIT(rmj_type_desc);
    trd.name = RMJ_EDITOR_COMP_TRANSFORM;
    trd.version = 1U;
    trd.kind = RMJ_TYPE_STRUCT;
    trd.size = sizeof(rmj_editor_transform_data);
    trd.default_instance = &tr_cdo;
    trd.fields = tr_fields;
    trd.field_count = (rmj_u32)RMJ_ARRAY_COUNT(tr_fields);
    r = rmj_reflect_register(ed->reflect, &trd, &ed->tid_transform);
    if (!rmj_result_is_ok(r)) return r;

    static const rmj_field_desc mesh_fields[] = {
        { .name = "mesh_id", .type = RMJ_FIELD_ASSET_ID,
          .offset = offsetof(rmj_editor_mesh_comp, mesh_id),
          .size = sizeof(rmj_asset_id), .flags = RMJ_FIELD_FLAG_SERIALIZE,
          .meta = { .display_name = "Mesh Asset", .category = "Rendering", .asset_filter = "mesh" } },
        { .name = "material_id", .type = RMJ_FIELD_ASSET_ID,
          .offset = offsetof(rmj_editor_mesh_comp, material_id),
          .size = sizeof(rmj_asset_id), .flags = RMJ_FIELD_FLAG_SERIALIZE,
          .meta = { .display_name = "Material Asset", .category = "Rendering", .asset_filter = "material" } },
        { .name = "local_bounds", .type = RMJ_FIELD_AABB,
          .offset = offsetof(rmj_editor_mesh_comp, local_bounds),
          .size = sizeof(rmj_aabb), .flags = RMJ_FIELD_FLAG_SERIALIZE | RMJ_FIELD_FLAG_READ_ONLY,
          .meta = { .display_name = "Local Bounds", .category = "Rendering" } },
        { .name = "visible", .type = RMJ_FIELD_BOOL,
          .offset = offsetof(rmj_editor_mesh_comp, visible),
          .size = sizeof(bool), .flags = RMJ_FIELD_FLAG_SERIALIZE,
          .meta = { .display_name = "Visible", .category = "Rendering" } },
        { .name = "casts_shadow", .type = RMJ_FIELD_BOOL,
          .offset = offsetof(rmj_editor_mesh_comp, casts_shadow),
          .size = sizeof(bool), .flags = RMJ_FIELD_FLAG_SERIALIZE,
          .meta = { .display_name = "Casts Shadow", .category = "Rendering" } }
    };
    rmj_editor_mesh_comp mesh_cdo;
    memset(&mesh_cdo, 0, sizeof(mesh_cdo));
    mesh_cdo.local_bounds = rmj_aabb_from_center_extents(rmj_v3(0.0f, 0.0f, 0.0f), rmj_v3(0.5f, 0.5f, 0.5f));
    mesh_cdo.visible = true;
    mesh_cdo.casts_shadow = true;
    rmj_type_desc md = RMJ_DESC_INIT(rmj_type_desc);
    md.name = RMJ_EDITOR_COMP_MESH;
    md.version = 1U;
    md.kind = RMJ_TYPE_STRUCT;
    md.size = sizeof(rmj_editor_mesh_comp);
    md.default_instance = &mesh_cdo;
    md.fields = mesh_fields;
    md.field_count = (rmj_u32)RMJ_ARRAY_COUNT(mesh_fields);
    r = rmj_reflect_register(ed->reflect, &md, &ed->tid_mesh);
    if (!rmj_result_is_ok(r)) return r;

    rmj_field_desc body_fields[] = {
        { .name = "body_type", .type = RMJ_FIELD_ENUM, .sub_type_id = ed->tid_body_type_enum,
          .offset = offsetof(rmj_editor_body_comp, body_type), .size = sizeof(rmj_u32), .elem_size = sizeof(rmj_u32),
          .flags = RMJ_FIELD_FLAG_SERIALIZE,
          .meta = { .display_name = "Body Type", .category = "Physics" } },
        { .name = "shape_type", .type = RMJ_FIELD_ENUM, .sub_type_id = ed->tid_shape_enum,
          .offset = offsetof(rmj_editor_body_comp, shape_type), .size = sizeof(rmj_u32), .elem_size = sizeof(rmj_u32),
          .flags = RMJ_FIELD_FLAG_SERIALIZE,
          .meta = { .display_name = "Shape Type", .category = "Physics" } },
        { .name = "half_extents", .type = RMJ_FIELD_VEC3,
          .offset = offsetof(rmj_editor_body_comp, half_extents), .size = sizeof(rmj_vec3),
          .flags = RMJ_FIELD_FLAG_SERIALIZE,
          .meta = { .display_name = "Half Extents", .category = "Physics", .units = "m" } },
        { .name = "radius", .type = RMJ_FIELD_F32,
          .offset = offsetof(rmj_editor_body_comp, radius), .size = sizeof(rmj_f32),
          .flags = RMJ_FIELD_FLAG_SERIALIZE | RMJ_FIELD_FLAG_CLAMPED,
          .meta = { .display_name = "Radius", .category = "Physics", .units = "m", .clamp_min = 0.01, .clamp_max = 100.0 } },
        { .name = "mass", .type = RMJ_FIELD_F32,
          .offset = offsetof(rmj_editor_body_comp, mass), .size = sizeof(rmj_f32),
          .flags = RMJ_FIELD_FLAG_SERIALIZE | RMJ_FIELD_FLAG_CLAMPED,
          .meta = { .display_name = "Mass", .category = "Physics", .units = "kg", .clamp_min = 0.01, .clamp_max = 100000.0 } },
        { .name = "friction", .type = RMJ_FIELD_F32,
          .offset = offsetof(rmj_editor_body_comp, friction), .size = sizeof(rmj_f32),
          .flags = RMJ_FIELD_FLAG_SERIALIZE | RMJ_FIELD_FLAG_CLAMPED,
          .meta = { .display_name = "Friction", .category = "Physics", .clamp_min = 0.0, .clamp_max = 2.0 } },
        { .name = "restitution", .type = RMJ_FIELD_F32,
          .offset = offsetof(rmj_editor_body_comp, restitution), .size = sizeof(rmj_f32),
          .flags = RMJ_FIELD_FLAG_SERIALIZE | RMJ_FIELD_FLAG_CLAMPED,
          .meta = { .display_name = "Restitution", .category = "Physics", .clamp_min = 0.0, .clamp_max = 1.0 } },
        { .name = "is_trigger", .type = RMJ_FIELD_BOOL,
          .offset = offsetof(rmj_editor_body_comp, is_trigger), .size = sizeof(bool),
          .flags = RMJ_FIELD_FLAG_SERIALIZE,
          .meta = { .display_name = "Is Trigger", .category = "Physics" } }
    };
    rmj_editor_body_comp body_cdo = {
        .body_type = RMJ_PHYS_BODY_DYNAMIC,
        .shape_type = RMJ_EDITOR_SHAPE_BOX,
        .half_extents = rmj_v3(0.5f, 0.5f, 0.5f),
        .radius = 0.5f,
        .mass = 1.0f,
        .friction = 0.5f,
        .restitution = 0.1f,
        .is_trigger = false
    };
    rmj_type_desc bd = RMJ_DESC_INIT(rmj_type_desc);
    bd.name = RMJ_EDITOR_COMP_BODY;
    bd.version = 1U;
    bd.kind = RMJ_TYPE_STRUCT;
    bd.size = sizeof(rmj_editor_body_comp);
    bd.default_instance = &body_cdo;
    bd.fields = body_fields;
    bd.field_count = (rmj_u32)RMJ_ARRAY_COUNT(body_fields);
    return rmj_reflect_register(ed->reflect, &bd, &ed->tid_body);
}

static rmj_result register_ecs_components(rmj_editor* ed) {
    rmj_ecs_world* ecs = rmj_runtime_ecs(ed->rt);
    rmj_result r = rmj_ecs_register_transform_components(ecs, &ed->cid_transform, NULL);
    if (!rmj_result_is_ok(r)) return r;

    rmj_comp_desc md = RMJ_DESC_INIT(rmj_comp_desc);
    md.name = RMJ_EDITOR_COMP_MESH;
    md.size = sizeof(rmj_editor_mesh_comp);
    md.alignment = _Alignof(rmj_editor_mesh_comp);
    md.reflect_type_id = ed->tid_mesh;
    r = rmj_ecs_register_component(ecs, &md, &ed->cid_mesh);
    if (!rmj_result_is_ok(r)) return r;

    rmj_comp_desc bd = RMJ_DESC_INIT(rmj_comp_desc);
    bd.name = RMJ_EDITOR_COMP_BODY;
    bd.size = sizeof(rmj_editor_body_comp);
    bd.alignment = _Alignof(rmj_editor_body_comp);
    bd.reflect_type_id = ed->tid_body;
    r = rmj_ecs_register_component(ecs, &bd, &ed->cid_body);
    if (!rmj_result_is_ok(r)) return r;

    return rmj_ecs_register_physics_component(ecs, &ed->cid_phys_binding);
}

static void pie_physics_system(rmj_runtime* rt, rmj_f32 dt, void* user_data) {
    rmj_editor* ed = (rmj_editor*)user_data;
    if (!ed->pie_active || !ed->pie_physics) return;
    rmj_ecs_world* ecs = rmj_runtime_ecs(rt);
    (void)rmj_physics_sync_static_from_ecs(ed->pie_physics, ecs);
    (void)rmj_physics_step(ed->pie_physics, dt);
    (void)rmj_physics_sync_to_ecs(ed->pie_physics, ecs);
}

static int cmp_uuid_idx(const void* a, const void* b) {
    const rmj_ed_ent_rec* ea = *(const rmj_ed_ent_rec* const*)a;
    const rmj_ed_ent_rec* eb = *(const rmj_ed_ent_rec* const*)b;
    if (ea->uuid < eb->uuid) return -1;
    if (ea->uuid > eb->uuid) return 1;
    return 0;
}

static rmj_result serialize_scene_text(const rmj_editor* ed, char** out_buf, rmj_usize* out_len) {
    *out_buf = NULL;
    *out_len = 0U;
    char* buf = NULL;
    rmj_usize len = 0U, cap = 0U;
    rmj_result err = RMJ_OK;
    const char* hdr = "RMJSCENE 1\n";
    buf_append(hdr, strlen(hdr), &buf, &len, &cap, ed->alloc, &err);

    const rmj_ed_ent_rec** sorted = NULL;
    rmj_u32 scnt = 0U;
    if (ed->ent_count > 0U) {
        sorted = (const rmj_ed_ent_rec**)rmj_alloc_aligned(
            ed->alloc, sizeof(const rmj_ed_ent_rec*) * (rmj_usize)ed->ent_count,
            _Alignof(const rmj_ed_ent_rec*), RMJ_ALLOC_SCRATCH, RMJ_MEM_EDITOR);
        if (!sorted) {
            if (buf) rmj_free_aligned(ed->alloc, buf, cap, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        for (rmj_u32 i = 0U; i < ed->ent_count; ++i) {
            if (ed->entities[i].active) sorted[scnt++] = &ed->entities[i];
        }
        if (scnt > 1U) qsort(sorted, scnt, sizeof(const rmj_ed_ent_rec*), cmp_uuid_idx);
    }

    const rmj_ecs_world* ecs = rmj_runtime_ecs(ed->rt);
    char comp_txt[4096];
    char line[256];
    for (rmj_u32 i = 0U; i < scnt && rmj_result_is_ok(err); ++i) {
        const rmj_ed_ent_rec* r = sorted[i];
        int n = snprintf(line, sizeof(line), "ENTITY %llu %llu ",
                         (unsigned long long)r->uuid, (unsigned long long)r->parent_uuid);
        if (n < 0 || (rmj_usize)n >= sizeof(line)) { err = RMJ_ERR_CAPACITY; break; }
        buf_append(line, (rmj_usize)n, &buf, &len, &cap, ed->alloc, &err);
        str_escape_append(r->name, &buf, &len, &cap, ed->alloc, &err);
        buf_append("\n", 1U, &buf, &len, &cap, ed->alloc, &err);

        /* Transform */
        const rmj_comp_transform* tr = (const rmj_comp_transform*)rmj_ecs_get_const(ecs, r->entity, ed->cid_transform);
        if (tr && rmj_result_is_ok(err)) {
            rmj_editor_transform_data td = { tr->local };
            rmj_usize clen = 0U;
            err = rmj_reflect_dump_text(ed->reflect, ed->tid_transform, &td, comp_txt, sizeof(comp_txt), &clen);
            if (rmj_result_is_ok(err)) {
                int cn = snprintf(line, sizeof(line), "COMP %s %zu\n", RMJ_EDITOR_COMP_TRANSFORM, clen);
                if (cn > 0 && (rmj_usize)cn < sizeof(line)) {
                    buf_append(line, (rmj_usize)cn, &buf, &len, &cap, ed->alloc, &err);
                    buf_append(comp_txt, clen, &buf, &len, &cap, ed->alloc, &err);
                    if (clen == 0U || comp_txt[clen - 1U] != '\n') buf_append("\n", 1U, &buf, &len, &cap, ed->alloc, &err);
                } else {
                    err = RMJ_ERR_CAPACITY;
                }
            }
        }
        /* Mesh */
        const rmj_editor_mesh_comp* mc = (const rmj_editor_mesh_comp*)rmj_ecs_get_const(ecs, r->entity, ed->cid_mesh);
        if (mc && rmj_result_is_ok(err)) {
            rmj_usize clen = 0U;
            err = rmj_reflect_dump_text(ed->reflect, ed->tid_mesh, mc, comp_txt, sizeof(comp_txt), &clen);
            if (rmj_result_is_ok(err)) {
                int cn = snprintf(line, sizeof(line), "COMP %s %zu\n", RMJ_EDITOR_COMP_MESH, clen);
                if (cn > 0 && (rmj_usize)cn < sizeof(line)) {
                    buf_append(line, (rmj_usize)cn, &buf, &len, &cap, ed->alloc, &err);
                    buf_append(comp_txt, clen, &buf, &len, &cap, ed->alloc, &err);
                    if (clen == 0U || comp_txt[clen - 1U] != '\n') buf_append("\n", 1U, &buf, &len, &cap, ed->alloc, &err);
                } else {
                    err = RMJ_ERR_CAPACITY;
                }
            }
        }
        /* Physics body */
        const rmj_editor_body_comp* bc = (const rmj_editor_body_comp*)rmj_ecs_get_const(ecs, r->entity, ed->cid_body);
        if (bc && rmj_result_is_ok(err)) {
            rmj_usize clen = 0U;
            err = rmj_reflect_dump_text(ed->reflect, ed->tid_body, bc, comp_txt, sizeof(comp_txt), &clen);
            if (rmj_result_is_ok(err)) {
                int cn = snprintf(line, sizeof(line), "COMP %s %zu\n", RMJ_EDITOR_COMP_BODY, clen);
                if (cn > 0 && (rmj_usize)cn < sizeof(line)) {
                    buf_append(line, (rmj_usize)cn, &buf, &len, &cap, ed->alloc, &err);
                    buf_append(comp_txt, clen, &buf, &len, &cap, ed->alloc, &err);
                    if (clen == 0U || comp_txt[clen - 1U] != '\n') buf_append("\n", 1U, &buf, &len, &cap, ed->alloc, &err);
                } else {
                    err = RMJ_ERR_CAPACITY;
                }
            }
        }
        buf_append("END_ENTITY\n", 11U, &buf, &len, &cap, ed->alloc, &err);
    }

    if (sorted) {
        rmj_free_aligned(ed->alloc, sorted, sizeof(const rmj_ed_ent_rec*) * (rmj_usize)ed->ent_count,
                         RMJ_ALLOC_SCRATCH, RMJ_MEM_EDITOR);
    }
    if (!rmj_result_is_ok(err)) {
        if (buf) rmj_free_aligned(ed->alloc, buf, cap, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
        return err;
    }
    /* Re-pack buffer to exact (len + 1) allocation size so free matches cleanly */
    char* exact = (char*)rmj_alloc_aligned(ed->alloc, len + 1U, 8U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
    if (!exact) {
        if (buf) rmj_free_aligned(ed->alloc, buf, cap, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    if (len > 0U) memcpy(exact, buf, len);
    exact[len] = '\0';
    if (buf) rmj_free_aligned(ed->alloc, buf, cap, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
    *out_buf = exact;
    *out_len = len;
    return RMJ_OK;
}

static void clear_scene_entities(rmj_editor* ed) {
    rmj_ecs_world* ecs = rmj_runtime_ecs(ed->rt);
    for (rmj_u32 i = 0U; i < ed->ent_count; ++i) {
        if (ed->entities[i].active) {
            if (rmj_ecs_entity_is_alive(ecs, ed->entities[i].entity)) {
                (void)rmj_ecs_entity_destroy(ecs, ed->entities[i].entity);
            }
            ed->entities[i].active = false;
        }
    }
    ed->ent_count = 0U;
}

typedef struct staged_ent {
    rmj_entity_uuid      uuid;
    rmj_entity_uuid      parent_uuid;
    char                 name[RMJ_EDITOR_NAME_CAP];
    rmj_transform        local;
    bool                 has_mesh;
    bool                 has_body;
    rmj_editor_mesh_comp mesh;
    rmj_editor_body_comp body;
} staged_ent;

static void free_staged_ents(const rmj_allocator* alloc, staged_ent* arr, rmj_u32 cap) {
    if (arr && cap > 0U) {
        rmj_free_aligned(alloc, arr, sizeof(staged_ent) * (rmj_usize)cap, RMJ_ALLOC_SCRATCH, RMJ_MEM_EDITOR);
    }
}

static rmj_i32 find_staged_uuid(const staged_ent* arr, rmj_u32 count, rmj_entity_uuid uuid) {
    for (rmj_u32 i = 0U; i < count; ++i) {
        if (arr[i].uuid == uuid) return (rmj_i32)i;
    }
    return -1;
}

static rmj_result parse_staged_scene(const rmj_editor* ed, const char* text, rmj_usize text_len,
                                     staged_ent** out_arr, rmj_u32* out_count, rmj_u32* out_cap,
                                     rmj_u64* out_max_uuid) {
    *out_arr = NULL;
    *out_count = 0U;
    *out_cap = 0U;
    *out_max_uuid = 0ULL;
    if (!ed || !text || text_len == 0U) return RMJ_ERR_INVALID_ARG;
    const char* p = text;
    const char* end = text + text_len;
    if (memchr(text, '\0', text_len) != NULL) return RMJ_ERR_CORRUPT_DATA;

    const char* magic = "RMJSCENE 1";
    rmj_usize mlen = strlen(magic);
    if (text_len < mlen || memcmp(p, magic, mlen) != 0) return RMJ_ERR_CORRUPT_DATA;
    p += mlen;
    if (p < end && *p != '\r' && *p != '\n') return RMJ_ERR_CORRUPT_DATA;
    while (p < end && (*p == '\r' || *p == '\n')) p++;

    staged_ent* arr = NULL;
    rmj_u32 count = 0U;
    rmj_u32 cap = 0U;
    rmj_u64 max_uuid = 0ULL;
    rmj_result res = RMJ_OK;

    while (p < end) {
        while (p < end && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) p++;
        if (p >= end) break;
        if ((rmj_usize)(end - p) < 7U || memcmp(p, "ENTITY ", 7U) != 0) { res = RMJ_ERR_CORRUPT_DATA; break; }
        p += 7U;

        rmj_u64 uuid = 0ULL, puuid = 0ULL;
        if (!parse_u64_range(&p, end, &uuid) || uuid == 0ULL) { res = RMJ_ERR_CORRUPT_DATA; break; }
        if (!parse_u64_range(&p, end, &puuid)) { res = RMJ_ERR_CORRUPT_DATA; break; }
        char name[RMJ_EDITOR_NAME_CAP];
        if (!parse_escaped_token(&p, end, name, sizeof(name))) { res = RMJ_ERR_CORRUPT_DATA; break; }
        while (p < end && (*p == ' ' || *p == '\t' || *p == '\r')) p++;
        if (p >= end || *p != '\n') { res = RMJ_ERR_CORRUPT_DATA; break; }
        p++;

        if (count >= ed->ent_cap || find_staged_uuid(arr, count, (rmj_entity_uuid)uuid) >= 0) {
            res = RMJ_ERR_CORRUPT_DATA;
            break;
        }
        if (count == cap) {
            rmj_u32 ncap = (cap == 0U) ? 32U : (cap * 2U);
            if (ncap > ed->ent_cap) ncap = ed->ent_cap;
            staged_ent* narr = (staged_ent*)rmj_alloc_aligned(
                ed->alloc, sizeof(staged_ent) * (rmj_usize)ncap, _Alignof(staged_ent),
                RMJ_ALLOC_SCRATCH, RMJ_MEM_EDITOR);
            if (!narr) { res = RMJ_ERR_OUT_OF_MEMORY; break; }
            if (count > 0U) memcpy(narr, arr, sizeof(staged_ent) * (rmj_usize)count);
            free_staged_ents(ed->alloc, arr, cap);
            arr = narr;
            cap = ncap;
        }

        staged_ent* se = &arr[count++];
        memset(se, 0, sizeof(*se));
        se->uuid = (rmj_entity_uuid)uuid;
        se->parent_uuid = (rmj_entity_uuid)puuid;
        se->local = rmj_transform_id();
        copy_str(se->name, sizeof(se->name), name);
        if (se->uuid > max_uuid) max_uuid = se->uuid;

        bool seen_tr = false, seen_mesh = false, seen_body = false;
        /* Read COMP blocks until END_ENTITY */
        for (;;) {
            while (p < end && (*p == '\r' || *p == '\n')) p++;
            if (p >= end) { res = RMJ_ERR_CORRUPT_DATA; break; }
            if ((rmj_usize)(end - p) >= 10U && memcmp(p, "END_ENTITY", 10U) == 0) {
                p += 10U;
                while (p < end && (*p == ' ' || *p == '\t' || *p == '\r')) p++;
                if (p < end && *p != '\n') { res = RMJ_ERR_CORRUPT_DATA; break; }
                if (p < end) p++;
                break;
            }
            if ((rmj_usize)(end - p) < 5U || memcmp(p, "COMP ", 5U) != 0) { res = RMJ_ERR_CORRUPT_DATA; break; }
            p += 5U;
            char cname[64];
            rmj_usize ci = 0U;
            while (p < end && *p != ' ' && *p != '\t') {
                if (ci + 1U >= sizeof(cname)) { res = RMJ_ERR_CORRUPT_DATA; break; }
                cname[ci++] = *p++;
            }
            if (!rmj_result_is_ok(res)) break;
            cname[ci] = '\0';
            rmj_u64 blen = 0ULL;
            if (!parse_u64_range(&p, end, &blen)) { res = RMJ_ERR_CORRUPT_DATA; break; }
            while (p < end && (*p == ' ' || *p == '\t' || *p == '\r')) p++;
            if (p >= end || *p != '\n') { res = RMJ_ERR_CORRUPT_DATA; break; }
            p++;
            if (blen > (rmj_u64)(end - p)) { res = RMJ_ERR_CORRUPT_DATA; break; }
            const char* body = p;
            p += (rmj_usize)blen;
            if ((blen == 0U || body[blen - 1U] != '\n') && p < end && *p != '\r' && *p != '\n') {
                res = RMJ_ERR_CORRUPT_DATA;
                break;
            }
            while (p < end && (*p == '\r' || *p == '\n')) p++;

            if (strcmp(cname, RMJ_EDITOR_COMP_TRANSFORM) == 0) {
                if (seen_tr) { res = RMJ_ERR_CORRUPT_DATA; break; }
                seen_tr = true;
                rmj_editor_transform_data td = { rmj_transform_id() };
                rmj_result pr = rmj_reflect_parse_text(ed->reflect, ed->tid_transform, &td, body, (rmj_usize)blen);
                if (!rmj_result_is_ok(pr)) { res = pr; break; }
                se->local = td.local;
            } else if (strcmp(cname, RMJ_EDITOR_COMP_MESH) == 0) {
                if (seen_mesh) { res = RMJ_ERR_CORRUPT_DATA; break; }
                seen_mesh = true;
                rmj_result pr = rmj_reflect_construct_default(ed->reflect, ed->tid_mesh, &se->mesh);
                if (!rmj_result_is_ok(pr)) { res = pr; break; }
                pr = rmj_reflect_parse_text(ed->reflect, ed->tid_mesh, &se->mesh, body, (rmj_usize)blen);
                if (!rmj_result_is_ok(pr)) { res = pr; break; }
                se->has_mesh = true;
            } else if (strcmp(cname, RMJ_EDITOR_COMP_BODY) == 0) {
                if (seen_body) { res = RMJ_ERR_CORRUPT_DATA; break; }
                seen_body = true;
                rmj_result pr = rmj_reflect_construct_default(ed->reflect, ed->tid_body, &se->body);
                if (!rmj_result_is_ok(pr)) { res = pr; break; }
                pr = rmj_reflect_parse_text(ed->reflect, ed->tid_body, &se->body, body, (rmj_usize)blen);
                if (!rmj_result_is_ok(pr)) { res = pr; break; }
                se->has_body = true;
            } else {
                res = RMJ_ERR_CORRUPT_DATA;
                break;
            }
        }
        if (!rmj_result_is_ok(res)) break;
    }

    if (rmj_result_is_ok(res) && max_uuid == UINT64_MAX) res = RMJ_ERR_CAPACITY;

    /* Validate parent existence and acyclicity before touching live scene */
    if (rmj_result_is_ok(res)) {
        for (rmj_u32 i = 0U; i < count; ++i) {
            rmj_entity_uuid cur_parent = arr[i].parent_uuid;
            rmj_u32 steps = 0U;
            while (cur_parent != RMJ_ENTITY_UUID_INVALID) {
                if (cur_parent == arr[i].uuid || steps >= count) {
                    res = RMJ_ERR_CORRUPT_DATA;
                    break;
                }
                rmj_i32 pi = find_staged_uuid(arr, count, cur_parent);
                if (pi < 0) {
                    res = RMJ_ERR_CORRUPT_DATA;
                    break;
                }
                cur_parent = arr[pi].parent_uuid;
                steps++;
            }
            if (!rmj_result_is_ok(res)) break;
        }
    }

    if (!rmj_result_is_ok(res)) {
        free_staged_ents(ed->alloc, arr, cap);
        return res;
    }
    *out_arr = arr;
    *out_count = count;
    *out_cap = cap;
    *out_max_uuid = max_uuid;
    return RMJ_OK;
}

static rmj_result apply_staged_scene(rmj_editor* ed, const staged_ent* arr, rmj_u32 count, rmj_u64 max_uuid) {
    clear_scene_entities(ed);
    rmj_ecs_world* ecs = rmj_runtime_ecs(ed->rt);
    for (rmj_u32 i = 0U; i < count; ++i) {
        const staged_ent* se = &arr[i];
        rmj_entity e;
        rmj_result r = rmj_ecs_entity_create(ecs, &e);
        if (!rmj_result_is_ok(r)) { clear_scene_entities(ed); return r; }
        r = rmj_ecs_set_local_transform(ecs, e, se->local);
        if (rmj_result_is_ok(r) && se->has_mesh) r = rmj_ecs_add(ecs, e, ed->cid_mesh, &se->mesh);
        if (rmj_result_is_ok(r) && se->has_body) r = rmj_ecs_add(ecs, e, ed->cid_body, &se->body);
        if (!rmj_result_is_ok(r)) {
            (void)rmj_ecs_entity_destroy(ecs, e);
            clear_scene_entities(ed);
            return r;
        }
        rmj_ed_ent_rec* rec = &ed->entities[ed->ent_count++];
        memset(rec, 0, sizeof(*rec));
        rec->uuid = se->uuid;
        rec->entity = e;
        rec->parent_uuid = se->parent_uuid;
        copy_str(rec->name, sizeof(rec->name), se->name);
        rec->active = true;
    }
    for (rmj_u32 i = 0U; i < ed->ent_count; ++i) {
        rmj_ed_ent_rec* r = &ed->entities[i];
        if (r->active && r->parent_uuid != RMJ_ENTITY_UUID_INVALID) {
            rmj_ed_ent_rec* pr = find_ent_rec(ed, r->parent_uuid);
            if (!pr) { clear_scene_entities(ed); return RMJ_ERR_CORRUPT_DATA; }
            rmj_result sr = rmj_ecs_set_parent(ecs, r->entity, pr->entity);
            if (!rmj_result_is_ok(sr)) { clear_scene_entities(ed); return sr; }
        }
    }
    rmj_result pr = rmj_ecs_propagate_transforms(ecs);
    if (!rmj_result_is_ok(pr)) { clear_scene_entities(ed); return pr; }
    if (max_uuid >= ed->next_uuid) ed->next_uuid = max_uuid + 1ULL;
    return RMJ_OK;
}

static rmj_result load_scene_from_text(rmj_editor* ed, const char* text, rmj_usize text_len) {
    staged_ent* staged = NULL;
    rmj_u32 count = 0U, cap = 0U;
    rmj_u64 max_uuid = 0ULL;
    rmj_result r = parse_staged_scene(ed, text, text_len, &staged, &count, &cap, &max_uuid);
    if (!rmj_result_is_ok(r)) return r;
    r = apply_staged_scene(ed, staged, count, max_uuid);
    free_staged_ents(ed->alloc, staged, cap);
    return r;
}

static void tx_free(const rmj_allocator* alloc, rmj_ed_tx* tx) {
    if (tx->before_scene) {
        rmj_free_aligned(alloc, tx->before_scene, tx->before_len + 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
    }
    if (tx->after_scene) {
        rmj_free_aligned(alloc, tx->after_scene, tx->after_len + 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
    }
    memset(tx, 0, sizeof(*tx));
}

static void clear_undo_stack(rmj_editor* ed) {
    for (rmj_u32 i = 0U; i < ed->undo_count; ++i) {
        tx_free(ed->alloc, &ed->undo_stack[i]);
    }
    ed->undo_count = 0U;
    ed->undo_cursor = 0U;
}

static rmj_result push_tx(rmj_editor* ed, const char* label, char* before_buf, rmj_usize before_len) {
    char* after_buf = NULL;
    rmj_usize after_len = 0U;
    rmj_result sr = serialize_scene_text(ed, &after_buf, &after_len);
    if (!rmj_result_is_ok(sr)) {
        (void)load_scene_from_text(ed, before_buf, before_len);
        rmj_free_aligned(ed->alloc, before_buf, before_len + 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
        return sr;
    }
    /* Truncate redo branch */
    for (rmj_u32 i = ed->undo_cursor; i < ed->undo_count; ++i) {
        tx_free(ed->alloc, &ed->undo_stack[i]);
    }
    ed->undo_count = ed->undo_cursor;
    if (ed->undo_count >= ed->max_undo) {
        tx_free(ed->alloc, &ed->undo_stack[0]);
        memmove(ed->undo_stack, ed->undo_stack + 1, sizeof(rmj_ed_tx) * (rmj_usize)(ed->undo_count - 1U));
        ed->undo_count--;
        ed->undo_cursor--;
    }
    rmj_ed_tx* tx = &ed->undo_stack[ed->undo_count++];
    copy_str(tx->label, sizeof(tx->label), label);
    tx->before_scene = before_buf;
    tx->before_len = before_len;
    tx->after_scene = after_buf;
    tx->after_len = after_len;
    ed->undo_cursor = ed->undo_count;
    return RMJ_OK;
}

static rmj_result save_catalog(const rmj_editor* ed) {
    char cat_rel[RMJ_EDITOR_PATH_CAP];
    const char* adir = (ed->proj.asset_dir[0] && is_safe_rel_path(ed->proj.asset_dir))
        ? ed->proj.asset_dir : "assets";
    if (!join_path(cat_rel, sizeof(cat_rel), adir, "catalog.rmjcat")) return RMJ_ERR_CAPACITY;
    char path[RMJ_EDITOR_PATH_CAP];
    if (!join_path(path, sizeof(path), ed->project_dir, cat_rel)) return RMJ_ERR_CAPACITY;
    char* buf = NULL;
    rmj_usize len = 0U, cap = 0U;
    rmj_result err = RMJ_OK;
    buf_append("RMJCAT 1\n", 9U, &buf, &len, &cap, ed->alloc, &err);
    char line[128];
    for (rmj_u32 i = 0U; i < ed->cat_count && rmj_result_is_ok(err); ++i) {
        const rmj_editor_asset_info* a = &ed->catalog[i];
        int n = snprintf(line, sizeof(line), "ASSET %llu %u ",
                         (unsigned long long)a->id.value, (unsigned)a->type);
        if (n < 0 || (rmj_usize)n >= sizeof(line)) { err = RMJ_ERR_CAPACITY; break; }
        buf_append(line, (rmj_usize)n, &buf, &len, &cap, ed->alloc, &err);
        str_escape_append(a->logical_key, &buf, &len, &cap, ed->alloc, &err);
        buf_append(" ", 1U, &buf, &len, &cap, ed->alloc, &err);
        str_escape_append(a->cooked_rel_path, &buf, &len, &cap, ed->alloc, &err);
        buf_append("\n", 1U, &buf, &len, &cap, ed->alloc, &err);
    }
    if (rmj_result_is_ok(err)) {
        err = rmj_platform_write_file_atomic(path, buf, len);
    }
    if (buf) rmj_free_aligned(ed->alloc, buf, cap, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
    return err;
}

static void free_tex_cb(void* payload, const rmj_allocator* alloc) {
    rmj_texture_payload* t = (rmj_texture_payload*)payload;
    if (!t) return;
    rmj_texture_payload_destroy(t, alloc);
    rmj_free_aligned(alloc, t, sizeof(rmj_texture_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
}

static void free_mat_cb(void* payload, const rmj_allocator* alloc) {
    rmj_material_payload* m = (rmj_material_payload*)payload;
    if (!m) return;
    rmj_free_aligned(alloc, m, sizeof(rmj_material_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
}

#define RMJ_ED_MAT_MAGIC "RMAT"
#define RMJ_ED_MAT_VER   1U
#define RMJ_ED_MAT_WIRE_BYTES 72U /* 10 floats (40B) + 4 u64 tex IDs (32B) */

static rmj_result cook_mat_binary(const rmj_material_payload* mat, const rmj_allocator* alloc,
                                  rmj_u8** out_buf, rmj_usize* out_sz) {
    rmj_bin_writer w;
    rmj_result r = rmj_bin_writer_init(&w, alloc, RMJ_ED_MAT_WIRE_BYTES);
    if (!rmj_result_is_ok(r)) return r;
    (void)rmj_bin_writer_write_f32(&w, mat->base_color.x);
    (void)rmj_bin_writer_write_f32(&w, mat->base_color.y);
    (void)rmj_bin_writer_write_f32(&w, mat->base_color.z);
    (void)rmj_bin_writer_write_f32(&w, mat->base_color.w);
    (void)rmj_bin_writer_write_f32(&w, mat->metallic);
    (void)rmj_bin_writer_write_f32(&w, mat->roughness);
    (void)rmj_bin_writer_write_f32(&w, mat->normal_scale);
    (void)rmj_bin_writer_write_f32(&w, mat->emissive.x);
    (void)rmj_bin_writer_write_f32(&w, mat->emissive.y);
    (void)rmj_bin_writer_write_f32(&w, mat->emissive.z);
    (void)rmj_bin_writer_write_u64(&w, mat->albedo_tex.value);
    (void)rmj_bin_writer_write_u64(&w, mat->normal_tex.value);
    (void)rmj_bin_writer_write_u64(&w, mat->mr_tex.value);
    (void)rmj_bin_writer_write_u64(&w, mat->emissive_tex.value);
    if (!rmj_result_is_ok(w.error)) {
        rmj_result err = w.error;
        rmj_bin_writer_destroy(&w);
        return err;
    }
    r = rmj_bin_pack_container(alloc, RMJ_ED_MAT_MAGIC, RMJ_ED_MAT_VER, w.data, w.size, out_buf, out_sz);
    rmj_bin_writer_destroy(&w);
    return r;
}

static rmj_result load_mat_binary(const rmj_u8* buf, rmj_usize sz, rmj_material_payload* out_mat) {
    memset(out_mat, 0, sizeof(*out_mat));
    rmj_bin_header hdr;
    rmj_bin_reader rd;
    rmj_result r = rmj_bin_open_container(buf, sz, RMJ_ED_MAT_MAGIC, 1U, RMJ_ED_MAT_VER, &hdr, &rd);
    if (!rmj_result_is_ok(r)) return r;
    if ((rd.size - rd.cursor) != 72U) return RMJ_ERR_CORRUPT_DATA;
    (void)rmj_bin_reader_read_f32(&rd, &out_mat->base_color.x);
    (void)rmj_bin_reader_read_f32(&rd, &out_mat->base_color.y);
    (void)rmj_bin_reader_read_f32(&rd, &out_mat->base_color.z);
    (void)rmj_bin_reader_read_f32(&rd, &out_mat->base_color.w);
    (void)rmj_bin_reader_read_f32(&rd, &out_mat->metallic);
    (void)rmj_bin_reader_read_f32(&rd, &out_mat->roughness);
    (void)rmj_bin_reader_read_f32(&rd, &out_mat->normal_scale);
    (void)rmj_bin_reader_read_f32(&rd, &out_mat->emissive.x);
    (void)rmj_bin_reader_read_f32(&rd, &out_mat->emissive.y);
    (void)rmj_bin_reader_read_f32(&rd, &out_mat->emissive.z);
    (void)rmj_bin_reader_read_u64(&rd, &out_mat->albedo_tex.value);
    (void)rmj_bin_reader_read_u64(&rd, &out_mat->normal_tex.value);
    (void)rmj_bin_reader_read_u64(&rd, &out_mat->mr_tex.value);
    (void)rmj_bin_reader_read_u64(&rd, &out_mat->emissive_tex.value);
    if (!rmj_result_is_ok(rd.error) || rd.cursor != rd.size) return RMJ_ERR_CORRUPT_DATA;
    if (!isfinite(out_mat->base_color.x) || !isfinite(out_mat->base_color.y) ||
        !isfinite(out_mat->base_color.z) || !isfinite(out_mat->base_color.w) ||
        !isfinite(out_mat->metallic) || !isfinite(out_mat->roughness) ||
        !isfinite(out_mat->normal_scale) || !isfinite(out_mat->emissive.x) ||
        !isfinite(out_mat->emissive.y) || !isfinite(out_mat->emissive.z)) {
        return RMJ_ERR_CORRUPT_DATA;
    }
    return RMJ_OK;
}

static rmj_result load_catalog_into(const rmj_editor* ed,
                                    const rmj_project_desc* proj,
                                    const char* project_dir,
                                    rmj_asset_manager* assets,
                                    rmj_editor_asset_info* catalog,
                                    rmj_u32* out_cat_count) {
    *out_cat_count = 0U;
    rmj_u32 cat_count = 0U;
    char cat_rel[RMJ_EDITOR_PATH_CAP];
    const char* adir = (proj->asset_dir[0] && is_safe_rel_path(proj->asset_dir))
        ? proj->asset_dir : "assets";
    if (!join_path(cat_rel, sizeof(cat_rel), adir, "catalog.rmjcat")) return RMJ_ERR_CAPACITY;
    char cat_path[RMJ_EDITOR_PATH_CAP];
    if (!join_path(cat_path, sizeof(cat_path), project_dir, cat_rel)) return RMJ_ERR_CAPACITY;
    rmj_u8* raw = NULL;
    rmj_usize raw_sz = 0U;
    rmj_result rr = rmj_platform_read_file_all(cat_path, RMJ_ED_CAT_MAX_BYTES, &raw, &raw_sz);
    if (rr == RMJ_ERR_NOT_FOUND) {
        return RMJ_OK;
    }
    if (!rmj_result_is_ok(rr)) return rr;
    if (raw_sz == 0U || !raw) {
        if (raw) rmj_free_aligned(NULL, raw, raw_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        return RMJ_ERR_CORRUPT_DATA;
    }
    if (memchr(raw, '\0', raw_sz) != NULL) {
        rmj_free_aligned(NULL, raw, raw_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        return RMJ_ERR_CORRUPT_DATA;
    }

    const char* p = (const char*)raw;
    const char* end = p + raw_sz;
    rmj_result res = RMJ_OK;
    if (raw_sz < 8U || memcmp(p, "RMJCAT 1", 8U) != 0) {
        res = RMJ_ERR_CORRUPT_DATA;
    } else {
        p += 8U;
        if (p < end && *p != '\r' && *p != '\n') res = RMJ_ERR_CORRUPT_DATA;
        while (p < end && rmj_result_is_ok(res)) {
            while (p < end && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) p++;
            if (p >= end) break;
            if ((rmj_usize)(end - p) < 6U || memcmp(p, "ASSET ", 6U) != 0) { res = RMJ_ERR_CORRUPT_DATA; break; }
            p += 6U;
            rmj_u64 idv = 0ULL;
            rmj_u32 tv = 0U;
            if (!parse_u64_range(&p, end, &idv) || idv == 0ULL ||
                !parse_u32_range(&p, end, &tv) ||
                (tv != (rmj_u32)RMJ_ASSET_MESH &&
                 tv != (rmj_u32)RMJ_ASSET_TEXTURE &&
                 tv != (rmj_u32)RMJ_ASSET_MATERIAL)) {
                res = RMJ_ERR_CORRUPT_DATA;
                break;
            }
            rmj_editor_asset_info info;
            memset(&info, 0, sizeof(info));
            info.id.value = idv;
            info.type = (rmj_asset_type)tv;
            if (!parse_escaped_token(&p, end, info.logical_key, sizeof(info.logical_key)) ||
                !info.logical_key[0] ||
                !parse_escaped_token(&p, end, info.cooked_rel_path, sizeof(info.cooked_rel_path)) ||
                !is_safe_rel_path(info.cooked_rel_path)) {
                res = RMJ_ERR_CORRUPT_DATA;
                break;
            }
            while (p < end && (*p == ' ' || *p == '\t' || *p == '\r')) p++;
            if (p < end && *p != '\n') { res = RMJ_ERR_CORRUPT_DATA; break; }
            if (cat_count >= ed->cat_cap) { res = RMJ_ERR_CAPACITY; break; }
            for (rmj_u32 ci = 0U; ci < cat_count; ++ci) {
                if (catalog[ci].id.value == info.id.value ||
                    strcmp(catalog[ci].logical_key, info.logical_key) == 0) {
                    res = RMJ_ERR_CORRUPT_DATA;
                    break;
                }
            }
            if (!rmj_result_is_ok(res)) break;

            char full_cooked[RMJ_EDITOR_PATH_CAP];
            if (!join_path(full_cooked, sizeof(full_cooked), project_dir, info.cooked_rel_path)) {
                res = RMJ_ERR_CAPACITY;
                break;
            }
            rmj_u8* fbytes = NULL;
            rmj_usize fsz = 0U;
            rmj_result mr = rmj_platform_read_file_all(full_cooked, RMJ_ED_COOKED_MAX_BYTES, &fbytes, &fsz);
            if (!rmj_result_is_ok(mr)) { res = mr; break; }
            if (!fbytes || fsz == 0U) {
                if (fbytes) rmj_free_aligned(NULL, fbytes, fsz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
                res = RMJ_ERR_CORRUPT_DATA;
                break;
            }

            void* payload = NULL;
            rmj_asset_payload_destroy_fn dfn = NULL;
            if (info.type == RMJ_ASSET_MESH) {
                rmj_mesh_payload* mesh = (rmj_mesh_payload*)rmj_alloc_aligned(
                    ed->alloc, sizeof(rmj_mesh_payload), _Alignof(rmj_mesh_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                if (!mesh) {
                    rmj_free_aligned(NULL, fbytes, fsz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
                    res = RMJ_ERR_OUT_OF_MEMORY;
                    break;
                }
                mr = rmj_mesh_load_cooked_binary(fbytes, fsz, ed->alloc, mesh);
                if (!rmj_result_is_ok(mr)) {
                    rmj_free_aligned(ed->alloc, mesh, sizeof(rmj_mesh_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    rmj_free_aligned(NULL, fbytes, fsz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
                    res = mr;
                    break;
                }
                payload = mesh;
                dfn = free_mesh_cb;
            } else if (info.type == RMJ_ASSET_TEXTURE) {
                rmj_tex_image timg;
                mr = rmj_tex_load_image(fbytes, fsz, ed->alloc, &timg);
                if (!rmj_result_is_ok(mr) ||
                    (timg.format != RMJ_TEX_FMT_RGBA8_UNORM &&
                     timg.format != RMJ_TEX_FMT_RGBA8_SRGB) ||
                    timg.mip_count == 0U) {
                    if (rmj_result_is_ok(mr)) {
                        rmj_tex_image_destroy(&timg, ed->alloc);
                        mr = RMJ_ERR_UNSUPPORTED_VERSION;
                    }
                    rmj_free_aligned(NULL, fbytes, fsz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
                    res = mr;
                    break;
                }
                rmj_usize m0_sz = (rmj_usize)timg.mips[0].data_size;
                rmj_u8* m0_px = (rmj_u8*)rmj_alloc_aligned(
                    ed->alloc, m0_sz, 16U, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                rmj_texture_payload* tex = (rmj_texture_payload*)rmj_alloc_aligned(
                    ed->alloc, sizeof(rmj_texture_payload), _Alignof(rmj_texture_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                if (!m0_px || !tex) {
                    if (m0_px) rmj_free_aligned(ed->alloc, m0_px, m0_sz, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    if (tex) rmj_free_aligned(ed->alloc, tex, sizeof(rmj_texture_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    rmj_tex_image_destroy(&timg, ed->alloc);
                    rmj_free_aligned(NULL, fbytes, fsz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
                    res = RMJ_ERR_OUT_OF_MEMORY;
                    break;
                }
                memcpy(m0_px, timg.data + (rmj_usize)timg.mips[0].data_offset, m0_sz);
                tex->width = timg.width;
                tex->height = timg.height;
                tex->is_srgb = rmj_tex_format_is_srgb(timg.format);
                tex->pixels = m0_px;
                rmj_tex_image_destroy(&timg, ed->alloc);
                payload = tex;
                dfn = free_tex_cb;
            } else {
                rmj_material_payload* mat = (rmj_material_payload*)rmj_alloc_aligned(
                    ed->alloc, sizeof(rmj_material_payload), _Alignof(rmj_material_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                if (!mat) {
                    rmj_free_aligned(NULL, fbytes, fsz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
                    res = RMJ_ERR_OUT_OF_MEMORY;
                    break;
                }
                mr = load_mat_binary(fbytes, fsz, mat);
                if (!rmj_result_is_ok(mr)) {
                    rmj_free_aligned(ed->alloc, mat, sizeof(rmj_material_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    rmj_free_aligned(NULL, fbytes, fsz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
                    res = mr;
                    break;
                }
                payload = mat;
                dfn = free_mat_cb;
            }
            rmj_free_aligned(NULL, fbytes, fsz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);

            rmj_asset_h ah;
            mr = rmj_asset_register(assets, info.id, info.type, info.logical_key, &ah);
            if (!rmj_result_is_ok(mr)) {
                dfn(payload, ed->alloc);
                res = mr;
                break;
            }
            mr = rmj_asset_set_payload(assets, ah, payload, dfn);
            if (!rmj_result_is_ok(mr)) {
                (void)rmj_asset_unload(assets, ah);
                dfn(payload, ed->alloc);
                res = mr;
                break;
            }
            catalog[cat_count++] = info;
        }
    }
    rmj_free_aligned(NULL, raw, raw_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    if (!rmj_result_is_ok(res)) {
        for (rmj_u32 i = 0U; i < cat_count; ++i) {
            rmj_asset_h h = rmj_asset_find_by_id(assets, catalog[i].id);
            if (rmj_handle_is_valid(h.handle)) (void)rmj_asset_unload(assets, h);
        }
        return res;
    }
    *out_cat_count = cat_count;
    return RMJ_OK;
}

rmj_result rmj_editor_create(const rmj_editor_desc* desc, rmj_editor** out_ed) {
    if (!desc || !out_ed || desc->struct_size < sizeof(rmj_editor_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (desc->max_undo > 4096U) return RMJ_ERR_CAPACITY;
    *out_ed = NULL;
    rmj_result lr = rmj_log_init();
    if (!rmj_result_is_ok(lr)) return lr;
    rmj_result mr = rmj_memory_init();
    if (!rmj_result_is_ok(mr)) return mr;

    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_editor* ed = (rmj_editor*)rmj_alloc_aligned(a, sizeof(rmj_editor), _Alignof(rmj_editor),
                                                    RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
    if (!ed) return RMJ_ERR_OUT_OF_MEMORY;
    memset(ed, 0, sizeof(*ed));
    ed->alloc = a;
    ed->ent_cap = RMJ_ED_MAX_ENTITIES;
    ed->cat_cap = RMJ_ED_MAX_ASSETS;
    ed->max_undo = desc->max_undo ? desc->max_undo : 256U;
    ed->next_uuid = 1ULL;

    rmj_usize undo_bytes = 0U;
    if (!rmj_mul_size_checked(sizeof(rmj_ed_tx), (rmj_usize)ed->max_undo, &undo_bytes)) {
        rmj_editor_destroy(ed);
        return RMJ_ERR_CAPACITY;
    }
    ed->entities = (rmj_ed_ent_rec*)rmj_alloc_aligned(
        a, sizeof(rmj_ed_ent_rec) * (rmj_usize)ed->ent_cap, _Alignof(rmj_ed_ent_rec),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
    ed->catalog = (rmj_editor_asset_info*)rmj_alloc_aligned(
        a, sizeof(rmj_editor_asset_info) * (rmj_usize)ed->cat_cap, _Alignof(rmj_editor_asset_info),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
    ed->undo_stack = (rmj_ed_tx*)rmj_alloc_aligned(
        a, undo_bytes, _Alignof(rmj_ed_tx),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
    if (!ed->entities || !ed->catalog || !ed->undo_stack) {
        rmj_editor_destroy(ed);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(ed->entities, 0, sizeof(rmj_ed_ent_rec) * (rmj_usize)ed->ent_cap);
    memset(ed->catalog, 0, sizeof(rmj_editor_asset_info) * (rmj_usize)ed->cat_cap);
    memset(ed->undo_stack, 0, sizeof(rmj_ed_tx) * (rmj_usize)ed->max_undo);

    rmj_runtime_desc rtd = RMJ_DESC_INIT(rmj_runtime_desc);
    rtd.headless = true;
    rtd.worker_count = 1U;
    rtd.alloc = a;
    rmj_result r = rmj_runtime_create(&rtd, &ed->rt);
    if (!rmj_result_is_ok(r)) { rmj_editor_destroy(ed); return r; }

    r = rmj_reflect_create(a, 16U, &ed->reflect);
    if (!rmj_result_is_ok(r)) { rmj_editor_destroy(ed); return r; }

    rmj_asset_manager_desc amd = RMJ_DESC_INIT(rmj_asset_manager_desc);
    amd.alloc = a;
    amd.max_assets = ed->cat_cap;
    r = rmj_asset_manager_create(&amd, &ed->assets);
    if (!rmj_result_is_ok(r)) { rmj_editor_destroy(ed); return r; }

    rmj_asset_db_desc dbd = RMJ_DESC_INIT(rmj_asset_db_desc);
    dbd.alloc = a;
    dbd.max_records = ed->cat_cap;
    r = rmj_asset_db_create(&dbd, &ed->asset_db);
    if (!rmj_result_is_ok(r)) { rmj_editor_destroy(ed); return r; }

    rmj_asset_import_queue_desc iqd = RMJ_DESC_INIT(rmj_asset_import_queue_desc);
    iqd.alloc = a;
    iqd.jobs = rmj_runtime_jobs(ed->rt);
    iqd.max_tasks = RMJ_ED_MAX_ASYNC_IMPORTS;
    r = rmj_asset_import_queue_create(&iqd, &ed->import_queue);
    if (!rmj_result_is_ok(r)) { rmj_editor_destroy(ed); return r; }

    r = register_editor_reflection(ed);
    if (!rmj_result_is_ok(r)) { rmj_editor_destroy(ed); return r; }
    r = register_ecs_components(ed);
    if (!rmj_result_is_ok(r)) { rmj_editor_destroy(ed); return r; }

    rmj_system_desc psys = RMJ_DESC_INIT(rmj_system_desc);
    psys.name = "editor_pie_physics";
    psys.phase = RMJ_SIM_PHASE_PHYSICS;
    psys.fn = pie_physics_system;
    psys.user_data = ed;
    r = rmj_runtime_register_system(ed->rt, &psys);
    if (!rmj_result_is_ok(r)) { rmj_editor_destroy(ed); return r; }

    rmj_project_set_defaults(&ed->proj, "Untitled");
    *out_ed = ed;
    return RMJ_OK;
}

void rmj_editor_destroy(rmj_editor* ed) {
    if (!ed) return;
    /* Cancel & drain all background glTF import jobs before touching staged slots or runtime jobs */
    if (ed->import_queue) {
        rmj_asset_import_queue_destroy(ed->import_queue);
        ed->import_queue = NULL;
    }
    for (rmj_u32 i = 0U; i < RMJ_ED_MAX_ASYNC_IMPORTS; ++i) {
        if (ed->async_imps[i].has_staged) {
            rmj_gltf_import_result_destroy(&ed->async_imps[i].staged, ed->alloc);
            ed->async_imps[i].has_staged = false;
        }
        ed->async_imps[i].active = false;
    }
    if (ed->pie_active) (void)rmj_editor_pie_stop(ed);
    if (ed->pie_physics) {
        rmj_physics_destroy(ed->pie_physics);
        ed->pie_physics = NULL;
    }
    if (ed->pie_snapshot) {
        rmj_free_aligned(ed->alloc, ed->pie_snapshot, ed->pie_snapshot_len + 1U,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
        ed->pie_snapshot = NULL;
    }
    if (ed->undo_stack) {
        clear_undo_stack(ed);
        rmj_free_aligned(ed->alloc, ed->undo_stack, sizeof(rmj_ed_tx) * (rmj_usize)ed->max_undo,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
    }
    if (ed->ddc) {
        rmj_ddc_destroy(ed->ddc);
        ed->ddc = NULL;
    }
    if (ed->asset_db) {
        rmj_asset_db_destroy(ed->asset_db);
        ed->asset_db = NULL;
    }
    if (ed->assets) rmj_asset_manager_destroy(ed->assets);
    if (ed->reflect) rmj_reflect_destroy(ed->reflect);
    if (ed->rt) rmj_runtime_destroy(ed->rt);
    if (ed->catalog) {
        rmj_free_aligned(ed->alloc, ed->catalog, sizeof(rmj_editor_asset_info) * (rmj_usize)ed->cat_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
    }
    if (ed->entities) {
        rmj_free_aligned(ed->alloc, ed->entities, sizeof(rmj_ed_ent_rec) * (rmj_usize)ed->ent_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
    }
    rmj_free_aligned(ed->alloc, ed, sizeof(*ed), RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
}

static rmj_result ensure_parent_dir(const char* filepath) {
    char dir[RMJ_EDITOR_PATH_CAP];
    dir_of_path(filepath, dir, sizeof(dir));
    return rmj_platform_mkdir_p(dir);
}

static bool make_asset_db_path(const rmj_project_desc* proj, const char* project_dir,
                               char out_path[RMJ_EDITOR_PATH_CAP]) {
    const char* adir = (proj->asset_dir[0] && is_safe_rel_path(proj->asset_dir))
        ? proj->asset_dir : "assets";
    char db_rel[RMJ_EDITOR_PATH_CAP];
    return join_path(db_rel, sizeof(db_rel), adir, "assets.rmjdb") &&
           join_path(out_path, RMJ_EDITOR_PATH_CAP, project_dir, db_rel);
}

static void reopen_project_ddc(rmj_editor* ed, const char* project_dir) {
    if (ed->ddc) {
        rmj_ddc_destroy(ed->ddc);
        ed->ddc = NULL;
    }
    char ddc_dir[RMJ_EDITOR_PATH_CAP];
    if (!join_path(ddc_dir, sizeof(ddc_dir), project_dir, ".rmjddc")) return;
    rmj_ddc_desc dd = RMJ_DESC_INIT(rmj_ddc_desc);
    dd.alloc = ed->alloc;
    dd.cache_dir = ddc_dir;
    dd.max_bytes = RMJ_ED_DDC_MAX_BYTES;
    /* Read-only project folders gracefully run without DDC rather than failing open */
    if (!rmj_result_is_ok(rmj_ddc_create(&dd, &ed->ddc))) {
        ed->ddc = NULL;
    }
}

static bool has_active_async_imports(const rmj_editor* ed) {
    for (rmj_u32 i = 0U; i < RMJ_ED_MAX_ASYNC_IMPORTS; ++i) {
        if (ed->async_imps[i].active) return true;
    }
    return false;
}

rmj_result rmj_editor_new_project(rmj_editor* ed, const char* project_dir, const char* project_name) {
    if (!ed || !project_dir || !project_dir[0]) return RMJ_ERR_INVALID_ARG;
    if (ed->pie_active || has_active_async_imports(ed)) return RMJ_ERR_INVALID_STATE;

    rmj_project_desc new_proj;
    rmj_project_set_defaults(&new_proj, project_name);
    const char* adir = (new_proj.asset_dir[0] && is_safe_rel_path(new_proj.asset_dir))
        ? new_proj.asset_dir : "assets";
    const char* cdir = (new_proj.cooked_dir[0] && is_safe_rel_path(new_proj.cooked_dir))
        ? new_proj.cooked_dir : "cooked";

    char assets_dir[RMJ_EDITOR_PATH_CAP], cooked_dir[RMJ_EDITOR_PATH_CAP], scenes_dir[RMJ_EDITOR_PATH_CAP];
    char proj_file[RMJ_EDITOR_PATH_CAP], cat_rel[RMJ_EDITOR_PATH_CAP], cat_path[RMJ_EDITOR_PATH_CAP];
    char db_path[RMJ_EDITOR_PATH_CAP], scene_path[RMJ_EDITOR_PATH_CAP];
    if (!join_path(assets_dir, sizeof(assets_dir), project_dir, adir) ||
        !join_path(cooked_dir, sizeof(cooked_dir), project_dir, cdir) ||
        !join_path(scenes_dir, sizeof(scenes_dir), project_dir, "scenes") ||
        !join_path(proj_file, sizeof(proj_file), project_dir, "project.rmjproj") ||
        !join_path(cat_rel, sizeof(cat_rel), adir, "catalog.rmjcat") ||
        !join_path(cat_path, sizeof(cat_path), project_dir, cat_rel) ||
        !make_asset_db_path(&new_proj, project_dir, db_path) ||
        !join_path(scene_path, sizeof(scene_path), project_dir, new_proj.startup_scene)) {
        return RMJ_ERR_CAPACITY;
    }

    rmj_result r = rmj_platform_mkdir_p(project_dir);
    if (rmj_result_is_ok(r)) r = rmj_platform_mkdir_p(assets_dir);
    if (rmj_result_is_ok(r)) r = rmj_platform_mkdir_p(cooked_dir);
    if (rmj_result_is_ok(r)) r = rmj_platform_mkdir_p(scenes_dir);
    if (rmj_result_is_ok(r)) r = ensure_parent_dir(scene_path);
    if (!rmj_result_is_ok(r)) return r;

    rmj_asset_manager* fresh_assets = NULL;
    rmj_asset_manager_desc amd = RMJ_DESC_INIT(rmj_asset_manager_desc);
    amd.alloc = ed->alloc;
    amd.max_assets = ed->cat_cap;
    r = rmj_asset_manager_create(&amd, &fresh_assets);
    if (!rmj_result_is_ok(r)) return r;

    rmj_asset_db* fresh_db = NULL;
    rmj_asset_db_desc dbd = RMJ_DESC_INIT(rmj_asset_db_desc);
    dbd.alloc = ed->alloc;
    dbd.max_records = ed->cat_cap;
    r = rmj_asset_db_create(&dbd, &fresh_db);
    if (!rmj_result_is_ok(r)) {
        rmj_asset_manager_destroy(fresh_assets);
        return r;
    }

    r = rmj_project_save_file(&new_proj, proj_file);
    if (rmj_result_is_ok(r)) r = rmj_platform_write_file_atomic(cat_path, "RMJCAT 1\n", 9U);
    if (rmj_result_is_ok(r)) r = rmj_asset_db_save_file(fresh_db, db_path);
    if (rmj_result_is_ok(r)) r = rmj_platform_write_file_atomic(scene_path, "RMJSCENE 1\n", 11U);
    if (!rmj_result_is_ok(r)) {
        rmj_asset_db_destroy(fresh_db);
        rmj_asset_manager_destroy(fresh_assets);
        return r;
    }

    clear_scene_entities(ed);
    if (ed->assets) rmj_asset_manager_destroy(ed->assets);
    ed->assets = fresh_assets;
    ed->cat_count = 0U;
    clear_undo_stack(ed);
    if (ed->asset_db) rmj_asset_db_destroy(ed->asset_db);
    ed->asset_db = fresh_db;
    ed->next_uuid = 1ULL;
    ed->proj = new_proj;
    copy_str(ed->project_dir, sizeof(ed->project_dir), project_dir);
    copy_str(ed->project_file, sizeof(ed->project_file), proj_file);
    ed->has_project = true;
    reopen_project_ddc(ed, project_dir);
    return RMJ_OK;
}

rmj_result rmj_editor_open_project(rmj_editor* ed, const char* project_file) {
    if (!ed || !project_file || !project_file[0]) return RMJ_ERR_INVALID_ARG;
    if (ed->pie_active || has_active_async_imports(ed)) return RMJ_ERR_INVALID_STATE;

    rmj_project_desc loaded;
    rmj_result r = rmj_project_load_file(project_file, &loaded);
    if (!rmj_result_is_ok(r)) return r;

    char new_dir[RMJ_EDITOR_PATH_CAP];
    dir_of_path(project_file, new_dir, sizeof(new_dir));

    char scene_path[RMJ_EDITOR_PATH_CAP];
    char db_path[RMJ_EDITOR_PATH_CAP];
    if (!join_path(scene_path, sizeof(scene_path), new_dir, loaded.startup_scene) ||
        !make_asset_db_path(&loaded, new_dir, db_path)) {
        return RMJ_ERR_CAPACITY;
    }

    staged_ent* staged = NULL;
    rmj_u32 staged_count = 0U, staged_cap = 0U;
    rmj_u64 max_uuid = 0ULL;
    rmj_u8* sraw = NULL;
    rmj_usize ssz = 0U;
    rmj_result sr = rmj_platform_read_file_all(scene_path, RMJ_ED_SCENE_MAX_BYTES, &sraw, &ssz);
    if (sr != RMJ_ERR_NOT_FOUND) {
        if (!rmj_result_is_ok(sr)) return sr;
        if (!sraw || ssz == 0U) {
            if (sraw) rmj_free_aligned(NULL, sraw, ssz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
            return RMJ_ERR_CORRUPT_DATA;
        }
        r = parse_staged_scene(ed, (const char*)sraw, ssz, &staged, &staged_count, &staged_cap, &max_uuid);
        rmj_free_aligned(NULL, sraw, ssz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        if (!rmj_result_is_ok(r)) return r;
    }

    rmj_asset_manager* tmp_assets = NULL;
    rmj_asset_manager_desc amd = RMJ_DESC_INIT(rmj_asset_manager_desc);
    amd.alloc = ed->alloc;
    amd.max_assets = ed->cat_cap;
    r = rmj_asset_manager_create(&amd, &tmp_assets);
    if (!rmj_result_is_ok(r)) {
        free_staged_ents(ed->alloc, staged, staged_cap);
        return r;
    }

    rmj_asset_db* tmp_db = NULL;
    rmj_asset_db_desc dbd = RMJ_DESC_INIT(rmj_asset_db_desc);
    dbd.alloc = ed->alloc;
    dbd.max_records = ed->cat_cap;
    r = rmj_asset_db_create(&dbd, &tmp_db);
    if (!rmj_result_is_ok(r)) {
        rmj_asset_manager_destroy(tmp_assets);
        free_staged_ents(ed->alloc, staged, staged_cap);
        return r;
    }
    rmj_result dbr = rmj_asset_db_load_file(tmp_db, db_path);
    if (dbr != RMJ_OK && dbr != RMJ_ERR_NOT_FOUND) {
        rmj_asset_db_destroy(tmp_db);
        rmj_asset_manager_destroy(tmp_assets);
        free_staged_ents(ed->alloc, staged, staged_cap);
        return dbr;
    }

    rmj_editor_asset_info* tmp_cat = (rmj_editor_asset_info*)rmj_alloc_aligned(
        ed->alloc, sizeof(rmj_editor_asset_info) * (rmj_usize)ed->cat_cap, _Alignof(rmj_editor_asset_info),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
    if (!tmp_cat) {
        rmj_asset_db_destroy(tmp_db);
        rmj_asset_manager_destroy(tmp_assets);
        free_staged_ents(ed->alloc, staged, staged_cap);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(tmp_cat, 0, sizeof(rmj_editor_asset_info) * (rmj_usize)ed->cat_cap);

    rmj_u32 tmp_cat_count = 0U;
    r = load_catalog_into(ed, &loaded, new_dir, tmp_assets, tmp_cat, &tmp_cat_count);
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(ed->alloc, tmp_cat, sizeof(rmj_editor_asset_info) * (rmj_usize)ed->cat_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
        rmj_asset_db_destroy(tmp_db);
        rmj_asset_manager_destroy(tmp_assets);
        free_staged_ents(ed->alloc, staged, staged_cap);
        return r;
    }

    /* Back up live scene so a failed apply_staged_scene never leaves the editor cleared */
    char* live_backup = NULL;
    rmj_usize live_blen = 0U;
    r = serialize_scene_text(ed, &live_backup, &live_blen);
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(ed->alloc, tmp_cat, sizeof(rmj_editor_asset_info) * (rmj_usize)ed->cat_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
        rmj_asset_db_destroy(tmp_db);
        rmj_asset_manager_destroy(tmp_assets);
        free_staged_ents(ed->alloc, staged, staged_cap);
        return r;
    }

    rmj_u64 saved_next_uuid = ed->next_uuid;
    ed->next_uuid = 1ULL;
    r = apply_staged_scene(ed, staged, staged_count, max_uuid);
    free_staged_ents(ed->alloc, staged, staged_cap);
    if (!rmj_result_is_ok(r)) {
        (void)load_scene_from_text(ed, live_backup, live_blen);
        rmj_free_aligned(ed->alloc, live_backup, live_blen + 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
        ed->next_uuid = saved_next_uuid;
        rmj_free_aligned(ed->alloc, tmp_cat, sizeof(rmj_editor_asset_info) * (rmj_usize)ed->cat_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
        rmj_asset_db_destroy(tmp_db);
        rmj_asset_manager_destroy(tmp_assets);
        return r;
    }
    rmj_free_aligned(ed->alloc, live_backup, live_blen + 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);

    rmj_asset_manager* old_assets = ed->assets;
    rmj_asset_db* old_db = ed->asset_db;
    rmj_editor_asset_info* old_cat = ed->catalog;
    ed->assets = tmp_assets;
    ed->asset_db = tmp_db;
    ed->catalog = tmp_cat;
    ed->cat_count = tmp_cat_count;
    ed->proj = loaded;
    copy_str(ed->project_file, sizeof(ed->project_file), project_file);
    copy_str(ed->project_dir, sizeof(ed->project_dir), new_dir);
    ed->has_project = true;
    clear_undo_stack(ed);
    reopen_project_ddc(ed, new_dir);

    if (old_db) rmj_asset_db_destroy(old_db);
    if (old_assets) rmj_asset_manager_destroy(old_assets);
    if (old_cat) {
        rmj_free_aligned(ed->alloc, old_cat, sizeof(rmj_editor_asset_info) * (rmj_usize)ed->cat_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
    }
    return RMJ_OK;
}

rmj_result rmj_editor_save_project(rmj_editor* ed) {
    if (!ed || !ed->has_project) return RMJ_ERR_INVALID_STATE;
    if (ed->pie_active) return RMJ_ERR_INVALID_STATE;

    const char* adir = (ed->proj.asset_dir[0] && is_safe_rel_path(ed->proj.asset_dir))
        ? ed->proj.asset_dir : "assets";
    char cat_rel[RMJ_EDITOR_PATH_CAP], cat_path[RMJ_EDITOR_PATH_CAP];
    char db_path[RMJ_EDITOR_PATH_CAP], scene_path[RMJ_EDITOR_PATH_CAP];
    if (!join_path(cat_rel, sizeof(cat_rel), adir, "catalog.rmjcat") ||
        !join_path(cat_path, sizeof(cat_path), ed->project_dir, cat_rel) ||
        !make_asset_db_path(&ed->proj, ed->project_dir, db_path) ||
        !join_path(scene_path, sizeof(scene_path), ed->project_dir, ed->proj.startup_scene)) {
        return RMJ_ERR_CAPACITY;
    }

    rmj_result r = ensure_parent_dir(ed->project_file);
    if (rmj_result_is_ok(r)) r = ensure_parent_dir(cat_path);
    if (rmj_result_is_ok(r)) r = ensure_parent_dir(scene_path);
    if (!rmj_result_is_ok(r)) return r;

    char* stxt = NULL;
    rmj_usize slen = 0U;
    r = serialize_scene_text(ed, &stxt, &slen);
    if (!rmj_result_is_ok(r)) return r;

    r = rmj_project_save_file(&ed->proj, ed->project_file);
    if (rmj_result_is_ok(r)) r = save_catalog(ed);
    if (rmj_result_is_ok(r) && ed->asset_db) {
        r = rmj_asset_db_save_file(ed->asset_db, db_path);
    }
    if (rmj_result_is_ok(r)) {
        r = rmj_platform_write_file_atomic(scene_path, stxt, slen);
    }
    rmj_free_aligned(ed->alloc, stxt, slen + 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
    return r;
}

rmj_result rmj_editor_load_scene(rmj_editor* ed, const char* scene_file) {
    if (!ed || !scene_file || !scene_file[0]) return RMJ_ERR_INVALID_ARG;
    if (ed->pie_active) return RMJ_ERR_INVALID_STATE;
    rmj_u8* raw = NULL;
    rmj_usize sz = 0U;
    rmj_result r = rmj_platform_read_file_all(scene_file, RMJ_ED_SCENE_MAX_BYTES, &raw, &sz);
    if (!rmj_result_is_ok(r)) return r;
    if (!raw || sz == 0U) {
        if (raw) rmj_free_aligned(NULL, raw, sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        return RMJ_ERR_CORRUPT_DATA;
    }

    char* backup = NULL;
    rmj_usize blen = 0U;
    rmj_result br = serialize_scene_text(ed, &backup, &blen);
    if (!rmj_result_is_ok(br)) {
        rmj_free_aligned(NULL, raw, sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        return br;
    }

    r = load_scene_from_text(ed, (const char*)raw, sz);
    rmj_free_aligned(NULL, raw, sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    if (rmj_result_is_ok(r)) {
        clear_undo_stack(ed);
    } else {
        (void)load_scene_from_text(ed, backup, blen);
    }
    rmj_free_aligned(ed->alloc, backup, blen + 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
    return r;
}

typedef struct imp_rollback_rec {
    rmj_asset_id   id;
    rmj_asset_type type;
    char           path[RMJ_EDITOR_PATH_CAP];
    bool           added_entry;
    bool           replaced_entry;
    rmj_u8*        old_bytes;
    rmj_usize      old_size;
} imp_rollback_rec;

static void free_rollback_recs(imp_rollback_rec* recs, rmj_u32 count) {
    if (!recs) return;
    for (rmj_u32 i = 0U; i < count; ++i) {
        if (recs[i].old_bytes) {
            rmj_free_aligned(NULL, recs[i].old_bytes, recs[i].old_size,
                             RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
            recs[i].old_bytes = NULL;
            recs[i].old_size = 0U;
        }
    }
}

static rmj_result tex_v2_extract_mip0(const rmj_u8* cooked, rmj_usize cooked_sz,
                                      const rmj_allocator* alloc,
                                      rmj_texture_payload** out_tex);

static void rollback_import(rmj_editor* ed, imp_rollback_rec* recs, rmj_u32 count) {
    for (rmj_u32 i = count; i > 0U; --i) {
        imp_rollback_rec* rr = &recs[i - 1U];
        if (rr->added_entry) {
            rmj_asset_h h = rmj_asset_find_by_id(ed->assets, rr->id);
            if (rmj_handle_is_valid(h.handle)) (void)rmj_asset_unload(ed->assets, h);
            for (rmj_u32 ci = 0U; ci < ed->cat_count; ++ci) {
                if (ed->catalog[ci].id.value == rr->id.value) {
                    ed->catalog[ci] = ed->catalog[--ed->cat_count];
                    break;
                }
            }
            if (rr->path[0]) (void)remove(rr->path);
        } else if (rr->replaced_entry && rr->old_bytes && rr->old_size > 0U) {
            if (rr->path[0]) {
                (void)rmj_platform_write_file_atomic(rr->path, rr->old_bytes, rr->old_size);
            }
            rmj_asset_h h = rmj_asset_find_by_id(ed->assets, rr->id);
            if (rmj_handle_is_valid(h.handle)) {
                if (rr->type == RMJ_ASSET_TEXTURE) {
                    rmj_texture_payload* old_t = NULL;
                    if (rmj_result_is_ok(tex_v2_extract_mip0(rr->old_bytes, rr->old_size, ed->alloc, &old_t))) {
                        if (!rmj_result_is_ok(rmj_asset_set_payload(ed->assets, h, old_t, free_tex_cb))) {
                            free_tex_cb(old_t, ed->alloc);
                        }
                    }
                } else if (rr->type == RMJ_ASSET_MATERIAL) {
                    rmj_material_payload* old_m = (rmj_material_payload*)rmj_alloc_aligned(
                        ed->alloc, sizeof(rmj_material_payload), _Alignof(rmj_material_payload),
                        RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    if (old_m) {
                        if (rmj_result_is_ok(load_mat_binary(rr->old_bytes, rr->old_size, old_m)) &&
                            rmj_result_is_ok(rmj_asset_set_payload(ed->assets, h, old_m, free_mat_cb))) {
                            /* restored */
                        } else {
                            free_mat_cb(old_m, ed->alloc);
                        }
                    }
                } else if (rr->type == RMJ_ASSET_MESH) {
                    rmj_mesh_payload* old_mesh = (rmj_mesh_payload*)rmj_alloc_aligned(
                        ed->alloc, sizeof(rmj_mesh_payload), _Alignof(rmj_mesh_payload),
                        RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                    if (old_mesh) {
                        if (rmj_result_is_ok(rmj_mesh_load_cooked_binary(rr->old_bytes, rr->old_size, ed->alloc, old_mesh))) {
                            if (!rmj_result_is_ok(rmj_asset_set_payload(ed->assets, h, old_mesh, free_mesh_cb))) {
                                free_mesh_cb(old_mesh, ed->alloc);
                            }
                        } else {
                            rmj_free_aligned(ed->alloc, old_mesh, sizeof(rmj_mesh_payload),
                                             RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
                        }
                    }
                }
            }
        }
    }
}

static rmj_result check_asset_slot(const rmj_editor* ed, const char* base_key, const char* suffix,
                                   rmj_asset_type expected_type, rmj_u32* io_new_slots) {
    char key[RMJ_ASSET_NAME_CAP];
    int kn = snprintf(key, sizeof(key), "%s%s", base_key, suffix);
    if (kn < 0 || (rmj_usize)kn >= sizeof(key)) return RMJ_ERR_CAPACITY;
    rmj_asset_id id = rmj_asset_id_from_key(key);
    if (id.value == 0ULL) return RMJ_ERR_INVALID_ARG;
    rmj_asset_h existing = rmj_asset_find_by_id(ed->assets, id);
    if (rmj_handle_is_valid(existing.handle)) {
        if (rmj_asset_get_type(ed->assets, existing) != expected_type ||
            rmj_asset_get_ref_count(ed->assets, existing) > 0U) {
            return RMJ_ERR_INVALID_STATE;
        }
    } else {
        (*io_new_slots)++;
    }
    return RMJ_OK;
}

static rmj_u64 hash_bytes_fnv1a64(const rmj_u8* data, rmj_usize size) {
    if (!data || size == 0U) return 0ULL;
    rmj_u64 h = 14695981039346656037ULL;
    for (rmj_usize i = 0U; i < size; ++i) {
        h ^= (rmj_u64)data[i];
        h *= 1099511628211ULL;
    }
    return h ? h : 1ULL;
}

static rmj_result tex_v2_extract_mip0(const rmj_u8* cooked, rmj_usize cooked_sz,
                                      const rmj_allocator* alloc,
                                      rmj_texture_payload** out_tex) {
    *out_tex = NULL;
    rmj_tex_image timg;
    rmj_result r = rmj_tex_load_image(cooked, cooked_sz, alloc, &timg);
    if (!rmj_result_is_ok(r)) return r;
    if ((timg.format != RMJ_TEX_FMT_RGBA8_UNORM &&
         timg.format != RMJ_TEX_FMT_RGBA8_SRGB) || timg.mip_count == 0U) {
        rmj_tex_image_destroy(&timg, alloc);
        return RMJ_ERR_UNSUPPORTED_VERSION;
    }
    rmj_usize m0_sz = (rmj_usize)timg.mips[0].data_size;
    rmj_u8* m0_px = (rmj_u8*)rmj_alloc_aligned(alloc, m0_sz, 16U, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    rmj_texture_payload* tex = (rmj_texture_payload*)rmj_alloc_aligned(
        alloc, sizeof(rmj_texture_payload), _Alignof(rmj_texture_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    if (!m0_px || !tex) {
        if (m0_px) rmj_free_aligned(alloc, m0_px, m0_sz, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        if (tex) rmj_free_aligned(alloc, tex, sizeof(rmj_texture_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        rmj_tex_image_destroy(&timg, alloc);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memcpy(m0_px, timg.data + (rmj_usize)timg.mips[0].data_offset, m0_sz);
    tex->width = timg.width;
    tex->height = timg.height;
    tex->is_srgb = rmj_tex_format_is_srgb(timg.format);
    tex->pixels = m0_px;
    rmj_tex_image_destroy(&timg, alloc);
    *out_tex = tex;
    return RMJ_OK;
}

static rmj_result backup_existing_file(const char* path, rmj_u8** out_buf, rmj_usize* out_sz) {
    *out_buf = NULL;
    *out_sz = 0U;
    rmj_result r = rmj_platform_read_file_all(path, RMJ_ED_COOKED_MAX_BYTES, out_buf, out_sz);
    if (r == RMJ_ERR_NOT_FOUND) return RMJ_OK;
    return r;
}

static rmj_result register_or_replace_tex(rmj_editor* ed, const char* base_key, const char* suffix,
                                          rmj_u64 source_hash, const rmj_texture_payload* src,
                                          rmj_asset_id* out_id, imp_rollback_rec* out_rb) {
    *out_id = RMJ_ASSET_ID_INVALID;
    if (out_rb) memset(out_rb, 0, sizeof(*out_rb));
    char key[RMJ_ASSET_NAME_CAP];
    int kn = snprintf(key, sizeof(key), "%s%s", base_key, suffix);
    if (kn < 0 || (rmj_usize)kn >= sizeof(key)) return RMJ_ERR_CAPACITY;
    rmj_asset_id tid = rmj_asset_id_from_key(key);
    if (tid.value == 0ULL) return RMJ_ERR_INVALID_ARG;

    rmj_asset_h existing = rmj_asset_find_by_id(ed->assets, tid);
    if (rmj_handle_is_valid(existing.handle)) {
        if (rmj_asset_get_type(ed->assets, existing) != RMJ_ASSET_TEXTURE ||
            rmj_asset_get_ref_count(ed->assets, existing) > 0U) {
            return RMJ_ERR_INVALID_STATE;
        }
    } else if (ed->cat_count >= ed->cat_cap) {
        return RMJ_ERR_CAPACITY;
    }

    rmj_u8* cooked = NULL;
    rmj_usize cooked_sz = 0U;
    bool from_ddc = false;
    rmj_texture_payload* tex = NULL;
    rmj_ddc_key dkey = rmj_ddc_compute_key(source_hash, RMJ_COOKED_TEX_VERSION_V2,
                                           (rmj_u32)RMJ_ASSET_TEXTURE, tid.value);
    rmj_result r = RMJ_OK;
    if (source_hash != 0ULL && ed->ddc &&
        rmj_result_is_ok(rmj_ddc_get(ed->ddc, dkey, &cooked, &cooked_sz))) {
        if (rmj_result_is_ok(tex_v2_extract_mip0(cooked, cooked_sz, ed->alloc, &tex))) {
            from_ddc = true;
        } else {
            rmj_ddc_free_buffer(ed->ddc, cooked, cooked_sz);
            cooked = NULL; cooked_sz = 0U;
            (void)rmj_ddc_remove(ed->ddc, dkey);
        }
    }
    if (!from_ddc) {
        rmj_tex_image mip_img;
        r = rmj_tex_generate_mips_rgba8(ed->alloc, src, &mip_img);
        if (!rmj_result_is_ok(r)) return r;
        r = rmj_tex_cook_image(&mip_img, ed->alloc, &cooked, &cooked_sz);
        rmj_tex_image_destroy(&mip_img, ed->alloc);
        if (!rmj_result_is_ok(r)) return r;
        r = tex_v2_extract_mip0(cooked, cooked_sz, ed->alloc, &tex);
        if (!rmj_result_is_ok(r)) {
            rmj_free_aligned(ed->alloc, cooked, cooked_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
            return r;
        }
        if (source_hash != 0ULL && ed->ddc) {
            (void)rmj_ddc_put(ed->ddc, dkey, cooked, cooked_sz);
        }
    }

    const char* cdir = (ed->proj.cooked_dir[0] && is_safe_rel_path(ed->proj.cooked_dir))
        ? ed->proj.cooked_dir : "cooked";
    char fname[64];
    int rn = snprintf(fname, sizeof(fname), "%016llx.rmjtex", (unsigned long long)tid.value);
    char rel_cooked[RMJ_EDITOR_PATH_CAP];
    char full_cooked[RMJ_EDITOR_PATH_CAP];
    if (rn < 0 || (rmj_usize)rn >= sizeof(fname) ||
        !join_path(rel_cooked, sizeof(rel_cooked), cdir, fname) ||
        !join_path(full_cooked, sizeof(full_cooked), ed->project_dir, rel_cooked)) {
        free_tex_cb(tex, ed->alloc);
        if (from_ddc) rmj_ddc_free_buffer(ed->ddc, cooked, cooked_sz);
        else rmj_free_aligned(ed->alloc, cooked, cooked_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
        return RMJ_ERR_CAPACITY;
    }

    rmj_u8* old_bytes = NULL;
    rmj_usize old_sz = 0U;
    if (rmj_handle_is_valid(existing.handle)) {
        r = backup_existing_file(full_cooked, &old_bytes, &old_sz);
        if (!rmj_result_is_ok(r)) {
            free_tex_cb(tex, ed->alloc);
            if (from_ddc) rmj_ddc_free_buffer(ed->ddc, cooked, cooked_sz);
            else rmj_free_aligned(ed->alloc, cooked, cooked_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
            return r;
        }
    }

    r = rmj_platform_write_file_atomic(full_cooked, cooked, cooked_sz);
    if (from_ddc) rmj_ddc_free_buffer(ed->ddc, cooked, cooked_sz);
    else rmj_free_aligned(ed->alloc, cooked, cooked_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    if (!rmj_result_is_ok(r)) {
        if (old_bytes) rmj_free_aligned(NULL, old_bytes, old_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        free_tex_cb(tex, ed->alloc);
        return r;
    }

    if (rmj_handle_is_valid(existing.handle)) {
        r = rmj_asset_set_payload(ed->assets, existing, tex, free_tex_cb);
        if (!rmj_result_is_ok(r)) {
            if (old_bytes && old_sz > 0U) {
                (void)rmj_platform_write_file_atomic(full_cooked, old_bytes, old_sz);
            }
            if (old_bytes) rmj_free_aligned(NULL, old_bytes, old_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
            free_tex_cb(tex, ed->alloc);
            return r;
        }
        if (out_rb) {
            out_rb->id = tid;
            out_rb->type = RMJ_ASSET_TEXTURE;
            copy_str(out_rb->path, sizeof(out_rb->path), full_cooked);
            out_rb->replaced_entry = true;
            out_rb->old_bytes = old_bytes;
            out_rb->old_size = old_sz;
        } else if (old_bytes) {
            rmj_free_aligned(NULL, old_bytes, old_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        }
    } else {
        rmj_asset_h ah;
        r = rmj_asset_register(ed->assets, tid, RMJ_ASSET_TEXTURE, key, &ah);
        if (!rmj_result_is_ok(r)) {
            (void)remove(full_cooked);
            free_tex_cb(tex, ed->alloc);
            return r;
        }
        r = rmj_asset_set_payload(ed->assets, ah, tex, free_tex_cb);
        if (!rmj_result_is_ok(r)) {
            (void)rmj_asset_unload(ed->assets, ah);
            (void)remove(full_cooked);
            free_tex_cb(tex, ed->alloc);
            return r;
        }
        rmj_editor_asset_info* ci = &ed->catalog[ed->cat_count++];
        memset(ci, 0, sizeof(*ci));
        ci->id = tid;
        ci->type = RMJ_ASSET_TEXTURE;
        copy_str(ci->logical_key, sizeof(ci->logical_key), key);
        copy_str(ci->cooked_rel_path, sizeof(ci->cooked_rel_path), rel_cooked);
        if (out_rb) {
            out_rb->id = tid;
            out_rb->type = RMJ_ASSET_TEXTURE;
            copy_str(out_rb->path, sizeof(out_rb->path), full_cooked);
            out_rb->added_entry = true;
        }
    }
    *out_id = tid;
    return RMJ_OK;
}

static rmj_result register_or_replace_mat(rmj_editor* ed, const char* base_key, const char* suffix,
                                          rmj_u64 source_hash, const rmj_material_payload* src,
                                          rmj_asset_id* out_id, imp_rollback_rec* out_rb) {
    *out_id = RMJ_ASSET_ID_INVALID;
    if (out_rb) memset(out_rb, 0, sizeof(*out_rb));
    char key[RMJ_ASSET_NAME_CAP];
    int kn = snprintf(key, sizeof(key), "%s%s", base_key, suffix);
    if (kn < 0 || (rmj_usize)kn >= sizeof(key)) return RMJ_ERR_CAPACITY;
    rmj_asset_id mid = rmj_asset_id_from_key(key);
    if (mid.value == 0ULL) return RMJ_ERR_INVALID_ARG;

    rmj_asset_h existing = rmj_asset_find_by_id(ed->assets, mid);
    if (rmj_handle_is_valid(existing.handle)) {
        if (rmj_asset_get_type(ed->assets, existing) != RMJ_ASSET_MATERIAL ||
            rmj_asset_get_ref_count(ed->assets, existing) > 0U) {
            return RMJ_ERR_INVALID_STATE;
        }
    } else if (ed->cat_count >= ed->cat_cap) {
        return RMJ_ERR_CAPACITY;
    }

    rmj_u8* cooked = NULL;
    rmj_usize cooked_sz = 0U;
    bool from_ddc = false;
    rmj_material_payload* mat = (rmj_material_payload*)rmj_alloc_aligned(
        ed->alloc, sizeof(rmj_material_payload), _Alignof(rmj_material_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    if (!mat) return RMJ_ERR_OUT_OF_MEMORY;

    rmj_ddc_key dkey = rmj_ddc_compute_key(source_hash, RMJ_ED_MAT_VER,
                                           (rmj_u32)RMJ_ASSET_MATERIAL, mid.value);
    rmj_result r = RMJ_OK;
    if (source_hash != 0ULL && ed->ddc &&
        rmj_result_is_ok(rmj_ddc_get(ed->ddc, dkey, &cooked, &cooked_sz))) {
        if (rmj_result_is_ok(load_mat_binary(cooked, cooked_sz, mat))) {
            from_ddc = true;
        } else {
            rmj_ddc_free_buffer(ed->ddc, cooked, cooked_sz);
            cooked = NULL; cooked_sz = 0U;
            (void)rmj_ddc_remove(ed->ddc, dkey);
        }
    }
    if (!from_ddc) {
        r = cook_mat_binary(src, ed->alloc, &cooked, &cooked_sz);
        if (!rmj_result_is_ok(r)) { free_mat_cb(mat, ed->alloc); return r; }
        r = load_mat_binary(cooked, cooked_sz, mat);
        if (!rmj_result_is_ok(r)) {
            free_mat_cb(mat, ed->alloc);
            rmj_free_aligned(ed->alloc, cooked, cooked_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
            return r;
        }
        if (source_hash != 0ULL && ed->ddc) {
            (void)rmj_ddc_put(ed->ddc, dkey, cooked, cooked_sz);
        }
    }

    const char* cdir = (ed->proj.cooked_dir[0] && is_safe_rel_path(ed->proj.cooked_dir))
        ? ed->proj.cooked_dir : "cooked";
    char fname[64];
    int rn = snprintf(fname, sizeof(fname), "%016llx.rmjmat", (unsigned long long)mid.value);
    char rel_cooked[RMJ_EDITOR_PATH_CAP];
    char full_cooked[RMJ_EDITOR_PATH_CAP];
    if (rn < 0 || (rmj_usize)rn >= sizeof(fname) ||
        !join_path(rel_cooked, sizeof(rel_cooked), cdir, fname) ||
        !join_path(full_cooked, sizeof(full_cooked), ed->project_dir, rel_cooked)) {
        free_mat_cb(mat, ed->alloc);
        if (from_ddc) rmj_ddc_free_buffer(ed->ddc, cooked, cooked_sz);
        else rmj_free_aligned(ed->alloc, cooked, cooked_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
        return RMJ_ERR_CAPACITY;
    }

    rmj_u8* old_bytes = NULL;
    rmj_usize old_sz = 0U;
    if (rmj_handle_is_valid(existing.handle)) {
        r = backup_existing_file(full_cooked, &old_bytes, &old_sz);
        if (!rmj_result_is_ok(r)) {
            free_mat_cb(mat, ed->alloc);
            if (from_ddc) rmj_ddc_free_buffer(ed->ddc, cooked, cooked_sz);
            else rmj_free_aligned(ed->alloc, cooked, cooked_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
            return r;
        }
    }

    r = rmj_platform_write_file_atomic(full_cooked, cooked, cooked_sz);
    if (from_ddc) rmj_ddc_free_buffer(ed->ddc, cooked, cooked_sz);
    else rmj_free_aligned(ed->alloc, cooked, cooked_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    if (!rmj_result_is_ok(r)) {
        if (old_bytes) rmj_free_aligned(NULL, old_bytes, old_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        free_mat_cb(mat, ed->alloc);
        return r;
    }

    if (rmj_handle_is_valid(existing.handle)) {
        r = rmj_asset_set_payload(ed->assets, existing, mat, free_mat_cb);
        if (!rmj_result_is_ok(r)) {
            if (old_bytes && old_sz > 0U) {
                (void)rmj_platform_write_file_atomic(full_cooked, old_bytes, old_sz);
            }
            if (old_bytes) rmj_free_aligned(NULL, old_bytes, old_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
            free_mat_cb(mat, ed->alloc);
            return r;
        }
        if (out_rb) {
            out_rb->id = mid;
            out_rb->type = RMJ_ASSET_MATERIAL;
            copy_str(out_rb->path, sizeof(out_rb->path), full_cooked);
            out_rb->replaced_entry = true;
            out_rb->old_bytes = old_bytes;
            out_rb->old_size = old_sz;
        } else if (old_bytes) {
            rmj_free_aligned(NULL, old_bytes, old_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        }
    } else {
        rmj_asset_h ah;
        r = rmj_asset_register(ed->assets, mid, RMJ_ASSET_MATERIAL, key, &ah);
        if (!rmj_result_is_ok(r)) {
            (void)remove(full_cooked);
            free_mat_cb(mat, ed->alloc);
            return r;
        }
        r = rmj_asset_set_payload(ed->assets, ah, mat, free_mat_cb);
        if (!rmj_result_is_ok(r)) {
            (void)rmj_asset_unload(ed->assets, ah);
            (void)remove(full_cooked);
            free_mat_cb(mat, ed->alloc);
            return r;
        }
        rmj_editor_asset_info* ci = &ed->catalog[ed->cat_count++];
        memset(ci, 0, sizeof(*ci));
        ci->id = mid;
        ci->type = RMJ_ASSET_MATERIAL;
        copy_str(ci->logical_key, sizeof(ci->logical_key), key);
        copy_str(ci->cooked_rel_path, sizeof(ci->cooked_rel_path), rel_cooked);
        if (out_rb) {
            out_rb->id = mid;
            out_rb->type = RMJ_ASSET_MATERIAL;
            copy_str(out_rb->path, sizeof(out_rb->path), full_cooked);
            out_rb->added_entry = true;
        }
    }
    *out_id = mid;
    return RMJ_OK;
}

static rmj_result register_or_replace_mesh(rmj_editor* ed, const char* base_key, const char* suffix,
                                           rmj_u64 source_hash, const rmj_mesh_payload* src,
                                           rmj_asset_id* out_id, rmj_aabb* out_bounds,
                                           imp_rollback_rec* out_rb) {
    *out_id = RMJ_ASSET_ID_INVALID;
    if (out_rb) memset(out_rb, 0, sizeof(*out_rb));
    char key[RMJ_ASSET_NAME_CAP];
    int kn = snprintf(key, sizeof(key), "%s%s", base_key, suffix);
    if (kn < 0 || (rmj_usize)kn >= sizeof(key)) return RMJ_ERR_CAPACITY;
    rmj_asset_id id = rmj_asset_id_from_key(key);
    if (id.value == 0ULL) return RMJ_ERR_INVALID_ARG;

    rmj_asset_h existing = rmj_asset_find_by_id(ed->assets, id);
    if (rmj_handle_is_valid(existing.handle)) {
        if (rmj_asset_get_type(ed->assets, existing) != RMJ_ASSET_MESH ||
            rmj_asset_get_ref_count(ed->assets, existing) > 0U) {
            return RMJ_ERR_INVALID_STATE;
        }
    } else if (ed->cat_count >= ed->cat_cap) {
        return RMJ_ERR_CAPACITY;
    }

    rmj_u8* cooked = NULL;
    rmj_usize cooked_sz = 0U;
    bool from_ddc = false;
    rmj_mesh_payload* mesh = (rmj_mesh_payload*)rmj_alloc_aligned(
        ed->alloc, sizeof(rmj_mesh_payload), _Alignof(rmj_mesh_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    if (!mesh) return RMJ_ERR_OUT_OF_MEMORY;

    rmj_ddc_key dkey = rmj_ddc_compute_key(source_hash, RMJ_COOKED_MESH_VERSION,
                                           (rmj_u32)RMJ_ASSET_MESH, id.value);
    rmj_result r = RMJ_OK;
    if (source_hash != 0ULL && ed->ddc &&
        rmj_result_is_ok(rmj_ddc_get(ed->ddc, dkey, &cooked, &cooked_sz))) {
        if (rmj_result_is_ok(rmj_mesh_load_cooked_binary(cooked, cooked_sz, ed->alloc, mesh))) {
            from_ddc = true;
        } else {
            rmj_ddc_free_buffer(ed->ddc, cooked, cooked_sz);
            cooked = NULL; cooked_sz = 0U;
            (void)rmj_ddc_remove(ed->ddc, dkey);
        }
    }
    if (!from_ddc) {
        r = rmj_mesh_cook_binary(src, ed->alloc, &cooked, &cooked_sz);
        if (!rmj_result_is_ok(r)) {
            rmj_free_aligned(ed->alloc, mesh, sizeof(rmj_mesh_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            return r;
        }
        r = rmj_mesh_load_cooked_binary(cooked, cooked_sz, ed->alloc, mesh);
        if (!rmj_result_is_ok(r)) {
            rmj_free_aligned(ed->alloc, mesh, sizeof(rmj_mesh_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            rmj_free_aligned(ed->alloc, cooked, cooked_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
            return r;
        }
        if (source_hash != 0ULL && ed->ddc) {
            (void)rmj_ddc_put(ed->ddc, dkey, cooked, cooked_sz);
        }
    }

    const char* cdir = (ed->proj.cooked_dir[0] && is_safe_rel_path(ed->proj.cooked_dir))
        ? ed->proj.cooked_dir : "cooked";
    char cooked_name[64];
    int rn = snprintf(cooked_name, sizeof(cooked_name), "%016llx.rmjmesh", (unsigned long long)id.value);
    char rel_cooked[RMJ_EDITOR_PATH_CAP];
    char full_cooked[RMJ_EDITOR_PATH_CAP];
    if (rn < 0 || (rmj_usize)rn >= sizeof(cooked_name) ||
        !join_path(rel_cooked, sizeof(rel_cooked), cdir, cooked_name) ||
        !join_path(full_cooked, sizeof(full_cooked), ed->project_dir, rel_cooked)) {
        free_mesh_cb(mesh, ed->alloc);
        if (from_ddc) rmj_ddc_free_buffer(ed->ddc, cooked, cooked_sz);
        else rmj_free_aligned(ed->alloc, cooked, cooked_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
        return RMJ_ERR_CAPACITY;
    }

    rmj_u8* old_bytes = NULL;
    rmj_usize old_sz = 0U;
    if (rmj_handle_is_valid(existing.handle)) {
        r = backup_existing_file(full_cooked, &old_bytes, &old_sz);
        if (!rmj_result_is_ok(r)) {
            free_mesh_cb(mesh, ed->alloc);
            if (from_ddc) rmj_ddc_free_buffer(ed->ddc, cooked, cooked_sz);
            else rmj_free_aligned(ed->alloc, cooked, cooked_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
            return r;
        }
    }

    r = rmj_platform_write_file_atomic(full_cooked, cooked, cooked_sz);
    if (from_ddc) rmj_ddc_free_buffer(ed->ddc, cooked, cooked_sz);
    else rmj_free_aligned(ed->alloc, cooked, cooked_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    if (!rmj_result_is_ok(r)) {
        if (old_bytes) rmj_free_aligned(NULL, old_bytes, old_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        free_mesh_cb(mesh, ed->alloc);
        return r;
    }

    if (out_bounds) *out_bounds = mesh->bounds;
    if (rmj_handle_is_valid(existing.handle)) {
        r = rmj_asset_set_payload(ed->assets, existing, mesh, free_mesh_cb);
        if (!rmj_result_is_ok(r)) {
            if (old_bytes && old_sz > 0U) {
                (void)rmj_platform_write_file_atomic(full_cooked, old_bytes, old_sz);
            }
            if (old_bytes) rmj_free_aligned(NULL, old_bytes, old_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
            free_mesh_cb(mesh, ed->alloc);
            return r;
        }
        if (out_rb) {
            out_rb->id = id;
            out_rb->type = RMJ_ASSET_MESH;
            copy_str(out_rb->path, sizeof(out_rb->path), full_cooked);
            out_rb->replaced_entry = true;
            out_rb->old_bytes = old_bytes;
            out_rb->old_size = old_sz;
        } else if (old_bytes) {
            rmj_free_aligned(NULL, old_bytes, old_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        }
    } else {
        rmj_asset_h ah;
        r = rmj_asset_register(ed->assets, id, RMJ_ASSET_MESH, key, &ah);
        if (!rmj_result_is_ok(r)) {
            (void)remove(full_cooked);
            free_mesh_cb(mesh, ed->alloc);
            return r;
        }
        r = rmj_asset_set_payload(ed->assets, ah, mesh, free_mesh_cb);
        if (!rmj_result_is_ok(r)) {
            (void)rmj_asset_unload(ed->assets, ah);
            (void)remove(full_cooked);
            free_mesh_cb(mesh, ed->alloc);
            return r;
        }
        rmj_editor_asset_info* ci = &ed->catalog[ed->cat_count++];
        memset(ci, 0, sizeof(*ci));
        ci->id = id;
        ci->type = RMJ_ASSET_MESH;
        copy_str(ci->logical_key, sizeof(ci->logical_key), key);
        copy_str(ci->cooked_rel_path, sizeof(ci->cooked_rel_path), rel_cooked);
        if (out_rb) {
            out_rb->id = id;
            out_rb->type = RMJ_ASSET_MESH;
            copy_str(out_rb->path, sizeof(out_rb->path), full_cooked);
            out_rb->added_entry = true;
        }
    }
    *out_id = id;
    return RMJ_OK;
}

static rmj_ed_ent_rec* alloc_ent_slot(rmj_editor* ed);

static rmj_u32 count_free_ent_slots(const rmj_editor* ed) {
    rmj_u32 free_n = 0U;
    for (rmj_u32 i = 0U; i < ed->ent_count; ++i) {
        if (!ed->entities[i].active) free_n++;
    }
    if (ed->ent_cap > ed->ent_count) free_n += (ed->ent_cap - ed->ent_count);
    return free_n;
}

static rmj_result spawn_imported_mesh_entity(rmj_editor* ed, const char* name,
                                             rmj_entity_uuid parent_uuid, rmj_transform local_trs,
                                             rmj_asset_id mesh_id, rmj_asset_id mat_id,
                                             rmj_aabb bounds, bool attach_mesh,
                                             rmj_entity_uuid* out_uuid) {
    if (ed->next_uuid == 0ULL || ed->next_uuid == UINT64_MAX) return RMJ_ERR_CAPACITY;
    rmj_ed_ent_rec* slot = alloc_ent_slot(ed);
    if (!slot) return RMJ_ERR_CAPACITY;
    rmj_ecs_world* ecs = rmj_runtime_ecs(ed->rt);
    rmj_entity e;
    rmj_result r = rmj_ecs_entity_create(ecs, &e);
    if (rmj_result_is_ok(r)) r = rmj_ecs_set_local_transform(ecs, e, local_trs);
    if (rmj_result_is_ok(r) && parent_uuid != RMJ_ENTITY_UUID_INVALID) {
        rmj_ed_ent_rec* pr = find_ent_rec(ed, parent_uuid);
        if (!pr) r = RMJ_ERR_NOT_FOUND;
        else r = rmj_ecs_set_parent(ecs, e, pr->entity);
    }
    if (rmj_result_is_ok(r) && attach_mesh) {
        rmj_editor_mesh_comp mc;
        r = rmj_reflect_construct_default(ed->reflect, ed->tid_mesh, &mc);
        if (rmj_result_is_ok(r)) {
            mc.mesh_id = mesh_id;
            mc.material_id = mat_id;
            mc.local_bounds = bounds;
            r = rmj_ecs_add(ecs, e, ed->cid_mesh, &mc);
        }
    }
    if (!rmj_result_is_ok(r)) {
        if (rmj_ecs_entity_is_alive(ecs, e)) (void)rmj_ecs_entity_destroy(ecs, e);
        return r;
    }
    rmj_entity_uuid uuid = ed->next_uuid++;
    memset(slot, 0, sizeof(*slot));
    slot->uuid = uuid;
    slot->entity = e;
    slot->parent_uuid = parent_uuid;
    copy_str(slot->name, sizeof(slot->name), (name && name[0]) ? name : "Node");
    slot->active = true;
    if (out_uuid) *out_uuid = uuid;
    return RMJ_OK;
}

static rmj_result record_gltf_asset_db(rmj_editor* ed, const char* glb_path, const char* logical_key,
                                       rmj_u64 source_hash, const rmj_gltf_import_result* imp,
                                       const rmj_asset_id* tex_ids, const rmj_asset_id* mat_ids,
                                       const rmj_asset_id* prim_ids, const rmj_asset_id* prim_mat_ids) {
    if (!ed->asset_db) return RMJ_OK;
    rmj_asset_provenance prov;
    memset(&prov, 0, sizeof(prov));
    copy_str(prov.license, sizeof(prov.license), "Unknown");
    copy_str(prov.author, sizeof(prov.author), "Unknown");
    copy_str(prov.origin, sizeof(prov.origin), glb_path ? glb_path : "");
    prov.redistributable = false;

    char key[RMJ_ASSET_NAME_CAP];
    char sfx[48];
    rmj_result r = RMJ_OK;
    for (rmj_u32 ti = 0U; rmj_result_is_ok(r) && ti < imp->texture_count; ++ti) {
        if (!imp->textures[ti].decoded || tex_ids[ti].value == 0ULL) continue;
        snprintf(sfx, sizeof(sfx), "#tex%u", ti);
        snprintf(key, sizeof(key), "%s%s", logical_key, sfx);
        rmj_asset_db_record_desc rd = {
            .id = tex_ids[ti], .type = RMJ_ASSET_TEXTURE, .logical_key = key,
            .source_path = glb_path, .source_hash = source_hash, .settings_hash = 0ULL,
            .cook_version = RMJ_COOKED_TEX_VERSION_V2, .provenance = prov
        };
        r = rmj_asset_db_upsert(ed->asset_db, &rd);
    }
    for (rmj_u32 mi = 0U; rmj_result_is_ok(r) && mi < imp->material_count; ++mi) {
        if (mat_ids[mi].value == 0ULL) continue;
        if (imp->material_count == 1U) copy_str(sfx, sizeof(sfx), "#mat");
        else snprintf(sfx, sizeof(sfx), "#mat%u", mi);
        snprintf(key, sizeof(key), "%s%s", logical_key, sfx);
        rmj_asset_db_record_desc rd = {
            .id = mat_ids[mi], .type = RMJ_ASSET_MATERIAL, .logical_key = key,
            .source_path = glb_path, .source_hash = source_hash, .settings_hash = 0ULL,
            .cook_version = RMJ_ED_MAT_VER, .provenance = prov
        };
        r = rmj_asset_db_upsert(ed->asset_db, &rd);
        if (rmj_result_is_ok(r)) r = rmj_asset_db_clear_dependencies(ed->asset_db, mat_ids[mi]);
        const rmj_gltf_material_payload* sm = &imp->materials[mi];
        rmj_i32 refs[4] = { sm->albedo_tex_index, sm->normal_tex_index, sm->mr_tex_index, sm->emissive_tex_index };
        for (int k = 0; rmj_result_is_ok(r) && k < 4; ++k) {
            if (refs[k] >= 0 && (rmj_u32)refs[k] < imp->texture_count && tex_ids[refs[k]].value != 0ULL) {
                r = rmj_asset_db_add_dependency(ed->asset_db, mat_ids[mi], tex_ids[refs[k]]);
            }
        }
    }
    rmj_u32 p_flat = 0U;
    for (rmj_u32 mi = 0U; rmj_result_is_ok(r) && mi < imp->mesh_count; ++mi) {
        for (rmj_u32 pi = 0U; rmj_result_is_ok(r) && pi < imp->meshes[mi].primitive_count; ++pi) {
            if (mi == 0U && pi == 0U) sfx[0] = '\0';
            else snprintf(sfx, sizeof(sfx), "#m%u_p%u", mi, pi);
            snprintf(key, sizeof(key), "%s%s", logical_key, sfx);
            rmj_asset_db_record_desc rd = {
                .id = prim_ids[p_flat], .type = RMJ_ASSET_MESH, .logical_key = key,
                .source_path = glb_path, .source_hash = source_hash, .settings_hash = 0ULL,
                .cook_version = RMJ_COOKED_MESH_VERSION, .provenance = prov
            };
            r = rmj_asset_db_upsert(ed->asset_db, &rd);
            if (rmj_result_is_ok(r)) r = rmj_asset_db_clear_dependencies(ed->asset_db, prim_ids[p_flat]);
            if (rmj_result_is_ok(r) && prim_mat_ids[p_flat].value != 0ULL) {
                r = rmj_asset_db_add_dependency(ed->asset_db, prim_ids[p_flat], prim_mat_ids[p_flat]);
            }
            p_flat++;
        }
    }
    return r;
}

typedef struct db_snap_rec {
    rmj_asset_id        id;
    bool                existed;
    rmj_asset_db_record prev;
} db_snap_rec;

static bool is_ascii_digit(char c) {
    return c >= '0' && c <= '9';
}

/* Returns 0 = mesh (#m<d>_p<d>), 1 = mat (#mat or #mat<d>), 2 = tex (#tex<d>), -1 = other */
static int classify_generated_sub_key(const char* suf) {
    if (!suf || !suf[0]) return -1;
    if (strncmp(suf, "tex", 3U) == 0) {
        const char* p = suf + 3U;
        if (!*p) return -1;
        while (*p) { if (!is_ascii_digit(*p)) return -1; p++; }
        return 2;
    }
    if (strncmp(suf, "mat", 3U) == 0) {
        const char* p = suf + 3U;
        while (*p) { if (!is_ascii_digit(*p)) return -1; p++; }
        return 1;
    }
    if (suf[0] == 'm') {
        const char* p = suf + 1U;
        if (!is_ascii_digit(*p)) return -1;
        while (is_ascii_digit(*p)) p++;
        if (p[0] != '_' || p[1] != 'p') return -1;
        p += 2U;
        if (!is_ascii_digit(*p)) return -1;
        while (is_ascii_digit(*p)) p++;
        return (*p == '\0') ? 0 : -1;
    }
    return -1;
}

static bool text_mentions_u64(const char* txt, rmj_usize len, rmj_u64 val) {
    if (!txt || len == 0U || val == 0ULL) return false;
    char pat[32];
    int pn = snprintf(pat, sizeof(pat), "%llu", (unsigned long long)val);
    if (pn <= 0 || (rmj_usize)pn >= sizeof(pat)) return false;
    rmj_usize plen = (rmj_usize)pn;
    if (plen > len) return false;
    for (rmj_usize i = 0U; i + plen <= len; ++i) {
        if (txt[i] == pat[0] && memcmp(txt + i, pat, plen) == 0) {
            bool left_ok = (i == 0U) || !is_ascii_digit(txt[i - 1U]);
            bool right_ok = (i + plen == len) || !is_ascii_digit(txt[i + plen]);
            if (left_ok && right_ok) return true;
        }
    }
    return false;
}

static bool undo_stack_mentions_id(const rmj_editor* ed, rmj_u64 id_val) {
    for (rmj_u32 i = 0U; i < ed->undo_count; ++i) {
        if (text_mentions_u64(ed->undo_stack[i].before_scene, ed->undo_stack[i].before_len, id_val) ||
            text_mentions_u64(ed->undo_stack[i].after_scene, ed->undo_stack[i].after_len, id_val)) {
            return true;
        }
    }
    return false;
}

static void snap_db_id(const rmj_editor* ed, rmj_asset_id id, db_snap_rec* snaps, rmj_u32* io_n, rmj_u32 max_n) {
    if (!ed->asset_db || id.value == 0ULL || *io_n >= max_n) return;
    for (rmj_u32 i = 0U; i < *io_n; ++i) {
        if (snaps[i].id.value == id.value) return;
    }
    db_snap_rec* s = &snaps[(*io_n)++];
    s->id = id;
    s->existed = rmj_result_is_ok(rmj_asset_db_get(ed->asset_db, id, &s->prev));
}

static void restore_db_records(rmj_editor* ed, const db_snap_rec* snaps, rmj_u32 n) {
    if (!ed->asset_db || !snaps || n == 0U) return;
    /* Pass 1: clear deps on all touched records before removing newly inserted ones */
    for (rmj_u32 i = 0U; i < n; ++i) {
        (void)rmj_asset_db_clear_dependencies(ed->asset_db, snaps[i].id);
    }
    for (rmj_u32 i = n; i > 0U; --i) {
        if (!snaps[i - 1U].existed) {
            (void)rmj_asset_db_remove(ed->asset_db, snaps[i - 1U].id);
        }
    }
    /* Pass 2: restore prior metadata & dependencies */
    for (rmj_u32 i = 0U; i < n; ++i) {
        if (!snaps[i].existed) continue;
        const rmj_asset_db_record* p = &snaps[i].prev;
        rmj_asset_db_record_desc rd = {
            .id = p->id, .type = p->type, .logical_key = p->logical_key,
            .source_path = p->source_path, .source_hash = p->source_hash,
            .settings_hash = p->settings_hash, .cook_version = p->cook_version,
            .provenance = p->provenance
        };
        if (rmj_result_is_ok(rmj_asset_db_upsert(ed->asset_db, &rd))) {
            (void)rmj_asset_db_clear_dependencies(ed->asset_db, p->id);
            for (rmj_u32 d = 0U; d < p->dep_count; ++d) {
                (void)rmj_asset_db_add_dependency(ed->asset_db, p->id, p->deps[d]);
            }
        }
    }
}

static bool catalog_payloads_reference_id(const rmj_editor* ed, rmj_u32 skip_idx, rmj_asset_id target) {
    for (rmj_u32 j = 0U; j < ed->cat_count; ++j) {
        if (j == skip_idx) continue;
        rmj_asset_h ah = rmj_asset_find_by_id(ed->assets, ed->catalog[j].id);
        if (!rmj_handle_is_valid(ah.handle)) continue;
        const void* pl = rmj_asset_get_payload(ed->assets, ah);
        if (!pl) continue;
        if (ed->catalog[j].type == RMJ_ASSET_MATERIAL) {
            const rmj_material_payload* m = (const rmj_material_payload*)pl;
            if (m->albedo_tex.value == target.value || m->normal_tex.value == target.value ||
                m->mr_tex.value == target.value || m->emissive_tex.value == target.value) {
                return true;
            }
        } else if (ed->catalog[j].type == RMJ_ASSET_MESH) {
            const rmj_mesh_payload* m = (const rmj_mesh_payload*)pl;
            if (m->material_id.value == target.value) return true;
        }
    }
    return false;
}

static rmj_result commit_gltf_import_result(rmj_editor* ed, const char* glb_path,
                                            const char* logical_key, rmj_u64 source_hash,
                                            const rmj_gltf_import_result* imp,
                                            bool spawn_entities,
                                            rmj_editor_gltf_import_summary* out_summary) {
    if (out_summary) memset(out_summary, 0, sizeof(*out_summary));
    if (!ed->has_project || ed->pie_active) return RMJ_ERR_INVALID_STATE;
    if (!logical_key || !logical_key[0] || strlen(logical_key) >= RMJ_ASSET_NAME_CAP) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (ed->asset_db && glb_path && strlen(glb_path) >= RMJ_ASSET_DB_PATH_CAP) {
        return RMJ_ERR_CAPACITY;
    }
    if (rmj_asset_id_from_key(logical_key).value == 0ULL) return RMJ_ERR_INVALID_ARG;

    const char* cdir = (ed->proj.cooked_dir[0] && is_safe_rel_path(ed->proj.cooked_dir))
        ? ed->proj.cooked_dir : "cooked";
    char cooked_dir_full[RMJ_EDITOR_PATH_CAP];
    if (!join_path(cooked_dir_full, sizeof(cooked_dir_full), ed->project_dir, cdir)) {
        return RMJ_ERR_CAPACITY;
    }
    rmj_result r = rmj_platform_mkdir_p(cooked_dir_full);
    if (!rmj_result_is_ok(r)) return r;

    rmj_u32 total_prims = 0U;
    rmj_u32 decoded_tex_count = 0U;
    for (rmj_u32 mi = 0U; mi < imp->mesh_count; ++mi) total_prims += imp->meshes[mi].primitive_count;
    for (rmj_u32 ti = 0U; ti < imp->texture_count; ++ti) {
        if (imp->textures[ti].decoded) decoded_tex_count++;
    }
    if (total_prims == 0U) return RMJ_ERR_INVALID_ARG;

    rmj_u32 new_slots = 0U;
    char sfx[48];
    for (rmj_u32 ti = 0U; rmj_result_is_ok(r) && ti < imp->texture_count; ++ti) {
        if (!imp->textures[ti].decoded) continue;
        snprintf(sfx, sizeof(sfx), "#tex%u", ti);
        r = check_asset_slot(ed, logical_key, sfx, RMJ_ASSET_TEXTURE, &new_slots);
    }
    for (rmj_u32 mi = 0U; rmj_result_is_ok(r) && mi < imp->material_count; ++mi) {
        if (imp->material_count == 1U) copy_str(sfx, sizeof(sfx), "#mat");
        else snprintf(sfx, sizeof(sfx), "#mat%u", mi);
        r = check_asset_slot(ed, logical_key, sfx, RMJ_ASSET_MATERIAL, &new_slots);
    }
    for (rmj_u32 mi = 0U; rmj_result_is_ok(r) && mi < imp->mesh_count; ++mi) {
        for (rmj_u32 pi = 0U; rmj_result_is_ok(r) && pi < imp->meshes[mi].primitive_count; ++pi) {
            if (mi == 0U && pi == 0U) sfx[0] = '\0';
            else snprintf(sfx, sizeof(sfx), "#m%u_p%u", mi, pi);
            r = check_asset_slot(ed, logical_key, sfx, RMJ_ASSET_MESH, &new_slots);
        }
    }
    if (rmj_result_is_ok(r) && (ed->cat_count + new_slots > ed->cat_cap)) r = RMJ_ERR_CAPACITY;

    rmj_u32 ents_needed = 0U;
    if (rmj_result_is_ok(r) && spawn_entities) {
        if (imp->node_count > 0U) {
            ents_needed = imp->node_count;
            for (rmj_u32 ni = 0U; ni < imp->node_count; ++ni) {
                rmj_i32 mi = imp->nodes[ni].mesh_index;
                if (mi >= 0 && (rmj_u32)mi < imp->mesh_count && imp->meshes[mi].primitive_count > 1U) {
                    ents_needed += (imp->meshes[mi].primitive_count - 1U);
                }
            }
        } else {
            ents_needed = total_prims;
        }
        if (ents_needed > count_free_ent_slots(ed)) r = RMJ_ERR_CAPACITY;
    }
    if (!rmj_result_is_ok(r)) return r;

    rmj_u32 max_rbs = decoded_tex_count + imp->material_count + total_prims;
    imp_rollback_rec* rbs = (imp_rollback_rec*)rmj_alloc_aligned(
        ed->alloc, sizeof(imp_rollback_rec) * (rmj_usize)max_rbs,
        _Alignof(imp_rollback_rec), RMJ_ALLOC_SCRATCH, RMJ_MEM_EDITOR);
    db_snap_rec* db_snaps = ed->asset_db
        ? (db_snap_rec*)rmj_alloc_aligned(ed->alloc, sizeof(db_snap_rec) * (rmj_usize)max_rbs,
                                          _Alignof(db_snap_rec), RMJ_ALLOC_SCRATCH, RMJ_MEM_EDITOR)
        : NULL;
    rmj_asset_id* tex_ids = (imp->texture_count > 0U)
        ? (rmj_asset_id*)rmj_alloc_aligned(ed->alloc, sizeof(rmj_asset_id) * (rmj_usize)imp->texture_count,
                                           _Alignof(rmj_asset_id), RMJ_ALLOC_SCRATCH, RMJ_MEM_EDITOR)
        : NULL;
    rmj_asset_id* mat_ids = (imp->material_count > 0U)
        ? (rmj_asset_id*)rmj_alloc_aligned(ed->alloc, sizeof(rmj_asset_id) * (rmj_usize)imp->material_count,
                                           _Alignof(rmj_asset_id), RMJ_ALLOC_SCRATCH, RMJ_MEM_EDITOR)
        : NULL;
    rmj_u32* mesh_prim_base = (rmj_u32*)rmj_alloc_aligned(
        ed->alloc, sizeof(rmj_u32) * (rmj_usize)imp->mesh_count,
        _Alignof(rmj_u32), RMJ_ALLOC_SCRATCH, RMJ_MEM_EDITOR);
    rmj_asset_id* prim_ids = (rmj_asset_id*)rmj_alloc_aligned(
        ed->alloc, sizeof(rmj_asset_id) * (rmj_usize)total_prims,
        _Alignof(rmj_asset_id), RMJ_ALLOC_SCRATCH, RMJ_MEM_EDITOR);
    rmj_asset_id* prim_mat_ids = (rmj_asset_id*)rmj_alloc_aligned(
        ed->alloc, sizeof(rmj_asset_id) * (rmj_usize)total_prims,
        _Alignof(rmj_asset_id), RMJ_ALLOC_SCRATCH, RMJ_MEM_EDITOR);
    rmj_aabb* prim_bounds = (rmj_aabb*)rmj_alloc_aligned(
        ed->alloc, sizeof(rmj_aabb) * (rmj_usize)total_prims,
        _Alignof(rmj_aabb), RMJ_ALLOC_SCRATCH, RMJ_MEM_EDITOR);
    rmj_u32 rb_count = 0U;
    rmj_u32 db_snap_n = 0U;
    char* before = NULL;
    rmj_usize blen = 0U;
    if (!rbs || (ed->asset_db && !db_snaps) ||
        (imp->texture_count > 0U && !tex_ids) || (imp->material_count > 0U && !mat_ids) ||
        !mesh_prim_base || !prim_ids || !prim_mat_ids || !prim_bounds) {
        r = RMJ_ERR_OUT_OF_MEMORY;
        goto cleanup;
    }

    rmj_u32 tex_cooked = 0U, mat_cooked = 0U, mesh_cooked = 0U;
    for (rmj_u32 ti = 0U; ti < imp->texture_count; ++ti) tex_ids[ti] = RMJ_ASSET_ID_INVALID;
    for (rmj_u32 mi = 0U; mi < imp->material_count; ++mi) mat_ids[mi] = RMJ_ASSET_ID_INVALID;

    for (rmj_u32 ti = 0U; rmj_result_is_ok(r) && ti < imp->texture_count; ++ti) {
        if (!imp->textures[ti].decoded) continue;
        snprintf(sfx, sizeof(sfx), "#tex%u", ti);
        r = register_or_replace_tex(ed, logical_key, sfx, source_hash,
                                    &imp->textures[ti].texture, &tex_ids[ti], &rbs[rb_count]);
        if (rmj_result_is_ok(r)) {
            tex_cooked++;
            if (rbs[rb_count].added_entry || rbs[rb_count].replaced_entry) rb_count++;
        }
    }

    for (rmj_u32 mi = 0U; rmj_result_is_ok(r) && mi < imp->material_count; ++mi) {
        const rmj_gltf_material_payload* sm = &imp->materials[mi];
        rmj_material_payload mat = sm->material;
        mat.albedo_tex = (sm->albedo_tex_index >= 0 && (rmj_u32)sm->albedo_tex_index < imp->texture_count)
            ? tex_ids[sm->albedo_tex_index] : RMJ_ASSET_ID_INVALID;
        mat.normal_tex = (sm->normal_tex_index >= 0 && (rmj_u32)sm->normal_tex_index < imp->texture_count)
            ? tex_ids[sm->normal_tex_index] : RMJ_ASSET_ID_INVALID;
        mat.mr_tex = (sm->mr_tex_index >= 0 && (rmj_u32)sm->mr_tex_index < imp->texture_count)
            ? tex_ids[sm->mr_tex_index] : RMJ_ASSET_ID_INVALID;
        mat.emissive_tex = (sm->emissive_tex_index >= 0 && (rmj_u32)sm->emissive_tex_index < imp->texture_count)
            ? tex_ids[sm->emissive_tex_index] : RMJ_ASSET_ID_INVALID;
        if (imp->material_count == 1U) copy_str(sfx, sizeof(sfx), "#mat");
        else snprintf(sfx, sizeof(sfx), "#mat%u", mi);
        r = register_or_replace_mat(ed, logical_key, sfx, source_hash, &mat, &mat_ids[mi], &rbs[rb_count]);
        if (rmj_result_is_ok(r)) {
            mat_cooked++;
            if (rbs[rb_count].added_entry || rbs[rb_count].replaced_entry) rb_count++;
        }
    }

    rmj_u32 p_flat = 0U;
    rmj_asset_id primary_mesh_id = RMJ_ASSET_ID_INVALID;
    for (rmj_u32 mi = 0U; rmj_result_is_ok(r) && mi < imp->mesh_count; ++mi) {
        mesh_prim_base[mi] = p_flat;
        for (rmj_u32 pi = 0U; rmj_result_is_ok(r) && pi < imp->meshes[mi].primitive_count; ++pi) {
            const rmj_gltf_primitive_payload* sp = &imp->meshes[mi].primitives[pi];
            rmj_mesh_payload mp = sp->mesh;
            rmj_asset_id mid = (sp->material_index >= 0 && (rmj_u32)sp->material_index < imp->material_count)
                ? mat_ids[sp->material_index] : RMJ_ASSET_ID_INVALID;
            mp.material_id = mid;
            if (mi == 0U && pi == 0U) sfx[0] = '\0';
            else snprintf(sfx, sizeof(sfx), "#m%u_p%u", mi, pi);
            r = register_or_replace_mesh(ed, logical_key, sfx, source_hash, &mp,
                                         &prim_ids[p_flat], &prim_bounds[p_flat], &rbs[rb_count]);
            if (rmj_result_is_ok(r)) {
                prim_mat_ids[p_flat] = mid;
                if (mi == 0U && pi == 0U) primary_mesh_id = prim_ids[p_flat];
                if (rbs[rb_count].added_entry || rbs[rb_count].replaced_entry) rb_count++;
                mesh_cooked++;
                p_flat++;
            }
        }
    }

    if (!rmj_result_is_ok(r)) {
        rollback_import(ed, rbs, rb_count);
        goto cleanup;
    }

    rmj_u32 spawned = 0U;
    rmj_entity_uuid root_uuid = RMJ_ENTITY_UUID_INVALID;
    if (spawn_entities) {
        r = serialize_scene_text(ed, &before, &blen);
        if (!rmj_result_is_ok(r)) {
            rollback_import(ed, rbs, rb_count);
            goto cleanup;
        }
        rmj_ecs_world* ecs = rmj_runtime_ecs(ed->rt);
        if (imp->node_count > 0U) {
            rmj_entity_uuid* node_uuids = (rmj_entity_uuid*)rmj_alloc_aligned(
                ed->alloc, sizeof(rmj_entity_uuid) * (rmj_usize)imp->node_count,
                _Alignof(rmj_entity_uuid), RMJ_ALLOC_SCRATCH, RMJ_MEM_EDITOR);
            if (!node_uuids) {
                rmj_free_aligned(ed->alloc, before, blen + 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
                before = NULL;
                rollback_import(ed, rbs, rb_count);
                r = RMJ_ERR_OUT_OF_MEMORY;
                goto cleanup;
            }
            for (rmj_u32 ni = 0U; ni < imp->node_count; ++ni) node_uuids[ni] = RMJ_ENTITY_UUID_INVALID;

            for (rmj_u32 ni = 0U; rmj_result_is_ok(r) && ni < imp->node_count; ++ni) {
                const rmj_gltf_node_payload* nd = &imp->nodes[ni];
                char ename[RMJ_EDITOR_NAME_CAP];
                if (nd->name[0]) copy_str(ename, sizeof(ename), nd->name);
                else snprintf(ename, sizeof(ename), "Node_%u", ni);

                bool has_p0 = (nd->mesh_index >= 0 && (rmj_u32)nd->mesh_index < imp->mesh_count &&
                               imp->meshes[nd->mesh_index].primitive_count > 0U);
                rmj_u32 bidx = has_p0 ? mesh_prim_base[nd->mesh_index] : 0U;
                r = spawn_imported_mesh_entity(
                    ed, ename, RMJ_ENTITY_UUID_INVALID, nd->local_transform,
                    has_p0 ? prim_ids[bidx] : RMJ_ASSET_ID_INVALID,
                    has_p0 ? prim_mat_ids[bidx] : RMJ_ASSET_ID_INVALID,
                    has_p0 ? prim_bounds[bidx] : rmj_aabb_empty(),
                    has_p0, &node_uuids[ni]);
                if (rmj_result_is_ok(r)) spawned++;
            }

            for (rmj_u32 ni = 0U; rmj_result_is_ok(r) && ni < imp->node_count; ++ni) {
                const rmj_gltf_node_payload* nd = &imp->nodes[ni];
                rmj_ed_ent_rec* cr = find_ent_rec(ed, node_uuids[ni]);
                if (nd->parent_index >= 0 && (rmj_u32)nd->parent_index < imp->node_count) {
                    rmj_ed_ent_rec* pr = find_ent_rec(ed, node_uuids[nd->parent_index]);
                    if (!cr || !pr) r = RMJ_ERR_INVALID_STATE;
                    else {
                        r = rmj_ecs_set_parent(ecs, cr->entity, pr->entity);
                        if (rmj_result_is_ok(r)) cr->parent_uuid = pr->uuid;
                    }
                } else if (root_uuid == RMJ_ENTITY_UUID_INVALID) {
                    root_uuid = node_uuids[ni];
                }
                if (rmj_result_is_ok(r) && nd->mesh_index >= 0 && (rmj_u32)nd->mesh_index < imp->mesh_count) {
                    const rmj_gltf_mesh_payload* gm = &imp->meshes[nd->mesh_index];
                    for (rmj_u32 pi = 1U; rmj_result_is_ok(r) && pi < gm->primitive_count; ++pi) {
                        rmj_u32 pidx = mesh_prim_base[nd->mesh_index] + pi;
                        char pname[RMJ_EDITOR_NAME_CAP];
                        snprintf(pname, sizeof(pname), "%.112s_p%u",
                                 nd->name[0] ? nd->name : "Node", pi);
                        r = spawn_imported_mesh_entity(
                            ed, pname, node_uuids[ni], rmj_transform_id(),
                            prim_ids[pidx], prim_mat_ids[pidx], prim_bounds[pidx], true, NULL);
                        if (rmj_result_is_ok(r)) spawned++;
                    }
                }
            }
            if (rmj_result_is_ok(r) && imp->scene_root_count > 0U &&
                imp->scene_root_nodes[0] >= 0 && (rmj_u32)imp->scene_root_nodes[0] < imp->node_count) {
                root_uuid = node_uuids[imp->scene_root_nodes[0]];
            }
            rmj_free_aligned(ed->alloc, node_uuids, sizeof(rmj_entity_uuid) * (rmj_usize)imp->node_count,
                             RMJ_ALLOC_SCRATCH, RMJ_MEM_EDITOR);
        } else {
            for (rmj_u32 i = 0U; rmj_result_is_ok(r) && i < total_prims; ++i) {
                char ename[RMJ_EDITOR_NAME_CAP];
                snprintf(ename, sizeof(ename), "Prim_%u", i);
                rmj_entity_uuid eu = RMJ_ENTITY_UUID_INVALID;
                r = spawn_imported_mesh_entity(
                    ed, ename, RMJ_ENTITY_UUID_INVALID, rmj_transform_id(),
                    prim_ids[i], prim_mat_ids[i], prim_bounds[i], true, &eu);
                if (rmj_result_is_ok(r)) {
                    if (root_uuid == RMJ_ENTITY_UUID_INVALID) root_uuid = eu;
                    spawned++;
                }
            }
        }
        if (rmj_result_is_ok(r)) r = rmj_ecs_propagate_transforms(ecs);
        if (!rmj_result_is_ok(r)) {
            (void)load_scene_from_text(ed, before, blen);
            rmj_free_aligned(ed->alloc, before, blen + 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
            before = NULL;
            rollback_import(ed, rbs, rb_count);
            goto cleanup;
        }
    }

    /* Snapshot existing asset DB rows so any DB error rolls back cleanly before pushing undo tx */
    if (ed->asset_db) {
        for (rmj_u32 ti = 0U; ti < imp->texture_count; ++ti) {
            if (imp->textures[ti].decoded) snap_db_id(ed, tex_ids[ti], db_snaps, &db_snap_n, max_rbs);
        }
        for (rmj_u32 mi = 0U; mi < imp->material_count; ++mi) {
            snap_db_id(ed, mat_ids[mi], db_snaps, &db_snap_n, max_rbs);
        }
        for (rmj_u32 pi = 0U; pi < total_prims; ++pi) {
            snap_db_id(ed, prim_ids[pi], db_snaps, &db_snap_n, max_rbs);
        }
    }
    rmj_result dbr = record_gltf_asset_db(ed, glb_path, logical_key, source_hash, imp,
                                          tex_ids, mat_ids, prim_ids, prim_mat_ids);
    if (!rmj_result_is_ok(dbr)) {
        RMJ_LOGW("editor", "asset DB update failed for '%s': %s; rolling back import",
                 logical_key, rmj_result_str(dbr));
        restore_db_records(ed, db_snaps, db_snap_n);
        if (before) {
            (void)load_scene_from_text(ed, before, blen);
            rmj_free_aligned(ed->alloc, before, blen + 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
            before = NULL;
        }
        rollback_import(ed, rbs, rb_count);
        r = dbr;
        goto cleanup;
    }

    if (spawn_entities && before) {
        r = push_tx(ed, "Import glTF Scene", before, blen);
        before = NULL; /* push_tx owns on success and frees on error (restoring scene) */
        if (!rmj_result_is_ok(r)) {
            restore_db_records(ed, db_snaps, db_snap_n);
            rollback_import(ed, rbs, rb_count);
            goto cleanup;
        }
    }

    /*
     * Prune stale generated sub-assets left by a prior import under logical_key.
     * Ordered meshes (0) -> materials (1) -> textures (2) so dropping a stale mesh
     * frees its stale material, and dropping a stale material frees its stale texture.
     */
    rmj_usize key_len = strlen(logical_key);
    for (int kind_pass = 0; kind_pass < 3; ++kind_pass) {
        for (rmj_u32 ci = ed->cat_count; ci > 0U; --ci) {
            rmj_u32 idx = ci - 1U;
            const char* k = ed->catalog[idx].logical_key;
            if (strncmp(k, logical_key, key_len) != 0 || k[key_len] != '#') continue;
            if (classify_generated_sub_key(k + key_len + 1U) != kind_pass) continue;

            rmj_asset_id cid = ed->catalog[idx].id;
            bool keep = false;
            for (rmj_u32 ti = 0U; !keep && ti < imp->texture_count; ++ti) {
                if (tex_ids[ti].value == cid.value) keep = true;
            }
            for (rmj_u32 mi = 0U; !keep && mi < imp->material_count; ++mi) {
                if (mat_ids[mi].value == cid.value) keep = true;
            }
            for (rmj_u32 pi = 0U; !keep && pi < total_prims; ++pi) {
                if (prim_ids[pi].value == cid.value) keep = true;
            }
            if (keep) continue;

            /* Refuse to drop assets referenced by live scene entities */
            bool in_use = false;
            rmj_ecs_world* ecs = rmj_runtime_ecs(ed->rt);
            if (ed->cid_mesh != RMJ_COMP_INVALID) {
                for (rmj_u32 ei = 0U; ei < ed->ent_count && !in_use; ++ei) {
                    if (!ed->entities[ei].active) continue;
                    const rmj_editor_mesh_comp* mr =
                        (const rmj_editor_mesh_comp*)rmj_ecs_get_const(ecs, ed->entities[ei].entity, ed->cid_mesh);
                    if (mr && (mr->mesh_id.value == cid.value || mr->material_id.value == cid.value)) {
                        in_use = true;
                    }
                }
            }
            if (!in_use && undo_stack_mentions_id(ed, cid.value)) in_use = true;
            if (!in_use && catalog_payloads_reference_id(ed, idx, cid)) in_use = true;
            if (!in_use && ed->asset_db) {
                rmj_u32 dep_cnt = 0U;
                rmj_result dr = rmj_asset_db_get_dependents(ed->asset_db, cid, NULL, 0U, &dep_cnt);
                if (!rmj_result_is_ok(dr) || dep_cnt > 0U) in_use = true;
            }
            if (in_use) continue;

            rmj_asset_h ah = rmj_asset_find_by_id(ed->assets, cid);
            if (rmj_handle_is_valid(ah.handle)) {
                if (rmj_asset_get_ref_count(ed->assets, ah) > 0U) continue;
                if (!rmj_result_is_ok(rmj_asset_unload(ed->assets, ah))) continue;
            }
            if (ed->asset_db) {
                rmj_result rmr = rmj_asset_db_remove(ed->asset_db, cid);
                if (!rmj_result_is_ok(rmr) && rmr != RMJ_ERR_NOT_FOUND) continue;
            }
            if (ed->catalog[idx].cooked_rel_path[0]) {
                char full[RMJ_EDITOR_PATH_CAP];
                if (join_path(full, sizeof(full), ed->project_dir, ed->catalog[idx].cooked_rel_path)) {
                    (void)remove(full);
                }
            }
            if (idx + 1U < ed->cat_count) {
                ed->catalog[idx] = ed->catalog[ed->cat_count - 1U];
            }
            ed->cat_count--;
        }
    }

    if (out_summary) {
        out_summary->primary_mesh_id = primary_mesh_id;
        out_summary->meshes_imported = mesh_cooked;
        out_summary->materials_imported = mat_cooked;
        out_summary->textures_imported = tex_cooked;
        out_summary->entities_spawned = spawned;
        out_summary->root_entity_uuid = root_uuid;
    }

cleanup:
    if (before) rmj_free_aligned(ed->alloc, before, blen + 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
    if (prim_bounds) rmj_free_aligned(ed->alloc, prim_bounds, sizeof(rmj_aabb) * (rmj_usize)total_prims, RMJ_ALLOC_SCRATCH, RMJ_MEM_EDITOR);
    if (prim_mat_ids) rmj_free_aligned(ed->alloc, prim_mat_ids, sizeof(rmj_asset_id) * (rmj_usize)total_prims, RMJ_ALLOC_SCRATCH, RMJ_MEM_EDITOR);
    if (prim_ids) rmj_free_aligned(ed->alloc, prim_ids, sizeof(rmj_asset_id) * (rmj_usize)total_prims, RMJ_ALLOC_SCRATCH, RMJ_MEM_EDITOR);
    if (mesh_prim_base) rmj_free_aligned(ed->alloc, mesh_prim_base, sizeof(rmj_u32) * (rmj_usize)imp->mesh_count, RMJ_ALLOC_SCRATCH, RMJ_MEM_EDITOR);
    if (mat_ids) rmj_free_aligned(ed->alloc, mat_ids, sizeof(rmj_asset_id) * (rmj_usize)imp->material_count, RMJ_ALLOC_SCRATCH, RMJ_MEM_EDITOR);
    if (tex_ids) rmj_free_aligned(ed->alloc, tex_ids, sizeof(rmj_asset_id) * (rmj_usize)imp->texture_count, RMJ_ALLOC_SCRATCH, RMJ_MEM_EDITOR);
    if (db_snaps) rmj_free_aligned(ed->alloc, db_snaps, sizeof(db_snap_rec) * (rmj_usize)max_rbs, RMJ_ALLOC_SCRATCH, RMJ_MEM_EDITOR);
    if (rbs) {
        free_rollback_recs(rbs, rb_count);
        rmj_free_aligned(ed->alloc, rbs, sizeof(imp_rollback_rec) * (rmj_usize)max_rbs, RMJ_ALLOC_SCRATCH, RMJ_MEM_EDITOR);
    }
    return r;
}

rmj_result rmj_editor_import_glb_scene(rmj_editor* ed, const char* glb_path, const char* logical_key,
                                       bool spawn_entities, rmj_editor_gltf_import_summary* out_summary) {
    if (out_summary) memset(out_summary, 0, sizeof(*out_summary));
    if (!ed || !glb_path || !glb_path[0] || !logical_key || !logical_key[0]) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!ed->has_project || ed->pie_active) return RMJ_ERR_INVALID_STATE;
    if (strlen(logical_key) >= RMJ_ASSET_NAME_CAP) return RMJ_ERR_INVALID_ARG;

    rmj_u8* raw = NULL;
    rmj_usize raw_sz = 0U;
    rmj_result r = rmj_platform_read_file_all(glb_path, RMJ_ED_COOKED_MAX_BYTES, &raw, &raw_sz);
    if (!rmj_result_is_ok(r)) return r;
    if (!raw || raw_sz == 0U) {
        if (raw) rmj_free_aligned(NULL, raw, raw_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        return RMJ_ERR_CORRUPT_DATA;
    }
    rmj_u64 src_hash = hash_bytes_fnv1a64(raw, raw_sz);
    rmj_gltf_import_result imp;
    r = rmj_gltf_import_glb_memory(raw, raw_sz, ed->alloc, &imp);
    rmj_free_aligned(NULL, raw, raw_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    if (!rmj_result_is_ok(r)) return r;
    r = commit_gltf_import_result(ed, glb_path, logical_key, src_hash, &imp, spawn_entities, out_summary);
    rmj_gltf_import_result_destroy(&imp, ed->alloc);
    return r;
}

rmj_result rmj_editor_import_glb(rmj_editor* ed, const char* glb_path, const char* logical_key,
                                 rmj_asset_id* out_asset_id) {
    rmj_editor_gltf_import_summary sum;
    rmj_result r = rmj_editor_import_glb_scene(ed, glb_path, logical_key, false, &sum);
    if (rmj_result_is_ok(r) && out_asset_id) *out_asset_id = sum.primary_mesh_id;
    return r;
}

static ed_async_imp_slot* find_async_imp(rmj_editor* ed, rmj_asset_import_h handle) {
    if (!ed || !rmj_handle_is_valid(handle.handle)) return NULL;
    for (rmj_u32 i = 0U; i < RMJ_ED_MAX_ASYNC_IMPORTS; ++i) {
        ed_async_imp_slot* s = &ed->async_imps[i];
        if (s->active &&
            s->handle.handle.index == handle.handle.index &&
            s->handle.handle.generation == handle.handle.generation) {
            return s;
        }
    }
    return NULL;
}

static rmj_result async_glb_job_fn(void* user_data, const rmj_allocator* alloc,
                                   rmj_asset_cancel_fn is_cancelled, const void* cancel_ctx) {
    ed_async_imp_slot* s = (ed_async_imp_slot*)user_data;
    if (is_cancelled && is_cancelled(cancel_ctx)) return RMJ_ERR_INVALID_STATE;
    rmj_u8* raw = NULL;
    rmj_usize raw_sz = 0U;
    rmj_result r = rmj_platform_read_file_all(s->glb_path, RMJ_ED_COOKED_MAX_BYTES, &raw, &raw_sz);
    if (!rmj_result_is_ok(r)) return r;
    if (!raw || raw_sz == 0U) {
        if (raw) rmj_free_aligned(NULL, raw, raw_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        return RMJ_ERR_CORRUPT_DATA;
    }
    if (is_cancelled && is_cancelled(cancel_ctx)) {
        rmj_free_aligned(NULL, raw, raw_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        return RMJ_ERR_INVALID_STATE;
    }
    rmj_u64 h = hash_bytes_fnv1a64(raw, raw_sz);
    rmj_gltf_import_result imp;
    memset(&imp, 0, sizeof(imp));
    r = rmj_gltf_import_glb_memory(raw, raw_sz, alloc, &imp);
    rmj_free_aligned(NULL, raw, raw_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    if (!rmj_result_is_ok(r)) return r;
    if (is_cancelled && is_cancelled(cancel_ctx)) {
        rmj_gltf_import_result_destroy(&imp, alloc);
        return RMJ_ERR_INVALID_STATE;
    }
    s->source_hash = h;
    s->staged = imp;
    s->has_staged = true;
    return RMJ_OK;
}

rmj_result rmj_editor_import_glb_async(rmj_editor* ed, const char* glb_path, const char* logical_key,
                                       rmj_asset_import_h* out_handle) {
    if (out_handle) *out_handle = RMJ_ASSET_IMPORT_H_INVALID;
    if (!ed || !glb_path || !glb_path[0] || !logical_key || !logical_key[0] || !out_handle) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!ed->has_project || ed->pie_active || !ed->import_queue) return RMJ_ERR_INVALID_STATE;
    if (strlen(glb_path) >= RMJ_EDITOR_PATH_CAP || strlen(logical_key) >= RMJ_ASSET_NAME_CAP) {
        return RMJ_ERR_CAPACITY;
    }
    ed_async_imp_slot* slot = NULL;
    for (rmj_u32 i = 0U; i < RMJ_ED_MAX_ASYNC_IMPORTS; ++i) {
        if (!ed->async_imps[i].active) { slot = &ed->async_imps[i]; break; }
    }
    if (!slot) return RMJ_ERR_CAPACITY;
    memset(slot, 0, sizeof(*slot));
    copy_str(slot->glb_path, sizeof(slot->glb_path), glb_path);
    copy_str(slot->logical_key, sizeof(slot->logical_key), logical_key);
    slot->active = true;

    rmj_asset_import_task_desc td = {
        .logical_key = slot->logical_key,
        .fn = async_glb_job_fn,
        .user_data = slot
    };
    rmj_result r = rmj_asset_import_submit(ed->import_queue, &td, &slot->handle);
    if (!rmj_result_is_ok(r)) {
        memset(slot, 0, sizeof(*slot));
        return r;
    }
    *out_handle = slot->handle;
    return RMJ_OK;
}

rmj_result rmj_editor_import_poll(rmj_editor* ed, rmj_asset_import_h handle,
                                  rmj_asset_import_status* out_status, rmj_result* out_result) {
    if (!ed || !ed->import_queue) return RMJ_ERR_INVALID_ARG;
    if (!find_async_imp(ed, handle)) return RMJ_ERR_STALE_HANDLE;
    return rmj_asset_import_poll(ed->import_queue, handle, out_status, out_result);
}

rmj_result rmj_editor_import_cancel(rmj_editor* ed, rmj_asset_import_h handle) {
    if (!ed || !ed->import_queue) return RMJ_ERR_INVALID_ARG;
    if (!find_async_imp(ed, handle)) return RMJ_ERR_STALE_HANDLE;
    return rmj_asset_import_cancel(ed->import_queue, handle);
}

rmj_result rmj_editor_import_commit(rmj_editor* ed, rmj_asset_import_h handle, bool spawn_entities,
                                    rmj_editor_gltf_import_summary* out_summary) {
    if (out_summary) memset(out_summary, 0, sizeof(*out_summary));
    if (!ed || !ed->import_queue) return RMJ_ERR_INVALID_ARG;
    if (!ed->has_project || ed->pie_active) return RMJ_ERR_INVALID_STATE;
    ed_async_imp_slot* slot = find_async_imp(ed, handle);
    if (!slot) return RMJ_ERR_STALE_HANDLE;

    rmj_result job_res = RMJ_OK;
    rmj_result wr = rmj_asset_import_wait(ed->import_queue, handle, &job_res);
    if (!rmj_result_is_ok(wr)) return wr;

    rmj_result res = job_res;
    if (rmj_result_is_ok(res) && slot->has_staged) {
        res = commit_gltf_import_result(ed, slot->glb_path, slot->logical_key, slot->source_hash,
                                        &slot->staged, spawn_entities, out_summary);
    } else if (rmj_result_is_ok(res) && !slot->has_staged) {
        res = RMJ_ERR_INTERNAL;
    }

    if (slot->has_staged) {
        rmj_gltf_import_result_destroy(&slot->staged, ed->alloc);
        slot->has_staged = false;
    }
    (void)rmj_asset_import_release(ed->import_queue, handle);
    memset(slot, 0, sizeof(*slot));
    return res;
}

rmj_result rmj_editor_import_discard(rmj_editor* ed, rmj_asset_import_h handle) {
    if (!ed || !ed->import_queue) return RMJ_ERR_INVALID_ARG;
    ed_async_imp_slot* slot = find_async_imp(ed, handle);
    if (!slot) return RMJ_ERR_STALE_HANDLE;
    (void)rmj_asset_import_cancel(ed->import_queue, handle);
    (void)rmj_asset_import_wait(ed->import_queue, handle, NULL);
    if (slot->has_staged) {
        rmj_gltf_import_result_destroy(&slot->staged, ed->alloc);
        slot->has_staged = false;
    }
    (void)rmj_asset_import_release(ed->import_queue, handle);
    memset(slot, 0, sizeof(*slot));
    return RMJ_OK;
}

static rmj_ed_ent_rec* alloc_ent_slot(rmj_editor* ed) {
    for (rmj_u32 i = 0U; i < ed->ent_count; ++i) {
        if (!ed->entities[i].active) return &ed->entities[i];
    }
    if (ed->ent_count < ed->ent_cap) return &ed->entities[ed->ent_count++];
    return NULL;
}

rmj_result rmj_editor_cmd_create_entity(rmj_editor* ed, const char* name,
                                        rmj_entity_uuid parent_uuid,
                                        rmj_entity_uuid* out_uuid) {
    if (!ed || ed->pie_active) return ed ? RMJ_ERR_INVALID_STATE : RMJ_ERR_INVALID_ARG;
    if (ed->next_uuid == 0ULL || ed->next_uuid == UINT64_MAX) return RMJ_ERR_CAPACITY;
    if (parent_uuid != RMJ_ENTITY_UUID_INVALID && !find_ent_rec(ed, parent_uuid)) {
        return RMJ_ERR_NOT_FOUND;
    }
    rmj_ed_ent_rec* slot = alloc_ent_slot(ed);
    if (!slot) return RMJ_ERR_CAPACITY;

    char* before = NULL;
    rmj_usize blen = 0U;
    rmj_result r = serialize_scene_text(ed, &before, &blen);
    if (!rmj_result_is_ok(r)) return r;

    rmj_ecs_world* ecs = rmj_runtime_ecs(ed->rt);
    rmj_entity e;
    r = rmj_ecs_entity_create(ecs, &e);
    if (rmj_result_is_ok(r)) r = rmj_ecs_set_local_transform(ecs, e, rmj_transform_id());
    if (rmj_result_is_ok(r) && parent_uuid != RMJ_ENTITY_UUID_INVALID) {
        rmj_ed_ent_rec* pr = find_ent_rec(ed, parent_uuid);
        r = rmj_ecs_set_parent(ecs, e, pr->entity);
    }
    if (rmj_result_is_ok(r)) r = rmj_ecs_propagate_transforms(ecs);
    if (!rmj_result_is_ok(r)) {
        if (rmj_ecs_entity_is_alive(ecs, e)) (void)rmj_ecs_entity_destroy(ecs, e);
        rmj_free_aligned(ed->alloc, before, blen + 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
        return r;
    }

    rmj_entity_uuid uuid = ed->next_uuid++;
    memset(slot, 0, sizeof(*slot));
    slot->uuid = uuid;
    slot->entity = e;
    slot->parent_uuid = parent_uuid;
    copy_str(slot->name, sizeof(slot->name), (name && name[0]) ? name : "Entity");
    slot->active = true;
    r = push_tx(ed, "Create Entity", before, blen);
    if (rmj_result_is_ok(r) && out_uuid) *out_uuid = uuid;
    return r;
}

rmj_result rmj_editor_cmd_destroy_entity(rmj_editor* ed, rmj_entity_uuid uuid) {
    if (!ed || ed->pie_active) return ed ? RMJ_ERR_INVALID_STATE : RMJ_ERR_INVALID_ARG;
    rmj_ed_ent_rec* rec = find_ent_rec(ed, uuid);
    if (!rec) return RMJ_ERR_NOT_FOUND;

    char* before = NULL;
    rmj_usize blen = 0U;
    rmj_result r = serialize_scene_text(ed, &before, &blen);
    if (!rmj_result_is_ok(r)) return r;

    /* Detach children cleanly to root */
    for (rmj_u32 i = 0U; i < ed->ent_count; ++i) {
        if (ed->entities[i].active && ed->entities[i].parent_uuid == uuid) {
            ed->entities[i].parent_uuid = RMJ_ENTITY_UUID_INVALID;
        }
    }
    rmj_ecs_world* ecs = rmj_runtime_ecs(ed->rt);
    (void)rmj_ecs_entity_destroy(ecs, rec->entity);
    rec->active = false;
    (void)rmj_ecs_propagate_transforms(ecs);
    return push_tx(ed, "Destroy Entity", before, blen);
}

rmj_result rmj_editor_cmd_set_entity_name(rmj_editor* ed, rmj_entity_uuid uuid, const char* name) {
    if (!ed || !name || !name[0]) return RMJ_ERR_INVALID_ARG;
    if (ed->pie_active) return RMJ_ERR_INVALID_STATE;
    rmj_ed_ent_rec* rec = find_ent_rec(ed, uuid);
    if (!rec) return RMJ_ERR_NOT_FOUND;

    char* before = NULL;
    rmj_usize blen = 0U;
    rmj_result r = serialize_scene_text(ed, &before, &blen);
    if (!rmj_result_is_ok(r)) return r;
    copy_str(rec->name, sizeof(rec->name), name);
    return push_tx(ed, "Rename Entity", before, blen);
}

rmj_result rmj_editor_cmd_set_parent(rmj_editor* ed, rmj_entity_uuid child_uuid,
                                     rmj_entity_uuid parent_uuid) {
    if (!ed || ed->pie_active) return ed ? RMJ_ERR_INVALID_STATE : RMJ_ERR_INVALID_ARG;
    rmj_ed_ent_rec* ch = find_ent_rec(ed, child_uuid);
    if (!ch) return RMJ_ERR_NOT_FOUND;
    rmj_entity pe = RMJ_ENTITY_INVALID;
    if (parent_uuid != RMJ_ENTITY_UUID_INVALID) {
        rmj_ed_ent_rec* pr = find_ent_rec(ed, parent_uuid);
        if (!pr) return RMJ_ERR_NOT_FOUND;
        pe = pr->entity;
    }

    char* before = NULL;
    rmj_usize blen = 0U;
    rmj_result r = serialize_scene_text(ed, &before, &blen);
    if (!rmj_result_is_ok(r)) return r;

    rmj_ecs_world* ecs = rmj_runtime_ecs(ed->rt);
    r = rmj_ecs_set_parent(ecs, ch->entity, pe);
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(ed->alloc, before, blen + 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
        return r;
    }
    ch->parent_uuid = parent_uuid;
    (void)rmj_ecs_propagate_transforms(ecs);
    return push_tx(ed, "Reparent Entity", before, blen);
}

rmj_result rmj_editor_cmd_add_component(rmj_editor* ed, rmj_entity_uuid uuid, const char* comp_name) {
    if (!ed || !comp_name) return RMJ_ERR_INVALID_ARG;
    if (ed->pie_active) return RMJ_ERR_INVALID_STATE;
    rmj_ed_ent_rec* rec = find_ent_rec(ed, uuid);
    if (!rec) return RMJ_ERR_NOT_FOUND;
    rmj_ecs_world* ecs = rmj_runtime_ecs(ed->rt);

    if (strcmp(comp_name, RMJ_EDITOR_COMP_MESH) == 0 && rmj_ecs_has(ecs, rec->entity, ed->cid_mesh)) {
        return RMJ_ERR_INVALID_STATE;
    }
    if (strcmp(comp_name, RMJ_EDITOR_COMP_BODY) == 0 && rmj_ecs_has(ecs, rec->entity, ed->cid_body)) {
        return RMJ_ERR_INVALID_STATE;
    }

    char* before = NULL;
    rmj_usize blen = 0U;
    rmj_result r = serialize_scene_text(ed, &before, &blen);
    if (!rmj_result_is_ok(r)) return r;

    if (strcmp(comp_name, RMJ_EDITOR_COMP_MESH) == 0) {
        rmj_editor_mesh_comp def;
        r = rmj_reflect_construct_default(ed->reflect, ed->tid_mesh, &def);
        if (rmj_result_is_ok(r)) r = rmj_ecs_add(ecs, rec->entity, ed->cid_mesh, &def);
    } else if (strcmp(comp_name, RMJ_EDITOR_COMP_BODY) == 0) {
        rmj_editor_body_comp def;
        r = rmj_reflect_construct_default(ed->reflect, ed->tid_body, &def);
        if (rmj_result_is_ok(r)) r = rmj_ecs_add(ecs, rec->entity, ed->cid_body, &def);
    } else {
        r = RMJ_ERR_NOT_FOUND;
    }
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(ed->alloc, before, blen + 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
        return r;
    }
    return push_tx(ed, "Add Component", before, blen);
}

rmj_result rmj_editor_cmd_remove_component(rmj_editor* ed, rmj_entity_uuid uuid, const char* comp_name) {
    if (!ed || !comp_name) return RMJ_ERR_INVALID_ARG;
    if (ed->pie_active) return RMJ_ERR_INVALID_STATE;
    rmj_ed_ent_rec* rec = find_ent_rec(ed, uuid);
    if (!rec) return RMJ_ERR_NOT_FOUND;
    rmj_ecs_world* ecs = rmj_runtime_ecs(ed->rt);
    rmj_comp_id cid = RMJ_COMP_INVALID;
    if (strcmp(comp_name, RMJ_EDITOR_COMP_MESH) == 0) cid = ed->cid_mesh;
    else if (strcmp(comp_name, RMJ_EDITOR_COMP_BODY) == 0) cid = ed->cid_body;
    else return RMJ_ERR_NOT_FOUND;
    if (!rmj_ecs_has(ecs, rec->entity, cid)) return RMJ_ERR_NOT_FOUND;

    char* before = NULL;
    rmj_usize blen = 0U;
    rmj_result r = serialize_scene_text(ed, &before, &blen);
    if (!rmj_result_is_ok(r)) return r;
    (void)rmj_ecs_remove(ecs, rec->entity, cid);
    return push_tx(ed, "Remove Component", before, blen);
}

rmj_result rmj_editor_cmd_set_property(rmj_editor* ed, rmj_entity_uuid uuid,
                                       const char* comp_name, const char* field_path,
                                       const rmj_variant* value) {
    if (!ed || !comp_name || !field_path || !value) return RMJ_ERR_INVALID_ARG;
    if (ed->pie_active) return RMJ_ERR_INVALID_STATE;
    rmj_ed_ent_rec* rec = find_ent_rec(ed, uuid);
    if (!rec) return RMJ_ERR_NOT_FOUND;
    rmj_ecs_world* ecs = rmj_runtime_ecs(ed->rt);

    char* before = NULL;
    rmj_usize blen = 0U;
    rmj_result r = serialize_scene_text(ed, &before, &blen);
    if (!rmj_result_is_ok(r)) return r;

    if (strcmp(comp_name, RMJ_EDITOR_COMP_TRANSFORM) == 0) {
        rmj_comp_transform* tr = (rmj_comp_transform*)rmj_ecs_get(ecs, rec->entity, ed->cid_transform);
        if (!tr) r = RMJ_ERR_NOT_FOUND;
        else {
            rmj_editor_transform_data td = { tr->local };
            r = rmj_reflect_set_by_path(ed->reflect, ed->tid_transform, &td, field_path, value, NULL);
            if (rmj_result_is_ok(r)) {
                r = rmj_ecs_set_local_transform(ecs, rec->entity, td.local);
                if (rmj_result_is_ok(r)) r = rmj_ecs_propagate_transforms(ecs);
            }
        }
    } else if (strcmp(comp_name, RMJ_EDITOR_COMP_MESH) == 0) {
        rmj_editor_mesh_comp* mc = (rmj_editor_mesh_comp*)rmj_ecs_get(ecs, rec->entity, ed->cid_mesh);
        if (!mc) r = RMJ_ERR_NOT_FOUND;
        else r = rmj_reflect_set_by_path(ed->reflect, ed->tid_mesh, mc, field_path, value, NULL);
    } else if (strcmp(comp_name, RMJ_EDITOR_COMP_BODY) == 0) {
        rmj_editor_body_comp* bc = (rmj_editor_body_comp*)rmj_ecs_get(ecs, rec->entity, ed->cid_body);
        if (!bc) r = RMJ_ERR_NOT_FOUND;
        else r = rmj_reflect_set_by_path(ed->reflect, ed->tid_body, bc, field_path, value, NULL);
    } else {
        r = RMJ_ERR_NOT_FOUND;
    }

    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(ed->alloc, before, blen + 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
        return r;
    }
    return push_tx(ed, "Set Property", before, blen);
}

rmj_result rmj_editor_cmd_assign_mesh(rmj_editor* ed, rmj_entity_uuid uuid,
                                      rmj_asset_id mesh_id, rmj_asset_id material_id) {
    if (!ed || ed->pie_active) return ed ? RMJ_ERR_INVALID_STATE : RMJ_ERR_INVALID_ARG;
    rmj_ed_ent_rec* rec = find_ent_rec(ed, uuid);
    if (!rec) return RMJ_ERR_NOT_FOUND;

    rmj_aabb bounds = rmj_aabb_from_center_extents(rmj_v3(0.0f, 0.0f, 0.0f), rmj_v3(0.5f, 0.5f, 0.5f));
    if (mesh_id.value != 0ULL) {
        rmj_asset_h ah = rmj_asset_find_by_id(ed->assets, mesh_id);
        if (!rmj_handle_is_valid(ah.handle)) return RMJ_ERR_NOT_FOUND;
        if (rmj_asset_get_type(ed->assets, ah) != RMJ_ASSET_MESH ||
            rmj_asset_get_state(ed->assets, ah) != RMJ_ASSET_STATE_READY) {
            return RMJ_ERR_INVALID_ARG;
        }
        const rmj_mesh_payload* mp = (const rmj_mesh_payload*)rmj_asset_get_payload(ed->assets, ah);
        if (!mp) return RMJ_ERR_INVALID_STATE;
        bounds = mp->bounds;
    }
    if (material_id.value != 0ULL) {
        rmj_asset_h mh = rmj_asset_find_by_id(ed->assets, material_id);
        if (!rmj_handle_is_valid(mh.handle)) return RMJ_ERR_NOT_FOUND;
        if (rmj_asset_get_type(ed->assets, mh) != RMJ_ASSET_MATERIAL ||
            rmj_asset_get_state(ed->assets, mh) != RMJ_ASSET_STATE_READY) {
            return RMJ_ERR_INVALID_ARG;
        }
    }

    char* before = NULL;
    rmj_usize blen = 0U;
    rmj_result r = serialize_scene_text(ed, &before, &blen);
    if (!rmj_result_is_ok(r)) return r;

    rmj_ecs_world* ecs = rmj_runtime_ecs(ed->rt);
    rmj_editor_mesh_comp mc;
    const rmj_editor_mesh_comp* existing = (const rmj_editor_mesh_comp*)rmj_ecs_get_const(ecs, rec->entity, ed->cid_mesh);
    if (existing) {
        mc = *existing;
    } else {
        r = rmj_reflect_construct_default(ed->reflect, ed->tid_mesh, &mc);
        if (!rmj_result_is_ok(r)) {
            rmj_free_aligned(ed->alloc, before, blen + 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
            return r;
        }
    }
    mc.mesh_id = mesh_id;
    mc.material_id = material_id;
    mc.local_bounds = bounds;
    r = rmj_ecs_add(ecs, rec->entity, ed->cid_mesh, &mc);
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(ed->alloc, before, blen + 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
        return r;
    }
    return push_tx(ed, "Assign Mesh", before, blen);
}

bool rmj_editor_can_undo(const rmj_editor* ed) {
    return ed && !ed->pie_active && ed->undo_cursor > 0U;
}

bool rmj_editor_can_redo(const rmj_editor* ed) {
    return ed && !ed->pie_active && ed->undo_cursor < ed->undo_count;
}

const char* rmj_editor_undo_label(const rmj_editor* ed) {
    return rmj_editor_can_undo(ed) ? ed->undo_stack[ed->undo_cursor - 1U].label : "";
}

const char* rmj_editor_redo_label(const rmj_editor* ed) {
    return rmj_editor_can_redo(ed) ? ed->undo_stack[ed->undo_cursor].label : "";
}

rmj_result rmj_editor_undo(rmj_editor* ed) {
    if (!rmj_editor_can_undo(ed)) return RMJ_ERR_INVALID_STATE;
    const rmj_ed_tx* tx = &ed->undo_stack[ed->undo_cursor - 1U];
    rmj_result r = load_scene_from_text(ed, tx->before_scene, tx->before_len);
    if (!rmj_result_is_ok(r)) return r;
    ed->undo_cursor--;
    return RMJ_OK;
}

rmj_result rmj_editor_redo(rmj_editor* ed) {
    if (!rmj_editor_can_redo(ed)) return RMJ_ERR_INVALID_STATE;
    const rmj_ed_tx* tx = &ed->undo_stack[ed->undo_cursor];
    rmj_result r = load_scene_from_text(ed, tx->after_scene, tx->after_len);
    if (!rmj_result_is_ok(r)) return r;
    ed->undo_cursor++;
    return RMJ_OK;
}

static rmj_quat editor_quat_from_mat4(rmj_mat4 m) {
    rmj_f32 sx = rmj_v3_len(rmj_v3(m.m[0], m.m[1], m.m[2]));
    rmj_f32 sy = rmj_v3_len(rmj_v3(m.m[4], m.m[5], m.m[6]));
    rmj_f32 sz = rmj_v3_len(rmj_v3(m.m[8], m.m[9], m.m[10]));
    if (sx < 1e-6f || sy < 1e-6f || sz < 1e-6f) return rmj_quat_id();
    rmj_f32 m00 = m.m[0] / sx, m10 = m.m[1] / sx, m20 = m.m[2] / sx;
    rmj_f32 m01 = m.m[4] / sy, m11 = m.m[5] / sy, m21 = m.m[6] / sy;
    rmj_f32 m02 = m.m[8] / sz, m12 = m.m[9] / sz, m22 = m.m[10] / sz;
    rmj_f32 trace = m00 + m11 + m22;
    rmj_quat q;
    if (trace > 0.0f) {
        rmj_f32 s = sqrtf(trace + 1.0f) * 2.0f;
        q = (rmj_quat){ (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25f * s };
    } else if (m00 > m11 && m00 > m22) {
        rmj_f32 s = sqrtf(1.0f + m00 - m11 - m22) * 2.0f;
        q = (rmj_quat){ 0.25f * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s };
    } else if (m11 > m22) {
        rmj_f32 s = sqrtf(1.0f + m11 - m00 - m22) * 2.0f;
        q = (rmj_quat){ (m01 + m10) / s, 0.25f * s, (m12 + m21) / s, (m02 - m20) / s };
    } else {
        rmj_f32 s = sqrtf(1.0f + m22 - m00 - m11) * 2.0f;
        q = (rmj_quat){ (m02 + m20) / s, (m12 + m21) / s, 0.25f * s, (m10 - m01) / s };
    }
    return rmj_quat_norm(q);
}

rmj_result rmj_editor_pie_start(rmj_editor* ed) {
    if (!ed) return RMJ_ERR_INVALID_ARG;
    if (ed->pie_active) return RMJ_ERR_INVALID_STATE;
    char* snap = NULL;
    rmj_usize slen = 0U;
    rmj_result r = serialize_scene_text(ed, &snap, &slen);
    if (!rmj_result_is_ok(r)) return r;

    rmj_physics_world_desc pwd = RMJ_DESC_INIT(rmj_physics_world_desc);
    pwd.alloc = ed->alloc;
    pwd.gravity = rmj_v3(0.0f, -9.81f, 0.0f);
    rmj_physics_world* pw = NULL;
    r = rmj_physics_create(&pwd, &pw);
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(ed->alloc, snap, slen + 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
        return r;
    }

    rmj_ecs_world* ecs = rmj_runtime_ecs(ed->rt);
    r = rmj_ecs_propagate_transforms(ecs);
    for (rmj_u32 i = 0U; i < ed->ent_count && rmj_result_is_ok(r); ++i) {
        if (!ed->entities[i].active) continue;
        rmj_entity e = ed->entities[i].entity;
        const rmj_editor_body_comp* bc = (const rmj_editor_body_comp*)rmj_ecs_get_const(ecs, e, ed->cid_body);
        const rmj_comp_transform* tr = (const rmj_comp_transform*)rmj_ecs_get_const(ecs, e, ed->cid_transform);
        if (!bc || !tr) continue;

        if (bc->body_type > (rmj_u32)RMJ_PHYS_BODY_DYNAMIC ||
            bc->shape_type > (rmj_u32)RMJ_EDITOR_SHAPE_PLANE ||
            !isfinite(bc->mass) || (bc->body_type == (rmj_u32)RMJ_PHYS_BODY_DYNAMIC && bc->mass <= 0.0f)) {
            r = RMJ_ERR_INVALID_ARG;
            break;
        }

        rmj_phys_body_desc bd = RMJ_DESC_INIT(rmj_phys_body_desc);
        bd.entity = e;
        bd.type = (rmj_phys_body_type)bc->body_type;
        bd.position = rmj_v3(tr->world.m[12], tr->world.m[13], tr->world.m[14]);
        bd.rotation = editor_quat_from_mat4(tr->world);
        bd.mass = bc->mass;
        bd.friction = bc->friction;
        bd.restitution = bc->restitution;
        bd.is_trigger = bc->is_trigger;
        bd.shape.leaf.local_rot = rmj_quat_id();
        if (bc->shape_type == RMJ_EDITOR_SHAPE_SPHERE) {
            if (!isfinite(bc->radius) || bc->radius <= 0.0f) { r = RMJ_ERR_INVALID_ARG; break; }
            bd.shape.type = RMJ_PHYS_SHAPE_SPHERE;
            bd.shape.leaf.type = RMJ_PHYS_SHAPE_SPHERE;
            bd.shape.leaf.data.sphere.radius = bc->radius;
        } else if (bc->shape_type == RMJ_EDITOR_SHAPE_PLANE) {
            bd.shape.type = RMJ_PHYS_SHAPE_PLANE;
            bd.shape.leaf.type = RMJ_PHYS_SHAPE_PLANE;
            rmj_vec3 nrm = rmj_quat_rotate_v3(bd.rotation, rmj_v3(0.0f, 1.0f, 0.0f));
            bd.shape.leaf.data.plane.normal = nrm;
            bd.shape.leaf.data.plane.distance = rmj_v3_dot(nrm, bd.position);
        } else {
            if (bc->half_extents.x <= 0.0f || bc->half_extents.y <= 0.0f || bc->half_extents.z <= 0.0f) {
                r = RMJ_ERR_INVALID_ARG;
                break;
            }
            bd.shape.type = RMJ_PHYS_SHAPE_BOX;
            bd.shape.leaf.type = RMJ_PHYS_SHAPE_BOX;
            bd.shape.leaf.data.box.half_extents = bc->half_extents;
        }
        rmj_phys_body_h bh;
        r = rmj_physics_body_create(pw, &bd, &bh);
        if (rmj_result_is_ok(r)) {
            rmj_comp_physics_body bind = {
                .body = bh,
                .type = bd.type,
                .sync_to_ecs = (bd.type == RMJ_PHYS_BODY_DYNAMIC)
            };
            r = rmj_ecs_add(ecs, e, ed->cid_phys_binding, &bind);
            if (!rmj_result_is_ok(r)) (void)rmj_physics_body_destroy(pw, bh);
        }
    }

    if (!rmj_result_is_ok(r)) {
        for (rmj_u32 i = 0U; i < ed->ent_count; ++i) {
            if (ed->entities[i].active && rmj_ecs_has(ecs, ed->entities[i].entity, ed->cid_phys_binding)) {
                (void)rmj_ecs_remove(ecs, ed->entities[i].entity, ed->cid_phys_binding);
            }
        }
        rmj_physics_destroy(pw);
        rmj_free_aligned(ed->alloc, snap, slen + 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
        return r;
    }

    r = rmj_runtime_reset_clock(ed->rt);
    if (!rmj_result_is_ok(r)) {
        for (rmj_u32 i = 0U; i < ed->ent_count; ++i) {
            if (ed->entities[i].active && rmj_ecs_has(ecs, ed->entities[i].entity, ed->cid_phys_binding)) {
                (void)rmj_ecs_remove(ecs, ed->entities[i].entity, ed->cid_phys_binding);
            }
        }
        rmj_physics_destroy(pw);
        rmj_free_aligned(ed->alloc, snap, slen + 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
        return r;
    }

    if (ed->pie_snapshot) {
        rmj_free_aligned(ed->alloc, ed->pie_snapshot, ed->pie_snapshot_len + 1U,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
    }
    ed->pie_snapshot = snap;
    ed->pie_snapshot_len = slen;
    ed->pie_physics = pw;
    ed->pie_active = true;
    rmj_runtime_clear_quit(ed->rt);
    rmj_runtime_set_paused(ed->rt, false);
    return RMJ_OK;
}

rmj_result rmj_editor_pie_step(rmj_editor* ed, rmj_f32 dt) {
    if (!ed) return RMJ_ERR_INVALID_ARG;
    if (!ed->pie_active) return RMJ_ERR_INVALID_STATE;
    return rmj_runtime_step(ed->rt, dt);
}

rmj_result rmj_editor_pie_step_once(rmj_editor* ed) {
    if (!ed) return RMJ_ERR_INVALID_ARG;
    if (!ed->pie_active) return RMJ_ERR_INVALID_STATE;
    return rmj_runtime_step_once(ed->rt);
}

void rmj_editor_pie_set_paused(rmj_editor* ed, bool paused) {
    if (ed && ed->pie_active) rmj_runtime_set_paused(ed->rt, paused);
}

rmj_result rmj_editor_pie_set_time_scale(rmj_editor* ed, rmj_f32 scale) {
    if (!ed) return RMJ_ERR_INVALID_ARG;
    if (!ed->pie_active) return RMJ_ERR_INVALID_STATE;
    return rmj_runtime_set_time_scale(ed->rt, scale);
}

rmj_result rmj_editor_pie_stop(rmj_editor* ed) {
    if (!ed) return RMJ_ERR_INVALID_ARG;
    if (!ed->pie_active) return RMJ_ERR_INVALID_STATE;
    rmj_ecs_world* ecs = rmj_runtime_ecs(ed->rt);
    for (rmj_u32 i = 0U; i < ed->ent_count; ++i) {
        if (ed->entities[i].active && rmj_ecs_has(ecs, ed->entities[i].entity, ed->cid_phys_binding)) {
            (void)rmj_ecs_remove(ecs, ed->entities[i].entity, ed->cid_phys_binding);
        }
    }
    if (ed->pie_physics) {
        rmj_physics_destroy(ed->pie_physics);
        ed->pie_physics = NULL;
    }
    ed->pie_active = false;
    rmj_event_clear(rmj_runtime_events(ed->rt));
    rmj_runtime_clear_quit(ed->rt);
    rmj_runtime_set_paused(ed->rt, false);
    (void)rmj_runtime_set_time_scale(ed->rt, 1.0f);
    rmj_result r = RMJ_OK;
    if (ed->pie_snapshot) {
        r = load_scene_from_text(ed, ed->pie_snapshot, ed->pie_snapshot_len);
        if (rmj_result_is_ok(r)) {
            rmj_free_aligned(ed->alloc, ed->pie_snapshot, ed->pie_snapshot_len + 1U,
                             RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
            ed->pie_snapshot = NULL;
            ed->pie_snapshot_len = 0U;
        }
    }
    return r;
}

bool rmj_editor_is_pie_active(const rmj_editor* ed) {
    return ed ? ed->pie_active : false;
}

const rmj_project_desc* rmj_editor_project_desc(const rmj_editor* ed) {
    return ed ? &ed->proj : NULL;
}

const char* rmj_editor_project_dir(const rmj_editor* ed) {
    return ed ? ed->project_dir : "";
}

const rmj_reflect_registry* rmj_editor_reflect(const rmj_editor* ed) {
    return ed ? ed->reflect : NULL;
}

const rmj_asset_manager* rmj_editor_assets(const rmj_editor* ed) {
    return ed ? ed->assets : NULL;
}

const rmj_asset_db* rmj_editor_asset_db(const rmj_editor* ed) {
    return ed ? ed->asset_db : NULL;
}

rmj_result rmj_editor_ddc_stats(rmj_editor* ed, rmj_ddc_stats* out_stats) {
    if (!ed || !out_stats) return RMJ_ERR_INVALID_ARG;
    memset(out_stats, 0, sizeof(*out_stats));
    if (!ed->ddc) return RMJ_ERR_INVALID_STATE;
    rmj_ddc_get_stats(ed->ddc, out_stats);
    return RMJ_OK;
}

rmj_u32 rmj_editor_asset_count(const rmj_editor* ed) {
    return ed ? ed->cat_count : 0U;
}

bool rmj_editor_asset_at(const rmj_editor* ed, rmj_u32 index, rmj_editor_asset_info* out_info) {
    if (!ed || !out_info || index >= ed->cat_count) return false;
    *out_info = ed->catalog[index];
    return true;
}

rmj_u32 rmj_editor_entity_count(const rmj_editor* ed) {
    if (!ed) return 0U;
    rmj_u32 n = 0U;
    for (rmj_u32 i = 0U; i < ed->ent_count; ++i) {
        if (ed->entities[i].active) n++;
    }
    return n;
}

rmj_entity_uuid rmj_editor_entity_uuid_at(const rmj_editor* ed, rmj_u32 index) {
    if (!ed) return RMJ_ENTITY_UUID_INVALID;
    rmj_u32 seen = 0U;
    for (rmj_u32 i = 0U; i < ed->ent_count; ++i) {
        if (!ed->entities[i].active) continue;
        if (seen == index) return ed->entities[i].uuid;
        seen++;
    }
    return RMJ_ENTITY_UUID_INVALID;
}

const char* rmj_editor_entity_name(const rmj_editor* ed, rmj_entity_uuid uuid) {
    const rmj_ed_ent_rec* r = find_ent_rec_c(ed, uuid);
    return r ? r->name : NULL;
}

rmj_entity_uuid rmj_editor_entity_parent(const rmj_editor* ed, rmj_entity_uuid uuid) {
    const rmj_ed_ent_rec* r = find_ent_rec_c(ed, uuid);
    return r ? r->parent_uuid : RMJ_ENTITY_UUID_INVALID;
}

bool rmj_editor_entity_has_component(const rmj_editor* ed, rmj_entity_uuid uuid, const char* comp_name) {
    const rmj_ed_ent_rec* r = find_ent_rec_c(ed, uuid);
    if (!r || !comp_name) return false;
    const rmj_ecs_world* ecs = rmj_runtime_ecs(ed->rt);
    if (strcmp(comp_name, RMJ_EDITOR_COMP_TRANSFORM) == 0) return rmj_ecs_has(ecs, r->entity, ed->cid_transform);
    if (strcmp(comp_name, RMJ_EDITOR_COMP_MESH) == 0) return rmj_ecs_has(ecs, r->entity, ed->cid_mesh);
    if (strcmp(comp_name, RMJ_EDITOR_COMP_BODY) == 0) return rmj_ecs_has(ecs, r->entity, ed->cid_body);
    return false;
}

bool rmj_editor_entity_get_world_matrix(const rmj_editor* ed, rmj_entity_uuid uuid, rmj_mat4* out_world) {
    if (!out_world) return false;
    const rmj_ed_ent_rec* r = find_ent_rec_c(ed, uuid);
    if (!r) return false;
    const rmj_comp_transform* tr = (const rmj_comp_transform*)rmj_ecs_get_const(
        rmj_runtime_ecs(ed->rt), r->entity, ed->cid_transform);
    if (!tr) return false;
    *out_world = tr->world;
    return true;
}

rmj_result rmj_editor_entity_get_property(const rmj_editor* ed, rmj_entity_uuid uuid,
                                          const char* comp_name, const char* field_path,
                                          rmj_variant* out_val) {
    if (!ed || !comp_name || !field_path || !out_val) return RMJ_ERR_INVALID_ARG;
    const rmj_ed_ent_rec* r = find_ent_rec_c(ed, uuid);
    if (!r) return RMJ_ERR_NOT_FOUND;
    const rmj_ecs_world* ecs = rmj_runtime_ecs(ed->rt);
    if (strcmp(comp_name, RMJ_EDITOR_COMP_TRANSFORM) == 0) {
        const rmj_comp_transform* tr = (const rmj_comp_transform*)rmj_ecs_get_const(ecs, r->entity, ed->cid_transform);
        if (!tr) return RMJ_ERR_NOT_FOUND;
        rmj_editor_transform_data td = { tr->local };
        return rmj_reflect_get_by_path(ed->reflect, ed->tid_transform, &td, field_path, out_val);
    }
    if (strcmp(comp_name, RMJ_EDITOR_COMP_MESH) == 0) {
        const rmj_editor_mesh_comp* mc = (const rmj_editor_mesh_comp*)rmj_ecs_get_const(ecs, r->entity, ed->cid_mesh);
        if (!mc) return RMJ_ERR_NOT_FOUND;
        return rmj_reflect_get_by_path(ed->reflect, ed->tid_mesh, mc, field_path, out_val);
    }
    if (strcmp(comp_name, RMJ_EDITOR_COMP_BODY) == 0) {
        const rmj_editor_body_comp* bc = (const rmj_editor_body_comp*)rmj_ecs_get_const(ecs, r->entity, ed->cid_body);
        if (!bc) return RMJ_ERR_NOT_FOUND;
        return rmj_reflect_get_by_path(ed->reflect, ed->tid_body, bc, field_path, out_val);
    }
    return RMJ_ERR_NOT_FOUND;
}

rmj_u64 rmj_editor_world_hash(const rmj_editor* ed) {
    if (!ed) return 0ULL;
    char* txt = NULL;
    rmj_usize len = 0U;
    if (!rmj_result_is_ok(serialize_scene_text(ed, &txt, &len))) return 0ULL;
    rmj_u64 h = rmj_hash_fnv1a_64(txt, len);
    rmj_free_aligned(ed->alloc, txt, len + 1U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_EDITOR);
    return h;
}
