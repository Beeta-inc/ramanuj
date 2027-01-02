#include "ramanuj/core/log.h"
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

typedef struct dyn_f32_vec {
    rmj_f32 data[16];
    rmj_u32 count;
} dyn_f32_vec;

static rmj_u32 vec_count(const void* c) { return ((const dyn_f32_vec*)c)->count; }
static void* vec_elem(void* c, rmj_u32 i) { return &((dyn_f32_vec*)c)->data[i]; }
static const void* vec_elem_c(const void* c, rmj_u32 i) { return &((const dyn_f32_vec*)c)->data[i]; }
static rmj_result vec_resize(void* c, rmj_u32 n) {
    if (n > 16U) return RMJ_ERR_CAPACITY;
    ((dyn_f32_vec*)c)->count = n;
    return RMJ_OK;
}
static void vec_clear(void* c) { ((dyn_f32_vec*)c)->count = 0U; }

static const rmj_array_vtable g_f32_vec_vt = { vec_count, vec_elem, vec_elem_c, vec_resize, vec_clear };

typedef struct wheel_cfg {
    rmj_f32 stiffness;
    rmj_f32 radius;
} wheel_cfg;

typedef struct actor_base {
    char name[32];
    rmj_i32 id;
    rmj_u32 mobility; /* enum */
} actor_base;

typedef struct vehicle_cfg {
    actor_base base;
    rmj_f32 max_speed;
    rmj_f32 locked_id;
    wheel_cfg wheels[4];
    dyn_f32_vec gear_ratios;
    rmj_u32 notify_count;
} vehicle_cfg;

static void on_veh_prop_changed(void* inst, const rmj_field_desc* field, void* ctx) {
    (void)field;
    vehicle_cfg* v = (vehicle_cfg*)inst;
    v->notify_count++;
    if (ctx) (*(rmj_u32*)ctx)++;
}

static rmj_result on_veh_validate(const void* inst, char* out_err, rmj_usize err_cap) {
    const vehicle_cfg* v = (const vehicle_cfg*)inst;
    if (v->max_speed < 0.0f) {
        if (out_err && err_cap > 0U) snprintf(out_err, err_cap, "max_speed must be >= 0");
        return RMJ_ERR_INVALID_ARG;
    }
    return RMJ_OK;
}

static rmj_result method_boost(void* inst, const rmj_variant* args, rmj_u32 argc,
                               rmj_variant* out_ret, void* user_data) {
    (void)user_data;
    if (argc != 1U) return RMJ_ERR_INVALID_ARG;
    vehicle_cfg* v = (vehicle_cfg*)inst;
    v->max_speed += (rmj_f32)args[0].val.f64;
    if (out_ret) {
        out_ret->type = RMJ_FIELD_F32;
        out_ret->val.f64 = (rmj_f64)v->max_speed;
    }
    return RMJ_OK;
}

/* Schema evolution test types (v1 -> v2) */
typedef struct save_v1 {
    rmj_f32 old_mass;
    rmj_f32 speed;
    rmj_u32 removed_field;
} save_v1;

typedef struct save_v2 {
    rmj_f32 mass;      /* renamed from old_mass */
    rmj_f64 speed;     /* widened F32 -> F64 */
    rmj_i32 new_level; /* new field -> CDO default */
    rmj_u32 migrated_from;
} save_v2;

static rmj_result on_save_v2_migrate(rmj_u32 from_ver, rmj_u32 to_ver, void* inst) {
    (void)to_ver;
    ((save_v2*)inst)->migrated_from = from_ver;
    return RMJ_OK;
}

static int test_full_reflection_pipeline(void) {
    rmj_reflect_registry* reg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_create(NULL, 8U, &reg)));

    /* 1. Enum with deprecated alias */
    static const rmj_enum_entry mob_entries[] = {
        { "Static",     "Static",     "Immovable",   NULL,       0 },
        { "Stationary", "Stationary", "Fixed pos",   NULL,       1 },
        { "Movable",    "Movable",    "Dynamic",     "Dynamic",  2 }
    };
    rmj_enum_desc ed = RMJ_DESC_INIT(rmj_enum_desc);
    ed.name = "EMobility";
    ed.underlying_size = sizeof(rmj_u32);
    ed.entries = mob_entries;
    ed.entry_count = 3U;
    rmj_type_id mob_tid = RMJ_TYPE_ID_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register_enum(reg, &ed, &mob_tid)));

    rmj_i64 ev = 0;
    ASSERT_TRUE(rmj_enum_value_from_name(rmj_reflect_find_enum_by_id(reg, mob_tid), "Dynamic", &ev) && ev == 2);
    ASSERT_TRUE(strcmp(rmj_enum_name_from_value(rmj_reflect_find_enum_by_id(reg, mob_tid), 1), "Stationary") == 0);

    /* 2. Nested struct wheel_cfg */
    static const rmj_field_desc wheel_fields[] = {
        { .name = "stiffness", .type = RMJ_FIELD_F32, .offset = offsetof(wheel_cfg, stiffness), .size = sizeof(rmj_f32),
          .flags = RMJ_FIELD_FLAG_SERIALIZE | RMJ_FIELD_FLAG_CLAMPED,
          .meta = { .units = "N/m", .clamp_min = 1000.0, .clamp_max = 100000.0 } },
        { .name = "radius",    .type = RMJ_FIELD_F32, .offset = offsetof(wheel_cfg, radius),    .size = sizeof(rmj_f32),
          .flags = RMJ_FIELD_FLAG_SERIALIZE, .meta = { .units = "m" } }
    };
    rmj_type_desc wtd = RMJ_DESC_INIT(rmj_type_desc);
    wtd.name = "wheel_cfg"; wtd.kind = RMJ_TYPE_STRUCT; wtd.size = sizeof(wheel_cfg);
    wtd.fields = wheel_fields; wtd.field_count = 2U;
    rmj_type_id wheel_tid = RMJ_TYPE_ID_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register(reg, &wtd, &wheel_tid)));

    /* 3. Base class actor_base */
    static const rmj_field_desc base_fields[] = {
        { .name = "name",     .type = RMJ_FIELD_STRING, .offset = offsetof(actor_base, name),     .size = 32U, .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "id",       .type = RMJ_FIELD_I32,    .offset = offsetof(actor_base, id),       .size = 4U,  .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "mobility", .type = RMJ_FIELD_ENUM,   .sub_type_id = 0, .offset = offsetof(actor_base, mobility), .size = 4U, .elem_size = 4U, .flags = RMJ_FIELD_FLAG_SERIALIZE }
    };
    rmj_field_desc bf_copy[3];
    memcpy(bf_copy, base_fields, sizeof(bf_copy));
    bf_copy[2].sub_type_id = mob_tid;

    actor_base base_cdo;
    memset(&base_cdo, 0, sizeof(base_cdo));
    strcpy(base_cdo.name, "Actor");
    base_cdo.id = 1;
    base_cdo.mobility = 2U;

    rmj_type_desc btd = RMJ_DESC_INIT(rmj_type_desc);
    btd.name = "actor_base"; btd.kind = RMJ_TYPE_CLASS; btd.size = sizeof(actor_base);
    btd.default_instance = &base_cdo; btd.fields = bf_copy; btd.field_count = 3U;
    rmj_type_id base_tid = RMJ_TYPE_ID_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register(reg, &btd, &base_tid)));

    /* 4. Derived class vehicle_cfg with CDO, fixed array of structs, dynamic array, callbacks & method */
    static const rmj_param_desc boost_params[] = { { "delta", RMJ_FIELD_F32, 0 } };
    static const rmj_method_desc veh_methods[] = {
        { .name = "boost", .flags = RMJ_METHOD_FLAG_EDITOR_CALLABLE,
          .params = boost_params, .param_count = 1U, .return_type = RMJ_FIELD_F32,
          .has_return = true, .invoke = method_boost }
    };
    rmj_field_desc veh_fields[4] = {
        { .name = "max_speed",   .type = RMJ_FIELD_F32, .offset = offsetof(vehicle_cfg, max_speed), .size = 4U,
          .flags = RMJ_FIELD_FLAG_SERIALIZE | RMJ_FIELD_FLAG_CLAMPED, .meta = { .units = "m/s", .clamp_min = 0.0, .clamp_max = 120.0 } },
        { .name = "locked_id",   .type = RMJ_FIELD_F32, .offset = offsetof(vehicle_cfg, locked_id), .size = 4U,
          .flags = RMJ_FIELD_FLAG_READ_ONLY | RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "wheels",      .type = RMJ_FIELD_STRUCT, .sub_type_id = wheel_tid,
          .container = RMJ_CONTAINER_FIXED_ARRAY, .array_len = 4U,
          .offset = offsetof(vehicle_cfg, wheels), .size = sizeof(wheel_cfg) * 4U, .elem_size = sizeof(wheel_cfg),
          .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "gear_ratios", .type = RMJ_FIELD_F32,
          .container = RMJ_CONTAINER_DYNAMIC_ARRAY, .array_ops = &g_f32_vec_vt,
          .offset = offsetof(vehicle_cfg, gear_ratios), .size = sizeof(dyn_f32_vec), .elem_size = sizeof(rmj_f32),
          .flags = RMJ_FIELD_FLAG_SERIALIZE }
    };

    vehicle_cfg cdo;
    memset(&cdo, 0, sizeof(cdo));
    cdo.base = base_cdo;
    cdo.max_speed = 40.0f;
    cdo.locked_id = 7.0f;
    for (int i = 0; i < 4; ++i) { cdo.wheels[i].stiffness = 22000.0f; cdo.wheels[i].radius = 0.35f; }
    cdo.gear_ratios.count = 2U;
    cdo.gear_ratios.data[0] = 3.2f;
    cdo.gear_ratios.data[1] = 2.1f;

    rmj_type_desc vtd = RMJ_DESC_INIT(rmj_type_desc);
    vtd.name = "vehicle_cfg"; vtd.version = 1U; vtd.kind = RMJ_TYPE_CLASS;
    vtd.base_type_id = base_tid; vtd.size = sizeof(vehicle_cfg);
    vtd.default_instance = &cdo; vtd.fields = veh_fields; vtd.field_count = 4U;
    vtd.methods = veh_methods; vtd.method_count = 1U;
    vtd.on_property_changed = on_veh_prop_changed;
    vtd.on_validate = on_veh_validate;
    rmj_type_id veh_tid = RMJ_TYPE_ID_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register(reg, &vtd, &veh_tid)));

    /* Inheritance check */
    ASSERT_TRUE(rmj_reflect_is_derived_from(reg, veh_tid, base_tid));
    const rmj_field_desc* flat[16];
    rmj_u32 flat_cnt = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_collect_fields(reg, veh_tid, flat, 16U, &flat_cnt)));
    ASSERT_TRUE(flat_cnt == 7U && strcmp(flat[0]->name, "name") == 0 && strcmp(flat[3]->name, "max_speed") == 0);

    /* CDO construction, path get/set, clamping, READ_ONLY, enum validation, notify */
    vehicle_cfg a;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_construct_default(reg, veh_tid, &a)));
    ASSERT_TRUE(rmj_reflect_field_is_default(reg, veh_tid, &a, flat[3]));

    rmj_u32 ctx_notifies = 0U;
    rmj_variant vset = { .type = RMJ_FIELD_F32, .val = { .f64 = 999.0 } }; /* clamped to 120 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_set_by_path(reg, veh_tid, &a, "max_speed", &vset, &ctx_notifies)));
    ASSERT_TRUE(rmj_approx_eqf(a.max_speed, 120.0f, 1e-5f) && ctx_notifies == 1U && a.notify_count == 1U);
    ASSERT_TRUE(!rmj_reflect_field_is_default(reg, veh_tid, &a, flat[3]));

    /* READ_ONLY rejected */
    ASSERT_TRUE(rmj_reflect_set_by_path(reg, veh_tid, &a, "locked_id", &vset, NULL) == RMJ_ERR_INVALID_STATE);

    /* Invalid enum rejected */
    rmj_variant bad_enum = { .type = RMJ_FIELD_ENUM, .val = { .i64 = 99 } };
    ASSERT_TRUE(rmj_reflect_set_by_path(reg, veh_tid, &a, "mobility", &bad_enum, NULL) == RMJ_ERR_INVALID_ARG);

    /* Nested fixed-array struct path edit */
    rmj_variant wstiff = { .type = RMJ_FIELD_F32, .val = { .f64 = 35000.0 } };
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_set_by_path(reg, veh_tid, &a, "wheels[2].stiffness", &wstiff, NULL)));
    rmj_variant wout;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_get_by_path(reg, veh_tid, &a, "wheels[2].stiffness", &wout)));
    ASSERT_TRUE(fabs(wout.val.f64 - 35000.0) < 1e-3);

    /* Dynamic array append + full vs delta binary size */
    a.gear_ratios.data[2] = 1.4f;
    a.gear_ratios.count = 3U;

    rmj_u8* full_buf = NULL; rmj_usize full_sz = 0U;
    rmj_u8* delta_buf = NULL; rmj_usize delta_sz = 0U;
    rmj_reflect_serde_opts delta_opts = { 0U, 0U, true, true };
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_pack_binary(reg, NULL, veh_tid, &a, NULL, &full_buf, &full_sz)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_pack_binary(reg, NULL, veh_tid, &a, &delta_opts, &delta_buf, &delta_sz)));
    ASSERT_TRUE(delta_sz < full_sz);

    vehicle_cfg b;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_unpack_binary(reg, veh_tid, &b, &delta_opts, delta_buf, delta_sz)));
    ASSERT_TRUE(rmj_approx_eqf(b.max_speed, 120.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(b.wheels[2].stiffness, 35000.0f, 1e-3f));
    ASSERT_TRUE(b.gear_ratios.count == 3U && rmj_approx_eqf(b.gear_ratios.data[2], 1.4f, 1e-5f));
    ASSERT_TRUE(strcmp(b.base.name, "Actor") == 0);

    rmj_free_aligned(NULL, full_buf, full_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    rmj_free_aligned(NULL, delta_buf, delta_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);

    /* Undo / Redo diff & patch */
    vehicle_cfg prev = a;
    a.max_speed = 55.0f;
    rmj_bin_writer undo_w, redo_w;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_init(&undo_w, NULL, 64U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_init(&redo_w, NULL, 64U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_diff_binary(reg, veh_tid, &a, &prev, NULL, &undo_w)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_diff_binary(reg, veh_tid, &prev, &a, NULL, &redo_w)));

    rmj_bin_reader undo_r = { undo_w.data, undo_w.size, 0U, RMJ_OK };
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_patch_binary(reg, veh_tid, &a, NULL, &undo_r)));
    ASSERT_TRUE(rmj_approx_eqf(a.max_speed, 120.0f, 1e-5f));
    rmj_bin_reader redo_r = { redo_w.data, redo_w.size, 0U, RMJ_OK };
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_patch_binary(reg, veh_tid, &a, NULL, &redo_r)));
    ASSERT_TRUE(rmj_approx_eqf(a.max_speed, 55.0f, 1e-5f));
    rmj_bin_writer_destroy(&undo_w);
    rmj_bin_writer_destroy(&redo_w);

    /* Method reflection invocation */
    rmj_variant barg = { .type = RMJ_FIELD_F32, .val = { .f64 = 15.0 } };
    rmj_variant bret;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_invoke(reg, veh_tid, &a, "boost", &barg, 1U, &bret)));
    ASSERT_TRUE(rmj_approx_eqf(a.max_speed, 70.0f, 1e-5f) && fabs(bret.val.f64 - 70.0) < 1e-5);

    /* Text dump (now emits all 26 types, nested structs, and containers) */
    char txt[2048];
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_dump_text(reg, veh_tid, &a, txt, sizeof(txt), NULL)));
    ASSERT_TRUE(strstr(txt, "vehicle_cfg") != NULL && strstr(txt, "Movable") != NULL &&
                strstr(txt, "wheel_cfg") != NULL && strstr(txt, "gear_ratios") != NULL);

    /* Hash table auto-grow stress & module unregister (hot-reload .so simulation) */
    const rmj_module_id MOD_GAME = 42ULL;
    for (int i = 0; i < 200; ++i) {
        char nm[64];
        snprintf(nm, sizeof(nm), "game::DynType_%d", i);
        rmj_type_desc dt = RMJ_DESC_INIT(rmj_type_desc);
        dt.module_id = MOD_GAME; dt.name = nm; dt.size = 16U;
        ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register(reg, &dt, NULL)));
    }
    ASSERT_TRUE(rmj_reflect_find_by_name(reg, "game::DynType_199") != NULL);
    ASSERT_TRUE(rmj_reflect_unregister_module(reg, MOD_GAME) == 200U);
    ASSERT_TRUE(rmj_reflect_find_by_name(reg, "game::DynType_199") == NULL);
    ASSERT_TRUE(rmj_reflect_find_by_name(reg, "vehicle_cfg") != NULL);

    rmj_reflect_destroy(reg);
    return 0;
}

static int test_schema_migration(void) {
    rmj_reflect_registry* r1 = NULL;
    rmj_reflect_registry* r2 = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_create(NULL, 8U, &r1)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_create(NULL, 8U, &r2)));

    static const rmj_field_desc f1[] = {
        { .name = "old_mass",      .type = RMJ_FIELD_F32, .offset = offsetof(save_v1, old_mass),      .size = 4U, .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "speed",         .type = RMJ_FIELD_F32, .offset = offsetof(save_v1, speed),         .size = 4U, .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "removed_field", .type = RMJ_FIELD_U32, .offset = offsetof(save_v1, removed_field), .size = 4U, .flags = RMJ_FIELD_FLAG_SERIALIZE }
    };
    rmj_type_desc t1 = RMJ_DESC_INIT(rmj_type_desc);
    t1.name = "player_save"; t1.version = 1U; t1.size = sizeof(save_v1); t1.fields = f1; t1.field_count = 3U;
    rmj_type_id tid1 = 0ULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register(r1, &t1, &tid1)));

    static const rmj_field_desc f2[] = {
        { .name = "mass",      .type = RMJ_FIELD_F32, .offset = offsetof(save_v2, mass),      .size = 4U, .flags = RMJ_FIELD_FLAG_SERIALIZE, .meta = { .deprecated_name = "old_mass" } },
        { .name = "speed",     .type = RMJ_FIELD_F64, .offset = offsetof(save_v2, speed),     .size = 8U, .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "new_level", .type = RMJ_FIELD_I32, .offset = offsetof(save_v2, new_level), .size = 4U, .flags = RMJ_FIELD_FLAG_SERIALIZE }
    };
    save_v2 def2 = { 10.0f, 1.0, 5, 0U };
    rmj_type_desc t2 = RMJ_DESC_INIT(rmj_type_desc);
    t2.name = "player_save"; t2.version = 2U; t2.size = sizeof(save_v2);
    t2.default_instance = &def2; t2.fields = f2; t2.field_count = 3U; t2.on_migrate = on_save_v2_migrate;
    rmj_type_id tid2 = 0ULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register(r2, &t2, &tid2)));

    save_v1 src = { 75.5f, 12.25f, 999U };
    rmj_u8* blob = NULL; rmj_usize blob_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_pack_binary(r1, NULL, tid1, &src, NULL, &blob, &blob_sz)));

    save_v2 dst;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_unpack_binary(r2, tid2, &dst, NULL, blob, blob_sz)));
    ASSERT_TRUE(rmj_approx_eqf(dst.mass, 75.5f, 1e-5f)); /* renamed from old_mass */
    ASSERT_TRUE(fabs(dst.speed - 12.25) < 1e-5);         /* coerced F32 -> F64 */
    ASSERT_TRUE(dst.new_level == 5);                     /* default from CDO */
    ASSERT_TRUE(dst.migrated_from == 1U);                /* on_migrate invoked */

    rmj_free_aligned(NULL, blob, blob_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    rmj_reflect_destroy(r1);
    rmj_reflect_destroy(r2);
    return 0;
}

static rmj_u32 g_dos_resize_calls = 0U;
static rmj_result dos_resize(void* c, rmj_u32 n) {
    g_dos_resize_calls++;
    return vec_resize(c, n);
}
static const rmj_array_vtable g_dos_vec_vt = { vec_count, vec_elem, vec_elem_c, dos_resize, vec_clear };

typedef struct wave1b_root {
    dyn_f32_vec items;
    rmj_u32 bits;
    rmj_u64 big_id;
    rmj_vec3 pos;
    rmj_u32 notifies;
} wave1b_root;

static void on_w1b_changed(void* inst, const rmj_field_desc* f, void* ctx) {
    (void)f; (void)ctx;
    ((wave1b_root*)inst)->notifies++;
}

static int test_reflect_wave1b_regressions(void) {
    rmj_reflect_registry* reg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_create(NULL, 8U, &reg)));

    static const rmj_enum_entry bf_entries[] = {
        { "Read",  "Read",  NULL, NULL, 1 },
        { "Write", "Write", NULL, NULL, 2 },
        { "Exec",  "Exec",  NULL, NULL, 4 }
    };
    rmj_enum_desc bfd = RMJ_DESC_INIT(rmj_enum_desc);
    bfd.name = "EAccess"; bfd.is_bitflags = true; bfd.underlying_size = 4U;
    bfd.entries = bf_entries; bfd.entry_count = 3U;
    rmj_type_id bf_tid = 0ULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register_enum(reg, &bfd, &bf_tid)));

    rmj_field_desc fields[] = {
        { .name = "items",  .type = RMJ_FIELD_F32, .container = RMJ_CONTAINER_DYNAMIC_ARRAY,
          .array_ops = &g_dos_vec_vt, .offset = offsetof(wave1b_root, items),
          .size = sizeof(dyn_f32_vec), .elem_size = sizeof(rmj_f32), .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "bits",   .type = RMJ_FIELD_BITFLAGS, .sub_type_id = bf_tid,
          .offset = offsetof(wave1b_root, bits), .size = 4U, .elem_size = 4U, .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "big_id", .type = RMJ_FIELD_U64,
          .offset = offsetof(wave1b_root, big_id), .size = 8U, .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "pos",    .type = RMJ_FIELD_VEC3,
          .offset = offsetof(wave1b_root, pos), .size = sizeof(rmj_vec3), .flags = RMJ_FIELD_FLAG_SERIALIZE }
    };
    rmj_type_desc td = RMJ_DESC_INIT(rmj_type_desc);
    td.name = "wave1b_root"; td.version = 3U; td.size = sizeof(wave1b_root);
    td.fields = fields; td.field_count = 4U; td.on_property_changed = on_w1b_changed;
    rmj_type_id tid = 0ULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register(reg, &td, &tid)));

    wave1b_root obj;
    memset(&obj, 0, sizeof(obj));
    obj.bits = 1U | 4U;
    obj.big_id = 0xFFFFFFFFFFFFFFF5ULL;

    /* Type mismatch rejected */
    rmj_variant wrong = { .type = RMJ_FIELD_F64, .val = { .f64 = 1.0 } };
    ASSERT_TRUE(rmj_reflect_set_by_path(reg, tid, &obj, "big_id", &wrong, NULL) == RMJ_ERR_INVALID_ARG);

    /* NaN rejected on VEC3 */
    rmj_variant nan_v = { .type = RMJ_FIELD_VEC3, .val = { .v3 = rmj_v3(0.0f, 0.0f / 0.0f, 1.0f) } };
    ASSERT_TRUE(rmj_reflect_set_by_path(reg, tid, &obj, "pos", &nan_v, NULL) == RMJ_ERR_INVALID_ARG);

    /* Invalid path syntax rejected */
    rmj_variant out_v;
    ASSERT_TRUE(rmj_reflect_get_by_path(reg, tid, &obj, "items[0]junk", &out_v) == RMJ_ERR_INVALID_ARG);
    ASSERT_TRUE(rmj_reflect_get_by_path(reg, tid, &obj, "items", &out_v) == RMJ_ERR_INVALID_ARG);
    ASSERT_TRUE(rmj_reflect_get_by_path(reg, tid, &obj, "big_id[0]", &out_v) == RMJ_ERR_INVALID_ARG);

    /* Bitflags unsigned round-trip & text dump */
    rmj_variant bv = { .type = RMJ_FIELD_BITFLAGS, .val = { .u64 = 0x80000005ULL } };
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_set_by_path(reg, tid, &obj, "bits", &bv, NULL)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_get_by_path(reg, tid, &obj, "bits", &out_v)));
    ASSERT_TRUE(out_v.val.u64 == 0x80000005ULL);
    char txt[1024];
    rmj_usize txt_len = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_dump_text(reg, tid, &obj, txt, sizeof(txt), &txt_len)));
    ASSERT_TRUE(strstr(txt, "Read | Exec | 0x80000000") != NULL);

    /* Matching text parser round-trip (bitflags, u64, vec3, dynamic array) */
    obj.pos = rmj_v3(1.25f, -2.5f, 3.75f);
    ASSERT_TRUE(rmj_result_is_ok(vec_resize(&obj.items, 1U)));
    *(rmj_f32*)vec_elem(&obj.items, 0U) = 9.5f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_dump_text(reg, tid, &obj, txt, sizeof(txt), &txt_len)));
    wave1b_root obj2;
    memset(&obj2, 0, sizeof(obj2));
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_parse_text(reg, tid, &obj2, txt, txt_len)));
    ASSERT_TRUE(obj2.bits == 0x80000005ULL);
    ASSERT_TRUE(obj2.big_id == 0xFFFFFFFFFFFFFFF5ULL);
    ASSERT_TRUE(obj2.pos.x == 1.25f && obj2.pos.y == -2.5f && obj2.pos.z == 3.75f);
    ASSERT_TRUE(vec_count(&obj2.items) == 1U && *(const rmj_f32*)vec_elem_c(&obj2.items, 0U) == 9.5f);
    vec_clear(&obj2.items);
    vec_clear(&obj.items);
    /* Unknown field cleanly skipped, wrong type name rejected */
    const char* unk = "wave1b_root (v3) { removed_future = { a = [1, 2], b = \"hi\" }\n  bits = Exec\n }\n";
    memset(&obj2, 0, sizeof(obj2));
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_parse_text(reg, tid, &obj2, unk, strlen(unk))));
    ASSERT_TRUE(obj2.bits == 4U);
    const char* wrong_t = "other_obj (v3) { }\n";
    ASSERT_TRUE(rmj_reflect_parse_text(reg, tid, &obj2, wrong_t, strlen(wrong_t)) == RMJ_ERR_CORRUPT_DATA);

    /* Craft malicious dynamic array packet claiming 500,000 elements with 0 element bytes */
    rmj_bin_writer bad_w;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_init(&bad_w, NULL, 64U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&bad_w, 3U))); /* version */
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&bad_w, 1U))); /* 1 field */
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u64(&bad_w, rmj_hash_cstr_64("items"))));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u8(&bad_w, (rmj_u8)RMJ_FIELD_F32)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u8(&bad_w, (rmj_u8)RMJ_CONTAINER_DYNAMIC_ARRAY)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&bad_w, 4U))); /* payload size = 4B */
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&bad_w, 500000U))); /* fake count */

    g_dos_resize_calls = 0U;
    rmj_bin_reader bad_r = { bad_w.data, bad_w.size, 0U, RMJ_OK };
    ASSERT_TRUE(rmj_reflect_deserialize_binary(reg, tid, &obj, NULL, &bad_r) == RMJ_ERR_CORRUPT_DATA);
    ASSERT_TRUE(g_dos_resize_calls == 0U); /* rejected BEFORE resize */
    rmj_bin_writer_destroy(&bad_w);

    /* Unmigrated version mismatch returns RMJ_ERR_UNSUPPORTED_VERSION */
    rmj_bin_writer ver_w;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_init(&ver_w, NULL, 16U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&ver_w, 2U))); /* v2 != v3, no on_migrate */
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&ver_w, 0U)));
    rmj_bin_reader ver_r = { ver_w.data, ver_w.size, 0U, RMJ_OK };
    ASSERT_TRUE(rmj_reflect_deserialize_binary(reg, tid, &obj, NULL, &ver_r) == RMJ_ERR_UNSUPPORTED_VERSION);
    rmj_bin_writer_destroy(&ver_w);

    /* Module unregister dependency guard blocks unloading base type still referenced by derived */
    const rmj_module_id MOD_A = 10ULL, MOD_B = 20ULL;
    rmj_type_desc ta = RMJ_DESC_INIT(rmj_type_desc);
    ta.module_id = MOD_A; ta.name = "modA_base"; ta.size = 8U;
    rmj_type_id ta_id = 0ULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register(reg, &ta, &ta_id)));
    rmj_type_desc tb = RMJ_DESC_INIT(rmj_type_desc);
    tb.module_id = MOD_B; tb.name = "modB_child"; tb.base_type_id = ta_id; tb.size = 16U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register(reg, &tb, NULL)));
    ASSERT_TRUE(rmj_reflect_unregister_module(reg, MOD_A) == 0U);
    ASSERT_TRUE(rmj_reflect_find_by_id(reg, ta_id) != NULL);
    ASSERT_TRUE(rmj_reflect_unregister_module(reg, MOD_B) == 1U);
    ASSERT_TRUE(rmj_reflect_unregister_module(reg, MOD_A) == 1U);

    /* Trailing byte inside valid RMJR container rejected */
    rmj_bin_writer tw;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_init(&tw, NULL, 64U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_serialize_binary(reg, tid, &obj, NULL, &tw)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u8(&tw, 0xFFU)));
    rmj_u8* pkg = NULL; rmj_usize pkg_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_pack_container(NULL, RMJ_REFLECT_SERDE_MAGIC,
                                                        RMJ_REFLECT_SERDE_VERSION, tw.data, tw.size, &pkg, &pkg_sz)));
    ASSERT_TRUE(rmj_reflect_unpack_binary(reg, tid, &obj, NULL, pkg, pkg_sz) == RMJ_ERR_CORRUPT_DATA);
    rmj_free_aligned(NULL, pkg, pkg_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    rmj_bin_writer_destroy(&tw);

    rmj_reflect_destroy(reg);
    return 0;
}

typedef struct all_26_inner {
    rmj_i32 code;
} all_26_inner;

typedef struct all_26_obj {
    bool b;
    rmj_i8 i8;
    rmj_i16 i16;
    rmj_i32 i32;
    rmj_i64 i64;
    rmj_u8 u8;
    rmj_u16 u16;
    rmj_u32 u32;
    rmj_u64 u64;
    rmj_f32 f32;
    rmj_f64 f64;
    rmj_vec2 v2;
    rmj_vec3 v3;
    rmj_vec4 v4;
    rmj_quat q;
    rmj_mat4 m4;
    rmj_transform tr;
    rmj_aabb box;
    rmj_vec4 col;
    char str[64];
    rmj_u64 aid;
    struct { rmj_u32 index; rmj_u32 generation; } ent;
    rmj_type_id tid_f;
    rmj_u32 en;
    rmj_u32 bf;
    all_26_inner inner;
    rmj_u32 migrated_from;
} all_26_obj;

static rmj_result on_all26_migrate(rmj_u32 from_v, rmj_u32 to_v, void* inst) {
    (void)to_v;
    ((all_26_obj*)inst)->migrated_from = from_v;
    return RMJ_OK;
}

static int test_reflect_text_all_26_types_and_guards(void) {
    rmj_reflect_registry* reg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_create(NULL, 8U, &reg)));

    static const rmj_enum_entry en_entries[] = {
        { "Idle", "Idle", NULL, "Rest", 0 },
        { "Run",  "Run",  NULL, "Sprint", 2 }
    };
    rmj_enum_desc ed = RMJ_DESC_INIT(rmj_enum_desc);
    ed.name = "EState"; ed.underlying_size = 4U; ed.entries = en_entries; ed.entry_count = 2U;
    rmj_type_id en_tid = 0ULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register_enum(reg, &ed, &en_tid)));

    static const rmj_enum_entry bf_entries[] = {
        { "A", "A", NULL, NULL, 1 },
        { "B", "B", NULL, NULL, 2 }
    };
    rmj_enum_desc bfd = RMJ_DESC_INIT(rmj_enum_desc);
    bfd.name = "EBits"; bfd.is_bitflags = true; bfd.underlying_size = 4U;
    bfd.entries = bf_entries; bfd.entry_count = 2U;
    rmj_type_id bf_tid = 0ULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register_enum(reg, &bfd, &bf_tid)));

    static const rmj_field_desc in_fields[] = {
        { .name = "code", .type = RMJ_FIELD_I32, .offset = offsetof(all_26_inner, code), .size = 4U, .flags = RMJ_FIELD_FLAG_SERIALIZE }
    };
    rmj_type_desc itd = RMJ_DESC_INIT(rmj_type_desc);
    itd.name = "all_26_inner"; itd.version = 1U; itd.size = sizeof(all_26_inner);
    itd.fields = in_fields; itd.field_count = 1U;
    rmj_type_id in_tid = 0ULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register(reg, &itd, &in_tid)));

    rmj_field_desc f[] = {
        { .name = "b",     .type = RMJ_FIELD_BOOL,       .offset = offsetof(all_26_obj, b),     .size = sizeof(bool),           .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "i8",    .type = RMJ_FIELD_I8,         .offset = offsetof(all_26_obj, i8),    .size = 1U,                     .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "i16",   .type = RMJ_FIELD_I16,        .offset = offsetof(all_26_obj, i16),   .size = 2U,                     .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "i32",   .type = RMJ_FIELD_I32,        .offset = offsetof(all_26_obj, i32),   .size = 4U,                     .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "i64",   .type = RMJ_FIELD_I64,        .offset = offsetof(all_26_obj, i64),   .size = 8U,                     .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "u8",    .type = RMJ_FIELD_U8,         .offset = offsetof(all_26_obj, u8),    .size = 1U,                     .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "u16",   .type = RMJ_FIELD_U16,        .offset = offsetof(all_26_obj, u16),   .size = 2U,                     .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "u32",   .type = RMJ_FIELD_U32,        .offset = offsetof(all_26_obj, u32),   .size = 4U,                     .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "u64",   .type = RMJ_FIELD_U64,        .offset = offsetof(all_26_obj, u64),   .size = 8U,                     .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "f32",   .type = RMJ_FIELD_F32,        .offset = offsetof(all_26_obj, f32),   .size = 4U,                     .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "f64",   .type = RMJ_FIELD_F64,        .offset = offsetof(all_26_obj, f64),   .size = 8U,                     .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "v2",    .type = RMJ_FIELD_VEC2,       .offset = offsetof(all_26_obj, v2),    .size = sizeof(rmj_vec2),       .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "v3",    .type = RMJ_FIELD_VEC3,       .offset = offsetof(all_26_obj, v3),    .size = sizeof(rmj_vec3),       .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "v4",    .type = RMJ_FIELD_VEC4,       .offset = offsetof(all_26_obj, v4),    .size = sizeof(rmj_vec4),       .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "q",     .type = RMJ_FIELD_QUAT,       .offset = offsetof(all_26_obj, q),     .size = sizeof(rmj_quat),       .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "m4",    .type = RMJ_FIELD_MAT4,       .offset = offsetof(all_26_obj, m4),    .size = sizeof(rmj_mat4),       .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "tr",    .type = RMJ_FIELD_TRANSFORM,  .offset = offsetof(all_26_obj, tr),    .size = sizeof(rmj_transform),  .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "box",   .type = RMJ_FIELD_AABB,       .offset = offsetof(all_26_obj, box),   .size = sizeof(rmj_aabb),       .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "col",   .type = RMJ_FIELD_COLOR_RGBA, .offset = offsetof(all_26_obj, col),   .size = sizeof(rmj_vec4),       .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "str",   .type = RMJ_FIELD_STRING,     .offset = offsetof(all_26_obj, str),   .size = 64U,                    .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "aid",   .type = RMJ_FIELD_ASSET_ID,   .offset = offsetof(all_26_obj, aid),   .size = 8U,                     .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "ent",   .type = RMJ_FIELD_ENTITY,     .offset = offsetof(all_26_obj, ent),   .size = 8U,                     .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "tid_f", .type = RMJ_FIELD_TYPE_ID,    .offset = offsetof(all_26_obj, tid_f), .size = 8U,                     .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "en",    .type = RMJ_FIELD_ENUM,       .sub_type_id = en_tid, .offset = offsetof(all_26_obj, en), .size = 4U, .elem_size = 4U, .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "bf",    .type = RMJ_FIELD_BITFLAGS,   .sub_type_id = bf_tid, .offset = offsetof(all_26_obj, bf), .size = 4U, .elem_size = 4U, .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "inner", .type = RMJ_FIELD_STRUCT,     .sub_type_id = in_tid, .offset = offsetof(all_26_obj, inner), .size = sizeof(all_26_inner), .flags = RMJ_FIELD_FLAG_SERIALIZE }
    };
    rmj_type_desc td = RMJ_DESC_INIT(rmj_type_desc);
    td.name = "all_26_obj"; td.version = 2U; td.size = sizeof(all_26_obj);
    td.fields = f; td.field_count = (rmj_u32)RMJ_ARRAY_COUNT(f);
    td.on_migrate = on_all26_migrate;
    rmj_type_id tid = 0ULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register(reg, &td, &tid)));

    all_26_obj src;
    memset(&src, 0, sizeof(src));
    src.b = true; src.i8 = -12; src.i16 = -3000; src.i32 = -123456; src.i64 = -9876543210LL;
    src.u8 = 250U; src.u16 = 60000U; src.u32 = 4000000000U; src.u64 = 0xDEADBEEFCAFEBABEULL;
    src.f32 = 3.5f; src.f64 = -123.4567890123;
    src.v2 = rmj_v2(1.0f, -2.0f); src.v3 = rmj_v3(3.0f, 4.0f, -5.0f); src.v4 = rmj_v4(1.0f, 2.0f, 3.0f, 4.0f);
    src.q = rmj_quat_id(); src.m4 = rmj_mat4_id(); src.m4.m[12] = 7.25f;
    src.tr = (rmj_transform){ rmj_v3(1.0f, 2.0f, 3.0f), rmj_quat_id(), rmj_v3(2.0f, 2.0f, 2.0f) };
    src.box = (rmj_aabb){ rmj_v3(-1.0f, -2.0f, -3.0f), rmj_v3(4.0f, 5.0f, 6.0f) };
    src.col = rmj_v4(0.25f, 0.5f, 0.75f, 1.0f);
    strcpy(src.str, "a\nb\rc\t\"\\\x07");
    src.aid = 424242ULL; src.ent.index = 17U; src.ent.generation = 3U; src.tid_f = tid;
    src.en = 2U; src.bf = 3U; src.inner.code = 777;

    char txt[4096];
    rmj_usize txt_len = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_dump_text(reg, tid, &src, txt, sizeof(txt), &txt_len)));

    all_26_obj dst;
    memset(&dst, 0, sizeof(dst));
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_parse_text(reg, tid, &dst, txt, txt_len)));
    ASSERT_TRUE(dst.b == src.b && dst.i8 == src.i8 && dst.i16 == src.i16 && dst.i32 == src.i32 && dst.i64 == src.i64);
    ASSERT_TRUE(dst.u8 == src.u8 && dst.u16 == src.u16 && dst.u32 == src.u32 && dst.u64 == src.u64);
    ASSERT_TRUE(rmj_approx_eqf(dst.f32, src.f32, 1e-5f) && fabs(dst.f64 - src.f64) < 1e-9);
    ASSERT_TRUE(rmj_approx_eqf(dst.v2.y, -2.0f, 1e-5f) && rmj_approx_eqf(dst.v3.z, -5.0f, 1e-5f) && rmj_approx_eqf(dst.v4.w, 4.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(dst.q.w, 1.0f, 1e-5f) && rmj_approx_eqf(dst.m4.m[12], 7.25f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(dst.tr.scale.x, 2.0f, 1e-5f) && rmj_approx_eqf(dst.box.max.z, 6.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(dst.col.y, 0.5f, 1e-5f));
    ASSERT_TRUE(strcmp(dst.str, src.str) == 0);
    ASSERT_TRUE(dst.aid == src.aid && dst.ent.index == 17U && dst.ent.generation == 3U && dst.tid_f == tid);
    ASSERT_TRUE(dst.en == 2U && dst.bf == 3U && dst.inner.code == 777);

    /* Deprecated enum alias + on_migrate from v1 -> v2 */
    const char* mig_txt = "all_26_obj (v1) { en = Sprint\n str = \"ok\\x41\"\n }\n";
    memset(&dst, 0, sizeof(dst));
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_parse_text(reg, tid, &dst, mig_txt, strlen(mig_txt))));
    ASSERT_TRUE(dst.en == 2U && strcmp(dst.str, "okA") == 0 && dst.migrated_from == 1U);

    /* Reject future schema downgrade (file_ver > td->version) even when on_migrate is set */
    const char* fut_txt = "all_26_obj (v99) { i32 = 1 }\n";
    ASSERT_TRUE(rmj_reflect_parse_text(reg, tid, &dst, fut_txt, strlen(fut_txt)) == RMJ_ERR_UNSUPPORTED_VERSION);

    /* Reject ERANGE overflows, mid-token signs, \x00 escape, and raw NUL byte */
    const char* ovf_i = "all_26_obj (v2) { i64 = 99999999999999999999999999 }\n";
    ASSERT_TRUE(rmj_reflect_parse_text(reg, tid, &dst, ovf_i, strlen(ovf_i)) == RMJ_ERR_CORRUPT_DATA);
    const char* ovf_u = "all_26_obj (v2) { u64 = 99999999999999999999999999 }\n";
    ASSERT_TRUE(rmj_reflect_parse_text(reg, tid, &dst, ovf_u, strlen(ovf_u)) == RMJ_ERR_CORRUPT_DATA);
    const char* ovf_f = "all_26_obj (v2) { f64 = 1e999 }\n";
    ASSERT_TRUE(rmj_reflect_parse_text(reg, tid, &dst, ovf_f, strlen(ovf_f)) == RMJ_ERR_CORRUPT_DATA);
    const char* bad_sign = "all_26_obj (v2) { i32 = 12-34 }\n";
    ASSERT_TRUE(rmj_reflect_parse_text(reg, tid, &dst, bad_sign, strlen(bad_sign)) == RMJ_ERR_CORRUPT_DATA);
    const char* nul_esc = "all_26_obj (v2) { str = \"a\\x00b\" }\n";
    ASSERT_TRUE(rmj_reflect_parse_text(reg, tid, &dst, nul_esc, strlen(nul_esc)) == RMJ_ERR_CORRUPT_DATA);
    const char raw_nul[] = "all_26_obj (v2) { str = \"a\0b\" }\n";
    ASSERT_TRUE(rmj_reflect_parse_text(reg, tid, &dst, raw_nul, sizeof(raw_nul) - 1U) == RMJ_ERR_CORRUPT_DATA);

    rmj_reflect_destroy(reg);
    return 0;
}

typedef struct mh_v1 {
    rmj_i16 old_score;
    rmj_u32 dropped;
} mh_v1;

typedef struct mh_v3 {
    rmj_f64 score;       /* widened i16 (v1) -> i32 (v2) -> f64 (v3) & renamed from old_score */
    rmj_u32 bonus;       /* added in v2, defaulted then doubled in v2->v3 step */
    rmj_u8 small_enum;   /* 1-byte enum range test */
    rmj_u32 hops_mask;   /* bit 0 = v1->v2 ran, bit 1 = v2->v3 ran */
    dyn_f32_vec items;
} mh_v3;

static rmj_result on_mh_v3_migrate(rmj_u32 from_ver, rmj_u32 to_ver, void* inst) {
    mh_v3* m = (mh_v3*)inst;
    if (from_ver > to_ver) return RMJ_ERR_UNSUPPORTED_VERSION;
    rmj_u32 v = from_ver;
    while (v < to_ver) {
        if (v == 1U) {
            m->bonus = 10U;
            m->hops_mask |= 1U;
            v = 2U;
        } else if (v == 2U) {
            m->bonus *= 2U;
            m->hops_mask |= 2U;
            v = 3U;
        } else {
            return RMJ_ERR_UNSUPPORTED_VERSION;
        }
    }
    return RMJ_OK;
}

typedef struct heap_f32_vec {
    rmj_f32* data;
    rmj_u32 count;
} heap_f32_vec;

static rmj_u32 hf32_count(const void* c) { return ((const heap_f32_vec*)c)->count; }
static void* hf32_elem(void* c, rmj_u32 i) { return &((heap_f32_vec*)c)->data[i]; }
static const void* hf32_elem_c(const void* c, rmj_u32 i) { return &((const heap_f32_vec*)c)->data[i]; }
static void hf32_clear(void* c) {
    heap_f32_vec* v = (heap_f32_vec*)c;
    if (v->data) {
        rmj_free_aligned(NULL, v->data, (rmj_usize)v->count * sizeof(rmj_f32),
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
        v->data = NULL;
    }
    v->count = 0U;
}
static rmj_result hf32_resize(void* c, rmj_u32 n) {
    heap_f32_vec* v = (heap_f32_vec*)c;
    if (n == 0U) { hf32_clear(c); return RMJ_OK; }
    if (n > 1024U) return RMJ_ERR_CAPACITY;
    rmj_f32* nd = (rmj_f32*)rmj_alloc_aligned(NULL, (rmj_usize)n * sizeof(rmj_f32),
                                              _Alignof(rmj_f32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    if (!nd) return RMJ_ERR_OUT_OF_MEMORY;
    memset(nd, 0, (rmj_usize)n * sizeof(rmj_f32));
    if (v->data) {
        rmj_u32 copy_n = (v->count < n) ? v->count : n;
        memcpy(nd, v->data, (rmj_usize)copy_n * sizeof(rmj_f32));
        rmj_free_aligned(NULL, v->data, (rmj_usize)v->count * sizeof(rmj_f32),
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    }
    v->data = nd;
    v->count = n;
    return RMJ_OK;
}
static const rmj_array_vtable g_hf32_vt = { hf32_count, hf32_elem, hf32_elem_c, hf32_resize, hf32_clear };

typedef struct nested_heap_inner {
    heap_f32_vec nums;
    rmj_i32 tag;
} nested_heap_inner;

typedef struct nested_heap_vec {
    nested_heap_inner* data;
    rmj_u32 count;
} nested_heap_vec;

static rmj_u32 nhv_count(const void* c) { return ((const nested_heap_vec*)c)->count; }
static void* nhv_elem(void* c, rmj_u32 i) { return &((nested_heap_vec*)c)->data[i]; }
static const void* nhv_elem_c(const void* c, rmj_u32 i) { return &((const nested_heap_vec*)c)->data[i]; }
static void nhv_clear(void* c) {
    nested_heap_vec* v = (nested_heap_vec*)c;
    if (v->data) {
        for (rmj_u32 i = 0U; i < v->count; ++i) hf32_clear(&v->data[i].nums);
        rmj_free_aligned(NULL, v->data, (rmj_usize)v->count * sizeof(nested_heap_inner),
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
        v->data = NULL;
    }
    v->count = 0U;
}
static rmj_result nhv_resize(void* c, rmj_u32 n) {
    nested_heap_vec* v = (nested_heap_vec*)c;
    if (n == 0U) { nhv_clear(c); return RMJ_OK; }
    if (n > 64U) return RMJ_ERR_CAPACITY;
    nested_heap_inner* nd = (nested_heap_inner*)rmj_alloc_aligned(
        NULL, (rmj_usize)n * sizeof(nested_heap_inner), _Alignof(nested_heap_inner),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    if (!nd) return RMJ_ERR_OUT_OF_MEMORY;
    memset(nd, 0, (rmj_usize)n * sizeof(nested_heap_inner));
    if (v->data) {
        rmj_u32 copy_n = (v->count < n) ? v->count : n;
        if (copy_n > 0U) memcpy(nd, v->data, (rmj_usize)copy_n * sizeof(nested_heap_inner));
        for (rmj_u32 i = n; i < v->count; ++i) hf32_clear(&v->data[i].nums);
        rmj_free_aligned(NULL, v->data, (rmj_usize)v->count * sizeof(nested_heap_inner),
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    }
    v->data = nd;
    v->count = n;
    return RMJ_OK;
}
static const rmj_array_vtable g_nhv_vt = { nhv_count, nhv_elem, nhv_elem_c, nhv_resize, nhv_clear };

typedef struct nested_heap_root {
    heap_f32_vec top_nums;
    nested_heap_vec rows;
    rmj_u32 small_flag;
} nested_heap_root;

static int test_eng009_multihop_fuzz_and_atomic_save(void) {
    rmj_reflect_registry* r1 = NULL;
    rmj_reflect_registry* r3 = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_create(NULL, 8U, &r1)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_create(NULL, 8U, &r3)));

    static const rmj_field_desc f1[] = {
        { .name = "old_score", .type = RMJ_FIELD_I16, .offset = offsetof(mh_v1, old_score), .size = 2U, .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "dropped",   .type = RMJ_FIELD_U32, .offset = offsetof(mh_v1, dropped),   .size = 4U, .flags = RMJ_FIELD_FLAG_SERIALIZE }
    };
    rmj_type_desc t1 = RMJ_DESC_INIT(rmj_type_desc);
    t1.name = "mh_save"; t1.version = 1U; t1.size = sizeof(mh_v1); t1.fields = f1; t1.field_count = 2U;
    rmj_type_id tid1 = 0ULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register(r1, &t1, &tid1)));

    static const rmj_enum_entry sm_entries[] = { { "Zero", "Zero", NULL, NULL, 0 }, { "One", "One", NULL, NULL, 1 } };
    rmj_enum_desc smd = RMJ_DESC_INIT(rmj_enum_desc);
    smd.name = "ESmall"; smd.underlying_size = 1U; smd.entries = sm_entries; smd.entry_count = 2U;
    rmj_type_id sm_tid = 0ULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register_enum(r3, &smd, &sm_tid)));

    rmj_field_desc f3[] = {
        { .name = "score",      .type = RMJ_FIELD_F64,  .offset = offsetof(mh_v3, score),      .size = 8U, .flags = RMJ_FIELD_FLAG_SERIALIZE, .meta = { .deprecated_name = "old_score" } },
        { .name = "bonus",      .type = RMJ_FIELD_U32,  .offset = offsetof(mh_v3, bonus),      .size = 4U, .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "small_enum", .type = RMJ_FIELD_ENUM, .sub_type_id = sm_tid, .offset = offsetof(mh_v3, small_enum), .size = 1U, .elem_size = 1U, .flags = RMJ_FIELD_FLAG_SERIALIZE },
        { .name = "items",      .type = RMJ_FIELD_F32,  .container = RMJ_CONTAINER_DYNAMIC_ARRAY, .array_ops = &g_f32_vec_vt, .offset = offsetof(mh_v3, items), .size = sizeof(dyn_f32_vec), .elem_size = 4U, .flags = RMJ_FIELD_FLAG_SERIALIZE }
    };
    mh_v3 def3; memset(&def3, 0, sizeof(def3));
    rmj_type_desc t3 = RMJ_DESC_INIT(rmj_type_desc);
    t3.name = "mh_save"; t3.version = 3U; t3.size = sizeof(mh_v3);
    t3.default_instance = &def3; t3.fields = f3; t3.field_count = 4U; t3.on_migrate = on_mh_v3_migrate;
    rmj_type_id tid3 = 0ULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register(r3, &t3, &tid3)));

    /* 1. Multi-hop v1 -> v2 -> v3 binary migration */
    mh_v1 src1 = { -1234, 77U };
    rmj_u8* pkg = NULL; rmj_usize pkg_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_pack_binary(r1, NULL, tid1, &src1, NULL, &pkg, &pkg_sz)));

    mh_v3 dst;
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_unpack_binary(r3, tid3, &dst, NULL, pkg, pkg_sz)));
    ASSERT_TRUE(fabs(dst.score - (-1234.0)) < 1e-6);
    ASSERT_TRUE(dst.bonus == 20U && dst.hops_mask == 3U);

    /* 2. Exhaustive truncation & single-byte bit-flip fuzz sweep (both raw CRC & CRC-recomputed payload flips!) */
    for (rmj_usize trunc = 0U; trunc < pkg_sz; ++trunc) {
        mh_v3 tmp;
        ASSERT_TRUE(!rmj_result_is_ok(rmj_reflect_unpack_binary(r3, tid3, &tmp, NULL, pkg, trunc)));
    }
    for (rmj_usize off = 0U; off < pkg_sz; ++off) {
        pkg[off] ^= 0x5AU;
        mh_v3 tmp;
        ASSERT_TRUE(!rmj_result_is_ok(rmj_reflect_unpack_binary(r3, tid3, &tmp, NULL, pkg, pkg_sz)));
        if (off >= RMJ_BIN_HEADER_SIZE) {
            rmj_u32 new_crc = rmj_crc32(pkg + RMJ_BIN_HEADER_SIZE, pkg_sz - RMJ_BIN_HEADER_SIZE);
            rmj_u8 saved_crc[4];
            memcpy(saved_crc, pkg + 12U, 4U);
            pkg[12] = (rmj_u8)(new_crc & 0xFFU);
            pkg[13] = (rmj_u8)((new_crc >> 8U) & 0xFFU);
            pkg[14] = (rmj_u8)((new_crc >> 16U) & 0xFFU);
            pkg[15] = (rmj_u8)((new_crc >> 24U) & 0xFFU);
            /* Must never crash or leak even when flipped payload passes container CRC-32 */
            (void)rmj_reflect_unpack_binary(r3, tid3, &tmp, NULL, pkg, pkg_sz);
            memcpy(pkg + 12U, saved_crc, 4U);
        }
        pkg[off] ^= 0x5AU;
    }
    rmj_free_aligned(NULL, pkg, pkg_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);

    /* 3. Out-of-range 1-byte enum in binary wire payload rejected instead of truncating */
    rmj_bin_writer ew;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_init(&ew, NULL, 64U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&ew, 3U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&ew, 1U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u64(&ew, rmj_hash_cstr_64("small_enum"))));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u8(&ew, (rmj_u8)RMJ_FIELD_ENUM)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u8(&ew, (rmj_u8)RMJ_CONTAINER_NONE)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&ew, 8U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u64(&ew, 300ULL))); /* overflows i8! */
    rmj_bin_reader er = { ew.data, ew.size, 0U, RMJ_OK };
    ASSERT_TRUE(rmj_reflect_deserialize_binary(r3, tid3, &dst, NULL, &er) == RMJ_ERR_CORRUPT_DATA);
    rmj_bin_writer_destroy(&ew);

    /* 4. Text multi-hop migration + decimal "08" + NUL / mismatched bracket / empty value skip rejection */
    const char* txt_v1 = "mh_save (v1) { old_score = -42\n future = \"ok\"\n }\n";
    memset(&dst, 0, sizeof(dst));
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_parse_text(r3, tid3, &dst, txt_v1, strlen(txt_v1))));
    ASSERT_TRUE(fabs(dst.score - (-42.0)) < 1e-6 && dst.bonus == 20U && dst.hops_mask == 3U);

    const char* txt_08 = "mh_save (v3) { bonus = 08 }\n";
    memset(&dst, 0, sizeof(dst));
    ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_parse_text(r3, tid3, &dst, txt_08, strlen(txt_08))));
    ASSERT_TRUE(dst.bonus == 8U);

    const char txt_unk_nul[] = "mh_save (v3) { future = \"a\0b\" }\n";
    ASSERT_TRUE(rmj_reflect_parse_text(r3, tid3, &dst, txt_unk_nul, sizeof(txt_unk_nul) - 1U) == RMJ_ERR_CORRUPT_DATA);
    const char* txt_unk_mismatch = "mh_save (v3) { future = {] }\n";
    ASSERT_TRUE(rmj_reflect_parse_text(r3, tid3, &dst, txt_unk_mismatch, strlen(txt_unk_mismatch)) == RMJ_ERR_CORRUPT_DATA);
    const char* txt_unk_empty = "mh_save (v3) { future = }\n";
    ASSERT_TRUE(rmj_reflect_parse_text(r3, tid3, &dst, txt_unk_empty, strlen(txt_unk_empty)) == RMJ_ERR_CORRUPT_DATA);

    /* 5. Real heap-allocating nested dynamic arrays: trailing-byte leak safety & failed patch_binary preservation */
    {
        rmj_field_desc inf[] = {
            { .name = "nums", .type = RMJ_FIELD_F32, .container = RMJ_CONTAINER_DYNAMIC_ARRAY, .array_ops = &g_hf32_vt, .offset = offsetof(nested_heap_inner, nums), .size = sizeof(heap_f32_vec), .elem_size = 4U, .flags = RMJ_FIELD_FLAG_SERIALIZE },
            { .name = "tag",  .type = RMJ_FIELD_I32, .offset = offsetof(nested_heap_inner, tag), .size = 4U, .flags = RMJ_FIELD_FLAG_SERIALIZE }
        };
        nested_heap_inner in_def; memset(&in_def, 0, sizeof(in_def)); in_def.tag = 42;
        rmj_type_desc itd = RMJ_DESC_INIT(rmj_type_desc);
        itd.name = "nh_inner"; itd.version = 1U; itd.size = sizeof(nested_heap_inner);
        itd.default_instance = &in_def; itd.fields = inf; itd.field_count = 2U;
        rmj_type_id in_tid = 0ULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register(r3, &itd, &in_tid)));

        rmj_field_desc rf[] = {
            { .name = "top_nums",   .type = RMJ_FIELD_F32,    .container = RMJ_CONTAINER_DYNAMIC_ARRAY, .array_ops = &g_hf32_vt, .offset = offsetof(nested_heap_root, top_nums), .size = sizeof(heap_f32_vec), .elem_size = 4U, .flags = RMJ_FIELD_FLAG_SERIALIZE },
            { .name = "rows",       .type = RMJ_FIELD_STRUCT, .sub_type_id = in_tid, .container = RMJ_CONTAINER_DYNAMIC_ARRAY, .array_ops = &g_nhv_vt, .offset = offsetof(nested_heap_root, rows), .size = sizeof(nested_heap_vec), .elem_size = sizeof(nested_heap_inner), .flags = RMJ_FIELD_FLAG_SERIALIZE },
            { .name = "small_flag", .type = RMJ_FIELD_ENUM,   .sub_type_id = sm_tid, .offset = offsetof(nested_heap_root, small_flag), .size = 1U, .elem_size = 1U, .flags = RMJ_FIELD_FLAG_SERIALIZE }
        };
        nested_heap_root rdef; memset(&rdef, 0, sizeof(rdef));
        rmj_type_desc rtd = RMJ_DESC_INIT(rmj_type_desc);
        rtd.name = "nh_root"; rtd.version = 1U; rtd.size = sizeof(nested_heap_root);
        rtd.default_instance = &rdef; rtd.fields = rf; rtd.field_count = 3U;
        rmj_type_id root_tid = 0ULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register(r3, &rtd, &root_tid)));

        nested_heap_root src; memset(&src, 0, sizeof(src));
        ASSERT_TRUE(rmj_result_is_ok(hf32_resize(&src.top_nums, 2U)));
        src.top_nums.data[0] = 1.0f; src.top_nums.data[1] = 2.0f;
        ASSERT_TRUE(rmj_result_is_ok(nhv_resize(&src.rows, 1U)));
        ASSERT_TRUE(rmj_result_is_ok(hf32_resize(&src.rows.data[0].nums, 2U)));
        src.rows.data[0].nums.data[0] = 3.0f; src.rows.data[0].nums.data[1] = 4.0f;
        src.rows.data[0].tag = 99;

        rmj_bin_writer bw;
        ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_init(&bw, NULL, 128U)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_serialize_binary(r3, root_tid, &src, NULL, &bw)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u8(&bw, 0xEEU))); /* trailing byte */
        rmj_u8* bad_pkg = NULL; rmj_usize bad_sz = 0U;
        ASSERT_TRUE(rmj_result_is_ok(rmj_bin_pack_container(NULL, RMJ_REFLECT_SERDE_MAGIC, RMJ_REFLECT_SERDE_VERSION,
                                                            bw.data, bw.size, &bad_pkg, &bad_sz)));
        rmj_bin_writer_destroy(&bw);

        nested_heap_root dst_r; memset(&dst_r, 0, sizeof(dst_r));
        ASSERT_TRUE(rmj_reflect_unpack_binary(r3, root_tid, &dst_r, NULL, bad_pkg, bad_sz) == RMJ_ERR_CORRUPT_DATA);
        ASSERT_TRUE(dst_r.top_nums.count == 0U && dst_r.rows.count == 0U);
        rmj_free_aligned(NULL, bad_pkg, bad_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);

        /* Failed text parse with trailing junk cleans nested dynamic arrays cleanly */
        const char* bad_txt = "nh_root (v1) { top_nums = [1, 2]\n rows = [ nh_inner (v1) { nums = [5, 6] } ]\n } EXTRA\n";
        ASSERT_TRUE(rmj_reflect_parse_text(r3, root_tid, &dst_r, bad_txt, strlen(bad_txt)) == RMJ_ERR_CORRUPT_DATA);
        ASSERT_TRUE(dst_r.top_nums.count == 0U && dst_r.rows.count == 0U);

        /* Atomic patch_binary rollback: mutates top_nums BEFORE failing on small_flag -> original values & counts MUST stay intact */
        rmj_bin_writer pw;
        ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_init(&pw, NULL, 128U)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&pw, 1U)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&pw, 2U)));
        /* Field 1: overwrite top_nums with [99.0] */
        ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u64(&pw, rmj_hash_cstr_64("top_nums"))));
        ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u8(&pw, (rmj_u8)RMJ_FIELD_F32)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u8(&pw, (rmj_u8)RMJ_CONTAINER_DYNAMIC_ARRAY)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&pw, 8U)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&pw, 1U)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_f32(&pw, 99.0f)));
        /* Field 2: corrupt enum overflowing 1 byte */
        ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u64(&pw, rmj_hash_cstr_64("small_flag"))));
        ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u8(&pw, (rmj_u8)RMJ_FIELD_ENUM)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u8(&pw, (rmj_u8)RMJ_CONTAINER_NONE)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&pw, 8U)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u64(&pw, 500ULL))); /* overflows 1-byte enum */
        rmj_bin_reader pr = { pw.data, pw.size, 0U, RMJ_OK };
        ASSERT_TRUE(rmj_reflect_patch_binary(r3, root_tid, &src, NULL, &pr) == RMJ_ERR_CORRUPT_DATA);
        ASSERT_TRUE(src.top_nums.count == 2U && src.top_nums.data[0] == 1.0f && src.top_nums.data[1] == 2.0f);
        ASSERT_TRUE(src.rows.count == 1U && src.rows.data[0].nums.count == 2U && src.rows.data[0].tag == 99);
        rmj_bin_writer_destroy(&pw);

        /* Valid patch_binary preserves non-serialized transient bytes verbatim */
        {
            rmj_field_desc trf[] = {
                { .name = "top_nums",   .type = RMJ_FIELD_F32, .container = RMJ_CONTAINER_DYNAMIC_ARRAY, .array_ops = &g_hf32_vt, .offset = offsetof(nested_heap_root, top_nums), .size = sizeof(heap_f32_vec), .elem_size = 4U, .flags = RMJ_FIELD_FLAG_SERIALIZE },
                { .name = "rows",       .type = RMJ_FIELD_STRUCT, .sub_type_id = in_tid, .container = RMJ_CONTAINER_DYNAMIC_ARRAY, .array_ops = &g_nhv_vt, .offset = offsetof(nested_heap_root, rows), .size = sizeof(nested_heap_vec), .elem_size = sizeof(nested_heap_inner), .flags = RMJ_FIELD_FLAG_SERIALIZE },
                { .name = "small_flag", .type = RMJ_FIELD_U32, .offset = offsetof(nested_heap_root, small_flag), .size = 4U, .flags = RMJ_FIELD_FLAG_TRANSIENT }
            };
            nested_heap_root trdef; memset(&trdef, 0, sizeof(trdef)); trdef.small_flag = 1U;
            rmj_type_desc trtd = RMJ_DESC_INIT(rmj_type_desc);
            trtd.name = "nh_root_tr"; trtd.version = 1U; trtd.size = sizeof(nested_heap_root);
            trtd.default_instance = &trdef; trtd.fields = trf; trtd.field_count = 3U;
            rmj_type_id tr_tid = 0ULL;
            ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_register(r3, &trtd, &tr_tid)));
            src.small_flag = 0xCAFEBABEU;
            rmj_bin_writer okpw;
            ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_init(&okpw, NULL, 64U)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&okpw, 1U)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&okpw, 1U)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u64(&okpw, rmj_hash_cstr_64("top_nums"))));
            ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u8(&okpw, (rmj_u8)RMJ_FIELD_F32)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u8(&okpw, (rmj_u8)RMJ_CONTAINER_DYNAMIC_ARRAY)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&okpw, 8U)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&okpw, 1U)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_f32(&okpw, 42.0f)));
            rmj_bin_reader okpr = { okpw.data, okpw.size, 0U, RMJ_OK };
            ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_patch_binary(r3, tr_tid, &src, NULL, &okpr)));
            ASSERT_TRUE(src.top_nums.count == 1U && src.top_nums.data[0] == 42.0f);
            ASSERT_TRUE(src.small_flag == 0xCAFEBABEU); /* transient field preserved */
            rmj_bin_writer_destroy(&okpw);
        }

        /* parse_text_default works directly on uninitialized garbage struct */
        nested_heap_root uninit_r;
        memset(&uninit_r, 0xA5, sizeof(uninit_r));
        const char* ok_txt = "nh_root (v1) { top_nums = [7, 8] }\n";
        ASSERT_TRUE(rmj_result_is_ok(rmj_reflect_parse_text_default(r3, root_tid, &uninit_r, ok_txt, strlen(ok_txt))));
        ASSERT_TRUE(uninit_r.top_nums.count == 2U && uninit_r.top_nums.data[0] == 7.0f && uninit_r.rows.count == 0U);
        hf32_clear(&uninit_r.top_nums);

        hf32_clear(&src.top_nums);
        nhv_clear(&src.rows);
    }

    rmj_reflect_destroy(r1);
    rmj_reflect_destroy(r3);
    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_log_init()));
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));

    ASSERT_TRUE(test_full_reflection_pipeline() == 0);
    printf("[PASS] Reflection v2: enums, inheritance, arrays, paths, CDO delta, diff/patch, methods, module unload\n");

    ASSERT_TRUE(test_schema_migration() == 0);
    printf("[PASS] Reflection v2: schema migration (rename, unknown skip, F32->F64 coercion, CDO default, on_migrate)\n");

    ASSERT_TRUE(test_reflect_wave1b_regressions() == 0);
    printf("[PASS] Reflection v2 Wave 1B: type/NaN guards, bitflags, DoS pre-resize, version/trailing checks, module deps\n");

    ASSERT_TRUE(test_reflect_text_all_26_types_and_guards() == 0);
    printf("[PASS] Reflection v2 text codec: all 26 types round-trip, deprecated alias, on_migrate, ERANGE & NUL rejection\n");

    ASSERT_TRUE(test_eng009_multihop_fuzz_and_atomic_save() == 0);
    printf("[PASS] ENG-009 multi-hop migration, trunc/bit-flip fuzz, enum range check, 08 decimal & NUL skip guard\n");

    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    ASSERT_TRUE(leaks == 0U);
    printf("All reflection v2 tests passed!\n");
    return 0;
}
