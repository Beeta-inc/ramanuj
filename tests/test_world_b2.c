#include "ramanuj/core/log.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/world/sector_delta.h"
#include "ramanuj/world/terrain.h"
#include "ramanuj/world/world_bridge.h"
#include "ramanuj/world/world_partition.h"

#include <math.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

static bool rm_tree_visit(const rmj_dir_entry* e, void* ud);
static void rm_tree(const char* path) {
    if (!path || !path[0]) return;
    (void)rmj_platform_list_dir(path, rm_tree_visit, (void*)(uintptr_t)path);
    (void)rmdir(path);
}
static bool rm_tree_visit(const rmj_dir_entry* e, void* ud) {
    const char* parent = (const char*)ud;
    char child[512];
    int n = snprintf(child, sizeof(child), "%s/%s", parent, e->name);
    if (n <= 0 || (rmj_usize)n >= sizeof(child)) return true;
    if (e->is_dir) rm_tree(child);
    else (void)unlink(child);
    return true;
}

static bool approx(rmj_f32 a, rmj_f32 b, rmj_f32 eps) {
    return fabsf(a - b) <= eps;
}

static bool approx_d(rmj_f64 a, rmj_f64 b, rmj_f64 eps) {
    return fabs(a - b) <= eps;
}

/* ---- 1. Terrain payload contract, sampling parity, seams, and RMJH v1 codec ---- */
static int test_terrain_payload_and_codec(const rmj_allocator* alloc) {
    const rmj_u32 g = 9U;
    rmj_f32 heights[9U * 9U];
    rmj_u8 splats[9U * 9U * 4U];
    for (rmj_u32 z = 0U; z < g; ++z) {
        for (rmj_u32 x = 0U; x < g; ++x) {
            rmj_u32 i = z * g + x;
            heights[i] = sinf((rmj_f32)x * 0.5f) * 3.0f + cosf((rmj_f32)z * 0.4f) * 2.5f +
                         0.25f * (rmj_f32)(x + z);
            splats[i * 4U + 0U] = (rmj_u8)(255U - x * 20U);
            splats[i * 4U + 1U] = (rmj_u8)(x * 20U);
            splats[i * 4U + 2U] = (rmj_u8)(z * 20U);
            splats[i * 4U + 3U] = 0U;
        }
    }

    rmj_terrain_sector_desc td = RMJ_DESC_INIT(rmj_terrain_sector_desc);
    td.coord = (rmj_sector_coord){ 2, -3 };
    td.grid_size = g;
    td.cell_size_x = 4.0f;
    td.cell_size_z = 5.0f;
    td.height_scale = 2.0f;
    td.base_y = 10.0f;
    td.splat_channels = 4U;
    td.material_id = 0x123456789ABCDEF0ULL;
    td.revision = 7ULL;
    td.heights = heights;
    td.splat_weights = splats;

    rmj_terrain_sector* t = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_terrain_sector_create(alloc, &td, &t)));
    ASSERT_TRUE(rmj_terrain_sector_byte_size(t) > sizeof(*t));

    /* Exact sampling parity against rmj_phys_sample_heightfield across both diagonal halves */
    rmj_phys_heightfield_desc hf = {
        .heights = t->heights,
        .width = t->grid_size,
        .depth = t->grid_size,
        .cell_size_x = t->cell_size_x,
        .cell_size_z = t->cell_size_z,
        .height_scale = t->height_scale
    };
    for (rmj_u32 cz = 0U; cz < g - 1U; ++cz) {
        for (rmj_u32 cx = 0U; cx < g - 1U; ++cx) {
            static const rmj_f32 k_fx[2] = { 0.2f, 0.8f };
            static const rmj_f32 k_fz[2] = { 0.3f, 0.7f };
            for (int k = 0; k < 2; ++k) {
                rmj_f32 lx = ((rmj_f32)cx + k_fx[k]) * t->cell_size_x;
                rmj_f32 lz = ((rmj_f32)cz + k_fz[k]) * t->cell_size_z;
                rmj_f32 th = 0.0f, ph = 0.0f;
                rmj_vec3 tn = { 0 }, pn = { 0 };
                ASSERT_TRUE(rmj_terrain_sector_sample(t, lx, lz, &th, &tn));
                ASSERT_TRUE(rmj_phys_sample_heightfield(&hf, rmj_v3(0.0f, t->base_y, 0.0f),
                                                        lx, lz, &ph, &pn));
                ASSERT_TRUE(approx(th, ph, 1e-5f));
                ASSERT_TRUE(approx(tn.x, pn.x, 1e-5f));
                ASSERT_TRUE(approx(tn.y, pn.y, 1e-5f));
                ASSERT_TRUE(approx(tn.z, pn.z, 1e-5f));
            }
        }
    }

    /* Hole mask causes sample() to return false inside the hole cell */
    ASSERT_TRUE(rmj_result_is_ok(rmj_terrain_sector_set_hole(t, 3U, 4U, true)));
    ASSERT_TRUE(rmj_terrain_sector_is_hole(t, 3U, 4U));
    ASSERT_TRUE(!rmj_terrain_sector_sample(t, 3.5f * t->cell_size_x, 4.5f * t->cell_size_z, NULL, NULL));

    /* Serialize & deserialize round-trip */
    rmj_u8* blob = NULL;
    rmj_usize blob_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_terrain_sector_serialize(alloc, t, &blob, &blob_sz)));
    rmj_terrain_sector* t2 = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_terrain_sector_deserialize(alloc, blob, blob_sz, &t2)));
    ASSERT_TRUE(t2->coord.x == t->coord.x && t2->coord.z == t->coord.z);
    ASSERT_TRUE(t2->grid_size == t->grid_size && t2->hole_count == 1U);
    ASSERT_TRUE(t2->material_id == t->material_id && t2->revision == t->revision);
    ASSERT_TRUE(rmj_terrain_sector_is_hole(t2, 3U, 4U));
    ASSERT_TRUE(memcmp(t2->heights, t->heights, sizeof(heights)) == 0);
    ASSERT_TRUE(memcmp(t2->splat_weights, t->splat_weights, sizeof(splats)) == 0);

    /* Reject truncated, corrupted CRC, and trailing-garbage buffers */
    rmj_terrain_sector* bad = NULL;
    ASSERT_TRUE(!rmj_result_is_ok(rmj_terrain_sector_deserialize(alloc, blob, blob_sz - 1U, &bad)));
    blob[blob_sz - 1U] ^= 0xFFU;
    ASSERT_TRUE(!rmj_result_is_ok(rmj_terrain_sector_deserialize(alloc, blob, blob_sz, &bad)));
    blob[blob_sz - 1U] ^= 0xFFU;
    rmj_u8* with_trail = (rmj_u8*)rmj_alloc_aligned(alloc, blob_sz + 1U, 16U, RMJ_ALLOC_SCRATCH, RMJ_MEM_TEST);
    ASSERT_TRUE(with_trail != NULL);
    memcpy(with_trail, blob, blob_sz);
    with_trail[blob_sz] = 0xAAU;
    ASSERT_TRUE(!rmj_result_is_ok(rmj_terrain_sector_deserialize(alloc, with_trail, blob_sz + 1U, &bad)));
    rmj_free_aligned(alloc, with_trail, blob_sz + 1U, RMJ_ALLOC_SCRATCH, RMJ_MEM_TEST);
    rmj_free_aligned(alloc, blob, blob_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);

    /* Seam stitching between adjacent sectors (2,-3) and (3,-3) */
    rmj_terrain_sector* neighbor = NULL;
    td.coord = (rmj_sector_coord){ 3, -3 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_terrain_sector_create(alloc, &td, &neighbor)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_terrain_sector_set_height(neighbor, 0U, 2U, 99.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_terrain_sector_stitch_seam(t, neighbor, true)));
    rmj_f32 la = t->heights[2U * g + (g - 1U)];
    rmj_f32 rb = neighbor->heights[2U * g + 0U];
    ASSERT_TRUE(approx(la, rb, 1e-6f));

    /* Local AABB with huge floating origin offset stays precise */
    rmj_aabb box;
    rmj_f64 span_x = (rmj_f64)(g - 1U) * (rmj_f64)t->cell_size_x;
    rmj_f64 span_z = (rmj_f64)(g - 1U) * (rmj_f64)t->cell_size_z;
    ASSERT_TRUE(rmj_result_is_ok(rmj_terrain_sector_local_aabb(
        t, (rmj_f64)t->coord.x * span_x, 0.0, (rmj_f64)t->coord.z * span_z, &box)));
    ASSERT_TRUE(approx(box.min.x, 0.0f, 1e-4f) && approx(box.max.x, (rmj_f32)span_x, 1e-4f));
    ASSERT_TRUE(approx(box.min.z, 0.0f, 1e-4f) && approx(box.max.z, (rmj_f32)span_z, 1e-4f));

    rmj_terrain_sector_destroy(neighbor);
    rmj_terrain_sector_destroy(t2);
    rmj_terrain_sector_destroy(t);

    /* Reject NaN height on create */
    heights[0] = NAN;
    td.heights = heights;
    ASSERT_TRUE(rmj_terrain_sector_create(alloc, &td, &bad) == RMJ_ERR_INVALID_ARG);
    return 0;
}

/* ---- 2. Terrain render mesh builder & physics integration (incl. holes & raycast parity) ---- */
static int test_terrain_render_and_physics_bridge(const rmj_allocator* alloc) {
    const rmj_u32 g = 9U;
    rmj_f32 heights[9U * 9U];
    for (rmj_u32 z = 0U; z < g; ++z) {
        for (rmj_u32 x = 0U; x < g; ++x) {
            heights[z * g + x] = 0.25f * (rmj_f32)x + 0.1f * (rmj_f32)z * (rmj_f32)z * 0.2f;
        }
    }
    rmj_terrain_sector_desc td = RMJ_DESC_INIT(rmj_terrain_sector_desc);
    td.coord = (rmj_sector_coord){ 0, 0 };
    td.grid_size = g;
    td.cell_size_x = 2.0f;
    td.cell_size_z = 2.0f;
    td.height_scale = 1.0f;
    td.base_y = 5.0f;
    td.material_id = 42ULL;
    td.heights = heights;

    rmj_terrain_sector* t = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_terrain_sector_create(alloc, &td, &t)));

    /* Full LOD 1 render mesh */
    rmj_mesh_payload mesh;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_terrain_build_mesh(t, alloc, 1U, &mesh)));
    ASSERT_TRUE(mesh.vertex_count == g * g);
    ASSERT_TRUE(mesh.index_count == (g - 1U) * (g - 1U) * 6U);
    ASSERT_TRUE(mesh.material_id.value == 42ULL);
    for (rmj_u32 i = 0U; i < mesh.vertex_count; ++i) {
        ASSERT_TRUE(mesh.vertices[i].normal.y > 0.0f);
    }
    rmj_mesh_payload_destroy(&mesh, alloc);

    /* Non-divisor LOD step still preserves outer edge extent */
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_terrain_build_mesh(t, alloc, 3U, &mesh)));
    ASSERT_TRUE(approx(mesh.bounds.max.x, (rmj_f32)(g - 1U) * t->cell_size_x, 1e-4f));
    ASSERT_TRUE(approx(mesh.bounds.max.z, (rmj_f32)(g - 1U) * t->cell_size_z, 1e-4f));
    rmj_mesh_payload_destroy(&mesh, alloc);

    /* Physics heightfield collider raycast parity (no holes) */
    rmj_physics_world_desc pd = RMJ_DESC_INIT(rmj_physics_world_desc);
    pd.alloc = alloc;
    rmj_physics_world* phys = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&pd, &phys)));

    rmj_phys_body_h body = RMJ_PHYS_BODY_INVALID;
    rmj_vec3 origin = rmj_v3(10.0f, 3.0f, -6.0f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_terrain_create_physics_body(
        phys, t, alloc, origin, RMJ_PHYS_LAYER_DEFAULT, RMJ_PHYS_LAYER_ALL, &body)));

    rmj_f32 lx = 5.4f, lz = 7.2f;
    rmj_f32 expected_h = 0.0f;
    rmj_vec3 expected_n = { 0 };
    ASSERT_TRUE(rmj_terrain_sector_sample(t, lx, lz, &expected_h, &expected_n));

    rmj_phys_ray_hit hit;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_raycast(
        phys, rmj_v3(origin.x + lx, 100.0f, origin.z + lz),
        rmj_v3(0.0f, -1.0f, 0.0f), 200.0f, RMJ_PHYS_LAYER_ALL, RMJ_PHYS_BODY_INVALID, &hit)));
    ASSERT_TRUE(hit.hit);
    ASSERT_TRUE(approx(hit.point.y, origin.y + expected_h, 0.05f));
    ASSERT_TRUE(approx(hit.normal.y, expected_n.y, 0.05f));

    /* Hole-aware trimesh collider lets rays pass straight through the hole cell */
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_destroy(phys, body)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_terrain_sector_set_hole(t, 2U, 3U, true)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_terrain_build_mesh(t, alloc, 1U, &mesh)));
    ASSERT_TRUE(mesh.index_count == ((g - 1U) * (g - 1U) - 1U) * 6U);
    rmj_mesh_payload_destroy(&mesh, alloc);

    ASSERT_TRUE(rmj_result_is_ok(rmj_world_terrain_create_physics_body(
        phys, t, alloc, origin, RMJ_PHYS_LAYER_DEFAULT, RMJ_PHYS_LAYER_ALL, &body)));
    rmj_f32 hx = 2.5f * t->cell_size_x, hz = 3.5f * t->cell_size_z;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_raycast(
        phys, rmj_v3(origin.x + hx, 100.0f, origin.z + hz),
        rmj_v3(0.0f, -1.0f, 0.0f), 200.0f, RMJ_PHYS_LAYER_ALL, RMJ_PHYS_BODY_INVALID, &hit)));
    ASSERT_TRUE(!hit.hit); /* ray passes through hole! */
    /* Adjacent solid cell (3,3) still hits accurately */
    rmj_f32 sx = 7.4f, sz = 7.2f, solid_h = 0.0f;
    ASSERT_TRUE(rmj_terrain_sector_sample(t, sx, sz, &solid_h, NULL));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_raycast(
        phys, rmj_v3(origin.x + sx, 100.0f, origin.z + sz),
        rmj_v3(0.0f, -1.0f, 0.0f), 200.0f, RMJ_PHYS_LAYER_ALL, RMJ_PHYS_BODY_INVALID, &hit)));
    ASSERT_TRUE(hit.hit && approx(hit.point.y, origin.y + solid_h, 0.05f));

    rmj_physics_destroy(phys);
    rmj_terrain_sector_destroy(t);
    return 0;
}

/* ---- 3. Persistent sector-delta serialization, compaction & unload/reload parity (ENG-005) ---- */
static int test_sector_delta_persistence(const rmj_allocator* alloc) {
    char dir_tmpl[] = "/tmp/rmj_b2_deltas_XXXXXX";
    char* save_dir = mkdtemp(dir_tmpl);
    ASSERT_TRUE(save_dir != NULL);

    rmj_sector_coord c = { -4, 9 };
    rmj_terrain_sector_desc td = RMJ_DESC_INIT(rmj_terrain_sector_desc);
    td.coord = c;
    td.grid_size = 5U;
    td.cell_size_x = 4.0f;
    td.cell_size_z = 4.0f;
    td.height_scale = 1.0f;

    rmj_sector_delta_store* store = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_store_create(alloc, save_dir, 16U, &store)));

    rmj_sector_delta_log* log = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_store_load(store, c, &log)));
    ASSERT_TRUE(log->count == 0U);

    /* Mutate entity state, removal, destruction, terrain heights (twice on same sample) & hole */
    static const rmj_u8 k_blob[4] = { 0xDE, 0xAD, 0xBE, 0xEF };
    rmj_transform xf = rmj_transform_id();
    xf.pos = rmj_v3(12.0f, 4.0f, -7.0f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_add_transform(log, 101ULL, xf)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_add_state(log, 101ULL, 3U, 0x55ULL, k_blob, 4U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_add_removed(log, 101ULL))); /* supersedes 101's xform & state */
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_add_destruction(
        log, 202ULL, 0xFU, 75.5f, rmj_v3(1.0f, 2.0f, 3.0f), rmj_v3(0.0f, 1.0f, 0.0f))));
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_add_terrain_height(log, 2U, 2U, -1.5f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_add_terrain_height(log, 2U, 2U, -2.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_add_terrain_hole(log, 1U, 1U, true)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_add_terrain_hole(log, 1U, 1U, false)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_add_terrain_hole(log, 1U, 1U, true)));

    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_compact(log)));
    ASSERT_TRUE(log->count == 4U); /* REMOVED(101), DESTRUCTION(202), TERRAIN_HEIGHT(-3.5), TERRAIN_HOLE(true) */

    /* Save and release (simulating sector unload) */
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_store_save_and_release(store, c)));
    ASSERT_TRUE(rmj_sector_delta_store_find(store, c) == NULL);

    /* Recreate store (simulating fresh engine process / sector reload) */
    rmj_sector_delta_store_destroy(store);
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_store_create(alloc, save_dir, 16U, &store)));
    rmj_sector_delta_log* reloaded = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_store_load(store, c, &reloaded)));
    ASSERT_TRUE(reloaded->count == 4U);

    rmj_terrain_sector* t = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_terrain_sector_create(alloc, &td, &t)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_apply_to_terrain(reloaded, t)));
    ASSERT_TRUE(approx(t->heights[2U * 5U + 2U], -3.5f, 1e-6f));
    ASSERT_TRUE(rmj_terrain_sector_is_hole(t, 1U, 1U));
    ASSERT_TRUE(reloaded->records[0].type == RMJ_SECTOR_DELTA_ENTITY_REMOVED &&
                reloaded->records[0].persistent_id == 101ULL);
    ASSERT_TRUE(reloaded->records[1].type == RMJ_SECTOR_DELTA_DESTRUCTION &&
                reloaded->records[1].data.destruct.fracture_mask == 0xFU &&
                approx(reloaded->records[1].data.destruct.damage, 75.5f, 1e-5f));

    /* Corrupt saved file must fail explicitly (never silently return empty) */
    char path[RMJ_SECTOR_DELTA_PATH_CAP];
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_format_path(
        save_dir, rmj_world_sector_id_from_coord(c), path, sizeof(path))));
    rmj_u8* raw = NULL;
    rmj_usize raw_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_read_file_all(path, RMJ_SECTOR_DELTA_MAX_FILE, &raw, &raw_sz)));
    raw[raw_sz - 1U] ^= 0x5AU;
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_write_file_atomic(path, raw, raw_sz)));
    rmj_free_aligned(rmj_memory_default_allocator(), raw, raw_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    rmj_sector_delta_log* bad = NULL;
    ASSERT_TRUE(!rmj_result_is_ok(rmj_sector_delta_load_dir(alloc, save_dir, c, &bad)));

    /* Out-of-bounds terrain delta fails pre-validation without mutating terrain */
    rmj_f32 saved_h = t->heights[0];
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_add_terrain_height(reloaded, 99U, 99U, 10.0f)));
    ASSERT_TRUE(rmj_sector_delta_apply_to_terrain(reloaded, t) == RMJ_ERR_CORRUPT_DATA);
    ASSERT_TRUE(t->heights[0] == saved_h);

    (void)unlink(path);
    (void)rmdir(save_dir);
    rmj_terrain_sector_destroy(t);
    rmj_sector_delta_store_destroy(store);
    return 0;
}

/* ---- 4. In-flight CPU/GPU memory reservation burst test (ENG-006) ---- */
typedef struct burst_loader_ctx {
    const rmj_allocator* alloc;
    _Atomic bool release;
    _Atomic rmj_u32 started;
    rmj_u64 actual_cpu_bytes;
} burst_loader_ctx;

static rmj_u64 burst_estimate_fn(rmj_sector_coord coord, rmj_sector_id id,
                                 rmj_sector_domain domain, void* ud) {
    (void)coord; (void)id; (void)ud;
    return (domain == RMJ_SECTOR_DOMAIN_CPU) ? 1000ULL : 0ULL;
}

static rmj_result burst_load_fn(rmj_sector_load_request* req, void* ud) {
    burst_loader_ctx* ctx = (burst_loader_ctx*)ud;
    atomic_fetch_add(&ctx->started, 1U);
    while (!atomic_load_explicit(&ctx->release, memory_order_acquire)) {
        if (req->cancel_flag && atomic_load_explicit(req->cancel_flag, memory_order_acquire)) {
            return RMJ_ERR_INVALID_STATE;
        }
        rmj_platform_sleep_ms(1U);
    }
    req->out_cpu_bytes = ctx->actual_cpu_bytes;
    req->out_domain_data = NULL;
    return RMJ_OK;
}

static int test_inflight_budget_reservations(const rmj_allocator* alloc) {
    rmj_job_system_desc jd = RMJ_DESC_INIT(rmj_job_system_desc);
    jd.alloc = alloc;
    jd.worker_count = 4U;
    rmj_job_system* js = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_system_create(&jd, &js)));

    burst_loader_ctx ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.alloc = alloc;
    ctx.actual_cpu_bytes = 1000ULL;
    atomic_init(&ctx.release, false);
    atomic_init(&ctx.started, 0U);

    rmj_world_partition_desc wd = RMJ_DESC_INIT(rmj_world_partition_desc);
    wd.alloc = alloc;
    wd.jobs = js;
    wd.cell_size = 10.0;
    wd.max_sectors = 16U;
    wd.enabled_domains = RMJ_SECTOR_MASK_CPU;
    wd.load_radius[RMJ_SECTOR_DOMAIN_CPU] = 100.0;
    wd.unload_radius[RMJ_SECTOR_DOMAIN_CPU] = 200.0;
    wd.max_loads_per_tick = 8U;
    wd.cpu_budget_bytes = 2000ULL; /* allows AT MOST 2 concurrent 1000-byte loads */
    wd.loader.load_fn = burst_load_fn;
    wd.loader.user_data = &ctx;
    wd.estimate_fn = burst_estimate_fn;

    rmj_world_partition* wp = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_create(&wd, &wp)));
    rmj_sector_h h[5];
    for (int i = 0; i < 5; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_world_register_sector(wp, (rmj_sector_coord){ i, 0 }, &h[i])));
    }
    rmj_streaming_anchor a = { 20.0, 5.0, 0.0, 0.0 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_set_anchors(wp, &a, 1U)));

    /* Single burst tick tries all 5 sectors at once -> MUST reserve & admit only 2 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.016)));
    rmj_world_partition_stats st;
    rmj_world_get_stats(wp, &st);
    ASSERT_TRUE(st.in_flight_loads == 2U);
    ASSERT_TRUE(st.cpu_bytes_reserved == 2000ULL);
    ASSERT_TRUE(st.cpu_bytes_peak == 2000ULL);
    ASSERT_TRUE(st.budget_deferred_loads >= 3U);

    /* Release workers and verify reservations reconcile cleanly to 0 */
    atomic_store_explicit(&ctx.release, true, memory_order_release);
    for (int i = 0; i < 200; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.016)));
        rmj_world_get_stats(wp, &st);
        if (st.in_flight_loads == 0U) break;
        rmj_platform_sleep_ms(1U);
    }
    ASSERT_TRUE(st.in_flight_loads == 0U);
    ASSERT_TRUE(st.cpu_bytes_reserved == 0ULL);
    ASSERT_TRUE(st.cpu_bytes_used == 2000ULL);
    ASSERT_TRUE(st.cpu_bytes_peak <= 2000ULL);
    ASSERT_TRUE(st.ready_count[RMJ_SECTOR_DOMAIN_CPU] == 2U);
    ASSERT_TRUE(st.total_load_time_ms >= 0.0 && st.max_load_time_ms >= 0.0);

    rmj_world_partition_destroy(wp);

    /* Overshoot reconciliation test: actual > estimated logs overshoot and increments counter */
    ctx.actual_cpu_bytes = 1500ULL;
    wd.cpu_budget_bytes = 1200ULL;
    atomic_store_explicit(&ctx.release, true, memory_order_release);
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_create(&wd, &wp)));
    rmj_sector_h h0;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_register_sector(wp, (rmj_sector_coord){ 0, 0 }, &h0)));
    a = (rmj_streaming_anchor){ 5.0, 5.0, 0.0, 0.0 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_set_anchors(wp, &a, 1U)));
    for (int i = 0; i < 200; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.016)));
        rmj_world_get_stats(wp, &st);
        if (st.total_loads_completed >= 1U) break;
        rmj_platform_sleep_ms(1U);
    }
    ASSERT_TRUE(st.cpu_bytes_reserved == 0ULL);
    ASSERT_TRUE(st.cpu_bytes_used == 1500ULL);
    ASSERT_TRUE(st.budget_overshoots == 1U);
    ASSERT_TRUE(st.projected_overshoots == 0U);
    rmj_world_partition_destroy(wp);

    /* Projected overshoot test: est=1000 each, budget=2000, actual=1500 -> after #1 finishes used(1500)<=2000 & used+res(2500)>2000 */
    ctx.actual_cpu_bytes = 1500ULL;
    wd.cpu_budget_bytes = 2000ULL;
    wd.max_loads_per_tick = 2U;
    atomic_store_explicit(&ctx.started, 0U, memory_order_release);
    atomic_store_explicit(&ctx.release, false, memory_order_release);
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_create(&wd, &wp)));
    rmj_sector_h hp0, hp1;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_register_sector(wp, (rmj_sector_coord){ 0, 0 }, &hp0)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_register_sector(wp, (rmj_sector_coord){ 1, 0 }, &hp1)));
    a = (rmj_streaming_anchor){ 10.0, 5.0, 0.0, 0.0 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_set_anchors(wp, &a, 1U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.016)));
    for (int i = 0; i < 200 && atomic_load_explicit(&ctx.started, memory_order_acquire) < 2U; ++i) {
        rmj_platform_sleep_ms(1U);
    }
    atomic_store_explicit(&ctx.release, true, memory_order_release);
    for (int i = 0; i < 200; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.016)));
        rmj_world_get_stats(wp, &st);
        if (st.total_loads_completed >= 2U) break;
        rmj_platform_sleep_ms(1U);
    }
    ASSERT_TRUE(st.projected_overshoots == 1U && st.budget_overshoots == 1U);
    rmj_world_partition_destroy(wp);
    rmj_job_system_destroy(js);
    return 0;
}

/* ---- 5. Floating-origin rebasing invariance across world, ECS & physics ---- */
static rmj_result noop_load(rmj_sector_load_request* req, void* ud) {
    (void)ud;
    req->out_domain_data = NULL;
    req->out_cpu_bytes = 64ULL;
    return RMJ_OK;
}

static int test_floating_origin_rebase(const rmj_allocator* alloc) {
    rmj_world_partition_desc wd = RMJ_DESC_INIT(rmj_world_partition_desc);
    wd.alloc = alloc;
    wd.cell_size = 256.0;
    wd.enabled_domains = RMJ_SECTOR_MASK_CPU;
    wd.loader.load_fn = noop_load;
    rmj_world_partition* wp = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_create(&wd, &wp)));

    rmj_sector_h h_far;
    rmj_sector_coord c_far = { 4000, -10000 }; /* world X=1,024,000, Z=-2,560,000 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_register_sector(wp, c_far, &h_far)));
    rmj_streaming_anchor a = { 1024050.0, -2559950.0, 0.0, 0.0 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_set_anchors(wp, &a, 1U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.016)));
    rmj_sector_info before;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_sector_get_info(wp, h_far, &before)));

    rmj_f64 dx = 0.0, dy = 0.0, dz = 0.0;
    ASSERT_TRUE(rmj_world_check_rebase(wp, a.x, 0.0, a.z, 1000.0, &dx, &dy, &dz));

    rmj_ecs_world_desc ed = RMJ_DESC_INIT(rmj_ecs_world_desc);
    ed.alloc = alloc;
    rmj_ecs_world* ecs = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_world_create(&ed, &ecs)));
    rmj_comp_id tid = RMJ_COMP_INVALID, hid = RMJ_COMP_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_transform_components(ecs, &tid, &hid)));
    rmj_entity e = RMJ_ENTITY_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(ecs, &e)));
    rmj_transform et = rmj_transform_id();
    et.pos = rmj_v3((rmj_f32)a.x, 12.0f, (rmj_f32)a.z);
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(ecs, e, et)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_propagate_transforms(ecs)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_capture_prev_transforms(ecs)));

    rmj_physics_world_desc pd = RMJ_DESC_INIT(rmj_physics_world_desc);
    pd.alloc = alloc;
    rmj_physics_world* phys = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&pd, &phys)));
    rmj_phys_body_desc bd = RMJ_DESC_INIT(rmj_phys_body_desc);
    bd.type = RMJ_PHYS_BODY_STATIC;
    bd.position = et.pos;
    bd.rotation = rmj_quat_id();
    bd.shape.type = RMJ_PHYS_SHAPE_BOX;
    bd.shape.leaf.type = RMJ_PHYS_SHAPE_BOX;
    bd.shape.leaf.local_rot = rmj_quat_id();
    bd.shape.leaf.data.box.half_extents = rmj_v3(5.0f, 1.0f, 5.0f);
    rmj_phys_body_h box_b = RMJ_PHYS_BODY_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(phys, &bd, &box_b)));

    ASSERT_TRUE(rmj_result_is_ok(rmj_world_rebase_all(wp, ecs, phys, dx, dy, dz)));

    rmj_sector_info after;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_sector_get_info(wp, h_far, &after)));
    ASSERT_TRUE(approx_d(before.last_distance, after.last_distance, 1e-6));

    rmj_f64 lx = 0.0, ly = 0.0, lz = 0.0;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_sector_local_origin(wp, c_far, &lx, &ly, &lz)));
    ASSERT_TRUE(fabs(lx) <= 256.0 && fabs(lz) <= 256.0);
    ASSERT_TRUE(approx_d(lx, 0.0, 1e-6) && approx_d(lz, -256.0, 1e-6));

    const rmj_comp_transform* tr = (const rmj_comp_transform*)rmj_ecs_get_const(ecs, e, tid);
    ASSERT_TRUE(tr != NULL);
    ASSERT_TRUE(approx(tr->local.pos.x, 50.0f, 0.1f));
    ASSERT_TRUE(approx(tr->local.pos.z, -206.0f, 0.1f));
    ASSERT_TRUE(approx(tr->world.m[12], tr->prev_world.m[12], 1e-5f));

    rmj_phys_ray_hit hit;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_raycast(
        phys, rmj_v3(tr->local.pos.x, 30.0f, tr->local.pos.z),
        rmj_v3(0.0f, -1.0f, 0.0f), 50.0f, RMJ_PHYS_LAYER_ALL, RMJ_PHYS_BODY_INVALID, &hit)));
    ASSERT_TRUE(hit.hit && approx(hit.point.y, 13.0f, 0.05f));

    rmj_world_partition_stats st;
    rmj_world_get_stats(wp, &st);
    ASSERT_TRUE(st.origin_rebase_count == 1U);

    /* Negative sub-cell coord strictly decreases distance (no -1 <-> +255 oscillation) */
    rmj_f64 rdx = 0.0, rdy = 0.0, rdz = 0.0;
    ASSERT_TRUE(rmj_world_check_rebase(wp, -1.0, 0.0, 200.0, 150.0, &rdx, &rdy, &rdz));
    ASSERT_TRUE(hypot(-1.0 - rdx, 200.0 - rdz) < hypot(-1.0, 200.0));
    /* Extreme DBL_MAX stays finite */
    ASSERT_TRUE(rmj_world_check_rebase(wp, 1e308, 0.0, 0.0, 150.0, &rdx, &rdy, &rdz));
    ASSERT_TRUE(isfinite(rdx) && isfinite(rdz));

    /* Standalone horizontal plane stays near origin when shifted horizontally */
    rmj_phys_body_desc pbd = RMJ_DESC_INIT(rmj_phys_body_desc);
    pbd.type = RMJ_PHYS_BODY_STATIC;
    pbd.position = rmj_v3(0.0f, 0.0f, 0.0f);
    pbd.rotation = rmj_quat_id();
    pbd.shape.type = RMJ_PHYS_SHAPE_PLANE;
    pbd.shape.leaf.type = RMJ_PHYS_SHAPE_PLANE;
    pbd.shape.leaf.local_rot = rmj_quat_id();
    pbd.shape.leaf.data.plane.normal = rmj_v3(0.0f, 1.0f, 0.0f);
    pbd.shape.leaf.data.plane.distance = 2.0f;
    rmj_phys_body_h plane_b = RMJ_PHYS_BODY_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(phys, &pbd, &plane_b)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_shift_origin(phys, rmj_v3(50000.0f, 0.0f, -50000.0f))));
    rmj_phys_body_state pst;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_get_state(phys, plane_b, &pst)));
    ASSERT_TRUE(approx(pst.position.x, 0.0f, 1e-5f) && approx(pst.position.z, 0.0f, 1e-5f));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_raycast(
        phys, rmj_v3(0.0f, 10.0f, 0.0f), rmj_v3(0.0f, -1.0f, 0.0f), 20.0f,
        RMJ_PHYS_LAYER_ALL, RMJ_PHYS_BODY_INVALID, &hit)));
    ASSERT_TRUE(hit.hit && approx(hit.point.y, 2.0f, 1e-4f));

    /* ECS child whose parent lacks a transform component is treated as an effective root */
    rmj_entity no_tr_parent = RMJ_ENTITY_INVALID, child = RMJ_ENTITY_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(ecs, &no_tr_parent)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(ecs, &child)));
    rmj_transform ct = rmj_transform_id();
    ct.pos = rmj_v3(500.0f, 0.0f, 0.0f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(ecs, child, ct)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_parent(ecs, child, no_tr_parent)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_propagate_transforms(ecs)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_rebase_ecs(ecs, rmj_v3(500.0f, 0.0f, 0.0f))));
    const rmj_comp_transform* ctr = (const rmj_comp_transform*)rmj_ecs_get_const(ecs, child, tid);
    ASSERT_TRUE(ctr != NULL && approx(ctr->local.pos.x, 0.0f, 1e-4f));

    rmj_physics_destroy(phys);
    rmj_ecs_world_destroy(ecs);
    rmj_world_partition_destroy(wp);
    return 0;
}

static int test_audit_regressions(const rmj_allocator* alloc) {
    /* 1. Step 3b thrash-loop guard: pinned PHYSICS blocks CPU eviction, so GPU must NOT be evicted */
    rmj_world_partition_desc wd = RMJ_DESC_INIT(rmj_world_partition_desc);
    wd.alloc = alloc;
    wd.cell_size = 100.0;
    wd.max_sectors = 8U;
    wd.enabled_domains = RMJ_SECTOR_MASK_CPU | RMJ_SECTOR_MASK_PHYSICS | RMJ_SECTOR_MASK_GPU;
    wd.load_radius[RMJ_SECTOR_DOMAIN_CPU] = 100.0;
    wd.unload_radius[RMJ_SECTOR_DOMAIN_CPU] = 400.0;
    wd.load_radius[RMJ_SECTOR_DOMAIN_PHYSICS] = 100.0;
    wd.unload_radius[RMJ_SECTOR_DOMAIN_PHYSICS] = 400.0;
    wd.load_radius[RMJ_SECTOR_DOMAIN_GPU] = 300.0;
    wd.unload_radius[RMJ_SECTOR_DOMAIN_GPU] = 400.0;
    wd.cpu_budget_bytes = 64ULL;
    wd.est_cpu_bytes_per_sector = 64ULL;
    wd.loader.load_fn = noop_load;
    rmj_world_partition* wp = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_create(&wd, &wp)));
    rmj_sector_h h0, h1;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_register_sector(wp, (rmj_sector_coord){ 0, 0 }, &h0)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_register_sector(wp, (rmj_sector_coord){ 2, 0 }, &h1)));
    rmj_streaming_anchor a = { 50.0, 50.0, 0.0, 0.0 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_set_anchors(wp, &a, 1U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.016))); /* h0 CPU */
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.016))); /* h0 PHYSICS + GPU */
    ASSERT_TRUE(rmj_world_sector_is_ready(wp, h0, RMJ_SECTOR_MASK_CPU | RMJ_SECTOR_MASK_PHYSICS | RMJ_SECTOR_MASK_GPU));
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_sector_pin(wp, h0, RMJ_SECTOR_MASK_PHYSICS)));
    /* Move anchor to h1 (dist to h0 = 150 > load_radius[CPU]=100, <= load_radius[GPU]=300) */
    a = (rmj_streaming_anchor){ 250.0, 50.0, 0.0, 0.0 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_set_anchors(wp, &a, 1U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.016)));
    ASSERT_TRUE(rmj_world_sector_is_ready(wp, h0, RMJ_SECTOR_MASK_GPU)); /* must NOT wastefully evict GPU */
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_sector_unpin(wp, h0, RMJ_SECTOR_MASK_PHYSICS)));
    rmj_world_partition_destroy(wp);

    /* 2. Terrain stitch_seam f32 overflow safety & cell_size mismatch rejection */
    rmj_f32 big_a[4] = { 2.5e38f, 2.5e38f, 2.5e38f, 2.5e38f };
    rmj_f32 big_b[4] = { 2.5e38f, 2.5e38f, 2.5e38f, 2.5e38f };
    rmj_terrain_sector_desc td = RMJ_DESC_INIT(rmj_terrain_sector_desc);
    td.coord = (rmj_sector_coord){ 0, 0 };
    td.grid_size = 2U;
    td.cell_size_x = 1.0f;
    td.cell_size_z = 1.0f;
    td.height_scale = 1.0f;
    td.heights = big_a;
    rmj_terrain_sector *ta = NULL, *tb = NULL, *tc = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_terrain_sector_create(alloc, &td, &ta)));
    td.coord = (rmj_sector_coord){ 1, 0 };
    td.heights = big_b;
    ASSERT_TRUE(rmj_result_is_ok(rmj_terrain_sector_create(alloc, &td, &tb)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_terrain_sector_stitch_seam(ta, tb, true)));
    ASSERT_TRUE(isfinite(ta->heights[1]) && isfinite(tb->heights[0]));
    td.cell_size_x = 2.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_terrain_sector_create(alloc, &td, &tc)));
    ASSERT_TRUE(rmj_terrain_sector_stitch_seam(ta, tc, true) == RMJ_ERR_INVALID_ARG);

    /* 3. Atomic sector_delta apply_to_terrain (no partial mutation on later overflow) & lone 0-delta compact */
    rmj_sector_delta_log* log = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_log_create(alloc, (rmj_sector_coord){ 0, 0 }, &log)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_add_terrain_height(log, 0U, 0U, 0.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_compact(log)));
    ASSERT_TRUE(log->count == 0U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_add_terrain_height(log, 0U, 0U, -10.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_add_terrain_height(log, 1U, 0U, 2.5e38f)));
    rmj_f32 orig0 = ta->heights[0];
    ASSERT_TRUE(rmj_sector_delta_apply_to_terrain(log, ta) == RMJ_ERR_INVALID_ARG);
    ASSERT_TRUE(ta->heights[0] == orig0);

    rmj_sector_delta_log_destroy(log);
    rmj_terrain_sector_destroy(tc);
    rmj_terrain_sector_destroy(tb);
    rmj_terrain_sector_destroy(ta);

    /* 4. O(N) hash compaction stress test (4096 terrain height edits -> 64 unique cells) */
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_log_create(alloc, (rmj_sector_coord){ 0, 0 }, &log)));
    for (rmj_u32 i = 0U; i < 4096U; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_add_terrain_height(
            log, (rmj_u16)(i & 7U), (rmj_u16)((i >> 3U) & 7U), 0.25f)));
    }
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_compact(log)));
    ASSERT_TRUE(log->count == 64U);
    for (rmj_u32 i = 0U; i < log->count; ++i) {
        ASSERT_TRUE(approx(log->records[i].data.terrain_height.delta_height, 16.0f, 1e-5f));
    }
    /* STATE blob dedup & height overflow non-merge */
    static const rmj_u8 b1[3] = { 1, 2, 3 };
    static const rmj_u8 b2[5] = { 4, 5, 6, 7, 8 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_add_state(log, 777ULL, 1U, 10ULL, b1, sizeof(b1))));
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_add_state(log, 777ULL, 1U, 11ULL, b2, sizeof(b2))));
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_add_terrain_height(log, 15U, 15U, 2.5e38f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_add_terrain_height(log, 15U, 15U, 2.5e38f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_compact(log)));
    ASSERT_TRUE(log->count == 67U); /* 64 + 1 deduped STATE + 2 unmerged overflowing height deltas */
    rmj_sector_delta_log_destroy(log);

    /* 5. Terrain sculpting brush (all 6 modes + edge cases) + async terrain disk pager */
    char tdir_tmpl[] = "/tmp/rmj_b2_terr_XXXXXX";
    char ddir_tmpl[] = "/tmp/rmj_b2_tdlt_XXXXXX";
    char* tdir = mkdtemp(tdir_tmpl);
    char* ddir = mkdtemp(ddir_tmpl);
    ASSERT_TRUE(tdir != NULL && ddir != NULL);

    rmj_terrain_sector_desc pd = RMJ_DESC_INIT(rmj_terrain_sector_desc);
    pd.coord = (rmj_sector_coord){ 1, -1 };
    pd.grid_size = 9U;
    pd.cell_size_x = 4.0f;
    pd.cell_size_z = 4.0f;
    pd.height_scale = 1.0f;
    rmj_terrain_sector* base_t = NULL;
    rmj_terrain_sector* expected_t = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_terrain_sector_create(alloc, &pd, &base_t)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_terrain_sector_create(alloc, &pd, &expected_t)));
    ASSERT_TRUE(rmj_terrain_matches_cell_size(base_t, 32.0));
    ASSERT_TRUE(!rmj_terrain_matches_cell_size(base_t, 64.0));
    ASSERT_TRUE(rmj_result_is_ok(rmj_terrain_sector_save_dir(base_t, tdir)));

    /* format_path truncation & mismatched sector_id rejection */
    char tiny_path[8];
    rmj_sector_id pid = rmj_world_sector_id_from_coord(pd.coord);
    ASSERT_TRUE(!rmj_result_is_ok(rmj_terrain_sector_format_path(tdir, pid, tiny_path, sizeof(tiny_path))));
    rmj_sector_delta_log* wrong_log = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_log_create(alloc, (rmj_sector_coord){ 9, 9 }, &wrong_log)));
    rmj_terrain_brush_desc brush = {
        .mode = RMJ_TERRAIN_BRUSH_RAISE, .center_x = 16.0f, .center_z = 16.0f,
        .radius = 10.0f, .strength = 8.0f, .target_height = 0.0f
    };
    ASSERT_TRUE(rmj_sector_delta_apply_brush(expected_t, &brush, wrong_log) == RMJ_ERR_INVALID_ARG);
    ASSERT_TRUE(rmj_sector_delta_apply_to_terrain(wrong_log, expected_t) == RMJ_ERR_INVALID_ARG);
    rmj_sector_delta_log_destroy(wrong_log);

    /* Apply all 6 brush modes on expected_t and emit into log */
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_log_create(alloc, pd.coord, &log)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_apply_brush(expected_t, &brush, log))); /* RAISE */
    ASSERT_TRUE(approx(expected_t->heights[4U * 9U + 4U], 8.0f, 1e-4f));
    brush.mode = RMJ_TERRAIN_BRUSH_LOWER;
    brush.strength = 2.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_apply_brush(expected_t, &brush, log))); /* LOWER */
    ASSERT_TRUE(approx(expected_t->heights[4U * 9U + 4U], 6.0f, 1e-4f));
    brush.mode = RMJ_TERRAIN_BRUSH_FLATTEN;
    brush.target_height = 3.0f;
    brush.strength = 1.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_apply_brush(expected_t, &brush, log))); /* FLATTEN */
    ASSERT_TRUE(approx(expected_t->heights[4U * 9U + 4U], 3.0f, 1e-4f));
    brush.mode = RMJ_TERRAIN_BRUSH_SMOOTH;
    brush.strength = 1.0f;
    rmj_f32 pre_smooth = expected_t->heights[4U * 9U + 4U];
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_apply_brush(expected_t, &brush, log))); /* SMOOTH */
    ASSERT_TRUE(expected_t->heights[4U * 9U + 4U] != pre_smooth);
    /* Tiny radius (1e-25f) still hits exact center vertex (16, 16) */
    brush.mode = RMJ_TERRAIN_BRUSH_RAISE;
    brush.radius = 1e-25f;
    brush.strength = 0.5f;
    rmj_f32 pre_tiny = expected_t->heights[4U * 9U + 4U];
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_apply_brush(expected_t, &brush, log)));
    ASSERT_TRUE(approx(expected_t->heights[4U * 9U + 4U], pre_tiny + 0.5f, 1e-5f));
    /* SET_HOLE + CLEAR_HOLE */
    brush.mode = RMJ_TERRAIN_BRUSH_SET_HOLE;
    brush.center_x = 6.0f; brush.center_z = 6.0f; brush.radius = 6.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_apply_brush(expected_t, &brush, log)));
    ASSERT_TRUE(rmj_terrain_sector_is_hole(expected_t, 1U, 1U));
    brush.mode = RMJ_TERRAIN_BRUSH_CLEAR_HOLE;
    brush.center_x = 10.0f; brush.center_z = 6.0f; brush.radius = 2.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_apply_brush(expected_t, &brush, log)));
    ASSERT_TRUE(!rmj_terrain_sector_is_hole(expected_t, 2U, 1U));
    ASSERT_TRUE(rmj_terrain_sector_is_hole(expected_t, 1U, 1U));

    /* SMOOTH on near-FLT_MAX heights accumulates in f64 without overflow */
    rmj_f32 huge_h[4] = { 2.5e38f, 2.5e38f, 2.5e38f, 2.5e38f };
    rmj_terrain_sector_desc hd = RMJ_DESC_INIT(rmj_terrain_sector_desc);
    hd.coord = (rmj_sector_coord){ 0, 0 };
    hd.grid_size = 2U; hd.cell_size_x = 1.0f; hd.cell_size_z = 1.0f; hd.height_scale = 1.0f;
    hd.heights = huge_h;
    rmj_terrain_sector* ht = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_terrain_sector_create(alloc, &hd, &ht)));
    rmj_terrain_brush_desc hbrush = {
        .mode = RMJ_TERRAIN_BRUSH_SMOOTH, .center_x = 0.0f, .center_z = 0.0f,
        .radius = 2.0f, .strength = 0.5f, .target_height = 0.0f
    };
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_apply_brush(ht, &hbrush, NULL)));
    ASSERT_TRUE(isfinite(ht->heights[0]));
    rmj_terrain_sector_destroy(ht);

    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_compact(log)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_save_dir(log, ddir)));
    rmj_sector_delta_log_destroy(log);
    rmj_terrain_sector_destroy(base_t);

    /* Stream sculpted terrain + delta overlay + staging GPU mesh via worker thread pager */
    rmj_job_system_desc jd = RMJ_DESC_INIT(rmj_job_system_desc);
    jd.alloc = alloc; jd.worker_count = 2U;
    rmj_job_system* js = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_job_system_create(&jd, &js)));

    rmj_world_terrain_pager_desc pgd = RMJ_DESC_INIT(rmj_world_terrain_pager_desc);
    pgd.alloc = alloc; pgd.terrain_dir = tdir; pgd.delta_dir = ddir;
    pgd.expected_cell_size = 32.0; pgd.gpu_lod_step = 1U;
    rmj_world_terrain_pager* pager = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_terrain_pager_create(&pgd, &pager)));

    /* Bind must reject mismatched wp_desc->cell_size */
    rmj_world_partition_desc bad_pwd = RMJ_DESC_INIT(rmj_world_partition_desc);
    bad_pwd.alloc = alloc; bad_pwd.jobs = js; bad_pwd.cell_size = 64.0;
    rmj_world_terrain_pager_bind(pager, &bad_pwd);
    ASSERT_TRUE(bad_pwd.loader.load_fn == NULL);

    rmj_world_partition_desc pwd = RMJ_DESC_INIT(rmj_world_partition_desc);
    pwd.alloc = alloc; pwd.jobs = js; pwd.cell_size = 32.0;
    pwd.enabled_domains = RMJ_SECTOR_MASK_CPU | RMJ_SECTOR_MASK_GPU;
    pwd.load_radius[RMJ_SECTOR_DOMAIN_CPU] = 100.0;
    pwd.load_radius[RMJ_SECTOR_DOMAIN_GPU] = 100.0;
    rmj_world_terrain_pager_bind(pager, &pwd);
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_create(&pwd, &wp)));
    rmj_sector_h hp;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_register_sector(wp, pd.coord, &hp)));
    a = (rmj_streaming_anchor){ 48.0, -16.0, 0.0, 0.0 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_set_anchors(wp, &a, 1U)));
    for (int i = 0; i < 200 && !rmj_world_sector_is_ready(wp, hp, RMJ_SECTOR_MASK_CPU | RMJ_SECTOR_MASK_GPU); ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.016)));
        rmj_platform_sleep_ms(1U);
    }
    ASSERT_TRUE(rmj_world_sector_is_ready(wp, hp, RMJ_SECTOR_MASK_CPU | RMJ_SECTOR_MASK_GPU));
    const rmj_terrain_sector* loaded_t = (const rmj_terrain_sector*)rmj_world_sector_get_domain_data(wp, hp, RMJ_SECTOR_DOMAIN_CPU);
    const rmj_mesh_payload* loaded_m = (const rmj_mesh_payload*)rmj_world_sector_get_domain_data(wp, hp, RMJ_SECTOR_DOMAIN_GPU);
    ASSERT_TRUE(loaded_t != NULL && loaded_m != NULL);
    /* Full-array parity check across all vertices & cells */
    for (rmj_u32 i = 0U; i < 9U * 9U; ++i) {
        ASSERT_TRUE(approx(loaded_t->heights[i], expected_t->heights[i], 1e-4f));
    }
    rmj_u32 exp_holes = 0U;
    for (rmj_u32 cz = 0U; cz < 8U; ++cz) {
        for (rmj_u32 cx = 0U; cx < 8U; ++cx) {
            bool eh = rmj_terrain_sector_is_hole(expected_t, cx, cz);
            ASSERT_TRUE(rmj_terrain_sector_is_hole(loaded_t, cx, cz) == eh);
            if (eh) exp_holes++;
        }
    }
    ASSERT_TRUE(loaded_m->index_count == (8U * 8U - exp_holes) * 6U);

    /* Missing terrain & corrupt delta fail cleanly via pager */
    rmj_sector_h hm, hc;
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_register_sector(wp, (rmj_sector_coord){ 5, 5 }, &hm)));
    char cp[RMJ_TERRAIN_PATH_CAP];
    rmj_terrain_sector* csec = NULL;
    rmj_terrain_sector_desc cd = pd; cd.coord = (rmj_sector_coord){ 6, 6 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_terrain_sector_create(alloc, &cd, &csec)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_terrain_sector_save_dir(csec, tdir)));
    rmj_terrain_sector_destroy(csec);
    ASSERT_TRUE(rmj_result_is_ok(rmj_sector_delta_format_path(
        ddir, rmj_world_sector_id_from_coord(cd.coord), cp, sizeof(cp))));
    ASSERT_TRUE(rmj_result_is_ok(rmj_platform_write_file_atomic(cp, "corrupt", 7U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_register_sector(wp, cd.coord, &hc)));
    a = (rmj_streaming_anchor){ 192.0, 192.0, 0.0, 0.0 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_world_set_anchors(wp, &a, 1U)));
    for (int i = 0; i < 60; ++i) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_world_partition_tick(wp, 0.016)));
        rmj_platform_sleep_ms(1U);
    }
    ASSERT_TRUE(!rmj_world_sector_is_ready(wp, hm, RMJ_SECTOR_MASK_CPU));
    ASSERT_TRUE(!rmj_world_sector_is_ready(wp, hc, RMJ_SECTOR_MASK_CPU));

    rmj_terrain_sector_destroy(expected_t);
    rmj_world_partition_destroy(wp);
    rmj_world_terrain_pager_destroy(pager);
    rmj_job_system_destroy(js);

    rm_tree(tdir);
    rm_tree(ddir);
    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_log_init()));
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));
    const rmj_allocator* alloc = rmj_memory_default_allocator();

    ASSERT_TRUE(test_terrain_payload_and_codec(alloc) == 0);
    printf("[PASS] terrain sector payload contract, sampling parity, seams, holes & RMJH v1 codec\n");

    ASSERT_TRUE(test_terrain_render_and_physics_bridge(alloc) == 0);
    printf("[PASS] terrain render mesh builder (LOD/holes) & physics collider raycast parity\n");

    ASSERT_TRUE(test_sector_delta_persistence(alloc) == 0);
    printf("[PASS] persistent sector-delta log compaction, RMJS v1 disk round-trip & corrupt rejection\n");

    ASSERT_TRUE(test_inflight_budget_reservations(alloc) == 0);
    printf("[PASS] in-flight CPU/GPU budget reservation burst cap & overshoot reconciliation\n");

    ASSERT_TRUE(test_floating_origin_rebase(alloc) == 0);
    printf("[PASS] floating-origin lockstep rebase across world, ECS & physics\n");

    ASSERT_TRUE(test_audit_regressions(alloc) == 0);
    printf("[PASS] B2 audit regressions (thrash guard, f64 stitch, atomic delta, plane shift, root walk)\n");

    rmj_u64 val_errs = rmj_memory_validation_errors();
    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    ASSERT_TRUE(val_errs == 0ULL && leaks == 0ULL);
    printf("All B2 world & streaming tests passed!\n");
    return 0;
}
