/* TEST SUITE ONLY — T3.1 #14 Integrated Rendered Cutscene Test (Vulkan offscreen + Sequencer + ECS + Audio + VFX + EventBus). */
#include "ramanuj/core/alloc.h"
#include "ramanuj/ecs/transform.h"
#include "ramanuj/render/snapshot.h"
#include "ramanuj/render/vulkan_backend.h"
#include "ramanuj/sequencer/seq_runtime.h"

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

static rmj_u8* load_spv(const rmj_allocator* a, const char* name, rmj_usize* out_sz) {
    char path[512];
    snprintf(path, sizeof(path), "%s/%s", RMJ_SHADER_SPV_DIR, name);
    FILE* f = fopen(path, "rb");
    if (!f) return NULL;
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz <= 0 || (sz % 4) != 0) { fclose(f); return NULL; }
    rmj_u8* buf = (rmj_u8*)rmj_alloc_aligned(a, (rmj_usize)sz, 16U, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
    if (!buf || fread(buf, 1U, (rmj_usize)sz, f) != (rmj_usize)sz) {
        if (buf) rmj_free_aligned(a, buf, (rmj_usize)sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
        fclose(f);
        return NULL;
    }
    fclose(f);
    *out_sz = (rmj_usize)sz;
    return buf;
}

static rmj_mesh_payload make_cube(const rmj_allocator* a) {
    static const rmj_vec3 pos[8] = {
        { -0.5f, -0.5f, -0.5f }, {  0.5f, -0.5f, -0.5f },
        {  0.5f,  0.5f, -0.5f }, { -0.5f,  0.5f, -0.5f },
        { -0.5f, -0.5f,  0.5f }, {  0.5f, -0.5f,  0.5f },
        {  0.5f,  0.5f,  0.5f }, { -0.5f,  0.5f,  0.5f }
    };
    static const rmj_u32 idxs[36] = {
        0,2,1, 0,3,2, 4,5,6, 4,6,7,
        0,1,5, 0,5,4, 2,3,7, 2,7,6,
        0,4,7, 0,7,3, 1,2,6, 1,6,5
    };
    rmj_mesh_payload m;
    memset(&m, 0, sizeof(m));
    m.vertex_count = 36U;
    m.index_count = 36U;
    m.vertices = (rmj_vertex*)rmj_alloc_aligned(a, sizeof(rmj_vertex) * 36U, _Alignof(rmj_vertex), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    m.indices = (rmj_u32*)rmj_alloc_aligned(a, sizeof(rmj_u32) * 36U, _Alignof(rmj_u32), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    memset(m.vertices, 0, sizeof(rmj_vertex) * 36U);
    for (rmj_u32 t = 0U; t < 36U; t += 3U) {
        rmj_vec3 p0 = pos[idxs[t]], p1 = pos[idxs[t + 1U]], p2 = pos[idxs[t + 2U]];
        rmj_vec3 n = rmj_v3_norm_fallback(rmj_v3_cross(rmj_v3_sub(p1, p0), rmj_v3_sub(p2, p0)), rmj_v3(0, 1, 0));
        for (rmj_u32 k = 0U; k < 3U; ++k) {
            m.vertices[t + k].pos = pos[idxs[t + k]];
            m.vertices[t + k].normal = n;
            m.vertices[t + k].tangent = rmj_v4(1, 0, 0, 1);
            m.vertices[t + k].color = rmj_v4(1, 1, 1, 1);
            m.indices[t + k] = t + k;
        }
    }
    rmj_mesh_payload_recompute_bounds(&m);
    return m;
}

typedef struct cut_probe {
    rmj_u32 evt_hits;
    rmj_seq_runtime_bridge* br;
} cut_probe;

static void on_cut_evt(rmj_u32 type, rmj_u32 phase, const void* pl, rmj_usize sz, void* ud) {
    (void)phase; (void)pl; (void)sz;
    if (type == RMJ_SEQ_EVENT_TYPE_CUSTOM) ((cut_probe*)ud)->evt_hits++;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));
    const rmj_allocator* a = rmj_memory_default_allocator();

    rmj_vk_desc vd = RMJ_DESC_INIT(rmj_vk_desc);
    vd.alloc = a; vd.app_name = "CutsceneRenderTest"; vd.enable_validation = true;
    rmj_vk_backend* vk = NULL;
    rmj_result vr = rmj_vk_create(&vd, &vk);
    if (!rmj_result_is_ok(vr)) {
        printf("SKIP: cutscene_render.unit (no Vulkan GPU)\n");
        rmj_memory_shutdown();
        return 0;
    }

    rmj_usize vs = 0, fs = 0, ss = 0;
    rmj_u8* vspv = load_spv(a, "pbr.vert.spv", &vs);
    rmj_u8* fspv = load_spv(a, "pbr.frag.spv", &fs);
    rmj_u8* sspv = load_spv(a, "shadow.vert.spv", &ss);
    ASSERT_TRUE(vspv && fspv && sspv);

    const rmj_u32 W = 256U, H = 144U;
    rmj_vk_pipeline_desc pd = RMJ_DESC_INIT(rmj_vk_pipeline_desc);
    pd.vert_spv = vspv; pd.vert_spv_size = vs;
    pd.frag_spv = fspv; pd.frag_spv_size = fs;
    pd.shadow_vert_spv = sspv; pd.shadow_vert_spv_size = ss;
    pd.width = W; pd.height = H; pd.shadow_resolution = 512U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_pipeline_init(vk, &pd)));
    rmj_free_aligned(a, vspv, vs, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
    rmj_free_aligned(a, fspv, fs, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
    rmj_free_aligned(a, sspv, ss, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);

    rmj_mesh_payload cube = make_cube(a);
    rmj_vk_mesh_h gpu_cube = RMJ_VK_MESH_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_upload_mesh(vk, &cube, &gpu_cube)));
    rmj_mesh_payload_destroy(&cube, a);

    /* ECS + EventBus + Audio + VFX + Sequencer */
    rmj_ecs_world_desc ewd = RMJ_DESC_INIT(rmj_ecs_world_desc);
    ewd.alloc = a;
    rmj_ecs_world* ecs = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_world_create(&ewd, &ecs)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_transform_components(ecs, NULL, NULL)));
    rmj_entity hero;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(ecs, &hero)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(ecs, hero, rmj_transform_id())));

    rmj_event_bus_desc ebd = RMJ_DESC_INIT(rmj_event_bus_desc);
    ebd.alloc = a;
    rmj_event_bus* bus = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_event_bus_create(&ebd, &bus)));
    cut_probe probe = { 0 };
    rmj_event_sub_h sub;
    ASSERT_TRUE(rmj_result_is_ok(rmj_event_subscribe(bus, RMJ_SEQ_EVENT_TYPE_CUSTOM, 0U, on_cut_evt, &probe, &sub)));

    rmj_audio_engine_desc ad = RMJ_DESC_INIT(rmj_audio_engine_desc);
    ad.alloc = a; ad.sample_rate = 48000U; ad.max_block_frames = 256U;
    rmj_audio_engine* aeng = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_create(&ad, &aeng)));
    rmj_f32 pcm[256];
    for (int i = 0; i < 256; ++i) pcm[i] = sinf((rmj_f32)i * 0.2f) * 0.6f;
    rmj_audio_clip_desc acd = RMJ_DESC_INIT(rmj_audio_clip_desc);
    acd.pcm_interleaved = pcm; acd.frame_count = 256U; acd.sample_rate = 48000U; acd.channels = 1U;
    rmj_audio_clip_h aclip;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_create(aeng, &acd, &aclip)));

    rmj_vfx_emitter_desc em;
    memset(&em, 0, sizeof(em));
    em.renderer = RMJ_VFX_RENDER_SPRITE; em.max_particles = 32U; em.life_min = 0.5f; em.life_max = 1.0f; em.seed = 7U;
    rmj_vfx_system_desc vsd = RMJ_DESC_INIT(rmj_vfx_system_desc);
    vsd.alloc = a; vsd.emitters = &em; vsd.emitter_count = 1U;
    rmj_vfx_system_def* vsys = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_system_create(&vsd, &vsys)));
    rmj_vfx_runtime_desc vrd = RMJ_DESC_INIT(rmj_vfx_runtime_desc);
    vrd.alloc = a;
    vrd.quality_tier = RMJ_VFX_QUALITY_HIGH;
    rmj_vfx_runtime* vrt = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_create(&vrd, &vrt)));

    rmj_seq_runtime_bridge* br = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_create(a, aeng, vrt, &br)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_register_audio_clip(br, 10ULL, aclip)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_register_vfx_system(br, 20ULL, vsys)));
    probe.br = br;

    rmj_seq_binder_desc bd = RMJ_DESC_INIT(rmj_seq_binder_desc);
    bd.alloc = a; bd.ecs = ecs; bd.event_bus = bus; bd.event_phase = 0U;
    rmj_seq_runtime_attach_to_binder_desc(br, &bd);
    rmj_seq_binder* binder = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_binder_create(&bd, &binder)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_binder_bind_entity(binder, 1ULL, hero)));

    rmj_seq_key cam_k[2] = {
        { .time = 0.0f, .interp = RMJ_SEQ_INTERP_LINEAR, .data.camera = { rmj_v3(-2, 1.5f, 4), rmj_quat_id(), 1.0f, 4.0f, 2.8f } },
        { .time = 1.0f, .interp = RMJ_SEQ_INTERP_LINEAR, .data.camera = { rmj_v3( 2, 1.5f, 4), rmj_quat_id(), 0.7f, 4.0f, 2.8f } }
    };
    rmj_seq_key cut_k[2] = {
        { .time = 0.0f, .interp = RMJ_SEQ_INTERP_STEP, .data.camera_cut_id = 1ULL },
        { .time = 0.5f, .interp = RMJ_SEQ_INTERP_STEP, .data.camera_cut_id = 2ULL }
    };
    rmj_seq_key tf_k[2] = {
        { .time = 0.0f, .interp = RMJ_SEQ_INTERP_LINEAR, .data.transform = { rmj_v3(-1.2f, 0, 0), rmj_quat_id(), rmj_v3(1, 1, 1) } },
        { .time = 1.0f, .interp = RMJ_SEQ_INTERP_LINEAR, .data.transform = { rmj_v3( 1.2f, 0, 0), rmj_quat_id(), rmj_v3(1.5f, 1.5f, 1.5f) } }
    };
    rmj_seq_key aud_k = { .time = 0.25f, .interp = RMJ_SEQ_INTERP_STEP, .data.audio = { 10ULL, 0U, 0.8f } };
    rmj_seq_key vfx_k = { .time = 0.4f, .interp = RMJ_SEQ_INTERP_STEP, .data.vfx = { 20ULL, 10U, rmj_v3(0, 0, 0) } };
    rmj_seq_key ev_k  = { .time = 0.6f, .interp = RMJ_SEQ_INTERP_STEP, .data.event = { 99ULL, 1ULL } };
    rmj_seq_track_desc trks[6] = {
        { .type = RMJ_SEQ_TRACK_CAMERA_RIG, .target_id = 1ULL, .name = "cam", .keys = cam_k, .key_count = 2U },
        { .type = RMJ_SEQ_TRACK_CAMERA_CUT, .target_id = 0ULL, .name = "cut", .keys = cut_k, .key_count = 2U },
        { .type = RMJ_SEQ_TRACK_TRANSFORM,  .target_id = 1ULL, .name = "hero", .keys = tf_k, .key_count = 2U },
        { .type = RMJ_SEQ_TRACK_AUDIO,      .target_id = 1ULL, .name = "sfx", .keys = &aud_k, .key_count = 1U },
        { .type = RMJ_SEQ_TRACK_VFX,        .target_id = 1ULL, .name = "vfx", .keys = &vfx_k, .key_count = 1U },
        { .type = RMJ_SEQ_TRACK_EVENT,      .target_id = 0ULL, .name = "evt", .keys = &ev_k, .key_count = 1U }
    };
    rmj_seq_asset_desc sd = RMJ_DESC_INIT(rmj_seq_asset_desc);
    sd.duration = 1.0f; sd.tracks = trks; sd.track_count = 6U;
    rmj_seq_asset* asset = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_asset_create(&sd, &asset)));
    rmj_seq_player* pl = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_player_create(a, asset, &pl)));
    rmj_seq_player_play(pl);

    rmj_render_snapshot snap;
    ASSERT_TRUE(rmj_result_is_ok(rmj_render_snapshot_init(&snap, a, 16U, 4U)));
    rmj_usize rgba_sz = (rmj_usize)W * (rmj_usize)H * 4U;
    rmj_u8* f0 = (rmj_u8*)rmj_alloc_aligned(a, rgba_sz, 16U, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
    rmj_u8* f1 = (rmj_u8*)rmj_alloc_aligned(a, rgba_sz, 16U, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
    ASSERT_TRUE(f0 && f1);

    rmj_vk_material_ubo mat = { rmj_v4(0.9f, 0.45f, 0.2f, 1.0f), rmj_v4(0,0,0,0), 0.2f, 0.45f, 1.0f, 0.0f };
    rmj_vec3 sun_dir = rmj_v3_norm(rmj_v3(0.4f, -0.7f, -0.5f));
    for (int step = 0; step < 2; ++step) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_binder_apply_step(binder, pl, step == 0 ? 0.05f : 0.7f)));
        (void)rmj_event_dispatch_phase(bus, 0U);
        rmj_seq_eval_out eo = { 0 };
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_evaluate_at(asset, rmj_seq_player_time(pl), &eo)));
        const rmj_comp_transform* tf = (const rmj_comp_transform*)rmj_ecs_get_const(
            ecs, hero, rmj_ecs_transform_comp_id(ecs));
        ASSERT_TRUE(tf != NULL);
        rmj_render_snapshot_reset(&snap);
        snap.camera.position = eo.camera.pos;
        snap.camera.rotation = rmj_quat_id();
        snap.camera.fov_y_rad = eo.camera.fov_y_rad;
        snap.camera.aspect = (rmj_f32)W / (rmj_f32)H;
        snap.camera.near_z = 0.1f; snap.camera.far_z = 0.0f; snap.camera.reverse_z = true;
        rmj_render_camera_build(&snap.camera);
        rmj_render_compute_csm(&snap.camera, sun_dir, 20.0f, 4U, 0.65f, snap.cascades);
        snap.cascade_count = 4U;
        rmj_mat4 world = rmj_transform_to_mat4(tf->local);
        snap.draws[snap.draw_count++] = (rmj_render_draw_item){
            .world = world, .normal_mat = rmj_mat4_normal_cofactor(world), .casts_shadow = true
        };
        ASSERT_TRUE(rmj_result_is_ok(rmj_vk_render_offscreen(
            vk, &snap, &gpu_cube, &mat, 1U, sun_dir, 4.0f, rmj_v3(1, 0.96f, 0.9f), 1.0f,
            step == 0 ? f0 : f1, rgba_sz)));
    }

    rmj_u64 diff_px = 0ULL;
    for (rmj_usize i = 0U; i < rgba_sz; i += 4U) {
        if (abs((int)f0[i] - (int)f1[i]) + abs((int)f0[i+1] - (int)f1[i+1]) + abs((int)f0[i+2] - (int)f1[i+2]) > 8) {
            diff_px++;
        }
    }
    rmj_f32 mix[512];
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(aeng, 256U, mix)));
    rmj_audio_stats ast = { 0 };
    rmj_audio_get_stats(aeng, &ast);
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(vrt, 0.05f)));
    rmj_vfx_stats vst = { 0 };
    rmj_vfx_runtime_get_stats(vrt, &vst);
    rmj_seq_runtime_stats rst = { 0 };
    rmj_seq_runtime_get_stats(br, &rst);
    ASSERT_TRUE(diff_px > 50ULL);
    ASSERT_TRUE(rst.audio_triggered == 1U && rst.vfx_triggered == 1U);
    ASSERT_TRUE(ast.last_peak_abs > 0.01f && vst.total_alive_particles == 10U && probe.evt_hits == 1U);
    ASSERT_TRUE(rmj_vk_validation_errors(vk) == 0ULL);

    rmj_free_aligned(a, f0, rgba_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
    rmj_free_aligned(a, f1, rgba_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
    rmj_render_snapshot_destroy(&snap, a);
    rmj_seq_player_destroy(pl);
    rmj_seq_asset_destroy(asset);
    rmj_seq_binder_destroy(binder);
    rmj_seq_runtime_destroy(br);
    rmj_vfx_runtime_destroy(vrt);
    rmj_vfx_system_destroy(vsys);
    rmj_audio_destroy(aeng);
    rmj_event_bus_destroy(bus);
    rmj_ecs_world_destroy(ecs);
    (void)rmj_vk_destroy_mesh(vk, gpu_cube);
    rmj_vk_destroy(vk);
    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0ULL);
    rmj_memory_shutdown();
    printf("PASS: cutscene_render.unit (diff_px=%llu, audio_peak=%.3f, vfx_alive=%u, evts=%u, 0 val errors, 0 leaks)\n",
           (unsigned long long)diff_px, ast.last_peak_abs, vst.total_alive_particles, probe.evt_hits);
    return 0;
}
