/* TEST SUITE ONLY — verifies T3.1 sequencer authoring model, RSEQ file round-trip, and live ECS/event-bus binder. */
#include "ramanuj/core/alloc.h"
#include "ramanuj/ecs/transform.h"
#include "ramanuj/sequencer/seq_binder.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

typedef struct binder_probe {
    rmj_u32 cam_hits, anim_hits, facial_hits, audio_hits, vfx_hits, evt_hits;
    rmj_u64 last_cam_id;
    rmj_f32 last_cam_x, last_facial_w;
} binder_probe;

static void on_cam(void* ud, rmj_u64 cam_id, const rmj_seq_camera_state* c) {
    binder_probe* p = (binder_probe*)ud; p->cam_hits++; p->last_cam_id = cam_id;
    if (c) p->last_cam_x = c->pos.x;
}
static void on_anim(void* ud, const rmj_seq_anim_eval* a) { (void)a; ((binder_probe*)ud)->anim_hits++; }
static void on_face(void* ud, const rmj_seq_facial_eval* f) {
    binder_probe* p = (binder_probe*)ud; p->facial_hits++; p->last_facial_w = f->weight;
}
static void on_aud(void* ud, const rmj_seq_trigger* t) { (void)t; ((binder_probe*)ud)->audio_hits++; }
static void on_vfx(void* ud, const rmj_seq_trigger* t) { (void)t; ((binder_probe*)ud)->vfx_hits++; }
static void on_bus_evt(rmj_u32 type, rmj_u32 phase, const void* pl, rmj_usize sz, void* ud) {
    (void)phase;
    if (type == RMJ_SEQ_EVENT_TYPE_CUSTOM && sz == sizeof(rmj_seq_event_payload) && pl) {
        ((binder_probe*)ud)->evt_hits++;
    }
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));
    const rmj_allocator* a = rmj_memory_default_allocator();

    /* Author sequence through mutable API -> save RSEQ -> reload -> bake */
    rmj_seq_authoring* doc = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_create(a, 2.0f, &doc)));

    rmj_u32 tc = 0, tcut = 0, ttf = 0, tanm = 0, tfac = 0, taud = 0, tvfx = 0, tevt = 0;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_add_track(doc, RMJ_SEQ_TRACK_CAMERA_RIG, 1ULL, 0U, "cam", &tc)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_add_track(doc, RMJ_SEQ_TRACK_CAMERA_CUT, 0ULL, 0U, "cuts", &tcut)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_add_track(doc, RMJ_SEQ_TRACK_TRANSFORM, 100ULL, 0U, "actor", &ttf)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_add_track(doc, RMJ_SEQ_TRACK_ANIMATION, 100ULL, 0U, "anim", &tanm)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_add_track(doc, RMJ_SEQ_TRACK_FACIAL, 100ULL, 5U, "jaw", &tfac)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_add_track(doc, RMJ_SEQ_TRACK_AUDIO, 100ULL, 0U, "sfx", &taud)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_add_track(doc, RMJ_SEQ_TRACK_VFX, 100ULL, 0U, "fx", &tvfx)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_add_track(doc, RMJ_SEQ_TRACK_EVENT, 0ULL, 0U, "evt", &tevt)));

    rmj_seq_key k;
    memset(&k, 0, sizeof(k)); k.time = 2.0f; k.interp = RMJ_SEQ_INTERP_LINEAR;
    k.data.camera = (rmj_seq_camera_state){ rmj_v3(10, 2, 0), rmj_quat_id(), 1.0f, 5.0f, 2.8f };
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(doc, tc, &k, NULL))); /* inserted out-of-order */
    k.time = 0.0f; k.data.camera.pos = rmj_v3(0, 2, 0);
    rmj_u32 k0_idx = 99U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(doc, tc, &k, &k0_idx)));
    ASSERT_TRUE(k0_idx == 0U); /* auto-sorted */

    memset(&k, 0, sizeof(k)); k.time = 0.5f; k.data.camera_cut_id = 77ULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(doc, tcut, &k, NULL)));

    memset(&k, 0, sizeof(k)); k.time = 0.0f; k.interp = RMJ_SEQ_INTERP_LINEAR;
    k.data.transform = (rmj_transform){ rmj_v3(0, 0, 0), rmj_quat_id(), rmj_v3(1, 1, 1) };
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(doc, ttf, &k, NULL)));
    k.time = 2.0f; k.data.transform.pos = rmj_v3(8, 0, 0);
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(doc, ttf, &k, NULL)));

    memset(&k, 0, sizeof(k)); k.time = 0.25f;
    k.data.anim.clip_asset_id = 50ULL; k.data.anim.play_rate = 1.0f; k.data.anim.weight = 1.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(doc, tanm, &k, NULL)));

    memset(&k, 0, sizeof(k)); k.time = 0.0f; k.interp = RMJ_SEQ_INTERP_LINEAR; k.data.facial_weight = 0.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(doc, tfac, &k, NULL)));
    k.time = 2.0f; k.data.facial_weight = 1.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(doc, tfac, &k, NULL)));

    memset(&k, 0, sizeof(k)); k.time = 0.5f; k.data.audio.clip_asset_id = 12ULL; k.data.audio.gain = 1.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(doc, taud, &k, NULL)));
    memset(&k, 0, sizeof(k)); k.time = 0.75f; k.data.vfx.system_asset_id = 34ULL; k.data.vfx.burst_count = 16U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(doc, tvfx, &k, NULL)));
    memset(&k, 0, sizeof(k)); k.time = 0.9f; k.data.event.event_id = 99ULL; k.data.event.payload = 123ULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(doc, tevt, &k, NULL)));

    /* Save -> Reload file */
    const char* path = "test_cutscene.rseq";
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_save_file(doc, path)));
    rmj_seq_author_destroy(doc);
    doc = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_load_file(a, path, &doc)));
    ASSERT_TRUE(rmj_seq_author_track_count(doc) == 8U);
    (void)remove(path);

    rmj_seq_asset* asset = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_bake(doc, &asset)));
    rmj_seq_author_destroy(doc);

    /* Create live ECS + EventBus + Binder */
    rmj_ecs_world* ecs = NULL;
    rmj_ecs_world_desc ed = RMJ_DESC_INIT(rmj_ecs_world_desc);
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_world_create(&ed, &ecs)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_register_transform_components(ecs, NULL, NULL)));
    rmj_entity actor;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_create(ecs, &actor)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_set_local_transform(ecs, actor, rmj_transform_id())));

    rmj_event_bus* bus = NULL;
    rmj_event_bus_desc bd = RMJ_DESC_INIT(rmj_event_bus_desc);
    ASSERT_TRUE(rmj_result_is_ok(rmj_event_bus_create(&bd, &bus)));
    binder_probe pr = { 0 };
    rmj_event_sub_h sub;
    ASSERT_TRUE(rmj_result_is_ok(rmj_event_subscribe(bus, RMJ_SEQ_EVENT_TYPE_CUSTOM, 0U, on_bus_evt, &pr, &sub)));

    rmj_seq_binder_desc sbd = RMJ_DESC_INIT(rmj_seq_binder_desc);
    sbd.ecs = ecs; sbd.event_bus = bus; sbd.event_phase = 0U;
    sbd.camera_cb = on_cam; sbd.anim_cb = on_anim; sbd.facial_cb = on_face;
    sbd.audio_cb = on_aud; sbd.vfx_cb = on_vfx; sbd.user_data = &pr;
    rmj_seq_binder* binder = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_binder_create(&sbd, &binder)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_binder_bind_entity(binder, 100ULL, actor)));

    rmj_seq_player* pl = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_player_create(a, asset, &pl)));
    rmj_seq_player_play(pl);

    /* Step 0 -> 1.0s: ECS actor moves to x=4, cam moves to x=5, cut=77, facial=0.5, all triggers fire */
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_binder_apply_step(binder, pl, 1.0f)));
    ASSERT_TRUE(rmj_event_dispatch_phase(bus, 0U) == 1U);
    const rmj_comp_transform* tf = (const rmj_comp_transform*)rmj_ecs_get_const(
        ecs, actor, rmj_ecs_transform_comp_id(ecs));
    ASSERT_TRUE(tf != NULL);
    ASSERT_TRUE(fabsf(tf->local.pos.x - 4.0f) < 1e-4f);
    ASSERT_TRUE(fabsf(pr.last_cam_x - 5.0f) < 1e-4f && pr.last_cam_id == 77ULL);
    ASSERT_TRUE(fabsf(pr.last_facial_w - 0.5f) < 1e-4f);
    ASSERT_TRUE(pr.anim_hits == 1U && pr.audio_hits == 1U && pr.vfx_hits == 1U && pr.evt_hits == 1U);

    /* Destroy actor and scrub -> stale-entity safe, zero triggers fired! */
    ASSERT_TRUE(rmj_result_is_ok(rmj_ecs_entity_destroy(ecs, actor)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_binder_apply_at(binder, asset, 1.5f)));
    ASSERT_TRUE(pr.audio_hits == 1U && pr.vfx_hits == 1U && pr.evt_hits == 1U);
    ASSERT_TRUE(fabsf(pr.last_cam_x - 7.5f) < 1e-4f);

    rmj_seq_player_destroy(pl);
    rmj_seq_binder_destroy(binder);
    rmj_seq_asset_destroy(asset);
    rmj_event_bus_destroy(bus);
    rmj_ecs_world_destroy(ecs);

    /* T3.1 #2, #3, #9: binder capacity overflow reporting + target rebind + save_bytes/load_bytes */
    {
        rmj_seq_authoring* d2 = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_create(a, 2.0f, &d2)));
        rmj_u32 t0 = 0, t1 = 0, t2 = 0;
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_add_track(d2, RMJ_SEQ_TRACK_FACIAL, 1ULL, 0U, "f0", &t0)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_add_track(d2, RMJ_SEQ_TRACK_FACIAL, 1ULL, 1U, "f1", &t1)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_add_track(d2, RMJ_SEQ_TRACK_FACIAL, 1ULL, 2U, "f2", &t2)));
        rmj_seq_key fk = { .time = 0.0f, .interp = RMJ_SEQ_INTERP_BEZIER, .out_tangent = 2.0f, .data.facial_weight = 0.5f };
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(d2, t0, &fk, NULL)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(d2, t1, &fk, NULL)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(d2, t2, &fk, NULL)));

        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_set_track_target(d2, t0, 42ULL, 9U)));
        rmj_u64 got_tid = 0ULL; rmj_u32 got_ch = 0U;
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_get_track_info(d2, t0, NULL, &got_tid, &got_ch, NULL, NULL)));
        ASSERT_TRUE(got_tid == 42ULL && got_ch == 9U);

        fk.data.facial_weight = 0.9f;
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_replace_key(d2, t0, 0U, &fk, NULL)));
        /* PA-021: failed replace_key restores previous key cleanly */
        rmj_seq_key bad_k = fk;
        bad_k.time = NAN;
        ASSERT_TRUE(!rmj_result_is_ok(rmj_seq_author_replace_key(d2, t0, 0U, &bad_k, NULL)));
        rmj_seq_key kept_k = { 0 };
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_get_key(d2, t0, 0U, &kept_k)));
        ASSERT_TRUE(fabsf(kept_k.data.facial_weight - 0.9f) < 1e-5f);

        rmj_u8* snap = NULL; rmj_usize snap_sz = 0U;
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_save_bytes(d2, &snap, &snap_sz)));
        rmj_seq_authoring* d_restored = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_load_bytes(a, snap, snap_sz, &d_restored)));
        rmj_free_aligned(a, snap, snap_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
        rmj_seq_key rk = { 0 };
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_get_key(d_restored, t0, 0U, &rk)));
        ASSERT_TRUE(fabsf(rk.data.facial_weight - 0.9f) < 1e-5f);

        rmj_seq_asset* a2 = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_bake(d_restored, &a2)));
        rmj_seq_author_destroy(d_restored);
        rmj_seq_author_destroy(d2);

        rmj_seq_binder_desc small_bd = RMJ_DESC_INIT(rmj_seq_binder_desc);
        small_bd.alloc = a;
        small_bd.eval_capacity = 1U;
        small_bd.trigger_capacity = 1U;
        rmj_seq_binder* sb = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_binder_create(&small_bd, &sb)));
        ASSERT_TRUE(rmj_seq_binder_apply_at(sb, a2, 0.0f) == RMJ_ERR_CAPACITY);
        rmj_seq_binder_stats st = { 0 };
        rmj_seq_binder_get_stats(sb, &st);
        ASSERT_TRUE(st.last_facials_dropped == 2U && st.total_facials_dropped == 2ULL);
        rmj_seq_binder_reset_stats(sb);
        rmj_seq_binder_get_stats(sb, &st);
        ASSERT_TRUE(st.total_facials_dropped == 0ULL);
        rmj_seq_binder_destroy(sb);
        rmj_seq_asset_destroy(a2);
    }

    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0ULL);
    rmj_memory_shutdown();
    printf("PASS: test_seq_binder (authoring, RSEQ v2 bytes/file, overflow RMJ_ERR_CAPACITY, target rebind, live ECS/EventBus, 0 leaks)\n");
    return 0;
}
