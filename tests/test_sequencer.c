#include "ramanuj/core/alloc.h"
#include "ramanuj/sequencer/sequencer.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));
    const rmj_allocator* alloc = rmj_memory_default_allocator();

    rmj_seq_key cam_keys[2] = {
        { .time = 0.0f, .interp = RMJ_SEQ_INTERP_LINEAR,
          .data.camera = { rmj_v3(0.0f, 1.0f, 0.0f), rmj_quat_id(), 1.0f, 5.0f, 2.8f } },
        { .time = 2.0f, .interp = RMJ_SEQ_INTERP_LINEAR,
          .data.camera = { rmj_v3(10.0f, 1.0f, 0.0f), rmj_quat_id(), 0.5f, 10.0f, 5.6f } }
    };
    rmj_seq_key cut_keys[2] = {
        { .time = 0.0f, .interp = RMJ_SEQ_INTERP_STEP, .data.camera_cut_id = 1ULL },
        { .time = 1.0f, .interp = RMJ_SEQ_INTERP_STEP, .data.camera_cut_id = 2ULL }
    };
    rmj_seq_key tr_keys[2] = {
        { .time = 0.0f, .interp = RMJ_SEQ_INTERP_CUBIC,
          .data.transform = { rmj_v3(0,0,0), rmj_quat_id(), rmj_v3(1,1,1) } },
        { .time = 2.0f, .interp = RMJ_SEQ_INTERP_CUBIC,
          .data.transform = { rmj_v3(4,0,0), rmj_quat_id(), rmj_v3(2,2,2) } }
    };
    rmj_seq_key anim_keys[1] = {
        { .time = 0.5f, .interp = RMJ_SEQ_INTERP_STEP,
          .data.anim = { .clip_asset_id = 42ULL, .clip_offset = 0.25f, .play_rate = 2.0f, .weight = 1.0f, .looping = true } }
    };
    rmj_seq_key face_keys[2] = {
        { .time = 0.0f, .interp = RMJ_SEQ_INTERP_LINEAR, .data.facial_weight = 0.0f },
        { .time = 2.0f, .interp = RMJ_SEQ_INTERP_LINEAR, .data.facial_weight = 1.0f }
    };
    rmj_seq_key aud_keys[1] = {
        { .time = 0.5f, .interp = RMJ_SEQ_INTERP_STEP, .data.audio = { 77ULL, 1U, 0.8f } }
    };
    rmj_seq_key vfx_keys[1] = {
        { .time = 1.5f, .interp = RMJ_SEQ_INTERP_STEP, .data.vfx = { 88ULL, 64U, rmj_v3(0,1,0) } }
    };
    rmj_seq_key evt_keys[1] = {
        { .time = 1.0f, .interp = RMJ_SEQ_INTERP_STEP, .data.event = { 999ULL, 1234ULL } }
    };

    rmj_seq_track_desc tracks[8] = {
        { .type = RMJ_SEQ_TRACK_CAMERA_RIG, .target_id = 1ULL, .name = "cam",  .keys = cam_keys,  .key_count = 2U },
        { .type = RMJ_SEQ_TRACK_CAMERA_CUT, .target_id = 0ULL, .name = "cuts", .keys = cut_keys,  .key_count = 2U },
        { .type = RMJ_SEQ_TRACK_TRANSFORM,  .target_id = 10ULL,.name = "hero", .keys = tr_keys,   .key_count = 2U },
        { .type = RMJ_SEQ_TRACK_ANIMATION,  .target_id = 10ULL,.name = "anim", .keys = anim_keys, .key_count = 1U },
        { .type = RMJ_SEQ_TRACK_FACIAL,     .target_id = 10ULL,.channel_id = 7U, .name = "facs", .keys = face_keys, .key_count = 2U },
        { .type = RMJ_SEQ_TRACK_AUDIO,      .target_id = 10ULL,.name = "sfx",  .keys = aud_keys,  .key_count = 1U },
        { .type = RMJ_SEQ_TRACK_VFX,        .target_id = 10ULL,.name = "vfx",  .keys = vfx_keys,  .key_count = 1U },
        { .type = RMJ_SEQ_TRACK_EVENT,      .target_id = 0ULL, .name = "evt",  .keys = evt_keys,  .key_count = 1U }
    };

    rmj_seq_asset_desc sd = RMJ_DESC_INIT(rmj_seq_asset_desc);
    sd.duration = 2.0f;
    sd.tracks = tracks;
    sd.track_count = 8U;
    rmj_seq_asset* asset = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_asset_create(&sd, &asset)));

    /* Binary save -> corruption rejection -> reload */
    rmj_u8* blob = NULL;
    rmj_usize blob_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_asset_save_binary(alloc, asset, &blob, &blob_sz)));
    blob[blob_sz - 1U] ^= 0xFFU;
    rmj_seq_asset* bad = NULL;
    ASSERT_TRUE(rmj_seq_asset_load_binary(alloc, blob, blob_sz, &bad) == RMJ_ERR_CORRUPT_DATA);
    blob[blob_sz - 1U] ^= 0xFFU;
    rmj_seq_asset* loaded = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_asset_load_binary(alloc, blob, blob_sz, &loaded)));
    rmj_free_aligned(alloc, blob, blob_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    rmj_seq_asset_destroy(asset);

    /* Ref-count safety: destroy loaded asset AFTER player created, still steps safely */
    rmj_seq_player* pl = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_player_create(alloc, loaded, &pl)));
    rmj_seq_asset_destroy(loaded);

    rmj_seq_transform_eval tfs[4];
    rmj_seq_anim_eval anms[4];
    rmj_seq_facial_eval facs[4];
    rmj_seq_trigger trigs[8];
    rmj_seq_eval_out out = {
        .transforms = tfs, .transform_cap = 4U,
        .anims = anms, .anim_cap = 4U,
        .facials = facs, .facial_cap = 4U,
        .triggers = trigs, .trigger_cap = 8U
    };

    /* Forward playback 0 -> 1.0 -> fires audio(0.5) & event(1.0), cam cut=2, facial=0.5, anim offset=1.25 */
    rmj_seq_player_play(pl);
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_player_step(pl, 1.0f, &out)));
    ASSERT_TRUE(out.has_camera && fabsf(out.camera.pos.x - 5.0f) < 1e-4f && fabsf(out.camera.fov_y_rad - 0.75f) < 1e-4f);
    ASSERT_TRUE(out.active_camera_id == 2ULL);
    ASSERT_TRUE(out.transform_count == 1U && fabsf(tfs[0].transform.pos.x - 2.0f) < 1e-3f);
    ASSERT_TRUE(out.anim_count == 1U && anms[0].clip_asset_id == 42ULL && fabsf(anms[0].sample_time - 1.25f) < 1e-4f);
    ASSERT_TRUE(out.facial_count == 1U && facs[0].channel_id == 7U && fabsf(facs[0].weight - 0.5f) < 1e-4f);
    ASSERT_TRUE(out.trigger_count == 2U);

    /* Reverse playback 1.0 -> 0.4 -> fires audio(0.5) once, NOT event(1.0) again */
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_player_set_rate(pl, -1.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_player_step(pl, 0.6f, &out)));
    ASSERT_TRUE(out.trigger_count == 1U && trigs[0].type == RMJ_SEQ_TRACK_AUDIO);

    /* Scrub (seek) to 1.2 produces ZERO triggers; then loop wrap 1.2 -> 0.6 fires VFX(1.5) & Audio(0.5) */
    rmj_seq_player_set_looping(pl, true);
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_player_set_rate(pl, 1.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_player_seek(pl, 1.2f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_player_step(pl, 1.4f, &out)));
    ASSERT_TRUE(fabsf(rmj_seq_player_time(pl) - 0.6f) < 1e-4f);
    ASSERT_TRUE(out.trigger_count == 2U); /* VFX @ 1.5 + Audio @ 0.5 */

    rmj_seq_player_destroy(pl);

    /* T3.1 #1: Explicit overflow drop counters for transforms, anims, facials & triggers */
    {
        rmj_seq_key f_k = { .time = 0.0f, .interp = RMJ_SEQ_INTERP_STEP, .data.facial_weight = 0.7f };
        rmj_seq_key a_k = { .time = 0.0f, .interp = RMJ_SEQ_INTERP_STEP,
                            .data.anim = { 1ULL, 0.0f, 1.0f, 1.0f, false } };
        rmj_seq_key t_k = { .time = 0.0f, .interp = RMJ_SEQ_INTERP_STEP,
                            .data.transform = rmj_transform_id() };
        rmj_seq_key e_k[3] = {
            { .time = 0.1f, .interp = RMJ_SEQ_INTERP_STEP, .data.event = { 1ULL, 1ULL } },
            { .time = 0.2f, .interp = RMJ_SEQ_INTERP_STEP, .data.event = { 2ULL, 2ULL } },
            { .time = 0.3f, .interp = RMJ_SEQ_INTERP_STEP, .data.event = { 3ULL, 3ULL } }
        };
        rmj_seq_track_desc ov_tracks[7] = {
            { .type = RMJ_SEQ_TRACK_TRANSFORM, .target_id = 1ULL, .name = "t1", .keys = &t_k, .key_count = 1U },
            { .type = RMJ_SEQ_TRACK_TRANSFORM, .target_id = 2ULL, .name = "t2", .keys = &t_k, .key_count = 1U },
            { .type = RMJ_SEQ_TRACK_ANIMATION, .target_id = 1ULL, .name = "a1", .keys = &a_k, .key_count = 1U },
            { .type = RMJ_SEQ_TRACK_ANIMATION, .target_id = 2ULL, .name = "a2", .keys = &a_k, .key_count = 1U },
            { .type = RMJ_SEQ_TRACK_FACIAL,    .target_id = 1ULL, .channel_id = 0U, .name = "f1", .keys = &f_k, .key_count = 1U },
            { .type = RMJ_SEQ_TRACK_FACIAL,    .target_id = 1ULL, .channel_id = 1U, .name = "f2", .keys = &f_k, .key_count = 1U },
            { .type = RMJ_SEQ_TRACK_EVENT,     .target_id = 0ULL, .name = "ev", .keys = e_k, .key_count = 3U }
        };
        rmj_seq_asset_desc ovd = RMJ_DESC_INIT(rmj_seq_asset_desc);
        ovd.duration = 1.0f; ovd.tracks = ov_tracks; ovd.track_count = 7U;
        rmj_seq_asset* ov_asset = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_asset_create(&ovd, &ov_asset)));
        rmj_seq_player* ov_pl = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_player_create(alloc, ov_asset, &ov_pl)));
        rmj_seq_transform_eval tf1;
        rmj_seq_anim_eval an1;
        rmj_seq_facial_eval fa1;
        rmj_seq_trigger tr1;
        rmj_seq_eval_out ov_out = {
            .transforms = &tf1, .transform_cap = 1U,
            .anims = &an1, .anim_cap = 1U,
            .facials = &fa1, .facial_cap = 1U,
            .triggers = &tr1, .trigger_cap = 1U
        };
        rmj_seq_player_play(ov_pl);
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_player_step(ov_pl, 0.5f, &ov_out)));
        ASSERT_TRUE(ov_out.transform_count == 1U && ov_out.transforms_dropped == 1U);
        ASSERT_TRUE(ov_out.anim_count == 1U && ov_out.anims_dropped == 1U);
        ASSERT_TRUE(ov_out.facial_count == 1U && ov_out.facials_dropped == 1U);
        ASSERT_TRUE(ov_out.trigger_count == 1U && ov_out.triggers_dropped == 2U);
        rmj_seq_player_destroy(ov_pl);
        rmj_seq_asset_destroy(ov_asset);
    }

    /* T3.1 #10 & #13: Bezier tangent slope evaluation + exact loop seam boundary (zero double-fire) */
    {
        rmj_seq_key bk[2] = {
            { .time = 0.0f, .interp = RMJ_SEQ_INTERP_BEZIER, .in_tangent = 0.0f, .out_tangent = 4.0f,
              .data.facial_weight = 0.0f },
            { .time = 1.0f, .interp = RMJ_SEQ_INTERP_BEZIER, .in_tangent = 0.0f, .out_tangent = 0.0f,
              .data.facial_weight = 1.0f }
        };
        rmj_seq_key seam_ev = { .time = 0.0f, .interp = RMJ_SEQ_INTERP_STEP, .data.event = { 555ULL, 1ULL } };
        rmj_seq_track_desc bt[2] = {
            { .type = RMJ_SEQ_TRACK_FACIAL, .target_id = 1ULL, .channel_id = 2U, .name = "bez", .keys = bk, .key_count = 2U },
            { .type = RMJ_SEQ_TRACK_EVENT,  .target_id = 0ULL, .name = "seam", .keys = &seam_ev, .key_count = 1U }
        };
        rmj_seq_asset_desc bsd = RMJ_DESC_INIT(rmj_seq_asset_desc);
        bsd.duration = 1.0f; bsd.tracks = bt; bsd.track_count = 2U;
        rmj_seq_asset* ba = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_asset_create(&bsd, &ba)));

        rmj_seq_facial_eval fe = { 0 };
        rmj_seq_eval_out bo = { .facials = &fe, .facial_cap = 1U };
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_evaluate_at(ba, 0.5f, &bo)));
        /* Hermite at u=0.5 with v0=0,v1=1,m0=4,m1=0,dt=1: 0.5 + 0.125*4 = 1.0 */
        ASSERT_TRUE(fabsf(fe.weight - 1.0f) < 1e-4f);

        /* Verify RSEQ v2 round-trips Bezier tangents exactly */
        rmj_u8* bz = NULL; rmj_usize bsz = 0U;
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_asset_save_binary(alloc, ba, &bz, &bsz)));
        rmj_seq_asset* bl = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_asset_load_binary(alloc, bz, bsz, &bl)));
        rmj_free_aligned(alloc, bz, bsz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
        rmj_seq_key rk = { 0 };
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_asset_get_key(bl, 0U, 0U, &rk)));
        ASSERT_TRUE(rk.interp == RMJ_SEQ_INTERP_BEZIER && fabsf(rk.out_tangent - 4.0f) < 1e-5f);

        /* Exact loop boundary wrap 0.0 -> 1.0 (rem==0) fires seam event exactly once per loop */
        rmj_seq_player* bp = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_player_create(alloc, bl, &bp)));
        rmj_seq_player_set_looping(bp, true);
        rmj_seq_player_play(bp);
        rmj_seq_trigger tr[4];
        rmj_seq_eval_out so = { .triggers = tr, .trigger_cap = 4U };
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_player_step(bp, 1.0f, &so)));
        ASSERT_TRUE(so.trigger_count == 1U); /* t=0 start fired once, not twice on wrap */
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_player_step(bp, 0.2f, &so)));
        ASSERT_TRUE(so.trigger_count == 1U); /* wrapped seam fires once */
        /* PA-021: seek(0.0f) re-arms time-0 triggers; huge dt wrap terminates cleanly */
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_player_seek(bp, 0.0f)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_player_step(bp, 0.1f, &so)));
        ASSERT_TRUE(so.trigger_count == 1U);
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_player_step(bp, 1e9f, &so)));
        ASSERT_TRUE(isfinite(rmj_seq_player_time(bp)) && rmj_seq_player_time(bp) >= 0.0f && rmj_seq_player_time(bp) <= 1.0f);
        rmj_seq_player_destroy(bp);
        rmj_seq_asset_destroy(bl);
        rmj_seq_asset_destroy(ba);
    }

    /* T3.1 #13: Large sequence stress (256 tracks, 512 keys total) */
    {
        rmj_seq_track_desc* lts = (rmj_seq_track_desc*)rmj_alloc_aligned(
            alloc, sizeof(rmj_seq_track_desc) * 256U, _Alignof(rmj_seq_track_desc),
            RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        rmj_seq_key* lks = (rmj_seq_key*)rmj_alloc_aligned(
            alloc, sizeof(rmj_seq_key) * 512U, _Alignof(rmj_seq_key),
            RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        ASSERT_TRUE(lts && lks);
        memset(lts, 0, sizeof(rmj_seq_track_desc) * 256U);
        memset(lks, 0, sizeof(rmj_seq_key) * 512U);
        for (rmj_u32 i = 0U; i < 256U; ++i) {
            lks[i * 2U + 0U].time = 0.0f; lks[i * 2U + 0U].interp = RMJ_SEQ_INTERP_LINEAR;
            lks[i * 2U + 0U].data.facial_weight = 0.0f;
            lks[i * 2U + 1U].time = 1.0f; lks[i * 2U + 1U].interp = RMJ_SEQ_INTERP_LINEAR;
            lks[i * 2U + 1U].data.facial_weight = (rmj_f32)(i % 10U) * 0.1f;
            lts[i].type = RMJ_SEQ_TRACK_FACIAL;
            lts[i].target_id = 1ULL + i;
            lts[i].channel_id = i;
            lts[i].keys = &lks[i * 2U];
            lts[i].key_count = 2U;
        }
        rmj_seq_asset_desc lsd = RMJ_DESC_INIT(rmj_seq_asset_desc);
        lsd.duration = 1.0f; lsd.tracks = lts; lsd.track_count = 256U;
        rmj_seq_asset* la = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_asset_create(&lsd, &la)));
        rmj_seq_facial_eval* lout = (rmj_seq_facial_eval*)rmj_alloc_aligned(
            alloc, sizeof(rmj_seq_facial_eval) * 256U, _Alignof(rmj_seq_facial_eval),
            RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        ASSERT_TRUE(lout != NULL);
        rmj_seq_eval_out lo = { .facials = lout, .facial_cap = 256U };
        ASSERT_TRUE(rmj_result_is_ok(rmj_seq_evaluate_at(la, 0.5f, &lo)));
        ASSERT_TRUE(lo.facial_count == 256U && lo.facials_dropped == 0U);
        ASSERT_TRUE(fabsf(lout[5].weight - 0.25f) < 1e-4f);
        rmj_free_aligned(alloc, lout, sizeof(rmj_seq_facial_eval) * 256U, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        rmj_seq_asset_destroy(la);
        rmj_free_aligned(alloc, lks, sizeof(rmj_seq_key) * 512U, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        rmj_free_aligned(alloc, lts, sizeof(rmj_seq_track_desc) * 256U, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    }

    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0ULL);
    rmj_memory_shutdown();
    printf("PASS: test_sequencer (8 tracks, overflow counters, Bezier, loop seam, 256-track scale, RSEQ v2 CRC-32, 0 leaks)\n");
    return 0;
}
