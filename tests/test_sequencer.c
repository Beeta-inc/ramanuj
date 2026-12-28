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
    rmj_free_aligned(alloc, blob, blob_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_SERIALIZATION);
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
    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0ULL);
    rmj_memory_shutdown();
    printf("PASS: test_sequencer (8 tracks, camera rig/cut, cubic/SLERP, FACS, forward/rev/loop triggers, RSEQ CRC-32, 0 leaks)\n");
    return 0;
}
