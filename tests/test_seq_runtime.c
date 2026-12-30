/* TEST SUITE ONLY — verifies T3.1 #4-#7 and T3.2 #19 Sequencer runtime bridge (anim, FACS->morph, audio, VFX). */
#include "ramanuj/core/alloc.h"
#include "ramanuj/sequencer/seq_runtime.h"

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
    const rmj_allocator* a = rmj_memory_default_allocator();

    /* 1. Skeleton + Clip + Instance */
    rmj_skeleton_registry_desc rdesc = RMJ_DESC_INIT(rmj_skeleton_registry_desc);
    rdesc.alloc = a;
    rmj_skeleton_registry* sreg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_registry_create(&rdesc, &sreg)));
    rmj_bone_desc bone = {
        "root", RMJ_BONE_NO_PARENT,
        { rmj_v3(0, 0, 0), rmj_quat_id(), rmj_v3(1, 1, 1) }, false, rmj_mat4_id()
    };
    rmj_skeleton_desc sdesc = RMJ_DESC_INIT(rmj_skeleton_desc);
    sdesc.bones = &bone; sdesc.bone_count = 1U;
    rmj_skeleton_h skel;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(sreg, &sdesc, &skel)));

    rmj_anim_clip_registry_desc crd = RMJ_DESC_INIT(rmj_anim_clip_registry_desc);
    crd.alloc = a;
    rmj_anim_clip_registry* creg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_registry_create(&crd, &creg)));
    rmj_vec3_key pkeys[2] = {
        { 0.0f, rmj_v3(0, 0, 0) },
        { 1.0f, rmj_v3(4, 0, 0) }
    };
    rmj_anim_channel_desc trk;
    memset(&trk, 0, sizeof(trk));
    trk.target_bone = 0U; trk.interp = RMJ_ANIM_INTERP_LINEAR;
    trk.pos_keys = pkeys; trk.pos_count = 2U;
    rmj_anim_clip_desc cd = RMJ_DESC_INIT(rmj_anim_clip_desc);
    cd.duration = 1.0f; cd.channels = &trk; cd.channel_count = 1U;
    rmj_anim_clip_h clip;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_create(creg, &cd, &clip)));

    rmj_anim_instance_desc aid = RMJ_DESC_INIT(rmj_anim_instance_desc);
    aid.alloc = a; aid.skel_reg = sreg; aid.skeleton = skel; aid.clip_reg = creg;
    rmj_anim_instance* ainst = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_create(&aid, &ainst)));

    /* 2. FACS rig + Morph bank */
    const rmj_facs_binding fbind = { 3U, 0U, 1.0f };
    rmj_facs_rig_desc fd = RMJ_DESC_INIT(rmj_facs_rig_desc);
    fd.alloc = a; fd.au_count = 4U; fd.target_count = 1U;
    fd.bindings = &fbind; fd.binding_count = 1U;
    rmj_facs_rig* frig = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_facs_rig_create(&fd, &frig)));
    rmj_f32 au_w[4] = { 0 }, morph_w[1] = { 0 };

    /* 3. Audio Engine + tone clip */
    rmj_audio_engine_desc ad = RMJ_DESC_INIT(rmj_audio_engine_desc);
    ad.alloc = a; ad.sample_rate = 48000U; ad.max_block_frames = 256U;
    rmj_audio_engine* aeng = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_create(&ad, &aeng)));
    rmj_f32 pcm[256];
    for (int i = 0; i < 256; ++i) pcm[i] = sinf((rmj_f32)i * 0.1f) * 0.5f;
    rmj_audio_clip_desc acd = RMJ_DESC_INIT(rmj_audio_clip_desc);
    acd.pcm_interleaved = pcm; acd.frame_count = 256U; acd.sample_rate = 48000U; acd.channels = 1U;
    rmj_audio_clip_h aclip;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_create(aeng, &acd, &aclip)));

    /* 4. VFX Runtime + burst emitter */
    rmj_vfx_emitter_desc em;
    memset(&em, 0, sizeof(em));
    em.renderer = RMJ_VFX_RENDER_SPRITE; em.shape = RMJ_VFX_SHAPE_POINT;
    em.max_particles = 64U; em.life_min = 0.5f; em.life_max = 1.0f;
    em.size_start = 0.2f; em.size_end = 0.05f;
    em.color_start = rmj_v4(1, 0.5f, 0.1f, 1); em.color_end = rmj_v4(1, 0.1f, 0, 0);
    em.seed = 42U;
    rmj_vfx_system_desc vsd = RMJ_DESC_INIT(rmj_vfx_system_desc);
    vsd.alloc = a; vsd.emitters = &em; vsd.emitter_count = 1U;
    rmj_vfx_system_def* vsys = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_system_create(&vsd, &vsys)));
    rmj_vfx_runtime_desc vrd = RMJ_DESC_INIT(rmj_vfx_runtime_desc);
    vrd.alloc = a;
    vrd.quality_tier = RMJ_VFX_QUALITY_HIGH;
    rmj_vfx_runtime* vrt = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_create(&vrd, &vrt)));

    /* 5. Bridge + Binder */
    rmj_seq_runtime_bridge* br = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_create(a, aeng, vrt, &br)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_register_anim_clip(br, 11ULL, clip)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_bind_anim_target(br, 100ULL, ainst, true)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_bind_facial_target(br, 100ULL, frig, au_w, 4U, morph_w, 1U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_register_audio_clip(br, 22ULL, aclip)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_register_vfx_system(br, 33ULL, vsys)));

    rmj_seq_binder_desc bd = RMJ_DESC_INIT(rmj_seq_binder_desc);
    bd.alloc = a;
    rmj_seq_runtime_attach_to_binder_desc(br, &bd);
    rmj_seq_binder* binder = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_binder_create(&bd, &binder)));

    /* Sequence driving anim + FACS + audio + VFX together */
    rmj_seq_key ak = { .time = 0.0f, .interp = RMJ_SEQ_INTERP_STEP,
                       .data.anim = { 11ULL, 0.0f, 1.0f, 1.0f, false } };
    rmj_seq_key fk[2] = {
        { .time = 0.0f, .interp = RMJ_SEQ_INTERP_LINEAR, .data.facial_weight = 0.0f },
        { .time = 1.0f, .interp = RMJ_SEQ_INTERP_LINEAR, .data.facial_weight = 1.0f }
    };
    rmj_seq_key sk = { .time = 0.2f, .interp = RMJ_SEQ_INTERP_STEP, .data.audio = { 22ULL, 0U, 0.9f } };
    rmj_seq_key vk = { .time = 0.3f, .interp = RMJ_SEQ_INTERP_STEP, .data.vfx = { 33ULL, 12U, rmj_v3(0, 1, 0) } };
    rmj_seq_track_desc trks[4] = {
        { .type = RMJ_SEQ_TRACK_ANIMATION, .target_id = 100ULL, .name = "a", .keys = &ak, .key_count = 1U },
        { .type = RMJ_SEQ_TRACK_FACIAL,    .target_id = 100ULL, .channel_id = 3U, .name = "f", .keys = fk, .key_count = 2U },
        { .type = RMJ_SEQ_TRACK_AUDIO,     .target_id = 100ULL, .name = "s", .keys = &sk, .key_count = 1U },
        { .type = RMJ_SEQ_TRACK_VFX,       .target_id = 100ULL, .name = "v", .keys = &vk, .key_count = 1U }
    };
    rmj_seq_asset_desc sd = RMJ_DESC_INIT(rmj_seq_asset_desc);
    sd.duration = 1.0f; sd.tracks = trks; sd.track_count = 4U;
    rmj_seq_asset* asset = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_asset_create(&sd, &asset)));
    rmj_seq_player* pl = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_player_create(a, asset, &pl)));
    rmj_seq_player_play(pl);

    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_binder_apply_step(binder, pl, 0.5f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_flush_facials(br)));
    ASSERT_TRUE(fabsf(ainst->current_pose.global_matrices[0].m[12] - 2.0f) < 1e-3f);
    ASSERT_TRUE(fabsf(morph_w[0] - 0.5f) < 1e-3f);

    rmj_f32 mix[512];
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(aeng, 256U, mix)));
    rmj_audio_stats ast = { 0 };
    rmj_audio_get_stats(aeng, &ast);
    ASSERT_TRUE(ast.last_peak_abs > 0.01f);

    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(vrt, 0.05f)));
    rmj_vfx_stats vst = { 0 };
    rmj_vfx_runtime_get_stats(vrt, &vst);
    ASSERT_TRUE(vst.total_alive_particles == 12U);

    rmj_seq_runtime_stats rst = { 0 };
    rmj_seq_runtime_get_stats(br, &rst);
    ASSERT_TRUE(rst.anim_applied == 1U && rst.facial_applied == 1U &&
                rst.audio_triggered == 1U && rst.vfx_triggered == 1U);

    /* PA-009: facial capacity validation */
    ASSERT_TRUE(rmj_seq_runtime_bind_facial_target(br, 101ULL, frig, au_w, 0U, morph_w, 1U) == RMJ_ERR_INVALID_ARG);
    ASSERT_TRUE(rmj_seq_runtime_bind_facial_target(br, 101ULL, frig, au_w, 4U, morph_w, 0U) == RMJ_ERR_INVALID_ARG);

    /* PA-009: caller destroys vsys while bridge retains ref -> burst still safe, released on unregister/destroy */
    rmj_vfx_system_def* vsys2 = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_system_create(&vsd, &vsys2)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_register_vfx_system(br, 44ULL, vsys2)));
    rmj_vfx_system_destroy(vsys2); /* bridge keeps ref alive! */
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_unregister_vfx_system(br, 44ULL)));
    ASSERT_TRUE(rmj_seq_runtime_unregister_vfx_system(br, 44ULL) == RMJ_ERR_NOT_FOUND);

    /* Re-register then let destroy() release final ref */
    rmj_vfx_system_def* vsys3 = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_system_create(&vsd, &vsys3)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_register_vfx_system(br, 55ULL, vsys3)));
    rmj_vfx_system_destroy(vsys3);

    /* PA-009: all unbind/unregister APIs remove cleanly and report NOT_FOUND on repeat */
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_unregister_anim_clip(br, 11ULL)));
    ASSERT_TRUE(rmj_seq_runtime_unregister_anim_clip(br, 11ULL) == RMJ_ERR_NOT_FOUND);
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_unbind_anim_target(br, 100ULL)));
    ASSERT_TRUE(rmj_seq_runtime_unbind_anim_target(br, 100ULL) == RMJ_ERR_NOT_FOUND);
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_unbind_facial_target(br, 100ULL)));
    ASSERT_TRUE(rmj_seq_runtime_unbind_facial_target(br, 100ULL) == RMJ_ERR_NOT_FOUND);
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_unregister_audio_clip(br, 22ULL)));
    ASSERT_TRUE(rmj_seq_runtime_unregister_audio_clip(br, 22ULL) == RMJ_ERR_NOT_FOUND);

    rmj_seq_player_destroy(pl);
    rmj_seq_asset_destroy(asset);
    rmj_seq_binder_destroy(binder);
    rmj_seq_runtime_destroy(br);
    rmj_vfx_runtime_destroy(vrt);
    rmj_vfx_system_destroy(vsys);
    rmj_audio_destroy(aeng);
    rmj_facs_rig_destroy(frig);
    rmj_anim_instance_destroy(ainst);
    rmj_anim_clip_registry_destroy(creg);
    rmj_skeleton_registry_destroy(sreg);
    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0ULL);
    rmj_memory_shutdown();
    printf("PASS: test_seq_runtime (anim/FACS->morph/audio/VFX live bridge, PA-009 unbind/refcount, 0 leaks)\n");
    return 0;
}
