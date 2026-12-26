#include "ramanuj/anim_physics/ragdoll.h"
#include "ramanuj/animation/animation_graph.h"
#include "ramanuj/assets/gltf_import.h"
#include "ramanuj/core/log.h"
#include "ramanuj/jobs/events.h"
#include "ramanuj/serialize/codec.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

#define LAYER_GROUND  (1U << 1)
#define LAYER_RAGDOLL (1U << 2)
#define EV_TYPE_ANIM  0xA100U
#define EV_PHASE_SIM  1U

static void w_u32(rmj_u8* dst, rmj_u32 v) {
    dst[0] = (rmj_u8)(v & 0xFFU);
    dst[1] = (rmj_u8)((v >> 8U) & 0xFFU);
    dst[2] = (rmj_u8)((v >> 16U) & 0xFFU);
    dst[3] = (rmj_u8)((v >> 24U) & 0xFFU);
}
static void w_f32(rmj_u8* dst, rmj_f32 v) {
    rmj_u32 u = 0U;
    memcpy(&u, &v, sizeof(u));
    w_u32(dst, u);
}

static rmj_usize pack_glb(const char* json, const rmj_u8* bin, rmj_usize bin_len,
                          rmj_u8* out, rmj_usize cap) {
    rmj_usize jlen = strlen(json);
    rmj_usize jpad = RMJ_ALIGN_UP(jlen, 4U);
    rmj_usize bpad = RMJ_ALIGN_UP(bin_len, 4U);
    rmj_usize total = 12U + 8U + jpad + 8U + bpad;
    if (total > cap) return 0U;
    memset(out, 0, total);
    w_u32(out + 0U, 0x46546C67U);
    w_u32(out + 4U, 2U);
    w_u32(out + 8U, (rmj_u32)total);
    w_u32(out + 12U, (rmj_u32)jpad);
    w_u32(out + 16U, 0x4E4F534AU);
    memcpy(out + 20U, json, jlen);
    for (rmj_usize i = jlen; i < jpad; ++i) out[20U + i] = ' ';
    rmj_usize boff = 20U + jpad;
    w_u32(out + boff, (rmj_u32)bpad);
    w_u32(out + boff + 4U, 0x004E4942U);
    if (bin && bin_len > 0U) memcpy(out + boff + 8U, bin, bin_len);
    return total;
}

typedef struct bus_capture {
    rmj_u32 count;
    rmj_u32 last_tag;
    rmj_u64 last_inst;
    char    last_name[RMJ_ANIM_EVENT_NAME_CAP];
} bus_capture;

static void bus_emit_adapter(const rmj_anim_event_fired* ev, void* user_data) {
    rmj_event_bus* bus = (rmj_event_bus*)user_data;
    if (bus && ev) {
        (void)rmj_event_publish(bus, EV_TYPE_ANIM, EV_PHASE_SIM, ev, sizeof(*ev));
    }
}

static void on_anim_bus_event(rmj_u32 event_type, rmj_u32 phase,
                              const void* payload, rmj_usize payload_size, void* user_data) {
    bus_capture* cap = (bus_capture*)user_data;
    if (event_type != EV_TYPE_ANIM || phase != EV_PHASE_SIM ||
        !payload || payload_size != sizeof(rmj_anim_event_fired) || !cap) {
        return;
    }
    const rmj_anim_event_fired* ev = (const rmj_anim_event_fired*)payload;
    cap->count++;
    cap->last_tag = ev->tag;
    cap->last_inst = ev->instance_id;
    memcpy(cap->last_name, ev->name, sizeof(cap->last_name));
}

static rmj_anim_clip_h import_gltf_clip_to_registry(rmj_anim_clip_registry* creg,
                                                    const rmj_gltf_anim_clip_payload* src) {
    rmj_anim_channel_desc chs[32];
    rmj_vec3_key pbuf[32][4];
    rmj_quat_key rbuf[32][4];
    rmj_vec3_key sbuf[32][4];
    memset(chs, 0, sizeof(chs));
    if (src->channel_count > 32U) return RMJ_ANIM_CLIP_H_INVALID;
    for (rmj_u32 i = 0U; i < src->channel_count; ++i) {
        const rmj_gltf_anim_channel_payload* gc = &src->channels[i];
        if (gc->target_joint == UINT32_MAX || gc->key_count > 4U) return RMJ_ANIM_CLIP_H_INVALID;
        chs[i].target_bone = gc->target_joint;
        chs[i].interp = (gc->interp == RMJ_GLTF_ANIM_INTERP_STEP)
            ? RMJ_ANIM_INTERP_STEP : RMJ_ANIM_INTERP_LINEAR;
        if (gc->path == RMJ_GLTF_ANIM_PATH_TRANSLATION) {
            for (rmj_u32 k = 0U; k < gc->key_count; ++k) {
                pbuf[i][k] = (rmj_vec3_key){ gc->vec3_keys[k].time, gc->vec3_keys[k].value };
            }
            chs[i].pos_keys = pbuf[i];
            chs[i].pos_count = gc->key_count;
        } else if (gc->path == RMJ_GLTF_ANIM_PATH_ROTATION) {
            for (rmj_u32 k = 0U; k < gc->key_count; ++k) {
                rbuf[i][k] = (rmj_quat_key){ gc->quat_keys[k].time, gc->quat_keys[k].value };
            }
            chs[i].rot_keys = rbuf[i];
            chs[i].rot_count = gc->key_count;
        } else {
            for (rmj_u32 k = 0U; k < gc->key_count; ++k) {
                sbuf[i][k] = (rmj_vec3_key){ gc->vec3_keys[k].time, gc->vec3_keys[k].value };
            }
            chs[i].scale_keys = sbuf[i];
            chs[i].scale_count = gc->key_count;
        }
    }
    rmj_anim_clip_desc cd = RMJ_DESC_INIT(rmj_anim_clip_desc);
    cd.name = src->name;
    cd.duration = src->duration;
    cd.channels = chs;
    cd.channel_count = src->channel_count;
    rmj_anim_clip_h out = RMJ_ANIM_CLIP_H_INVALID;
    if (!rmj_result_is_ok(rmj_anim_clip_create(creg, &cd, &out))) return RMJ_ANIM_CLIP_H_INVALID;
    return out;
}

typedef struct char_anim_cfg {
    rmj_u32              root_bone;
    rmj_root_motion_mode rm_mode;
    rmj_u32              rm_flags;
    rmj_f32              walk_speed;
    rmj_f32              run_speed;
    rmj_f32              aim_weight;
    char                 mask_root_name[32];
} char_anim_cfg;

static int test_events_unit_and_bus(void) {
    rmj_anim_event_key keys[3] = {
        { 0.0f, "start_evt", 1U, 0.25f, 10, 100ULL },
        { 0.5f, "mid_evt",   2U, 0.50f, 20, 200ULL },
        { 1.0f, "end_evt",   3U, 1.00f, 30, 300ULL }
    };
    rmj_anim_event_track_desc td = RMJ_DESC_INIT(rmj_anim_event_track_desc);
    td.duration = 1.0f; td.keys = keys; td.key_count = 3U;
    rmj_anim_event_track track;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_event_track_init(&track, &td)));

    rmj_anim_event_fired out[16];
    rmj_u32 cnt = 0U, drop = 0U;

    /* Forward with include_start=true fires start+mid on [0.0, 0.5] */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_event_collect(
        &track, 0.0f, 0.5f, true, true, 0U, 42ULL, out, 16U, &cnt, &drop, NULL, NULL)));
    ASSERT_TRUE(cnt == 2U && drop == 0U && out[0].tag == 1U && out[1].tag == 2U);

    /* Next frame (0.5, 1.0] does NOT double-fire mid_evt; fires end_evt + wrap start_evt */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_event_collect(
        &track, 0.5f, 0.5f, true, false, 0U, 42ULL, out, 16U, &cnt, &drop, NULL, NULL)));
    ASSERT_TRUE(cnt == 2U && drop == 0U && out[0].tag == 3U && out[1].tag == 1U);

    /* Reverse non-looping [0.7 -> 0.2] fires mid_evt only */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_event_collect(
        &track, 0.7f, -0.5f, false, false, 0U, 42ULL, out, 16U, &cnt, &drop, NULL, NULL)));
    ASSERT_TRUE(cnt == 1U && out[0].tag == 2U);

    /* Storm cap: 200 loops capped cleanly with honest dropped > 0 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_event_collect(
        &track, 0.0f, 200.0f, true, false, 0U, 42ULL, out, 4U, &cnt, &drop, NULL, NULL)));
    ASSERT_TRUE(cnt == 4U && drop > 0U);

    /* Invalid key > duration rejected */
    rmj_anim_event_key bad_k = { 2.0f, "late", 0U, 0.0f, 0, 0ULL };
    rmj_anim_event_track_desc bad_td = RMJ_DESC_INIT(rmj_anim_event_track_desc);
    bad_td.duration = 1.0f; bad_td.keys = &bad_k; bad_td.key_count = 1U;
    rmj_anim_event_track bad_tr;
    ASSERT_TRUE(rmj_anim_event_track_init(&bad_tr, &bad_td) == RMJ_ERR_INVALID_ARG);

    rmj_anim_event_track_destroy(&track);
    return 0;
}

static int test_full_glb_character_exit_gate(void) {
    /*
     * Build a real spec-compliant skinned binary glTF 2.0 (.glb):
     *   - 7-bone rig: 0=root, 1=hip, 2=spine, 3=upper_arm, 4=hand, 5=thigh, 6=foot
     *   - Skinned triangle mesh (POSITION, NORMAL, JOINTS_0, WEIGHTS_0, INDICES)
     *   - inverseBindMatrices
     *   - 5 animations: idle, walk, run, strafe_left, aim
     */
    const char* json =
        "{"
        "\"asset\":{\"version\":\"2.0\"},"
        "\"nodes\":["
        "{\"mesh\":0,\"skin\":0},"
        "{\"name\":\"root\",\"children\":[2]},"
        "{\"name\":\"hip\",\"translation\":[0,1,0],\"children\":[3,6]},"
        "{\"name\":\"spine\",\"translation\":[0,0.5,0],\"children\":[4]},"
        "{\"name\":\"upper_arm\",\"translation\":[0.4,0.1,0],\"children\":[5]},"
        "{\"name\":\"hand\",\"translation\":[0.4,0,0]},"
        "{\"name\":\"thigh\",\"translation\":[0.15,-0.1,0],\"children\":[7]},"
        "{\"name\":\"foot\",\"translation\":[0,-0.9,0]}"
        "],"
        "\"skins\":[{\"name\":\"actor_rig\",\"joints\":[1,2,3,4,5,6,7],\"inverseBindMatrices\":5}],"
        "\"meshes\":[{\"primitives\":[{\"attributes\":{"
        "\"POSITION\":0,\"NORMAL\":1,\"JOINTS_0\":2,\"WEIGHTS_0\":3},\"indices\":4}]}],"
        "\"buffers\":[{\"byteLength\":752}],"
        "\"bufferViews\":["
        "{\"buffer\":0,\"byteOffset\":0,\"byteLength\":36},"     /* 0: pos 3*vec3 */
        "{\"buffer\":0,\"byteOffset\":36,\"byteLength\":36},"    /* 1: nrm 3*vec3 */
        "{\"buffer\":0,\"byteOffset\":72,\"byteLength\":12},"    /* 2: joints 3*u8x4 */
        "{\"buffer\":0,\"byteOffset\":84,\"byteLength\":48},"    /* 3: weights 3*vec4 */
        "{\"buffer\":0,\"byteOffset\":132,\"byteLength\":12},"   /* 4: indices 3*u32 */
        "{\"buffer\":0,\"byteOffset\":144,\"byteLength\":448},"  /* 5: IBM 7*mat4 */
        "{\"buffer\":0,\"byteOffset\":592,\"byteLength\":8},"    /* 6: times [0,1] */
        "{\"buffer\":0,\"byteOffset\":600,\"byteLength\":24},"   /* 7: idle root pos */
        "{\"buffer\":0,\"byteOffset\":624,\"byteLength\":24},"   /* 8: walk root pos */
        "{\"buffer\":0,\"byteOffset\":648,\"byteLength\":24},"   /* 9: run root pos */
        "{\"buffer\":0,\"byteOffset\":672,\"byteLength\":24},"   /* 10: strafe root pos */
        "{\"buffer\":0,\"byteOffset\":696,\"byteLength\":32},"   /* 11: aim upper_arm rot */
        "{\"buffer\":0,\"byteOffset\":728,\"byteLength\":24}"    /* 12: leg stride pos */
        "],"
        "\"accessors\":["
        "{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"},"
        "{\"bufferView\":1,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"},"
        "{\"bufferView\":2,\"componentType\":5121,\"count\":3,\"type\":\"VEC4\"},"
        "{\"bufferView\":3,\"componentType\":5126,\"count\":3,\"type\":\"VEC4\"},"
        "{\"bufferView\":4,\"componentType\":5125,\"count\":3,\"type\":\"SCALAR\"},"
        "{\"bufferView\":5,\"componentType\":5126,\"count\":7,\"type\":\"MAT4\"},"
        "{\"bufferView\":6,\"componentType\":5126,\"count\":2,\"type\":\"SCALAR\"},"
        "{\"bufferView\":7,\"componentType\":5126,\"count\":2,\"type\":\"VEC3\"},"
        "{\"bufferView\":8,\"componentType\":5126,\"count\":2,\"type\":\"VEC3\"},"
        "{\"bufferView\":9,\"componentType\":5126,\"count\":2,\"type\":\"VEC3\"},"
        "{\"bufferView\":10,\"componentType\":5126,\"count\":2,\"type\":\"VEC3\"},"
        "{\"bufferView\":11,\"componentType\":5126,\"count\":2,\"type\":\"VEC4\"},"
        "{\"bufferView\":12,\"componentType\":5126,\"count\":2,\"type\":\"VEC3\"}"
        "],"
        "\"animations\":["
        "{\"name\":\"idle\",\"channels\":[{\"sampler\":0,\"target\":{\"node\":1,\"path\":\"translation\"}}],"
        "\"samplers\":[{\"input\":6,\"output\":7,\"interpolation\":\"LINEAR\"}]},"
        "{\"name\":\"walk\",\"channels\":["
        "{\"sampler\":0,\"target\":{\"node\":1,\"path\":\"translation\"}},"
        "{\"sampler\":1,\"target\":{\"node\":6,\"path\":\"translation\"}}],"
        "\"samplers\":[{\"input\":6,\"output\":8,\"interpolation\":\"LINEAR\"},"
        "{\"input\":6,\"output\":12,\"interpolation\":\"LINEAR\"}]},"
        "{\"name\":\"run\",\"channels\":["
        "{\"sampler\":0,\"target\":{\"node\":1,\"path\":\"translation\"}},"
        "{\"sampler\":1,\"target\":{\"node\":6,\"path\":\"translation\"}}],"
        "\"samplers\":[{\"input\":6,\"output\":9,\"interpolation\":\"LINEAR\"},"
        "{\"input\":6,\"output\":12,\"interpolation\":\"LINEAR\"}]},"
        "{\"name\":\"strafe\",\"channels\":[{\"sampler\":0,\"target\":{\"node\":1,\"path\":\"translation\"}}],"
        "\"samplers\":[{\"input\":6,\"output\":10,\"interpolation\":\"LINEAR\"}]},"
        "{\"name\":\"aim\",\"channels\":[{\"sampler\":0,\"target\":{\"node\":4,\"path\":\"rotation\"}}],"
        "\"samplers\":[{\"input\":6,\"output\":11,\"interpolation\":\"LINEAR\"}]}"
        "]"
        "}";

    rmj_u8 bin[752];
    memset(bin, 0, sizeof(bin));
    /* Mesh triangle */
    w_f32(bin + 0, 0); w_f32(bin + 4, 0); w_f32(bin + 8, 0);
    w_f32(bin + 12, 1); w_f32(bin + 16, 0); w_f32(bin + 20, 0);
    w_f32(bin + 24, 0); w_f32(bin + 28, 1); w_f32(bin + 32, 0);
    w_f32(bin + 36, 0); w_f32(bin + 40, 0); w_f32(bin + 44, 1);
    w_f32(bin + 48, 0); w_f32(bin + 52, 0); w_f32(bin + 56, 1);
    w_f32(bin + 60, 0); w_f32(bin + 64, 0); w_f32(bin + 68, 1);
    bin[72] = 0; bin[76] = 1; bin[80] = 2;
    w_f32(bin + 84, 1); w_f32(bin + 100, 1); w_f32(bin + 116, 1);
    w_u32(bin + 132, 0); w_u32(bin + 136, 1); w_u32(bin + 140, 2);

    /* IBMs matching bind global positions */
    rmj_vec3 bind_g[7] = {
        { 0, 0, 0 }, { 0, 1, 0 }, { 0, 1.5f, 0 }, { 0.4f, 1.6f, 0 },
        { 0.8f, 1.6f, 0 }, { 0.15f, 0.9f, 0 }, { 0.15f, 0.0f, 0 }
    };
    for (int j = 0; j < 7; ++j) {
        rmj_mat4 ibm = rmj_mat4_translate(rmj_v3_neg(bind_g[j]));
        for (int k = 0; k < 16; ++k) {
            w_f32(bin + 144U + (rmj_usize)j * 64U + (rmj_usize)k * 4U, ibm.m[k]);
        }
    }
    /* Times [0, 1] */
    w_f32(bin + 592, 0.0f); w_f32(bin + 596, 1.0f);
    /* idle: (0,0,0)->(0,0,0) */
    /* walk: (0,0,0)->(0,0,-2) */
    w_f32(bin + 644, -2.0f);
    /* run:  (0,0,0)->(0,0,-5) */
    w_f32(bin + 668, -5.0f);
    /* strafe: (0,0,0)->(-3,0,0) */
    w_f32(bin + 684, -3.0f);
    /* aim rotation on upper_arm: +90deg around +Z (points arm upward!) */
    rmj_quat q_aim = rmj_quat_from_axis_angle(rmj_v3(0.0f, 0.0f, 1.0f), RMJ_HALF_PI);
    w_f32(bin + 696, q_aim.x); w_f32(bin + 700, q_aim.y); w_f32(bin + 704, q_aim.z); w_f32(bin + 708, q_aim.w);
    w_f32(bin + 712, q_aim.x); w_f32(bin + 716, q_aim.y); w_f32(bin + 720, q_aim.z); w_f32(bin + 724, q_aim.w);
    /* leg stride pos on thigh */
    w_f32(bin + 728, 0.15f); w_f32(bin + 732, -0.1f); w_f32(bin + 736, 0.0f);
    w_f32(bin + 740, 0.15f); w_f32(bin + 744, -0.1f); w_f32(bin + 748, -0.35f);

    rmj_u8 glb[8192];
    rmj_usize glb_sz = pack_glb(json, bin, sizeof(bin), glb, sizeof(glb));
    ASSERT_TRUE(glb_sz > 0U);

    rmj_gltf_import_result imp;
    ASSERT_TRUE(rmj_result_is_ok(rmj_gltf_import_glb_memory(glb, glb_sz, NULL, &imp)));
    ASSERT_TRUE(imp.has_mesh && imp.skin_count == 1U && imp.skins[0].joint_count == 7U);
    ASSERT_TRUE(imp.animation_count == 5U);

    /* Create engine registries straight from imported GLB payload */
    rmj_skeleton_registry_desc srd = RMJ_DESC_INIT(rmj_skeleton_registry_desc);
    rmj_skeleton_registry* sreg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_registry_create(&srd, &sreg)));
    rmj_bone_desc bdescs[7];
    memset(bdescs, 0, sizeof(bdescs));
    for (rmj_u32 i = 0U; i < 7U; ++i) {
        bdescs[i].name = imp.skins[0].joints[i].name;
        bdescs[i].parent_index = imp.skins[0].joints[i].parent_index;
        bdescs[i].local_bind_pose = imp.skins[0].joints[i].local_bind_pose;
        bdescs[i].has_inverse_bind = imp.skins[0].joints[i].has_inverse_bind;
        bdescs[i].inverse_bind_matrix = imp.skins[0].joints[i].inverse_bind_matrix;
    }
    rmj_skeleton_desc sd = RMJ_DESC_INIT(rmj_skeleton_desc);
    sd.name = imp.skins[0].name; sd.bones = bdescs; sd.bone_count = 7U;
    rmj_skeleton_h skel = RMJ_SKELETON_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(sreg, &sd, &skel)));

    rmj_anim_clip_registry_desc crd = RMJ_DESC_INIT(rmj_anim_clip_registry_desc);
    rmj_anim_clip_registry* creg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_registry_create(&crd, &creg)));
    rmj_anim_clip_h clips[5];
    for (rmj_u32 i = 0U; i < 5U; ++i) {
        clips[i] = import_gltf_clip_to_registry(creg, &imp.animations[i]);
        ASSERT_TRUE(rmj_anim_clip_is_valid(creg, clips[i]));
    }
    rmj_gltf_import_result_destroy(&imp, NULL);

    /* Build 2D locomotion blend space: x=dir [-1..0], y=speed [1..5] */
    rmj_blend_space_registry_desc bsrd = RMJ_DESC_INIT(rmj_blend_space_registry_desc);
    rmj_blend_space_registry* bsreg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_registry_create(&bsrd, &bsreg)));
    rmj_blend_sample_desc bs_samps[3] = {
        { clips[1],  0.0f, 1.0f, 1.0f }, /* walk */
        { clips[2],  0.0f, 5.0f, 1.0f }, /* run */
        { clips[3], -1.0f, 2.0f, 1.0f }  /* strafe */
    };
    rmj_blend_space_desc bsd = RMJ_DESC_INIT(rmj_blend_space_desc);
    bsd.name = "loco2d"; bsd.type = RMJ_BLEND_SPACE_2D; bsd.clip_reg = creg;
    bsd.samples = bs_samps; bsd.sample_count = 3U;
    rmj_blend_space_h bs = RMJ_BLEND_SPACE_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_blend_space_create(bsreg, &bsd, &bs)));

    /* Save/reload character animation config via rmj_codec (CRC-32 container) */
    char_anim_cfg cfg_src = { 0U, RMJ_ROOT_MOTION_EXTRACT, RMJ_RM_FLAG_POS_XZ | RMJ_RM_FLAG_ROT_YAW,
                              1.0f, 4.5f, 1.0f, "spine" };
    rmj_bin_writer bw;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_init(&bw, NULL, 128U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&bw, cfg_src.root_bone)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&bw, (rmj_u32)cfg_src.rm_mode)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_u32(&bw, cfg_src.rm_flags)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_f32(&bw, cfg_src.walk_speed)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_f32(&bw, cfg_src.run_speed)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_f32(&bw, cfg_src.aim_weight)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_writer_write_str(&bw, cfg_src.mask_root_name)));
    rmj_u8* blob = NULL; rmj_usize blob_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_pack_container(NULL, "ACFG", 1U, bw.data, bw.size, &blob, &blob_sz)));
    rmj_bin_writer_destroy(&bw);

    /* Corrupted bit rejected loudly */
    blob[blob_sz - 1U] ^= 0x01U;
    rmj_bin_header hdr; rmj_bin_reader br;
    ASSERT_TRUE(!rmj_result_is_ok(rmj_bin_open_container(blob, blob_sz, "ACFG", 1U, 1U, &hdr, &br)));
    blob[blob_sz - 1U] ^= 0x01U;

    /* Valid reload */
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_open_container(blob, blob_sz, "ACFG", 1U, 1U, &hdr, &br)));
    char_anim_cfg cfg; memset(&cfg, 0, sizeof(cfg));
    rmj_u32 mode_u = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_reader_read_u32(&br, &cfg.root_bone)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_reader_read_u32(&br, &mode_u)));
    cfg.rm_mode = (rmj_root_motion_mode)mode_u;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_reader_read_u32(&br, &cfg.rm_flags)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_reader_read_f32(&br, &cfg.walk_speed)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_reader_read_f32(&br, &cfg.run_speed)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_reader_read_f32(&br, &cfg.aim_weight)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bin_reader_read_str(&br, cfg.mask_root_name, sizeof(cfg.mask_root_name))));
    rmj_free_aligned(rmj_memory_default_allocator(), blob, blob_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    ASSERT_TRUE(strcmp(cfg.mask_root_name, "spine") == 0 && rmj_approx_eqf(cfg.run_speed, 4.5f, 1e-6f));

    /* State Machine: idle(0) -> loco_bs(1) -> sprint_rm(2) */
    rmj_anim_sm_registry_desc smrd = RMJ_DESC_INIT(rmj_anim_sm_registry_desc);
    rmj_anim_sm_registry* smreg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_sm_registry_create(&smrd, &smreg)));
    rmj_anim_param_desc params[2] = {
        { "speed", RMJ_ANIM_PARAM_FLOAT, 0.0f, 0, false },
        { "dir",   RMJ_ANIM_PARAM_FLOAT, 0.0f, 0, false }
    };
    rmj_anim_sm_state_desc sts[3] = {
        { "idle",   clips[0], 1.0f, true, 10U },
        { "loco",   clips[1], 1.0f, true, 20U },
        { "sprint", clips[2], 1.0f, true, 30U }
    };
    rmj_anim_sm_cond_desc c_walk = { 0U, RMJ_ANIM_COND_GT, cfg.walk_speed * 0.5f, 0 };
    rmj_anim_sm_cond_desc c_run  = { 0U, RMJ_ANIM_COND_GTE, cfg.run_speed, 0 };
    rmj_anim_sm_transition_desc trs[2] = {
        { 0U, 1U, 0.1f, 10, false, 0.0f, true, false, &c_walk, 1U },
        { 1U, 2U, 0.0f, 20, false, 0.0f, true, false, &c_run,  1U }
    };
    rmj_anim_sm_def_desc smdd = RMJ_DESC_INIT(rmj_anim_sm_def_desc);
    smdd.name = "actor_sm"; smdd.clip_reg = creg;
    smdd.params = params; smdd.param_count = 2U;
    smdd.states = sts; smdd.state_count = 3U; smdd.entry_state_index = 0U;
    smdd.transitions = trs; smdd.transition_count = 2U;
    rmj_anim_sm_h sm_h = RMJ_ANIM_SM_H_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_sm_def_create(smreg, &smdd, &sm_h)));

    /* Event track on sprint clip wired live to rmj_event_bus */
    rmj_event_bus_desc ebd = RMJ_DESC_INIT(rmj_event_bus_desc);
    rmj_event_bus* bus = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_event_bus_create(&ebd, &bus)));
    bus_capture cap; memset(&cap, 0, sizeof(cap));
    rmj_event_sub_h sub = RMJ_EVENT_SUB_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_event_subscribe(bus, EV_TYPE_ANIM, EV_PHASE_SIM, on_anim_bus_event, &cap, &sub)));

    rmj_anim_event_key sprint_keys[2] = {
        { 0.25f, "contact_a", 77U, 1.0f, 0, 0ULL },
        { 0.75f, "contact_b", 78U, 1.0f, 1, 0ULL }
    };
    rmj_anim_event_track_desc etd = RMJ_DESC_INIT(rmj_anim_event_track_desc);
    etd.duration = 1.0f; etd.keys = sprint_keys; etd.key_count = 2U;
    rmj_anim_event_track sprint_events;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_event_track_init(&sprint_events, &etd)));

    /* Upper-body bone mask on reloaded config root name ("spine") */
    rmj_bone_mask upper_mask;
    ASSERT_TRUE(rmj_result_is_ok(rmj_bone_mask_init(&upper_mask, NULL, 7U, 0.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_bone_mask_set_branch_by_name(&upper_mask, sreg, skel, cfg.mask_root_name, 1.0f, true)));

    rmj_anim_graph_state_binding sbinds[2];
    memset(sbinds, 0, sizeof(sbinds));
    sbinds[0].state_index = 1U;
    sbinds[0].clip = clips[1];
    sbinds[0].blend_space = bs;
    sbinds[0].param_x_name = "dir";
    sbinds[0].param_y_name = "speed";
    sbinds[0].looping = true;
    sbinds[1].state_index = 2U;
    sbinds[1].clip = clips[2];
    sbinds[1].blend_space = RMJ_BLEND_SPACE_H_INVALID;
    sbinds[1].event_track = &sprint_events;
    sbinds[1].looping = true;

    rmj_anim_graph_layer_cfg aim_layer;
    memset(&aim_layer, 0, sizeof(aim_layer));
    aim_layer.clip = clips[4];
    aim_layer.mode = RMJ_ANIM_LAYER_OVERRIDE;
    aim_layer.mask = &upper_mask;
    aim_layer.ref_clip = RMJ_ANIM_CLIP_H_INVALID;
    aim_layer.weight = 0.0f;
    aim_layer.speed = 1.0f;
    aim_layer.looping = true;

    rmj_anim_graph_desc gd = RMJ_DESC_INIT(rmj_anim_graph_desc);
    gd.instance_id = 9001ULL;
    gd.skel_reg = sreg; gd.skeleton = skel;
    gd.clip_reg = creg;
    gd.sm_reg = smreg; gd.sm_def = sm_h;
    gd.bs_reg = bsreg;
    gd.state_bindings = sbinds; gd.state_binding_count = 2U;
    gd.layers = &aim_layer; gd.layer_count = 1U;
    gd.root_motion = (rmj_root_motion_desc){ cfg.root_bone, cfg.rm_mode, cfg.rm_flags, { 0, 1, 0 } };

    rmj_anim_graph* graph = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_graph_create(&gd, &graph)));
    ASSERT_TRUE(rmj_anim_graph_memory_bytes(graph) > 0U);
    rmj_bone_mask_destroy(&upper_mask);

    rmj_anim_graph_eval_out eval_out;
    rmj_transform char_tr = rmj_transform_id();

    /* Step 1: Idle */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_graph_update_and_eval(
        graph, 0.1f, RMJ_ANIM_LOD_FULL, true, NULL, 0U, bus_emit_adapter, bus, &eval_out)));
    ASSERT_TRUE(eval_out.active_state == 0U && !eval_out.root_motion.has_motion);

    /* Step 2: Move -> transitions into 2D blend space (state 1), then advance phase to t=0.5 */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_graph_set_float(graph, "speed", 2.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_graph_set_float(graph, "dir", -0.5f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_graph_update_and_eval(
        graph, 0.15f, RMJ_ANIM_LOD_FULL, true, NULL, 0U, bus_emit_adapter, bus, &eval_out)));
    ASSERT_TRUE(eval_out.active_state == 1U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_graph_update_and_eval(
        graph, 0.5f, RMJ_ANIM_LOD_FULL, true, NULL, 0U, bus_emit_adapter, bus, &eval_out)));
    ASSERT_TRUE(eval_out.root_motion.has_motion);
    ASSERT_TRUE(eval_out.root_motion.delta_pos.x < -0.5f && eval_out.root_motion.delta_pos.z < -0.5f);
    ASSERT_TRUE(rmj_approx_eqf(rmj_anim_graph_get_pose_const(graph)->local_transforms[0].pos.x, 0.0f, 1e-5f));
    ASSERT_TRUE(rmj_approx_eqf(rmj_anim_graph_get_pose_const(graph)->local_transforms[0].pos.z, 0.0f, 1e-5f));

    /* Step 3: Sprint -> enters state 2 at t=0, then advance 0.5s for RM + event + thigh stride */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_graph_set_float(graph, "speed", 5.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_graph_update_and_eval(
        graph, 0.01f, RMJ_ANIM_LOD_FULL, true, NULL, 0U, bus_emit_adapter, bus, &eval_out)));
    ASSERT_TRUE(eval_out.active_state == 2U);
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_graph_update_and_eval(
        graph, 0.5f, RMJ_ANIM_LOD_FULL, true, NULL, 0U, bus_emit_adapter, bus, &eval_out)));
    ASSERT_TRUE(eval_out.active_state == 2U && eval_out.root_motion.has_motion);
    ASSERT_TRUE(rmj_approx_eqf(eval_out.root_motion.delta_pos.z, -2.5f, 1e-3f));
    ASSERT_TRUE(rmj_approx_eqf(rmj_anim_graph_get_pose_const(graph)->local_transforms[0].pos.z, 0.0f, 1e-5f));
    ASSERT_TRUE(rmj_result_is_ok(rmj_root_motion_apply_to_transform(&char_tr, &eval_out.root_motion, true, true)));
    ASSERT_TRUE(rmj_approx_eqf(char_tr.pos.z, -2.5f, 1e-3f));
    ASSERT_TRUE(rmj_event_dispatch_phase(bus, EV_PHASE_SIM) == 1U);
    ASSERT_TRUE(cap.count == 1U && cap.last_tag == 77U && cap.last_inst == 9001ULL &&
                strcmp(cap.last_name, "contact_a") == 0);

    /* Step 4: Enable upper-body layer -> lower leg stride kept, upper_arm rotated toward aim */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_graph_set_layer_weight(graph, 0U, cfg.aim_weight)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_graph_update_and_eval(
        graph, 0.0f, RMJ_ANIM_LOD_FULL, true, NULL, 0U, bus_emit_adapter, bus, &eval_out)));
    ASSERT_TRUE(fabsf(rmj_quat_dot(rmj_anim_graph_get_pose_const(graph)->local_transforms[3].rot, q_aim)) > 0.999f);
    ASSERT_TRUE(rmj_anim_graph_get_pose_const(graph)->local_transforms[5].pos.z < -0.1f); /* lower body kept! */

    /* Step 5: Two-bone IK on spine->upper_arm->hand reaching target */
    rmj_ik_effector_desc ik;
    memset(&ik, 0, sizeof(ik));
    ik.type = RMJ_IK_EFFECTOR_TWO_BONE;
    ik.params.two_bone.root_bone = 2U;
    ik.params.two_bone.mid_bone = 3U;
    ik.params.two_bone.tip_bone = 4U;
    ik.params.two_bone.target_pos = rmj_v3(0.45f, 1.95f, -0.15f);
    ik.params.two_bone.pole_pos = rmj_v3(0.0f, 1.6f, 1.0f);
    ik.params.two_bone.weight = 1.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_graph_set_ik_effectors(graph, &ik, 1U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_graph_update_and_eval(
        graph, 0.0f, RMJ_ANIM_LOD_FULL, true, NULL, 0U, NULL, NULL, &eval_out)));
    rmj_mat4 hm = rmj_anim_graph_get_pose_const(graph)->global_matrices[4];
    rmj_vec3 hand_p = rmj_v3(hm.m[12], hm.m[13], hm.m[14]);
    ASSERT_TRUE(rmj_v3_dist(hand_p, ik.params.two_bone.target_pos) < 1e-3f);

    /* Step 6: Reduced & Minimal LOD paths work cleanly */
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_graph_update_and_eval(
        graph, 0.016f, RMJ_ANIM_LOD_REDUCED, false, NULL, 0U, NULL, NULL, &eval_out)));
    ASSERT_TRUE(eval_out.executed_lod == RMJ_ANIM_LOD_REDUCED);
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_graph_update_and_eval(
        graph, 0.016f, RMJ_ANIM_LOD_MINIMAL, false, NULL, 0U, NULL, NULL, &eval_out)));
    ASSERT_TRUE(eval_out.executed_lod == RMJ_ANIM_LOD_MINIMAL);

    /* Step 7: Ragdoll transition, fall, settle, and smooth ground-snapped recovery! */
    rmj_physics_world_desc pwd = RMJ_DESC_INIT(rmj_physics_world_desc);
    rmj_physics_world* pw = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_create(&pwd, &pw)));
    rmj_phys_body_desc gd_b = RMJ_DESC_INIT(rmj_phys_body_desc);
    gd_b.type = RMJ_PHYS_BODY_STATIC; gd_b.shape.type = RMJ_PHYS_SHAPE_PLANE;
    gd_b.shape.leaf.data.plane.normal = rmj_v3(0, 1, 0);
    gd_b.layer = LAYER_GROUND; gd_b.mask = RMJ_PHYS_LAYER_ALL;
    rmj_phys_body_h ground = RMJ_PHYS_BODY_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(pw, &gd_b, &ground)));

    rmj_phys_body_desc b_hip = RMJ_DESC_INIT(rmj_phys_body_desc);
    b_hip.type = RMJ_PHYS_BODY_KINEMATIC; b_hip.shape.type = RMJ_PHYS_SHAPE_BOX;
    b_hip.shape.leaf.data.box.half_extents = rmj_v3(0.2f, 0.2f, 0.15f);
    b_hip.mass = 15.0f; b_hip.layer = LAYER_RAGDOLL; b_hip.mask = LAYER_GROUND;
    rmj_phys_body_h hip_b = RMJ_PHYS_BODY_INVALID, spn_b = RMJ_PHYS_BODY_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(pw, &b_hip, &hip_b)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_body_create(pw, &b_hip, &spn_b)));

    rmj_phys_joint_desc jd = RMJ_DESC_INIT(rmj_phys_joint_desc);
    jd.type = RMJ_PHYS_JOINT_CONE_TWIST; jd.body_a = hip_b; jd.body_b = spn_b;
    jd.local_anchor_a = rmj_v3(0, 0.25f, 0); jd.local_anchor_b = rmj_v3(0, -0.25f, 0);
    jd.enable_limits = true; jd.swing_limit_rad = 0.7f; jd.twist_limit_rad = 0.4f;
    rmj_phys_joint_h jh = RMJ_PHYS_JOINT_INVALID;
    ASSERT_TRUE(rmj_result_is_ok(rmj_physics_joint_create(pw, &jd, &jh)));

    rmj_ragdoll_bone_binding rbinds[2];
    memset(rbinds, 0, sizeof(rbinds));
    rbinds[0].bone_index = 1U; rbinds[0].body = hip_b; rbinds[0].body_offset = rmj_transform_id(); rbinds[0].weight = 1.0f; rbinds[0].is_root_body = true;
    rbinds[1].bone_index = 2U; rbinds[1].body = spn_b; rbinds[1].body_offset = rmj_transform_id(); rbinds[1].weight = 1.0f;
    rmj_ragdoll_desc rdd = RMJ_DESC_INIT(rmj_ragdoll_desc);
    rdd.skel_reg = sreg; rdd.skeleton = skel; rdd.phys_world = pw;
    rdd.bindings = rbinds; rdd.binding_count = 2U;
    rmj_ragdoll* rd = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_create(&rdd, &rd)));

    rmj_anim_pose* gp = rmj_anim_graph_get_pose(graph);
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_sync_to_physics(rd, &char_tr, gp, 1.0f / 60.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_trigger_ragdoll(rd, &char_tr, gp, 0.0f, 1.0f)));
    for (int s = 0; s < 90; ++s) ASSERT_TRUE(rmj_result_is_ok(rmj_physics_step(pw, 1.0f / 60.0f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_sync_from_physics(rd, 1.0f / 60.0f, &char_tr, true, gp)));
    ASSERT_TRUE(char_tr.pos.y < 0.7f);

    rmj_ragdoll_recover_desc rcfg; memset(&rcfg, 0, sizeof(rcfg));
    rcfg.blend_duration = 0.2f; rcfg.align_root_to_phys = true;
    rcfg.raycast_ground = true; rcfg.ground_layer_mask = LAYER_GROUND;
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_recover(rd, &rcfg, &char_tr, gp)));
    ASSERT_TRUE(rmj_approx_eqf(char_tr.pos.y, 0.0f, 1e-3f));
    ASSERT_TRUE(rmj_result_is_ok(rmj_ragdoll_sync_from_physics(rd, 0.25f, &char_tr, false, gp)));
    ASSERT_TRUE(rmj_ragdoll_get_mode(rd) == RMJ_RAGDOLL_ANIMATED);

    rmj_ragdoll_destroy(rd);
    (void)jh; (void)ground;
    rmj_physics_destroy(pw);
    rmj_anim_graph_destroy(graph);
    rmj_anim_event_track_destroy(&sprint_events);
    (void)rmj_event_unsubscribe(bus, sub);
    rmj_event_bus_destroy(bus);
    rmj_anim_sm_registry_destroy(smreg);
    rmj_blend_space_registry_destroy(bsreg);
    rmj_anim_clip_registry_destroy(creg);
    rmj_skeleton_registry_destroy(sreg);
    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_log_init()));
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));
    ASSERT_TRUE(test_events_unit_and_bus() == 0);
    printf("[PASS] animation events (forward, loop seam, reverse, storm cap)\n");
    ASSERT_TRUE(test_full_glb_character_exit_gate() == 0);
    printf("[PASS] T2.3 integrated GLB exit gate (import -> SM -> 2D BS -> layers -> IK -> RM -> event bus -> ragdoll/recover -> LOD -> CRC-32 config reload)\n");

    rmj_u64 val_errs = rmj_memory_validation_errors();
    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    if (val_errs != 0ULL || leaks != 0ULL) {
        fprintf(stderr, "animation_exit_demo.unit FAILED: val_errs=%llu leaks=%llu\n",
                (unsigned long long)val_errs, (unsigned long long)leaks);
        return 1;
    }
    printf("animation_exit_demo.unit PASSED (0 leaks)\n");
    return 0;
}
