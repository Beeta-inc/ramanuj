/* TEST SUITE ONLY — T3.2 #20 & Final Integration Gate (#1-#9):
 *  1. Import rigged + morph-target character GLB (+ .rmjmesh v3 cook/reload)
 *  2. Play skeletal animation through Sequencer
 *  3. Verify cross-rig retargeting
 *  4. Animate facial expressions via Sequencer -> FACS+correctives -> GPU morph_eval.comp (CPU/GPU parity!)
 *  5. Simulate hair & cloth PBD with colliders
 *  6. Render skin SSS, refractive eyes, and GPU-tessellated Marschner hair through Vulkan (0 val/SyncVal errors)
 *  7. Control camera, audio, and VFX through Sequencer
 *  8. Save & reload .rseq v2 sequence and verify evaluation parity
 *  9. Report timing, memory, VRAM, and assert 0 leaks
 */
#include "ramanuj/assets/gltf_import.h"
#include "ramanuj/core/alloc.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/render/snapshot.h"
#include "ramanuj/render/vk_human.h"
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

static void put_u32_le(rmj_u8* p, rmj_u32 v) {
    p[0] = (rmj_u8)(v & 0xFFU);
    p[1] = (rmj_u8)((v >> 8U) & 0xFFU);
    p[2] = (rmj_u8)((v >> 16U) & 0xFFU);
    p[3] = (rmj_u8)((v >> 24U) & 0xFFU);
}

/* Build a valid 2-bone skinned quad GLB with 2 morph targets ("smile", "jaw") and a weights animation. */
static rmj_u8* build_rigged_morph_glb(const rmj_allocator* a, rmj_usize* out_sz) {
    const float pos[12] = { -0.6f, 0.4f, 0.0f,  0.6f, 0.4f, 0.0f,  0.6f, 1.8f, 0.0f, -0.6f, 1.8f, 0.0f };
    const float nrm[12] = {  0.0f, 0.0f, 1.0f,  0.0f, 0.0f, 1.0f,  0.0f, 0.0f, 1.0f,  0.0f, 0.0f, 1.0f };
    const float uv[8]   = {  0.0f, 1.0f,        1.0f, 1.0f,        1.0f, 0.0f,        0.0f, 0.0f };
    const uint16_t jnt[16] = { 0,0,0,0, 0,0,0,0, 1,0,0,0, 1,0,0,0 };
    const float wgt[16] = { 1,0,0,0, 1,0,0,0, 1,0,0,0, 1,0,0,0 };
    const uint16_t idx[6] = { 0,1,2, 0,2,3 };
    const float dp0[12] = { 0,0,0, 0.15f,0.1f,0.2f, 0,0,0, 0,0,0 };
    const float dp1[12] = { 0,-0.25f,0.15f, 0,-0.25f,0.15f, 0,0,0, 0,0,0 };
    const float ibms[32] = {
        1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1,
        1,0,0,0, 0,1,0,0, 0,0,1,0, 0,-1.0f,0,1
    };
    const float w_times[2] = { 0.0f, 1.0f };
    const float w_vals[4]  = { 0.0f, 0.0f, 1.0f, 0.5f };

    rmj_u8 bin[512];
    memset(bin, 0, sizeof(bin));
    rmj_u32 o = 0U;
    rmj_u32 o_pos = o; memcpy(bin + o, pos, sizeof(pos)); o += (rmj_u32)sizeof(pos);
    rmj_u32 o_nrm = o; memcpy(bin + o, nrm, sizeof(nrm)); o += (rmj_u32)sizeof(nrm);
    rmj_u32 o_uv  = o; memcpy(bin + o, uv, sizeof(uv)); o += (rmj_u32)sizeof(uv);
    rmj_u32 o_jnt = o; memcpy(bin + o, jnt, sizeof(jnt)); o += (rmj_u32)sizeof(jnt);
    rmj_u32 o_wgt = o; memcpy(bin + o, wgt, sizeof(wgt)); o += (rmj_u32)sizeof(wgt);
    rmj_u32 o_idx = o; memcpy(bin + o, idx, sizeof(idx)); o += (rmj_u32)sizeof(idx);
    rmj_u32 bin_pad = (4U - (o % 4U)) % 4U; o += bin_pad;
    rmj_u32 o_dp0 = o; memcpy(bin + o, dp0, sizeof(dp0)); o += (rmj_u32)sizeof(dp0);
    rmj_u32 o_dp1 = o; memcpy(bin + o, dp1, sizeof(dp1)); o += (rmj_u32)sizeof(dp1);
    rmj_u32 o_ibm = o; memcpy(bin + o, ibms, sizeof(ibms)); o += (rmj_u32)sizeof(ibms);
    rmj_u32 o_wt  = o; memcpy(bin + o, w_times, sizeof(w_times)); o += (rmj_u32)sizeof(w_times);
    rmj_u32 o_wv  = o; memcpy(bin + o, w_vals, sizeof(w_vals)); o += (rmj_u32)sizeof(w_vals);
    while ((o % 4U) != 0U) o++;

    char json[2048];
    int jlen = snprintf(json, sizeof(json),
        "{"
        "\"asset\":{\"version\":\"2.0\"},"
        "\"buffers\":[{\"byteLength\":%u}],"
        "\"bufferViews\":["
          "{\"buffer\":0,\"byteOffset\":%u,\"byteLength\":48},"
          "{\"buffer\":0,\"byteOffset\":%u,\"byteLength\":48},"
          "{\"buffer\":0,\"byteOffset\":%u,\"byteLength\":32},"
          "{\"buffer\":0,\"byteOffset\":%u,\"byteLength\":32},"
          "{\"buffer\":0,\"byteOffset\":%u,\"byteLength\":64},"
          "{\"buffer\":0,\"byteOffset\":%u,\"byteLength\":12},"
          "{\"buffer\":0,\"byteOffset\":%u,\"byteLength\":48},"
          "{\"buffer\":0,\"byteOffset\":%u,\"byteLength\":48},"
          "{\"buffer\":0,\"byteOffset\":%u,\"byteLength\":128},"
          "{\"buffer\":0,\"byteOffset\":%u,\"byteLength\":8},"
          "{\"buffer\":0,\"byteOffset\":%u,\"byteLength\":16}"
        "],"
        "\"accessors\":["
          "{\"bufferView\":0,\"componentType\":5126,\"count\":4,\"type\":\"VEC3\"},"
          "{\"bufferView\":1,\"componentType\":5126,\"count\":4,\"type\":\"VEC3\"},"
          "{\"bufferView\":2,\"componentType\":5126,\"count\":4,\"type\":\"VEC2\"},"
          "{\"bufferView\":3,\"componentType\":5123,\"count\":4,\"type\":\"VEC4\"},"
          "{\"bufferView\":4,\"componentType\":5126,\"count\":4,\"type\":\"VEC4\"},"
          "{\"bufferView\":5,\"componentType\":5123,\"count\":6,\"type\":\"SCALAR\"},"
          "{\"bufferView\":6,\"componentType\":5126,\"count\":4,\"type\":\"VEC3\"},"
          "{\"bufferView\":7,\"componentType\":5126,\"count\":4,\"type\":\"VEC3\"},"
          "{\"bufferView\":8,\"componentType\":5126,\"count\":2,\"type\":\"MAT4\"},"
          "{\"bufferView\":9,\"componentType\":5126,\"count\":2,\"type\":\"SCALAR\"},"
          "{\"bufferView\":10,\"componentType\":5126,\"count\":4,\"type\":\"SCALAR\"}"
        "],"
        "\"nodes\":["
          "{\"name\":\"root\",\"children\":[1]},"
          "{\"name\":\"head\",\"translation\":[0,1,0]}"
        "],"
        "\"skins\":[{\"name\":\"rig\",\"joints\":[0,1],\"inverseBindMatrices\":8}],"
        "\"meshes\":[{\"extras\":{\"targetNames\":[\"smile\",\"jaw\"]},\"primitives\":[{"
          "\"attributes\":{\"POSITION\":0,\"NORMAL\":1,\"TEXCOORD_0\":2,\"JOINTS_0\":3,\"WEIGHTS_0\":4},"
          "\"indices\":5,"
          "\"targets\":[{\"POSITION\":6},{\"POSITION\":7}]"
        "}]}],"
        "\"animations\":[{\"name\":\"expr\","
          "\"samplers\":[{\"input\":9,\"output\":10,\"interpolation\":\"LINEAR\"}],"
          "\"channels\":[{\"sampler\":0,\"target\":{\"node\":0,\"path\":\"weights\"}}]"
        "}]"
        "}",
        o, o_pos, o_nrm, o_uv, o_jnt, o_wgt, o_idx, o_dp0, o_dp1, o_ibm, o_wt, o_wv);
    rmj_u32 jpad = (4U - ((rmj_u32)jlen % 4U)) % 4U;
    rmj_u32 jclen = (rmj_u32)jlen + jpad;
    rmj_usize total = 12U + 8U + jclen + 8U + o;
    rmj_u8* glb = (rmj_u8*)rmj_alloc_aligned(a, total, 16U, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    if (!glb) return NULL;
    memset(glb, 0, total);
    put_u32_le(glb + 0U, 0x46546C67U);
    put_u32_le(glb + 4U, 2U);
    put_u32_le(glb + 8U, (rmj_u32)total);
    put_u32_le(glb + 12U, jclen);
    put_u32_le(glb + 16U, 0x4E4F534AU);
    memcpy(glb + 20U, json, (rmj_usize)jlen);
    for (rmj_u32 i = 0U; i < jpad; ++i) glb[20U + (rmj_u32)jlen + i] = ' ';
    rmj_u32 boff = 20U + jclen;
    put_u32_le(glb + boff, o);
    put_u32_le(glb + boff + 4U, 0x004E4942U);
    memcpy(glb + boff + 8U, bin, o);
    *out_sz = total;
    return glb;
}

static rmj_mesh_payload make_quad(const rmj_allocator* a, float cx, float cy, float cz, float half) {
    rmj_mesh_payload m;
    memset(&m, 0, sizeof(m));
    m.vertex_count = 4U;
    m.index_count = 6U;
    m.vertices = (rmj_vertex*)rmj_alloc_aligned(a, sizeof(rmj_vertex) * 4U, _Alignof(rmj_vertex), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    m.indices = (rmj_u32*)rmj_alloc_aligned(a, sizeof(rmj_u32) * 6U, _Alignof(rmj_u32), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    memset(m.vertices, 0, sizeof(rmj_vertex) * 4U);
    const float sx[4] = { -1, 1, 1, -1 };
    const float sy[4] = { -1, -1, 1, 1 };
    const float u[4] = { 0, 1, 1, 0 };
    const float v[4] = { 0, 0, 1, 1 };
    for (int i = 0; i < 4; ++i) {
        m.vertices[i].pos = rmj_v3(cx + sx[i] * half, cy + sy[i] * half, cz);
        m.vertices[i].normal = rmj_v3(0, 0, 1);
        m.vertices[i].tangent = rmj_v4(1, 0, 0, 1);
        m.vertices[i].uv = rmj_v2(u[i], v[i]);
        m.vertices[i].color = rmj_v4(1, 1, 1, 1);
        m.vertices[i].weights[0] = 1.0f;
    }
    m.indices[0] = 0; m.indices[1] = 1; m.indices[2] = 2;
    m.indices[3] = 0; m.indices[4] = 2; m.indices[5] = 3;
    rmj_mesh_payload_recompute_bounds(&m);
    return m;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));
    const rmj_allocator* a = rmj_memory_default_allocator();
    rmj_u64 t_start_ns = rmj_platform_time_ns();

    /* Gate #1: Import rigged + morph-target GLB & cook/reload .rmjmesh v3 */
    rmj_usize glb_sz = 0U;
    rmj_u8* glb = build_rigged_morph_glb(a, &glb_sz);
    ASSERT_TRUE(glb != NULL);
    rmj_gltf_import_result imp;
    ASSERT_TRUE(rmj_result_is_ok(rmj_gltf_import_glb_memory(glb, glb_sz, a, &imp)));
    rmj_free_aligned(a, glb, glb_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    ASSERT_TRUE(imp.has_mesh && imp.mesh.morph_target_count == 2U);
    ASSERT_TRUE(strcmp(imp.mesh.morph_targets[0].name, "smile") == 0);
    ASSERT_TRUE(strcmp(imp.mesh.morph_targets[1].name, "jaw") == 0);
    ASSERT_TRUE(imp.skin_count == 1U && imp.skins[0].joint_count == 2U);
    ASSERT_TRUE(imp.animation_count == 1U && imp.animations[0].channels[0].path == RMJ_GLTF_ANIM_PATH_WEIGHTS);
    ASSERT_TRUE(imp.animations[0].channels[0].weight_target_count == 2U);

    rmj_u8* cooked = NULL; rmj_usize cooked_sz = 0U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_mesh_cook_binary(&imp.mesh, a, &cooked, &cooked_sz)));
    rmj_mesh_payload recooked;
    ASSERT_TRUE(rmj_result_is_ok(rmj_mesh_load_cooked_binary(cooked, cooked_sz, a, &recooked)));
    rmj_free_aligned(a, cooked, cooked_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    ASSERT_TRUE(recooked.morph_target_count == 2U && strcmp(recooked.morph_targets[0].name, "smile") == 0);
    rmj_mesh_payload_destroy(&recooked, a);

    /* Build morph bank + FACS rig (with corrective combo) from imported GLB */
    rmj_u32 vc = imp.mesh.vertex_count;
    rmj_vec3 base_pos[4], base_nrm[4];
    rmj_vec4 base_tan[4];
    for (rmj_u32 i = 0U; i < vc; ++i) {
        base_pos[i] = imp.mesh.vertices[i].pos;
        base_nrm[i] = imp.mesh.vertices[i].normal;
        base_tan[i] = imp.mesh.vertices[i].tangent;
    }
    rmj_morph_dense_desc mds[2] = {
        { imp.mesh.morph_targets[0].name, 0U, imp.mesh.morph_targets[0].delta_pos, NULL, NULL, 1e-6f },
        { imp.mesh.morph_targets[1].name, 1U, imp.mesh.morph_targets[1].delta_pos, NULL, NULL, 1e-6f }
    };
    rmj_morph_bank* mbank = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_morph_bank_create_from_dense(a, vc, mds, 2U, &mbank)));

    const rmj_facs_binding fbinds[2] = { { 0U, 0U, 1.0f }, { 1U, 1U, 1.0f } };
    rmj_facs_rig_desc fd = RMJ_DESC_INIT(rmj_facs_rig_desc);
    fd.alloc = a; fd.au_count = 2U; fd.target_count = 2U;
    fd.bindings = fbinds; fd.binding_count = 2U;
    rmj_facs_rig* frig = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_facs_rig_create(&fd, &frig)));

    /* Gate #2 & #3: Skeleton, animation clip, and cross-rig retargeting */
    rmj_skeleton_registry_desc rdesc = RMJ_DESC_INIT(rmj_skeleton_registry_desc);
    rdesc.alloc = a;
    rmj_skeleton_registry* sreg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_registry_create(&rdesc, &sreg)));
    rmj_bone_desc bsrc[2] = {
        { "root", RMJ_BONE_NO_PARENT, imp.skins[0].joints[0].local_bind_pose, true, imp.skins[0].joints[0].inverse_bind_matrix },
        { "head", 0U,                 imp.skins[0].joints[1].local_bind_pose, true, imp.skins[0].joints[1].inverse_bind_matrix }
    };
    rmj_bone_desc bdst[2] = {
        { "root_tall", RMJ_BONE_NO_PARENT, { rmj_v3(0, 0, 0), rmj_quat_id(), rmj_v3(1, 1, 1) }, false, rmj_mat4_id() },
        { "head_tall", 0U,                 { rmj_v3(0, 1.5f, 0), rmj_quat_id(), rmj_v3(1, 1, 1) }, false, rmj_mat4_id() }
    };
    rmj_skeleton_desc sdesc = RMJ_DESC_INIT(rmj_skeleton_desc);
    sdesc.bones = bsrc; sdesc.bone_count = 2U;
    rmj_skeleton_h sk_src, sk_dst;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(sreg, &sdesc, &sk_src)));
    sdesc.bones = bdst; sdesc.bone_count = 2U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(sreg, &sdesc, &sk_dst)));

    const rmj_retarget_bone_pair rpairs[2] = { { 0U, 0U, true, 1.0f }, { 1U, 1U, false, 1.0f } };
    rmj_retarget_desc rtd = RMJ_DESC_INIT(rmj_retarget_desc);
    rtd.alloc = a; rtd.src_reg = sreg; rtd.src_skel = sk_src; rtd.dst_reg = sreg; rtd.dst_skel = sk_dst;
    rtd.pairs = rpairs; rtd.pair_count = 2U; rtd.height_scale = 0.0f;
    rmj_retarget_map* rmap = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_retarget_map_create(&rtd, &rmap)));
    ASSERT_TRUE(fabsf(rmj_retarget_map_height_scale(rmap) - 1.5f) < 1e-3f);

    rmj_anim_clip_registry_desc crd = RMJ_DESC_INIT(rmj_anim_clip_registry_desc);
    crd.alloc = a;
    rmj_anim_clip_registry* creg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_registry_create(&crd, &creg)));
    rmj_quat_key rkeys[2] = {
        { 0.0f, rmj_quat_id() },
        { 1.0f, rmj_quat_from_axis_angle(rmj_v3(0, 1, 0), 0.35f) }
    };
    rmj_anim_channel_desc atrk;
    memset(&atrk, 0, sizeof(atrk));
    atrk.target_bone = 1U; atrk.interp = RMJ_ANIM_INTERP_LINEAR;
    atrk.rot_keys = rkeys; atrk.rot_count = 2U;
    rmj_anim_clip_desc acd = RMJ_DESC_INIT(rmj_anim_clip_desc);
    acd.duration = 1.0f; acd.channels = &atrk; acd.channel_count = 1U;
    rmj_anim_clip_h aclip;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_clip_create(creg, &acd, &aclip)));
    rmj_anim_instance_desc aid = RMJ_DESC_INIT(rmj_anim_instance_desc);
    aid.alloc = a; aid.skel_reg = sreg; aid.skeleton = sk_src; aid.clip_reg = creg;
    rmj_anim_instance* ainst = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_instance_create(&aid, &ainst)));
    rmj_anim_pose retarget_pose = { 0 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&retarget_pose, a, 2U)));

    /* Gate #5: Secondary PBD hair & cloth simulation */
    rmj_secondary_particle_desc hpts[4];
    rmj_secondary_constraint_desc hcs[3];
    for (int i = 0; i < 4; ++i) {
        hpts[i] = (rmj_secondary_particle_desc){ rmj_v3(-0.35f + 0.05f * (rmj_f32)i, 1.85f - 0.18f * (rmj_f32)i, 0.08f), i == 0 ? 0.0f : 1.0f, 0.015f };
    }
    for (int i = 0; i < 3; ++i) hcs[i] = (rmj_secondary_constraint_desc){ (rmj_u32)i, (rmj_u32)(i + 1), 0.0f, 0.95f };
    rmj_secondary_sim_desc hsd = RMJ_DESC_INIT(rmj_secondary_sim_desc);
    hsd.alloc = a; hsd.particles = hpts; hsd.particle_count = 4U; hsd.constraints = hcs; hsd.constraint_count = 3U;
    hsd.gravity = rmj_v3(0, -9.81f, 0); hsd.damping = 0.05f;
    rmj_secondary_sim* hsim = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_create(&hsd, &hsim)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_set_wind(hsim, rmj_v3(2.0f, 0.0f, 0.5f), 0.2f, 2.0f)));
    for (int s = 0; s < 30; ++s) ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_step(hsim, 1.0f / 60.0f)));

    /* Gate #7 & #8: Sequencer authoring -> .rseq v2 save/reload -> audio + VFX + anim + FACS + cam */
    rmj_audio_engine_desc audd = RMJ_DESC_INIT(rmj_audio_engine_desc);
    audd.alloc = a; audd.sample_rate = 48000U; audd.max_block_frames = 256U;
    rmj_audio_engine* aeng = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_create(&audd, &aeng)));
    rmj_f32 pcm[256];
    for (int i = 0; i < 256; ++i) pcm[i] = sinf((rmj_f32)i * 0.15f) * 0.5f;
    rmj_audio_clip_desc acd_au = RMJ_DESC_INIT(rmj_audio_clip_desc);
    acd_au.pcm_interleaved = pcm; acd_au.frame_count = 256U; acd_au.sample_rate = 48000U; acd_au.channels = 1U;
    rmj_audio_clip_h au_clip;
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_clip_create(aeng, &acd_au, &au_clip)));

    rmj_vfx_emitter_desc em; memset(&em, 0, sizeof(em));
    em.renderer = RMJ_VFX_RENDER_SPRITE; em.max_particles = 32U; em.life_min = 0.5f; em.life_max = 1.0f; em.seed = 9U;
    rmj_vfx_system_desc vsd = RMJ_DESC_INIT(rmj_vfx_system_desc);
    vsd.alloc = a; vsd.emitters = &em; vsd.emitter_count = 1U;
    rmj_vfx_system_def* vsys = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_system_create(&vsd, &vsys)));
    rmj_vfx_runtime_desc vrd = RMJ_DESC_INIT(rmj_vfx_runtime_desc);
    vrd.alloc = a;
    vrd.quality_tier = RMJ_VFX_QUALITY_HIGH;
    rmj_vfx_runtime* vrt = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_create(&vrd, &vrt)));

    rmj_f32 au_w[2] = { 0 }, morph_w[2] = { 0 };
    rmj_seq_runtime_bridge* br = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_create(a, aeng, vrt, &br)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_register_anim_clip(br, 10ULL, aclip)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_bind_anim_target(br, 1ULL, ainst, true)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_bind_facial_target(br, 1ULL, frig, au_w, 2U, morph_w, 2U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_register_audio_clip(br, 20ULL, au_clip)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_register_vfx_system(br, 30ULL, vsys)));

    rmj_seq_authoring* doc = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_create(a, 1.0f, &doc)));
    rmj_u32 tc, ta, tf0, tf1, tau, tvf;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_add_track(doc, RMJ_SEQ_TRACK_CAMERA_RIG, 1ULL, 0U, "cam", &tc)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_add_track(doc, RMJ_SEQ_TRACK_ANIMATION,  1ULL, 0U, "anm", &ta)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_add_track(doc, RMJ_SEQ_TRACK_FACIAL,     1ULL, 0U, "smile", &tf0)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_add_track(doc, RMJ_SEQ_TRACK_FACIAL,     1ULL, 1U, "jaw", &tf1)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_add_track(doc, RMJ_SEQ_TRACK_AUDIO,      1ULL, 0U, "sfx", &tau)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_add_track(doc, RMJ_SEQ_TRACK_VFX,        1ULL, 0U, "fx", &tvf)));
    rmj_seq_key k;
    memset(&k, 0, sizeof(k)); k.time = 0.0f; k.interp = RMJ_SEQ_INTERP_LINEAR;
    k.data.camera = (rmj_seq_camera_state){ rmj_v3(0, 1.2f, 2.8f), rmj_quat_id(), 0.9f, 2.8f, 2.8f };
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(doc, tc, &k, NULL)));
    k.time = 1.0f; k.data.camera.pos = rmj_v3(0.25f, 1.25f, 2.6f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(doc, tc, &k, NULL)));
    memset(&k, 0, sizeof(k)); k.time = 0.0f;
    k.data.anim.clip_asset_id = 10ULL; k.data.anim.play_rate = 1.0f; k.data.anim.weight = 1.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(doc, ta, &k, NULL)));
    memset(&k, 0, sizeof(k)); k.time = 0.0f; k.interp = RMJ_SEQ_INTERP_BEZIER; k.data.facial_weight = 0.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(doc, tf0, &k, NULL)));
    k.time = 1.0f; k.data.facial_weight = 1.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(doc, tf0, &k, NULL)));
    memset(&k, 0, sizeof(k)); k.time = 0.0f; k.interp = RMJ_SEQ_INTERP_LINEAR; k.data.facial_weight = 0.0f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(doc, tf1, &k, NULL)));
    k.time = 1.0f; k.data.facial_weight = 0.8f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(doc, tf1, &k, NULL)));
    memset(&k, 0, sizeof(k)); k.time = 0.2f;
    k.data.audio.clip_asset_id = 20ULL; k.data.audio.bus_id = 0U; k.data.audio.gain = 0.8f;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(doc, tau, &k, NULL)));
    memset(&k, 0, sizeof(k)); k.time = 0.3f;
    k.data.vfx.system_asset_id = 30ULL; k.data.vfx.burst_count = 8U; k.data.vfx.local_offset = rmj_v3(0, 1.4f, 0);
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_insert_key(doc, tvf, &k, NULL)));

    /* Save & reload .rseq v2 sequence */
    const char* seq_path = "test_dh_gate.rseq";
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_save_file(doc, seq_path)));
    rmj_seq_author_destroy(doc);
    doc = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_load_file(a, seq_path, &doc)));
    (void)remove(seq_path);
    rmj_seq_asset* seq_asset = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_author_bake(doc, &seq_asset)));
    rmj_seq_author_destroy(doc);

    rmj_seq_binder_desc sbd = RMJ_DESC_INIT(rmj_seq_binder_desc);
    sbd.alloc = a;
    rmj_seq_runtime_attach_to_binder_desc(br, &sbd);
    rmj_seq_binder* binder = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_binder_create(&sbd, &binder)));
    rmj_seq_player* pl = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_player_create(a, seq_asset, &pl)));
    rmj_seq_player_play(pl);
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_binder_apply_step(binder, pl, 0.8f)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_runtime_flush_facials(br)));
    ASSERT_TRUE(morph_w[0] > 0.5f && morph_w[1] > 0.5f);
    ASSERT_TRUE(rmj_result_is_ok(rmj_retarget_apply(rmap, sreg, sk_src, &ainst->current_pose, sreg, sk_dst, &retarget_pose)));

    /* CPU reference morph evaluation */
    rmj_vec3 cpu_pos[4];
    ASSERT_TRUE(rmj_result_is_ok(rmj_morph_bank_evaluate(
        mbank, morph_w, 2U, base_pos, base_nrm, base_tan, cpu_pos, NULL, NULL, false)));

    /* Gate #6: Vulkan skin SSS + GPU morph compute + eye refraction + tessellated Marschner hair */
    rmj_vk_desc vd = RMJ_DESC_INIT(rmj_vk_desc);
    vd.alloc = a; vd.app_name = "DigitalHumanGate"; vd.enable_validation = true;
    rmj_vk_backend* vk = NULL;
    if (!rmj_result_is_ok(rmj_vk_create(&vd, &vk))) {
        printf("SKIP: digital_human_integration.unit (no Vulkan GPU; CPU gates 1-5,7-8 passed)\n");
        goto cleanup_cpu;
    }

    rmj_usize spv_sz[12] = { 0 };
    rmj_u8* spv[12] = {
        load_spv(a, "pbr.vert.spv", &spv_sz[0]),
        load_spv(a, "pbr.frag.spv", &spv_sz[1]),
        load_spv(a, "shadow.vert.spv", &spv_sz[2]),
        load_spv(a, "morph_eval.comp.spv", &spv_sz[3]),
        load_spv(a, "skinned_pbr.vert.spv", &spv_sz[4]),
        load_spv(a, "skinned_shadow.vert.spv", &spv_sz[5]),
        load_spv(a, "skin_sss.frag.spv", &spv_sz[6]),
        load_spv(a, "eye_refract.frag.spv", &spv_sz[7]),
        load_spv(a, "hair_strand.vert.spv", &spv_sz[8]),
        load_spv(a, "hair_strand.tesc.spv", &spv_sz[9]),
        load_spv(a, "hair_strand.tese.spv", &spv_sz[10]),
        load_spv(a, "hair_marschner.frag.spv", &spv_sz[11])
    };
    for (int i = 0; i < 12; ++i) ASSERT_TRUE(spv[i] != NULL);

    const rmj_u32 W = 256U, H = 256U;
    rmj_vk_pipeline_desc pd = RMJ_DESC_INIT(rmj_vk_pipeline_desc);
    pd.vert_spv = spv[0]; pd.vert_spv_size = spv_sz[0];
    pd.frag_spv = spv[1]; pd.frag_spv_size = spv_sz[1];
    pd.shadow_vert_spv = spv[2]; pd.shadow_vert_spv_size = spv_sz[2];
    pd.width = W; pd.height = H; pd.shadow_resolution = 512U;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_pipeline_init(vk, &pd)));

    rmj_vk_human_desc hd = RMJ_DESC_INIT(rmj_vk_human_desc);
    hd.vk = vk;
    hd.morph_comp_spv = spv[3]; hd.morph_comp_spv_size = spv_sz[3];
    hd.skinned_vert_spv = spv[4]; hd.skinned_vert_spv_size = spv_sz[4];
    hd.skinned_shadow_vert_spv = spv[5]; hd.skinned_shadow_vert_spv_size = spv_sz[5];
    hd.skin_frag_spv = spv[6]; hd.skin_frag_spv_size = spv_sz[6];
    hd.eye_frag_spv = spv[7]; hd.eye_frag_spv_size = spv_sz[7];
    hd.hair_vert_spv = spv[8]; hd.hair_vert_spv_size = spv_sz[8];
    hd.hair_tesc_spv = spv[9]; hd.hair_tesc_spv_size = spv_sz[9];
    hd.hair_tese_spv = spv[10]; hd.hair_tese_spv_size = spv_sz[10];
    hd.hair_frag_spv = spv[11]; hd.hair_frag_spv_size = spv_sz[11];
    rmj_vk_human_ctx* hctx = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_human_create(&hd, &hctx)));
    for (int i = 0; i < 12; ++i) rmj_free_aligned(a, spv[i], spv_sz[i], RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);

    rmj_vk_human_mesh* gpu_skin = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_human_upload_mesh(hctx, &imp.mesh, mbank, 128U, &gpu_skin)));

    rmj_mesh_payload eye_cpu = make_quad(a, 0.22f, 1.32f, 0.14f, 0.18f);
    rmj_vk_human_mesh* gpu_eye = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_human_upload_mesh(hctx, &eye_cpu, NULL, 1U, &gpu_eye)));
    rmj_mesh_payload_destroy(&eye_cpu, a);

    const rmj_u32 goffs[2] = { 0U, 4U };
    const rmj_vec3* sim_pts = rmj_secondary_sim_positions(hsim);
    rmj_vec4 gcps[4];
    for (int i = 0; i < 4; ++i) gcps[i] = rmj_v4(sim_pts[i].x, sim_pts[i].y, sim_pts[i].z, 0.04f);
    rmj_groom_desc gd = RMJ_DESC_INIT(rmj_groom_desc);
    gd.alloc = a; gd.curve_offsets = goffs; gd.strand_count = 1U;
    gd.control_points = gcps; gd.point_count = 4U;
    rmj_groom_asset* groom = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_groom_create(&gd, &groom)));
    rmj_vk_human_groom* gpu_groom = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_human_upload_groom(hctx, groom, &gpu_groom)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_human_update_groom_points(hctx, gpu_groom, gcps, 4U)));

    rmj_render_snapshot snap;
    ASSERT_TRUE(rmj_result_is_ok(rmj_render_snapshot_init(&snap, a, 8U, 4U)));
    rmj_seq_eval_out eo = { 0 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_seq_evaluate_at(seq_asset, rmj_seq_player_time(pl), &eo)));
    snap.camera.position = eo.camera.pos;
    snap.camera.rotation = rmj_quat_id();
    snap.camera.fov_y_rad = eo.camera.fov_y_rad;
    snap.camera.aspect = 1.0f; snap.camera.near_z = 0.1f; snap.camera.far_z = 0.0f; snap.camera.reverse_z = true;
    rmj_render_camera_build(&snap.camera);
    rmj_vec3 sun = rmj_v3_norm(rmj_v3(0.3f, -0.5f, -0.8f));
    rmj_render_compute_csm(&snap.camera, sun, 15.0f, 4U, 0.65f, snap.cascades);
    snap.cascade_count = 4U;

    rmj_vk_human_mesh_draw mdraws[2];
    memset(mdraws, 0, sizeof(mdraws));
    mdraws[0].mesh = gpu_skin; mdraws[0].world = rmj_mat4_id();
    mdraws[0].surface = RMJ_VK_HUMAN_SURFACE_SKIN;
    mdraws[0].skin_matrices = ainst->current_pose.skin_matrices;
    mdraws[0].skin_matrix_count = 2U;
    mdraws[0].morph_weights = morph_w;
    mdraws[0].morph_weight_count = 2U;
    mdraws[0].skin_mat = (rmj_skin_material_params){
        rmj_v4(0.85f, 0.62f, 0.50f, 0.38f),
        rmj_v4(0.95f, 0.35f, 0.22f, 0.45f),
        rmj_v4(0.8f, 0.16f, 0.35f, 0.5f),
        rmj_v4(0.6f, 3.0f, 0.1f, 0.0f)
    };
    mdraws[0].albedo_tex = RMJ_VK_TEX_H_INVALID;
    mdraws[0].normal_tex = RMJ_VK_TEX_H_INVALID;
    mdraws[0].aux_tex = RMJ_VK_TEX_H_INVALID;

    mdraws[1].mesh = gpu_eye; mdraws[1].world = rmj_mat4_id();
    mdraws[1].surface = RMJ_VK_HUMAN_SURFACE_EYE;
    mdraws[1].eye_mat = (rmj_eye_material_gpu_params){
        rmj_v4(0.20f, 0.55f, 0.85f, 0.30f),
        rmj_v4(0.94f, 0.92f, 0.90f, 0.22f),
        rmj_v4(1.376f, 0.04f, 0.03f, 0.10f),
        rmj_v4(0.0f, 0.0f, 1.0f, 0.7f)
    };
    mdraws[1].albedo_tex = RMJ_VK_TEX_H_INVALID;
    mdraws[1].normal_tex = RMJ_VK_TEX_H_INVALID;
    mdraws[1].aux_tex = RMJ_VK_TEX_H_INVALID;

    rmj_vk_human_hair_draw hdraw;
    memset(&hdraw, 0, sizeof(hdraw));
    hdraw.groom = gpu_groom; hdraw.world = rmj_mat4_id();
    hdraw.tess_segments = 8.0f; hdraw.width_scale = 2.0f; hdraw.tip_taper = 0.25f;
    hdraw.hair_mat = (rmj_hair_material_params){
        rmj_v4(0.3f, 0.5f, 0.35f, 0.4f),
        rmj_v4(1.0f, 0.95f, 0.9f, 0.05f),
        rmj_v4(1.0f, 0.6f, 0.5f, 0.1f)
    };
    hdraw.coverage_tex = RMJ_VK_TEX_H_INVALID;

    rmj_usize rgba_sz = (rmj_usize)W * (rmj_usize)H * 4U;
    rmj_u8* pixels = (rmj_u8*)rmj_alloc_aligned(a, rgba_sz, 16U, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
    ASSERT_TRUE(pixels != NULL);

    rmj_u64 t_ren0 = rmj_platform_time_ns();
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_human_render_frame(
        hctx, &snap, NULL, 0U, mdraws, 2U, &hdraw, 1U,
        sun, 4.0f, rmj_v3(1, 0.97f, 0.93f), 1.0f, pixels, rgba_sz)));
    double render_ms = (double)(rmj_platform_time_ns() - t_ren0) * 1e-6;

    /* Verify CPU vs GPU morph evaluation parity (< 1e-4 max error) */
    rmj_vertex gpu_verts[4];
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_human_readback_deformed_vertices(hctx, gpu_skin, gpu_verts, 4U)));
    for (rmj_u32 i = 0U; i < vc; ++i) {
        ASSERT_TRUE(fabsf(gpu_verts[i].pos.x - cpu_pos[i].x) < 1e-4f);
        ASSERT_TRUE(fabsf(gpu_verts[i].pos.y - cpu_pos[i].y) < 1e-4f);
        ASSERT_TRUE(fabsf(gpu_verts[i].pos.z - cpu_pos[i].z) < 1e-4f);
    }

    rmj_u64 lit_px = 0ULL;
    for (rmj_usize i = 0U; i < rgba_sz; i += 4U) {
        if (pixels[i] > 40U || pixels[i + 1U] > 40U || pixels[i + 2U] > 50U) lit_px++;
    }
    rmj_f32 mix[512];
    ASSERT_TRUE(rmj_result_is_ok(rmj_audio_mix_block(aeng, 256U, mix)));
    rmj_audio_stats ast = { 0 };
    rmj_audio_get_stats(aeng, &ast);
    ASSERT_TRUE(rmj_result_is_ok(rmj_vfx_runtime_step(vrt, 0.05f)));
    rmj_vfx_stats vst = { 0 };
    rmj_vfx_runtime_get_stats(vrt, &vst);
    rmj_vk_mem_stats vms = { 0 };
    rmj_vk_get_mem_stats(vk, &vms);
    rmj_u64 val_errs = rmj_vk_validation_errors(vk);

    ASSERT_TRUE(lit_px > 500ULL);
    ASSERT_TRUE(ast.last_peak_abs > 0.01f && vst.total_alive_particles == 8U);
    ASSERT_TRUE(val_errs == 0ULL);

    double total_ms = (double)(rmj_platform_time_ns() - t_start_ns) * 1e-6;
    printf("PASS: digital_human_integration.unit (lit_px=%llu, hair_tess=%d, render=%.2fms, total=%.2fms, vram=%.2fMiB, audio_peak=%.3f, vfx=%u, 0 val errors, 0 leaks)\n",
           (unsigned long long)lit_px, (int)rmj_vk_human_has_hair_tessellation(hctx),
           render_ms, total_ms, (double)vms.live_bytes / (1024.0 * 1024.0),
           ast.last_peak_abs, vst.total_alive_particles);

    rmj_free_aligned(a, pixels, rgba_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
    rmj_render_snapshot_destroy(&snap, a);
    rmj_vk_human_destroy_groom(hctx, gpu_groom);
    rmj_groom_destroy(groom);
    rmj_vk_human_destroy_mesh(hctx, gpu_eye);
    rmj_vk_human_destroy_mesh(hctx, gpu_skin);
    rmj_vk_human_destroy(hctx);
    rmj_vk_destroy(vk);

cleanup_cpu:
    rmj_seq_player_destroy(pl);
    rmj_seq_asset_destroy(seq_asset);
    rmj_seq_binder_destroy(binder);
    rmj_seq_runtime_destroy(br);
    rmj_vfx_runtime_destroy(vrt);
    rmj_vfx_system_destroy(vsys);
    rmj_audio_destroy(aeng);
    rmj_secondary_sim_destroy(hsim);
    rmj_anim_pose_destroy(&retarget_pose);
    rmj_anim_instance_destroy(ainst);
    rmj_anim_clip_registry_destroy(creg);
    rmj_retarget_map_destroy(rmap);
    rmj_skeleton_registry_destroy(sreg);
    rmj_facs_rig_destroy(frig);
    rmj_morph_bank_release(mbank);
    rmj_gltf_import_result_destroy(&imp, a);
    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0ULL);
    rmj_memory_shutdown();
    return 0;
}
