/* TEST SUITE ONLY — verifies T3.2 Digital Human Pipeline (morph targets, FACS, retargeting, PBD cloth/hair, groom, material params). */
#include "ramanuj/core/alloc.h"
#include "ramanuj/human/digital_human.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define ASSERT_TRUE(cond) do {                                           \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1;                                                        \
    }                                                                    \
} while (0)

static int test_morph_and_facs(const rmj_allocator* a) {
    const rmj_vec3 base_pos[4] = {
        rmj_v3(0, 0, 0), rmj_v3(1, 0, 0), rmj_v3(0, 1, 0), rmj_v3(1, 1, 0)
    };
    const rmj_vec3 base_n[4] = {
        rmj_v3(0, 0, 1), rmj_v3(0, 0, 1), rmj_v3(0, 0, 1), rmj_v3(0, 0, 1)
    };
    const rmj_vec4 base_t[4] = {
        rmj_v4(1, 0, 0, 1), rmj_v4(1, 0, 0, 1), rmj_v4(1, 0, 0, 1), rmj_v4(1, 0, 0, 1)
    };

    /* Dense target with mostly zeros -> automatically sparsified */
    rmj_vec3 d0[4] = { rmj_v3(0, 0.5f, 0), rmj_v3(0, 0, 0), rmj_v3(0, 0, 0), rmj_v3(0, 0, 0) };
    rmj_vec3 d1[4] = { rmj_v3(0, 0, 0), rmj_v3(0.25f, 0, 0), rmj_v3(0, 0, 0), rmj_v3(0, 0, 0) };
    rmj_vec3 d2[4] = { rmj_v3(0, 0, 0.1f), rmj_v3(0, 0, 0), rmj_v3(0, 0, 0), rmj_v3(0, 0, 0) };
    rmj_vec3 dn0[4] = { rmj_v3(0.3f, 0, 0), rmj_v3(0, 0, 0), rmj_v3(0, 0, 0), rmj_v3(0, 0, 0) };

    const rmj_morph_dense_desc ddescs[3] = {
        { "au_test_a", 1U, d0, dn0, NULL, 1e-6f },
        { "au_test_b", 2U, d1, NULL, NULL, 1e-6f },
        { "au_corr_ab", 3U, d2, NULL, NULL, 1e-6f }
    };
    rmj_morph_bank* bank = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_morph_bank_create_from_dense(a, 4U, ddescs, 3U, &bank)));
    ASSERT_TRUE(rmj_morph_bank_vertex_count(bank) == 4U);
    ASSERT_TRUE(rmj_morph_bank_target_count(bank) == 3U);
    ASSERT_TRUE(rmj_morph_bank_target_delta_count(bank, 0U) == 1U);
    ASSERT_TRUE(rmj_morph_bank_find_target(bank, "au_test_b") == 1U);
    ASSERT_TRUE(rmj_morph_bank_find_target(bank, "missing") == UINT32_MAX);

    /* Duplicate name rejected */
    const rmj_morph_dense_desc dup[2] = {
        { "dup", 1U, d0, NULL, NULL, 1e-6f },
        { "dup", 2U, d1, NULL, NULL, 1e-6f }
    };
    rmj_morph_bank* bad = NULL;
    ASSERT_TRUE(rmj_morph_bank_create_from_dense(a, 4U, dup, 2U, &bad) == RMJ_ERR_INVALID_ARG);

    /* FACS rig: AU0 -> target 0, AU1 -> target 1, corrective AU0*AU1 -> target 2 */
    const rmj_facs_binding bindings[2] = {
        { 0U, 0U, 1.0f },
        { 1U, 1U, 1.0f }
    };
    const rmj_facs_corrective corrs[1] = {
        { 0U, 1U, 2U, 1.0f }
    };
    rmj_facs_rig_desc fd = RMJ_DESC_INIT(rmj_facs_rig_desc);
    fd.alloc = a; fd.au_count = 2U; fd.target_count = 3U;
    fd.bindings = bindings; fd.binding_count = 2U;
    fd.correctives = corrs; fd.corrective_count = 1U;
    rmj_facs_rig* rig = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_facs_rig_create(&fd, &rig)));

    rmj_f32 aus[2] = { 0.0f, 0.0f };
    ASSERT_TRUE(rmj_result_is_ok(rmj_facs_apply_channel_override(rig, 0U, 0.8f, aus, 2U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_facs_apply_channel_override(rig, 1U, 0.5f, aus, 2U)));

    rmj_f32 tw[3] = { 0 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_facs_rig_evaluate(rig, aus, 2U, tw, 3U)));
    ASSERT_TRUE(fabsf(tw[0] - 0.8f) < 1e-5f);
    ASSERT_TRUE(fabsf(tw[1] - 0.5f) < 1e-5f);
    ASSERT_TRUE(fabsf(tw[2] - 0.4f) < 1e-5f); /* 0.8 * 0.5 corrective */

    rmj_vec3 out_p[4], out_n[4];
    rmj_vec4 out_t[4];
    ASSERT_TRUE(rmj_result_is_ok(rmj_morph_bank_evaluate(
        bank, tw, 3U, base_pos, base_n, base_t, out_p, out_n, out_t, true)));
    ASSERT_TRUE(fabsf(out_p[0].y - 0.4f) < 1e-5f);  /* 0.5 * 0.8 */
    ASSERT_TRUE(fabsf(out_p[0].z - 0.04f) < 1e-5f); /* 0.1 * 0.4 */
    ASSERT_TRUE(fabsf(out_p[1].x - 1.125f) < 1e-5f);/* 1.0 + 0.25 * 0.5 */
    /* Normal renormalized & tangent orthogonal to normal */
    rmj_f32 nlen = sqrtf(rmj_v3_dot(out_n[0], out_n[0]));
    rmj_vec3 t3 = rmj_v3(out_t[0].x, out_t[0].y, out_t[0].z);
    ASSERT_TRUE(fabsf(nlen - 1.0f) < 1e-4f);
    ASSERT_TRUE(fabsf(rmj_v3_dot(out_n[0], t3)) < 1e-4f);

    /* Atomic retain/release */
    rmj_morph_bank_retain(bank);
    rmj_morph_bank_release(bank);
    rmj_morph_bank_release(bank);
    rmj_facs_rig_destroy(rig);
    return 0;
}

static int test_retargeting(const rmj_allocator* a) {
    rmj_skeleton_registry_desc rdesc = RMJ_DESC_INIT(rmj_skeleton_registry_desc);
    rdesc.alloc = a;
    rmj_skeleton_registry* reg = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_registry_create(&rdesc, &reg)));

    /* Source rig: height 1.0m, standard identity arm rest */
    const rmj_bone_desc src_bones[2] = {
        { "root", RMJ_BONE_NO_PARENT, { rmj_v3(0, 1.0f, 0), rmj_quat_id(), rmj_v3(1, 1, 1) }, false, rmj_mat4_id() },
        { "arm",  0U,                 { rmj_v3(0.5f, 0, 0), rmj_quat_id(), rmj_v3(1, 1, 1) }, false, rmj_mat4_id() }
    };
    rmj_skeleton_desc sd = RMJ_DESC_INIT(rmj_skeleton_desc);
    sd.bones = src_bones; sd.bone_count = 2U;
    rmj_skeleton_h src_s;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(reg, &sd, &src_s)));

    /* Target rig: taller (1.5m) AND rest root rotated 90 deg around Y (different axis convention!) */
    rmj_quat q90y = rmj_quat_from_axis_angle(rmj_v3(0, 1, 0), 1.5707963f);
    const rmj_bone_desc dst_bones[2] = {
        { "pelvis", RMJ_BONE_NO_PARENT, { rmj_v3(0, 1.5f, 0), q90y, rmj_v3(1, 1, 1) }, false, rmj_mat4_id() },
        { "l_arm",  0U,                 { rmj_v3(0, 0, 0.7f), rmj_quat_id(), rmj_v3(1, 1, 1) }, false, rmj_mat4_id() }
    };
    sd.bones = dst_bones; sd.bone_count = 2U;
    rmj_skeleton_h dst_s;
    ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(reg, &sd, &dst_s)));

    const rmj_retarget_bone_pair pairs[2] = {
        { 0U, 0U, true, 1.0f },
        { 1U, 1U, false, 1.0f }
    };
    rmj_retarget_desc rd = RMJ_DESC_INIT(rmj_retarget_desc);
    rd.alloc = a; rd.src_reg = reg; rd.src_skel = src_s;
    rd.dst_reg = reg; rd.dst_skel = dst_s;
    rd.pairs = pairs; rd.pair_count = 2U; rd.height_scale = 0.0f; /* auto -> 1.5 */
    rmj_retarget_map* map = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_retarget_map_create(&rd, &map)));
    ASSERT_TRUE(fabsf(rmj_retarget_map_height_scale(map) - 1.5f) < 1e-4f);

    rmj_anim_pose src_p = { 0 }, dst_p = { 0 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&src_p, a, 2U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&dst_p, a, 2U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_reset_to_bind(&src_p, reg, src_s)));
    /* Translate source root +0.2m up & pitch arm 45 deg around Z */
    src_p.local_transforms[0].pos = rmj_v3(0, 1.2f, 0);
    rmj_quat q45z = rmj_quat_from_axis_angle(rmj_v3(0, 0, 1), 0.7853982f);
    src_p.local_transforms[1].rot = q45z;
    ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_eval(&src_p, reg, src_s, false)));

    ASSERT_TRUE(rmj_result_is_ok(rmj_retarget_apply(map, reg, src_s, &src_p, reg, dst_s, &dst_p)));
    /* Target root should sit at 1.5 + 0.2 * 1.5 = 1.8m! */
    ASSERT_TRUE(fabsf(dst_p.global_matrices[0].m[13] - 1.8f) < 1e-4f);
    /* Verify target arm's world rotation delta matches source arm's 45-deg Z delta */
    rmj_vec3 src_up = rmj_v3(src_p.global_matrices[1].m[4], src_p.global_matrices[1].m[5], src_p.global_matrices[1].m[6]);
    rmj_vec3 dst_up = rmj_v3(dst_p.global_matrices[1].m[4], dst_p.global_matrices[1].m[5], dst_p.global_matrices[1].m[6]);
    ASSERT_TRUE(fabsf(src_up.x - dst_up.x) < 1e-4f && fabsf(src_up.y - dst_up.y) < 1e-4f && fabsf(src_up.z - dst_up.z) < 1e-4f);

    rmj_anim_pose_destroy(&src_p);
    rmj_anim_pose_destroy(&dst_p);
    rmj_retarget_map_destroy(map);
    rmj_skeleton_registry_destroy(reg);
    return 0;
}

static int test_secondary_pbd(const rmj_allocator* a) {
    /* 6-node hair strand hanging from (0, 2, 0) colliding against a sphere head/shoulder at (0.15, 1.5, 0) */
    rmj_secondary_particle_desc pts[6];
    rmj_secondary_constraint_desc cs[5];
    for (int i = 0; i < 6; ++i) {
        pts[i].position = rmj_v3(0.0f, 2.0f - 0.1f * (rmj_f32)i, 0.0f);
        pts[i].inv_mass = (i == 0) ? 0.0f : 1.0f;
        pts[i].radius = 0.02f;
    }
    for (int i = 0; i < 5; ++i) {
        cs[i].a = (rmj_u32)i;
        cs[i].b = (rmj_u32)(i + 1);
        cs[i].rest_length = 0.0f; /* auto 0.1m */
        cs[i].stiffness = 1.0f;
    }
    rmj_secondary_sim_desc sd = RMJ_DESC_INIT(rmj_secondary_sim_desc);
    sd.alloc = a; sd.particles = pts; sd.particle_count = 6U;
    sd.constraints = cs; sd.constraint_count = 5U;
    sd.substeps = 3U; sd.iterations = 8U; sd.damping = 0.05f;
    sd.gravity = rmj_v3(0, -9.81f, 0); sd.use_ground_y = true; sd.ground_y = 0.0f;
    rmj_secondary_sim* sim = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_create(&sd, &sim)));

    rmj_human_collider cols[2] = {
        { RMJ_HUMAN_COLLIDER_SPHERE,  rmj_v3(0.05f, 1.65f, 0.0f), rmj_v3(0, 0, 0), 0.12f },
        { RMJ_HUMAN_COLLIDER_CAPSULE, rmj_v3(0.0f, 1.2f, -0.2f), rmj_v3(0.0f, 1.2f, 0.2f), 0.15f }
    };
    ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_set_colliders(sim, cols, 2U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_set_wind(sim, rmj_v3(3.0f, 0.0f, 0.5f), 0.3f, 2.0f)));

    for (int f = 0; f < 180; ++f) {
        ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_step(sim, 1.0f / 60.0f)));
    }
    /* Pin stayed anchored, tip pushed outside sphere & bounded */
    rmj_vec3 p0 = { 0 }, p5 = { 0 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_get_position(sim, 0U, &p0)));
    ASSERT_TRUE(fabsf(p0.y - 2.0f) < 1e-5f);
    for (rmj_u32 i = 1U; i < 6U; ++i) {
        rmj_vec3 pi = { 0 };
        ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_get_position(sim, i, &pi)));
        ASSERT_TRUE(isfinite(pi.x) && isfinite(pi.y) && isfinite(pi.z));
        rmj_vec3 d = rmj_v3_sub(pi, cols[0].p0);
        ASSERT_TRUE(sqrtf(rmj_v3_dot(d, d)) >= cols[0].radius + pts[i].radius - 1e-3f);
    }
    ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_get_position(sim, 5U, &p5)));
    ASSERT_TRUE(p5.x > 0.05f); /* wind pushed strand +X */

    /* Teleport keeps relative spacing intact without explosion */
    rmj_f32 tip_dx = p5.x - p0.x;
    rmj_secondary_sim_teleport(sim, rmj_v3(100.0f, 0.0f, 0.0f));
    ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_set_colliders(sim, NULL, 0U)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_step(sim, 1.0f / 60.0f)));
    rmj_vec3 p0t = { 0 }, p5t = { 0 };
    ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_get_position(sim, 0U, &p0t)));
    ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_get_position(sim, 5U, &p5t)));
    ASSERT_TRUE(fabsf((p5t.x - p0t.x) - tip_dx) < 0.05f);

    rmj_secondary_sim_destroy(sim);
    return 0;
}

static int test_groom_and_materials(const rmj_allocator* a) {
    const rmj_u32 offs[3] = { 0U, 3U, 5U };
    const rmj_vec4 cps[5] = {
        rmj_v4(0, 1.8f, 0, 0.002f), rmj_v4(0.02f, 1.7f, 0, 0.0015f), rmj_v4(0.04f, 1.6f, 0, 0.001f),
        rmj_v4(0.1f, 1.8f, 0, 0.002f), rmj_v4(0.12f, 1.65f, 0, 0.001f)
    };
    const rmj_vec2 uvs[2] = { rmj_v2(0.2f, 0.3f), rmj_v2(0.8f, 0.3f) };
    rmj_groom_desc gd = RMJ_DESC_INIT(rmj_groom_desc);
    gd.alloc = a; gd.curve_offsets = offs; gd.strand_count = 2U;
    gd.control_points = cps; gd.point_count = 5U; gd.root_uvs = uvs;
    rmj_groom_asset* g = NULL;
    ASSERT_TRUE(rmj_result_is_ok(rmj_groom_create(&gd, &g)));
    ASSERT_TRUE(rmj_groom_strand_count(g) == 2U && rmj_groom_point_count(g) == 5U);
    ASSERT_TRUE(rmj_groom_memory_bytes(g) > 0U);
    rmj_groom_destroy(g);

    /* Reject invalid strand (< 2 control points) */
    const rmj_u32 bad_offs[3] = { 0U, 1U, 5U };
    gd.curve_offsets = bad_offs;
    ASSERT_TRUE(rmj_groom_create(&gd, &g) == RMJ_ERR_INVALID_ARG);

    /* Skin, hair, eye material validation & melanin color physics */
    rmj_skin_material_params skin = {
        rmj_v4(0.75f, 0.55f, 0.45f, 0.38f),
        rmj_v4(0.95f, 0.35f, 0.22f, 0.45f),
        rmj_v4(0.8f, 0.16f, 0.35f, 0.5f),
        rmj_v4(0.6f, 3.0f, 0.25f, 1.0f)
    };
    ASSERT_TRUE(rmj_result_is_ok(rmj_skin_material_validate(&skin)));
    skin.albedo_roughness.w = 0.0f;
    ASSERT_TRUE(rmj_skin_material_validate(&skin) == RMJ_ERR_INVALID_ARG);

    rmj_hair_material_params hair = {
        rmj_v4(0.3f, 0.5f, 0.35f, 0.4f),
        rmj_v4(1.0f, 1.0f, 1.0f, 0.05f),
        rmj_v4(1.0f, 0.6f, 0.5f, 0.35f)
    };
    ASSERT_TRUE(rmj_result_is_ok(rmj_hair_material_validate(&hair)));
    rmj_vec3 blonde = rmj_hair_melanin_to_rgb(0.1f, 0.1f);
    rmj_vec3 black  = rmj_hair_melanin_to_rgb(0.95f, 0.0f);
    ASSERT_TRUE(blonde.x > black.x && blonde.y > black.y && blonde.z > black.z);

    rmj_eye_material_params eye = { 1.376f, 0.004f, 0.03f, 0.2f, rmj_v3(0.2f, 0.45f, 0.7f), rmj_v3(0.9f, 0.88f, 0.85f) };
    ASSERT_TRUE(rmj_result_is_ok(rmj_eye_material_validate(&eye)));
    return 0;
}

#include "ramanuj/human/human_import.h"

static int test_hardening_regressions(const rmj_allocator* a) {
    /* T3.2 #7: NaN / Inf in corrective-only AU must be rejected! */
    {
        const rmj_facs_corrective corrs[1] = { { 1U, 2U, 0U, 1.0f } };
        rmj_facs_rig_desc fd = RMJ_DESC_INIT(rmj_facs_rig_desc);
        fd.alloc = a; fd.au_count = 3U; fd.target_count = 1U;
        fd.correctives = corrs; fd.corrective_count = 1U;
        rmj_facs_rig* rig = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_facs_rig_create(&fd, &rig)));
        rmj_f32 tw[1] = { 0 };
        rmj_f32 bad_nan[3] = { 0.0f, NAN, 0.5f };
        rmj_f32 bad_inf[3] = { 0.0f, 0.5f, INFINITY };
        ASSERT_TRUE(rmj_facs_rig_evaluate(rig, bad_nan, 3U, tw, 1U) == RMJ_ERR_INVALID_ARG);
        ASSERT_TRUE(rmj_facs_rig_evaluate(rig, bad_inf, 3U, tw, 1U) == RMJ_ERR_INVALID_ARG);
        rmj_facs_rig_destroy(rig);
    }

    /* T3.2 #3 & #8 & #9: pin/unpin inv_mass, upper bounds, 8x8 cloth + fast whip + animated collider */
    {
        rmj_secondary_particle_desc pt = { rmj_v3(0, 1, 0), 1.0f, 0.01f };
        rmj_secondary_sim_desc bad = RMJ_DESC_INIT(rmj_secondary_sim_desc);
        bad.alloc = a; bad.particles = &pt; bad.particle_count = 1U;
        bad.substeps = RMJ_HUMAN_MAX_SUBSTEPS + 1U;
        rmj_secondary_sim* bs = NULL;
        ASSERT_TRUE(rmj_secondary_sim_create(&bad, &bs) == RMJ_ERR_INVALID_ARG);
        bad.substeps = 2U; bad.iterations = RMJ_HUMAN_MAX_ITERATIONS + 1U;
        ASSERT_TRUE(rmj_secondary_sim_create(&bad, &bs) == RMJ_ERR_INVALID_ARG);

        /* Pin sets inv_mass to 0.0f; unpin restores > 0 and particle falls under gravity */
        rmj_secondary_sim_desc sd = RMJ_DESC_INIT(rmj_secondary_sim_desc);
        sd.alloc = a; sd.particles = &pt; sd.particle_count = 1U;
        sd.gravity = rmj_v3(0, -9.81f, 0); sd.damping = 0.02f;
        rmj_secondary_sim* ps = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_create(&sd, &ps)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_set_pin(ps, 0U, rmj_v3(0, 2, 0))));
        rmj_f32 im = 1.0f;
        ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_get_inv_mass(ps, 0U, &im)));
        ASSERT_TRUE(im == 0.0f);
        for (int f = 0; f < 30; ++f) ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_step(ps, 1.0f / 60.0f)));
        rmj_vec3 p_pinned = { 0 };
        ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_get_position(ps, 0U, &p_pinned)));
        ASSERT_TRUE(fabsf(p_pinned.y - 2.0f) < 1e-5f);

        ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_unpin(ps, 0U, 1.0f)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_get_inv_mass(ps, 0U, &im)));
        ASSERT_TRUE(fabsf(im - 1.0f) < 1e-6f);
        for (int f = 0; f < 30; ++f) ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_step(ps, 1.0f / 60.0f)));
        rmj_vec3 p_fall = { 0 };
        ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_get_position(ps, 0U, &p_fall)));
        ASSERT_TRUE(p_fall.y < 1.2f);
        rmj_secondary_sim_destroy(ps);

        /* 8x8 cloth grid stress test with fast anchor whip & animated sphere collider */
        enum { N = 8 };
        rmj_secondary_particle_desc grid[N * N];
        rmj_secondary_constraint_desc links[2 * N * (N - 1)];
        rmj_u32 lc = 0U;
        for (int y = 0; y < N; ++y) {
            for (int x = 0; x < N; ++x) {
                grid[y * N + x].position = rmj_v3((rmj_f32)x * 0.1f, 2.0f - (rmj_f32)y * 0.1f, 0.0f);
                grid[y * N + x].inv_mass = (y == 0) ? 0.0f : 1.0f;
                grid[y * N + x].radius = 0.015f;
            }
        }
        for (int y = 0; y < N; ++y) {
            for (int x = 0; x + 1 < N; ++x) {
                links[lc++] = (rmj_secondary_constraint_desc){ (rmj_u32)(y * N + x), (rmj_u32)(y * N + x + 1), 0.0f, 0.95f };
            }
        }
        for (int y = 0; y + 1 < N; ++y) {
            for (int x = 0; x < N; ++x) {
                links[lc++] = (rmj_secondary_constraint_desc){ (rmj_u32)(y * N + x), (rmj_u32)((y + 1) * N + x), 0.0f, 0.95f };
            }
        }
        rmj_secondary_sim_desc cd = RMJ_DESC_INIT(rmj_secondary_sim_desc);
        cd.alloc = a; cd.particles = grid; cd.particle_count = N * N;
        cd.constraints = links; cd.constraint_count = lc;
        cd.substeps = 3U; cd.iterations = 6U; cd.damping = 0.04f;
        cd.gravity = rmj_v3(0, -9.81f, 0);
        rmj_secondary_sim* cloth = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_create(&cd, &cloth)));
        for (int f = 0; f < 120; ++f) {
            rmj_f32 t = (rmj_f32)f / 60.0f;
            rmj_f32 shift_z = sinf(t * 6.0f) * 0.4f;
            for (int x = 0; x < N; ++x) {
                ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_set_pin(
                    cloth, (rmj_u32)x, rmj_v3((rmj_f32)x * 0.1f, 2.0f, shift_z))));
            }
            rmj_human_collider col = {
                RMJ_HUMAN_COLLIDER_SPHERE,
                rmj_v3(0.35f, 1.55f, sinf(t * 4.0f) * 0.25f),
                rmj_v3(0, 0, 0), 0.18f
            };
            ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_set_colliders(cloth, &col, 1U)));
            ASSERT_TRUE(rmj_result_is_ok(rmj_secondary_sim_step(cloth, 1.0f / 60.0f)));
        }
        const rmj_vec3* cpos = rmj_secondary_sim_positions(cloth);
        for (int i = 0; i < N * N; ++i) {
            ASSERT_TRUE(isfinite(cpos[i].x) && isfinite(cpos[i].y) && isfinite(cpos[i].z));
            ASSERT_TRUE(fabsf(cpos[i].x) < 10.0f && fabsf(cpos[i].y) < 10.0f && fabsf(cpos[i].z) < 10.0f);
        }
        rmj_secondary_sim_destroy(cloth);
    }

    /* T3.2 #4, #5, #6: Retarget exact identity validation, 128-bone fallback (>64), horizontal bone-chain height */
    {
        rmj_skeleton_registry_desc rdesc = RMJ_DESC_INIT(rmj_skeleton_registry_desc);
        rdesc.alloc = a;
        rmj_skeleton_registry* reg = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_registry_create(&rdesc, &reg)));

        rmj_bone_desc b128_a[128], b128_b[128];
        char names_a[128][16], names_b[128][16];
        memset(b128_a, 0, sizeof(b128_a));
        memset(b128_b, 0, sizeof(b128_b));
        for (rmj_u32 i = 0U; i < 128U; ++i) {
            snprintf(names_a[i], sizeof(names_a[i]), "b_%u", i);
            snprintf(names_b[i], sizeof(names_b[i]), "c_%u", i);
            b128_a[i].name = names_a[i];
            b128_b[i].name = names_b[i];
            b128_a[i].parent_index = (i == 0U) ? RMJ_BONE_NO_PARENT : (i - 1U);
            b128_b[i].parent_index = (i == 0U) ? RMJ_BONE_NO_PARENT : (i - 1U);
            /* Horizontal X chain so vertical Y span == 0 -> triggers pairwise bone-chain ratio (2.0x)! */
            b128_a[i].local_bind_pose = (rmj_transform){ rmj_v3(i == 0U ? 0.0f : 0.1f, 0.0f, 0.0f), rmj_quat_id(), rmj_v3(1, 1, 1) };
            b128_b[i].local_bind_pose = (rmj_transform){ rmj_v3(i == 0U ? 0.0f : 0.2f, 0.0f, 0.0f), rmj_quat_id(), rmj_v3(1, 1, 1) };
            b128_a[i].inverse_bind_matrix = rmj_mat4_id();
            b128_b[i].inverse_bind_matrix = rmj_mat4_id();
        }
        rmj_skeleton_desc sd = RMJ_DESC_INIT(rmj_skeleton_desc);
        sd.bones = b128_a; sd.bone_count = 128U;
        rmj_skeleton_h sk_a, sk_b, sk_same_count;
        ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(reg, &sd, &sk_a)));
        sd.bones = b128_b; sd.bone_count = 128U;
        ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(reg, &sd, &sk_b)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_skeleton_create(reg, &sd, &sk_same_count)));

        rmj_retarget_bone_pair pairs[128];
        for (rmj_u32 i = 0U; i < 128U; ++i) {
            pairs[i] = (rmj_retarget_bone_pair){ i, i, (i == 0U), 1.0f };
        }
        rmj_retarget_desc rd = RMJ_DESC_INIT(rmj_retarget_desc);
        rd.alloc = a; rd.src_reg = reg; rd.src_skel = sk_a; rd.dst_reg = reg; rd.dst_skel = sk_b;
        rd.pairs = pairs; rd.pair_count = 128U; rd.height_scale = 0.0f;
        rmj_retarget_map* map = NULL;
        ASSERT_TRUE(rmj_result_is_ok(rmj_retarget_map_create(&rd, &map)));
        ASSERT_TRUE(fabsf(rmj_retarget_map_height_scale(map) - 2.0f) < 1e-3f);

        rmj_anim_pose pa = { 0 }, pb = { 0 };
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&pa, a, 128U)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_init(&pb, a, 128U)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_reset_to_bind(&pa, reg, sk_a)));
        ASSERT_TRUE(rmj_result_is_ok(rmj_anim_pose_eval(&pa, reg, sk_a, false)));
        /* Wrong destination skeleton with identical bone count must fail! */
        ASSERT_TRUE(!rmj_result_is_ok(rmj_retarget_apply(map, reg, sk_a, &pa, reg, sk_same_count, &pb)));
        /* Correct skeletons succeed cleanly on 128 bones (no 64-bone cap!) */
        ASSERT_TRUE(rmj_result_is_ok(rmj_retarget_apply(map, reg, sk_a, &pa, reg, sk_b, &pb)));

        rmj_anim_pose_destroy(&pa);
        rmj_anim_pose_destroy(&pb);
        rmj_retarget_map_destroy(map);
        rmj_skeleton_registry_destroy(reg);
    }

    /* T3.2 #17: OpenUSD ASCII (.usda), binary .usdc rejection, MetaHuman DNA binary + JSON */
    {
        const char* usda =
            "#usda 1.0\n"
            "def Mesh \"Head\" {\n"
            "  point3f[] points = [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0)]\n"
            "  int[] faceVertexCounts = [4]\n"
            "  int[] faceVertexIndices = [0, 1, 2, 3]\n"
            "  normal3f[] normals = [(0, 0, 1), (0, 0, 1), (0, 0, 1), (0, 0, 1)]\n"
            "}\n"
            "def Skeleton \"Rig\" {\n"
            "  uniform token[] joints = [\"root\", \"root/head\"]\n"
            "}\n"
            "def BlendShape \"Smile\" {\n"
            "  int[] pointIndices = [1, 2]\n"
            "  vector3f[] offsets = [(0.1, 0.2, 0.0), (0.0, 0.3, 0.0)]\n"
            "}\n";
        rmj_human_import_asset asset;
        ASSERT_TRUE(rmj_result_is_ok(rmj_human_import_usda_memory(usda, strlen(usda), a, &asset)));
        ASSERT_TRUE(asset.has_mesh && asset.mesh.vertex_count == 4U && asset.mesh.index_count == 6U);
        ASSERT_TRUE(asset.joint_count == 2U && asset.joints[1].parent_index == 0);
        ASSERT_TRUE(asset.blendshape_count == 1U && asset.blendshapes[0].delta_count == 2U);
        rmj_human_import_asset_destroy(&asset, a);

        const char* usdc_magic = "PXR-USDC\x00\x00\x00\x00";
        ASSERT_TRUE(rmj_human_import_usda_memory(usdc_magic, 12U, a, &asset) == RMJ_ERR_UNSUPPORTED_VERSION);

        /* RigLogic DNA v2 binary header: "DNA" + u16BE gen(3) + u16BE ver(5) + 4x u32BE offsets(7,11,15,19) */
        rmj_u8 dna_bin[64];
        memset(dna_bin, 0, sizeof(dna_bin));
        memcpy(dna_bin, "DNA", 3U);
        dna_bin[3] = 0U; dna_bin[4] = 2U; /* gen 2 */
        dna_bin[5] = 0U; dna_bin[6] = 1U; /* ver 1 */
        dna_bin[10] = 32U; dna_bin[14] = 40U; dna_bin[18] = 48U; dna_bin[22] = 56U;
        ASSERT_TRUE(rmj_result_is_ok(rmj_human_import_dna_binary(dna_bin, sizeof(dna_bin), a, &asset)));
        ASSERT_TRUE(asset.has_dna_header && asset.dna_header.file_version_gen == 2U && asset.dna_header.file_version_ver == 1U);
        rmj_human_import_asset_destroy(&asset, a);
        /* Reject unsupported DNA generation */
        dna_bin[4] = 9U;
        ASSERT_TRUE(rmj_human_import_dna_binary(dna_bin, sizeof(dna_bin), a, &asset) == RMJ_ERR_UNSUPPORTED_VERSION);

        const char* dna_json =
            "{ \"rawControls\": [\"jawOpen\", \"smileL\"], \"joints\": [\"root\", \"jaw\"] }";
        ASSERT_TRUE(rmj_result_is_ok(rmj_human_import_dna_json(dna_json, strlen(dna_json), a, &asset)));
        ASSERT_TRUE(asset.raw_control_count == 2U && asset.joint_count == 2U);
        rmj_human_import_asset_destroy(&asset, a);

        /* Phase A PA-003: reject USDA u32 wraparound faceVertexCounts overflow */
        const char* usda_wrap =
            "#usda 1.0\n"
            "def Mesh \"Evil\" {\n"
            "  point3f[] points = [(0, 0, 0), (1, 0, 0), (0, 1, 0)]\n"
            "  int[] faceVertexCounts = [3, 4294967293, 7]\n"
            "  int[] faceVertexIndices = [0, 1, 2]\n"
            "}\n";
        ASSERT_TRUE(rmj_human_import_usda_memory(usda_wrap, strlen(usda_wrap), a, &asset) == RMJ_ERR_CORRUPT_DATA);

        /* Reject DNA offset overlapping the 23-byte header */
        dna_bin[4] = 2U;
        dna_bin[10] = 10U;
        ASSERT_TRUE(rmj_human_import_dna_binary(dna_bin, sizeof(dna_bin), a, &asset) == RMJ_ERR_CORRUPT_DATA);

        /* Reject OOB BlendShape pointIndices */
        const char* usda_bs_oob =
            "#usda 1.0\n"
            "def Mesh \"Head\" {\n"
            "  point3f[] points = [(0, 0, 0), (1, 0, 0), (0, 1, 0)]\n"
            "  int[] faceVertexCounts = [3]\n"
            "  int[] faceVertexIndices = [0, 1, 2]\n"
            "}\n"
            "def BlendShape \"Bad\" {\n"
            "  int[] pointIndices = [9]\n"
            "  vector3f[] offsets = [(0.1, 0.0, 0.0)]\n"
            "}\n";
        ASSERT_TRUE(rmj_result_is_ok(rmj_human_import_usda_memory(usda_bs_oob, strlen(usda_bs_oob), a, &asset)));
        ASSERT_TRUE(asset.blendshape_count == 0U);
        rmj_human_import_asset_destroy(&asset, a);
    }

    /* Phase A PA-020: reject non-finite ground_y and reversed/wrapped groom strand offsets */
    {
        rmj_secondary_particle_desc parts[2] = {
            { rmj_v3(0, 1, 0), 0.0f, 0.05f },
            { rmj_v3(0, 0.5f, 0), 1.0f, 0.05f }
        };
        rmj_secondary_constraint_desc cons[1] = { { 0U, 1U, 0.5f, 0.5f } };
        rmj_secondary_sim_desc sd = RMJ_DESC_INIT(rmj_secondary_sim_desc);
        sd.alloc = a; sd.particles = parts; sd.particle_count = 2U;
        sd.constraints = cons; sd.constraint_count = 1U;
        sd.use_ground_y = true; sd.ground_y = NAN;
        rmj_secondary_sim* sim = NULL;
        ASSERT_TRUE(!rmj_result_is_ok(rmj_secondary_sim_create(&sd, &sim)));

        rmj_vec4 pts[4] = {
            { 0, 0, 0, 0.01f }, { 0, -0.1f, 0, 0.01f },
            { 0, -0.2f, 0, 0.01f }, { 0, -0.3f, 0, 0.01f }
        };
        rmj_u32 bad_offs[2] = { 3U, 1U };
        rmj_groom_desc gd = RMJ_DESC_INIT(rmj_groom_desc);
        gd.alloc = a; gd.control_points = pts; gd.point_count = 4U;
        gd.curve_offsets = bad_offs; gd.strand_count = 1U;
        rmj_groom_asset* gr = NULL;
        ASSERT_TRUE(!rmj_result_is_ok(rmj_groom_create(&gd, &gr)));
    }

    return 0;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));
    const rmj_allocator* a = rmj_memory_default_allocator();
    if (test_morph_and_facs(a) != 0) return 1;
    if (test_retargeting(a) != 0) return 1;
    if (test_secondary_pbd(a) != 0) return 1;
    if (test_groom_and_materials(a) != 0) return 1;
    if (test_hardening_regressions(a) != 0) return 1;
    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0ULL);
    rmj_memory_shutdown();
    printf("PASS: test_digital_human (morph, FACS NaN/Inf, 128-bone retarget, pin/unpin, cloth stress, USDA/DNA import, 0 leaks)\n");
    return 0;
}
