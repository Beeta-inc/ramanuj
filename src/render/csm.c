#include "ramanuj/render/csm.h"
#include "ramanuj/render/clustered.h"
#include "ramanuj/render/bvh.h"

#include <math.h>
#include <string.h>

void rmj_csm_compute(
    rmj_csm_data* out,
    rmj_mat4 cam_view,
    f32 fov_y_rad,
    f32 aspect,
    f32 near_z,
    f32 far_z,
    rmj_vec3 sun_dir,
    rmj_vec3 sun_color,
    f32 sun_intensity,
    f32 lambda,
    u32 shadow_res
) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->cascade_count = RMJ_CSM_MAX_CASCADES;
    out->shadow_res = shadow_res ? shadow_res : RMJ_CSM_DEFAULT_RES;
    out->lambda = RMJ_CLAMP(lambda, 0.0f, 1.0f);
    out->depth_bias = 0.0025f;

    rmj_vec3 sdir = rmj_v3_len_sq(sun_dir) > 1e-6f
        ? rmj_v3_norm(sun_dir)
        : rmj_v3_norm(rmj_v3(0.45f, 0.75f, 0.50f));
    out->sun_dir = sdir;
    out->sun_color = sun_color;
    out->sun_intensity = sun_intensity;

    f32 zn = RMJ_MAX(0.05f, near_z);
    f32 zf = RMJ_MAX(zn + 1.0f, far_z);
    /* Clamp shadow distance to practical 120m range for crisp cascades */
    f32 csm_far = RMJ_MIN(zf, 120.0f);
    f32 ratio = csm_far / zn;

    f32 prev_split = zn;
    rmj_vec3 up_ref = (fabsf(sdir.y) > 0.98f) ? rmj_v3(0.0f, 0.0f, 1.0f) : rmj_v3(0.0f, 1.0f, 0.0f);

    static const rmj_vec3 ndc_corners[8] = {
        {-1.0f, -1.0f, -1.0f}, { 1.0f, -1.0f, -1.0f}, { 1.0f,  1.0f, -1.0f}, {-1.0f,  1.0f, -1.0f},
        {-1.0f, -1.0f,  1.0f}, { 1.0f, -1.0f,  1.0f}, { 1.0f,  1.0f,  1.0f}, {-1.0f,  1.0f,  1.0f}
    };

    for (u32 c = 0; c < out->cascade_count; ++c) {
        f32 p = (f32)(c + 1U) / (f32)out->cascade_count;
        f32 log_split = zn * powf(ratio, p);
        f32 uni_split = zn + (csm_far - zn) * p;
        f32 split = out->lambda * log_split + (1.0f - out->lambda) * uni_split;
        out->split_depths[c] = split;

        rmj_mat4 sub_proj = rmj_mat4_perspective(fov_y_rad, aspect, prev_split, split);
        rmj_mat4 inv_vp = rmj_mat4_inverse(rmj_mat4_mul(sub_proj, cam_view));

        rmj_vec3 world_corners[8];
        rmj_vec3 center = rmj_v3(0.0f, 0.0f, 0.0f);
        for (int i = 0; i < 8; ++i) {
            rmj_vec4 w4 = rmj_mat4_mul_v4(
                inv_vp,
                rmj_v4(ndc_corners[i].x, ndc_corners[i].y, ndc_corners[i].z, 1.0f)
            );
            f32 iw = (fabsf(w4.w) > 1e-6f) ? (1.0f / w4.w) : 1.0f;
            world_corners[i] = rmj_v3(w4.x * iw, w4.y * iw, w4.z * iw);
            center = rmj_v3_add(center, world_corners[i]);
        }
        center = rmj_v3_scale(center, 1.0f / 8.0f);

        f32 radius = 0.0f;
        for (int i = 0; i < 8; ++i) {
            f32 d = rmj_v3_len(rmj_v3_sub(world_corners[i], center));
            if (d > radius) radius = d;
        }
        radius = ceilf(radius * 16.0f) / 16.0f;

        /* Texel-snap light space origin to eliminate cascade shimmering */
        f32 back_dist = radius + 60.0f;
        rmj_vec3 eye_raw = rmj_v3_add(center, rmj_v3_scale(sdir, back_dist));
        rmj_mat4 lview = rmj_mat4_look_at(eye_raw, center, up_ref);

        f32 texel_world = (2.0f * radius) / (f32)out->shadow_res;
        rmj_vec4 c_ls = rmj_mat4_mul_v4(lview, rmj_v4(center.x, center.y, center.z, 1.0f));
        c_ls.x = floorf(c_ls.x / texel_world) * texel_world;
        c_ls.y = floorf(c_ls.y / texel_world) * texel_world;

        rmj_mat4 inv_lv = rmj_mat4_inverse(lview);
        rmj_vec4 snapped_ws4 = rmj_mat4_mul_v4(inv_lv, c_ls);
        rmj_vec3 snapped_center = rmj_v3(snapped_ws4.x, snapped_ws4.y, snapped_ws4.z);
        rmj_vec3 snapped_eye = rmj_v3_add(snapped_center, rmj_v3_scale(sdir, back_dist));

        rmj_mat4 snapped_lview = rmj_mat4_look_at(snapped_eye, snapped_center, up_ref);
        rmj_mat4 lproj = rmj_mat4_ortho_zo(
            -radius, radius, -radius, radius,
            0.5f, back_dist + radius + 30.0f
        );
        out->light_view_proj[c] = rmj_mat4_mul(lproj, snapped_lview);

        prev_split = split;
    }
}

f32 rmj_csm_sample_pcf(
    const rmj_csm_data* csm,
    const f32* const cascade_depths[RMJ_CSM_MAX_CASCADES],
    rmj_vec3 world_pos,
    rmj_vec3 world_normal,
    f32 view_depth_pos
) {
    if (!csm || csm->shadow_res == 0) return 1.0f;

    u32 cascade = csm->cascade_count - 1U;
    for (u32 c = 0; c < csm->cascade_count; ++c) {
        if (view_depth_pos <= csm->split_depths[c]) {
            cascade = c;
            break;
        }
    }
    const f32* depth_tex = cascade_depths ? cascade_depths[cascade] : NULL;
    if (!depth_tex) return 1.0f;

    /* Normal-offset + slope bias */
    f32 ndotl = RMJ_CLAMP(rmj_v3_dot(rmj_v3_norm(world_normal), csm->sun_dir), 0.0f, 1.0f);
    rmj_vec3 biased_pos = rmj_v3_add(world_pos, rmj_v3_scale(world_normal, 0.03f * (1.0f - ndotl) + 0.01f));
    rmj_vec4 lclip = rmj_mat4_mul_v4(
        csm->light_view_proj[cascade],
        rmj_v4(biased_pos.x, biased_pos.y, biased_pos.z, 1.0f)
    );
    if (fabsf(lclip.w) < 1e-6f) return 1.0f;
    f32 iw = 1.0f / lclip.w;
    f32 u = lclip.x * iw * 0.5f + 0.5f;
    f32 v = lclip.y * iw * 0.5f + 0.5f;
    f32 z = lclip.z * iw;
    if (u < 0.0f || u > 1.0f || v < 0.0f || v > 1.0f || z <= 0.0f || z >= 1.0f) {
        return 1.0f;
    }

    f32 bias = RMJ_MAX(csm->depth_bias * (1.0f - ndotl), 0.0008f);
    int res = (int)csm->shadow_res;
    int cx = RMJ_CLAMP((int)(u * (f32)res), 0, res - 1);
    int cy = RMJ_CLAMP((int)(v * (f32)res), 0, res - 1);

    f32 shadow_sum = 0.0f;
    for (int dy = -1; dy <= 1; ++dy) {
        int sy = RMJ_CLAMP(cy + dy, 0, res - 1);
        for (int dx = -1; dx <= 1; ++dx) {
            int sx = RMJ_CLAMP(cx + dx, 0, res - 1);
            f32 map_d = depth_tex[(size_t)sy * (size_t)res + (size_t)sx];
            shadow_sum += ((z - bias) <= map_d) ? 1.0f : 0.0f;
        }
    }
    return shadow_sum / 9.0f;
}

void rmj_pt_shadow_compute(
    rmj_pt_shadow_data* out,
    const rmj_cluster_ssbo_data* clusters,
    const rmj_pt_light* scene_lights,
    u32 scene_light_count,
    rmj_vec3 cam_pos,
    u32 face_res
) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->face_res = face_res ? face_res : RMJ_PT_SHADOW_DEFAULT_RES;
    out->depth_bias = 0.00025f;
    for (u32 i = 0; i < RMJ_PT_SHADOW_MAX_LIGHTS; ++i) {
        out->light_indices[i] = -1;
        out->pos_rad[i] = rmj_v4(0.0f, 0.0f, 0.0f, 1.0f);
    }
    for (u32 i = 0; i < RMJ_PT_SHADOW_MAX_LIGHTS * RMJ_PT_SHADOW_FACES; ++i) {
        out->light_view_proj[i] = rmj_mat4_identity();
    }
    if (!clusters || clusters->light_count == 0) return;

    u32 picked_idx[RMJ_PT_SHADOW_MAX_LIGHTS] = {0};
    f32 picked_score[RMJ_PT_SHADOW_MAX_LIGHTS] = {-1.0f, -1.0f, -1.0f, -1.0f};
    u32 picked_cnt = 0;

    for (u32 i = 0; i < clusters->light_count; ++i) {
        if (scene_lights && i < scene_light_count && scene_lights[i].disable_shadows) continue;
        f32 intensity = clusters->lights[i].color_intensity.w;
        if (intensity <= 0.0f) continue;

        rmj_vec3 lp = rmj_v3(
            clusters->lights[i].pos_radius.x,
            clusters->lights[i].pos_radius.y,
            clusters->lights[i].pos_radius.z
        );
        f32 dist2 = rmj_v3_len_sq(rmj_v3_sub(lp, cam_pos));
        f32 score = intensity / (1.0f + dist2 * 0.02f);

        if (picked_cnt < RMJ_PT_SHADOW_MAX_LIGHTS) {
            picked_idx[picked_cnt] = i;
            picked_score[picked_cnt] = score;
            picked_cnt++;
        } else {
            u32 min_s = 0;
            for (u32 k = 1; k < RMJ_PT_SHADOW_MAX_LIGHTS; ++k) {
                if (picked_score[k] < picked_score[min_s]) min_s = k;
            }
            if (score > picked_score[min_s]) {
                picked_idx[min_s] = i;
                picked_score[min_s] = score;
            }
        }
    }

    static const rmj_vec3 face_dirs[RMJ_PT_SHADOW_FACES] = {
        { 1.0f,  0.0f,  0.0f}, {-1.0f,  0.0f,  0.0f},
        { 0.0f,  1.0f,  0.0f}, { 0.0f, -1.0f,  0.0f},
        { 0.0f,  0.0f,  1.0f}, { 0.0f,  0.0f, -1.0f}
    };
    static const rmj_vec3 face_ups[RMJ_PT_SHADOW_FACES] = {
        {0.0f, 1.0f,  0.0f}, {0.0f, 1.0f,  0.0f},
        {0.0f, 0.0f,  1.0f}, {0.0f, 0.0f, -1.0f},
        {0.0f, 1.0f,  0.0f}, {0.0f, 1.0f,  0.0f}
    };

    out->count = picked_cnt;
    for (u32 s = 0; s < picked_cnt; ++s) {
        u32 li = picked_idx[s];
        rmj_vec4 pr = clusters->lights[li].pos_radius;
        rmj_vec3 lpos = rmj_v3(pr.x, pr.y, pr.z);
        f32 far_rad = RMJ_MAX(1.5f, pr.w);
        out->light_indices[s] = (i32)li;
        out->pos_rad[s] = rmj_v4(lpos.x, lpos.y, lpos.z, far_rad);

        rmj_mat4 proj = rmj_mat4_perspective_zo(RMJ_PI * 0.5f, 1.0f, 0.1f, far_rad);
        for (u32 f = 0; f < RMJ_PT_SHADOW_FACES; ++f) {
            rmj_mat4 view = rmj_mat4_look_at(lpos, rmj_v3_add(lpos, face_dirs[f]), face_ups[f]);
            out->light_view_proj[s * RMJ_PT_SHADOW_FACES + f] = rmj_mat4_mul(proj, view);
        }
    }
}

f32 rmj_pt_shadow_sample_pcf(
    const rmj_pt_shadow_data* pt_sh,
    u32 light_idx,
    const f32* atlas_depth,
    u32 atlas_w,
    u32 atlas_h,
    rmj_vec3 world_pos,
    rmj_vec3 world_normal
) {
    if (!pt_sh || pt_sh->count == 0 || !atlas_depth || atlas_w == 0 || atlas_h == 0) return 1.0f;

    i32 slot = -1;
    for (u32 s = 0; s < pt_sh->count && s < RMJ_PT_SHADOW_MAX_LIGHTS; ++s) {
        if (pt_sh->light_indices[s] == (i32)light_idx) {
            slot = (i32)s;
            break;
        }
    }
    if (slot < 0) return 1.0f;

    rmj_vec3 lpos = rmj_v3(pt_sh->pos_rad[slot].x, pt_sh->pos_rad[slot].y, pt_sh->pos_rad[slot].z);
    rmj_vec3 to_l = rmj_v3_sub(lpos, world_pos);
    f32 d2 = rmj_v3_len_sq(to_l);
    if (d2 < 1e-6f) return 1.0f;
    rmj_vec3 ldir = rmj_v3_scale(to_l, 1.0f / sqrtf(d2));
    f32 ndotl = RMJ_CLAMP(rmj_v3_dot(rmj_v3_norm(world_normal), ldir), 0.0f, 1.0f);

    rmj_vec3 biased_pos = rmj_v3_add(world_pos, rmj_v3_scale(world_normal, 0.035f * (1.0f - ndotl) + 0.015f));
    rmj_vec3 d = rmj_v3_sub(biased_pos, lpos);
    f32 ax = fabsf(d.x), ay = fabsf(d.y), az = fabsf(d.z);
    u32 face = 0;
    if (ax >= ay && ax >= az) face = (d.x >= 0.0f) ? 0U : 1U;
    else if (ay >= ax && ay >= az) face = (d.y >= 0.0f) ? 2U : 3U;
    else face = (d.z >= 0.0f) ? 4U : 5U;

    rmj_vec4 pclip = rmj_mat4_mul_v4(
        pt_sh->light_view_proj[(u32)slot * RMJ_PT_SHADOW_FACES + face],
        rmj_v4(biased_pos.x, biased_pos.y, biased_pos.z, 1.0f)
    );
    if (pclip.w <= 1e-5f) return 1.0f;
    f32 iw = 1.0f / pclip.w;
    f32 lu = pclip.x * iw * 0.5f + 0.5f;
    f32 lv = pclip.y * iw * 0.5f + 0.5f;
    f32 lz = pclip.z * iw;
    if (lu < 0.0f || lu > 1.0f || lv < 0.0f || lv > 1.0f || lz <= 0.0f || lz >= 1.0f) return 1.0f;

    u32 fres = pt_sh->face_res ? pt_sh->face_res : RMJ_PT_SHADOW_DEFAULT_RES;
    int tx0 = (int)(face * fres);
    int ty0 = (int)((u32)slot * fres);
    int cx = tx0 + RMJ_CLAMP((int)(lu * (f32)fres), 0, (int)fres - 1);
    int cy = ty0 + RMJ_CLAMP((int)(lv * (f32)fres), 0, (int)fres - 1);

    f32 bias = RMJ_MAX(pt_sh->depth_bias * (1.0f - ndotl), 0.00008f);
    f32 sum = 0.0f;
    for (int dy = -1; dy <= 1; ++dy) {
        int sy = RMJ_CLAMP(cy + dy, ty0, ty0 + (int)fres - 1);
        if (sy >= (int)atlas_h) continue;
        for (int dx = -1; dx <= 1; ++dx) {
            int sx = RMJ_CLAMP(cx + dx, tx0, tx0 + (int)fres - 1);
            if (sx >= (int)atlas_w) continue;
            f32 map_d = atlas_depth[(size_t)sy * (size_t)atlas_w + (size_t)sx];
            sum += ((lz - bias) <= map_d) ? 1.0f : 0.0f;
        }
    }
    return sum / 9.0f;
}
