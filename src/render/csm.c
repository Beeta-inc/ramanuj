#include "ramanuj/render/csm.h"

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
