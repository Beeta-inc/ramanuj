#include "ramanuj/render/clustered.h"
#include "ramanuj/render/bvh.h"

#include <math.h>
#include <string.h>

static bool sphere_intersects_aabb(rmj_vec3 center, f32 radius, rmj_vec3 bmin, rmj_vec3 bmax) {
    f32 sq_dist = 0.0f;
    if (center.x < bmin.x) { f32 d = bmin.x - center.x; sq_dist += d * d; }
    else if (center.x > bmax.x) { f32 d = center.x - bmax.x; sq_dist += d * d; }
    if (center.y < bmin.y) { f32 d = bmin.y - center.y; sq_dist += d * d; }
    else if (center.y > bmax.y) { f32 d = center.y - bmax.y; sq_dist += d * d; }
    if (center.z < bmin.z) { f32 d = bmin.z - center.z; sq_dist += d * d; }
    else if (center.z > bmax.z) { f32 d = center.z - bmax.z; sq_dist += d * d; }
    return sq_dist <= radius * radius;
}

void rmj_cluster_assign_lights(
    rmj_cluster_ssbo_data* grid,
    rmj_mat4 view,
    f32 fov_y_rad,
    f32 aspect,
    f32 near_z,
    f32 far_z,
    const rmj_pt_light* scene_lights,
    u32 scene_light_count
) {
    if (!grid) return;
    grid->cluster_x = RMJ_CLUSTER_X;
    grid->cluster_y = RMJ_CLUSTER_Y;
    grid->cluster_z = RMJ_CLUSTER_Z;
    grid->near_z = RMJ_MAX(0.05f, near_z);
    grid->far_z = RMJ_MAX(grid->near_z + 1.0f, far_z);

    u32 count = scene_lights ? RMJ_MIN(scene_light_count, RMJ_MAX_GPU_LIGHTS) : 0U;
    grid->light_count = count;

    rmj_vec3 view_pos[RMJ_MAX_GPU_LIGHTS];
    f32 influence_rad[RMJ_MAX_GPU_LIGHTS];
    for (u32 i = 0; i < count; ++i) {
        const rmj_pt_light* sl = &scene_lights[i];
        /* Influence radius scales with sqrt(intensity) so clustered cull never drops bright lights early */
        f32 max_c = RMJ_MAX(sl->color.x, RMJ_MAX(sl->color.y, sl->color.z));
        f32 eff_rad = RMJ_MAX(sl->radius * 8.0f, sqrtf(RMJ_MAX(0.1f, sl->intensity * max_c)) * 3.5f);
        eff_rad = RMJ_CLAMP(eff_rad, 1.5f, 80.0f);

        grid->lights[i].pos_radius = rmj_v4(sl->pos.x, sl->pos.y, sl->pos.z, eff_rad);
        grid->lights[i].color_intensity = rmj_v4(sl->color.x, sl->color.y, sl->color.z, sl->intensity);

        rmj_vec4 vp = rmj_mat4_mul_v4(view, rmj_v4(sl->pos.x, sl->pos.y, sl->pos.z, 1.0f));
        view_pos[i] = rmj_v3(vp.x, vp.y, -vp.z); /* Positive forward view depth */
        influence_rad[i] = eff_rad;
    }

    f32 tan_half_y = tanf(fov_y_rad * 0.5f);
    f32 tan_half_x = tan_half_y * RMJ_MAX(0.1f, aspect);
    f32 z_ratio = grid->far_z / grid->near_z;

    u32 write_cursor = 0;
    for (u32 z = 0; z < RMJ_CLUSTER_Z; ++z) {
        f32 z0 = grid->near_z * powf(z_ratio, (f32)z / (f32)RMJ_CLUSTER_Z);
        f32 z1 = grid->near_z * powf(z_ratio, (f32)(z + 1U) / (f32)RMJ_CLUSTER_Z);

        for (u32 y = 0; y < RMJ_CLUSTER_Y; ++y) {
            f32 ny0 = 1.0f - 2.0f * ((f32)(y + 1U) / (f32)RMJ_CLUSTER_Y);
            f32 ny1 = 1.0f - 2.0f * ((f32)y / (f32)RMJ_CLUSTER_Y);

            for (u32 x = 0; x < RMJ_CLUSTER_X; ++x) {
                f32 nx0 = 2.0f * ((f32)x / (f32)RMJ_CLUSTER_X) - 1.0f;
                f32 nx1 = 2.0f * ((f32)(x + 1U) / (f32)RMJ_CLUSTER_X) - 1.0f;

                /* View-space bounding AABB across near/far tile slice corners */
                f32 xs[4] = {nx0 * tan_half_x * z0, nx1 * tan_half_x * z0, nx0 * tan_half_x * z1, nx1 * tan_half_x * z1};
                f32 ys[4] = {ny0 * tan_half_y * z0, ny1 * tan_half_y * z0, ny0 * tan_half_y * z1, ny1 * tan_half_y * z1};
                rmj_vec3 bmin = {RMJ_MIN(RMJ_MIN(xs[0], xs[1]), RMJ_MIN(xs[2], xs[3])),
                                 RMJ_MIN(RMJ_MIN(ys[0], ys[1]), RMJ_MIN(ys[2], ys[3])),
                                 z0};
                rmj_vec3 bmax = {RMJ_MAX(RMJ_MAX(xs[0], xs[1]), RMJ_MAX(xs[2], xs[3])),
                                 RMJ_MAX(RMJ_MAX(ys[0], ys[1]), RMJ_MAX(ys[2], ys[3])),
                                 z1};

                u32 cell_idx = (z * RMJ_CLUSTER_Y + y) * RMJ_CLUSTER_X + x;
                grid->cells[cell_idx].offset = write_cursor;
                u32 local_cnt = 0;

                for (u32 li = 0; li < count; ++li) {
                    if (local_cnt >= RMJ_CLUSTER_MAX_LIGHTS_PER_CELL || write_cursor >= RMJ_CLUSTER_MAX_INDICES) {
                        break;
                    }
                    if (sphere_intersects_aabb(view_pos[li], influence_rad[li], bmin, bmax)) {
                        grid->light_indices[write_cursor++] = li;
                        local_cnt++;
                    }
                }
                grid->cells[cell_idx].count = local_cnt;
            }
        }
    }
    grid->total_assigned_indices = write_cursor;
}

void rmj_cluster_lookup(
    const rmj_cluster_ssbo_data* grid,
    f32 norm_x,
    f32 norm_y,
    f32 view_z_pos,
    u32* out_offset,
    u32* out_count
) {
    if (!grid || grid->light_count == 0) {
        if (out_offset) *out_offset = 0;
        if (out_count) *out_count = 0;
        return;
    }
    f32 nz = RMJ_MAX(view_z_pos, grid->near_z);
    f32 z_t = logf(nz / grid->near_z) / logf(grid->far_z / grid->near_z);
    u32 cx = (u32)RMJ_CLAMP((int)(norm_x * (f32)grid->cluster_x), 0, (int)grid->cluster_x - 1);
    u32 cy = (u32)RMJ_CLAMP((int)(norm_y * (f32)grid->cluster_y), 0, (int)grid->cluster_y - 1);
    u32 cz = (u32)RMJ_CLAMP((int)(z_t * (f32)grid->cluster_z), 0, (int)grid->cluster_z - 1);
    u32 cell_idx = (cz * grid->cluster_y + cy) * grid->cluster_x + cx;
    if (out_offset) *out_offset = grid->cells[cell_idx].offset;
    if (out_count) *out_count = grid->cells[cell_idx].count;
}

/* ============================================================================
 * Cook-Torrance GGX PBR + ACES Filmic Tonemapping
 * ============================================================================ */

static inline f32 distribution_ggx(f32 ndoth, f32 roughness) {
    f32 a = roughness * roughness;
    f32 a2 = a * a;
    f32 denom = (ndoth * ndoth * (a2 - 1.0f) + 1.0f);
    denom = RMJ_PI * denom * denom;
    return a2 / RMJ_MAX(denom, 1e-6f);
}

static inline f32 geometry_schlick_ggx(f32 ndotv, f32 roughness) {
    f32 r = roughness + 1.0f;
    f32 k = (r * r) * 0.125f;
    return ndotv / RMJ_MAX(ndotv * (1.0f - k) + k, 1e-6f);
}

static inline rmj_vec3 fresnel_schlick(f32 cos_theta, rmj_vec3 f0) {
    f32 m = RMJ_CLAMP(1.0f - cos_theta, 0.0f, 1.0f);
    f32 m2 = m * m;
    f32 factor = m2 * m2 * m;
    return rmj_v3(
        f0.x + (1.0f - f0.x) * factor,
        f0.y + (1.0f - f0.y) * factor,
        f0.z + (1.0f - f0.z) * factor
    );
}

static rmj_vec3 eval_brdf_light(
    rmj_vec3 n,
    rmj_vec3 v,
    rmj_vec3 l,
    rmj_vec3 radiance,
    rmj_vec3 albedo,
    f32 roughness,
    f32 metallic,
    rmj_vec3 f0
) {
    f32 ndotl = RMJ_MAX(rmj_v3_dot(n, l), 0.0f);
    if (ndotl <= 0.0f) return rmj_v3(0.0f, 0.0f, 0.0f);

    rmj_vec3 h = rmj_v3_norm(rmj_v3_add(v, l));
    f32 ndotv = RMJ_MAX(rmj_v3_dot(n, v), 1e-4f);
    f32 ndoth = RMJ_MAX(rmj_v3_dot(n, h), 0.0f);
    f32 hdotv = RMJ_MAX(rmj_v3_dot(h, v), 0.0f);

    f32 ndf = distribution_ggx(ndoth, roughness);
    f32 g = geometry_schlick_ggx(ndotv, roughness) * geometry_schlick_ggx(ndotl, roughness);
    rmj_vec3 F = fresnel_schlick(hdotv, f0);

    f32 spec_denom = RMJ_MAX(4.0f * ndotv * ndotl, 1e-4f);
    rmj_vec3 spec = rmj_v3_scale(F, (ndf * g) / spec_denom);

    rmj_vec3 kD = rmj_v3(
        (1.0f - F.x) * (1.0f - metallic),
        (1.0f - F.y) * (1.0f - metallic),
        (1.0f - F.z) * (1.0f - metallic)
    );
    rmj_vec3 diff = rmj_v3_scale(rmj_v3_mul(kD, albedo), 1.0f / RMJ_PI);

    return rmj_v3(
        (diff.x + spec.x) * radiance.x * ndotl,
        (diff.y + spec.y) * radiance.y * ndotl,
        (diff.z + spec.z) * radiance.z * ndotl
    );
}

rmj_vec3 rmj_pbr_eval_radiance(
    const rmj_pbr_surface* surf,
    rmj_vec3 view_dir_ws,
    f32 view_z_pos,
    f32 norm_x,
    f32 norm_y,
    const rmj_csm_data* csm,
    const f32* const shadow_depths[RMJ_CSM_MAX_CASCADES],
    const rmj_pt_shadow_data* pt_shadows,
    const f32* pt_shadow_atlas,
    u32 pt_atlas_w,
    u32 pt_atlas_h,
    const rmj_cluster_ssbo_data* clusters
) {
    if (!surf) return rmj_v3(0.0f, 0.0f, 0.0f);
    rmj_vec3 n = rmj_v3_norm(surf->world_normal);
    rmj_vec3 v = rmj_v3_norm(view_dir_ws);
    f32 rough = RMJ_CLAMP(surf->roughness, 0.045f, 1.0f);
    f32 metal = RMJ_CLAMP(surf->metallic, 0.0f, 1.0f);

    rmj_vec3 f0 = rmj_v3_lerp(rmj_v3(0.04f, 0.04f, 0.04f), surf->albedo, metal);
    rmj_vec3 lo = rmj_v3(0.0f, 0.0f, 0.0f);

    /* 1. Directional Sun + Cascaded Shadow Map PCF */
    if (csm && csm->sun_intensity > 0.0f) {
        f32 vis = rmj_csm_sample_pcf(csm, shadow_depths, surf->world_pos, n, view_z_pos);
        if (vis > 0.0f) {
            rmj_vec3 sun_rad = rmj_v3_scale(csm->sun_color, csm->sun_intensity * vis);
            lo = rmj_v3_add(lo, eval_brdf_light(n, v, csm->sun_dir, sun_rad, surf->albedo, rough, metal, f0));
        }
    }

    /* 2. Clustered Point Lights + Per-Point-Light Omnidirectional Shadows */
    if (clusters && clusters->light_count > 0) {
        u32 offset = 0, count = 0;
        rmj_cluster_lookup(clusters, norm_x, norm_y, view_z_pos, &offset, &count);
        for (u32 i = 0; i < count; ++i) {
            u32 idx = clusters->light_indices[offset + i];
            if (idx >= clusters->light_count) continue;
            const rmj_gpu_light* gl = &clusters->lights[idx];
            rmj_vec3 lpos = rmj_v3(gl->pos_radius.x, gl->pos_radius.y, gl->pos_radius.z);
            f32 eff_rad = RMJ_MAX(0.1f, gl->pos_radius.w);
            rmj_vec3 delta = rmj_v3_sub(lpos, surf->world_pos);
            f32 dist2 = rmj_v3_dot(delta, delta);
            f32 dist = sqrtf(RMJ_MAX(dist2, 1e-4f));
            if (dist >= eff_rad) continue;

            f32 win = 1.0f - powf(dist / eff_rad, 4.0f);
            win = RMJ_MAX(0.0f, win);
            win *= win;
            f32 atten = win / (dist2 + 1.0f);

            f32 pt_vis = 1.0f;
            if (pt_shadows && pt_shadow_atlas) {
                pt_vis = rmj_pt_shadow_sample_pcf(
                    pt_shadows, idx, pt_shadow_atlas, pt_atlas_w, pt_atlas_h,
                    surf->world_pos, n
                );
            }
            if (pt_vis <= 0.0f) continue;

            rmj_vec3 ldir = rmj_v3_scale(delta, 1.0f / dist);
            rmj_vec3 lrad = rmj_v3_scale(
                rmj_v3(gl->color_intensity.x, gl->color_intensity.y, gl->color_intensity.z),
                gl->color_intensity.w * atten * pt_vis
            );
            lo = rmj_v3_add(lo, eval_brdf_light(n, v, ldir, lrad, surf->albedo, rough, metal, f0));
        }
    }

    /* Hemisphere ambient IBL approximation modulated by material AO */
    f32 hemi = n.y * 0.5f + 0.5f;
    rmj_vec3 sky = rmj_v3_lerp(rmj_v3(0.05f, 0.05f, 0.06f), rmj_v3(0.14f, 0.18f, 0.25f), hemi);
    rmj_vec3 ambient = rmj_v3_scale(rmj_v3_mul(sky, surf->albedo), (1.0f - metal * 0.65f) * surf->ao);

    return rmj_v3_add(rmj_v3_add(ambient, lo), surf->emission);
}

static inline f32 aces_channel(f32 x) {
    f32 a = 2.51f;
    f32 b = 0.03f;
    f32 c = 2.43f;
    f32 d = 0.59f;
    f32 e = 0.14f;
    f32 v = (x * (a * x + b)) / (x * (c * x + d) + e);
    return RMJ_CLAMP(v, 0.0f, 1.0f);
}

rmj_vec3 rmj_tonemap_apply(rmj_vec3 hdr_linear, rmj_tonemap_op op, f32 exposure) {
    if (op == RMJ_TONEMAP_NONE) {
        return rmj_v3(
            RMJ_CLAMP(hdr_linear.x, 0.0f, 1.0f),
            RMJ_CLAMP(hdr_linear.y, 0.0f, 1.0f),
            RMJ_CLAMP(hdr_linear.z, 0.0f, 1.0f)
        );
    }

    rmj_vec3 x = rmj_v3_scale(
        rmj_v3(RMJ_MAX(0.0f, hdr_linear.x), RMJ_MAX(0.0f, hdr_linear.y), RMJ_MAX(0.0f, hdr_linear.z)),
        exposure > 0.0f ? exposure : 1.0f
    );
    rmj_vec3 mapped;
    if (op == RMJ_TONEMAP_REINHARD) {
        mapped = rmj_v3(x.x / (1.0f + x.x), x.y / (1.0f + x.y), x.z / (1.0f + x.z));
    } else {
        mapped = rmj_v3(aces_channel(x.x), aces_channel(x.y), aces_channel(x.z));
    }

    const f32 inv_gamma = 1.0f / 2.2f;
    return rmj_v3(
        powf(RMJ_CLAMP(mapped.x, 0.0f, 1.0f), inv_gamma),
        powf(RMJ_CLAMP(mapped.y, 0.0f, 1.0f), inv_gamma),
        powf(RMJ_CLAMP(mapped.z, 0.0f, 1.0f), inv_gamma)
    );
}
