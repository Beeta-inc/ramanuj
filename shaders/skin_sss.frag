#version 460

/*
 * Digital Human Subsurface Scattering Skin Shader (T3.2).
 *
 * Implements:
 *  - Pre-integrated curvature-weighted RGB dermis wrap diffusion
 *  - Dual-lobe GGX specular (sebum oil lobe + epidermis lobe)
 *  - Thickness-modulated backlight translucency (ears/nostrils/fingers)
 *  - CSM 3x3 PCF shadow visibility & ACES filmic tonemap
 *
 * Matches rmj_skin_material_params (64B std140) in include/ramanuj/human/digital_human.h.
 */

layout(location = 0) in vec3 in_world_pos;
layout(location = 1) in vec3 in_normal;
layout(location = 2) in vec4 in_tangent;
layout(location = 3) in vec2 in_uv0;
layout(location = 4) in vec4 in_color;
layout(location = 5) in float in_view_depth;

layout(set = 0, binding = 0) uniform FrameUBO {
    mat4 view;
    mat4 view_proj;
    vec4 camera_pos;
    vec4 sun_dir_intensity;
    vec4 sun_color_exposure;
    mat4 csm_vp[4];
    vec4 csm_splits;
    vec4 params; /* x = cascade_count, y = shadow_texel_size, z = shadow_bias, w = unused */
} u_frame;

layout(set = 0, binding = 1) uniform sampler2DArrayShadow u_csm_shadow;

layout(set = 1, binding = 0) uniform SkinMaterialUBO {
    vec4 albedo_roughness;    /* rgb = base albedo, a = primary roughness */
    vec4 sss_tint_radius;     /* rgb = dermis scatter tint, a = scatter radius [0..1+] */
    vec4 spec_dual_lobe;      /* x = lobe1_weight, y = lobe2_rough, z = lobe2_weight, w = oiliness */
    vec4 translucency_params; /* x = thickness, y = translucency_power, z = melanin, w = normal_atten */
} u_skin;

layout(set = 2, binding = 0) uniform sampler2D u_albedo_map;
layout(set = 2, binding = 1) uniform sampler2D u_normal_map;
layout(set = 2, binding = 2) uniform sampler2D u_thickness_map;

layout(location = 0) out vec4 out_color;

const float PI = 3.14159265359;

vec3 safe_normalize(vec3 v, vec3 fallback) {
    float l2 = dot(v, v);
    return (l2 > 1e-12) ? (v * inversesqrt(l2)) : fallback;
}

float dist_ggx(vec3 N, vec3 H, float roughness) {
    float a = roughness * roughness;
    float a2 = a * a;
    float NdotH = max(dot(N, H), 0.0);
    float d = NdotH * NdotH * (a2 - 1.0) + 1.0;
    return a2 / max(PI * d * d, 1e-6);
}

float geom_schlick(float NdotX, float roughness) {
    float r = roughness + 1.0;
    float k = (r * r) * 0.125;
    return NdotX / max(NdotX * (1.0 - k) + k, 1e-6);
}

vec3 fresnel_schlick(float cos_theta, vec3 F0) {
    return F0 + (1.0 - F0) * pow(clamp(1.0 - cos_theta, 0.0, 1.0), 5.0);
}

vec3 aces_tonemap(vec3 x) {
    const float a = 2.51, b = 0.03, c = 2.43, d = 0.59, e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

vec3 linear_to_srgb(vec3 c) {
    vec3 lo = c * 12.92;
    vec3 hi = 1.055 * pow(max(c, vec3(0.0)), vec3(1.0 / 2.4)) - 0.055;
    return mix(lo, hi, step(vec3(0.0031308), c));
}

float sample_csm_shadow(vec3 world_pos, vec3 N, vec3 L, float view_depth) {
    int count = clamp(int(u_frame.params.x + 0.5), 0, 4);
    if (count == 0) return 1.0;
    int cascade = count - 1;
    if (count > 0 && view_depth <= u_frame.csm_splits.x) cascade = 0;
    else if (count > 1 && view_depth <= u_frame.csm_splits.y) cascade = 1;
    else if (count > 2 && view_depth <= u_frame.csm_splits.z) cascade = 2;

    float ndl = max(dot(N, L), 0.0);
    float base_bias = max(u_frame.params.z, 0.0005);
    float slope_bias = base_bias * (1.0 - ndl) * 2.0 + base_bias;
    vec4 sc = u_frame.csm_vp[cascade] * vec4(world_pos + N * slope_bias * 2.0, 1.0);
    if (sc.w <= 1e-6) return 1.0;
    vec3 proj = sc.xyz / sc.w;
    vec2 uv = proj.xy * 0.5 + 0.5;
    if (uv.x < 0.0 || uv.x > 1.0 || uv.y < 0.0 || uv.y > 1.0 || proj.z < 0.0 || proj.z > 1.0) {
        return 1.0;
    }
    float texel = u_frame.params.y;
    float ref_z = proj.z - slope_bias;
    float vis = 0.0;
    for (int oy = -1; oy <= 1; ++oy) {
        for (int ox = -1; ox <= 1; ++ox) {
            vis += texture(u_csm_shadow, vec4(uv + vec2(float(ox), float(oy)) * texel, float(cascade), ref_z));
        }
    }
    return vis * (1.0 / 9.0);
}

/* Separable-ready RGB wrap subsurface approximation mimicking skin diffusion profile. */
vec3 preintegrated_sss_diffuse(vec3 Ng, vec3 N, vec3 L, vec3 sss_tint, float radius) {
    vec3 r_wrap = clamp(sss_tint * radius * 0.85, vec3(0.0), vec3(1.0));
    float ndl_g = dot(Ng, L);
    float ndl_n = dot(N, L);
    /* Red scatters deeper than green/blue; blend geometric & micro-normal based on scatter radius. */
    vec3 ndl_mix = vec3(
        mix(ndl_n, ndl_g, clamp(r_wrap.r, 0.0, 0.85)),
        mix(ndl_n, ndl_g, clamp(r_wrap.g, 0.0, 0.65)),
        mix(ndl_n, ndl_g, clamp(r_wrap.b, 0.0, 0.45))
    );
    vec3 wrapped = clamp((ndl_mix + r_wrap) / (1.0 + r_wrap), 0.0, 1.0);
    vec3 blood_band = sss_tint * exp(-pow(ndl_g * 2.5, 2.0)) * radius * 0.28;
    return wrapped + blood_band;
}

void main() {
    vec3 Ng = safe_normalize(in_normal, vec3(0.0, 1.0, 0.0));
    vec3 N = Ng;
    vec3 t_orth = in_tangent.xyz - Ng * dot(Ng, in_tangent.xyz);
    float n_scale = clamp(u_skin.translucency_params.w, 0.0, 2.0);
    if (dot(t_orth, t_orth) > 1e-10 && n_scale > 0.0) {
        vec3 T = safe_normalize(t_orth, vec3(1.0, 0.0, 0.0));
        float handed = (in_tangent.w < 0.0) ? -1.0 : 1.0;
        vec3 B = cross(Ng, T) * handed;
        vec3 n_ts = texture(u_normal_map, in_uv0).xyz * 2.0 - 1.0;
        n_ts.xy *= n_scale;
        N = safe_normalize(T * n_ts.x + B * n_ts.y + Ng * n_ts.z, Ng);
    }

    vec3 V = safe_normalize(u_frame.camera_pos.xyz - in_world_pos, N);
    vec3 L = safe_normalize(-u_frame.sun_dir_intensity.xyz, vec3(0.0, 1.0, 0.0));
    vec3 H = safe_normalize(V + L, N);

    vec4 tex_albedo = texture(u_albedo_map, in_uv0);
    float thickness = clamp(texture(u_thickness_map, in_uv0).r * u_skin.translucency_params.x, 0.0, 1.0);
    vec3 melanin_tint = mix(vec3(1.0), vec3(0.45, 0.30, 0.22), clamp(u_skin.translucency_params.z, 0.0, 1.0));
    vec3 albedo = in_color.rgb * u_skin.albedo_roughness.rgb * tex_albedo.rgb * melanin_tint;

    float rough1 = clamp(u_skin.albedo_roughness.w, 0.04, 1.0);
    float rough2 = clamp(u_skin.spec_dual_lobe.y, 0.04, 1.0);
    float oil = clamp(u_skin.spec_dual_lobe.w, 0.0, 1.0);
    vec3 F0 = vec3(mix(0.028, 0.048, oil)); /* human epidermis IOR ~1.4 */

    float NdotL = max(dot(N, L), 0.0);
    float NdotV = max(dot(N, V), 0.0);
    float HdotV = max(dot(H, V), 0.0);

    vec3 F = fresnel_schlick(HdotV, F0);
    float s1 = dist_ggx(N, H, rough1) * geom_schlick(NdotV, rough1) * geom_schlick(NdotL, rough1);
    float s2 = dist_ggx(N, H, rough2) * geom_schlick(NdotV, rough2) * geom_schlick(NdotL, rough2);
    vec3 spec = ((s1 * u_skin.spec_dual_lobe.x + s2 * u_skin.spec_dual_lobe.z) * F)
                / max(4.0 * NdotV * NdotL, 1e-5);

    vec3 radiance = u_frame.sun_color_exposure.rgb * u_frame.sun_dir_intensity.w;
    float shadow = (dot(Ng, L) > -0.25) ? sample_csm_shadow(in_world_pos, Ng, L, in_view_depth) : 0.0;
    vec3 sss_diff = preintegrated_sss_diffuse(Ng, N, L, u_skin.sss_tint_radius.rgb, u_skin.sss_tint_radius.a);
    vec3 kD = vec3(1.0) - F;

    /* Backlight translucency for thin regions (ears, nasal wings, eyelids). */
    vec3 back_dir = safe_normalize(L + Ng * 0.35, -L);
    float back_dot = pow(clamp(dot(V, -back_dir), 0.0, 1.0), max(u_skin.translucency_params.y, 0.5));
    vec3 translucency = u_skin.sss_tint_radius.rgb * radiance * back_dot * thickness * 0.65;

    vec3 Lo = (kD * albedo / PI) * sss_diff * radiance * mix(0.25, 1.0, shadow)
            + spec * radiance * NdotL * shadow
            + translucency;
    vec3 ambient = vec3(0.05) * albedo;
    float exposure = max(u_frame.sun_color_exposure.w, 0.01);
    vec3 color = linear_to_srgb(aces_tonemap((ambient + Lo) * exposure));
    out_color = vec4(color, in_color.a * tex_albedo.a);
}
