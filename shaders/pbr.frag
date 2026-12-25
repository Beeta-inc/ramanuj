#version 460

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

layout(set = 1, binding = 0) uniform MaterialUBO {
    vec4 base_color;
    vec4 emissive_pad;
    float metallic;
    float roughness;
    float ao;
    float normal_scale;
} u_mat;

layout(set = 2, binding = 0) uniform sampler2D u_albedo_map;
layout(set = 2, binding = 1) uniform sampler2D u_normal_map;
layout(set = 2, binding = 2) uniform sampler2D u_mr_map;
layout(set = 2, binding = 3) uniform sampler2D u_emissive_map;

layout(location = 0) out vec4 out_color;

const float PI = 3.14159265359;

float dist_ggx(vec3 N, vec3 H, float roughness) {
    float a = roughness * roughness;
    float a2 = a * a;
    float NdotH = max(dot(N, H), 0.0);
    float d = (NdotH * NdotH * (a2 - 1.0) + 1.0);
    return a2 / max(PI * d * d, 1e-6);
}

float geom_schlick(float NdotV, float roughness) {
    float r = roughness + 1.0;
    float k = (r * r) / 8.0;
    return NdotV / max(NdotV * (1.0 - k) + k, 1e-6);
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

vec3 safe_normalize(vec3 v, vec3 fallback) {
    float l2 = dot(v, v);
    return (l2 > 1e-12) ? (v * inversesqrt(l2)) : fallback;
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
            vec2 off = vec2(float(ox), float(oy)) * texel;
            vis += texture(u_csm_shadow, vec4(uv + off, float(cascade), ref_z));
        }
    }
    return vis * (1.0 / 9.0);
}

void main() {
    vec3 Ng = safe_normalize(in_normal, vec3(0.0, 1.0, 0.0));
    vec3 N = Ng;
    vec3 t_orth = in_tangent.xyz - Ng * dot(Ng, in_tangent.xyz);
    if (dot(t_orth, t_orth) > 1e-10 && u_mat.normal_scale > 0.0) {
        vec3 T = safe_normalize(t_orth, vec3(1.0, 0.0, 0.0));
        float handed = (in_tangent.w < 0.0) ? -1.0 : 1.0;
        vec3 B = cross(Ng, T) * handed;
        vec3 n_ts = texture(u_normal_map, in_uv0).xyz * 2.0 - 1.0;
        n_ts.xy *= u_mat.normal_scale;
        N = safe_normalize(T * n_ts.x + B * n_ts.y + Ng * n_ts.z, Ng);
    }

    vec3 V = safe_normalize(u_frame.camera_pos.xyz - in_world_pos, N);
    vec3 L = safe_normalize(-u_frame.sun_dir_intensity.xyz, vec3(0.0, 1.0, 0.0));
    vec3 H = safe_normalize(V + L, N);

    vec4 tex_albedo = texture(u_albedo_map, in_uv0);
    vec4 tex_mr = texture(u_mr_map, in_uv0);
    vec3 tex_emis = texture(u_emissive_map, in_uv0).rgb;

    vec3 albedo = in_color.rgb * u_mat.base_color.rgb * tex_albedo.rgb;
    float metallic = clamp(u_mat.metallic * tex_mr.b, 0.0, 1.0);
    float roughness = clamp(u_mat.roughness * tex_mr.g, 0.04, 1.0);
    vec3 F0 = mix(vec3(0.04), albedo, metallic);

    float NdotL = max(dot(N, L), 0.0);
    float NdotV = max(dot(N, V), 0.0);
    float D = dist_ggx(N, H, roughness);
    float G = geom_schlick(NdotV, roughness) * geom_schlick(NdotL, roughness);
    vec3 F = fresnel_schlick(max(dot(H, V), 0.0), F0);

    vec3 spec = (D * G * F) / max(4.0 * NdotV * NdotL, 1e-5);
    vec3 kD = (vec3(1.0) - F) * (1.0 - metallic);
    vec3 radiance = u_frame.sun_color_exposure.rgb * u_frame.sun_dir_intensity.w;
    float shadow = (max(dot(Ng, L), 0.0) > 0.0) ? sample_csm_shadow(in_world_pos, Ng, L, in_view_depth) : 0.0;
    vec3 Lo = (kD * albedo / PI + spec) * radiance * NdotL * shadow;
    vec3 ambient = vec3(0.04) * albedo * clamp(u_mat.ao, 0.0, 1.0);
    vec3 emissive = u_mat.emissive_pad.rgb * tex_emis;
    float exposure = max(u_frame.sun_color_exposure.w, 0.01);
    vec3 color = linear_to_srgb(aces_tonemap((ambient + Lo + emissive) * exposure));
    out_color = vec4(color, in_color.a * u_mat.base_color.a * tex_albedo.a);
}
