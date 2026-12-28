#version 460

/*
 * Digital Human Anisotropic Hair Shader (T3.2).
 *
 * Implements Marschner-inspired R (cuticle reflection), TT (transmission),
 * and TRT (internal reflection secondary glint) lobes with Beer-Lambert
 * melanin absorption tinting and hair-card alpha coverage cutout.
 *
 * Matches rmj_hair_material_params (48B std140) in include/ramanuj/human/digital_human.h.
 */

layout(location = 0) in vec3 in_world_pos;
layout(location = 1) in vec3 in_normal;
layout(location = 2) in vec4 in_tangent; /* strand tangent direction */
layout(location = 3) in vec2 in_uv0;
layout(location = 4) in vec4 in_color;

layout(set = 0, binding = 0) uniform FrameUBO {
    mat4 view;
    mat4 view_proj;
    vec4 camera_pos;
    vec4 sun_dir_intensity;
    vec4 sun_color_exposure;
    mat4 csm_vp[4];
    vec4 csm_splits;
    vec4 params;
} u_frame;

layout(set = 1, binding = 0) uniform HairMaterialUBO {
    vec4 melanin_red_rough; /* x = melanin, y = redness, z = long_rough, w = radial_rough */
    vec4 tint_shift;        /* rgb = tint multiplier, w = cuticle tilt shift */
    vec4 lobe_weights;      /* x = R, y = TT, z = TRT, w = alpha_cutoff */
} u_hair;

layout(set = 2, binding = 0) uniform sampler2D u_hair_coverage_map;

layout(location = 0) out vec4 out_color;

vec3 safe_normalize(vec3 v, vec3 fallback) {
    float l2 = dot(v, v);
    return (l2 > 1e-12) ? (v * inversesqrt(l2)) : fallback;
}

vec3 melanin_to_rgb(float melanin, float redness) {
    float m = clamp(melanin, 0.0, 1.0);
    float r = clamp(redness, 0.0, 1.0);
    float m2 = m * m * 8.0;
    float pheo = r * m * 2.5;
    vec3 sigma = vec3(
        0.419 * m2 + 0.187 * pheo,
        0.697 * m2 + 0.400 * pheo,
        1.370 * m2 + 1.050 * pheo
    );
    return exp(-sigma);
}

float kajiya_spec(vec3 T, vec3 H, float shift, float exponent) {
    vec3 Ts = safe_normalize(T + shift * in_normal, T);
    float dotTH = dot(Ts, H);
    float sinTH = sqrt(max(1.0 - dotTH * dotTH, 0.0));
    return pow(sinTH, exponent);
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

void main() {
    float alpha = texture(u_hair_coverage_map, in_uv0).a * in_color.a;
    if (alpha < u_hair.lobe_weights.w) discard;

    vec3 N = safe_normalize(in_normal, vec3(0.0, 1.0, 0.0));
    vec3 T = safe_normalize(in_tangent.xyz, vec3(0.0, 1.0, 0.0));
    vec3 V = safe_normalize(u_frame.camera_pos.xyz - in_world_pos, N);
    vec3 L = safe_normalize(-u_frame.sun_dir_intensity.xyz, vec3(0.0, 1.0, 0.0));
    vec3 H = safe_normalize(V + L, N);

    vec3 hair_col = melanin_to_rgb(u_hair.melanin_red_rough.x, u_hair.melanin_red_rough.y)
                    * u_hair.tint_shift.rgb * in_color.rgb;
    float rough = clamp(u_hair.melanin_red_rough.z, 0.04, 1.0);
    float radial_rough = clamp(u_hair.melanin_red_rough.w, 0.04, 1.0);
    float exp_r = mix(180.0, 12.0, rough);
    float exp_trt = mix(96.0, 8.0, radial_rough);
    float shift = u_hair.tint_shift.w;

    /* R (primary colorless cuticle reflection) */
    float lobe_r = kajiya_spec(T, H, -shift, exp_r) * u_hair.lobe_weights.x;
    /* TRT (shifted colored internal bounce glint) */
    float lobe_trt = kajiya_spec(T, H, shift * 1.5, exp_trt) * u_hair.lobe_weights.z;
    /* TT (forward backlit transmission through fiber) */
    float back = pow(clamp(dot(V, -L), 0.0, 1.0), 4.0);
    float lobe_tt = back * u_hair.lobe_weights.y;

    float wrap_diff = clamp((dot(N, L) + 0.35) / 1.35, 0.0, 1.0);
    vec3 radiance = u_frame.sun_color_exposure.rgb * u_frame.sun_dir_intensity.w;
    vec3 Lo = (hair_col * wrap_diff * 0.55
             + vec3(0.95) * lobe_r * 0.45
             + hair_col * (lobe_trt * 0.55 + lobe_tt * 0.65)) * radiance;
    vec3 ambient = hair_col * 0.08;
    float exposure = max(u_frame.sun_color_exposure.w, 0.01);
    out_color = vec4(linear_to_srgb(aces_tonemap((ambient + Lo) * exposure)), alpha);
}
