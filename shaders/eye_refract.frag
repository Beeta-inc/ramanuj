#version 460

/*
 * Digital Human Eye & Cornea Refraction Shader (T3.2).
 *
 * Implements:
 *  - Snell refraction through corneal dome (IOR ~1.376) with parallax iris lookup
 *  - Procedural radial iris stroma fibers, dark limbus ring, pupil aperture
 *  - Subtle sclera subsurface wrap diffusion
 *  - Crisp dual-lobe wet corneal specular glint (tear film + base cornea)
 *  - CSM 3x3 PCF shadow visibility & ACES filmic tonemap
 *
 * Matches rmj_eye_material_gpu_params (64B std140) in include/ramanuj/human/digital_human.h.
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
    vec4 params;
} u_frame;

layout(set = 0, binding = 1) uniform sampler2DArrayShadow u_csm_shadow;

layout(set = 1, binding = 0) uniform EyeMaterialUBO {
    vec4 iris_color_radius;  /* rgb = iris color, a = iris radius [0.05..0.5] */
    vec4 sclera_color_sss;   /* rgb = sclera color, a = sclera SSS wrap */
    vec4 refraction_params;  /* x = ior (1.376), y = iris_depth, z = cornea_rough, w = pupil_radius */
    vec4 eye_forward_limbus; /* xyz = local/world gaze forward, w = limbus darkening */
} u_eye;

layout(set = 2, binding = 0) uniform sampler2D u_iris_map;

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

void main() {
    vec3 N = safe_normalize(in_normal, vec3(0.0, 0.0, 1.0));
    vec3 V = safe_normalize(u_frame.camera_pos.xyz - in_world_pos, N);
    vec3 L = safe_normalize(-u_frame.sun_dir_intensity.xyz, vec3(0.0, 1.0, 0.0));
    vec3 H = safe_normalize(V + L, N);

    vec3 t_orth = in_tangent.xyz - N * dot(N, in_tangent.xyz);
    vec3 T = safe_normalize(t_orth, vec3(1.0, 0.0, 0.0));
    float handed = (in_tangent.w < 0.0) ? -1.0 : 1.0;
    vec3 B = safe_normalize(cross(N, T) * handed, vec3(0.0, 1.0, 0.0));

    float ior = clamp(u_eye.refraction_params.x, 1.05, 2.5);
    float iris_depth = clamp(u_eye.refraction_params.y, 0.0, 0.25);
    float cornea_rough = clamp(u_eye.refraction_params.z, 0.015, 0.35);
    float iris_rad = clamp(u_eye.iris_color_radius.a, 0.08, 0.48);
    float pupil_rad = clamp(u_eye.refraction_params.w, 0.02, iris_rad * 0.75);
    float limbus_dark = clamp(u_eye.eye_forward_limbus.w, 0.0, 1.0);

    /* Snell refraction into anterior aqueous chamber for iris parallax. */
    vec3 refr = refract(-V, N, 1.0 / ior);
    float ndotr = max(-dot(refr, N), 0.25);
    vec2 parallax_uv = vec2(dot(refr, T), dot(refr, B)) * (iris_depth / ndotr);

    vec2 centered = (in_uv0 - vec2(0.5)) - parallax_uv;
    float r = length(centered);
    float angle = atan(centered.y, centered.x);

    /* Iris vs sclera blend with subtle limbus darkening ring. */
    float iris_mask = 1.0 - smoothstep(iris_rad - 0.018, iris_rad + 0.012, r);
    float pupil_mask = 1.0 - smoothstep(pupil_rad - 0.010, pupil_rad + 0.008, r);
    float limbus_ring = exp(-pow((r - iris_rad * 0.96) / 0.022, 2.0));

    float fiber = 0.72 + 0.28 * sin(angle * 36.0 + r * 28.0) * sin(angle * 13.0 - r * 11.0);
    float collarette = smoothstep(pupil_rad, iris_rad * 0.52, r);
    vec3 iris_tex = texture(u_iris_map, in_uv0).rgb;
    vec3 iris_base = u_eye.iris_color_radius.rgb * iris_tex * fiber * mix(1.18, 0.85, collarette);
    iris_base *= (1.0 - limbus_ring * limbus_dark * 0.82);
    vec3 inner_eye = mix(iris_base, vec3(0.01, 0.01, 0.015), pupil_mask);

    vec3 sclera_base = u_eye.sclera_color_sss.rgb * in_color.rgb;
    vec3 surface_albedo = mix(sclera_base, inner_eye, iris_mask);

    /* Subsurface-wrapped diffuse on sclera; flat recessed illumination on iris. */
    float ndl = dot(N, L);
    float sss_wrap = clamp(u_eye.sclera_color_sss.a, 0.0, 0.8);
    float diff_sclera = clamp((ndl + sss_wrap) / (1.0 + sss_wrap), 0.0, 1.0);
    float diff_iris = clamp(max(ndl, 0.0) * 0.85 + 0.15, 0.0, 1.0);
    float diffuse_term = mix(diff_sclera, diff_iris, iris_mask);

    /* Corneal Fresnel F0 from IOR ((n-1)/(n+1))^2 and wet dual-lobe specular glint. */
    float f0_val = (ior - 1.0) / (ior + 1.0);
    f0_val *= f0_val;
    vec3 F = fresnel_schlick(max(dot(H, V), 0.0), vec3(f0_val));
    float d_tear = dist_ggx(N, H, max(cornea_rough * 0.65, 0.012));
    float d_cornea = dist_ggx(N, H, cornea_rough);
    float ndl_pos = max(ndl, 0.0);
    vec3 spec = (d_tear * 0.85 + d_cornea * 0.35) * F * 0.32;

    float shadow = (ndl > -0.1) ? sample_csm_shadow(in_world_pos, N, L, in_view_depth) : 0.0;
    vec3 radiance = u_frame.sun_color_exposure.rgb * u_frame.sun_dir_intensity.w;
    vec3 Lo = surface_albedo * diffuse_term * radiance * mix(0.28, 1.0, shadow)
            + spec * radiance * ndl_pos * shadow;
    vec3 ambient = surface_albedo * 0.08;
    float exposure = max(u_frame.sun_color_exposure.w, 0.01);
    out_color = vec4(linear_to_srgb(aces_tonemap((ambient + Lo) * exposure)), 1.0);
}
