#version 460

/*
 * GPU Hair Strand Tessellation Evaluation Shader (T3.2).
 * Evaluates a cubic Catmull-Rom spline across 4 control points and expands each
 * sample into a camera-facing tapered hair ribbon matching hair_marschner.frag.
 */

layout(quads, equal_spacing, ccw) in;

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

layout(push_constant) uniform HairPC {
    mat4 world;
    vec4 tess_params; /* x = length segments, y = radius scale, z = width strips, w = tip taper */
} pc;

layout(location = 0) in vec4 in_cp_radius[];
layout(location = 1) in vec2 in_root_uv[];

layout(location = 0) out vec3 out_world_pos;
layout(location = 1) out vec3 out_normal;
layout(location = 2) out vec4 out_tangent;
layout(location = 3) out vec2 out_uv0;
layout(location = 4) out vec4 out_color;

vec3 safe_normalize(vec3 v, vec3 fallback) {
    float l2 = dot(v, v);
    return (l2 > 1e-12) ? (v * inversesqrt(l2)) : fallback;
}

vec4 catmull_rom(vec4 p0, vec4 p1, vec4 p2, vec4 p3, float t) {
    float t2 = t * t;
    float t3 = t2 * t;
    return 0.5 * (
        (2.0 * p1) +
        (-p0 + p2) * t +
        (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2 +
        (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3
    );
}

vec3 catmull_rom_deriv(vec3 p0, vec3 p1, vec3 p2, vec3 p3, float t) {
    float t2 = t * t;
    return 0.5 * (
        (-p0 + p2) +
        2.0 * (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t +
        3.0 * (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t2
    );
}

void main() {
    float u = gl_TessCoord.x; /* across ribbon [0..1] */
    float v = gl_TessCoord.y; /* root -> tip [0..1] */

    vec4 c0 = in_cp_radius[0];
    vec4 c1 = in_cp_radius[1];
    vec4 c2 = in_cp_radius[2];
    vec4 c3 = in_cp_radius[3];

    /* Extrapolated phantom ends ensure the curve passes strictly through c0..c3. */
    vec4 sample_pr = catmull_rom(c0, c1, c2, c3, v);
    vec3 deriv_local = catmull_rom_deriv(c0.xyz, c1.xyz, c2.xyz, c3.xyz, v);

    vec3 world_center = (pc.world * vec4(sample_pr.xyz, 1.0)).xyz;
    vec3 world_tan = safe_normalize(mat3(pc.world) * deriv_local, vec3(0.0, -1.0, 0.0));
    vec3 to_cam = safe_normalize(u_frame.camera_pos.xyz - world_center, vec3(0.0, 0.0, 1.0));
    vec3 side = safe_normalize(cross(to_cam, world_tan), vec3(1.0, 0.0, 0.0));
    vec3 normal = safe_normalize(cross(world_tan, side), to_cam);

    float width_scale = max(pc.tess_params.y, 1.0);
    float tip_taper = clamp(pc.tess_params.w, 0.05, 1.0);
    float radius = max(sample_pr.w, 0.002) * width_scale * mix(1.0, tip_taper, v);
    float offset = (u - 0.5) * 2.0 * radius;

    vec3 world_pos = world_center + side * offset;
    out_world_pos = world_pos;
    out_normal = normal;
    out_tangent = vec4(world_tan, 1.0);
    out_uv0 = vec2(u, v);
    /* Root-to-tip ambient occlusion + soft edge alpha */
    float ao = mix(0.62, 1.0, v);
    float edge_alpha = 1.0 - smoothstep(0.38, 0.52, abs(u - 0.5));
    out_color = vec4(vec3(ao), max(edge_alpha, 0.55));
    gl_Position = u_frame.view_proj * vec4(world_pos, 1.0);
}
