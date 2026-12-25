#version 460

layout(location = 0) in vec3 in_pos;
layout(location = 1) in vec3 in_normal;
layout(location = 2) in vec4 in_tangent;
layout(location = 3) in vec2 in_uv0;
layout(location = 4) in vec2 in_uv1;
layout(location = 5) in vec4 in_color;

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

layout(push_constant) uniform ObjectPC {
    mat4 world;
    mat4 normal_mat;
} pc;

layout(location = 0) out vec3 out_world_pos;
layout(location = 1) out vec3 out_normal;
layout(location = 2) out vec4 out_tangent;
layout(location = 3) out vec2 out_uv0;
layout(location = 4) out vec4 out_color;
layout(location = 5) out float out_view_depth;

vec3 safe_normalize(vec3 v, vec3 fallback) {
    float l2 = dot(v, v);
    return (l2 > 1e-12) ? (v * inversesqrt(l2)) : fallback;
}

void main() {
    vec4 wp = pc.world * vec4(in_pos, 1.0);
    vec4 vp = u_frame.view * wp;
    out_world_pos = wp.xyz;
    out_normal = safe_normalize(mat3(pc.normal_mat) * in_normal, vec3(0.0, 1.0, 0.0));
    out_tangent = vec4(safe_normalize(mat3(pc.world) * in_tangent.xyz, vec3(1.0, 0.0, 0.0)), in_tangent.w);
    out_uv0 = in_uv0;
    out_color = in_color;
    out_view_depth = -vp.z;
    gl_Position = u_frame.view_proj * wp;
}
