#version 460

/*
 * GPU Skeletal Skinning Vertex Shader (T3.2).
 * Supports arbitrary bone counts (> 64 / > 256) via SSBO palette.
 * Output varyings match pbr.frag, skin_sss.frag, and eye_refract.frag.
 */

layout(location = 0) in vec3 in_pos;
layout(location = 1) in vec3 in_normal;
layout(location = 2) in vec4 in_tangent;
layout(location = 3) in vec2 in_uv0;
layout(location = 4) in vec2 in_uv1;
layout(location = 5) in vec4 in_color;
layout(location = 6) in uvec4 in_joints;
layout(location = 7) in vec4 in_weights;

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

layout(set = 3, binding = 0) readonly buffer BonePalette {
    uvec4 meta; /* x = bone_count */
    mat4 mats[];
} u_bones;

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

mat4 compute_skin_matrix() {
    uint bc = u_bones.meta.x;
    if (bc == 0u) return mat4(1.0);
    float wsum = 0.0;
    mat4 sm = mat4(0.0);
    for (int i = 0; i < 4; ++i) {
        float w = in_weights[i];
        uint j = in_joints[i];
        if (w > 1e-6 && j < bc) {
            sm += u_bones.mats[j] * w;
            wsum += w;
        }
    }
    return (wsum > 1e-6) ? (sm * (1.0 / wsum)) : mat4(1.0);
}

void main() {
    mat4 skin = compute_skin_matrix();
    vec4 local_pos = skin * vec4(in_pos, 1.0);
    vec3 local_nrm = mat3(skin) * in_normal;
    vec3 local_tan = mat3(skin) * in_tangent.xyz;

    vec4 wp = pc.world * local_pos;
    vec4 vp = u_frame.view * wp;
    out_world_pos = wp.xyz;
    out_normal = safe_normalize(mat3(pc.normal_mat) * local_nrm, vec3(0.0, 1.0, 0.0));
    out_tangent = vec4(safe_normalize(mat3(pc.world) * local_tan, vec3(1.0, 0.0, 0.0)), in_tangent.w);
    out_uv0 = in_uv0;
    out_color = in_color;
    out_view_depth = -vp.z;
    gl_Position = u_frame.view_proj * wp;
}
