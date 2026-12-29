#version 460

/*
 * GPU Skeletal Skinning CSM Shadow Vertex Shader (T3.2).
 */

layout(location = 0) in vec3 in_pos;
layout(location = 6) in uvec4 in_joints;
layout(location = 7) in vec4 in_weights;

layout(set = 0, binding = 0) readonly buffer BonePalette {
    uvec4 meta; /* x = bone_count */
    mat4 mats[];
} u_bones;

layout(push_constant) uniform ShadowPC {
    mat4 light_mvp;
} pc;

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
    vec4 local_pos = compute_skin_matrix() * vec4(in_pos, 1.0);
    gl_Position = pc.light_mvp * local_pos;
}
