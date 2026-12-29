#version 460

/*
 * GPU Hair Strand Tessellation Control Shader (T3.2).
 * Emits camera-facing tapered quad ribbons along 4-CP Catmull-Rom curves.
 */

layout(vertices = 4) out;

layout(location = 0) in vec4 in_cp_radius[];
layout(location = 1) in vec2 in_root_uv[];

layout(location = 0) out vec4 out_cp_radius[];
layout(location = 1) out vec2 out_root_uv[];

layout(push_constant) uniform HairPC {
    mat4 world;
    vec4 tess_params; /* x = length segments, y = radius scale, z = width strips, w = tip taper */
} pc;

void main() {
    out_cp_radius[gl_InvocationID] = in_cp_radius[gl_InvocationID];
    out_root_uv[gl_InvocationID] = in_root_uv[gl_InvocationID];

    if (gl_InvocationID == 0) {
        float segs = clamp(pc.tess_params.x, 1.0, 32.0);
        float wstrips = clamp(pc.tess_params.z, 1.0, 4.0);
        gl_TessLevelOuter[0] = segs;
        gl_TessLevelOuter[1] = wstrips;
        gl_TessLevelOuter[2] = segs;
        gl_TessLevelOuter[3] = wstrips;
        gl_TessLevelInner[0] = wstrips;
        gl_TessLevelInner[1] = segs;
    }
}
