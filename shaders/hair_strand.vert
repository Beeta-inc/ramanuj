#version 460

/*
 * GPU Hair Strand Patch Vertex Shader (T3.2).
 * Feeds 4-control-point Catmull-Rom patches into hair_strand.tesc/.tese.
 */

layout(location = 0) in vec4 in_cp_radius; /* xyz = local control point, w = radius */
layout(location = 1) in vec2 in_root_uv;   /* x = root u, y = root v */

layout(location = 0) out vec4 out_cp_radius;
layout(location = 1) out vec2 out_root_uv;

void main() {
    out_cp_radius = in_cp_radius;
    out_root_uv = in_root_uv;
}
