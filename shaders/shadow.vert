#version 460

layout(location = 0) in vec3 in_pos;

layout(push_constant) uniform ShadowPC {
    mat4 light_mvp;
} pc;

void main() {
    gl_Position = pc.light_mvp * vec4(in_pos, 1.0);
}
