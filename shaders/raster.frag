#version 450

layout(location = 0) in vec3 inNormal;
layout(location = 1) in vec4 inColor;

layout(location = 0) out vec4 outColor;

void main() {
    const vec3 lightDir = vec3(0.45, 0.75, 0.50);
    float ndotl = dot(inNormal, lightDir);
    float lit = 0.30 + (ndotl * 0.5 + 0.5);
    outColor = vec4(inColor.rgb * lit, 1.0);
}
