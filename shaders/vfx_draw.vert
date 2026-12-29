#version 460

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

struct VfxParticle {
    vec4 pos_age;       // xyz = world pos, w = age
    vec4 vel_life;      // xyz = world vel, w = lifetime (<= 0 dead)
    vec4 color;         // linear RGBA
    vec4 size_rot_seed; // x = size, y = rot rad, z = spin, w = seed
};

layout(std430, set = 1, binding = 0) readonly buffer ParticleBuffer {
    VfxParticle particles[];
};

layout(std430, set = 1, binding = 1) readonly buffer AliveIndexBuffer {
    uint alive_indices[];
};

layout(location = 0) out vec2 out_uv;
layout(location = 1) out vec4 out_color;

void main() {
    // 6-vertex billboard quad (two triangles)
    const vec2 corners[6] = vec2[6](
        vec2(-1.0, -1.0), vec2( 1.0, -1.0), vec2( 1.0,  1.0),
        vec2(-1.0, -1.0), vec2( 1.0,  1.0), vec2(-1.0,  1.0)
    );
    const vec2 uvs[6] = vec2[6](
        vec2(0.0, 0.0), vec2(1.0, 0.0), vec2(1.0, 1.0),
        vec2(0.0, 0.0), vec2(1.0, 1.0), vec2(0.0, 1.0)
    );

    uint p_idx = alive_indices[gl_InstanceIndex];
    VfxParticle p = particles[p_idx];

    vec2 c = corners[gl_VertexIndex];
    float rot = p.size_rot_seed.y;
    float cs = cos(rot);
    float sn = sin(rot);
    vec2 rc = vec2(c.x * cs - c.y * sn, c.x * sn + c.y * cs);
    float half_sz = max(p.size_rot_seed.x, 0.01) * 0.5;

    // Extract camera right/up world axes from view matrix rows
    vec3 cam_right = vec3(u_frame.view[0][0], u_frame.view[1][0], u_frame.view[2][0]);
    vec3 cam_up    = vec3(u_frame.view[0][1], u_frame.view[1][1], u_frame.view[2][1]);
    vec3 world_pos = p.pos_age.xyz + (cam_right * rc.x + cam_up * rc.y) * half_sz;

    out_uv = uvs[gl_VertexIndex];
    out_color = p.color;
    gl_Position = u_frame.view_proj * vec4(world_pos, 1.0);
}
