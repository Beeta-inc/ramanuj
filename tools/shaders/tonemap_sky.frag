#version 450

layout(location = 0) in vec2 vUv;
layout(location = 0) out vec4 FragColor;

layout(set = 0, binding = 0) uniform sampler2D uHdrTex;

layout(push_constant) uniform TonemapPC {
    vec4 p0; /* x=exposure, y=op_f, z=sky_enabled, w=tan_half_fov */
    vec4 p1; /* xyz=cam_fwd, w=aspect */
    vec4 p2; /* xyz=cam_right, w=fog_density */
    vec4 p3; /* xyz=cam_up, w=cloud_coverage */
    vec4 p4; /* xyz=sun_dir, w=time_sec */
    vec4 p5; /* xyz=sun_color, w=sun_intensity */
} pc;

float sky_hash21(float x, float z) {
    float h = sin(x * 127.1 + z * 311.7) * 43758.5453;
    return h - floor(h);
}

float sky_vnoise(float x, float z) {
    float ix = floor(x), iz = floor(z);
    float fx = x - ix, fz = z - iz;
    float ux = fx * fx * (3.0 - 2.0 * fx);
    float uz = fz * fz * (3.0 - 2.0 * fz);
    float a = sky_hash21(ix, iz);
    float b = sky_hash21(ix + 1.0, iz);
    float c = sky_hash21(ix, iz + 1.0);
    float d = sky_hash21(ix + 1.0, iz + 1.0);
    return a + (b - a) * ux + (c - a) * uz + (a - b - c + d) * ux * uz;
}

float sky_fbm(float x, float z) {
    float v = 0.0;
    float amp = 0.5;
    for (int i = 0; i < 3; ++i) {
        v += amp * sky_vnoise(x, z);
        x = x * 2.03 + 13.1;
        z = z * 2.07 - 7.7;
        amp *= 0.5;
    }
    return v;
}

vec3 eval_atmosphere(
    vec3 ray_dir,
    vec3 sun_dir,
    vec3 sun_color,
    float sun_intensity,
    float fog_density,
    float cloud_coverage,
    float time_sec
) {
    vec3 d = dot(ray_dir, ray_dir) > 1e-6 ? normalize(ray_dir) : vec3(0.0, 1.0, 0.0);
    vec3 sd = dot(sun_dir, sun_dir) > 1e-6 ? normalize(sun_dir) : vec3(0.45, 0.72, 0.52);

    float sun_y = sd.y;
    float day = clamp((sun_y + 0.08) / 0.42, 0.0, 1.0);
    float sunset = clamp(1.0 - abs(sun_y - 0.06) * 3.8, 0.0, 1.0) *
                   clamp((sun_y + 0.18) * 5.0, 0.0, 1.0);

    vec3 day_zen   = vec3(0.11, 0.30, 0.72);
    vec3 day_hor   = vec3(0.56, 0.75, 0.94);
    vec3 dusk_zen  = vec3(0.06, 0.09, 0.24);
    vec3 dusk_hor  = vec3(0.96, 0.46, 0.18);
    vec3 night_zen = vec3(0.008, 0.015, 0.045);
    vec3 night_hor = vec3(0.025, 0.038, 0.085);

    vec3 zenith = mix(night_zen, day_zen, day);
    zenith = mix(zenith, dusk_zen, sunset * 0.65);
    vec3 horizon = mix(night_hor, day_hor, day);
    horizon = mix(horizon, dusk_hor, sunset * 0.85);

    float up_t = clamp(d.y, 0.0, 1.0);
    float grad = pow(max(up_t, 1e-6), 0.52);
    vec3 col = mix(horizon, zenith, grad);

    if (d.y < 0.0) {
        vec3 ground_haze = horizon * 0.62;
        col = mix(horizon, ground_haze, clamp(-d.y * 3.5, 0.0, 1.0));
    }

    float haze = clamp(fog_density, 0.0, 1.0);
    if (haze > 0.005) {
        float mist = exp(-max(d.y, 0.0) * (6.0 - haze * 3.5));
        vec3 mist_col = mix(horizon, sun_color, 0.18 * day);
        col = mix(col, mist_col, clamp(mist * haze * 0.9, 0.0, 0.92));
    }

    float sun_cos = max(0.0, dot(d, sd));
    float vis_sun = clamp((sun_y + 0.06) * 10.0, 0.0, 1.0);
    if (vis_sun > 0.001 && sun_intensity > 0.01) {
        float sc_safe = max(sun_cos, 1e-6);
        float mie_broad = pow(sc_safe, 10.0) * (0.28 + 0.55 * sunset);
        float mie_tight = pow(sc_safe, 96.0) * 1.15;
        vec3 aureole_col = mix(sun_color, vec3(1.0, 0.52, 0.20), sunset * 0.7);
        col += aureole_col * ((mie_broad + mie_tight) * vis_sun * clamp(sun_intensity * 0.45, 0.2, 2.0));

        if (sun_cos > 0.9982) {
            float disc_t = clamp((sun_cos - 0.9982) / (0.9994 - 0.9982), 0.0, 1.0);
            disc_t = disc_t * disc_t * (3.0 - 2.0 * disc_t);
            col += sun_color * ((4.5 + sun_intensity * 3.5) * disc_t * vis_sun);
        }
    }

    float ccov = clamp(cloud_coverage, 0.0, 1.0);
    if (ccov > 0.02 && d.y > 0.03) {
        float proj_denom = d.y + 0.16;
        float cx = (d.x / proj_denom) * 1.65 + time_sec * 0.035;
        float cz = (d.z / proj_denom) * 1.65 + time_sec * 0.018;
        float n = sky_fbm(cx, cz);
        float thresh = 0.68 - ccov * 0.36;
        float cl_alpha = clamp((n - thresh) * 4.0, 0.0, 0.88) * clamp((d.y - 0.03) * 8.0, 0.0, 1.0);
        if (cl_alpha > 0.01) {
            vec3 cl_base = mix(vec3(0.06, 0.08, 0.13), vec3(0.92, 0.95, 1.0), day);
            cl_base = mix(cl_base, vec3(1.0, 0.62, 0.34), sunset * 0.78);
            float silver = pow(max(sun_cos, 1e-6), 14.0) * 0.9 * vis_sun;
            cl_base += sun_color * silver;
            col = mix(col, cl_base, cl_alpha);
        }
    }

    float night_vis = clamp(1.0 - day * 1.6, 0.0, 1.0);
    if (night_vis > 0.02 && d.y > 0.02) {
        float sx = floor(d.x * 260.0);
        float sy = floor(d.y * 260.0);
        float sz = floor(d.z * 260.0);
        float st = sky_hash21(sx * 1.37 + sy * 2.13, sz * 1.91 - sy * 0.73);
        if (st > 0.9965) {
            float br = ((st - 0.9965) / 0.0035) * 1.8 * night_vis;
            col += vec3(br * 0.90, br * 0.94, br);
        }
        vec3 moon_dir = -sd;
        float mcos = max(0.0, dot(d, moon_dir));
        if (mcos > 0.9985 && moon_dir.y > 0.02) {
            float mt = clamp((mcos - 0.9985) / 0.0012, 0.0, 1.0);
            col += vec3(1.1 * mt * night_vis, 1.18 * mt * night_vis, 1.35 * mt * night_vis);
        }
    }
    return col;
}

void main() {
    vec4 raw4 = texture(uHdrTex, vUv);
    vec3 hdr = raw4.rgb;
    float out_a = raw4.a;

    if (pc.p0.z > 0.5 && raw4.a < 0.5) {
        float ndc_x = 2.0 * vUv.x - 1.0;
        float ndc_y = 1.0 - 2.0 * vUv.y;
        vec3 ray_dir = normalize(
            pc.p1.xyz +
            pc.p2.xyz * (ndc_x * pc.p0.w * pc.p1.w) +
            pc.p3.xyz * (ndc_y * pc.p0.w)
        );
        hdr = eval_atmosphere(ray_dir, pc.p4.xyz, pc.p5.xyz, pc.p5.w, pc.p2.w, pc.p3.w, pc.p4.w);
        out_a = 1.0;
    }

    int op = int(pc.p0.y + 0.5);
    if (op == 2) {
        FragColor = vec4(clamp(hdr, vec3(0.0), vec3(1.0)), out_a);
        return;
    }

    vec3 x = max(hdr, vec3(0.0)) * pc.p0.x;
    vec3 tm;
    if (op == 1) {
        tm = x / (vec3(1.0) + x);
    } else {
        tm = clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), vec3(0.0), vec3(1.0));
    }
    vec3 srgb = pow(clamp(tm, vec3(1e-6), vec3(1.0)), vec3(1.0 / 2.2));
    FragColor = vec4(srgb, out_a);
}
