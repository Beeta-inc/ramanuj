#include "ramanuj/world/terrain.h"
#include "ramanuj/core/alloc.h"
#include "ramanuj/core/log.h"
#include "ramanuj/core/math_ext.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static i32 find_kernel_index(const rmj_lang_program* prog, const char* kernel_name) {
    u32 count = rmj_lang_program_kernel_count(prog);
    if (count == 0U) return -1;
    if (!kernel_name || kernel_name[0] == '\0') return 0;
    for (u32 i = 0; i < count; ++i) {
        const char* nm = rmj_lang_program_kernel_name(prog, i);
        if (nm && strcmp(nm, kernel_name) == 0) return (i32)i;
    }
    return 0;
}

static bool eval_kernel_2d(
    const rmj_lang_program* prog,
    i32 kidx,
    const char* kname,
    const rmj_lang_val* param_overrides,
    f32 wx,
    f32 wz,
    f32* out_h
) {
    u32 argc = rmj_lang_program_kernel_arg_count(prog, (u32)kidx);
    rmj_lang_val args[2];
    u32 pass_argc = 1U;
    if (argc >= 2U &&
        rmj_lang_program_kernel_arg_type(prog, (u32)kidx, 0U) == RMJ_LANG_F32 &&
        rmj_lang_program_kernel_arg_type(prog, (u32)kidx, 1U) == RMJ_LANG_F32) {
        args[0] = rmj_lang_f32(wx);
        args[1] = rmj_lang_f32(wz);
        pass_argc = 2U;
    } else if (argc >= 1U && rmj_lang_program_kernel_arg_type(prog, (u32)kidx, 0U) == RMJ_LANG_VEC3) {
        args[0] = rmj_lang_vec3(wx, 0.0f, wz);
    } else {
        args[0] = rmj_lang_vec2(wx, wz);
    }

    rmj_lang_val ret;
    if (!rmj_lang_vm_eval_kernel(prog, kname, args, pass_argc, param_overrides, &ret)) {
        return false;
    }
    if (ret.type == RMJ_LANG_I32) {
        *out_h = (f32)ret.i[0];
    } else {
        *out_h = ret.f[0];
    }
    return true;
}

static bool eval_kernel_3d(
    const rmj_lang_program* prog,
    i32 kidx,
    const char* kname,
    const rmj_lang_val* param_overrides,
    rmj_vec3 p,
    rmj_lang_val* out_ret
) {
    u32 argc = rmj_lang_program_kernel_arg_count(prog, (u32)kidx);
    rmj_lang_val args[3];
    u32 pass_argc = 1U;
    if (argc >= 3U) {
        args[0] = rmj_lang_f32(p.x);
        args[1] = rmj_lang_f32(p.y);
        args[2] = rmj_lang_f32(p.z);
        pass_argc = 3U;
    } else if (argc >= 1U && rmj_lang_program_kernel_arg_type(prog, (u32)kidx, 0U) == RMJ_LANG_VEC2) {
        args[0] = rmj_lang_vec2(p.x, p.z);
    } else {
        args[0] = rmj_lang_vec3(p.x, p.y, p.z);
    }
    return rmj_lang_vm_eval_kernel(prog, kname, args, pass_argc, param_overrides, out_ret);
}

bool rmj_terrain_eval_lang(
    rmj_map* map,
    const rmj_lang_program* prog,
    const char* kernel_name,
    const rmj_lang_val* param_overrides
) {
    if (!map || !prog || !map->terrain.heights ||
        map->terrain.grid_x < 2U || map->terrain.grid_z < 2U) {
        return false;
    }
    i32 kidx = find_kernel_index(prog, kernel_name);
    if (kidx < 0) return false;
    const char* kname = rmj_lang_program_kernel_name(prog, (u32)kidx);

    const u32 gx = map->terrain.grid_x;
    const u32 gz = map->terrain.grid_z;
    const f32 cs = map->terrain.cell_size;
    const rmj_vec3 org = map->terrain.origin;

    for (u32 z = 0; z < gz; ++z) {
        f32 wz = org.z + (f32)z * cs;
        for (u32 x = 0; x < gx; ++x) {
            f32 wx = org.x + (f32)x * cs;
            f32 h = 0.0f;
            if (!eval_kernel_2d(prog, kidx, kname, param_overrides, wx, wz, &h)) {
                return false;
            }
            if (!isfinite(h)) h = 0.0f;
            map->terrain.heights[z * gx + x] = h;
        }
    }
    rmj_map_rebuild_terrain_mesh(map);
    return true;
}

static void terrain_erode_step_cpu(
    const f32* src_h,
    f32* dst_h,
    u32 gx,
    u32 gz,
    f32 cell_size,
    const rmj_terrain_erode_params* p
) {
    const f32 cs = cell_size > 0.01f ? cell_size : 1.0f;
    const f32 rain = p->rain_strength;
    const f32 talus_tan = p->talus_tan;
    const f32 rate = p->rate;
    const f32 sed_cap = p->sediment_cap;

    for (u32 z = 0; z < gz; ++z) {
        for (u32 x = 0; x < gx; ++x) {
            const u32 idx = z * gx + x;
            const f32 h = src_h[idx];
            if (x == 0U || z == 0U || x + 1U >= gx || z + 1U >= gz) {
                dst_h[idx] = h;
                continue;
            }

            const f32 hl = src_h[z * gx + (x - 1U)];
            const f32 hr = src_h[z * gx + (x + 1U)];
            const f32 hu = src_h[(z - 1U) * gx + x];
            const f32 hd = src_h[(z + 1U) * gx + x];

            const f32 hull = src_h[(z - 1U) * gx + (x - 1U)];
            const f32 hurr = src_h[(z - 1U) * gx + (x + 1U)];
            const f32 hdll = src_h[(z + 1U) * gx + (x - 1U)];
            const f32 hdrr = src_h[(z + 1U) * gx + (x + 1U)];

            if (p->mode == RMJ_TERRAIN_ERODE_THERMAL) {
                const f32 thresh_c = cs * talus_tan;
                const f32 thresh_d = cs * 1.41421356f * talus_tan;
                f32 delta = 0.0f;
                const f32 nb_c[4] = {hl, hr, hu, hd};
                for (u32 i = 0; i < 4U; ++i) {
                    f32 diff = nb_c[i] - h;
                    f32 ad = fabsf(diff);
                    if (ad > thresh_c) {
                        f32 sgn = (diff > 0.0f) ? 1.0f : ((diff < 0.0f) ? -1.0f : 0.0f);
                        delta += sgn * (ad - thresh_c) * 0.125f * rate;
                    }
                }
                const f32 nb_d[4] = {hull, hurr, hdll, hdrr};
                for (u32 i = 0; i < 4U; ++i) {
                    f32 diff = nb_d[i] - h;
                    f32 ad = fabsf(diff);
                    if (ad > thresh_d) {
                        f32 sgn = (diff > 0.0f) ? 1.0f : ((diff < 0.0f) ? -1.0f : 0.0f);
                        delta += sgn * (ad - thresh_d) * 0.085f * rate;
                    }
                }
                dst_h[idx] = h + delta;
                continue;
            }

            const f32 gx_slope = (hr - hl) / (2.0f * cs);
            const f32 gz_slope = (hd - hu) / (2.0f * cs);
            const f32 slope = sqrtf(gx_slope * gx_slope + gz_slope * gz_slope);
            const f32 avg_n = (hl + hr + hu + hd) * 0.25f;
            const f32 avg_d = (hull + hurr + hdll + hdrr) * 0.25f;
            const f32 avg8 = avg_n * 0.7f + avg_d * 0.3f;
            const f32 lap = avg8 - h;

            f32 min_nb = hl < hr ? hl : hr;
            if (hu < min_nb) min_nb = hu;
            if (hd < min_nb) min_nb = hd;
            const f32 drop = h > min_nb ? (h - min_nb) : 0.0f;
            const f32 slope_c = RMJ_CLAMP(slope, 0.0f, 2.5f);
            const f32 den_drop = (cs * 0.25f) > 0.05f ? (cs * 0.25f) : 0.05f;
            const f32 drop_c = RMJ_CLAMP(drop / den_drop, 0.1f, 1.5f);
            const f32 erode = rain * slope_c * sed_cap * drop_c;
            const f32 deposit = rain * (lap > 0.0f ? lap : 0.0f) * rate;

            f32 h_new = h - erode * 0.12f + deposit * 0.22f;

            const f32 max_step = cs * (talus_tan > 0.45f ? talus_tan : 0.45f);
            const f32 d_avg = avg8 - h_new;
            const f32 ad_avg = fabsf(d_avg);
            if (ad_avg > max_step) {
                f32 sgn = (d_avg > 0.0f) ? 1.0f : -1.0f;
                h_new += sgn * (ad_avg - max_step) * 0.15f;
            }
            dst_h[idx] = h_new;
        }
    }
}

bool rmj_terrain_erode(
    rmj_map* map,
    rmj_rhi* rhi,
    const rmj_terrain_erode_params* params
) {
    if (!map || !map->terrain.heights ||
        map->terrain.grid_x < 3U || map->terrain.grid_z < 3U) {
        return false;
    }

    rmj_terrain_erode_params p;
    if (params) {
        p = *params;
    } else {
        p = (rmj_terrain_erode_params){
            .mode = RMJ_TERRAIN_ERODE_HYDRAULIC,
            .iterations = 32U,
            .rain_strength = 0.35f,
            .talus_tan = 0.65f,
            .rate = 0.45f,
            .sediment_cap = 0.85f,
            .force_cpu = false
        };
    }
    if (p.iterations == 0U) p.iterations = 1U;

    bool used_gpu = false;
    if (rhi && !p.force_cpu && rmj_rhi_supports_gpu_compute(rhi)) {
        rmj_gpu_terrain_erode_desc gd = {
            .grid_x = map->terrain.grid_x,
            .grid_z = map->terrain.grid_z,
            .cell_size = map->terrain.cell_size,
            .mode = (u32)p.mode,
            .iterations = p.iterations,
            .rain_strength = p.rain_strength,
            .talus_tan = p.talus_tan,
            .rate = p.rate,
            .sediment_cap = p.sediment_cap
        };
        used_gpu = rmj_rhi_dispatch_terrain_erode(rhi, map->terrain.heights, &gd);
    }

    if (!used_gpu) {
        const size_t count = (size_t)map->terrain.grid_x * (size_t)map->terrain.grid_z;
        f32* scratch_a = (f32*)rmj_alloc(RMJ_MEM_WORLD, count * sizeof(f32));
        f32* scratch_b = (f32*)rmj_alloc(RMJ_MEM_WORLD, count * sizeof(f32));
        if (!scratch_a || !scratch_b) {
            rmj_free(RMJ_MEM_WORLD, scratch_a);
            rmj_free(RMJ_MEM_WORLD, scratch_b);
            return false;
        }
        memcpy(scratch_a, map->terrain.heights, count * sizeof(f32));
        f32* cur = scratch_a;
        f32* nxt = scratch_b;
        for (u32 it = 0; it < p.iterations; ++it) {
            terrain_erode_step_cpu(cur, nxt, map->terrain.grid_x, map->terrain.grid_z,
                                   map->terrain.cell_size, &p);
            f32* tmp = cur;
            cur = nxt;
            nxt = tmp;
        }
        memcpy(map->terrain.heights, cur, count * sizeof(f32));
        rmj_free(RMJ_MEM_WORLD, scratch_a);
        rmj_free(RMJ_MEM_WORLD, scratch_b);
    }

    rmj_map_rebuild_terrain_mesh(map);
    return true;
}

bool rmj_terrain_carve_spline(
    rmj_map* map,
    const rmj_vec3* ctrl_pts,
    u32 pt_count,
    f32 road_width,
    f32 shoulder_width,
    f32 embankment_height
) {
    if (!map || !map->terrain.heights || !ctrl_pts || pt_count < 2U ||
        map->terrain.grid_x < 2U || map->terrain.grid_z < 2U) {
        return false;
    }

    const u32 segs = pt_count - 1U;
    const u32 sub = 24U;
    const u32 total_samples = segs * sub + 1U;
    rmj_vec3* samples = (rmj_vec3*)rmj_alloc(RMJ_MEM_WORLD, sizeof(rmj_vec3) * total_samples);
    if (!samples) return false;

    u32 sidx = 0U;
    for (u32 s = 0; s < segs; ++s) {
        rmj_vec3 p1 = ctrl_pts[s];
        rmj_vec3 p2 = ctrl_pts[s + 1U];
        rmj_vec3 p0 = (s > 0U) ? ctrl_pts[s - 1U]
                               : rmj_v3_sub(rmj_v3_scale(p1, 2.0f), p2);
        rmj_vec3 p3 = (s + 2U < pt_count) ? ctrl_pts[s + 2U]
                                          : rmj_v3_sub(rmj_v3_scale(p2, 2.0f), p1);
        const u32 steps = (s + 1U == segs) ? (sub + 1U) : sub;
        for (u32 k = 0; k < steps; ++k) {
            f32 t = (f32)k / (f32)sub;
            samples[sidx++] = rmj_catmull_rom_eval(p0, p1, p2, p3, t);
        }
    }

    const f32 half_road = (road_width > 0.25f ? road_width : 0.25f) * 0.5f;
    const f32 shoulder = shoulder_width > 0.0f ? shoulder_width : 0.01f;
    const f32 max_r = half_road + shoulder;
    const f32 max_r2 = max_r * max_r;

    const u32 gx = map->terrain.grid_x;
    const u32 gz = map->terrain.grid_z;
    const f32 cs = map->terrain.cell_size;
    const rmj_vec3 org = map->terrain.origin;

    for (u32 z = 0; z < gz; ++z) {
        const f32 wz = org.z + (f32)z * cs;
        for (u32 x = 0; x < gx; ++x) {
            const f32 wx = org.x + (f32)x * cs;

            f32 best_d2 = max_r2 + 1.0f;
            f32 best_y = 0.0f;
            for (u32 i = 0; i + 1U < sidx; ++i) {
                const rmj_vec3 a = samples[i];
                const rmj_vec3 b = samples[i + 1U];
                const f32 vx = b.x - a.x;
                const f32 vz = b.z - a.z;
                const f32 seg_len2 = vx * vx + vz * vz;
                f32 t = 0.0f;
                if (seg_len2 > 1e-8f) {
                    t = ((wx - a.x) * vx + (wz - a.z) * vz) / seg_len2;
                    t = RMJ_CLAMP(t, 0.0f, 1.0f);
                }
                const f32 cx = a.x + vx * t;
                const f32 cz = a.z + vz * t;
                const f32 dx = wx - cx;
                const f32 dz = wz - cz;
                const f32 d2 = dx * dx + dz * dz;
                if (d2 < best_d2) {
                    best_d2 = d2;
                    best_y = a.y + (b.y - a.y) * t;
                }
            }

            if (best_d2 < max_r2) {
                const f32 dist = sqrtf(best_d2);
                const f32 target_h = (best_y + embankment_height) - org.y;
                f32 weight = 1.0f;
                if (dist > half_road) {
                    f32 u = RMJ_CLAMP((dist - half_road) / shoulder, 0.0f, 1.0f);
                    weight = 1.0f - (u * u * (3.0f - 2.0f * u));
                }
                const u32 idx = z * gx + x;
                map->terrain.heights[idx] =
                    map->terrain.heights[idx] * (1.0f - weight) + target_h * weight;
            }
        }
    }

    rmj_free(RMJ_MEM_WORLD, samples);
    rmj_map_rebuild_terrain_mesh(map);
    return true;
}

typedef struct rmj_vec3_grow {
    rmj_vertex* verts;
    u32 count;
    u32 cap;
    u32* indices;
    u32 icount;
    u32 icap;
} rmj_mesh_builder;

static bool builder_push_vert(rmj_mesh_builder* mb, rmj_vertex v, u32* out_idx) {
    if (mb->count >= mb->cap) {
        u32 nc = mb->cap ? mb->cap * 2U : 2048U;
        rmj_vertex* nv = (rmj_vertex*)rmj_realloc(RMJ_MEM_RENDER, mb->verts, sizeof(rmj_vertex) * nc);
        if (!nv) return false;
        mb->verts = nv;
        mb->cap = nc;
    }
    *out_idx = mb->count;
    mb->verts[mb->count++] = v;
    return true;
}

static bool builder_push_tri(rmj_mesh_builder* mb, u32 a, u32 b, u32 c) {
    if (mb->icount + 3U > mb->icap) {
        u32 nc = mb->icap ? mb->icap * 2U : 4096U;
        while (nc < mb->icount + 3U) nc *= 2U;
        u32* ni = (u32*)rmj_realloc(RMJ_MEM_RENDER, mb->indices, sizeof(u32) * nc);
        if (!ni) return false;
        mb->indices = ni;
        mb->icap = nc;
    }
    mb->indices[mb->icount++] = a;
    mb->indices[mb->icount++] = b;
    mb->indices[mb->icount++] = c;
    return true;
}

static void builder_push_quad(rmj_mesh_builder* mb, u32 c0, u32 c1, u32 c2, u32 c3, bool flip) {
    if (!flip) {
        builder_push_tri(mb, c0, c1, c2);
        builder_push_tri(mb, c0, c2, c3);
    } else {
        builder_push_tri(mb, c0, c2, c1);
        builder_push_tri(mb, c0, c3, c2);
    }
}

bool rmj_terrain_build_sdf_mesh(
    const rmj_lang_program* prog,
    const char* kernel_name,
    const rmj_lang_val* param_overrides,
    rmj_aabb bounds,
    u32 nx,
    u32 ny,
    u32 nz,
    rmj_mesh_asset* out_mesh
) {
    if (!prog || !out_mesh || nx < 2U || ny < 2U || nz < 2U ||
        nx > 128U || ny > 128U || nz > 128U) {
        return false;
    }
    i32 kidx = find_kernel_index(prog, kernel_name);
    if (kidx < 0) return false;
    const char* kname = rmj_lang_program_kernel_name(prog, (u32)kidx);

    rmj_mesh_asset_free(out_mesh);

    const u32 sx = nx + 1U;
    const u32 sy = ny + 1U;
    const u32 sz = nz + 1U;
    const size_t node_total = (size_t)sx * (size_t)sy * (size_t)sz;
    const size_t cell_total = (size_t)nx * (size_t)ny * (size_t)nz;

    f32* field = (f32*)rmj_alloc(RMJ_MEM_WORLD, node_total * sizeof(f32));
    i32* cell_vid = (i32*)rmj_alloc(RMJ_MEM_WORLD, cell_total * sizeof(i32));
    if (!field || !cell_vid) {
        rmj_free(RMJ_MEM_WORLD, field);
        rmj_free(RMJ_MEM_WORLD, cell_vid);
        return false;
    }
    for (size_t i = 0; i < cell_total; ++i) cell_vid[i] = -1;

    const rmj_vec3 ext = rmj_v3_sub(bounds.max, bounds.min);
    const f32 dx = ext.x / (f32)nx;
    const f32 dy = ext.y / (f32)ny;
    const f32 dz = ext.z / (f32)nz;

    for (u32 iz = 0; iz < sz; ++iz) {
        const f32 pz = bounds.min.z + (f32)iz * dz;
        for (u32 iy = 0; iy < sy; ++iy) {
            const f32 py = bounds.min.y + (f32)iy * dy;
            for (u32 ix = 0; ix < sx; ++ix) {
                const f32 px = bounds.min.x + (f32)ix * dx;
                rmj_lang_val r;
                if (!eval_kernel_3d(prog, kidx, kname, param_overrides, rmj_v3(px, py, pz), &r)) {
                    rmj_free(RMJ_MEM_WORLD, field);
                    rmj_free(RMJ_MEM_WORLD, cell_vid);
                    return false;
                }
                field[((size_t)iz * sy + iy) * sx + ix] = r.f[0];
            }
        }
    }

    static const u32 c_off[8][3] = {
        {0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
        {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}
    };
    static const u32 e_pairs[12][2] = {
        {0, 1}, {1, 2}, {2, 3}, {3, 0},
        {4, 5}, {5, 6}, {6, 7}, {7, 4},
        {0, 4}, {1, 5}, {2, 6}, {3, 7}
    };

    rmj_mesh_builder mb;
    memset(&mb, 0, sizeof(mb));

    /* Pass 1: Surface Nets cell vertex placement on active zero-crossing cells */
    for (u32 iz = 0; iz < nz; ++iz) {
        for (u32 iy = 0; iy < ny; ++iy) {
            for (u32 ix = 0; ix < nx; ++ix) {
                f32 cv[8];
                u32 mask = 0U;
                for (u32 c = 0; c < 8U; ++c) {
                    const size_t nidx = ((size_t)(iz + c_off[c][2]) * sy + (iy + c_off[c][1])) * sx + (ix + c_off[c][0]);
                    cv[c] = field[nidx];
                    if (cv[c] < 0.0f) mask |= (1U << c);
                }
                if (mask == 0U || mask == 255U) continue;

                rmj_vec3 sum = rmj_v3(0.0f, 0.0f, 0.0f);
                u32 hits = 0U;
                for (u32 e = 0; e < 12U; ++e) {
                    u32 a = e_pairs[e][0];
                    u32 b = e_pairs[e][1];
                    if ((cv[a] < 0.0f) == (cv[b] < 0.0f)) continue;
                    f32 denom = cv[a] - cv[b];
                    f32 t = fabsf(denom) > 1e-8f ? (cv[a] / denom) : 0.5f;
                    t = RMJ_CLAMP(t, 0.0f, 1.0f);
                    f32 ex = ((f32)c_off[a][0] + ((f32)c_off[b][0] - (f32)c_off[a][0]) * t);
                    f32 ey = ((f32)c_off[a][1] + ((f32)c_off[b][1] - (f32)c_off[a][1]) * t);
                    f32 ez = ((f32)c_off[a][2] + ((f32)c_off[b][2] - (f32)c_off[a][2]) * t);
                    sum = rmj_v3_add(sum, rmj_v3(ex, ey, ez));
                    hits++;
                }
                if (hits == 0U) continue;
                rmj_vec3 local = rmj_v3_scale(sum, 1.0f / (f32)hits);
                rmj_vec3 wp = rmj_v3(
                    bounds.min.x + ((f32)ix + local.x) * dx,
                    bounds.min.y + ((f32)iy + local.y) * dy,
                    bounds.min.z + ((f32)iz + local.z) * dz
                );

                /* Normal: central finite-difference gradient on SDF scalar field (+ analytical dual3 if present) */
                const f32 hx = dx * 0.35f;
                const f32 hy = dy * 0.35f;
                const f32 hz = dz * 0.35f;
                rmj_lang_val rx0, rx1, ry0, ry1, rz0, rz1;
                rmj_vec3 nrm = rmj_v3(0.0f, 1.0f, 0.0f);
                if (eval_kernel_3d(prog, kidx, kname, param_overrides, rmj_v3(wp.x + hx, wp.y, wp.z), &rx1) &&
                    eval_kernel_3d(prog, kidx, kname, param_overrides, rmj_v3(wp.x - hx, wp.y, wp.z), &rx0) &&
                    eval_kernel_3d(prog, kidx, kname, param_overrides, rmj_v3(wp.x, wp.y + hy, wp.z), &ry1) &&
                    eval_kernel_3d(prog, kidx, kname, param_overrides, rmj_v3(wp.x, wp.y - hy, wp.z), &ry0) &&
                    eval_kernel_3d(prog, kidx, kname, param_overrides, rmj_v3(wp.x, wp.y, wp.z + hz), &rz1) &&
                    eval_kernel_3d(prog, kidx, kname, param_overrides, rmj_v3(wp.x, wp.y, wp.z - hz), &rz0)) {
                    rmj_vec3 g = rmj_v3(rx1.f[0] - rx0.f[0], ry1.f[0] - ry0.f[0], rz1.f[0] - rz0.f[0]);
                    if (rmj_v3_len_sq(g) > 1e-10f) nrm = rmj_v3_norm(g);
                }

                rmj_vertex v = {
                    .pos = wp,
                    .normal = nrm,
                    .uv = {wp.x * 0.05f, wp.z * 0.05f},
                    .color = {0.58f, 0.56f, 0.52f, 1.0f}
                };
                u32 vid = 0U;
                if (!builder_push_vert(&mb, v, &vid)) {
                    rmj_free(RMJ_MEM_RENDER, mb.verts);
                    rmj_free(RMJ_MEM_RENDER, mb.indices);
                    rmj_free(RMJ_MEM_WORLD, field);
                    rmj_free(RMJ_MEM_WORLD, cell_vid);
                    return false;
                }
                cell_vid[((size_t)iz * ny + iy) * nx + ix] = (i32)vid;
            }
        }
    }

    /* Pass 2: Emit quads on every crossing grid edge shared by 4 adjacent cells */
    #define CELL_AT(cx, cy, cz) cell_vid[((size_t)(cz) * ny + (cy)) * nx + (cx)]
    #define FIELD_AT(px, py, pz) field[((size_t)(pz) * sy + (py)) * sx + (px)]

    /* X-edges */
    for (u32 iz = 1U; iz < nz; ++iz) {
        for (u32 iy = 1U; iy < ny; ++iy) {
            for (u32 ix = 0U; ix < nx; ++ix) {
                f32 s0 = FIELD_AT(ix, iy, iz);
                f32 s1 = FIELD_AT(ix + 1U, iy, iz);
                if ((s0 < 0.0f) == (s1 < 0.0f)) continue;
                i32 c0 = CELL_AT(ix, iy - 1U, iz - 1U);
                i32 c1 = CELL_AT(ix, iy,      iz - 1U);
                i32 c2 = CELL_AT(ix, iy,      iz     );
                i32 c3 = CELL_AT(ix, iy - 1U, iz     );
                if (c0 < 0 || c1 < 0 || c2 < 0 || c3 < 0) continue;
                builder_push_quad(&mb, (u32)c0, (u32)c1, (u32)c2, (u32)c3, !(s0 < 0.0f));
            }
        }
    }

    /* Y-edges */
    for (u32 iz = 1U; iz < nz; ++iz) {
        for (u32 iy = 0U; iy < ny; ++iy) {
            for (u32 ix = 1U; ix < nx; ++ix) {
                f32 s0 = FIELD_AT(ix, iy, iz);
                f32 s1 = FIELD_AT(ix, iy + 1U, iz);
                if ((s0 < 0.0f) == (s1 < 0.0f)) continue;
                i32 c0 = CELL_AT(ix - 1U, iy, iz - 1U);
                i32 c1 = CELL_AT(ix - 1U, iy, iz     );
                i32 c2 = CELL_AT(ix,      iy, iz     );
                i32 c3 = CELL_AT(ix,      iy, iz - 1U);
                if (c0 < 0 || c1 < 0 || c2 < 0 || c3 < 0) continue;
                builder_push_quad(&mb, (u32)c0, (u32)c1, (u32)c2, (u32)c3, !(s0 < 0.0f));
            }
        }
    }

    /* Z-edges */
    for (u32 iz = 0U; iz < nz; ++iz) {
        for (u32 iy = 1U; iy < ny; ++iy) {
            for (u32 ix = 1U; ix < nx; ++ix) {
                f32 s0 = FIELD_AT(ix, iy, iz);
                f32 s1 = FIELD_AT(ix, iy, iz + 1U);
                if ((s0 < 0.0f) == (s1 < 0.0f)) continue;
                i32 c0 = CELL_AT(ix - 1U, iy - 1U, iz);
                i32 c1 = CELL_AT(ix,      iy - 1U, iz);
                i32 c2 = CELL_AT(ix,      iy,      iz);
                i32 c3 = CELL_AT(ix - 1U, iy,      iz);
                if (c0 < 0 || c1 < 0 || c2 < 0 || c3 < 0) continue;
                builder_push_quad(&mb, (u32)c0, (u32)c1, (u32)c2, (u32)c3, !(s0 < 0.0f));
            }
        }
    }

    #undef CELL_AT
    #undef FIELD_AT

    rmj_free(RMJ_MEM_WORLD, field);
    rmj_free(RMJ_MEM_WORLD, cell_vid);

    if (mb.count == 0U || mb.icount == 0U) {
        rmj_free(RMJ_MEM_RENDER, mb.verts);
        rmj_free(RMJ_MEM_RENDER, mb.indices);
        return false;
    }

    snprintf(out_mesh->name, sizeof(out_mesh->name), "SdfTerrainMesh");
    out_mesh->vertices = mb.verts;
    out_mesh->vertex_count = mb.count;
    out_mesh->indices = mb.indices;
    out_mesh->index_count = mb.icount;
    rmj_mesh_recompute_bounds(out_mesh);
    return true;
}

static f32 sample_terrain_bilinear(const rmj_terrain_data* t, f32 wx, f32 wz) {
    if (!t || !t->heights || t->grid_x < 2U || t->grid_z < 2U || t->cell_size <= 0.0f) {
        return t ? t->origin.y : 0.0f;
    }
    f32 fx = (wx - t->origin.x) / t->cell_size;
    f32 fz = (wz - t->origin.z) / t->cell_size;
    f32 max_x = (f32)(t->grid_x - 1U);
    f32 max_z = (f32)(t->grid_z - 1U);
    fx = RMJ_CLAMP(fx, 0.0f, max_x);
    fz = RMJ_CLAMP(fz, 0.0f, max_z);
    u32 ix = (u32)fx;
    u32 iz = (u32)fz;
    if (ix + 1U >= t->grid_x) ix = t->grid_x - 2U;
    if (iz + 1U >= t->grid_z) iz = t->grid_z - 2U;
    f32 tx = fx - (f32)ix;
    f32 tz = fz - (f32)iz;
    const u32 gx = t->grid_x;
    f32 h00 = t->heights[iz * gx + ix];
    f32 h10 = t->heights[iz * gx + ix + 1U];
    f32 h01 = t->heights[(iz + 1U) * gx + ix];
    f32 h11 = t->heights[(iz + 1U) * gx + ix + 1U];
    f32 hx0 = h00 + (h10 - h00) * tx;
    f32 hx1 = h01 + (h11 - h01) * tx;
    return t->origin.y + hx0 + (hx1 - hx0) * tz;
}

bool rmj_terrain_build_clipmap_mesh(
    const rmj_terrain_data* t,
    rmj_vec3 cam_pos,
    u32 ring_grid_n,
    u32 ring_count,
    f32 base_cell_size,
    rmj_mesh_asset* out_mesh
) {
    if (!out_mesh || ring_count == 0U || ring_count > 10U) return false;
    u32 N = ring_grid_n ? ring_grid_n : 32U;
    N = (N + 3U) & ~3U;
    if (N < 8U) N = 8U;
    if (N > 128U) N = 128U;

    const f32 base_cs = base_cell_size > 0.05f ? base_cell_size : 1.0f;
    rmj_mesh_asset_free(out_mesh);

    rmj_mesh_builder mb;
    memset(&mb, 0, sizeof(mb));

    const u32 vstride = N + 1U;
    const u32 quarter = N / 4U;
    const u32 three_quarter = (N * 3U) / 4U;

    for (u32 ring = 0U; ring < ring_count; ++ring) {
        const f32 cs = base_cs * (f32)(1U << ring);
        const f32 snap = cs * 2.0f;
        const f32 cx = floorf(cam_pos.x / snap + 0.5f) * snap;
        const f32 cz = floorf(cam_pos.z / snap + 0.5f) * snap;
        const f32 half_w = (f32)(N / 2U) * cs;

        const u32 base_v = mb.count;
        for (u32 z = 0U; z <= N; ++z) {
            const f32 wz = (cz - half_w) + (f32)z * cs;
            for (u32 x = 0U; x <= N; ++x) {
                const f32 wx = (cx - half_w) + (f32)x * cs;
                const f32 h = t ? sample_terrain_bilinear(t, wx, wz) : 0.0f;
                const f32 hl = t ? sample_terrain_bilinear(t, wx - cs, wz) : 0.0f;
                const f32 hr = t ? sample_terrain_bilinear(t, wx + cs, wz) : 0.0f;
                const f32 hd = t ? sample_terrain_bilinear(t, wx, wz - cs) : 0.0f;
                const f32 hu = t ? sample_terrain_bilinear(t, wx, wz + cs) : 0.0f;
                const rmj_vec3 n = rmj_v3_norm(rmj_v3(hl - hr, 2.0f * cs, hd - hu));
                const f32 ring_tint = 1.0f - (f32)ring * 0.06f;
                rmj_vertex v = {
                    .pos = {wx, h, wz},
                    .normal = n,
                    .uv = {wx * 0.02f, wz * 0.02f},
                    .color = {0.42f * ring_tint, 0.50f * ring_tint, 0.40f * ring_tint, 1.0f}
                };
                u32 unused_vid = 0U;
                if (!builder_push_vert(&mb, v, &unused_vid)) {
                    rmj_free(RMJ_MEM_RENDER, mb.verts);
                    rmj_free(RMJ_MEM_RENDER, mb.indices);
                    return false;
                }
            }
        }

        for (u32 z = 0U; z < N; ++z) {
            for (u32 x = 0U; x < N; ++x) {
                if (ring > 0U &&
                    x >= quarter && x < three_quarter &&
                    z >= quarter && z < three_quarter) {
                    continue;
                }
                const u32 a = base_v + z * vstride + x;
                const u32 b = a + 1U;
                const u32 c = a + vstride;
                const u32 d = c + 1U;
                builder_push_tri(&mb, a, c, b);
                builder_push_tri(&mb, b, c, d);
            }
        }
    }

    snprintf(out_mesh->name, sizeof(out_mesh->name), "CDLODClipmap");
    out_mesh->vertices = mb.verts;
    out_mesh->vertex_count = mb.count;
    out_mesh->indices = mb.indices;
    out_mesh->index_count = mb.icount;
    rmj_mesh_recompute_bounds(out_mesh);
    return true;
}
