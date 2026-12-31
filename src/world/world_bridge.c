#include "ramanuj/world/world_bridge.h"
#include "ramanuj/core/log.h"

#include <math.h>
#include <string.h>

static bool cell_is_hole_range(const rmj_terrain_sector* t, rmj_u32 x0, rmj_u32 z0,
                               rmj_u32 x1, rmj_u32 z1) {
    if (!t->holes || t->hole_count == 0U) return false;
    rmj_u32 cells_per_edge = t->grid_size - 1U;
    bool all_holes = true;
    for (rmj_u32 cz = z0; cz < z1 && cz < cells_per_edge; ++cz) {
        for (rmj_u32 cx = x0; cx < x1 && cx < cells_per_edge; ++cx) {
            if (!t->holes[(rmj_usize)cz * (rmj_usize)cells_per_edge + (rmj_usize)cx]) {
                all_holes = false;
                break;
            }
        }
        if (!all_holes) break;
    }
    return all_holes;
}

static rmj_u32 build_axis_samples(rmj_u32 grid_size, rmj_u32 step, rmj_u32* out_coords) {
    rmj_u32 n = 0U;
    for (rmj_u32 i = 0U; i < grid_size; i += step) {
        if (out_coords) out_coords[n] = i;
        n++;
        if (i == grid_size - 1U) break;
    }
    if (n > 0U && (!out_coords || out_coords[n - 1U] != grid_size - 1U)) {
        rmj_u32 last_val = ((n - 1U) * step);
        if (last_val != grid_size - 1U) {
            if (out_coords) out_coords[n] = grid_size - 1U;
            n++;
        }
    }
    return n;
}

rmj_result rmj_world_terrain_build_mesh(const rmj_terrain_sector* terrain,
                                        const rmj_allocator* alloc,
                                        rmj_u32 lod_step,
                                        rmj_mesh_payload* out_mesh) {
    if (!terrain || !terrain->heights || !out_mesh ||
        terrain->grid_size < 2U || terrain->grid_size > RMJ_TERRAIN_MAX_GRID) {
        return RMJ_ERR_INVALID_ARG;
    }
    memset(out_mesh, 0, sizeof(*out_mesh));
    rmj_u32 step = (lod_step == 0U) ? 1U : lod_step;
    if (step > terrain->grid_size - 1U) step = terrain->grid_size - 1U;

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_u32 g = terrain->grid_size;
    rmj_u32 sample_count = build_axis_samples(g, step, NULL);
    if (sample_count < 2U) return RMJ_ERR_INVALID_ARG;

    rmj_u32* coords = (rmj_u32*)rmj_alloc_aligned(
        a, (rmj_usize)sample_count * sizeof(rmj_u32), _Alignof(rmj_u32),
        RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
    if (!coords) return RMJ_ERR_OUT_OF_MEMORY;
    (void)build_axis_samples(g, step, coords);

    rmj_usize vcount_sz = 0U;
    rmj_usize quad_sz = 0U;
    rmj_usize icount_sz = 0U;
    rmj_usize vbytes = 0U;
    rmj_usize ibytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)sample_count, (rmj_usize)sample_count, &vcount_sz) ||
        !rmj_mul_size_checked((rmj_usize)(sample_count - 1U), (rmj_usize)(sample_count - 1U), &quad_sz) ||
        !rmj_mul_size_checked(quad_sz, 6U, &icount_sz) ||
        vcount_sz > UINT32_MAX || icount_sz > UINT32_MAX ||
        !rmj_mul_size_checked(vcount_sz, sizeof(rmj_vertex), &vbytes) ||
        !rmj_mul_size_checked(icount_sz, sizeof(rmj_u32), &ibytes)) {
        rmj_free_aligned(a, coords, (rmj_usize)sample_count * sizeof(rmj_u32), RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
        return RMJ_ERR_CAPACITY;
    }

    /* Count active non-hole quads so index buffer size matches exact index_count */
    rmj_u32 active_quads = 0U;
    for (rmj_u32 rz = 0U; rz < sample_count - 1U; ++rz) {
        for (rmj_u32 rx = 0U; rx < sample_count - 1U; ++rx) {
            if (!cell_is_hole_range(terrain, coords[rx], coords[rz], coords[rx + 1U], coords[rz + 1U])) {
                active_quads++;
            }
        }
    }
    rmj_usize actual_icount = (rmj_usize)active_quads * 6U;
    rmj_usize actual_ibytes = actual_icount * sizeof(rmj_u32);

    rmj_vertex* verts = (rmj_vertex*)rmj_alloc_aligned(a, vbytes, _Alignof(rmj_vertex), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    if (!verts) {
        rmj_free_aligned(a, coords, (rmj_usize)sample_count * sizeof(rmj_u32), RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(verts, 0, vbytes);

    rmj_u32* indices = NULL;
    if (actual_ibytes > 0U) {
        indices = (rmj_u32*)rmj_alloc_aligned(a, actual_ibytes, _Alignof(rmj_u32), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        if (!indices) {
            rmj_free_aligned(a, verts, vbytes, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            rmj_free_aligned(a, coords, (rmj_usize)sample_count * sizeof(rmj_u32), RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
    }

    rmj_f32 inv_span = 1.0f / (rmj_f32)(g - 1U);
    rmj_f32 scale = terrain->height_scale;
    for (rmj_u32 rz = 0U; rz < sample_count; ++rz) {
        rmj_u32 gz = coords[rz];
        for (rmj_u32 rx = 0U; rx < sample_count; ++rx) {
            rmj_u32 gx = coords[rx];
            rmj_usize src_idx = (rmj_usize)gz * (rmj_usize)g + (rmj_usize)gx;
            rmj_usize dst_idx = (rmj_usize)rz * (rmj_usize)sample_count + (rmj_usize)rx;
            rmj_f32 lx = (rmj_f32)gx * terrain->cell_size_x;
            rmj_f32 lz = (rmj_f32)gz * terrain->cell_size_z;
            rmj_f32 ly = terrain->base_y + terrain->heights[src_idx] * scale;

            verts[dst_idx].pos = rmj_v3(lx, ly, lz);
            verts[dst_idx].normal = rmj_v3(0.0f, 0.0f, 0.0f);
            verts[dst_idx].uv = rmj_v2((rmj_f32)gx * inv_span, (rmj_f32)gz * inv_span);
            verts[dst_idx].uv1 = rmj_v2(lx, lz);
            if (terrain->splat_weights && terrain->splat_channels == 4U) {
                const rmj_u8* sw = &terrain->splat_weights[src_idx * 4U];
                verts[dst_idx].color = rmj_v4((rmj_f32)sw[0] / 255.0f, (rmj_f32)sw[1] / 255.0f,
                                              (rmj_f32)sw[2] / 255.0f, (rmj_f32)sw[3] / 255.0f);
            } else {
                verts[dst_idx].color = rmj_v4(1.0f, 1.0f, 1.0f, 1.0f);
            }
        }
    }

    rmj_u32 io = 0U;
    for (rmj_u32 rz = 0U; rz < sample_count - 1U; ++rz) {
        for (rmj_u32 rx = 0U; rx < sample_count - 1U; ++rx) {
            if (cell_is_hole_range(terrain, coords[rx], coords[rz], coords[rx + 1U], coords[rz + 1U])) {
                continue;
            }
            rmj_u32 i00 = rz * sample_count + rx;
            rmj_u32 i10 = rz * sample_count + (rx + 1U);
            rmj_u32 i01 = (rz + 1U) * sample_count + rx;
            rmj_u32 i11 = (rz + 1U) * sample_count + (rx + 1U);

            /* CCW (+Y up) exact diagonal match to rmj_phys_sample_heightfield: fx + fz <= 1.0 */
            indices[io++] = i00;
            indices[io++] = i01;
            indices[io++] = i10;
            rmj_vec3 fn0 = rmj_v3_cross(rmj_v3_sub(verts[i01].pos, verts[i00].pos),
                                        rmj_v3_sub(verts[i10].pos, verts[i00].pos));
            verts[i00].normal = rmj_v3_add(verts[i00].normal, fn0);
            verts[i01].normal = rmj_v3_add(verts[i01].normal, fn0);
            verts[i10].normal = rmj_v3_add(verts[i10].normal, fn0);

            indices[io++] = i11;
            indices[io++] = i10;
            indices[io++] = i01;
            rmj_vec3 fn1 = rmj_v3_cross(rmj_v3_sub(verts[i10].pos, verts[i11].pos),
                                        rmj_v3_sub(verts[i01].pos, verts[i11].pos));
            verts[i11].normal = rmj_v3_add(verts[i11].normal, fn1);
            verts[i10].normal = rmj_v3_add(verts[i10].normal, fn1);
            verts[i01].normal = rmj_v3_add(verts[i01].normal, fn1);
        }
    }

    for (rmj_usize i = 0U; i < vcount_sz; ++i) {
        rmj_vec3 n = rmj_v3_norm_fallback(verts[i].normal, rmj_v3(0.0f, 1.0f, 0.0f));
        verts[i].normal = n;
        rmj_vec3 tx = rmj_v3_sub(rmj_v3(1.0f, 0.0f, 0.0f), rmj_v3_scale(n, n.x));
        rmj_vec3 t = rmj_v3_norm_fallback(tx, rmj_v3(0.0f, 0.0f, 1.0f));
        verts[i].tangent = rmj_v4(t.x, t.y, t.z, 1.0f);
    }

    rmj_free_aligned(a, coords, (rmj_usize)sample_count * sizeof(rmj_u32), RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);

    out_mesh->vertices = verts;
    out_mesh->vertex_count = (rmj_u32)vcount_sz;
    out_mesh->indices = indices;
    out_mesh->index_count = io;
    out_mesh->material_id = (rmj_asset_id){ terrain->material_id };
    rmj_mesh_payload_recompute_bounds(out_mesh);
    return RMJ_OK;
}

rmj_result rmj_world_terrain_create_physics_body(rmj_physics_world* phys,
                                                 const rmj_terrain_sector* terrain,
                                                 const rmj_allocator* scratch_alloc,
                                                 rmj_vec3 local_origin,
                                                 rmj_u32 layer,
                                                 rmj_u32 mask,
                                                 rmj_phys_body_h* out_body) {
    if (!phys || !terrain || !terrain->heights || !out_body || terrain->grid_size < 2U) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_body = RMJ_PHYS_BODY_INVALID;

    if (!terrain->holes || terrain->hole_count == 0U) {
        rmj_phys_body_desc bd = RMJ_DESC_INIT(rmj_phys_body_desc);
        bd.type = RMJ_PHYS_BODY_STATIC;
        bd.position = rmj_v3(local_origin.x, local_origin.y + terrain->base_y, local_origin.z);
        bd.rotation = rmj_quat_id();
        bd.layer = layer;
        bd.mask = mask;
        bd.shape.type = RMJ_PHYS_SHAPE_HEIGHTFIELD;
        bd.shape.leaf.type = RMJ_PHYS_SHAPE_HEIGHTFIELD;
        bd.shape.leaf.local_rot = rmj_quat_id();
        bd.shape.leaf.data.heightfield.heights = terrain->heights;
        bd.shape.leaf.data.heightfield.width = terrain->grid_size;
        bd.shape.leaf.data.heightfield.depth = terrain->grid_size;
        bd.shape.leaf.data.heightfield.cell_size_x = terrain->cell_size_x;
        bd.shape.leaf.data.heightfield.cell_size_z = terrain->cell_size_z;
        bd.shape.leaf.data.heightfield.height_scale = terrain->height_scale;
        return rmj_physics_body_create(phys, &bd, out_body);
    }

    /* Hole-aware path: emit exact non-hole triangle mesh matching render & sampling */
    const rmj_allocator* sa = scratch_alloc ? scratch_alloc : rmj_memory_default_allocator();
    rmj_mesh_payload mesh;
    rmj_result r = rmj_world_terrain_build_mesh(terrain, sa, 1U, &mesh);
    if (!rmj_result_is_ok(r)) return r;
    if (mesh.index_count == 0U) {
        rmj_mesh_payload_destroy(&mesh, sa);
        return RMJ_ERR_INVALID_ARG;
    }

    rmj_usize pos_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)mesh.vertex_count, sizeof(rmj_vec3), &pos_bytes)) {
        rmj_mesh_payload_destroy(&mesh, sa);
        return RMJ_ERR_CAPACITY;
    }
    rmj_vec3* pos = (rmj_vec3*)rmj_alloc_aligned(sa, pos_bytes, _Alignof(rmj_vec3), RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
    if (!pos) {
        rmj_mesh_payload_destroy(&mesh, sa);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    for (rmj_u32 i = 0U; i < mesh.vertex_count; ++i) {
        pos[i] = mesh.vertices[i].pos;
    }

    rmj_phys_body_desc bd = RMJ_DESC_INIT(rmj_phys_body_desc);
    bd.type = RMJ_PHYS_BODY_STATIC;
    bd.position = local_origin;
    bd.rotation = rmj_quat_id();
    bd.layer = layer;
    bd.mask = mask;
    bd.shape.type = RMJ_PHYS_SHAPE_TRI_MESH;
    bd.shape.leaf.type = RMJ_PHYS_SHAPE_TRI_MESH;
    bd.shape.leaf.local_rot = rmj_quat_id();
    bd.shape.leaf.data.trimesh.vertices = pos;
    bd.shape.leaf.data.trimesh.vertex_count = mesh.vertex_count;
    bd.shape.leaf.data.trimesh.indices = mesh.indices;
    bd.shape.leaf.data.trimesh.index_count = mesh.index_count;
    r = rmj_physics_body_create(phys, &bd, out_body);

    rmj_free_aligned(sa, pos, pos_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
    rmj_mesh_payload_destroy(&mesh, sa);
    return r;
}

static bool ecs_entity_is_effective_root(const rmj_ecs_world* ecs, rmj_entity e,
                                         rmj_comp_id tid, rmj_comp_id hid) {
    if (hid == RMJ_COMP_INVALID) return true;
    const rmj_comp_hierarchy* hi = (const rmj_comp_hierarchy*)rmj_ecs_get_const(ecs, e, hid);
    if (!hi) return true;
    rmj_entity anc = hi->parent;
    rmj_u32 steps = 0U;
    while (rmj_entity_is_valid(anc) && steps++ <= 4096U) {
        if (rmj_ecs_get_const(ecs, anc, tid)) return false;
        const rmj_comp_hierarchy* ah = (const rmj_comp_hierarchy*)rmj_ecs_get_const(ecs, anc, hid);
        anc = ah ? ah->parent : RMJ_ENTITY_INVALID;
    }
    return true;
}

static rmj_result ecs_check_rebase(rmj_ecs_world* ecs, rmj_vec3 delta) {
    rmj_comp_id tid = rmj_ecs_transform_comp_id(ecs);
    if (tid == RMJ_COMP_INVALID) return RMJ_OK;
    rmj_comp_id hid = rmj_ecs_hierarchy_comp_id(ecs);

    rmj_comp_id reads[1] = { tid };
    rmj_ecs_query_desc qd = RMJ_DESC_INIT(rmj_ecs_query_desc);
    qd.read_comps = reads;
    qd.read_count = 1U;
    rmj_ecs_query_iter it;
    rmj_result r = rmj_ecs_query_begin(ecs, &qd, &it);
    if (!rmj_result_is_ok(r)) return r;

    rmj_result out = RMJ_OK;
    while (rmj_ecs_query_next(&it)) {
        const rmj_comp_transform* tr = (const rmj_comp_transform*)rmj_ecs_get_const(ecs, it.current, tid);
        if (!tr) continue;
        if (ecs_entity_is_effective_root(ecs, it.current, tid, hid)) {
            rmj_vec3 nl = rmj_v3_sub(tr->local.pos, delta);
            rmj_vec3 np = rmj_v3_sub(tr->prev_local.pos, delta);
            if (!isfinite(nl.x) || !isfinite(nl.y) || !isfinite(nl.z) ||
                !isfinite(np.x) || !isfinite(np.y) || !isfinite(np.z)) {
                out = RMJ_ERR_INVALID_ARG;
                break;
            }
        }
        if (!isfinite(tr->world.m[12] - delta.x) || !isfinite(tr->world.m[13] - delta.y) ||
            !isfinite(tr->world.m[14] - delta.z) || !isfinite(tr->prev_world.m[12] - delta.x) ||
            !isfinite(tr->prev_world.m[13] - delta.y) || !isfinite(tr->prev_world.m[14] - delta.z)) {
            out = RMJ_ERR_INVALID_ARG;
            break;
        }
    }
    rmj_ecs_query_end(&it);
    return out;
}

rmj_result rmj_world_rebase_ecs(rmj_ecs_world* ecs, rmj_vec3 delta) {
    if (!ecs || !isfinite(delta.x) || !isfinite(delta.y) || !isfinite(delta.z)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (delta.x == 0.0f && delta.y == 0.0f && delta.z == 0.0f) return RMJ_OK;

    rmj_result cr = ecs_check_rebase(ecs, delta);
    if (!rmj_result_is_ok(cr)) return cr;

    rmj_comp_id tid = rmj_ecs_transform_comp_id(ecs);
    if (tid == RMJ_COMP_INVALID) return RMJ_OK;
    rmj_comp_id hid = rmj_ecs_hierarchy_comp_id(ecs);

    rmj_comp_id writes[1] = { tid };
    rmj_ecs_query_desc qd = RMJ_DESC_INIT(rmj_ecs_query_desc);
    qd.write_comps = writes;
    qd.write_count = 1U;
    rmj_ecs_query_iter it;
    rmj_result r = rmj_ecs_query_begin(ecs, &qd, &it);
    if (!rmj_result_is_ok(r)) return r;

    while (rmj_ecs_query_next(&it)) {
        rmj_comp_transform* tr = (rmj_comp_transform*)rmj_ecs_get(ecs, it.current, tid);
        if (!tr) continue;
        if (ecs_entity_is_effective_root(ecs, it.current, tid, hid)) {
            tr->local.pos = rmj_v3_sub(tr->local.pos, delta);
            tr->prev_local.pos = rmj_v3_sub(tr->prev_local.pos, delta);
        }
        tr->world.m[12] -= delta.x;
        tr->world.m[13] -= delta.y;
        tr->world.m[14] -= delta.z;
        tr->prev_world.m[12] -= delta.x;
        tr->prev_world.m[13] -= delta.y;
        tr->prev_world.m[14] -= delta.z;
        tr->version++;
    }
    rmj_ecs_query_end(&it);
    return RMJ_OK;
}

rmj_result rmj_world_rebase_all(rmj_world_partition* wp,
                                rmj_ecs_world* ecs,
                                rmj_physics_world* phys,
                                rmj_f64 dx, rmj_f64 dy, rmj_f64 dz) {
    if (!wp || !isfinite(dx) || !isfinite(dy) || !isfinite(dz)) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_vec3 fdelta = rmj_v3((rmj_f32)dx, (rmj_f32)dy, (rmj_f32)dz);
    if (!isfinite(fdelta.x) || !isfinite(fdelta.y) || !isfinite(fdelta.z)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (fdelta.x == 0.0f && fdelta.y == 0.0f && fdelta.z == 0.0f) return RMJ_OK;

    rmj_f64 sdx = (rmj_f64)fdelta.x;
    rmj_f64 sdy = (rmj_f64)fdelta.y;
    rmj_f64 sdz = (rmj_f64)fdelta.z;

    /* Cross-subsystem pre-validation before any mutation (zero lossy rollback) */
    if (!rmj_world_can_rebase_origin(wp, sdx, sdy, sdz)) return RMJ_ERR_INVALID_ARG;
    if (phys && !rmj_physics_can_shift_origin(phys, fdelta)) return RMJ_ERR_INVALID_ARG;
    if (ecs) {
        rmj_result cr = ecs_check_rebase(ecs, fdelta);
        if (!rmj_result_is_ok(cr)) return cr;
    }

    if (phys) (void)rmj_physics_shift_origin(phys, fdelta);
    (void)rmj_world_rebase_origin(wp, sdx, sdy, sdz);
    if (ecs) (void)rmj_world_rebase_ecs(ecs, fdelta);
    return RMJ_OK;
}

/* ---- Async Terrain Disk Pager (RMJH + RMJS + GPU staging mesh) ---- */

struct rmj_world_terrain_pager {
    const rmj_allocator* alloc;
    char                 terrain_dir[RMJ_TERRAIN_PATH_CAP];
    char                 delta_dir[RMJ_SECTOR_DELTA_PATH_CAP];
    bool                 has_delta_dir;
    rmj_f64              expected_cell_size;
    rmj_u32              gpu_lod_step;
    rmj_u64              est_cpu_bytes;
    rmj_u64              est_gpu_bytes;
};

static rmj_u64 terrain_pager_estimate(rmj_sector_coord coord, rmj_sector_id id,
                                      rmj_sector_domain domain, void* user_data) {
    (void)coord; (void)id;
    const rmj_world_terrain_pager* p = (const rmj_world_terrain_pager*)user_data;
    if (!p) return 0ULL;
    if (domain == RMJ_SECTOR_DOMAIN_CPU) return p->est_cpu_bytes;
    if (domain == RMJ_SECTOR_DOMAIN_GPU) return p->est_gpu_bytes;
    return 0ULL;
}

static rmj_result terrain_pager_load(rmj_sector_load_request* req, void* user_data) {
    const rmj_world_terrain_pager* p = (const rmj_world_terrain_pager*)user_data;
    if (!req || !p) return RMJ_ERR_INVALID_ARG;
    if (req->cancel_flag && atomic_load_explicit(req->cancel_flag, memory_order_acquire)) {
        return RMJ_ERR_INVALID_STATE;
    }

    if (req->domain == RMJ_SECTOR_DOMAIN_CPU) {
        rmj_terrain_sector* t = NULL;
        rmj_result r = rmj_terrain_sector_load_dir(p->alloc, p->terrain_dir, req->coord, &t);
        if (!rmj_result_is_ok(r)) return r;
        if (req->cancel_flag && atomic_load_explicit(req->cancel_flag, memory_order_acquire)) {
            rmj_terrain_sector_destroy(t);
            return RMJ_ERR_INVALID_STATE;
        }
        if (p->expected_cell_size > 0.0 && !rmj_terrain_matches_cell_size(t, p->expected_cell_size)) {
            rmj_terrain_sector_destroy(t);
            return RMJ_ERR_CORRUPT_DATA;
        }
        if (p->has_delta_dir) {
            rmj_sector_delta_log* log = NULL;
            r = rmj_sector_delta_load_dir(p->alloc, p->delta_dir, req->coord, &log);
            if (!rmj_result_is_ok(r)) {
                rmj_terrain_sector_destroy(t);
                return r;
            }
            if (req->cancel_flag && atomic_load_explicit(req->cancel_flag, memory_order_acquire)) {
                rmj_sector_delta_log_destroy(log);
                rmj_terrain_sector_destroy(t);
                return RMJ_ERR_INVALID_STATE;
            }
            if (log->count > 0U) {
                r = rmj_sector_delta_apply_to_terrain(log, t);
            }
            rmj_sector_delta_log_destroy(log);
            if (!rmj_result_is_ok(r)) {
                rmj_terrain_sector_destroy(t);
                return r;
            }
        }
        req->out_domain_data = t;
        req->out_cpu_bytes = rmj_terrain_sector_byte_size(t);
        return RMJ_OK;
    }

    if (req->domain == RMJ_SECTOR_DOMAIN_GPU) {
        const rmj_terrain_sector* t = (const rmj_terrain_sector*)req->cpu_payload;
        if (!t) return RMJ_ERR_INVALID_STATE;
        rmj_mesh_payload* mesh = (rmj_mesh_payload*)rmj_alloc_aligned(
            p->alloc, sizeof(*mesh), _Alignof(rmj_mesh_payload), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        if (!mesh) return RMJ_ERR_OUT_OF_MEMORY;
        rmj_result r = rmj_world_terrain_build_mesh(t, p->alloc, p->gpu_lod_step, mesh);
        if (!rmj_result_is_ok(r)) {
            rmj_free_aligned(p->alloc, mesh, sizeof(*mesh), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
            return r;
        }
        req->out_domain_data = mesh;
        req->out_gpu_bytes = (rmj_u64)mesh->vertex_count * (rmj_u64)sizeof(rmj_vertex) +
                             (rmj_u64)mesh->index_count * (rmj_u64)sizeof(rmj_u32);
        return RMJ_OK;
    }

    /* PHYSICS / AI domain consumer handles caller-thread attachment via cpu_payload */
    req->out_domain_data = NULL;
    return RMJ_OK;
}

static void terrain_pager_unload(rmj_sector_coord coord, rmj_sector_id id,
                                 rmj_sector_domain domain, void* domain_data,
                                 void* user_data) {
    (void)coord; (void)id;
    const rmj_world_terrain_pager* p = (const rmj_world_terrain_pager*)user_data;
    if (!p || !domain_data) return;
    if (domain == RMJ_SECTOR_DOMAIN_CPU) {
        rmj_terrain_sector_destroy((rmj_terrain_sector*)domain_data);
    } else if (domain == RMJ_SECTOR_DOMAIN_GPU) {
        rmj_mesh_payload* mesh = (rmj_mesh_payload*)domain_data;
        rmj_mesh_payload_destroy(mesh, p->alloc);
        rmj_free_aligned(p->alloc, mesh, sizeof(*mesh), RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    }
}

rmj_result rmj_world_terrain_pager_create(const rmj_world_terrain_pager_desc* desc,
                                          rmj_world_terrain_pager** out_pager) {
    if (!desc || !out_pager || desc->struct_size < sizeof(rmj_world_terrain_pager_desc) ||
        !desc->terrain_dir || !desc->terrain_dir[0]) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_pager = NULL;
    rmj_usize tlen = strlen(desc->terrain_dir);
    if (tlen >= RMJ_TERRAIN_PATH_CAP - 36U) return RMJ_ERR_CAPACITY;
    if (!isfinite(desc->expected_cell_size) || desc->expected_cell_size < 0.0) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_usize dlen = 0U;
    if (desc->delta_dir && desc->delta_dir[0]) {
        dlen = strlen(desc->delta_dir);
        if (dlen >= RMJ_SECTOR_DELTA_PATH_CAP - 36U) return RMJ_ERR_CAPACITY;
    }

    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_world_terrain_pager* p = (rmj_world_terrain_pager*)rmj_alloc_aligned(
        a, sizeof(*p), _Alignof(rmj_world_terrain_pager), RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
    if (!p) return RMJ_ERR_OUT_OF_MEMORY;
    memset(p, 0, sizeof(*p));
    p->alloc = a;
    memcpy(p->terrain_dir, desc->terrain_dir, tlen + 1U);
    if (dlen > 0U) {
        memcpy(p->delta_dir, desc->delta_dir, dlen + 1U);
        p->has_delta_dir = true;
    }
    p->expected_cell_size = desc->expected_cell_size;
    p->gpu_lod_step = (desc->gpu_lod_step == 0U) ? 1U : desc->gpu_lod_step;
    p->est_cpu_bytes = desc->est_cpu_bytes;
    p->est_gpu_bytes = desc->est_gpu_bytes;
    *out_pager = p;
    return RMJ_OK;
}

void rmj_world_terrain_pager_destroy(rmj_world_terrain_pager* pager) {
    if (!pager) return;
    rmj_free_aligned(pager->alloc, pager, sizeof(*pager), RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
}

void rmj_world_terrain_pager_bind(rmj_world_terrain_pager* pager,
                                  rmj_world_partition_desc* wp_desc) {
    if (!pager || !wp_desc) return;
    if (pager->expected_cell_size > 0.0 && wp_desc->cell_size > 0.0) {
        rmj_f64 tol = 1e-6 * fmax(1.0, pager->expected_cell_size);
        if (fabs(wp_desc->cell_size - pager->expected_cell_size) > tol) {
            RMJ_LOGE("world", "terrain pager expected_cell_size (%.6f) != partition cell_size (%.6f)",
                     pager->expected_cell_size, wp_desc->cell_size);
            wp_desc->loader.load_fn = NULL;
            return;
        }
    }
    wp_desc->loader.load_fn = terrain_pager_load;
    wp_desc->loader.unload_fn = terrain_pager_unload;
    wp_desc->loader.user_data = pager;
    wp_desc->estimate_fn = terrain_pager_estimate;
    wp_desc->est_cpu_bytes_per_sector = pager->est_cpu_bytes;
    wp_desc->est_gpu_bytes_per_sector = pager->est_gpu_bytes;
}
