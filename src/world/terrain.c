#include "ramanuj/world/terrain.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/serialize/codec.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static bool f32_all_finite(const rmj_f32* arr, rmj_usize n) {
    for (rmj_usize i = 0U; i < n; ++i) {
        if (!isfinite(arr[i])) return false;
    }
    return true;
}

static rmj_usize terrain_cell_count(rmj_u32 grid_size) {
    rmj_usize c = (rmj_usize)(grid_size - 1U);
    return c * c;
}

static bool terrain_validate_desc(const rmj_terrain_sector_desc* desc, rmj_f32* out_scale) {
    if (!desc || desc->struct_size < sizeof(rmj_terrain_sector_desc)) return false;
    if (desc->grid_size < 2U || desc->grid_size > RMJ_TERRAIN_MAX_GRID) return false;
    if (!isfinite(desc->cell_size_x) || desc->cell_size_x <= 0.0f) return false;
    if (!isfinite(desc->cell_size_z) || desc->cell_size_z <= 0.0f) return false;
    if (!isfinite(desc->height_scale) || !isfinite(desc->base_y)) return false;
    if (desc->splat_channels != 0U && desc->splat_channels != 4U) return false;
    rmj_f32 scale = (desc->height_scale == 0.0f) ? 1.0f : desc->height_scale;
    rmj_usize n_verts = 0U;
    if (!rmj_mul_size_checked((rmj_usize)desc->grid_size, (rmj_usize)desc->grid_size, &n_verts)) {
        return false;
    }
    rmj_usize h_bytes = 0U;
    if (!rmj_mul_size_checked(n_verts, sizeof(rmj_f32), &h_bytes) || h_bytes > RMJ_TERRAIN_MAX_BYTES) {
        return false;
    }
    if (desc->splat_channels > 0U) {
        rmj_usize s_bytes = 0U;
        if (!rmj_mul_size_checked(n_verts, (rmj_usize)desc->splat_channels, &s_bytes) ||
            s_bytes > RMJ_TERRAIN_MAX_BYTES - h_bytes) {
            return false;
        }
    }
    if (desc->heights) {
        for (rmj_usize i = 0U; i < n_verts; ++i) {
            if (!isfinite(desc->heights[i]) || !isfinite(desc->heights[i] * scale + desc->base_y)) {
                return false;
            }
        }
    }
    if (out_scale) *out_scale = scale;
    return true;
}

void rmj_terrain_sector_recompute_bounds(rmj_terrain_sector* sector) {
    if (!sector || !sector->heights || sector->grid_size < 2U) return;
    rmj_usize n = (rmj_usize)sector->grid_size * (rmj_usize)sector->grid_size;
    rmj_f32 lo = sector->base_y + sector->heights[0] * sector->height_scale;
    rmj_f32 hi = lo;
    for (rmj_usize i = 1U; i < n; ++i) {
        rmj_f32 y = sector->base_y + sector->heights[i] * sector->height_scale;
        if (y < lo) lo = y;
        if (y > hi) hi = y;
    }
    sector->min_height = lo;
    sector->max_height = hi;
}

rmj_result rmj_terrain_sector_create(const rmj_allocator* alloc,
                                     const rmj_terrain_sector_desc* desc,
                                     rmj_terrain_sector** out_sector) {
    if (!desc || !out_sector) return RMJ_ERR_INVALID_ARG;
    *out_sector = NULL;
    rmj_f32 scale = 1.0f;
    if (!terrain_validate_desc(desc, &scale)) return RMJ_ERR_INVALID_ARG;

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_usize n_verts = (rmj_usize)desc->grid_size * (rmj_usize)desc->grid_size;
    rmj_usize n_cells = terrain_cell_count(desc->grid_size);
    rmj_usize h_bytes = n_verts * sizeof(rmj_f32);
    rmj_usize s_bytes = (desc->splat_channels > 0U) ? (n_verts * (rmj_usize)desc->splat_channels) : 0U;

    rmj_terrain_sector* s = (rmj_terrain_sector*)rmj_alloc_aligned(
        a, sizeof(*s), _Alignof(rmj_terrain_sector), RMJ_ALLOC_ASSET, RMJ_MEM_WORLD);
    if (!s) return RMJ_ERR_OUT_OF_MEMORY;
    memset(s, 0, sizeof(*s));
    s->alloc = a;
    s->coord = desc->coord;
    s->id = rmj_world_sector_id_from_coord(desc->coord);
    s->grid_size = desc->grid_size;
    s->cell_size_x = desc->cell_size_x;
    s->cell_size_z = desc->cell_size_z;
    s->height_scale = scale;
    s->base_y = desc->base_y;
    s->splat_channels = desc->splat_channels;
    s->material_id = desc->material_id;
    s->revision = desc->revision;

    s->heights = (rmj_f32*)rmj_alloc_aligned(a, h_bytes, _Alignof(rmj_f32), RMJ_ALLOC_ASSET, RMJ_MEM_WORLD);
    if (!s->heights) {
        rmj_terrain_sector_destroy(s);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    if (desc->heights) {
        memcpy(s->heights, desc->heights, h_bytes);
    } else {
        memset(s->heights, 0, h_bytes);
    }

    if (s_bytes > 0U) {
        s->splat_weights = (rmj_u8*)rmj_alloc_aligned(a, s_bytes, 16U, RMJ_ALLOC_ASSET, RMJ_MEM_WORLD);
        if (!s->splat_weights) {
            rmj_terrain_sector_destroy(s);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        if (desc->splat_weights) {
            memcpy(s->splat_weights, desc->splat_weights, s_bytes);
        } else {
            /* Default layer 0 = full weight (255, 0, 0, 0) */
            for (rmj_usize i = 0U; i < n_verts; ++i) {
                s->splat_weights[i * 4U + 0U] = 255U;
                s->splat_weights[i * 4U + 1U] = 0U;
                s->splat_weights[i * 4U + 2U] = 0U;
                s->splat_weights[i * 4U + 3U] = 0U;
            }
        }
    }

    if (desc->holes) {
        s->holes = (rmj_u8*)rmj_alloc_aligned(a, n_cells, 16U, RMJ_ALLOC_ASSET, RMJ_MEM_WORLD);
        if (!s->holes) {
            rmj_terrain_sector_destroy(s);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        rmj_u32 hc = 0U;
        for (rmj_usize i = 0U; i < n_cells; ++i) {
            s->holes[i] = desc->holes[i] ? 1U : 0U;
            if (s->holes[i]) hc++;
        }
        s->hole_count = hc;
    }

    rmj_terrain_sector_recompute_bounds(s);
    *out_sector = s;
    return RMJ_OK;
}

void rmj_terrain_sector_destroy(rmj_terrain_sector* sector) {
    if (!sector) return;
    const rmj_allocator* a = sector->alloc ? sector->alloc : rmj_memory_default_allocator();
    rmj_usize n_verts = (rmj_usize)sector->grid_size * (rmj_usize)sector->grid_size;
    if (sector->heights && n_verts > 0U) {
        rmj_free_aligned(a, sector->heights, n_verts * sizeof(rmj_f32), RMJ_ALLOC_ASSET, RMJ_MEM_WORLD);
    }
    if (sector->splat_weights && n_verts > 0U && sector->splat_channels > 0U) {
        rmj_free_aligned(a, sector->splat_weights, n_verts * (rmj_usize)sector->splat_channels,
                         RMJ_ALLOC_ASSET, RMJ_MEM_WORLD);
    }
    if (sector->holes && sector->grid_size >= 2U) {
        rmj_free_aligned(a, sector->holes, terrain_cell_count(sector->grid_size),
                         RMJ_ALLOC_ASSET, RMJ_MEM_WORLD);
    }
    rmj_free_aligned(a, sector, sizeof(*sector), RMJ_ALLOC_ASSET, RMJ_MEM_WORLD);
}

rmj_result rmj_terrain_sector_clone(const rmj_allocator* alloc,
                                    const rmj_terrain_sector* src,
                                    rmj_terrain_sector** out_sector) {
    if (!src || !out_sector) return RMJ_ERR_INVALID_ARG;
    rmj_terrain_sector_desc d = RMJ_DESC_INIT(rmj_terrain_sector_desc);
    d.coord = src->coord;
    d.grid_size = src->grid_size;
    d.cell_size_x = src->cell_size_x;
    d.cell_size_z = src->cell_size_z;
    d.height_scale = src->height_scale;
    d.base_y = src->base_y;
    d.splat_channels = src->splat_channels;
    d.material_id = src->material_id;
    d.revision = src->revision;
    d.heights = src->heights;
    d.splat_weights = src->splat_weights;
    d.holes = src->holes;
    return rmj_terrain_sector_create(alloc, &d, out_sector);
}

rmj_u64 rmj_terrain_sector_byte_size(const rmj_terrain_sector* sector) {
    if (!sector || sector->grid_size < 2U) return 0ULL;
    rmj_u64 n_verts = (rmj_u64)sector->grid_size * (rmj_u64)sector->grid_size;
    rmj_u64 bytes = (rmj_u64)sizeof(*sector);
    bytes += n_verts * (rmj_u64)sizeof(rmj_f32);
    if (sector->splat_weights && sector->splat_channels > 0U) {
        bytes += n_verts * (rmj_u64)sector->splat_channels;
    }
    if (sector->holes) {
        rmj_u64 c = (rmj_u64)(sector->grid_size - 1U);
        bytes += c * c;
    }
    return bytes;
}

rmj_result rmj_terrain_sector_local_aabb(const rmj_terrain_sector* sector,
                                         rmj_f64 origin_x, rmj_f64 origin_y, rmj_f64 origin_z,
                                         rmj_aabb* out_aabb) {
    if (!sector || !out_aabb || sector->grid_size < 2U ||
        !isfinite(origin_x) || !isfinite(origin_y) || !isfinite(origin_z)) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_f64 span_x = (rmj_f64)(sector->grid_size - 1U) * (rmj_f64)sector->cell_size_x;
    rmj_f64 span_z = (rmj_f64)(sector->grid_size - 1U) * (rmj_f64)sector->cell_size_z;
    rmj_f64 min_x = (rmj_f64)sector->coord.x * span_x - origin_x;
    rmj_f64 min_z = (rmj_f64)sector->coord.z * span_z - origin_z;
    rmj_f64 max_x = min_x + span_x;
    rmj_f64 max_z = min_z + span_z;
    rmj_f64 min_y = (rmj_f64)sector->min_height - origin_y;
    rmj_f64 max_y = (rmj_f64)sector->max_height - origin_y;
    if (!isfinite(min_x) || !isfinite(max_x) || !isfinite(min_y) ||
        !isfinite(max_y) || !isfinite(min_z) || !isfinite(max_z)) {
        return RMJ_ERR_INVALID_ARG;
    }
    out_aabb->min = rmj_v3((rmj_f32)min_x, (rmj_f32)min_y, (rmj_f32)min_z);
    out_aabb->max = rmj_v3((rmj_f32)max_x, (rmj_f32)max_y, (rmj_f32)max_z);
    if (!isfinite(out_aabb->min.x) || !isfinite(out_aabb->min.y) || !isfinite(out_aabb->min.z) ||
        !isfinite(out_aabb->max.x) || !isfinite(out_aabb->max.y) || !isfinite(out_aabb->max.z)) {
        return RMJ_ERR_INVALID_ARG;
    }
    return RMJ_OK;
}

bool rmj_terrain_sector_sample(const rmj_terrain_sector* sector,
                               rmj_f32 local_x, rmj_f32 local_z,
                               rmj_f32* out_height, rmj_vec3* out_normal) {
    if (!sector || !sector->heights || sector->grid_size < 2U ||
        !isfinite(local_x) || !isfinite(local_z)) {
        return false;
    }
    rmj_f32 scale = (sector->height_scale == 0.0f) ? 1.0f : sector->height_scale;
    rmj_f32 lx = local_x / sector->cell_size_x;
    rmj_f32 lz = local_z / sector->cell_size_z;
    if (!isfinite(lx) || !isfinite(lz)) return false;

    rmj_f32 max_idx = (rmj_f32)(sector->grid_size - 1U);
    if (lx < 0.0f || lz < 0.0f || lx > max_idx || lz > max_idx) return false;

    rmj_u32 ix = (rmj_u32)lx;
    rmj_u32 iz = (rmj_u32)lz;
    if (ix >= sector->grid_size - 1U) ix = sector->grid_size - 2U;
    if (iz >= sector->grid_size - 1U) iz = sector->grid_size - 2U;

    if (sector->holes && sector->holes[(rmj_usize)iz * (rmj_usize)(sector->grid_size - 1U) + (rmj_usize)ix]) {
        return false;
    }

    rmj_f32 fx = lx - (rmj_f32)ix;
    rmj_f32 fz = lz - (rmj_f32)iz;

    rmj_u32 w = sector->grid_size;
    rmj_f32 h00 = sector->heights[(rmj_usize)iz * (rmj_usize)w + (rmj_usize)ix] * scale;
    rmj_f32 h10 = sector->heights[(rmj_usize)iz * (rmj_usize)w + (rmj_usize)(ix + 1U)] * scale;
    rmj_f32 h01 = sector->heights[(rmj_usize)(iz + 1U) * (rmj_usize)w + (rmj_usize)ix] * scale;
    rmj_f32 h11 = sector->heights[(rmj_usize)(iz + 1U) * (rmj_usize)w + (rmj_usize)(ix + 1U)] * scale;
    if (!isfinite(h00) || !isfinite(h10) || !isfinite(h01) || !isfinite(h11)) return false;

    rmj_f32 h = 0.0f;
    rmj_vec3 n;
    /* Exact match to rmj_phys_sample_heightfield() triangulation & normal winding */
    if (fx + fz <= 1.0f) {
        h = h00 + fx * (h10 - h00) + fz * (h01 - h00);
        rmj_vec3 e1 = rmj_v3(sector->cell_size_x, h10 - h00, 0.0f);
        rmj_vec3 e2 = rmj_v3(0.0f, h01 - h00, sector->cell_size_z);
        n = rmj_v3_cross(e2, e1);
    } else {
        rmj_f32 u = 1.0f - fx;
        rmj_f32 v = 1.0f - fz;
        h = h11 + u * (h01 - h11) + v * (h10 - h11);
        rmj_vec3 e1 = rmj_v3(-sector->cell_size_x, h01 - h11, 0.0f);
        rmj_vec3 e2 = rmj_v3(0.0f, h10 - h11, -sector->cell_size_z);
        n = rmj_v3_cross(e2, e1);
    }
    if (n.y < 0.0f) n = rmj_v3_neg(n);
    if (out_height) *out_height = sector->base_y + h;
    if (out_normal) *out_normal = rmj_v3_norm_fallback(n, rmj_v3(0.0f, 1.0f, 0.0f));
    return true;
}

rmj_result rmj_terrain_sector_set_height(rmj_terrain_sector* sector,
                                         rmj_u32 gx, rmj_u32 gz, rmj_f32 raw_height) {
    if (!sector || !sector->heights || gx >= sector->grid_size || gz >= sector->grid_size) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!isfinite(raw_height) || !isfinite(sector->base_y + raw_height * sector->height_scale)) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_usize idx = (rmj_usize)gz * (rmj_usize)sector->grid_size + (rmj_usize)gx;
    sector->heights[idx] = raw_height;
    sector->revision++;
    rmj_terrain_sector_recompute_bounds(sector);
    return RMJ_OK;
}

rmj_result rmj_terrain_sector_apply_height_delta(rmj_terrain_sector* sector,
                                                 rmj_u32 gx, rmj_u32 gz, rmj_f32 delta_raw) {
    if (!sector || !sector->heights || gx >= sector->grid_size || gz >= sector->grid_size ||
        !isfinite(delta_raw)) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_usize idx = (rmj_usize)gz * (rmj_usize)sector->grid_size + (rmj_usize)gx;
    rmj_f32 next = sector->heights[idx] + delta_raw;
    if (!isfinite(next) || !isfinite(sector->base_y + next * sector->height_scale)) {
        return RMJ_ERR_INVALID_ARG;
    }
    sector->heights[idx] = next;
    sector->revision++;
    rmj_terrain_sector_recompute_bounds(sector);
    return RMJ_OK;
}

rmj_result rmj_terrain_sector_set_hole(rmj_terrain_sector* sector,
                                       rmj_u32 cx, rmj_u32 cz, bool is_hole) {
    if (!sector || sector->grid_size < 2U || cx >= sector->grid_size - 1U || cz >= sector->grid_size - 1U) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!sector->holes) {
        if (!is_hole) return RMJ_OK;
        const rmj_allocator* a = sector->alloc ? sector->alloc : rmj_memory_default_allocator();
        rmj_usize n_cells = terrain_cell_count(sector->grid_size);
        sector->holes = (rmj_u8*)rmj_alloc_aligned(a, n_cells, 16U, RMJ_ALLOC_ASSET, RMJ_MEM_WORLD);
        if (!sector->holes) return RMJ_ERR_OUT_OF_MEMORY;
        memset(sector->holes, 0, n_cells);
        sector->hole_count = 0U;
    }
    rmj_usize idx = (rmj_usize)cz * (rmj_usize)(sector->grid_size - 1U) + (rmj_usize)cx;
    rmj_u8 nv = is_hole ? 1U : 0U;
    if (sector->holes[idx] != nv) {
        sector->holes[idx] = nv;
        if (nv) sector->hole_count++;
        else if (sector->hole_count > 0U) sector->hole_count--;
        sector->revision++;
    }
    return RMJ_OK;
}

bool rmj_terrain_sector_is_hole(const rmj_terrain_sector* sector, rmj_u32 cx, rmj_u32 cz) {
    if (!sector || !sector->holes || sector->grid_size < 2U ||
        cx >= sector->grid_size - 1U || cz >= sector->grid_size - 1U) {
        return false;
    }
    return sector->holes[(rmj_usize)cz * (rmj_usize)(sector->grid_size - 1U) + (rmj_usize)cx] != 0U;
}

rmj_result rmj_terrain_sector_stitch_seam(rmj_terrain_sector* a, rmj_terrain_sector* b, bool average_both) {
    if (!a || !b || !a->heights || !b->heights) return RMJ_ERR_INVALID_ARG;
    if (a->grid_size != b->grid_size || a->height_scale != b->height_scale ||
        a->base_y != b->base_y || a->cell_size_x != b->cell_size_x ||
        a->cell_size_z != b->cell_size_z) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_i64 dx = (rmj_i64)b->coord.x - (rmj_i64)a->coord.x;
    rmj_i64 dz = (rmj_i64)b->coord.z - (rmj_i64)a->coord.z;
    rmj_u32 g = a->grid_size;

    if (dz == 0 && (dx == 1 || dx == -1)) {
        rmj_terrain_sector* left = (dx == 1) ? a : b;
        rmj_terrain_sector* right = (dx == 1) ? b : a;
        for (rmj_u32 z = 0U; z < g; ++z) {
            rmj_usize li = (rmj_usize)z * (rmj_usize)g + (rmj_usize)(g - 1U);
            rmj_usize ri = (rmj_usize)z * (rmj_usize)g;
            if (average_both) {
                rmj_f32 avg = (rmj_f32)(0.5 * ((rmj_f64)left->heights[li] + (rmj_f64)right->heights[ri]));
                if (!isfinite(avg)) return RMJ_ERR_INVALID_ARG;
                left->heights[li] = avg;
                right->heights[ri] = avg;
            } else {
                b->heights[(dx == 1) ? ri : li] = a->heights[(dx == 1) ? li : ri];
            }
        }
    } else if (dx == 0 && (dz == 1 || dz == -1)) {
        rmj_terrain_sector* north = (dz == 1) ? a : b;
        rmj_terrain_sector* south = (dz == 1) ? b : a;
        for (rmj_u32 x = 0U; x < g; ++x) {
            rmj_usize ni = (rmj_usize)(g - 1U) * (rmj_usize)g + (rmj_usize)x;
            rmj_usize si = (rmj_usize)x;
            if (average_both) {
                rmj_f32 avg = (rmj_f32)(0.5 * ((rmj_f64)north->heights[ni] + (rmj_f64)south->heights[si]));
                if (!isfinite(avg)) return RMJ_ERR_INVALID_ARG;
                north->heights[ni] = avg;
                south->heights[si] = avg;
            } else {
                b->heights[(dz == 1) ? si : ni] = a->heights[(dz == 1) ? ni : si];
            }
        }
    } else {
        return RMJ_ERR_INVALID_ARG;
    }

    if (average_both) {
        a->revision++;
        rmj_terrain_sector_recompute_bounds(a);
    }
    b->revision++;
    rmj_terrain_sector_recompute_bounds(b);
    return RMJ_OK;
}

rmj_result rmj_terrain_sector_serialize(const rmj_allocator* alloc,
                                        const rmj_terrain_sector* sector,
                                        rmj_u8** out_buf, rmj_usize* out_size) {
    if (!sector || !sector->heights || !out_buf || !out_size ||
        sector->grid_size < 2U || sector->grid_size > RMJ_TERRAIN_MAX_GRID) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_buf = NULL;
    *out_size = 0U;

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_usize n_verts = 0U;
    rmj_usize h_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)sector->grid_size, (rmj_usize)sector->grid_size, &n_verts) ||
        !rmj_mul_size_checked(n_verts, sizeof(rmj_f32), &h_bytes)) {
        return RMJ_ERR_CAPACITY;
    }
    rmj_usize n_cells = terrain_cell_count(sector->grid_size);
    rmj_usize s_bytes = (sector->splat_weights && sector->splat_channels == 4U) ? (n_verts * 4U) : 0U;
    rmj_usize hole_bytes = (sector->holes && sector->hole_count > 0U) ? n_cells : 0U;
    if (h_bytes > RMJ_TERRAIN_MAX_BYTES - 64U ||
        s_bytes > RMJ_TERRAIN_MAX_BYTES - 64U - h_bytes ||
        hole_bytes > RMJ_TERRAIN_MAX_BYTES - 64U - h_bytes - s_bytes) {
        return RMJ_ERR_CAPACITY;
    }
    rmj_usize est = 64U + h_bytes + s_bytes + hole_bytes;

    rmj_bin_writer w;
    rmj_result r = rmj_bin_writer_init(&w, a, est);
    if (!rmj_result_is_ok(r)) return r;

    rmj_u8 flags = 0U;
    if (s_bytes > 0U) flags |= 1U;
    if (hole_bytes > 0U) flags |= 2U;

    r = rmj_bin_writer_write_i32(&w, sector->coord.x);
    if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_i32(&w, sector->coord.z);
    if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_u32(&w, sector->grid_size);
    if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_f32(&w, sector->cell_size_x);
    if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_f32(&w, sector->cell_size_z);
    if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_f32(&w, sector->height_scale);
    if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_f32(&w, sector->base_y);
    if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_u32(&w, sector->splat_channels);
    if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_u64(&w, sector->material_id);
    if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_u64(&w, sector->revision);
    if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_u8(&w, flags);
    if (rmj_result_is_ok(r)) {
        for (rmj_usize i = 0U; i < n_verts && rmj_result_is_ok(r); ++i) {
            r = rmj_bin_writer_write_f32(&w, sector->heights[i]);
        }
    }
    if (rmj_result_is_ok(r) && s_bytes > 0U) {
        r = rmj_bin_writer_write_bytes(&w, sector->splat_weights, s_bytes);
    }
    if (rmj_result_is_ok(r) && hole_bytes > 0U) {
        r = rmj_bin_writer_write_bytes(&w, sector->holes, hole_bytes);
    }

    if (rmj_result_is_ok(r)) {
        r = rmj_bin_pack_container(a, RMJ_TERRAIN_MAGIC, RMJ_TERRAIN_VERSION,
                                   w.data, w.size, out_buf, out_size);
    }
    rmj_bin_writer_destroy(&w);
    return r;
}

rmj_result rmj_terrain_sector_deserialize(const rmj_allocator* alloc,
                                          const rmj_u8* buf, rmj_usize buf_size,
                                          rmj_terrain_sector** out_sector) {
    if (!buf || buf_size == 0U || !out_sector) return RMJ_ERR_INVALID_ARG;
    *out_sector = NULL;

    rmj_bin_header hdr;
    rmj_bin_reader rd;
    rmj_result r = rmj_bin_open_container(buf, buf_size, RMJ_TERRAIN_MAGIC,
                                          RMJ_TERRAIN_VERSION, RMJ_TERRAIN_VERSION, &hdr, &rd);
    if (!rmj_result_is_ok(r)) return r;

    rmj_terrain_sector_desc d = RMJ_DESC_INIT(rmj_terrain_sector_desc);
    rmj_u8 flags = 0U;
    r = rmj_bin_reader_read_i32(&rd, &d.coord.x);
    if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_i32(&rd, &d.coord.z);
    if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_u32(&rd, &d.grid_size);
    if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_f32(&rd, &d.cell_size_x);
    if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_f32(&rd, &d.cell_size_z);
    if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_f32(&rd, &d.height_scale);
    if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_f32(&rd, &d.base_y);
    if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_u32(&rd, &d.splat_channels);
    if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_u64(&rd, &d.material_id);
    if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_u64(&rd, &d.revision);
    if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_u8(&rd, &flags);
    if (!rmj_result_is_ok(r)) return r;

    if ((flags & ~3U) != 0U) return RMJ_ERR_CORRUPT_DATA;
    if (((flags & 1U) != 0U) != (d.splat_channels == 4U)) return RMJ_ERR_CORRUPT_DATA;
    if (!isfinite(d.height_scale) || d.height_scale == 0.0f) return RMJ_ERR_CORRUPT_DATA;
    if (d.grid_size < 2U || d.grid_size > RMJ_TERRAIN_MAX_GRID) return RMJ_ERR_CORRUPT_DATA;
    if (!terrain_validate_desc(&d, NULL)) return RMJ_ERR_CORRUPT_DATA;

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_usize n_verts = (rmj_usize)d.grid_size * (rmj_usize)d.grid_size;
    rmj_usize n_cells = terrain_cell_count(d.grid_size);
    rmj_usize h_bytes = n_verts * sizeof(rmj_f32);
    rmj_usize s_bytes = (flags & 1U) ? (n_verts * 4U) : 0U;
    rmj_usize hole_bytes = (flags & 2U) ? n_cells : 0U;

    if (rd.size - rd.cursor != h_bytes + s_bytes + hole_bytes) {
        return RMJ_ERR_CORRUPT_DATA;
    }

    rmj_f32* heights = (rmj_f32*)rmj_alloc_aligned(a, h_bytes, _Alignof(rmj_f32), RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
    if (!heights) return RMJ_ERR_OUT_OF_MEMORY;
    rmj_u8* splats = NULL;
    rmj_u8* holes = NULL;

    for (rmj_usize i = 0U; i < n_verts && rmj_result_is_ok(r); ++i) {
        r = rmj_bin_reader_read_f32(&rd, &heights[i]);
    }
    if (rmj_result_is_ok(r) && !f32_all_finite(heights, n_verts)) {
        r = RMJ_ERR_CORRUPT_DATA;
    }
    if (rmj_result_is_ok(r) && s_bytes > 0U) {
        splats = (rmj_u8*)rmj_alloc_aligned(a, s_bytes, 16U, RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
        if (!splats) r = RMJ_ERR_OUT_OF_MEMORY;
        else r = rmj_bin_reader_read_bytes(&rd, splats, s_bytes);
    }
    if (rmj_result_is_ok(r) && hole_bytes > 0U) {
        holes = (rmj_u8*)rmj_alloc_aligned(a, hole_bytes, 16U, RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
        if (!holes) r = RMJ_ERR_OUT_OF_MEMORY;
        else r = rmj_bin_reader_read_bytes(&rd, holes, hole_bytes);
        if (rmj_result_is_ok(r)) {
            rmj_u32 hc = 0U;
            for (rmj_usize i = 0U; i < n_cells; ++i) {
                if (holes[i] > 1U) { r = RMJ_ERR_CORRUPT_DATA; break; }
                if (holes[i] != 0U) hc++;
            }
            if (rmj_result_is_ok(r) && hc == 0U) r = RMJ_ERR_CORRUPT_DATA;
        }
    }

    if (rmj_result_is_ok(r) && rd.cursor != rd.size) {
        r = RMJ_ERR_CORRUPT_DATA;
    }
    if (rmj_result_is_ok(r)) {
        d.heights = heights;
        d.splat_weights = splats;
        d.holes = holes;
        if (!terrain_validate_desc(&d, NULL)) r = RMJ_ERR_CORRUPT_DATA;
        else r = rmj_terrain_sector_create(a, &d, out_sector);
    }

    rmj_free_aligned(a, heights, h_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
    if (splats) rmj_free_aligned(a, splats, s_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
    if (holes) rmj_free_aligned(a, holes, hole_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
    return r;
}

rmj_result rmj_terrain_sector_format_path(const char* terrain_dir, rmj_sector_id id,
                                          char* out_path, rmj_usize out_cap) {
    if (!terrain_dir || !terrain_dir[0] || !out_path || out_cap == 0U) return RMJ_ERR_INVALID_ARG;
    int n = snprintf(out_path, out_cap, "%s/terrain_%016" PRIx64 ".rmjterrain", terrain_dir, id.value);
    if (n < 0 || (rmj_usize)n >= out_cap) return RMJ_ERR_CAPACITY;
    return RMJ_OK;
}

rmj_result rmj_terrain_sector_save_file(const rmj_terrain_sector* sector, const char* path) {
    if (!sector || !path || !path[0]) return RMJ_ERR_INVALID_ARG;
    const rmj_allocator* a = sector->alloc ? sector->alloc : rmj_memory_default_allocator();
    rmj_u8* buf = NULL;
    rmj_usize sz = 0U;
    rmj_result r = rmj_terrain_sector_serialize(a, sector, &buf, &sz);
    if (!rmj_result_is_ok(r)) return r;
    r = rmj_platform_write_file_atomic(path, buf, sz);
    rmj_free_aligned(a, buf, sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    return r;
}

rmj_result rmj_terrain_sector_load_file(const rmj_allocator* alloc, const char* path,
                                        rmj_terrain_sector** out_sector) {
    if (!path || !path[0] || !out_sector) return RMJ_ERR_INVALID_ARG;
    *out_sector = NULL;
    rmj_u8* raw = NULL;
    rmj_usize raw_sz = 0U;
    rmj_result r = rmj_platform_read_file_all(path, RMJ_TERRAIN_MAX_BYTES, &raw, &raw_sz);
    if (!rmj_result_is_ok(r)) return r;
    const rmj_allocator* def = rmj_memory_default_allocator();
    if (!raw || raw_sz == 0U) {
        if (raw) rmj_free_aligned(def, raw, raw_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        return RMJ_ERR_CORRUPT_DATA;
    }
    r = rmj_terrain_sector_deserialize(alloc, raw, raw_sz, out_sector);
    rmj_free_aligned(def, raw, raw_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    return r;
}

rmj_result rmj_terrain_sector_save_dir(const rmj_terrain_sector* sector, const char* terrain_dir) {
    if (!sector || !terrain_dir || !terrain_dir[0]) return RMJ_ERR_INVALID_ARG;
    char path[RMJ_TERRAIN_PATH_CAP];
    rmj_result r = rmj_terrain_sector_format_path(terrain_dir, sector->id, path, sizeof(path));
    if (!rmj_result_is_ok(r)) return r;
    r = rmj_platform_mkdir_p(terrain_dir);
    if (!rmj_result_is_ok(r)) return r;
    return rmj_terrain_sector_save_file(sector, path);
}

rmj_result rmj_terrain_sector_load_dir(const rmj_allocator* alloc, const char* terrain_dir,
                                       rmj_sector_coord coord, rmj_terrain_sector** out_sector) {
    if (!terrain_dir || !terrain_dir[0] || !out_sector) return RMJ_ERR_INVALID_ARG;
    *out_sector = NULL;
    rmj_sector_id id = rmj_world_sector_id_from_coord(coord);
    char path[RMJ_TERRAIN_PATH_CAP];
    rmj_result r = rmj_terrain_sector_format_path(terrain_dir, id, path, sizeof(path));
    if (!rmj_result_is_ok(r)) return r;
    r = rmj_terrain_sector_load_file(alloc, path, out_sector);
    if (rmj_result_is_ok(r) && (*out_sector)->id.value != id.value) {
        rmj_terrain_sector_destroy(*out_sector);
        *out_sector = NULL;
        return RMJ_ERR_CORRUPT_DATA;
    }
    return r;
}

bool rmj_terrain_matches_cell_size(const rmj_terrain_sector* sector, rmj_f64 cell_size) {
    if (!sector || sector->grid_size < 2U || !isfinite(cell_size) || cell_size <= 0.0) {
        return false;
    }
    rmj_f64 span_x = (rmj_f64)(sector->grid_size - 1U) * (rmj_f64)sector->cell_size_x;
    rmj_f64 span_z = (rmj_f64)(sector->grid_size - 1U) * (rmj_f64)sector->cell_size_z;
    rmj_f64 tol = 1e-4 * cell_size;
    return fabs(span_x - cell_size) <= tol && fabs(span_z - cell_size) <= tol;
}
