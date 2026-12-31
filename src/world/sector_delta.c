#include "ramanuj/world/sector_delta.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/serialize/codec.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static bool vec3_all_finite(rmj_vec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static bool quat_all_finite(rmj_quat q) {
    return isfinite(q.x) && isfinite(q.y) && isfinite(q.z) && isfinite(q.w);
}

static bool xform_valid(rmj_transform t) {
    return vec3_all_finite(t.pos) && quat_all_finite(t.rot) && vec3_all_finite(t.scale);
}

static void free_record_blob(const rmj_allocator* a, rmj_sector_delta_record* rec) {
    if (rec->type == RMJ_SECTOR_DELTA_ENTITY_STATE && rec->data.state.data && rec->data.state.size > 0U) {
        rmj_free_aligned(a, rec->data.state.data, (rmj_usize)rec->data.state.size,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
        rec->data.state.data = NULL;
        rec->data.state.size = 0U;
    }
}

static rmj_result ensure_record_cap(rmj_sector_delta_log* log, rmj_u32 need) {
    if (need > RMJ_SECTOR_DELTA_MAX_RECS) return RMJ_ERR_CAPACITY;
    if (need <= log->capacity) return RMJ_OK;
    rmj_u32 new_cap = (log->capacity == 0U) ? 16U : log->capacity;
    while (new_cap < need) {
        if (new_cap >= RMJ_SECTOR_DELTA_MAX_RECS / 2U) {
            new_cap = RMJ_SECTOR_DELTA_MAX_RECS;
            break;
        }
        new_cap *= 2U;
    }
    rmj_usize old_bytes = (rmj_usize)log->capacity * sizeof(rmj_sector_delta_record);
    rmj_usize new_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)new_cap, sizeof(rmj_sector_delta_record), &new_bytes)) {
        return RMJ_ERR_CAPACITY;
    }
    rmj_sector_delta_record* nr = (rmj_sector_delta_record*)rmj_alloc_aligned(
        log->alloc, new_bytes, _Alignof(rmj_sector_delta_record), RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
    if (!nr) return RMJ_ERR_OUT_OF_MEMORY;
    if (log->records && log->count > 0U) {
        memcpy(nr, log->records, (rmj_usize)log->count * sizeof(rmj_sector_delta_record));
    }
    if (log->records) {
        rmj_free_aligned(log->alloc, log->records, old_bytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
    }
    log->records = nr;
    log->capacity = new_cap;
    return RMJ_OK;
}

static rmj_result push_record(rmj_sector_delta_log* log, const rmj_sector_delta_record* rec) {
    if (log->count >= RMJ_SECTOR_DELTA_MAX_RECS) return RMJ_ERR_CAPACITY;
    rmj_result r = ensure_record_cap(log, log->count + 1U);
    if (!rmj_result_is_ok(r)) return r;
    rmj_sector_delta_record* dst = &log->records[log->count++];
    *dst = *rec;
    dst->seq = ++log->next_seq;
    log->revision++;
    log->dirty = true;
    return RMJ_OK;
}

rmj_result rmj_sector_delta_log_create(const rmj_allocator* alloc,
                                       rmj_sector_coord coord,
                                       rmj_sector_delta_log** out_log) {
    if (!out_log) return RMJ_ERR_INVALID_ARG;
    *out_log = NULL;
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_sector_delta_log* log = (rmj_sector_delta_log*)rmj_alloc_aligned(
        a, sizeof(*log), _Alignof(rmj_sector_delta_log), RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
    if (!log) return RMJ_ERR_OUT_OF_MEMORY;
    memset(log, 0, sizeof(*log));
    log->alloc = a;
    log->coord = coord;
    log->sector_id = rmj_world_sector_id_from_coord(coord);
    *out_log = log;
    return RMJ_OK;
}

void rmj_sector_delta_log_clear(rmj_sector_delta_log* log) {
    if (!log) return;
    for (rmj_u32 i = 0U; i < log->count; ++i) {
        free_record_blob(log->alloc, &log->records[i]);
    }
    log->count = 0U;
    log->dirty = true;
    log->revision++;
}

void rmj_sector_delta_log_destroy(rmj_sector_delta_log* log) {
    if (!log) return;
    const rmj_allocator* a = log->alloc ? log->alloc : rmj_memory_default_allocator();
    for (rmj_u32 i = 0U; i < log->count; ++i) {
        free_record_blob(a, &log->records[i]);
    }
    if (log->records) {
        rmj_free_aligned(a, log->records, (rmj_usize)log->capacity * sizeof(rmj_sector_delta_record),
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
    }
    rmj_free_aligned(a, log, sizeof(*log), RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
}

rmj_result rmj_sector_delta_add_removed(rmj_sector_delta_log* log, rmj_u64 persistent_id) {
    if (!log || persistent_id == 0ULL) return RMJ_ERR_INVALID_ARG;
    rmj_sector_delta_record rec;
    memset(&rec, 0, sizeof(rec));
    rec.type = RMJ_SECTOR_DELTA_ENTITY_REMOVED;
    rec.persistent_id = persistent_id;
    return push_record(log, &rec);
}

rmj_result rmj_sector_delta_add_transform(rmj_sector_delta_log* log, rmj_u64 persistent_id,
                                          rmj_transform transform) {
    if (!log || persistent_id == 0ULL || !xform_valid(transform)) return RMJ_ERR_INVALID_ARG;
    rmj_sector_delta_record rec;
    memset(&rec, 0, sizeof(rec));
    rec.type = RMJ_SECTOR_DELTA_ENTITY_TRANSFORM;
    rec.persistent_id = persistent_id;
    rec.data.xform.transform = transform;
    return push_record(log, &rec);
}

rmj_result rmj_sector_delta_add_state(rmj_sector_delta_log* log, rmj_u64 persistent_id,
                                      rmj_u32 flags, rmj_u64 state_hash,
                                      const void* data, rmj_u32 size) {
    if (!log || persistent_id == 0ULL || size > RMJ_SECTOR_DELTA_MAX_BLOB || (size > 0U && !data)) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_u8* copy = NULL;
    if (size > 0U) {
        copy = (rmj_u8*)rmj_alloc_aligned(log->alloc, (rmj_usize)size, 16U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
        if (!copy) return RMJ_ERR_OUT_OF_MEMORY;
        memcpy(copy, data, (rmj_usize)size);
    }
    rmj_sector_delta_record rec;
    memset(&rec, 0, sizeof(rec));
    rec.type = RMJ_SECTOR_DELTA_ENTITY_STATE;
    rec.persistent_id = persistent_id;
    rec.data.state.flags = flags;
    rec.data.state.state_hash = state_hash;
    rec.data.state.data = copy;
    rec.data.state.size = size;
    rmj_result r = push_record(log, &rec);
    if (!rmj_result_is_ok(r) && copy) {
        rmj_free_aligned(log->alloc, copy, (rmj_usize)size, RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
    }
    return r;
}

rmj_result rmj_sector_delta_add_destruction(rmj_sector_delta_log* log, rmj_u64 persistent_id,
                                            rmj_u32 fracture_mask, rmj_f32 damage,
                                            rmj_vec3 impact_point, rmj_vec3 impact_normal) {
    if (!log || persistent_id == 0ULL || !isfinite(damage) || damage < 0.0f ||
        !vec3_all_finite(impact_point) || !vec3_all_finite(impact_normal)) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_sector_delta_record rec;
    memset(&rec, 0, sizeof(rec));
    rec.type = RMJ_SECTOR_DELTA_DESTRUCTION;
    rec.persistent_id = persistent_id;
    rec.data.destruct.fracture_mask = fracture_mask;
    rec.data.destruct.damage = damage;
    rec.data.destruct.impact_point = impact_point;
    rec.data.destruct.impact_normal = impact_normal;
    return push_record(log, &rec);
}

rmj_result rmj_sector_delta_add_terrain_height(rmj_sector_delta_log* log,
                                               rmj_u16 gx, rmj_u16 gz, rmj_f32 delta_height) {
    if (!log || !isfinite(delta_height)) return RMJ_ERR_INVALID_ARG;
    rmj_sector_delta_record rec;
    memset(&rec, 0, sizeof(rec));
    rec.type = RMJ_SECTOR_DELTA_TERRAIN_HEIGHT;
    rec.data.terrain_height.gx = gx;
    rec.data.terrain_height.gz = gz;
    rec.data.terrain_height.delta_height = delta_height;
    return push_record(log, &rec);
}

rmj_result rmj_sector_delta_add_terrain_hole(rmj_sector_delta_log* log,
                                             rmj_u16 cx, rmj_u16 cz, bool is_hole) {
    if (!log) return RMJ_ERR_INVALID_ARG;
    rmj_sector_delta_record rec;
    memset(&rec, 0, sizeof(rec));
    rec.type = RMJ_SECTOR_DELTA_TERRAIN_HOLE;
    rec.data.terrain_hole.cx = cx;
    rec.data.terrain_hole.cz = cz;
    rec.data.terrain_hole.is_hole = is_hole ? 1U : 0U;
    return push_record(log, &rec);
}

static rmj_u64 compact_hash_u64(rmj_u64 x) {
    x ^= x >> 30U;
    x *= 0xbf58476d1ce4e5b9ULL;
    x ^= x >> 27U;
    x *= 0x94d049bb133111ebULL;
    x ^= x >> 31U;
    return x;
}

typedef struct compact_slot {
    rmj_u64 key;
    rmj_u32 tag;     /* 0 = empty, 1..4 = entity record groups, 5 = height, 6 = hole, 7 = removed marker */
    rmj_u32 rec_idx; /* index in log->records */
} compact_slot;

static rmj_u32 compact_next_pow2(rmj_u32 v) {
    if (v <= 16U) return 16U;
    v--;
    v |= v >> 1U;
    v |= v >> 2U;
    v |= v >> 4U;
    v |= v >> 8U;
    v |= v >> 16U;
    return v + 1U;
}

static bool compact_ht_find(const compact_slot* ht, rmj_u32 mask, rmj_u32 tag, rmj_u64 key, rmj_u32* out_pos) {
    rmj_u32 idx = (rmj_u32)(compact_hash_u64(key ^ ((rmj_u64)tag * 0x9e3779b97f4a7c15ULL)) & (rmj_u64)mask);
    for (rmj_u32 p = 0U; p <= mask; ++p) {
        if (ht[idx].tag == 0U) {
            if (out_pos) *out_pos = idx;
            return false;
        }
        if (ht[idx].tag == tag && ht[idx].key == key) {
            if (out_pos) *out_pos = idx;
            return true;
        }
        idx = (idx + 1U) & mask;
    }
    return false;
}

rmj_result rmj_sector_delta_compact(rmj_sector_delta_log* log) {
    if (!log) return RMJ_ERR_INVALID_ARG;
    if (log->count == 0U) return RMJ_OK;

    rmj_u32 ht_cap = compact_next_pow2(log->count * 2U + 16U);
    rmj_usize ht_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)ht_cap, sizeof(compact_slot), &ht_bytes)) {
        return RMJ_ERR_CAPACITY;
    }
    compact_slot* ht = (compact_slot*)rmj_alloc_aligned(log->alloc, ht_bytes, _Alignof(compact_slot),
                                                        RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
    rmj_u8* drop = (rmj_u8*)rmj_alloc_aligned(log->alloc, (rmj_usize)log->count, 16U,
                                              RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
    if (!ht || !drop) {
        if (ht) rmj_free_aligned(log->alloc, ht, ht_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
        if (drop) rmj_free_aligned(log->alloc, drop, (rmj_usize)log->count, RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(ht, 0, ht_bytes);
    memset(drop, 0, (rmj_usize)log->count);
    rmj_u32 mask = ht_cap - 1U;

    /* Single backward O(N) pass: keep latest per key, drop superseded entity records, sum heights */
    for (rmj_u32 i = log->count; i > 0U; --i) {
        rmj_u32 idx = i - 1U;
        rmj_sector_delta_record* cur = &log->records[idx];
        rmj_u32 pos = 0U;

        if (cur->persistent_id != 0ULL) {
            if (compact_ht_find(ht, mask, 7U, cur->persistent_id, NULL)) {
                drop[idx] = 1U;
                continue;
            }
            if (cur->type == RMJ_SECTOR_DELTA_ENTITY_REMOVED) {
                if (!compact_ht_find(ht, mask, 7U, cur->persistent_id, &pos)) {
                    ht[pos].key = cur->persistent_id;
                    ht[pos].tag = 7U;
                    ht[pos].rec_idx = idx;
                }
                continue;
            }
            rmj_u32 gtag = (rmj_u32)cur->type;
            if (compact_ht_find(ht, mask, gtag, cur->persistent_id, &pos)) {
                drop[idx] = 1U;
            } else {
                ht[pos].key = cur->persistent_id;
                ht[pos].tag = gtag;
                ht[pos].rec_idx = idx;
            }
        } else if (cur->type == RMJ_SECTOR_DELTA_TERRAIN_HEIGHT) {
            rmj_u64 tkey = ((rmj_u64)cur->data.terrain_height.gx << 16U) | (rmj_u64)cur->data.terrain_height.gz;
            if (compact_ht_find(ht, mask, 5U, tkey, &pos)) {
                rmj_sector_delta_record* latest = &log->records[ht[pos].rec_idx];
                rmj_f32 summed = latest->data.terrain_height.delta_height +
                                 cur->data.terrain_height.delta_height;
                if (isfinite(summed)) {
                    latest->data.terrain_height.delta_height = summed;
                    drop[idx] = 1U;
                }
            } else {
                ht[pos].key = tkey;
                ht[pos].tag = 5U;
                ht[pos].rec_idx = idx;
            }
        } else if (cur->type == RMJ_SECTOR_DELTA_TERRAIN_HOLE) {
            rmj_u64 hkey = ((rmj_u64)cur->data.terrain_hole.cx << 16U) | (rmj_u64)cur->data.terrain_hole.cz;
            if (compact_ht_find(ht, mask, 6U, hkey, &pos)) {
                drop[idx] = 1U;
            } else {
                ht[pos].key = hkey;
                ht[pos].tag = 6U;
                ht[pos].rec_idx = idx;
            }
        }
    }

    rmj_u32 dst = 0U;
    for (rmj_u32 i = 0U; i < log->count; ++i) {
        if (drop[i] ||
            (log->records[i].type == RMJ_SECTOR_DELTA_TERRAIN_HEIGHT &&
             log->records[i].data.terrain_height.delta_height == 0.0f)) {
            free_record_blob(log->alloc, &log->records[i]);
            continue;
        }
        if (dst != i) log->records[dst] = log->records[i];
        dst++;
    }
    rmj_free_aligned(log->alloc, ht, ht_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
    rmj_free_aligned(log->alloc, drop, (rmj_usize)log->count, RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
    if (dst != log->count) {
        log->count = dst;
        log->revision++;
        log->dirty = true;
    }
    return RMJ_OK;
}

rmj_result rmj_sector_delta_apply_to_terrain(const rmj_sector_delta_log* log,
                                             rmj_terrain_sector* terrain) {
    if (!log || !terrain || !terrain->heights || terrain->grid_size < 2U ||
        log->sector_id.value != terrain->id.value) {
        return RMJ_ERR_INVALID_ARG;
    }
    bool need_holes = false;
    bool has_height_edits = false;
    for (rmj_u32 i = 0U; i < log->count; ++i) {
        const rmj_sector_delta_record* rec = &log->records[i];
        if (rec->type == RMJ_SECTOR_DELTA_TERRAIN_HEIGHT) {
            if (rec->data.terrain_height.gx >= terrain->grid_size ||
                rec->data.terrain_height.gz >= terrain->grid_size ||
                !isfinite(rec->data.terrain_height.delta_height)) {
                return RMJ_ERR_CORRUPT_DATA;
            }
            has_height_edits = true;
        } else if (rec->type == RMJ_SECTOR_DELTA_TERRAIN_HOLE) {
            if (rec->data.terrain_hole.cx >= terrain->grid_size - 1U ||
                rec->data.terrain_hole.cz >= terrain->grid_size - 1U ||
                rec->data.terrain_hole.is_hole > 1U) {
                return RMJ_ERR_CORRUPT_DATA;
            }
            if (rec->data.terrain_hole.is_hole != 0U) need_holes = true;
        }
    }

    /* Simulate height deltas in a scratch copy so overflow never partially mutates terrain */
    rmj_usize n_verts = (rmj_usize)terrain->grid_size * (rmj_usize)terrain->grid_size;
    rmj_usize h_bytes = n_verts * sizeof(rmj_f32);
    rmj_f32* sim_h = NULL;
    if (has_height_edits) {
        sim_h = (rmj_f32*)rmj_alloc_aligned(log->alloc, h_bytes, _Alignof(rmj_f32),
                                            RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
        if (!sim_h) return RMJ_ERR_OUT_OF_MEMORY;
        memcpy(sim_h, terrain->heights, h_bytes);
        for (rmj_u32 i = 0U; i < log->count; ++i) {
            const rmj_sector_delta_record* rec = &log->records[i];
            if (rec->type != RMJ_SECTOR_DELTA_TERRAIN_HEIGHT) continue;
            rmj_usize idx = (rmj_usize)rec->data.terrain_height.gz * (rmj_usize)terrain->grid_size +
                            (rmj_usize)rec->data.terrain_height.gx;
            rmj_f32 next = sim_h[idx] + rec->data.terrain_height.delta_height;
            if (!isfinite(next) || !isfinite(terrain->base_y + next * terrain->height_scale)) {
                rmj_free_aligned(log->alloc, sim_h, h_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
                return RMJ_ERR_INVALID_ARG;
            }
            sim_h[idx] = next;
        }
    }

    /* Pre-allocate hole mask if needed before committing any height changes */
    if (need_holes && !terrain->holes) {
        const rmj_allocator* ta = terrain->alloc ? terrain->alloc : rmj_memory_default_allocator();
        rmj_usize cells = (rmj_usize)(terrain->grid_size - 1U) * (rmj_usize)(terrain->grid_size - 1U);
        terrain->holes = (rmj_u8*)rmj_alloc_aligned(ta, cells, 16U, RMJ_ALLOC_ASSET, RMJ_MEM_WORLD);
        if (!terrain->holes) {
            if (sim_h) rmj_free_aligned(log->alloc, sim_h, h_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        memset(terrain->holes, 0, cells);
        terrain->hole_count = 0U;
    }

    /* Commit atomically (cannot fail past this point) */
    if (sim_h) {
        memcpy(terrain->heights, sim_h, h_bytes);
        rmj_free_aligned(log->alloc, sim_h, h_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
        rmj_terrain_sector_recompute_bounds(terrain);
    }
    bool changed = has_height_edits;
    for (rmj_u32 i = 0U; i < log->count; ++i) {
        const rmj_sector_delta_record* rec = &log->records[i];
        if (rec->type != RMJ_SECTOR_DELTA_TERRAIN_HOLE || !terrain->holes) continue;
        rmj_usize idx = (rmj_usize)rec->data.terrain_hole.cz * (rmj_usize)(terrain->grid_size - 1U) +
                        (rmj_usize)rec->data.terrain_hole.cx;
        rmj_u8 nv = rec->data.terrain_hole.is_hole ? 1U : 0U;
        if (terrain->holes[idx] != nv) {
            terrain->holes[idx] = nv;
            if (nv) terrain->hole_count++;
            else if (terrain->hole_count > 0U) terrain->hole_count--;
            changed = true;
        }
    }
    if (changed) terrain->revision++;
    return RMJ_OK;
}

rmj_result rmj_sector_delta_apply_brush(rmj_terrain_sector* terrain,
                                        const rmj_terrain_brush_desc* brush,
                                        rmj_sector_delta_log* out_log) {
    if (!terrain || !terrain->heights || terrain->grid_size < 2U || !brush) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (out_log && out_log->sector_id.value != terrain->id.value) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!isfinite(brush->center_x) || !isfinite(brush->center_z) ||
        !isfinite(brush->radius) || brush->radius <= 0.0f ||
        !isfinite(brush->strength) || !isfinite(brush->target_height)) {
        return RMJ_ERR_INVALID_ARG;
    }

    rmj_u32 g = terrain->grid_size;
    rmj_f64 r_d = (rmj_f64)brush->radius;
    rmj_f64 r_sq = r_d * r_d;

    if (brush->mode == RMJ_TERRAIN_BRUSH_SET_HOLE || brush->mode == RMJ_TERRAIN_BRUSH_CLEAR_HOLE) {
        bool set_hole = (brush->mode == RMJ_TERRAIN_BRUSH_SET_HOLE);
        rmj_u32 cells = g - 1U;
        rmj_u32 change_count = 0U;
        for (rmj_u32 cz = 0U; cz < cells; ++cz) {
            rmj_f64 pz = ((rmj_f64)cz + 0.5) * (rmj_f64)terrain->cell_size_z;
            rmj_f64 dz = pz - (rmj_f64)brush->center_z;
            for (rmj_u32 cx = 0U; cx < cells; ++cx) {
                rmj_f64 px = ((rmj_f64)cx + 0.5) * (rmj_f64)terrain->cell_size_x;
                rmj_f64 dx = px - (rmj_f64)brush->center_x;
                if (dx * dx + dz * dz > r_sq) continue;
                bool cur = rmj_terrain_sector_is_hole(terrain, cx, cz);
                if (cur != set_hole) change_count++;
            }
        }
        if (change_count == 0U) return RMJ_OK;
        if (out_log) {
            rmj_result cr = ensure_record_cap(out_log, out_log->count + change_count);
            if (!rmj_result_is_ok(cr)) return cr;
        }
        if (set_hole && !terrain->holes) {
            const rmj_allocator* ta = terrain->alloc ? terrain->alloc : rmj_memory_default_allocator();
            rmj_usize n_cells = (rmj_usize)cells * (rmj_usize)cells;
            terrain->holes = (rmj_u8*)rmj_alloc_aligned(ta, n_cells, 16U, RMJ_ALLOC_ASSET, RMJ_MEM_WORLD);
            if (!terrain->holes) return RMJ_ERR_OUT_OF_MEMORY;
            memset(terrain->holes, 0, n_cells);
            terrain->hole_count = 0U;
        }
        for (rmj_u32 cz = 0U; cz < cells; ++cz) {
            rmj_f64 pz = ((rmj_f64)cz + 0.5) * (rmj_f64)terrain->cell_size_z;
            rmj_f64 dz = pz - (rmj_f64)brush->center_z;
            for (rmj_u32 cx = 0U; cx < cells; ++cx) {
                rmj_f64 px = ((rmj_f64)cx + 0.5) * (rmj_f64)terrain->cell_size_x;
                rmj_f64 dx = px - (rmj_f64)brush->center_x;
                if (dx * dx + dz * dz > r_sq) continue;
                bool cur = rmj_terrain_sector_is_hole(terrain, cx, cz);
                if (cur == set_hole) continue;
                (void)rmj_terrain_sector_set_hole(terrain, cx, cz, set_hole);
                if (out_log) {
                    (void)rmj_sector_delta_add_terrain_hole(out_log, (rmj_u16)cx, (rmj_u16)cz, set_hole);
                }
            }
        }
        return RMJ_OK;
    }

    if (brush->mode != RMJ_TERRAIN_BRUSH_RAISE && brush->mode != RMJ_TERRAIN_BRUSH_LOWER &&
        brush->mode != RMJ_TERRAIN_BRUSH_FLATTEN && brush->mode != RMJ_TERRAIN_BRUSH_SMOOTH) {
        return RMJ_ERR_INVALID_ARG;
    }

    const rmj_allocator* sa = terrain->alloc ? terrain->alloc : rmj_memory_default_allocator();
    rmj_usize n_verts = (rmj_usize)g * (rmj_usize)g;
    rmj_usize h_bytes = n_verts * sizeof(rmj_f32);
    rmj_f32* next_h = (rmj_f32*)rmj_alloc_aligned(sa, h_bytes, _Alignof(rmj_f32), RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
    if (!next_h) return RMJ_ERR_OUT_OF_MEMORY;
    memcpy(next_h, terrain->heights, h_bytes);

    rmj_u32 mod_count = 0U;
    rmj_f32 alpha_clamped = brush->strength;
    if (alpha_clamped < 0.0f) alpha_clamped = 0.0f;
    if (alpha_clamped > 1.0f) alpha_clamped = 1.0f;

    for (rmj_u32 gz = 0U; gz < g; ++gz) {
        rmj_f64 pz = (rmj_f64)gz * (rmj_f64)terrain->cell_size_z;
        rmj_f64 dz = pz - (rmj_f64)brush->center_z;
        for (rmj_u32 gx = 0U; gx < g; ++gx) {
            rmj_f64 px = (rmj_f64)gx * (rmj_f64)terrain->cell_size_x;
            rmj_f64 dx = px - (rmj_f64)brush->center_x;
            rmj_f64 dsq = dx * dx + dz * dz;
            if (dsq >= r_sq) continue;
            rmj_f64 dist = sqrt(dsq);
            rmj_f32 w = (rmj_f32)(0.5 * (1.0 + cos((rmj_f64)RMJ_PI * (dist / r_d))));
            rmj_usize idx = (rmj_usize)gz * (rmj_usize)g + (rmj_usize)gx;
            rmj_f32 cur = terrain->heights[idx];
            rmj_f32 tgt = cur;

            if (brush->mode == RMJ_TERRAIN_BRUSH_RAISE) {
                tgt = cur + brush->strength * w;
            } else if (brush->mode == RMJ_TERRAIN_BRUSH_LOWER) {
                tgt = cur - brush->strength * w;
            } else if (brush->mode == RMJ_TERRAIN_BRUSH_FLATTEN) {
                tgt = cur + (brush->target_height - cur) * (alpha_clamped * w);
            } else { /* SMOOTH: symmetric 4-neighbor kernel from pre-brush heights (f64 sum) */
                rmj_f64 sum = (rmj_f64)cur;
                rmj_f64 cnt = 1.0;
                if (gx > 0U)      { sum += (rmj_f64)terrain->heights[idx - 1U]; cnt += 1.0; }
                if (gx + 1U < g)  { sum += (rmj_f64)terrain->heights[idx + 1U]; cnt += 1.0; }
                if (gz > 0U)      { sum += (rmj_f64)terrain->heights[idx - g];  cnt += 1.0; }
                if (gz + 1U < g)  { sum += (rmj_f64)terrain->heights[idx + g];  cnt += 1.0; }
                rmj_f32 avg = (rmj_f32)(sum / cnt);
                tgt = cur + (avg - cur) * (alpha_clamped * w);
            }
            rmj_f32 delta = tgt - cur;
            if (!isfinite(tgt) || !isfinite(delta) ||
                !isfinite(terrain->base_y + tgt * terrain->height_scale)) {
                rmj_free_aligned(sa, next_h, h_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
                return RMJ_ERR_INVALID_ARG;
            }
            if (delta != 0.0f) {
                next_h[idx] = tgt;
                mod_count++;
            }
        }
    }

    if (mod_count == 0U) {
        rmj_free_aligned(sa, next_h, h_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
        return RMJ_OK;
    }
    if (out_log) {
        rmj_result cr = ensure_record_cap(out_log, out_log->count + mod_count);
        if (!rmj_result_is_ok(cr)) {
            rmj_free_aligned(sa, next_h, h_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
            return cr;
        }
        for (rmj_u32 gz = 0U; gz < g; ++gz) {
            for (rmj_u32 gx = 0U; gx < g; ++gx) {
                rmj_usize idx = (rmj_usize)gz * (rmj_usize)g + (rmj_usize)gx;
                rmj_f32 delta = next_h[idx] - terrain->heights[idx];
                if (delta != 0.0f) {
                    (void)rmj_sector_delta_add_terrain_height(out_log, (rmj_u16)gx, (rmj_u16)gz, delta);
                }
            }
        }
    }
    memcpy(terrain->heights, next_h, h_bytes);
    rmj_free_aligned(sa, next_h, h_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_WORLD);
    terrain->revision++;
    rmj_terrain_sector_recompute_bounds(terrain);
    return RMJ_OK;
}

rmj_result rmj_sector_delta_serialize(const rmj_allocator* alloc,
                                      const rmj_sector_delta_log* log,
                                      rmj_u8** out_buf, rmj_usize* out_size) {
    if (!log || !out_buf || !out_size) return RMJ_ERR_INVALID_ARG;
    *out_buf = NULL;
    *out_size = 0U;
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();

    rmj_bin_writer w;
    rmj_result r = rmj_bin_writer_init(&w, a, 128U + (rmj_usize)log->count * 48U);
    if (!rmj_result_is_ok(r)) return r;

    r = rmj_bin_writer_write_i32(&w, log->coord.x);
    if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_i32(&w, log->coord.z);
    if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_u64(&w, log->revision);
    if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_u64(&w, log->next_seq);
    if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_u32(&w, log->count);

    for (rmj_u32 i = 0U; i < log->count && rmj_result_is_ok(r); ++i) {
        const rmj_sector_delta_record* rec = &log->records[i];
        r = rmj_bin_writer_write_u8(&w, (rmj_u8)rec->type);
        if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_u64(&w, rec->persistent_id);
        if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_u64(&w, rec->seq);
        if (!rmj_result_is_ok(r)) break;

        switch (rec->type) {
            case RMJ_SECTOR_DELTA_ENTITY_REMOVED:
                break;
            case RMJ_SECTOR_DELTA_ENTITY_TRANSFORM:
                r = rmj_bin_writer_write_f32(&w, rec->data.xform.transform.pos.x);
                if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_f32(&w, rec->data.xform.transform.pos.y);
                if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_f32(&w, rec->data.xform.transform.pos.z);
                if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_f32(&w, rec->data.xform.transform.rot.x);
                if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_f32(&w, rec->data.xform.transform.rot.y);
                if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_f32(&w, rec->data.xform.transform.rot.z);
                if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_f32(&w, rec->data.xform.transform.rot.w);
                if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_f32(&w, rec->data.xform.transform.scale.x);
                if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_f32(&w, rec->data.xform.transform.scale.y);
                if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_f32(&w, rec->data.xform.transform.scale.z);
                break;
            case RMJ_SECTOR_DELTA_ENTITY_STATE:
                r = rmj_bin_writer_write_u32(&w, rec->data.state.flags);
                if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_u64(&w, rec->data.state.state_hash);
                if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_u32(&w, rec->data.state.size);
                if (rmj_result_is_ok(r) && rec->data.state.size > 0U) {
                    r = rmj_bin_writer_write_bytes(&w, rec->data.state.data, (rmj_usize)rec->data.state.size);
                }
                break;
            case RMJ_SECTOR_DELTA_DESTRUCTION:
                r = rmj_bin_writer_write_u32(&w, rec->data.destruct.fracture_mask);
                if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_f32(&w, rec->data.destruct.damage);
                if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_f32(&w, rec->data.destruct.impact_point.x);
                if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_f32(&w, rec->data.destruct.impact_point.y);
                if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_f32(&w, rec->data.destruct.impact_point.z);
                if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_f32(&w, rec->data.destruct.impact_normal.x);
                if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_f32(&w, rec->data.destruct.impact_normal.y);
                if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_f32(&w, rec->data.destruct.impact_normal.z);
                break;
            case RMJ_SECTOR_DELTA_TERRAIN_HEIGHT:
                r = rmj_bin_writer_write_u16(&w, rec->data.terrain_height.gx);
                if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_u16(&w, rec->data.terrain_height.gz);
                if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_f32(&w, rec->data.terrain_height.delta_height);
                break;
            case RMJ_SECTOR_DELTA_TERRAIN_HOLE:
                r = rmj_bin_writer_write_u16(&w, rec->data.terrain_hole.cx);
                if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_u16(&w, rec->data.terrain_hole.cz);
                if (rmj_result_is_ok(r)) r = rmj_bin_writer_write_u8(&w, rec->data.terrain_hole.is_hole);
                break;
            default:
                r = RMJ_ERR_INVALID_ARG;
                break;
        }
        if (w.size > RMJ_SECTOR_DELTA_MAX_FILE - RMJ_BIN_HEADER_SIZE) r = RMJ_ERR_CAPACITY;
    }

    if (rmj_result_is_ok(r)) {
        r = rmj_bin_pack_container(a, RMJ_SECTOR_DELTA_MAGIC, RMJ_SECTOR_DELTA_VERSION,
                                   w.data, w.size, out_buf, out_size);
    }
    rmj_bin_writer_destroy(&w);
    return r;
}

rmj_result rmj_sector_delta_deserialize(const rmj_allocator* alloc,
                                        const rmj_u8* buf, rmj_usize buf_size,
                                        rmj_sector_delta_log** out_log) {
    if (!buf || buf_size == 0U || !out_log) return RMJ_ERR_INVALID_ARG;
    *out_log = NULL;

    rmj_bin_header hdr;
    rmj_bin_reader rd;
    rmj_result r = rmj_bin_open_container(buf, buf_size, RMJ_SECTOR_DELTA_MAGIC,
                                          RMJ_SECTOR_DELTA_VERSION, RMJ_SECTOR_DELTA_VERSION, &hdr, &rd);
    if (!rmj_result_is_ok(r)) return r;

    rmj_sector_coord coord = { 0, 0 };
    rmj_u64 revision = 0ULL;
    rmj_u64 next_seq = 0ULL;
    rmj_u32 count = 0U;
    r = rmj_bin_reader_read_i32(&rd, &coord.x);
    if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_i32(&rd, &coord.z);
    if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_u64(&rd, &revision);
    if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_u64(&rd, &next_seq);
    if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_u32(&rd, &count);
    if (!rmj_result_is_ok(r)) return r;
    if (count > RMJ_SECTOR_DELTA_MAX_RECS) return RMJ_ERR_CORRUPT_DATA;

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_sector_delta_log* log = NULL;
    r = rmj_sector_delta_log_create(a, coord, &log);
    if (!rmj_result_is_ok(r)) return r;
    if (count > 0U) {
        r = ensure_record_cap(log, count);
        if (!rmj_result_is_ok(r)) {
            rmj_sector_delta_log_destroy(log);
            return r;
        }
    }

    for (rmj_u32 i = 0U; i < count && rmj_result_is_ok(r); ++i) {
        rmj_u8 tbyte = 0U;
        rmj_sector_delta_record rec;
        memset(&rec, 0, sizeof(rec));
        r = rmj_bin_reader_read_u8(&rd, &tbyte);
        if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_u64(&rd, &rec.persistent_id);
        if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_u64(&rd, &rec.seq);
        if (!rmj_result_is_ok(r)) break;
        if (rec.seq > next_seq) { r = RMJ_ERR_CORRUPT_DATA; break; }
        rec.type = (rmj_sector_delta_type)tbyte;

        switch (rec.type) {
            case RMJ_SECTOR_DELTA_ENTITY_REMOVED:
                if (rec.persistent_id == 0ULL) r = RMJ_ERR_CORRUPT_DATA;
                break;
            case RMJ_SECTOR_DELTA_ENTITY_TRANSFORM:
                if (rec.persistent_id == 0ULL) { r = RMJ_ERR_CORRUPT_DATA; break; }
                r = rmj_bin_reader_read_f32(&rd, &rec.data.xform.transform.pos.x);
                if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_f32(&rd, &rec.data.xform.transform.pos.y);
                if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_f32(&rd, &rec.data.xform.transform.pos.z);
                if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_f32(&rd, &rec.data.xform.transform.rot.x);
                if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_f32(&rd, &rec.data.xform.transform.rot.y);
                if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_f32(&rd, &rec.data.xform.transform.rot.z);
                if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_f32(&rd, &rec.data.xform.transform.rot.w);
                if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_f32(&rd, &rec.data.xform.transform.scale.x);
                if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_f32(&rd, &rec.data.xform.transform.scale.y);
                if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_f32(&rd, &rec.data.xform.transform.scale.z);
                if (rmj_result_is_ok(r) && !xform_valid(rec.data.xform.transform)) r = RMJ_ERR_CORRUPT_DATA;
                break;
            case RMJ_SECTOR_DELTA_ENTITY_STATE:
                if (rec.persistent_id == 0ULL) { r = RMJ_ERR_CORRUPT_DATA; break; }
                r = rmj_bin_reader_read_u32(&rd, &rec.data.state.flags);
                if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_u64(&rd, &rec.data.state.state_hash);
                if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_u32(&rd, &rec.data.state.size);
                if (rmj_result_is_ok(r) && rec.data.state.size > RMJ_SECTOR_DELTA_MAX_BLOB) {
                    r = RMJ_ERR_CORRUPT_DATA;
                }
                if (rmj_result_is_ok(r) && rec.data.state.size > 0U) {
                    if (rd.size - rd.cursor < (rmj_usize)rec.data.state.size) {
                        r = RMJ_ERR_CORRUPT_DATA;
                    } else {
                        rec.data.state.data = (rmj_u8*)rmj_alloc_aligned(
                            a, (rmj_usize)rec.data.state.size, 16U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
                        if (!rec.data.state.data) r = RMJ_ERR_OUT_OF_MEMORY;
                        else r = rmj_bin_reader_read_bytes(&rd, rec.data.state.data, (rmj_usize)rec.data.state.size);
                    }
                }
                break;
            case RMJ_SECTOR_DELTA_DESTRUCTION:
                if (rec.persistent_id == 0ULL) { r = RMJ_ERR_CORRUPT_DATA; break; }
                r = rmj_bin_reader_read_u32(&rd, &rec.data.destruct.fracture_mask);
                if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_f32(&rd, &rec.data.destruct.damage);
                if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_f32(&rd, &rec.data.destruct.impact_point.x);
                if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_f32(&rd, &rec.data.destruct.impact_point.y);
                if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_f32(&rd, &rec.data.destruct.impact_point.z);
                if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_f32(&rd, &rec.data.destruct.impact_normal.x);
                if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_f32(&rd, &rec.data.destruct.impact_normal.y);
                if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_f32(&rd, &rec.data.destruct.impact_normal.z);
                if (rmj_result_is_ok(r) &&
                    (!isfinite(rec.data.destruct.damage) || rec.data.destruct.damage < 0.0f ||
                     !vec3_all_finite(rec.data.destruct.impact_point) ||
                     !vec3_all_finite(rec.data.destruct.impact_normal))) {
                    r = RMJ_ERR_CORRUPT_DATA;
                }
                break;
            case RMJ_SECTOR_DELTA_TERRAIN_HEIGHT:
                if (rec.persistent_id != 0ULL) { r = RMJ_ERR_CORRUPT_DATA; break; }
                r = rmj_bin_reader_read_u16(&rd, &rec.data.terrain_height.gx);
                if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_u16(&rd, &rec.data.terrain_height.gz);
                if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_f32(&rd, &rec.data.terrain_height.delta_height);
                if (rmj_result_is_ok(r) && !isfinite(rec.data.terrain_height.delta_height)) {
                    r = RMJ_ERR_CORRUPT_DATA;
                }
                break;
            case RMJ_SECTOR_DELTA_TERRAIN_HOLE:
                if (rec.persistent_id != 0ULL) { r = RMJ_ERR_CORRUPT_DATA; break; }
                r = rmj_bin_reader_read_u16(&rd, &rec.data.terrain_hole.cx);
                if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_u16(&rd, &rec.data.terrain_hole.cz);
                if (rmj_result_is_ok(r)) r = rmj_bin_reader_read_u8(&rd, &rec.data.terrain_hole.is_hole);
                if (rmj_result_is_ok(r) && rec.data.terrain_hole.is_hole > 1U) {
                    r = RMJ_ERR_CORRUPT_DATA;
                }
                break;
            default:
                r = RMJ_ERR_CORRUPT_DATA;
                break;
        }
        if (!rmj_result_is_ok(r)) {
            free_record_blob(a, &rec);
            break;
        }
        log->records[log->count++] = rec;
    }

    if (rmj_result_is_ok(r) && rd.cursor != rd.size) {
        r = RMJ_ERR_CORRUPT_DATA;
    }
    if (!rmj_result_is_ok(r)) {
        rmj_sector_delta_log_destroy(log);
        return r;
    }
    log->revision = revision;
    log->next_seq = next_seq;
    log->dirty = false;
    *out_log = log;
    return RMJ_OK;
}

rmj_result rmj_sector_delta_save_file(const rmj_sector_delta_log* log, const char* path) {
    if (!log || !path || !path[0]) return RMJ_ERR_INVALID_ARG;
    rmj_u8* buf = NULL;
    rmj_usize sz = 0U;
    rmj_result r = rmj_sector_delta_serialize(log->alloc, log, &buf, &sz);
    if (!rmj_result_is_ok(r)) return r;
    r = rmj_platform_write_file_atomic(path, buf, sz);
    rmj_free_aligned(log->alloc, buf, sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    return r;
}

rmj_result rmj_sector_delta_load_file(const rmj_allocator* alloc, const char* path,
                                      rmj_sector_delta_log** out_log) {
    if (!path || !path[0] || !out_log) return RMJ_ERR_INVALID_ARG;
    *out_log = NULL;
    rmj_u8* raw = NULL;
    rmj_usize raw_sz = 0U;
    rmj_result r = rmj_platform_read_file_all(path, RMJ_SECTOR_DELTA_MAX_FILE, &raw, &raw_sz);
    if (!rmj_result_is_ok(r)) return r;
    const rmj_allocator* def = rmj_memory_default_allocator();
    if (!raw || raw_sz == 0U) {
        if (raw) rmj_free_aligned(def, raw, raw_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        return RMJ_ERR_CORRUPT_DATA;
    }
    r = rmj_sector_delta_deserialize(alloc, raw, raw_sz, out_log);
    rmj_free_aligned(def, raw, raw_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    return r;
}

rmj_result rmj_sector_delta_format_path(const char* save_dir, rmj_sector_id id,
                                        char* out_path, rmj_usize out_cap) {
    if (!save_dir || !save_dir[0] || !out_path || out_cap == 0U) return RMJ_ERR_INVALID_ARG;
    int n = snprintf(out_path, out_cap, "%s/sector_%016" PRIx64 ".rmjsdelta", save_dir, id.value);
    if (n < 0 || (rmj_usize)n >= out_cap) return RMJ_ERR_CAPACITY;
    return RMJ_OK;
}

rmj_result rmj_sector_delta_save_dir(rmj_sector_delta_log* log, const char* save_dir) {
    if (!log || !save_dir || !save_dir[0]) return RMJ_ERR_INVALID_ARG;
    char path[RMJ_SECTOR_DELTA_PATH_CAP];
    rmj_result r = rmj_sector_delta_format_path(save_dir, log->sector_id, path, sizeof(path));
    if (!rmj_result_is_ok(r)) return r;
    r = rmj_platform_mkdir_p(save_dir);
    if (!rmj_result_is_ok(r)) return r;
    r = rmj_sector_delta_save_file(log, path);
    if (rmj_result_is_ok(r)) log->dirty = false;
    return r;
}

rmj_result rmj_sector_delta_load_dir(const rmj_allocator* alloc, const char* save_dir,
                                     rmj_sector_coord coord, rmj_sector_delta_log** out_log) {
    if (!save_dir || !save_dir[0] || !out_log) return RMJ_ERR_INVALID_ARG;
    *out_log = NULL;
    rmj_sector_id id = rmj_world_sector_id_from_coord(coord);
    char path[RMJ_SECTOR_DELTA_PATH_CAP];
    rmj_result r = rmj_sector_delta_format_path(save_dir, id, path, sizeof(path));
    if (!rmj_result_is_ok(r)) return r;
    r = rmj_sector_delta_load_file(alloc, path, out_log);
    if (r == RMJ_ERR_NOT_FOUND) {
        return rmj_sector_delta_log_create(alloc, coord, out_log);
    }
    if (rmj_result_is_ok(r) && (*out_log)->sector_id.value != id.value) {
        rmj_sector_delta_log_destroy(*out_log);
        *out_log = NULL;
        return RMJ_ERR_CORRUPT_DATA;
    }
    return r;
}

/* ---- Sector Delta Store ---- */

typedef struct delta_store_slot {
    bool                  active;
    rmj_sector_id         id;
    rmj_sector_delta_log* log;
} delta_store_slot;

struct rmj_sector_delta_store {
    const rmj_allocator*         alloc;
    char                         save_dir[RMJ_SECTOR_DELTA_PATH_CAP];
    rmj_u32                      max_logs;
    delta_store_slot*            slots;
    rmj_sector_delta_store_stats stats;
};

rmj_result rmj_sector_delta_store_create(const rmj_allocator* alloc, const char* save_dir,
                                         rmj_u32 max_loaded_logs,
                                         rmj_sector_delta_store** out_store) {
    if (!save_dir || !save_dir[0] || !out_store) return RMJ_ERR_INVALID_ARG;
    *out_store = NULL;
    rmj_usize dlen = strlen(save_dir);
    if (dlen >= RMJ_SECTOR_DELTA_PATH_CAP - 36U) return RMJ_ERR_CAPACITY;
    rmj_u32 cap = max_loaded_logs ? max_loaded_logs : 256U;
    rmj_usize slots_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)cap, sizeof(delta_store_slot), &slots_bytes)) {
        return RMJ_ERR_CAPACITY;
    }

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_sector_delta_store* st = (rmj_sector_delta_store*)rmj_alloc_aligned(
        a, sizeof(*st), _Alignof(rmj_sector_delta_store), RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
    if (!st) return RMJ_ERR_OUT_OF_MEMORY;
    memset(st, 0, sizeof(*st));
    st->alloc = a;
    memcpy(st->save_dir, save_dir, dlen + 1U);
    st->max_logs = cap;
    st->slots = (delta_store_slot*)rmj_alloc_aligned(
        a, slots_bytes, _Alignof(delta_store_slot), RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
    if (!st->slots) {
        rmj_free_aligned(a, st, sizeof(*st), RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(st->slots, 0, slots_bytes);
    *out_store = st;
    return RMJ_OK;
}

void rmj_sector_delta_store_destroy(rmj_sector_delta_store* store) {
    if (!store) return;
    const rmj_allocator* a = store->alloc;
    for (rmj_u32 i = 0U; i < store->max_logs; ++i) {
        if (store->slots[i].active && store->slots[i].log) {
            rmj_sector_delta_log_destroy(store->slots[i].log);
        }
    }
    rmj_free_aligned(a, store->slots, (rmj_usize)store->max_logs * sizeof(delta_store_slot),
                     RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
    rmj_free_aligned(a, store, sizeof(*store), RMJ_ALLOC_PERSISTENT, RMJ_MEM_WORLD);
}

static rmj_i32 store_find_idx(const rmj_sector_delta_store* store, rmj_sector_id id) {
    for (rmj_u32 i = 0U; i < store->max_logs; ++i) {
        if (store->slots[i].active && store->slots[i].id.value == id.value) {
            return (rmj_i32)i;
        }
    }
    return -1;
}

rmj_sector_delta_log* rmj_sector_delta_store_find(rmj_sector_delta_store* store,
                                                  rmj_sector_coord coord) {
    if (!store) return NULL;
    rmj_i32 idx = store_find_idx(store, rmj_world_sector_id_from_coord(coord));
    return (idx >= 0) ? store->slots[idx].log : NULL;
}

rmj_result rmj_sector_delta_store_load(rmj_sector_delta_store* store,
                                       rmj_sector_coord coord,
                                       rmj_sector_delta_log** out_log) {
    if (!store || !out_log) return RMJ_ERR_INVALID_ARG;
    *out_log = NULL;
    rmj_sector_id id = rmj_world_sector_id_from_coord(coord);
    rmj_i32 existing = store_find_idx(store, id);
    if (existing >= 0) {
        *out_log = store->slots[existing].log;
        return RMJ_OK;
    }
    rmj_i32 free_idx = -1;
    for (rmj_u32 i = 0U; i < store->max_logs; ++i) {
        if (!store->slots[i].active) { free_idx = (rmj_i32)i; break; }
    }
    if (free_idx < 0) return RMJ_ERR_CAPACITY;

    rmj_sector_delta_log* log = NULL;
    rmj_result r = rmj_sector_delta_load_dir(store->alloc, store->save_dir, coord, &log);
    if (!rmj_result_is_ok(r)) return r;
    store->slots[free_idx].active = true;
    store->slots[free_idx].id = id;
    store->slots[free_idx].log = log;
    store->stats.loaded_logs++;
    store->stats.total_loaded++;
    *out_log = log;
    return RMJ_OK;
}

rmj_result rmj_sector_delta_store_save_and_release(rmj_sector_delta_store* store,
                                                   rmj_sector_coord coord) {
    if (!store) return RMJ_ERR_INVALID_ARG;
    rmj_i32 idx = store_find_idx(store, rmj_world_sector_id_from_coord(coord));
    if (idx < 0) return RMJ_OK;
    rmj_sector_delta_log* log = store->slots[idx].log;
    if (log && log->dirty) {
        rmj_result r = rmj_sector_delta_save_dir(log, store->save_dir);
        if (!rmj_result_is_ok(r)) return r;
        store->stats.total_saved++;
    }
    rmj_sector_delta_log_destroy(log);
    store->slots[idx].active = false;
    store->slots[idx].id.value = 0ULL;
    store->slots[idx].log = NULL;
    if (store->stats.loaded_logs > 0U) store->stats.loaded_logs--;
    return RMJ_OK;
}

rmj_result rmj_sector_delta_store_flush_all(rmj_sector_delta_store* store) {
    if (!store) return RMJ_ERR_INVALID_ARG;
    rmj_result first_err = RMJ_OK;
    for (rmj_u32 i = 0U; i < store->max_logs; ++i) {
        if (!store->slots[i].active || !store->slots[i].log || !store->slots[i].log->dirty) continue;
        rmj_result r = rmj_sector_delta_save_dir(store->slots[i].log, store->save_dir);
        if (rmj_result_is_ok(r)) {
            store->stats.total_saved++;
        } else if (rmj_result_is_ok(first_err)) {
            first_err = r;
        }
    }
    return first_err;
}

void rmj_sector_delta_store_get_stats(const rmj_sector_delta_store* store,
                                      rmj_sector_delta_store_stats* out_stats) {
    if (!out_stats) return;
    memset(out_stats, 0, sizeof(*out_stats));
    if (!store) return;
    out_stats->loaded_logs = store->stats.loaded_logs;
    out_stats->total_saved = store->stats.total_saved;
    out_stats->total_loaded = store->stats.total_loaded;
    for (rmj_u32 i = 0U; i < store->max_logs; ++i) {
        if (!store->slots[i].active || !store->slots[i].log) continue;
        if (store->slots[i].log->dirty) out_stats->dirty_logs++;
        out_stats->total_records += (rmj_u64)store->slots[i].log->count;
    }
}
