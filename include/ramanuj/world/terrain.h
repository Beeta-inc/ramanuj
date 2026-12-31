#ifndef RAMANUJ_WORLD_TERRAIN_H
#define RAMANUJ_WORLD_TERRAIN_H

#include "../core/alloc.h"
#include "../core/math.h"
#include "../core/result.h"
#include "world_partition.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Terrain / Heightfield Sector Payload Contract (B2 / ENG-004).
 *
 * Pure C11, zero Vulkan/physics/ECS/Qt/OS headers.
 * Designed to live inside RMJ_SECTOR_DOMAIN_CPU and feed both:
 *   - Terrain rendering mesh generation (matching diagonal triangulation).
 *   - Terrain physics collision bodies (heightfield, or hole-aware trimesh).
 *
 * Binary format ("RMJH" v1) uses the versioned IEEE CRC-32 framed container
 * from ramanuj::serialize (codec.h).
 *
 * Span invariant: when paired with rmj_world_partition, keep
 *   wp->cell_size == (grid_size - 1) * cell_size_x == (grid_size - 1) * cell_size_z.
 */

#define RMJ_TERRAIN_MAGIC    "RMJH"
#define RMJ_TERRAIN_VERSION  1U
#define RMJ_TERRAIN_MAX_GRID 513U
#define RMJ_TERRAIN_MAX_BYTES (64U * 1024U * 1024U)

typedef struct rmj_terrain_sector_desc {
    rmj_u32          struct_size;
    rmj_u32          version;
    rmj_sector_coord coord;
    rmj_u32          grid_size;      /* samples per edge, [2..RMJ_TERRAIN_MAX_GRID] */
    rmj_f32          cell_size_x;    /* meters between samples along +X (> 0) */
    rmj_f32          cell_size_z;    /* meters between samples along +Z (> 0) */
    rmj_f32          height_scale;   /* multiplier on raw height samples (0 -> 1.0) */
    rmj_f32          base_y;         /* sector vertical origin offset in meters */
    rmj_u32          splat_channels; /* 0 (none) or 4 (RGBA vertex weight map) */
    rmj_u64          material_id;    /* stable 64-bit material asset ID */
    rmj_u64          revision;       /* monotonic edit revision */
    const rmj_f32*   heights;        /* optional grid_size * grid_size samples (z * grid + x) */
    const rmj_u8*    splat_weights;  /* optional grid_size * grid_size * splat_channels */
    const rmj_u8*    holes;          /* optional (grid_size-1)^2 cell flags (0=solid, 1=hole) */
} rmj_terrain_sector_desc;

typedef struct rmj_terrain_sector {
    const rmj_allocator* alloc;
    rmj_sector_coord     coord;
    rmj_sector_id        id;
    rmj_u32              grid_size;
    rmj_f32              cell_size_x;
    rmj_f32              cell_size_z;
    rmj_f32              height_scale; /* normalized (never 0) */
    rmj_f32              base_y;
    rmj_f32              min_height;   /* scaled + base_y */
    rmj_f32              max_height;   /* scaled + base_y */
    rmj_u32              splat_channels;
    rmj_u64              material_id;
    rmj_u64              revision;
    rmj_f32*             heights;       /* owned, grid_size * grid_size */
    rmj_u8*              splat_weights; /* optional owned, grid_size^2 * splat_channels */
    rmj_u8*              holes;         /* optional owned, (grid_size-1)^2 */
    rmj_u32              hole_count;    /* cached count of non-zero cells in holes */
} rmj_terrain_sector;

RMJ_API rmj_result rmj_terrain_sector_create(const rmj_allocator* alloc,
                                             const rmj_terrain_sector_desc* desc,
                                             rmj_terrain_sector** out_sector);
RMJ_API void       rmj_terrain_sector_destroy(rmj_terrain_sector* sector);
RMJ_API rmj_result rmj_terrain_sector_clone(const rmj_allocator* alloc,
                                            const rmj_terrain_sector* src,
                                            rmj_terrain_sector** out_sector);

RMJ_API rmj_u64    rmj_terrain_sector_byte_size(const rmj_terrain_sector* sector);
RMJ_API void       rmj_terrain_sector_recompute_bounds(rmj_terrain_sector* sector);
/* Compute sector AABB in current local space (subtracting floating origin in f64). */
RMJ_API rmj_result rmj_terrain_sector_local_aabb(const rmj_terrain_sector* sector,
                                                 rmj_f64 origin_x, rmj_f64 origin_y, rmj_f64 origin_z,
                                                 rmj_aabb* out_aabb);

/*
 * Sample terrain height & unit upward normal at local coordinates (lx, lz) relative
 * to sector min corner (0, 0). Uses the EXACT same diagonal split (fx + fz <= 1.0)
 * and cross product convention as rmj_phys_sample_heightfield().
 * Returns false if out of bounds, non-finite, or inside a hole cell.
 */
RMJ_API bool rmj_terrain_sector_sample(const rmj_terrain_sector* sector,
                                       rmj_f32 local_x, rmj_f32 local_z,
                                       rmj_f32* out_height, rmj_vec3* out_normal);

/* Raw sample mutations (update revision and cached min/max bounds). */
RMJ_API rmj_result rmj_terrain_sector_set_height(rmj_terrain_sector* sector,
                                                 rmj_u32 gx, rmj_u32 gz, rmj_f32 raw_height);
RMJ_API rmj_result rmj_terrain_sector_apply_height_delta(rmj_terrain_sector* sector,
                                                         rmj_u32 gx, rmj_u32 gz, rmj_f32 delta_raw);
RMJ_API rmj_result rmj_terrain_sector_set_hole(rmj_terrain_sector* sector,
                                               rmj_u32 cx, rmj_u32 cz, bool is_hole);
RMJ_API bool       rmj_terrain_sector_is_hole(const rmj_terrain_sector* sector,
                                              rmj_u32 cx, rmj_u32 cz);

/*
 * Seam stitching helper: copy/average shared boundary heights between two adjacent
 * sectors differing by (+/-1, 0) or (0, +/-1). Requires matching grid_size, height_scale, base_y.
 */
RMJ_API rmj_result rmj_terrain_sector_stitch_seam(rmj_terrain_sector* a,
                                                  rmj_terrain_sector* b,
                                                  bool average_both);

/* Versioned CRC-32 binary serialization ("RMJH" v1). Caller frees *out_buf with alloc (PERSISTENT/SERIALIZATION). */
RMJ_API rmj_result rmj_terrain_sector_serialize(const rmj_allocator* alloc,
                                                const rmj_terrain_sector* sector,
                                                rmj_u8** out_buf, rmj_usize* out_size);
RMJ_API rmj_result rmj_terrain_sector_deserialize(const rmj_allocator* alloc,
                                                  const rmj_u8* buf, rmj_usize buf_size,
                                                  rmj_terrain_sector** out_sector);

/* Atomic disk persistence ("RMJH" v1, <terrain_dir>/terrain_<hex16>.rmjterrain). */
#define RMJ_TERRAIN_PATH_CAP 512U
RMJ_API rmj_result rmj_terrain_sector_format_path(const char* terrain_dir, rmj_sector_id id,
                                                  char* out_path, rmj_usize out_cap);
RMJ_API rmj_result rmj_terrain_sector_save_file(const rmj_terrain_sector* sector, const char* path);
RMJ_API rmj_result rmj_terrain_sector_load_file(const rmj_allocator* alloc, const char* path,
                                                rmj_terrain_sector** out_sector);
RMJ_API rmj_result rmj_terrain_sector_save_dir(const rmj_terrain_sector* sector, const char* terrain_dir);
RMJ_API rmj_result rmj_terrain_sector_load_dir(const rmj_allocator* alloc, const char* terrain_dir,
                                               rmj_sector_coord coord, rmj_terrain_sector** out_sector);

/* Verify wp->cell_size matches terrain X/Z world span within relative tolerance. */
RMJ_API bool rmj_terrain_matches_cell_size(const rmj_terrain_sector* sector, rmj_f64 cell_size);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_WORLD_TERRAIN_H */
