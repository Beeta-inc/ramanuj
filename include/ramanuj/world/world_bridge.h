#ifndef RAMANUJ_WORLD_WORLD_BRIDGE_H
#define RAMANUJ_WORLD_WORLD_BRIDGE_H

#include "../assets/assets.h"
#include "../ecs/ecs.h"
#include "../physics/physics.h"
#include "terrain.h"
#include "world_partition.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * World <-> Assets/Physics/ECS Integration Bridge (B2).
 *
 * Keeps ramanuj::world pure (zero asset/ECS/physics/Vulkan headers) while providing
 * exact, parity-verified helpers matching rmj_anim_physics conventions:
 *  - Terrain -> rmj_mesh_payload builder (exact diagonal match to physics; LOD step & holes;
 *    uploadable directly via rmj_vk_upload_mesh; freed via rmj_mesh_payload_destroy).
 *  - Terrain -> static physics collider (RMJ_PHYS_SHAPE_HEIGHTFIELD, or hole-aware
 *    RMJ_PHYS_SHAPE_TRI_MESH when hole_count > 0).
 *  - Lockstep floating-origin rebasing across world_partition, ECS, and physics.
 */

/*
 * Build a renderable CPU mesh payload from a terrain sector in sector-local space
 * (min corner at (0, base_y, 0)). Safe to call on worker threads (pure/read-only on terrain).
 * lod_step == 0 defaults to 1 (exact 1:1 triangle match to rmj_phys_sample_heightfield).
 * Caller destroys *out_mesh via rmj_mesh_payload_destroy(out_mesh, alloc).
 */
RMJ_API rmj_result rmj_world_terrain_build_mesh(const rmj_terrain_sector* terrain,
                                                const rmj_allocator* alloc,
                                                rmj_u32 lod_step,
                                                rmj_mesh_payload* out_mesh);

/*
 * Create a static physics body matching the terrain sector at local_origin (sector min corner).
 * Caller-thread only (rmj_physics_world is not thread-safe).
 * Uses RMJ_PHYS_SHAPE_HEIGHTFIELD when hole_count == 0, or RMJ_PHYS_SHAPE_TRI_MESH omitting
 * hole cells when hole_count > 0.
 */
RMJ_API rmj_result rmj_world_terrain_create_physics_body(rmj_physics_world* phys,
                                                         const rmj_terrain_sector* terrain,
                                                         const rmj_allocator* scratch_alloc,
                                                         rmj_vec3 local_origin,
                                                         rmj_u32 layer,
                                                         rmj_u32 mask,
                                                         rmj_phys_body_h* out_body);

/*
 * Shift root ECS transforms and cached world/prev_world matrices by -delta without
 * causing sub-frame interpolation spikes.
 */
RMJ_API rmj_result rmj_world_rebase_ecs(rmj_ecs_world* ecs, rmj_vec3 delta);

/*
 * Lockstep floating-origin rebase across world_partition (f64), optional physics_world,
 * and optional ecs_world. Validates inputs before mutating any subsystem.
 */
RMJ_API rmj_result rmj_world_rebase_all(rmj_world_partition* wp,
                                        rmj_ecs_world* ecs,
                                        rmj_physics_world* phys,
                                        rmj_f64 dx, rmj_f64 dy, rmj_f64 dz);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_WORLD_WORLD_BRIDGE_H */
