#ifndef RAMANUJ_ECS_TRANSFORM_H
#define RAMANUJ_ECS_TRANSFORM_H

#include "ecs.h"
#include "../core/math.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Built-in Transform & Scene Hierarchy components (architecture/05_ecs_and_data_model.md).
 *
 * World matrices are derived from local TRS transforms and propagated in
 * ascending hierarchy depth order (parents before children, non-recursive).
 */

typedef struct rmj_comp_transform {
    rmj_transform local;
    rmj_transform prev_local;
    rmj_mat4 world;
    rmj_mat4 prev_world;
    rmj_u32 version;
    bool dirty;
} rmj_comp_transform;

typedef struct rmj_comp_hierarchy {
    rmj_entity parent;
    rmj_entity first_child;
    rmj_entity next_sibling;
    rmj_u32 depth;
} rmj_comp_hierarchy;

RMJ_API rmj_result rmj_ecs_register_transform_components(
    rmj_ecs_world* world,
    rmj_comp_id* out_transform_id,
    rmj_comp_id* out_hierarchy_id
);

/* Look up registered built-in component IDs (RMJ_COMP_INVALID if unregistered). */
RMJ_API rmj_comp_id rmj_ecs_transform_comp_id(const rmj_ecs_world* world);
RMJ_API rmj_comp_id rmj_ecs_hierarchy_comp_id(const rmj_ecs_world* world);

/* Attach/update local transform and mark subtree dirty for propagation. */
RMJ_API rmj_result rmj_ecs_set_local_transform(rmj_ecs_world* world, rmj_entity entity, rmj_transform local);
RMJ_API rmj_result rmj_ecs_mark_transform_dirty(rmj_ecs_world* world, rmj_entity entity);

/* Reparent child under parent (RMJ_ENTITY_INVALID detaches to root). Rejects self-parenting and cycles. */
RMJ_API rmj_result rmj_ecs_set_parent(rmj_ecs_world* world, rmj_entity child, rmj_entity parent);

/* Propagate dirty local TRS transforms to cached world matrices in ascending depth order. */
RMJ_API rmj_result rmj_ecs_propagate_transforms(rmj_ecs_world* world);

/*
 * Snapshot current transforms into prev_local/prev_world for smooth sub-frame interpolation.
 * World matrices preserve full 4x4 composition (including shear from non-uniform parent scale
 * + rotated children). rmj_ecs_lerp_world_transform uses TRS+slerp when both matrices are
 * orthogonal and non-singular, falling back to linear 4x4 lerp for sheared/singular transforms.
 */
RMJ_API rmj_result rmj_ecs_capture_prev_transforms(rmj_ecs_world* world);
RMJ_API rmj_mat4   rmj_ecs_lerp_world_transform(const rmj_comp_transform* tr, rmj_f32 alpha);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_ECS_TRANSFORM_H */
