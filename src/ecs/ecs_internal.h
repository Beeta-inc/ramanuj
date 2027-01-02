#ifndef RAMANUJ_ECS_INTERNAL_H
#define RAMANUJ_ECS_INTERNAL_H

#include "ramanuj/ecs/ecs.h"

/* Internal helper (hidden visibility) to skip O(N^2) child subtree depth walks during world teardown. */
bool rmj_ecs_world_is_destroying(const rmj_ecs_world* w);

#endif /* RAMANUJ_ECS_INTERNAL_H */
