#ifndef RAMANUJ_ANIMATION_SKELETON_H
#define RAMANUJ_ANIMATION_SKELETON_H

#include "../core/alloc.h"
#include "../core/handle.h"
#include "../core/math.h"
#include "../core/result.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Skeleton & Bone Hierarchy Registry (T2.3-A).
 *
 * Design guarantees:
 *  - Pure C11, zero Vulkan/Qt/OS headers; works identically in headless servers and clients.
 *  - Generation-checked rmj_skeleton_h handles backed by rmj_skeleton_registry (no global state).
 *  - Supports arbitrary acyclic bone hierarchies (including out-of-order parent indices where
 *    child index < parent index, evaluated in precomputed topological order in a single pass).
 *  - Validates parent indices, self/multi-node cycles, duplicate non-empty bone names,
 *    finite TRS/IBM values, and non-singular auto-computed inverse bind matrices.
 *  - Owns all bone names (contiguous string table), bind poses, IBMs, and O(1) lookup tables.
 */

#define RMJ_BONE_NO_PARENT UINT32_MAX
#define RMJ_BONE_INVALID   UINT32_MAX
#define RMJ_SKELETON_MAX_BONES 65536U

typedef struct rmj_skeleton_registry rmj_skeleton_registry;

typedef struct rmj_skeleton_h {
    rmj_handle handle;
} rmj_skeleton_h;

#define RMJ_SKELETON_H_INVALID ((rmj_skeleton_h){ RMJ_HANDLE_INVALID })

typedef struct rmj_bone_id {
    rmj_u64 value;
} rmj_bone_id;

typedef struct rmj_bone_desc {
    const char*   name;               /* Optional (NULL/empty allowed); non-empty names must be unique */
    rmj_u32       parent_index;       /* RMJ_BONE_NO_PARENT for root(s), else < bone_count */
    rmj_transform local_bind_pose;    /* Local bind TRS (finite; rot normalized) */
    bool          has_inverse_bind;   /* If false, IBM is auto-computed from inverse(bind_global) */
    rmj_mat4      inverse_bind_matrix;/* Used only when has_inverse_bind == true */
} rmj_bone_desc;

typedef struct rmj_skeleton_desc {
    rmj_u32              struct_size;
    rmj_u32              version;
    const char*          name;        /* Optional skeleton name */
    const rmj_bone_desc* bones;
    rmj_u32              bone_count;  /* Must be in [1..RMJ_SKELETON_MAX_BONES] */
} rmj_skeleton_desc;

typedef struct rmj_skeleton_registry_desc {
    rmj_u32              struct_size;
    rmj_u32              version;
    const rmj_allocator* alloc;         /* NULL uses default allocator */
    rmj_u32              max_skeletons; /* 0 defaults to 256 */
} rmj_skeleton_registry_desc;

RMJ_API rmj_bone_id rmj_bone_id_hash(const char* name);

RMJ_API rmj_result rmj_skeleton_registry_create(const rmj_skeleton_registry_desc* desc,
                                                rmj_skeleton_registry** out_reg);
RMJ_API void       rmj_skeleton_registry_destroy(rmj_skeleton_registry* reg);

RMJ_API rmj_result rmj_skeleton_create(rmj_skeleton_registry* reg,
                                       const rmj_skeleton_desc* desc,
                                       rmj_skeleton_h* out_skel);
RMJ_API rmj_result rmj_skeleton_destroy(rmj_skeleton_registry* reg, rmj_skeleton_h skel);
RMJ_API bool       rmj_skeleton_is_valid(const rmj_skeleton_registry* reg, rmj_skeleton_h skel);

RMJ_API const char* rmj_skeleton_get_name(const rmj_skeleton_registry* reg, rmj_skeleton_h skel);
RMJ_API rmj_u32     rmj_skeleton_bone_count(const rmj_skeleton_registry* reg, rmj_skeleton_h skel);
RMJ_API rmj_u32     rmj_skeleton_find_bone(const rmj_skeleton_registry* reg, rmj_skeleton_h skel,
                                           const char* name);
RMJ_API rmj_u32     rmj_skeleton_find_bone_by_id(const rmj_skeleton_registry* reg, rmj_skeleton_h skel,
                                                 rmj_bone_id id);

RMJ_API const char*   rmj_skeleton_get_bone_name(const rmj_skeleton_registry* reg,
                                                 rmj_skeleton_h skel, rmj_u32 bone_index);
RMJ_API rmj_bone_id   rmj_skeleton_get_bone_id(const rmj_skeleton_registry* reg,
                                               rmj_skeleton_h skel, rmj_u32 bone_index);
RMJ_API rmj_u32       rmj_skeleton_get_bone_parent(const rmj_skeleton_registry* reg,
                                                   rmj_skeleton_h skel, rmj_u32 bone_index);
RMJ_API rmj_result    rmj_skeleton_get_bone_bind_local(const rmj_skeleton_registry* reg,
                                                       rmj_skeleton_h skel, rmj_u32 bone_index,
                                                       rmj_transform* out_local);
RMJ_API rmj_result    rmj_skeleton_get_bone_ibm(const rmj_skeleton_registry* reg,
                                                rmj_skeleton_h skel, rmj_u32 bone_index,
                                                rmj_mat4* out_ibm);
RMJ_API rmj_result    rmj_skeleton_get_topo_order(const rmj_skeleton_registry* reg,
                                                  rmj_skeleton_h skel,
                                                  const rmj_u32** out_order,
                                                  rmj_u32* out_count);

/*
 * Thread-safe pure evaluation helpers (read-only on skeleton registry; zero heap allocs).
 * Safe to invoke concurrently across worker threads for independent character poses.
 */
RMJ_API rmj_result rmj_skeleton_eval_bind_pose(const rmj_skeleton_registry* reg,
                                               rmj_skeleton_h skel,
                                               rmj_mat4* out_global_mats,
                                               rmj_u32 mat_capacity);

RMJ_API rmj_result rmj_skeleton_eval_global_mats(const rmj_skeleton_registry* reg,
                                                 rmj_skeleton_h skel,
                                                 const rmj_transform* local_poses,
                                                 rmj_u32 local_count,
                                                 rmj_mat4* out_global_mats,
                                                 rmj_u32 mat_capacity);

RMJ_API rmj_result rmj_skeleton_compute_skin_mats(const rmj_skeleton_registry* reg,
                                                  rmj_skeleton_h skel,
                                                  const rmj_mat4* global_mats,
                                                  rmj_u32 global_count,
                                                  rmj_mat4* out_skin_mats,
                                                  rmj_u32 skin_capacity);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_ANIMATION_SKELETON_H */
