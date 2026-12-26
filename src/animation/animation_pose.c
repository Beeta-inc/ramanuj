#include "ramanuj/animation/animation_pose.h"

#include <math.h>
#include <string.h>

rmj_result rmj_anim_pose_init(rmj_anim_pose* pose, const rmj_allocator* alloc,
                              rmj_u32 bone_count) {
    if (!pose || bone_count == 0U || bone_count > RMJ_SKELETON_MAX_BONES) {
        return RMJ_ERR_INVALID_ARG;
    }
    memset(pose, 0, sizeof(*pose));
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_usize tr_bytes = 0U, m4_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)bone_count, sizeof(rmj_transform), &tr_bytes) ||
        !rmj_mul_size_checked((rmj_usize)bone_count, sizeof(rmj_mat4), &m4_bytes)) {
        return RMJ_ERR_CAPACITY;
    }

    rmj_transform* locals = (rmj_transform*)rmj_alloc_aligned(
        a, tr_bytes, _Alignof(rmj_transform), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    rmj_mat4* globals = (rmj_mat4*)rmj_alloc_aligned(
        a, m4_bytes, _Alignof(rmj_mat4), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    rmj_mat4* skins = (rmj_mat4*)rmj_alloc_aligned(
        a, m4_bytes, _Alignof(rmj_mat4), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!locals || !globals || !skins) {
        if (locals) rmj_free_aligned(a, locals, tr_bytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        if (globals) rmj_free_aligned(a, globals, m4_bytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        if (skins) rmj_free_aligned(a, skins, m4_bytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    for (rmj_u32 i = 0U; i < bone_count; ++i) {
        locals[i] = rmj_transform_id();
        globals[i] = rmj_mat4_id();
        skins[i] = rmj_mat4_id();
    }
    pose->alloc = a;
    pose->bone_count = bone_count;
    pose->local_transforms = locals;
    pose->global_matrices = globals;
    pose->skin_matrices = skins;
    pose->globals_valid = false;
    pose->skin_valid = false;
    return RMJ_OK;
}

void rmj_anim_pose_destroy(rmj_anim_pose* pose) {
    if (!pose || !pose->alloc) return;
    const rmj_allocator* a = pose->alloc;
    rmj_u32 n = pose->bone_count;
    if (pose->local_transforms) {
        rmj_free_aligned(a, pose->local_transforms, sizeof(rmj_transform) * (rmj_usize)n,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (pose->global_matrices) {
        rmj_free_aligned(a, pose->global_matrices, sizeof(rmj_mat4) * (rmj_usize)n,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (pose->skin_matrices) {
        rmj_free_aligned(a, pose->skin_matrices, sizeof(rmj_mat4) * (rmj_usize)n,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    memset(pose, 0, sizeof(*pose));
}

rmj_result rmj_anim_pose_reset_to_bind(rmj_anim_pose* pose,
                                       const rmj_skeleton_registry* reg,
                                       rmj_skeleton_h skel) {
    if (!pose || !pose->local_transforms || !reg) return RMJ_ERR_INVALID_ARG;
    rmj_u32 n = rmj_skeleton_bone_count(reg, skel);
    if (n == 0U) return RMJ_ERR_STALE_HANDLE;
    if (pose->bone_count < n) return RMJ_ERR_CAPACITY;
    for (rmj_u32 i = 0U; i < n; ++i) {
        rmj_result r = rmj_skeleton_get_bone_bind_local(reg, skel, i, &pose->local_transforms[i]);
        if (!rmj_result_is_ok(r)) return r;
    }
    pose->globals_valid = false;
    pose->skin_valid = false;
    return RMJ_OK;
}

rmj_result rmj_anim_pose_copy(rmj_anim_pose* dst, const rmj_anim_pose* src) {
    if (!dst || !src || !dst->local_transforms || !src->local_transforms) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (dst->bone_count != src->bone_count) return RMJ_ERR_INVALID_ARG;
    if (dst == src) return RMJ_OK;
    rmj_usize n = (rmj_usize)src->bone_count;
    memcpy(dst->local_transforms, src->local_transforms, sizeof(rmj_transform) * n);
    if (src->globals_valid) {
        memcpy(dst->global_matrices, src->global_matrices, sizeof(rmj_mat4) * n);
    }
    if (src->skin_valid) {
        memcpy(dst->skin_matrices, src->skin_matrices, sizeof(rmj_mat4) * n);
    }
    dst->globals_valid = src->globals_valid;
    dst->skin_valid = src->skin_valid;
    return RMJ_OK;
}

rmj_result rmj_anim_pose_blend(rmj_anim_pose* out_pose,
                               const rmj_anim_pose* a,
                               const rmj_anim_pose* b,
                               rmj_f32 alpha) {
    if (!out_pose || !a || !b || !out_pose->local_transforms ||
        !a->local_transforms || !b->local_transforms || !isfinite(alpha)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (out_pose->bone_count != a->bone_count || a->bone_count != b->bone_count) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_f32 t = alpha < 0.0f ? 0.0f : (alpha > 1.0f ? 1.0f : alpha);
    for (rmj_u32 i = 0U; i < out_pose->bone_count; ++i) {
        const rmj_transform* ta = &a->local_transforms[i];
        const rmj_transform* tb = &b->local_transforms[i];
        out_pose->local_transforms[i].pos = rmj_v3_lerp(ta->pos, tb->pos, t);
        out_pose->local_transforms[i].rot = rmj_quat_slerp(ta->rot, tb->rot, t);
        out_pose->local_transforms[i].scale = rmj_v3_lerp(ta->scale, tb->scale, t);
    }
    out_pose->globals_valid = false;
    out_pose->skin_valid = false;
    return RMJ_OK;
}

rmj_result rmj_anim_pose_eval(rmj_anim_pose* pose,
                              const rmj_skeleton_registry* reg,
                              rmj_skeleton_h skel,
                              bool compute_skin) {
    if (!pose || !pose->local_transforms || !pose->global_matrices || !reg) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_result r = rmj_skeleton_eval_global_mats(reg, skel, pose->local_transforms, pose->bone_count,
                                                 pose->global_matrices, pose->bone_count);
    if (!rmj_result_is_ok(r)) return r;
    pose->globals_valid = true;
    if (compute_skin) {
        r = rmj_skeleton_compute_skin_mats(reg, skel, pose->global_matrices, pose->bone_count,
                                           pose->skin_matrices, pose->bone_count);
        if (!rmj_result_is_ok(r)) return r;
        pose->skin_valid = true;
    } else {
        pose->skin_valid = false;
    }
    return RMJ_OK;
}
