#include "animation_internal.h"
#include "ramanuj/animation/animation_layers.h"

#include <math.h>
#include <string.h>

static rmj_f32 clamp01(rmj_f32 v) {
    return (v < 0.0f) ? 0.0f : ((v > 1.0f) ? 1.0f : v);
}

rmj_result rmj_bone_mask_init(rmj_bone_mask* mask,
                              const rmj_allocator* alloc,
                              rmj_u32 bone_count,
                              rmj_f32 default_weight) {
    if (!mask || bone_count == 0U || bone_count > RMJ_SKELETON_MAX_BONES ||
        !isfinite(default_weight)) {
        return RMJ_ERR_INVALID_ARG;
    }
    memset(mask, 0, sizeof(*mask));
    rmj_usize bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)bone_count, sizeof(rmj_f32), &bytes)) {
        return RMJ_ERR_CAPACITY;
    }
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_f32* w = (rmj_f32*)rmj_alloc_aligned(a, bytes, _Alignof(rmj_f32),
                                             RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!w) return RMJ_ERR_OUT_OF_MEMORY;
    rmj_f32 cw = clamp01(default_weight);
    for (rmj_u32 i = 0U; i < bone_count; ++i) w[i] = cw;
    mask->alloc = a;
    mask->weights = w;
    mask->bone_count = bone_count;
    return RMJ_OK;
}

void rmj_bone_mask_destroy(rmj_bone_mask* mask) {
    if (!mask || !mask->alloc) return;
    if (mask->weights && mask->bone_count > 0U) {
        rmj_free_aligned(mask->alloc, mask->weights, sizeof(rmj_f32) * (rmj_usize)mask->bone_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    memset(mask, 0, sizeof(*mask));
}

rmj_result rmj_bone_mask_fill(rmj_bone_mask* mask, rmj_f32 weight) {
    if (!mask || !mask->weights || !isfinite(weight)) return RMJ_ERR_INVALID_ARG;
    rmj_f32 cw = clamp01(weight);
    for (rmj_u32 i = 0U; i < mask->bone_count; ++i) mask->weights[i] = cw;
    return RMJ_OK;
}

rmj_result rmj_bone_mask_set_bone(rmj_bone_mask* mask, rmj_u32 bone_index, rmj_f32 weight) {
    if (!mask || !mask->weights || bone_index >= mask->bone_count || !isfinite(weight)) {
        return RMJ_ERR_INVALID_ARG;
    }
    mask->weights[bone_index] = clamp01(weight);
    return RMJ_OK;
}

rmj_result rmj_bone_mask_set_by_name(rmj_bone_mask* mask,
                                     const rmj_skeleton_registry* skel_reg,
                                     rmj_skeleton_h skel,
                                     const char* bone_name,
                                     rmj_f32 weight) {
    if (!mask || !mask->weights || !skel_reg || !bone_name || !isfinite(weight)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!rmj_skeleton_is_valid(skel_reg, skel)) return RMJ_ERR_STALE_HANDLE;
    rmj_u32 idx = rmj_skeleton_find_bone(skel_reg, skel, bone_name);
    if (idx == RMJ_BONE_INVALID) return RMJ_ERR_NOT_FOUND;
    if (idx >= mask->bone_count) return RMJ_ERR_CAPACITY;
    mask->weights[idx] = clamp01(weight);
    return RMJ_OK;
}

rmj_result rmj_bone_mask_set_branch(rmj_bone_mask* mask,
                                    const rmj_skeleton_registry* skel_reg,
                                    rmj_skeleton_h skel,
                                    rmj_u32 root_bone_index,
                                    rmj_f32 weight,
                                    bool include_root) {
    if (!mask || !mask->weights || !skel_reg || !isfinite(weight)) {
        return RMJ_ERR_INVALID_ARG;
    }
    const rmj_u32* topo = NULL;
    rmj_u32 bcnt = 0U;
    rmj_result r = rmj_skeleton_get_topo_order(skel_reg, skel, &topo, &bcnt);
    if (!rmj_result_is_ok(r)) return r;
    if (root_bone_index >= bcnt) return RMJ_ERR_INVALID_ARG;
    if (mask->bone_count < bcnt) return RMJ_ERR_CAPACITY;

    /* Scratch bitset (1 byte per bone) marks subtree membership in one topological pass */
    rmj_u8* in_tree = (rmj_u8*)rmj_alloc_aligned(mask->alloc, (rmj_usize)bcnt, 1U,
                                                 RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    if (!in_tree) return RMJ_ERR_OUT_OF_MEMORY;
    memset(in_tree, 0, (rmj_usize)bcnt);
    in_tree[root_bone_index] = 1U;

    rmj_f32 cw = clamp01(weight);
    for (rmj_u32 k = 0U; k < bcnt; ++k) {
        rmj_u32 bi = topo[k];
        if (bi == root_bone_index) {
            if (include_root) mask->weights[bi] = cw;
            continue;
        }
        rmj_u32 parent = rmj_skeleton_get_bone_parent(skel_reg, skel, bi);
        if (parent < bcnt && in_tree[parent]) {
            in_tree[bi] = 1U;
            mask->weights[bi] = cw;
        }
    }
    rmj_free_aligned(mask->alloc, in_tree, (rmj_usize)bcnt, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    return RMJ_OK;
}

rmj_result rmj_bone_mask_set_branch_by_name(rmj_bone_mask* mask,
                                            const rmj_skeleton_registry* skel_reg,
                                            rmj_skeleton_h skel,
                                            const char* root_bone_name,
                                            rmj_f32 weight,
                                            bool include_root) {
    if (!mask || !mask->weights || !skel_reg || !root_bone_name || !isfinite(weight)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!rmj_skeleton_is_valid(skel_reg, skel)) return RMJ_ERR_STALE_HANDLE;
    rmj_u32 idx = rmj_skeleton_find_bone(skel_reg, skel, root_bone_name);
    if (idx == RMJ_BONE_INVALID) return RMJ_ERR_NOT_FOUND;
    return rmj_bone_mask_set_branch(mask, skel_reg, skel, idx, weight, include_root);
}

rmj_result rmj_anim_clip_sample_masked(const rmj_anim_clip_registry* clip_reg,
                                       rmj_anim_clip_h clip,
                                       rmj_f32 time_sec,
                                       bool loop,
                                       const rmj_bone_mask* mask,
                                       rmj_anim_pose* out_pose) {
    if (mask && !mask->weights) return RMJ_ERR_INVALID_ARG;
    return rmj_anim_clip_sample_internal(
        clip_reg, clip, time_sec, loop,
        mask ? mask->weights : NULL,
        mask ? mask->bone_count : 0U,
        out_pose
    );
}

rmj_result rmj_anim_layer_apply(rmj_anim_pose* base_pose,
                                const rmj_anim_layer_desc* layer) {
    if (!base_pose || !base_pose->local_transforms || !layer ||
        !layer->pose || !layer->pose->local_transforms || !isfinite(layer->weight)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (layer->mode != RMJ_ANIM_LAYER_OVERRIDE && layer->mode != RMJ_ANIM_LAYER_ADDITIVE) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_u32 n = base_pose->bone_count;
    if (layer->pose->bone_count != n) return RMJ_ERR_INVALID_ARG;
    if (layer->mask && (!layer->mask->weights || layer->mask->bone_count != n)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (layer->mode == RMJ_ANIM_LAYER_ADDITIVE) {
        if (!layer->ref_pose || !layer->ref_pose->local_transforms ||
            layer->ref_pose->bone_count != n) {
            return RMJ_ERR_INVALID_ARG;
        }
    }

    rmj_f32 lw = clamp01(layer->weight);
    if (lw <= 1e-6f) return RMJ_OK;

    for (rmj_u32 i = 0U; i < n; ++i) {
        rmj_f32 mw = layer->mask ? clamp01(layer->mask->weights[i]) : 1.0f;
        rmj_f32 w = lw * mw;
        if (w <= 1e-6f) continue;

        rmj_transform* bt = &base_pose->local_transforms[i];
        const rmj_transform* lt = &layer->pose->local_transforms[i];

        if (layer->mode == RMJ_ANIM_LAYER_OVERRIDE) {
            bt->pos = rmj_v3_lerp(bt->pos, lt->pos, w);
            bt->rot = rmj_quat_slerp(bt->rot, lt->rot, w);
            bt->scale = rmj_v3_lerp(bt->scale, lt->scale, w);
        } else {
            const rmj_transform* rt = &layer->ref_pose->local_transforms[i];
            rmj_vec3 dp = rmj_v3_sub(lt->pos, rt->pos);
            rmj_quat dq = rmj_quat_norm(rmj_quat_mul(lt->rot, rmj_quat_conj(rt->rot)));
            rmj_quat scaled_dq = rmj_quat_slerp(rmj_quat_id(), dq, w);
            rmj_vec3 ds = rmj_v3(
                (fabsf(rt->scale.x) > 1e-6f) ? (lt->scale.x / rt->scale.x) : 1.0f,
                (fabsf(rt->scale.y) > 1e-6f) ? (lt->scale.y / rt->scale.y) : 1.0f,
                (fabsf(rt->scale.z) > 1e-6f) ? (lt->scale.z / rt->scale.z) : 1.0f
            );
            bt->pos = rmj_v3_add(bt->pos, rmj_v3_scale(dp, w));
            bt->rot = rmj_quat_norm(rmj_quat_mul(scaled_dq, bt->rot));
            bt->scale = rmj_v3_mul(bt->scale, rmj_v3_lerp(rmj_v3(1.0f, 1.0f, 1.0f), ds, w));
        }
    }
    base_pose->globals_valid = false;
    base_pose->skin_valid = false;
    return RMJ_OK;
}

rmj_result rmj_anim_layer_stack_eval(rmj_anim_pose* out_pose,
                                     const rmj_anim_layer_desc* layers,
                                     rmj_u32 layer_count,
                                     const rmj_skeleton_registry* skel_reg,
                                     rmj_skeleton_h skel,
                                     bool eval_globals,
                                     bool compute_skin) {
    if (!out_pose || !out_pose->local_transforms ||
        (layer_count > 0U && !layers)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (eval_globals && (!skel_reg || !rmj_skeleton_is_valid(skel_reg, skel))) {
        return eval_globals && skel_reg ? RMJ_ERR_STALE_HANDLE : RMJ_ERR_INVALID_ARG;
    }
    for (rmj_u32 i = 0U; i < layer_count; ++i) {
        const rmj_anim_layer_desc* l = &layers[i];
        if (!l->pose || !l->pose->local_transforms || !isfinite(l->weight) ||
            (l->mode != RMJ_ANIM_LAYER_OVERRIDE && l->mode != RMJ_ANIM_LAYER_ADDITIVE) ||
            l->pose->bone_count != out_pose->bone_count ||
            (l->mask && (!l->mask->weights || l->mask->bone_count != out_pose->bone_count)) ||
            (l->mode == RMJ_ANIM_LAYER_ADDITIVE &&
             (!l->ref_pose || !l->ref_pose->local_transforms ||
              l->ref_pose->bone_count != out_pose->bone_count))) {
            return RMJ_ERR_INVALID_ARG;
        }
    }
    for (rmj_u32 i = 0U; i < layer_count; ++i) {
        rmj_result r = rmj_anim_layer_apply(out_pose, &layers[i]);
        if (!rmj_result_is_ok(r)) return r;
    }
    if (eval_globals) {
        return rmj_anim_pose_eval(out_pose, skel_reg, skel, compute_skin);
    }
    return RMJ_OK;
}
