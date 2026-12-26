#include "ramanuj/animation/skeleton.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

#define RMJ_SKEL_HASH_EMPTY UINT32_MAX

typedef struct rmj_skeleton_data {
    bool          active;
    rmj_skeleton_h handle;
    char*         skel_name;
    rmj_usize     skel_name_bytes;
    rmj_u32       bone_count;

    rmj_u32*       parent_indices;
    rmj_u32*       topo_order;
    rmj_u32*       name_offsets;
    rmj_bone_id*   bone_ids;
    rmj_transform* bind_locals;
    rmj_mat4*      ibms;
    char*          string_blob;
    rmj_usize      string_bytes;

    rmj_u64*       hash_keys;
    rmj_u32*       hash_vals;
    rmj_u32        hash_cap;
} rmj_skeleton_data;

struct rmj_skeleton_registry {
    const rmj_allocator* alloc;
    rmj_u32              max_skeletons;
    rmj_handle_pool      handles;
    rmj_skeleton_data*   slots;
};

static bool v3_finite(rmj_vec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static bool quat_finite(rmj_quat q) {
    return isfinite(q.x) && isfinite(q.y) && isfinite(q.z) && isfinite(q.w);
}

static bool mat4_finite(rmj_mat4 m) {
    for (int i = 0; i < 16; ++i) {
        if (!isfinite(m.m[i])) return false;
    }
    return true;
}

static rmj_u32 next_pow2_u32(rmj_u32 v) {
    if (v <= 8U) return 8U;
    v--;
    v |= v >> 1U;
    v |= v >> 2U;
    v |= v >> 4U;
    v |= v >> 8U;
    v |= v >> 16U;
    return v + 1U;
}

rmj_bone_id rmj_bone_id_hash(const char* name) {
    rmj_u64 h = 14695981039346656037ULL;
    if (name) {
        const unsigned char* p = (const unsigned char*)name;
        while (*p) {
            h ^= (rmj_u64)(*p++);
            h *= 1099511628211ULL;
        }
    }
    return (rmj_bone_id){ h };
}

static rmj_u64 mix_u64(rmj_u64 x) {
    x ^= x >> 30U;
    x *= 0xbf58476d1ce4e5b9ULL;
    x ^= x >> 27U;
    x *= 0x94d049bb133111ebULL;
    x ^= x >> 31U;
    return x;
}

static rmj_bone_id unnamed_bone_id(rmj_u32 bone_index) {
    return (rmj_bone_id){ mix_u64(0xB04E000000000000ULL ^ (rmj_u64)(bone_index + 1U)) };
}

static void free_skeleton_data(const rmj_allocator* a, rmj_skeleton_data* s) {
    if (!s) return;
    rmj_u32 n = s->bone_count;
    if (s->skel_name && s->skel_name_bytes > 0U) {
        rmj_free_aligned(a, s->skel_name, s->skel_name_bytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (s->parent_indices) {
        rmj_free_aligned(a, s->parent_indices, sizeof(rmj_u32) * (rmj_usize)n, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (s->topo_order) {
        rmj_free_aligned(a, s->topo_order, sizeof(rmj_u32) * (rmj_usize)n, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (s->name_offsets) {
        rmj_free_aligned(a, s->name_offsets, sizeof(rmj_u32) * (rmj_usize)n, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (s->bone_ids) {
        rmj_free_aligned(a, s->bone_ids, sizeof(rmj_bone_id) * (rmj_usize)n, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (s->bind_locals) {
        rmj_free_aligned(a, s->bind_locals, sizeof(rmj_transform) * (rmj_usize)n, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (s->ibms) {
        rmj_free_aligned(a, s->ibms, sizeof(rmj_mat4) * (rmj_usize)n, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (s->string_blob && s->string_bytes > 0U) {
        rmj_free_aligned(a, s->string_blob, s->string_bytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (s->hash_keys) {
        rmj_free_aligned(a, s->hash_keys, sizeof(rmj_u64) * (rmj_usize)s->hash_cap, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (s->hash_vals) {
        rmj_free_aligned(a, s->hash_vals, sizeof(rmj_u32) * (rmj_usize)s->hash_cap, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    memset(s, 0, sizeof(*s));
}

static const rmj_skeleton_data* get_skel(const rmj_skeleton_registry* reg, rmj_skeleton_h skel) {
    if (!reg || !rmj_result_is_ok(rmj_handle_pool_validate(&reg->handles, skel.handle))) {
        return NULL;
    }
    const rmj_skeleton_data* s = &reg->slots[skel.handle.index];
    return s->active ? s : NULL;
}

static rmj_result compute_topo_order(const rmj_allocator* a, const rmj_bone_desc* bones,
                                     rmj_u32 n, rmj_u32* out_topo) {
    rmj_usize u32_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)n, sizeof(rmj_u32), &u32_bytes)) return RMJ_ERR_CAPACITY;
    rmj_u32* indeg = (rmj_u32*)rmj_alloc_aligned(a, u32_bytes, _Alignof(rmj_u32), RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    rmj_u32* child_head = (rmj_u32*)rmj_alloc_aligned(a, u32_bytes, _Alignof(rmj_u32), RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    rmj_u32* child_next = (rmj_u32*)rmj_alloc_aligned(a, u32_bytes, _Alignof(rmj_u32), RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    if (!indeg || !child_head || !child_next) {
        if (indeg) rmj_free_aligned(a, indeg, u32_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
        if (child_head) rmj_free_aligned(a, child_head, u32_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
        if (child_next) rmj_free_aligned(a, child_next, u32_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
        return RMJ_ERR_OUT_OF_MEMORY;
    }

    for (rmj_u32 i = 0U; i < n; ++i) {
        indeg[i] = 0U;
        child_head[i] = RMJ_BONE_NO_PARENT;
        child_next[i] = RMJ_BONE_NO_PARENT;
    }
    for (rmj_u32 i = 0U; i < n; ++i) {
        rmj_u32 p = bones[i].parent_index;
        if (p == RMJ_BONE_NO_PARENT) continue;
        if (p >= n || p == i) {
            rmj_free_aligned(a, indeg, u32_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
            rmj_free_aligned(a, child_head, u32_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
            rmj_free_aligned(a, child_next, u32_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
            return RMJ_ERR_INVALID_ARG;
        }
        indeg[i] = 1U;
        child_next[i] = child_head[p];
        child_head[p] = i;
    }

    rmj_u32 head = 0U, tail = 0U;
    for (rmj_u32 i = 0U; i < n; ++i) {
        if (indeg[i] == 0U) out_topo[tail++] = i;
    }
    while (head < tail) {
        rmj_u32 u = out_topo[head++];
        for (rmj_u32 c = child_head[u]; c != RMJ_BONE_NO_PARENT; c = child_next[c]) {
            if (--indeg[c] == 0U) out_topo[tail++] = c;
        }
    }

    rmj_free_aligned(a, indeg, u32_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    rmj_free_aligned(a, child_head, u32_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    rmj_free_aligned(a, child_next, u32_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    return (tail == n) ? RMJ_OK : RMJ_ERR_INVALID_ARG; /* tail < n means cycle detected */
}

static void eval_globals_from_data(const rmj_skeleton_data* s, const rmj_transform* local_poses,
                                   rmj_mat4* out_global_mats) {
    for (rmj_u32 k = 0U; k < s->bone_count; ++k) {
        rmj_u32 bi = s->topo_order[k];
        rmj_mat4 lm = rmj_transform_to_mat4(local_poses[bi]);
        rmj_u32 p = s->parent_indices[bi];
        if (p == RMJ_BONE_NO_PARENT) {
            out_global_mats[bi] = lm;
        } else {
            out_global_mats[bi] = rmj_mat4_mul(out_global_mats[p], lm);
        }
    }
}

rmj_result rmj_skeleton_registry_create(const rmj_skeleton_registry_desc* desc,
                                        rmj_skeleton_registry** out_reg) {
    if (!desc || !out_reg || desc->struct_size < sizeof(rmj_skeleton_registry_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_reg = NULL;
    rmj_u32 max_s = desc->max_skeletons ? desc->max_skeletons : 256U;
    rmj_usize slots_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)max_s, sizeof(rmj_skeleton_data), &slots_bytes)) {
        return RMJ_ERR_CAPACITY;
    }
    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_skeleton_registry* reg = (rmj_skeleton_registry*)rmj_alloc_aligned(
        a, sizeof(rmj_skeleton_registry), _Alignof(rmj_skeleton_registry),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!reg) return RMJ_ERR_OUT_OF_MEMORY;
    memset(reg, 0, sizeof(*reg));
    reg->alloc = a;
    reg->max_skeletons = max_s;

    rmj_handle_pool_desc hpd = RMJ_DESC_INIT(rmj_handle_pool_desc);
    hpd.alloc = a;
    hpd.initial_capacity = max_s;
    hpd.tag = RMJ_MEM_ANIMATION;
    rmj_result r = rmj_handle_pool_init(&reg->handles, &hpd);
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(a, reg, sizeof(*reg), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        return r;
    }
    reg->slots = (rmj_skeleton_data*)rmj_alloc_aligned(
        a, slots_bytes, _Alignof(rmj_skeleton_data), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!reg->slots) {
        rmj_handle_pool_destroy(&reg->handles);
        rmj_free_aligned(a, reg, sizeof(*reg), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(reg->slots, 0, slots_bytes);
    *out_reg = reg;
    return RMJ_OK;
}

void rmj_skeleton_registry_destroy(rmj_skeleton_registry* reg) {
    if (!reg) return;
    const rmj_allocator* a = reg->alloc;
    if (reg->slots) {
        for (rmj_u32 i = 0U; i < reg->max_skeletons; ++i) {
            if (reg->slots[i].active) free_skeleton_data(a, &reg->slots[i]);
        }
        rmj_free_aligned(a, reg->slots, sizeof(rmj_skeleton_data) * (rmj_usize)reg->max_skeletons,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    rmj_handle_pool_destroy(&reg->handles);
    rmj_free_aligned(a, reg, sizeof(*reg), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
}

rmj_result rmj_skeleton_create(rmj_skeleton_registry* reg,
                               const rmj_skeleton_desc* desc,
                               rmj_skeleton_h* out_skel) {
    if (!reg || !desc || !out_skel || desc->struct_size < sizeof(rmj_skeleton_desc) ||
        !desc->bones || desc->bone_count == 0U || desc->bone_count > RMJ_SKELETON_MAX_BONES) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_skel = RMJ_SKELETON_H_INVALID;
    if (rmj_handle_pool_live_count(&reg->handles) >= reg->max_skeletons) {
        return RMJ_ERR_CAPACITY;
    }

    const rmj_allocator* a = reg->alloc;
    rmj_u32 n = desc->bone_count;

    /* Validate transforms, IBMs, and compute total string table size */
    rmj_usize total_str = 1U; /* byte 0 is empty string "" */
    for (rmj_u32 i = 0U; i < n; ++i) {
        const rmj_bone_desc* bd = &desc->bones[i];
        if (!v3_finite(bd->local_bind_pose.pos) || !quat_finite(bd->local_bind_pose.rot) ||
            !v3_finite(bd->local_bind_pose.scale)) {
            return RMJ_ERR_INVALID_ARG;
        }
        rmj_f32 qlen_sq = rmj_quat_dot(bd->local_bind_pose.rot, bd->local_bind_pose.rot);
        if (!isfinite(qlen_sq) || qlen_sq < 1e-8f) {
            return RMJ_ERR_INVALID_ARG;
        }
        if (bd->has_inverse_bind && !mat4_finite(bd->inverse_bind_matrix)) {
            return RMJ_ERR_INVALID_ARG;
        }
        if (bd->name && bd->name[0] != '\0') {
            rmj_usize blen = strlen(bd->name);
            if (blen > 1024U || total_str > UINT32_MAX - (blen + 1U)) {
                return RMJ_ERR_INVALID_ARG;
            }
            total_str += blen + 1U;
        }
    }

    rmj_usize u32_bytes = 0U, id_bytes = 0U, tr_bytes = 0U, m4_bytes = 0U, hk_bytes = 0U, hv_bytes = 0U;
    rmj_u32 hash_cap = next_pow2_u32(n * 2U);
    if (!rmj_mul_size_checked((rmj_usize)n, sizeof(rmj_u32), &u32_bytes) ||
        !rmj_mul_size_checked((rmj_usize)n, sizeof(rmj_bone_id), &id_bytes) ||
        !rmj_mul_size_checked((rmj_usize)n, sizeof(rmj_transform), &tr_bytes) ||
        !rmj_mul_size_checked((rmj_usize)n, sizeof(rmj_mat4), &m4_bytes) ||
        !rmj_mul_size_checked((rmj_usize)hash_cap, sizeof(rmj_u64), &hk_bytes) ||
        !rmj_mul_size_checked((rmj_usize)hash_cap, sizeof(rmj_u32), &hv_bytes)) {
        return RMJ_ERR_CAPACITY;
    }

    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&reg->handles, &h);
    if (!rmj_result_is_ok(r) || h.index >= reg->max_skeletons) {
        if (rmj_result_is_ok(r)) (void)rmj_handle_pool_free(&reg->handles, h);
        return rmj_result_is_ok(r) ? RMJ_ERR_CAPACITY : r;
    }

    rmj_skeleton_data s;
    memset(&s, 0, sizeof(s));
    s.bone_count = n;
    s.hash_cap = hash_cap;
    s.string_bytes = total_str;

    if (desc->name && desc->name[0] != '\0') {
        rmj_usize nlen = strlen(desc->name) + 1U;
        s.skel_name = (char*)rmj_alloc_aligned(a, nlen, 16U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        if (!s.skel_name) { r = RMJ_ERR_OUT_OF_MEMORY; goto fail; }
        memcpy(s.skel_name, desc->name, nlen);
        s.skel_name_bytes = nlen;
    }
    s.parent_indices = (rmj_u32*)rmj_alloc_aligned(a, u32_bytes, _Alignof(rmj_u32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    s.topo_order = (rmj_u32*)rmj_alloc_aligned(a, u32_bytes, _Alignof(rmj_u32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    s.name_offsets = (rmj_u32*)rmj_alloc_aligned(a, u32_bytes, _Alignof(rmj_u32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    s.bone_ids = (rmj_bone_id*)rmj_alloc_aligned(a, id_bytes, _Alignof(rmj_bone_id), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    s.bind_locals = (rmj_transform*)rmj_alloc_aligned(a, tr_bytes, _Alignof(rmj_transform), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    s.ibms = (rmj_mat4*)rmj_alloc_aligned(a, m4_bytes, _Alignof(rmj_mat4), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    s.string_blob = (char*)rmj_alloc_aligned(a, total_str, 16U, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    s.hash_keys = (rmj_u64*)rmj_alloc_aligned(a, hk_bytes, _Alignof(rmj_u64), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    s.hash_vals = (rmj_u32*)rmj_alloc_aligned(a, hv_bytes, _Alignof(rmj_u32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!s.parent_indices || !s.topo_order || !s.name_offsets || !s.bone_ids ||
        !s.bind_locals || !s.ibms || !s.string_blob || !s.hash_keys || !s.hash_vals) {
        r = RMJ_ERR_OUT_OF_MEMORY;
        goto fail;
    }

    r = compute_topo_order(a, desc->bones, n, s.topo_order);
    if (!rmj_result_is_ok(r)) goto fail;

    s.string_blob[0] = '\0';
    memset(s.hash_keys, 0, hk_bytes);
    for (rmj_u32 i = 0U; i < hash_cap; ++i) s.hash_vals[i] = RMJ_SKEL_HASH_EMPTY;

    rmj_u32 write_off = 1U;
    rmj_u32 mask = hash_cap - 1U;
    for (rmj_u32 i = 0U; i < n; ++i) {
        const rmj_bone_desc* bd = &desc->bones[i];
        s.parent_indices[i] = bd->parent_index;
        s.bind_locals[i].pos = bd->local_bind_pose.pos;
        s.bind_locals[i].rot = rmj_quat_norm(bd->local_bind_pose.rot);
        s.bind_locals[i].scale = bd->local_bind_pose.scale;

        if (bd->name && bd->name[0] != '\0') {
            rmj_usize blen = strlen(bd->name);
            s.name_offsets[i] = write_off;
            memcpy(s.string_blob + write_off, bd->name, blen + 1U);
            write_off += (rmj_u32)(blen + 1U);
            s.bone_ids[i] = rmj_bone_id_hash(bd->name);
        } else {
            s.name_offsets[i] = 0U;
            s.bone_ids[i] = unnamed_bone_id(i);
        }

        /* Insert into O(1) lookup table; reject duplicate non-empty names */
        rmj_u32 slot = (rmj_u32)(mix_u64(s.bone_ids[i].value) & (rmj_u64)mask);
        bool inserted = false;
        for (rmj_u32 probe = 0U; probe < hash_cap; ++probe) {
            if (s.hash_vals[slot] == RMJ_SKEL_HASH_EMPTY) {
                s.hash_keys[slot] = s.bone_ids[i].value;
                s.hash_vals[slot] = i;
                inserted = true;
                break;
            }
            rmj_u32 existing = s.hash_vals[slot];
            if (s.name_offsets[i] != 0U && s.name_offsets[existing] != 0U &&
                strcmp(s.string_blob + s.name_offsets[existing], s.string_blob + s.name_offsets[i]) == 0) {
                r = RMJ_ERR_INVALID_ARG;
                goto fail;
            }
            slot = (slot + 1U) & mask;
        }
        if (!inserted) { r = RMJ_ERR_CAPACITY; goto fail; }
    }

    /* Evaluate bind pose global matrices to compute missing IBMs & verify non-singularity */
    bool need_auto_ibm = false;
    for (rmj_u32 i = 0U; i < n; ++i) {
        if (!desc->bones[i].has_inverse_bind) { need_auto_ibm = true; break; }
    }
    if (need_auto_ibm) {
        rmj_mat4* bind_globals = (rmj_mat4*)rmj_alloc_aligned(a, m4_bytes, _Alignof(rmj_mat4), RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
        if (!bind_globals) { r = RMJ_ERR_OUT_OF_MEMORY; goto fail; }
        eval_globals_from_data(&s, s.bind_locals, bind_globals);
        for (rmj_u32 i = 0U; i < n; ++i) {
            if (desc->bones[i].has_inverse_bind) {
                s.ibms[i] = desc->bones[i].inverse_bind_matrix;
            } else if (!rmj_mat4_inverse(bind_globals[i], &s.ibms[i])) {
                rmj_free_aligned(a, bind_globals, m4_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
                r = RMJ_ERR_INVALID_ARG;
                goto fail;
            }
        }
        rmj_free_aligned(a, bind_globals, m4_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    } else {
        for (rmj_u32 i = 0U; i < n; ++i) {
            s.ibms[i] = desc->bones[i].inverse_bind_matrix;
        }
    }

    s.active = true;
    s.handle.handle = h;
    reg->slots[h.index] = s;
    out_skel->handle = h;
    return RMJ_OK;

fail:
    free_skeleton_data(a, &s);
    (void)rmj_handle_pool_free(&reg->handles, h);
    return r;
}

rmj_result rmj_skeleton_destroy(rmj_skeleton_registry* reg, rmj_skeleton_h skel) {
    if (!reg) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&reg->handles, skel.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    rmj_skeleton_data* s = &reg->slots[skel.handle.index];
    if (!s->active) return RMJ_ERR_STALE_HANDLE;
    free_skeleton_data(reg->alloc, s);
    return rmj_handle_pool_free(&reg->handles, skel.handle);
}

bool rmj_skeleton_is_valid(const rmj_skeleton_registry* reg, rmj_skeleton_h skel) {
    return get_skel(reg, skel) != NULL;
}

const char* rmj_skeleton_get_name(const rmj_skeleton_registry* reg, rmj_skeleton_h skel) {
    const rmj_skeleton_data* s = get_skel(reg, skel);
    return (s && s->skel_name) ? s->skel_name : "";
}

rmj_u32 rmj_skeleton_bone_count(const rmj_skeleton_registry* reg, rmj_skeleton_h skel) {
    const rmj_skeleton_data* s = get_skel(reg, skel);
    return s ? s->bone_count : 0U;
}

rmj_u32 rmj_skeleton_find_bone(const rmj_skeleton_registry* reg, rmj_skeleton_h skel, const char* name) {
    const rmj_skeleton_data* s = get_skel(reg, skel);
    if (!s || !name || name[0] == '\0') return RMJ_BONE_INVALID;
    rmj_bone_id id = rmj_bone_id_hash(name);
    rmj_u32 mask = s->hash_cap - 1U;
    rmj_u32 slot = (rmj_u32)(mix_u64(id.value) & (rmj_u64)mask);
    for (rmj_u32 probe = 0U; probe < s->hash_cap; ++probe) {
        rmj_u32 idx = s->hash_vals[slot];
        if (idx == RMJ_SKEL_HASH_EMPTY) return RMJ_BONE_INVALID;
        if (s->hash_keys[slot] == id.value && s->name_offsets[idx] != 0U &&
            strcmp(s->string_blob + s->name_offsets[idx], name) == 0) {
            return idx;
        }
        slot = (slot + 1U) & mask;
    }
    return RMJ_BONE_INVALID;
}

rmj_u32 rmj_skeleton_find_bone_by_id(const rmj_skeleton_registry* reg, rmj_skeleton_h skel, rmj_bone_id id) {
    const rmj_skeleton_data* s = get_skel(reg, skel);
    if (!s) return RMJ_BONE_INVALID;
    rmj_u32 mask = s->hash_cap - 1U;
    rmj_u32 slot = (rmj_u32)(mix_u64(id.value) & (rmj_u64)mask);
    for (rmj_u32 probe = 0U; probe < s->hash_cap; ++probe) {
        rmj_u32 idx = s->hash_vals[slot];
        if (idx == RMJ_SKEL_HASH_EMPTY) return RMJ_BONE_INVALID;
        if (s->hash_keys[slot] == id.value) return idx;
        slot = (slot + 1U) & mask;
    }
    return RMJ_BONE_INVALID;
}

const char* rmj_skeleton_get_bone_name(const rmj_skeleton_registry* reg, rmj_skeleton_h skel, rmj_u32 bone_index) {
    const rmj_skeleton_data* s = get_skel(reg, skel);
    if (!s || bone_index >= s->bone_count) return "";
    return s->string_blob + s->name_offsets[bone_index];
}

rmj_bone_id rmj_skeleton_get_bone_id(const rmj_skeleton_registry* reg, rmj_skeleton_h skel, rmj_u32 bone_index) {
    const rmj_skeleton_data* s = get_skel(reg, skel);
    if (!s || bone_index >= s->bone_count) return (rmj_bone_id){ 0ULL };
    return s->bone_ids[bone_index];
}

rmj_u32 rmj_skeleton_get_bone_parent(const rmj_skeleton_registry* reg, rmj_skeleton_h skel, rmj_u32 bone_index) {
    const rmj_skeleton_data* s = get_skel(reg, skel);
    if (!s || bone_index >= s->bone_count) return RMJ_BONE_NO_PARENT;
    return s->parent_indices[bone_index];
}

rmj_result rmj_skeleton_get_bone_bind_local(const rmj_skeleton_registry* reg, rmj_skeleton_h skel,
                                            rmj_u32 bone_index, rmj_transform* out_local) {
    if (!out_local) return RMJ_ERR_INVALID_ARG;
    const rmj_skeleton_data* s = get_skel(reg, skel);
    if (!s) return RMJ_ERR_STALE_HANDLE;
    if (bone_index >= s->bone_count) return RMJ_ERR_INVALID_ARG;
    *out_local = s->bind_locals[bone_index];
    return RMJ_OK;
}

rmj_result rmj_skeleton_get_bone_ibm(const rmj_skeleton_registry* reg, rmj_skeleton_h skel,
                                     rmj_u32 bone_index, rmj_mat4* out_ibm) {
    if (!out_ibm) return RMJ_ERR_INVALID_ARG;
    const rmj_skeleton_data* s = get_skel(reg, skel);
    if (!s) return RMJ_ERR_STALE_HANDLE;
    if (bone_index >= s->bone_count) return RMJ_ERR_INVALID_ARG;
    *out_ibm = s->ibms[bone_index];
    return RMJ_OK;
}

rmj_result rmj_skeleton_get_topo_order(const rmj_skeleton_registry* reg, rmj_skeleton_h skel,
                                       const rmj_u32** out_order, rmj_u32* out_count) {
    if (!out_order || !out_count) return RMJ_ERR_INVALID_ARG;
    const rmj_skeleton_data* s = get_skel(reg, skel);
    if (!s) return RMJ_ERR_STALE_HANDLE;
    *out_order = s->topo_order;
    *out_count = s->bone_count;
    return RMJ_OK;
}

rmj_result rmj_skeleton_eval_bind_pose(const rmj_skeleton_registry* reg, rmj_skeleton_h skel,
                                       rmj_mat4* out_global_mats, rmj_u32 mat_capacity) {
    if (!out_global_mats) return RMJ_ERR_INVALID_ARG;
    const rmj_skeleton_data* s = get_skel(reg, skel);
    if (!s) return RMJ_ERR_STALE_HANDLE;
    if (mat_capacity < s->bone_count) return RMJ_ERR_CAPACITY;
    eval_globals_from_data(s, s->bind_locals, out_global_mats);
    return RMJ_OK;
}

rmj_result rmj_skeleton_eval_global_mats(const rmj_skeleton_registry* reg, rmj_skeleton_h skel,
                                         const rmj_transform* local_poses, rmj_u32 local_count,
                                         rmj_mat4* out_global_mats, rmj_u32 mat_capacity) {
    if (!local_poses || !out_global_mats) return RMJ_ERR_INVALID_ARG;
    const rmj_skeleton_data* s = get_skel(reg, skel);
    if (!s) return RMJ_ERR_STALE_HANDLE;
    if (local_count < s->bone_count || mat_capacity < s->bone_count) return RMJ_ERR_CAPACITY;
    eval_globals_from_data(s, local_poses, out_global_mats);
    return RMJ_OK;
}

rmj_result rmj_skeleton_compute_skin_mats(const rmj_skeleton_registry* reg, rmj_skeleton_h skel,
                                          const rmj_mat4* global_mats, rmj_u32 global_count,
                                          rmj_mat4* out_skin_mats, rmj_u32 skin_capacity) {
    if (!global_mats || !out_skin_mats) return RMJ_ERR_INVALID_ARG;
    const rmj_skeleton_data* s = get_skel(reg, skel);
    if (!s) return RMJ_ERR_STALE_HANDLE;
    if (global_count < s->bone_count || skin_capacity < s->bone_count) return RMJ_ERR_CAPACITY;
    for (rmj_u32 i = 0U; i < s->bone_count; ++i) {
        out_skin_mats[i] = rmj_mat4_mul(global_mats[i], s->ibms[i]);
    }
    return RMJ_OK;
}
