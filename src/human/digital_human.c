#include "ramanuj/human/digital_human.h"

#include <math.h>
#include <stdatomic.h>
#include <stddef.h>
#include <string.h>

_Static_assert(sizeof(rmj_skin_material_params) == 64U, "rmj_skin_material_params must be 64B std140");
_Static_assert(offsetof(rmj_skin_material_params, albedo_roughness) == 0U, "skin offset 0");
_Static_assert(offsetof(rmj_skin_material_params, sss_tint_radius) == 16U, "skin offset 16");
_Static_assert(offsetof(rmj_skin_material_params, spec_dual_lobe) == 32U, "skin offset 32");
_Static_assert(offsetof(rmj_skin_material_params, translucency_params) == 48U, "skin offset 48");

_Static_assert(sizeof(rmj_hair_material_params) == 48U, "rmj_hair_material_params must be 48B std140");
_Static_assert(offsetof(rmj_hair_material_params, melanin_red_rough) == 0U, "hair offset 0");
_Static_assert(offsetof(rmj_hair_material_params, tint_shift) == 16U, "hair offset 16");
_Static_assert(offsetof(rmj_hair_material_params, lobe_weights) == 32U, "hair offset 32");

_Static_assert(sizeof(rmj_eye_material_gpu_params) == 64U, "rmj_eye_material_gpu_params must be 64B std140");
_Static_assert(offsetof(rmj_eye_material_gpu_params, iris_color_radius) == 0U, "eye offset 0");
_Static_assert(offsetof(rmj_eye_material_gpu_params, sclera_color_sss) == 16U, "eye offset 16");
_Static_assert(offsetof(rmj_eye_material_gpu_params, refraction_params) == 32U, "eye offset 32");
_Static_assert(offsetof(rmj_eye_material_gpu_params, eye_forward_limbus) == 48U, "eye offset 48");

static bool v3_finite(rmj_vec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static bool v4_finite(rmj_vec4 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z) && isfinite(v.w);
}

static rmj_f32 clampf(rmj_f32 x, rmj_f32 lo, rmj_f32 hi) {
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

static rmj_u64 fnv1a_str(const char* s) {
    rmj_u64 h = 14695981039346656037ULL;
    for (const unsigned char* p = (const unsigned char*)s; *p; ++p) {
        h ^= (rmj_u64)(*p);
        h *= 1099511628211ULL;
    }
    return h ? h : 1ULL;
}

static rmj_u32 next_pow2(rmj_u32 x) {
    rmj_u32 p = 8U;
    while (p < x && p < (1U << 30)) p <<= 1U;
    return p;
}

/* ============================================================================
 * 1. Sparse Morph Target / Blendshape Bank
 * ============================================================================ */

typedef struct morph_target_rt {
    char    name[RMJ_HUMAN_NAME_CAP];
    rmj_u32 target_id;
    rmj_u32 delta_offset;
    rmj_u32 delta_count;
} morph_target_rt;

typedef struct morph_hash_slot {
    rmj_u64 hash;
    rmj_u32 index; /* UINT32_MAX = empty */
} morph_hash_slot;

struct rmj_morph_bank {
    const rmj_allocator* alloc;
    _Atomic rmj_u32      ref_count;
    rmj_u32              vertex_count;
    rmj_u32              target_count;
    rmj_u32              delta_total;
    rmj_u32              hash_mask;
    morph_target_rt*     targets;
    rmj_morph_delta*     deltas;
    morph_hash_slot*     hash_table;
};

static rmj_u32 morph_hash_find_internal(const rmj_morph_bank* b, const char* name) {
    if (!name || !name[0] || !b->hash_table) return UINT32_MAX;
    rmj_u64 h = fnv1a_str(name);
    rmj_u32 idx = (rmj_u32)(h & b->hash_mask);
    for (rmj_u32 probe = 0U; probe <= b->hash_mask; ++probe) {
        const morph_hash_slot* sl = &b->hash_table[idx];
        if (sl->index == UINT32_MAX) return UINT32_MAX;
        if (sl->hash == h && strcmp(b->targets[sl->index].name, name) == 0) {
            return sl->index;
        }
        idx = (idx + 1U) & b->hash_mask;
    }
    return UINT32_MAX;
}

static bool morph_hash_insert(rmj_morph_bank* b, const char* name, rmj_u32 target_idx) {
    rmj_u64 h = fnv1a_str(name);
    rmj_u32 idx = (rmj_u32)(h & b->hash_mask);
    for (rmj_u32 probe = 0U; probe <= b->hash_mask; ++probe) {
        morph_hash_slot* sl = &b->hash_table[idx];
        if (sl->index == UINT32_MAX) {
            sl->hash = h;
            sl->index = target_idx;
            return true;
        }
        if (sl->hash == h && strcmp(b->targets[sl->index].name, name) == 0) {
            return false; /* duplicate */
        }
        idx = (idx + 1U) & b->hash_mask;
    }
    return false;
}

static void morph_bank_free_contents(rmj_morph_bank* b) {
    const rmj_allocator* a = b->alloc;
    if (b->hash_table) {
        rmj_free_aligned(a, b->hash_table, sizeof(morph_hash_slot) * (rmj_usize)(b->hash_mask + 1U),
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (b->deltas && b->delta_total > 0U) {
        rmj_free_aligned(a, b->deltas, sizeof(rmj_morph_delta) * (rmj_usize)b->delta_total,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (b->targets && b->target_count > 0U) {
        rmj_free_aligned(a, b->targets, sizeof(morph_target_rt) * (rmj_usize)b->target_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
}

rmj_result rmj_morph_bank_create(const rmj_morph_bank_desc* desc, rmj_morph_bank** out_bank) {
    if (!desc || !out_bank || desc->struct_size < sizeof(rmj_morph_bank_desc) ||
        desc->base_vertex_count == 0U || (desc->target_count > 0U && !desc->targets)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_bank = NULL;

    rmj_usize total_deltas = 0U;
    for (rmj_u32 ti = 0U; ti < desc->target_count; ++ti) {
        const rmj_morph_target_desc* td = &desc->targets[ti];
        if (!td->name || !td->name[0] || strlen(td->name) >= RMJ_HUMAN_NAME_CAP) {
            return RMJ_ERR_INVALID_ARG;
        }
        if (td->delta_count > 0U && !td->deltas) return RMJ_ERR_INVALID_ARG;
        if (total_deltas > UINT32_MAX - td->delta_count) return RMJ_ERR_CAPACITY;
        total_deltas += td->delta_count;
        for (rmj_u32 di = 0U; di < td->delta_count; ++di) {
            const rmj_morph_delta* d = &td->deltas[di];
            if (d->vertex_index >= desc->base_vertex_count ||
                !v3_finite(d->delta_pos) || !v3_finite(d->delta_normal) || !v3_finite(d->delta_tangent)) {
                return RMJ_ERR_INVALID_ARG;
            }
        }
    }

    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_morph_bank* b = (rmj_morph_bank*)rmj_alloc_aligned(
        a, sizeof(*b), _Alignof(rmj_morph_bank), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!b) return RMJ_ERR_OUT_OF_MEMORY;
    memset(b, 0, sizeof(*b));
    b->alloc = a;
    atomic_init(&b->ref_count, 1U);
    b->vertex_count = desc->base_vertex_count;
    b->target_count = desc->target_count;
    b->delta_total = (rmj_u32)total_deltas;

    rmj_u32 hcap = next_pow2(desc->target_count * 2U + 1U);
    b->hash_mask = hcap - 1U;
    b->hash_table = (morph_hash_slot*)rmj_alloc_aligned(
        a, sizeof(morph_hash_slot) * (rmj_usize)hcap, _Alignof(morph_hash_slot),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!b->hash_table) {
        rmj_free_aligned(a, b, sizeof(*b), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    for (rmj_u32 i = 0U; i < hcap; ++i) {
        b->hash_table[i].hash = 0ULL;
        b->hash_table[i].index = UINT32_MAX;
    }

    if (desc->target_count > 0U) {
        b->targets = (morph_target_rt*)rmj_alloc_aligned(
            a, sizeof(morph_target_rt) * (rmj_usize)desc->target_count,
            _Alignof(morph_target_rt), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        if (!b->targets) {
            morph_bank_free_contents(b);
            rmj_free_aligned(a, b, sizeof(*b), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
    }
    if (b->delta_total > 0U) {
        b->deltas = (rmj_morph_delta*)rmj_alloc_aligned(
            a, sizeof(rmj_morph_delta) * (rmj_usize)b->delta_total,
            _Alignof(rmj_morph_delta), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        if (!b->deltas) {
            morph_bank_free_contents(b);
            rmj_free_aligned(a, b, sizeof(*b), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
    }

    rmj_u32 cursor = 0U;
    for (rmj_u32 ti = 0U; ti < desc->target_count; ++ti) {
        const rmj_morph_target_desc* td = &desc->targets[ti];
        morph_target_rt* rt = &b->targets[ti];
        memset(rt, 0, sizeof(*rt));
        rmj_usize nlen = strlen(td->name);
        memcpy(rt->name, td->name, nlen + 1U);
        rt->target_id = td->target_id;
        rt->delta_offset = cursor;
        rt->delta_count = td->delta_count;
        if (!morph_hash_insert(b, rt->name, ti)) {
            morph_bank_free_contents(b);
            rmj_free_aligned(a, b, sizeof(*b), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
            return RMJ_ERR_INVALID_ARG;
        }
        if (td->delta_count > 0U) {
            memcpy(&b->deltas[cursor], td->deltas, sizeof(rmj_morph_delta) * (rmj_usize)td->delta_count);
            cursor += td->delta_count;
        }
    }

    *out_bank = b;
    return RMJ_OK;
}

rmj_result rmj_morph_bank_create_from_dense(const rmj_allocator* alloc,
                                            rmj_u32 base_vertex_count,
                                            const rmj_morph_dense_desc* targets,
                                            rmj_u32 target_count,
                                            rmj_morph_bank** out_bank) {
    if (!out_bank || base_vertex_count == 0U || (target_count > 0U && !targets)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_bank = NULL;
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    if (target_count == 0U) {
        rmj_morph_bank_desc bd = RMJ_DESC_INIT(rmj_morph_bank_desc);
        bd.alloc = a;
        bd.base_vertex_count = base_vertex_count;
        return rmj_morph_bank_create(&bd, out_bank);
    }

    rmj_morph_target_desc* sparse_targets = (rmj_morph_target_desc*)rmj_alloc_aligned(
        a, sizeof(rmj_morph_target_desc) * (rmj_usize)target_count,
        _Alignof(rmj_morph_target_desc), RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    if (!sparse_targets) return RMJ_ERR_OUT_OF_MEMORY;
    memset(sparse_targets, 0, sizeof(rmj_morph_target_desc) * (rmj_usize)target_count);

    rmj_morph_delta** tmp_arrays = (rmj_morph_delta**)rmj_alloc_aligned(
        a, sizeof(rmj_morph_delta*) * (rmj_usize)target_count,
        _Alignof(rmj_morph_delta*), RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    if (!tmp_arrays) {
        rmj_free_aligned(a, sparse_targets, sizeof(rmj_morph_target_desc) * (rmj_usize)target_count,
                         RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(tmp_arrays, 0, sizeof(rmj_morph_delta*) * (rmj_usize)target_count);

    rmj_result r = RMJ_OK;
    for (rmj_u32 ti = 0U; ti < target_count; ++ti) {
        const rmj_morph_dense_desc* d = &targets[ti];
        rmj_f32 eps = (d->epsilon > 0.0f && isfinite(d->epsilon)) ? d->epsilon : 1e-6f;
        rmj_f32 eps2 = eps * eps;
        rmj_u32 active = 0U;
        for (rmj_u32 v = 0U; v < base_vertex_count; ++v) {
            rmj_vec3 dp = d->delta_pos ? d->delta_pos[v] : rmj_v3(0, 0, 0);
            rmj_vec3 dn = d->delta_normal ? d->delta_normal[v] : rmj_v3(0, 0, 0);
            rmj_vec3 dt = d->delta_tangent ? d->delta_tangent[v] : rmj_v3(0, 0, 0);
            if (!v3_finite(dp) || !v3_finite(dn) || !v3_finite(dt)) {
                r = RMJ_ERR_INVALID_ARG;
                break;
            }
            if (rmj_v3_dot(dp, dp) > eps2 || rmj_v3_dot(dn, dn) > eps2 || rmj_v3_dot(dt, dt) > eps2) {
                active++;
            }
        }
        if (!rmj_result_is_ok(r)) break;

        sparse_targets[ti].name = d->name;
        sparse_targets[ti].target_id = d->target_id;
        sparse_targets[ti].delta_count = active;
        if (active > 0U) {
            tmp_arrays[ti] = (rmj_morph_delta*)rmj_alloc_aligned(
                a, sizeof(rmj_morph_delta) * (rmj_usize)active,
                _Alignof(rmj_morph_delta), RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
            if (!tmp_arrays[ti]) { r = RMJ_ERR_OUT_OF_MEMORY; break; }
            rmj_u32 cur = 0U;
            for (rmj_u32 v = 0U; v < base_vertex_count; ++v) {
                rmj_vec3 dp = d->delta_pos ? d->delta_pos[v] : rmj_v3(0, 0, 0);
                rmj_vec3 dn = d->delta_normal ? d->delta_normal[v] : rmj_v3(0, 0, 0);
                rmj_vec3 dt = d->delta_tangent ? d->delta_tangent[v] : rmj_v3(0, 0, 0);
                if (rmj_v3_dot(dp, dp) > eps2 || rmj_v3_dot(dn, dn) > eps2 || rmj_v3_dot(dt, dt) > eps2) {
                    tmp_arrays[ti][cur].vertex_index = v;
                    tmp_arrays[ti][cur].delta_pos = dp;
                    tmp_arrays[ti][cur].delta_normal = dn;
                    tmp_arrays[ti][cur].delta_tangent = dt;
                    cur++;
                }
            }
            sparse_targets[ti].deltas = tmp_arrays[ti];
        }
    }

    if (rmj_result_is_ok(r)) {
        rmj_morph_bank_desc bd = RMJ_DESC_INIT(rmj_morph_bank_desc);
        bd.alloc = a;
        bd.base_vertex_count = base_vertex_count;
        bd.targets = sparse_targets;
        bd.target_count = target_count;
        r = rmj_morph_bank_create(&bd, out_bank);
    }

    for (rmj_u32 ti = 0U; ti < target_count; ++ti) {
        if (tmp_arrays[ti] && sparse_targets[ti].delta_count > 0U) {
            rmj_free_aligned(a, tmp_arrays[ti],
                             sizeof(rmj_morph_delta) * (rmj_usize)sparse_targets[ti].delta_count,
                             RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
        }
    }
    rmj_free_aligned(a, tmp_arrays, sizeof(rmj_morph_delta*) * (rmj_usize)target_count,
                     RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    rmj_free_aligned(a, sparse_targets, sizeof(rmj_morph_target_desc) * (rmj_usize)target_count,
                     RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    return r;
}

void rmj_morph_bank_retain(rmj_morph_bank* bank) {
    if (bank) atomic_fetch_add_explicit(&bank->ref_count, 1U, memory_order_relaxed);
}

void rmj_morph_bank_release(rmj_morph_bank* bank) {
    if (!bank) return;
    if (atomic_fetch_sub_explicit(&bank->ref_count, 1U, memory_order_acq_rel) == 1U) {
        const rmj_allocator* a = bank->alloc;
        morph_bank_free_contents(bank);
        rmj_free_aligned(a, bank, sizeof(*bank), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
}

rmj_u32 rmj_morph_bank_vertex_count(const rmj_morph_bank* bank) { return bank ? bank->vertex_count : 0U; }
rmj_u32 rmj_morph_bank_target_count(const rmj_morph_bank* bank) { return bank ? bank->target_count : 0U; }
rmj_u32 rmj_morph_bank_target_delta_offset(const rmj_morph_bank* bank, rmj_u32 target_idx) {
    return (bank && target_idx < bank->target_count) ? bank->targets[target_idx].delta_offset : 0U;
}
rmj_u32 rmj_morph_bank_target_delta_count(const rmj_morph_bank* bank, rmj_u32 target_idx) {
    return (bank && target_idx < bank->target_count) ? bank->targets[target_idx].delta_count : 0U;
}
rmj_u32 rmj_morph_bank_delta_total(const rmj_morph_bank* bank) { return bank ? bank->delta_total : 0U; }
const rmj_morph_delta* rmj_morph_bank_deltas(const rmj_morph_bank* bank) { return bank ? bank->deltas : NULL; }
rmj_u32 rmj_morph_bank_find_target(const rmj_morph_bank* bank, const char* name) {
    return bank ? morph_hash_find_internal(bank, name) : UINT32_MAX;
}
const char* rmj_morph_bank_target_name(const rmj_morph_bank* bank, rmj_u32 target_idx) {
    return (bank && target_idx < bank->target_count) ? bank->targets[target_idx].name : NULL;
}

rmj_result rmj_morph_bank_evaluate(const rmj_morph_bank* bank,
                                   const rmj_f32* weights,
                                   rmj_u32 weight_count,
                                   const rmj_vec3* base_pos,
                                   const rmj_vec3* base_normals,
                                   const rmj_vec4* base_tangents,
                                   rmj_vec3* out_pos,
                                   rmj_vec3* out_normals,
                                   rmj_vec4* out_tangents,
                                   bool renormalize_basis) {
    if (!bank || !base_pos || !out_pos) return RMJ_ERR_INVALID_ARG;
    if (weight_count > 0U && !weights) return RMJ_ERR_INVALID_ARG;
    if (out_normals && !base_normals) return RMJ_ERR_INVALID_ARG;
    if (out_tangents && !base_tangents) return RMJ_ERR_INVALID_ARG;

    const rmj_u32 vc = bank->vertex_count;
    memcpy(out_pos, base_pos, sizeof(rmj_vec3) * (rmj_usize)vc);
    if (out_normals) memcpy(out_normals, base_normals, sizeof(rmj_vec3) * (rmj_usize)vc);
    if (out_tangents) memcpy(out_tangents, base_tangents, sizeof(rmj_vec4) * (rmj_usize)vc);

    rmj_u32 active_t = (weight_count < bank->target_count) ? weight_count : bank->target_count;
    for (rmj_u32 ti = 0U; ti < active_t; ++ti) {
        rmj_f32 w = weights[ti];
        if (!isfinite(w)) return RMJ_ERR_INVALID_ARG;
        if (fabsf(w) <= 1e-6f) continue;

        const morph_target_rt* rt = &bank->targets[ti];
        const rmj_morph_delta* ds = &bank->deltas[rt->delta_offset];
        for (rmj_u32 di = 0U; di < rt->delta_count; ++di) {
            rmj_u32 vi = ds[di].vertex_index;
            out_pos[vi] = rmj_v3_add(out_pos[vi], rmj_v3_scale(ds[di].delta_pos, w));
            if (out_normals) {
                out_normals[vi] = rmj_v3_add(out_normals[vi], rmj_v3_scale(ds[di].delta_normal, w));
            }
            if (out_tangents) {
                rmj_vec3 t = rmj_v3(out_tangents[vi].x, out_tangents[vi].y, out_tangents[vi].z);
                t = rmj_v3_add(t, rmj_v3_scale(ds[di].delta_tangent, w));
                out_tangents[vi].x = t.x;
                out_tangents[vi].y = t.y;
                out_tangents[vi].z = t.z;
            }
        }
    }

    if (renormalize_basis) {
        if (out_normals) {
            for (rmj_u32 v = 0U; v < vc; ++v) {
                rmj_f32 l2 = rmj_v3_dot(out_normals[v], out_normals[v]);
                out_normals[v] = (isfinite(l2) && l2 > 1e-12f) ? rmj_v3_scale(out_normals[v], 1.0f / sqrtf(l2))
                                                               : base_normals[v];
            }
        }
        if (out_tangents) {
            for (rmj_u32 v = 0U; v < vc; ++v) {
                rmj_vec3 t = rmj_v3(out_tangents[v].x, out_tangents[v].y, out_tangents[v].z);
                if (out_normals) {
                    rmj_vec3 n = out_normals[v];
                    t = rmj_v3_sub(t, rmj_v3_scale(n, rmj_v3_dot(n, t)));
                }
                rmj_f32 l2 = rmj_v3_dot(t, t);
                if (isfinite(l2) && l2 > 1e-12f) {
                    t = rmj_v3_scale(t, 1.0f / sqrtf(l2));
                    out_tangents[v].x = t.x;
                    out_tangents[v].y = t.y;
                    out_tangents[v].z = t.z;
                } else {
                    out_tangents[v] = base_tangents[v];
                }
            }
        }
    }
    return RMJ_OK;
}

/* ============================================================================
 * 2. FACS Action Unit / Expression Rig
 * ============================================================================ */

struct rmj_facs_rig {
    const rmj_allocator* alloc;
    rmj_u32              au_count;
    rmj_u32              target_count;
    rmj_f32              min_weight;
    rmj_f32              max_weight;
    rmj_facs_binding*    bindings;
    rmj_u32              binding_count;
    rmj_facs_corrective* correctives;
    rmj_u32              corrective_count;
};

rmj_result rmj_facs_rig_create(const rmj_facs_rig_desc* desc, rmj_facs_rig** out_rig) {
    if (!desc || !out_rig || desc->struct_size < sizeof(rmj_facs_rig_desc) ||
        desc->au_count == 0U || desc->target_count == 0U ||
        desc->corrective_count > RMJ_HUMAN_MAX_CORRECTIVES ||
        (desc->binding_count > 0U && !desc->bindings) ||
        (desc->corrective_count > 0U && !desc->correctives)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_rig = NULL;
    rmj_f32 min_w = desc->min_weight;
    rmj_f32 max_w = desc->max_weight;
    if (!isfinite(min_w) || !isfinite(max_w)) return RMJ_ERR_INVALID_ARG;
    if (min_w == 0.0f && max_w == 0.0f) { min_w = 0.0f; max_w = 1.0f; }
    if (min_w > max_w) return RMJ_ERR_INVALID_ARG;

    for (rmj_u32 i = 0U; i < desc->binding_count; ++i) {
        const rmj_facs_binding* b = &desc->bindings[i];
        if (b->au_id >= desc->au_count || b->target_index >= desc->target_count || !isfinite(b->weight_scale)) {
            return RMJ_ERR_INVALID_ARG;
        }
    }
    for (rmj_u32 i = 0U; i < desc->corrective_count; ++i) {
        const rmj_facs_corrective* c = &desc->correctives[i];
        if (c->au_a >= desc->au_count || c->au_b >= desc->au_count ||
            c->target_index >= desc->target_count || !isfinite(c->scale)) {
            return RMJ_ERR_INVALID_ARG;
        }
    }

    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_facs_rig* rig = (rmj_facs_rig*)rmj_alloc_aligned(
        a, sizeof(*rig), _Alignof(rmj_facs_rig), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!rig) return RMJ_ERR_OUT_OF_MEMORY;
    memset(rig, 0, sizeof(*rig));
    rig->alloc = a;
    rig->au_count = desc->au_count;
    rig->target_count = desc->target_count;
    rig->min_weight = min_w;
    rig->max_weight = max_w;
    rig->binding_count = desc->binding_count;
    rig->corrective_count = desc->corrective_count;

    if (desc->binding_count > 0U) {
        rig->bindings = (rmj_facs_binding*)rmj_alloc_aligned(
            a, sizeof(rmj_facs_binding) * (rmj_usize)desc->binding_count,
            _Alignof(rmj_facs_binding), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        if (!rig->bindings) { rmj_facs_rig_destroy(rig); return RMJ_ERR_OUT_OF_MEMORY; }
        memcpy(rig->bindings, desc->bindings, sizeof(rmj_facs_binding) * (rmj_usize)desc->binding_count);
    }
    if (desc->corrective_count > 0U) {
        rig->correctives = (rmj_facs_corrective*)rmj_alloc_aligned(
            a, sizeof(rmj_facs_corrective) * (rmj_usize)desc->corrective_count,
            _Alignof(rmj_facs_corrective), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        if (!rig->correctives) { rmj_facs_rig_destroy(rig); return RMJ_ERR_OUT_OF_MEMORY; }
        memcpy(rig->correctives, desc->correctives, sizeof(rmj_facs_corrective) * (rmj_usize)desc->corrective_count);
    }
    *out_rig = rig;
    return RMJ_OK;
}

void rmj_facs_rig_destroy(rmj_facs_rig* rig) {
    if (!rig) return;
    const rmj_allocator* a = rig->alloc;
    if (rig->correctives && rig->corrective_count > 0U) {
        rmj_free_aligned(a, rig->correctives, sizeof(rmj_facs_corrective) * (rmj_usize)rig->corrective_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (rig->bindings && rig->binding_count > 0U) {
        rmj_free_aligned(a, rig->bindings, sizeof(rmj_facs_binding) * (rmj_usize)rig->binding_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    rmj_free_aligned(a, rig, sizeof(*rig), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
}

rmj_u32 rmj_facs_rig_au_count(const rmj_facs_rig* rig) { return rig ? rig->au_count : 0U; }
rmj_u32 rmj_facs_rig_target_count(const rmj_facs_rig* rig) { return rig ? rig->target_count : 0U; }

rmj_result rmj_facs_rig_evaluate(const rmj_facs_rig* rig,
                                 const rmj_f32* au_weights,
                                 rmj_u32 au_count,
                                 rmj_f32* out_target_weights,
                                 rmj_u32 target_cap) {
    if (!rig || !au_weights || !out_target_weights || target_cap < rig->target_count) {
        return RMJ_ERR_INVALID_ARG;
    }
    for (rmj_u32 t = 0U; t < rig->target_count; ++t) out_target_weights[t] = 0.0f;

    rmj_u32 usable_aus = (au_count < rig->au_count) ? au_count : rig->au_count;
    for (rmj_u32 a = 0U; a < usable_aus; ++a) {
        if (!isfinite(au_weights[a])) return RMJ_ERR_INVALID_ARG;
    }
    for (rmj_u32 i = 0U; i < rig->binding_count; ++i) {
        const rmj_facs_binding* b = &rig->bindings[i];
        if (b->au_id >= usable_aus) continue;
        out_target_weights[b->target_index] += au_weights[b->au_id] * b->weight_scale;
    }
    for (rmj_u32 i = 0U; i < rig->corrective_count; ++i) {
        const rmj_facs_corrective* c = &rig->correctives[i];
        if (c->au_a >= usable_aus || c->au_b >= usable_aus) continue;
        rmj_f32 wa = clampf(au_weights[c->au_a], 0.0f, 1.0f);
        rmj_f32 wb = clampf(au_weights[c->au_b], 0.0f, 1.0f);
        out_target_weights[c->target_index] += (wa * wb) * c->scale;
    }
    for (rmj_u32 t = 0U; t < rig->target_count; ++t) {
        out_target_weights[t] = clampf(out_target_weights[t], rig->min_weight, rig->max_weight);
    }
    return RMJ_OK;
}

rmj_result rmj_facs_apply_channel_override(const rmj_facs_rig* rig,
                                           rmj_u32 channel_id,
                                           rmj_f32 weight,
                                           rmj_f32* inout_au_weights,
                                           rmj_u32 au_cap) {
    if (!rig || !inout_au_weights || !isfinite(weight) ||
        channel_id >= rig->au_count || channel_id >= au_cap) {
        return RMJ_ERR_INVALID_ARG;
    }
    inout_au_weights[channel_id] = clampf(weight, rig->min_weight, rig->max_weight);
    return RMJ_OK;
}

/* ============================================================================
 * 3. Cross-Rig Skeleton Retargeting
 * ============================================================================ */

typedef struct retarget_pair_rt {
    rmj_u32  src_bone;
    rmj_u32  dst_bone;
    bool     match_translation;
    rmj_f32  weight;
    rmj_quat src_bind_global_rot;
    rmj_quat dst_bind_global_rot;
    rmj_vec3 src_bind_global_pos;
    rmj_vec3 dst_bind_global_pos;
} retarget_pair_rt;

struct rmj_retarget_map {
    const rmj_allocator*         alloc;
    const rmj_skeleton_registry* src_reg;
    rmj_skeleton_h               src_skel;
    const rmj_skeleton_registry* dst_reg;
    rmj_skeleton_h               dst_skel;
    rmj_u64                      src_fingerprint;
    rmj_u64                      dst_fingerprint;
    rmj_u32                      src_bone_count;
    rmj_u32                      dst_bone_count;
    rmj_f32                      height_scale;
    rmj_u32                      pair_count;
    retarget_pair_rt*            pairs;
};

static rmj_u64 fnv1a_bytes(rmj_u64 h, const void* ptr, rmj_usize n) {
    const unsigned char* b = (const unsigned char*)ptr;
    for (rmj_usize i = 0U; i < n; ++i) {
        h ^= (rmj_u64)b[i];
        h *= 1099511628211ULL;
    }
    return h;
}

static rmj_u64 compute_skel_fingerprint(const rmj_skeleton_registry* reg, rmj_skeleton_h skel) {
    rmj_u64 h = 14695981039346656037ULL;
    rmj_u32 bc = rmj_skeleton_bone_count(reg, skel);
    h = fnv1a_bytes(h, &bc, sizeof(bc));
    for (rmj_u32 i = 0U; i < bc; ++i) {
        rmj_u32 p = rmj_skeleton_get_bone_parent(reg, skel, i);
        rmj_bone_id bid = rmj_skeleton_get_bone_id(reg, skel, i);
        rmj_transform lt = rmj_transform_id();
        (void)rmj_skeleton_get_bone_bind_local(reg, skel, i, &lt);
        h = fnv1a_bytes(h, &p, sizeof(p));
        h = fnv1a_bytes(h, &bid.value, sizeof(bid.value));
        h = fnv1a_bytes(h, &lt.pos, sizeof(lt.pos));
        h = fnv1a_bytes(h, &lt.rot, sizeof(lt.rot));
        h = fnv1a_bytes(h, &lt.scale, sizeof(lt.scale));
    }
    return h ? h : 1ULL;
}

static rmj_quat mat4_to_unit_quat(rmj_mat4 m) {
    rmj_vec3 c0 = rmj_v3(m.m[0], m.m[1], m.m[2]);
    rmj_vec3 c1 = rmj_v3(m.m[4], m.m[5], m.m[6]);
    rmj_vec3 c2 = rmj_v3(m.m[8], m.m[9], m.m[10]);
    rmj_f32 l0 = sqrtf(rmj_v3_dot(c0, c0));
    rmj_f32 l1 = sqrtf(rmj_v3_dot(c1, c1));
    rmj_f32 l2 = sqrtf(rmj_v3_dot(c2, c2));
    if (l0 > 1e-6f) c0 = rmj_v3_scale(c0, 1.0f / l0);
    if (l1 > 1e-6f) c1 = rmj_v3_scale(c1, 1.0f / l1);
    if (l2 > 1e-6f) c2 = rmj_v3_scale(c2, 1.0f / l2);

    rmj_f32 m00 = c0.x, m01 = c1.x, m02 = c2.x;
    rmj_f32 m10 = c0.y, m11 = c1.y, m12 = c2.y;
    rmj_f32 m20 = c0.z, m21 = c1.z, m22 = c2.z;
    rmj_f32 tr = m00 + m11 + m22;
    rmj_quat q;
    if (tr > 0.0f) {
        rmj_f32 s = sqrtf(tr + 1.0f) * 2.0f;
        q = (rmj_quat){ (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25f * s };
    } else if (m00 > m11 && m00 > m22) {
        rmj_f32 s = sqrtf(1.0f + m00 - m11 - m22) * 2.0f;
        q = (rmj_quat){ 0.25f * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s };
    } else if (m11 > m22) {
        rmj_f32 s = sqrtf(1.0f + m11 - m00 - m22) * 2.0f;
        q = (rmj_quat){ (m01 + m10) / s, 0.25f * s, (m12 + m21) / s, (m02 - m20) / s };
    } else {
        rmj_f32 s = sqrtf(1.0f + m22 - m00 - m11) * 2.0f;
        q = (rmj_quat){ (m02 + m20) / s, (m12 + m21) / s, 0.25f * s, (m10 - m01) / s };
    }
    return rmj_quat_norm(q);
}

static rmj_vec3 mat4_translation(rmj_mat4 m) {
    return rmj_v3(m.m[12], m.m[13], m.m[14]);
}

static rmj_quat quat_conj(rmj_quat q) {
    return (rmj_quat){ -q.x, -q.y, -q.z, q.w };
}

rmj_result rmj_retarget_map_create(const rmj_retarget_desc* desc, rmj_retarget_map** out_map) {
    if (!desc || !out_map || desc->struct_size < sizeof(rmj_retarget_desc) ||
        !desc->src_reg || !desc->dst_reg ||
        !rmj_skeleton_is_valid(desc->src_reg, desc->src_skel) ||
        !rmj_skeleton_is_valid(desc->dst_reg, desc->dst_skel) ||
        (desc->pair_count > 0U && !desc->pairs)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_map = NULL;
    rmj_u32 sc = rmj_skeleton_bone_count(desc->src_reg, desc->src_skel);
    rmj_u32 dc = rmj_skeleton_bone_count(desc->dst_reg, desc->dst_skel);
    for (rmj_u32 i = 0U; i < desc->pair_count; ++i) {
        const rmj_retarget_bone_pair* p = &desc->pairs[i];
        if (p->src_bone >= sc || p->dst_bone >= dc || !isfinite(p->weight) ||
            p->weight < 0.0f || p->weight > 1.0f) {
            return RMJ_ERR_INVALID_ARG;
        }
    }

    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_mat4* src_bind = (rmj_mat4*)rmj_alloc_aligned(
        a, sizeof(rmj_mat4) * (rmj_usize)sc, _Alignof(rmj_mat4), RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    rmj_mat4* dst_bind = (rmj_mat4*)rmj_alloc_aligned(
        a, sizeof(rmj_mat4) * (rmj_usize)dc, _Alignof(rmj_mat4), RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    if (!src_bind || !dst_bind) {
        if (src_bind) rmj_free_aligned(a, src_bind, sizeof(rmj_mat4) * (rmj_usize)sc, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
        if (dst_bind) rmj_free_aligned(a, dst_bind, sizeof(rmj_mat4) * (rmj_usize)dc, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    rmj_result r = rmj_skeleton_eval_bind_pose(desc->src_reg, desc->src_skel, src_bind, sc);
    if (rmj_result_is_ok(r)) {
        r = rmj_skeleton_eval_bind_pose(desc->dst_reg, desc->dst_skel, dst_bind, dc);
    }
    const rmj_u32* dst_topo = NULL;
    rmj_u32 dst_topo_n = 0U;
    if (rmj_result_is_ok(r)) {
        r = rmj_skeleton_get_topo_order(desc->dst_reg, desc->dst_skel, &dst_topo, &dst_topo_n);
    }
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(a, src_bind, sizeof(rmj_mat4) * (rmj_usize)sc, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
        rmj_free_aligned(a, dst_bind, sizeof(rmj_mat4) * (rmj_usize)dc, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
        return r;
    }

    rmj_retarget_map* map = (rmj_retarget_map*)rmj_alloc_aligned(
        a, sizeof(*map), _Alignof(rmj_retarget_map), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!map) {
        rmj_free_aligned(a, src_bind, sizeof(rmj_mat4) * (rmj_usize)sc, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
        rmj_free_aligned(a, dst_bind, sizeof(rmj_mat4) * (rmj_usize)dc, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(map, 0, sizeof(*map));
    map->alloc = a;
    map->src_reg = desc->src_reg;
    map->src_skel = desc->src_skel;
    map->dst_reg = desc->dst_reg;
    map->dst_skel = desc->dst_skel;
    map->src_fingerprint = compute_skel_fingerprint(desc->src_reg, desc->src_skel);
    map->dst_fingerprint = compute_skel_fingerprint(desc->dst_reg, desc->dst_skel);
    map->src_bone_count = sc;
    map->dst_bone_count = dc;
    map->pair_count = desc->pair_count;
    map->height_scale = (desc->height_scale > 0.0f && isfinite(desc->height_scale)) ? desc->height_scale : 0.0f;

    if (desc->pair_count > 0U) {
        map->pairs = (retarget_pair_rt*)rmj_alloc_aligned(
            a, sizeof(retarget_pair_rt) * (rmj_usize)desc->pair_count,
            _Alignof(retarget_pair_rt), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
        if (!map->pairs) {
            rmj_free_aligned(a, src_bind, sizeof(rmj_mat4) * (rmj_usize)sc, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
            rmj_free_aligned(a, dst_bind, sizeof(rmj_mat4) * (rmj_usize)dc, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
            rmj_free_aligned(a, map, sizeof(*map), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        /* Store pairs ordered by dst skeleton topological order so parent writes precede children. */
        rmj_u32 out_i = 0U;
        rmj_f32 src_min_y = INFINITY, src_max_y = -INFINITY;
        rmj_f32 dst_min_y = INFINITY, dst_max_y = -INFINITY;
        rmj_f32 src_chain_sum = 0.0f, dst_chain_sum = 0.0f;
        rmj_f32 first_match_ratio = 0.0f;

        for (rmj_u32 ti = 0U; ti < dst_topo_n; ++ti) {
            rmj_u32 db = dst_topo[ti];
            for (rmj_u32 pi = 0U; pi < desc->pair_count; ++pi) {
                const rmj_retarget_bone_pair* p = &desc->pairs[pi];
                if (p->dst_bone != db) continue;
                retarget_pair_rt* rt = &map->pairs[out_i++];
                rt->src_bone = p->src_bone;
                rt->dst_bone = p->dst_bone;
                rt->match_translation = p->match_translation;
                rt->weight = p->weight;
                rt->src_bind_global_rot = mat4_to_unit_quat(src_bind[p->src_bone]);
                rt->dst_bind_global_rot = mat4_to_unit_quat(dst_bind[p->dst_bone]);
                rt->src_bind_global_pos = mat4_translation(src_bind[p->src_bone]);
                rt->dst_bind_global_pos = mat4_translation(dst_bind[p->dst_bone]);

                if (rt->src_bind_global_pos.y < src_min_y) src_min_y = rt->src_bind_global_pos.y;
                if (rt->src_bind_global_pos.y > src_max_y) src_max_y = rt->src_bind_global_pos.y;
                if (rt->dst_bind_global_pos.y < dst_min_y) dst_min_y = rt->dst_bind_global_pos.y;
                if (rt->dst_bind_global_pos.y > dst_max_y) dst_max_y = rt->dst_bind_global_pos.y;

                if (first_match_ratio == 0.0f && p->match_translation &&
                    rt->src_bind_global_pos.y > 1e-4f && rt->dst_bind_global_pos.y > 1e-4f) {
                    first_match_ratio = rt->dst_bind_global_pos.y / rt->src_bind_global_pos.y;
                }
            }
        }
        /* Pairwise chain distance across mapped bones for horizontal/Z-up rigs. */
        for (rmj_u32 i = 0U; i < out_i; ++i) {
            for (rmj_u32 j = i + 1U; j < out_i; ++j) {
                rmj_vec3 ds = rmj_v3_sub(map->pairs[j].src_bind_global_pos, map->pairs[i].src_bind_global_pos);
                rmj_vec3 dd = rmj_v3_sub(map->pairs[j].dst_bind_global_pos, map->pairs[i].dst_bind_global_pos);
                src_chain_sum += sqrtf(rmj_v3_dot(ds, ds));
                dst_chain_sum += sqrtf(rmj_v3_dot(dd, dd));
            }
        }
        if (map->height_scale == 0.0f) {
            rmj_f32 s_span = (src_max_y > src_min_y) ? (src_max_y - src_min_y) : 0.0f;
            rmj_f32 d_span = (dst_max_y > dst_min_y) ? (dst_max_y - dst_min_y) : 0.0f;
            if (first_match_ratio > 0.0f) {
                /* Prefer explicit hip/pelvis root ratio when valid above ground plane,
                 * falling back to vertical span or total mapped bone span. */
                map->height_scale = first_match_ratio;
            } else if (s_span > 1e-3f && d_span > 1e-3f) {
                map->height_scale = d_span / s_span;
            } else if (src_chain_sum > 1e-3f && dst_chain_sum > 1e-3f) {
                map->height_scale = dst_chain_sum / src_chain_sum;
            }
        }
    }
    if (map->height_scale <= 0.0f || !isfinite(map->height_scale)) map->height_scale = 1.0f;

    rmj_free_aligned(a, src_bind, sizeof(rmj_mat4) * (rmj_usize)sc, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    rmj_free_aligned(a, dst_bind, sizeof(rmj_mat4) * (rmj_usize)dc, RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    *out_map = map;
    return RMJ_OK;
}

void rmj_retarget_map_destroy(rmj_retarget_map* map) {
    if (!map) return;
    const rmj_allocator* a = map->alloc;
    if (map->pairs && map->pair_count > 0U) {
        rmj_free_aligned(a, map->pairs, sizeof(retarget_pair_rt) * (rmj_usize)map->pair_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    rmj_free_aligned(a, map, sizeof(*map), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
}

rmj_f32 rmj_retarget_map_height_scale(const rmj_retarget_map* map) {
    return map ? map->height_scale : 1.0f;
}

rmj_result rmj_retarget_apply(const rmj_retarget_map* map,
                              const rmj_skeleton_registry* src_reg,
                              rmj_skeleton_h src_skel,
                              const rmj_anim_pose* src_pose,
                              const rmj_skeleton_registry* dst_reg,
                              rmj_skeleton_h dst_skel,
                              rmj_anim_pose* dst_pose) {
    if (!map || !src_reg || !src_pose || !dst_reg || !dst_pose) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (!rmj_skeleton_is_valid(src_reg, src_skel) || !rmj_skeleton_is_valid(dst_reg, dst_skel)) {
        return RMJ_ERR_STALE_HANDLE;
    }
    if (src_reg != map->src_reg || !rmj_handle_eq(src_skel.handle, map->src_skel.handle) ||
        dst_reg != map->dst_reg || !rmj_handle_eq(dst_skel.handle, map->dst_skel.handle)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (src_pose->bone_count != map->src_bone_count ||
        dst_pose->bone_count != map->dst_bone_count ||
        rmj_skeleton_bone_count(src_reg, src_skel) != map->src_bone_count ||
        rmj_skeleton_bone_count(dst_reg, dst_skel) != map->dst_bone_count ||
        compute_skel_fingerprint(src_reg, src_skel) != map->src_fingerprint ||
        compute_skel_fingerprint(dst_reg, dst_skel) != map->dst_fingerprint) {
        return RMJ_ERR_INVALID_ARG;
    }

    const rmj_mat4* src_globals = src_pose->global_matrices;
    rmj_mat4 stack_src[64];
    rmj_mat4* heap_src = NULL;
    if (!src_pose->globals_valid) {
        rmj_mat4* dst_tmp = stack_src;
        if (src_pose->bone_count > 64U) {
            heap_src = (rmj_mat4*)rmj_alloc_aligned(
                map->alloc, sizeof(rmj_mat4) * (rmj_usize)src_pose->bone_count,
                _Alignof(rmj_mat4), RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
            if (!heap_src) return RMJ_ERR_OUT_OF_MEMORY;
            dst_tmp = heap_src;
        }
        rmj_result sr = rmj_skeleton_eval_global_mats(
            src_reg, src_skel, src_pose->local_transforms, src_pose->bone_count,
            dst_tmp, src_pose->bone_count);
        if (!rmj_result_is_ok(sr)) {
            if (heap_src) {
                rmj_free_aligned(map->alloc, heap_src,
                                 sizeof(rmj_mat4) * (rmj_usize)src_pose->bone_count,
                                 RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
            }
            return sr;
        }
        src_globals = dst_tmp;
    }

    rmj_result r = rmj_anim_pose_reset_to_bind(dst_pose, dst_reg, dst_skel);
    const rmj_u32* dst_topo = NULL;
    rmj_u32 dst_topo_n = 0U;
    if (rmj_result_is_ok(r)) {
        r = rmj_skeleton_get_topo_order(dst_reg, dst_skel, &dst_topo, &dst_topo_n);
    }
    if (!rmj_result_is_ok(r)) {
        if (heap_src) {
            rmj_free_aligned(map->alloc, heap_src,
                             sizeof(rmj_mat4) * (rmj_usize)src_pose->bone_count,
                             RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
        }
        return r;
    }

    /* Single O(B) topological pass: pairs are pre-sorted in dst_topo order. */
    rmj_u32 pi = 0U;
    for (rmj_u32 ti = 0U; ti < dst_topo_n; ++ti) {
        rmj_u32 db = dst_topo[ti];
        rmj_u32 dst_parent = rmj_skeleton_get_bone_parent(dst_reg, dst_skel, db);

        while (pi < map->pair_count && map->pairs[pi].dst_bone == db) {
            const retarget_pair_rt* p = &map->pairs[pi++];
            if (p->weight <= 0.0f) continue;

            rmj_quat src_cur_g = mat4_to_unit_quat(src_globals[p->src_bone]);
            /* World-space rotation delta from source bind pose: q_delta = src_cur * conj(src_bind) */
            rmj_quat q_delta = rmj_quat_norm(rmj_quat_mul(src_cur_g, quat_conj(p->src_bind_global_rot)));
            rmj_quat dst_target_g = rmj_quat_norm(rmj_quat_mul(q_delta, p->dst_bind_global_rot));

            rmj_quat dst_local_target = dst_target_g;
            if (dst_parent != RMJ_BONE_NO_PARENT) {
                rmj_quat parent_g = mat4_to_unit_quat(dst_pose->global_matrices[dst_parent]);
                dst_local_target = rmj_quat_norm(rmj_quat_mul(quat_conj(parent_g), dst_target_g));
            }

            rmj_transform* dl = &dst_pose->local_transforms[db];
            dl->rot = rmj_quat_slerp(dl->rot, dst_local_target, p->weight);

            if (p->match_translation) {
                rmj_vec3 src_pos_g = mat4_translation(src_globals[p->src_bone]);
                rmj_vec3 src_delta = rmj_v3_sub(src_pos_g, p->src_bind_global_pos);
                rmj_vec3 dst_target_pos_g = rmj_v3_add(p->dst_bind_global_pos,
                                                       rmj_v3_scale(src_delta, map->height_scale));
                rmj_vec3 dst_local_pos = dst_target_pos_g;
                if (dst_parent != RMJ_BONE_NO_PARENT) {
                    rmj_mat4 inv_p;
                    if (rmj_mat4_inverse(dst_pose->global_matrices[dst_parent], &inv_p)) {
                        rmj_vec4 lp = rmj_mat4_mul_v4(inv_p, rmj_v4(dst_target_pos_g.x, dst_target_pos_g.y,
                                                                    dst_target_pos_g.z, 1.0f));
                        dst_local_pos = rmj_v3(lp.x, lp.y, lp.z);
                    } else {
                        dst_local_pos = dl->pos;
                    }
                }
                dl->pos = rmj_v3_lerp(dl->pos, dst_local_pos, p->weight);
            }
        }

        rmj_mat4 local_m = rmj_transform_to_mat4(dst_pose->local_transforms[db]);
        dst_pose->global_matrices[db] = (dst_parent == RMJ_BONE_NO_PARENT)
            ? local_m
            : rmj_mat4_mul(dst_pose->global_matrices[dst_parent], local_m);
    }

    if (heap_src) {
        rmj_free_aligned(map->alloc, heap_src,
                         sizeof(rmj_mat4) * (rmj_usize)src_pose->bone_count,
                         RMJ_ALLOC_SCRATCH, RMJ_MEM_ANIMATION);
    }
    dst_pose->globals_valid = true;
    dst_pose->skin_valid = false;
    return rmj_anim_pose_eval(dst_pose, dst_reg, dst_skel, true);
}

/* ============================================================================
 * 4. Secondary Cloth & Hair Strand PBD / Verlet Physics Solver
 * ============================================================================ */

typedef struct sec_constraint_rt {
    rmj_u32 a;
    rmj_u32 b;
    rmj_f32 rest_length;
    rmj_f32 stiffness;
} sec_constraint_rt;

struct rmj_secondary_sim {
    const rmj_allocator* alloc;
    rmj_u32              particle_count;
    rmj_u32              constraint_count;
    rmj_u32              substeps;
    rmj_u32              iterations;
    rmj_f32              damping;
    rmj_f32              max_speed;
    rmj_vec3             gravity;
    rmj_vec3             wind;
    rmj_f32              gust_amp;
    rmj_f32              gust_freq;
    rmj_f32              sim_time;
    bool                 use_ground_y;
    rmj_f32              ground_y;
    rmj_human_collider   colliders[RMJ_HUMAN_MAX_COLLIDERS];
    rmj_u32              collider_count;
    rmj_vec3*            pos;
    rmj_vec3*            prev_pos;
    rmj_f32*             inv_mass;
    rmj_f32*             radius;
    sec_constraint_rt*   constraints;
};

rmj_result rmj_secondary_sim_create(const rmj_secondary_sim_desc* desc, rmj_secondary_sim** out_sim) {
    if (!desc || !out_sim || desc->struct_size < sizeof(rmj_secondary_sim_desc) ||
        desc->particle_count == 0U || desc->particle_count > RMJ_HUMAN_MAX_PARTICLES || !desc->particles ||
        desc->constraint_count > RMJ_HUMAN_MAX_CONSTRAINTS ||
        (desc->constraint_count > 0U && !desc->constraints) ||
        desc->substeps > RMJ_HUMAN_MAX_SUBSTEPS ||
        desc->iterations > RMJ_HUMAN_MAX_ITERATIONS ||
        !v3_finite(desc->gravity) || !isfinite(desc->damping) ||
        desc->damping < 0.0f || desc->damping >= 1.0f ||
        !isfinite(desc->max_speed) || desc->max_speed < 0.0f ||
        (desc->use_ground_y && !isfinite(desc->ground_y))) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_sim = NULL;
    for (rmj_u32 i = 0U; i < desc->particle_count; ++i) {
        const rmj_secondary_particle_desc* pd = &desc->particles[i];
        if (!v3_finite(pd->position) || !isfinite(pd->inv_mass) || pd->inv_mass < 0.0f ||
            !isfinite(pd->radius) || pd->radius < 0.0f) {
            return RMJ_ERR_INVALID_ARG;
        }
    }
    for (rmj_u32 i = 0U; i < desc->constraint_count; ++i) {
        const rmj_secondary_constraint_desc* cd = &desc->constraints[i];
        if (cd->a >= desc->particle_count || cd->b >= desc->particle_count || cd->a == cd->b ||
            !isfinite(cd->rest_length) || cd->rest_length < 0.0f ||
            !isfinite(cd->stiffness) || cd->stiffness <= 0.0f || cd->stiffness > 1.0f) {
            return RMJ_ERR_INVALID_ARG;
        }
    }

    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_secondary_sim* sim = (rmj_secondary_sim*)rmj_alloc_aligned(
        a, sizeof(*sim), _Alignof(rmj_secondary_sim), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!sim) return RMJ_ERR_OUT_OF_MEMORY;
    memset(sim, 0, sizeof(*sim));
    sim->alloc = a;
    sim->particle_count = desc->particle_count;
    sim->constraint_count = desc->constraint_count;
    sim->substeps = desc->substeps ? desc->substeps : 2U;
    sim->iterations = desc->iterations ? desc->iterations : 6U;
    sim->damping = desc->damping;
    sim->max_speed = (desc->max_speed > 0.0f) ? desc->max_speed : 25.0f;
    sim->gravity = desc->gravity;
    sim->use_ground_y = desc->use_ground_y;
    sim->ground_y = desc->ground_y;

    sim->pos = (rmj_vec3*)rmj_alloc_aligned(a, sizeof(rmj_vec3) * (rmj_usize)sim->particle_count,
                                            _Alignof(rmj_vec3), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    sim->prev_pos = (rmj_vec3*)rmj_alloc_aligned(a, sizeof(rmj_vec3) * (rmj_usize)sim->particle_count,
                                                 _Alignof(rmj_vec3), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    sim->inv_mass = (rmj_f32*)rmj_alloc_aligned(a, sizeof(rmj_f32) * (rmj_usize)sim->particle_count,
                                                _Alignof(rmj_f32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    sim->radius = (rmj_f32*)rmj_alloc_aligned(a, sizeof(rmj_f32) * (rmj_usize)sim->particle_count,
                                              _Alignof(rmj_f32), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (sim->constraint_count > 0U) {
        sim->constraints = (sec_constraint_rt*)rmj_alloc_aligned(
            a, sizeof(sec_constraint_rt) * (rmj_usize)sim->constraint_count,
            _Alignof(sec_constraint_rt), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (!sim->pos || !sim->prev_pos || !sim->inv_mass || !sim->radius ||
        (sim->constraint_count > 0U && !sim->constraints)) {
        rmj_secondary_sim_destroy(sim);
        return RMJ_ERR_OUT_OF_MEMORY;
    }

    for (rmj_u32 i = 0U; i < sim->particle_count; ++i) {
        sim->pos[i] = desc->particles[i].position;
        sim->prev_pos[i] = desc->particles[i].position;
        sim->inv_mass[i] = desc->particles[i].inv_mass;
        sim->radius[i] = desc->particles[i].radius;
    }
    for (rmj_u32 i = 0U; i < sim->constraint_count; ++i) {
        const rmj_secondary_constraint_desc* cd = &desc->constraints[i];
        sim->constraints[i].a = cd->a;
        sim->constraints[i].b = cd->b;
        sim->constraints[i].stiffness = cd->stiffness;
        if (cd->rest_length > 0.0f) {
            sim->constraints[i].rest_length = cd->rest_length;
        } else {
            rmj_vec3 d = rmj_v3_sub(sim->pos[cd->b], sim->pos[cd->a]);
            sim->constraints[i].rest_length = sqrtf(rmj_v3_dot(d, d));
        }
    }
    *out_sim = sim;
    return RMJ_OK;
}

void rmj_secondary_sim_destroy(rmj_secondary_sim* sim) {
    if (!sim) return;
    const rmj_allocator* a = sim->alloc;
    if (sim->constraints && sim->constraint_count > 0U) {
        rmj_free_aligned(a, sim->constraints, sizeof(sec_constraint_rt) * (rmj_usize)sim->constraint_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (sim->radius) rmj_free_aligned(a, sim->radius, sizeof(rmj_f32) * (rmj_usize)sim->particle_count, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (sim->inv_mass) rmj_free_aligned(a, sim->inv_mass, sizeof(rmj_f32) * (rmj_usize)sim->particle_count, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (sim->prev_pos) rmj_free_aligned(a, sim->prev_pos, sizeof(rmj_vec3) * (rmj_usize)sim->particle_count, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (sim->pos) rmj_free_aligned(a, sim->pos, sizeof(rmj_vec3) * (rmj_usize)sim->particle_count, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    rmj_free_aligned(a, sim, sizeof(*sim), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
}

rmj_u32 rmj_secondary_sim_particle_count(const rmj_secondary_sim* sim) { return sim ? sim->particle_count : 0U; }

rmj_result rmj_secondary_sim_set_pin(rmj_secondary_sim* sim, rmj_u32 index, rmj_vec3 world_pos) {
    if (!sim || index >= sim->particle_count || !v3_finite(world_pos)) return RMJ_ERR_INVALID_ARG;
    sim->pos[index] = world_pos;
    sim->prev_pos[index] = world_pos;
    sim->inv_mass[index] = 0.0f;
    return RMJ_OK;
}

rmj_result rmj_secondary_sim_set_inv_mass(rmj_secondary_sim* sim, rmj_u32 index, rmj_f32 inv_mass) {
    if (!sim || index >= sim->particle_count || !isfinite(inv_mass) || inv_mass < 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    sim->inv_mass[index] = inv_mass;
    return RMJ_OK;
}

rmj_result rmj_secondary_sim_unpin(rmj_secondary_sim* sim, rmj_u32 index, rmj_f32 inv_mass) {
    if (!sim || index >= sim->particle_count || !isfinite(inv_mass) || inv_mass <= 0.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    sim->inv_mass[index] = inv_mass;
    sim->prev_pos[index] = sim->pos[index];
    return RMJ_OK;
}

rmj_result rmj_secondary_sim_get_inv_mass(const rmj_secondary_sim* sim, rmj_u32 index, rmj_f32* out_inv_mass) {
    if (!sim || !out_inv_mass || index >= sim->particle_count) return RMJ_ERR_INVALID_ARG;
    *out_inv_mass = sim->inv_mass[index];
    return RMJ_OK;
}

rmj_result rmj_secondary_sim_set_colliders(rmj_secondary_sim* sim,
                                           const rmj_human_collider* colliders,
                                           rmj_u32 count) {
    if (!sim || count > RMJ_HUMAN_MAX_COLLIDERS || (count > 0U && !colliders)) return RMJ_ERR_INVALID_ARG;
    for (rmj_u32 i = 0U; i < count; ++i) {
        const rmj_human_collider* c = &colliders[i];
        if ((c->type != RMJ_HUMAN_COLLIDER_SPHERE && c->type != RMJ_HUMAN_COLLIDER_CAPSULE) ||
            !v3_finite(c->p0) || !v3_finite(c->p1) || !isfinite(c->radius) || c->radius <= 0.0f) {
            return RMJ_ERR_INVALID_ARG;
        }
    }
    sim->collider_count = count;
    if (count > 0U) memcpy(sim->colliders, colliders, sizeof(rmj_human_collider) * (rmj_usize)count);
    return RMJ_OK;
}

rmj_result rmj_secondary_sim_set_wind(rmj_secondary_sim* sim, rmj_vec3 wind, rmj_f32 gust_amp, rmj_f32 gust_freq) {
    if (!sim || !v3_finite(wind) || !isfinite(gust_amp) || !isfinite(gust_freq)) return RMJ_ERR_INVALID_ARG;
    sim->wind = wind;
    sim->gust_amp = gust_amp;
    sim->gust_freq = gust_freq;
    return RMJ_OK;
}

void rmj_secondary_sim_teleport(rmj_secondary_sim* sim, rmj_vec3 delta) {
    if (!sim || !v3_finite(delta)) return;
    for (rmj_u32 i = 0U; i < sim->particle_count; ++i) {
        sim->pos[i] = rmj_v3_add(sim->pos[i], delta);
        sim->prev_pos[i] = rmj_v3_add(sim->prev_pos[i], delta);
    }
}

static void resolve_particle_colliders(rmj_secondary_sim* sim, rmj_u32 i) {
    if (sim->inv_mass[i] <= 0.0f) return;
    rmj_vec3 p = sim->pos[i];
    rmj_f32 pr = sim->radius[i];
    for (rmj_u32 ci = 0U; ci < sim->collider_count; ++ci) {
        const rmj_human_collider* c = &sim->colliders[ci];
        rmj_vec3 closest = c->p0;
        if (c->type == RMJ_HUMAN_COLLIDER_CAPSULE) {
            rmj_vec3 ab = rmj_v3_sub(c->p1, c->p0);
            rmj_f32 ab2 = rmj_v3_dot(ab, ab);
            if (ab2 > 1e-10f) {
                rmj_f32 t = clampf(rmj_v3_dot(rmj_v3_sub(p, c->p0), ab) / ab2, 0.0f, 1.0f);
                closest = rmj_v3_add(c->p0, rmj_v3_scale(ab, t));
            }
        }
        rmj_vec3 diff = rmj_v3_sub(p, closest);
        rmj_f32 d2 = rmj_v3_dot(diff, diff);
        rmj_f32 min_d = c->radius + pr;
        if (d2 < min_d * min_d) {
            if (d2 > 1e-12f) {
                rmj_f32 d = sqrtf(d2);
                p = rmj_v3_add(closest, rmj_v3_scale(diff, min_d / d));
            } else {
                p = rmj_v3_add(closest, rmj_v3(0.0f, min_d, 0.0f));
            }
        }
    }
    if (sim->use_ground_y && p.y < sim->ground_y + pr) {
        p.y = sim->ground_y + pr;
    }
    sim->pos[i] = p;
}

rmj_result rmj_secondary_sim_step(rmj_secondary_sim* sim, rmj_f32 dt) {
    if (!sim || !isfinite(dt) || dt < 0.0f) return RMJ_ERR_INVALID_ARG;
    if (dt == 0.0f) return RMJ_OK;
    if (dt > 0.1f) dt = 0.1f;

    rmj_f32 sub_dt = dt / (rmj_f32)sim->substeps;
    rmj_f32 sub_dt2 = sub_dt * sub_dt;
    rmj_f32 damp = powf(1.0f - sim->damping, 1.0f / (rmj_f32)sim->substeps);
    rmj_f32 max_disp = sim->max_speed * sub_dt;
    rmj_f32 max_disp2 = max_disp * max_disp;

    for (rmj_u32 s = 0U; s < sim->substeps; ++s) {
        sim->sim_time += sub_dt;
        rmj_f32 gust = 1.0f + sim->gust_amp * sinf(sim->sim_time * sim->gust_freq);
        rmj_vec3 acc = rmj_v3_add(sim->gravity, rmj_v3_scale(sim->wind, gust));

        for (rmj_u32 i = 0U; i < sim->particle_count; ++i) {
            if (sim->inv_mass[i] <= 0.0f) continue;
            rmj_vec3 cur = sim->pos[i];
            rmj_vec3 disp = rmj_v3_scale(rmj_v3_sub(cur, sim->prev_pos[i]), damp);
            rmj_f32 d2 = rmj_v3_dot(disp, disp);
            if (d2 > max_disp2 && d2 > 1e-12f) {
                disp = rmj_v3_scale(disp, max_disp / sqrtf(d2));
            }
            sim->prev_pos[i] = cur;
            sim->pos[i] = rmj_v3_add(rmj_v3_add(cur, disp), rmj_v3_scale(acc, sub_dt2));
        }

        for (rmj_u32 it = 0U; it < sim->iterations; ++it) {
            for (rmj_u32 ci = 0U; ci < sim->constraint_count; ++ci) {
                const sec_constraint_rt* c = &sim->constraints[ci];
                rmj_f32 wa = sim->inv_mass[c->a];
                rmj_f32 wb = sim->inv_mass[c->b];
                rmj_f32 wsum = wa + wb;
                if (wsum <= 0.0f) continue;
                rmj_vec3 diff = rmj_v3_sub(sim->pos[c->b], sim->pos[c->a]);
                rmj_f32 d2 = rmj_v3_dot(diff, diff);
                if (d2 <= 1e-12f) continue;
                rmj_f32 d = sqrtf(d2);
                rmj_f32 corr = ((d - c->rest_length) / d) * c->stiffness / wsum;
                rmj_vec3 cv = rmj_v3_scale(diff, corr);
                if (wa > 0.0f) sim->pos[c->a] = rmj_v3_add(sim->pos[c->a], rmj_v3_scale(cv, wa));
                if (wb > 0.0f) sim->pos[c->b] = rmj_v3_sub(sim->pos[c->b], rmj_v3_scale(cv, wb));
            }
            for (rmj_u32 i = 0U; i < sim->particle_count; ++i) resolve_particle_colliders(sim, i);
        }
    }
    return RMJ_OK;
}

rmj_result rmj_secondary_sim_get_position(const rmj_secondary_sim* sim, rmj_u32 index, rmj_vec3* out_pos) {
    if (!sim || !out_pos || index >= sim->particle_count) return RMJ_ERR_INVALID_ARG;
    *out_pos = sim->pos[index];
    return RMJ_OK;
}

const rmj_vec3* rmj_secondary_sim_positions(const rmj_secondary_sim* sim) {
    return sim ? sim->pos : NULL;
}

/* ============================================================================
 * 5. Groom Hair Strands & Skin/Eye/Hair Material Params
 * ============================================================================ */

struct rmj_groom_asset {
    const rmj_allocator* alloc;
    rmj_u32              strand_count;
    rmj_u32              point_count;
    rmj_u32*             curve_offsets;
    rmj_vec4*            control_points;
    rmj_vec2*            root_uvs;
};

rmj_result rmj_groom_create(const rmj_groom_desc* desc, rmj_groom_asset** out_groom) {
    if (!desc || !out_groom || desc->struct_size < sizeof(rmj_groom_desc) ||
        desc->strand_count == 0U || !desc->curve_offsets ||
        desc->point_count == 0U || !desc->control_points) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_groom = NULL;
    if (desc->curve_offsets[0] != 0U || desc->curve_offsets[desc->strand_count] != desc->point_count) {
        return RMJ_ERR_INVALID_ARG;
    }
    for (rmj_u32 s = 0U; s < desc->strand_count; ++s) {
        rmj_u32 a0 = desc->curve_offsets[s];
        rmj_u32 a1 = desc->curve_offsets[s + 1U];
        if (a1 < a0 || a1 > desc->point_count || (a1 - a0) < 2U) return RMJ_ERR_INVALID_ARG; /* every strand needs >= 2 control points */
        if (desc->root_uvs && (!isfinite(desc->root_uvs[s].x) || !isfinite(desc->root_uvs[s].y))) {
            return RMJ_ERR_INVALID_ARG;
        }
    }
    for (rmj_u32 p = 0U; p < desc->point_count; ++p) {
        if (!v4_finite(desc->control_points[p]) || desc->control_points[p].w < 0.0f) {
            return RMJ_ERR_INVALID_ARG;
        }
    }

    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_groom_asset* g = (rmj_groom_asset*)rmj_alloc_aligned(
        a, sizeof(*g), _Alignof(rmj_groom_asset), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (!g) return RMJ_ERR_OUT_OF_MEMORY;
    memset(g, 0, sizeof(*g));
    g->alloc = a;
    g->strand_count = desc->strand_count;
    g->point_count = desc->point_count;
    g->curve_offsets = (rmj_u32*)rmj_alloc_aligned(
        a, sizeof(rmj_u32) * (rmj_usize)(desc->strand_count + 1U), _Alignof(rmj_u32),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    g->control_points = (rmj_vec4*)rmj_alloc_aligned(
        a, sizeof(rmj_vec4) * (rmj_usize)desc->point_count, _Alignof(rmj_vec4),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (desc->root_uvs) {
        g->root_uvs = (rmj_vec2*)rmj_alloc_aligned(
            a, sizeof(rmj_vec2) * (rmj_usize)desc->strand_count, _Alignof(rmj_vec2),
            RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    }
    if (!g->curve_offsets || !g->control_points || (desc->root_uvs && !g->root_uvs)) {
        rmj_groom_destroy(g);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memcpy(g->curve_offsets, desc->curve_offsets, sizeof(rmj_u32) * (rmj_usize)(desc->strand_count + 1U));
    memcpy(g->control_points, desc->control_points, sizeof(rmj_vec4) * (rmj_usize)desc->point_count);
    if (desc->root_uvs) {
        memcpy(g->root_uvs, desc->root_uvs, sizeof(rmj_vec2) * (rmj_usize)desc->strand_count);
    }
    *out_groom = g;
    return RMJ_OK;
}

void rmj_groom_destroy(rmj_groom_asset* g) {
    if (!g) return;
    const rmj_allocator* a = g->alloc;
    if (g->root_uvs) rmj_free_aligned(a, g->root_uvs, sizeof(rmj_vec2) * (rmj_usize)g->strand_count, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (g->control_points) rmj_free_aligned(a, g->control_points, sizeof(rmj_vec4) * (rmj_usize)g->point_count, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    if (g->curve_offsets) rmj_free_aligned(a, g->curve_offsets, sizeof(rmj_u32) * (rmj_usize)(g->strand_count + 1U), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
    rmj_free_aligned(a, g, sizeof(*g), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ANIMATION);
}

rmj_u32 rmj_groom_strand_count(const rmj_groom_asset* g) { return g ? g->strand_count : 0U; }
rmj_u32 rmj_groom_point_count(const rmj_groom_asset* g) { return g ? g->point_count : 0U; }
const rmj_u32* rmj_groom_curve_offsets(const rmj_groom_asset* g) { return g ? g->curve_offsets : NULL; }
const rmj_vec4* rmj_groom_control_points(const rmj_groom_asset* g) { return g ? g->control_points : NULL; }
rmj_usize rmj_groom_memory_bytes(const rmj_groom_asset* g) {
    if (!g) return 0U;
    return sizeof(*g) +
           sizeof(rmj_u32) * (rmj_usize)(g->strand_count + 1U) +
           sizeof(rmj_vec4) * (rmj_usize)g->point_count +
           (g->root_uvs ? sizeof(rmj_vec2) * (rmj_usize)g->strand_count : 0U);
}

rmj_result rmj_skin_material_validate(const rmj_skin_material_params* p) {
    if (!p || !v4_finite(p->albedo_roughness) || !v4_finite(p->sss_tint_radius) ||
        !v4_finite(p->spec_dual_lobe) || !v4_finite(p->translucency_params)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (p->albedo_roughness.w < 0.04f || p->albedo_roughness.w > 1.0f ||
        p->sss_tint_radius.w < 0.0f || p->translucency_params.x < 0.0f ||
        p->spec_dual_lobe.y < 0.04f || p->spec_dual_lobe.y > 1.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    return RMJ_OK;
}

rmj_result rmj_hair_material_validate(const rmj_hair_material_params* p) {
    if (!p || !v4_finite(p->melanin_red_rough) || !v4_finite(p->tint_shift) || !v4_finite(p->lobe_weights)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (p->melanin_red_rough.x < 0.0f || p->melanin_red_rough.x > 1.0f ||
        p->melanin_red_rough.y < 0.0f || p->melanin_red_rough.y > 1.0f ||
        p->melanin_red_rough.z < 0.04f || p->melanin_red_rough.z > 1.0f) {
        return RMJ_ERR_INVALID_ARG;
    }
    return RMJ_OK;
}

rmj_result rmj_eye_material_validate(const rmj_eye_material_params* p) {
    if (!p || !isfinite(p->ior) || p->ior < 1.0f || p->ior > 2.5f ||
        !isfinite(p->iris_depth) || p->iris_depth < 0.0f ||
        !isfinite(p->cornea_roughness) || p->cornea_roughness < 0.005f || p->cornea_roughness > 1.0f ||
        !isfinite(p->sclera_sss) || p->sclera_sss < 0.0f ||
        !v3_finite(p->iris_color) || !v3_finite(p->sclera_color)) {
        return RMJ_ERR_INVALID_ARG;
    }
    return RMJ_OK;
}

rmj_vec3 rmj_hair_melanin_to_rgb(rmj_f32 melanin, rmj_f32 redness) {
    /* Beer-Lambert melanin absorption approximation (eumelanin + pheomelanin). */
    rmj_f32 m = clampf(melanin, 0.0f, 1.0f);
    rmj_f32 r = clampf(redness, 0.0f, 1.0f);
    rmj_f32 m2 = m * m * 8.0f;
    rmj_f32 pheo = r * m * 2.5f;
    rmj_vec3 sigma = rmj_v3(0.419f * m2 + 0.187f * pheo,
                            0.697f * m2 + 0.400f * pheo,
                            1.370f * m2 + 1.050f * pheo);
    return rmj_v3(expf(-sigma.x), expf(-sigma.y), expf(-sigma.z));
}
