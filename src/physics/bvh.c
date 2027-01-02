#include "physics_internal.h"

#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define RMJ_DBVT_NULL UINT32_MAX
#define RMJ_DBVT_FAT_MARGIN 0.15f
#define RMJ_TRI_BVH_LEAF_MAX 4U

static inline rmj_f32 aabb_surface_area(rmj_aabb b) {
    rmj_f32 dx = b.max.x - b.min.x;
    rmj_f32 dy = b.max.y - b.min.y;
    rmj_f32 dz = b.max.z - b.min.z;
    if (dx < 0.0f) dx = 0.0f;
    if (dy < 0.0f) dy = 0.0f;
    if (dz < 0.0f) dz = 0.0f;
    return 2.0f * (dx * dy + dy * dz + dz * dx);
}

static inline bool aabb_contains_aabb(rmj_aabb outer, rmj_aabb inner) {
    return outer.min.x <= inner.min.x && outer.min.y <= inner.min.y && outer.min.z <= inner.min.z &&
           outer.max.x >= inner.max.x && outer.max.y >= inner.max.y && outer.max.z >= inner.max.z;
}

static inline rmj_aabb aabb_fatten(rmj_aabb b, rmj_f32 m) {
    return (rmj_aabb){
        rmj_v3(b.min.x - m, b.min.y - m, b.min.z - m),
        rmj_v3(b.max.x + m, b.max.y + m, b.max.z + m)
    };
}

/* ---- Dynamic BVH (DBVT) for Open-World Broadphase & Spatial Queries ---- */

static rmj_result dbvt_grow(rmj_dbvt* tree, rmj_u32 need) {
    if (need <= tree->cap) return RMJ_OK;
    rmj_u32 new_cap = tree->cap ? tree->cap * 2U : 128U;
    while (new_cap < need) {
        if (new_cap > UINT32_MAX / 2U) return RMJ_ERR_CAPACITY;
        new_cap *= 2U;
    }
    rmj_usize ob = 0U, nb = 0U;
    if (!rmj_mul_size_checked((rmj_usize)tree->cap, sizeof(rmj_dbvt_node), &ob) ||
        !rmj_mul_size_checked((rmj_usize)new_cap, sizeof(rmj_dbvt_node), &nb)) {
        return RMJ_ERR_CAPACITY;
    }
    rmj_dbvt_node* nn = (rmj_dbvt_node*)rmj_realloc_aligned(
        tree->alloc, tree->nodes, ob, nb, _Alignof(rmj_dbvt_node),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    if (!nn) return RMJ_ERR_OUT_OF_MEMORY;
    for (rmj_u32 i = tree->cap; i < new_cap; ++i) {
        memset(&nn[i], 0, sizeof(nn[i]));
        nn[i].parent = (i + 1U < new_cap) ? (i + 1U) : tree->free_head;
        nn[i].child[0] = RMJ_DBVT_NULL;
        nn[i].child[1] = RMJ_DBVT_NULL;
        nn[i].user_id = RMJ_DBVT_NULL;
        nn[i].height = -1;
    }
    tree->free_head = tree->cap;
    tree->nodes = nn;
    tree->cap = new_cap;
    return RMJ_OK;
}

static rmj_u32 dbvt_alloc_node(rmj_dbvt* tree) {
    if (tree->free_head == RMJ_DBVT_NULL) {
        if (tree->cap == UINT32_MAX) return RMJ_DBVT_NULL;
        if (!rmj_result_is_ok(dbvt_grow(tree, tree->cap + 1U))) return RMJ_DBVT_NULL;
    }
    rmj_u32 id = tree->free_head;
    tree->free_head = tree->nodes[id].parent;
    tree->nodes[id].parent = RMJ_DBVT_NULL;
    tree->nodes[id].child[0] = RMJ_DBVT_NULL;
    tree->nodes[id].child[1] = RMJ_DBVT_NULL;
    tree->nodes[id].user_id = RMJ_DBVT_NULL;
    tree->nodes[id].height = 0;
    tree->count++;
    return id;
}

static void dbvt_free_node(rmj_dbvt* tree, rmj_u32 id) {
    tree->nodes[id].parent = tree->free_head;
    tree->nodes[id].height = -1;
    tree->free_head = id;
    if (tree->count > 0U) tree->count--;
}

rmj_result rmj_dbvt_init(rmj_dbvt* tree, const rmj_allocator* alloc, rmj_u32 initial_cap) {
    memset(tree, 0, sizeof(*tree));
    tree->alloc = alloc;
    tree->root = RMJ_DBVT_NULL;
    tree->free_head = RMJ_DBVT_NULL;
    return dbvt_grow(tree, initial_cap ? initial_cap : 128U);
}

void rmj_dbvt_destroy(rmj_dbvt* tree) {
    if (!tree) return;
    if (tree->nodes && tree->cap > 0U) {
        rmj_free_aligned(tree->alloc, tree->nodes, sizeof(rmj_dbvt_node) * (rmj_usize)tree->cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    memset(tree, 0, sizeof(*tree));
    tree->root = RMJ_DBVT_NULL;
    tree->free_head = RMJ_DBVT_NULL;
}

static rmj_u32 dbvt_balance(rmj_dbvt* tree, rmj_u32 iA) {
    rmj_dbvt_node* A = &tree->nodes[iA];
    if (A->child[0] == RMJ_DBVT_NULL || A->height < 2) return iA;

    rmj_u32 iB = A->child[0];
    rmj_u32 iC = A->child[1];
    rmj_dbvt_node* B = &tree->nodes[iB];
    rmj_dbvt_node* C = &tree->nodes[iC];
    int balance = C->height - B->height;

    if (balance > 1) {
        rmj_u32 iF = C->child[0];
        rmj_u32 iG = C->child[1];
        rmj_dbvt_node* F = &tree->nodes[iF];
        rmj_dbvt_node* G = &tree->nodes[iG];

        C->child[0] = iA;
        C->parent = A->parent;
        A->parent = iC;
        if (C->parent != RMJ_DBVT_NULL) {
            if (tree->nodes[C->parent].child[0] == iA) tree->nodes[C->parent].child[0] = iC;
            else tree->nodes[C->parent].child[1] = iC;
        } else {
            tree->root = iC;
        }
        if (F->height > G->height) {
            C->child[1] = iF;
            A->child[1] = iG;
            G->parent = iA;
            A->box = rmj_aabb_merge(B->box, G->box);
            C->box = rmj_aabb_merge(A->box, F->box);
            A->height = 1 + (B->height > G->height ? B->height : G->height);
            C->height = 1 + (A->height > F->height ? A->height : F->height);
        } else {
            C->child[1] = iG;
            A->child[1] = iF;
            F->parent = iA;
            A->box = rmj_aabb_merge(B->box, F->box);
            C->box = rmj_aabb_merge(A->box, G->box);
            A->height = 1 + (B->height > F->height ? B->height : F->height);
            C->height = 1 + (A->height > G->height ? A->height : G->height);
        }
        return iC;
    }
    if (balance < -1) {
        rmj_u32 iD = B->child[0];
        rmj_u32 iE = B->child[1];
        rmj_dbvt_node* D = &tree->nodes[iD];
        rmj_dbvt_node* E = &tree->nodes[iE];

        B->child[0] = iA;
        B->parent = A->parent;
        A->parent = iB;
        if (B->parent != RMJ_DBVT_NULL) {
            if (tree->nodes[B->parent].child[0] == iA) tree->nodes[B->parent].child[0] = iB;
            else tree->nodes[B->parent].child[1] = iB;
        } else {
            tree->root = iB;
        }
        if (D->height > E->height) {
            B->child[1] = iD;
            A->child[0] = iE;
            E->parent = iA;
            A->box = rmj_aabb_merge(C->box, E->box);
            B->box = rmj_aabb_merge(A->box, D->box);
            A->height = 1 + (C->height > E->height ? C->height : E->height);
            B->height = 1 + (A->height > D->height ? A->height : D->height);
        } else {
            B->child[1] = iE;
            A->child[0] = iD;
            D->parent = iA;
            A->box = rmj_aabb_merge(C->box, D->box);
            B->box = rmj_aabb_merge(A->box, E->box);
            A->height = 1 + (C->height > D->height ? C->height : D->height);
            B->height = 1 + (A->height > E->height ? A->height : E->height);
        }
        return iB;
    }
    return iA;
}

static void dbvt_refit_up(rmj_dbvt* tree, rmj_u32 idx) {
    while (idx != RMJ_DBVT_NULL) {
        idx = dbvt_balance(tree, idx);
        rmj_u32 c0 = tree->nodes[idx].child[0];
        rmj_u32 c1 = tree->nodes[idx].child[1];
        if (c0 != RMJ_DBVT_NULL && c1 != RMJ_DBVT_NULL) {
            tree->nodes[idx].box = rmj_aabb_merge(tree->nodes[c0].box, tree->nodes[c1].box);
            int h0 = tree->nodes[c0].height;
            int h1 = tree->nodes[c1].height;
            tree->nodes[idx].height = 1 + (h0 > h1 ? h0 : h1);
        }
        idx = tree->nodes[idx].parent;
    }
}

static bool dbvt_insert_leaf(rmj_dbvt* tree, rmj_u32 leaf) {
    if (tree->root == RMJ_DBVT_NULL) {
        tree->root = leaf;
        tree->nodes[leaf].parent = RMJ_DBVT_NULL;
        return true;
    }
    rmj_aabb leaf_box = tree->nodes[leaf].box;
    rmj_u32 cur = tree->root;
    while (tree->nodes[cur].child[0] != RMJ_DBVT_NULL) {
        rmj_u32 c0 = tree->nodes[cur].child[0];
        rmj_u32 c1 = tree->nodes[cur].child[1];
        rmj_f32 area = aabb_surface_area(tree->nodes[cur].box);
        rmj_aabb comb = rmj_aabb_merge(tree->nodes[cur].box, leaf_box);
        rmj_f32 comb_area = aabb_surface_area(comb);
        rmj_f32 cost_here = 2.0f * comb_area;
        rmj_f32 inherit = 2.0f * (comb_area - area);

        rmj_aabb b0 = rmj_aabb_merge(leaf_box, tree->nodes[c0].box);
        rmj_f32 cost0 = inherit + aabb_surface_area(b0);
        if (tree->nodes[c0].child[0] != RMJ_DBVT_NULL) cost0 -= aabb_surface_area(tree->nodes[c0].box);

        rmj_aabb b1 = rmj_aabb_merge(leaf_box, tree->nodes[c1].box);
        rmj_f32 cost1 = inherit + aabb_surface_area(b1);
        if (tree->nodes[c1].child[0] != RMJ_DBVT_NULL) cost1 -= aabb_surface_area(tree->nodes[c1].box);

        if (cost_here < cost0 && cost_here < cost1) break;
        cur = (cost0 < cost1) ? c0 : c1;
    }

    rmj_u32 old_parent = tree->nodes[cur].parent;
    rmj_u32 new_parent = dbvt_alloc_node(tree);
    if (new_parent == RMJ_DBVT_NULL) return false;
    tree->nodes[new_parent].parent = old_parent;
    tree->nodes[new_parent].box = rmj_aabb_merge(leaf_box, tree->nodes[cur].box);
    tree->nodes[new_parent].height = tree->nodes[cur].height + 1;
    tree->nodes[new_parent].child[0] = cur;
    tree->nodes[new_parent].child[1] = leaf;
    tree->nodes[cur].parent = new_parent;
    tree->nodes[leaf].parent = new_parent;

    if (old_parent != RMJ_DBVT_NULL) {
        if (tree->nodes[old_parent].child[0] == cur) tree->nodes[old_parent].child[0] = new_parent;
        else tree->nodes[old_parent].child[1] = new_parent;
    } else {
        tree->root = new_parent;
    }
    dbvt_refit_up(tree, new_parent);
    return true;
}

static void dbvt_remove_leaf(rmj_dbvt* tree, rmj_u32 leaf) {
    if (leaf == tree->root) {
        tree->root = RMJ_DBVT_NULL;
        return;
    }
    rmj_u32 parent = tree->nodes[leaf].parent;
    rmj_u32 grand = tree->nodes[parent].parent;
    rmj_u32 sib = (tree->nodes[parent].child[0] == leaf) ? tree->nodes[parent].child[1] : tree->nodes[parent].child[0];
    if (grand != RMJ_DBVT_NULL) {
        if (tree->nodes[grand].child[0] == parent) tree->nodes[grand].child[0] = sib;
        else tree->nodes[grand].child[1] = sib;
        tree->nodes[sib].parent = grand;
        dbvt_free_node(tree, parent);
        dbvt_refit_up(tree, grand);
    } else {
        tree->root = sib;
        tree->nodes[sib].parent = RMJ_DBVT_NULL;
        dbvt_free_node(tree, parent);
    }
}

rmj_u32 rmj_dbvt_insert(rmj_dbvt* tree, rmj_aabb tight_box, rmj_u32 user_id) {
    if (!tree) return RMJ_DBVT_NULL;
    rmj_u32 id = dbvt_alloc_node(tree);
    if (id == RMJ_DBVT_NULL) return RMJ_DBVT_NULL;
    tree->nodes[id].box = aabb_fatten(tight_box, RMJ_DBVT_FAT_MARGIN);
    tree->nodes[id].user_id = user_id;
    tree->nodes[id].height = 0;
    if (!dbvt_insert_leaf(tree, id)) {
        dbvt_free_node(tree, id);
        return RMJ_DBVT_NULL;
    }
    return id;
}

void rmj_dbvt_remove(rmj_dbvt* tree, rmj_u32 proxy) {
    if (!tree || proxy == RMJ_DBVT_NULL || proxy >= tree->cap || tree->nodes[proxy].height < 0) return;
    dbvt_remove_leaf(tree, proxy);
    dbvt_free_node(tree, proxy);
}

void rmj_dbvt_update(rmj_dbvt* tree, rmj_u32 proxy, rmj_aabb tight_box, rmj_vec3 disp) {
    if (!tree || proxy == RMJ_DBVT_NULL || proxy >= tree->cap || tree->nodes[proxy].height < 0) return;
    if (aabb_contains_aabb(tree->nodes[proxy].box, tight_box)) return;
    /* Reserve a parent node before removing the leaf so OOM never detaches the proxy */
    if (tree->free_head == RMJ_DBVT_NULL) {
        if (tree->cap == UINT32_MAX || !rmj_result_is_ok(dbvt_grow(tree, tree->cap + 1U))) {
            return;
        }
    }
    rmj_aabb old_box = tree->nodes[proxy].box;
    dbvt_remove_leaf(tree, proxy);
    rmj_aabb fat = aabb_fatten(tight_box, RMJ_DBVT_FAT_MARGIN);
    rmj_vec3 lead = rmj_v3_scale(disp, 2.0f);
    if (lead.x < 0.0f) fat.min.x += lead.x; else fat.max.x += lead.x;
    if (lead.y < 0.0f) fat.min.y += lead.y; else fat.max.y += lead.y;
    if (lead.z < 0.0f) fat.min.z += lead.z; else fat.max.z += lead.z;
    tree->nodes[proxy].box = fat;
    if (!dbvt_insert_leaf(tree, proxy)) {
        tree->nodes[proxy].box = old_box;
        if (tree->root == RMJ_DBVT_NULL) {
            tree->root = proxy;
            tree->nodes[proxy].parent = RMJ_DBVT_NULL;
        }
    }
}

void rmj_dbvt_shift(rmj_dbvt* tree, rmj_vec3 delta) {
    if (!tree || !tree->nodes) return;
    for (rmj_u32 i = 0U; i < tree->cap; ++i) {
        if (tree->nodes[i].height < 0) continue;
        tree->nodes[i].box.min = rmj_v3_sub(tree->nodes[i].box.min, delta);
        tree->nodes[i].box.max = rmj_v3_sub(tree->nodes[i].box.max, delta);
    }
}

static bool dbvt_push_stack(const rmj_allocator* alloc, rmj_u32** stack, rmj_u32* cap, bool* heap,
                            rmj_u32* sp, rmj_u32 v) {
    if (*sp >= *cap) {
        if (*cap > UINT32_MAX / 2U) return false;
        rmj_u32 nc = (*cap) * 2U;
        rmj_u32* ns = (rmj_u32*)rmj_alloc_aligned(
            alloc, sizeof(rmj_u32) * (rmj_usize)nc, _Alignof(rmj_u32), RMJ_ALLOC_SCRATCH, RMJ_MEM_PHYSICS);
        if (!ns) return false;
        memcpy(ns, *stack, sizeof(rmj_u32) * (rmj_usize)(*sp));
        if (*heap) {
            rmj_free_aligned(alloc, *stack, sizeof(rmj_u32) * (rmj_usize)(*cap), RMJ_ALLOC_SCRATCH, RMJ_MEM_PHYSICS);
        }
        *stack = ns;
        *cap = nc;
        *heap = true;
    }
    (*stack)[(*sp)++] = v;
    return true;
}

bool rmj_dbvt_query_aabb_ex(const rmj_dbvt* tree, rmj_aabb query, rmj_dbvt_visit_fn fn, void* ctx) {
    if (!tree || !fn || tree->root == RMJ_DBVT_NULL) return true;
    rmj_u32 inline_stack[256];
    rmj_u32* stack = inline_stack;
    rmj_u32 cap = 256U;
    bool heap = false;
    bool ok = true;
    rmj_u32 sp = 0U;
    stack[sp++] = tree->root;
    while (sp > 0U) {
        rmj_u32 id = stack[--sp];
        const rmj_dbvt_node* n = &tree->nodes[id];
        if (!rmj_aabb_intersects(n->box, query)) continue;
        if (n->child[0] == RMJ_DBVT_NULL) {
            fn(n->user_id, ctx);
        } else {
            if (!dbvt_push_stack(tree->alloc, &stack, &cap, &heap, &sp, n->child[0])) ok = false;
            if (!dbvt_push_stack(tree->alloc, &stack, &cap, &heap, &sp, n->child[1])) ok = false;
        }
    }
    if (heap) {
        rmj_free_aligned(tree->alloc, stack, sizeof(rmj_u32) * (rmj_usize)cap, RMJ_ALLOC_SCRATCH, RMJ_MEM_PHYSICS);
    }
    return ok;
}

void rmj_dbvt_query_aabb(const rmj_dbvt* tree, rmj_aabb query, rmj_dbvt_visit_fn fn, void* ctx) {
    (void)rmj_dbvt_query_aabb_ex(tree, query, fn, ctx);
}

bool rmj_dbvt_query_ray_ex(const rmj_dbvt* tree, rmj_ray ray, rmj_f32 max_t, rmj_dbvt_visit_fn fn, void* ctx) {
    if (!tree || !fn || tree->root == RMJ_DBVT_NULL) return true;
    rmj_u32 inline_stack[256];
    rmj_u32* stack = inline_stack;
    rmj_u32 cap = 256U;
    bool heap = false;
    bool ok = true;
    rmj_u32 sp = 0U;
    stack[sp++] = tree->root;
    while (sp > 0U) {
        rmj_u32 id = stack[--sp];
        const rmj_dbvt_node* n = &tree->nodes[id];
        rmj_f32 t = 0.0f;
        if (!rmj_ray_intersect_aabb(ray, n->box, max_t, &t)) continue;
        if (n->child[0] == RMJ_DBVT_NULL) {
            fn(n->user_id, ctx);
        } else {
            if (!dbvt_push_stack(tree->alloc, &stack, &cap, &heap, &sp, n->child[0])) ok = false;
            if (!dbvt_push_stack(tree->alloc, &stack, &cap, &heap, &sp, n->child[1])) ok = false;
        }
    }
    if (heap) {
        rmj_free_aligned(tree->alloc, stack, sizeof(rmj_u32) * (rmj_usize)cap, RMJ_ALLOC_SCRATCH, RMJ_MEM_PHYSICS);
    }
    return ok;
}

void rmj_dbvt_query_ray(const rmj_dbvt* tree, rmj_ray ray, rmj_f32 max_t, rmj_dbvt_visit_fn fn, void* ctx) {
    (void)rmj_dbvt_query_ray_ex(tree, ray, max_t, fn, ctx);
}

rmj_u32 rmj_dbvt_height(const rmj_dbvt* tree) {
    if (!tree || !tree->nodes || tree->root == RMJ_DBVT_NULL) return 0U;
    int h = tree->nodes[tree->root].height;
    return (h >= 0) ? (rmj_u32)h : 0U;
}

static void emit_box_edges(rmj_aabb b, rmj_u32 color_rgba, rmj_phys_debug_line_fn emit_fn,
                           void* user_data, rmj_u32* count) {
    *count += 12U;
    if (!emit_fn) return;
    rmj_vec3 c[8] = {
        { b.min.x, b.min.y, b.min.z }, { b.max.x, b.min.y, b.min.z },
        { b.max.x, b.max.y, b.min.z }, { b.min.x, b.max.y, b.min.z },
        { b.min.x, b.min.y, b.max.z }, { b.max.x, b.min.y, b.max.z },
        { b.max.x, b.max.y, b.max.z }, { b.min.x, b.max.y, b.max.z }
    };
    static const rmj_u8 k_edges[12][2] = {
        {0,1},{1,2},{2,3},{3,0}, {4,5},{5,6},{6,7},{7,4}, {0,4},{1,5},{2,6},{3,7}
    };
    for (int e = 0; e < 12; ++e) {
        rmj_phys_debug_line ln = { c[k_edges[e][0]], c[k_edges[e][1]], color_rgba };
        emit_fn(&ln, user_data);
    }
}

rmj_u32 rmj_dbvt_debug_draw(const rmj_dbvt* tree, rmj_u32 color_rgba,
                            rmj_phys_debug_line_fn emit_fn, void* user_data) {
    if (!tree || !tree->nodes || tree->root == RMJ_DBVT_NULL) return 0U;
    rmj_u32 count = 0U;
    for (rmj_u32 i = 0U; i < tree->cap; ++i) {
        if (tree->nodes[i].height < 0) continue;
        emit_box_edges(tree->nodes[i].box, color_rgba, emit_fn, user_data, &count);
    }
    return count;
}

/* ---- Static Triangle BVH (O(log T) Mesh Collision & Raycasts) ---- */

static rmj_aabb tri_bounds_at(const rmj_vec3* verts, const rmj_u32* indices, rmj_u32 tri_idx) {
    rmj_vec3 v0 = verts[indices[tri_idx * 3U]];
    rmj_vec3 v1 = verts[indices[tri_idx * 3U + 1U]];
    rmj_vec3 v2 = verts[indices[tri_idx * 3U + 2U]];
    return (rmj_aabb){ rmj_v3_min(rmj_v3_min(v0, v1), v2), rmj_v3_max(rmj_v3_max(v0, v1), v2) };
}

static inline rmj_f32 v3_axis(rmj_vec3 v, int axis) {
    if (axis == 0) return v.x;
    if (axis == 1) return v.y;
    return v.z;
}

static rmj_u32 tri_bvh_build_rec(rmj_tri_bvh* bvh, const rmj_vec3* verts, const rmj_u32* indices,
                                 rmj_u32 start, rmj_u32 count, rmj_u32 depth) {
    rmj_u32 nid = bvh->node_count++;
    rmj_tri_bvh_node* n = &bvh->nodes[nid];
    rmj_aabb box = tri_bounds_at(verts, indices, bvh->tri_order[start]);
    rmj_aabb cbox = { rmj_aabb_center(box), rmj_aabb_center(box) };
    for (rmj_u32 i = 1U; i < count; ++i) {
        rmj_aabb tb = tri_bounds_at(verts, indices, bvh->tri_order[start + i]);
        box = rmj_aabb_merge(box, tb);
        rmj_vec3 c = rmj_aabb_center(tb);
        cbox.min = rmj_v3_min(cbox.min, c);
        cbox.max = rmj_v3_max(cbox.max, c);
    }
    n->box = box;
    n->left = RMJ_DBVT_NULL;
    n->right = RMJ_DBVT_NULL;
    n->tri_start = start;
    n->tri_count = count;

    if (count <= RMJ_TRI_BVH_LEAF_MAX || depth >= 48U) {
        return nid;
    }

    rmj_vec3 ext = rmj_v3_sub(cbox.max, cbox.min);
    int axis = 0;
    if (ext.y > ext.x && ext.y >= ext.z) axis = 1;
    else if (ext.z > ext.x && ext.z > ext.y) axis = 2;
    rmj_f32 split = (v3_axis(cbox.min, axis) + v3_axis(cbox.max, axis)) * 0.5f;

    rmj_u32 mid = start;
    for (rmj_u32 i = start; i < start + count; ++i) {
        rmj_vec3 c = rmj_aabb_center(tri_bounds_at(verts, indices, bvh->tri_order[i]));
        if (v3_axis(c, axis) < split) {
            rmj_u32 tmp = bvh->tri_order[mid];
            bvh->tri_order[mid] = bvh->tri_order[i];
            bvh->tri_order[i] = tmp;
            mid++;
        }
    }
    if (mid == start || mid == start + count) {
        mid = start + count / 2U;
    }

    n->tri_count = 0U; /* interior node */
    rmj_u32 l = tri_bvh_build_rec(bvh, verts, indices, start, mid - start, depth + 1U);
    rmj_u32 r = tri_bvh_build_rec(bvh, verts, indices, mid, start + count - mid, depth + 1U);
    bvh->nodes[nid].left = l;
    bvh->nodes[nid].right = r;
    return nid;
}

rmj_result rmj_tri_bvh_build(rmj_tri_bvh* bvh, const rmj_allocator* alloc,
                             const rmj_vec3* verts, const rmj_u32* indices, rmj_u32 index_count) {
    memset(bvh, 0, sizeof(*bvh));
    bvh->alloc = alloc;
    rmj_u32 tri_count = index_count / 3U;
    if (tri_count == 0U) return RMJ_OK;
    rmj_u32 max_nodes = tri_count * 2U;
    rmj_usize nb = 0U, ob = 0U;
    if (!rmj_mul_size_checked((rmj_usize)max_nodes, sizeof(rmj_tri_bvh_node), &nb) ||
        !rmj_mul_size_checked((rmj_usize)tri_count, sizeof(rmj_u32), &ob)) {
        return RMJ_ERR_CAPACITY;
    }
    bvh->node_cap = max_nodes;
    bvh->tri_count = tri_count;
    bvh->nodes = (rmj_tri_bvh_node*)rmj_alloc_aligned(alloc, nb, _Alignof(rmj_tri_bvh_node),
                                                      RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    bvh->tri_order = (rmj_u32*)rmj_alloc_aligned(alloc, ob, _Alignof(rmj_u32),
                                                 RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    if (!bvh->nodes || !bvh->tri_order) {
        rmj_tri_bvh_destroy(bvh);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    for (rmj_u32 i = 0U; i < tri_count; ++i) bvh->tri_order[i] = i;
    (void)tri_bvh_build_rec(bvh, verts, indices, 0U, tri_count, 0U);
    return RMJ_OK;
}

void rmj_tri_bvh_destroy(rmj_tri_bvh* bvh) {
    if (!bvh) return;
    if (bvh->nodes && bvh->node_cap > 0U) {
        rmj_free_aligned(bvh->alloc, bvh->nodes, sizeof(rmj_tri_bvh_node) * (rmj_usize)bvh->node_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    if (bvh->tri_order && bvh->tri_count > 0U) {
        rmj_free_aligned(bvh->alloc, bvh->tri_order, sizeof(rmj_u32) * (rmj_usize)bvh->tri_count,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_PHYSICS);
    }
    memset(bvh, 0, sizeof(*bvh));
}

void rmj_tri_bvh_query_aabb(const rmj_tri_bvh* bvh, rmj_aabb local_box, rmj_tri_visit_fn fn, void* ctx) {
    if (!bvh || !fn || bvh->node_count == 0U) return;
    rmj_u32 stack[128];
    rmj_u32 sp = 0U;
    stack[sp++] = 0U;
    while (sp > 0U) {
        const rmj_tri_bvh_node* n = &bvh->nodes[stack[--sp]];
        if (!rmj_aabb_intersects(n->box, local_box)) continue;
        if (n->tri_count > 0U) {
            for (rmj_u32 i = 0U; i < n->tri_count; ++i) {
                fn(bvh->tri_order[n->tri_start + i], ctx);
            }
        } else if (sp + 2U <= 128U) {
            stack[sp++] = n->left;
            stack[sp++] = n->right;
        }
    }
}

void rmj_tri_bvh_query_ray(const rmj_tri_bvh* bvh, rmj_ray local_ray, rmj_f32 max_t, rmj_tri_visit_fn fn, void* ctx) {
    if (!bvh || !fn || bvh->node_count == 0U) return;
    rmj_u32 stack[128];
    rmj_u32 sp = 0U;
    stack[sp++] = 0U;
    while (sp > 0U) {
        const rmj_tri_bvh_node* n = &bvh->nodes[stack[--sp]];
        rmj_f32 t = 0.0f;
        if (!rmj_ray_intersect_aabb(local_ray, n->box, max_t, &t)) continue;
        if (n->tri_count > 0U) {
            for (rmj_u32 i = 0U; i < n->tri_count; ++i) {
                fn(bvh->tri_order[n->tri_start + i], ctx);
            }
        } else if (sp + 2U <= 128U) {
            stack[sp++] = n->left;
            stack[sp++] = n->right;
        }
    }
}
