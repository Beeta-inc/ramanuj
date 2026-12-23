#include "ramanuj/assets/assets.h"
#include "ramanuj/serialize/codec.h"
#include "ramanuj/serialize/reflect.h"

#include <string.h>

#define RMJ_ASSET_MAX_DEPS 16U
#define RMJ_MAX_COOKED_VERTS 1048576U
#define RMJ_MAX_COOKED_INDICES 3145728U

typedef struct rmj_asset_slot {
    rmj_asset_id id;
    rmj_asset_h handle;
    rmj_asset_type type;
    rmj_asset_state state;
    char name[RMJ_ASSET_NAME_CAP];
    void* payload;
    rmj_asset_payload_destroy_fn destroy_fn;
    rmj_u32 ref_count;
    rmj_asset_id deps[RMJ_ASSET_MAX_DEPS];
    rmj_u32 dep_count;
    bool active;
} rmj_asset_slot;

struct rmj_asset_manager {
    const rmj_allocator* alloc;
    rmj_handle_pool handles;
    rmj_asset_slot* slots;
    rmj_u32 max_assets;
};

rmj_asset_id rmj_asset_id_from_key(const char* logical_key) {
    rmj_asset_id id = { rmj_hash_cstr_64(logical_key) };
    return id;
}

rmj_result rmj_asset_manager_create(const rmj_asset_manager_desc* desc, rmj_asset_manager** out_mgr) {
    if (!desc || !out_mgr || desc->struct_size < sizeof(rmj_asset_manager_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_mgr = NULL;
    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_u32 cap = desc->max_assets ? desc->max_assets : 1024U;

    rmj_asset_manager* mgr = (rmj_asset_manager*)rmj_alloc_aligned(
        a, sizeof(rmj_asset_manager), _Alignof(rmj_asset_manager),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS
    );
    if (!mgr) return RMJ_ERR_OUT_OF_MEMORY;
    memset(mgr, 0, sizeof(*mgr));
    mgr->alloc = a;
    mgr->max_assets = cap;

    rmj_handle_pool_desc hpd = RMJ_DESC_INIT(rmj_handle_pool_desc);
    hpd.alloc = a;
    hpd.initial_capacity = cap;
    hpd.tag = RMJ_MEM_ASSETS;
    rmj_result r = rmj_handle_pool_init(&mgr->handles, &hpd);
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(a, mgr, sizeof(*mgr), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
        return r;
    }

    mgr->slots = (rmj_asset_slot*)rmj_alloc_aligned(
        a, sizeof(rmj_asset_slot) * (rmj_usize)cap, _Alignof(rmj_asset_slot),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS
    );
    if (!mgr->slots) {
        rmj_handle_pool_destroy(&mgr->handles);
        rmj_free_aligned(a, mgr, sizeof(*mgr), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(mgr->slots, 0, sizeof(rmj_asset_slot) * (rmj_usize)cap);
    *out_mgr = mgr;
    return RMJ_OK;
}

static void free_slot_payload(rmj_asset_manager* mgr, rmj_asset_slot* s) {
    if (s->payload && s->destroy_fn) {
        s->destroy_fn(s->payload, mgr->alloc);
    }
    s->payload = NULL;
    s->destroy_fn = NULL;
}

void rmj_asset_manager_destroy(rmj_asset_manager* mgr) {
    if (!mgr) return;
    const rmj_allocator* a = mgr->alloc;
    if (mgr->slots) {
        for (rmj_u32 i = 0U; i < mgr->max_assets; ++i) {
            if (mgr->slots[i].active) {
                free_slot_payload(mgr, &mgr->slots[i]);
            }
        }
        rmj_free_aligned(a, mgr->slots, sizeof(rmj_asset_slot) * (rmj_usize)mgr->max_assets,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
    }
    rmj_handle_pool_destroy(&mgr->handles);
    rmj_free_aligned(a, mgr, sizeof(*mgr), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
}

rmj_asset_h rmj_asset_find_by_id(const rmj_asset_manager* mgr, rmj_asset_id id) {
    if (!mgr || id.value == 0ULL) return RMJ_ASSET_H_INVALID;
    for (rmj_u32 i = 0U; i < mgr->max_assets; ++i) {
        if (mgr->slots[i].active && mgr->slots[i].id.value == id.value) {
            rmj_asset_h h = mgr->slots[i].handle;
            if (rmj_handle_pool_is_alive(&mgr->handles, h.handle)) return h;
        }
    }
    return RMJ_ASSET_H_INVALID;
}

rmj_result rmj_asset_register(
    rmj_asset_manager* mgr,
    rmj_asset_id id,
    rmj_asset_type type,
    const char* name,
    rmj_asset_h* out_handle
) {
    if (!mgr || id.value == 0ULL || type == RMJ_ASSET_NONE || !out_handle) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_handle = RMJ_ASSET_H_INVALID;
    if (rmj_handle_is_valid(rmj_asset_find_by_id(mgr, id).handle)) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (rmj_handle_pool_live_count(&mgr->handles) >= mgr->max_assets) {
        return RMJ_ERR_CAPACITY;
    }

    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&mgr->handles, &h);
    if (!rmj_result_is_ok(r)) return r;

    rmj_asset_slot* s = &mgr->slots[h.index];
    memset(s, 0, sizeof(*s));
    s->id = id;
    s->handle.handle = h;
    s->type = type;
    s->state = RMJ_ASSET_STATE_UNLOADED;
    if (name) {
        strncpy(s->name, name, RMJ_ASSET_NAME_CAP - 1U);
    }
    s->active = true;
    out_handle->handle = h;
    return RMJ_OK;
}

rmj_result rmj_asset_add_dependency(rmj_asset_manager* mgr, rmj_asset_h asset, rmj_asset_id dep_id) {
    if (!mgr || dep_id.value == 0ULL) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&mgr->handles, asset.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    rmj_asset_slot* s = &mgr->slots[asset.handle.index];
    for (rmj_u32 i = 0U; i < s->dep_count; ++i) {
        if (s->deps[i].value == dep_id.value) return RMJ_OK;
    }
    if (s->dep_count >= RMJ_ASSET_MAX_DEPS) return RMJ_ERR_CAPACITY;
    s->deps[s->dep_count++] = dep_id;
    return RMJ_OK;
}

rmj_result rmj_asset_set_payload(
    rmj_asset_manager* mgr,
    rmj_asset_h handle,
    void* payload,
    rmj_asset_payload_destroy_fn destroy_fn
) {
    if (!mgr) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&mgr->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    rmj_asset_slot* s = &mgr->slots[handle.handle.index];
    free_slot_payload(mgr, s);
    s->payload = payload;
    s->destroy_fn = destroy_fn;
    s->state = payload ? RMJ_ASSET_STATE_READY : RMJ_ASSET_STATE_FAILED;
    return RMJ_OK;
}

rmj_result rmj_asset_set_state(rmj_asset_manager* mgr, rmj_asset_h handle, rmj_asset_state state) {
    if (!mgr) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&mgr->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    mgr->slots[handle.handle.index].state = state;
    return RMJ_OK;
}

rmj_result rmj_asset_acquire(rmj_asset_manager* mgr, rmj_asset_h handle) {
    if (!mgr) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&mgr->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    rmj_asset_slot* s = &mgr->slots[handle.handle.index];
    if (s->ref_count == UINT32_MAX) return RMJ_ERR_CAPACITY;
    s->ref_count++;
    return RMJ_OK;
}

rmj_result rmj_asset_release(rmj_asset_manager* mgr, rmj_asset_h handle) {
    if (!mgr) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&mgr->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    rmj_asset_slot* s = &mgr->slots[handle.handle.index];
    if (s->ref_count == 0U) return RMJ_ERR_INVALID_STATE;
    s->ref_count--;
    return RMJ_OK;
}

rmj_result rmj_asset_unload(rmj_asset_manager* mgr, rmj_asset_h handle) {
    if (!mgr) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&mgr->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    rmj_asset_slot* s = &mgr->slots[handle.handle.index];
    if (s->ref_count > 0U) return RMJ_ERR_INVALID_STATE;
    free_slot_payload(mgr, s);
    memset(s, 0, sizeof(*s));
    return rmj_handle_pool_free(&mgr->handles, handle.handle);
}

rmj_result rmj_asset_validate(const rmj_asset_manager* mgr, rmj_asset_h handle) {
    if (!mgr) return RMJ_ERR_INVALID_ARG;
    return rmj_handle_pool_validate(&mgr->handles, handle.handle);
}

rmj_asset_state rmj_asset_get_state(const rmj_asset_manager* mgr, rmj_asset_h handle) {
    if (!mgr || !rmj_result_is_ok(rmj_handle_pool_validate(&mgr->handles, handle.handle))) {
        return RMJ_ASSET_STATE_UNLOADED;
    }
    return mgr->slots[handle.handle.index].state;
}

rmj_asset_type rmj_asset_get_type(const rmj_asset_manager* mgr, rmj_asset_h handle) {
    if (!mgr || !rmj_result_is_ok(rmj_handle_pool_validate(&mgr->handles, handle.handle))) {
        return RMJ_ASSET_NONE;
    }
    return mgr->slots[handle.handle.index].type;
}

const void* rmj_asset_get_payload(const rmj_asset_manager* mgr, rmj_asset_h handle) {
    if (!mgr || !rmj_result_is_ok(rmj_handle_pool_validate(&mgr->handles, handle.handle))) {
        return NULL;
    }
    return mgr->slots[handle.handle.index].payload;
}

rmj_u32 rmj_asset_get_ref_count(const rmj_asset_manager* mgr, rmj_asset_h handle) {
    if (!mgr || !rmj_result_is_ok(rmj_handle_pool_validate(&mgr->handles, handle.handle))) {
        return 0U;
    }
    return mgr->slots[handle.handle.index].ref_count;
}

rmj_u32 rmj_asset_get_dep_count(const rmj_asset_manager* mgr, rmj_asset_h handle) {
    if (!mgr || !rmj_result_is_ok(rmj_handle_pool_validate(&mgr->handles, handle.handle))) {
        return 0U;
    }
    return mgr->slots[handle.handle.index].dep_count;
}

/* ---- Mesh Payload & Cooked .rmjmesh v1 Codec ---- */

void rmj_mesh_payload_destroy(rmj_mesh_payload* mesh, const rmj_allocator* alloc) {
    if (!mesh) return;
    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    if (mesh->vertices) {
        rmj_free_aligned(a, mesh->vertices, sizeof(rmj_vertex) * (rmj_usize)mesh->vertex_count,
                         RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    }
    if (mesh->indices) {
        rmj_free_aligned(a, mesh->indices, sizeof(rmj_u32) * (rmj_usize)mesh->index_count,
                         RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
    }
    memset(mesh, 0, sizeof(*mesh));
}

void rmj_mesh_payload_recompute_bounds(rmj_mesh_payload* mesh) {
    if (!mesh) return;
    if (!mesh->vertices || mesh->vertex_count == 0U) {
        mesh->bounds = (rmj_aabb){ { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f } };
        return;
    }
    rmj_aabb b = rmj_aabb_empty();
    for (rmj_u32 i = 0U; i < mesh->vertex_count; ++i) {
        b = rmj_aabb_expand_point(b, mesh->vertices[i].pos);
    }
    mesh->bounds = b;
}

rmj_result rmj_mesh_cook_binary(
    const rmj_mesh_payload* mesh,
    const rmj_allocator* alloc,
    rmj_u8** out_buf,
    rmj_usize* out_size
) {
    if (!mesh || !out_buf || !out_size ||
        (mesh->vertex_count > 0U && !mesh->vertices) ||
        (mesh->index_count > 0U && (!mesh->indices || mesh->vertex_count == 0U)) ||
        mesh->vertex_count > RMJ_MAX_COOKED_VERTS ||
        mesh->index_count > RMJ_MAX_COOKED_INDICES) {
        return RMJ_ERR_INVALID_ARG;
    }
    for (rmj_u32 i = 0U; i < mesh->index_count; ++i) {
        if (mesh->indices[i] >= mesh->vertex_count) {
            return RMJ_ERR_INVALID_ARG;
        }
    }

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    rmj_bin_writer w;
    rmj_result r = rmj_bin_writer_init(&w, a, 256U);
    if (!rmj_result_is_ok(r)) return r;

    (void)rmj_bin_writer_write_u32(&w, mesh->vertex_count);
    (void)rmj_bin_writer_write_u32(&w, mesh->index_count);
    (void)rmj_bin_writer_write_u64(&w, mesh->material_id.value);
    (void)rmj_bin_writer_write_f32(&w, mesh->bounds.min.x);
    (void)rmj_bin_writer_write_f32(&w, mesh->bounds.min.y);
    (void)rmj_bin_writer_write_f32(&w, mesh->bounds.min.z);
    (void)rmj_bin_writer_write_f32(&w, mesh->bounds.max.x);
    (void)rmj_bin_writer_write_f32(&w, mesh->bounds.max.y);
    (void)rmj_bin_writer_write_f32(&w, mesh->bounds.max.z);

    for (rmj_u32 i = 0U; i < mesh->vertex_count; ++i) {
        const rmj_vertex* v = &mesh->vertices[i];
        (void)rmj_bin_writer_write_f32(&w, v->pos.x);
        (void)rmj_bin_writer_write_f32(&w, v->pos.y);
        (void)rmj_bin_writer_write_f32(&w, v->pos.z);
        (void)rmj_bin_writer_write_f32(&w, v->normal.x);
        (void)rmj_bin_writer_write_f32(&w, v->normal.y);
        (void)rmj_bin_writer_write_f32(&w, v->normal.z);
        (void)rmj_bin_writer_write_f32(&w, v->uv.x);
        (void)rmj_bin_writer_write_f32(&w, v->uv.y);
        (void)rmj_bin_writer_write_f32(&w, v->color.x);
        (void)rmj_bin_writer_write_f32(&w, v->color.y);
        (void)rmj_bin_writer_write_f32(&w, v->color.z);
        (void)rmj_bin_writer_write_f32(&w, v->color.w);
        (void)rmj_bin_writer_write_bytes(&w, v->joints, 4U);
        (void)rmj_bin_writer_write_f32(&w, v->weights[0]);
        (void)rmj_bin_writer_write_f32(&w, v->weights[1]);
        (void)rmj_bin_writer_write_f32(&w, v->weights[2]);
        (void)rmj_bin_writer_write_f32(&w, v->weights[3]);
    }
    for (rmj_u32 i = 0U; i < mesh->index_count; ++i) {
        (void)rmj_bin_writer_write_u32(&w, mesh->indices[i]);
    }

    if (!rmj_result_is_ok(w.error)) {
        rmj_result err = w.error;
        rmj_bin_writer_destroy(&w);
        return err;
    }

    r = rmj_bin_pack_container(a, RMJ_COOKED_MESH_MAGIC, RMJ_COOKED_MESH_VERSION,
                               w.data, w.size, out_buf, out_size);
    rmj_bin_writer_destroy(&w);
    return r;
}

rmj_result rmj_mesh_load_cooked_binary(
    const rmj_u8* buf,
    rmj_usize buf_size,
    const rmj_allocator* alloc,
    rmj_mesh_payload* out_mesh
) {
    if (!buf || !out_mesh) return RMJ_ERR_INVALID_ARG;
    memset(out_mesh, 0, sizeof(*out_mesh));

    rmj_bin_header hdr;
    rmj_bin_reader rd;
    rmj_result r = rmj_bin_open_container(
        buf, buf_size, RMJ_COOKED_MESH_MAGIC,
        RMJ_COOKED_MESH_VERSION, RMJ_COOKED_MESH_VERSION, &hdr, &rd
    );
    if (!rmj_result_is_ok(r)) return r;

    rmj_u32 vc = 0U, ic = 0U;
    (void)rmj_bin_reader_read_u32(&rd, &vc);
    (void)rmj_bin_reader_read_u32(&rd, &ic);
    if (!rmj_result_is_ok(rd.error)) return rd.error;
    if (vc > RMJ_MAX_COOKED_VERTS || ic > RMJ_MAX_COOKED_INDICES || (ic > 0U && vc == 0U)) {
        return RMJ_ERR_CORRUPT_DATA;
    }

    const rmj_allocator* a = alloc ? alloc : rmj_memory_default_allocator();
    (void)rmj_bin_reader_read_u64(&rd, &out_mesh->material_id.value);
    (void)rmj_bin_reader_read_f32(&rd, &out_mesh->bounds.min.x);
    (void)rmj_bin_reader_read_f32(&rd, &out_mesh->bounds.min.y);
    (void)rmj_bin_reader_read_f32(&rd, &out_mesh->bounds.min.z);
    (void)rmj_bin_reader_read_f32(&rd, &out_mesh->bounds.max.x);
    (void)rmj_bin_reader_read_f32(&rd, &out_mesh->bounds.max.y);
    (void)rmj_bin_reader_read_f32(&rd, &out_mesh->bounds.max.z);
    if (!rmj_result_is_ok(rd.error)) return rd.error;

    if (vc > 0U) {
        out_mesh->vertices = (rmj_vertex*)rmj_alloc_aligned(
            a, sizeof(rmj_vertex) * (rmj_usize)vc, _Alignof(rmj_vertex),
            RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS
        );
        if (!out_mesh->vertices) return RMJ_ERR_OUT_OF_MEMORY;
        out_mesh->vertex_count = vc;
    }
    if (ic > 0U) {
        out_mesh->indices = (rmj_u32*)rmj_alloc_aligned(
            a, sizeof(rmj_u32) * (rmj_usize)ic, _Alignof(rmj_u32),
            RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS
        );
        if (!out_mesh->indices) {
            rmj_mesh_payload_destroy(out_mesh, a);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        out_mesh->index_count = ic;
    }

    for (rmj_u32 i = 0U; i < vc; ++i) {
        rmj_vertex* v = &out_mesh->vertices[i];
        (void)rmj_bin_reader_read_f32(&rd, &v->pos.x);
        (void)rmj_bin_reader_read_f32(&rd, &v->pos.y);
        (void)rmj_bin_reader_read_f32(&rd, &v->pos.z);
        (void)rmj_bin_reader_read_f32(&rd, &v->normal.x);
        (void)rmj_bin_reader_read_f32(&rd, &v->normal.y);
        (void)rmj_bin_reader_read_f32(&rd, &v->normal.z);
        (void)rmj_bin_reader_read_f32(&rd, &v->uv.x);
        (void)rmj_bin_reader_read_f32(&rd, &v->uv.y);
        (void)rmj_bin_reader_read_f32(&rd, &v->color.x);
        (void)rmj_bin_reader_read_f32(&rd, &v->color.y);
        (void)rmj_bin_reader_read_f32(&rd, &v->color.z);
        (void)rmj_bin_reader_read_f32(&rd, &v->color.w);
        (void)rmj_bin_reader_read_bytes(&rd, v->joints, 4U);
        (void)rmj_bin_reader_read_f32(&rd, &v->weights[0]);
        (void)rmj_bin_reader_read_f32(&rd, &v->weights[1]);
        (void)rmj_bin_reader_read_f32(&rd, &v->weights[2]);
        (void)rmj_bin_reader_read_f32(&rd, &v->weights[3]);
    }
    for (rmj_u32 i = 0U; i < ic; ++i) {
        rmj_u32 idx = 0U;
        (void)rmj_bin_reader_read_u32(&rd, &idx);
        if (idx >= vc) {
            rmj_mesh_payload_destroy(out_mesh, a);
            return RMJ_ERR_CORRUPT_DATA;
        }
        out_mesh->indices[i] = idx;
    }

    if (!rmj_result_is_ok(rd.error)) {
        rmj_result err = rd.error;
        rmj_mesh_payload_destroy(out_mesh, a);
        return err;
    }
    if (rd.cursor != rd.size) {
        rmj_mesh_payload_destroy(out_mesh, a);
        return RMJ_ERR_CORRUPT_DATA;
    }
    return RMJ_OK;
}
