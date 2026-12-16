#include "ramanuj/render/rhi.h"
#include "ramanuj/render/vulkan_backend.h"
#include "ramanuj/render/opengl_backend.h"
#include "ramanuj/render/shader_watch.h"
#include "ramanuj/core/alloc.h"
#include "ramanuj/core/log.h"

#include <stdio.h>
#include <string.h>

#define RHI_MAX_RESOURCES 1024

typedef struct rhi_buf_slot {
    bool alive;
    u16 gen;
    size_t size;
    u32 usage;
    void* backend_handle;
} rhi_buf_slot;

typedef struct rhi_tex_slot {
    bool alive;
    u16 gen;
    rmj_rhi_texture_desc desc;
    u8* cpu_pixels;
} rhi_tex_slot;

typedef struct rhi_mat_slot {
    bool alive;
    u16 gen;
    rmj_rhi_material_desc desc;
} rhi_mat_slot;

typedef struct rhi_pip_slot {
    bool alive;
    u16 gen;
    rmj_rhi_pipeline_desc desc;
} rhi_pip_slot;

typedef struct cached_mesh_entry {
    rmj_rhi_buffer_h vbo;
    rmj_rhi_buffer_h ibo;
    u32 vertex_count;
    u32 index_count;
} cached_mesh_entry;

struct rmj_rhi {
    rmj_backend_type active_backend;
    rmj_render_mode mode;
    u32 width;
    u32 height;
    rmj_gpu_caps caps;

    rmj_vk_backend* vk;
    rmj_gl_backend* gl;

    rmj_bvh bvh;
    bool bvh_ready;
    rmj_pathtracer pt;
    rmj_pt_camera last_cam;

    /* RHI v2 Resource Handle Pools */
    rhi_buf_slot* buffers;
    rhi_tex_slot* textures;
    rhi_mat_slot* materials;
    rhi_pip_slot* pipelines;

    /* RHI v2 Command Recording Buffer */
    bool recording;
    rmj_vec4 clear_color;
    rmj_mat4 frame_view;
    rmj_mat4 frame_proj;
    rmj_vk_draw_item* draw_items;
    u32 draw_count;
    u32 draw_capacity;

    /* Persistent scene cache used by high-level rmj_rhi_render_frame */
    cached_mesh_entry* cached_meshes;
    u32 cached_mesh_count;
    rmj_rhi_material_h* cached_mats;
    u32 cached_mat_count;
    rmj_rhi_pipeline_h default_pipeline;
    const u8* pending_pt_buf;
};

static inline u32 pack_handle(u32 idx, u16 gen) {
    return ((u32)gen << 16) | (idx + 1U);
}

static inline bool unpack_handle(u32 packed, u32 max_slots, u32* out_idx, u16* out_gen) {
    if (packed == 0) return false;
    u32 idx = (packed & 0xFFFFU) - 1U;
    u16 gen = (u16)(packed >> 16);
    if (idx >= max_slots) return false;
    *out_idx = idx;
    *out_gen = gen;
    return true;
}

static rmj_vec3 transform_point(rmj_mat4 m, rmj_vec3 p) {
    rmj_vec4 r = rmj_mat4_mul_v4(m, rmj_v4(p.x, p.y, p.z, 1.0f));
    return rmj_v3(r.x, r.y, r.z);
}

static rmj_vec3 transform_normal(rmj_mat4 m, rmj_vec3 n) {
    rmj_vec4 r = rmj_mat4_mul_v4(m, rmj_v4(n.x, n.y, n.z, 0.0f));
    return rmj_v3_norm(rmj_v3(r.x, r.y, r.z));
}

static void rebuild_scene_bvh(rmj_rhi* rhi, const rmj_render_scene* scene) {
    rmj_bvh_destroy(&rhi->bvh);
    rhi->bvh_ready = false;
    if (!scene || scene->mesh_count == 0 || scene->instance_count == 0) return;

    u32 total_tris = 0;
    for (u32 i = 0; i < scene->instance_count; ++i) {
        u32 mid = scene->instances[i].mesh_id;
        if (mid < scene->mesh_count) {
            total_tris += scene->meshes[mid].index_count / 3;
        }
    }
    if (total_tris == 0) return;

    rmj_rt_triangle* tris = (rmj_rt_triangle*)rmj_alloc(RMJ_MEM_RENDER, sizeof(rmj_rt_triangle) * total_tris);
    if (!tris) return;

    u32 cursor = 0;
    for (u32 i = 0; i < scene->instance_count; ++i) {
        const rmj_render_instance* inst = &scene->instances[i];
        if (inst->mesh_id >= scene->mesh_count) continue;
        const rmj_render_mesh* mesh = &scene->meshes[inst->mesh_id];
        u32 tc = mesh->index_count / 3;
        for (u32 t = 0; t < tc; ++t) {
            u32 i0 = mesh->indices[t * 3 + 0];
            u32 i1 = mesh->indices[t * 3 + 1];
            u32 i2 = mesh->indices[t * 3 + 2];
            if (i0 >= mesh->vertex_count || i1 >= mesh->vertex_count || i2 >= mesh->vertex_count) continue;

            rmj_rt_triangle rt;
            rt.v0 = transform_point(inst->transform, mesh->vertices[i0].pos);
            rt.v1 = transform_point(inst->transform, mesh->vertices[i1].pos);
            rt.v2 = transform_point(inst->transform, mesh->vertices[i2].pos);
            rt.n0 = transform_normal(inst->transform, mesh->vertices[i0].normal);
            rt.n1 = transform_normal(inst->transform, mesh->vertices[i1].normal);
            rt.n2 = transform_normal(inst->transform, mesh->vertices[i2].normal);
            rt.material_id = inst->material_id;
            tris[cursor++] = rt;
        }
    }

    rhi->bvh_ready = rmj_bvh_build(&rhi->bvh, tris, cursor);
    rmj_free(RMJ_MEM_RENDER, tris);
    rmj_pathtracer_reset(&rhi->pt);
}

static bool camera_changed(const rmj_pt_camera* a, const rmj_pt_camera* b) {
    return memcmp(a, b, sizeof(*a)) != 0;
}

rmj_rhi* rmj_rhi_create(const rmj_rhi_desc* desc) {
    if (!desc) return NULL;
    rmj_rhi* rhi = (rmj_rhi*)rmj_calloc(RMJ_MEM_RENDER, 1, sizeof(rmj_rhi));
    if (!rhi) return NULL;

    rhi->width = desc->width ? desc->width : 1280;
    rhi->height = desc->height ? desc->height : 720;
    rhi->mode = desc->mode;

    rhi->buffers   = (rhi_buf_slot*)rmj_calloc(RMJ_MEM_RENDER, RHI_MAX_RESOURCES, sizeof(rhi_buf_slot));
    rhi->textures  = (rhi_tex_slot*)rmj_calloc(RMJ_MEM_RENDER, RHI_MAX_RESOURCES, sizeof(rhi_tex_slot));
    rhi->materials = (rhi_mat_slot*)rmj_calloc(RMJ_MEM_RENDER, RHI_MAX_RESOURCES, sizeof(rhi_mat_slot));
    rhi->pipelines = (rhi_pip_slot*)rmj_calloc(RMJ_MEM_RENDER, RHI_MAX_RESOURCES, sizeof(rhi_pip_slot));
    rhi->draw_capacity = 256;
    rhi->draw_items = (rmj_vk_draw_item*)rmj_calloc(RMJ_MEM_RENDER, rhi->draw_capacity, sizeof(rmj_vk_draw_item));

    if (!rhi->buffers || !rhi->textures || !rhi->materials || !rhi->pipelines || !rhi->draw_items ||
        !rmj_pathtracer_init(&rhi->pt, rhi->width, rhi->height, desc->pt_max_bounces ? desc->pt_max_bounces : 5)) {
        rmj_rhi_destroy(rhi);
        return NULL;
    }

    if (desc->backend == RMJ_BACKEND_VULKAN || desc->backend == RMJ_BACKEND_AUTO) {
        rhi->vk = rmj_vk_backend_create(desc, &rhi->caps);
        if (rhi->vk) {
            rhi->active_backend = RMJ_BACKEND_VULKAN;
            rhi->default_pipeline = rmj_rhi_create_pipeline(rhi, &(rmj_rhi_pipeline_desc){true, true, true});
            return rhi;
        }
        if (desc->backend == RMJ_BACKEND_VULKAN) {
            RMJ_LOGE("rhi", "Requested Vulkan backend failed to initialize");
            rmj_rhi_destroy(rhi);
            return NULL;
        }
        RMJ_LOGW("rhi", "Vulkan unavailable; falling back to OpenGL backend");
    }

    rhi->gl = rmj_gl_backend_create(desc, &rhi->caps);
    if (rhi->gl) {
        rhi->active_backend = RMJ_BACKEND_OPENGL;
        rhi->default_pipeline = rmj_rhi_create_pipeline(rhi, &(rmj_rhi_pipeline_desc){true, true, true});
        return rhi;
    }

    RMJ_LOGE("rhi", "No rendering backend could be initialized");
    rmj_rhi_destroy(rhi);
    return NULL;
}

static void free_cached_scene_handles(rmj_rhi* rhi) {
    if (rhi->cached_meshes) {
        for (u32 i = 0; i < rhi->cached_mesh_count; ++i) {
            rmj_rhi_destroy_buffer(rhi, rhi->cached_meshes[i].vbo);
            rmj_rhi_destroy_buffer(rhi, rhi->cached_meshes[i].ibo);
        }
        rmj_free(RMJ_MEM_RENDER, rhi->cached_meshes);
        rhi->cached_meshes = NULL;
        rhi->cached_mesh_count = 0;
    }
    if (rhi->cached_mats) {
        for (u32 i = 0; i < rhi->cached_mat_count; ++i) {
            rmj_rhi_destroy_material(rhi, rhi->cached_mats[i]);
        }
        rmj_free(RMJ_MEM_RENDER, rhi->cached_mats);
        rhi->cached_mats = NULL;
        rhi->cached_mat_count = 0;
    }
}

void rmj_rhi_destroy(rmj_rhi* rhi) {
    if (!rhi) return;
    free_cached_scene_handles(rhi);

    if (rhi->buffers) {
        for (u32 i = 0; i < RHI_MAX_RESOURCES; ++i) {
            if (rhi->buffers[i].alive) {
                if (rhi->vk) rmj_vk_backend_destroy_buffer(rhi->vk, rhi->buffers[i].backend_handle);
                if (rhi->gl) rmj_gl_backend_destroy_buffer(rhi->gl, rhi->buffers[i].backend_handle);
            }
        }
        rmj_free(RMJ_MEM_RENDER, rhi->buffers);
    }
    if (rhi->textures) {
        for (u32 i = 0; i < RHI_MAX_RESOURCES; ++i) {
            if (rhi->textures[i].alive) rmj_free(RMJ_MEM_RENDER, rhi->textures[i].cpu_pixels);
        }
        rmj_free(RMJ_MEM_RENDER, rhi->textures);
    }
    rmj_free(RMJ_MEM_RENDER, rhi->materials);
    rmj_free(RMJ_MEM_RENDER, rhi->pipelines);
    rmj_free(RMJ_MEM_RENDER, rhi->draw_items);

    if (rhi->vk) rmj_vk_backend_destroy(rhi->vk);
    if (rhi->gl) rmj_gl_backend_destroy(rhi->gl);
    rmj_bvh_destroy(&rhi->bvh);
    rmj_pathtracer_destroy(&rhi->pt);
    rmj_free(RMJ_MEM_RENDER, rhi);
}

void rmj_rhi_resize(rmj_rhi* rhi, u32 width, u32 height) {
    if (!rhi || width == 0 || height == 0) return;
    rhi->width = width;
    rhi->height = height;
    rmj_pathtracer_resize(&rhi->pt, width, height);
    if (rhi->vk) rmj_vk_backend_resize(rhi->vk, width, height);
    if (rhi->gl) rmj_gl_backend_resize(rhi->gl, width, height);
}

void rmj_rhi_set_mode(rmj_rhi* rhi, rmj_render_mode mode) {
    if (!rhi) return;
    if (rhi->mode != mode) {
        rhi->mode = mode;
        rmj_pathtracer_reset(&rhi->pt);
    }
}

rmj_render_mode rmj_rhi_get_mode(const rmj_rhi* rhi) { return rhi ? rhi->mode : RMJ_RENDER_RASTER; }
rmj_backend_type rmj_rhi_get_backend(const rmj_rhi* rhi) { return rhi ? rhi->active_backend : RMJ_BACKEND_VULKAN; }
const rmj_gpu_caps* rmj_rhi_get_caps(const rmj_rhi* rhi) { return rhi ? &rhi->caps : NULL; }
u32 rmj_rhi_get_pt_samples(const rmj_rhi* rhi) { return rhi ? rhi->pt.sample_count : 0; }

/* ============================================================================
 * RHI v2 Resource API
 * ============================================================================ */

rmj_rhi_buffer_h rmj_rhi_create_buffer(rmj_rhi* rhi, const rmj_rhi_buffer_desc* desc) {
    rmj_rhi_buffer_h invalid = {0};
    if (!rhi || !desc || desc->size == 0) return invalid;

    for (u32 i = 0; i < RHI_MAX_RESOURCES; ++i) {
        if (!rhi->buffers[i].alive) {
            void* bh = NULL;
            if (rhi->vk) bh = rmj_vk_backend_create_buffer(rhi->vk, desc->size, desc->usage, desc->initial_data);
            else if (rhi->gl) bh = rmj_gl_backend_create_buffer(rhi->gl, desc->size, desc->usage, desc->initial_data);
            if (!bh) return invalid;

            rhi->buffers[i].alive = true;
            rhi->buffers[i].gen = (u16)(rhi->buffers[i].gen + 1U);
            if (rhi->buffers[i].gen == 0) rhi->buffers[i].gen = 1;
            rhi->buffers[i].size = desc->size;
            rhi->buffers[i].usage = desc->usage;
            rhi->buffers[i].backend_handle = bh;
            return (rmj_rhi_buffer_h){pack_handle(i, rhi->buffers[i].gen)};
        }
    }
    return invalid;
}

bool rmj_rhi_update_buffer(rmj_rhi* rhi, rmj_rhi_buffer_h h, size_t offset, const void* data, size_t size) {
    u32 idx = 0; u16 gen = 0;
    if (!rhi || !unpack_handle(h.id, RHI_MAX_RESOURCES, &idx, &gen)) return false;
    rhi_buf_slot* s = &rhi->buffers[idx];
    if (!s->alive || s->gen != gen) return false;
    if (rhi->vk) return rmj_vk_backend_update_buffer(rhi->vk, s->backend_handle, offset, data, size);
    if (rhi->gl) return rmj_gl_backend_update_buffer(rhi->gl, s->backend_handle, offset, data, size);
    return false;
}

void rmj_rhi_destroy_buffer(rmj_rhi* rhi, rmj_rhi_buffer_h h) {
    u32 idx = 0; u16 gen = 0;
    if (!rhi || !unpack_handle(h.id, RHI_MAX_RESOURCES, &idx, &gen)) return;
    rhi_buf_slot* s = &rhi->buffers[idx];
    if (!s->alive || s->gen != gen) return;
    if (rhi->vk) rmj_vk_backend_destroy_buffer(rhi->vk, s->backend_handle);
    if (rhi->gl) rmj_gl_backend_destroy_buffer(rhi->gl, s->backend_handle);
    s->alive = false;
    s->backend_handle = NULL;
}

rmj_rhi_texture_h rmj_rhi_create_texture(rmj_rhi* rhi, const rmj_rhi_texture_desc* desc) {
    rmj_rhi_texture_h invalid = {0};
    if (!rhi || !desc || desc->width == 0 || desc->height == 0) return invalid;
    for (u32 i = 0; i < RHI_MAX_RESOURCES; ++i) {
        if (!rhi->textures[i].alive) {
            rhi->textures[i].alive = true;
            rhi->textures[i].gen = (u16)(rhi->textures[i].gen + 1U);
            if (rhi->textures[i].gen == 0) rhi->textures[i].gen = 1;
            rhi->textures[i].desc = *desc;
            if (desc->initial_data && desc->format == RMJ_RHI_TEX_RGBA8) {
                size_t sz = (size_t)desc->width * desc->height * 4;
                rhi->textures[i].cpu_pixels = (u8*)rmj_alloc(RMJ_MEM_RENDER, sz);
                if (rhi->textures[i].cpu_pixels) memcpy(rhi->textures[i].cpu_pixels, desc->initial_data, sz);
            }
            return (rmj_rhi_texture_h){pack_handle(i, rhi->textures[i].gen)};
        }
    }
    return invalid;
}

void rmj_rhi_destroy_texture(rmj_rhi* rhi, rmj_rhi_texture_h h) {
    u32 idx = 0; u16 gen = 0;
    if (!rhi || !unpack_handle(h.id, RHI_MAX_RESOURCES, &idx, &gen)) return;
    rhi_tex_slot* s = &rhi->textures[idx];
    if (!s->alive || s->gen != gen) return;
    rmj_free(RMJ_MEM_RENDER, s->cpu_pixels);
    s->cpu_pixels = NULL;
    s->alive = false;
}

rmj_rhi_material_h rmj_rhi_create_material(rmj_rhi* rhi, const rmj_rhi_material_desc* desc) {
    rmj_rhi_material_h invalid = {0};
    if (!rhi || !desc) return invalid;
    for (u32 i = 0; i < RHI_MAX_RESOURCES; ++i) {
        if (!rhi->materials[i].alive) {
            rhi->materials[i].alive = true;
            rhi->materials[i].gen = (u16)(rhi->materials[i].gen + 1U);
            if (rhi->materials[i].gen == 0) rhi->materials[i].gen = 1;
            rhi->materials[i].desc = *desc;
            return (rmj_rhi_material_h){pack_handle(i, rhi->materials[i].gen)};
        }
    }
    return invalid;
}

bool rmj_rhi_update_material(rmj_rhi* rhi, rmj_rhi_material_h h, const rmj_rhi_material_desc* desc) {
    u32 idx = 0; u16 gen = 0;
    if (!rhi || !desc || !unpack_handle(h.id, RHI_MAX_RESOURCES, &idx, &gen)) return false;
    rhi_mat_slot* s = &rhi->materials[idx];
    if (!s->alive || s->gen != gen) return false;
    s->desc = *desc;
    return true;
}

void rmj_rhi_destroy_material(rmj_rhi* rhi, rmj_rhi_material_h h) {
    u32 idx = 0; u16 gen = 0;
    if (!rhi || !unpack_handle(h.id, RHI_MAX_RESOURCES, &idx, &gen)) return;
    rhi_mat_slot* s = &rhi->materials[idx];
    if (!s->alive || s->gen != gen) return;
    s->alive = false;
}

rmj_rhi_pipeline_h rmj_rhi_create_pipeline(rmj_rhi* rhi, const rmj_rhi_pipeline_desc* desc) {
    rmj_rhi_pipeline_h invalid = {0};
    if (!rhi || !desc) return invalid;
    for (u32 i = 0; i < RHI_MAX_RESOURCES; ++i) {
        if (!rhi->pipelines[i].alive) {
            rhi->pipelines[i].alive = true;
            rhi->pipelines[i].gen = (u16)(rhi->pipelines[i].gen + 1U);
            if (rhi->pipelines[i].gen == 0) rhi->pipelines[i].gen = 1;
            rhi->pipelines[i].desc = *desc;
            return (rmj_rhi_pipeline_h){pack_handle(i, rhi->pipelines[i].gen)};
        }
    }
    return invalid;
}

void rmj_rhi_destroy_pipeline(rmj_rhi* rhi, rmj_rhi_pipeline_h h) {
    u32 idx = 0; u16 gen = 0;
    if (!rhi || !unpack_handle(h.id, RHI_MAX_RESOURCES, &idx, &gen)) return;
    if (rhi->pipelines[idx].alive && rhi->pipelines[idx].gen == gen) {
        rhi->pipelines[idx].alive = false;
    }
}

/* ============================================================================
 * RHI v2 Command Recording & Submission
 * ============================================================================ */

bool rmj_rhi_begin_frame(rmj_rhi* rhi, rmj_vec4 clear_color) {
    if (!rhi || rhi->recording) return false;
    rhi->recording = true;
    rhi->clear_color = clear_color;
    rhi->draw_count = 0;
    rhi->frame_view = rmj_mat4_identity();
    rhi->frame_proj = rmj_mat4_identity();
    return true;
}

void rmj_rhi_cmd_set_camera(rmj_rhi* rhi, rmj_mat4 view, rmj_mat4 proj) {
    if (!rhi || !rhi->recording) return;
    rhi->frame_view = view;
    rhi->frame_proj = proj;
}

void rmj_rhi_cmd_draw_indexed(rmj_rhi* rhi, const rmj_rhi_draw_cmd* cmd) {
    if (!rhi || !rhi->recording || !cmd || cmd->index_count == 0) return;

    u32 v_idx = 0, i_idx = 0; u16 v_gen = 0, i_gen = 0;
    if (!unpack_handle(cmd->vbo.id, RHI_MAX_RESOURCES, &v_idx, &v_gen) ||
        !unpack_handle(cmd->ibo.id, RHI_MAX_RESOURCES, &i_idx, &i_gen)) {
        return;
    }
    if (!rhi->buffers[v_idx].alive || rhi->buffers[v_idx].gen != v_gen ||
        !rhi->buffers[i_idx].alive || rhi->buffers[i_idx].gen != i_gen) {
        return;
    }

    if (rhi->draw_count >= rhi->draw_capacity) {
        u32 new_cap = rhi->draw_capacity * 2;
        rmj_vk_draw_item* grown = (rmj_vk_draw_item*)rmj_realloc(RMJ_MEM_RENDER, rhi->draw_items, sizeof(rmj_vk_draw_item) * new_cap);
        if (!grown) return;
        rhi->draw_items = grown;
        rhi->draw_capacity = new_cap;
    }

    rmj_vec4 eff_tint = cmd->tint;
    u32 m_idx = 0; u16 m_gen = 0;
    if (unpack_handle(cmd->material.id, RHI_MAX_RESOURCES, &m_idx, &m_gen) &&
        rhi->materials[m_idx].alive && rhi->materials[m_idx].gen == m_gen) {
        const rmj_rhi_material_desc* md = &rhi->materials[m_idx].desc;
        rmj_vec3 base_c = (rmj_v3_len_sq(md->emission) > 0.1f) ? rmj_v3(1.0f, 0.95f, 0.78f) : md->albedo;
        eff_tint.x *= base_c.x;
        eff_tint.y *= base_c.y;
        eff_tint.z *= base_c.z;
    }

    rhi->draw_items[rhi->draw_count++] = (rmj_vk_draw_item){
        .vbo_backend_handle = rhi->buffers[v_idx].backend_handle,
        .ibo_backend_handle = rhi->buffers[i_idx].backend_handle,
        .index_count = cmd->index_count,
        .first_index = cmd->first_index,
        .vertex_offset = cmd->vertex_offset,
        .model = cmd->model,
        .eff_tint = eff_tint
    };
}

bool rmj_rhi_end_frame(rmj_rhi* rhi) {
    if (!rhi || !rhi->recording) return false;
    rhi->recording = false;

    const u8* pt_buf = rhi->pending_pt_buf;
    rhi->pending_pt_buf = NULL;

    if (rhi->vk) {
        return rmj_vk_backend_execute_cmds(
            rhi->vk, rhi->clear_color, rhi->frame_view, rhi->frame_proj,
            rhi->draw_items, rhi->draw_count, rhi->mode, pt_buf
        );
    }
    if (rhi->gl) {
        return rmj_gl_backend_execute_cmds(
            rhi->gl, rhi->clear_color, rhi->frame_view, rhi->frame_proj,
            rhi->draw_items, rhi->draw_count, rhi->mode, pt_buf
        );
    }
    return false;
}

static void sync_scene_cache(rmj_rhi* rhi, const rmj_render_scene* scene) {
    if (scene->mesh_count != rhi->cached_mesh_count) {
        free_cached_scene_handles(rhi);
        if (scene->mesh_count > 0) {
            rhi->cached_meshes = (cached_mesh_entry*)rmj_calloc(RMJ_MEM_RENDER, scene->mesh_count, sizeof(cached_mesh_entry));
            rhi->cached_mesh_count = scene->mesh_count;
        }
    }

    for (u32 m = 0; m < scene->mesh_count; ++m) {
        const rmj_render_mesh* mesh = &scene->meshes[m];
        cached_mesh_entry* c = &rhi->cached_meshes[m];
        if (!mesh->vertices || !mesh->indices || mesh->vertex_count == 0 || mesh->index_count == 0) continue;

        if (!RMJ_RHI_HANDLE_VALID(c->vbo) || c->vertex_count != mesh->vertex_count || scene->scene_dirty) {
            if (RMJ_RHI_HANDLE_VALID(c->vbo)) rmj_rhi_destroy_buffer(rhi, c->vbo);
            c->vbo = rmj_rhi_create_buffer(rhi, &(rmj_rhi_buffer_desc){
                .size = sizeof(rmj_vertex) * mesh->vertex_count,
                .usage = RMJ_RHI_BUFFER_VERTEX,
                .initial_data = mesh->vertices
            });
            c->vertex_count = mesh->vertex_count;
        }
        if (!RMJ_RHI_HANDLE_VALID(c->ibo) || c->index_count != mesh->index_count || scene->scene_dirty) {
            if (RMJ_RHI_HANDLE_VALID(c->ibo)) rmj_rhi_destroy_buffer(rhi, c->ibo);
            c->ibo = rmj_rhi_create_buffer(rhi, &(rmj_rhi_buffer_desc){
                .size = sizeof(u32) * mesh->index_count,
                .usage = RMJ_RHI_BUFFER_INDEX,
                .initial_data = mesh->indices
            });
            c->index_count = mesh->index_count;
        }
    }

    if (scene->material_count != rhi->cached_mat_count) {
        for (u32 i = 0; i < rhi->cached_mat_count; ++i) {
            rmj_rhi_destroy_material(rhi, rhi->cached_mats[i]);
        }
        rmj_free(RMJ_MEM_RENDER, rhi->cached_mats);
        rhi->cached_mats = scene->material_count
            ? (rmj_rhi_material_h*)rmj_calloc(RMJ_MEM_RENDER, scene->material_count, sizeof(rmj_rhi_material_h))
            : NULL;
        rhi->cached_mat_count = scene->material_count;
    }

    for (u32 i = 0; i < scene->material_count; ++i) {
        rmj_rhi_material_desc md = {
            .albedo = scene->materials[i].albedo,
            .roughness = scene->materials[i].roughness,
            .emission = scene->materials[i].emission,
            .metallic = scene->materials[i].metallic
        };
        if (!RMJ_RHI_HANDLE_VALID(rhi->cached_mats[i])) {
            rhi->cached_mats[i] = rmj_rhi_create_material(rhi, &md);
        } else if (scene->scene_dirty) {
            rmj_rhi_update_material(rhi, rhi->cached_mats[i], &md);
        }
    }
}

bool rmj_rhi_render_frame(rmj_rhi* rhi, const rmj_render_scene* scene) {
    if (!rhi || !scene) return false;

    if (rhi->mode == RMJ_RENDER_RAYTRACE || rhi->mode == RMJ_RENDER_PATHTRACE) {
        if (!rhi->bvh_ready || scene->scene_dirty) {
            rebuild_scene_bvh(rhi, scene);
        }
        if (camera_changed(&rhi->last_cam, &scene->camera)) {
            rmj_pathtracer_reset(&rhi->pt);
            rhi->last_cam = scene->camera;
        }
        bool rt_only = (rhi->mode == RMJ_RENDER_RAYTRACE);
        rmj_pathtracer_render_sample(
            &rhi->pt, &rhi->bvh,
            scene->materials, scene->material_count,
            scene->lights, scene->light_count,
            &scene->camera, rt_only
        );
        rhi->pending_pt_buf = rhi->pt.rgba8_out;
        if (rhi->vk) {
            /* Keep hardware BLAS/TLAS synchronized in Vulkan when RT/PT is active */
            return rmj_vk_backend_render(rhi->vk, scene, rhi->mode, rhi->pending_pt_buf);
        }
        if (!rmj_rhi_begin_frame(rhi, rmj_v4(0.08f, 0.11f, 0.16f, 1.0f))) return false;
        return rmj_rhi_end_frame(rhi);
    }

    sync_scene_cache(rhi, scene);
    if (!rmj_rhi_begin_frame(rhi, rmj_v4(0.08f, 0.11f, 0.16f, 1.0f))) return false;
    rmj_rhi_cmd_set_camera(rhi, scene->view, scene->proj);

    for (u32 i = 0; i < scene->instance_count; ++i) {
        const rmj_render_instance* inst = &scene->instances[i];
        if (inst->mesh_id >= rhi->cached_mesh_count) continue;
        const cached_mesh_entry* cm = &rhi->cached_meshes[inst->mesh_id];
        rmj_rhi_material_h mh = (inst->material_id < rhi->cached_mat_count)
            ? rhi->cached_mats[inst->material_id]
            : (rmj_rhi_material_h){0};

        rmj_rhi_cmd_draw_indexed(rhi, &(rmj_rhi_draw_cmd){
            .pipeline = rhi->default_pipeline,
            .vbo = cm->vbo,
            .ibo = cm->ibo,
            .index_count = cm->index_count,
            .first_index = 0,
            .vertex_offset = 0,
            .model = inst->transform,
            .material = mh,
            .tint = inst->tint
        });
    }
    return rmj_rhi_end_frame(rhi);
}

const u8* rmj_rhi_get_framebuffer_rgba8(const rmj_rhi* rhi, u32* out_w, u32* out_h) {
    if (!rhi) return NULL;
    if (rhi->mode == RMJ_RENDER_RASTER && rhi->pt.rgba8_out) {
        if (rhi->vk) {
            rmj_vk_backend_readback_rgba8(rhi->vk, rhi->pt.rgba8_out, rhi->pt.width, rhi->pt.height);
        } else if (rhi->gl) {
            rmj_gl_backend_readback_rgba8(rhi->gl, rhi->pt.rgba8_out, rhi->pt.width, rhi->pt.height);
        }
    }
    if (out_w) *out_w = rhi->pt.width;
    if (out_h) *out_h = rhi->pt.height;
    return rhi->pt.rgba8_out;
}

bool rmj_rhi_hot_reload_shaders(rmj_rhi* rhi, const char* shader_dir) {
    if (!rhi || !shader_dir) return false;

    char frag_path[512];
    snprintf(frag_path, sizeof(frag_path), "%s/raster.frag", shader_dir);

    bool ok = false;
    if (rhi->vk) {
        u32* words = NULL;
        size_t bytes = 0;
        if (rmj_shader_compile_frag_spv(frag_path, &words, &bytes)) {
            ok = rmj_vk_backend_reload_frag_spv(rhi->vk, words, bytes);
            rmj_free(RMJ_MEM_RENDER, words);
        }
    } else if (rhi->gl) {
        char* src = rmj_shader_read_text_file(frag_path);
        if (src) {
            ok = rmj_gl_backend_reload_frag_glsl(rhi->gl, src);
            rmj_free(RMJ_MEM_RENDER, src);
        }
    }
    return ok;
}
