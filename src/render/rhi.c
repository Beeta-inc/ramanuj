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
    u64 version;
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
    rmj_aabb local_aabb;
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
    bool gpu_bvh_dirty;
    rmj_pathtracer pt;
    rmj_pt_camera last_cam;

    /* RHI v2 Resource Handle Pools */
    rhi_buf_slot* buffers;
    rhi_tex_slot* textures;
    rhi_mat_slot* materials;
    rhi_pip_slot* pipelines;
    u64 tex_version_seq;

    /* RHI v2 Command Recording Buffer */
    bool recording;
    bool has_scene_frame;
    rmj_vec4 clear_color;
    rmj_mat4 frame_view;
    rmj_mat4 frame_proj;
    rmj_vec3 frame_cam_pos;
    f32 frame_fov;
    f32 frame_aspect;
    f32 frame_near;
    f32 frame_far;

    rmj_vk_draw_item* draw_items;
    u32 draw_count;
    u32 draw_capacity;
    rmj_vk_draw_item* shadow_items;
    u32 shadow_count;
    u32 shadow_capacity;
    const rmj_mat4* frame_skin_matrices;
    u32 frame_skin_matrix_count;
    u64 last_skin_hash;

    /* Y2-H1 Systems: HDR, CSM, Frustum+HiZ Culling, Clustered Lighting */
    rmj_tonemap_op tonemap_op;
    f32 exposure;
    u32 shadow_res;
    u32 pt_shadow_res;
    rmj_vec3 sun_dir;
    rmj_vec3 sun_color;
    f32 sun_intensity;
    rmj_vec3 sky_sun_dir;
    f32 fog_density;
    f32 cloud_coverage;
    f32 sky_time_sec;
    bool sky_composite_ready;
    rmj_vec3 sky_cam_fwd;
    rmj_vec3 sky_cam_right;
    rmj_vec3 sky_cam_up;
    f32 sky_tan_half_fov;
    f32 sky_aspect;
    f32 csm_lambda;
    f32 csm_bias;
    bool use_legacy_raster_override;
    rmj_geo_debug_mode geo_debug_mode;

    rmj_hiz_buffer hiz;
    rmj_cull_stats cull_stats;
    rmj_csm_data csm;
    rmj_pt_shadow_data pt_shadows;
    rmj_cluster_ssbo_data* clusters;
    rmj_backend_tex_ref tex_refs[128];
    u32 tex_ref_count;

    /* Persistent scene cache used by high-level rmj_rhi_render_frame */
    cached_mesh_entry* cached_meshes;
    u32 cached_mesh_count;
    rmj_rhi_texture_h* cached_texs;
    u32* cached_tex_ids;
    u32 cached_tex_count;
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
    rmj_vec3 m0 = rmj_v3(m.m[0], m.m[1], m.m[2]);
    rmj_vec3 m1 = rmj_v3(m.m[4], m.m[5], m.m[6]);
    rmj_vec3 m2 = rmj_v3(m.m[8], m.m[9], m.m[10]);
    rmj_vec3 cf0 = rmj_v3_cross(m1, m2);
    rmj_vec3 cf1 = rmj_v3_cross(m2, m0);
    rmj_vec3 cf2 = rmj_v3_cross(m0, m1);
    f32 det_s = rmj_v3_dot(m0, cf0) < 0.0f ? -1.0f : 1.0f;
    rmj_vec3 r = rmj_v3_scale(
        rmj_v3_add(rmj_v3_scale(cf0, n.x),
                   rmj_v3_add(rmj_v3_scale(cf1, n.y), rmj_v3_scale(cf2, n.z))),
        det_s);
    return rmj_v3_norm(r);
}

static u64 hash_skin_palette(const rmj_mat4* mats, u32 count) {
    u64 h = 1469598103934665603ULL ^ (u64)count;
    if (!mats || count == 0U) return h;
    const u8* bytes = (const u8*)mats;
    size_t len = (size_t)count * sizeof(rmj_mat4);
    for (size_t i = 0; i < len; i += 4U) {
        h ^= (u64)bytes[i] | ((u64)bytes[i + 1] << 8) | ((u64)bytes[i + 2] << 16) | ((u64)bytes[i + 3] << 24);
        h *= 1099511628211ULL;
    }
    return h;
}

static void skin_vertex_for_bvh(
    const rmj_vertex* v,
    const rmj_render_scene* scene,
    u32 skin_offset,
    u32 skin_count,
    rmj_vec3* out_pos,
    rmj_vec3* out_nrm
) {
    *out_pos = v->pos;
    *out_nrm = v->normal;
    if (!scene->skin_matrices || scene->skin_matrix_count == 0U || skin_count == 0U) return;
    f32 wsum = v->weights.x + v->weights.y + v->weights.z + v->weights.w;
    if (wsum <= 0.001f) return;
    f32 invw = 1.0f / wsum;
    const f32 w[4] = {
        v->weights.x * invw, v->weights.y * invw,
        v->weights.z * invw, v->weights.w * invw
    };
    rmj_vec3 sp = rmj_v3(0.0f, 0.0f, 0.0f);
    rmj_vec3 sn = rmj_v3(0.0f, 0.0f, 0.0f);
    for (u32 k = 0; k < 4U; ++k) {
        if (w[k] <= 0.0f) continue;
        u32 bi = skin_offset + (u32)v->joints[k];
        if (bi >= scene->skin_matrix_count) bi = scene->skin_matrix_count - 1U;
        const rmj_mat4 m = scene->skin_matrices[bi];
        rmj_vec4 tp = rmj_mat4_mul_v4(m, rmj_v4(v->pos.x, v->pos.y, v->pos.z, 1.0f));
        rmj_vec4 tn = rmj_mat4_mul_v4(m, rmj_v4(v->normal.x, v->normal.y, v->normal.z, 0.0f));
        sp = rmj_v3_add(sp, rmj_v3_scale(rmj_v3(tp.x, tp.y, tp.z), w[k]));
        sn = rmj_v3_add(sn, rmj_v3_scale(rmj_v3(tn.x, tn.y, tn.z), w[k]));
    }
    *out_pos = sp;
    if (rmj_v3_len_sq(sn) > 1e-8f) *out_nrm = rmj_v3_norm(sn);
}

static void rebuild_scene_bvh(rmj_rhi* rhi, const rmj_render_scene* scene, bool reset_pt) {
    rmj_bvh_destroy(&rhi->bvh);
    rhi->bvh_ready = false;
    rhi->gpu_bvh_dirty = true;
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

            rmj_vec3 p0, p1, p2, n0, n1, n2;
            skin_vertex_for_bvh(&mesh->vertices[i0], scene, inst->skin_offset, inst->skin_count, &p0, &n0);
            skin_vertex_for_bvh(&mesh->vertices[i1], scene, inst->skin_offset, inst->skin_count, &p1, &n1);
            skin_vertex_for_bvh(&mesh->vertices[i2], scene, inst->skin_offset, inst->skin_count, &p2, &n2);

            rmj_rt_triangle rt;
            rt.v0 = transform_point(inst->transform, p0);
            rt.v1 = transform_point(inst->transform, p1);
            rt.v2 = transform_point(inst->transform, p2);
            rt.n0 = transform_normal(inst->transform, n0);
            rt.n1 = transform_normal(inst->transform, n1);
            rt.n2 = transform_normal(inst->transform, n2);
            rt.uv0 = mesh->vertices[i0].uv;
            rt.uv1 = mesh->vertices[i1].uv;
            rt.uv2 = mesh->vertices[i2].uv;
            rt.material_id = inst->material_id;
            tris[cursor++] = rt;
        }
    }

    rhi->bvh_ready = rmj_bvh_build(&rhi->bvh, tris, cursor);
    rhi->last_skin_hash = hash_skin_palette(scene->skin_matrices, scene->skin_matrix_count);
    rmj_free(RMJ_MEM_RENDER, tris);
    if (reset_pt) rmj_pathtracer_reset(&rhi->pt);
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
    rhi->tonemap_op = desc->tonemap;
    rhi->exposure = desc->exposure > 0.0f ? desc->exposure : 1.0f;
    rhi->shadow_res = desc->shadow_res ? desc->shadow_res : RMJ_CSM_DEFAULT_RES;
    rhi->pt_shadow_res = RMJ_CLAMP(rhi->shadow_res / 2U, 64U, RMJ_PT_SHADOW_DEFAULT_RES);
    rhi->sun_dir = rmj_v3_norm(rmj_v3(0.45f, 0.75f, 0.50f));
    rhi->sun_color = rmj_v3(1.0f, 0.96f, 0.90f);
    rhi->sun_intensity = 2.8f;
    rhi->sky_sun_dir = rhi->sun_dir;
    rhi->fog_density = 0.18f;
    rhi->cloud_coverage = 0.35f;
    rhi->sky_time_sec = 0.0f;
    rhi->csm_lambda = 0.65f;
    rhi->csm_bias = 0.0025f;
    rhi->frame_near = 0.1f;
    rhi->frame_far = 1200.0f;
    rhi->frame_fov = 60.0f * (RMJ_PI / 180.0f);
    rhi->frame_aspect = (f32)rhi->width / (f32)RMJ_MAX(1U, rhi->height);

    rhi->buffers   = (rhi_buf_slot*)rmj_calloc(RMJ_MEM_RENDER, RHI_MAX_RESOURCES, sizeof(rhi_buf_slot));
    rhi->textures  = (rhi_tex_slot*)rmj_calloc(RMJ_MEM_RENDER, RHI_MAX_RESOURCES, sizeof(rhi_tex_slot));
    rhi->materials = (rhi_mat_slot*)rmj_calloc(RMJ_MEM_RENDER, RHI_MAX_RESOURCES, sizeof(rhi_mat_slot));
    rhi->pipelines = (rhi_pip_slot*)rmj_calloc(RMJ_MEM_RENDER, RHI_MAX_RESOURCES, sizeof(rhi_pip_slot));
    rhi->draw_capacity = 256;
    rhi->draw_items = (rmj_vk_draw_item*)rmj_calloc(RMJ_MEM_RENDER, rhi->draw_capacity, sizeof(rmj_vk_draw_item));
    rhi->shadow_capacity = 256;
    rhi->shadow_items = (rmj_vk_draw_item*)rmj_calloc(RMJ_MEM_RENDER, rhi->shadow_capacity, sizeof(rmj_vk_draw_item));
    rhi->clusters = (rmj_cluster_ssbo_data*)rmj_calloc(RMJ_MEM_RENDER, 1, sizeof(rmj_cluster_ssbo_data));

    if (!rhi->buffers || !rhi->textures || !rhi->materials || !rhi->pipelines ||
        !rhi->draw_items || !rhi->shadow_items || !rhi->clusters ||
        !rmj_hiz_init(&rhi->hiz, 128, 64) ||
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
    if (rhi->cached_texs) {
        for (u32 i = 0; i < rhi->cached_tex_count; ++i) {
            rmj_rhi_destroy_texture(rhi, rhi->cached_texs[i]);
        }
        rmj_free(RMJ_MEM_RENDER, rhi->cached_texs);
        rhi->cached_texs = NULL;
    }
    rmj_free(RMJ_MEM_RENDER, rhi->cached_tex_ids);
    rhi->cached_tex_ids = NULL;
    rhi->cached_tex_count = 0;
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
    rmj_free(RMJ_MEM_RENDER, rhi->shadow_items);
    rmj_free(RMJ_MEM_RENDER, rhi->clusters);
    rmj_hiz_destroy(&rhi->hiz);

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
    rhi->frame_aspect = (f32)width / (f32)RMJ_MAX(1U, height);
    rmj_pathtracer_resize(&rhi->pt, width, height);
    if (rhi->vk) rmj_vk_backend_resize(rhi->vk, width, height);
    if (rhi->gl) rmj_gl_backend_resize(rhi->gl, width, height);
}

void rmj_rhi_set_tonemap(rmj_rhi* rhi, rmj_tonemap_op op, f32 exposure) {
    if (!rhi) return;
    rhi->tonemap_op = op;
    if (exposure > 0.0f) rhi->exposure = exposure;
}

void rmj_rhi_set_sun(rmj_rhi* rhi, rmj_vec3 dir_to_sun, rmj_vec3 color, f32 intensity) {
    if (!rhi) return;
    if (rmj_v3_len_sq(dir_to_sun) > 1e-6f) rhi->sun_dir = rmj_v3_norm(dir_to_sun);
    rhi->sun_color = color;
    rhi->sun_intensity = RMJ_MAX(0.0f, intensity);
    rmj_pathtracer_set_sun(&rhi->pt, rhi->sun_dir, rhi->sun_color, rhi->sun_intensity);
}

rmj_cull_stats rmj_rhi_get_cull_stats(const rmj_rhi* rhi) {
    if (!rhi) return (rmj_cull_stats){0};
    return rhi->cull_stats;
}

rmj_hdr_stats rmj_rhi_get_hdr_stats(const rmj_rhi* rhi) {
    if (!rhi) return (rmj_hdr_stats){0};
    if (rhi->vk) return rmj_vk_backend_get_hdr_stats(rhi->vk);
    if (rhi->gl) return rmj_gl_backend_get_hdr_stats(rhi->gl);
    return (rmj_hdr_stats){0};
}

const rmj_csm_data* rmj_rhi_get_csm(const rmj_rhi* rhi) {
    return rhi ? &rhi->csm : NULL;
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
            rhi->textures[i].version = ++rhi->tex_version_seq;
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
    rhi->has_scene_frame = false;
    rhi->sky_composite_ready = false;
    rhi->clear_color = clear_color;
    rhi->draw_count = 0;
    rhi->shadow_count = 0;
    rhi->tex_ref_count = 0;
    rhi->frame_skin_matrices = NULL;
    rhi->frame_skin_matrix_count = 0U;
    rhi->frame_view = rmj_mat4_identity();
    rhi->frame_proj = rmj_mat4_identity();
    return true;
}

void rmj_rhi_cmd_set_camera(rmj_rhi* rhi, rmj_mat4 view, rmj_mat4 proj) {
    if (!rhi || !rhi->recording) return;
    rhi->frame_view = view;
    rhi->frame_proj = proj;
}

static u32 register_tex_ref(rmj_rhi* rhi, rmj_rhi_texture_h th) {
    u32 idx = 0; u16 gen = 0;
    if (!unpack_handle(th.id, RHI_MAX_RESOURCES, &idx, &gen)) return 0;
    const rhi_tex_slot* ts = &rhi->textures[idx];
    if (!ts->alive || ts->gen != gen || !ts->cpu_pixels) return 0;

    for (u32 i = 0; i < rhi->tex_ref_count; ++i) {
        if (rhi->tex_refs[i].id == th.id) return th.id;
    }
    if (rhi->tex_ref_count < RMJ_ARRAY_COUNT(rhi->tex_refs)) {
        rhi->tex_refs[rhi->tex_ref_count++] = (rmj_backend_tex_ref){
            .id = th.id,
            .width = ts->desc.width,
            .height = ts->desc.height,
            .rgba8 = ts->cpu_pixels,
            .version = ts->version
        };
        return th.id;
    }
    return 0;
}

static bool build_vk_draw_item(rmj_rhi* rhi, const rmj_rhi_draw_cmd* cmd, rmj_vk_draw_item* out) {
    if (!cmd || cmd->index_count == 0) return false;

    u32 v_idx = 0, i_idx = 0; u16 v_gen = 0, i_gen = 0;
    if (!unpack_handle(cmd->vbo.id, RHI_MAX_RESOURCES, &v_idx, &v_gen) ||
        !unpack_handle(cmd->ibo.id, RHI_MAX_RESOURCES, &i_idx, &i_gen)) {
        return false;
    }
    if (!rhi->buffers[v_idx].alive || rhi->buffers[v_idx].gen != v_gen ||
        !rhi->buffers[i_idx].alive || rhi->buffers[i_idx].gen != i_gen) {
        return false;
    }

    rmj_vec4 eff_tint = cmd->tint;
    f32 roughness = 0.5f;
    f32 metallic = 0.0f;
    f32 ao = 1.0f;
    rmj_vec3 emission = rmj_v3(0.0f, 0.0f, 0.0f);
    rmj_vec2 uv_scale = (rmj_vec2){1.0f, 1.0f};
    u32 tex_a = 0, tex_n = 0, tex_mr = 0, tex_ao = 0, tex_em = 0;

    u32 m_idx = 0; u16 m_gen = 0;
    if (unpack_handle(cmd->material.id, RHI_MAX_RESOURCES, &m_idx, &m_gen) &&
        rhi->materials[m_idx].alive && rhi->materials[m_idx].gen == m_gen) {
        const rmj_rhi_material_desc* md = &rhi->materials[m_idx].desc;
        eff_tint.x *= md->albedo.x;
        eff_tint.y *= md->albedo.y;
        eff_tint.z *= md->albedo.z;
        roughness = RMJ_CLAMP(md->roughness, 0.0f, 1.0f);
        metallic = md->metallic;
        ao = md->ao > 0.0f ? md->ao : 1.0f;
        emission = md->emission;
        uv_scale.x = md->uv_scale.x > 0.0f ? md->uv_scale.x : 1.0f;
        uv_scale.y = md->uv_scale.y > 0.0f ? md->uv_scale.y : 1.0f;
        tex_a  = register_tex_ref(rhi, md->albedo_tex);
        tex_n  = register_tex_ref(rhi, md->normal_tex);
        tex_mr = register_tex_ref(rhi, md->metallic_roughness_tex);
        tex_ao = register_tex_ref(rhi, md->ao_tex);
        tex_em = register_tex_ref(rhi, md->emissive_tex);
    }

    *out = (rmj_vk_draw_item){
        .vbo_backend_handle = rhi->buffers[v_idx].backend_handle,
        .ibo_backend_handle = rhi->buffers[i_idx].backend_handle,
        .index_count = cmd->index_count,
        .first_index = cmd->first_index,
        .vertex_offset = cmd->vertex_offset,
        .model = cmd->model,
        .eff_tint = eff_tint,
        .roughness = roughness,
        .metallic = metallic,
        .ao = ao,
        .emission = emission,
        .uv_scale = uv_scale,
        .tex_albedo_id = tex_a,
        .tex_normal_id = tex_n,
        .tex_mr_id = tex_mr,
        .tex_ao_id = tex_ao,
        .tex_emissive_id = tex_em,
        .skin_offset = cmd->skin_offset,
        .skin_count = cmd->skin_count
    };
    return true;
}

static void push_shadow_item(rmj_rhi* rhi, const rmj_vk_draw_item* item) {
    if (rhi->shadow_count >= rhi->shadow_capacity) {
        u32 new_cap = rhi->shadow_capacity * 2U;
        rmj_vk_draw_item* grown = (rmj_vk_draw_item*)rmj_realloc(
            RMJ_MEM_RENDER, rhi->shadow_items, sizeof(rmj_vk_draw_item) * new_cap
        );
        if (!grown) return;
        rhi->shadow_items = grown;
        rhi->shadow_capacity = new_cap;
    }
    rhi->shadow_items[rhi->shadow_count++] = *item;
}

void rmj_rhi_cmd_draw_indexed(rmj_rhi* rhi, const rmj_rhi_draw_cmd* cmd) {
    if (!rhi || !rhi->recording || !cmd || cmd->index_count == 0) return;

    rmj_vk_draw_item item;
    if (!build_vk_draw_item(rhi, cmd, &item)) return;

    if (rhi->draw_count >= rhi->draw_capacity) {
        u32 new_cap = rhi->draw_capacity * 2;
        rmj_vk_draw_item* grown = (rmj_vk_draw_item*)rmj_realloc(RMJ_MEM_RENDER, rhi->draw_items, sizeof(rmj_vk_draw_item) * new_cap);
        if (!grown) return;
        rhi->draw_items = grown;
        rhi->draw_capacity = new_cap;
    }
    rhi->draw_items[rhi->draw_count++] = item;
}

bool rmj_rhi_end_frame(rmj_rhi* rhi) {
    if (!rhi || !rhi->recording) return false;
    rhi->recording = false;

    const u8* pt_buf = rhi->pending_pt_buf;
    rhi->pending_pt_buf = NULL;

    if (!rhi->has_scene_frame) {
        rmj_mat4 inv_v = rmj_mat4_inverse(rhi->frame_view);
        rhi->frame_cam_pos = rmj_v3(inv_v.m[12], inv_v.m[13], inv_v.m[14]);
        rmj_csm_compute(
            &rhi->csm, rhi->frame_view, rhi->frame_fov, rhi->frame_aspect,
            rhi->frame_near, rhi->frame_far, rhi->sun_dir, rhi->sun_color,
            rhi->sun_intensity, rhi->csm_lambda > 0.01f ? rhi->csm_lambda : 0.65f, rhi->shadow_res
        );
        if (rhi->csm_bias > 0.0f) rhi->csm.depth_bias = rhi->csm_bias;
        if (rhi->clusters) {
            rmj_cluster_assign_lights(
                rhi->clusters, rhi->frame_view, rhi->frame_fov, rhi->frame_aspect,
                rhi->frame_near, rhi->frame_far, NULL, 0
            );
        }
        rmj_pt_shadow_compute(
            &rhi->pt_shadows, rhi->clusters, NULL, 0,
            rhi->frame_cam_pos, rhi->pt_shadow_res
        );
        rhi->shadow_count = 0;
        for (u32 i = 0; i < rhi->draw_count; ++i) {
            push_shadow_item(rhi, &rhi->draw_items[i]);
        }
    }

    rmj_backend_frame_params fp;
    memset(&fp, 0, sizeof(fp));
    fp.clear_color = rhi->clear_color;
    fp.view = rhi->frame_view;
    fp.proj = rhi->frame_proj;
    fp.cam_pos = rhi->frame_cam_pos;
    fp.near_z = rhi->frame_near;
    fp.far_z = rhi->frame_far;
    fp.visible_items = rhi->draw_items;
    fp.visible_count = rhi->draw_count;
    fp.shadow_items = rhi->shadow_items;
    fp.shadow_count = rhi->shadow_count;
    fp.csm = &rhi->csm;
    fp.pt_shadows = &rhi->pt_shadows;
    fp.clusters = rhi->clusters;
    fp.textures = rhi->tex_refs;
    fp.texture_count = rhi->tex_ref_count;
    fp.skin_matrices = rhi->frame_skin_matrices;
    fp.skin_matrix_count = rhi->frame_skin_matrix_count;
    fp.tonemap_op = rhi->tonemap_op;
    fp.exposure = rhi->exposure;
    fp.mode = rhi->mode;
    fp.pt_rgba8_if_fallback = pt_buf;
    fp.use_legacy_raster_override = rhi->use_legacy_raster_override;
    fp.sky_enabled = rhi->sky_composite_ready && (rhi->mode == RMJ_RENDER_RASTER);
    fp.sky_cam_fwd = rhi->sky_cam_fwd;
    fp.sky_cam_right = rhi->sky_cam_right;
    fp.sky_cam_up = rhi->sky_cam_up;
    fp.sky_tan_half_fov = rhi->sky_tan_half_fov;
    fp.sky_aspect = rhi->sky_aspect;
    fp.sky_sun_dir = rmj_v3_len_sq(rhi->sky_sun_dir) > 1e-6f ? rhi->sky_sun_dir : rhi->sun_dir;
    fp.sky_sun_color = rhi->sun_color;
    fp.sky_sun_intensity = rhi->sun_intensity;
    fp.fog_density = rhi->fog_density;
    fp.cloud_coverage = rhi->cloud_coverage;
    fp.sky_time_sec = rhi->sky_time_sec;
    fp.geo_debug_mode = rhi->geo_debug_mode;

    if (rhi->vk) return rmj_vk_backend_execute_frame(rhi->vk, &fp);
    if (rhi->gl) return rmj_gl_backend_execute_frame(rhi->gl, &fp);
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

            rmj_aabb box = rmj_aabb_empty();
            for (u32 v = 0; v < mesh->vertex_count; ++v) {
                box = rmj_aabb_expand_pt(box, mesh->vertices[v].pos);
            }
            c->local_aabb = box;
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

    if (scene->texture_count != rhi->cached_tex_count) {
        if (rhi->cached_texs) {
            for (u32 i = 0; i < rhi->cached_tex_count; ++i) {
                rmj_rhi_destroy_texture(rhi, rhi->cached_texs[i]);
            }
            rmj_free(RMJ_MEM_RENDER, rhi->cached_texs);
        }
        rmj_free(RMJ_MEM_RENDER, rhi->cached_tex_ids);
        rhi->cached_texs = scene->texture_count
            ? (rmj_rhi_texture_h*)rmj_calloc(RMJ_MEM_RENDER, scene->texture_count, sizeof(rmj_rhi_texture_h))
            : NULL;
        rhi->cached_tex_ids = scene->texture_count
            ? (u32*)rmj_calloc(RMJ_MEM_RENDER, scene->texture_count, sizeof(u32))
            : NULL;
        rhi->cached_tex_count = scene->texture_count;
    }

    for (u32 i = 0; i < scene->texture_count; ++i) {
        const rmj_texture_asset* ta = &scene->textures[i];
        if (!ta->rgba8 || ta->width == 0 || ta->height == 0 || ta->id == 0) continue;
        if (!RMJ_RHI_HANDLE_VALID(rhi->cached_texs[i]) || rhi->cached_tex_ids[i] != ta->id) {
            if (RMJ_RHI_HANDLE_VALID(rhi->cached_texs[i])) {
                rmj_rhi_destroy_texture(rhi, rhi->cached_texs[i]);
            }
            rhi->cached_texs[i] = rmj_rhi_create_texture(rhi, &(rmj_rhi_texture_desc){
                .width = ta->width, .height = ta->height,
                .format = RMJ_RHI_TEX_RGBA8, .initial_data = ta->rgba8
            });
            rhi->cached_tex_ids[i] = ta->id;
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
        const rmj_material* sm = &scene->materials[i];
        u32 req_ids[5] = {
            sm->albedo_tex_id, sm->normal_tex_id, sm->mr_tex_id,
            sm->ao_tex_id, sm->emissive_tex_id
        };
        rmj_rhi_texture_h resolved[5] = {{0}, {0}, {0}, {0}, {0}};
        for (u32 s = 0; s < 5U; ++s) {
            if (req_ids[s] == 0) continue;
            for (u32 t = 0; t < rhi->cached_tex_count; ++t) {
                if (rhi->cached_tex_ids[t] == req_ids[s]) {
                    resolved[s] = rhi->cached_texs[t];
                    break;
                }
            }
        }
        rmj_rhi_material_desc md = {
            .albedo = sm->albedo,
            .roughness = sm->roughness,
            .emission = sm->emission,
            .metallic = sm->metallic,
            .ao = 1.0f,
            .uv_scale = sm->uv_scale,
            .albedo_tex = resolved[0],
            .normal_tex = resolved[1],
            .metallic_roughness_tex = resolved[2],
            .ao_tex = resolved[3],
            .emissive_tex = resolved[4]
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
        u64 cur_skin_hash = hash_skin_palette(scene->skin_matrices, scene->skin_matrix_count);
        bool topo_dirty = (!rhi->bvh_ready || scene->scene_dirty);
        if (topo_dirty || cur_skin_hash != rhi->last_skin_hash) {
            rebuild_scene_bvh(rhi, scene, topo_dirty);
        }
        if (camera_changed(&rhi->last_cam, &scene->camera)) {
            rmj_pathtracer_reset(&rhi->pt);
            rhi->last_cam = scene->camera;
        }
        bool rt_only = (rhi->mode == RMJ_RENDER_RAYTRACE);
        bool dispatched_gpu = false;
        if (rmj_rhi_supports_gpu_compute(rhi) && rhi->pt.rgba8_out) {
            rmj_gpu_pt_dispatch_desc ptd = {
                .bvh = &rhi->bvh,
                .materials = scene->materials,
                .material_count = scene->material_count,
                .lights = scene->lights,
                .light_count = scene->light_count,
                .camera = scene->camera,
                .sun_dir = rhi->sun_dir,
                .sun_color = rhi->sun_color,
                .sun_intensity = rhi->sun_intensity,
                .sky_sun_dir = rhi->sky_sun_dir,
                .fog_density = rhi->fog_density,
                .cloud_coverage = rhi->cloud_coverage,
                .time_sec = rhi->sky_time_sec,
                .width = rhi->pt.width,
                .height = rhi->pt.height,
                .sample_count = rhi->pt.sample_count + 1U,
                .max_bounces = rhi->pt.max_bounces,
                .rt_direct_only = rt_only,
                .bvh_dirty = rhi->gpu_bvh_dirty
            };
            if (rmj_rhi_dispatch_pathtrace(rhi, &ptd, rhi->pt.rgba8_out)) {
                rhi->pt.sample_count++;
                rhi->gpu_bvh_dirty = false;
                dispatched_gpu = true;
            }
        }
        if (!dispatched_gpu) {
            rmj_pathtracer_set_textures(&rhi->pt, scene->textures, scene->texture_count);
            rmj_pathtracer_render_sample(
                &rhi->pt, &rhi->bvh,
                scene->materials, scene->material_count,
                scene->lights, scene->light_count,
                &scene->camera, rt_only
            );
        }
        rhi->pending_pt_buf = rhi->pt.rgba8_out;
        if (rhi->vk) {
            /* Keep hardware BLAS/TLAS synchronized in Vulkan when RT/PT is active */
            return rmj_vk_backend_render(rhi->vk, scene, rhi->mode, rhi->pending_pt_buf);
        }
        if (!rmj_rhi_begin_frame(rhi, rmj_v4(0.08f, 0.11f, 0.16f, 1.0f))) return false;
        return rmj_rhi_end_frame(rhi);
    }

    if (scene->scene_dirty) {
        rhi->bvh_ready = false;
        rmj_pathtracer_reset(&rhi->pt);
        if (rhi->vk) rmj_vk_backend_invalidate_as(rhi->vk);
    }

    sync_scene_cache(rhi, scene);
    if (!rmj_rhi_begin_frame(rhi, rmj_v4(0.0f, 0.0f, 0.0f, 0.0f))) return false;
    rhi->has_scene_frame = true;
    rhi->frame_skin_matrices = scene->skin_matrices;
    rhi->frame_skin_matrix_count = scene->skin_matrix_count;
    rhi->frame_cam_pos = scene->camera.pos;
    rhi->frame_fov = scene->camera.fov_y_rad > 0.05f ? scene->camera.fov_y_rad : (60.0f * (RMJ_PI / 180.0f));
    rhi->frame_aspect = scene->camera.aspect > 0.05f ? scene->camera.aspect : ((f32)rhi->width / (f32)RMJ_MAX(1U, rhi->height));
    rhi->frame_near = 0.1f;
    rhi->frame_far = 1200.0f;
    rhi->sky_composite_ready = !rhi->use_legacy_raster_override;
    rhi->sky_cam_fwd = rmj_v3_len_sq(scene->camera.forward) > 1e-6f ? rmj_v3_norm(scene->camera.forward) : rmj_v3(0.0f, 0.0f, -1.0f);
    rhi->sky_cam_right = rmj_v3_len_sq(scene->camera.right) > 1e-6f ? rmj_v3_norm(scene->camera.right) : rmj_v3(1.0f, 0.0f, 0.0f);
    rhi->sky_cam_up = rmj_v3_len_sq(scene->camera.up) > 1e-6f ? rmj_v3_norm(scene->camera.up) : rmj_v3(0.0f, 1.0f, 0.0f);
    rhi->sky_tan_half_fov = tanf(rhi->frame_fov * 0.5f);
    rhi->sky_aspect = rhi->frame_aspect;
    rmj_rhi_cmd_set_camera(rhi, scene->view, scene->proj);

    /* Compute CSM cascades and clustered forward light grid */
    rmj_csm_compute(
        &rhi->csm, scene->view, rhi->frame_fov, rhi->frame_aspect,
        rhi->frame_near, rhi->frame_far, rhi->sun_dir, rhi->sun_color,
        rhi->sun_intensity, rhi->csm_lambda > 0.01f ? rhi->csm_lambda : 0.65f, rhi->shadow_res
    );
    if (rhi->csm_bias > 0.0f) rhi->csm.depth_bias = rhi->csm_bias;
    if (rhi->clusters) {
        rmj_cluster_assign_lights(
            rhi->clusters, scene->view, rhi->frame_fov, rhi->frame_aspect,
            rhi->frame_near, rhi->frame_far, scene->lights, scene->light_count
        );
    }
    rmj_pt_shadow_compute(
        &rhi->pt_shadows, rhi->clusters, scene->lights, scene->light_count,
        scene->camera.pos, rhi->pt_shadow_res
    );

    /* Two-stage Frustum + Conservative Hi-Z Occlusion Culling */
    rmj_mat4 vp = rmj_mat4_mul(scene->proj, scene->view);
    rmj_frustum frustum = rmj_frustum_extract(vp);
    rmj_hiz_clear(&rhi->hiz);

    u32 occluder_count = 0;
    for (u32 i = 0; i < scene->instance_count && occluder_count < 16U; ++i) {
        const rmj_render_instance* inst = &scene->instances[i];
        if (inst->mesh_id >= rhi->cached_mesh_count) continue;
        rmj_aabb wa = rmj_aabb_transform(rhi->cached_meshes[inst->mesh_id].local_aabb, inst->transform);
        rmj_vec3 ext = rmj_v3_sub(wa.max, wa.min);
        /* Select tall solid blocks/walls as Hi-Z occluders (skip thin floor planes) */
        if (ext.y >= 1.8f && (ext.x >= 1.5f || ext.z >= 1.5f)) {
            rmj_vec3 mid = rmj_aabb_center(wa);
            rmj_mat4 box_m = rmj_mat4_mul(rmj_mat4_translate(mid), rmj_mat4_scale(ext));
            rmj_hiz_rasterize_occluder(&rhi->hiz, rmj_mat4_mul(vp, box_m));
            occluder_count++;
        }
    }
    rmj_hiz_build_mips(&rhi->hiz);

    memset(&rhi->cull_stats, 0, sizeof(rhi->cull_stats));
    rhi->cull_stats.total_instances = scene->instance_count;

    for (u32 i = 0; i < scene->instance_count; ++i) {
        const rmj_render_instance* inst = &scene->instances[i];
        if (inst->mesh_id >= rhi->cached_mesh_count) continue;
        const cached_mesh_entry* cm = &rhi->cached_meshes[inst->mesh_id];
        rmj_rhi_material_h mh = (inst->material_id < rhi->cached_mat_count)
            ? rhi->cached_mats[inst->material_id]
            : (rmj_rhi_material_h){0};

        rmj_rhi_draw_cmd cmd = {
            .pipeline = rhi->default_pipeline,
            .vbo = cm->vbo,
            .ibo = cm->ibo,
            .index_count = cm->index_count,
            .first_index = 0,
            .vertex_offset = 0,
            .model = inst->transform,
            .material = mh,
            .tint = inst->tint,
            .skin_offset = inst->skin_offset,
            .skin_count = inst->skin_count
        };

        /* Off-screen shadow casters still cast shadows into view */
        rmj_vk_draw_item vk_item;
        if (build_vk_draw_item(rhi, &cmd, &vk_item)) {
            push_shadow_item(rhi, &vk_item);
        }

        rmj_aabb wa = rmj_aabb_transform(cm->local_aabb, inst->transform);
        if (inst->skin_count > 0U) {
            wa.min = rmj_v3_sub(wa.min, rmj_v3(0.5f, 0.5f, 0.5f));
            wa.max = rmj_v3_add(wa.max, rmj_v3(0.5f, 0.5f, 0.5f));
        }
        if (!rmj_frustum_test_aabb(&frustum, wa)) {
            rhi->cull_stats.frustum_culled++;
            continue;
        }
        if (occluder_count > 0 && !rmj_hiz_is_visible(&rhi->hiz, vp, wa)) {
            rhi->cull_stats.occlusion_culled++;
            continue;
        }

        rmj_rhi_cmd_draw_indexed(rhi, &cmd);
        rhi->cull_stats.visible_instances++;
    }
    return rmj_rhi_end_frame(rhi);
}

static f32 sky_hash21(f32 x, f32 z) {
    f32 h = sinf(x * 127.1f + z * 311.7f) * 43758.5453f;
    return h - floorf(h);
}

static f32 sky_vnoise(f32 x, f32 z) {
    f32 ix = floorf(x), iz = floorf(z);
    f32 fx = x - ix, fz = z - iz;
    f32 ux = fx * fx * (3.0f - 2.0f * fx);
    f32 uz = fz * fz * (3.0f - 2.0f * fz);
    f32 a = sky_hash21(ix, iz);
    f32 b = sky_hash21(ix + 1.0f, iz);
    f32 c = sky_hash21(ix, iz + 1.0f);
    f32 d = sky_hash21(ix + 1.0f, iz + 1.0f);
    return a + (b - a) * ux + (c - a) * uz + (a - b - c + d) * ux * uz;
}

static f32 sky_fbm(f32 x, f32 z) {
    f32 v = 0.0f;
    f32 amp = 0.5f;
    for (int i = 0; i < 3; ++i) {
        v += amp * sky_vnoise(x, z);
        x = x * 2.03f + 13.1f;
        z = z * 2.07f - 7.7f;
        amp *= 0.5f;
    }
    return v;
}

rmj_vec3 rmj_rhi_eval_atmosphere(
    rmj_vec3 ray_dir,
    rmj_vec3 sun_dir,
    rmj_vec3 sun_color,
    f32 sun_intensity,
    f32 fog_density,
    f32 cloud_coverage,
    f32 time_sec
) {
    rmj_vec3 d = rmj_v3_len_sq(ray_dir) > 1e-6f ? rmj_v3_norm(ray_dir) : rmj_v3(0.0f, 1.0f, 0.0f);
    rmj_vec3 sd = rmj_v3_len_sq(sun_dir) > 1e-6f ? rmj_v3_norm(sun_dir) : rmj_v3(0.45f, 0.72f, 0.52f);

    f32 sun_y = sd.y;
    f32 day = RMJ_CLAMP((sun_y + 0.08f) / 0.42f, 0.0f, 1.0f);
    f32 sunset = RMJ_CLAMP(1.0f - fabsf(sun_y - 0.06f) * 3.8f, 0.0f, 1.0f) *
                 RMJ_CLAMP((sun_y + 0.18f) * 5.0f, 0.0f, 1.0f);

    rmj_vec3 day_zen   = rmj_v3(0.11f, 0.30f, 0.72f);
    rmj_vec3 day_hor   = rmj_v3(0.56f, 0.75f, 0.94f);
    rmj_vec3 dusk_zen  = rmj_v3(0.06f, 0.09f, 0.24f);
    rmj_vec3 dusk_hor  = rmj_v3(0.96f, 0.46f, 0.18f);
    rmj_vec3 night_zen = rmj_v3(0.008f, 0.015f, 0.045f);
    rmj_vec3 night_hor = rmj_v3(0.025f, 0.038f, 0.085f);

    rmj_vec3 zenith = rmj_v3_lerp(night_zen, day_zen, day);
    zenith = rmj_v3_lerp(zenith, dusk_zen, sunset * 0.65f);
    rmj_vec3 horizon = rmj_v3_lerp(night_hor, day_hor, day);
    horizon = rmj_v3_lerp(horizon, dusk_hor, sunset * 0.85f);

    f32 up_t = RMJ_CLAMP(d.y, 0.0f, 1.0f);
    f32 grad = powf(up_t, 0.52f);
    rmj_vec3 col = rmj_v3_lerp(horizon, zenith, grad);

    if (d.y < 0.0f) {
        rmj_vec3 ground_haze = rmj_v3_scale(horizon, 0.62f);
        col = rmj_v3_lerp(horizon, ground_haze, RMJ_CLAMP(-d.y * 3.5f, 0.0f, 1.0f));
    }

    /* Atmospheric fog / horizon mist boost */
    f32 haze = RMJ_CLAMP(fog_density, 0.0f, 1.0f);
    if (haze > 0.005f) {
        f32 mist = expf(-RMJ_MAX(d.y, 0.0f) * (6.0f - haze * 3.5f));
        rmj_vec3 mist_col = rmj_v3_lerp(horizon, sun_color, 0.18f * day);
        col = rmj_v3_lerp(col, mist_col, RMJ_CLAMP(mist * haze * 0.9f, 0.0f, 0.92f));
    }

    /* Mie solar corona + sharp glowing Solar Disc when above horizon */
    f32 sun_cos = RMJ_MAX(0.0f, rmj_v3_dot(d, sd));
    f32 vis_sun = RMJ_CLAMP((sun_y + 0.06f) * 10.0f, 0.0f, 1.0f);
    if (vis_sun > 0.001f && sun_intensity > 0.01f) {
        f32 mie_broad = powf(sun_cos, 10.0f) * (0.28f + 0.55f * sunset);
        f32 mie_tight = powf(sun_cos, 96.0f) * 1.15f;
        rmj_vec3 aureole_col = rmj_v3_lerp(sun_color, rmj_v3(1.0f, 0.52f, 0.20f), sunset * 0.7f);
        col = rmj_v3_add(col, rmj_v3_scale(aureole_col, (mie_broad + mie_tight) * vis_sun * RMJ_CLAMP(sun_intensity * 0.45f, 0.2f, 2.0f)));

        if (sun_cos > 0.9982f) {
            f32 disc_t = RMJ_CLAMP((sun_cos - 0.9982f) / (0.9994f - 0.9982f), 0.0f, 1.0f);
            disc_t = disc_t * disc_t * (3.0f - 2.0f * disc_t);
            rmj_vec3 disc_rad = rmj_v3_scale(sun_color, (4.5f + sun_intensity * 3.5f) * disc_t * vis_sun);
            col = rmj_v3_add(col, disc_rad);
        }
    }

    /* Procedural high-altitude cumulus clouds */
    f32 ccov = RMJ_CLAMP(cloud_coverage, 0.0f, 1.0f);
    if (ccov > 0.02f && d.y > 0.03f) {
        f32 proj_denom = d.y + 0.16f;
        f32 cx = (d.x / proj_denom) * 1.65f + time_sec * 0.035f;
        f32 cz = (d.z / proj_denom) * 1.65f + time_sec * 0.018f;
        f32 n = sky_fbm(cx, cz);
        f32 thresh = 0.68f - ccov * 0.36f;
        f32 cl_alpha = RMJ_CLAMP((n - thresh) * 4.0f, 0.0f, 0.88f) * RMJ_CLAMP((d.y - 0.03f) * 8.0f, 0.0f, 1.0f);
        if (cl_alpha > 0.01f) {
            rmj_vec3 cl_base = rmj_v3_lerp(rmj_v3(0.06f, 0.08f, 0.13f), rmj_v3(0.92f, 0.95f, 1.0f), day);
            cl_base = rmj_v3_lerp(cl_base, rmj_v3(1.0f, 0.62f, 0.34f), sunset * 0.78f);
            f32 silver = powf(sun_cos, 14.0f) * 0.9f * vis_sun;
            cl_base = rmj_v3_add(cl_base, rmj_v3_scale(sun_color, silver));
            col = rmj_v3_lerp(col, cl_base, cl_alpha);
        }
    }

    /* Starfield & Silver Moon during twilight/night */
    f32 night_vis = RMJ_CLAMP(1.0f - day * 1.6f, 0.0f, 1.0f);
    if (night_vis > 0.02f && d.y > 0.02f) {
        f32 sx = floorf(d.x * 260.0f);
        f32 sy = floorf(d.y * 260.0f);
        f32 sz = floorf(d.z * 260.0f);
        f32 st = sky_hash21(sx * 1.37f + sy * 2.13f, sz * 1.91f - sy * 0.73f);
        if (st > 0.9965f) {
            f32 br = ((st - 0.9965f) / 0.0035f) * 1.8f * night_vis;
            col = rmj_v3_add(col, rmj_v3(br * 0.90f, br * 0.94f, br));
        }
        rmj_vec3 moon_dir = rmj_v3(-sd.x, -sd.y, -sd.z);
        f32 mcos = RMJ_MAX(0.0f, rmj_v3_dot(d, moon_dir));
        if (mcos > 0.9985f && moon_dir.y > 0.02f) {
            f32 mt = RMJ_CLAMP((mcos - 0.9985f) / 0.0012f, 0.0f, 1.0f);
            col = rmj_v3_add(col, rmj_v3(1.1f * mt * night_vis, 1.18f * mt * night_vis, 1.35f * mt * night_vis));
        }
    }
    return col;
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
    if (ok) rhi->use_legacy_raster_override = true;
    return ok;
}

void rmj_rhi_set_legacy_override(rmj_rhi* rhi, bool enable) {
    if (!rhi) return;
    rhi->use_legacy_raster_override = enable;
}

bool rmj_rhi_get_legacy_override(const rmj_rhi* rhi) {
    return rhi ? rhi->use_legacy_raster_override : false;
}

void rmj_rhi_set_csm_params(rmj_rhi* rhi, f32 lambda, f32 depth_bias) {
    if (!rhi) return;
    rhi->csm_lambda = RMJ_CLAMP(lambda, 0.05f, 0.99f);
    rhi->csm_bias = RMJ_CLAMP(depth_bias, 0.0001f, 0.05f);
}

void rmj_rhi_set_pt_bounces(rmj_rhi* rhi, u32 bounces) {
    if (!rhi) return;
    u32 b = RMJ_CLAMP(bounces, 1U, 12U);
    if (rhi->pt.max_bounces != b) {
        rhi->pt.max_bounces = b;
        rmj_pathtracer_reset(&rhi->pt);
    }
}

void rmj_rhi_set_sky_params(rmj_rhi* rhi, rmj_vec3 visual_sun_dir, f32 fog_density, f32 cloud_coverage, f32 time_sec) {
    if (!rhi) return;
    if (rmj_v3_len_sq(visual_sun_dir) > 1e-6f) rhi->sky_sun_dir = rmj_v3_norm(visual_sun_dir);
    rhi->fog_density = RMJ_CLAMP(fog_density, 0.0f, 1.0f);
    rhi->cloud_coverage = RMJ_CLAMP(cloud_coverage, 0.0f, 1.0f);
    rhi->sky_time_sec = time_sec;
    rmj_pathtracer_set_sky(&rhi->pt, rhi->sky_sun_dir, rhi->fog_density, rhi->cloud_coverage, rhi->sky_time_sec);
}

bool rmj_rhi_supports_gpu_compute(const rmj_rhi* rhi) {
    return rhi ? rhi->caps.supports_compute : false;
}

bool rmj_rhi_dispatch_particles(
    rmj_rhi* rhi,
    rmj_gpu_particle* io_particles,
    u32 count,
    const rmj_gpu_particle_params* params
) {
    if (!rhi || !io_particles || !params || count == 0U || !rhi->caps.supports_compute) {
        return false;
    }
    if (rhi->vk) {
        return rmj_vk_particles_dispatch(rhi->vk, io_particles, count, params);
    }
    if (rhi->gl) {
        return rmj_gl_particles_dispatch(rhi->gl, io_particles, count, params);
    }
    return false;
}

bool rmj_rhi_dispatch_pathtrace(
    rmj_rhi* rhi,
    const rmj_gpu_pt_dispatch_desc* desc,
    u8* out_rgba8
) {
    if (!rhi || !desc || !out_rgba8 || !rhi->caps.supports_compute) {
        return false;
    }
    if (rhi->vk) {
        return rmj_vk_pathtrace_dispatch(rhi->vk, desc, out_rgba8);
    }
    if (rhi->gl) {
        return rmj_gl_pathtrace_dispatch(rhi->gl, desc, out_rgba8);
    }
    return false;
}

void rmj_rhi_set_geo_debug_mode(rmj_rhi* rhi, rmj_geo_debug_mode mode) {
    if (!rhi) return;
    rhi->geo_debug_mode = mode;
}

rmj_geo_debug_mode rmj_rhi_get_geo_debug_mode(const rmj_rhi* rhi) {
    return rhi ? rhi->geo_debug_mode : RMJ_GEO_VIEW_LIT;
}

bool rmj_rhi_dispatch_terrain_erode(
    rmj_rhi* rhi,
    f32* io_heights,
    const rmj_gpu_terrain_erode_desc* desc
) {
    if (!rhi || !io_heights || !desc || !rhi->caps.supports_compute ||
        desc->grid_x == 0U || desc->grid_z == 0U) {
        return false;
    }
    if (rhi->vk) {
        return rmj_vk_terrain_erode_dispatch(rhi->vk, io_heights, desc);
    }
    if (rhi->gl) {
        return rmj_gl_terrain_erode_dispatch(rhi->gl, io_heights, desc);
    }
    return false;
}
