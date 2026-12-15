#include "ramanuj/render/rhi.h"
#include "ramanuj/render/vulkan_backend.h"
#include "ramanuj/render/opengl_backend.h"
#include "ramanuj/core/log.h"

#include <stdlib.h>
#include <string.h>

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
};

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

    rmj_rt_triangle* tris = (rmj_rt_triangle*)malloc(sizeof(rmj_rt_triangle) * total_tris);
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
    free(tris);
    rmj_pathtracer_reset(&rhi->pt);
}

static bool camera_changed(const rmj_pt_camera* a, const rmj_pt_camera* b) {
    return memcmp(a, b, sizeof(*a)) != 0;
}

rmj_rhi* rmj_rhi_create(const rmj_rhi_desc* desc) {
    if (!desc) return NULL;
    rmj_rhi* rhi = (rmj_rhi*)calloc(1, sizeof(rmj_rhi));
    if (!rhi) return NULL;

    rhi->width = desc->width ? desc->width : 1280;
    rhi->height = desc->height ? desc->height : 720;
    rhi->mode = desc->mode;

    if (!rmj_pathtracer_init(&rhi->pt, rhi->width, rhi->height, desc->pt_max_bounces ? desc->pt_max_bounces : 5)) {
        free(rhi);
        return NULL;
    }

    if (desc->backend == RMJ_BACKEND_VULKAN || desc->backend == RMJ_BACKEND_AUTO) {
        rhi->vk = rmj_vk_backend_create(desc, &rhi->caps);
        if (rhi->vk) {
            rhi->active_backend = RMJ_BACKEND_VULKAN;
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
        return rhi;
    }

    RMJ_LOGE("rhi", "No rendering backend could be initialized");
    rmj_rhi_destroy(rhi);
    return NULL;
}

void rmj_rhi_destroy(rmj_rhi* rhi) {
    if (!rhi) return;
    if (rhi->vk) rmj_vk_backend_destroy(rhi->vk);
    if (rhi->gl) rmj_gl_backend_destroy(rhi->gl);
    rmj_bvh_destroy(&rhi->bvh);
    rmj_pathtracer_destroy(&rhi->pt);
    free(rhi);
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

rmj_render_mode rmj_rhi_get_mode(const rmj_rhi* rhi) {
    return rhi ? rhi->mode : RMJ_RENDER_RASTER;
}

rmj_backend_type rmj_rhi_get_backend(const rmj_rhi* rhi) {
    return rhi ? rhi->active_backend : RMJ_BACKEND_VULKAN;
}

const rmj_gpu_caps* rmj_rhi_get_caps(const rmj_rhi* rhi) {
    return rhi ? &rhi->caps : NULL;
}

u32 rmj_rhi_get_pt_samples(const rmj_rhi* rhi) {
    return rhi ? rhi->pt.sample_count : 0;
}

bool rmj_rhi_render_frame(rmj_rhi* rhi, const rmj_render_scene* scene) {
    if (!rhi || !scene) return false;

    const u8* pt_buf = NULL;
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
        pt_buf = rhi->pt.rgba8_out;
    }

    if (rhi->vk) {
        return rmj_vk_backend_render(rhi->vk, scene, rhi->mode, pt_buf);
    }
    if (rhi->gl) {
        return rmj_gl_backend_render(rhi->gl, scene, rhi->mode, pt_buf);
    }
    return false;
}

const u8* rmj_rhi_get_framebuffer_rgba8(const rmj_rhi* rhi, u32* out_w, u32* out_h) {
    if (!rhi) return NULL;
    if (rhi->mode == RMJ_RENDER_RASTER && rhi->vk && rhi->pt.rgba8_out) {
        rmj_vk_backend_readback_rgba8(rhi->vk, rhi->pt.rgba8_out, rhi->pt.width, rhi->pt.height);
    }
    if (out_w) *out_w = rhi->pt.width;
    if (out_h) *out_h = rhi->pt.height;
    return rhi->pt.rgba8_out;
}
