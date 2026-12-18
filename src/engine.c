#include "ramanuj/engine.h"
#include "ramanuj/core/alloc.h"
#include "ramanuj/core/profiler.h"
#include "ramanuj/core/log.h"
#include "ramanuj/render/shader_watch.h"

#include <string.h>

#define MAX_RENDER_INSTANCES 8192
#define MAX_DEBUG_LINES 2048

struct rmj_engine {
    rmj_engine_config cfg;
    rmj_window* window;
    rmj_rhi* rhi;
    rmj_physics_world* phys;
    rmj_map* map;
    rmj_npc_world* npcs;
    rmj_shader_watch* shader_watch;

    rmj_vec3 cam_pos;
    f32 cam_yaw;
    f32 cam_pitch;
    bool debug_draw;
    bool scene_dirty;
    bool paused;
    bool force_sim_once;
    bool has_injected_input;
    rmj_input_state injected_input;

    rmj_render_instance* inst_buf;
    rmj_debug_line* line_buf;
    rmj_mat4 skin_buf[RMJ_MAX_SKIN_BONES];

    u64 frame_index;
    u64 last_time_ns;
    rmj_engine_stats stats;
};

rmj_engine* rmj_engine_create(const rmj_engine_config* cfg) {
    if (!cfg) return NULL;
    rmj_engine* e = (rmj_engine*)rmj_calloc(RMJ_MEM_ENGINE, 1, sizeof(rmj_engine));
    if (!e) return NULL;

    e->cfg = *cfg;
    if (e->cfg.width == 0) e->cfg.width = 1280;
    if (e->cfg.height == 0) e->cfg.height = 720;

    rmj_window_desc wdesc = {
        .title = cfg->title ? cfg->title : "Ramanuj Engine (C11 / Vulkan)",
        .width = e->cfg.width,
        .height = e->cfg.height,
        .headless = cfg->headless,
        .prefer_glx = (cfg->backend == RMJ_BACKEND_OPENGL)
    };
    e->window = rmj_window_create(&wdesc);
    if (!e->window) {
        rmj_engine_destroy(e);
        return NULL;
    }

    rmj_rhi_desc rdesc = {
        .backend = cfg->backend,
        .mode = cfg->render_mode,
        .window = e->window,
        .width = e->cfg.width,
        .height = e->cfg.height,
        .enable_validation = cfg->enable_vulkan_validation,
        .pt_max_bounces = cfg->pt_max_bounces ? cfg->pt_max_bounces : 5
    };
    e->rhi = rmj_rhi_create(&rdesc);
    if (!e->rhi) {
        rmj_engine_destroy(e);
        return NULL;
    }

    rmj_physics_desc pdesc = {
        .max_bodies = 4096,
        .max_joints = 1024,
        .gravity = {0.0f, -9.81f, 0.0f},
        .solver_iterations = 10,
        .substeps = 4,
        .fixed_dt = 1.0f / 60.0f
    };
    e->phys = rmj_physics_create(&pdesc);
    if (!e->phys) {
        rmj_engine_destroy(e);
        return NULL;
    }

    e->map = (cfg->map_path && cfg->map_path[0])
        ? rmj_map_load(cfg->map_path)
        : rmj_map_build_default_demo();
    if (!e->map) {
        RMJ_LOGW("engine", "Failed to load map '%s'; building default demo", cfg->map_path ? cfg->map_path : "");
        e->map = rmj_map_build_default_demo();
    }
    if (!e->map) {
        rmj_engine_destroy(e);
        return NULL;
    }

    rmj_map_populate_physics(e->map, e->phys);

    e->npcs = rmj_npc_world_create(256);
    if (!e->npcs) {
        rmj_engine_destroy(e);
        return NULL;
    }
    rmj_npc_populate_from_map(e->npcs, e->map, e->phys);

    e->inst_buf = (rmj_render_instance*)rmj_calloc(RMJ_MEM_ENGINE, MAX_RENDER_INSTANCES, sizeof(rmj_render_instance));
    e->line_buf = (rmj_debug_line*)rmj_calloc(RMJ_MEM_ENGINE, MAX_DEBUG_LINES, sizeof(rmj_debug_line));
    e->shader_watch = rmj_shader_watch_create("shaders");

    e->cam_pos = rmj_v3(0.0f, 3.2f, 9.5f);
    e->cam_yaw = 0.0f;
    e->cam_pitch = -0.18f;
    e->debug_draw = true;
    e->scene_dirty = true;
    e->last_time_ns = rmj_time_ns();

    RMJ_LOGI("engine", "Ramanuj engine ready (%s backend, %ux%u, %u entities, %u NPCs)",
             rmj_rhi_get_backend(e->rhi) == RMJ_BACKEND_VULKAN ? "Vulkan" : "OpenGL",
             e->cfg.width, e->cfg.height, e->map->entity_count, rmj_npc_count(e->npcs));
    return e;
}

void rmj_engine_destroy(rmj_engine* e) {
    if (!e) return;
    rmj_shader_watch_destroy(e->shader_watch);
    rmj_free(RMJ_MEM_ENGINE, e->inst_buf);
    rmj_free(RMJ_MEM_ENGINE, e->line_buf);
    rmj_npc_world_destroy(e->npcs);
    rmj_map_destroy(e->map);
    rmj_physics_destroy(e->phys);
    rmj_rhi_destroy(e->rhi);
    rmj_window_destroy(e->window);
    rmj_free(RMJ_MEM_ENGINE, e);
}

static void handle_camera_input(rmj_engine* e, const rmj_input_state* in, f32 dt) {
    if (in->keys[RMJ_KEY_1]) rmj_rhi_set_mode(e->rhi, RMJ_RENDER_RASTER);
    if (in->keys[RMJ_KEY_2]) rmj_rhi_set_mode(e->rhi, RMJ_RENDER_RAYTRACE);
    if (in->keys[RMJ_KEY_3]) rmj_rhi_set_mode(e->rhi, RMJ_RENDER_PATHTRACE);

    if (in->mouse_right) {
        e->cam_yaw -= in->mouse_dx * 0.004f;
        e->cam_pitch = RMJ_CLAMP(e->cam_pitch - in->mouse_dy * 0.004f, -1.45f, 1.45f);
    }

    rmj_vec3 fwd = {
        -sinf(e->cam_yaw) * cosf(e->cam_pitch),
        sinf(e->cam_pitch),
        -cosf(e->cam_yaw) * cosf(e->cam_pitch)
    };
    rmj_vec3 right = rmj_v3_norm(rmj_v3_cross(fwd, rmj_v3(0, 1, 0)));
    f32 speed = (in->keys[RMJ_KEY_SHIFT] ? 14.0f : 6.0f) * dt;

    if (in->keys[RMJ_KEY_W]) e->cam_pos = rmj_v3_add(e->cam_pos, rmj_v3_scale(fwd, speed));
    if (in->keys[RMJ_KEY_S]) e->cam_pos = rmj_v3_sub(e->cam_pos, rmj_v3_scale(fwd, speed));
    if (in->keys[RMJ_KEY_D]) e->cam_pos = rmj_v3_add(e->cam_pos, rmj_v3_scale(right, speed));
    if (in->keys[RMJ_KEY_A]) e->cam_pos = rmj_v3_sub(e->cam_pos, rmj_v3_scale(right, speed));
    if (in->keys[RMJ_KEY_E]) e->cam_pos.y += speed;
    if (in->keys[RMJ_KEY_Q]) e->cam_pos.y -= speed;
}

bool rmj_engine_step(rmj_engine* e, f32 dt_override) {
    if (!e) return false;

    u64 now = rmj_time_ns();
    f32 dt = (dt_override > 0.0f) ? dt_override : (f32)((f64)(now - e->last_time_ns) * 1e-9);
    e->last_time_ns = now;
    dt = RMJ_CLAMP(dt, 1e-4f, 0.05f);

    rmj_input_state input;
    if (!rmj_window_poll(e->window, &input)) {
        return false;
    }

    rmj_prof_frame_begin();

    if (e->has_injected_input) {
        for (int k = 0; k < RMJ_KEY_COUNT; ++k) {
            if (e->injected_input.keys[k]) input.keys[k] = true;
        }
        if (e->injected_input.mouse_left) input.mouse_left = true;
        if (e->injected_input.mouse_right) input.mouse_right = true;
        input.mouse_dx += e->injected_input.mouse_dx;
        input.mouse_dy += e->injected_input.mouse_dy;
        e->injected_input.mouse_dx = 0.0f;
        e->injected_input.mouse_dy = 0.0f;
    }

    u32 w = e->cfg.width, h = e->cfg.height;
    rmj_window_get_size(e->window, &w, &h);
    if (!rmj_window_is_headless(e->window) && (w != e->cfg.width || h != e->cfg.height)) {
        e->cfg.width = w;
        e->cfg.height = h;
        rmj_rhi_resize(e->rhi, w, h);
    }

    if (e->shader_watch && rmj_shader_watch_poll(e->shader_watch)) {
        u32 z_sh = rmj_prof_zone_begin("ShaderReload");
        rmj_engine_reload_shaders(e);
        rmj_prof_zone_end(z_sh);
    }

    handle_camera_input(e, &input, dt);

    if (!e->paused || e->force_sim_once) {
        e->force_sim_once = false;
        /* 1. Multi-layer NPC update */
        u32 z_npc = rmj_prof_zone_begin("NPCUpdate");
        rmj_npc_world_update(e->npcs, dt, e->cam_pos, e->map, e->phys);
        rmj_prof_zone_end(z_npc);

        /* 2. High-fidelity fixed-substep physics step */
        u32 z_phys = rmj_prof_zone_begin("PhysicsStep");
        rmj_physics_step(e->phys, dt);
        rmj_map_sync_from_physics(e->map, e->phys);
        rmj_prof_zone_end(z_phys);
    }

    /* 3. Build render scene */
    u32 z_scene = rmj_prof_zone_begin("SceneCollect");
    rmj_vec3 fwd = rmj_v3_norm((rmj_vec3){
        -sinf(e->cam_yaw) * cosf(e->cam_pitch),
        sinf(e->cam_pitch),
        -cosf(e->cam_yaw) * cosf(e->cam_pitch)
    });
    rmj_vec3 right = rmj_v3_norm(rmj_v3_cross(fwd, rmj_v3(0, 1, 0)));
    rmj_vec3 up = rmj_v3_cross(right, fwd);
    f32 aspect = (f32)e->cfg.width / (f32)RMJ_MAX(1U, e->cfg.height);
    f32 fov = 60.0f * (RMJ_PI / 180.0f);

    u32 skin_count = 0U;
    u32 inst_count = rmj_map_collect_render_instances(e->map, e->inst_buf, MAX_RENDER_INSTANCES);
    if (inst_count < MAX_RENDER_INSTANCES) {
        u32 ncnt = rmj_npc_count(e->npcs);
        for (u32 ni = 0U; ni < ncnt; ++ni) {
            const rmj_npc* ro = rmj_npc_at(e->npcs, ni);
            if (!ro || ro->custom_mesh_id == 0U) continue;
            rmj_npc* rw = rmj_npc_get(e->npcs, ro->id);
            if (!rw) continue;
            rw->resolved_scene_mesh_id = 0U;
            for (u32 ci = 0U; ci < e->map->custom_mesh_count; ++ci) {
                if (e->map->custom_meshes[ci].id == rw->custom_mesh_id) {
                    rw->resolved_scene_mesh_id = 6U + ci;
                    break;
                }
            }
        }
        inst_count += rmj_npc_collect_skinned_instances(
            e->npcs, RMJ_MESH_BIPED_SKINNED, RMJ_MESH_CUBE, RMJ_MESH_SPHERE, RMJ_MESH_CAPSULE, 0,
            e->inst_buf + inst_count, MAX_RENDER_INSTANCES - inst_count,
            e->skin_buf, RMJ_MAX_SKIN_BONES, &skin_count
        );
    }

    u32 line_count = e->debug_draw
        ? rmj_npc_collect_debug_lines(e->npcs, e->line_buf, MAX_DEBUG_LINES)
        : 0;

    /* Sync procedural physical Sun & Atmosphere from map time_of_day_hours (0..24) + azimuth */
    {
        if (!e->paused && e->map->auto_day_cycle) {
            e->map->time_of_day_hours = fmodf(e->map->time_of_day_hours + dt * 0.28f, 24.0f);
        }
        f32 hr = fmodf(e->map->time_of_day_hours, 24.0f);
        if (hr < 0.0f) hr += 24.0f;
        f32 day_angle = ((hr - 6.0f) / 12.0f) * RMJ_PI;
        f32 elev = sinf(day_angle);
        f32 horiz = cosf(day_angle);
        f32 az = e->map->sun_azimuth_deg * (RMJ_PI / 180.0f);
        rmj_vec3 visual_sun = rmj_v3_norm(rmj_v3(horiz * cosf(az), elev, horiz * sinf(az)));
        rmj_vec3 shadow_sun = rmj_v3_norm(rmj_v3(visual_sun.x, RMJ_MAX(visual_sun.y, 0.10f), visual_sun.z));

        rmj_vec3 scol;
        f32 sint;
        if (elev > 0.04f) {
            f32 horizon_t = RMJ_CLAMP((elev - 0.04f) / 0.35f, 0.0f, 1.0f);
            scol = rmj_v3_lerp(rmj_v3(1.0f, 0.50f, 0.22f), rmj_v3(1.0f, 0.96f, 0.90f), horizon_t);
            sint = 1.15f + 2.25f * horizon_t;
        } else {
            scol = rmj_v3(0.42f, 0.56f, 0.92f);
            sint = 0.50f;
        }
        if (e->map->sun_intensity > 0.0f) {
            sint = e->map->sun_intensity;
        }
        rmj_rhi_set_sun(e->rhi, shadow_sun, scol, sint);
        rmj_rhi_set_sky_params(
            e->rhi, visual_sun,
            e->map->fog_density,
            e->map->cloud_coverage,
            (f32)e->frame_index * 0.016f
        );
    }

    u32 scene_mesh_count = 0U;
    const rmj_render_mesh* scene_meshes = rmj_map_get_render_meshes(e->map, &scene_mesh_count);
    if (!scene_meshes || scene_mesh_count == 0U) {
        scene_meshes = e->map->builtin_meshes;
        scene_mesh_count = 6U;
    }

    rmj_render_scene scene = {
        .camera = {
            .pos = e->cam_pos,
            .forward = fwd,
            .right = right,
            .up = up,
            .fov_y_rad = fov,
            .aspect = aspect
        },
        .view = rmj_mat4_look_at(e->cam_pos, rmj_v3_add(e->cam_pos, fwd), up),
        .proj = rmj_mat4_perspective(fov, aspect, 0.1f, 1200.0f),
        .meshes = scene_meshes,
        .mesh_count = scene_mesh_count,
        .instances = e->inst_buf,
        .instance_count = inst_count,
        .skin_matrices = (skin_count > 0U) ? e->skin_buf : NULL,
        .skin_matrix_count = skin_count,
        .materials = e->map->materials,
        .material_count = e->map->material_count,
        .textures = e->map->textures,
        .texture_count = e->map->texture_count,
        .lights = e->map->lights,
        .light_count = e->map->light_count,
        .debug_lines = e->line_buf,
        .debug_line_count = line_count,
        .scene_dirty = e->scene_dirty
    };
    e->scene_dirty = false;
    rmj_prof_zone_end(z_scene);

    u32 z_rhi = rmj_prof_zone_begin("RHIRender");
    rmj_rhi_render_frame(e->rhi, &scene);
    rmj_prof_zone_end(z_rhi);

    rmj_prof_frame_end();

    u64 end_ns = rmj_time_ns();
    f64 ms = (f64)(end_ns - now) * 1e-6;

    e->frame_index++;
    e->stats.frame_index = e->frame_index;
    e->stats.frame_time_ms = ms;
    e->stats.fps = ms > 1e-3 ? (1000.0 / ms) : 0.0;
    e->stats.pt_samples = rmj_rhi_get_pt_samples(e->rhi);
    e->stats.physics = rmj_physics_get_stats(e->phys);
    e->stats.npc = rmj_npc_world_get_stats(e->npcs);
    const rmj_gpu_caps* caps = rmj_rhi_get_caps(e->rhi);
    if (caps) e->stats.gpu = *caps;
    e->stats.active_backend = rmj_rhi_get_backend(e->rhi);
    e->stats.active_mode = rmj_rhi_get_mode(e->rhi);
    e->stats.profiler = rmj_prof_get_snapshot();
    e->stats.memory = rmj_alloc_get_stats();
    e->stats.cull = rmj_rhi_get_cull_stats(e->rhi);

    return true;
}

int rmj_engine_run(rmj_engine* e, u32 max_frames) {
    if (!e) return 1;
    u32 count = 0;
    while (max_frames == 0 || count < max_frames) {
        if (!rmj_engine_step(e, 0.0f)) break;
        count++;
    }
    return 0;
}

void rmj_engine_set_render_mode(rmj_engine* e, rmj_render_mode mode) {
    if (e && e->rhi) rmj_rhi_set_mode(e->rhi, mode);
}

void rmj_engine_set_camera(rmj_engine* e, rmj_vec3 pos, f32 yaw_rad, f32 pitch_rad) {
    if (!e) return;
    e->cam_pos = pos;
    e->cam_yaw = yaw_rad;
    e->cam_pitch = pitch_rad;
}

void rmj_engine_get_camera(const rmj_engine* e, rmj_vec3* out_pos, f32* out_yaw_rad, f32* out_pitch_rad) {
    if (!e) return;
    if (out_pos) *out_pos = e->cam_pos;
    if (out_yaw_rad) *out_yaw_rad = e->cam_yaw;
    if (out_pitch_rad) *out_pitch_rad = e->cam_pitch;
}

void rmj_engine_set_debug_draw(rmj_engine* e, bool enabled) {
    if (e) e->debug_draw = enabled;
}

void rmj_engine_resize(rmj_engine* e, u32 width, u32 height) {
    if (!e || width == 0 || height == 0) return;
    if (e->cfg.width == width && e->cfg.height == height) return;
    e->cfg.width = width;
    e->cfg.height = height;
    rmj_rhi_resize(e->rhi, width, height);
}

void rmj_engine_set_paused(rmj_engine* e, bool paused) {
    if (e) e->paused = paused;
}

bool rmj_engine_is_paused(const rmj_engine* e) {
    return e ? e->paused : false;
}

void rmj_engine_inject_input(rmj_engine* e, const rmj_input_state* input) {
    if (!e || !input) return;
    e->injected_input = *input;
    e->has_injected_input = true;
}

void rmj_engine_mark_scene_dirty(rmj_engine* e) {
    if (e) e->scene_dirty = true;
}

void rmj_engine_step_sim_only(rmj_engine* e, f32 dt) {
    if (!e) return;
    e->force_sim_once = true;
    rmj_engine_step(e, dt > 0.0f ? dt : (1.0f / 60.0f));
}

bool rmj_engine_reload_world(rmj_engine* e, rmj_map* new_map) {
    if (!e || !new_map) return false;
    rmj_map_destroy(e->map);
    e->map = new_map;
    rmj_physics_clear(e->phys);
    rmj_map_populate_physics(e->map, e->phys);
    rmj_npc_world_destroy(e->npcs);
    e->npcs = rmj_npc_world_create(256);
    rmj_npc_populate_from_map(e->npcs, e->map, e->phys);
    e->scene_dirty = true;
    return true;
}

void rmj_engine_set_frame_budget_ms(rmj_engine* e, f64 budget_ms) {
    (void)e;
    rmj_prof_set_budget_ms(budget_ms);
}

bool rmj_engine_reload_shaders(rmj_engine* e) {
    if (!e || !e->rhi) return false;
    bool ok = rmj_rhi_hot_reload_shaders(e->rhi, "shaders");
    if (ok) e->scene_dirty = true;
    return ok;
}

rmj_engine_stats rmj_engine_get_stats(const rmj_engine* e) {
    if (!e) {
        rmj_engine_stats empty = {0};
        return empty;
    }
    return e->stats;
}

rmj_map* rmj_engine_get_map(rmj_engine* e) { return e ? e->map : NULL; }
rmj_physics_world* rmj_engine_get_physics(rmj_engine* e) { return e ? e->phys : NULL; }
rmj_npc_world* rmj_engine_get_npcs(rmj_engine* e) { return e ? e->npcs : NULL; }
rmj_rhi* rmj_engine_get_rhi(rmj_engine* e) { return e ? e->rhi : NULL; }
