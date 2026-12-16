#ifndef RAMANUJ_ENGINE_H
#define RAMANUJ_ENGINE_H

#include "core/types.h"
#include "core/platform.h"
#include "core/alloc.h"
#include "core/profiler.h"
#include "render/rhi.h"
#include "physics/physics.h"
#include "world/map.h"
#include "npc/npc.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct rmj_engine_config {
    const char* title;
    u32 width;
    u32 height;
    bool headless;
    rmj_backend_type backend;
    rmj_render_mode render_mode;
    bool enable_vulkan_validation;
    u32 pt_max_bounces;
    const char* map_path; /* Optional .rmjmap; builds default demo if NULL */
} rmj_engine_config;

typedef struct rmj_engine_stats {
    u64 frame_index;
    f64 frame_time_ms;
    f64 fps;
    u32 pt_samples;
    rmj_physics_stats physics;
    rmj_npc_stats npc;
    rmj_gpu_caps gpu;
    rmj_backend_type active_backend;
    rmj_render_mode active_mode;
    rmj_prof_frame_snap profiler;
    rmj_alloc_stats memory;
    rmj_cull_stats cull;
} rmj_engine_stats;

typedef struct rmj_engine rmj_engine;

rmj_engine* rmj_engine_create(const rmj_engine_config* cfg);
void rmj_engine_destroy(rmj_engine* engine);

bool rmj_engine_step(rmj_engine* engine, f32 dt_override);
int rmj_engine_run(rmj_engine* engine, u32 max_frames); /* 0 = unlimited until close */

void rmj_engine_set_render_mode(rmj_engine* engine, rmj_render_mode mode);
void rmj_engine_set_camera(rmj_engine* engine, rmj_vec3 pos, f32 yaw_rad, f32 pitch_rad);
void rmj_engine_get_camera(const rmj_engine* engine, rmj_vec3* out_pos, f32* out_yaw_rad, f32* out_pitch_rad);
void rmj_engine_set_debug_draw(rmj_engine* engine, bool enabled);
void rmj_engine_resize(rmj_engine* engine, u32 width, u32 height);
void rmj_engine_set_paused(rmj_engine* engine, bool paused);
bool rmj_engine_is_paused(const rmj_engine* engine);
void rmj_engine_inject_input(rmj_engine* engine, const rmj_input_state* input);
void rmj_engine_mark_scene_dirty(rmj_engine* engine);
void rmj_engine_step_sim_only(rmj_engine* engine, f32 dt);
bool rmj_engine_reload_world(rmj_engine* engine, rmj_map* new_map);
void rmj_engine_set_frame_budget_ms(rmj_engine* engine, f64 budget_ms);
bool rmj_engine_reload_shaders(rmj_engine* engine);

rmj_engine_stats rmj_engine_get_stats(const rmj_engine* engine);
rmj_map* rmj_engine_get_map(rmj_engine* engine);
rmj_physics_world* rmj_engine_get_physics(rmj_engine* engine);
rmj_npc_world* rmj_engine_get_npcs(rmj_engine* engine);
rmj_rhi* rmj_engine_get_rhi(rmj_engine* engine);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_ENGINE_H */
