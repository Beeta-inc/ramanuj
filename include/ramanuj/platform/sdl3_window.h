#ifndef RAMANUJ_PLATFORM_SDL3_WINDOW_H
#define RAMANUJ_PLATFORM_SDL3_WINDOW_H

#include "../core/alloc.h"
#include "../core/result.h"
#include "../render/vulkan_backend.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Optional SDL3 Standalone Runtime Window & Input Adapter (T3.3-A Final Decisions).
 *
 * Strictly zero SDL3, Vulkan, X11, or Wayland headers appear in this public header.
 * SDL3 owns the runtime window and input events; Ramanuj owns VkInstance, VkDevice,
 * queues, swapchain, render graph, and GPU memory.
 */

typedef struct rmj_sdl3_window rmj_sdl3_window;

typedef struct rmj_sdl3_window_desc {
    rmj_u32              struct_size;
    rmj_u32              version;
    const rmj_allocator* alloc;
    const char*          title;
    rmj_u32              width;
    rmj_u32              height;
    bool                 resizable;
    bool                 fullscreen;
    bool                 high_dpi;
} rmj_sdl3_window_desc;

typedef struct rmj_sdl3_frame_events {
    bool    quit_requested;
    bool    resized;
    rmj_u32 width;
    rmj_u32 height;
    rmj_f32 mouse_dx;
    rmj_f32 mouse_dy;
    rmj_f32 wheel_y;
    bool    mouse_left_down;
    bool    mouse_right_down;
    rmj_u32 key_event_count;
} rmj_sdl3_frame_events;

RMJ_API rmj_result rmj_sdl3_window_create(const rmj_sdl3_window_desc* desc, rmj_sdl3_window** out_win);
RMJ_API void       rmj_sdl3_window_destroy(rmj_sdl3_window* win);
RMJ_API rmj_result rmj_sdl3_window_poll_events(rmj_sdl3_window* win, rmj_sdl3_frame_events* out_events);
RMJ_API void       rmj_sdl3_window_drawable_size(const rmj_sdl3_window* win, rmj_u32* out_w, rmj_u32* out_h);

/* Returns an abstract rmj_vk_surface_provider backed by SDL_Vulkan_* (no SDL types leaked). */
RMJ_API rmj_vk_surface_provider rmj_sdl3_window_surface_provider(rmj_sdl3_window* win);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_PLATFORM_SDL3_WINDOW_H */
