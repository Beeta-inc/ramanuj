#include "ramanuj/platform/sdl3_window.h"
#include "ramanuj/core/log.h"

#include <SDL3/SDL.h>
#include <SDL3/SDL_vulkan.h>
#include <vulkan/vulkan.h>

#include <string.h>

/*
 * Optional SDL3 Standalone Runtime Window & Vulkan Surface Provider Adapter (T3.3-A).
 *
 * Strictly compiled only when RMJ_BUILD_SDL3 is ON (SDL3 found). All SDL3 and Vulkan
 * types remain isolated inside this translation unit.
 */

struct rmj_sdl3_window {
    const rmj_allocator* alloc;
    SDL_Window*          window;
    bool                 init_video;
};

static const char* const* sdl3_get_instance_exts(void* user_data, rmj_u32* out_count) {
    (void)user_data;
    Uint32 cnt = 0U;
    const char* const* exts = SDL_Vulkan_GetInstanceExtensions(&cnt);
    if (out_count) *out_count = (rmj_u32)cnt;
    return exts;
}

static rmj_result sdl3_create_surface(void* user_data, void* raw_vk_instance, rmj_u64* out_surface) {
    rmj_sdl3_window* w = (rmj_sdl3_window*)user_data;
    if (!w || !w->window || !raw_vk_instance || !out_surface) return RMJ_ERR_INVALID_ARG;
    VkSurfaceKHR surf = VK_NULL_HANDLE;
    if (!SDL_Vulkan_CreateSurface(w->window, (VkInstance)raw_vk_instance, NULL, &surf)) {
        RMJ_LOGE("sdl3", "SDL_Vulkan_CreateSurface failed: %s", SDL_GetError());
        return RMJ_ERR_INTERNAL;
    }
    *out_surface = (rmj_u64)(uintptr_t)surf;
    return RMJ_OK;
}

static void sdl3_destroy_surface(void* user_data, void* raw_vk_instance, rmj_u64 surface) {
    (void)user_data;
    if (!raw_vk_instance || surface == 0ULL) return;
    SDL_Vulkan_DestroySurface((VkInstance)raw_vk_instance, (VkSurfaceKHR)(uintptr_t)surface, NULL);
}

static void sdl3_get_drawable_size(void* user_data, rmj_u32* out_w, rmj_u32* out_h) {
    rmj_sdl3_window* w = (rmj_sdl3_window*)user_data;
    int px_w = 0, px_h = 0;
    if (w && w->window) SDL_GetWindowSizeInPixels(w->window, &px_w, &px_h);
    if (out_w) *out_w = (px_w > 0) ? (rmj_u32)px_w : 0U;
    if (out_h) *out_h = (px_h > 0) ? (rmj_u32)px_h : 0U;
}

rmj_result rmj_sdl3_window_create(const rmj_sdl3_window_desc* desc, rmj_sdl3_window** out_win) {
    if (!desc || !out_win || desc->struct_size < sizeof(rmj_sdl3_window_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_win = NULL;
    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_sdl3_window* w = (rmj_sdl3_window*)rmj_alloc_aligned(
        a, sizeof(rmj_sdl3_window), _Alignof(rmj_sdl3_window),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_CORE);
    if (!w) return RMJ_ERR_OUT_OF_MEMORY;
    memset(w, 0, sizeof(*w));
    w->alloc = a;

    if (!SDL_InitSubSystem(SDL_INIT_VIDEO)) {
        RMJ_LOGE("sdl3", "SDL_InitSubSystem(VIDEO) failed: %s", SDL_GetError());
        rmj_free_aligned(a, w, sizeof(*w), RMJ_ALLOC_PERSISTENT, RMJ_MEM_CORE);
        return RMJ_ERR_INTERNAL;
    }
    w->init_video = true;

    SDL_WindowFlags flags = SDL_WINDOW_VULKAN;
    if (desc->resizable)  flags |= SDL_WINDOW_RESIZABLE;
    if (desc->fullscreen) flags |= SDL_WINDOW_FULLSCREEN;
    if (desc->high_dpi)   flags |= SDL_WINDOW_HIGH_PIXEL_DENSITY;
    int ww = (desc->width > 0U) ? (int)desc->width : 1280;
    int hh = (desc->height > 0U) ? (int)desc->height : 720;

    w->window = SDL_CreateWindow(desc->title ? desc->title : "Ramanuj", ww, hh, flags);
    if (!w->window) {
        RMJ_LOGE("sdl3", "SDL_CreateWindow failed: %s", SDL_GetError());
        SDL_QuitSubSystem(SDL_INIT_VIDEO);
        rmj_free_aligned(a, w, sizeof(*w), RMJ_ALLOC_PERSISTENT, RMJ_MEM_CORE);
        return RMJ_ERR_INTERNAL;
    }
    *out_win = w;
    return RMJ_OK;
}

void rmj_sdl3_window_destroy(rmj_sdl3_window* win) {
    if (!win) return;
    if (win->window) SDL_DestroyWindow(win->window);
    if (win->init_video) SDL_QuitSubSystem(SDL_INIT_VIDEO);
    rmj_free_aligned(win->alloc, win, sizeof(*win), RMJ_ALLOC_PERSISTENT, RMJ_MEM_CORE);
}

rmj_result rmj_sdl3_window_poll_events(rmj_sdl3_window* win, rmj_sdl3_frame_events* out_events) {
    if (!win || !out_events) return RMJ_ERR_INVALID_ARG;
    memset(out_events, 0, sizeof(*out_events));
    SDL_Event ev;
    while (SDL_PollEvent(&ev)) {
        switch (ev.type) {
            case SDL_EVENT_QUIT:
                out_events->quit_requested = true;
                break;
            case SDL_EVENT_WINDOW_PIXEL_SIZE_CHANGED:
            case SDL_EVENT_WINDOW_RESIZED:
                out_events->resized = true;
                break;
            case SDL_EVENT_MOUSE_MOTION:
                out_events->mouse_dx += ev.motion.xrel;
                out_events->mouse_dy += ev.motion.yrel;
                break;
            case SDL_EVENT_MOUSE_WHEEL:
                out_events->wheel_y += ev.wheel.y;
                break;
            case SDL_EVENT_KEY_DOWN:
            case SDL_EVENT_KEY_UP:
                out_events->key_event_count++;
                break;
            default:
                break;
        }
    }
    float mx = 0.0f, my = 0.0f;
    SDL_MouseButtonFlags mb = SDL_GetMouseState(&mx, &my);
    out_events->mouse_left_down = (mb & SDL_BUTTON_LMASK) != 0U;
    out_events->mouse_right_down = (mb & SDL_BUTTON_RMASK) != 0U;
    sdl3_get_drawable_size(win, &out_events->width, &out_events->height);
    return RMJ_OK;
}

void rmj_sdl3_window_drawable_size(const rmj_sdl3_window* win, rmj_u32* out_w, rmj_u32* out_h) {
    sdl3_get_drawable_size((void*)win, out_w, out_h);
}

rmj_vk_surface_provider rmj_sdl3_window_surface_provider(rmj_sdl3_window* win) {
    rmj_vk_surface_provider p;
    memset(&p, 0, sizeof(p));
    p.get_instance_extensions = sdl3_get_instance_exts;
    p.create_surface = sdl3_create_surface;
    p.destroy_surface = sdl3_destroy_surface;
    p.get_drawable_size = sdl3_get_drawable_size;
    p.user_data = win;
    return p;
}
