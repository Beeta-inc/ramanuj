#ifndef RAMANUJ_CORE_PLATFORM_H
#define RAMANUJ_CORE_PLATFORM_H

#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum rmj_key {
    RMJ_KEY_NONE = 0,
    RMJ_KEY_W,
    RMJ_KEY_A,
    RMJ_KEY_S,
    RMJ_KEY_D,
    RMJ_KEY_Q,
    RMJ_KEY_E,
    RMJ_KEY_SPACE,
    RMJ_KEY_SHIFT,
    RMJ_KEY_ESCAPE,
    RMJ_KEY_1,
    RMJ_KEY_2,
    RMJ_KEY_3,
    RMJ_KEY_4,
    RMJ_KEY_P,
    RMJ_KEY_R,
    RMJ_KEY_COUNT
} rmj_key;

typedef struct rmj_input_state {
    bool keys[RMJ_KEY_COUNT];
    bool mouse_left;
    bool mouse_right;
    f32 mouse_x;
    f32 mouse_y;
    f32 mouse_dx;
    f32 mouse_dy;
} rmj_input_state;

typedef struct rmj_window_desc {
    const char* title;
    u32 width;
    u32 height;
    bool headless;
    bool prefer_glx;
} rmj_window_desc;

typedef struct rmj_window rmj_window;

rmj_window* rmj_window_create(const rmj_window_desc* desc);
void rmj_window_destroy(rmj_window* win);
bool rmj_window_poll(rmj_window* win, rmj_input_state* out_input);
bool rmj_window_should_close(const rmj_window* win);
void rmj_window_request_close(rmj_window* win);
void rmj_window_get_size(const rmj_window* win, u32* width, u32* height);
bool rmj_window_is_headless(const rmj_window* win);

/* Native Linux X11 handles exposed for Vulkan vkCreateXlibSurfaceKHR & OpenGL GLX */
void* rmj_window_native_display(const rmj_window* win);
unsigned long rmj_window_native_xid(const rmj_window* win);
int rmj_window_native_screen(const rmj_window* win);
void rmj_window_set_visual_info(rmj_window* win, void* xvisual_info);

/* High-resolution monotonic clock in seconds / nanoseconds */
u64 rmj_time_ns(void);
f64 rmj_time_sec(void);
void rmj_sleep_ms(u32 ms);
u32 rmj_cpu_count(void);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_CORE_PLATFORM_H */
