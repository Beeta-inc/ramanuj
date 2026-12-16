#include "ramanuj/core/platform.h"
#include "ramanuj/core/alloc.h"
#include "ramanuj/core/log.h"

#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/keysym.h>
#include <GL/glx.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

struct rmj_window {
    Display* display;
    Window xwin;
    int screen;
    Atom wm_delete;
    Colormap colormap;
    u32 width;
    u32 height;
    bool headless;
    bool should_close;
    rmj_input_state input;
    f32 last_mouse_x;
    f32 last_mouse_y;
    bool has_mouse_prev;
};

static rmj_key translate_keysym(KeySym ks) {
    switch (ks) {
        case XK_w: case XK_W: return RMJ_KEY_W;
        case XK_a: case XK_A: return RMJ_KEY_A;
        case XK_s: case XK_S: return RMJ_KEY_S;
        case XK_d: case XK_D: return RMJ_KEY_D;
        case XK_q: case XK_Q: return RMJ_KEY_Q;
        case XK_e: case XK_E: return RMJ_KEY_E;
        case XK_space:        return RMJ_KEY_SPACE;
        case XK_Shift_L:
        case XK_Shift_R:      return RMJ_KEY_SHIFT;
        case XK_Escape:       return RMJ_KEY_ESCAPE;
        case XK_1:            return RMJ_KEY_1;
        case XK_2:            return RMJ_KEY_2;
        case XK_3:            return RMJ_KEY_3;
        case XK_4:            return RMJ_KEY_4;
        case XK_p: case XK_P: return RMJ_KEY_P;
        case XK_r: case XK_R: return RMJ_KEY_R;
        default:              return RMJ_KEY_NONE;
    }
}

rmj_window* rmj_window_create(const rmj_window_desc* desc) {
    if (!desc) return NULL;
    rmj_window* win = (rmj_window*)rmj_calloc(RMJ_MEM_CORE, 1, sizeof(rmj_window));
    if (!win) return NULL;

    win->width = desc->width ? desc->width : 1280;
    win->height = desc->height ? desc->height : 720;
    win->headless = desc->headless;

    if (!win->headless) {
        win->display = XOpenDisplay(NULL);
        if (!win->display) {
            RMJ_LOGW("plat", "XOpenDisplay failed; falling back to headless mode");
            win->headless = true;
        }
    }

    if (win->headless) {
        RMJ_LOGI("plat", "Created headless virtual window (%ux%u)", win->width, win->height);
        return win;
    }

    win->screen = DefaultScreen(win->display);
    Window root = RootWindow(win->display, win->screen);

    XVisualInfo* vi = NULL;
    if (desc->prefer_glx) {
        int attribs[] = {
            GLX_RGBA,
            GLX_DOUBLEBUFFER,
            GLX_DEPTH_SIZE, 24,
            GLX_RED_SIZE, 8,
            GLX_GREEN_SIZE, 8,
            GLX_BLUE_SIZE, 8,
            None
        };
        vi = glXChooseVisual(win->display, win->screen, attribs);
    }

    XSetWindowAttributes swa;
    memset(&swa, 0, sizeof(swa));
    swa.event_mask = ExposureMask | KeyPressMask | KeyReleaseMask |
                     ButtonPressMask | ButtonReleaseMask | PointerMotionMask |
                     StructureNotifyMask;

    if (vi) {
        win->colormap = XCreateColormap(win->display, root, vi->visual, AllocNone);
        swa.colormap = win->colormap;
        win->xwin = XCreateWindow(
            win->display, root, 0, 0, win->width, win->height, 0,
            vi->depth, InputOutput, vi->visual,
            CWColormap | CWEventMask, &swa
        );
        XFree(vi);
    } else {
        win->xwin = XCreateWindow(
            win->display, root, 0, 0, win->width, win->height, 0,
            CopyFromParent, InputOutput, CopyFromParent,
            CWEventMask, &swa
        );
    }

    if (!win->xwin) {
        RMJ_LOGE("plat", "XCreateWindow failed");
        XCloseDisplay(win->display);
        rmj_free(RMJ_MEM_CORE, win);
        return NULL;
    }

    XStoreName(win->display, win->xwin, desc->title ? desc->title : "Ramanuj Engine");
    win->wm_delete = XInternAtom(win->display, "WM_DELETE_WINDOW", False);
    XSetWMProtocols(win->display, win->xwin, &win->wm_delete, 1);
    XMapWindow(win->display, win->xwin);
    XFlush(win->display);

    RMJ_LOGI("plat", "Created X11 window (%ux%u, glx=%s)",
             win->width, win->height, desc->prefer_glx ? "yes" : "no");
    return win;
}

void rmj_window_destroy(rmj_window* win) {
    if (!win) return;
    if (!win->headless && win->display) {
        if (win->xwin) XDestroyWindow(win->display, win->xwin);
        if (win->colormap) XFreeColormap(win->display, win->colormap);
        XCloseDisplay(win->display);
    }
    rmj_free(RMJ_MEM_CORE, win);
}

bool rmj_window_poll(rmj_window* win, rmj_input_state* out_input) {
    if (!win) return false;
    win->input.mouse_dx = 0.0f;
    win->input.mouse_dy = 0.0f;

    if (!win->headless && win->display) {
        while (XPending(win->display) > 0) {
            XEvent ev;
            XNextEvent(win->display, &ev);
            switch (ev.type) {
                case ClientMessage:
                    if ((Atom)ev.xclient.data.l[0] == win->wm_delete) {
                        win->should_close = true;
                    }
                    break;
                case ConfigureNotify:
                    if (ev.xconfigure.width > 0 && ev.xconfigure.height > 0) {
                        win->width = (u32)ev.xconfigure.width;
                        win->height = (u32)ev.xconfigure.height;
                    }
                    break;
                case KeyPress: {
                    KeySym ks = XLookupKeysym(&ev.xkey, 0);
                    rmj_key k = translate_keysym(ks);
                    if (k != RMJ_KEY_NONE) win->input.keys[k] = true;
                    if (k == RMJ_KEY_ESCAPE) win->should_close = true;
                    break;
                }
                case KeyRelease: {
                    KeySym ks = XLookupKeysym(&ev.xkey, 0);
                    rmj_key k = translate_keysym(ks);
                    if (k != RMJ_KEY_NONE) win->input.keys[k] = false;
                    break;
                }
                case ButtonPress:
                    if (ev.xbutton.button == Button1) win->input.mouse_left = true;
                    if (ev.xbutton.button == Button3) win->input.mouse_right = true;
                    break;
                case ButtonRelease:
                    if (ev.xbutton.button == Button1) win->input.mouse_left = false;
                    if (ev.xbutton.button == Button3) win->input.mouse_right = false;
                    break;
                case MotionNotify: {
                    f32 mx = (f32)ev.xmotion.x;
                    f32 my = (f32)ev.xmotion.y;
                    if (win->has_mouse_prev) {
                        win->input.mouse_dx += mx - win->last_mouse_x;
                        win->input.mouse_dy += my - win->last_mouse_y;
                    }
                    win->last_mouse_x = mx;
                    win->last_mouse_y = my;
                    win->input.mouse_x = mx;
                    win->input.mouse_y = my;
                    win->has_mouse_prev = true;
                    break;
                }
                default:
                    break;
            }
        }
    }

    if (out_input) *out_input = win->input;
    return !win->should_close;
}

bool rmj_window_should_close(const rmj_window* win) {
    return win ? win->should_close : true;
}

void rmj_window_request_close(rmj_window* win) {
    if (win) win->should_close = true;
}

void rmj_window_get_size(const rmj_window* win, u32* width, u32* height) {
    if (!win) return;
    if (width) *width = win->width;
    if (height) *height = win->height;
}

bool rmj_window_is_headless(const rmj_window* win) {
    return win ? win->headless : true;
}

void* rmj_window_native_display(const rmj_window* win) {
    return (win && !win->headless) ? (void*)win->display : NULL;
}

unsigned long rmj_window_native_xid(const rmj_window* win) {
    return (win && !win->headless) ? (unsigned long)win->xwin : 0UL;
}

int rmj_window_native_screen(const rmj_window* win) {
    return (win && !win->headless) ? win->screen : 0;
}

void rmj_window_set_visual_info(rmj_window* win, void* xvisual_info) {
    (void)win;
    (void)xvisual_info;
}

u64 rmj_time_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (u64)ts.tv_sec * 1000000000ULL + (u64)ts.tv_nsec;
}

f64 rmj_time_sec(void) {
    return (f64)rmj_time_ns() * 1e-9;
}

void rmj_sleep_ms(u32 ms) {
    struct timespec req;
    req.tv_sec = (time_t)(ms / 1000U);
    req.tv_nsec = (long)(ms % 1000U) * 1000000L;
    nanosleep(&req, NULL);
}

u32 rmj_cpu_count(void) {
    long n = sysconf(_SC_NPROCESSORS_ONLN);
    return (n > 0) ? (u32)n : 1U;
}
