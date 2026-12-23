#include "ramanuj/core/log.h"
#include "ramanuj/core/platform.h"

#include <stdarg.h>
#include <stdatomic.h>
#include <stdio.h>

typedef struct rmj_log_state {
    rmj_mutex lock;
    rmj_cond sink_idle;
    _Atomic bool initialized;
    rmj_log_level min_level;
    rmj_log_sink_fn sink;
    void* sink_user;
    rmj_u32 active_sinks;
} rmj_log_state;

static rmj_log_state g_log = {
    .min_level = RMJ_LOG_INFO
};

static const char* const g_level_names[] = {
    "TRACE", "DEBUG", "INFO ", "WARN ", "ERROR", "FATAL", "OFF  "
};

const char* rmj_result_str(rmj_result r) {
    switch (r) {
        case RMJ_OK:                      return "RMJ_OK";
        case RMJ_ERR_INVALID_ARG:         return "RMJ_ERR_INVALID_ARG";
        case RMJ_ERR_OUT_OF_MEMORY:       return "RMJ_ERR_OUT_OF_MEMORY";
        case RMJ_ERR_BUDGET_EXCEEDED:     return "RMJ_ERR_BUDGET_EXCEEDED";
        case RMJ_ERR_INVALID_HANDLE:      return "RMJ_ERR_INVALID_HANDLE";
        case RMJ_ERR_STALE_HANDLE:        return "RMJ_ERR_STALE_HANDLE";
        case RMJ_ERR_CAPACITY:            return "RMJ_ERR_CAPACITY";
        case RMJ_ERR_NOT_FOUND:           return "RMJ_ERR_NOT_FOUND";
        case RMJ_ERR_IO:                  return "RMJ_ERR_IO";
        case RMJ_ERR_CORRUPT_DATA:        return "RMJ_ERR_CORRUPT_DATA";
        case RMJ_ERR_UNSUPPORTED_VERSION: return "RMJ_ERR_UNSUPPORTED_VERSION";
        case RMJ_ERR_CAPABILITY_MISSING:  return "RMJ_ERR_CAPABILITY_MISSING";
        case RMJ_ERR_INVALID_STATE:       return "RMJ_ERR_INVALID_STATE";
        case RMJ_ERR_INTERNAL:            return "RMJ_ERR_INTERNAL";
        default:                          return "RMJ_ERR_UNKNOWN";
    }
}

rmj_result rmj_log_init(void) {
    if (atomic_load_explicit(&g_log.initialized, memory_order_acquire)) return RMJ_OK;
    rmj_result r = rmj_mutex_init(&g_log.lock);
    if (!rmj_result_is_ok(r)) return r;
    r = rmj_cond_init(&g_log.sink_idle);
    if (!rmj_result_is_ok(r)) {
        rmj_mutex_destroy(&g_log.lock);
        return r;
    }
    g_log.active_sinks = 0U;
    atomic_store_explicit(&g_log.initialized, true, memory_order_release);
    return RMJ_OK;
}

void rmj_log_shutdown(void) {
    if (!atomic_load_explicit(&g_log.initialized, memory_order_acquire)) return;
    rmj_mutex_lock(&g_log.lock);
    g_log.sink = NULL;
    g_log.sink_user = NULL;
    while (g_log.active_sinks > 0U) {
        rmj_cond_wait(&g_log.sink_idle, &g_log.lock);
    }
    atomic_store_explicit(&g_log.initialized, false, memory_order_release);
    g_log.min_level = RMJ_LOG_INFO;
    rmj_mutex_unlock(&g_log.lock);
    rmj_cond_destroy(&g_log.sink_idle);
    rmj_mutex_destroy(&g_log.lock);
}

void rmj_log_set_level(rmj_log_level level) {
    if (atomic_load_explicit(&g_log.initialized, memory_order_acquire)) rmj_mutex_lock(&g_log.lock);
    g_log.min_level = level;
    if (atomic_load_explicit(&g_log.initialized, memory_order_acquire)) rmj_mutex_unlock(&g_log.lock);
}

rmj_log_level rmj_log_get_level(void) {
    bool init = atomic_load_explicit(&g_log.initialized, memory_order_acquire);
    if (init) rmj_mutex_lock(&g_log.lock);
    rmj_log_level lvl = g_log.min_level;
    if (init) rmj_mutex_unlock(&g_log.lock);
    return lvl;
}

void rmj_log_set_sink(rmj_log_sink_fn sink, void* user_data) {
    bool init = atomic_load_explicit(&g_log.initialized, memory_order_acquire);
    if (init) rmj_mutex_lock(&g_log.lock);
    g_log.sink = sink;
    g_log.sink_user = user_data;
    if (init) {
        while (g_log.active_sinks > 0U) {
            rmj_cond_wait(&g_log.sink_idle, &g_log.lock);
        }
        rmj_mutex_unlock(&g_log.lock);
    }
}

void rmj_log_write(rmj_log_level level, const char* category, const char* fmt, ...) {
    if (!fmt || (rmj_u32)level >= (rmj_u32)RMJ_LOG_OFF) return;

    rmj_log_sink_fn sink = NULL;
    void* sink_user = NULL;
    rmj_log_level min_lvl = RMJ_LOG_INFO;
    bool init = atomic_load_explicit(&g_log.initialized, memory_order_acquire);

    if (init) {
        rmj_mutex_lock(&g_log.lock);
        min_lvl = g_log.min_level;
        if ((int)level >= (int)min_lvl && g_log.sink) {
            sink = g_log.sink;
            sink_user = g_log.sink_user;
            g_log.active_sinks++;
        }
        rmj_mutex_unlock(&g_log.lock);
    } else {
        min_lvl = g_log.min_level;
    }

    if ((int)level < (int)min_lvl) return;

    char msg[1024];
    va_list args;
    va_start(args, fmt);
    int wn = vsnprintf(msg, sizeof(msg), fmt, args);
    va_end(args);
    if (wn >= (int)sizeof(msg)) {
        msg[sizeof(msg) - 4U] = '.';
        msg[sizeof(msg) - 3U] = '.';
        msg[sizeof(msg) - 2U] = '.';
        msg[sizeof(msg) - 1U] = '\0';
    }

    const rmj_u64 ts = rmj_platform_time_ns();
    const char* cat = category ? category : "core";

    if (sink) {
        sink(level, ts, cat, msg, sink_user);
        if (init) {
            rmj_mutex_lock(&g_log.lock);
            if (g_log.active_sinks > 0U) g_log.active_sinks--;
            if (g_log.active_sinks == 0U) rmj_cond_broadcast(&g_log.sink_idle);
            rmj_mutex_unlock(&g_log.lock);
        }
        return;
    }

    if (init) rmj_mutex_lock(&g_log.lock);
    (void)fprintf(stderr, "[%llu.%03llums] [%s] [%-10s] %s\n",
                  (unsigned long long)(ts / 1000000ULL),
                  (unsigned long long)((ts / 1000ULL) % 1000ULL),
                  g_level_names[level], cat, msg);
    if (level == RMJ_LOG_FATAL) (void)fflush(stderr);
    if (init) rmj_mutex_unlock(&g_log.lock);
}
