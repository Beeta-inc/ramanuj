#include "ramanuj/core/log.h"
#include "ramanuj/core/platform.h"

#include <stdarg.h>
#include <stdio.h>

typedef struct rmj_log_state {
    rmj_mutex lock;
    bool initialized;
    rmj_log_level min_level;
    rmj_log_sink_fn sink;
    void* sink_user;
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
    if (g_log.initialized) return RMJ_OK;
    rmj_result r = rmj_mutex_init(&g_log.lock);
    if (!rmj_result_is_ok(r)) return r;
    g_log.initialized = true;
    return RMJ_OK;
}

void rmj_log_shutdown(void) {
    if (!g_log.initialized) return;
    g_log.sink = NULL;
    g_log.sink_user = NULL;
    g_log.initialized = false;
    rmj_mutex_destroy(&g_log.lock);
}

void rmj_log_set_level(rmj_log_level level) {
    if (g_log.initialized) rmj_mutex_lock(&g_log.lock);
    g_log.min_level = level;
    if (g_log.initialized) rmj_mutex_unlock(&g_log.lock);
}

rmj_log_level rmj_log_get_level(void) {
    if (g_log.initialized) rmj_mutex_lock(&g_log.lock);
    rmj_log_level lvl = g_log.min_level;
    if (g_log.initialized) rmj_mutex_unlock(&g_log.lock);
    return lvl;
}

void rmj_log_set_sink(rmj_log_sink_fn sink, void* user_data) {
    if (g_log.initialized) rmj_mutex_lock(&g_log.lock);
    g_log.sink = sink;
    g_log.sink_user = user_data;
    if (g_log.initialized) rmj_mutex_unlock(&g_log.lock);
}

void rmj_log_write(rmj_log_level level, const char* category, const char* fmt, ...) {
    if (!fmt || (rmj_u32)level >= (rmj_u32)RMJ_LOG_OFF) return;

    rmj_log_sink_fn sink = NULL;
    void* sink_user = NULL;
    rmj_log_level min_lvl = RMJ_LOG_INFO;

    if (g_log.initialized) {
        rmj_mutex_lock(&g_log.lock);
        min_lvl = g_log.min_level;
        sink = g_log.sink;
        sink_user = g_log.sink_user;
        rmj_mutex_unlock(&g_log.lock);
    } else {
        min_lvl = g_log.min_level;
    }

    if ((int)level < (int)min_lvl) return;

    char msg[1024];
    va_list args;
    va_start(args, fmt);
    (void)vsnprintf(msg, sizeof(msg), fmt, args);
    va_end(args);

    const rmj_u64 ts = rmj_platform_time_ns();
    const char* cat = category ? category : "core";

    if (sink) {
        sink(level, ts, cat, msg, sink_user);
        return;
    }

    if (g_log.initialized) rmj_mutex_lock(&g_log.lock);
    (void)fprintf(stderr, "[%llu.%03llu] [%s] [%-10s] %s\n",
                  (unsigned long long)(ts / 1000000ULL),
                  (unsigned long long)((ts / 1000ULL) % 1000ULL),
                  g_level_names[level], cat, msg);
    if (g_log.initialized) rmj_mutex_unlock(&g_log.lock);
}
