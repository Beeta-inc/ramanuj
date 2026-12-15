#include "ramanuj/core/log.h"
#include <stdarg.h>
#include <stdio.h>
#include <time.h>

static rmj_log_level g_log_level = RMJ_LOG_INFO;

void rmj_log_set_level(rmj_log_level level) {
    g_log_level = level;
}

rmj_log_level rmj_log_get_level(void) {
    return g_log_level;
}

void rmj_log_write(rmj_log_level level, const char* subsys, const char* fmt, ...) {
    if (level < g_log_level) return;

    static const char* level_names[] = {
        "TRACE", "DEBUG", "INFO ", "WARN ", "ERROR"
    };
    const char* lname = (level <= RMJ_LOG_ERROR) ? level_names[level] : "INFO ";

    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);

    FILE* out = (level >= RMJ_LOG_WARN) ? stderr : stdout;
    fprintf(out, "[%4ld.%03ld] [%s] [%-7s] ",
            (long)ts.tv_sec, ts.tv_nsec / 1000000L,
            lname, subsys ? subsys : "core");

    va_list args;
    va_start(args, fmt);
    vfprintf(out, fmt, args);
    va_end(args);

    fputc('\n', out);
}
