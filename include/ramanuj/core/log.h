#ifndef RAMANUJ_CORE_LOG_H
#define RAMANUJ_CORE_LOG_H

#include "result.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum rmj_log_level {
    RMJ_LOG_TRACE = 0,
    RMJ_LOG_DEBUG,
    RMJ_LOG_INFO,
    RMJ_LOG_WARN,
    RMJ_LOG_ERROR,
    RMJ_LOG_FATAL,
    RMJ_LOG_OFF
} rmj_log_level;

typedef void (*rmj_log_sink_fn)(
    rmj_log_level level,
    rmj_u64 timestamp_ns,
    const char* category,
    const char* message,
    void* user_data
);

/* Initialize/shutdown thread-safe logger state. Safe to call log functions before init (falls back to stderr). */
RMJ_API rmj_result rmj_log_init(void);
RMJ_API void       rmj_log_shutdown(void);

RMJ_API void rmj_log_set_level(rmj_log_level level);
RMJ_API rmj_log_level rmj_log_get_level(void);

/* Custom sink receives formatted message (borrowed pointer valid only during callback). Pass NULL to restore stderr. */
RMJ_API void rmj_log_set_sink(rmj_log_sink_fn sink, void* user_data);

#if defined(__GNUC__) || defined(__clang__)
#  define RMJ_PRINTF_FMT(f, a) __attribute__((format(printf, f, a)))
#else
#  define RMJ_PRINTF_FMT(f, a)
#endif

RMJ_API void rmj_log_write(rmj_log_level level, const char* category, const char* fmt, ...) RMJ_PRINTF_FMT(3, 4);

#define RMJ_LOGT(cat, ...) rmj_log_write(RMJ_LOG_TRACE, (cat), __VA_ARGS__)
#define RMJ_LOGD(cat, ...) rmj_log_write(RMJ_LOG_DEBUG, (cat), __VA_ARGS__)
#define RMJ_LOGI(cat, ...) rmj_log_write(RMJ_LOG_INFO,  (cat), __VA_ARGS__)
#define RMJ_LOGW(cat, ...) rmj_log_write(RMJ_LOG_WARN,  (cat), __VA_ARGS__)
#define RMJ_LOGE(cat, ...) rmj_log_write(RMJ_LOG_ERROR, (cat), __VA_ARGS__)
#define RMJ_LOGF(cat, ...) rmj_log_write(RMJ_LOG_FATAL, (cat), __VA_ARGS__)

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_CORE_LOG_H */
