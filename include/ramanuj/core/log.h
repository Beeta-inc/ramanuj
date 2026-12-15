#ifndef RAMANUJ_CORE_LOG_H
#define RAMANUJ_CORE_LOG_H

#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum rmj_log_level {
    RMJ_LOG_TRACE = 0,
    RMJ_LOG_DEBUG = 1,
    RMJ_LOG_INFO  = 2,
    RMJ_LOG_WARN  = 3,
    RMJ_LOG_ERROR = 4
} rmj_log_level;

void rmj_log_set_level(rmj_log_level level);
rmj_log_level rmj_log_get_level(void);
void rmj_log_write(rmj_log_level level, const char* subsys, const char* fmt, ...);

#define RMJ_LOGT(subsys, ...) rmj_log_write(RMJ_LOG_TRACE, (subsys), __VA_ARGS__)
#define RMJ_LOGD(subsys, ...) rmj_log_write(RMJ_LOG_DEBUG, (subsys), __VA_ARGS__)
#define RMJ_LOGI(subsys, ...) rmj_log_write(RMJ_LOG_INFO,  (subsys), __VA_ARGS__)
#define RMJ_LOGW(subsys, ...) rmj_log_write(RMJ_LOG_WARN,  (subsys), __VA_ARGS__)
#define RMJ_LOGE(subsys, ...) rmj_log_write(RMJ_LOG_ERROR, (subsys), __VA_ARGS__)

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_CORE_LOG_H */
