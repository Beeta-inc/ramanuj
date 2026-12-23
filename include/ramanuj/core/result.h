#ifndef RAMANUJ_CORE_RESULT_H
#define RAMANUJ_CORE_RESULT_H

#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Machine-readable status codes returned by fallible public rmj_ functions.
 * Per architecture/03_public_c_api.md: no silent success on failure.
 */
typedef enum rmj_result {
    RMJ_OK = 0,
    RMJ_ERR_INVALID_ARG = 1,
    RMJ_ERR_OUT_OF_MEMORY = 2,
    RMJ_ERR_BUDGET_EXCEEDED = 3,
    RMJ_ERR_INVALID_HANDLE = 4,
    RMJ_ERR_STALE_HANDLE = 5,
    RMJ_ERR_CAPACITY = 6,
    RMJ_ERR_NOT_FOUND = 7,
    RMJ_ERR_IO = 8,
    RMJ_ERR_CORRUPT_DATA = 9,
    RMJ_ERR_UNSUPPORTED_VERSION = 10,
    RMJ_ERR_CAPABILITY_MISSING = 11,
    RMJ_ERR_INVALID_STATE = 12,
    RMJ_ERR_INTERNAL = 13
} rmj_result;

static inline bool rmj_result_is_ok(rmj_result r) {
    return r == RMJ_OK;
}

/* Returns a static, null-terminated human-readable name for any rmj_result. */
RMJ_API const char* rmj_result_str(rmj_result r);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_CORE_RESULT_H */
