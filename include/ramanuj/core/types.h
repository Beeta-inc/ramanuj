#ifndef RAMANUJ_CORE_TYPES_H
#define RAMANUJ_CORE_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RMJ_API_VERSION_MAJOR 0U
#define RMJ_API_VERSION_MINOR 1U
#define RMJ_API_VERSION_PATCH 0U

#if defined(__GNUC__) || defined(__clang__)
#  define RMJ_API __attribute__((visibility("default")))
#else
#  define RMJ_API
#endif

typedef uint8_t   rmj_u8;
typedef uint16_t  rmj_u16;
typedef uint32_t  rmj_u32;
typedef uint64_t  rmj_u64;
typedef int8_t    rmj_i8;
typedef int16_t   rmj_i16;
typedef int32_t   rmj_i32;
typedef int64_t   rmj_i64;
typedef float     rmj_f32;
typedef double    rmj_f64;
typedef size_t    rmj_usize;
typedef ptrdiff_t rmj_isize;

#define RMJ_ARRAY_COUNT(a) (sizeof(a) / sizeof((a)[0]))
#define RMJ_MIN(a, b)      ((a) < (b) ? (a) : (b))
#define RMJ_MAX(a, b)      ((a) > (b) ? (a) : (b))
#define RMJ_CLAMP(x, lo, hi) ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))
#define RMJ_IS_POW2(x)     (((x) != 0U) && (((x) & ((x) - 1U)) == 0U))
#define RMJ_ALIGN_UP(x, a) (((rmj_u64)(x) + ((rmj_u64)(a) - 1ULL)) & ~((rmj_u64)(a) - 1ULL))

static inline bool rmj_mul_size_checked(rmj_usize count, rmj_usize elem_size, rmj_usize* out_bytes) {
    if (elem_size != 0U && count > SIZE_MAX / elem_size) return false;
    if (out_bytes) *out_bytes = count * elem_size;
    return true;
}

/* Initialize an extensible public descriptor struct with struct_size = sizeof(T) */
#define RMJ_DESC_INIT(Type) { .struct_size = (rmj_u32)sizeof(Type) }

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_CORE_TYPES_H */
