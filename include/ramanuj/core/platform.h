#ifndef RAMANUJ_CORE_PLATFORM_H
#define RAMANUJ_CORE_PLATFORM_H

#include "result.h"
#ifndef __cplusplus
#  include <stdalign.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Platform primitives with OS-specific headers confined strictly inside
 * src/platform/<os>/.
 */

/* Opaque fixed-size aligned storage so mutex/condvar require no heap bootstrap. */
typedef struct rmj_mutex {
    alignas(16) rmj_u8 storage[64];
} rmj_mutex;

typedef struct rmj_cond {
    alignas(16) rmj_u8 storage[64];
} rmj_cond;

/* Non-copyable / non-movable while thread is running; caller owns until joined. */
typedef struct rmj_thread {
    alignas(8) rmj_u8 storage[48];
} rmj_thread;

typedef void (*rmj_thread_fn)(void* user_data);

/*
 * Raw OS aligned allocation (used exclusively by rmj_core allocator backends).
 * alignment must be a power of two >= sizeof(void*).
 * Returns NULL on failure or zero size.
 */
RMJ_API void* rmj_platform_aligned_alloc(rmj_usize size, rmj_usize alignment);
RMJ_API void  rmj_platform_aligned_free(void* ptr);

/* Monotonic high-resolution clock in nanoseconds. Thread-safe. */
RMJ_API rmj_u64 rmj_platform_time_ns(void);

/* Logical CPU core count (>= 1). Thread-safe. */
RMJ_API rmj_u32 rmj_platform_cpu_count(void);

/* Sleep for at least ms milliseconds. */
RMJ_API void rmj_platform_sleep_ms(rmj_u32 ms);

/* Mutex lifecycle & locking. Caller owns rmj_mutex storage. */
RMJ_API rmj_result rmj_mutex_init(rmj_mutex* m);
RMJ_API void       rmj_mutex_destroy(rmj_mutex* m);
RMJ_API void       rmj_mutex_lock(rmj_mutex* m);
RMJ_API void       rmj_mutex_unlock(rmj_mutex* m);

/* Condition variable lifecycle & synchronization. Caller owns rmj_cond storage. */
RMJ_API rmj_result rmj_cond_init(rmj_cond* c);
RMJ_API void       rmj_cond_destroy(rmj_cond* c);
RMJ_API void       rmj_cond_wait(rmj_cond* c, rmj_mutex* m);
/* Wait up to timeout_ns nanoseconds (monotonic). Returns true if signaled, false on timeout. */
RMJ_API bool       rmj_cond_wait_timeout_ns(rmj_cond* c, rmj_mutex* m, rmj_u64 timeout_ns);
RMJ_API void       rmj_cond_signal(rmj_cond* c);
RMJ_API void       rmj_cond_broadcast(rmj_cond* c);

/* Reader-writer lock (opaque aligned storage). */
typedef struct rmj_rwlock {
    alignas(16) rmj_u8 storage[64];
} rmj_rwlock;

RMJ_API rmj_result rmj_rwlock_init(rmj_rwlock* rw);
RMJ_API void       rmj_rwlock_destroy(rmj_rwlock* rw);
RMJ_API void       rmj_rwlock_read_lock(rmj_rwlock* rw);
RMJ_API void       rmj_rwlock_read_unlock(rmj_rwlock* rw);
RMJ_API void       rmj_rwlock_write_lock(rmj_rwlock* rw);
RMJ_API void       rmj_rwlock_write_unlock(rmj_rwlock* rw);

/* Virtual memory reserve/commit/decommit/release for huge growable arenas and paging. */
RMJ_API rmj_usize rmj_platform_page_size(void);
RMJ_API void*     rmj_vm_reserve(rmj_usize size);
RMJ_API bool      rmj_vm_commit(void* ptr, rmj_usize size);
RMJ_API bool      rmj_vm_decommit(void* ptr, rmj_usize size);
RMJ_API void      rmj_vm_release(void* ptr, rmj_usize size);

/* Dynamic shared library loader for gameplay module hot-reload. */
typedef struct rmj_dynlib {
    void* handle;
} rmj_dynlib;

RMJ_API rmj_result rmj_dynlib_open(const char* path, rmj_dynlib* out_lib);
RMJ_API void*      rmj_dynlib_symbol(rmj_dynlib lib, const char* symbol_name);
RMJ_API void       rmj_dynlib_close(rmj_dynlib* lib);

/* Thread creation & join. Caller owns rmj_thread handle until joined. */
RMJ_API rmj_result rmj_thread_create(rmj_thread* t, rmj_thread_fn fn, void* user_data);
RMJ_API rmj_result rmj_thread_join(rmj_thread* t);

/*
 * Atomically write data to filepath via unique temp file in same directory,
 * fsync, close, and rename. Removes temp file on any failure.
 */
RMJ_API rmj_result rmj_platform_write_file_atomic(const char* filepath, const void* data, rmj_usize size);

/* Recursively create directories (succeeds if directory already exists). */
RMJ_API rmj_result rmj_platform_mkdir_p(const char* dirpath);

/*
 * Read entire binary file into caller-owned buffer allocated via rmj_alloc_aligned
 * (class RMJ_ALLOC_SCRATCH, tag RMJ_MEM_CORE). Caller frees with rmj_free_aligned.
 */
RMJ_API rmj_result rmj_platform_read_file_all(
    const char* filepath,
    rmj_usize max_bytes,
    rmj_u8** out_data,
    rmj_usize* out_size
);

/*
 * Platform-neutral directory enumeration (skips ".", "..", symlinks, non-regular/non-dir
 * entries, and paths exceeding the platform buffer limit).
 * rmj_dir_entry::name is only valid for the duration of the visit_fn callback.
 */
typedef struct rmj_dir_entry {
    const char* name;
    bool        is_dir;
    rmj_u64     size_bytes;
    rmj_u64     mtime_ns;
} rmj_dir_entry;

/* Return false from callback to stop iteration early. */
typedef bool (*rmj_dir_visit_fn)(const rmj_dir_entry* entry, void* user_data);

RMJ_API rmj_result rmj_platform_list_dir(
    const char* dirpath,
    rmj_dir_visit_fn visit_fn,
    void* user_data
);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_CORE_PLATFORM_H */
