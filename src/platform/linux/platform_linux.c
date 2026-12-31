#ifndef _GNU_SOURCE
#  define _GNU_SOURCE
#endif
#include "ramanuj/core/platform.h"
#include "ramanuj/core/alloc.h"

#include <dirent.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

typedef struct rmj_linux_thread_impl {
    pthread_t handle;
    rmj_thread_fn fn;
    void* user_data;
    bool active;
} rmj_linux_thread_impl;

_Static_assert(sizeof(pthread_mutex_t) <= sizeof(((rmj_mutex*)0)->storage),
               "rmj_mutex storage too small for pthread_mutex_t");
_Static_assert(_Alignof(pthread_mutex_t) <= _Alignof(rmj_mutex),
               "rmj_mutex alignment too weak for pthread_mutex_t");
_Static_assert(sizeof(pthread_cond_t) <= sizeof(((rmj_cond*)0)->storage),
               "rmj_cond storage too small for pthread_cond_t");
_Static_assert(_Alignof(pthread_cond_t) <= _Alignof(rmj_cond),
               "rmj_cond alignment too weak for pthread_cond_t");
_Static_assert(sizeof(rmj_linux_thread_impl) <= sizeof(((rmj_thread*)0)->storage),
               "rmj_thread storage too small for rmj_linux_thread_impl");
_Static_assert(_Alignof(rmj_linux_thread_impl) <= _Alignof(rmj_thread),
               "rmj_thread alignment too weak for rmj_linux_thread_impl");

static void* rmj_linux_thread_entry(void* arg) {
    rmj_linux_thread_impl* impl = (rmj_linux_thread_impl*)arg;
    impl->fn(impl->user_data);
    return NULL;
}

void* rmj_platform_aligned_alloc(rmj_usize size, rmj_usize alignment) {
    if (size == 0U || !RMJ_IS_POW2(alignment) || alignment > RMJ_MAX_ALLOC_ALIGN) {
        return NULL;
    }
    rmj_usize eff_align = alignment < sizeof(void*) ? sizeof(void*) : alignment;
    void* ptr = NULL;
    if (posix_memalign(&ptr, eff_align, size) != 0) {
        return NULL;
    }
    return ptr;
}

void rmj_platform_aligned_free(void* ptr) {
    free(ptr);
}

rmj_u64 rmj_platform_time_ns(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        return 0U;
    }
    return (rmj_u64)ts.tv_sec * 1000000000ULL + (rmj_u64)ts.tv_nsec;
}

rmj_u32 rmj_platform_cpu_count(void) {
    long n = sysconf(_SC_NPROCESSORS_ONLN);
    return (n > 0) ? (rmj_u32)n : 1U;
}

void rmj_platform_sleep_ms(rmj_u32 ms) {
    struct timespec req;
    req.tv_sec = (time_t)(ms / 1000U);
    req.tv_nsec = (long)((ms % 1000U) * 1000000U);
    while (nanosleep(&req, &req) == -1 && errno == EINTR) {
        /* Interrupted by signal; continue sleeping remaining time */
    }
}

rmj_result rmj_mutex_init(rmj_mutex* m) {
    if (!m) return RMJ_ERR_INVALID_ARG;
    pthread_mutex_t* pm = (pthread_mutex_t*)(void*)m->storage;
#ifndef NDEBUG
    pthread_mutexattr_t attr;
    if (pthread_mutexattr_init(&attr) != 0) return RMJ_ERR_INTERNAL;
    (void)pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_ERRORCHECK);
    int rc = pthread_mutex_init(pm, &attr);
    (void)pthread_mutexattr_destroy(&attr);
    return (rc == 0) ? RMJ_OK : RMJ_ERR_INTERNAL;
#else
    return (pthread_mutex_init(pm, NULL) == 0) ? RMJ_OK : RMJ_ERR_INTERNAL;
#endif
}

void rmj_mutex_destroy(rmj_mutex* m) {
    if (!m) return;
    pthread_mutex_t* pm = (pthread_mutex_t*)(void*)m->storage;
    (void)pthread_mutex_destroy(pm);
}

void rmj_mutex_lock(rmj_mutex* m) {
    if (!m) return;
    pthread_mutex_t* pm = (pthread_mutex_t*)(void*)m->storage;
    (void)pthread_mutex_lock(pm);
}

void rmj_mutex_unlock(rmj_mutex* m) {
    if (!m) return;
    pthread_mutex_t* pm = (pthread_mutex_t*)(void*)m->storage;
    (void)pthread_mutex_unlock(pm);
}

rmj_result rmj_cond_init(rmj_cond* c) {
    if (!c) return RMJ_ERR_INVALID_ARG;
    pthread_cond_t* pc = (pthread_cond_t*)(void*)c->storage;
    pthread_condattr_t attr;
    if (pthread_condattr_init(&attr) != 0) return RMJ_ERR_INTERNAL;
    (void)pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
    int rc = pthread_cond_init(pc, &attr);
    (void)pthread_condattr_destroy(&attr);
    return (rc == 0) ? RMJ_OK : RMJ_ERR_INTERNAL;
}

void rmj_cond_destroy(rmj_cond* c) {
    if (!c) return;
    pthread_cond_t* pc = (pthread_cond_t*)(void*)c->storage;
    (void)pthread_cond_destroy(pc);
}

void rmj_cond_wait(rmj_cond* c, rmj_mutex* m) {
    if (!c || !m) return;
    pthread_cond_t* pc = (pthread_cond_t*)(void*)c->storage;
    pthread_mutex_t* pm = (pthread_mutex_t*)(void*)m->storage;
    (void)pthread_cond_wait(pc, pm);
}

bool rmj_cond_wait_timeout_ns(rmj_cond* c, rmj_mutex* m, rmj_u64 timeout_ns) {
    if (!c || !m) return false;
    pthread_cond_t* pc = (pthread_cond_t*)(void*)c->storage;
    pthread_mutex_t* pm = (pthread_mutex_t*)(void*)m->storage;
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return false;
    rmj_u64 add_sec = timeout_ns / 1000000000ULL;
    rmj_u64 add_nsec = timeout_ns % 1000000000ULL;
    time_t max_sec = (time_t)((~(rmj_u64)0) >> 1);
    if (add_sec > (rmj_u64)(max_sec - ts.tv_sec)) {
        ts.tv_sec = max_sec;
        ts.tv_nsec = 999999999L;
    } else {
        ts.tv_sec += (time_t)add_sec;
        ts.tv_nsec += (long)add_nsec;
        if (ts.tv_nsec >= 1000000000L) {
            if (ts.tv_sec < max_sec) {
                ts.tv_sec += 1;
                ts.tv_nsec -= 1000000000L;
            } else {
                ts.tv_nsec = 999999999L;
            }
        }
    }
    int rc = pthread_cond_timedwait(pc, pm, &ts);
    return (rc == 0);
}

void rmj_cond_signal(rmj_cond* c) {
    if (!c) return;
    pthread_cond_t* pc = (pthread_cond_t*)(void*)c->storage;
    (void)pthread_cond_signal(pc);
}

void rmj_cond_broadcast(rmj_cond* c) {
    if (!c) return;
    pthread_cond_t* pc = (pthread_cond_t*)(void*)c->storage;
    (void)pthread_cond_broadcast(pc);
}

_Static_assert(sizeof(pthread_rwlock_t) <= sizeof(((rmj_rwlock*)0)->storage),
               "rmj_rwlock storage too small for pthread_rwlock_t");
_Static_assert(_Alignof(pthread_rwlock_t) <= _Alignof(rmj_rwlock),
               "rmj_rwlock alignment too weak for pthread_rwlock_t");

rmj_result rmj_rwlock_init(rmj_rwlock* rw) {
    if (!rw) return RMJ_ERR_INVALID_ARG;
    pthread_rwlock_t* prw = (pthread_rwlock_t*)(void*)rw->storage;
    return (pthread_rwlock_init(prw, NULL) == 0) ? RMJ_OK : RMJ_ERR_INTERNAL;
}

void rmj_rwlock_destroy(rmj_rwlock* rw) {
    if (!rw) return;
    pthread_rwlock_t* prw = (pthread_rwlock_t*)(void*)rw->storage;
    (void)pthread_rwlock_destroy(prw);
}

void rmj_rwlock_read_lock(rmj_rwlock* rw) {
    if (!rw) return;
    pthread_rwlock_t* prw = (pthread_rwlock_t*)(void*)rw->storage;
    (void)pthread_rwlock_rdlock(prw);
}

void rmj_rwlock_read_unlock(rmj_rwlock* rw) {
    if (!rw) return;
    pthread_rwlock_t* prw = (pthread_rwlock_t*)(void*)rw->storage;
    (void)pthread_rwlock_unlock(prw);
}

void rmj_rwlock_write_lock(rmj_rwlock* rw) {
    if (!rw) return;
    pthread_rwlock_t* prw = (pthread_rwlock_t*)(void*)rw->storage;
    (void)pthread_rwlock_wrlock(prw);
}

void rmj_rwlock_write_unlock(rmj_rwlock* rw) {
    if (!rw) return;
    pthread_rwlock_t* prw = (pthread_rwlock_t*)(void*)rw->storage;
    (void)pthread_rwlock_unlock(prw);
}

rmj_usize rmj_platform_page_size(void) {
    long ps = sysconf(_SC_PAGESIZE);
    return (ps > 0) ? (rmj_usize)ps : 4096U;
}

void* rmj_vm_reserve(rmj_usize size) {
    if (size == 0U) return NULL;
    void* p = mmap(NULL, size, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    return (p == MAP_FAILED) ? NULL : p;
}

bool rmj_vm_commit(void* ptr, rmj_usize size) {
    if (!ptr || size == 0U) return false;
    return mprotect(ptr, size, PROT_READ | PROT_WRITE) == 0;
}

bool rmj_vm_decommit(void* ptr, rmj_usize size) {
    if (!ptr || size == 0U) return false;
    (void)madvise(ptr, size, MADV_DONTNEED);
    return mprotect(ptr, size, PROT_NONE) == 0;
}

void rmj_vm_release(void* ptr, rmj_usize size) {
    if (!ptr || size == 0U) return;
    (void)munmap(ptr, size);
}

rmj_result rmj_dynlib_open(const char* path, rmj_dynlib* out_lib) {
    if (!path || !path[0] || !out_lib) return RMJ_ERR_INVALID_ARG;
    out_lib->handle = NULL;
    void* h = dlopen(path, RTLD_NOW | RTLD_LOCAL);
    if (!h) return RMJ_ERR_IO;
    out_lib->handle = h;
    return RMJ_OK;
}

void* rmj_dynlib_symbol(rmj_dynlib lib, const char* symbol_name) {
    if (!lib.handle || !symbol_name || !symbol_name[0]) return NULL;
    return dlsym(lib.handle, symbol_name);
}

void rmj_dynlib_close(rmj_dynlib* lib) {
    if (!lib || !lib->handle) return;
    (void)dlclose(lib->handle);
    lib->handle = NULL;
}

rmj_result rmj_thread_create(rmj_thread* t, rmj_thread_fn fn, void* user_data) {
    if (!t || !fn) return RMJ_ERR_INVALID_ARG;
    rmj_linux_thread_impl* impl = (rmj_linux_thread_impl*)(void*)t->storage;
    memset(impl, 0, sizeof(*impl));
    impl->fn = fn;
    impl->user_data = user_data;
    impl->active = true;

    if (pthread_create(&impl->handle, NULL, rmj_linux_thread_entry, impl) != 0) {
        impl->active = false;
        return RMJ_ERR_INTERNAL;
    }
    return RMJ_OK;
}

rmj_result rmj_thread_join(rmj_thread* t) {
    if (!t) return RMJ_ERR_INVALID_ARG;
    rmj_linux_thread_impl* impl = (rmj_linux_thread_impl*)(void*)t->storage;
    if (!impl->active) return RMJ_ERR_INVALID_STATE;
    int rc = pthread_join(impl->handle, NULL);
    if (rc != 0) return RMJ_ERR_INTERNAL;
    impl->active = false;
    return RMJ_OK;
}

static void fsync_parent_dir(const char* filepath) {
    rmj_usize len = strlen(filepath);
    if (len >= 1024U) return;
    char dir[1024];
    memcpy(dir, filepath, len + 1U);
    char* slash = strrchr(dir, '/');
    if (!slash) {
        dir[0] = '.';
        dir[1] = '\0';
    } else if (slash == dir) {
        dir[1] = '\0';
    } else {
        *slash = '\0';
    }
    int dfd = open(dir, O_RDONLY | O_DIRECTORY);
    if (dfd >= 0) {
        while (fsync(dfd) != 0 && errno == EINTR) {}
        (void)close(dfd);
    }
}

rmj_result rmj_platform_write_file_atomic(const char* filepath, const void* data, rmj_usize size) {
    if (!filepath || !filepath[0] || (size > 0U && !data)) {
        return RMJ_ERR_INVALID_ARG;
    }

    rmj_usize path_len = strlen(filepath);
    const char* suffix = ".tmp.XXXXXX";
    rmj_usize suf_len = strlen(suffix);
    if (path_len > SIZE_MAX - suf_len - 1U) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_usize need = path_len + suf_len + 1U;
    char stack_tmp[512];
    char* tmp_path = stack_tmp;
    bool heap_tmp = false;
    if (need > sizeof(stack_tmp)) {
        tmp_path = (char*)rmj_platform_aligned_alloc(need, 8U);
        if (!tmp_path) return RMJ_ERR_OUT_OF_MEMORY;
        heap_tmp = true;
    }
    memcpy(tmp_path, filepath, path_len);
    memcpy(tmp_path + path_len, suffix, suf_len + 1U);

    int fd = mkstemp(tmp_path);
    if (fd < 0) {
        if (heap_tmp) rmj_platform_aligned_free(tmp_path);
        return RMJ_ERR_IO;
    }

    rmj_result res = RMJ_OK;
    struct stat orig_st;
    if (stat(filepath, &orig_st) == 0 && S_ISREG(orig_st.st_mode)) {
        (void)fchmod(fd, orig_st.st_mode & 07777);
    }

    const rmj_u8* ptr = (const rmj_u8*)data;
    rmj_usize remaining = size;
    while (remaining > 0U) {
        ssize_t wrote = write(fd, ptr, remaining);
        if (wrote < 0) {
            if (errno == EINTR) continue;
            res = RMJ_ERR_IO;
            break;
        }
        if (wrote == 0) {
            res = RMJ_ERR_IO;
            break;
        }
        ptr += (rmj_usize)wrote;
        remaining -= (rmj_usize)wrote;
    }

    if (rmj_result_is_ok(res)) {
        while (fsync(fd) != 0) {
            if (errno == EINTR) continue;
            /* Some pseudo-filesystems return EINVAL/EROFS on fsync; treat real I/O errors as failure */
            if (errno != EINVAL && errno != EROFS) {
                res = RMJ_ERR_IO;
            }
            break;
        }
    }

    if (close(fd) != 0 && rmj_result_is_ok(res)) {
        res = RMJ_ERR_IO;
    }

    if (rmj_result_is_ok(res)) {
        if (rename(tmp_path, filepath) != 0) {
            res = RMJ_ERR_IO;
        } else {
            fsync_parent_dir(filepath);
        }
    }

    if (!rmj_result_is_ok(res)) {
        (void)unlink(tmp_path);
    }

    if (heap_tmp) rmj_platform_aligned_free(tmp_path);
    return res;
}

rmj_result rmj_platform_mkdir_p(const char* dirpath) {
    if (!dirpath || !dirpath[0]) return RMJ_ERR_INVALID_ARG;
    rmj_usize len = strlen(dirpath);
    if (len >= 1024U) return RMJ_ERR_CAPACITY;
    char buf[1024];
    memcpy(buf, dirpath, len + 1U);
    while (len > 1U && buf[len - 1U] == '/') buf[--len] = '\0';

    for (char* p = buf + 1; *p; ++p) {
        if (*p == '/') {
            *p = '\0';
            if (mkdir(buf, 0755) != 0 && errno != EEXIST) {
                return RMJ_ERR_IO;
            }
            *p = '/';
        }
    }
    if (mkdir(buf, 0755) != 0 && errno != EEXIST) {
        return RMJ_ERR_IO;
    }
    struct stat st;
    if (stat(buf, &st) != 0 || !S_ISDIR(st.st_mode)) {
        return RMJ_ERR_IO;
    }
    return RMJ_OK;
}

rmj_result rmj_platform_read_file_all(
    const char* filepath,
    rmj_usize max_bytes,
    rmj_u8** out_data,
    rmj_usize* out_size
) {
    if (!filepath || !filepath[0] || !out_data || !out_size || max_bytes == 0U) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_data = NULL;
    *out_size = 0U;

    FILE* f = fopen(filepath, "rb");
    if (!f) return (errno == ENOENT) ? RMJ_ERR_NOT_FOUND : RMJ_ERR_IO;
    struct stat st;
    if (fstat(fileno(f), &st) != 0 || !S_ISREG(st.st_mode)) {
        fclose(f);
        return RMJ_ERR_IO;
    }
    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return RMJ_ERR_IO; }
    long sz = ftell(f);
    if (sz < 0) { fclose(f); return RMJ_ERR_IO; }
    if ((rmj_usize)sz > max_bytes) { fclose(f); return RMJ_ERR_CAPACITY; }
    if (fseek(f, 0, SEEK_SET) != 0) { fclose(f); return RMJ_ERR_IO; }

    rmj_usize usz = (rmj_usize)sz;
    if (usz == 0U) {
        fclose(f);
        return RMJ_OK;
    }
    rmj_u8* buf = (rmj_u8*)rmj_alloc_aligned(NULL, usz, 8U, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    if (!buf) { fclose(f); return RMJ_ERR_OUT_OF_MEMORY; }
    rmj_usize nread = fread(buf, 1U, usz, f);
    int ferr = ferror(f);
    fclose(f);
    if (ferr != 0 || nread != usz) {
        rmj_free_aligned(NULL, buf, usz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        return RMJ_ERR_IO;
    }
    *out_data = buf;
    *out_size = usz;
    return RMJ_OK;
}

rmj_result rmj_platform_list_dir(
    const char* dirpath,
    rmj_dir_visit_fn visit_fn,
    void* user_data
) {
    if (!dirpath || !dirpath[0] || !visit_fn) return RMJ_ERR_INVALID_ARG;
    DIR* dir = opendir(dirpath);
    if (!dir) return (errno == ENOENT) ? RMJ_ERR_NOT_FOUND : RMJ_ERR_IO;

    rmj_result res = RMJ_OK;
    struct dirent* ent;
    for (;;) {
        errno = 0;
        ent = readdir(dir);
        if (!ent) {
            if (errno != 0) res = RMJ_ERR_IO;
            break;
        }
        if (strcmp(ent->d_name, ".") == 0 || strcmp(ent->d_name, "..") == 0) {
            continue;
        }
        char full[1024];
        int n = snprintf(full, sizeof(full), "%s/%s", dirpath, ent->d_name);
        if (n <= 0 || (rmj_usize)n >= sizeof(full)) continue;
        struct stat st;
        if (lstat(full, &st) != 0) continue;
        if (!S_ISDIR(st.st_mode) && !S_ISREG(st.st_mode)) continue;

        rmj_dir_entry de;
        de.name = ent->d_name;
        de.is_dir = S_ISDIR(st.st_mode);
        de.size_bytes = S_ISREG(st.st_mode) && st.st_size >= 0 ? (rmj_u64)st.st_size : 0ULL;
        de.mtime_ns = 0ULL;
        if (st.st_mtim.tv_sec >= 0 && st.st_mtim.tv_nsec >= 0) {
            rmj_u64 sec = (rmj_u64)st.st_mtim.tv_sec;
            rmj_u64 nsec = (rmj_u64)st.st_mtim.tv_nsec;
            const rmj_u64 max_sec = UINT64_MAX / 1000000000ULL;
            if (sec > max_sec) {
                de.mtime_ns = UINT64_MAX;
            } else {
                rmj_u64 base = sec * 1000000000ULL;
                de.mtime_ns = (nsec > UINT64_MAX - base) ? UINT64_MAX : (base + nsec);
            }
        }
        if (!visit_fn(&de, user_data)) break;
    }
    closedir(dir);
    return res;
}
