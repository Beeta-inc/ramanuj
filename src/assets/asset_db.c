#include "ramanuj/assets/asset_db.h"
#include "ramanuj/core/platform.h"
#include "ramanuj/serialize/codec.h"
#include "ramanuj/serialize/reflect.h"

#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#define RMJ_DDC_MAX_ENTRY_BYTES (128U * 1024U * 1024U)
#define RMJ_DDC_MAX_INDEX       2048U
#define RMJ_DDC_PATH_CAP        512U
#define RMJ_ASSET_DB_MAX_BYTES  (32U * 1024U * 1024U)

static void copy_cstr(char* dst, rmj_usize cap, const char* src) {
    if (!dst || cap == 0U) return;
    if (!src) { dst[0] = '\0'; return; }
    rmj_usize n = strlen(src);
    if (n >= cap) n = cap - 1U;
    memcpy(dst, src, n);
    dst[n] = '\0';
}

static rmj_u64 hash_mix_u64(rmj_u64 h, rmj_u64 v) {
    for (int i = 0; i < 8; ++i) {
        h ^= (v >> (i * 8)) & 0xFFULL;
        h *= 1099511628211ULL;
    }
    return h;
}

/* ============================================================================
 * 1. Derived-Data Cache (DDC)
 * ============================================================================ */

typedef struct ddc_entry {
    rmj_u64 key;
    rmj_u64 size;
    rmj_u64 last_used_ns;
    bool    active;
} ddc_entry;

struct rmj_ddc {
    const rmj_allocator* alloc;
    rmj_mutex            lock;
    char                 cache_dir[RMJ_DDC_PATH_CAP];
    rmj_u64              max_bytes;
    rmj_u64              clock_seq;
    rmj_ddc_stats        stats;
    ddc_entry            entries[RMJ_DDC_MAX_INDEX];
};

rmj_ddc_key rmj_ddc_compute_key(rmj_u64 source_hash, rmj_u32 cook_version,
                                rmj_u32 target_format, rmj_u64 settings_hash) {
    rmj_u64 h = 14695981039346656037ULL;
    h = hash_mix_u64(h, source_hash);
    h = hash_mix_u64(h, (rmj_u64)cook_version);
    h = hash_mix_u64(h, (rmj_u64)target_format);
    h = hash_mix_u64(h, settings_hash);
    return (rmj_ddc_key){ h ? h : 1ULL };
}

static bool ddc_make_paths(const rmj_ddc* ddc, rmj_ddc_key key,
                           char out_dir[RMJ_DDC_PATH_CAP], char out_file[RMJ_DDC_PATH_CAP]) {
    rmj_u32 bucket = (rmj_u32)(key.hash & 0xFFU);
    int dn = snprintf(out_dir, RMJ_DDC_PATH_CAP, "%s/%02x", ddc->cache_dir, bucket);
    if (dn <= 0 || (rmj_usize)dn >= RMJ_DDC_PATH_CAP) return false;
    int fn = snprintf(out_file, RMJ_DDC_PATH_CAP, "%s/%02x/%016llx.rmjddc",
                      ddc->cache_dir, bucket, (unsigned long long)key.hash);
    return fn > 0 && (rmj_usize)fn < RMJ_DDC_PATH_CAP;
}

static void ddc_untrack_locked(rmj_ddc* ddc, rmj_u64 key) {
    for (rmj_u32 i = 0U; i < RMJ_DDC_MAX_INDEX; ++i) {
        if (ddc->entries[i].active && ddc->entries[i].key == key) {
            if (ddc->stats.total_bytes_stored >= ddc->entries[i].size) {
                ddc->stats.total_bytes_stored -= ddc->entries[i].size;
            }
            if (ddc->stats.entry_count > 0U) ddc->stats.entry_count--;
            ddc->entries[i].active = false;
            return;
        }
    }
}

static bool entry_older_than(rmj_u64 ns_a, rmj_u64 key_a, rmj_u64 ns_b, rmj_u64 key_b) {
    return (ns_a < ns_b) || (ns_a == ns_b && key_a < key_b);
}

static void ddc_track_locked(rmj_ddc* ddc, rmj_u64 key, rmj_u64 size, rmj_u64 now_ns, bool is_scan) {
    rmj_i32 free_idx = -1;
    rmj_u32 oldest_idx = 0U;
    rmj_u64 oldest_ns = UINT64_MAX;
    rmj_u64 oldest_key = UINT64_MAX;
    bool have_active = false;
    for (rmj_u32 i = 0U; i < RMJ_DDC_MAX_INDEX; ++i) {
        if (ddc->entries[i].active && ddc->entries[i].key == key) {
            if (ddc->stats.total_bytes_stored >= ddc->entries[i].size) {
                ddc->stats.total_bytes_stored -= ddc->entries[i].size;
            }
            ddc->entries[i].size = size;
            ddc->entries[i].last_used_ns = now_ns;
            ddc->stats.total_bytes_stored += size;
            return;
        }
        if (!ddc->entries[i].active && free_idx < 0) free_idx = (rmj_i32)i;
        if (ddc->entries[i].active &&
            (!have_active || entry_older_than(ddc->entries[i].last_used_ns, ddc->entries[i].key,
                                              oldest_ns, oldest_key))) {
            have_active = true;
            oldest_ns = ddc->entries[i].last_used_ns;
            oldest_key = ddc->entries[i].key;
            oldest_idx = i;
        }
    }
    if (free_idx < 0 && is_scan && have_active &&
        !entry_older_than(oldest_ns, oldest_key, now_ns, key)) {
        /* Incoming scanned file is older than or equal to the oldest tracked entry: never evict newer files. */
        if (ddc->max_bytes > 0ULL) {
            char idir[RMJ_DDC_PATH_CAP], ifile[RMJ_DDC_PATH_CAP];
            if (ddc_make_paths(ddc, (rmj_ddc_key){ key }, idir, ifile)) {
                (void)remove(ifile);
            }
        }
        return;
    }
    rmj_u32 idx = (free_idx >= 0) ? (rmj_u32)free_idx : oldest_idx;
    if (ddc->entries[idx].active) {
        /* Only delete evicted files from disk when a byte budget is configured. */
        if (ddc->max_bytes > 0ULL) {
            char vdir[RMJ_DDC_PATH_CAP], vfile[RMJ_DDC_PATH_CAP];
            if (ddc_make_paths(ddc, (rmj_ddc_key){ ddc->entries[idx].key }, vdir, vfile)) {
                (void)remove(vfile);
            }
        }
        if (ddc->stats.total_bytes_stored >= ddc->entries[idx].size) {
            ddc->stats.total_bytes_stored -= ddc->entries[idx].size;
        }
    } else {
        ddc->stats.entry_count++;
    }
    ddc->entries[idx].active = true;
    ddc->entries[idx].key = key;
    ddc->entries[idx].size = size;
    ddc->entries[idx].last_used_ns = now_ns;
    ddc->stats.total_bytes_stored += size;
}

static void ddc_evict_locked(rmj_ddc* ddc, rmj_u64 incoming_size, rmj_u64 exclude_key) {
    if (ddc->max_bytes == 0ULL) return;
    while (ddc->stats.total_bytes_stored > 0ULL &&
           (incoming_size > ddc->max_bytes ||
            ddc->stats.total_bytes_stored > ddc->max_bytes - incoming_size)) {
        rmj_i32 victim = -1;
        rmj_u64 oldest_ns = UINT64_MAX;
        rmj_u64 oldest_key = UINT64_MAX;
        for (rmj_u32 i = 0U; i < RMJ_DDC_MAX_INDEX; ++i) {
            if (!ddc->entries[i].active) continue;
            if (exclude_key != 0ULL && ddc->entries[i].key == exclude_key) continue;
            if (victim < 0 || entry_older_than(ddc->entries[i].last_used_ns, ddc->entries[i].key,
                                               oldest_ns, oldest_key)) {
                oldest_ns = ddc->entries[i].last_used_ns;
                oldest_key = ddc->entries[i].key;
                victim = (rmj_i32)i;
            }
        }
        if (victim < 0) break;
        char dir[RMJ_DDC_PATH_CAP], file[RMJ_DDC_PATH_CAP];
        if (ddc_make_paths(ddc, (rmj_ddc_key){ ddc->entries[victim].key }, dir, file)) {
            (void)remove(file);
        }
        if (ddc->stats.total_bytes_stored >= ddc->entries[victim].size) {
            ddc->stats.total_bytes_stored -= ddc->entries[victim].size;
        }
        if (ddc->stats.entry_count > 0U) ddc->stats.entry_count--;
        ddc->entries[victim].active = false;
    }
}

typedef struct ddc_scan_ctx {
    rmj_ddc*   ddc;
    rmj_u32    bucket;
    rmj_result err;
    char       bucket_dir[RMJ_DDC_PATH_CAP];
} ddc_scan_ctx;

typedef struct ddc_root_scan_ctx {
    rmj_ddc*   ddc;
    rmj_result err;
} ddc_root_scan_ctx;

static bool hex_nibble_lower(char c, rmj_u32* out_n) {
    if (c >= '0' && c <= '9') { *out_n = (rmj_u32)(c - '0'); return true; }
    if (c >= 'a' && c <= 'f') { *out_n = (rmj_u32)(c - 'a' + 10); return true; }
    return false;
}

static bool parse_hex2_lower(const char* name, rmj_u32* out_bucket) {
    if (!name || strlen(name) != 2U) return false;
    rmj_u32 hi = 0U, lo = 0U;
    if (!hex_nibble_lower(name[0], &hi) || !hex_nibble_lower(name[1], &lo)) return false;
    *out_bucket = (hi << 4U) | lo;
    return true;
}

static bool parse_hex16_filename(const char* name, rmj_u32 expected_bucket, rmj_u64* out_key) {
    if (!name || strlen(name) != 23U) return false; /* 16 lowercase hex + ".rmjddc" (7) */
    if (strcmp(name + 16U, ".rmjddc") != 0) return false;
    rmj_u64 v = 0ULL;
    for (int i = 0; i < 16; ++i) {
        rmj_u32 d = 0U;
        if (!hex_nibble_lower(name[i], &d)) return false;
        v = (v << 4U) | (rmj_u64)d;
    }
    if (v == 0ULL || (v & 0xFFULL) != (rmj_u64)expected_bucket) return false;
    *out_key = v;
    return true;
}

static bool ddc_scan_file_cb(const rmj_dir_entry* entry, void* ud) {
    ddc_scan_ctx* ctx = (ddc_scan_ctx*)ud;
    if (!entry || entry->is_dir) return true;
    rmj_u64 key = 0ULL;
    if (!parse_hex16_filename(entry->name, ctx->bucket, &key)) return true;
    ddc_track_locked(ctx->ddc, key, entry->size_bytes, entry->mtime_ns, true);
    return true;
}

static bool ddc_scan_bucket_cb(const rmj_dir_entry* entry, void* ud) {
    ddc_root_scan_ctx* rctx = (ddc_root_scan_ctx*)ud;
    rmj_ddc* ddc = rctx->ddc;
    rmj_u32 bucket = 0U;
    if (!entry || !entry->is_dir || !parse_hex2_lower(entry->name, &bucket)) return true;
    ddc_scan_ctx ctx;
    ctx.ddc = ddc;
    ctx.bucket = bucket;
    ctx.err = RMJ_OK;
    int n = snprintf(ctx.bucket_dir, sizeof(ctx.bucket_dir), "%s/%s", ddc->cache_dir, entry->name);
    if (n <= 0 || (rmj_usize)n >= sizeof(ctx.bucket_dir)) return true;
    rmj_result lr = rmj_platform_list_dir(ctx.bucket_dir, ddc_scan_file_cb, &ctx);
    if (!rmj_result_is_ok(lr) && lr != RMJ_ERR_NOT_FOUND) {
        rctx->err = lr;
        return false;
    }
    return true;
}

rmj_result rmj_ddc_create(const rmj_ddc_desc* desc, rmj_ddc** out_ddc) {
    if (!desc || !out_ddc || desc->struct_size < sizeof(rmj_ddc_desc) ||
        !desc->cache_dir || !desc->cache_dir[0] ||
        strlen(desc->cache_dir) >= RMJ_DDC_PATH_CAP - 32U) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_ddc = NULL;
    rmj_result mr = rmj_platform_mkdir_p(desc->cache_dir);
    if (!rmj_result_is_ok(mr)) return mr;

    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_ddc* ddc = (rmj_ddc*)rmj_alloc_aligned(a, sizeof(*ddc), _Alignof(rmj_ddc),
                                               RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
    if (!ddc) return RMJ_ERR_OUT_OF_MEMORY;
    memset(ddc, 0, sizeof(*ddc));
    ddc->alloc = a;
    ddc->max_bytes = desc->max_bytes;
    copy_cstr(ddc->cache_dir, sizeof(ddc->cache_dir), desc->cache_dir);
    rmj_result lr = rmj_mutex_init(&ddc->lock);
    if (!rmj_result_is_ok(lr)) {
        rmj_free_aligned(a, ddc, sizeof(*ddc), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
        return lr;
    }
    /* Cross-session LRU indexing of existing .rmjddc entries */
    ddc_root_scan_ctx rctx = { ddc, RMJ_OK };
    rmj_result scan_r = rmj_platform_list_dir(ddc->cache_dir, ddc_scan_bucket_cb, &rctx);
    if (!rmj_result_is_ok(rctx.err)) scan_r = rctx.err;
    if (!rmj_result_is_ok(scan_r) && scan_r != RMJ_ERR_NOT_FOUND) {
        rmj_mutex_destroy(&ddc->lock);
        rmj_free_aligned(a, ddc, sizeof(*ddc), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
        return scan_r;
    }
    /* Normalize wall-clock mtime_ns into monotonic ranks [1..count] so live ops always sort newer */
    rmj_u32 active_n = 0U;
    rmj_u32 ranked[RMJ_DDC_MAX_INDEX];
    for (rmj_u32 i = 0U; i < RMJ_DDC_MAX_INDEX; ++i) {
        if (ddc->entries[i].active) ranked[active_n++] = i;
    }
    /* Insertion sort by (mtime_ns, key) — RMJ_DDC_MAX_INDEX <= 2048, runs once on open */
    for (rmj_u32 i = 1U; i < active_n; ++i) {
        rmj_u32 cur = ranked[i];
        rmj_u64 mt = ddc->entries[cur].last_used_ns;
        rmj_u64 mk = ddc->entries[cur].key;
        rmj_u32 j = i;
        while (j > 0U && entry_older_than(mt, mk, ddc->entries[ranked[j - 1U]].last_used_ns,
                                          ddc->entries[ranked[j - 1U]].key)) {
            ranked[j] = ranked[j - 1U];
            j--;
        }
        ranked[j] = cur;
    }
    for (rmj_u32 i = 0U; i < active_n; ++i) {
        ddc->entries[ranked[i]].last_used_ns = (rmj_u64)(i + 1U);
    }
    ddc->clock_seq = (rmj_u64)active_n;
    if (ddc->max_bytes > 0ULL && ddc->stats.total_bytes_stored > ddc->max_bytes) {
        ddc_evict_locked(ddc, 0ULL, 0ULL);
    }
    *out_ddc = ddc;
    return RMJ_OK;
}

void rmj_ddc_destroy(rmj_ddc* ddc) {
    if (!ddc) return;
    rmj_mutex_destroy(&ddc->lock);
    rmj_free_aligned(ddc->alloc, ddc, sizeof(*ddc), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
}

rmj_result rmj_ddc_put(rmj_ddc* ddc, rmj_ddc_key key, const void* data, rmj_usize size) {
    if (!ddc || key.hash == 0ULL || (size > 0U && !data) || size > RMJ_DDC_MAX_ENTRY_BYTES) {
        return RMJ_ERR_INVALID_ARG;
    }

    char dir[RMJ_DDC_PATH_CAP], file[RMJ_DDC_PATH_CAP];
    if (!ddc_make_paths(ddc, key, dir, file)) return RMJ_ERR_CAPACITY;

    rmj_u8* packed = NULL;
    rmj_usize packed_sz = 0U;
    rmj_result r = rmj_bin_pack_container(ddc->alloc, RMJ_DDC_MAGIC, RMJ_DDC_VERSION,
                                          data, size, &packed, &packed_sz);
    if (!rmj_result_is_ok(r)) return r;

    if (ddc->max_bytes > 0ULL && (rmj_u64)packed_sz > ddc->max_bytes) {
        rmj_free_aligned(ddc->alloc, packed, packed_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
        return RMJ_ERR_CAPACITY;
    }

    rmj_mutex_lock(&ddc->lock);
    r = rmj_platform_mkdir_p(dir);
    if (rmj_result_is_ok(r)) {
        rmj_u64 old_sz = 0ULL;
        for (rmj_u32 i = 0U; i < RMJ_DDC_MAX_INDEX; ++i) {
            if (ddc->entries[i].active && ddc->entries[i].key == key.hash) {
                old_sz = ddc->entries[i].size;
                break;
            }
        }
        rmj_u64 need = ((rmj_u64)packed_sz > old_sz) ? ((rmj_u64)packed_sz - old_sz) : 0ULL;
        if (need > 0ULL) ddc_evict_locked(ddc, need, key.hash);
        r = rmj_platform_write_file_atomic(file, packed, packed_sz);
    }
    if (rmj_result_is_ok(r)) {
        ddc_track_locked(ddc, key.hash, (rmj_u64)packed_sz, ++ddc->clock_seq, false);
        ddc->stats.puts++;
    }
    rmj_mutex_unlock(&ddc->lock);
    rmj_free_aligned(ddc->alloc, packed, packed_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    return r;
}

rmj_result rmj_ddc_get(rmj_ddc* ddc, rmj_ddc_key key, rmj_u8** out_data, rmj_usize* out_size) {
    if (!ddc || key.hash == 0ULL || !out_data || !out_size) return RMJ_ERR_INVALID_ARG;
    *out_data = NULL;
    *out_size = 0U;

    char dir[RMJ_DDC_PATH_CAP], file[RMJ_DDC_PATH_CAP];
    if (!ddc_make_paths(ddc, key, dir, file)) return RMJ_ERR_CAPACITY;

    rmj_mutex_lock(&ddc->lock);
    rmj_u8* raw = NULL;
    rmj_usize raw_sz = 0U;
    rmj_result r = rmj_platform_read_file_all(file, RMJ_DDC_MAX_ENTRY_BYTES + RMJ_BIN_HEADER_SIZE,
                                                &raw, &raw_sz);
    if (!rmj_result_is_ok(r)) {
        if (r == RMJ_ERR_NOT_FOUND) {
            ddc_untrack_locked(ddc, key.hash);
            ddc->stats.misses++;
        }
        rmj_mutex_unlock(&ddc->lock);
        return r;
    }
    if (!raw || raw_sz == 0U) {
        (void)remove(file);
        ddc_untrack_locked(ddc, key.hash);
        ddc->stats.corrupt_entries++;
        ddc->stats.misses++;
        rmj_mutex_unlock(&ddc->lock);
        if (raw) rmj_free_aligned(NULL, raw, raw_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        return RMJ_ERR_CORRUPT_DATA;
    }

    rmj_bin_header hdr;
    rmj_bin_reader rd;
    r = rmj_bin_open_container(raw, raw_sz, RMJ_DDC_MAGIC, RMJ_DDC_VERSION, RMJ_DDC_VERSION, &hdr, &rd);
    if (!rmj_result_is_ok(r)) {
        (void)remove(file);
        ddc_untrack_locked(ddc, key.hash);
        ddc->stats.corrupt_entries++;
        ddc->stats.misses++;
        rmj_mutex_unlock(&ddc->lock);
        rmj_free_aligned(NULL, raw, raw_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        return r;
    }

    rmj_u8* out = NULL;
    if (rd.size > 0U) {
        out = (rmj_u8*)rmj_alloc_aligned(ddc->alloc, rd.size, 16U, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
        if (!out) {
            rmj_mutex_unlock(&ddc->lock);
            rmj_free_aligned(NULL, raw, raw_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
            return RMJ_ERR_OUT_OF_MEMORY;
        }
        memcpy(out, rd.data, rd.size);
    }
    ddc_track_locked(ddc, key.hash, (rmj_u64)raw_sz, ++ddc->clock_seq, false);
    ddc->stats.hits++;
    rmj_mutex_unlock(&ddc->lock);
    rmj_free_aligned(NULL, raw, raw_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
    *out_data = out;
    *out_size = rd.size;
    return RMJ_OK;
}

bool rmj_ddc_contains(rmj_ddc* ddc, rmj_ddc_key key) {
    if (!ddc || key.hash == 0ULL) return false;
    rmj_u8* tmp = NULL;
    rmj_usize sz = 0U;
    rmj_result r = rmj_ddc_get(ddc, key, &tmp, &sz);
    if (!rmj_result_is_ok(r)) return false;
    rmj_ddc_free_buffer(ddc, tmp, sz);
    return true;
}

rmj_result rmj_ddc_remove(rmj_ddc* ddc, rmj_ddc_key key) {
    if (!ddc || key.hash == 0ULL) return RMJ_ERR_INVALID_ARG;
    char dir[RMJ_DDC_PATH_CAP], file[RMJ_DDC_PATH_CAP];
    if (!ddc_make_paths(ddc, key, dir, file)) return RMJ_ERR_CAPACITY;
    rmj_mutex_lock(&ddc->lock);
    ddc_untrack_locked(ddc, key.hash);
    int rc = remove(file);
    rmj_mutex_unlock(&ddc->lock);
    return (rc == 0) ? RMJ_OK : RMJ_ERR_NOT_FOUND;
}

void rmj_ddc_get_stats(rmj_ddc* ddc, rmj_ddc_stats* out_stats) {
    if (!ddc || !out_stats) return;
    rmj_mutex_lock(&ddc->lock);
    *out_stats = ddc->stats;
    rmj_mutex_unlock(&ddc->lock);
}

void rmj_ddc_free_buffer(rmj_ddc* ddc, rmj_u8* buf, rmj_usize size) {
    if (!ddc || !buf || size == 0U) return;
    rmj_free_aligned(ddc->alloc, buf, size, RMJ_ALLOC_ASSET, RMJ_MEM_ASSETS);
}

/* ============================================================================
 * 2. Asset Dependency Database & Provenance
 * ============================================================================ */

typedef struct db_slot {
    bool                active;
    rmj_asset_db_record rec;
} db_slot;

struct rmj_asset_db {
    const rmj_allocator* alloc;
    rmj_mutex            lock;
    rmj_u32              max_records;
    rmj_u32              live_count;
    db_slot*             slots;
};

static rmj_i32 db_find_idx_locked(const rmj_asset_db* db, rmj_asset_id id) {
    if (id.value == 0ULL) return -1;
    for (rmj_u32 i = 0U; i < db->max_records; ++i) {
        if (db->slots[i].active && db->slots[i].rec.id.value == id.value) {
            return (rmj_i32)i;
        }
    }
    return -1;
}

static bool db_dfs_reaches_iter(const rmj_asset_db* db, rmj_asset_id start, rmj_asset_id target,
                                rmj_u8* visited, rmj_u32* stack) {
    if (start.value == target.value) return true;
    rmj_i32 start_idx = db_find_idx_locked(db, start);
    if (start_idx < 0) return false;
    rmj_u32 sp = 0U;
    visited[start_idx] = 1U;
    stack[sp++] = (rmj_u32)start_idx;
    while (sp > 0U) {
        rmj_u32 cur_idx = stack[--sp];
        const rmj_asset_db_record* rec = &db->slots[cur_idx].rec;
        for (rmj_u32 i = 0U; i < rec->dep_count; ++i) {
            rmj_asset_id d = rec->deps[i];
            if (d.value == target.value) return true;
            rmj_i32 next_idx = db_find_idx_locked(db, d);
            if (next_idx >= 0 && !visited[next_idx]) {
                visited[next_idx] = 1U;
                stack[sp++] = (rmj_u32)next_idx;
            }
        }
    }
    return false;
}

rmj_result rmj_asset_db_create(const rmj_asset_db_desc* desc, rmj_asset_db** out_db) {
    if (!desc || !out_db || desc->struct_size < sizeof(rmj_asset_db_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_db = NULL;
    rmj_u32 cap = desc->max_records ? desc->max_records : 1024U;
    if (cap > 65536U) return RMJ_ERR_CAPACITY;
    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_asset_db* db = (rmj_asset_db*)rmj_alloc_aligned(a, sizeof(*db), _Alignof(rmj_asset_db),
                                                        RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
    if (!db) return RMJ_ERR_OUT_OF_MEMORY;
    memset(db, 0, sizeof(*db));
    db->alloc = a;
    db->max_records = cap;
    rmj_result lr = rmj_mutex_init(&db->lock);
    if (!rmj_result_is_ok(lr)) {
        rmj_free_aligned(a, db, sizeof(*db), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
        return lr;
    }
    rmj_usize sbytes = sizeof(db_slot) * (rmj_usize)cap;
    db->slots = (db_slot*)rmj_alloc_aligned(a, sbytes, _Alignof(db_slot),
                                            RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
    if (!db->slots) {
        rmj_mutex_destroy(&db->lock);
        rmj_free_aligned(a, db, sizeof(*db), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(db->slots, 0, sbytes);
    *out_db = db;
    return RMJ_OK;
}

void rmj_asset_db_destroy(rmj_asset_db* db) {
    if (!db) return;
    if (db->slots) {
        rmj_free_aligned(db->alloc, db->slots, sizeof(db_slot) * (rmj_usize)db->max_records,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
    }
    rmj_mutex_destroy(&db->lock);
    rmj_free_aligned(db->alloc, db, sizeof(*db), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
}

rmj_result rmj_asset_db_upsert(rmj_asset_db* db, const rmj_asset_db_record_desc* desc) {
    if (!db || !desc || desc->id.value == 0ULL || desc->type == RMJ_ASSET_NONE ||
        !desc->logical_key || !desc->logical_key[0] ||
        strlen(desc->logical_key) >= RMJ_ASSET_NAME_CAP) {
        return RMJ_ERR_INVALID_ARG;
    }
    if (desc->source_path && strlen(desc->source_path) >= RMJ_ASSET_DB_PATH_CAP) {
        return RMJ_ERR_CAPACITY;
    }
    rmj_mutex_lock(&db->lock);
    rmj_i32 idx = db_find_idx_locked(db, desc->id);
    if (idx < 0) {
        for (rmj_u32 i = 0U; i < db->max_records; ++i) {
            if (!db->slots[i].active) { idx = (rmj_i32)i; break; }
        }
        if (idx < 0) {
            rmj_mutex_unlock(&db->lock);
            return RMJ_ERR_CAPACITY;
        }
        memset(&db->slots[idx], 0, sizeof(db_slot));
        db->slots[idx].active = true;
        db->live_count++;
    }
    rmj_asset_db_record* rec = &db->slots[idx].rec;
    rec->id = desc->id;
    rec->type = desc->type;
    copy_cstr(rec->logical_key, sizeof(rec->logical_key), desc->logical_key);
    copy_cstr(rec->source_path, sizeof(rec->source_path), desc->source_path ? desc->source_path : "");
    rec->source_hash = desc->source_hash;
    rec->settings_hash = desc->settings_hash;
    rec->cook_version = desc->cook_version;
    rec->provenance = desc->provenance;
    rec->provenance.license[RMJ_ASSET_PROV_LIC_CAP - 1U] = '\0';
    rec->provenance.author[RMJ_ASSET_PROV_AUTH_CAP - 1U] = '\0';
    rec->provenance.origin[RMJ_ASSET_PROV_ORIG_CAP - 1U] = '\0';
    rmj_mutex_unlock(&db->lock);
    return RMJ_OK;
}

rmj_result rmj_asset_db_remove(rmj_asset_db* db, rmj_asset_id id) {
    if (!db || id.value == 0ULL) return RMJ_ERR_INVALID_ARG;
    rmj_mutex_lock(&db->lock);
    rmj_i32 idx = db_find_idx_locked(db, id);
    if (idx < 0) {
        rmj_mutex_unlock(&db->lock);
        return RMJ_ERR_NOT_FOUND;
    }
    /* Block removal while another record still depends on it */
    for (rmj_u32 i = 0U; i < db->max_records; ++i) {
        if (!db->slots[i].active || (rmj_i32)i == idx) continue;
        const rmj_asset_db_record* r = &db->slots[i].rec;
        for (rmj_u32 d = 0U; d < r->dep_count; ++d) {
            if (r->deps[d].value == id.value) {
                rmj_mutex_unlock(&db->lock);
                return RMJ_ERR_INVALID_STATE;
            }
        }
    }
    db->slots[idx].active = false;
    memset(&db->slots[idx].rec, 0, sizeof(db->slots[idx].rec));
    if (db->live_count > 0U) db->live_count--;
    rmj_mutex_unlock(&db->lock);
    return RMJ_OK;
}

rmj_result rmj_asset_db_get(const rmj_asset_db* db, rmj_asset_id id, rmj_asset_db_record* out_rec) {
    if (!db || !out_rec || id.value == 0ULL) return RMJ_ERR_INVALID_ARG;
    rmj_mutex_lock(&((rmj_asset_db*)(uintptr_t)db)->lock);
    rmj_i32 idx = db_find_idx_locked(db, id);
    if (idx < 0) {
        rmj_mutex_unlock(&((rmj_asset_db*)(uintptr_t)db)->lock);
        return RMJ_ERR_NOT_FOUND;
    }
    *out_rec = db->slots[idx].rec;
    rmj_mutex_unlock(&((rmj_asset_db*)(uintptr_t)db)->lock);
    return RMJ_OK;
}

rmj_u32 rmj_asset_db_count(const rmj_asset_db* db) {
    if (!db) return 0U;
    rmj_mutex_lock(&((rmj_asset_db*)(uintptr_t)db)->lock);
    rmj_u32 c = db->live_count;
    rmj_mutex_unlock(&((rmj_asset_db*)(uintptr_t)db)->lock);
    return c;
}

rmj_result rmj_asset_db_add_dependency(rmj_asset_db* db, rmj_asset_id asset_id, rmj_asset_id dep_id) {
    if (!db || asset_id.value == 0ULL || dep_id.value == 0ULL) return RMJ_ERR_INVALID_ARG;
    if (asset_id.value == dep_id.value) return RMJ_ERR_INVALID_STATE;
    rmj_mutex_lock(&db->lock);
    rmj_i32 idx = db_find_idx_locked(db, asset_id);
    if (idx < 0) {
        rmj_mutex_unlock(&db->lock);
        return RMJ_ERR_NOT_FOUND;
    }
    rmj_asset_db_record* rec = &db->slots[idx].rec;
    for (rmj_u32 d = 0U; d < rec->dep_count; ++d) {
        if (rec->deps[d].value == dep_id.value) {
            rmj_mutex_unlock(&db->lock);
            return RMJ_OK;
        }
    }
    if (rec->dep_count >= RMJ_ASSET_DB_MAX_DEPS) {
        rmj_mutex_unlock(&db->lock);
        return RMJ_ERR_CAPACITY;
    }
    rmj_u8* visited = (rmj_u8*)rmj_alloc_aligned(db->alloc, (rmj_usize)db->max_records, 1U,
                                                 RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    rmj_u32* stack = (rmj_u32*)rmj_alloc_aligned(db->alloc, sizeof(rmj_u32) * (rmj_usize)db->max_records,
                                                 _Alignof(rmj_u32), RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    if (!visited || !stack) {
        if (stack) rmj_free_aligned(db->alloc, stack, sizeof(rmj_u32) * (rmj_usize)db->max_records, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        if (visited) rmj_free_aligned(db->alloc, visited, (rmj_usize)db->max_records, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        rmj_mutex_unlock(&db->lock);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(visited, 0, (rmj_usize)db->max_records);
    bool creates_cycle = db_dfs_reaches_iter(db, dep_id, asset_id, visited, stack);
    rmj_free_aligned(db->alloc, stack, sizeof(rmj_u32) * (rmj_usize)db->max_records,
                     RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    rmj_free_aligned(db->alloc, visited, (rmj_usize)db->max_records,
                     RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    if (creates_cycle) {
        rmj_mutex_unlock(&db->lock);
        return RMJ_ERR_INVALID_STATE;
    }
    rec->deps[rec->dep_count++] = dep_id;
    rmj_mutex_unlock(&db->lock);
    return RMJ_OK;
}

rmj_result rmj_asset_db_clear_dependencies(rmj_asset_db* db, rmj_asset_id asset_id) {
    if (!db || asset_id.value == 0ULL) return RMJ_ERR_INVALID_ARG;
    rmj_mutex_lock(&db->lock);
    rmj_i32 idx = db_find_idx_locked(db, asset_id);
    if (idx < 0) {
        rmj_mutex_unlock(&db->lock);
        return RMJ_ERR_NOT_FOUND;
    }
    db->slots[idx].rec.dep_count = 0U;
    rmj_mutex_unlock(&db->lock);
    return RMJ_OK;
}

rmj_result rmj_asset_db_get_dependents(const rmj_asset_db* db, rmj_asset_id dep_id,
                                       rmj_asset_id* out_ids, rmj_u32 max_ids, rmj_u32* out_count) {
    if (!db || !out_count || dep_id.value == 0ULL || (max_ids > 0U && !out_ids)) {
        return RMJ_ERR_INVALID_ARG;
    }
    rmj_u32 n = 0U;
    rmj_mutex_lock(&((rmj_asset_db*)(uintptr_t)db)->lock);
    for (rmj_u32 i = 0U; i < db->max_records; ++i) {
        if (!db->slots[i].active) continue;
        const rmj_asset_db_record* rec = &db->slots[i].rec;
        for (rmj_u32 d = 0U; d < rec->dep_count; ++d) {
            if (rec->deps[d].value == dep_id.value) {
                if (n < max_ids) out_ids[n] = rec->id;
                n++;
                break;
            }
        }
    }
    rmj_mutex_unlock(&((rmj_asset_db*)(uintptr_t)db)->lock);
    *out_count = n;
    return (n <= max_ids) ? RMJ_OK : RMJ_ERR_CAPACITY;
}

bool rmj_asset_db_needs_reimport(const rmj_asset_db* db, rmj_asset_id id,
                                 rmj_u64 current_source_hash, rmj_u64 current_settings_hash,
                                 rmj_u32 current_cook_version) {
    if (!db || id.value == 0ULL) return true;
    rmj_asset_db_record rec;
    if (!rmj_result_is_ok(rmj_asset_db_get(db, id, &rec))) return true;
    return rec.source_hash != current_source_hash ||
           rec.settings_hash != current_settings_hash ||
           rec.cook_version != current_cook_version;
}

rmj_result rmj_asset_db_save_file(const rmj_asset_db* db, const char* filepath) {
    if (!db || !filepath || !filepath[0]) return RMJ_ERR_INVALID_ARG;
    rmj_bin_writer w;
    rmj_result r = rmj_bin_writer_init(&w, db->alloc, 256U);
    if (!rmj_result_is_ok(r)) return r;

    rmj_mutex_lock(&((rmj_asset_db*)(uintptr_t)db)->lock);
    (void)rmj_bin_writer_write_u32(&w, db->live_count);
    for (rmj_u32 i = 0U; i < db->max_records; ++i) {
        if (!db->slots[i].active) continue;
        const rmj_asset_db_record* rec = &db->slots[i].rec;
        (void)rmj_bin_writer_write_u64(&w, rec->id.value);
        (void)rmj_bin_writer_write_u32(&w, (rmj_u32)rec->type);
        (void)rmj_bin_writer_write_str(&w, rec->logical_key);
        (void)rmj_bin_writer_write_str(&w, rec->source_path);
        (void)rmj_bin_writer_write_u64(&w, rec->source_hash);
        (void)rmj_bin_writer_write_u64(&w, rec->settings_hash);
        (void)rmj_bin_writer_write_u32(&w, rec->cook_version);
        (void)rmj_bin_writer_write_str(&w, rec->provenance.license);
        (void)rmj_bin_writer_write_str(&w, rec->provenance.author);
        (void)rmj_bin_writer_write_str(&w, rec->provenance.origin);
        (void)rmj_bin_writer_write_u8(&w, rec->provenance.redistributable ? 1U : 0U);
        (void)rmj_bin_writer_write_u32(&w, rec->dep_count);
        for (rmj_u32 d = 0U; d < rec->dep_count; ++d) {
            (void)rmj_bin_writer_write_u64(&w, rec->deps[d].value);
        }
    }
    rmj_mutex_unlock(&((rmj_asset_db*)(uintptr_t)db)->lock);

    if (!rmj_result_is_ok(w.error)) {
        rmj_result err = w.error;
        rmj_bin_writer_destroy(&w);
        return err;
    }
    rmj_u8* packed = NULL;
    rmj_usize packed_sz = 0U;
    r = rmj_bin_pack_container(db->alloc, RMJ_ASSET_DB_MAGIC, RMJ_ASSET_DB_VERSION,
                               w.data, w.size, &packed, &packed_sz);
    rmj_bin_writer_destroy(&w);
    if (!rmj_result_is_ok(r)) return r;
    r = rmj_platform_write_file_atomic(filepath, packed, packed_sz);
    rmj_free_aligned(db->alloc, packed, packed_sz, RMJ_ALLOC_PERSISTENT, RMJ_MEM_SERIALIZATION);
    return r;
}

rmj_result rmj_asset_db_load_file(rmj_asset_db* db, const char* filepath) {
    if (!db || !filepath || !filepath[0]) return RMJ_ERR_INVALID_ARG;
    rmj_u8* raw = NULL;
    rmj_usize raw_sz = 0U;
    rmj_result r = rmj_platform_read_file_all(filepath, RMJ_ASSET_DB_MAX_BYTES, &raw, &raw_sz);
    if (!rmj_result_is_ok(r)) return r;
    if (!raw || raw_sz == 0U) {
        if (raw) rmj_free_aligned(NULL, raw, raw_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        return RMJ_ERR_CORRUPT_DATA;
    }

    rmj_bin_header hdr;
    rmj_bin_reader rd;
    r = rmj_bin_open_container(raw, raw_sz, RMJ_ASSET_DB_MAGIC,
                               RMJ_ASSET_DB_VERSION, RMJ_ASSET_DB_VERSION, &hdr, &rd);
    if (!rmj_result_is_ok(r)) {
        rmj_free_aligned(NULL, raw, raw_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        return r;
    }

    rmj_u32 count = 0U;
    if (!rmj_result_is_ok(rmj_bin_reader_read_u32(&rd, &count)) || count > db->max_records) {
        rmj_free_aligned(NULL, raw, raw_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        return (count > db->max_records) ? RMJ_ERR_CAPACITY : RMJ_ERR_CORRUPT_DATA;
    }

    /* Stage-then-swap so corrupt files never clobber the live DB */
    rmj_usize sbytes = sizeof(db_slot) * (rmj_usize)db->max_records;
    db_slot* staged = (db_slot*)rmj_alloc_aligned(db->alloc, sbytes, _Alignof(db_slot),
                                                  RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
    if (!staged) {
        rmj_free_aligned(NULL, raw, raw_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(staged, 0, sbytes);

    rmj_result res = RMJ_OK;
    for (rmj_u32 i = 0U; i < count; ++i) {
        rmj_asset_db_record* rec = &staged[i].rec;
        rmj_u32 type_u = 0U;
        rmj_u8 redist = 0U;
        (void)rmj_bin_reader_read_u64(&rd, &rec->id.value);
        (void)rmj_bin_reader_read_u32(&rd, &type_u);
        (void)rmj_bin_reader_read_str(&rd, rec->logical_key, sizeof(rec->logical_key));
        (void)rmj_bin_reader_read_str(&rd, rec->source_path, sizeof(rec->source_path));
        (void)rmj_bin_reader_read_u64(&rd, &rec->source_hash);
        (void)rmj_bin_reader_read_u64(&rd, &rec->settings_hash);
        (void)rmj_bin_reader_read_u32(&rd, &rec->cook_version);
        (void)rmj_bin_reader_read_str(&rd, rec->provenance.license, sizeof(rec->provenance.license));
        (void)rmj_bin_reader_read_str(&rd, rec->provenance.author, sizeof(rec->provenance.author));
        (void)rmj_bin_reader_read_str(&rd, rec->provenance.origin, sizeof(rec->provenance.origin));
        (void)rmj_bin_reader_read_u8(&rd, &redist);
        (void)rmj_bin_reader_read_u32(&rd, &rec->dep_count);
        if (!rmj_result_is_ok(rd.error) || rec->id.value == 0ULL || type_u == 0U ||
            type_u > (rmj_u32)RMJ_ASSET_VFX || rec->dep_count > RMJ_ASSET_DB_MAX_DEPS ||
            redist > 1U || !rec->logical_key[0]) {
            res = RMJ_ERR_CORRUPT_DATA;
            break;
        }
        rec->type = (rmj_asset_type)type_u;
        rec->provenance.redistributable = (redist != 0U);
        for (rmj_u32 j = 0U; j < i; ++j) {
            if (staged[j].rec.id.value == rec->id.value) { res = RMJ_ERR_CORRUPT_DATA; break; }
        }
        if (!rmj_result_is_ok(res)) break;
        for (rmj_u32 d = 0U; d < rec->dep_count; ++d) {
            (void)rmj_bin_reader_read_u64(&rd, &rec->deps[d].value);
            if (!rmj_result_is_ok(rd.error) || rec->deps[d].value == 0ULL ||
                rec->deps[d].value == rec->id.value) {
                res = RMJ_ERR_CORRUPT_DATA;
                break;
            }
        }
        if (!rmj_result_is_ok(res)) break;
        staged[i].active = true;
    }
    if (rmj_result_is_ok(res) && rd.cursor != rd.size) res = RMJ_ERR_CORRUPT_DATA;
    rmj_free_aligned(NULL, raw, raw_sz, RMJ_ALLOC_SCRATCH, RMJ_MEM_CORE);

    /* Reject multi-hop dependency cycles in loaded file (iterative 3-color DFS) */
    if (rmj_result_is_ok(res) && count > 0U) {
        rmj_u8* color = (rmj_u8*)rmj_alloc_aligned(db->alloc, (rmj_usize)count, 1U,
                                                   RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        rmj_u32* stk_node = (rmj_u32*)rmj_alloc_aligned(db->alloc, sizeof(rmj_u32) * (rmj_usize)count,
                                                        _Alignof(rmj_u32), RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        rmj_u32* stk_edge = (rmj_u32*)rmj_alloc_aligned(db->alloc, sizeof(rmj_u32) * (rmj_usize)count,
                                                        _Alignof(rmj_u32), RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        if (!color || !stk_node || !stk_edge) {
            res = RMJ_ERR_OUT_OF_MEMORY;
        } else {
            memset(color, 0, (rmj_usize)count);
            for (rmj_u32 start = 0U; start < count && rmj_result_is_ok(res); ++start) {
                if (color[start] != 0U) continue;
                rmj_u32 sp = 0U;
                color[start] = 1U;
                stk_node[sp] = start;
                stk_edge[sp] = 0U;
                sp++;
                while (sp > 0U && rmj_result_is_ok(res)) {
                    rmj_u32 u = stk_node[sp - 1U];
                    rmj_u32 e = stk_edge[sp - 1U];
                    if (e >= staged[u].rec.dep_count) {
                        color[u] = 2U;
                        sp--;
                        continue;
                    }
                    stk_edge[sp - 1U] = e + 1U;
                    rmj_asset_id dep_id = staged[u].rec.deps[e];
                    rmj_i32 v = -1;
                    for (rmj_u32 j = 0U; j < count; ++j) {
                        if (staged[j].rec.id.value == dep_id.value) { v = (rmj_i32)j; break; }
                    }
                    if (v < 0) continue;
                    if (color[v] == 1U) {
                        res = RMJ_ERR_CORRUPT_DATA;
                    } else if (color[v] == 0U) {
                        color[v] = 1U;
                        stk_node[sp] = (rmj_u32)v;
                        stk_edge[sp] = 0U;
                        sp++;
                    }
                }
            }
        }
        if (stk_edge) rmj_free_aligned(db->alloc, stk_edge, sizeof(rmj_u32) * (rmj_usize)count, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        if (stk_node) rmj_free_aligned(db->alloc, stk_node, sizeof(rmj_u32) * (rmj_usize)count, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
        if (color) rmj_free_aligned(db->alloc, color, (rmj_usize)count, RMJ_ALLOC_SCRATCH, RMJ_MEM_ASSETS);
    }

    if (!rmj_result_is_ok(res)) {
        rmj_free_aligned(db->alloc, staged, sbytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
        return res;
    }

    rmj_mutex_lock(&db->lock);
    rmj_free_aligned(db->alloc, db->slots, sbytes, RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
    db->slots = staged;
    db->live_count = count;
    rmj_mutex_unlock(&db->lock);
    return RMJ_OK;
}

/* ============================================================================
 * 3. Background Asset Import Queue (TSan-clean rmj_job_system bridge)
 * ============================================================================ */

typedef struct import_task_slot {
    rmj_asset_import_queue* queue;
    rmj_handle              handle;
    rmj_job_fence           fence;
    rmj_asset_import_fn     fn;
    void*                   user_data;
    _Atomic bool            cancel_flag;
    _Atomic int             status;
    _Atomic int             result;
    bool                    active;
} import_task_slot;

struct rmj_asset_import_queue {
    const rmj_allocator* alloc;
    rmj_job_system*      jobs;
    rmj_u32              max_tasks;
    rmj_handle_pool      handles;
    import_task_slot*    slots;
};

static bool import_is_cancelled(const void* cancel_ctx) {
    const import_task_slot* s = (const import_task_slot*)cancel_ctx;
    return atomic_load_explicit(&s->cancel_flag, memory_order_acquire);
}

static void import_job_entry(void* user_data, rmj_u32 worker_index) {
    (void)worker_index;
    import_task_slot* s = (import_task_slot*)user_data;
    if (atomic_load_explicit(&s->cancel_flag, memory_order_acquire)) {
        atomic_store_explicit(&s->result, (int)RMJ_ERR_INVALID_STATE, memory_order_relaxed);
        atomic_store_explicit(&s->status, (int)RMJ_IMPORT_CANCELLED, memory_order_release);
        return;
    }
    atomic_store_explicit(&s->status, (int)RMJ_IMPORT_RUNNING, memory_order_release);
    rmj_result r = s->fn(s->user_data, s->queue->alloc, import_is_cancelled, s);
    atomic_store_explicit(&s->result, (int)r, memory_order_relaxed);
    if (atomic_load_explicit(&s->cancel_flag, memory_order_acquire) && !rmj_result_is_ok(r)) {
        atomic_store_explicit(&s->status, (int)RMJ_IMPORT_CANCELLED, memory_order_release);
    } else if (rmj_result_is_ok(r)) {
        atomic_store_explicit(&s->status, (int)RMJ_IMPORT_DONE, memory_order_release);
    } else {
        atomic_store_explicit(&s->status, (int)RMJ_IMPORT_FAILED, memory_order_release);
    }
}

rmj_result rmj_asset_import_queue_create(const rmj_asset_import_queue_desc* desc,
                                         rmj_asset_import_queue** out_q) {
    if (!desc || !out_q || desc->struct_size < sizeof(rmj_asset_import_queue_desc) || !desc->jobs) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_q = NULL;
    rmj_u32 cap = desc->max_tasks ? desc->max_tasks : 256U;
    if (cap > 4096U) return RMJ_ERR_CAPACITY;
    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_asset_import_queue* q = (rmj_asset_import_queue*)rmj_alloc_aligned(
        a, sizeof(*q), _Alignof(rmj_asset_import_queue), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
    if (!q) return RMJ_ERR_OUT_OF_MEMORY;
    memset(q, 0, sizeof(*q));
    q->alloc = a;
    q->jobs = desc->jobs;
    q->max_tasks = cap;

    rmj_handle_pool_desc hpd = RMJ_DESC_INIT(rmj_handle_pool_desc);
    hpd.alloc = a; hpd.initial_capacity = cap; hpd.tag = RMJ_MEM_ASSETS;
    rmj_result hr = rmj_handle_pool_init(&q->handles, &hpd);
    if (!rmj_result_is_ok(hr)) {
        rmj_free_aligned(a, q, sizeof(*q), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
        return hr;
    }
    rmj_usize sbytes = sizeof(import_task_slot) * (rmj_usize)cap;
    q->slots = (import_task_slot*)rmj_alloc_aligned(a, sbytes, _Alignof(import_task_slot),
                                                    RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
    if (!q->slots) {
        rmj_handle_pool_destroy(&q->handles);
        rmj_free_aligned(a, q, sizeof(*q), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(q->slots, 0, sbytes);
    *out_q = q;
    return RMJ_OK;
}

void rmj_asset_import_queue_destroy(rmj_asset_import_queue* q) {
    if (!q) return;
    for (rmj_u32 i = 0U; i < q->max_tasks; ++i) {
        if (q->slots[i].active) {
            atomic_store_explicit(&q->slots[i].cancel_flag, true, memory_order_release);
            (void)rmj_job_cancel(q->jobs, q->slots[i].fence);
        }
    }
    for (rmj_u32 i = 0U; i < q->max_tasks; ++i) {
        if (q->slots[i].active) {
            (void)rmj_job_wait(q->jobs, q->slots[i].fence);
            (void)rmj_job_fence_release(q->jobs, q->slots[i].fence);
            q->slots[i].active = false;
        }
    }
    rmj_free_aligned(q->alloc, q->slots, sizeof(import_task_slot) * (rmj_usize)q->max_tasks,
                     RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
    rmj_handle_pool_destroy(&q->handles);
    rmj_free_aligned(q->alloc, q, sizeof(*q), RMJ_ALLOC_PERSISTENT, RMJ_MEM_ASSETS);
}

rmj_result rmj_asset_import_submit(rmj_asset_import_queue* q,
                                   const rmj_asset_import_task_desc* task,
                                   rmj_asset_import_h* out_handle) {
    if (!q || !task || !task->fn || !out_handle) return RMJ_ERR_INVALID_ARG;
    *out_handle = RMJ_ASSET_IMPORT_H_INVALID;
    if (rmj_handle_pool_live_count(&q->handles) >= q->max_tasks) return RMJ_ERR_CAPACITY;

    rmj_handle h;
    rmj_result r = rmj_handle_pool_alloc(&q->handles, &h);
    if (!rmj_result_is_ok(r) || h.index >= q->max_tasks) {
        if (rmj_result_is_ok(r)) (void)rmj_handle_pool_free(&q->handles, h);
        return rmj_result_is_ok(r) ? RMJ_ERR_CAPACITY : r;
    }

    rmj_job_fence fence = RMJ_JOB_FENCE_INVALID;
    r = rmj_job_fence_create(q->jobs, &fence);
    if (!rmj_result_is_ok(r)) {
        (void)rmj_handle_pool_free(&q->handles, h);
        return r;
    }

    import_task_slot* s = &q->slots[h.index];
    s->queue = q;
    s->handle = h;
    s->fence = fence;
    s->fn = task->fn;
    s->user_data = task->user_data;
    atomic_init(&s->cancel_flag, false);
    atomic_init(&s->status, (int)RMJ_IMPORT_PENDING);
    atomic_init(&s->result, (int)RMJ_OK);
    s->active = true;

    rmj_job_desc jd = RMJ_DESC_INIT(rmj_job_desc);
    jd.fn = import_job_entry;
    jd.user_data = s;
    jd.signal_fence = fence;
    jd.cancellable = true;
    r = rmj_job_submit(q->jobs, &jd);
    if (!rmj_result_is_ok(r)) {
        s->active = false;
        (void)rmj_job_fence_release(q->jobs, fence);
        (void)rmj_handle_pool_free(&q->handles, h);
        return r;
    }
    out_handle->handle = h;
    return RMJ_OK;
}

rmj_result rmj_asset_import_cancel(rmj_asset_import_queue* q, rmj_asset_import_h handle) {
    if (!q) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&q->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    import_task_slot* s = &q->slots[handle.handle.index];
    atomic_store_explicit(&s->cancel_flag, true, memory_order_release);
    (void)rmj_job_cancel(q->jobs, s->fence);
    if (rmj_job_fence_is_done(q->jobs, s->fence)) {
        int st = atomic_load_explicit(&s->status, memory_order_acquire);
        if (st == (int)RMJ_IMPORT_PENDING) {
            atomic_store_explicit(&s->result, (int)RMJ_ERR_INVALID_STATE, memory_order_relaxed);
            atomic_store_explicit(&s->status, (int)RMJ_IMPORT_CANCELLED, memory_order_release);
        }
    }
    return RMJ_OK;
}

rmj_result rmj_asset_import_poll(rmj_asset_import_queue* q, rmj_asset_import_h handle,
                                 rmj_asset_import_status* out_status, rmj_result* out_result) {
    if (!q) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&q->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    import_task_slot* s = &q->slots[handle.handle.index];
    int st = atomic_load_explicit(&s->status, memory_order_acquire);
    if (st == (int)RMJ_IMPORT_PENDING && rmj_job_fence_is_done(q->jobs, s->fence) &&
        atomic_load_explicit(&s->cancel_flag, memory_order_acquire)) {
        atomic_store_explicit(&s->result, (int)RMJ_ERR_INVALID_STATE, memory_order_relaxed);
        atomic_store_explicit(&s->status, (int)RMJ_IMPORT_CANCELLED, memory_order_release);
        st = (int)RMJ_IMPORT_CANCELLED;
    }
    if (out_status) *out_status = (rmj_asset_import_status)st;
    if (out_result) {
        if (st == (int)RMJ_IMPORT_DONE || st == (int)RMJ_IMPORT_CANCELLED || st == (int)RMJ_IMPORT_FAILED) {
            *out_result = (rmj_result)atomic_load_explicit(&s->result, memory_order_acquire);
        } else {
            *out_result = RMJ_OK;
        }
    }
    return RMJ_OK;
}

rmj_result rmj_asset_import_wait(rmj_asset_import_queue* q, rmj_asset_import_h handle,
                                 rmj_result* out_result) {
    if (!q) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&q->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    import_task_slot* s = &q->slots[handle.handle.index];
    rmj_result wr = rmj_job_wait(q->jobs, s->fence);
    if (!rmj_result_is_ok(wr)) return wr;
    int st = atomic_load_explicit(&s->status, memory_order_acquire);
    if (st == (int)RMJ_IMPORT_PENDING && atomic_load_explicit(&s->cancel_flag, memory_order_acquire)) {
        atomic_store_explicit(&s->result, (int)RMJ_ERR_INVALID_STATE, memory_order_relaxed);
        atomic_store_explicit(&s->status, (int)RMJ_IMPORT_CANCELLED, memory_order_release);
    }
    if (out_result) *out_result = (rmj_result)atomic_load_explicit(&s->result, memory_order_acquire);
    return RMJ_OK;
}

rmj_result rmj_asset_import_release(rmj_asset_import_queue* q, rmj_asset_import_h handle) {
    if (!q) return RMJ_ERR_INVALID_ARG;
    rmj_result vr = rmj_handle_pool_validate(&q->handles, handle.handle);
    if (!rmj_result_is_ok(vr)) return vr;
    import_task_slot* s = &q->slots[handle.handle.index];
    if (!rmj_job_fence_is_done(q->jobs, s->fence)) return RMJ_ERR_INVALID_STATE;
    (void)rmj_job_fence_release(q->jobs, s->fence);
    s->active = false;
    return rmj_handle_pool_free(&q->handles, handle.handle);
}
