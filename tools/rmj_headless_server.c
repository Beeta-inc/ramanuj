#include "ramanuj/core/alloc.h"
#include "ramanuj/core/log.h"
#include "ramanuj/editor/editor.h"

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool parse_strict_u32(const char* s, rmj_u32 max_val, rmj_u32* out_v) {
    if (!s || !s[0] || s[0] < '0' || s[0] > '9') return false;
    errno = 0;
    char* ep = NULL;
    unsigned long v = strtoul(s, &ep, 10);
    if (errno == ERANGE || !ep || *ep != '\0' || v > (unsigned long)max_val) return false;
    *out_v = (rmj_u32)v;
    return true;
}

static bool parse_strict_dt(const char* s, rmj_f32* out_dt) {
    if (!s || !s[0]) return false;
    errno = 0;
    char* ep = NULL;
    double v = strtod(s, &ep);
    if (errno == ERANGE || !ep || *ep != '\0' || !isfinite(v) || v <= 0.0 || v > 0.25) return false;
    *out_dt = (rmj_f32)v;
    return true;
}

int main(int argc, char** argv) {
    if (argc < 2) {
        fprintf(stderr, "Usage: %s <path/to/project.rmjproj> [--ticks N] [--dt SEC]\n", argv[0]);
        return 2;
    }
    const char* proj_file = argv[1];
    rmj_u32 ticks = 60U;
    rmj_f32 dt = 0.0f;
    bool use_custom_dt = false;
    for (int i = 2; i < argc; ++i) {
        if (strcmp(argv[i], "--ticks") == 0) {
            if (i + 1 >= argc || !parse_strict_u32(argv[++i], 1000000U, &ticks)) {
                fprintf(stderr, "Invalid --ticks value\n");
                return 2;
            }
        } else if (strcmp(argv[i], "--dt") == 0) {
            if (i + 1 >= argc || !parse_strict_dt(argv[++i], &dt)) {
                fprintf(stderr, "Invalid --dt value (must be in (0, 0.25])\n");
                return 2;
            }
            use_custom_dt = true;
        } else {
            fprintf(stderr, "Unknown argument: %s\n", argv[i]);
            return 2;
        }
    }

    if (!rmj_result_is_ok(rmj_log_init()) || !rmj_result_is_ok(rmj_memory_init())) {
        fprintf(stderr, "Core init failed\n");
        return 1;
    }
    rmj_editor* ed = NULL;
    rmj_editor_desc d = RMJ_DESC_INIT(rmj_editor_desc);
    rmj_result r = rmj_editor_create(&d, &ed);
    if (!rmj_result_is_ok(r)) {
        fprintf(stderr, "editor_create failed: %s\n", rmj_result_str(r));
        rmj_memory_shutdown();
        rmj_log_shutdown();
        return 1;
    }
    r = rmj_editor_open_project(ed, proj_file);
    if (!rmj_result_is_ok(r)) {
        fprintf(stderr, "open_project(%s) failed: %s\n", proj_file, rmj_result_str(r));
        rmj_editor_destroy(ed);
        rmj_memory_shutdown();
        rmj_log_shutdown();
        return 1;
    }

    rmj_u64 h_initial = rmj_editor_world_hash(ed);
    rmj_u32 ents = rmj_editor_entity_count(ed);
    rmj_u32 assets = rmj_editor_asset_count(ed);
    printf("project=%s entities=%u assets=%u initial_hash=%016llx\n",
           rmj_editor_project_desc(ed)->project_name,
           ents, assets, (unsigned long long)h_initial);

    rmj_u32 ran = 0U;
    rmj_result stop_r = RMJ_OK;
    if (ticks > 0U) {
        r = rmj_editor_pie_start(ed);
        if (!rmj_result_is_ok(r)) {
            fprintf(stderr, "sim start failed: %s\n", rmj_result_str(r));
            rmj_editor_destroy(ed);
            rmj_memory_shutdown();
            rmj_log_shutdown();
            return 1;
        }
        for (rmj_u32 t = 0U; t < ticks; ++t) {
            r = use_custom_dt ? rmj_editor_pie_step(ed, dt) : rmj_editor_pie_step_once(ed);
            if (!rmj_result_is_ok(r)) break;
            ran++;
        }
        rmj_u64 h_after = rmj_editor_world_hash(ed);
        printf("ticks=%u final_hash=%016llx\n", ran, (unsigned long long)h_after);
        stop_r = rmj_editor_pie_stop(ed);
        if (!rmj_result_is_ok(stop_r)) {
            fprintf(stderr, "sim stop rollback failed: %s\n", rmj_result_str(stop_r));
        }
    }

    rmj_editor_destroy(ed);
    rmj_u64 val_errs = rmj_memory_validation_errors();
    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    return (leaks == 0ULL && val_errs == 0ULL && rmj_result_is_ok(r) && rmj_result_is_ok(stop_r)) ? 0 : 1;
}
