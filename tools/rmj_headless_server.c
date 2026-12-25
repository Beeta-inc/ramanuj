#include "ramanuj/core/alloc.h"
#include "ramanuj/core/log.h"
#include "ramanuj/editor/editor.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(int argc, char** argv) {
    if (argc < 2) {
        fprintf(stderr, "Usage: %s <path/to/project.rmjproj> [--ticks N] [--dt SEC]\n", argv[0]);
        return 2;
    }
    const char* proj_file = argv[1];
    rmj_u32 ticks = 60U;
    rmj_f32 dt = 1.0f / 60.0f;
    for (int i = 2; i < argc; ++i) {
        if (strcmp(argv[i], "--ticks") == 0 && i + 1 < argc) {
            long v = strtol(argv[++i], NULL, 10);
            if (v >= 0 && v < 1000000L) ticks = (rmj_u32)v;
        } else if (strcmp(argv[i], "--dt") == 0 && i + 1 < argc) {
            rmj_f32 fv = (rmj_f32)strtod(argv[++i], NULL);
            if (fv > 0.0f && fv <= 0.25f) dt = fv;
        }
    }

    if (!rmj_result_is_ok(rmj_log_init()) || !rmj_result_is_ok(rmj_memory_init())) {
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
            r = rmj_editor_pie_step(ed, dt);
            if (!rmj_result_is_ok(r)) break;
        }
        rmj_u64 h_after = rmj_editor_world_hash(ed);
        printf("ticks=%u final_hash=%016llx\n", ticks, (unsigned long long)h_after);
        (void)rmj_editor_pie_stop(ed);
    }

    rmj_editor_destroy(ed);
    rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    return (leaks == 0ULL && rmj_result_is_ok(r)) ? 0 : 1;
}
