#ifndef RAMANUJ_CORE_PROFILER_H
#define RAMANUJ_CORE_PROFILER_H

#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RMJ_PROF_MAX_ZONES 24

typedef struct rmj_prof_zone_snap {
    char name[32];
    f64 last_ms;
    f64 avg_ms;
    f64 peak_ms;
} rmj_prof_zone_snap;

typedef struct rmj_prof_frame_snap {
    f64 frame_ms;
    f64 budget_ms;
    bool over_budget;
    u64 over_budget_frames;
    u32 zone_count;
    rmj_prof_zone_snap zones[RMJ_PROF_MAX_ZONES];
} rmj_prof_frame_snap;

void rmj_prof_set_budget_ms(f64 budget_ms);
f64  rmj_prof_get_budget_ms(void);

void rmj_prof_frame_begin(void);
void rmj_prof_frame_end(void);

u32  rmj_prof_zone_begin(const char* name);
void rmj_prof_zone_end(u32 zone_id);

rmj_prof_frame_snap rmj_prof_get_snapshot(void);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_CORE_PROFILER_H */
