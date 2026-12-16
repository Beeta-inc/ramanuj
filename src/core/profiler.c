#include "ramanuj/core/profiler.h"
#include "ramanuj/core/platform.h"
#include <stdio.h>
#include <string.h>

typedef struct prof_zone_state {
    char name[32];
    u64 start_ns;
    f64 accum_ms;
    f64 last_ms;
    f64 avg_ms;
    f64 peak_ms;
} prof_zone_state;

static f64 g_budget_ms = 16.6667;
static u64 g_frame_start_ns = 0;
static f64 g_last_frame_ms = 0.0;
static u64 g_over_budget_count = 0;
static bool g_last_over_budget = false;
static prof_zone_state g_zones[RMJ_PROF_MAX_ZONES];
static u32 g_zone_count = 0;

void rmj_prof_set_budget_ms(f64 budget_ms) {
    if (budget_ms > 0.0) g_budget_ms = budget_ms;
}

f64 rmj_prof_get_budget_ms(void) {
    return g_budget_ms;
}

void rmj_prof_frame_begin(void) {
    g_frame_start_ns = rmj_time_ns();
    for (u32 i = 0; i < g_zone_count; ++i) {
        g_zones[i].accum_ms = 0.0;
    }
}

void rmj_prof_frame_end(void) {
    u64 now = rmj_time_ns();
    g_last_frame_ms = (f64)(now - g_frame_start_ns) * 1e-6;
    g_last_over_budget = (g_last_frame_ms > g_budget_ms);
    if (g_last_over_budget) g_over_budget_count++;

    for (u32 i = 0; i < g_zone_count; ++i) {
        g_zones[i].last_ms = g_zones[i].accum_ms;
        if (g_zones[i].avg_ms == 0.0) g_zones[i].avg_ms = g_zones[i].last_ms;
        else g_zones[i].avg_ms = g_zones[i].avg_ms * 0.90 + g_zones[i].last_ms * 0.10;
        if (g_zones[i].last_ms > g_zones[i].peak_ms) g_zones[i].peak_ms = g_zones[i].last_ms;
    }
}

u32 rmj_prof_zone_begin(const char* name) {
    if (!name) return RMJ_PROF_MAX_ZONES;
    for (u32 i = 0; i < g_zone_count; ++i) {
        if (strncmp(g_zones[i].name, name, sizeof(g_zones[i].name) - 1) == 0) {
            g_zones[i].start_ns = rmj_time_ns();
            return i;
        }
    }
    if (g_zone_count >= RMJ_PROF_MAX_ZONES) return RMJ_PROF_MAX_ZONES;
    u32 id = g_zone_count++;
    memset(&g_zones[id], 0, sizeof(g_zones[id]));
    snprintf(g_zones[id].name, sizeof(g_zones[id].name), "%s", name);
    g_zones[id].start_ns = rmj_time_ns();
    return id;
}

void rmj_prof_zone_end(u32 zone_id) {
    if (zone_id >= g_zone_count) return;
    u64 now = rmj_time_ns();
    g_zones[zone_id].accum_ms += (f64)(now - g_zones[zone_id].start_ns) * 1e-6;
}

rmj_prof_frame_snap rmj_prof_get_snapshot(void) {
    rmj_prof_frame_snap snap;
    memset(&snap, 0, sizeof(snap));
    snap.frame_ms = g_last_frame_ms;
    snap.budget_ms = g_budget_ms;
    snap.over_budget = g_last_over_budget;
    snap.over_budget_frames = g_over_budget_count;
    snap.zone_count = g_zone_count;
    for (u32 i = 0; i < g_zone_count; ++i) {
        memcpy(snap.zones[i].name, g_zones[i].name, sizeof(snap.zones[i].name));
        snap.zones[i].name[sizeof(snap.zones[i].name) - 1] = '\0';
        snap.zones[i].last_ms = g_zones[i].last_ms;
        snap.zones[i].avg_ms = g_zones[i].avg_ms;
        snap.zones[i].peak_ms = g_zones[i].peak_ms;
    }
    return snap;
}
