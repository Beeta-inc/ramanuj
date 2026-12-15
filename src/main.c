#include "ramanuj/engine.h"
#include "ramanuj/core/log.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void print_usage(const char* exe) {
    printf("Ramanuj Engine (C11 Native Linux Runtime)\n"
           "Usage: %s [options]\n"
           "  --backend=auto|vulkan|opengl   Select graphics backend (default: auto/vulkan)\n"
           "  --mode=raster|raytrace|pathtrace Select render mode (default: raster)\n"
           "  --width=N --height=N           Viewport size (default: 1280x720)\n"
           "  --frames=N                     Exit after N frames (0 = run until closed)\n"
           "  --headless                     Force headless execution\n"
           "  --map=PATH                     Load .rmjmap file\n"
           "  --save-ppm=PATH                Save final RT/PT framebuffer to PPM\n"
           "  --validate                     Enable Vulkan validation layers\n",
           exe);
}

int main(int argc, char** argv) {
    rmj_engine_config cfg = {
        .title = "Ramanuj Engine Runtime",
        .width = 1280,
        .height = 720,
        .headless = false,
        .backend = RMJ_BACKEND_AUTO,
        .render_mode = RMJ_RENDER_RASTER,
        .enable_vulkan_validation = false,
        .pt_max_bounces = 5,
        .map_path = NULL
    };

    u32 max_frames = 0;
    const char* save_ppm = NULL;

    for (int i = 1; i < argc; ++i) {
        const char* a = argv[i];
        if (strcmp(a, "--help") == 0 || strcmp(a, "-h") == 0) {
            print_usage(argv[0]);
            return 0;
        } else if (strcmp(a, "--headless") == 0) {
            cfg.headless = true;
        } else if (strcmp(a, "--validate") == 0) {
            cfg.enable_vulkan_validation = true;
        } else if (strncmp(a, "--backend=", 10) == 0) {
            const char* v = a + 10;
            if (strcmp(v, "vulkan") == 0) cfg.backend = RMJ_BACKEND_VULKAN;
            else if (strcmp(v, "opengl") == 0) cfg.backend = RMJ_BACKEND_OPENGL;
            else cfg.backend = RMJ_BACKEND_AUTO;
        } else if (strncmp(a, "--mode=", 7) == 0) {
            const char* v = a + 7;
            if (strcmp(v, "raytrace") == 0) cfg.render_mode = RMJ_RENDER_RAYTRACE;
            else if (strcmp(v, "pathtrace") == 0) cfg.render_mode = RMJ_RENDER_PATHTRACE;
            else cfg.render_mode = RMJ_RENDER_RASTER;
        } else if (strncmp(a, "--width=", 8) == 0) {
            cfg.width = (u32)atoi(a + 8);
        } else if (strncmp(a, "--height=", 9) == 0) {
            cfg.height = (u32)atoi(a + 9);
        } else if (strncmp(a, "--frames=", 9) == 0) {
            max_frames = (u32)atoi(a + 9);
        } else if (strncmp(a, "--map=", 6) == 0) {
            cfg.map_path = a + 6;
        } else if (strncmp(a, "--save-ppm=", 11) == 0) {
            save_ppm = a + 11;
        }
    }

    rmj_engine* eng = rmj_engine_create(&cfg);
    if (!eng) {
        RMJ_LOGE("main", "Engine initialization failed");
        return 1;
    }

    rmj_engine_run(eng, max_frames);

    rmj_engine_stats st = rmj_engine_get_stats(eng);
    RMJ_LOGI("main", "Completed %llu frames | GPU='%s' | hwRT=%s | PT_spp=%u | PhysBodies=%u | NPCs=%u (LOD0=%u LOD1=%u LOD2=%u)",
             (unsigned long long)st.frame_index,
             st.gpu.device_name,
             st.gpu.supports_ray_tracing_pipeline ? "yes" : "no",
             st.pt_samples,
             st.physics.body_count,
             st.npc.total_npcs,
             st.npc.lod0_count, st.npc.lod1_count, st.npc.lod2_count);

    if (save_ppm) {
        u32 w = 0, h = 0;
        const u8* fb = rmj_rhi_get_framebuffer_rgba8(rmj_engine_get_rhi(eng), &w, &h);
        if (fb && w > 0 && h > 0) {
            FILE* f = fopen(save_ppm, "wb");
            if (f) {
                fprintf(f, "P6\n%u %u\n255\n", w, h);
                for (u32 i = 0; i < w * h; ++i) fwrite(&fb[i * 4], 1, 3, f);
                fclose(f);
                RMJ_LOGI("main", "Saved PPM render to %s (%ux%u)", save_ppm, w, h);
            }
        }
    }

    rmj_engine_destroy(eng);
    return 0;
}
