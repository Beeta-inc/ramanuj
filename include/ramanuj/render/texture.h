#ifndef RAMANUJ_RENDER_TEXTURE_H
#define RAMANUJ_RENDER_TEXTURE_H

#include "../core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RMJ_TEX_NAME_LEN 64
#define RMJ_TEX_PATH_LEN 256
#define RMJ_TEX_MAX_DIM  4096u

typedef enum rmj_tex_preset {
    RMJ_TEX_PRESET_NONE = 0,
    RMJ_TEX_PRESET_CHECKER_STUDIO,
    RMJ_TEX_PRESET_SLATE_STONE,
    RMJ_TEX_PRESET_BRUSHED_STEEL,
    RMJ_TEX_PRESET_OAK_TIMBER,
    RMJ_TEX_PRESET_TERRA_GRASS_ROCK,
    RMJ_TEX_PRESET_RED_BRICK,
    RMJ_TEX_PRESET_COUNT
} rmj_tex_preset;

typedef enum rmj_tex_channel_kind {
    RMJ_TEX_CHAN_ALBEDO = 0,
    RMJ_TEX_CHAN_NORMAL,
    RMJ_TEX_CHAN_MR,        /* G = roughness, B = metallic */
    RMJ_TEX_CHAN_AO,        /* R = ambient occlusion */
    RMJ_TEX_CHAN_EMISSIVE
} rmj_tex_channel_kind;

typedef struct rmj_texture_asset {
    u32 id; /* 1-based texture asset ID referenced by rmj_material */
    char name[RMJ_TEX_NAME_LEN];
    char source_path[RMJ_TEX_PATH_LEN];
    rmj_tex_channel_kind channel;
    rmj_tex_preset preset;
    u32 width;
    u32 height;
    u8* rgba8; /* width * height * 4 bytes, owned via RMJ_MEM_RENDER */
} rmj_texture_asset;

const char* rmj_tex_preset_name(rmj_tex_preset preset);

/* Synthesizes seam-free tileable PBR texture channels from a built-in material preset. */
bool rmj_tex_synthesize_preset(
    rmj_tex_preset preset,
    rmj_tex_channel_kind channel,
    u32 width,
    u32 height,
    u8** out_rgba8
);

/* Loads .png, .tga, .bmp, .ppm, or .pgm from disk into an RMJ_MEM_RENDER RGBA8 buffer. */
bool rmj_tex_load_file(
    const char* filepath,
    u32* out_w,
    u32* out_h,
    u8** out_rgba8
);

/* Writes a binary P6 PPM image to disk from RGBA8 pixel data. */
bool rmj_tex_save_ppm(const char* filepath, u32 w, u32 h, const u8* rgba8);

void rmj_tex_asset_free(rmj_texture_asset* asset);
bool rmj_tex_asset_clone(rmj_texture_asset* dst, const rmj_texture_asset* src);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_TEXTURE_H */
