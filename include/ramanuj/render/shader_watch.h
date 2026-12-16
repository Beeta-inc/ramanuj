#ifndef RAMANUJ_RENDER_SHADER_WATCH_H
#define RAMANUJ_RENDER_SHADER_WATCH_H

#include "../core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct rmj_shader_watch rmj_shader_watch;

rmj_shader_watch* rmj_shader_watch_create(const char* shader_dir);
void rmj_shader_watch_destroy(rmj_shader_watch* sw);

/* Non-blocking inotify poll: returns true if shader files in watched dir changed */
bool rmj_shader_watch_poll(rmj_shader_watch* sw);

/* Compile shaders/raster.frag to SPIR-V (uses glslc/glslangValidator if installed, else built-in SPIR-V emitter).
 * Caller frees *out_words via rmj_free(RMJ_MEM_RENDER, *out_words). */
bool rmj_shader_compile_frag_spv(const char* frag_path, u32** out_words, size_t* out_byte_size);

/* Read text file into RMJ_MEM_RENDER buffer (null-terminated). Caller frees via rmj_free. */
char* rmj_shader_read_text_file(const char* path);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_SHADER_WATCH_H */
