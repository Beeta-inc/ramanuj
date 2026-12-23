#ifndef RAMANUJ_SERIALIZE_PROJECT_H
#define RAMANUJ_SERIALIZE_PROJECT_H

#include "../core/alloc.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Readable .rmjproj Project Metadata Format (architecture/10_asset_and_serialization.md).
 *
 * Separates human-readable project configuration from cooked runtime binaries.
 * Rejects unsupported format versions, malformed lines, and oversized fields.
 */

#define RMJ_PROJECT_FORMAT_VERSION 1U
#define RMJ_PROJECT_STR_CAP        256U

typedef struct rmj_project_desc {
    rmj_u32 format_version;
    char project_name[RMJ_PROJECT_STR_CAP];
    char asset_dir[RMJ_PROJECT_STR_CAP];
    char cooked_dir[RMJ_PROJECT_STR_CAP];
    char startup_scene[RMJ_PROJECT_STR_CAP];
    char renderer_tier[64];
    rmj_f32 fixed_dt;
} rmj_project_desc;

RMJ_API void       rmj_project_set_defaults(rmj_project_desc* out_desc, const char* project_name);
RMJ_API rmj_result rmj_project_serialize(const rmj_project_desc* desc, char* out_buf, rmj_usize buf_cap,
                                         rmj_usize* out_len);
RMJ_API rmj_result rmj_project_parse(const char* text, rmj_usize text_len, rmj_project_desc* out_desc);
RMJ_API rmj_result rmj_project_save_file(const rmj_project_desc* desc, const char* filepath);
RMJ_API rmj_result rmj_project_load_file(const char* filepath, rmj_project_desc* out_desc);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_SERIALIZE_PROJECT_H */
