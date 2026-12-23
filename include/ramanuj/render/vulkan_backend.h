#ifndef RAMANUJ_RENDER_VULKAN_BACKEND_H
#define RAMANUJ_RENDER_VULKAN_BACKEND_H

#include "../core/alloc.h"
#include "../core/result.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Opaque Vulkan-First Backend Interface (architecture/09_rendering_and_vulkan.md, ADR-003/ADR-007).
 *
 * Strictly zero Vulkan headers appear in any public header. All Vk* types live
 * solely inside src/render/vulkan/.
 */

typedef struct rmj_vk_backend rmj_vk_backend;

typedef enum rmj_vk_quality_tier {
    RMJ_VK_QUALITY_NONE = 0,
    RMJ_VK_QUALITY_LOW,
    RMJ_VK_QUALITY_MEDIUM,
    RMJ_VK_QUALITY_HIGH,
    RMJ_VK_QUALITY_ULTRA
} rmj_vk_quality_tier;

typedef struct rmj_vk_caps {
    bool                 available;
    bool                 validation_enabled;
    bool                 is_discrete_gpu;
    bool                 has_timeline_semaphores;
    bool                 has_dynamic_rendering;
    bool                 has_ray_tracing;
    bool                 has_mesh_shaders;
    rmj_u32              api_version_major;
    rmj_u32              api_version_minor;
    rmj_u32              vendor_id;
    rmj_u32              device_id;
    rmj_u64              device_local_bytes;
    rmj_u32              max_image_dim_2d;
    rmj_u32              max_push_constant_size;
    rmj_vk_quality_tier  recommended_tier;
    char                 device_name[256];
} rmj_vk_caps;

typedef void (*rmj_vk_retire_fn)(void* handle, void* user_data);

typedef struct rmj_vk_desc {
    rmj_u32 struct_size;
    rmj_u32 version;
    const rmj_allocator* alloc;
    const char* app_name;
    bool enable_validation;
    rmj_u32 frames_in_flight; /* 0 defaults to 2 (clamped [2..4]) */
} rmj_vk_desc;

/* Initialize Vulkan instance/device headless probe. Returns RMJ_ERR_NOT_FOUND cleanly if no ICD/GPU exists. */
RMJ_API rmj_result rmj_vk_create(const rmj_vk_desc* desc, rmj_vk_backend** out_vk);
RMJ_API void       rmj_vk_destroy(rmj_vk_backend* vk);

RMJ_API void       rmj_vk_get_caps(const rmj_vk_backend* vk, rmj_vk_caps* out_caps);
RMJ_API rmj_u64    rmj_vk_current_timeline_value(const rmj_vk_backend* vk);
RMJ_API rmj_u64    rmj_vk_completed_timeline_value(const rmj_vk_backend* vk);

/*
 * Deferred GPU retirement queue: callbacks run ONLY once the GPU timeline/fence
 * proves the frame value has completed, preventing use-while-in-flight bugs.
 */
RMJ_API rmj_result rmj_vk_defer_retire(rmj_vk_backend* vk, rmj_u64 retire_after_value,
                                       rmj_vk_retire_fn fn, void* handle, void* user_data);
RMJ_API rmj_u32    rmj_vk_collect_retired(rmj_vk_backend* vk, rmj_u64 completed_value);
RMJ_API rmj_result rmj_vk_wait_idle(rmj_vk_backend* vk);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_RENDER_VULKAN_BACKEND_H */
