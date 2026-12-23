#include "ramanuj/render/vulkan_backend.h"
#include "ramanuj/core/log.h"

#include <string.h>
#include <vulkan/vulkan.h>

#define RMJ_VK_MAX_RETIRE 512U

typedef struct rmj_vk_retire_item {
    bool active;
    rmj_u64 after_value;
    rmj_vk_retire_fn fn;
    void* handle;
    void* user_data;
} rmj_vk_retire_item;

struct rmj_vk_backend {
    const rmj_allocator* alloc;
    rmj_vk_caps caps;
    VkInstance instance;
    VkPhysicalDevice phys_device;
    VkDevice device;
    VkQueue graphics_queue;
    rmj_u32 graphics_family;
    VkSemaphore timeline_sem;
    rmj_u64 next_timeline_value;
    rmj_u32 frames_in_flight;

    rmj_vk_retire_item retire_queue[RMJ_VK_MAX_RETIRE];
};

static bool has_validation_layer(void) {
    uint32_t count = 0U;
    if (vkEnumerateInstanceLayerProperties(&count, NULL) != VK_SUCCESS || count == 0U) return false;
    VkLayerProperties layers[64];
    if (count > 64U) count = 64U;
    if (vkEnumerateInstanceLayerProperties(&count, layers) != VK_SUCCESS) return false;
    for (uint32_t i = 0U; i < count; ++i) {
        if (strcmp(layers[i].layerName, "VK_LAYER_KHRONOS_validation") == 0) return true;
    }
    return false;
}

static bool dev_has_ext(VkPhysicalDevice pd, const char* ext_name) {
    uint32_t count = 0U;
    if (vkEnumerateDeviceExtensionProperties(pd, NULL, &count, NULL) != VK_SUCCESS || count == 0U) return false;
    VkExtensionProperties exts[256];
    if (count > 256U) count = 256U;
    if (vkEnumerateDeviceExtensionProperties(pd, NULL, &count, exts) != VK_SUCCESS) return false;
    for (uint32_t i = 0U; i < count; ++i) {
        if (strcmp(exts[i].extensionName, ext_name) == 0) return true;
    }
    return false;
}

static rmj_vk_quality_tier score_quality_tier(const rmj_vk_caps* c) {
    if (!c->available) return RMJ_VK_QUALITY_NONE;
    rmj_u64 gib = 1024ULL * 1024ULL * 1024ULL;
    if (c->is_discrete_gpu && c->device_local_bytes >= 12ULL * gib && c->has_ray_tracing) {
        return RMJ_VK_QUALITY_ULTRA;
    }
    if (c->is_discrete_gpu && c->device_local_bytes >= 6ULL * gib) {
        return RMJ_VK_QUALITY_HIGH;
    }
    if (c->is_discrete_gpu && c->device_local_bytes >= 3ULL * gib) {
        return RMJ_VK_QUALITY_MEDIUM;
    }
    return RMJ_VK_QUALITY_LOW;
}

rmj_result rmj_vk_create(const rmj_vk_desc* desc, rmj_vk_backend** out_vk) {
    if (!desc || !out_vk || desc->struct_size < sizeof(rmj_vk_desc)) {
        return RMJ_ERR_INVALID_ARG;
    }
    *out_vk = NULL;
    const rmj_allocator* a = desc->alloc ? desc->alloc : rmj_memory_default_allocator();
    rmj_vk_backend* vk = (rmj_vk_backend*)rmj_alloc_aligned(a, sizeof(rmj_vk_backend),
                                                            _Alignof(rmj_vk_backend),
                                                            RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    if (!vk) return RMJ_ERR_OUT_OF_MEMORY;
    memset(vk, 0, sizeof(*vk));
    vk->alloc = a;
    vk->frames_in_flight = (desc->frames_in_flight >= 2U && desc->frames_in_flight <= 4U)
        ? desc->frames_in_flight : 2U;

    const char* req_layers[1] = { "VK_LAYER_KHRONOS_validation" };
    bool use_val = desc->enable_validation && has_validation_layer();

    VkApplicationInfo ai;
    memset(&ai, 0, sizeof(ai));
    ai.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
    ai.pApplicationName = desc->app_name ? desc->app_name : "Ramanuj";
    ai.applicationVersion = VK_MAKE_VERSION(0, 1, 0);
    ai.pEngineName = "Ramanuj";
    ai.engineVersion = VK_MAKE_VERSION(0, 1, 0);
    ai.apiVersion = VK_API_VERSION_1_2;

    VkInstanceCreateInfo ici;
    memset(&ici, 0, sizeof(ici));
    ici.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
    ici.pApplicationInfo = &ai;
    if (use_val) {
        ici.enabledLayerCount = 1U;
        ici.ppEnabledLayerNames = req_layers;
    }

    VkResult vr = vkCreateInstance(&ici, NULL, &vk->instance);
    if (vr != VK_SUCCESS) {
        rmj_vk_destroy(vk);
        return RMJ_ERR_NOT_FOUND;
    }
    vk->caps.validation_enabled = use_val;

    uint32_t dev_count = 0U;
    vr = vkEnumeratePhysicalDevices(vk->instance, &dev_count, NULL);
    if (vr != VK_SUCCESS || dev_count == 0U) {
        rmj_vk_destroy(vk);
        return RMJ_ERR_NOT_FOUND;
    }
    VkPhysicalDevice devs[16];
    if (dev_count > 16U) dev_count = 16U;
    if (vkEnumeratePhysicalDevices(vk->instance, &dev_count, devs) != VK_SUCCESS) {
        rmj_vk_destroy(vk);
        return RMJ_ERR_NOT_FOUND;
    }

    /* Select best physical device (discrete GPU preferred, then largest device-local VRAM) */
    VkPhysicalDevice best_pd = VK_NULL_HANDLE;
    rmj_u64 best_score = 0ULL;
    rmj_u32 best_qf = 0U;
    for (uint32_t i = 0U; i < dev_count; ++i) {
        uint32_t qf_count = 0U;
        vkGetPhysicalDeviceQueueFamilyProperties(devs[i], &qf_count, NULL);
        if (qf_count == 0U) continue;
        VkQueueFamilyProperties qfs[32];
        if (qf_count > 32U) qf_count = 32U;
        vkGetPhysicalDeviceQueueFamilyProperties(devs[i], &qf_count, qfs);
        rmj_u32 gfx_qf = UINT32_MAX;
        for (uint32_t q = 0U; q < qf_count; ++q) {
            if ((qfs[q].queueFlags & VK_QUEUE_GRAPHICS_BIT) != 0U) { gfx_qf = q; break; }
        }
        if (gfx_qf == UINT32_MAX) continue;

        VkPhysicalDeviceProperties props;
        vkGetPhysicalDeviceProperties(devs[i], &props);
        VkPhysicalDeviceMemoryProperties memp;
        vkGetPhysicalDeviceMemoryProperties(devs[i], &memp);
        rmj_u64 vram = 0ULL;
        for (uint32_t h = 0U; h < memp.memoryHeapCount; ++h) {
            if ((memp.memoryHeaps[h].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT) != 0U) {
                vram += (rmj_u64)memp.memoryHeaps[h].size;
            }
        }
        rmj_u64 score = vram / (1024ULL * 1024ULL);
        if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) score += 1000000ULL;
        if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU) score += 100000ULL;
        if (best_pd == VK_NULL_HANDLE || score > best_score) {
            best_pd = devs[i];
            best_score = score;
            best_qf = gfx_qf;
        }
    }

    if (best_pd == VK_NULL_HANDLE) {
        rmj_vk_destroy(vk);
        return RMJ_ERR_NOT_FOUND;
    }

    vk->phys_device = best_pd;
    vk->graphics_family = best_qf;

    VkPhysicalDeviceProperties props;
    vkGetPhysicalDeviceProperties(best_pd, &props);
    VkPhysicalDeviceMemoryProperties memp;
    vkGetPhysicalDeviceMemoryProperties(best_pd, &memp);
    rmj_u64 vram = 0ULL;
    for (uint32_t h = 0U; h < memp.memoryHeapCount; ++h) {
        if ((memp.memoryHeaps[h].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT) != 0U) {
            vram += (rmj_u64)memp.memoryHeaps[h].size;
        }
    }

    vk->caps.available = true;
    vk->caps.is_discrete_gpu = (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU);
    vk->caps.api_version_major = VK_API_VERSION_MAJOR(props.apiVersion);
    vk->caps.api_version_minor = VK_API_VERSION_MINOR(props.apiVersion);
    vk->caps.vendor_id = props.vendorID;
    vk->caps.device_id = props.deviceID;
    vk->caps.device_local_bytes = vram;
    vk->caps.max_image_dim_2d = props.limits.maxImageDimension2D;
    vk->caps.max_push_constant_size = props.limits.maxPushConstantsSize;
    rmj_usize dlen = strnlen(props.deviceName, sizeof(vk->caps.device_name) - 1U);
    memcpy(vk->caps.device_name, props.deviceName, dlen);
    vk->caps.device_name[dlen] = '\0';
    vk->caps.has_dynamic_rendering = dev_has_ext(best_pd, VK_KHR_DYNAMIC_RENDERING_EXTENSION_NAME) ||
                                     props.apiVersion >= VK_API_VERSION_1_3;
    vk->caps.has_ray_tracing = dev_has_ext(best_pd, VK_KHR_RAY_TRACING_PIPELINE_EXTENSION_NAME);
    vk->caps.has_mesh_shaders = dev_has_ext(best_pd, VK_EXT_MESH_SHADER_EXTENSION_NAME);

    VkPhysicalDeviceVulkan12Features feat12;
    memset(&feat12, 0, sizeof(feat12));
    feat12.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES;
    VkPhysicalDeviceFeatures2 feat2;
    memset(&feat2, 0, sizeof(feat2));
    feat2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
    feat2.pNext = &feat12;
    vkGetPhysicalDeviceFeatures2(best_pd, &feat2);
    vk->caps.has_timeline_semaphores = (feat12.timelineSemaphore == VK_TRUE);
    vk->caps.recommended_tier = score_quality_tier(&vk->caps);

    float qprio = 1.0f;
    VkDeviceQueueCreateInfo qci;
    memset(&qci, 0, sizeof(qci));
    qci.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
    qci.queueFamilyIndex = best_qf;
    qci.queueCount = 1U;
    qci.pQueuePriorities = &qprio;

    VkPhysicalDeviceVulkan12Features enable12;
    memset(&enable12, 0, sizeof(enable12));
    enable12.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES;
    enable12.timelineSemaphore = feat12.timelineSemaphore;

    VkDeviceCreateInfo dci;
    memset(&dci, 0, sizeof(dci));
    dci.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
    dci.queueCreateInfoCount = 1U;
    dci.pQueueCreateInfos = &qci;
    if (vk->caps.has_timeline_semaphores) {
        dci.pNext = &enable12;
    }

    if (vkCreateDevice(best_pd, &dci, NULL, &vk->device) != VK_SUCCESS) {
        rmj_vk_destroy(vk);
        return RMJ_ERR_INTERNAL;
    }
    vkGetDeviceQueue(vk->device, best_qf, 0U, &vk->graphics_queue);

    if (vk->caps.has_timeline_semaphores) {
        VkSemaphoreTypeCreateInfo stci;
        memset(&stci, 0, sizeof(stci));
        stci.sType = VK_STRUCTURE_TYPE_SEMAPHORE_TYPE_CREATE_INFO;
        stci.semaphoreType = VK_SEMAPHORE_TYPE_TIMELINE;
        stci.initialValue = 0ULL;

        VkSemaphoreCreateInfo sci;
        memset(&sci, 0, sizeof(sci));
        sci.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
        sci.pNext = &stci;
        if (vkCreateSemaphore(vk->device, &sci, NULL, &vk->timeline_sem) != VK_SUCCESS) {
            vk->timeline_sem = VK_NULL_HANDLE;
            vk->caps.has_timeline_semaphores = false;
        }
    }

    RMJ_LOGI("render", "Vulkan device: %s (VRAM=%llu MiB, tier=%d, timeline=%d, dyn_render=%d, val=%d)",
             vk->caps.device_name,
             (unsigned long long)(vk->caps.device_local_bytes / (1024ULL * 1024ULL)),
             (int)vk->caps.recommended_tier,
             (int)vk->caps.has_timeline_semaphores,
             (int)vk->caps.has_dynamic_rendering,
             (int)vk->caps.validation_enabled);
    *out_vk = vk;
    return RMJ_OK;
}

void rmj_vk_destroy(rmj_vk_backend* vk) {
    if (!vk) return;
    if (vk->device != VK_NULL_HANDLE) {
        (void)vkDeviceWaitIdle(vk->device);
    }
    /* Drain all remaining deferred retirements on shutdown after device idle */
    (void)rmj_vk_collect_retired(vk, UINT64_MAX);
    if (vk->timeline_sem != VK_NULL_HANDLE) {
        vkDestroySemaphore(vk->device, vk->timeline_sem, NULL);
    }
    if (vk->device != VK_NULL_HANDLE) {
        vkDestroyDevice(vk->device, NULL);
    }
    if (vk->instance != VK_NULL_HANDLE) {
        vkDestroyInstance(vk->instance, NULL);
    }
    rmj_free_aligned(vk->alloc, vk, sizeof(*vk), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
}

void rmj_vk_get_caps(const rmj_vk_backend* vk, rmj_vk_caps* out_caps) {
    if (!out_caps) return;
    if (!vk) { memset(out_caps, 0, sizeof(*out_caps)); return; }
    *out_caps = vk->caps;
}

rmj_u64 rmj_vk_current_timeline_value(const rmj_vk_backend* vk) {
    return vk ? vk->next_timeline_value : 0ULL;
}

rmj_u64 rmj_vk_completed_timeline_value(const rmj_vk_backend* vk) {
    if (!vk || vk->timeline_sem == VK_NULL_HANDLE) return vk ? vk->next_timeline_value : 0ULL;
    uint64_t val = 0ULL;
    if (vkGetSemaphoreCounterValue(vk->device, vk->timeline_sem, &val) != VK_SUCCESS) return 0ULL;
    return (rmj_u64)val;
}

rmj_result rmj_vk_defer_retire(rmj_vk_backend* vk, rmj_u64 retire_after_value,
                               rmj_vk_retire_fn fn, void* handle, void* user_data) {
    if (!vk || !fn) return RMJ_ERR_INVALID_ARG;
    for (rmj_u32 i = 0U; i < RMJ_VK_MAX_RETIRE; ++i) {
        if (!vk->retire_queue[i].active) {
            vk->retire_queue[i] = (rmj_vk_retire_item){
                .active = true,
                .after_value = retire_after_value,
                .fn = fn,
                .handle = handle,
                .user_data = user_data
            };
            return RMJ_OK;
        }
    }
    return RMJ_ERR_CAPACITY;
}

rmj_u32 rmj_vk_collect_retired(rmj_vk_backend* vk, rmj_u64 completed_value) {
    if (!vk) return 0U;
    rmj_u32 retired = 0U;
    for (rmj_u32 i = 0U; i < RMJ_VK_MAX_RETIRE; ++i) {
        if (vk->retire_queue[i].active && vk->retire_queue[i].after_value <= completed_value) {
            rmj_vk_retire_item item = vk->retire_queue[i];
            vk->retire_queue[i].active = false;
            item.fn(item.handle, item.user_data);
            retired++;
        }
    }
    return retired;
}

rmj_result rmj_vk_wait_idle(rmj_vk_backend* vk) {
    if (!vk) return RMJ_ERR_INVALID_ARG;
    if (vk->device != VK_NULL_HANDLE) {
        if (vkDeviceWaitIdle(vk->device) != VK_SUCCESS) return RMJ_ERR_INTERNAL;
    }
    (void)rmj_vk_collect_retired(vk, UINT64_MAX);
    return RMJ_OK;
}
