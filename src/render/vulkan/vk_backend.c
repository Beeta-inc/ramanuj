#include "vk_backend_internal.h"
#include "ramanuj/core/log.h"

#include <string.h>

static VKAPI_ATTR VkBool32 VKAPI_CALL vk_debug_callback(
    VkDebugUtilsMessageSeverityFlagBitsEXT severity,
    VkDebugUtilsMessageTypeFlagsEXT types,
    const VkDebugUtilsMessengerCallbackDataEXT* cb_data,
    void* user_data
) {
    (void)types;
    rmj_vk_backend* vk = (rmj_vk_backend*)user_data;
    const char* msg = (cb_data && cb_data->pMessage) ? cb_data->pMessage : "(null)";
    if ((severity & VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT) != 0U) {
        if (vk) atomic_fetch_add_explicit(&vk->val_error_count, 1ULL, memory_order_relaxed);
        RMJ_LOGE("vulkan", "%s", msg);
    } else if ((severity & VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT) != 0U) {
        RMJ_LOGW("vulkan", "%s", msg);
    } else {
        RMJ_LOGI("vulkan", "%s", msg);
    }
    return VK_FALSE;
}

static bool has_validation_layer(const rmj_allocator* alloc) {
    uint32_t count = 0U;
    if (vkEnumerateInstanceLayerProperties(&count, NULL) != VK_SUCCESS || count == 0U) return false;
    rmj_usize bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)count, sizeof(VkLayerProperties), &bytes)) return false;
    VkLayerProperties* layers = (VkLayerProperties*)rmj_alloc_aligned(
        alloc, bytes, _Alignof(VkLayerProperties), RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
    if (!layers) return false;
    bool found = false;
    if (vkEnumerateInstanceLayerProperties(&count, layers) == VK_SUCCESS) {
        for (uint32_t i = 0U; i < count; ++i) {
            if (strcmp(layers[i].layerName, "VK_LAYER_KHRONOS_validation") == 0) { found = true; break; }
        }
    }
    rmj_free_aligned(alloc, layers, bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
    return found;
}

static bool inst_has_ext(const rmj_allocator* alloc, const char* ext_name) {
    uint32_t count = 0U;
    if (vkEnumerateInstanceExtensionProperties(NULL, &count, NULL) != VK_SUCCESS || count == 0U) return false;
    rmj_usize bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)count, sizeof(VkExtensionProperties), &bytes)) return false;
    VkExtensionProperties* exts = (VkExtensionProperties*)rmj_alloc_aligned(
        alloc, bytes, _Alignof(VkExtensionProperties), RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
    if (!exts) return false;
    bool found = false;
    if (vkEnumerateInstanceExtensionProperties(NULL, &count, exts) == VK_SUCCESS) {
        for (uint32_t i = 0U; i < count; ++i) {
            if (strcmp(exts[i].extensionName, ext_name) == 0) { found = true; break; }
        }
    }
    rmj_free_aligned(alloc, exts, bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
    return found;
}

static bool dev_has_ext(const rmj_allocator* alloc, VkPhysicalDevice pd, const char* ext_name) {
    uint32_t count = 0U;
    if (vkEnumerateDeviceExtensionProperties(pd, NULL, &count, NULL) != VK_SUCCESS || count == 0U) return false;
    rmj_usize bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)count, sizeof(VkExtensionProperties), &bytes)) return false;
    VkExtensionProperties* exts = (VkExtensionProperties*)rmj_alloc_aligned(
        alloc, bytes, _Alignof(VkExtensionProperties), RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
    if (!exts) return false;
    bool found = false;
    if (vkEnumerateDeviceExtensionProperties(pd, NULL, &count, exts) == VK_SUCCESS) {
        for (uint32_t i = 0U; i < count; ++i) {
            if (strcmp(exts[i].extensionName, ext_name) == 0) { found = true; break; }
        }
    }
    rmj_free_aligned(alloc, exts, bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
    return found;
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
    vk->retire_cap = RMJ_VK_MAX_RETIRE;
    if (!rmj_result_is_ok(rmj_mutex_init(&vk->retire_lock))) {
        rmj_free_aligned(a, vk, sizeof(*vk), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
        return RMJ_ERR_INTERNAL;
    }
    vk->retire_lock_ready = true;
    vk->retire_queue = (rmj_vk_retire_item*)rmj_alloc_aligned(
        a, sizeof(rmj_vk_retire_item) * (rmj_usize)vk->retire_cap,
        _Alignof(rmj_vk_retire_item), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    if (!vk->retire_queue) {
        rmj_mutex_destroy(&vk->retire_lock);
        rmj_free_aligned(a, vk, sizeof(*vk), RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(vk->retire_queue, 0, sizeof(rmj_vk_retire_item) * (rmj_usize)vk->retire_cap);

    const char* req_layers[1] = { "VK_LAYER_KHRONOS_validation" };
    const char* req_exts[1]   = { VK_EXT_DEBUG_UTILS_EXTENSION_NAME };
    bool use_val = desc->enable_validation && has_validation_layer(a);
    bool use_dbg_utils = use_val && inst_has_ext(a, VK_EXT_DEBUG_UTILS_EXTENSION_NAME);

    VkApplicationInfo ai;
    memset(&ai, 0, sizeof(ai));
    ai.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
    ai.pApplicationName = desc->app_name ? desc->app_name : "Ramanuj";
    ai.applicationVersion = VK_MAKE_VERSION(0, 1, 0);
    ai.pEngineName = "Ramanuj";
    ai.engineVersion = VK_MAKE_VERSION(0, 1, 0);
    uint32_t loader_ver = VK_API_VERSION_1_0;
    PFN_vkEnumerateInstanceVersion fn_enum_ver =
        (PFN_vkEnumerateInstanceVersion)vkGetInstanceProcAddr(NULL, "vkEnumerateInstanceVersion");
    if (fn_enum_ver && fn_enum_ver(&loader_ver) == VK_SUCCESS && loader_ver >= VK_API_VERSION_1_3) {
        ai.apiVersion = VK_API_VERSION_1_3;
    } else {
        ai.apiVersion = VK_API_VERSION_1_2;
    }

    VkDebugUtilsMessengerCreateInfoEXT dbg_ci;
    memset(&dbg_ci, 0, sizeof(dbg_ci));
    dbg_ci.sType = VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT;
    dbg_ci.messageSeverity = VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT |
                             VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT;
    dbg_ci.messageType = VK_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT |
                         VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT |
                         VK_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT;
    dbg_ci.pfnUserCallback = vk_debug_callback;
    dbg_ci.pUserData = vk;

    VkInstanceCreateInfo ici;
    memset(&ici, 0, sizeof(ici));
    ici.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
    ici.pApplicationInfo = &ai;
    if (use_val) {
        ici.enabledLayerCount = 1U;
        ici.ppEnabledLayerNames = req_layers;
    }
    if (use_dbg_utils) {
        ici.enabledExtensionCount = 1U;
        ici.ppEnabledExtensionNames = req_exts;
        ici.pNext = &dbg_ci;
    }

    VkResult vr = vkCreateInstance(&ici, NULL, &vk->instance);
    if (vr != VK_SUCCESS) {
        RMJ_LOGW("vulkan", "vkCreateInstance failed (VkResult=%d)", (int)vr);
        rmj_vk_destroy(vk);
        return RMJ_ERR_NOT_FOUND;
    }
    vk->caps.validation_enabled = use_val;
    if (use_dbg_utils) {
        PFN_vkCreateDebugUtilsMessengerEXT fn_create =
            (PFN_vkCreateDebugUtilsMessengerEXT)vkGetInstanceProcAddr(
                vk->instance, "vkCreateDebugUtilsMessengerEXT");
        if (fn_create) {
            if (fn_create(vk->instance, &dbg_ci, NULL, &vk->debug_messenger) != VK_SUCCESS) {
                vk->debug_messenger = VK_NULL_HANDLE;
            }
        }
    }

    uint32_t dev_count = 0U;
    vr = vkEnumeratePhysicalDevices(vk->instance, &dev_count, NULL);
    if (vr != VK_SUCCESS || dev_count == 0U) {
        rmj_vk_destroy(vk);
        return RMJ_ERR_NOT_FOUND;
    }
    rmj_usize devs_bytes = 0U;
    if (!rmj_mul_size_checked((rmj_usize)dev_count, sizeof(VkPhysicalDevice), &devs_bytes)) {
        rmj_vk_destroy(vk);
        return RMJ_ERR_CAPACITY;
    }
    VkPhysicalDevice* devs = (VkPhysicalDevice*)rmj_alloc_aligned(
        a, devs_bytes, _Alignof(VkPhysicalDevice), RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
    if (!devs) {
        rmj_vk_destroy(vk);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    vr = vkEnumeratePhysicalDevices(vk->instance, &dev_count, devs);
    if (vr != VK_SUCCESS && vr != VK_INCOMPLETE) {
        rmj_free_aligned(a, devs, devs_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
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
        rmj_usize qf_bytes = 0U;
        if (!rmj_mul_size_checked((rmj_usize)qf_count, sizeof(VkQueueFamilyProperties), &qf_bytes)) continue;
        VkQueueFamilyProperties* qfs = (VkQueueFamilyProperties*)rmj_alloc_aligned(
            a, qf_bytes, _Alignof(VkQueueFamilyProperties), RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
        if (!qfs) continue;
        vkGetPhysicalDeviceQueueFamilyProperties(devs[i], &qf_count, qfs);
        rmj_u32 gfx_qf = UINT32_MAX;
        for (uint32_t q = 0U; q < qf_count; ++q) {
            if ((qfs[q].queueFlags & VK_QUEUE_GRAPHICS_BIT) != 0U) { gfx_qf = q; break; }
        }
        rmj_free_aligned(a, qfs, qf_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);
        if (gfx_qf == UINT32_MAX) continue;

        VkPhysicalDeviceProperties props;
        vkGetPhysicalDeviceProperties(devs[i], &props);
        VkPhysicalDeviceMemoryProperties memp;
        vkGetPhysicalDeviceMemoryProperties(devs[i], &memp);
        rmj_u64 vram = 0ULL;
        for (uint32_t h = 0U; h < memp.memoryHeapCount; ++h) {
            if ((memp.memoryHeaps[h].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT) != 0U &&
                (rmj_u64)memp.memoryHeaps[h].size > vram) {
                vram = (rmj_u64)memp.memoryHeaps[h].size;
            }
        }
        rmj_u64 score = vram / (1024ULL * 1024ULL);
        if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) score += 1000000ULL;
        else if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU) score += 100000ULL;
        if (best_pd == VK_NULL_HANDLE || score > best_score) {
            best_pd = devs[i];
            best_score = score;
            best_qf = gfx_qf;
        }
    }
    rmj_free_aligned(a, devs, devs_bytes, RMJ_ALLOC_SCRATCH, RMJ_MEM_RENDER);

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
        if ((memp.memoryHeaps[h].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT) != 0U &&
            (rmj_u64)memp.memoryHeaps[h].size > vram) {
            vram = (rmj_u64)memp.memoryHeaps[h].size;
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
    vk->caps.has_dynamic_rendering = dev_has_ext(a, best_pd, VK_KHR_DYNAMIC_RENDERING_EXTENSION_NAME) ||
                                     props.apiVersion >= VK_API_VERSION_1_3;
    vk->caps.has_ray_tracing = dev_has_ext(a, best_pd, VK_KHR_RAY_TRACING_PIPELINE_EXTENSION_NAME);
    vk->caps.has_mesh_shaders = dev_has_ext(a, best_pd, VK_EXT_MESH_SHADER_EXTENSION_NAME);

    VkPhysicalDeviceFeatures supported_feats;
    memset(&supported_feats, 0, sizeof(supported_feats));
    vkGetPhysicalDeviceFeatures(best_pd, &supported_feats);
    vk->caps.has_tessellation = (supported_feats.tessellationShader == VK_TRUE);

    VkPhysicalDeviceVulkan12Features feat12;
    memset(&feat12, 0, sizeof(feat12));
    feat12.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES;
    if (props.apiVersion >= VK_API_VERSION_1_2) {
        VkPhysicalDeviceFeatures2 feat2;
        memset(&feat2, 0, sizeof(feat2));
        feat2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
        feat2.pNext = &feat12;
        vkGetPhysicalDeviceFeatures2(best_pd, &feat2);
    }
    vk->caps.has_timeline_semaphores = (feat12.timelineSemaphore == VK_TRUE);
    vk->caps.recommended_tier = score_quality_tier(&vk->caps);

    float qprio = 1.0f;
    VkDeviceQueueCreateInfo qci;
    memset(&qci, 0, sizeof(qci));
    qci.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
    qci.queueFamilyIndex = best_qf;
    qci.queueCount = 1U;
    qci.pQueuePriorities = &qprio;

    VkPhysicalDeviceFeatures enabled_feats;
    memset(&enabled_feats, 0, sizeof(enabled_feats));
    enabled_feats.tessellationShader = supported_feats.tessellationShader;

    VkPhysicalDeviceVulkan12Features enable12;
    memset(&enable12, 0, sizeof(enable12));
    enable12.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES;
    enable12.timelineSemaphore = feat12.timelineSemaphore;

    VkDeviceCreateInfo dci;
    memset(&dci, 0, sizeof(dci));
    dci.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
    dci.queueCreateInfoCount = 1U;
    dci.pQueueCreateInfos = &qci;
    dci.pEnabledFeatures = &enabled_feats;
    if (vk->caps.has_timeline_semaphores) {
        dci.pNext = &enable12;
    }

    vr = vkCreateDevice(best_pd, &dci, NULL, &vk->device);
    if (vr != VK_SUCCESS) {
        RMJ_LOGE("vulkan", "vkCreateDevice failed (VkResult=%d)", (int)vr);
        rmj_vk_destroy(vk);
        return RMJ_ERR_INTERNAL;
    }
    vkGetDeviceQueue(vk->device, best_qf, 0U, &vk->graphics_queue);
    if (!rmj_result_is_ok(rmj_vk_vram_init(vk))) {
        rmj_vk_destroy(vk);
        return RMJ_ERR_INTERNAL;
    }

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
    rmj_vk_pipeline_shutdown_internal(vk);
    rmj_vk_vram_shutdown(vk);
    if (vk->retire_queue && vk->retire_cap > 0U) {
        rmj_free_aligned(vk->alloc, vk->retire_queue,
                         sizeof(rmj_vk_retire_item) * (rmj_usize)vk->retire_cap,
                         RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    }
    if (vk->retire_lock_ready) rmj_mutex_destroy(&vk->retire_lock);
    if (vk->timeline_sem != VK_NULL_HANDLE) {
        vkDestroySemaphore(vk->device, vk->timeline_sem, NULL);
    }
    if (vk->device != VK_NULL_HANDLE) {
        vkDestroyDevice(vk->device, NULL);
    }
    if (vk->debug_messenger != VK_NULL_HANDLE && vk->instance != VK_NULL_HANDLE) {
        PFN_vkDestroyDebugUtilsMessengerEXT fn_destroy =
            (PFN_vkDestroyDebugUtilsMessengerEXT)vkGetInstanceProcAddr(
                vk->instance, "vkDestroyDebugUtilsMessengerEXT");
        if (fn_destroy) fn_destroy(vk->instance, vk->debug_messenger, NULL);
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
    VkResult vr = vkGetSemaphoreCounterValue(vk->device, vk->timeline_sem, &val);
    if (vr != VK_SUCCESS) {
        RMJ_LOGE("vulkan", "vkGetSemaphoreCounterValue failed (VkResult=%d)", (int)vr);
        return 0ULL;
    }
    return (rmj_u64)val;
}

rmj_u64 rmj_vk_validation_errors(const rmj_vk_backend* vk) {
    return vk ? atomic_load_explicit(&vk->val_error_count, memory_order_relaxed) : 0ULL;
}

rmj_result rmj_vk_defer_retire(rmj_vk_backend* vk, rmj_u64 retire_after_value,
                               rmj_vk_retire_fn fn, void* handle, void* user_data) {
    if (!vk || !fn) return RMJ_ERR_INVALID_ARG;
    rmj_mutex_lock(&vk->retire_lock);
    for (rmj_u32 i = 0U; i < vk->retire_cap; ++i) {
        if (!vk->retire_queue[i].active) {
            vk->retire_queue[i] = (rmj_vk_retire_item){
                .active = true,
                .after_value = retire_after_value,
                .fn = fn,
                .handle = handle,
                .user_data = user_data
            };
            rmj_mutex_unlock(&vk->retire_lock);
            return RMJ_OK;
        }
    }
    if (vk->retire_cap > UINT32_MAX / 2U) {
        rmj_mutex_unlock(&vk->retire_lock);
        return RMJ_ERR_CAPACITY;
    }
    rmj_u32 new_cap = vk->retire_cap * 2U;
    rmj_usize ob = 0U, nb = 0U;
    if (!rmj_mul_size_checked((rmj_usize)vk->retire_cap, sizeof(rmj_vk_retire_item), &ob) ||
        !rmj_mul_size_checked((rmj_usize)new_cap, sizeof(rmj_vk_retire_item), &nb)) {
        rmj_mutex_unlock(&vk->retire_lock);
        return RMJ_ERR_CAPACITY;
    }
    rmj_vk_retire_item* nq = (rmj_vk_retire_item*)rmj_realloc_aligned(
        vk->alloc, vk->retire_queue, ob, nb, _Alignof(rmj_vk_retire_item),
        RMJ_ALLOC_PERSISTENT, RMJ_MEM_RENDER);
    if (!nq) {
        rmj_mutex_unlock(&vk->retire_lock);
        return RMJ_ERR_OUT_OF_MEMORY;
    }
    memset(nq + vk->retire_cap, 0, nb - ob);
    rmj_u32 slot = vk->retire_cap;
    vk->retire_queue = nq;
    vk->retire_cap = new_cap;
    vk->retire_queue[slot] = (rmj_vk_retire_item){
        .active = true,
        .after_value = retire_after_value,
        .fn = fn,
        .handle = handle,
        .user_data = user_data
    };
    rmj_mutex_unlock(&vk->retire_lock);
    return RMJ_OK;
}

rmj_u32 rmj_vk_collect_retired(rmj_vk_backend* vk, rmj_u64 completed_value) {
    if (!vk || !vk->retire_queue) return 0U;
    rmj_u32 retired = 0U;
    for (;;) {
        rmj_vk_retire_item item;
        bool found = false;
        rmj_mutex_lock(&vk->retire_lock);
        for (rmj_u32 i = 0U; i < vk->retire_cap; ++i) {
            if (vk->retire_queue[i].active && vk->retire_queue[i].after_value <= completed_value) {
                item = vk->retire_queue[i];
                vk->retire_queue[i].active = false;
                found = true;
                break;
            }
        }
        rmj_mutex_unlock(&vk->retire_lock);
        if (!found) break;
        item.fn(item.handle, item.user_data);
        retired++;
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
