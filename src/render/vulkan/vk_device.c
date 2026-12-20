#include "vk_internal.h"
#include "ramanuj/core/alloc.h"
#include <stdio.h>
#include <string.h>

static bool has_ext(const VkExtensionProperties* exts, u32 count, const char* name) {
    for (u32 i = 0; i < count; ++i) {
        if (strcmp(exts[i].extensionName, name) == 0) return true;
    }
    return false;
}

static int score_physical_device(VkPhysicalDevice pd, VkSurfaceKHR surface,
                                 u32* out_qfam, rmj_gpu_caps* out_caps) {
    VkPhysicalDeviceProperties props;
    vkGetPhysicalDeviceProperties(pd, &props);

    uint32_t qcount = 0;
    vkGetPhysicalDeviceQueueFamilyProperties(pd, &qcount, NULL);
    if (qcount == 0) return -1;
    VkQueueFamilyProperties* qprops = (VkQueueFamilyProperties*)rmj_calloc(RMJ_MEM_VULKAN, qcount, sizeof(VkQueueFamilyProperties));
    if (!qprops) return -1;
    vkGetPhysicalDeviceQueueFamilyProperties(pd, &qcount, qprops);

    u32 chosen_q = UINT32_MAX;
    bool has_compute = false;
    for (u32 i = 0; i < qcount; ++i) {
        bool gfx = (qprops[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) != 0;
        bool cmp = (qprops[i].queueFlags & VK_QUEUE_COMPUTE_BIT) != 0;
        VkBool32 present_ok = VK_TRUE;
        if (surface != VK_NULL_HANDLE) {
            vkGetPhysicalDeviceSurfaceSupportKHR(pd, i, surface, &present_ok);
        }
        if (gfx && present_ok) {
            chosen_q = i;
            has_compute = cmp;
            break;
        }
    }
    rmj_free(RMJ_MEM_VULKAN, qprops);
    if (chosen_q == UINT32_MAX) return -1;

    uint32_t ecount = 0;
    vkEnumerateDeviceExtensionProperties(pd, NULL, &ecount, NULL);
    VkExtensionProperties* exts = ecount ? (VkExtensionProperties*)rmj_calloc(RMJ_MEM_VULKAN, ecount, sizeof(VkExtensionProperties)) : NULL;
    if (exts) vkEnumerateDeviceExtensionProperties(pd, NULL, &ecount, exts);

    bool has_as  = exts && has_ext(exts, ecount, VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME);
    bool has_rt  = exts && has_ext(exts, ecount, VK_KHR_RAY_TRACING_PIPELINE_EXTENSION_NAME);
    bool has_rq  = exts && has_ext(exts, ecount, VK_KHR_RAY_QUERY_EXTENSION_NAME);
    bool has_dho = exts && has_ext(exts, ecount, VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME);
    bool has_bda = exts && has_ext(exts, ecount, VK_KHR_BUFFER_DEVICE_ADDRESS_EXTENSION_NAME);
    rmj_free(RMJ_MEM_VULKAN, exts);

    int score = 10;
    if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) score += 10000;
    else if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU) score += 5000;
    else if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_VIRTUAL_GPU) score += 1000;
    else if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_CPU) score += 50;

    if (has_as && has_rt && has_dho && has_bda) score += 400;
    if (has_rq) score += 100;

    if (out_qfam) *out_qfam = chosen_q;
    if (out_caps) {
        memset(out_caps, 0, sizeof(*out_caps));
        snprintf(out_caps->device_name, sizeof(out_caps->device_name), "%s", props.deviceName);
        out_caps->vendor_id = props.vendorID;
        out_caps->device_id = props.deviceID;
        out_caps->api_version_major = VK_API_VERSION_MAJOR(props.apiVersion);
        out_caps->api_version_minor = VK_API_VERSION_MINOR(props.apiVersion);
        out_caps->is_software_device = (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_CPU);
        out_caps->supports_compute = has_compute;
        out_caps->supports_acceleration_structure = has_as && has_dho && has_bda;
        out_caps->supports_ray_tracing_pipeline = has_rt && has_as && has_dho && has_bda;
        out_caps->supports_ray_query = has_rq && has_as;

        if (out_caps->supports_ray_tracing_pipeline) {
            VkPhysicalDeviceRayTracingPipelinePropertiesKHR rt_props = {
                .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_TRACING_PIPELINE_PROPERTIES_KHR
            };
            VkPhysicalDeviceProperties2 p2 = {
                .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2,
                .pNext = &rt_props
            };
            vkGetPhysicalDeviceProperties2(pd, &p2);
            out_caps->max_ray_recursion_depth = rt_props.maxRayRecursionDepth;
        }
    }
    return score;
}

bool rmj_vk_device_init(rmj_vk_backend* vk, bool enable_validation) {
    VkApplicationInfo app_info = {
        .sType = VK_STRUCTURE_TYPE_APPLICATION_INFO,
        .pApplicationName = "Ramanuj Engine",
        .applicationVersion = VK_MAKE_VERSION(0, 1, 0),
        .pEngineName = "Ramanuj",
        .engineVersion = VK_MAKE_VERSION(0, 1, 0),
        .apiVersion = VK_API_VERSION_1_2
    };

    const char* inst_exts[4];
    u32 inst_ext_count = 0;
    if (!vk->headless) {
        inst_exts[inst_ext_count++] = VK_KHR_SURFACE_EXTENSION_NAME;
        inst_exts[inst_ext_count++] = VK_KHR_XLIB_SURFACE_EXTENSION_NAME;
    }

    const char* layers[1] = {"VK_LAYER_KHRONOS_validation"};
    u32 layer_count = 0;
    if (enable_validation) {
        uint32_t avail_layers = 0;
        vkEnumerateInstanceLayerProperties(&avail_layers, NULL);
        VkLayerProperties* lp = avail_layers ? (VkLayerProperties*)rmj_calloc(RMJ_MEM_VULKAN, avail_layers, sizeof(VkLayerProperties)) : NULL;
        if (lp) {
            vkEnumerateInstanceLayerProperties(&avail_layers, lp);
            for (u32 i = 0; i < avail_layers; ++i) {
                if (strcmp(lp[i].layerName, layers[0]) == 0) {
                    layer_count = 1;
                    break;
                }
            }
            rmj_free(RMJ_MEM_VULKAN, lp);
        }
    }

    VkInstanceCreateInfo ici = {
        .sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO,
        .pApplicationInfo = &app_info,
        .enabledLayerCount = layer_count,
        .ppEnabledLayerNames = layer_count ? layers : NULL,
        .enabledExtensionCount = inst_ext_count,
        .ppEnabledExtensionNames = inst_ext_count ? inst_exts : NULL
    };

    if (vkCreateInstance(&ici, NULL, &vk->instance) != VK_SUCCESS) {
        RMJ_LOGW("vulkan", "vkCreateInstance failed");
        return false;
    }

    if (!vk->headless) {
        VkXlibSurfaceCreateInfoKHR xsci = {
            .sType = VK_STRUCTURE_TYPE_XLIB_SURFACE_CREATE_INFO_KHR,
            .dpy = (Display*)rmj_window_native_display(vk->window),
            .window = (Window)rmj_window_native_xid(vk->window)
        };
        if (vkCreateXlibSurfaceKHR(vk->instance, &xsci, NULL, &vk->surface) != VK_SUCCESS) {
            RMJ_LOGW("vulkan", "vkCreateXlibSurfaceKHR failed");
            return false;
        }
    }

    uint32_t pd_count = 0;
    vkEnumeratePhysicalDevices(vk->instance, &pd_count, NULL);
    if (pd_count == 0) {
        RMJ_LOGW("vulkan", "No Vulkan physical devices found");
        return false;
    }
    VkPhysicalDevice* pds = (VkPhysicalDevice*)rmj_calloc(RMJ_MEM_VULKAN, pd_count, sizeof(VkPhysicalDevice));
    if (!pds) return false;
    vkEnumeratePhysicalDevices(vk->instance, &pd_count, pds);

    int best_score = -1;
    for (u32 i = 0; i < pd_count; ++i) {
        u32 qf = 0;
        rmj_gpu_caps c;
        int sc = score_physical_device(pds[i], vk->surface, &qf, &c);
        if (sc > best_score) {
            best_score = sc;
            vk->phys_dev = pds[i];
            vk->graphics_family = qf;
            vk->caps = c;
        }
    }
    rmj_free(RMJ_MEM_VULKAN, pds);
    if (best_score < 0) return false;

    const char* dev_exts[8];
    u32 dev_ext_count = 0;
    if (!vk->headless) dev_exts[dev_ext_count++] = VK_KHR_SWAPCHAIN_EXTENSION_NAME;

    VkPhysicalDeviceBufferDeviceAddressFeatures bda_feat = {
        .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_BUFFER_DEVICE_ADDRESS_FEATURES,
        .bufferDeviceAddress = VK_TRUE
    };
    VkPhysicalDeviceAccelerationStructureFeaturesKHR as_feat = {
        .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR,
        .pNext = &bda_feat,
        .accelerationStructure = VK_TRUE
    };
    VkPhysicalDeviceRayTracingPipelineFeaturesKHR rt_feat = {
        .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_TRACING_PIPELINE_FEATURES_KHR,
        .pNext = &as_feat,
        .rayTracingPipeline = VK_TRUE
    };

    void* pnext_chain = NULL;
    if (vk->caps.supports_ray_tracing_pipeline) {
        dev_exts[dev_ext_count++] = VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME;
        dev_exts[dev_ext_count++] = VK_KHR_RAY_TRACING_PIPELINE_EXTENSION_NAME;
        dev_exts[dev_ext_count++] = VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME;
        dev_exts[dev_ext_count++] = VK_KHR_BUFFER_DEVICE_ADDRESS_EXTENSION_NAME;
        if (vk->caps.supports_ray_query) {
            dev_exts[dev_ext_count++] = VK_KHR_RAY_QUERY_EXTENSION_NAME;
        }
        pnext_chain = &rt_feat;
        vk->rt_enabled = true;
    }

    float q_prio = 1.0f;
    VkDeviceQueueCreateInfo dqci = {
        .sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO,
        .queueFamilyIndex = vk->graphics_family,
        .queueCount = 1,
        .pQueuePriorities = &q_prio
    };
    VkDeviceCreateInfo dci = {
        .sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO,
        .pNext = pnext_chain,
        .queueCreateInfoCount = 1,
        .pQueueCreateInfos = &dqci,
        .enabledExtensionCount = dev_ext_count,
        .ppEnabledExtensionNames = dev_ext_count ? dev_exts : NULL
    };

    if (vkCreateDevice(vk->phys_dev, &dci, NULL, &vk->device) != VK_SUCCESS) {
        RMJ_LOGW("vulkan", "vkCreateDevice failed");
        return false;
    }
    vkGetDeviceQueue(vk->device, vk->graphics_family, 0, &vk->graphics_queue);

    if (vk->rt_enabled) {
        vk->pfn_GetBufferDeviceAddress = (PFN_vkGetBufferDeviceAddressKHR)
            vkGetDeviceProcAddr(vk->device, "vkGetBufferDeviceAddressKHR");
        vk->pfn_CreateAccelerationStructureKHR = (PFN_vkCreateAccelerationStructureKHR)
            vkGetDeviceProcAddr(vk->device, "vkCreateAccelerationStructureKHR");
        vk->pfn_DestroyAccelerationStructureKHR = (PFN_vkDestroyAccelerationStructureKHR)
            vkGetDeviceProcAddr(vk->device, "vkDestroyAccelerationStructureKHR");
        vk->pfn_GetAccelerationStructureBuildSizesKHR = (PFN_vkGetAccelerationStructureBuildSizesKHR)
            vkGetDeviceProcAddr(vk->device, "vkGetAccelerationStructureBuildSizesKHR");
        vk->pfn_CmdBuildAccelerationStructuresKHR = (PFN_vkCmdBuildAccelerationStructuresKHR)
            vkGetDeviceProcAddr(vk->device, "vkCmdBuildAccelerationStructuresKHR");
        vk->pfn_GetAccelerationStructureDeviceAddressKHR = (PFN_vkGetAccelerationStructureDeviceAddressKHR)
            vkGetDeviceProcAddr(vk->device, "vkGetAccelerationStructureDeviceAddressKHR");
        vk->pfn_CreateRayTracingPipelinesKHR = (PFN_vkCreateRayTracingPipelinesKHR)
            vkGetDeviceProcAddr(vk->device, "vkCreateRayTracingPipelinesKHR");
        vk->pfn_CmdTraceRaysKHR = (PFN_vkCmdTraceRaysKHR)
            vkGetDeviceProcAddr(vk->device, "vkCmdTraceRaysKHR");
    }

    return true;
}

void rmj_vk_device_shutdown(rmj_vk_backend* vk) {
    if (vk->device) vkDestroyDevice(vk->device, NULL);
    if (vk->surface) vkDestroySurfaceKHR(vk->instance, vk->surface, NULL);
    if (vk->instance) vkDestroyInstance(vk->instance, NULL);
    vk->device = VK_NULL_HANDLE;
    vk->surface = VK_NULL_HANDLE;
    vk->instance = VK_NULL_HANDLE;
}
