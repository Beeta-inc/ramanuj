#define VK_USE_PLATFORM_XLIB_KHR
#include <X11/Xlib.h>
#include <vulkan/vulkan.h>

#include "ramanuj/render/vulkan_backend.h"
#include "ramanuj/render/spirv_embed.h"
#include "ramanuj/core/log.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

struct rmj_vk_backend {
    rmj_window* window;
    bool headless;
    u32 width;
    u32 height;

    VkInstance instance;
    VkPhysicalDevice phys_dev;
    VkDevice device;
    VkQueue graphics_queue;
    u32 graphics_family;

    VkSurfaceKHR surface;
    VkSwapchainKHR swapchain;
    VkFormat swap_format;
    VkExtent2D swap_extent;
    VkImage* swap_images;
    VkImageView* swap_views;
    u32 swap_image_count;

    VkRenderPass render_pass;
    VkFramebuffer* framebuffers;

    /* Headless offscreen target when no surface */
    VkImage offscreen_image;
    VkDeviceMemory offscreen_mem;
    VkImageView offscreen_view;
    VkFramebuffer offscreen_fb;

    /* Depth buffer */
    VkImage depth_image;
    VkDeviceMemory depth_mem;
    VkImageView depth_view;

    /* Raster pipeline */
    VkPipelineLayout raster_layout;
    VkPipeline raster_pipeline;

    /* Fullscreen present pipeline (for RT/PT image upload) */
    VkDescriptorSetLayout fs_desc_layout;
    VkDescriptorPool desc_pool;
    VkDescriptorSet fs_desc_set;
    VkPipelineLayout fs_layout;
    VkPipeline fs_pipeline;
    VkSampler fs_sampler;
    VkImage pt_image;
    VkDeviceMemory pt_image_mem;
    VkImageView pt_image_view;
    VkBuffer pt_staging_buf;
    VkDeviceMemory pt_staging_mem;
    VkDeviceSize pt_staging_size;
    VkBuffer readback_buf;
    VkDeviceMemory readback_mem;
    VkDeviceSize readback_size;

    /* Compute capability pipeline */
    VkShaderModule comp_clear_mod;

    /* Dynamic geometry buffers */
    VkBuffer vbo;
    VkDeviceMemory vbo_mem;
    VkDeviceSize vbo_size;
    VkBuffer ibo;
    VkDeviceMemory ibo_mem;
    VkDeviceSize ibo_size;

    VkCommandPool cmd_pool;
    VkCommandBuffer cmd_buf;
    VkSemaphore sem_avail;
    VkSemaphore sem_render;
    VkFence fence_frame;

    /* Hardware Ray Tracing extensions & dispatch table (populated on capable GPUs) */
    rmj_gpu_caps caps;
    bool rt_enabled;
    PFN_vkGetBufferDeviceAddressKHR pfn_GetBufferDeviceAddress;
    PFN_vkCreateAccelerationStructureKHR pfn_CreateAccelerationStructureKHR;
    PFN_vkDestroyAccelerationStructureKHR pfn_DestroyAccelerationStructureKHR;
    PFN_vkGetAccelerationStructureBuildSizesKHR pfn_GetAccelerationStructureBuildSizesKHR;
    PFN_vkCmdBuildAccelerationStructuresKHR pfn_CmdBuildAccelerationStructuresKHR;
    PFN_vkGetAccelerationStructureDeviceAddressKHR pfn_GetAccelerationStructureDeviceAddressKHR;
    PFN_vkCreateRayTracingPipelinesKHR pfn_CreateRayTracingPipelinesKHR;
    PFN_vkCmdTraceRaysKHR pfn_CmdTraceRaysKHR;

    /* Hardware RT BLAS/TLAS handles */
    VkAccelerationStructureKHR blas;
    VkBuffer blas_buf;
    VkDeviceMemory blas_mem;
    VkAccelerationStructureKHR tlas;
    VkBuffer tlas_buf;
    VkDeviceMemory tlas_mem;
    bool as_built;
};

static uint32_t find_mem_type(VkPhysicalDevice phys, uint32_t type_filter, VkMemoryPropertyFlags props) {
    VkPhysicalDeviceMemoryProperties mem_props;
    vkGetPhysicalDeviceMemoryProperties(phys, &mem_props);
    for (uint32_t i = 0; i < mem_props.memoryTypeCount; ++i) {
        if ((type_filter & (1u << i)) &&
            (mem_props.memoryTypes[i].propertyFlags & props) == props) {
            return i;
        }
    }
    return UINT32_MAX;
}

static bool create_buffer(
    rmj_vk_backend* vk,
    VkDeviceSize size,
    VkBufferUsageFlags usage,
    VkMemoryPropertyFlags mem_props,
    bool device_addr,
    VkBuffer* out_buf,
    VkDeviceMemory* out_mem
) {
    VkBufferCreateInfo bci = {
        .sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO,
        .size = size,
        .usage = usage,
        .sharingMode = VK_SHARING_MODE_EXCLUSIVE
    };
    if (vkCreateBuffer(vk->device, &bci, NULL, out_buf) != VK_SUCCESS) return false;

    VkMemoryRequirements req;
    vkGetBufferMemoryRequirements(vk->device, *out_buf, &req);
    uint32_t mt = find_mem_type(vk->phys_dev, req.memoryTypeBits, mem_props);
    if (mt == UINT32_MAX) {
        vkDestroyBuffer(vk->device, *out_buf, NULL);
        return false;
    }

    VkMemoryAllocateFlagsInfo flags_info = {
        .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_FLAGS_INFO,
        .flags = VK_MEMORY_ALLOCATE_DEVICE_ADDRESS_BIT
    };
    VkMemoryAllocateInfo mai = {
        .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
        .pNext = device_addr ? &flags_info : NULL,
        .allocationSize = req.size,
        .memoryTypeIndex = mt
    };
    if (vkAllocateMemory(vk->device, &mai, NULL, out_mem) != VK_SUCCESS) {
        vkDestroyBuffer(vk->device, *out_buf, NULL);
        return false;
    }
    vkBindBufferMemory(vk->device, *out_buf, *out_mem, 0);
    return true;
}

static bool create_image(
    rmj_vk_backend* vk,
    u32 w, u32 h,
    VkFormat fmt,
    VkImageUsageFlags usage,
    VkImageAspectFlags aspect,
    VkImage* out_img,
    VkDeviceMemory* out_mem,
    VkImageView* out_view
) {
    VkImageCreateInfo ici = {
        .sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO,
        .imageType = VK_IMAGE_TYPE_2D,
        .format = fmt,
        .extent = {w, h, 1},
        .mipLevels = 1,
        .arrayLayers = 1,
        .samples = VK_SAMPLE_COUNT_1_BIT,
        .tiling = VK_IMAGE_TILING_OPTIMAL,
        .usage = usage,
        .sharingMode = VK_SHARING_MODE_EXCLUSIVE,
        .initialLayout = VK_IMAGE_LAYOUT_UNDEFINED
    };
    if (vkCreateImage(vk->device, &ici, NULL, out_img) != VK_SUCCESS) return false;

    VkMemoryRequirements req;
    vkGetImageMemoryRequirements(vk->device, *out_img, &req);
    uint32_t mt = find_mem_type(vk->phys_dev, req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    if (mt == UINT32_MAX) return false;

    VkMemoryAllocateInfo mai = {
        .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
        .allocationSize = req.size,
        .memoryTypeIndex = mt
    };
    if (vkAllocateMemory(vk->device, &mai, NULL, out_mem) != VK_SUCCESS) return false;
    vkBindImageMemory(vk->device, *out_img, *out_mem, 0);

    VkImageViewCreateInfo ivci = {
        .sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO,
        .image = *out_img,
        .viewType = VK_IMAGE_VIEW_TYPE_2D,
        .format = fmt,
        .subresourceRange = {
            .aspectMask = aspect,
            .baseMipLevel = 0,
            .levelCount = 1,
            .baseArrayLayer = 0,
            .layerCount = 1
        }
    };
    if (vkCreateImageView(vk->device, &ivci, NULL, out_view) != VK_SUCCESS) return false;
    return true;
}

static VkShaderModule create_shader_mod(VkDevice dev, rmj_spv_blob blob) {
    VkShaderModuleCreateInfo ci = {
        .sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO,
        .codeSize = blob.byte_size,
        .pCode = blob.words
    };
    VkShaderModule mod = VK_NULL_HANDLE;
    if (vkCreateShaderModule(dev, &ci, NULL, &mod) != VK_SUCCESS) {
        return VK_NULL_HANDLE;
    }
    return mod;
}

static bool has_ext(const VkExtensionProperties* exts, u32 count, const char* name) {
    for (u32 i = 0; i < count; ++i) {
        if (strcmp(exts[i].extensionName, name) == 0) return true;
    }
    return false;
}

static int score_physical_device(VkPhysicalDevice pd, VkSurfaceKHR surface, u32* out_qfam, rmj_gpu_caps* out_caps) {
    VkPhysicalDeviceProperties props;
    vkGetPhysicalDeviceProperties(pd, &props);

    uint32_t qcount = 0;
    vkGetPhysicalDeviceQueueFamilyProperties(pd, &qcount, NULL);
    if (qcount == 0) return -1;
    VkQueueFamilyProperties* qprops = (VkQueueFamilyProperties*)calloc(qcount, sizeof(VkQueueFamilyProperties));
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
    free(qprops);
    if (chosen_q == UINT32_MAX) return -1;

    uint32_t ecount = 0;
    vkEnumerateDeviceExtensionProperties(pd, NULL, &ecount, NULL);
    VkExtensionProperties* exts = ecount ? (VkExtensionProperties*)calloc(ecount, sizeof(VkExtensionProperties)) : NULL;
    if (exts) vkEnumerateDeviceExtensionProperties(pd, NULL, &ecount, exts);

    bool has_as = exts && has_ext(exts, ecount, VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME);
    bool has_rt = exts && has_ext(exts, ecount, VK_KHR_RAY_TRACING_PIPELINE_EXTENSION_NAME);
    bool has_rq = exts && has_ext(exts, ecount, VK_KHR_RAY_QUERY_EXTENSION_NAME);
    bool has_dho = exts && has_ext(exts, ecount, VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME);
    bool has_bda = exts && has_ext(exts, ecount, VK_KHR_BUFFER_DEVICE_ADDRESS_EXTENSION_NAME);
    free(exts);

    int score = 10;
    if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) score += 1000;
    else if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU) score += 500;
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

static bool create_render_pass_and_pipelines(rmj_vk_backend* vk) {
    VkAttachmentDescription atts[2] = {
        {
            .format = vk->swap_format,
            .samples = VK_SAMPLE_COUNT_1_BIT,
            .loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR,
            .storeOp = VK_ATTACHMENT_STORE_OP_STORE,
            .stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE,
            .stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE,
            .initialLayout = VK_IMAGE_LAYOUT_UNDEFINED,
            .finalLayout = vk->headless ? VK_IMAGE_LAYOUT_GENERAL : VK_IMAGE_LAYOUT_PRESENT_SRC_KHR
        },
        {
            .format = VK_FORMAT_D32_SFLOAT,
            .samples = VK_SAMPLE_COUNT_1_BIT,
            .loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR,
            .storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE,
            .stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE,
            .stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE,
            .initialLayout = VK_IMAGE_LAYOUT_UNDEFINED,
            .finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL
        }
    };
    VkAttachmentReference color_ref = {0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    VkAttachmentReference depth_ref = {1, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
    VkSubpassDescription subpass = {
        .pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS,
        .colorAttachmentCount = 1,
        .pColorAttachments = &color_ref,
        .pDepthStencilAttachment = &depth_ref
    };
    VkSubpassDependency dep = {
        .srcSubpass = VK_SUBPASS_EXTERNAL,
        .dstSubpass = 0,
        .srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT,
        .dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT,
        .dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT
    };
    VkRenderPassCreateInfo rpci = {
        .sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO,
        .attachmentCount = 2,
        .pAttachments = atts,
        .subpassCount = 1,
        .pSubpasses = &subpass,
        .dependencyCount = 1,
        .pDependencies = &dep
    };
    if (vkCreateRenderPass(vk->device, &rpci, NULL, &vk->render_pass) != VK_SUCCESS) return false;

    /* 1. Raster pipeline */
    VkShaderModule rvert = create_shader_mod(vk->device, rmj_spv_get_raster_vert());
    VkShaderModule rfrag = create_shader_mod(vk->device, rmj_spv_get_raster_frag());
    if (!rvert || !rfrag) return false;

    VkPushConstantRange pc_range = {
        .stageFlags = VK_SHADER_STAGE_VERTEX_BIT,
        .offset = 0,
        .size = sizeof(rmj_mat4) + sizeof(rmj_vec4)
    };
    VkPipelineLayoutCreateInfo plci = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
        .pushConstantRangeCount = 1,
        .pPushConstantRanges = &pc_range
    };
    if (vkCreatePipelineLayout(vk->device, &plci, NULL, &vk->raster_layout) != VK_SUCCESS) return false;

    VkVertexInputBindingDescription bind_desc = {
        .binding = 0,
        .stride = sizeof(rmj_vertex),
        .inputRate = VK_VERTEX_INPUT_RATE_VERTEX
    };
    VkVertexInputAttributeDescription attr_descs[4] = {
        {0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(rmj_vertex, pos)},
        {1, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(rmj_vertex, normal)},
        {2, 0, VK_FORMAT_R32G32_SFLOAT,    offsetof(rmj_vertex, uv)},
        {3, 0, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(rmj_vertex, color)}
    };
    VkPipelineVertexInputStateCreateInfo vi = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO,
        .vertexBindingDescriptionCount = 1,
        .pVertexBindingDescriptions = &bind_desc,
        .vertexAttributeDescriptionCount = 4,
        .pVertexAttributeDescriptions = attr_descs
    };
    VkPipelineInputAssemblyStateCreateInfo ia = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO,
        .topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST
    };
    VkPipelineViewportStateCreateInfo vp = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO,
        .viewportCount = 1,
        .scissorCount = 1
    };
    VkPipelineRasterizationStateCreateInfo rs = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO,
        .polygonMode = VK_POLYGON_MODE_FILL,
        .cullMode = VK_CULL_MODE_BACK_BIT,
        .frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE,
        .lineWidth = 1.0f
    };
    VkPipelineMultisampleStateCreateInfo ms = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO,
        .rasterizationSamples = VK_SAMPLE_COUNT_1_BIT
    };
    VkPipelineDepthStencilStateCreateInfo ds = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO,
        .depthTestEnable = VK_TRUE,
        .depthWriteEnable = VK_TRUE,
        .depthCompareOp = VK_COMPARE_OP_LESS
    };
    VkPipelineColorBlendAttachmentState cb_att = {
        .colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                          VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT
    };
    VkPipelineColorBlendStateCreateInfo cb = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO,
        .attachmentCount = 1,
        .pAttachments = &cb_att
    };
    VkDynamicState dyn_states[2] = {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dyn = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO,
        .dynamicStateCount = 2,
        .pDynamicStates = dyn_states
    };
    VkPipelineShaderStageCreateInfo stages[2] = {
        {.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, .stage = VK_SHADER_STAGE_VERTEX_BIT, .module = rvert, .pName = "main"},
        {.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, .stage = VK_SHADER_STAGE_FRAGMENT_BIT, .module = rfrag, .pName = "main"}
    };
    VkGraphicsPipelineCreateInfo gpci = {
        .sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO,
        .stageCount = 2,
        .pStages = stages,
        .pVertexInputState = &vi,
        .pInputAssemblyState = &ia,
        .pViewportState = &vp,
        .pRasterizationState = &rs,
        .pMultisampleState = &ms,
        .pDepthStencilState = &ds,
        .pColorBlendState = &cb,
        .pDynamicState = &dyn,
        .layout = vk->raster_layout,
        .renderPass = vk->render_pass,
        .subpass = 0
    };
    VkResult res = vkCreateGraphicsPipelines(vk->device, VK_NULL_HANDLE, 1, &gpci, NULL, &vk->raster_pipeline);
    vkDestroyShaderModule(vk->device, rvert, NULL);
    vkDestroyShaderModule(vk->device, rfrag, NULL);
    if (res != VK_SUCCESS) {
        RMJ_LOGE("vulkan", "Failed to create raster pipeline (%d)", res);
        return false;
    }

    /* 2. Fullscreen present pipeline (for presenting RT/PT output) */
    VkDescriptorSetLayoutBinding dslb = {
        .binding = 0,
        .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
        .descriptorCount = 1,
        .stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT
    };
    VkDescriptorSetLayoutCreateInfo dslci = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
        .bindingCount = 1,
        .pBindings = &dslb
    };
    if (vkCreateDescriptorSetLayout(vk->device, &dslci, NULL, &vk->fs_desc_layout) != VK_SUCCESS) return false;

    VkPipelineLayoutCreateInfo fsplci = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
        .setLayoutCount = 1,
        .pSetLayouts = &vk->fs_desc_layout
    };
    if (vkCreatePipelineLayout(vk->device, &fsplci, NULL, &vk->fs_layout) != VK_SUCCESS) return false;

    VkShaderModule fvert = create_shader_mod(vk->device, rmj_spv_get_fullscreen_vert());
    VkShaderModule ffrag = create_shader_mod(vk->device, rmj_spv_get_fullscreen_frag());
    if (!fvert || !ffrag) return false;

    VkPipelineVertexInputStateCreateInfo fs_vi = {.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
    VkPipelineRasterizationStateCreateInfo fs_rs = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO,
        .polygonMode = VK_POLYGON_MODE_FILL,
        .cullMode = VK_CULL_MODE_NONE,
        .lineWidth = 1.0f
    };
    VkPipelineDepthStencilStateCreateInfo fs_ds = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO,
        .depthTestEnable = VK_FALSE,
        .depthWriteEnable = VK_FALSE
    };
    VkPipelineShaderStageCreateInfo fs_stages[2] = {
        {.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, .stage = VK_SHADER_STAGE_VERTEX_BIT, .module = fvert, .pName = "main"},
        {.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, .stage = VK_SHADER_STAGE_FRAGMENT_BIT, .module = ffrag, .pName = "main"}
    };
    VkGraphicsPipelineCreateInfo fs_gpci = gpci;
    fs_gpci.pStages = fs_stages;
    fs_gpci.pVertexInputState = &fs_vi;
    fs_gpci.pRasterizationState = &fs_rs;
    fs_gpci.pDepthStencilState = &fs_ds;
    fs_gpci.layout = vk->fs_layout;

    res = vkCreateGraphicsPipelines(vk->device, VK_NULL_HANDLE, 1, &fs_gpci, NULL, &vk->fs_pipeline);
    vkDestroyShaderModule(vk->device, fvert, NULL);
    vkDestroyShaderModule(vk->device, ffrag, NULL);
    if (res != VK_SUCCESS) {
        RMJ_LOGE("vulkan", "Failed to create fullscreen pipeline (%d)", res);
        return false;
    }

    vk->comp_clear_mod = create_shader_mod(vk->device, rmj_spv_get_compute_clear_comp());
    return true;
}

static bool create_targets(rmj_vk_backend* vk) {
    if (!create_image(
            vk, vk->width, vk->height, VK_FORMAT_D32_SFLOAT,
            VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT, VK_IMAGE_ASPECT_DEPTH_BIT,
            &vk->depth_image, &vk->depth_mem, &vk->depth_view)) {
        return false;
    }

    if (vk->headless) {
        if (!create_image(
                vk, vk->width, vk->height, vk->swap_format,
                VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
                VK_IMAGE_ASPECT_COLOR_BIT,
                &vk->offscreen_image, &vk->offscreen_mem, &vk->offscreen_view)) {
            return false;
        }
        VkImageView atts[2] = {vk->offscreen_view, vk->depth_view};
        VkFramebufferCreateInfo fbci = {
            .sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO,
            .renderPass = vk->render_pass,
            .attachmentCount = 2,
            .pAttachments = atts,
            .width = vk->width,
            .height = vk->height,
            .layers = 1
        };
        return vkCreateFramebuffer(vk->device, &fbci, NULL, &vk->offscreen_fb) == VK_SUCCESS;
    }

    VkSurfaceCapabilitiesKHR scaps;
    vkGetPhysicalDeviceSurfaceCapabilitiesKHR(vk->phys_dev, vk->surface, &scaps);
    vk->swap_extent = (scaps.currentExtent.width != UINT32_MAX)
        ? scaps.currentExtent
        : (VkExtent2D){vk->width, vk->height};

    u32 img_count = scaps.minImageCount + 1;
    if (scaps.maxImageCount > 0 && img_count > scaps.maxImageCount) img_count = scaps.maxImageCount;

    VkSwapchainCreateInfoKHR sci = {
        .sType = VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR,
        .surface = vk->surface,
        .minImageCount = img_count,
        .imageFormat = vk->swap_format,
        .imageColorSpace = VK_COLOR_SPACE_SRGB_NONLINEAR_KHR,
        .imageExtent = vk->swap_extent,
        .imageArrayLayers = 1,
        .imageUsage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT,
        .imageSharingMode = VK_SHARING_MODE_EXCLUSIVE,
        .preTransform = scaps.currentTransform,
        .compositeAlpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR,
        .presentMode = VK_PRESENT_MODE_FIFO_KHR,
        .clipped = VK_TRUE
    };
    if (vkCreateSwapchainKHR(vk->device, &sci, NULL, &vk->swapchain) != VK_SUCCESS) return false;

    vkGetSwapchainImagesKHR(vk->device, vk->swapchain, &vk->swap_image_count, NULL);
    vk->swap_images = (VkImage*)calloc(vk->swap_image_count, sizeof(VkImage));
    vk->swap_views = (VkImageView*)calloc(vk->swap_image_count, sizeof(VkImageView));
    vk->framebuffers = (VkFramebuffer*)calloc(vk->swap_image_count, sizeof(VkFramebuffer));
    vkGetSwapchainImagesKHR(vk->device, vk->swapchain, &vk->swap_image_count, vk->swap_images);

    for (u32 i = 0; i < vk->swap_image_count; ++i) {
        VkImageViewCreateInfo ivci = {
            .sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO,
            .image = vk->swap_images[i],
            .viewType = VK_IMAGE_VIEW_TYPE_2D,
            .format = vk->swap_format,
            .subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1}
        };
        if (vkCreateImageView(vk->device, &ivci, NULL, &vk->swap_views[i]) != VK_SUCCESS) return false;

        VkImageView atts[2] = {vk->swap_views[i], vk->depth_view};
        VkFramebufferCreateInfo fbci = {
            .sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO,
            .renderPass = vk->render_pass,
            .attachmentCount = 2,
            .pAttachments = atts,
            .width = vk->swap_extent.width,
            .height = vk->swap_extent.height,
            .layers = 1
        };
        if (vkCreateFramebuffer(vk->device, &fbci, NULL, &vk->framebuffers[i]) != VK_SUCCESS) return false;
    }
    return true;
}

static void destroy_targets(rmj_vk_backend* vk) {
    if (vk->depth_view) vkDestroyImageView(vk->device, vk->depth_view, NULL);
    if (vk->depth_image) vkDestroyImage(vk->device, vk->depth_image, NULL);
    if (vk->depth_mem) vkFreeMemory(vk->device, vk->depth_mem, NULL);
    vk->depth_view = VK_NULL_HANDLE; vk->depth_image = VK_NULL_HANDLE; vk->depth_mem = VK_NULL_HANDLE;

    if (vk->offscreen_fb) vkDestroyFramebuffer(vk->device, vk->offscreen_fb, NULL);
    if (vk->offscreen_view) vkDestroyImageView(vk->device, vk->offscreen_view, NULL);
    if (vk->offscreen_image) vkDestroyImage(vk->device, vk->offscreen_image, NULL);
    if (vk->offscreen_mem) vkFreeMemory(vk->device, vk->offscreen_mem, NULL);
    vk->offscreen_fb = VK_NULL_HANDLE; vk->offscreen_view = VK_NULL_HANDLE;
    vk->offscreen_image = VK_NULL_HANDLE; vk->offscreen_mem = VK_NULL_HANDLE;

    if (vk->framebuffers) {
        for (u32 i = 0; i < vk->swap_image_count; ++i) {
            if (vk->framebuffers[i]) vkDestroyFramebuffer(vk->device, vk->framebuffers[i], NULL);
            if (vk->swap_views[i]) vkDestroyImageView(vk->device, vk->swap_views[i], NULL);
        }
        free(vk->framebuffers);
        free(vk->swap_views);
        free(vk->swap_images);
        vk->framebuffers = NULL; vk->swap_views = NULL; vk->swap_images = NULL;
    }
    if (vk->swapchain) {
        vkDestroySwapchainKHR(vk->device, vk->swapchain, NULL);
        vk->swapchain = VK_NULL_HANDLE;
    }
}

static bool init_pt_upload_resources(rmj_vk_backend* vk) {
    if (!create_image(
            vk, vk->width, vk->height, VK_FORMAT_R8G8B8A8_UNORM,
            VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
            VK_IMAGE_ASPECT_COLOR_BIT,
            &vk->pt_image, &vk->pt_image_mem, &vk->pt_image_view)) {
        return false;
    }
    vk->pt_staging_size = (VkDeviceSize)vk->width * vk->height * 4;
    if (!create_buffer(
            vk, vk->pt_staging_size, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
            false, &vk->pt_staging_buf, &vk->pt_staging_mem)) {
        return false;
    }

    vk->readback_size = vk->pt_staging_size;
    if (vk->headless) {
        create_buffer(
            vk, vk->readback_size, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
            false, &vk->readback_buf, &vk->readback_mem);
    }

    VkSamplerCreateInfo sci = {
        .sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO,
        .magFilter = VK_FILTER_LINEAR,
        .minFilter = VK_FILTER_LINEAR,
        .addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE,
        .addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE,
        .addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE
    };
    if (vkCreateSampler(vk->device, &sci, NULL, &vk->fs_sampler) != VK_SUCCESS) return false;

    VkDescriptorPoolSize dps = {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1};
    VkDescriptorPoolCreateInfo dpci = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
        .maxSets = 1,
        .poolSizeCount = 1,
        .pPoolSizes = &dps
    };
    if (vkCreateDescriptorPool(vk->device, &dpci, NULL, &vk->desc_pool) != VK_SUCCESS) return false;

    VkDescriptorSetAllocateInfo dsai = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
        .descriptorPool = vk->desc_pool,
        .descriptorSetCount = 1,
        .pSetLayouts = &vk->fs_desc_layout
    };
    if (vkAllocateDescriptorSets(vk->device, &dsai, &vk->fs_desc_set) != VK_SUCCESS) return false;

    VkDescriptorImageInfo dii = {
        .sampler = vk->fs_sampler,
        .imageView = vk->pt_image_view,
        .imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL
    };
    VkWriteDescriptorSet wds = {
        .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
        .dstSet = vk->fs_desc_set,
        .dstBinding = 0,
        .descriptorCount = 1,
        .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
        .pImageInfo = &dii
    };
    vkUpdateDescriptorSets(vk->device, 1, &wds, 0, NULL);
    return true;
}

rmj_vk_backend* rmj_vk_backend_create(const rmj_rhi_desc* desc, rmj_gpu_caps* out_caps) {
    if (!desc) return NULL;
    rmj_vk_backend* vk = (rmj_vk_backend*)calloc(1, sizeof(rmj_vk_backend));
    if (!vk) return NULL;

    vk->window = desc->window;
    vk->width = desc->width ? desc->width : 1280;
    vk->height = desc->height ? desc->height : 720;
    vk->headless = !desc->window || rmj_window_is_headless(desc->window);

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
    if (desc->enable_validation) {
        uint32_t avail_layers = 0;
        vkEnumerateInstanceLayerProperties(&avail_layers, NULL);
        VkLayerProperties* lp = avail_layers ? (VkLayerProperties*)calloc(avail_layers, sizeof(VkLayerProperties)) : NULL;
        if (lp) {
            vkEnumerateInstanceLayerProperties(&avail_layers, lp);
            for (u32 i = 0; i < avail_layers; ++i) {
                if (strcmp(lp[i].layerName, layers[0]) == 0) {
                    layer_count = 1;
                    break;
                }
            }
            free(lp);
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

    VkResult res = vkCreateInstance(&ici, NULL, &vk->instance);
    if (res != VK_SUCCESS) {
        RMJ_LOGW("vulkan", "vkCreateInstance failed (%d)", res);
        free(vk);
        return NULL;
    }

    if (!vk->headless) {
        VkXlibSurfaceCreateInfoKHR xsci = {
            .sType = VK_STRUCTURE_TYPE_XLIB_SURFACE_CREATE_INFO_KHR,
            .dpy = (Display*)rmj_window_native_display(vk->window),
            .window = (Window)rmj_window_native_xid(vk->window)
        };
        if (vkCreateXlibSurfaceKHR(vk->instance, &xsci, NULL, &vk->surface) != VK_SUCCESS) {
            RMJ_LOGW("vulkan", "vkCreateXlibSurfaceKHR failed");
            rmj_vk_backend_destroy(vk);
            return NULL;
        }
    }

    uint32_t pd_count = 0;
    vkEnumeratePhysicalDevices(vk->instance, &pd_count, NULL);
    if (pd_count == 0) {
        RMJ_LOGW("vulkan", "No Vulkan physical devices found");
        rmj_vk_backend_destroy(vk);
        return NULL;
    }
    VkPhysicalDevice* pds = (VkPhysicalDevice*)calloc(pd_count, sizeof(VkPhysicalDevice));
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
    free(pds);

    if (best_score < 0) {
        RMJ_LOGW("vulkan", "No suitable Vulkan queue family found");
        rmj_vk_backend_destroy(vk);
        return NULL;
    }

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
        rmj_vk_backend_destroy(vk);
        return NULL;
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

    vk->swap_format = VK_FORMAT_B8G8R8A8_UNORM;
    if (!vk->headless) {
        uint32_t fmt_count = 0;
        vkGetPhysicalDeviceSurfaceFormatsKHR(vk->phys_dev, vk->surface, &fmt_count, NULL);
        if (fmt_count > 0) {
            VkSurfaceFormatKHR* fmts = (VkSurfaceFormatKHR*)calloc(fmt_count, sizeof(VkSurfaceFormatKHR));
            vkGetPhysicalDeviceSurfaceFormatsKHR(vk->phys_dev, vk->surface, &fmt_count, fmts);
            vk->swap_format = fmts[0].format;
            for (u32 i = 0; i < fmt_count; ++i) {
                if (fmts[i].format == VK_FORMAT_B8G8R8A8_UNORM || fmts[i].format == VK_FORMAT_R8G8B8A8_UNORM) {
                    vk->swap_format = fmts[i].format;
                    break;
                }
            }
            free(fmts);
        }
    }

    if (!create_render_pass_and_pipelines(vk) || !create_targets(vk) || !init_pt_upload_resources(vk)) {
        rmj_vk_backend_destroy(vk);
        return NULL;
    }

    VkCommandPoolCreateInfo cpci = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO,
        .flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT,
        .queueFamilyIndex = vk->graphics_family
    };
    vkCreateCommandPool(vk->device, &cpci, NULL, &vk->cmd_pool);

    VkCommandBufferAllocateInfo cbai = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO,
        .commandPool = vk->cmd_pool,
        .level = VK_COMMAND_BUFFER_LEVEL_PRIMARY,
        .commandBufferCount = 1
    };
    vkAllocateCommandBuffers(vk->device, &cbai, &vk->cmd_buf);

    VkSemaphoreCreateInfo sci_s = {.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
    vkCreateSemaphore(vk->device, &sci_s, NULL, &vk->sem_avail);
    vkCreateSemaphore(vk->device, &sci_s, NULL, &vk->sem_render);
    VkFenceCreateInfo fci = {
        .sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO,
        .flags = VK_FENCE_CREATE_SIGNALED_BIT
    };
    vkCreateFence(vk->device, &fci, NULL, &vk->fence_frame);

    /* Allocate dynamic vertex/index buffers (up to 65k verts / 196k indices initially) */
    vk->vbo_size = sizeof(rmj_vertex) * 65536;
    vk->ibo_size = sizeof(u32) * 196608;
    create_buffer(vk, vk->vbo_size, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT,
                  VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                  false, &vk->vbo, &vk->vbo_mem);
    create_buffer(vk, vk->ibo_size, VK_BUFFER_USAGE_INDEX_BUFFER_BIT,
                  VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                  false, &vk->ibo, &vk->ibo_mem);

    if (out_caps) *out_caps = vk->caps;
    RMJ_LOGI("vulkan", "Initialized device '%s' (API %u.%u, sw=%s, hw_rt=%s, ray_query=%s)",
             vk->caps.device_name, vk->caps.api_version_major, vk->caps.api_version_minor,
             vk->caps.is_software_device ? "yes" : "no",
             vk->caps.supports_ray_tracing_pipeline ? "yes" : "no",
             vk->caps.supports_ray_query ? "yes" : "no");
    return vk;
}

void rmj_vk_backend_destroy(rmj_vk_backend* vk) {
    if (!vk) return;
    if (vk->device) vkDeviceWaitIdle(vk->device);

    if (vk->rt_enabled && vk->pfn_DestroyAccelerationStructureKHR) {
        if (vk->tlas) vk->pfn_DestroyAccelerationStructureKHR(vk->device, vk->tlas, NULL);
        if (vk->blas) vk->pfn_DestroyAccelerationStructureKHR(vk->device, vk->blas, NULL);
    }
    if (vk->tlas_buf) vkDestroyBuffer(vk->device, vk->tlas_buf, NULL);
    if (vk->tlas_mem) vkFreeMemory(vk->device, vk->tlas_mem, NULL);
    if (vk->blas_buf) vkDestroyBuffer(vk->device, vk->blas_buf, NULL);
    if (vk->blas_mem) vkFreeMemory(vk->device, vk->blas_mem, NULL);

    if (vk->vbo) vkDestroyBuffer(vk->device, vk->vbo, NULL);
    if (vk->vbo_mem) vkFreeMemory(vk->device, vk->vbo_mem, NULL);
    if (vk->ibo) vkDestroyBuffer(vk->device, vk->ibo, NULL);
    if (vk->ibo_mem) vkFreeMemory(vk->device, vk->ibo_mem, NULL);

    if (vk->readback_buf) vkDestroyBuffer(vk->device, vk->readback_buf, NULL);
    if (vk->readback_mem) vkFreeMemory(vk->device, vk->readback_mem, NULL);
    if (vk->pt_staging_buf) vkDestroyBuffer(vk->device, vk->pt_staging_buf, NULL);
    if (vk->pt_staging_mem) vkFreeMemory(vk->device, vk->pt_staging_mem, NULL);
    if (vk->pt_image_view) vkDestroyImageView(vk->device, vk->pt_image_view, NULL);
    if (vk->pt_image) vkDestroyImage(vk->device, vk->pt_image, NULL);
    if (vk->pt_image_mem) vkFreeMemory(vk->device, vk->pt_image_mem, NULL);
    if (vk->fs_sampler) vkDestroySampler(vk->device, vk->fs_sampler, NULL);
    if (vk->desc_pool) vkDestroyDescriptorPool(vk->device, vk->desc_pool, NULL);

    if (vk->fence_frame) vkDestroyFence(vk->device, vk->fence_frame, NULL);
    if (vk->sem_avail) vkDestroySemaphore(vk->device, vk->sem_avail, NULL);
    if (vk->sem_render) vkDestroySemaphore(vk->device, vk->sem_render, NULL);
    if (vk->cmd_pool) vkDestroyCommandPool(vk->device, vk->cmd_pool, NULL);

    if (vk->comp_clear_mod) vkDestroyShaderModule(vk->device, vk->comp_clear_mod, NULL);
    if (vk->fs_pipeline) vkDestroyPipeline(vk->device, vk->fs_pipeline, NULL);
    if (vk->fs_layout) vkDestroyPipelineLayout(vk->device, vk->fs_layout, NULL);
    if (vk->fs_desc_layout) vkDestroyDescriptorSetLayout(vk->device, vk->fs_desc_layout, NULL);
    if (vk->raster_pipeline) vkDestroyPipeline(vk->device, vk->raster_pipeline, NULL);
    if (vk->raster_layout) vkDestroyPipelineLayout(vk->device, vk->raster_layout, NULL);

    destroy_targets(vk);
    if (vk->render_pass) vkDestroyRenderPass(vk->device, vk->render_pass, NULL);
    if (vk->device) vkDestroyDevice(vk->device, NULL);
    if (vk->surface) vkDestroySurfaceKHR(vk->instance, vk->surface, NULL);
    if (vk->instance) vkDestroyInstance(vk->instance, NULL);
    free(vk);
}

bool rmj_vk_backend_resize(rmj_vk_backend* vk, u32 width, u32 height) {
    if (!vk || width == 0 || height == 0) return false;
    vkDeviceWaitIdle(vk->device);
    vk->width = width;
    vk->height = height;
    destroy_targets(vk);
    if (!create_targets(vk)) return false;

    if (vk->readback_buf) { vkDestroyBuffer(vk->device, vk->readback_buf, NULL); vk->readback_buf = VK_NULL_HANDLE; }
    if (vk->readback_mem) { vkFreeMemory(vk->device, vk->readback_mem, NULL); vk->readback_mem = VK_NULL_HANDLE; }
    if (vk->pt_staging_buf) { vkDestroyBuffer(vk->device, vk->pt_staging_buf, NULL); vk->pt_staging_buf = VK_NULL_HANDLE; }
    if (vk->pt_staging_mem) { vkFreeMemory(vk->device, vk->pt_staging_mem, NULL); vk->pt_staging_mem = VK_NULL_HANDLE; }
    if (vk->pt_image_view) { vkDestroyImageView(vk->device, vk->pt_image_view, NULL); vk->pt_image_view = VK_NULL_HANDLE; }
    if (vk->pt_image) { vkDestroyImage(vk->device, vk->pt_image, NULL); vk->pt_image = VK_NULL_HANDLE; }
    if (vk->pt_image_mem) { vkFreeMemory(vk->device, vk->pt_image_mem, NULL); vk->pt_image_mem = VK_NULL_HANDLE; }
    if (vk->fs_sampler) { vkDestroySampler(vk->device, vk->fs_sampler, NULL); vk->fs_sampler = VK_NULL_HANDLE; }
    if (vk->desc_pool) { vkDestroyDescriptorPool(vk->device, vk->desc_pool, NULL); vk->desc_pool = VK_NULL_HANDLE; }

    return init_pt_upload_resources(vk);
}

static void build_vulkan_as(rmj_vk_backend* vk, const rmj_render_scene* scene) {
    if (!vk->rt_enabled || !vk->pfn_CreateAccelerationStructureKHR ||
        !vk->pfn_GetBufferDeviceAddress || !vk->pfn_GetAccelerationStructureBuildSizesKHR ||
        !vk->pfn_CmdBuildAccelerationStructuresKHR || !vk->pfn_GetAccelerationStructureDeviceAddressKHR) {
        return;
    }
    if (!scene || scene->mesh_count == 0 || scene->instance_count == 0) return;

    /* Use first valid mesh for BLAS and place instances in TLAS */
    const rmj_render_mesh* mesh0 = &scene->meshes[0];
    if (mesh0->vertex_count == 0 || mesh0->index_count < 3) return;

    VkBuffer vbuf = VK_NULL_HANDLE, ibuf = VK_NULL_HANDLE;
    VkDeviceMemory vmem = VK_NULL_HANDLE, imem = VK_NULL_HANDLE;
    VkDeviceSize vsz = sizeof(rmj_vertex) * mesh0->vertex_count;
    VkDeviceSize isz = sizeof(u32) * mesh0->index_count;
    VkBufferUsageFlags as_in_usage =
        VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT |
        VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR;
    VkMemoryPropertyFlags host_vis =
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;

    if (!create_buffer(vk, vsz, as_in_usage, host_vis, true, &vbuf, &vmem) ||
        !create_buffer(vk, isz, as_in_usage, host_vis, true, &ibuf, &imem)) {
        if (vbuf) vkDestroyBuffer(vk->device, vbuf, NULL);
        if (vmem) vkFreeMemory(vk->device, vmem, NULL);
        return;
    }

    void* ptr = NULL;
    if (vkMapMemory(vk->device, vmem, 0, vsz, 0, &ptr) == VK_SUCCESS) {
        memcpy(ptr, mesh0->vertices, (size_t)vsz);
        vkUnmapMemory(vk->device, vmem);
    }
    if (vkMapMemory(vk->device, imem, 0, isz, 0, &ptr) == VK_SUCCESS) {
        memcpy(ptr, mesh0->indices, (size_t)isz);
        vkUnmapMemory(vk->device, imem);
    }

    VkBufferDeviceAddressInfo vai = {.sType = VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO, .buffer = vbuf};
    VkBufferDeviceAddressInfo iai = {.sType = VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO, .buffer = ibuf};
    VkDeviceAddress vaddr = vk->pfn_GetBufferDeviceAddress(vk->device, &vai);
    VkDeviceAddress iaddr = vk->pfn_GetBufferDeviceAddress(vk->device, &iai);

    u32 tri_count = mesh0->index_count / 3;
    VkAccelerationStructureGeometryKHR blas_geom = {
        .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR,
        .geometryType = VK_GEOMETRY_TYPE_TRIANGLES_KHR,
        .flags = VK_GEOMETRY_OPAQUE_BIT_KHR,
        .geometry.triangles = {
            .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_TRIANGLES_DATA_KHR,
            .vertexFormat = VK_FORMAT_R32G32B32_SFLOAT,
            .vertexData.deviceAddress = vaddr,
            .vertexStride = sizeof(rmj_vertex),
            .maxVertex = mesh0->vertex_count - 1,
            .indexType = VK_INDEX_TYPE_UINT32,
            .indexData.deviceAddress = iaddr
        }
    };
    VkAccelerationStructureBuildGeometryInfoKHR blas_info = {
        .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR,
        .type = VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR,
        .flags = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR,
        .mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR,
        .geometryCount = 1,
        .pGeometries = &blas_geom
    };
    VkAccelerationStructureBuildSizesInfoKHR blas_sizes = {
        .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR
    };
    vk->pfn_GetAccelerationStructureBuildSizesKHR(
        vk->device, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR,
        &blas_info, &tri_count, &blas_sizes);

    if (vk->blas) vk->pfn_DestroyAccelerationStructureKHR(vk->device, vk->blas, NULL);
    if (vk->blas_buf) vkDestroyBuffer(vk->device, vk->blas_buf, NULL);
    if (vk->blas_mem) vkFreeMemory(vk->device, vk->blas_mem, NULL);
    vk->blas = VK_NULL_HANDLE; vk->blas_buf = VK_NULL_HANDLE; vk->blas_mem = VK_NULL_HANDLE;

    create_buffer(vk, blas_sizes.accelerationStructureSize,
                  VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
                  VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, true, &vk->blas_buf, &vk->blas_mem);

    VkAccelerationStructureCreateInfoKHR asci = {
        .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_CREATE_INFO_KHR,
        .buffer = vk->blas_buf,
        .size = blas_sizes.accelerationStructureSize,
        .type = VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR
    };
    vk->pfn_CreateAccelerationStructureKHR(vk->device, &asci, NULL, &vk->blas);

    VkBuffer scratch = VK_NULL_HANDLE;
    VkDeviceMemory scratch_mem = VK_NULL_HANDLE;
    create_buffer(vk, RMJ_MAX(blas_sizes.buildScratchSize, 4096U),
                  VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
                  VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, true, &scratch, &scratch_mem);
    VkBufferDeviceAddressInfo sai = {.sType = VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO, .buffer = scratch};
    VkDeviceAddress scratch_addr = vk->pfn_GetBufferDeviceAddress(vk->device, &sai);

    blas_info.dstAccelerationStructure = vk->blas;
    blas_info.scratchData.deviceAddress = scratch_addr;

    VkAccelerationStructureBuildRangeInfoKHR blas_range = {.primitiveCount = tri_count};
    const VkAccelerationStructureBuildRangeInfoKHR* blas_ranges[1] = {&blas_range};

    vkResetCommandBuffer(vk->cmd_buf, 0);
    VkCommandBufferBeginInfo cbbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    vkBeginCommandBuffer(vk->cmd_buf, &cbbi);
    vk->pfn_CmdBuildAccelerationStructuresKHR(vk->cmd_buf, 1, &blas_info, blas_ranges);
    vkEndCommandBuffer(vk->cmd_buf);

    VkSubmitInfo bsi = {
        .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
        .commandBufferCount = 1,
        .pCommandBuffers = &vk->cmd_buf
    };
    vkQueueSubmit(vk->graphics_queue, 1, &bsi, VK_NULL_HANDLE);
    vkQueueWaitIdle(vk->graphics_queue);

    /* Build TLAS referencing the BLAS */
    VkAccelerationStructureDeviceAddressInfoKHR as_dai = {
        .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_DEVICE_ADDRESS_INFO_KHR,
        .accelerationStructure = vk->blas
    };
    VkDeviceAddress blas_addr = vk->pfn_GetAccelerationStructureDeviceAddressKHR(vk->device, &as_dai);

    VkAccelerationStructureInstanceKHR tlas_inst;
    memset(&tlas_inst, 0, sizeof(tlas_inst));
    tlas_inst.transform.matrix[0][0] = 1.0f;
    tlas_inst.transform.matrix[1][1] = 1.0f;
    tlas_inst.transform.matrix[2][2] = 1.0f;
    tlas_inst.mask = 0xFF;
    tlas_inst.flags = VK_GEOMETRY_INSTANCE_TRIANGLE_FACING_CULL_DISABLE_BIT_KHR;
    tlas_inst.accelerationStructureReference = blas_addr;

    VkBuffer inst_buf = VK_NULL_HANDLE;
    VkDeviceMemory inst_mem = VK_NULL_HANDLE;
    create_buffer(vk, sizeof(tlas_inst), as_in_usage, host_vis, true, &inst_buf, &inst_mem);
    if (vkMapMemory(vk->device, inst_mem, 0, sizeof(tlas_inst), 0, &ptr) == VK_SUCCESS) {
        memcpy(ptr, &tlas_inst, sizeof(tlas_inst));
        vkUnmapMemory(vk->device, inst_mem);
    }
    VkBufferDeviceAddressInfo inst_ai = {.sType = VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO, .buffer = inst_buf};
    VkDeviceAddress inst_addr = vk->pfn_GetBufferDeviceAddress(vk->device, &inst_ai);

    u32 one_inst = 1;
    VkAccelerationStructureGeometryKHR tlas_geom = {
        .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR,
        .geometryType = VK_GEOMETRY_TYPE_INSTANCES_KHR,
        .geometry.instances = {
            .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_INSTANCES_DATA_KHR,
            .data.deviceAddress = inst_addr
        }
    };
    VkAccelerationStructureBuildGeometryInfoKHR tlas_info = {
        .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR,
        .type = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR,
        .flags = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR,
        .mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR,
        .geometryCount = 1,
        .pGeometries = &tlas_geom
    };
    VkAccelerationStructureBuildSizesInfoKHR tlas_sizes = {
        .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR
    };
    vk->pfn_GetAccelerationStructureBuildSizesKHR(
        vk->device, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR,
        &tlas_info, &one_inst, &tlas_sizes);

    if (vk->tlas) vk->pfn_DestroyAccelerationStructureKHR(vk->device, vk->tlas, NULL);
    if (vk->tlas_buf) vkDestroyBuffer(vk->device, vk->tlas_buf, NULL);
    if (vk->tlas_mem) vkFreeMemory(vk->device, vk->tlas_mem, NULL);
    vk->tlas = VK_NULL_HANDLE; vk->tlas_buf = VK_NULL_HANDLE; vk->tlas_mem = VK_NULL_HANDLE;

    create_buffer(vk, tlas_sizes.accelerationStructureSize,
                  VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
                  VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, true, &vk->tlas_buf, &vk->tlas_mem);
    VkAccelerationStructureCreateInfoKHR tlas_ci = {
        .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_CREATE_INFO_KHR,
        .buffer = vk->tlas_buf,
        .size = tlas_sizes.accelerationStructureSize,
        .type = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR
    };
    vk->pfn_CreateAccelerationStructureKHR(vk->device, &tlas_ci, NULL, &vk->tlas);

    VkBuffer tscratch = VK_NULL_HANDLE;
    VkDeviceMemory tscratch_mem = VK_NULL_HANDLE;
    create_buffer(vk, RMJ_MAX(tlas_sizes.buildScratchSize, 4096U),
                  VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
                  VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, true, &tscratch, &tscratch_mem);
    VkBufferDeviceAddressInfo tsai = {.sType = VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO, .buffer = tscratch};
    tlas_info.dstAccelerationStructure = vk->tlas;
    tlas_info.scratchData.deviceAddress = vk->pfn_GetBufferDeviceAddress(vk->device, &tsai);

    VkAccelerationStructureBuildRangeInfoKHR tlas_range = {.primitiveCount = 1};
    const VkAccelerationStructureBuildRangeInfoKHR* tlas_ranges[1] = {&tlas_range};

    vkResetCommandBuffer(vk->cmd_buf, 0);
    vkBeginCommandBuffer(vk->cmd_buf, &cbbi);
    vk->pfn_CmdBuildAccelerationStructuresKHR(vk->cmd_buf, 1, &tlas_info, tlas_ranges);
    vkEndCommandBuffer(vk->cmd_buf);
    vkQueueSubmit(vk->graphics_queue, 1, &bsi, VK_NULL_HANDLE);
    vkQueueWaitIdle(vk->graphics_queue);

    vkDestroyBuffer(vk->device, tscratch, NULL); vkFreeMemory(vk->device, tscratch_mem, NULL);
    vkDestroyBuffer(vk->device, inst_buf, NULL); vkFreeMemory(vk->device, inst_mem, NULL);
    vkDestroyBuffer(vk->device, scratch, NULL); vkFreeMemory(vk->device, scratch_mem, NULL);
    vkDestroyBuffer(vk->device, ibuf, NULL); vkFreeMemory(vk->device, imem, NULL);
    vkDestroyBuffer(vk->device, vbuf, NULL); vkFreeMemory(vk->device, vmem, NULL);

    vk->as_built = true;
    RMJ_LOGI("vulkan", "Built hardware BLAS (%u tris) + TLAS on GPU", tri_count);
}

bool rmj_vk_backend_render(
    rmj_vk_backend* vk,
    const rmj_render_scene* scene,
    rmj_render_mode mode,
    const u8* pt_rgba8_if_fallback
) {
    if (!vk || !scene) return false;

    vkWaitForFences(vk->device, 1, &vk->fence_frame, VK_TRUE, UINT64_MAX);
    if (vk->rt_enabled && mode != RMJ_RENDER_RASTER && !vk->as_built) {
        build_vulkan_as(vk, scene);
    }
    vkResetFences(vk->device, 1, &vk->fence_frame);

    uint32_t img_idx = 0;
    if (!vk->headless) {
        VkResult ar = vkAcquireNextImageKHR(vk->device, vk->swapchain, UINT64_MAX, vk->sem_avail, VK_NULL_HANDLE, &img_idx);
        if (ar == VK_ERROR_OUT_OF_DATE_KHR) {
            rmj_vk_backend_resize(vk, vk->width, vk->height);
            return true;
        }
    }

    vkResetCommandBuffer(vk->cmd_buf, 0);
    VkCommandBufferBeginInfo cbbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    vkBeginCommandBuffer(vk->cmd_buf, &cbbi);

    bool present_pt = (mode != RMJ_RENDER_RASTER) && (pt_rgba8_if_fallback != NULL);
    if (present_pt && vk->pt_staging_mem) {
        void* mapped = NULL;
        VkDeviceSize sz = (VkDeviceSize)vk->width * vk->height * 4;
        if (sz <= vk->pt_staging_size &&
            vkMapMemory(vk->device, vk->pt_staging_mem, 0, sz, 0, &mapped) == VK_SUCCESS) {
            memcpy(mapped, pt_rgba8_if_fallback, (size_t)sz);
            vkUnmapMemory(vk->device, vk->pt_staging_mem);

            VkImageMemoryBarrier to_dst = {
                .sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
                .oldLayout = VK_IMAGE_LAYOUT_UNDEFINED,
                .newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
                .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
                .image = vk->pt_image,
                .subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1},
                .dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT
            };
            vkCmdPipelineBarrier(vk->cmd_buf, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                                 VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, NULL, 0, NULL, 1, &to_dst);

            VkBufferImageCopy region = {
                .imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1},
                .imageExtent = {vk->width, vk->height, 1}
            };
            vkCmdCopyBufferToImage(vk->cmd_buf, vk->pt_staging_buf, vk->pt_image,
                                   VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &region);

            VkImageMemoryBarrier to_read = {
                .sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
                .oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                .newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
                .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
                .image = vk->pt_image,
                .subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1},
                .srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT,
                .dstAccessMask = VK_ACCESS_SHADER_READ_BIT
            };
            vkCmdPipelineBarrier(vk->cmd_buf, VK_PIPELINE_STAGE_TRANSFER_BIT,
                                 VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0, NULL, 0, NULL, 1, &to_read);
        }
    }

    VkClearValue clears[2];
    clears[0].color = (VkClearColorValue){{0.08f, 0.11f, 0.16f, 1.0f}};
    clears[1].depthStencil = (VkClearDepthStencilValue){1.0f, 0};

    VkExtent2D ext = vk->headless ? (VkExtent2D){vk->width, vk->height} : vk->swap_extent;
    VkFramebuffer fb = vk->headless ? vk->offscreen_fb : vk->framebuffers[img_idx];

    VkRenderPassBeginInfo rpbi = {
        .sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO,
        .renderPass = vk->render_pass,
        .framebuffer = fb,
        .renderArea = {{0, 0}, ext},
        .clearValueCount = 2,
        .pClearValues = clears
    };
    vkCmdBeginRenderPass(vk->cmd_buf, &rpbi, VK_SUBPASS_CONTENTS_INLINE);

    VkViewport vp = {0.0f, 0.0f, (f32)ext.width, (f32)ext.height, 0.0f, 1.0f};
    VkRect2D sc = {{0, 0}, ext};
    vkCmdSetViewport(vk->cmd_buf, 0, 1, &vp);
    vkCmdSetScissor(vk->cmd_buf, 0, 1, &sc);

    if (present_pt) {
        vkCmdBindPipeline(vk->cmd_buf, VK_PIPELINE_BIND_POINT_GRAPHICS, vk->fs_pipeline);
        vkCmdBindDescriptorSets(vk->cmd_buf, VK_PIPELINE_BIND_POINT_GRAPHICS, vk->fs_layout,
                                0, 1, &vk->fs_desc_set, 0, NULL);
        vkCmdDraw(vk->cmd_buf, 3, 1, 0, 0);
    } else if (scene->mesh_count > 0 && scene->instance_count > 0 && vk->vbo_mem && vk->ibo_mem) {
        /* Upload meshes into staging VBO/IBO and draw instances */
        rmj_vertex* v_ptr = NULL;
        u32* i_ptr = NULL;
        if (vkMapMemory(vk->device, vk->vbo_mem, 0, vk->vbo_size, 0, (void**)&v_ptr) == VK_SUCCESS &&
            vkMapMemory(vk->device, vk->ibo_mem, 0, vk->ibo_size, 0, (void**)&i_ptr) == VK_SUCCESS) {

            u32 v_off[32];
            u32 i_off[32];
            u32 v_cursor = 0, i_cursor = 0;
            u32 mc = RMJ_MIN(scene->mesh_count, 32U);
            for (u32 m = 0; m < mc; ++m) {
                const rmj_render_mesh* mesh = &scene->meshes[m];
                v_off[m] = v_cursor;
                i_off[m] = i_cursor;
                if ((v_cursor + mesh->vertex_count) * sizeof(rmj_vertex) <= vk->vbo_size &&
                    (i_cursor + mesh->index_count) * sizeof(u32) <= vk->ibo_size) {
                    memcpy(v_ptr + v_cursor, mesh->vertices, sizeof(rmj_vertex) * mesh->vertex_count);
                    memcpy(i_ptr + i_cursor, mesh->indices, sizeof(u32) * mesh->index_count);
                    v_cursor += mesh->vertex_count;
                    i_cursor += mesh->index_count;
                }
            }
            vkUnmapMemory(vk->device, vk->vbo_mem);
            vkUnmapMemory(vk->device, vk->ibo_mem);

            vkCmdBindPipeline(vk->cmd_buf, VK_PIPELINE_BIND_POINT_GRAPHICS, vk->raster_pipeline);
            VkDeviceSize zero_off = 0;
            vkCmdBindVertexBuffers(vk->cmd_buf, 0, 1, &vk->vbo, &zero_off);
            vkCmdBindIndexBuffer(vk->cmd_buf, vk->ibo, 0, VK_INDEX_TYPE_UINT32);

            rmj_mat4 vp_mat = rmj_mat4_mul(scene->proj, scene->view);
            /* Flip Y for Vulkan clip space */
            vp_mat.m[1] = -vp_mat.m[1];
            vp_mat.m[5] = -vp_mat.m[5];
            vp_mat.m[9] = -vp_mat.m[9];
            vp_mat.m[13] = -vp_mat.m[13];

            for (u32 inst = 0; inst < scene->instance_count; ++inst) {
                u32 mid = scene->instances[inst].mesh_id;
                if (mid >= mc) continue;
                const rmj_render_mesh* mesh = &scene->meshes[mid];
                if (mesh->index_count == 0) continue;

                struct {
                    rmj_mat4 mvp;
                    rmj_vec4 tint;
                } pc;
                pc.mvp = rmj_mat4_mul(vp_mat, scene->instances[inst].transform);
                pc.tint = scene->instances[inst].tint;
                u32 mat_id = scene->instances[inst].material_id;
                if (scene->materials && mat_id < scene->material_count) {
                    const rmj_material* m = &scene->materials[mat_id];
                    rmj_vec3 base_c = (rmj_v3_len_sq(m->emission) > 0.1f) ? rmj_v3(1.0f, 0.95f, 0.78f) : m->albedo;
                    pc.tint.x *= base_c.x;
                    pc.tint.y *= base_c.y;
                    pc.tint.z *= base_c.z;
                }
                vkCmdPushConstants(vk->cmd_buf, vk->raster_layout, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(pc), &pc);
                vkCmdDrawIndexed(vk->cmd_buf, mesh->index_count, 1, i_off[mid], (int32_t)v_off[mid], 0);
            }
        }
    }

    vkCmdEndRenderPass(vk->cmd_buf);
    vkEndCommandBuffer(vk->cmd_buf);

    VkPipelineStageFlags wait_stage = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    VkSubmitInfo si = {
        .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
        .waitSemaphoreCount = vk->headless ? 0 : 1,
        .pWaitSemaphores = vk->headless ? NULL : &vk->sem_avail,
        .pWaitDstStageMask = vk->headless ? NULL : &wait_stage,
        .commandBufferCount = 1,
        .pCommandBuffers = &vk->cmd_buf,
        .signalSemaphoreCount = vk->headless ? 0 : 1,
        .pSignalSemaphores = vk->headless ? NULL : &vk->sem_render
    };
    if (vkQueueSubmit(vk->graphics_queue, 1, &si, vk->fence_frame) != VK_SUCCESS) {
        return false;
    }

    if (!vk->headless) {
        VkPresentInfoKHR pi = {
            .sType = VK_STRUCTURE_TYPE_PRESENT_INFO_KHR,
            .waitSemaphoreCount = 1,
            .pWaitSemaphores = &vk->sem_render,
            .swapchainCount = 1,
            .pSwapchains = &vk->swapchain,
            .pImageIndices = &img_idx
        };
        vkQueuePresentKHR(vk->graphics_queue, &pi);
    }

    return true;
}

bool rmj_vk_backend_readback_rgba8(rmj_vk_backend* vk, u8* out_rgba8, u32 width, u32 height) {
    if (!vk || !vk->headless || !vk->offscreen_image || !vk->readback_buf || !out_rgba8) return false;
    if (width != vk->width || height != vk->height) return false;

    vkWaitForFences(vk->device, 1, &vk->fence_frame, VK_TRUE, UINT64_MAX);

    vkResetCommandBuffer(vk->cmd_buf, 0);
    VkCommandBufferBeginInfo cbbi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT
    };
    vkBeginCommandBuffer(vk->cmd_buf, &cbbi);

    VkImageMemoryBarrier to_src = {
        .sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
        .oldLayout = VK_IMAGE_LAYOUT_GENERAL,
        .newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
        .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .image = vk->offscreen_image,
        .subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1},
        .srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,
        .dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT
    };
    vkCmdPipelineBarrier(vk->cmd_buf, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
                         VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, NULL, 0, NULL, 1, &to_src);

    VkBufferImageCopy reg = {
        .imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1},
        .imageExtent = {vk->width, vk->height, 1}
    };
    vkCmdCopyImageToBuffer(vk->cmd_buf, vk->offscreen_image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                           vk->readback_buf, 1, &reg);

    VkImageMemoryBarrier back_gen = {
        .sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
        .oldLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
        .newLayout = VK_IMAGE_LAYOUT_GENERAL,
        .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .image = vk->offscreen_image,
        .subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1},
        .srcAccessMask = VK_ACCESS_TRANSFER_READ_BIT,
        .dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT
    };
    vkCmdPipelineBarrier(vk->cmd_buf, VK_PIPELINE_STAGE_TRANSFER_BIT,
                         VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, 0, 0, NULL, 0, NULL, 1, &back_gen);

    vkEndCommandBuffer(vk->cmd_buf);

    VkSubmitInfo si = {
        .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
        .commandBufferCount = 1,
        .pCommandBuffers = &vk->cmd_buf
    };
    if (vkQueueSubmit(vk->graphics_queue, 1, &si, VK_NULL_HANDLE) != VK_SUCCESS) return false;
    vkQueueWaitIdle(vk->graphics_queue);

    void* mapped = NULL;
    VkDeviceSize sz = (VkDeviceSize)vk->width * vk->height * 4;
    if (vkMapMemory(vk->device, vk->readback_mem, 0, sz, 0, &mapped) != VK_SUCCESS) return false;

    const u8* src = (const u8*)mapped;
    if (vk->swap_format == VK_FORMAT_B8G8R8A8_UNORM || vk->swap_format == VK_FORMAT_B8G8R8A8_SRGB) {
        size_t px_count = (size_t)vk->width * vk->height;
        for (size_t i = 0; i < px_count; ++i) {
            out_rgba8[i * 4 + 0] = src[i * 4 + 2];
            out_rgba8[i * 4 + 1] = src[i * 4 + 1];
            out_rgba8[i * 4 + 2] = src[i * 4 + 0];
            out_rgba8[i * 4 + 3] = 255;
        }
    } else {
        memcpy(out_rgba8, src, (size_t)sz);
    }
    vkUnmapMemory(vk->device, vk->readback_mem);
    return true;
}
