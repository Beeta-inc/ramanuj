#include "vk_internal.h"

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

static VkPipeline build_raster_pipeline(rmj_vk_backend* vk, VkShaderModule rvert, VkShaderModule rfrag) {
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
    VkPipeline pipe = VK_NULL_HANDLE;
    VkResult res = vkCreateGraphicsPipelines(vk->device, VK_NULL_HANDLE, 1, &gpci, NULL, &pipe);
    if (res != VK_SUCCESS) {
        RMJ_LOGE("vulkan", "Failed to create raster pipeline (%d)", res);
        return VK_NULL_HANDLE;
    }
    return pipe;
}

bool rmj_vk_pipelines_create(rmj_vk_backend* vk) {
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
    if (!rvert || !rfrag) {
        if (rvert) vkDestroyShaderModule(vk->device, rvert, NULL);
        if (rfrag) vkDestroyShaderModule(vk->device, rfrag, NULL);
        return false;
    }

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
    if (vkCreatePipelineLayout(vk->device, &plci, NULL, &vk->raster_layout) != VK_SUCCESS) {
        vkDestroyShaderModule(vk->device, rvert, NULL);
        vkDestroyShaderModule(vk->device, rfrag, NULL);
        return false;
    }

    vk->raster_pipeline = build_raster_pipeline(vk, rvert, rfrag);
    vkDestroyShaderModule(vk->device, rvert, NULL);
    vkDestroyShaderModule(vk->device, rfrag, NULL);
    if (!vk->raster_pipeline) return false;

    /* 2. Fullscreen present pipeline */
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
    if (!fvert || !ffrag) {
        if (fvert) vkDestroyShaderModule(vk->device, fvert, NULL);
        if (ffrag) vkDestroyShaderModule(vk->device, ffrag, NULL);
        return false;
    }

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
    VkPipelineColorBlendAttachmentState cb_att = {
        .colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                          VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT
    };
    VkPipelineColorBlendStateCreateInfo cb = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO,
        .attachmentCount = 1,
        .pAttachments = &cb_att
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
    VkPipelineMultisampleStateCreateInfo ms = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO,
        .rasterizationSamples = VK_SAMPLE_COUNT_1_BIT
    };
    VkDynamicState dyn_states[2] = {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dyn = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO,
        .dynamicStateCount = 2,
        .pDynamicStates = dyn_states
    };
    VkPipelineShaderStageCreateInfo fs_stages[2] = {
        {.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, .stage = VK_SHADER_STAGE_VERTEX_BIT, .module = fvert, .pName = "main"},
        {.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, .stage = VK_SHADER_STAGE_FRAGMENT_BIT, .module = ffrag, .pName = "main"}
    };
    VkGraphicsPipelineCreateInfo fs_gpci = {
        .sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO,
        .stageCount = 2,
        .pStages = fs_stages,
        .pVertexInputState = &fs_vi,
        .pInputAssemblyState = &ia,
        .pViewportState = &vp,
        .pRasterizationState = &fs_rs,
        .pMultisampleState = &ms,
        .pDepthStencilState = &fs_ds,
        .pColorBlendState = &cb,
        .pDynamicState = &dyn,
        .layout = vk->fs_layout,
        .renderPass = vk->render_pass,
        .subpass = 0
    };

    VkResult res = vkCreateGraphicsPipelines(vk->device, VK_NULL_HANDLE, 1, &fs_gpci, NULL, &vk->fs_pipeline);
    vkDestroyShaderModule(vk->device, fvert, NULL);
    vkDestroyShaderModule(vk->device, ffrag, NULL);
    if (res != VK_SUCCESS) {
        RMJ_LOGE("vulkan", "Failed to create fullscreen pipeline (%d)", res);
        return false;
    }

    vk->comp_clear_mod = create_shader_mod(vk->device, rmj_spv_get_compute_clear_comp());
    return true;
}

bool rmj_vk_backend_reload_frag_spv(rmj_vk_backend* vk, const u32* frag_words, size_t frag_bytes) {
    if (!vk || !vk->device || !vk->render_pass || !vk->raster_layout || !frag_words || frag_bytes < 20) {
        return false;
    }
    rmj_spv_blob frag_blob = { .words = frag_words, .byte_size = frag_bytes };
    VkShaderModule rvert = create_shader_mod(vk->device, rmj_spv_get_raster_vert());
    VkShaderModule rfrag = create_shader_mod(vk->device, frag_blob);
    if (!rvert || !rfrag) {
        if (rvert) vkDestroyShaderModule(vk->device, rvert, NULL);
        if (rfrag) vkDestroyShaderModule(vk->device, rfrag, NULL);
        return false;
    }

    vkDeviceWaitIdle(vk->device);
    VkPipeline new_pipe = build_raster_pipeline(vk, rvert, rfrag);
    vkDestroyShaderModule(vk->device, rvert, NULL);
    vkDestroyShaderModule(vk->device, rfrag, NULL);
    if (!new_pipe) return false;

    if (vk->raster_pipeline) {
        vkDestroyPipeline(vk->device, vk->raster_pipeline, NULL);
    }
    vk->raster_pipeline = new_pipe;
    RMJ_LOGI("vulkan", "Hot-reloaded Vulkan raster fragment pipeline (%zu bytes SPIR-V)", frag_bytes);
    return true;
}

void rmj_vk_pipelines_destroy(rmj_vk_backend* vk) {
    if (vk->comp_clear_mod) vkDestroyShaderModule(vk->device, vk->comp_clear_mod, NULL);
    if (vk->fs_pipeline) vkDestroyPipeline(vk->device, vk->fs_pipeline, NULL);
    if (vk->fs_layout) vkDestroyPipelineLayout(vk->device, vk->fs_layout, NULL);
    if (vk->fs_desc_layout) vkDestroyDescriptorSetLayout(vk->device, vk->fs_desc_layout, NULL);
    if (vk->raster_pipeline) vkDestroyPipeline(vk->device, vk->raster_pipeline, NULL);
    if (vk->raster_layout) vkDestroyPipelineLayout(vk->device, vk->raster_layout, NULL);
    if (vk->render_pass) vkDestroyRenderPass(vk->device, vk->render_pass, NULL);
}
