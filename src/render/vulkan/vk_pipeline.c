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

static VkPipeline build_mesh_pipeline(
    rmj_vk_backend* vk,
    VkRenderPass pass,
    VkPipelineLayout layout,
    VkShaderModule vert,
    VkShaderModule frag,
    bool has_color_att,
    VkCullModeFlags cull_mode
) {
    VkVertexInputBindingDescription bind_desc = {
        .binding = 0,
        .stride = sizeof(rmj_vertex),
        .inputRate = VK_VERTEX_INPUT_RATE_VERTEX
    };
    VkVertexInputAttributeDescription attr_descs[6] = {
        {0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(rmj_vertex, pos)},
        {1, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(rmj_vertex, normal)},
        {2, 0, VK_FORMAT_R32G32_SFLOAT,    offsetof(rmj_vertex, uv)},
        {3, 0, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(rmj_vertex, color)},
        {4, 0, VK_FORMAT_R8G8B8A8_UINT,    offsetof(rmj_vertex, joints)},
        {5, 0, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(rmj_vertex, weights)}
    };
    VkPipelineVertexInputStateCreateInfo vi = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO,
        .vertexBindingDescriptionCount = 1,
        .pVertexBindingDescriptions = &bind_desc,
        .vertexAttributeDescriptionCount = 6,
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
        .cullMode = cull_mode,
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
        .attachmentCount = has_color_att ? 1U : 0U,
        .pAttachments = has_color_att ? &cb_att : NULL
    };
    VkDynamicState dyn_states[2] = {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dyn = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO,
        .dynamicStateCount = 2,
        .pDynamicStates = dyn_states
    };
    VkPipelineShaderStageCreateInfo stages[2] = {
        {.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, .stage = VK_SHADER_STAGE_VERTEX_BIT, .module = vert, .pName = "main"},
        {.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, .stage = VK_SHADER_STAGE_FRAGMENT_BIT, .module = frag, .pName = "main"}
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
        .layout = layout,
        .renderPass = pass,
        .subpass = 0
    };
    VkPipeline pipe = VK_NULL_HANDLE;
    VkResult res = vkCreateGraphicsPipelines(vk->device, VK_NULL_HANDLE, 1, &gpci, NULL, &pipe);
    if (res != VK_SUCCESS) {
        RMJ_LOGE("vulkan", "Failed to create mesh pipeline (%d)", res);
        return VK_NULL_HANDLE;
    }
    return pipe;
}

static VkPipeline build_fullscreen_pipeline(
    rmj_vk_backend* vk,
    VkPipelineLayout layout,
    VkShaderModule vert,
    VkShaderModule frag
) {
    VkPipelineVertexInputStateCreateInfo fs_vi = {.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
    VkPipelineInputAssemblyStateCreateInfo ia = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO,
        .topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST
    };
    VkPipelineViewportStateCreateInfo vp = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO,
        .viewportCount = 1,
        .scissorCount = 1
    };
    VkPipelineRasterizationStateCreateInfo fs_rs = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO,
        .polygonMode = VK_POLYGON_MODE_FILL,
        .cullMode = VK_CULL_MODE_NONE,
        .lineWidth = 1.0f
    };
    VkPipelineMultisampleStateCreateInfo ms = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO,
        .rasterizationSamples = VK_SAMPLE_COUNT_1_BIT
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
    VkDynamicState dyn_states[2] = {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dyn = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO,
        .dynamicStateCount = 2,
        .pDynamicStates = dyn_states
    };
    VkPipelineShaderStageCreateInfo stages[2] = {
        {.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, .stage = VK_SHADER_STAGE_VERTEX_BIT, .module = vert, .pName = "main"},
        {.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, .stage = VK_SHADER_STAGE_FRAGMENT_BIT, .module = frag, .pName = "main"}
    };
    VkGraphicsPipelineCreateInfo gpci = {
        .sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO,
        .stageCount = 2,
        .pStages = stages,
        .pVertexInputState = &fs_vi,
        .pInputAssemblyState = &ia,
        .pViewportState = &vp,
        .pRasterizationState = &fs_rs,
        .pMultisampleState = &ms,
        .pDepthStencilState = &fs_ds,
        .pColorBlendState = &cb,
        .pDynamicState = &dyn,
        .layout = layout,
        .renderPass = vk->render_pass,
        .subpass = 0
    };
    VkPipeline pipe = VK_NULL_HANDLE;
    if (vkCreateGraphicsPipelines(vk->device, VK_NULL_HANDLE, 1, &gpci, NULL, &pipe) != VK_SUCCESS) {
        return VK_NULL_HANDLE;
    }
    return pipe;
}

static VkRenderPass create_color_depth_pass(
    VkDevice dev,
    VkFormat color_fmt,
    VkImageLayout final_color_layout
) {
    VkAttachmentDescription atts[2] = {
        {
            .format = color_fmt,
            .samples = VK_SAMPLE_COUNT_1_BIT,
            .loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR,
            .storeOp = VK_ATTACHMENT_STORE_OP_STORE,
            .stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE,
            .stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE,
            .initialLayout = VK_IMAGE_LAYOUT_UNDEFINED,
            .finalLayout = final_color_layout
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
    VkSubpassDependency deps[2] = {
        {
            .srcSubpass = VK_SUBPASS_EXTERNAL,
            .dstSubpass = 0,
            .srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT,
            .dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT,
            .dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT
        },
        {
            .srcSubpass = 0,
            .dstSubpass = VK_SUBPASS_EXTERNAL,
            .srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
            .dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT,
            .srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,
            .dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_TRANSFER_READ_BIT
        }
    };
    VkRenderPassCreateInfo rpci = {
        .sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO,
        .attachmentCount = 2,
        .pAttachments = atts,
        .subpassCount = 1,
        .pSubpasses = &subpass,
        .dependencyCount = 2,
        .pDependencies = deps
    };
    VkRenderPass rp = VK_NULL_HANDLE;
    if (vkCreateRenderPass(dev, &rpci, NULL, &rp) != VK_SUCCESS) return VK_NULL_HANDLE;
    return rp;
}

static VkRenderPass create_shadow_depth_pass(VkDevice dev) {
    VkAttachmentDescription att = {
        .format = VK_FORMAT_D32_SFLOAT,
        .samples = VK_SAMPLE_COUNT_1_BIT,
        .loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR,
        .storeOp = VK_ATTACHMENT_STORE_OP_STORE,
        .stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE,
        .stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE,
        .initialLayout = VK_IMAGE_LAYOUT_UNDEFINED,
        .finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL
    };
    VkAttachmentReference depth_ref = {0, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
    VkSubpassDescription subpass = {
        .pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS,
        .pDepthStencilAttachment = &depth_ref
    };
    VkSubpassDependency deps[2] = {
        {
            .srcSubpass = VK_SUBPASS_EXTERNAL,
            .dstSubpass = 0,
            .srcStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
            .dstStageMask = VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT,
            .srcAccessMask = VK_ACCESS_SHADER_READ_BIT,
            .dstAccessMask = VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT
        },
        {
            .srcSubpass = 0,
            .dstSubpass = VK_SUBPASS_EXTERNAL,
            .srcStageMask = VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT,
            .dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
            .srcAccessMask = VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
            .dstAccessMask = VK_ACCESS_SHADER_READ_BIT
        }
    };
    VkRenderPassCreateInfo rpci = {
        .sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO,
        .attachmentCount = 1,
        .pAttachments = &att,
        .subpassCount = 1,
        .pSubpasses = &subpass,
        .dependencyCount = 2,
        .pDependencies = deps
    };
    VkRenderPass rp = VK_NULL_HANDLE;
    if (vkCreateRenderPass(dev, &rpci, NULL, &rp) != VK_SUCCESS) return VK_NULL_HANDLE;
    return rp;
}

bool rmj_vk_pipelines_create(rmj_vk_backend* vk) {
    vk->render_pass = create_color_depth_pass(
        vk->device, vk->swap_format,
        vk->headless ? VK_IMAGE_LAYOUT_GENERAL : VK_IMAGE_LAYOUT_PRESENT_SRC_KHR
    );
    vk->hdr_render_pass = create_color_depth_pass(
        vk->device, VK_FORMAT_R16G16B16A16_SFLOAT, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL
    );
    vk->shadow_render_pass = create_shadow_depth_pass(vk->device);
    if (!vk->render_pass || !vk->hdr_render_pass || !vk->shadow_render_pass) return false;

    /* 1. Legacy/hot-reload raster layout + pipelines */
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

    VkShaderModule rvert = create_shader_mod(vk->device, rmj_spv_get_raster_vert());
    VkShaderModule rfrag = create_shader_mod(vk->device, rmj_spv_get_raster_frag());
    if (!rvert || !rfrag) {
        if (rvert) vkDestroyShaderModule(vk->device, rvert, NULL);
        if (rfrag) vkDestroyShaderModule(vk->device, rfrag, NULL);
        return false;
    }
    vk->raster_pipeline = build_mesh_pipeline(vk, vk->render_pass, vk->raster_layout, rvert, rfrag, true, VK_CULL_MODE_BACK_BIT);
    vk->hdr_legacy_pipeline = build_mesh_pipeline(vk, vk->hdr_render_pass, vk->raster_layout, rvert, rfrag, true, VK_CULL_MODE_BACK_BIT);
    vkDestroyShaderModule(vk->device, rvert, NULL);
    vkDestroyShaderModule(vk->device, rfrag, NULL);
    if (!vk->raster_pipeline || !vk->hdr_legacy_pipeline) return false;

    /* 2. Clustered Forward Multi-Texture PBR & Shadow Descriptor/Pipeline Layouts */
    VkDescriptorSetLayoutBinding pbr_bindings[9] = {
        {0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER,         1, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, NULL},
        {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,         1, VK_SHADER_STAGE_FRAGMENT_BIT, NULL},
        {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, NULL},
        {3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, NULL},
        {4, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, NULL},
        {5, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, NULL},
        {6, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, NULL},
        {7, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, NULL},
        {8, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, NULL}
    };
    VkDescriptorSetLayoutCreateInfo pbr_dlci = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
        .bindingCount = 9,
        .pBindings = pbr_bindings
    };
    if (vkCreateDescriptorSetLayout(vk->device, &pbr_dlci, NULL, &vk->pbr_desc_layout) != VK_SUCCESS) return false;

    VkPushConstantRange pbr_pc = {
        .stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
        .offset = 0,
        .size = sizeof(rmj_vk_pbr_pc)
    };
    VkPipelineLayoutCreateInfo pbr_plci = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
        .setLayoutCount = 1,
        .pSetLayouts = &vk->pbr_desc_layout,
        .pushConstantRangeCount = 1,
        .pPushConstantRanges = &pbr_pc
    };
    if (vkCreatePipelineLayout(vk->device, &pbr_plci, NULL, &vk->pbr_layout) != VK_SUCCESS) return false;

    /* CSM & Point-Light Shadow Depth Pipeline (uses pbr_layout for GPU skinning bone palette) */
    VkShaderModule svert = create_shader_mod(vk->device, rmj_spv_get_shadow_vert());
    VkShaderModule sfrag = create_shader_mod(vk->device, rmj_spv_get_shadow_frag());
    if (!svert || !sfrag) {
        if (svert) vkDestroyShaderModule(vk->device, svert, NULL);
        if (sfrag) vkDestroyShaderModule(vk->device, sfrag, NULL);
        return false;
    }
    vk->shadow_pipeline = build_mesh_pipeline(vk, vk->shadow_render_pass, vk->pbr_layout, svert, sfrag, false, VK_CULL_MODE_NONE);
    vkDestroyShaderModule(vk->device, svert, NULL);
    vkDestroyShaderModule(vk->device, sfrag, NULL);
    if (!vk->shadow_pipeline) return false;

    /* 3. Clustered Forward Multi-Texture PBR Pipeline */
    VkShaderModule pvert = create_shader_mod(vk->device, rmj_spv_get_hdr_pbr_vert());
    VkShaderModule pfrag = create_shader_mod(vk->device, rmj_spv_get_hdr_pbr_frag());
    if (!pvert || !pfrag) {
        if (pvert) vkDestroyShaderModule(vk->device, pvert, NULL);
        if (pfrag) vkDestroyShaderModule(vk->device, pfrag, NULL);
        return false;
    }
    vk->pbr_pipeline = build_mesh_pipeline(vk, vk->hdr_render_pass, vk->pbr_layout, pvert, pfrag, true, VK_CULL_MODE_BACK_BIT);
    vkDestroyShaderModule(vk->device, pvert, NULL);
    vkDestroyShaderModule(vk->device, pfrag, NULL);
    if (!vk->pbr_pipeline) return false;

    /* 4. Fullscreen present + HDR ACES Tonemap pipelines */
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

    VkPushConstantRange tm_pc = {
        .stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT,
        .offset = 0,
        .size = sizeof(rmj_vk_tonemap_pc)
    };
    VkPipelineLayoutCreateInfo tmplci = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
        .setLayoutCount = 1,
        .pSetLayouts = &vk->fs_desc_layout,
        .pushConstantRangeCount = 1,
        .pPushConstantRanges = &tm_pc
    };
    if (vkCreatePipelineLayout(vk->device, &tmplci, NULL, &vk->tonemap_layout) != VK_SUCCESS) return false;

    VkShaderModule fvert = create_shader_mod(vk->device, rmj_spv_get_fullscreen_vert());
    VkShaderModule ffrag = create_shader_mod(vk->device, rmj_spv_get_fullscreen_frag());
    VkShaderModule tfrag = create_shader_mod(vk->device, rmj_spv_get_tonemap_frag());
    if (!fvert || !ffrag || !tfrag) {
        if (fvert) vkDestroyShaderModule(vk->device, fvert, NULL);
        if (ffrag) vkDestroyShaderModule(vk->device, ffrag, NULL);
        if (tfrag) vkDestroyShaderModule(vk->device, tfrag, NULL);
        return false;
    }
    vk->fs_pipeline = build_fullscreen_pipeline(vk, vk->fs_layout, fvert, ffrag);
    vk->tonemap_pipeline = build_fullscreen_pipeline(vk, vk->tonemap_layout, fvert, tfrag);
    vkDestroyShaderModule(vk->device, fvert, NULL);
    vkDestroyShaderModule(vk->device, ffrag, NULL);
    vkDestroyShaderModule(vk->device, tfrag, NULL);
    if (!vk->fs_pipeline || !vk->tonemap_pipeline) return false;

    vk->comp_clear_mod = create_shader_mod(vk->device, rmj_spv_get_compute_clear_comp());

    /* 5. GPU Compute Particle Simulation Pipeline (when compute queue supported) */
    if (vk->caps.supports_compute) {
        VkDescriptorSetLayoutBinding pbind = {
            .binding = 0,
            .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
            .descriptorCount = 1,
            .stageFlags = VK_SHADER_STAGE_COMPUTE_BIT
        };
        VkDescriptorSetLayoutCreateInfo pdlci = {
            .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
            .bindingCount = 1,
            .pBindings = &pbind
        };
        if (vkCreateDescriptorSetLayout(vk->device, &pdlci, NULL, &vk->particle_desc_layout) == VK_SUCCESS) {
            VkDescriptorPoolSize pps = {
                .type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
                .descriptorCount = 1
            };
            VkDescriptorPoolCreateInfo ppci = {
                .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
                .maxSets = 1,
                .poolSizeCount = 1,
                .pPoolSizes = &pps
            };
            vkCreateDescriptorPool(vk->device, &ppci, NULL, &vk->particle_desc_pool);
            VkDescriptorSetAllocateInfo pdsai = {
                .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
                .descriptorPool = vk->particle_desc_pool,
                .descriptorSetCount = 1,
                .pSetLayouts = &vk->particle_desc_layout
            };
            if (vk->particle_desc_pool) {
                vkAllocateDescriptorSets(vk->device, &pdsai, &vk->particle_desc_set);
            }
            VkPushConstantRange ppc = {
                .stageFlags = VK_SHADER_STAGE_COMPUTE_BIT,
                .offset = 0,
                .size = sizeof(rmj_gpu_particle_params)
            };
            VkPipelineLayoutCreateInfo pplci = {
                .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
                .setLayoutCount = 1,
                .pSetLayouts = &vk->particle_desc_layout,
                .pushConstantRangeCount = 1,
                .pPushConstantRanges = &ppc
            };
            if (vkCreatePipelineLayout(vk->device, &pplci, NULL, &vk->particle_layout) == VK_SUCCESS) {
                VkShaderModule cmod = create_shader_mod(vk->device, rmj_spv_get_particle_sim_comp());
                if (cmod) {
                    VkComputePipelineCreateInfo cpci = {
                        .sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO,
                        .stage = {
                            .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
                            .stage = VK_SHADER_STAGE_COMPUTE_BIT,
                            .module = cmod,
                            .pName = "main"
                        },
                        .layout = vk->particle_layout
                    };
                    if (vkCreateComputePipelines(vk->device, VK_NULL_HANDLE, 1, &cpci, NULL, &vk->particle_pipeline) == VK_SUCCESS) {
                        RMJ_LOGI("vulkan", "Created GPU compute particle simulation pipeline");
                    } else {
                        RMJ_LOGW("vulkan", "Failed to create GPU compute particle pipeline");
                    }
                    vkDestroyShaderModule(vk->device, cmod, NULL);
                }
            }
        }

        /* 6. GPU Compute SAH-BVH Raytracer / Progressive Path Tracer Pipeline */
        VkDescriptorSetLayoutBinding ptbinds[6];
        for (u32 i = 0; i < 6U; ++i) {
            ptbinds[i] = (VkDescriptorSetLayoutBinding){
                .binding = i,
                .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
                .descriptorCount = 1,
                .stageFlags = VK_SHADER_STAGE_COMPUTE_BIT
            };
        }
        VkDescriptorSetLayoutCreateInfo ptdlci = {
            .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
            .bindingCount = 6,
            .pBindings = ptbinds
        };
        if (vkCreateDescriptorSetLayout(vk->device, &ptdlci, NULL, &vk->pt_comp_desc_layout) == VK_SUCCESS) {
            VkDescriptorPoolSize ptpps = {
                .type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
                .descriptorCount = 6
            };
            VkDescriptorPoolCreateInfo ptppci = {
                .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
                .maxSets = 1,
                .poolSizeCount = 1,
                .pPoolSizes = &ptpps
            };
            vkCreateDescriptorPool(vk->device, &ptppci, NULL, &vk->pt_comp_desc_pool);
            VkDescriptorSetAllocateInfo ptdsai = {
                .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
                .descriptorPool = vk->pt_comp_desc_pool,
                .descriptorSetCount = 1,
                .pSetLayouts = &vk->pt_comp_desc_layout
            };
            if (vk->pt_comp_desc_pool) {
                vkAllocateDescriptorSets(vk->device, &ptdsai, &vk->pt_comp_desc_set);
            }
            VkPushConstantRange ptpc = {
                .stageFlags = VK_SHADER_STAGE_COMPUTE_BIT,
                .offset = 0,
                .size = sizeof(rmj_vec4) * 8U
            };
            VkPipelineLayoutCreateInfo ptplci = {
                .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
                .setLayoutCount = 1,
                .pSetLayouts = &vk->pt_comp_desc_layout,
                .pushConstantRangeCount = 1,
                .pPushConstantRanges = &ptpc
            };
            if (vkCreatePipelineLayout(vk->device, &ptplci, NULL, &vk->pt_comp_layout) == VK_SUCCESS) {
                VkShaderModule ptmod = create_shader_mod(vk->device, rmj_spv_get_pathtrace_comp());
                if (ptmod) {
                    VkComputePipelineCreateInfo ptcpci = {
                        .sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO,
                        .stage = {
                            .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
                            .stage = VK_SHADER_STAGE_COMPUTE_BIT,
                            .module = ptmod,
                            .pName = "main"
                        },
                        .layout = vk->pt_comp_layout
                    };
                    if (vkCreateComputePipelines(vk->device, VK_NULL_HANDLE, 1, &ptcpci, NULL, &vk->pt_comp_pipeline) == VK_SUCCESS) {
                        RMJ_LOGI("vulkan", "Created GPU compute SAH-BVH path tracer pipeline");
                    } else {
                        RMJ_LOGW("vulkan", "Failed to create GPU compute path tracer pipeline");
                    }
                    vkDestroyShaderModule(vk->device, ptmod, NULL);
                }
            }
        }

        /* GPU Compute Terrain Erosion Ping-Pong Pipeline (2 SSBOs, 2 sets, 32B PC) */
        VkDescriptorSetLayoutBinding erode_bindings[2];
        for (u32 b = 0; b < 2U; ++b) {
            erode_bindings[b] = (VkDescriptorSetLayoutBinding){
                .binding = b,
                .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
                .descriptorCount = 1,
                .stageFlags = VK_SHADER_STAGE_COMPUTE_BIT
            };
        }
        VkDescriptorSetLayoutCreateInfo edlci = {
            .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
            .bindingCount = 2,
            .pBindings = erode_bindings
        };
        if (vkCreateDescriptorSetLayout(vk->device, &edlci, NULL, &vk->erode_desc_layout) == VK_SUCCESS) {
            VkDescriptorPoolSize eps = {
                .type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
                .descriptorCount = 4
            };
            VkDescriptorPoolCreateInfo epci = {
                .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
                .maxSets = 2,
                .poolSizeCount = 1,
                .pPoolSizes = &eps
            };
            vkCreateDescriptorPool(vk->device, &epci, NULL, &vk->erode_desc_pool);
            if (vk->erode_desc_pool) {
                VkDescriptorSetLayout set_layouts[2] = {vk->erode_desc_layout, vk->erode_desc_layout};
                VkDescriptorSetAllocateInfo edsai = {
                    .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
                    .descriptorPool = vk->erode_desc_pool,
                    .descriptorSetCount = 2,
                    .pSetLayouts = set_layouts
                };
                vkAllocateDescriptorSets(vk->device, &edsai, vk->erode_desc_sets);
            }
            VkPushConstantRange epc = {
                .stageFlags = VK_SHADER_STAGE_COMPUTE_BIT,
                .offset = 0,
                .size = sizeof(rmj_vec4) * 2U
            };
            VkPipelineLayoutCreateInfo eplci = {
                .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
                .setLayoutCount = 1,
                .pSetLayouts = &vk->erode_desc_layout,
                .pushConstantRangeCount = 1,
                .pPushConstantRanges = &epc
            };
            if (vkCreatePipelineLayout(vk->device, &eplci, NULL, &vk->erode_layout) == VK_SUCCESS) {
                VkShaderModule emod = create_shader_mod(vk->device, rmj_spv_get_terrain_erode_comp());
                if (emod) {
                    VkComputePipelineCreateInfo ecpci = {
                        .sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO,
                        .stage = {
                            .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
                            .stage = VK_SHADER_STAGE_COMPUTE_BIT,
                            .module = emod,
                            .pName = "main"
                        },
                        .layout = vk->erode_layout
                    };
                    if (vkCreateComputePipelines(vk->device, VK_NULL_HANDLE, 1, &ecpci, NULL, &vk->erode_pipeline) == VK_SUCCESS) {
                        RMJ_LOGI("vulkan", "Created GPU compute terrain erosion pipeline");
                    } else {
                        RMJ_LOGW("vulkan", "Failed to create GPU compute terrain erosion pipeline");
                    }
                    vkDestroyShaderModule(vk->device, emod, NULL);
                }
            }
        }
    }
    return true;
}

bool rmj_vk_backend_reload_frag_spv(rmj_vk_backend* vk, const u32* frag_words, size_t frag_bytes) {
    if (!vk || !vk->device || !vk->render_pass || !vk->hdr_render_pass || !vk->raster_layout || !frag_words || frag_bytes < 20) {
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
    VkPipeline new_ldr = build_mesh_pipeline(vk, vk->render_pass, vk->raster_layout, rvert, rfrag, true, VK_CULL_MODE_BACK_BIT);
    VkPipeline new_hdr = build_mesh_pipeline(vk, vk->hdr_render_pass, vk->raster_layout, rvert, rfrag, true, VK_CULL_MODE_BACK_BIT);
    vkDestroyShaderModule(vk->device, rvert, NULL);
    vkDestroyShaderModule(vk->device, rfrag, NULL);
    if (!new_ldr || !new_hdr) {
        if (new_ldr) vkDestroyPipeline(vk->device, new_ldr, NULL);
        if (new_hdr) vkDestroyPipeline(vk->device, new_hdr, NULL);
        return false;
    }

    if (vk->raster_pipeline) vkDestroyPipeline(vk->device, vk->raster_pipeline, NULL);
    if (vk->hdr_legacy_pipeline) vkDestroyPipeline(vk->device, vk->hdr_legacy_pipeline, NULL);
    vk->raster_pipeline = new_ldr;
    vk->hdr_legacy_pipeline = new_hdr;
    RMJ_LOGI("vulkan", "Hot-reloaded Vulkan raster fragment pipeline (%zu bytes SPIR-V)", frag_bytes);
    return true;
}

void rmj_vk_pipelines_destroy(rmj_vk_backend* vk) {
    if (vk->erode_pipeline) vkDestroyPipeline(vk->device, vk->erode_pipeline, NULL);
    if (vk->erode_layout) vkDestroyPipelineLayout(vk->device, vk->erode_layout, NULL);
    if (vk->erode_desc_pool) vkDestroyDescriptorPool(vk->device, vk->erode_desc_pool, NULL);
    if (vk->erode_desc_layout) vkDestroyDescriptorSetLayout(vk->device, vk->erode_desc_layout, NULL);
    if (vk->pt_comp_pipeline) vkDestroyPipeline(vk->device, vk->pt_comp_pipeline, NULL);
    if (vk->pt_comp_layout) vkDestroyPipelineLayout(vk->device, vk->pt_comp_layout, NULL);
    if (vk->pt_comp_desc_pool) vkDestroyDescriptorPool(vk->device, vk->pt_comp_desc_pool, NULL);
    if (vk->pt_comp_desc_layout) vkDestroyDescriptorSetLayout(vk->device, vk->pt_comp_desc_layout, NULL);
    if (vk->particle_pipeline) vkDestroyPipeline(vk->device, vk->particle_pipeline, NULL);
    if (vk->particle_layout) vkDestroyPipelineLayout(vk->device, vk->particle_layout, NULL);
    if (vk->particle_desc_pool) vkDestroyDescriptorPool(vk->device, vk->particle_desc_pool, NULL);
    if (vk->particle_desc_layout) vkDestroyDescriptorSetLayout(vk->device, vk->particle_desc_layout, NULL);
    if (vk->comp_clear_mod) vkDestroyShaderModule(vk->device, vk->comp_clear_mod, NULL);
    if (vk->tonemap_pipeline) vkDestroyPipeline(vk->device, vk->tonemap_pipeline, NULL);
    if (vk->tonemap_layout) vkDestroyPipelineLayout(vk->device, vk->tonemap_layout, NULL);
    if (vk->fs_pipeline) vkDestroyPipeline(vk->device, vk->fs_pipeline, NULL);
    if (vk->fs_layout) vkDestroyPipelineLayout(vk->device, vk->fs_layout, NULL);
    if (vk->fs_desc_layout) vkDestroyDescriptorSetLayout(vk->device, vk->fs_desc_layout, NULL);
    if (vk->pbr_pipeline) vkDestroyPipeline(vk->device, vk->pbr_pipeline, NULL);
    if (vk->pbr_layout) vkDestroyPipelineLayout(vk->device, vk->pbr_layout, NULL);
    if (vk->pbr_desc_layout) vkDestroyDescriptorSetLayout(vk->device, vk->pbr_desc_layout, NULL);
    if (vk->shadow_pipeline) vkDestroyPipeline(vk->device, vk->shadow_pipeline, NULL);
    if (vk->hdr_legacy_pipeline) vkDestroyPipeline(vk->device, vk->hdr_legacy_pipeline, NULL);
    if (vk->raster_pipeline) vkDestroyPipeline(vk->device, vk->raster_pipeline, NULL);
    if (vk->raster_layout) vkDestroyPipelineLayout(vk->device, vk->raster_layout, NULL);
    if (vk->shadow_render_pass) vkDestroyRenderPass(vk->device, vk->shadow_render_pass, NULL);
    if (vk->hdr_render_pass) vkDestroyRenderPass(vk->device, vk->hdr_render_pass, NULL);
    if (vk->render_pass) vkDestroyRenderPass(vk->device, vk->render_pass, NULL);
}
