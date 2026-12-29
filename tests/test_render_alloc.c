/*
 * TEST SUITE ONLY — TLSF GPU sub-allocator stress & regression test (T3.3-A / ENG-012).
 */
#include "ramanuj/core/alloc.h"
#include "ramanuj/core/log.h"
#include "ramanuj/render/vulkan_backend.h"
#include "../src/render/vulkan/vk_backend_internal.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ASSERT_TRUE(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1; \
    } \
} while (0)

typedef struct slot_rec {
    rmj_vk_mem_alloc alloc;
    bool             active;
    rmj_vk_mem_tag   tag;
    VkDeviceSize     req_align;
} slot_rec;

static rmj_u32 lcg_next(rmj_u32* s) {
    *s = (*s) * 1664525U + 1013904223U;
    return *s;
}

int main(void) {
    ASSERT_TRUE(rmj_result_is_ok(rmj_memory_init()));
    const rmj_allocator* a = rmj_memory_default_allocator();

    rmj_vk_desc vd = RMJ_DESC_INIT(rmj_vk_desc);
    vd.alloc = a;
    vd.app_name = "test_render_alloc";
    vd.enable_validation = true;
    vd.frames_in_flight = 2U;
    rmj_vk_backend* vk = NULL;
    rmj_result r = rmj_vk_create(&vd, &vk);
    if (!rmj_result_is_ok(r)) {
        printf("SKIP: render_alloc.unit (no Vulkan GPU)\n");
        rmj_memory_shutdown();
        return 0;
    }

    /* Probe valid buffer memory type bits using a tiny dummy buffer */
    VkBuffer probe_buf = VK_NULL_HANDLE;
    VkBufferCreateInfo bci;
    memset(&bci, 0, sizeof(bci));
    bci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    bci.size = 256U;
    bci.usage = VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
    bci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    ASSERT_TRUE(vkCreateBuffer(vk->device, &bci, NULL, &probe_buf) == VK_SUCCESS);
    VkMemoryRequirements base_req;
    vkGetBufferMemoryRequirements(vk->device, probe_buf, &base_req);
    vkDestroyBuffer(vk->device, probe_buf, NULL);

    /* Enforce hard tag budget rejection test */
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_set_mem_budget(vk, RMJ_VK_MEM_TAG_CLUSTER_CACHE, 64ULL * 1024ULL)));
    VkMemoryRequirements big_req = base_req;
    big_req.size = 128ULL * 1024ULL;
    rmj_vk_mem_alloc rejected;
    ASSERT_TRUE(rmj_vk_vram_alloc_tagged(vk, &big_req, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
                                         RMJ_VK_MEM_CLASS_BUFFER, RMJ_VK_MEM_TAG_CLUSTER_CACHE,
                                         false, false, &rejected) == RMJ_ERR_OUT_OF_MEMORY);
    rmj_vk_mem_stats_ex ex0;
    rmj_vk_get_mem_stats_ex(vk, &ex0);
    ASSERT_TRUE(ex0.budget_reject_count == 1ULL);
    ASSERT_TRUE(rmj_result_is_ok(rmj_vk_set_mem_budget(vk, RMJ_VK_MEM_TAG_CLUSTER_CACHE, 0ULL)));

    /* 10,000 randomized TLSF alloc/free/align churn with overlap verification */
    enum { SLOTS = 256, OPS = 10000 };
    slot_rec slots[SLOTS];
    memset(slots, 0, sizeof(slots));
    rmj_u32 rng = 0xC0FFEE42U;
    rmj_u32 active_count = 0U;

    for (rmj_u32 op = 0U; op < OPS; ++op) {
        rmj_u32 idx = lcg_next(&rng) % SLOTS;
        if (slots[idx].active) {
            rmj_vk_vram_free(vk, &slots[idx].alloc);
            slots[idx].active = false;
            active_count--;
        } else {
            rmj_u32 pick = lcg_next(&rng) % 5U;
            VkDeviceSize sz = 0U;
            VkDeviceSize al = 16U;
            if (pick == 0U)      { sz = 16U + (lcg_next(&rng) % 240U);   al = 16U; }
            else if (pick == 1U) { sz = 256U + (lcg_next(&rng) % 4096U); al = 64U; }
            else if (pick == 2U) { sz = 4096U + (lcg_next(&rng) % 32768U); al = 256U; }
            else if (pick == 3U) { sz = 65536U + (lcg_next(&rng) % 196608U); al = 256U; }
            else                 { sz = 128U + (lcg_next(&rng) % 1024U); al = 512U; }

            VkMemoryRequirements mr = base_req;
            mr.size = sz;
            mr.alignment = (al > base_req.alignment) ? al : base_req.alignment;
            rmj_vk_mem_tag tag = (rmj_vk_mem_tag)(lcg_next(&rng) % RMJ_VK_MEM_TAG_COUNT);
            ASSERT_TRUE(rmj_result_is_ok(rmj_vk_vram_alloc_tagged(
                vk, &mr, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
                RMJ_VK_MEM_CLASS_BUFFER, tag, false, false, &slots[idx].alloc)));
            ASSERT_TRUE((slots[idx].alloc.offset % mr.alignment) == 0ULL);
            ASSERT_TRUE(slots[idx].alloc.size >= sz);
            /* Verify zero overlap against every other live allocation in the same VkDeviceMemory */
            for (rmj_u32 j = 0U; j < SLOTS; ++j) {
                if (!slots[j].active || j == idx) continue;
                if (slots[j].alloc.memory != slots[idx].alloc.memory) continue;
                VkDeviceSize a0 = slots[idx].alloc.offset;
                VkDeviceSize a1 = a0 + slots[idx].alloc.size;
                VkDeviceSize b0 = slots[j].alloc.offset;
                VkDeviceSize b1 = b0 + slots[j].alloc.size;
                ASSERT_TRUE(a1 <= b0 || b1 <= a0);
            }
            slots[idx].active = true;
            slots[idx].tag = tag;
            slots[idx].req_align = mr.alignment;
            active_count++;
        }
    }

    rmj_vk_mem_stats_ex ex_mid;
    rmj_vk_get_mem_stats_ex(vk, &ex_mid);
    ASSERT_TRUE((rmj_u32)(ex_mid.total.suballoc_count + ex_mid.total.dedicated_count) == active_count);

    for (rmj_u32 i = 0U; i < SLOTS; ++i) {
        if (slots[i].active) {
            rmj_vk_vram_free(vk, &slots[i].alloc);
            slots[i].active = false;
            active_count--;
        }
    }
    ASSERT_TRUE(active_count == 0U);

    rmj_vk_mem_stats_ex ex;
    rmj_vk_get_mem_stats_ex(vk, &ex);
    ASSERT_TRUE(ex.total.live_bytes == 0ULL);
    ASSERT_TRUE(ex.total.suballoc_count == 0U);
    ASSERT_TRUE(ex.total.dedicated_count == 0U);
    ASSERT_TRUE(ex.tlsf_alloc_ops >= 4000ULL);
    ASSERT_TRUE(ex.tlsf_free_ops == ex.tlsf_alloc_ops);
    ASSERT_TRUE(ex.tlsf_coalesce_ops > 0ULL);
    for (int t = 0; t < RMJ_VK_MEM_TAG_COUNT; ++t) {
        ASSERT_TRUE(ex.tags[t].live_bytes == 0ULL);
        ASSERT_TRUE(ex.tags[t].alloc_count == 0U);
    }
    ASSERT_TRUE(rmj_vk_validation_errors(vk) == 0ULL);

    rmj_vk_destroy(vk);
    ASSERT_TRUE(rmj_memory_check_leaks(true) == 0ULL);
    rmj_memory_shutdown();
    printf("PASS: render_alloc.unit (ops=%llu/%llu, coalesce=%llu, peak=%llu KiB, blocks=%u, 0 val errors, 0 leaks)\n",
           (unsigned long long)ex.tlsf_alloc_ops, (unsigned long long)ex.tlsf_free_ops,
           (unsigned long long)ex.tlsf_coalesce_ops,
           (unsigned long long)(ex.total.peak_live_bytes / 1024ULL),
           ex.total.block_count);
    return 0;
}
