# Ramanuj AN — T3.3 GPU-Driven Rendering & Scalability Engineering Specification

**Revision:** 1.0 — Implementation-ready engineering spec  
**Date:** 29 December 2026  
**Parent roadmap:** [`MASTER_CAPABILITY_ARCHITECTURE.md`](MASTER_CAPABILITY_ARCHITECTURE.md) (`CAP-010`, `CAP-012`, `CAP-013`, `CAP-014`, `CAP-020`)  
**Technical authority:** [`architecture/09_rendering_and_vulkan.md`](../architecture/09_rendering_and_vulkan.md), `ADR-003`, `ADR-007`  
**Baseline checkpoint:** `checkpoint-t3.1-t3.2` (`940cf65`)  
**Status:** Specification complete; **implementation begins at `T3.3-A` after review.**

---

## 1. Confirmed Baseline Gaps in Live Code (Why `T3.3` Must Be Staged)

Direct inspection of `src/render/vulkan/` and `src/render/` at `checkpoint-t3.1-t3.2` confirmed these concrete gaps:

| File | Current Implementation | Exact Gap to Fix | Stage |
|---|---|---|---|
| `src/render/vulkan/vk_backend.c` | Creates 1 queue (`graphics_family`), enables only `tessellationShader` + `timelineSemaphore`; probes `dyn_render`/`rt`/`mesh` without enabling them. | Zero `VK_KHR_swapchain` / `VkSurfaceKHR`; no async compute or dedicated transfer queues; `dynamicRendering`, `synchronization2`, `multiDrawIndirect`, `drawIndirectCount`, `bufferDeviceAddress`, `descriptorIndexing`, `samplerAnisotropy` not enabled. | `T3.3-A` / `T3.3-B` |
| `src/render/vulkan/vk_pipeline.c` | Legacy `VkRenderPass`/`VkFramebuffer`, **one** shared `color_img` + `depth_img` + `shadow_img` across all `frames_in_flight` slots; `vkCmdCopyBuffer` at lines `1326–1327` emits **no** staging→VBO/IBO `VkBufferMemoryBarrier` (`ENG-012`). | Needs per-frame-slot attachments (enabling true overlapped frames without readback stalls), explicit upload barriers, `dynamicRendering` path (w/ `VkRenderPass` fallback), and swapchain presentation (`ENG-011`). | `T3.3-A` |
| `src/render/vulkan/vk_alloc.c` | Doubly-linked linear free-list (`try_suballoc_from_block`), fixed `32 MiB` device / `16 MiB` host blocks, single mutex. | O(N) fragmentation/search under churn; lacks TLSF segregated bins, per-tag VRAM budget accounting, defragmentation hooks, and `BDA` flag support (`ENG-012`). | `T3.3-A` |
| `src/render/vulkan/vk_vfx.c` | Owns private `cmd_pool`/`cmd_buf`/`fence`; blocks CPU with `vkWaitForFences` every step; buffers are private. | Must record compute simulation into the frame command buffer and expose `particle_buf`, `alive_idx_buf`, and `indirect_buf` internally so the main pass executes `vkCmdDrawIndirect` with zero CPU readback (`ENG-020`). | `T3.3-A` |
| `include/ramanuj/render/render_graph.h` / `src/render/render_graph.c` | Compiles DAG (topo-sort, cycle reject, dead-pass cull, barriers, lifetimes), **never drives live Vulkan passes**. | Expand `rmj_rg_usage` (`VERTEX_READ`, `INDEX_READ`, `INDIRECT_ARGS`, `COMPUTE_READ`, `STORAGE_WRITE`, `TRANSFER_WRITE`, queue domain) and wire Vulkan barrier emission + transient aliasing into real frame execution. | `T3.3-A` |
| `src/render/vulkan/vk_human.c` | Complete morph/skin/SSS/eye/hair pipeline, **duplicates** pass setup over `vk_pipeline`'s single attachments; expects distinct `rmj_vk_human_mesh*` per simultaneous draw. | Consume shared frame attachments & render-graph passes in `T3.3-A`; lift distinct-mesh draw restriction via per-draw instance/deformed buffer slots. | `T3.3-A` |
| `include/ramanuj/assets/assets.h` | `.rmjmesh` v3 has vertices, indices, morph targets. | Needs `.rmjmesh` v4 optional meshlet/cluster chunk (backward-compatible reader for v1–v3) and multi-primitive glTF support (`ENG-010`). | `T3.3-B` / `T3.3-C` |

---

## 2. Non-Negotiable Architecture & Hardware Constraints

1. **Public C11 ABI hygiene:** Strictly zero `vulkan.h`, `Vk*`, Qt, or OS headers (`X11`, `wayland`, `pthread`, `unistd`) in `include/ramanuj/render/*.h`. Surface creation accepts opaque native handles through a platform-neutral descriptor (`rmj_vk_surface_desc`).
2. **Memory & error discipline:** Zero bare `malloc`/`calloc`/`realloc`/`free` outside `src/platform/linux/`. All fallible calls return `rmj_result`; overflow/eviction/fallback events increment explicit telemetry counters.
3. **Headless-first compatibility:** `RMJ_BUILD_RENDERER=OFF` (`headless` preset) keeps building and passing with zero Vulkan dependency. Offscreen mode stays supported even when `RMJ_BUILD_RENDERER=ON` (for CI, Qt offscreen `--smoke-test`, and automated readback tests).
4. **Capability-tiered execution (Honest Hardware Matrix):**

| Feature | Entry / Polaris 12 *(current dev GPU: RX 550, 3840 MiB, Vulkan 1.4, no RT, no mesh shader)* | Mainstream *(6+ GiB, optional mesh shaders)* | High / Ultra *(12+ GiB, RT + mesh shaders)* |
|---|---|---|---|
| Swapchain, sync2, dyn-render, TLSF, Render Graph, indirect VFX (`T3.3-A`) | **Full native support & validated** | Full | Full |
| Meshlets & GPU culling (`T3.3-B`) | **Compute cull + `vkCmdDrawIndexedIndirectCount` + Hi-Z** | Compute or `VK_EXT_mesh_shader` | `VK_EXT_mesh_shader` + task shaders |
| Virtualized geometry (`T3.3-C`) | Cluster DAG + software/HW visbuf (budgeted page cache) | Higher page budget + async transfer streaming | Max page budget + full screen-space error `<= 1px` |
| Lighting & GI (`T3.3-D`) | Clustered forward+ + 4-CSM + probe/DDGI or SSGI | VSM clipmaps + DDGI + SSR | Optional `VK_KHR_ray_tracing_pipeline` / `ray_query` |
| Atmosphere, fog & water (`T3.3-E`) | Sky LUTs + low-res froxel fog + Gerstner water | Full-res froxels + planar/SSR water | Clouds + high-res FFT/volumetrics |
| Temporal & profiling (`T3.3-F`) | TAA + dynamic res + GPU timestamps | TAA + spatial/backend upscaler | High-res + offline accumulation |

> **Honesty rule:** Optional `VK_EXT_mesh_shader` and `VK_KHR_ray_tracing_pipeline` code paths must be guarded by runtime `rmj_vk_caps` flags and **must not** be claimed benchmarked on RX 550 hardware; benchmark claims require measurements on hardware supporting those extensions.

---

## 3. Stage-by-Stage Engineering Specifications

### T3.3-A — Production Rendering Foundation (`ENG-011`, `ENG-012`, `ENG-020`)

**Goal:** Eliminate every foundational renderer bottleneck before writing meshlets or GI.

- **A1. Device Features & Queue Selection (`vk_backend.c`)**
  - Probe and enable (when supported): `VK_KHR_SWAPCHAIN_EXTENSION_NAME` (only when windowed surface requested or available), `synchronization2`, `dynamicRendering`, `multiDrawIndirect`, `drawIndirectCount`, `shaderDrawParameters`, `samplerAnisotropy`, `bufferDeviceAddress`, `descriptorIndexing` (partially bound / runtime array).
  - Record exact booleans in `rmj_vk_caps` (`has_sync2`, `has_indirect_count`, `has_bda`, `has_bindless`, `has_swapchain`, `has_async_compute`, `has_dedicated_transfer`).
  - Select distinct `compute_family` (compute-only preferred) and `transfer_family` (transfer-only preferred), falling back cleanly to `graphics_family` when single-queue or absent.
  - Add per-queue timeline semaphore values or dedicated timeline semaphore per queue domain with explicit queue-family ownership transfer barriers when `family != graphics_family`.

- **A2. Platform-Neutral Swapchain & Per-Frame Attachments (`vulkan_backend.h`, `vk_swapchain.c` [NEW])**
  - Add opaque `rmj_vk_surface_desc` (enum `NONE`, `XLIB`, `XCB`, `WAYLAND`, carrying `void* display` + `rmj_u64 window` — zero X11/Wayland headers in public header; resolved via `vkGetInstanceProcAddr` dynamically inside `src/render/vulkan/vk_swapchain.c` so `rmj_render` does not force window-system link deps when headless).
  - `rmj_vk_swapchain_create`, `rmj_vk_swapchain_resize`, `rmj_vk_swapchain_acquire`, `rmj_vk_swapchain_present`, `rmj_vk_swapchain_destroy`. Handle `VK_ERROR_OUT_OF_DATE_KHR`, `VK_SUBOPTIMAL_KHR`, zero-extent minimized windows (skip present safely), mailbox vs FIFO vs immediate mode selection.
  - Move `color_img`/`color_view`/`depth_img`/`depth_view`/`shadow_img`/`main_fb` **into `rmj_vk_frame_slot`** (or explicit per-frame transient pool backed by `rmj_vk_tlsf`) so frame `N` and frame `N+1` overlap with zero shared-attachment write hazards! Keep legacy offscreen RGBA8 readback working identically.
  - Dynamic rendering path (`vkCmdBeginRendering` when `has_dynamic_rendering`) with `VkRenderPass` fallback.

- **A3. TLSF GPU Sub-Allocator & Upload Barriers (`vk_alloc.c`, `vk_pipeline.c` — `ENG-012`)**
  - Replace linear linked-list search in `vk_alloc.c` with a **Two-Level Segregated Fit (TLSF)** allocator per `(memory_type, mem_class)` pool:
    - O(1) first-level (`floor(log2(size))`) + second-level (`16` or `32` linear subdivisions) bitmap lookup (`__builtin_ctz` / portable C11 fallback).
    - Minimum block alignment respecting `bufferImageGranularity` & `nonCoherentAtomSize`.
    - Explicit `rmj_vk_mem_tag` (`GEOMETRY`, `TEXTURE`, `RENDER_TARGET`, `VFX`, `HUMAN`, `STAGING`, `UNIFORM`, `CLUSTER_CACHE`) reporting `live_bytes`/`peak_bytes`/`budget_bytes` in `rmj_vk_mem_stats_ex`.
    - Explicit empty-block release + high-water cap (`RMJ_ERR_OUT_OF_MEMORY` cleanly instead of runaway VRAM).
    - Add `VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT` when requested & supported.
  - **Fix `ENG-012` staging barrier bug:** immediately after `vkCmdCopyBuffer` in `rmj_vk_upload_mesh` (and any generic buffer upload helper), emit explicit `VkBufferMemoryBarrier` (`TRANSFER_BIT`/`TRANSFER_WRITE` → `VERTEX_INPUT_BIT` + `INDEX_INPUT_BIT` / `VERTEX_ATTRIBUTE_READ` + `INDEX_READ`, or `sync2` `VkBufferMemoryBarrier2`).

- **A4. Live Render Graph Execution Bridge (`render_graph.{h,c}`, `vk_render_graph.c` [NEW])**
  - Extend `rmj_rg_usage`: add `RMJ_RG_USAGE_VERTEX_READ`, `RMJ_RG_USAGE_INDEX_READ`, `RMJ_RG_USAGE_INDIRECT_ARGS`, `RMJ_RG_USAGE_COMPUTE_READ`, `RMJ_RG_USAGE_STORAGE_READ`, `RMJ_RG_USAGE_STORAGE_WRITE`, `RMJ_RG_USAGE_COPY_SRC`, `RMJ_RG_USAGE_COPY_DST`.
  - Add `rmj_rg_queue_kind` (`GRAPHICS`, `COMPUTE`, `TRANSFER`) and pass-level `rmj_rg_pass_flags`.
  - Implement `vk_rg_execute(...)` mapping `rmj_rg_barrier` directly to `VkImageMemoryBarrier2` / `VkBufferMemoryBarrier2` (or legacy `vkCmdPipelineBarrier`), executing live **Morph Compute → Shadow CSM → Opaque PBR + Human → VFX Compute → VFX Indirect Draw → Tone-map/Present/Readback** through `rmj_rg_graph`.
  - Transient memory aliasing: optional pool assigning non-overlapping `[first_order..last_order]` transient images/buffers via TLSF/aliased heap offsets.

- **A5. Zero-Readback GPU VFX Graphics Pass (`vk_vfx.c`, `shaders/vfx_draw.{vert,frag}` [NEW] — `ENG-020`)**
  - Add internal header `src/render/vulkan/vk_vfx_internal.h` exposing `particle_buf`, `alive_idx_buf`, `indirect_buf`, `verts_per_particle`, and `record_sim_cmd(VkCommandBuffer, ...)`.
  - Remove mandatory per-step `vkWaitForFences` when running in pipelined frame mode (retain synchronous helper for standalone `rmj_vk_vfx_step` tests).
  - Add `shaders/vfx_draw.vert` (reads `AliveIndexBuffer[gl_InstanceIndex]` → `ParticleBuffer[idx]`, builds camera-facing billboard or velocity-stretched quad using `FrameUBO` camera right/up vectors, outputs color/UV) and `shaders/vfx_draw.frag` (alpha-blended premultiplied / additive soft-particle depth fade against scene `depth_img`).
  - Execute `vkCmdDrawIndirect(cmd, indirect_buf, 0, 1, sizeof(VkDrawIndirectCommand))` inside the main render pass after opaque geometry (depth-test ON, depth-write OFF), eliminating CPU readback completely.

- **T3.3-A Exit Gate & Tests:**
  - `render_alloc.unit`: 10,000+ randomized alloc/free/align churn across buffer+image classes verifying O(1) speed, zero overlaps, full coalescing, tag budget enforcement, and zero leaks.
  - `render.unit` extended: overlapped multi-frame execution with distinct per-frame attachments, staging→VBO/IBO SyncVal check, live Render Graph execution order + culled dead pass + barriers, and offscreen **PBR + GPU VFX indirect draw compositing** verifying lit VFX pixels appear over PBR background with **0 readbacks & 0 SyncVal/validation errors**.
  - `swapchain` smoke test (skipped gracefully with explicit log when no display server / `headless` or `offscreen`; tested on live X11/Wayland when `DISPLAY`/`WAYLAND_DISPLAY` is set, plus resize & zero-extent stress).
  - All 6 presets green + `NO_BARE_ALLOC` + `NO_LAYER_LEAK`.

---

### T3.3-B — GPU-Driven Rendering (`CAP-013`)

**Goal:** Shift draw submission and culling off the CPU so scenes with `10,000+` instances and millions of triangles remain CPU-light.

- **Meshlet Asset Format (`.rmjmesh` v4, backward-compatible v1–v3 reader):**
  - Chunk tag `MSHL`: per meshlet (`max_verts = 64`, `max_tris = 124`): `vertex_offset`, `vertex_count`, `tri_offset`, `tri_count`, `rmj_vec4 bound_sphere`, `rmj_vec4 cone_axis_cutoff` (`i8`-snorm packed optional).
  - Pure C11 greedy/spatial-bucket meshlet builder in `rmj_assets` (`rmj_mesh_build_meshlets`), zero new external mandatory deps.
- **Unified GPU Scene & Instance Buffers (`std430`):**
  - `GpuInstance` (`128B`): `world`, `inv_world` (or `normal_mat`), `aabb_min`, `aabb_max`, `mesh_id`, `material_id`, `meshlet_offset`, `meshlet_count`, `flags`.
  - `GpuDrawIndexedIndirect` (`20B` `VkDrawIndexedIndirectCommand`) + `DrawCountBuffer` (`4B`).
- **Dual Execution Paths:**
  - **Universal path (runs on RX 550 / Entry+):**
    1. `shaders/hiz_build.comp`: builds mip-chain conservative min-depth (reverse-Z!) Hi-Z pyramid from previous frame's depth buffer.
    2. `shaders/gpu_cull.comp`: per-instance / per-meshlet frustum + normal-cone backface + Hi-Z occlusion test → atomically appends surviving commands to `IndirectCmdBuffer` and increments `DrawCountBuffer`.
    3. Main pass executes `vkCmdDrawIndexedIndirectCount` (fallback loop if `!has_indirect_count`).
  - **Optional high-end path (`caps.has_mesh_shaders`):**
    - `shaders/meshlet.task` + `shaders/meshlet.mesh` consuming the same `GpuInstance` & `Meshlet` SSBOs (`rmj_vk_mesh_shader_draw`).
- **Material & Texture Table:** Bindless descriptor array (`set=2`, `sampler2D textures[]` up to `4096`) when `has_bindless == true`; indexed batch fallback when false.
- **Acceptance Gate:** `10,000`-instance frustum + occluded wall test verifying >90% occluded draws culled on GPU (`DrawCountBuffer` telemetry readback), parity vs CPU-culled reference image, GPU-time reduction measured on RX 550, 0 SyncVal errors.

---

### T3.3-C — Virtualised Geometry (`CAP-013`)

**Goal:** Bounded-VRAM rendering of multi-million-triangle worlds without manual LOD popping.

- **Cluster DAG & Offline Cooker (`.rmjvg`):**
  - Group meshlets into pairs/quads (e.g. 4–8 meshlets), simplify interior triangles while locking group boundaries (via existing `rmj_qem` / QEM edge collapse in `rmj_core`), store monotonic parent `lod_error`, `parent_bound_sphere`, and `page_id`.
  - Fixed-size compressed/packed **geometry pages** (`64 KiB` default, `128 KiB` configurable), CRC-32 checked.
- **Streaming Page Cache (`rmj_vg_cache`):**
  - Fixed GPU residency budget (e.g. `128 MiB` Entry, `512 MiB` Mainstream, `1–2 GiB` High — configurable via `rmj_vk_caps`).
  - Integrated with `rmj_world` / `rmj_jobs` async loader + TLSF `RMJ_VK_MEM_TAG_CLUSTER_CACHE` + LRU eviction pinning currently visible pages.
  - **GPU Feedback Buffer:** culling pass writes missing `(mesh_id, page_id, screen_error)` requests into a bounded atomic ring buffer (explicit `feedback_overflow_count`); CPU reads back next frame (zero stall), submits async page reads to transfer queue.
- **Cluster Cut & Visibility Buffer:**
  - `cluster_select.comp`: accepts cluster iff `parent_error_px > threshold && own_error_px <= threshold` (strict DAG cut invariant → zero cracks, zero double-draws).
  - Visibility buffer target (`R32G32_UINT`: `{instance_idx, cluster_idx_or_tri_id}`) + compute/fullscreen `visbuf_resolve` reading barycentrics from vertex SSBOs to evaluate PBR material shading **once per visible pixel** (eliminating quad overdraw). Coexists seamlessly with conventional PBR meshes, skinned humans, and transparent/hair passes.
- **Acceptance Gate:** `>2M`-triangle synthetic/imported scene rendered inside a **`64 MiB` fixed page budget** with moving camera, asserting zero cracks, bounded VRAM, LRU eviction counter > 0, zero feedback corruption, and fallback path verified on RX 550.

---

### T3.3-D — Advanced Lighting (`CAP-014`)

**Goal:** Physically meaningful multi-light shading, scalable shadows, and GI across GPU tiers without mandating RT hardware.

- **Light Units & Clustered Forward+:**
  - Lux (directional), candela/lumens (point/spot); GPU `LightBuffer` (`std430`).
  - `shaders/cluster_bounds.comp` + `shaders/cluster_cull.comp` (`16×9×24` view-space Z-logarithmic froxel grid, configurable per tier) supporting `1024+` dynamic lights.
- **Shadows:**
  - Existing 4-cascade CSM retained for Entry tier (`shadow_res` scalable) + PCSS contact-hardening penumbra option.
  - Optional **Virtual Shadow Map (VSM)** clipmap page table (`128×128` pages, static/dynamic split, invalidated only on moving casters) for Mainstream/High.
- **Global Illumination (Tiered):**
  - **Universal baseline (RX 550 / Entry–Mainstream):** Probe irradiance volume (**DDGI-style**: octahedral `R11G11B10F` irradiance + distance moments + Chebyshev leak-free weighting, updated progressively in budget) + optional screen-space bent-normal/SSGI bounce.
  - **High / Ultra optional (`caps.has_ray_tracing`):** `VK_KHR_acceleration_structure` + `VK_KHR_ray_query` / `VK_KHR_ray_tracing_pipeline` for hardware RT shadows, reflections, and DDGI probe ray updates.
- **Reflections:** Box-projected environment probes + Hi-Z screen-space reflections (SSR) w/ roughness fade; optional RT reflections on capable GPUs.
- **Acceptance Gate:** 500-dynamic-light stress scene, multi-bounce Cornell-box color-bleeding parity test (DDGI), zero shadow-acne/light-leak regression, all tiers producing valid SyncVal-clean images.

---

### T3.3-E — Atmosphere, Volumetrics & Water (`CAP-014`)

- **Physical Sky & Atmosphere:** Hillaire 2020 LUT pipeline (Transmittance `256×64`, Multi-Scattering `32×32`, Sky-View `192×108`, Aerial Perspective `32×32×32`) parameterized strictly by sun direction/intensity, planet radius, Rayleigh/Mie scattering/absorption (zero hardcoded biomes). Time-of-day dynamic update.
- **Volumetric Fog & Clouds:** Froxel grid (`160×90×64` scaled by tier) with Henyey-Greenstein phase function, CSM/VSM shadowing, temporal reprojection, and exponential depth slice injection. Optional volumetric cloud raymarch with blue-noise jitter and quarter-res reprojection (High/Ultra or toggled).
- **Water Surface:** Unified wave spectrum parameters (Gerstner universal baseline + optional FFT compute spectrum for Mainstream/High) driving **both** vertex shader displacement and CPU buoyancy query sampling (`rmj_water_sample_height` parity!). Depth-based Beer-Lambert absorption, Snell refraction against opaque color/depth copy, SSR + sky Fresnel reflection, shoreline foam.
- **Acceptance Gate:** Dawn/noon/dusk sky transmittance checks, volumetric light shaft visibility test, water CPU-vs-GPU wave height parity test, bounded frametime report on RX 550.

---

### T3.3-F — Rendering Optimisation, Temporal & Profiling (`CAP-020`)

- **Temporal AA & Upscaling:** Halton `(2,3)` sub-pixel projection jitter, per-object `R16G16_SFLOAT` motion vectors (`prev_vp` vs `curr_vp` in `FrameUBO`), YCoCg variance-clipped history reprojection, sharpening pass. Pluggable upscaler interface (`rmj_vk_upscaler_vtable`) so optional vendor/open temporal upscalers can attach without leaking SDK headers.
- **Adaptive Quality & Budgets:** Per-pass `VkQueryPool` GPU timestamp queries + pipeline statistics; automatic dynamic resolution scaler (`[0.5×..1.0×]`) targeting caller-provided frame-time ms budget with hysteresis; explicit VRAM/draw/triangle/culled counters reported to `rmj_editor`.
- **Editor Diagnostics & Capture:** Expose Render Graph DAG summary, pass GPU ms bars, VRAM tag breakdown, and determinism-locked frame capture manifest (`RMJ_CAPTURE`) via public `rmj_render` telemetry structs (zero `Vk*` leak to Qt6!).
- **Acceptance Gate:** Static/moving jittered TAA convergence + ghosting stress test, dynamic-res hysteresis test, reproducible multi-scene benchmark CSV (`dev` vs `release`, Entry/Mainstream settings on RX 550 + documented note for unmeasured High/RT hardware).

---

## 4. Open Decisions Before Writing `T3.3-A` Code

1. **Window/Surface integration (`T3.3-A2`):** Approve dynamic `vkCreateXlibSurfaceKHR` / `vkCreateWaylandSurfaceKHR` lookup inside `src/render/vulkan/vk_swapchain.c` (zero extra link-time dependencies for headless/Qt-offscreen builds) vs adding SDL3 as the windowing dependency.
2. **Qt6 Viewport integration:** Keep offscreen RGBA8 readback as fallback while wiring `ViewportWidget` to a native Vulkan `QWindow`/`winId()` swapchain once `T3.3-A2` lands.
3. **High-end benchmark hardware:** Track `T3.3-B` mesh-shader and `T3.3-D` RT benchmarks as explicitly pending until tested on GPU hardware exposing those extensions.
