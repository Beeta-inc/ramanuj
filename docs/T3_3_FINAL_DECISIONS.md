# Ramanuj AN — T3.3 Final Architecture Decisions

**Status:** Finalized architecture decisions (29 December 2026)  
**Scope:** Runtime windowing, Qt editor viewport, Vulkan ownership, GPU capability tiers, and hardware validation.  
**Companion specs:** [`MASTER_CAPABILITY_ARCHITECTURE.md`](MASTER_CAPABILITY_ARCHITECTURE.md) · [`CAPABILITY_REGISTRY.md`](CAPABILITY_REGISTRY.md) · [`T3_3_RENDERING_SPEC.md`](T3_3_RENDERING_SPEC.md)

## 1. Runtime Windowing and Vulkan Surface

### Final decision: SDL3

Use **SDL3 as Ramanuj's primary standalone runtime window and input platform layer** (no custom Xlib/Wayland window-management implementation inside Ramanuj).

SDL3 will provide:
- Window creation and management.
- Keyboard, mouse, controller, and input events.
- Window resizing, display changes, DPI scaling, fullscreen, and drawable dimensions.
- Platform-specific Vulkan instance-extension requirements (`SDL_Vulkan_GetInstanceExtensions`).
- Vulkan presentation-surface creation (`SDL_Vulkan_CreateSurface`).

SDL3 does **not** manage the Vulkan swapchain or replace Vulkan's presentation system. Those remain Ramanuj's responsibility.

### Architecture & Ownership

```text
Ramanuj Runtime
  -> Platform Interface (abstract surface-provider vtable; no SDL types)
  -> SDL3 Platform Adapter (SDL3 isolated here)
  -> Native Window System (X11 / Wayland)
  -> Vulkan Surface (VkSurfaceKHR)
  -> Ramanuj Renderer (VkInstance / VkDevice / Swapchain / Render Graph)
```

**SDL3 owns:** runtime window, input/window events, platform integration.  
**Ramanuj owns:** Vulkan instance & physical-device selection, logical device & queues, swapchain & presentation, render graph & command submission, GPU memory allocation, rendering & frame synchronization.

Do not scatter X11, Wayland, or SDL-specific calls throughout the Vulkan renderer. Do not make SDL3 a dependency of the C11 engine core or the renderer's public API.

## 2. Qt6 Editor Viewport and Vulkan Integration

### Final decision: Plain `QWindow` + `QVulkanInstance`

Use a **Qt6 `QWindow`-based Vulkan viewport (`QSurface::VulkanSurface`) integrated through `QVulkanInstance`**.

**Do not use `QVulkanWindow` as the primary rendering architecture.** `QVulkanWindow` manages its own Vulkan device, graphics queue, command pool/buffer, depth image, and double-buffered FIFO swapchain, which conflicts with Ramanuj's ownership of its rendering infrastructure.

### Architecture & Ownership

```text
Qt6 Editor
  -> MainWindow -> ViewportWidget (QWidget::createWindowContainer)
  -> Native QWindow (QSurface::VulkanSurface)
  -> QVulkanInstance (setVkInstance(), surfaceForWindow(), supportsPresent())
  -> VkSurfaceKHR
  -> Ramanuj Renderer -> Ramanuj Swapchain -> Render Graph -> GPU
```

| Component | Owner |
|---|---|
| Editor window, docking, menus, panels, UI | Qt6 |
| Native viewport surface integration | Qt6 platform adapter |
| Vulkan instance & logical device | Ramanuj |
| Graphics, compute & transfer queues | Ramanuj |
| Swapchain & presentation | Ramanuj |
| Per-frame attachments | Ramanuj |
| Render graph & frame execution | Ramanuj |
| GPU resource & memory allocation | Ramanuj |

### Implementation Requirements

1. Enable required Vulkan surface/WSI extensions **before** creating Ramanuj's `VkInstance`.
2. Adopt Ramanuj's `VkInstance` via `QVulkanInstance::setVkInstance()` (Qt does not own it).
3. Coordinate surface lifetime and destruction explicitly — a `VkSurfaceKHR` must never have two destruction owners.
4. Qt must not create a competing logical device or take over the renderer's swapchain.
5. Start with one primary editor viewport and explicitly test `QWidget::createWindowContainer()` stacking, focus, input, resizing, and presentation behavior.
6. **Retain the offscreen RGBA8 rendering path permanently** alongside interactive windowed presentation (needed for headless tests, CI, screenshots, thumbnails, tools, server workloads, and fallback).

## 3. GPU Hardware and Rendering Quality

### Final decision: Three scalable capability tiers + RunPod high-end validation

**Do not impose an artificial RX 550 ceiling on Ramanuj's rendering architecture, and do not make the highest-end GPU features mandatory for the entire engine.**

- **Tier 1 — Entry & Compatibility (Local validation: RX 550 4GB, RADV Polaris 12):** indexed rendering, compute culling where supported, indirect drawing where supported, conventional CSM shadows, probe/scalable lighting, and fallbacks for advanced geometry/effects.
- **Tier 2 — Mainstream & Advanced (Validation: RunPod mainstream GPU instances):** extensive GPU-driven rendering, large-scale indirect drawing, meshlet/cluster processing, advanced visibility/culling, higher-quality lighting/shadows, optional `VK_EXT_mesh_shader` path (with compute fallback).
- **Tier 3 — High-End & Ultra (Validation: RunPod high-performance GPU instances):** optional hardware ray tracing (`VK_KHR_ray_tracing_pipeline` / `VK_KHR_ray_query`), advanced GI, high-end reflections/lighting, advanced volumetrics, virtualized geometry at large scale, high-quality temporal rendering, heavy stress tests.

### Capability Selection

Select rendering paths strictly by **runtime Vulkan capability detection** — never by GPU name:
- Query properties, extensions, and supported features.
- Enable supported features explicitly at `vkCreateDevice` time (detecting alone is insufficient).
- Select the best valid path and retain verified fallbacks.
- Report unsupported/disabled features explicitly via diagnostics and `rmj_vk_caps`.

## 4. RunPod Hardware Validation

| Environment | Main Responsibility |
|---|---|
| Local RX 550 4GB | Compatibility, fallback rendering, low-end performance, desktop swapchain tests |
| RunPod mainstream GPU | Advanced rendering, geometry, GPU-driven workloads |
| RunPod high-end GPU | Hardware ray tracing, advanced lighting, heavy workloads |
| RunPod additional architectures | Vendor/architecture compatibility |

Before treating a RunPod Pod as a valid Vulkan target, verify: visible GPU inside container, graphics driver installed, Vulkan loader + device ICD functional, `vulkaninfo` reports expected device, required extensions/features exposed, and validation layers work where required. Cloud GPUs do **not** replace real desktop session testing for SDL3/Qt6 swapchain presentation.

Every meaningful benchmark must record: GPU model/architecture, driver version, Vulkan API version, enabled extensions/features, resolution/config, scene complexity, frame time & GPU time, VRAM usage, CPU overhead, and fallback-path performance.

## 5. Permanent Architecture Rules

1. Vulkan remains under Ramanuj's ownership.
2. SDL3 handles standalone runtime windowing and input.
3. Qt6 remains the editor UI framework.
4. Qt6 must not take ownership of the engine's Vulkan device or rendering pipeline.
5. Support both interactive windowed and offscreen RGBA8 rendering permanently.
6. Headless builds stay independent of windowing systems and Vulkan.
7. High-end rendering features require capability detection and fallbacks.
8. GPU-specific code stays isolated behind renderer interfaces.
9. Public C11 APIs must not expose Qt, SDL, or Vulkan implementation types.
10. High-end GPU access (RunPod) validates, benchmarks, and optimizes Tier 2/3 paths.

## 6. Final Decision Summary

| Question | Final Decision |
|---|---|
| Standalone runtime windowing | SDL3 |
| Native Vulkan platform integration | Abstract surface-provider adapter |
| Editor UI | Qt6 |
| Editor viewport | `QWindow` + `QVulkanInstance` |
| `QVulkanWindow` | Not used as primary renderer |
| Vulkan device & swapchain ownership | Ramanuj |
| Offscreen rendering | Permanently retained |
| Entry hardware | Local RX 550 4GB |
| Advanced & high-end validation | RunPod GPU instances |
| Mesh shaders & hardware RT | Optional, feature-detected |
| GPU compatibility | Capability-driven rendering paths |
| High-end quality target | Yes; no artificial RX 550 ceiling |
