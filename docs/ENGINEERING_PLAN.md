# Ramanuj Engineering Plan

This document defines **how we build** Ramanuj from the ground up according to [`architecture/`](../architecture/00_overview.md). No feature bypasses the foundation.

## 1. Ground Rules (Non-Negotiable)

1. **No hardcoded demos or fake systems inside engine code.** Engine binaries boot empty projects or explicit scene assets. Test scenes live exclusively under `tests/` or sample project directories.
2. **Strict dependency layers** (`architecture/02_module_dependency_graph.md`):
   - `platform` -> OS headers stay exclusively inside `src/platform/<os>/`.
   - `core` -> depends on no engine subsystem.
   - `jobs`, `events`, `serialization`, `assets` -> depend on `core` (+ lower services).
   - `ecs`, `world` -> depend on `core` and services; never include Vulkan/editor headers.
   - `physics`, `animation`, `ai`, `navigation` -> never include renderer/editor headers.
   - `render` (Vulkan-first) -> consumes immutable render snapshots and asset payload interfaces; never mutates ECS or physics state.
   - `editor` (C++/Qt6) -> links against the public C tooling API only; zero raw runtime struct mutation.
3. **Public C API contract** (`architecture/03_public_c_api.md`):
   - `rmj_` symbol/type prefix.
   - Fallible calls return `rmj_result`.
   - Extensible descriptors begin with `struct_size` and `version`.
   - Persistent cross-module identities use `{index, generation}` handles or stable 64-bit IDs — never raw pointers.
4. **Explicit memory ownership** (`architecture/04_memory_and_ownership.md`):
   - Every allocation goes through `rmj_allocator` (size + alignment + tag + allocator class).
   - No bare `malloc`/`calloc`/`realloc`/`free` outside `src/platform/<os>/`.
   - Development/sanitizer builds enforce leak checks and budget violations.
5. **Porting gate for legacy algorithms** (`architecture/13_migration_plan.md`):
   - Code from branch `legacy-null` is **never** bulk-copied. An algorithm may be ported only after its new contract, dependencies, ownership rules, independent build target, and unit tests exist.
6. **Hardware capability tiering:**
   - Never design budgets or features around a single GPU. Systems query runtime device capabilities and memory budgets and provide clean fallback tiers so the engine runs on entry GPUs and scales cleanly to high-end/cloud GPUs.

## 2. Pragmatic Third-Party Dependency Policy

We write our **own** engine architecture, contracts, ECS, Job System, Event Bus, Reflection, Asset Registry, World Partition, Render Graph, Snapshot model, and Editor command layer in C11.

For high-risk, specialized low-level plumbing where industry-standard libraries save years and dramatically improve production quality, we evaluate and wrap vetted libraries behind clean `rmj_` C APIs after licence/build verification:

| Area | Plan |
|---|---|
| Windowing, input, gamepad | Evaluate **SDL3** (or native Linux backend behind `rmj_platform` until adopted) |
| Vulkan GPU memory | Evaluate **Vulkan Memory Allocator (VMA)** behind `rmj_render_vk` |
| 3D interchange (meshes/skeletons/anims) | **cgltf** (MIT) / glTF 2.0 importer -> cooked runtime asset format |
| Texture delivery | **KTX2** / standard compressed GPU formats (BC/ASTC) |
| Production Physics backend | Evaluate **Jolt Physics** (MIT) via thin C ABI wrapper alongside `rmj_physics` contract (CCD, convex hulls, tri-mesh, vehicles, ragdolls, character controller) |
| Build & Tests | **CMake + Ninja + CTest** (GCC + Clang + ASan/UBSan + TSan) |

## 3. Three-Track Build Sequence

### Track 1 — Foundation Runtime (`v0.1`)
1. CMake + Ninja build graph, strict compiler warnings, CI presets (`dev`, `clang`, `asan`, `tsan`, `release`).
2. Core ABI (`types.h`, `result.h`), platform layer (`src/platform/linux/`), tracked allocator classes (`alloc.h`), arenas, pools, generation-checked handles (`handle.h`), thread-safe logger (`log.h`).
3. Math library (vectors, quaternions, matrices, transforms, AABBs, rays, dual quaternions, splines, QEM) — audited/ported from `legacy-null`.
4. Job System (single configurable worker pool, fences, dependency edges, main-thread pumping) + Event Bus.
5. Runtime Lifecycle & Fixed-Timestep Scheduler (bounded catch-up, interpolation `alpha`, headless mode with zero GPU).
6. Sparse-Set ECS (`{index, generation}` entities, component pools, local/world transform hierarchy, deferred command buffers, query read/write declarations).
7. Reflection & Versioned Binary Serialization (magic, version, bounds checks, endianness, corruption rejection) + Project format (`.rmjproj`).
8. Asset Manager (stable IDs, dependency graph, load/unload states, stale handle validation, glTF 2.0 -> cooked runtime importer).
9. Physics Service Contract (fixed-step API, state authority boundary `ADR-005`, heightfield/primitives/convex/tri-mesh, queries, vehicle interface, deterministic fall-onto-terrain test).
10. Vulkan-First Render Graph & Immutable Render Snapshots (`ADR-003`, `ADR-007`, multi-frame-in-flight sync, fence-based deferred GPU resource retirement, capability query, PBR baseline + shadows).
11. Thin Command-Driven Qt6 Editor Shell (`ADR-006`, Undo/Redo transactions, Create/Open empty project, Asset Browser + Import, Outliner, Reflected Inspector, Viewport Gizmos, PIE snapshot rollback).

**Track 1 Exit Gate:** Create an empty `.rmjproj` -> import a real `.glb` environment and character -> place actors/lights with Undo/Redo -> Save/Reload -> Play (PIE fixed-step physics) -> Stop (exact rollback) -> Load and step the exact same project in the headless server binary with **no Vulkan initialized**.

### Track 2 — Game Production Systems (`v0.3`–`v0.5`)
- World Partition / Sector Streaming (independent CPU, Physics, AI, GPU readiness, safe unload)
- Production Physics v2 (CCD, vehicles, character controller, ragdoll, destruction events)
- Animation Pipeline v1 (imported skeleton + clips, state machine, blendspaces, layer masking, IK, root motion)
- AI, Navigation & Crowd Simulation LOD (perception, memory, BT/StateTree, NavMesh, avoidance, Full/Reduced/Macro/Dormant tiers)
- GPU Compute VFX System (asset-driven emitter stack: sprite, ribbon, mesh)
- Native Gameplay Module Hot-Reload (developer C/C++ `.so` plugin loaded via Module Registry)
- Spatial Audio System (voices, buses, streaming)

### Track 3 — Cinematics, Digital Humans & Hyper-AAA Rendering (`v0.7`–`v1.0`)
- Sequencer / Cutscene Editor (camera rigs, animation/facial/audio/VFX/event tracks) — preserved at checkpoint `checkpoint-t3.1-t3.2` (`940cf65`)
- Digital Human Pipeline (real rigged DCC/MetaHuman-compatible imports, FACS blendshapes, subsurface skin shader, hair cards/strands, cloth/hair secondary physics) — preserved at checkpoint `checkpoint-t3.1-t3.2` (`940cf65`)
- **T3.3 — GPU-Driven Rendering & Scalability** (spec: [`T3_3_RENDERING_SPEC.md`](T3_3_RENDERING_SPEC.md); decisions: [`T3_3_FINAL_DECISIONS.md`](T3_3_FINAL_DECISIONS.md); audit: [`CAPABILITY_REGISTRY.md`](CAPABILITY_REGISTRY.md)):
  - **T3.3-A — Production Rendering Foundation:** Vulkan swapchain presentation, per-frame resources/attachments, GPU synchronisation, TLSF/barrier hardening, and VFX graphics draw integration (`ENG-011`, `ENG-012`, `ENG-020`)
  - **T3.3-B — GPU-Driven Rendering:** meshlets, indirect drawing, visibility & GPU culling
  - **T3.3-C — Virtualised Geometry:** cluster hierarchies, streaming, residency & fine-grained LOD
  - **T3.3-D — Advanced Lighting:** global illumination, reflections, shadows & optional hardware ray tracing
  - **T3.3-E — Atmosphere & Volumetrics:** clouds, fog, atmospheric scattering & water
  - **T3.3-F — Rendering Optimisation:** temporal rendering, adaptive quality, profiling & scalability

### Post-T3.3 Capability Programmes ([`MASTER_CAPABILITY_ARCHITECTURE.md`](MASTER_CAPABILITY_ARCHITECTURE.md))
- **Advanced Simulation:** fluids, destruction, fire, deformable environments, advanced physical interactions
- **World Systems:** procedural terrain, ecosystems, oceans, vegetation, weather & geological simulation
- **Advanced Characters:** creatures, muscles, facial systems, motion matching & advanced animation
- **Developer Studios:** material graphs, VFX graphs, visual scripting, animation graphs & procedural tools
- **Production Systems:** networking, collaboration, XR, virtual production & advanced profiling

> **Generalisation Principle:** Existing domain implementations stay working without rewrites or renames; interfaces generalise incrementally as engineering design calls for it (e.g., digital human → general character technology, FACS → human facial animation, morph targets → general mesh deformation, retargeting → general skeletal retargeting, hair sim → hair/fur/strand sim, cloth sim → general cloth/deformables, MetaHuman importer → one supported character-import format).
>
> **Milestone vs. Capability Rule:** *Never confuse a completed milestone with a completed engine capability.* [`WORK_TRACKER.md`](WORK_TRACKER.md) records verified milestone gates; [`CAPABILITY_REGISTRY.md`](CAPABILITY_REGISTRY.md) tracks long-term `M0`–`M5` maturity; [`ENGINEERING_ISSUES.md`](ENGINEERING_ISSUES.md) tracks open defects, limits, and hardening.

## 4. Verification Rules

Every completed module must pass before moving to the next item:
- Strict warning-clean build under **GCC** and **Clang**.
- Unit & integration tests passing in **CTest**.
- **ASan + UBSan** clean (zero leaks, zero UB).
- **TSan** clean for concurrent modules.
- Explicit update to [`docs/WORK_TRACKER.md`](WORK_TRACKER.md) (and [`docs/CAPABILITY_REGISTRY.md`](CAPABILITY_REGISTRY.md) / [`docs/ENGINEERING_ISSUES.md`](ENGINEERING_ISSUES.md) when maturity or limits change).
