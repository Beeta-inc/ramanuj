# Ramanuj AN — Capability Registry

**Revision:** 0.1  
**Baseline date:** 29 December 2026  
**Companion to:** [`15_master_capability_architecture.md`](15_master_capability_architecture.md)  
**Purpose:** turn the long-term capability architecture into traceable engineering programmes.

> This is an initial registry, not a replacement for `docs/WORK_TRACKER.md` or `docs/ENGINEERING_ISSUES.md`. Current-state notes were derived from the current `main` branch documentation and engineering ledger. They are not a new source-code audit or a fresh local build. Maturity levels are conservative architecture assessments, not official tracker checkboxes.

## 1. Maturity key

| Level | Meaning | Minimum evidence |
|---|---|---|
| **M0 — Planned** | Capability identified but not yet contracted. | Scope, risks and dependencies documented. |
| **M1 — Contracted** | Public contract and ownership are defined. | API, threading, lifetime, error, serialization and test plan. |
| **M2 — Prototype** | Core algorithm or service works. | Unit tests and known limitations. |
| **M3 — Integrated** | It works with its real runtime consumers. | Cross-module integration and at least one end-to-end test. |
| **M4 — Production workflow** | Developers can use it in a complete editor/runtime workflow. | Real assets, authoring, preview, save/reload, debug and package path. |
| **M5 — Scaled and hardened** | Production scale is demonstrated. | Stress tests, performance budgets, fallback paths and representative hardware validation. |

A system can contain capabilities at different maturity levels. Do not assign a whole subsystem M4 because one feature inside it is M4.

## 2. Capability register

| ID | Capability family | Authoritative owner | Depends on | Public integration surface | Required editor/developer workflow | Current baseline / documented gaps | Initial maturity |
|---|---|---|---|---|---|---|---|
| CAP-001 | Core ABI, memory, math, handles, logging | Core/platform | Platform only | Existing `rmj_core` C11 APIs; `rmj_result`; allocator; generation handles | Project diagnostics, memory tags/budgets, API/version inspection | Strong foundation; strict builds and tests documented. Continue ABI review, platform abstraction and diagnostics hardening. | **M3** |
| CAP-002 | Job system, event bus, runtime scheduler | Jobs/runtime | Core, platform | Existing `rmj_jobs`, `rmj_runtime`, event/fence APIs | Job graph and phase viewer; cancellation and wait diagnostics | Worker pool, DAG, fences, event bus and fixed-step scheduler documented. Need keep all newer async features on the same lifecycle contract. | **M3** |
| CAP-003 | ECS, reflection, serialization, project state | ECS/serialize | Core, memory, jobs where needed | Existing `rmj_ecs`, `rmj_serialize`, reflection, project/scene codecs | Outliner, reflected inspector, change transactions, schema migration, save/load validation | Substantial foundation and editor use. Continue complex migration, malformed-input and structural-churn testing. | **M3** |
| CAP-004 | Asset registry and content pipeline | Asset manager | Core, serialization, jobs, platform | Existing `rmj_assets`, stable asset IDs/handles, importer interfaces | Content browser, import settings, validation report, dependency view, reimport and cook | glTF/GLB base path exists. Multi-primitive scenes, morph weights, broader interchange, texture compression, cooking/cache and provenance remain. | **M2** |
| CAP-005 | World model, scenes and partition streaming | World service | Core, ECS, jobs, assets, serialization | Existing `rmj_world` sector/domain API; target scene/world APIs | World/sector editor, streaming preview, pin/eviction inspection, persistent-delta inspector | Async independent sector domains exist. Terrain payloads, persistent sector deltas and in-flight budget reservation are recorded gaps. | **M2** |
| CAP-006 | Physics and mechanics | Physics service | Core, math, memory; optional world/asset adapters | Existing `rmj_physics` C API and physics handles/events | Body/shape/joint editor, collision view, solver counters, query and stress tools | Rigid bodies, CCD, joints, vehicles, character controller, ragdoll and destruction events documented. Coupled solve/warm-start and wider scale hardening remain. | **M2** |
| CAP-007 | Destruction and damage | Physics reports events; gameplay owns meaning | Physics, gameplay, world, assets, VFX, audio, AI/navigation | Existing destruction event stream; proposed damage/fracture asset contracts | Fracture authoring, damage thresholds, preview, debris budget and persistent-damage controls | Breakable joints and fracture events exist; runtime mesh fracture/debris lifecycle is explicitly delegated to consumers. Build the full cross-system destruction workflow. | **M2** |
| CAP-008 | Animation and motion | Animation service | Core, assets; bridge adapters to physics/ECS/gameplay | Existing `rmj_animation`, animation graph, event and ragdoll bridge APIs | Skeleton viewer, animation graph, state machine, blend-space, IK, retarget and pose debugger | Extensive C11 animation stack and exit demo documented. Motion matching, importer completeness, richer authoring and production character integration remain. | **M3** |
| CAP-009 | AI, navigation and crowds | AI services / gameplay | Core, jobs, world/nav data, animation bridge; physics query adapter | Existing `rmj_ai`, `rmj_ai_runtime`; future ECS/physics adapters | Behaviour/decision graph, navmesh tools, perception and blackboard debugger, crowd visualiser | Navigation, perception, BT, utility, crowd LOD and runtime bridge exist. Geometry/heightfield baking, dynamic tile rebuild and ECS adapter remain. | **M2** |
| CAP-010 | VFX and particle simulation | VFX service; renderer owns GPU resources | Core, jobs, assets; renderer backend adapter | Existing `rmj_vfx` and Vulkan compute backend; render packets and events | Emitter/effect graph, parameter curves, live preview, GPU timing, collision and budget debugger | GPU compute, alive compaction and indirect command generation exist. Graphics-pass integration, async render-graph dispatch, depth/SDF collisions and graph UI remain. | **M2** |
| CAP-011 | Audio and acoustics | Audio service | Core, assets, jobs, platform audio backend; physics query adapter | Existing `rmj_audio` C API, output callback and DSP graph concepts | Mixer/bus graph, sound cue editor, spatial preview, acoustic zones, voice and underrun profiler | WAV decode, DSP, reverb zones and spatialisation documented. Live Linux sink, OGG/FLAC, HRTF and physics occlusion remain. | **M2** |
| CAP-012 | Rendering backend and render graph | Renderer | Core, jobs, assets, immutable render snapshots; platform Vulkan | Existing `rmj_render`, render graph, snapshot and Vulkan backend interfaces | Render graph view, GPU capture, resource/VRAM inspector, pipeline diagnostics | PBR, CSM, allocation and deferred retirement are documented. Swapchain, per-frame attachments, async transfer hardening and modern rendering programme remain. | **M2** |
| CAP-013 | GPU-driven geometry and virtualized rendering | Renderer + asset cooker | Renderer, assets, jobs, world streaming, GPU memory manager | Proposed meshlet/cluster/page interfaces, indirect draw and visibility data | Geometry/LOD inspector, page residency and visibility visualisers, mesh cook settings | T3.3 remains pending. No claim of Nanite-equivalent production implementation yet. | **M0–M1** |
| CAP-014 | Lighting, GI, atmosphere, volumetrics and water rendering | Renderer; simulation owners for water/atmosphere state | Renderer, world, assets, physics/fluid services where applicable | Proposed render features/material contracts and environment parameter data | Lighting/environment editor, volumetric preview, quality-tier and GPU cost display | Basic PBR + CSM baseline. Scalable GI, optional RT, atmosphere, volumetrics and water are future programmes. | **M0–M1** |
| CAP-015 | Digital humans and creature deformation | Human/animation services; renderer owns GPU execution | Assets, animation, physics, VFX, renderer, Sequencer | Existing `rmj_human`, morph/FACS/retarget/secondary-sim contracts; target GPU deformation interface | Character import/validation, facial rig editor, groom editor, skin/eye material preview, cloth/hair debug | CPU algorithms, material parameter validation and shader prototypes exist. GPU skin/morph, strand rendering, eye path, MetaHuman DNA/USD import and authoring UI remain. | **M2** |
| CAP-016 | Sequencer and cinematics | Sequencer service; editor owns authoring transactions | Animation, human, audio, VFX, camera/render, ECS/world | Existing `rmj_sequencer`, `rmj_seq_binder`, `.rseq`, Qt timeline panel | Timeline, curve editor, shot/camera preview, track inspector, undo/redo and render queue | Runtime, binder and timeline exist. Callback wiring, curve editor, viewport preview, Undo/Redo and rendered cutscene demo remain. | **M2** |
| CAP-017 | Gameplay framework and scripting | Gameplay runtime/module host | Core, ECS, reflection, serialization, assets, jobs/events, physics/AI/animation | Existing `rmj_module` C ABI and service vtables; proposed gameplay command/component APIs | Component/prefab authoring, visual logic, debugger, hot-reload and state migration | Module ABI v2 and reload foundation exist. File watcher, ECS pool migration and cascading reload remain. Full gameplay framework/visual scripting is a future programme. | **M2** |
| CAP-018 | Runtime UI, HUD and input workflows | UI/input services | Platform, renderer, assets, reflection, localisation | Proposed `rmj_ui`/input service contracts; names are not yet committed APIs | Widget/layout editor, input mapping, navigation/focus preview, accessibility checks | Qt editor UI exists; a complete runtime UI/HUD and UI authoring system is not yet documented as complete. | **M0–M1** |
| CAP-019 | Developer Studio and domain editors | Editor/tooling layer | Public C APIs, reflection, assets, serialization, render/preview services | Existing Qt6 shell and public `rmj_editor` tooling API | Scene, asset, material, VFX, animation, AI, audio, physics, terrain, UI and graph studios | Shell, Outliner, Content Browser, Inspector and viewport exist. Transform gizmos and most domain-specific studios remain. | **M2** |
| CAP-020 | Profiling, debugging and validation | Core diagnostics plus per-domain tools | All runtime services | Existing logger, allocator/job/render/AI telemetry; proposed common diagnostics schema | Unified CPU/GPU timeline, memory and streaming views, physics/AI/VFX/audio inspectors | Useful subsystem counters and benchmarks exist. Need a unified capture, timeline, budget and diagnostics experience. | **M2** |
| CAP-021 | Networking and multiplayer | Networking service (future) | Core, runtime commands, world, ECS, serialization, physics policy, platform sockets | Proposed versioned transport/replication interfaces; no public API committed | Replication inspector, network simulator, replay and packet profiler | No completed networking programme identified in current plan. Design identity/commands now; implement as a separate staged programme. | **M0** |
| CAP-022 | XR and immersive presentation | Optional platform/render/input modules | Platform, renderer, input, assets, runtime | Proposed backend adapters; no public API committed | XR preview, tracking/input inspector, performance and comfort diagnostics | Future optional programme; must not become a dependency of desktop runtime. | **M0** |
| CAP-023 | Virtual production and multi-display | Cinematic/render/platform tooling | Sequencer, renderer, camera/input, time synchronisation, platform/display | Proposed timecode, camera tracking, lens and display-cluster adapters | Camera calibration, tracked-camera preview, LED/display configuration and sync monitor | Sequencer foundation exists; production tracking, lens calibration, timecode/genlock and multi-display are future programmes. | **M0–M1** |
| CAP-024 | Procedural world, terrain and environment simulation | World/terrain services | World partition, assets, jobs, physics, VFX, renderer, audio/AI adapters | Proposed procedural graph, terrain source and environment-state APIs | Terrain sculpting, erosion, biome/foliage placement, road/river tools, weather preview | World partition exists; terrain payload integration is an open issue. Broad PCG and environmental simulation remain. | **M0–M1** |
| CAP-025 | Fluids, soft bodies and advanced environmental mechanics | Specialist simulation services | Core, jobs, physics contracts, world, renderer/VFX adapters | Proposed separate fluid/deformable solver APIs | Fluid-volume authoring, solver settings, collision visualisation, performance budgets | Secondary PBD cloth/hair prototype exists; broad production fluid and soft-body systems are not yet established. | **M0–M1** |
| CAP-026 | Build, cook, package and deployment | Build/content tooling | Assets, serialization, platform, runtime, module registry | Project/build manifests, cooked asset schema, deployment descriptors | Build profiles, cook queue, package report, dependency and licence audit | CMake/CTest and library install foundation exist. Full game asset cooking, packaging, patching and deployment workflow needs its own programme. | **M1–M2** |
| CAP-027 | Localisation, accessibility and production compliance | UI/content/tooling | UI, assets, audio, input, platform, build tools | Metadata and validation interfaces; no dedicated service committed | Localisation table editor, subtitle/caption preview, accessibility audit and asset provenance report | Not identified as a complete subsystem in current tracker; plan as production toolchain capability. | **M0** |
| CAP-028 | Replay, capture and offline simulation | Runtime/capture services | Runtime scheduler, serialization, jobs, input/commands, renderer/audio optionally | Command/event recording, world snapshots, capture manifests | Timeline capture, deterministic replay, render queue, simulation batch runner | Fixed-step runtime and Sequencer foundations exist; unified replay/capture and reproducibility workflow remains future work. | **M0–M1** |

## 3. Dependency spine

The primary dependency sequence should remain:

```text
Platform
  -> Core / Memory / Math / Handles / Diagnostics
  -> Jobs / Events / Reflection / Serialization / Module Registry
  -> ECS / Scene / Asset Manager / Runtime Scheduler
  -> World Partition / Streaming
  -> Simulation Services (Physics / Animation / AI / Navigation)
  -> Media Services (Renderer / VFX / Audio / UI)
  -> Gameplay Framework / Networking
  -> Developer Studio / Import-Cook-Package Tools
  -> Advanced Production Programmes (Virtual Geometry / GI / Fluids / XR / Virtual Production)
```

This is a dependency guide, not a rule that every later family must wait for every earlier one. Independent modules can progress in parallel once their contracts are stable. Avoid circular build dependencies even when runtime event relationships are bidirectional.

## 4. Cross-system interface map

| Producer | Contract | Consumer examples | Rule |
|---|---|---|---|
| Gameplay | Validated commands and gameplay events | Physics, AI, animation, world, UI | Gameplay requests state changes through owning services. |
| Physics | Contact, trigger, joint-break and fracture events; query results | Gameplay, VFX, audio, AI, navigation | Physics reports mechanics; gameplay decides game meaning. |
| Animation | Evaluated poses, root motion and animation events | Renderer, physics bridge, audio/VFX/gameplay | Pose storage lifetime and ownership must be explicit. |
| AI | Movement/goal/interaction intent | Gameplay, navigation, animation | AI does not directly write physics or renderer internals. |
| World | Sector readiness, world deltas and environment state | Assets, physics, AI, renderer, audio | Per-domain readiness and persistent changes are explicit. |
| Assets | Stable IDs, metadata and CPU payload views | Renderer, animation, human, audio, VFX, editor | Asset manager owns CPU payload lifetime; renderer owns GPU copies. |
| VFX | Effect requests, events and render packets | Renderer, gameplay, physics adapters | GPU simulation and graphics submission follow render-graph contracts. |
| Audio | Voice/bus commands and spatial parameters | Runtime, Sequencer, gameplay, world | Audio has its own sample clock and output-device lifecycle. |
| Sequencer | Time-evaluated property outputs and crossing events | Camera, animation, FACS, audio, VFX, gameplay | Scrubbing must be stateless where possible; events must define seek semantics. |
| Editor | Transactional commands and asset authoring operations | Runtime tooling APIs | No direct private runtime mutation; Undo/Redo is transactional. |
| Renderer | Render snapshots and completion/telemetry | Editor, capture, profiling | Renderer is a consumer of world state, never its authority. |

## 5. Per-capability acceptance template

Every new registry entry or major upgrade must be completed with this record:

```text
Capability ID:
Name:
Owner module:
Maturity target:
Public header / API:
Build target:
Dependencies:
Forbidden dependencies:
Authoritative state:
Inputs / outputs:
Threading and time domain:
Memory / capacity budgets:
Serialization and versioning:
Headless behaviour:
Hardware capability requirements:
Fallbacks:
Editor workflow:
Debug visualisation:
Unit tests:
Integration scenario:
Stress and failure tests:
Performance benchmark:
Known limitations:
Exit evidence:
```

## 6. Immediate focus from this registry

The registry does not change the current agreed sequence:

1. Close the outstanding Sequencer integration and authoring work (CAP-016).
2. Close the Digital Human import, GPU deformation, rendering and authoring workflow (CAP-015), including its animation/asset dependencies (CAP-004/CAP-008/CAP-012).
3. Complete the current runtime integration spine: swapchain/render path, VFX graphics pass, audio output, world persistence/terrain links, AI adapters and editor workflows.
4. Then execute T3.3 as the dedicated GPU-driven rendering and scalability programme (CAP-013/CAP-014).
5. Expand the rest of the capability map in dependency order, preserving the destination rather than shrinking it.

## 7. Registry maintenance rules

- The master capability architecture defines the destination.
- This registry defines ownership, dependencies, maturity and workflows.
- `docs/WORK_TRACKER.md` remains the source of concrete milestone deliverables and verified completion.
- `docs/ENGINEERING_ISSUES.md` remains the source of confirmed bugs, debt, hardening gaps and regression requirements.
- Each capability must link to one or more tracker tasks and issue IDs when implementation begins.
- Do not mark a capability M3+ without an end-to-end integration proof.
- Do not mark a capability M4 without a usable developer workflow.
- Do not mark a capability M5 without benchmark, stress, fallback and hardware evidence.
- Keep the registry honest: distinguish implemented, prototype, integrated, production workflow and future scope.
