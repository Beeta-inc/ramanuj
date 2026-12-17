# Unreal Engine 5.9 — Master Technical Benchmark & Competitive Parity Index

> Reference target taxonomy for Ramanuj Engine's long-term competitive roadmap (**Edition 0.2**, baseline UE 5.9, research cutoff **17 December 2026**).
>
> **Architectural Boundary**: Although the UE 5.9 encyclopedia documents Unreal's Python Editor Scripting, Blueprints, and third-party plugins, **Ramanuj Engine is strictly native C11 + Qt6 C++ + Vulkan / OpenGL (built with GNU `make`)**. Python is used strictly for offline build/code-gen tooling (`tools/`), never as an engine or editor runtime dependency.

---

## 0. Scope, Honesty Policy & Terminology Guardrails

This benchmark maps the 24-volume capability taxonomy and Sections `A–S` workflow model of Unreal Engine 5 (5.9 baseline, announced 10 December 2026) against Ramanuj Engine's architecture. Every subsystem status must distinguish:

- **Verified implementation in Ramanuj source code** (`path:line`)
- **Partial / prototype implementation**
- **Planned target release** (`v0.1`–`v1.0` or post-1.0 expansion)
- **Absent / out-of-scope**

Maturity labels: `PRODUCTION` | `BETA` | `EXPERIMENTAL` | `DEPRECATED` | `REMOVED` | `EXTERNAL` | `UNKNOWN`.

Key architectural distinctions enforced across all milestones:

- **Engine vs Editor**: `libramanuj.a` (`include/ramanuj/engine.h`) is the runtime engine; `editor/` (`ramanuj_designer`) is a separate Qt6 authoring shell consuming the C ABI.
- **Asset vs Runtime Object**: Persistent content on disk (`.rmjmap`, meshes, textures, materials) must have stable asset IDs and import metadata separate from live simulation state.
- **Rendering Feature vs Backend Path**: Vulkan and OpenGL 3.3 Core must implement the same RHI v2 contract and visual parity (`test_rhi_v2_conformance`), rather than drifting into unequal codepaths.
- **Supported vs Possible**: A feature only earns a parity level when covered by automated tests in `make test` and representative runs, not by header stubs alone.

---

## 1. UE 5.9 Reference Highlights (10–17 December 2026 Baseline)

- **AI & Editor Automation**: Unreal Assistant, Unreal MCP server (`EXPERIMENTAL`), Unreal Canvas (`EXPERIMENTAL`), Expanded Python Editor Scripting (`3.13.17`), Fab MCP Toolset. *(Ramanuj analogue: expose clean headless/CLI/IPC inspection on top of `engine.h` rather than embedding Python or generative AI).*
- **Animation & Rigging**: MetaHuman Animator automation, Guided Animation (`GaiA`, `EXPERIMENTAL`), Unreal Animation Framework (`EXPERIMENTAL`), Skeletal Mesh Retain Polygons, Time Posing, Motion Warping updates.
- **Rendering & World Building**: Gaussian Splats (`PLY`/`SPZ` + cluster culling, `EXPERIMENTAL`), Nanite simple/complex culling + multi-view ray tracing, GPU Dynamic Wind (`EXPERIMENTAL`), Zen Storage Server / Cloud DDC cache migration.
- **Production & Cinematics**: nDisplay in Movie Render Graph (`BETA`), Movie Render Graph PSD multilayer plugin (initial Windows-only) & 180° panoramas, Composure (`BETA`) live PIE editing & 2D gizmo.
- **Collaboration & Platforms**: Doodle viewport annotations (`EXPERIMENTAL`), Lore VCS (`EXPERIMENTAL`), WebAssembly/WebGPU browser target (`EXPERIMENTAL`, C++ source build + mobile renderer), Android OS gestures, OpenXR persistent spatial anchors (`BETA`) & render models (`EXPERIMENTAL`).

---

## 2. 24-Volume Competitive Feature Index & Ramanuj Target Mapping

| Vol | Domain | Core UE 5.9 Systems | Ramanuj Module / Target | Target Milestone |
|---|---|---|---|---|
| 01 | Engine Foundations & Runtime | Modules, Reflection (`UClass`/`FProperty`), GC/Handles, Task Graph, Tagged Allocators, Pak/IoStore, Zen DDC | `src/core/` (`alloc.c`, `arena.c`, `profiler.c`), job system, ECS/reflection | `v0.1` (Alloc/CI) -> `v0.5` (Reflection/ECS) |
| 02 | Editor Environment & Authoring | Outliner, Details, Content Browser/Drawer, Gizmos, Undo/Redo, Modeling Mode, Utility Widgets | `editor/` (`MainWindow`, `ViewportWidget`, `EditorCommands`), Material/Texture Inspector, Content Browser | `v0.5` (Level 3+) -> `v0.9` (Browser) |
| 03 | Rendering Architecture | RDG, Handle-based RHI, Deferred/Forward, GPU Scene, Nanite, Lumen, TSR, Path Tracer | `src/render/` (`rhi.c`, `vulkan/`, `opengl_backend.c`, `bvh.c`, `culling.c`) | `v0.1` (RHI v2) -> `v0.3` (HDR/Cull/Parity) -> `v0.7` (Cluster LOD) |
| 04 | Lighting, Shadows & GI | Directional/Point/Spot/Sky, CSM, Omni Point Shadows, VSM, Lumen GI/Reflections, Sky Atmosphere | HDR `RGBA16F`, 4-Cascade CSM, Omni Point-Light Shadows, Clustered Forward, DDGI, HW RT, VSM | `v0.3` (CSM/Point Shadows/HDR) -> `v0.7` (DDGI/RT/VSM) |
| 05 | Geometry, Meshes & Materials | Static/Skeletal Meshes, LODs/HLOD, Material Graphs, Substrate, PBR, Custom HLSL | Procedural + glTF/OBJ import, `meshoptimizer`, Multi-Texture PBR, Transmission/IOR, Node Graph | `v0.3` (Mesh/PBR) -> `v0.9` (Mat Graph) |
| 06 | Textures, Image Data & Color | Texture2D/Cube/Array, Virtual Textures, Compression (BC/Basis/KTX2), OCIO, ACES | Procedural + Disk PBR Textures (Albedo/Normal/MR/AO/Emissive), `KTX2`/Basis, ACES | `v0.3` (Textures/KTX2) |
| 07 | Worlds, Levels & Streaming | World Partition, Data Layers, OFPA, HLOD, Level Instances, Large World Coordinates (LWC) | `.rmjmap`, Stable Asset IDs, Sector Streaming Cells | `v0.3` (IDs) -> `v0.9` (World Streaming) |
| 08 | Landscape, Foliage & Water | Heightfield Sculpting, Edit Layers, Instanced Foliage, Water/Ocean, Dynamic Wind | `map.c` Terrain Heightfield -> Sculpting, Instanced Foliage, Water | `v0.9` -> Post-1.0 |
| 09 | Procedural Content Generation | PCG Graph, Point/Spatial Samplers, Density/Seed Determinism, GPU PCG | Procedural map/terrain & PBR texture generators -> PCG Graph | Post-1.0 |
| 10 | Gameplay Framework & Actor Model | Actor/Component, GameMode, GAS, Gameplay Tags, Data Assets, SaveGame | `flecs` ECS + Event Bus + Save/Load | `v0.5` |
| 11 | Visual & Gameplay Scripting | Blueprints, VM Bytecode, Debugger, Hot Reload | Native C11 / hot-reloadable script VM (Visual Scripting post-1.0 / Descope #2) | `v0.5` |
| 12 | C++ / C11 Development & Build | UBT/UHT, Build Configurations, Sanitizers, Automation & Gauntlet Tests | GNU `make` (Debug/Release/ASan/TSan, `-Werror`), `ramanuj_tests`, GitHub CI | `v0.1` |
| 13 | Input & Player Interaction | Enhanced Input, Mapping Contexts, Triggers/Modifiers, Gamepad/XR | `platform_linux.c` -> Action/Context Input System | `v0.5` |
| 14 | Animation, Skeletons & Rigging | Skeletons, Blend Spaces, State Machines, IK Rig, Control Rig, Motion Matching, UAF | `npc.c` 7-bone skeleton -> Vertex Bone Weights, GPU Skinning, Anim State Machine, IK | `v0.3` (Skinning) -> `v0.5` (ASM) |
| 15 | Physics, Collision, Cloth & Destruction | Chaos Rigid Bodies, Broadphase, Constraints, Vehicles, Cloth, Fracture | `physics.c` (reference oracle) -> Spatial Broadphase / `Jolt Physics` | `v0.5` (Jolt) -> Post-1.0 (Destruction) |
| 16 | AI, Navigation & Crowd Systems | NavMesh, Behavior Trees, EQS, AI Perception, StateTree, Smart Objects, Mass AI | `npc.c` 4-Layer NPC (LOD0–2, Skeleton/Ragdoll, Perception/LoS, GOAP/Schedule) + NavMesh | `v0.1` (Base) -> `v0.5` (Scripted) |
| 17 | Audio & Sound | Audio Mixer, Spatialization, MetaSounds Graph, Quartz | `miniaudio` integration -> Spatial Audio & DSP Graph | `v0.5` |
| 18 | UI, Slate & Interaction | Slate, UMG Designer, Common UI, HUD, Data Binding / MVVM | Qt6 Native Studio (`editor/`) + Runtime HUD / Overlay | `v0.1` -> `v0.5` |
| 19 | Cinematics & Movie Rendering | Sequencer, Cine Camera, Movie Render Graph, Path Tracer Export | Offline/Interactive Path Tracer (`bvh.c`) + Camera Rigs (Sequencer Descope #4) | Post-1.0 |
| 20 | Networking & Multiplayer | Client-Server, Replication Graph/Iris, Prediction, Dedicated Server | Out of `v1.0` scope (Descope #3) — Post-1.0 Phase | Post-1.0 |
| 21 | Advanced VFX & Simulation | Niagara CPU/GPU Particles, Ribbons, Fluids, Collision, Simulation Stages | GPU Compute Particle System & VFX Editor | `v0.7`–`v0.9` |
| 22 | Asset Pipelines & Collaboration | Interchange, glTF/USD/FBX, Asset Registry, Cooked Formats, Git/VCS/Lore | `glTF`/OBJ/Image Importers, `KTX2`, Asset DB, Cooked Format + Dependency Graph | `v0.3` -> `v0.9` |
| 23 | Debugging, Profiling & Testing | Unreal Insights, RenderDoc, Memory Tracking, Automation Tests, Budgets | `profiler.c` / Tracy, `alloc.c`, RenderDoc, Vulkan/GL Conformance & CI Gates | `v0.1` -> `v0.9` |
| 24 | Platforms, Packaging & XR | Linux, Windows, macOS, Android, WebGPU, OpenXR | Linux Desktop Native (Xlib/Vulkan/GLX) -> Multi-Vendor GPU Compatibility Matrix | `v0.1`–`v1.0` |

---

## 3. Cross-Cutting Standards Adopted from Encyclopedia Edition 0.2 (`Sections P, Q, R`)

### 3.1 Security, Asset Provenance & Trust Boundaries (`Section P` & `Q4`)
- **Untrusted Input Hardening (`P3`)**: All binary and external loaders (`.rmjmap`, future `glTF`/`.glb`, image/KTX2 decoders, shader files) must validate magic numbers, bounds, buffer sizes, and index ranges before allocating or indexing memory (`-fsanitize=address,undefined` gated in CI).
- **Plugin & Script Sandboxing (`P2`)**: Future scripting/plugin surfaces (`v0.5`/`v0.9`) must separate runtime-safe gameplay hooks from editor/filesystem privileges.
- **No Secret Leakage (`P1`, `P4`)**: Configuration and cooked maps never store host-specific paths or credentials.

### 3.2 Native Editor Automation Surface (`Section Q` Adapted to C11/Qt6)
- Rather than embedding Python or generative AI (`Q1–Q3`), Ramanuj keeps headless/scriptable automation deterministic through the `engine.h` C ABI, `--headless` CLI flags, and `--smoke-test` UI verification, making automated inspection and regression testing fast and reproducible.

### 3.3 End-to-End Production Acceptance Loops (`Section R`)
Milestone gates should be validated not only by isolated unit assertions, but by complete cross-system loops modeled on `R1–R5`:
- **`R1` Environment Loop (`v0.3` Target)**: Import/place geometry + terrain -> assign multi-texture PBR materials -> light with directional CSM sun + shadow-casting point lights + HDR tonemap -> verify both Raster (Vulkan & OpenGL) and Raytrace/Path Trace modes produce consistent lit/shadowed output.
- **`R3` Spatial Audio & Simulation Loop (`v0.5` Target)**: Rigid-body physics + multi-layer NPC cognition + animation + spatialized audio running within the `16.67 ms` (`60 FPS`) frame budget (`O1`).
