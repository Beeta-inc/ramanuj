# Unreal Engine 5.9 — Master Technical Benchmark & Competitive Parity Index

> Reference target taxonomy for Ramanuj Engine's long-term competitive roadmap (Edition 0.1, baseline UE 5.9, research cutoff 15 December 2026).

---

## 0. Scope & Honesty Policy

This benchmark maps the 24-volume capability taxonomy of Unreal Engine 5 (5.9 baseline) against Ramanuj Engine's architecture. Every subsystem status must distinguish:

- Verified implementation in Ramanuj source code (`path:line`)
- Partial / prototype implementation
- Planned target release (`v0.1`–`v1.0` or post-1.0 expansion)
- Absent / not applicable

Maturity labels: `PRODUCTION` | `BETA` | `EXPERIMENTAL` | `DEPRECATED` | `ABSENT`.

---

## 1. UE 5.9 Reference Highlights (10 December 2026 Baseline)

- **AI & Editor Automation**: Unreal Assistant, Unreal MCP server, Unreal Canvas, Expanded Python Editor Scripting (3.13.17), Fab MCP Toolset.
- **Animation & Rigging**: MetaHuman Animator automation, Guided Animation plugin, Skeletal Mesh Retain Polygons, Time Posing, Motion Warping improvements.
- **Rendering & World Building**: Gaussian Splats (PLY/SPZ + cluster culling), Nanite simple/complex culling + multi-view ray tracing, GPU Dynamic Wind foliage response.
- **Platforms & XR**: WebAssembly/WebGPU browser target (Experimental), Android OS gestures, OpenXR persistent spatial anchors & render models.
- **Collaboration & Production**: Doodle viewport annotations, Lore open-source VCS plugin, nDisplay in Movie Render Graph, MRG Quick Render & 180° panoramas, Composure passes.

---

## 2. 24-Volume Competitive Feature Index & Ramanuj Target Mapping

| Vol | Domain | Core UE5 Systems | Ramanuj Module / Target | Target Milestone |
|---|---|---|---|---|
| 01 | Engine Foundations & Runtime | Modules, Reflection (`UClass`/`UProperty`), GC/Handles, Task Graph, Tagged Allocators, Pak/IoStore | `src/core/`, `alloc.c`, job system, reflection | `v0.1` (Alloc/CI) -> `v0.5` (Reflection/ECS) |
| 02 | Editor Environment & Authoring | Outliner, Details, Content Browser, Gizmos, Undo/Redo, Modeling Mode, Utility Widgets | `editor/`, Undo/Redo, Transform Gizmos, Content Browser | `v0.5` (Level 3) -> `v0.9` (Browser) |
| 03 | Rendering Architecture | RDG, Handle-based RHI, Deferred/Forward, GPU Scene, Nanite, Lumen, TSR, Path Tracer | `src/render/` (`rhi_v2`, `vulkan/`, `opengl_backend.c`, `bvh.c`) | `v0.1` (RHI v2) -> `v0.3` (HDR/Cull) -> `v0.7` (Cluster LOD) |
| 04 | Lighting, Shadows & GI | Directional/Point/Spot/Sky, CSM, VSM, Lumen GI/Reflections, Volumetric Fog, Sky Atmosphere | HDR, CSM, Clustered Forward, DDGI, Hardware RT, VSM | `v0.3` (CSM/HDR) -> `v0.7` (DDGI/RT/VSM) |
| 05 | Geometry, Meshes & Materials | Static/Skeletal Meshes, LODs/HLOD, Material Graphs, Substrate, PBR, Custom HLSL | `cgltf`, `meshoptimizer`, Material System, Node Material Graph | `v0.3` (glTF/PBR) -> `v0.9` (Mat Graph) |
| 06 | Textures, Image Data & Color | Texture2D/Cube/Array, Virtual Textures, Compression (BC/Basis/KTX2), OCIO, ACES | `stb_image` / `KTX-Software` + Basis Universal, ACES | `v0.3` (KTX2) |
| 07 | Worlds, Levels & Streaming | World Partition, Data Layers, HLOD, Level Instances, Large World Coordinates (LWC) | `.rmjmap`, Sector Streaming Cells, Stable Asset IDs | `v0.3` (IDs) -> `v0.9` (World Streaming) |
| 08 | Landscape, Foliage & Water | Heightfield Sculpting, Edit Layers, Instanced Foliage, Water/Ocean, Dynamic Wind | `map.c` Terrain Heightfield -> Sculpting, Instanced Foliage, Water | `v0.9` -> Post-1.0 |
| 09 | Procedural Content Generation | PCG Graph, Point/Spatial Samplers, Density/Seed Determinism, GPU PCG | Procedural map/terrain hooks -> PCG Graph | Post-1.0 |
| 10 | Gameplay Framework & Actor Model | Actor/Component, GameMode, GAS, Gameplay Tags, Data Assets, SaveGame | `flecs` ECS + Event Bus + Save/Load | `v0.5` |
| 11 | Visual & Gameplay Scripting | Blueprints, VM Bytecode, Debugger, Hot Reload | `Angelscript` or `WAMR` hot-reload text scripting (Visual Scripting post-1.0 / Descope #2) | `v0.5` |
| 12 | C++ / C11 Development & Build | UBT/UHT, Build Configurations, Sanitizers, Automation & Gauntlet Tests | GNU `make` (Debug/Release/ASan/TSan), `ramanuj_tests`, GitHub CI | `v0.1` |
| 13 | Input & Player Interaction | Enhanced Input, Mapping Contexts, Triggers/Modifiers, Gamepad/XR | `platform_linux.c` -> Action/Context Input System | `v0.5` |
| 14 | Animation, Skeletons & Rigging | Skeletons, Blend Spaces, State Machines, IK Rig, Control Rig, Motion Matching | `npc.c` 7-bone skeleton -> GPU Skinning, Anim State Machine, IK | `v0.3` (Skinning) -> `v0.5` (ASM) |
| 15 | Physics, Collision, Cloth & Destruction | Chaos Rigid Bodies, Broadphase, Constraints, Vehicles, Cloth, Fracture | `physics.c` (reference oracle) -> Spatial Broadphase / `Jolt Physics` | `v0.5` (Jolt) -> Post-1.0 (Destruction) |
| 16 | AI, Navigation & Crowd Systems | NavMesh, Behavior Trees, EQS, AI Perception, StateTree, Smart Objects, Mass AI | `npc.c` 4-Layer NPC (LOD0–2, Skeleton/Ragdoll, Perception/LoS, GOAP/Schedule) + NavMesh | `v0.1` (Base) -> `v0.5` (Scripted) |
| 17 | Audio & Sound | Audio Mixer, Spatialization, MetaSounds Graph, Quartz | `miniaudio` integration -> Spatial Audio & DSP Graph | `v0.5` |
| 18 | UI, Slate & Interaction | Slate, UMG Designer, Common UI, HUD, Data Binding | Qt6 Native Dev Panels (Editor) + Runtime HUD / ImGui Overlay | `v0.1` -> `v0.5` |
| 19 | Cinematics & Movie Rendering | Sequencer, Cine Camera, Movie Render Graph, Path Tracer Export | Offline Path Tracer (`bvh.c`) + Camera Rigs (Sequencer Descope #4) | Post-1.0 |
| 20 | Networking & Multiplayer | Client-Server, Replication Graph/Iris, Prediction, Dedicated Server | Out of `v1.0` scope (Descope #3) — Post-1.0 Phase | Post-1.0 |
| 21 | Advanced VFX & Simulation | Niagara CPU/GPU Particles, Ribbons, Fluids, Collision, Simulation Stages | GPU Compute Particle System & VFX Editor | `v0.7`–`v0.9` |
| 22 | Asset Pipelines & Collaboration | Interchange, glTF/USD/FBX, Asset Registry, Cooked Formats, Git/VCS | `cgltf`, `KTX2`, Asset DB, Cooked Format + Dependency Graph | `v0.3` -> `v0.9` |
| 23 | Debugging, Profiling & Testing | Unreal Insights, RenderDoc, Memory Tracking, Automation Tests, Budgets | `Tracy` / Frame Budget Profiler, `alloc.c`, RenderDoc, CI Gates | `v0.1` -> `v0.9` |
| 24 | Platforms, Packaging & XR | Linux, Windows, macOS, Android, WebGPU, OpenXR | Linux Desktop Native (Xlib/Vulkan/GLX) -> Compatibility Matrix | `v0.1`–`v1.0` |
