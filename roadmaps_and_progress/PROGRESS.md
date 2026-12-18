# Ramanuj Engine — Master Progress Tracker

> Auto-generated summary from [`progress.json`](progress.json) + live codebase checks via `make progress`.

## Live Codebase Telemetry

- **Baseline (commit `442d502`)**: 8,750 LOC across 31 files
- **Current Workspace**: 31,271 LOC across 70 C/C++ source & header files
- **Bare `malloc`/`calloc`/`realloc` calls outside `src/core/alloc.c`**: `0`

## Capability Scorecard (0–5 Rubric)

| Strip | Current | Target | Notes |
|---|---|---|---|
| Renderer Fidelity | 4 / 5 | 5 / 5 | Vulkan/OpenGL RHI v2 parity (<=0.36/255), HDR RGBA16F+ACES, 4-cascade CSM, per-point-light 6x4 shadow atlas, cofactor normals, multi-tex PBR (albedo/normal/MR/AO/emissive), 7-bone GPU skinning, GGX NEE+refraction PT |
| Editor Tooling | 4 / 5 | 5 / 5 | Qt6 UE5-Style Studio: true mesh wireframe, World/Local & XY/XZ/YZ gizmos, Alt+LMB orbit & MMB pan, Material/Texture/UV/Transmission/Shadow Inspector, .obj/.glb import + LOD, differential Outliner, asset Content Drawer, PIE rollback |
| Asset Pipeline | 3 / 5 | 5 / 5 | .rmjmap v2 + MSH1 custom mesh chunk, PNG/TGA/BMP/PPM disk textures + procedural presets, native C11 .obj & .glb/.gltf importers + vertex-cache FIFO opt + spatial LOD + 7-bone biped; KTX2/Basis remaining |
| Scripting Gameplay | 2 / 5 | 5 / 5 | C ABI + 4-layer NPC GOAP with 7-bone articulated skinning & ragdoll; needs ECS with reflection + hot-reload script VM |
| Cross Cutting | 4 / 5 | 5 / 5 | CI, sanitizers (ASan/TSan), -Werror, tagged host allocator, hierarchical frame profiler & live shader hot-reload |

## Automated Gate 0.1 Checks

- [x] **Portable Makefile (no personal paths)** (`PASS`)
- [x] **Strict -Werror + ASan/TSan targets** (`PASS`)
- [x] **GitHub Actions CI (.github/workflows/ci.yml)** (`PASS`)
- [x] **Split Vulkan backend (src/render/vulkan/)** (`PASS`)
- [x] **RHI v2 handles & Vulkan/GL conformance test** (`PASS`)
- [x] **Zero bare malloc/calloc outside alloc.c** (`PASS`)
- [x] **Live shader watcher in src/** (`PASS`)

## Six-Year Program Summary

| Year | Release | Theme | Done / Total Hours | Progress |
|---|---|---|---|---|
| Y1 | `0.1` | Platform & Iteration Loop | 750 / 1000 h | 75.0% |
| Y2 | `0.3` | Render Targets, Lighting & External Content | 920 / 1100 h | 83.6% |
| Y3 | `0.5` | Buildable Game Framework & Editor Level 3 | 200 / 1100 h | 18.2% |
| Y4 | `0.7` | Modern Visuals, Dynamic GI & Advanced VFX | 0 / 1000 h | 0.0% |
| Y5 | `0.9` | Content at Scale, Material Graphs & Streaming | 0 / 800 h | 0.0% |
| Y6 | `1.0` | Release, Hardware Matrix & Documentation | 0 / 400 h | 0.0% |

**Overall Program Completion**: **1870 / 5400 h (34.6%)** | In Progress: 0 h

## Detailed Breakdown

### Y1 — `v0.1`: Platform & Iteration Loop (750/1000 h)

| ID | Phase | Deliverable | Est. Hours | Status |
|---|---|---|---|---|
| `Y1-Q1-1` | Q1 | Portable Makefile (pkg-config Qt6 libexecdir, PATH python3) | 10 h | ✅ DONE |
| `Y1-Q1-2` | Q1 | Strict compiler flags (-Werror), debug/release/asan/tsan targets | 30 h | ✅ DONE |
| `Y1-Q1-3` | Q1 | GitHub Actions CI (.github/workflows/ci.yml) under Xvfb | 40 h | ✅ DONE |
| `Y1-Q1-4` | Q1 | README reality alignment & progress tracking infrastructure | 40 h | ✅ DONE |
| `Y1-Q2-1` | Q2 | Split vulkan_backend.c into src/render/vulkan/ (device, swapchain, pipeline, descriptor, raytracing) | 140 h | ✅ DONE |
| `Y1-Q2-2` | Q2 | Adopt GPU memory suballocator (VMA) replacing raw vkAllocateMemory | 60 h | ✅ DONE |
| `Y1-Q3-1` | Q3 | RHI v2 handle-based resources (buffers, textures, pipelines, materials, command lists) | 130 h | ✅ DONE |
| `Y1-Q3-2` | Q3 | Vulkan vs OpenGL conformance test suite | 50 h | ✅ DONE |
| `Y1-Q4-1` | Q4 | Runtime GLSL shader compilation & live hot-reload watcher on shaders/ | 120 h | ✅ DONE |
| `Y1-Q4-2` | Q4 | Frame profiler (Tracy / built-in zones) & frame-budget accounting | 70 h | ✅ DONE |
| `Y1-Q4-3` | Q4 | Unified tagged host allocator (src/core/alloc.c / mimalloc) | 60 h | ✅ DONE |
| `Y1-BUF` | Buffer | Year 1 regression & profiling buffer | 250 h | ⬜ TODO |

### Y2 — `v0.3`: Render Targets, Lighting & External Content (920/1100 h)

| ID | Phase | Deliverable | Est. Hours | Status |
|---|---|---|---|---|
| `Y2-H1-1` | H1 | HDR framebuffer & tonemapping in raster path | 120 h | ✅ DONE |
| `Y2-H1-2` | H1 | Cascaded Shadow Maps (CSM) & Per-Point-Light 6-Face Shadow Atlas | 150 h | ✅ DONE |
| `Y2-H1-3` | H1 | Frustum & occlusion culling | 120 h | ✅ DONE |
| `Y2-H1-4` | H1 | Clustered forward shading, Multi-Texture PBR & GGX Path Tracer | 160 h | ✅ DONE |
| `Y2-H2-1` | H2 | Native C11 .obj/.glb/.gltf mesh import, FIFO vertex-cache opt & spatial LOD | 180 h | ✅ DONE |
| `Y2-H2-2` | H2 | GPU compressed textures (KTX2 / Basis Universal) & stable Asset IDs | 180 h | ⬜ TODO |
| `Y2-H2-3` | H2 | GPU skinning (128-bone UBO, 7-bone NPC biped, BVH & shadow skinning) | 190 h | ✅ DONE |

### Y3 — `v0.5`: Buildable Game Framework & Editor Level 3 (200/1100 h)

| ID | Phase | Deliverable | Est. Hours | Status |
|---|---|---|---|---|
| `Y3-H1-1` | H1 | ECS with reflection (flecs) + migrate map entities & NPC layers | 300 h | ⬜ TODO |
| `Y3-H1-2` | H1 | Event system & hot-reload embedded scripting (Angelscript / WAMR) | 250 h | ⬜ TODO |
| `Y3-H2-1` | H2 | Jolt Physics behind rmj_physics_* + spatial broadphase | 200 h | ⬜ TODO |
| `Y3-H2-2` | H2 | Audio (miniaudio) & animation state machine | 150 h | ⬜ TODO |
| `Y3-H2-3` | H2 | Editor Level 3: Undo/Redo stack, 3D Transform Gizmos, PIE rollback | 200 h | ✅ DONE |

### Y4 — `v0.7`: Modern Visuals, Dynamic GI & Advanced VFX (0/1000 h)

| ID | Phase | Deliverable | Est. Hours | Status |
|---|---|---|---|---|
| `Y4-H1-1` | H1 | Virtualized geometry (Cluster LOD on meshoptimizer + GPU indirect draw) | 500 h | ⬜ TODO |
| `Y4-H2-1` | H2 | DDGI dynamic global illumination & reflections | 250 h | ⬜ TODO |
| `Y4-H2-2` | H2 | Hardware RT shaders consuming BLAS/TLAS + Virtual Shadow Maps + Async Compute | 250 h | ⬜ TODO |

### Y5 — `v0.9`: Content at Scale, Material Graphs & Streaming (0/800 h)

| ID | Phase | Deliverable | Est. Hours | Status |
|---|---|---|---|---|
| `Y5-H1-1` | H1 | Content browser, drag-and-drop import, node material graph, GPU VFX/particles, plugin API | 400 h | ⬜ TODO |
| `Y5-H2-1` | H2 | Cooked binary asset format, dependency graph, world streaming cells, CI memory/perf budgets | 400 h | ⬜ TODO |

### Y6 — `v1.0`: Release, Hardware Matrix & Documentation (0/400 h)

| ID | Phase | Deliverable | Est. Hours | Status |
|---|---|---|---|---|
| `Y6-S1` | H1 | Public API freeze, header docs, 3 sample projects, 3-vendor GPU matrix, packaging, crash reporting | 250 h | ⬜ TODO |
| `Y6-BUF` | H2 | Stabilisation & cross-driver QA buffer | 150 h | ⬜ TODO |

