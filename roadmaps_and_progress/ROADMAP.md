# Ramanuj Engine — Six-Year Program to v1.0

> What to do about it, in what order, and what to cut when a year slips. Sections 6–11 of the combined report; the audit behind them is in [`AUDIT.md`](AUDIT.md).

| Field | Detail |
|---|---|
| **Repository** | `github.com/beeta-inc/ramanuj` |
| **Audited commit** | `442d502` — "initial setup", 15 December 2026 |
| **Baseline size** | 8,750 lines of C11 and C++ across 31 source files |
| **Prepared for** | Noywrit Bhowmik, sole developer |
| **Report date** | 16 December 2026 |
| **Target** | First version, v1.0, at the end of Year 6 |
| **Working budget** | 30 productive hours per week, 48 weeks per year |

---

## 6. The six-year program

### 6.1 Capacity budget

```text
30 h/week × 48 weeks × 6 years = 8,640 hours total
40% reserved for maintenance, triage and rework  − 3,456 hours
                                          = 5,184 hours of new capability
```

The program below totals 5,400 hours: 216 hours over budget, about 4%. That overrun is inside the error bars of these estimates and is covered by the first step of the descope ladder.

| Year | New-capability hours | Release | Theme |
|---|---|---|---|
| Y1 | 1,000 | 0.1 | Platform: make the build portable, split the Vulkan backend, give the RHI a real contract, make shaders editable, add CI and a profiler |
| Y2 | 1,100 | 0.3 | It looks like a game: HDR, shadows, culling, imported glTF, GPU textures, skinned characters |
| Y3 | 1,100 | 0.5 | A game is buildable: ECS with reflection, embedded scripting, Jolt, audio, animation, editor Level 3 |
| Y4 | 1,000 | 0.7 | Modern visuals: virtualized geometry, dynamic GI, hardware RT in-frame, virtual shadow maps |
| Y5 | 800 | 0.9 | Content at scale: content browser, material graphs, cooked assets, world streaming, budget enforcement |
| Y6 | 400 | 1.0 | Release: API freeze, docs, samples, hardware matrix, packaging, crash reporting |

### 6.2 Release ladder

| Version | End of | Must be true |
|---|---|---|
| 0.1 | Y1 | A fresh machine builds it without editing a path; CI is green on both backends; shaders reload without a rebuild; Tracy captures a frame; no bare allocation outside the allocator |
| 0.3 | Y2 | An imported glTF scene with skinned characters and shadowed, HDR-tonemapped lighting holds 60 fps at 1080p on the reference GPU |
| 0.5 | Y3 | A playable vertical slice built only with engine features, with scripted NPC behaviour, animation and audio, covered by `make test` |
| 0.7 | Y4 | One million drawn triangles with dynamic GI at 30 fps at 1080p on the reference mid-range GPU, enforced in CI |
| 0.9 | Y5 | An outside contributor imports an asset, authors a material graph and streams a two-kilometre world without touching C |
| 1.0 | Y6 | Three sample projects build and run from a clean checkout on three GPU vendors; API documented; no known blockers |

### 6.3 Year 1 — Platform (0.1), 1,000 hours

- **Q1 — Portable build, gated (about 120 h).** Fix `MOC` at `Makefile:5` to derive from `pkg-config --variable=libexecdir Qt6Core`; fix the shader generator path at `Makefile:69-70`; add `-Werror`, separate debug and release variants, and address and thread sanitizer targets; add a GitHub Actions workflow that builds and runs `make test` under Xvfb on `ubuntu-latest`. Exit: a clean clone builds on a machine that has never seen this project.
- **Q2 — Split the Vulkan backend (about 200 h).** Break `vulkan_backend.c` into `src/render/vulkan/` units — device, swapchain, pipeline, descriptor, ray tracing — each under 400 lines, with a private header. Adopt VulkanMemoryAllocator and delete the raw `vkAllocateMemory` calls at `:154` and `:197`. Exit: the five units compile independently and `make test` still passes both backends headless.
- **Q3 — RHI v2 (about 180 h).** Replace the per-frame scene description at `rhi.h:65-80` with handle-based resources: buffers, textures, pipelines, materials created once and referenced by handle. Add a conformance test that renders one scene through both backends and compares the output. Exit: the OpenGL and Vulkan paths are held to one contract by a test rather than by hope.
- **Q4 — Shader pipeline, profiler, allocator (about 250 h).** Compile GLSL at build time with `shaderc` (or runtime compiler), and watch `shaders/` at runtime to recompile on save. Integrate Tracy / internal frame profiler. Give `rmj_engine_stats` (`engine.c:351`) a frame budget to compare against. Adopt `mimalloc` / tagged allocator and route the bare `malloc`/`calloc` calls through `src/core/alloc.c`. Exit: editing `shaders/raster.frag` changes the frame within two seconds.
- **Buffer (about 250 h).** Regressions, frame-time surprises, and parts of Q1–Q4 that take longer than planned.

> **Gate 0.1 — end of Year 1**: Pass if a fresh Ubuntu checkout runs `make -j` without editing a single path; CI is green with both backends tested headless; editing `shaders/raster.frag` changes the rendered frame within two seconds without a rebuild; profiler captures a frame with named zones; `grep -rE 'malloc\(|calloc\(' src/` returns nothing outside `src/core/alloc.c`.

### 6.4 Year 2 — It looks like a game (0.3), 1,100 hours

- **H1 — Render targets and lighting (about 550 h).** HDR framebuffer with tonemapping in the raster path, cascaded shadow maps, frustum and occlusion culling, clustered forward shading, multi-texture PBR materials (normal maps, roughness/metallic, parameter block).
- **H2 — Assets and skinning (about 550 h).** Import glTF with `cgltf`, `meshoptimizer` for LOD generation and vertex-fetch optimization, `KTX2`/`Basis` textures, stable asset IDs replacing 32-byte names, async loading, `rmj_vertex` bone indices/weights + GPU skinning for NPCs.

> **Gate 0.3 — end of Year 2**: glTF scene with skinned characters, imported textures, multiple materials, shadows, and HDR tonemapping holds 60 fps @ 1080p on the reference GPU.

### 6.5 Year 3 — A game is buildable (0.5), 1,100 hours

- **H1 — Gameplay framework (about 550 h).** Adopt `flecs` (or C11 component model with reflection), migrate map entities & NPCs, add event system, embed `Angelscript` or `WAMR` for hot-reloadable gameplay modules.
- **H2 — Mature subsystems and editor Level 3 (about 550 h).** Adopt `Jolt` behind `rmj_physics_*`, add `miniaudio`, animation state machine, undo/redo command stack, transform gizmos, and play-in-editor with state rollback.

> **Gate 0.5 — end of Year 3**: Playable vertical slice with scripted NPC cognition, skinned animation, audio, and physics, covered by `make test`, importing only `engine.h`.

### 6.6 Year 4 — Modern visuals (0.7), 1,000 hours

- **H1 — Virtualized geometry (about 500 h).** Cluster LOD built on `meshoptimizer`, GPU-driven indirect draw path, GPU scene graph.
- **H2 — Light and shadow (about 500 h).** DDGI-class dynamic global illumination with reflections, real hardware ray-tracing shaders consuming BLAS/TLAS, virtual shadow maps, async compute for GI and culling, advanced VFX particle/fluid foundation.

> **Gate 0.7 — end of Year 4**: Over 1M drawn triangles with dynamic GI holds 30 fps @ 1080p on the reference mid-range GPU, enforced in CI.

### 6.7 Year 5 — Content at scale (0.9), 800 hours

- **H1 — Authoring (about 400 h).** Content browser, drag-and-drop import UI, node-graph material authoring, plugin surface, VFX/Niagara-style GPU particle editor.
- **H2 — Pipeline and enforcement (about 400 h).** Cooked binary asset format with dependency graph and incremental rebuilds, world streaming cells, CI frame/CPU/GPU memory budget enforcement, soak tests, automated asset validation.

> **Gate 0.9 — end of Year 5**: External user imports an asset, builds a material graph, and streams a 2 km world without touching C.

### 6.8 Year 6 — Release (1.0), 400 hours

- **Stabilise (about 250 h).** Freeze public API & stability guarantees, document every public header, 3 sample projects, hardware compatibility matrix (NVIDIA, AMD, Intel, Mesa RADV + lavapipe), packaging, crash reporting, final performance pass.
- **Buffer (about 150 h).** Cross-driver bug fixing and polish.

---

## 7. Descope ladder

Cut only in this strict order if a gate slips:

1. Editor polish (150–200 h)
2. Visual scripting (keep text scripting, ~400 h)
3. Networking and replication (out of 1.0 scope, ~600 h)
4. Sequencer and timeline tooling (~250 h)
5. Hardware ray tracing (keep software GI, ~300 h)
6. Virtual shadow maps (fall back to cascaded shadow maps, ~200 h)
7. Full virtualized geometry (fall back to automatic `meshoptimizer` LOD chains, ~400 h)

> **Never cut**: CI & test suite, shader hot reload, profiler, asset pipeline, and Vulkan/OpenGL backend parity.

---

## 8. Build-vs-adopt register

| Capability | Decision | Library | License | Cost & Note |
|---|---|---|---|---|
| GPU memory | Adopt | VulkanMemoryAllocator | MIT | 1–2 weeks |
| Host allocator | Adopt | mimalloc / tagged allocator | MIT | 3–5 days |
| Physics | Adopt | Jolt Physics | MIT | 4–6 weeks behind `rmj_physics_*` |
| Mesh processing & LOD | Adopt | meshoptimizer | MIT | 3–4 weeks |
| Texture compression | Adopt | KTX-Software + Basis Universal | Apache-2.0 | 2–3 weeks |
| glTF import | Adopt | cgltf | MIT | 1 week |
| ECS | Adopt | flecs | MIT | 3–4 weeks |
| Scripting | Adopt | Angelscript or WAMR | zlib / Apache-2.0 | 5–8 weeks |
| Debug UI & overlays | Adopt | Dear ImGui / Qt6 | MIT / LGPL | 1 week |
| Profiling | Adopt | Tracy | BSD-3 | 3–5 days |
| Audio | Adopt | miniaudio | Public domain | 1–2 weeks |
| Upscaling | Adopt | AMD FidelityFX FSR | MIT | 3–4 weeks |
| Dynamic GI | Adapt | DDGI reference design | — | 8–12 weeks |
| Virtualized geometry | Build | on meshoptimizer | — | 10–16 weeks |
| Shader compilation & hot reload | Build | on shaderc/glslang | — | 3–4 weeks |
| Window & input | Keep Xlib | — | — | Revisit only if Wayland mandatory |
| Build system | Keep GNU make | — | — | Zero CMake |
| CPU path tracer | Keep, demote | — | — | Offline / reference tool from Y4 |

---

## 9. Anti-roadmap

- Rewriting in C++ now
- Visual scripting before ECS with reflection
- Writing a production physics engine or scripting VM from scratch
- Multi-platform support (Windows/macOS) before Linux is solid
- GPU-driven rendering before culling exists
- Migrating to CMake in Year 1
- Editor theming/polish before authoring tools
- Networking for 1.0
- Chasing Nanite/Lumen names instead of practical capability

---

## 10. Re-audit triggers

- A year gate is passed or missed (scheduled annual trigger)
- A second developer or contractor joins
- A new backend, platform, or GPU vendor enters the matrix
- Frame budget missed by >30% across two consecutive milestones
- Source lines double from the 8,750-LOC baseline
- Weekly available hours change from 30

---

## 11. Open questions for the owner

1. Is the real-time renderer or the path tracer the primary product?
2. Is Ramanuj for you alone, or for other people?
3. Who authors the art (external DCC/Blender import vs in-engine modeling)?
4. What is the reference GPU for 0.3–1.0 frame-time gates?
5. Is Linux-only final?
6. Is 30 productive hours a week real?
