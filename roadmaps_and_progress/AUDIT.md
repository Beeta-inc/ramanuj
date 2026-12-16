# Ramanuj Engine — Code Audit

> What the code is today, with evidence. Sections 1–5 of the combined report; the program continues in [`ROADMAP.md`](ROADMAP.md).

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

## 1. Verdict

- Ramanuj is a real foundation, not a demo: 8,750 lines of C11 and Qt6 that builds with GNU make, runs Vulkan and OpenGL headless in one test binary, and shares a clean C ABI between the runtime and the editor.
- The renderer is a presentation shim, not a render hardware interface — `rhi.h` describes a whole scene per frame and the two backends implement ten functions between them.
- The binding constraint is the iteration loop: SPIR-V is baked at build time by a script that only runs on your machine, so a shader cannot be changed without a full rebuild.
- The second constraint is that the engine cannot draw anything it did not ship with — geometry is a closed enum of five built-in primitives.
- Six years at 30 productive hours a week is enough for a capable engine a small team could use — provided Year 1 buys the iteration loop instead of renderer features.

The distance to UE5-class is not mainly a matter of features. It is a matter of the structures that let one person keep changing the engine safely: a resource model with handles, a shader pipeline you can edit live, an asset path that accepts outside content, and tests that catch a regression in both backends at once. Ramanuj already has the last of those, which is why this audit is optimistic. It has none of the first three, which is why Year 1 is not about visuals.

Scores against the rubric in Section 4 come out at Renderer 1, Editor 2, Asset pipeline 1, Scripting 2, Cross-cutting 2. Those are not bad numbers for a single commit. They are the numbers of a project that has finished proving its architecture and has not yet started building on it.

---

## 2. Reality check — README claims against code

Every claim in the README was tested against the source. Most hold. Four do not hold fully, and they are named here rather than smoothed over, because a plan built on an inflated feature list misallocates the first year.

| README claim | State | Evidence |
|---|---|---|
| Native Linux engine in C11 with a Qt6 UI | Implemented | `Makefile:7` sets `-std=c11`; `Makefile:16-49` splits core, render, physics, world, npc and editor sources into separate targets. |
| Vulkan 1.2+ with Xlib presentation | Implemented | `vulkan_backend.c:710` creates the backend, `:1002` resizes, `:580` builds the swapchain; surface is `VK_KHR_xlib_surface`. |
| Offscreen headless rendering with RGBA8 readback | Implemented | `vulkan_backend.c:1439` readback; exercised headless by the test at `test_engine.c:218`. |
| Ray-tracing extension probing with GPU BLAS/TLAS construction | Partial | Capability flags exist at `rhi.h:32-34` and the structures are built. But no ray-tracing shader exists — `shaders/` holds only `raster.vert` and `raster.frag` — so nothing traces against them. The tracer that produces images is the CPU path tracer at `bvh.c:626`. |
| OpenGL 3.3 Core fallback, full raster and textured presentation | Partial | `opengl_backend.c:115` creates, `:208` renders. It is 277 lines against the Vulkan path's 1,515, and it supports neither ray tracing nor path tracing, so the two paths are not feature-equal. |
| Zero-dependency shaders: embedded SPIR-V | Implemented | `spirv_embed.c` holds the binaries; `Makefile:69-70` regenerates them via `tools/gen_spirv.py`. Accurate, and the cost is stated in Section 3. |
| Binned SAH BVH with Möller–Trumbore and multithreaded progressive path tracing | Implemented | `bvh.c:160` builds, `:244` intersects, `:626` renders a sample; threads spawned at `:654-670`. |
| Next-event estimation, Russian roulette, ACES tonemapping | Implemented | `bvh.c:437` ACES, `:451` linear-to-sRGB; direct shadow pass and bounce termination are in the sample loop. |
| High-fidelity 3D physics with a 240 Hz internal solver | Partial | The fixed-step solver and substeps are real at `physics.c:803`. But there is no broadphase: every pair is tested with an AABB reject at `physics.c:690`, and contacts use a fixed buffer allocated at `:134`. "High-fidelity" describes the solver, not the scale. |
| Sphere, box, capsule and plane colliders; joints; raycast and sphere sweep | Implemented | Shapes in `physics.h`; joints at `physics.c:224`, sweep at `:879`, raycast at `:944`. |
| Full world and map system | Partial | Terrain, nav layers, save and load are real (`map.c:456`, `:504`). But all geometry is a closed enum of five built-ins, `map.h:17-23`, with `builtin_meshes[5]` at `map.h:92`. There is no mesh asset path at all, so "full" overstates it. |
| Binary `.rmjmap` serialization | Implemented | Magic and version at `map.h:12-13`; writer and reader at `map.c:456` and `:504`. |
| Multi-layer NPC architecture with skeleton, perception and GOAP | Implemented | World update at `npc.c:446`, damage at `:316`, ragdoll at `:259`, sound events at `:244`; bones fixed at `npc.h:117`. The design is genuinely well-scoped. |
| Qt6 Designer UI with four dockable dev panels | Partial | Four `QDockWidget`s exist at `MainWindow.cpp:126`, `:247`, `:277` and `:315`. But there are no `.ui` files in the repository — the UI is hand-coded C++. "Designer" is not literal, and that is fine, but the README should not imply Qt Designer files. |
| Live viewport with Raster, Raytrace and Path Trace modes plus resolution scaling | Implemented | Mode and scale selectors at `MainWindow.hpp:71-72`. |

---

## 3. Subsystem audit

Twelve units, each read in full. State is Implemented, Partial, Claimed-only or Absent. This is a static review at commit `442d502`.

| Module | LOC | State | What actually works | Evidence | Structural risk |
|---|---|---|---|---|---|
| `src/render/vulkan_backend.c` | 1,515 | Partial | Device, swapchain, offscreen target, RGBA8 readback, RT extension probing, BLAS/TLAS build, opt-in validation layer | `vulkan_backend.c:710` create, `:954` destroy, `:1002` resize, `:1240` render, `:1439` readback; validation at `:736-738` | One translation unit owns device, allocator, swapchain, render passes, pipelines, descriptors and ray tracing. Nothing in it can be tested or replaced in isolation. |
| `src/physics/physics.c` | 962 | Implemented | Fixed-step solver with substeps, four collider types, three joint kinds, sequential impulses, raycast and sphere sweep | `physics.c:803` step, `:224` joints, `:879` sweep, `:944` raycast | No broadphase — all pairs tested at `:690` — and a fixed contact buffer at `:134`. Correct at hundreds of bodies, wrong at thousands. |
| `editor/MainWindow.cpp` | 756 | Implemented | Four docked panels, entity outliner, property editors, spawn tabs, time-of-day control, console | `MainWindow.cpp:126`, `:247`, `:277`, `:315`; `MainWindow.hpp:71-106` for the widget set | An inspector, not an editor: no undo/redo, no transform gizmos, no content browser, no asset import. All UI hand-coded, so layout changes are recompiles. |
| `src/render/bvh.c` | 684 | Implemented | SAH BVH, Möller–Trumbore intersection, occlusion query, progressive path tracer with NEE and Russian roulette, ACES output | `bvh.c:160`, `:244`, `:314`, `:352`, `:626`, `:437` | A second renderer, not a mode of the first. Threads are a hardcoded `pthread_t threads[16]` at `:654`; there is no job system for it to join later. |
| `src/world/map.c` | 666 | Implemented | Terrain heightfield, three nav layers, material/light/entity/spawn tables, binary save and load, physics population and sync | `map.c:286` terrain, `:320` nav, `:456` save, `:504` load, `:598` populate, `:645` collect | Identity is a 32-byte name (`map.h:27`) and geometry is a five-value enum (`map.h:17-23`). No stable IDs, no asset references, no streaming. |
| `src/npc/npc.c` | 637 | Implemented | Four layers: simulation LOD, character with per-bone hitboxes, perception with raycast line-of-sight and decaying memory, utility/GOAP cognition with schedules | `npc.c:446` update, `:316` damage, `:259` ragdoll, `:244` sound events | The skeleton is simulated but cannot be drawn: `rmj_vertex` (`rhi.h:38-43`) carries no bone indices or weights, so there is no skinning path. Bones are fixed at `npc.h:117`. |
| `src/engine.c` | 362 | Implemented | Clean C ABI shared by the runtime and the Qt editor; step, run, pause, camera, resize, world reload, stats | `engine.c:36`, `:162`, `:274`, `:338`, `:351`; ABI in `engine.h:1-69` | One loop with no frame-budget accounting. `rmj_engine_stats` exists at `:351` but nothing measures against a target. |
| `tests/test_engine.c` | 278 | Implemented | Six tests: math and arena, physics, BVH and path tracer, map round-trip, NPC layers, and a headless run of both backends | `test_engine.c:20`, `:37`, `:112`, `:156`, `:178`, `:218`; `make test` also smoke-tests the designer at `Makefile:59-61` | Excellent coverage for the project's age. No CI, so it only runs when you remember to run it. |
| `src/render/opengl_backend.c` | 277 | Partial | GLX 3.3 core context, textured raster presentation | `opengl_backend.c:115` create, `:208` render | Five and a half times smaller than the Vulkan path with no shared conformance test, so the two backends are free to drift apart silently. |
| `src/core/platform_linux.c` | 262 | Implemented | Xlib window, input polling, headless mode, native handles, timing, CPU count | `platform_linux.c:51`, `:141`, `:242`, `:259` | Xlib only. No Wayland, no SDL. Defensible for a Linux-native engine, but it fixes the platform for six years. |
| `src/render/rhi.c` | 205 | Partial | Backend selection, mode switching, frame dispatch, framebuffer access, capability query | `rhi.c:85`, `:124`, `:166`, `:197`; the interface itself is `rhi.h:94-104` | Ten functions and a scene struct. No resource handles, no command buffers, no render passes, no frame graph. This is a presentation shim wearing an RHI's name. |
| `src/core/arena.c` | 50 | Partial | Bump allocator with alignment and reset | `arena.c:5`, `:38` | Arena-only. Seven bare `malloc`/`calloc` calls sit outside it across five files, so there is no single allocation story and no leak tracking. |

### Three findings that decide Year 1

1. **The build only works on your machine.** `Makefile:5` hardcodes `MOC := /usr/lib/qt6/libexec/moc`, which does not exist on every standard Debian or Ubuntu Qt6 install, and `Makefile:69-70` runs the shader generator through `/home/noywrit/.venv/bin/python3`, an absolute path into your personal virtualenv. Both are one-line fixes and both are total blockers for CI, for a second machine, and for any contributor. This is the cheapest high-value work in the entire six years.
2. **Shaders are frozen at build time.** SPIR-V lives in `spirv_embed.c`, generated by `tools/gen_spirv.py`. That gives the README's zero-dependency claim, and it costs the single most important thing a renderer needs: the ability to change a fragment shader and see the result. Every visual idea currently costs a full rebuild. For a six-year renderer project this is not an inconvenience, it is the thing that decides whether Year 4 is possible.
3. **The engine cannot accept outside content.** `map.h:17-23` defines five primitive kinds and `map.h:92` holds `builtin_meshes[5]`. There is no importer, no mesh file, no texture file, and no material asset — materials are structs in the map. Until this changes, no art can enter the engine, which means every scene in the engine is a programmer's placeholder. This is why Asset pipeline scores 1, and why Year 2 is not optional.

### What is genuinely good, and should not be disturbed

- The C ABI in `engine.h` is clean and small, and both the runtime and the Qt editor use it. That decision is what makes headless testing possible, and it should survive all six years.
- `make test` runs both backends headless and smoke-tests the Qt designer with `QT_QPA_PLATFORM=offscreen` (`Makefile:59-61`). Very few one-commit engine projects have this.
- Dependency tracking is already correct — `-MMD -MP` at `Makefile:45`, `:49`, `:57` with `DEPS` wired in. Many hand-rolled makefiles never get here.
- The validation layer is opt-in behind `enable_validation` (`vulkan_backend.c:736-738`), which is the right default rather than an afterthought.
- The `.rmjmap` format carries a magic number and a version field from the first commit (`map.h:12-13`). Format versioning from day one is a discipline most projects acquire painfully later.
- The NPC layer is well-scoped: four clearly separated concerns with a fixed-size, cache-friendly layout. It is the most original part of the codebase and the natural place to build a differentiator.

---

## 4. Capability scorecard (Baseline at commit `442d502`)

Five strips, scored 0–5 against the rubric. A level is earned only if a test or a demonstrable run exercises it.

| Strip | Level | Evidence for this level | Why not the next level |
|---|---|---|---|
| Renderer fidelity | 1 / 5 | Textured raster through a single Vulkan pipeline with embedded SPIR-V; materials, lights and instances described per frame (`rhi.h:65-80`). A separate high-quality CPU path tracer exists (`bvh.c`). | Level 2 needs shadow mapping, an HDR render target with tonemapping in the raster path, and culling. All three are absent: tonemapping lives only in the path tracer at `bvh.c:616`, and there is no shadow pass or frustum cull anywhere. Level 2 is roughly four months of work and is the first renderer milestone worth chasing. |
| Editor and tooling | 2 / 5 | Viewport with fly camera, four dockable panels, scene outliner, property editors, play/pause, map save and load (`MainWindow.cpp:126-315`). | Level 3 requires undo/redo and play-in-editor. Neither exists — there is no command stack and no state rollback, so an edit is permanent the moment it lands. Undo/redo is the gate; everything else in Level 3 is already close. |
| Asset pipeline and world scale | 1 / 5 | A versioned binary world format with terrain, nav layers and material tables (`map.c:456`, `:504`). | Level 2 needs mesh and texture import. There is no importer and no asset file of any kind — geometry is five built-in primitives (`map.h:17-23`, `:92`). This strip is the furthest from its next level and the most consequential, because without it no art exists. |
| Scripting and gameplay | 2 / 5 | A scene and entity API with a fixed component model, physics links, and full game-state serialization through `.rmjmap`. | Level 3 needs reflection, an event system and embedded scripting. All three are absent; game behaviour is C compiled into the binary. Note that the NPC layer already implements a utility/GOAP decision system in C (`npc.c:446`) — that is real gameplay logic, but it is not authorable by anyone but you. |
| Cross-cutting | 2 / 5 | Builds cleanly with warnings enabled, six unit tests including a headless both-backend run, designer smoke test, dependency tracking, versioned format. | Level 3 needs CI, a frame budget and profiling hooks. There is no `.github` directory at all, and `rmj_engine_stats` (`engine.c:351`) reports numbers nobody compares to a target. Half a day of work would earn most of Level 3 here — this is the cheapest level available. |

---

## 5. The gap to UE5-class

UE5 is not one capability, it is four products that reinforce each other. The honest gap, axis by axis:

- **Renderer fidelity — Level 1 to Level 5**: UE5 draws geometry it has never seen before at a cost roughly proportional to screen pixels rather than triangle count (Nanite), lights scenes with no baked data and no authoring step (Lumen), and reconstructs a stable image from few samples (TSR). Ramanuj currently draws a fixed set of primitives with one pipeline and no shadows. The intermediate rungs are ordinary engineering — HDR targets, cascaded shadow maps, culling, clustered shading, then virtualized geometry and dynamic GI. The hard part is not the algorithm for any one rung; it is that each rung requires the resource model underneath it to exist. That is why the RHI comes before the renderer in this program, and why the path tracer's existence does not shorten the real-time path.
- **Editor and tooling — Level 2 to Level 5**: UE5's lead over homegrown engines is largest here. Its editor is the product: you author materials as graphs, script gameplay visually, sequence cutscenes, and stream levels, all without recompiling. Ramanuj has a capable inspector. The three things that separate an inspector from an authoring tool are undo/redo, direct manipulation in the viewport, and content import. Two of those are weeks of work, not months.
- **Asset pipeline and world scale — Level 1 to Level 5**: This is the widest gap and the least glamorous. UE5 ingests from DCC tools, cooks assets with a dependency graph, compresses textures to GPU formats, generates LOD chains automatically, and streams worlds with no loading screens. Ramanuj has a world file describing five kinds of box. The path is well-trodden and almost entirely adoptable: `cgltf` for meshes, `KTX-Software` for textures, `meshoptimizer` for LOD and vertex fetch.
- **Scripting and gameplay — Level 2 to Level 5**: UE5 gives gameplay programmers Blueprints and C++, designers a component model with reflection, and network engineers replication. Ramanuj gives you C. The step that matters most is not visual scripting — it is reflection plus an embedded script VM, because that combination is what lets gameplay change without a rebuild, and it is what makes the editor able to show and edit any component generically rather than through hand-written spin boxes.

> **The honest ceiling**: Six years solo reaches roughly 70% of UE5 on the two hardest axes. Not Nanite: cluster LOD via `meshoptimizer`, which gets most of the practical benefit for a fraction of the cost. Not Lumen at 60 fps: credible dynamic GI at 30 fps on a mid-range GPU, with the tradeoff stated out loud. What you do get is an engine with a real asset pipeline, a usable editor, and a renderer that holds its own on a mid-range card — and from there, subsequent phases can keep pushing into advanced VFX, lighting, and full feature parity.
