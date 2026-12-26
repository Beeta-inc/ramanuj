# Ramanuj Engine — Pure Work Tracker

Tracks concrete engineering deliverables and verification gates only (no time/hour estimates).

**Status legend:** `[x]` Verified Done · `[~]` In Progress · `[ ]` Pending

## Overall Summary

| Track | Scope | Completed | Status |
|---|---|---|---|
| **Reset** | Archive legacy prototype, clean `main`, docs, CI | 4 / 4 | Complete |
| **Track 1** | Foundation Runtime (`v0.1`) | 11 / 11 | Complete |
| **Track 2** | Game Production Systems (`v0.3`–`v0.5`) | 2 / 7 | In Progress |
| **Track 3** | Cinematics, Digital Humans & Hyper-AAA Rendering (`v0.7`–`v1.0`) | 0 / 3 | Pending |

---

## Reset & Baseline

- [x] Archive legacy state to branch `legacy-null` (`57f86d5`) and push to `origin`
- [x] Clear legacy source/prototype files on `main` while preserving `architecture/` and `LICENSE`
- [x] Author [`docs/ENGINEERING_PLAN.md`](ENGINEERING_PLAN.md), [`docs/WORK_TRACKER.md`](WORK_TRACKER.md), and [`README.md`](../README.md)
- [x] Configure GitHub Actions CI (`.github/workflows/ci.yml`) for CMake + Ninja (GCC, Clang, ASan/UBSan, TSan)

---

## Track 1 — Foundation Runtime (`v0.1`)

- [x] **T1.1 — Canonical CMake + Ninja Build Graph (`ADR-008`)**
  - Deliverables: `CMakeLists.txt`, `CMakePresets.json` (`dev`, `release`, `clang`, `asan`, `tsan`), `CTest` integration, strict C11 warnings (`-Wall -Wextra -Werror -Wshadow -Wpedantic`)
  - Gate: Configures and builds cleanly on GCC & Clang with `ninja -j6`
- [x] **T1.2 — Core ABI, Platform Layer, Memory & Handles (`02`, `03`, `04`)**
  - Deliverables:
    - `include/ramanuj/core/types.h`, `result.h` (`rmj_result`, `struct_size` descriptor helper, ABI version)
    - `include/ramanuj/core/platform.h`, `src/platform/linux/platform_linux.c` (aligned alloc, monotonic clock, CPU count, mutex, condvar, thread — OS headers isolated)
    - `include/ramanuj/core/alloc.h`, `src/core/alloc.c` (callback `rmj_allocator`, allocator classes, per-tag budgets, high-water/leak diagnostics, `rmj_arena` with mark/rewind, `rmj_pool` O(1) fixed-size pool)
    - `include/ramanuj/core/handle.h`, `src/core/handle.c` (generation-checked `{index, generation}` handle pool with safe wrap-around & stale handle rejection)
    - `include/ramanuj/core/log.h`, `src/core/log.c` (thread-safe structured logger with callback sink)
    - `tests/test_core.c`
  - Gate: CTest passes on `dev`, `clang`, `asan`, `tsan`, `release` with zero leaks, zero UB, zero races
- [x] **T1.3 — Core Math Library**
  - Deliverables: `include/ramanuj/core/math.h`, `src/core/math.c`, `tests/test_math.c` (`vec2/3/4`, `quat`, `mat4`, Vulkan `[0,1]` & reverse-Z infinite projections, normal cofactor, `rmj_transform`, `aabb`, `sphere`, `ray`, Möller-Trumbore triangle, `plane`, `frustum`, dual quaternions, Catmull-Rom splines, QEM)
  - Gate: CTest `math.unit` passes on `dev`, `clang`, `asan`, `tsan`, `release` with zero warnings, zero leaks, zero UB
- [x] **T1.4 — Job System & Event Bus (`06`)**
  - Deliverables: `rmj_jobs` library target (`include/ramanuj/jobs/jobs.h`, `src/jobs/jobs.c`, `include/ramanuj/jobs/events.h`, `src/jobs/events.c`, `tests/test_jobs.c`) — configurable worker pool, generation-checked fences, DAG dependency edges, parallel-for dispatch, cancellation, caller-thread pumping, telemetry, and phase-delivered re-entrant event bus
  - Gate: CTest `jobs.unit` passes on `dev`, `clang`, `asan`, `tsan`, `release` with zero leaks, zero UB, zero data races
- [x] **T1.5 — Runtime Lifecycle & Fixed-Step Frame Scheduler (`07`)**
  - Deliverables: `rmj_runtime` library target (`include/ramanuj/runtime/runtime.h`, `src/runtime/runtime.c`, `tests/test_runtime.c`) — reverse-order unwind init/teardown, bounded fixed-timestep accumulator, dropped/clamped time telemetry, interpolation `alpha`, priority-ordered phases, headless mode with zero GPU, frame arena reset
  - Gate: CTest `runtime.unit` passes on `dev`, `clang`, `asan`, `tsan`, `release`
- [x] **T1.6 — Sparse-Set ECS & Transform Hierarchy (`05`, `ADR-004`)**
  - Deliverables: `rmj_ecs` library target (`include/ramanuj/ecs/ecs.h`, `src/ecs/ecs.c`, `include/ramanuj/ecs/transform.h`, `src/ecs/transform.c`, `tests/test_ecs.c`) — generation-checked entities, sparse-set component pools with lifecycle hooks & tag components, query read/write conflict validation, deferred command buffer with size checks, iterative depth-ordered transform propagation with cycle rejection & safe orphan detach
  - Gate: CTest `ecs.unit` passes on `dev`, `clang`, `asan`, `tsan`, `release`
- [x] **T1.7 — Reflection, Project Format & Versioned Serialization (`10`)**
  - Deliverables: `rmj_serialize` library target (`include/ramanuj/serialize/{reflect.h,codec.h,project.h}`, `src/serialize/{reflect.c,reflect_serde.c,codec.c,project.c}`, `tests/test_reflect.c`) — **Reflection v2**: O(1) hash-indexed registry with auto-grow, enums & bitflags w/ aliases, single-inheritance chains, nested structs, fixed & dynamic arrays (`rmj_array_vtable`), rich editor metadata (`category`, `units`, `edit_condition`, `asset_filter`, `clamp`/`ui` ranges, `deprecated_name`), CDO default objects, typed property get/set + dot/index path access (`wheels[2].stiffness`), `READ_ONLY`/`CLAMPED`/finite/enum validation & change notifications, method reflection (`invoke`), module-scoped hot-reload unregister, tagged binary serialization (`RMJR`) w/ CDO delta encoding, Undo/Redo binary diff/patch, schema migration (renames, unknown-field skip, numeric coercion, `on_migrate`), text dump; CRC-32 codec & atomic `.rmjproj`
  - Gate: CTest `serialize_assets.unit` & `reflect.unit` pass on `dev`, `clang`, `asan`, `tsan`, `release`
- [x] **T1.8 — Asset Manager & Real Import Pipeline (`10`)**
  - Deliverables: `rmj_assets` library target (`include/ramanuj/assets/{assets.h,gltf_import.h}`, `src/assets/{assets.c,gltf_import.c}`) — stable 64-bit asset IDs, encapsulated generation-checked handles, dependency tracking, load/unload state machine, ref-counted unload guard, CPU payload ownership, cooked `.rmjmesh` v2 (`RMJM`, auto-migrates v1) & `.rmjtex` v1 (`RMJT`, RGBA8 sRGB/UNORM w/ exact byte validation), glTF 2.0 `.glb` importer (first mesh primitive, `POSITION`/`NORMAL`/`TANGENT`/`TEXCOORD_0/1`/`COLOR_0`/`JOINTS_0`/`WEIGHTS_0`, U8/U16/U32 indices, PBR factors + `normal_scale`, optional `libpng` decoding of embedded PNG `baseColorTexture`/`normalTexture`/`metallicRoughnessTexture`/`emissiveTexture`), `tests/test_serialize_assets.c`
  - Gate: CTest `serialize_assets.unit` passes on `headless`, `dev`, `clang`, `asan`, `tsan`, `release` (GLB mesh+PNG import, cooked `.rmjmesh`/`.rmjtex` round-trips, trailing/invalid-index rejection, refcount guard, stale handle rejection)
- [x] **T1.9 — Physics Service Contract & Backend Integration (`08`, `ADR-005`)**
  - Deliverables: `rmj_physics` library target (`include/ramanuj/physics/physics.h`, `src/physics/physics_internal.h`, `src/physics/narrowphase.c`, `src/physics/physics.c`, `tests/test_physics.c`) — opaque C11 ABI & generation-checked handles (swappable for Jolt C ABI later), offline-safe deterministic native C11 backend with separated broadphase, narrowphase (sphere/box/capsule/plane/heightfield/convex/tri-mesh/compound), contact cache (`ENTER`/`STAY`/`EXIT` + resting-sleep pair persistence), sequential impulse solver + friction + Baumgarte projection, swept CCD, sleeping/waking, collision layers/masks, triggers, raycast & sphere overlap queries, 8-wheel-cap raycast suspension vehicle solver, kinematic capsule character controller (vertical slope depenetration + leading-edge step-up), NaN/bounds guards, and ECS authority sync helpers (subtree dirty propagation)
  - Gate: CTest `physics.unit` (scenarios 1–4 of `architecture/12_testing_and_benchmarks.md` + layers/triggers/queries/stale handles/ECS subtree sync) passes on `dev`, `clang`, `asan`, `tsan`, `release`
- [x] **T1.10 — Vulkan-First Render Graph & Immutable Render Snapshots (`09`, `ADR-003`, `ADR-007`)**
  - Deliverables: `rmj_render` library target (`include/ramanuj/render/{snapshot.h,render_graph.h,vulkan_backend.h}`, `src/render/{snapshot.c,render_graph.c,vulkan/vk_backend_internal.h,vulkan/vk_alloc.c,vulkan/vk_backend.c,vulkan/vk_pipeline.c}`), PBR+CSM+ACES GLSL shaders (`shaders/{pbr.vert,pbr.frag,shadow.vert}`) compiled & validated with `glslangValidator` + `spirv-val` (installed to `share/ramanuj/shaders`), `tests/test_render.c` — Vulkan headers isolated solely inside `src/render/vulkan/`; immutable snapshot extractor w/ `prev_world->world` interpolation, infinite reverse-Z frustum culling & practical-split CSM cascades; order-independent declarative render graph compiler (Kahn topo-sort, cycle rejection, backward liveness dead-pass culling, barrier emission, transient lifetimes); Vulkan 1.4 backend capability/VRAM/quality-tier probe, timeline semaphores & deferred GPU retirement ring; VMA-style GPU block sub-allocator (`32 MiB` device-local / `16 MiB` host-visible persistently mapped pools, buffer/image class segregation, coalescing, dedicated fallback for `>= block/2`, telemetry via `rmj_vk_get_mem_stats`); multi-frame-in-flight command/uniform/descriptor ring (`frames_in_flight` clamped `[2..4]`, async pipelined submissions, dedicated upload pool); textured offscreen PBR + 4-cascade CSM pipeline (staging→`DEVICE_LOCAL` VRAM mesh & texture uploads, `vkCmdBlitImage` mipmaps, Gram-Schmidt TBN normal mapping, albedo/normal/MR/emissive `set=2` samplers + 1×1 fallbacks, handle-tracked deferred retirement, `_Static_assert`-verified `std140` `FrameUBO`/`MaterialUBO`/`ObjectPC`, dynamic `MaterialUBO`, `D32_SFLOAT` CSM array w/ 3×3 PCF & clear-on-init, negative-height viewport reverse-Z main pass, outgoing transfer subpass dep + `TRANSFER->HOST` readback barrier, `resize`, `cascade_count=0` path)
  - Gate: `render.unit` passes on `dev`, `clang`, `asan` (w/ scoped Mesa RADV `pthread_once` supp; 0 engine leaks), `tsan`, `release` with `VK_LAYER_KHRONOS_validation` (`val=1`), `VK_LAYER_VALIDATE_SYNC=1`, `VK_VALIDATION_VALIDATE_BEST_PRACTICES=true`, `VK_LAYER_CHECK_SHADERS=1`, and `VK_LAYER_GPUAV_ENABLE=1` (**0 validation errors, 0 sync hazards, 0 best-practices warnings**, asserted via `rmj_vk_validation_errors(vk) == 0`); all 3 shaders pass `spirv-val`; live AMD RX 550 (Vulkan 1.4, 3840 MiB VRAM, timeline=1, dyn_render=1) readback & async ring stress (8 frames, 3 slots, interleaved deferred mesh/texture retirement, `draw_count=0` pass) verified (`sky=(20,28,41)`, `cube=(134,76,37)`, `lit=206.2`, `shadow=38.0`, `unshadowed=206.2`, `cyan=(4,143,167)`, `flat_luma=115.2`, `normal_luma=30.0`, `emissive=(250,37,49)`, `blocks=4 suballocs=22 dedicated=1 [16 MiB CSM]`, post-free `live=16979 KiB`, 0 leaks). *(Honest limits: direct swapchain surface presentation and per-frame double-buffered offscreen color/depth attachments remain deferred.)*
- [x] **T1.11 — Command-Driven Qt6 Editor Shell (`11`, `ADR-006`)**
  - Deliverables:
    - Public C11 authoring library `rmj_editor` (`include/ramanuj/editor/editor.h`, `src/editor/editor.c`, exported as `ramanuj::editor`, zero Qt/Vulkan headers) — stable 64-bit entity UUIDs, reflected `rmj_transform` / `rmj_comp_transform` / `rmj_comp_mesh_renderer` / `rmj_comp_rigidbody` schemas, Undo/Redo via serialized `.rmjscene` v1 snapshots, atomic `.rmjproj` / `.rmjscene` / `.rmjcat` save & load (`MESH`/`TEXTURE`/`MATERIAL` assets), live `.glb` import cooking `.rmjmesh` v2 + embedded PNG `.rmjtex` v1 + `.rmjmat` (`RMAT` v1), isolated PIE physics world with `rmj_runtime_reset_clock` & rollback, deterministic FNV-1a `rmj_editor_world_hash`
    - Platform helpers `rmj_platform_mkdir_p` & `rmj_platform_read_file_all` (`RMJ_ERR_NOT_FOUND` on `ENOENT`)
    - Dedicated headless simulation server `tools/rmj_headless_server.c` (zero Qt/Vulkan)
    - Thin Qt6 Widgets shell `rmj_editor_app` (`editor/{main.cpp,MainWindow.*,ViewportWidget.*}`, optional `RMJ_BUILD_EDITOR`, offscreen `--smoke-test`) — Outliner, Content Browser, Reflection-driven Inspector (`BOOL`/`F32`/`VEC3`/nested `STRUCT`/`ENUM`/`ASSET_ID`), Output Log sink, orbit/pan/zoom viewport backed by live **Vulkan textured PBR + 4-cascade CSM** (with automatic software fallback when Vulkan/shaders are unavailable) *(note: direct swapchain surface presentation, interactive transform gizmos, and JPEG/KTX2 texture import remain deferred)*
    - `tests/test_editor_exit_proof.c` (`editor.exit_proof`)
  - Gate: **Track 1 Exit Proof** passes on all 6 presets (`headless` 9/9; `dev`, `clang`, `asan`, `tsan`, `release` 10/10 each) with 0 warnings/leaks/UB/races; `rmj_editor_app --smoke-test` exits 0 with 0 leaks

---

## Track 2 — Game Production Systems (`v0.3`–`v0.5`)

- [x] **T2.1 — World Partition & Sector Streaming** (`08`, `02`)
  - Deliverables: `rmj_world` library target (`include/ramanuj/world/world_partition.h`, `src/world/world_partition.c`, exported as `ramanuj::world`, pure C11, zero Qt/Vulkan/OS headers), `tests/test_world_partition.c` (`world.unit`) — bijective 64-bit sector IDs <-> `(i32 x, z)` coords & origin-safe floor cell lookup; open-addressing O(1) lookup with automatic tombstone rebuild; independent per-domain state machines (`CPU`, `PHYSICS`, `AI`, `GPU`) where `CPU` precedes dependents and `PHYSICS`/`AI`/`GPU` load/fail/unload independently (`RMJ_SECTOR_MASK_HEADLESS` skips `GPU` completely); pluggable async loader vtable over `rmj_job_system` (plus sync fallback) with cooperative `cancel_flag`, safe fence-gated teardown, and caller-thread `unload_fn`; per-domain pins preventing eviction & unregister; hysteresis (`unload_radius > load_radius`), multi-anchor velocity look-ahead priority sorting, preallocated zero-alloc tick candidate buffer, per-tick rate caps, retry cooldown + `retry_failed`, and proactive CPU/GPU budget eviction for waiting hot sectors
  - Gate: `world.unit` passes on all 6 presets (`headless` 10/10; `dev`, `clang`, `asan`, `tsan`, `release` 11/11 each) with 0 warnings/leaks/UB/races, `NO_BARE_ALLOC`, and `NO_LAYER_LEAK`. *(Honest limits: in-flight load byte sizes are accounted upon completion rather than estimated up-front; terrain/heightfield data and persistent sector-delta disk serialization are not yet wired into `rmj_world`.)*
- [x] **T2.2 — Production Physics v2** (`08`, `ADR-005`, `12`)
  - Deliverables: Extended `include/ramanuj/physics/physics.h`, `src/physics/physics_internal.h`, `src/physics/physics.c`, `tests/test_physics.c` (`physics.unit`) — configurable `max_joints` (`0 -> 512`), `RMJ_PHYS_JOINT_HINGE` (3-DOF point + 2-axis pin lock + `[min,max]` angular limits w/ separate `lambda_limit_min/max` + reversible angular velocity motor `rmj_physics_joint_set_motor`), `RMJ_PHYS_JOINT_CONE_TWIST` (ball-socket + swing cone + swing-twist decomposed twist limit), `RMJ_PHYS_JOINT_FIXED` (6-DOF weld via shortest-arc quaternion error), auto local reference frames when omitted, accumulated per-step constraint impulses (`rmj_physics_joint_get_state` reporting angle/twist/reaction force N & torque N·m), fixed-point full-component sleep wake propagation across active joints in 1 step, breakable joints (`break_force`/`break_torque`, broken handle stays inspectable & immediately re-enables collision between separated pieces), body impact fracture threshold (`break_impulse` / `rmj_physics_body_set_break_impulse`), summed contiguous pair-manifold fracture check emitting at most 1 event per body per step (`rmj_physics_get_destruction_events` emitting `RMJ_PHYS_DESTRUCT_JOINT_BROKEN` & `RMJ_PHYS_DESTRUCT_BODY_FRACTURED`), broken-joint cleanup on body destroy, and fixed `rmj_physics_sync_to_ecs` (no longer filters out root dynamic bodies lacking optional `rmj_comp_hierarchy`)
  - Gate: `physics.unit` passes on all 6 presets (`headless` 10/10; `dev`, `clang`, `asan`, `tsan`, `release` 11/11 each) with 0 warnings/leaks/UB/races, `NO_BARE_ALLOC`, and `NO_LAYER_LEAK` (hinge motor+limits, `CONE_TWIST`+`HINGE` arm chain, breakable `FIXED` weld under `break_force` and `break_torque`, flat-landing summed-manifold fracture `12 N·s`, reversed-order 1-step full-chain wake, 12-bone free-falling dynamic ragdoll on uneven sinusoidal heightfield + `rmj_physics_sync_to_ecs`, stale handle cleanup). *(Honest limits: joints solve row-by-row without coupled 3×3 block matrices or cross-step warm-starting; runtime mesh fracturing/debris spawning is intentionally delegated to gameplay/visual consumers of the destruction event stream; Jolt C ABI swap remains optional.)*
- [~] **T2.3 — Animation Pipeline v1** (`08`, `02`, staged `T2.3-A` → `T2.3-J`; ongoing hardening tracked in [`docs/ENGINEERING_ISSUES.md`](ENGINEERING_ISSUES.md))
  - `[x]` **T2.3-A — Skeleton & Pose System**: `rmj_animation` library target (`include/ramanuj/animation/{skeleton.h,animation_pose.h}`, `src/animation/{skeleton.c,animation_pose.c}`, exported as `ramanuj::animation`, pure C11, zero GPU/Qt/OS headers), `tests/test_skeleton.c` (`animation_skeleton.unit`) — generation-checked `rmj_skeleton_h` registry, owned bone names & O(1) lookup w/ collision guard, Kahn topological validation rejecting invalid/self/multi-node cycles & duplicate names, out-of-order parent support, finite TRS/IBM validation & non-singular auto-IBM, zero-alloc thread-safe `eval_global_mats` / `compute_skin_mats`, per-instance `rmj_anim_pose` w/ shortest-arc SLERP blending. Verified across all 6 presets (`headless` 11/11; `dev`, `clang`, `asan`, `tsan`, `release` 12/12 each), 0 warnings/leaks/UB/races, `NO_BARE_ALLOC`, `NO_LAYER_LEAK`.
  - `[x]` **T2.3-B — Animation Clips, Stateless Sampling & glTF 2.0 Skins/Animations**: `include/ramanuj/animation/animation_clip.h`, `src/animation/{animation_internal.h,animation_clip.c,animation_sampling.c}`, extended `include/ramanuj/assets/gltf_import.h` & `src/assets/gltf_import.c` (pure CPU node hierarchy, TRS/`matrix` decomposition, skins, derived parent joint indices, `MAT4` `inverseBindMatrices`, `STEP`/`LINEAR` translation/rotation/scale channels, meshless GLB support; `CUBICSPLINE` & morph `weights` rejected loudly with `RMJ_ERR_UNSUPPORTED_VERSION`). Shared immutable clip registry w/ generation-checked handles, monotonic timestamp & non-zero quat validation, O(log K) binary-search zero-alloc thread-safe sampler, shortest-arc SLERP, loop wrap rounded cleanly into `[0, duration)`, unchannelled bones preserved.
  - `[x]` **T2.3-C — Per-Character Animation Playback Instances**: `include/ramanuj/animation/animation_instance.h`, `src/animation/animation_instance.c` — independent playback state (`current_time`, `prev_time`, `speed` incl. negative reverse, `looping`, `playing`, `paused`, `current_pose`, `prev_pose`) over shared immutable skeleton & clip handles, validating stale handles before mutating poses; `tests/test_animation.c` (`animation.unit`) verified across all 6 presets (`headless` 12/12; `dev`, `clang`, `asan`, `tsan`, `release` 13/13 each), 0 warnings/leaks/UB/races, `NO_BARE_ALLOC`, `NO_LAYER_LEAK`. *(Honest limits: `CUBICSPLINE` tangents, morph target `weights`, intermediate non-joint ancestor transform baking, compressed animation tracks, and multi-primitive glTF scenes remain unimplemented/rejected loudly.)*
  - `[x]` **T2.3-D — Animation State Machines**: `include/ramanuj/animation/animation_state.h`, `src/animation/animation_state.c`, `tests/test_animation_state.c` (`animation_state.unit`) — generation-checked `rmj_anim_sm_registry` / `rmj_anim_sm_h` immutable shared definitions separated from per-character `rmj_anim_sm_instance` (zero-alloc hot paths). Typed named parameters (`FLOAT`, `INT`, `BOOL`, auto-consumed `TRIGGER`), bind/external-pose states (`RMJ_ANIM_CLIP_H_INVALID`), deterministic heapsort transition ordering `(priority DESC, declaration order ASC)`, `RMJ_ANIM_SM_ANY_STATE` transitions w/ `can_transition_to_self`, exit-time tracking across loop wraps & reverse speeds, crossfade blending w/ pop-free **chained mid-crossfade interruption** (fixed `interrupt_pose` aliasing before test run), FIFO state/transition event queue w/ overflow counter + immediate callback. Verified across all 6 presets (`headless` 13/13; `dev`, `clang`, `asan`, `tsan`, `release` 14/14 each), 0 warnings/leaks/UB/races, `NO_BARE_ALLOC`, `NO_LAYER_LEAK`, `NO_HARDCODED_SM`. *(Honest limits: parameter lookups by name are $O(P)$; blend-space state payloads arrive in `T2.3-E`, and SM disk serialization/loading arrives with the `T2.3-J` integrated demo.)*
  - `[ ]` **T2.3-E..J pending**: 1D/2D blendspaces, layers/masks, IK, root motion, physics/ragdoll integration, animation events & integrated exit demo/benchmarks.
- [ ] **T2.4 — AI, Navigation & Crowd Simulation LOD** (perception, memory, BT/StateTree, NavMesh, avoidance, Full/Reduced/Macro/Dormant)
- [ ] **T2.5 — GPU Compute VFX System** (asset-driven emitter stack: sprite, ribbon, mesh)
- [ ] **T2.6 — Native Gameplay Module Hot-Reload** (`.so` plugin loader via Module Registry + reflected components)
- [ ] **T2.7 — Spatial Audio System** (3D voices, mixer buses, asset streaming)

---

## Track 3 — Cinematics, Digital Humans & Hyper-AAA Rendering (`v0.7`–`v1.0`)

- [ ] **T3.1 — Sequencer / Cutscene Editor** (camera rigs, animation, facial, audio, VFX, event tracks)
- [ ] **T3.2 — Digital Human Pipeline** (DCC/MetaHuman-compatible rigged imports, FACS blendshapes, subsurface skin, hair strands/cards, secondary cloth/hair physics)
- [ ] **T3.3 — GPU-Driven Rendering & Scalability** (meshlets, visibility buffer / virtualized geometry, scalable GI + optional HW ray tracing, volumetrics, water/atmosphere — benchmarked on high-end GPU hardware)

---

## Legacy Porting Ledger (`legacy-null` -> `arch-v1`)

| Legacy Area | Disposition | Notes |
|---|---|---|
| Core math & autodiff (`math.c`, `math_ext.c`) | Audit & Port | Target: **T1.3** |
| Allocator diagnostics (`alloc.c`) | Redesigned | Replaced by callback-based `rmj_allocator` + classes + budgets in **T1.2** |
| `RamanujDSL` (`src/lang/`) | Defer | Re-evaluate as shader/procedural compute tool after **T1.10** |
| Terrain / erosion / SDF (`src/world/terrain.c`, `terrain_erode.comp`) | Audit & Port | Target: **T2.1** (separate source heightfield, render mesh, collision) |
| Mesh & texture processing (`mesh.c`, `texture.c`) | Audit & Port | Target: **T1.8** behind Asset Manager |
| Physics solver (`physics.c`) | Re-evaluate | Target: **T1.9** (compare custom hardened vs Jolt C ABI wrapper) |
| Monolithic `rmj_map` / `npc.c` / raw-pointer `engine.c` | Replaced | Replaced by ECS + World + Services + Snapshots (**T1.5–T1.10**) |
| Low-level Vulkan helpers (`src/render/vulkan/`) | Audit & Port | Target: **T1.10** inside Render Graph + deferred retirement |
| Qt6 Editor (`editor/`) | Replaced | Rebuilt strictly over public C tooling API & Undo/Redo commands (**T1.11**) |
