# Ramanuj Engine — Ultra-Deep Technical Audit

Full line-by-line audit across every current library target in `CMakeLists.txt`:
`core`, `platform`, `math`, `jobs`, `events`, `ecs`, `transform`, `runtime`, `serialize` (including Reflection v2), `assets`, and `physics`.

Cross-checked against `architecture/00_overview.md` through `architecture/14_architecture_decisions.md`.

---

## Executive Summary

| Module | Critical | High | Overall Assessment |
|---|---:|---:|---|
| **`core` / `platform` / `math`** | 2 | 10 | Good spine, **real P0 bugs**: infinite reverse-Z frustum culling bug (`y < 0`), wrong non-uniform-scale `transform_inverse`, bare `malloc`/`free` in `platform_linux.c`, `nanosleep` missing `EINTR`, `RMJ_ALIGN_UP` 64-bit truncation, arena misalignment `> 64B`, UB pointer compare in `rmj_pool_free`, non-atomic init/shutdown races. |
| **`jobs` / `events`** | 4 | 5 | **Real P0 concurrency bugs**: hardcoded `worker_index = 0` on nested waits, premature shutdown return/UAF & ABA fence race, waiting cancellable jobs not cancelled on shutdown, `dispatch_range` `u32` overflow infinite loop. Needs Chase-Lev work-stealing + true double-buffered event queues for AAA scale. |
| **`ecs` / `transform` / `runtime`** | 1 | 3 | **Real P0 overflow bugs**: `read_count + write_count` overflow in `query_begin`, `cmd_ensure_cap` wrap infinite loop, dropped errors in `cmd_flush`, `on_destroy` re-entrancy & `rmj_ecs_add` overwrite hazards. Needs ECS↔Reflection binding, `cmd_create_entity`, DAG job dispatch, `prev_transform` interpolation, and PIE snapshot/rollback. |
| **`serialize` (Reflection v2, `codec`, `project`)** | 6 | 5 | **Real P0 serde bugs**: nested-struct CDO delta corruption, dynamic-array pre-`resize` OOM DoS, numeric coercion UB/`f64` precision loss on `i64`/`u64`, `set_field` clamping UB/`val->type` missing check, `unregister_module` dangling refs, unchecked `dup_str` NULL deref + shallow CDO double-free. Needs full JSON/text serializer & deserializer + table-based CRC-32. |
| **`assets` (`assets`, `gltf_import`)** | 1 | 7 | **Real P0 safety bug + v1 scope**: `rmj_asset_set_payload` UAF under `ref_count > 0`, pre-validation alloc DoS in `rmj_mesh_load_cooked_binary`, broken dependency unload guards, non-conformant JSON string/number parsing, silent `mode`/`sparse`/`normalized`/`mat_idx` omissions. Needs full glTF 2.0 scene importer + cooked texture/material/skeleton/anim formats + async job streaming & DDC cache. |
| **`physics` (`narrowphase`, `physics`)** | 9 | 9 | **Real P0 solver/narrowphase bugs**: `box_vs_box` face contact corner bug, broken `BOX`/`CONVEX` vs `TRI_MESH`, `closest_point_on_triangle` div-by-zero NaN, heightfield raymarch infinite loop, heightfield NaN UB, broken sequential-impulse accumulation & wrong friction denominator, `contact_event.normal_impulse` always 0, pervasive NaN/Inf holes. Needs DBVT/BVH broadphase, 4-pt manifolds + warm-starting, GJK/EPA, joints/ragdolls, backend vtable for Jolt C ABI. |

---

## Wave 1 — P0 Critical Correctness, Concurrency & Memory Safety Fixes

> **Status: RESOLVED & VERIFIED (5/5 presets: `dev`, `clang`, `asan`, `tsan`, `release`, strict `-Werror`, 8/8 tests each)**
> - **Wave 1A (`45002a9`)**: `core` / `platform` / `math` / `jobs` / `events`
> - **Wave 1B (`afeaaa4`)**: `ecs` / `transform` / `runtime` / `serialize` (`reflect` v2, `codec`, `project`)
> - **Wave 1C (`b4f9792`)**: `assets` / `gltf_import` / `physics` (`narrowphase`, `physics`)

### `core` / `platform` / `math`
1. **`src/core/math.c:600-605, 620-622` (`rmj_frustum_from_vp_vk`)**: Infinite reverse-Z far plane `(0,0,0,near_z)` hits `norm_plane` zero-length fallback `{normal:(0,1,0), d:0}`, culling **everything below `y = 0`**. Handle infinite far plane explicitly and guard zero-normal planes in `frustum_test_*`.
2. **`src/core/math.c:442-454` (`rmj_transform_inverse`)**: Mathematically wrong for non-uniform scale + rotation (and lets `NaN` pass). Return `false` on non-uniform scale with rotation (or document uniform-scale contract) and check `isfinite`.
3. **`src/platform/linux/platform_linux.c:64-71` (`rmj_platform_sleep_ms`)**: Check `errno == EINTR` in `nanosleep` loop to prevent infinite 100% CPU spin.
4. **`src/platform/linux/platform_linux.c:30, 130, 137` (`rmj_thread_create`)**: Remove bare `malloc`/`free` trampoline violation; route through `rmj_allocator`.
5. **`include/ramanuj/core/types.h:40` (`RMJ_ALIGN_UP`)**: Fix silent upper-32-bit truncation when `x` is `u64` and `a` is `u32` (use typed inline helper).
6. **`src/core/alloc.c:301, 326, 433`**: Align actual pointer `(uintptr_t)(base + offset)` in `rmj_arena_alloc` (fixes misalignment `> 64B`); cast to `uintptr_t` in `rmj_pool_free` range check (fixes C11 UB).
7. **`src/core/alloc.c:9, 84-114, 149-173` & `src/core/log.c:9, 43-118`**: Make `initialized` `_Atomic bool`, update peak stats only *after* OS alloc succeeds, compute budget delta in `realloc`, fix `rmj_log_set_sink` callback UAF.

### `jobs` / `events`
8. **`src/jobs/jobs.c:538, 602` (`rmj_job_wait`, `rmj_job_pump_one`)**: Replace hardcoded `worker_index = 0U` with `_Thread_local` worker index (fixes nested-wait data race).
9. **`src/jobs/jobs.c:536-545` (`rmj_job_wait`)**: Never return while a worker is still executing an in-flight job on `fence` during shutdown (UAF on caller `user_data`). Re-check `rmj_handle_pool_is_alive(&js->fence_handles, fence.handle)` on every loop iteration (fixes ABA race).
10. **`src/jobs/jobs.c:325-331` (`rmj_job_system_destroy`)**: Mark *all* cancellable jobs (including those parked in `waiters_head`) as `cancelled = true` before draining.
11. **`src/jobs/jobs.c:499-500` (`rmj_job_dispatch_range`)**: Fix `start + bs` `u32` overflow infinite loop under global lock; pre-reserve all batch slots before enqueuing (fixes partial submission); reject self-dependency `wait_for == signal_fence` & guard `remaining == UINT32_MAX`.
12. **`src/jobs/events.c:6-11, 174, 194-244`**: Align `rmj_event_record` payload to `alignas(16)`, fix silent listener truncation & silent OOM drop, fix concurrent unsubscribe UAF.

### `ecs` / `transform` / `runtime`
13. **`src/ecs/ecs.c:366-379, 437-452, 498-535, 99, 218, 306`**: Guard `read_count + write_count` overflow & NULL pointers in `rmj_ecs_query_begin`; guard every doubling loop / `RMJ_ALIGN_UP` / multiply against overflow; guard duplicate `write_comps` aliasing.
14. **`src/ecs/ecs.c:247-316, 554-571`**: Guard `on_destroy` re-entrancy & `rmj_ecs_add` overwrite lifecycle + aliasing; propagate errors in `rmj_ecs_cmd_flush`.
15. **`src/ecs/transform.c:35-42, 186-204, 256-271`**: Make `mark_subtree_dirty_and_depth` truly iterative (heap-growable stack), add cycle depth guard, prevent `max_depth == UINT32_MAX` loop.
16. **`src/runtime/runtime.c:52-69, 98, 108-128, 235-249`**: Pre-sort phase system arrays at registration (zero per-frame alloc, zero silent drop past 128), propagate transform error, reject non-finite/negative `fixed_dt`/`max_frame_dt`/`dt_override` & sync `last_time_ns`, fix global init/shutdown unwind ownership.

### `serialize` (Reflection v2, `codec`, `project`)
17. **`src/serialize/reflect_serde.c:125, 208, 240`**: Fix nested-struct CDO delta / `diff_binary` corruption by threading parent `diff_base + f->offset` into nested `ser_object_impl`.
18. **`src/serialize/reflect_serde.c:366-374`**: Validate minimum wire bytes *before* calling `array_ops->resize(fp, cnt)` (prevents 20-byte OOM DoS) and rollback/clear on element decode failure; NULL-check `get_elem`.
19. **`src/serialize/reflect_serde.c:130-166`**: Replace `f64`-only numeric coercion with exact tagged `i64`/`u64`/`f64` intermediate + strict range checks (fixes C11 UB & `>2^53` ID corruption).
20. **`src/serialize/reflect.c:905-992`**: Validate `val->type` (and method `args[i].type`), clamp `i64`/`u64` directly without `f64` UB, reject `NaN` clamp bounds & math floats, fix `BITFLAGS` unsigned handling & `esz` validation, use `memmove` for `STRING`, chain `on_property_changed` across `base_type_id` and root/ancestors in `set_by_path`.
21. **`src/serialize/reflect.c:478-650`**: Check every `dup_str` return (fixes NULL `strcmp` segfault); reject `default_instance && destruct && !copy` (double-free), non-pow2 alignment, NULL `array_ops` callbacks; add dependency guard + slot reuse + tombstone rehash in `rmj_reflect_unregister_module`.
22. **`src/serialize/reflect_serde.c:105-113, 341-386, 421-432` & `project.c:95-169`**: Remove 1024B string truncation, enforce derived-to-base shadow order, reject unmigrated version mismatches (`RMJ_ERR_UNSUPPORTED_VERSION`) & trailing `RMJR` bytes, replace `memcmp` CDO diff with recursive type-aware compare, fix `project.c` embedded NUL / unknown keys / `f32` underflow / `%.9g` / unique temp + `fsync`.

### `assets` (`assets`, `gltf_import`)
23. **`src/assets/assets.c:172`**: Reject `rmj_asset_set_payload` when `s->ref_count > 0` (fixes UAF).
24. **`src/assets/assets.c:392-410, 274-355`**: Validate exact cooked payload size *before* allocating vertices/indices (prevents 84 MB DoS); check `ic % 3 == 0` and `isfinite()` on all floats & bounds; fix NaN-safe `recompute_bounds`; enforce reverse-dependency unload guards & cycle checks.
25. **`src/assets/gltf_import.c`**: Fix RFC 8259 string escapes (`\uXXXX` + surrogate pairs, reject `0x00..0x1F`), locale-independent strict JSON number parser + exact integer check + `double->f32` finiteness check, `prim.mode` / `prim.mat_idx` / `bv->buffer` / `sparse` / `normalized` checks (reject unsupported explicitly instead of silently corrupting), `ic % 3 == 0`, `isfinite()`, clean `*out_result` on failure, strict GLB chunk-0/alignment/`off == total` checks.

### `physics` (`narrowphase`, `physics`)
26. **`src/physics/narrowphase.c:472-479, 592-613, 549-711, 168-189, 282, 880, 45-48`**:
    - Replace `box_vs_box` corner contact bug with Sutherland-Hodgman face clipping (4-point manifold).
    - Fix `sphere_vs_obb` interior contact (`ps + n * min_d`).
    - Guard degenerate triangles/segments against div-by-zero NaN.
    - Guard `rmj_phys_sample_heightfield` against NaN UB and honor heightfield rotation.
    - Replace heightfield raymarch loop with exact 2D DDA grid-cell triangle intersection (fixes infinite loop hang).
    - Replace `box_vs_trimesh` 8-corner `0.02m` hack with real triangle-vs-OBB SAT; replace 5-point capsule shaft sampling with exact segment-vs-OBB/triangle; implement GJK/EPA for `CONVEX_HULL` (fixes missing `CONVEX vs TRI_MESH` & fake AABB hulls).
27. **`src/physics/physics.c:917-941, 836-847, 17-22, 414-535, 600-757, 1105-1255`**:
    - Rewrite `stage_solve_contacts` with accumulated Sequential Impulses, warm starting, correct tangent effective mass (`ra×t`, `rb×t`), accumulated friction impulse, and split-impulse / NGS positional correction.
    - Populate/emit `contact_event.normal_impulse` *after* solving.
    - Include handle generations in `pair_key` cache; replace silent 2048 contact/event drops with growable arrays + overflow counters.
    - Add `isfinite()` guards across every public physics setter/query/shape buffer + `hf` multiply-overflow & convex point caps.
    - Fix `stage_integrate` CCD (`u32` overflow, swept shape cast, symmetric layers, angular CCD, triggers, dynamic-dynamic sweep).
    - Fix `depenetrate_char` (`max_slope_deg <= 85°`, headroom check, step-down snap, swept move, kinematic check).
    - Fix `stage_vehicles` (don't wake sleeping chassis, mass/dt-aware lateral model, friction circle, stopping brake clamp, bump-stop, moving-platform velocity, detach on chassis destroy).
    - Fix compound inertia tensor (parallel-axis theorem over all leaves) and wake sleeping bodies on neighbor destroy/move.
    - Fix ECS sync to use world transforms, dirty-track static bodies, and store `prev_pose` snapshots for render interpolation.

---

## Wave 2 — High-Impact AAA Architecture Upgrades

> **Status: Core AAA Upgrades Landed & Verified (5/5 presets, strict `-Werror`, 8/8 tests each)**
> - **Wave 2A (`43f01d8`)**: `rwlock`, monotonic timed condvar, `mmap` VM reserve/commit/decommit/release, `dlopen`/`dlsym`/`dlclose`, LWC `dvec3`, `obb`/`capsule`, deterministic `pcg32`, Slicing-by-8 IEEE CRC-32, lock-free per-worker **Chase-Lev work-stealing deques** w/ steal telemetry.
> - **Wave 2B (`fec075a`)**: Split Dynamic/Static **DBVT** broadphase & queries (fat AABBs + velocity lead), static **Triangle BVH** (`O(log T)` collision & raycasts), **Distance & Ball-Socket Joints** w/ SI solver & auto-detach.
> - **Wave 2C**: ECS ↔ Reflection `reflect_type_id` binding & introspection, `prev_local`/`prev_world` transform interpolation (`rmj_ecs_capture_prev_transforms` / `rmj_ecs_lerp_world_transform`), runtime `paused`/`time_scale`/`step_once` PIE controls.
> - *Remaining Wave 2 items (folded into T1.10/T1.11/Track 2 as consumers land)*: `rmj_vertex` v2 (`u16 joints[4]`, `vec4 tangent`, `uv1`) & full glTF 2.0 scene graph, JSON/text Reflection parser, Jolt C ABI `rmj_physics_backend_vtbl`, async job-backed asset streaming & DDC disk cache, `inotify` watcher, SIMD math intrinsics.

1. **Physics Spatial Acceleration & Backend VTable**:
   - Split static/dynamic DBVT broadphase, hash-map pair cache, static BVH for `TRI_MESH`, simulation islands, parallel solving via `rmj_jobs`.
   - Shared refcounted shape handles (`rmj_phys_shape_h`) and `rmj_physics_backend_vtbl` for seamless **Jolt Physics C ABI** integration.
   - Joints/constraints (fixed, hinge, ball-socket, slider, cone-twist, distance, 6-DOF, motors, ragdolls), shape casts (`sphere`/`box`/`capsule_cast`), debug draw.
2. **Full glTF 2.0 & Production Asset Pipeline**:
   - Upgrade `rmj_vertex` to `u16 joints[4]` + `vec4 tangent` + `uv1` (`.rmjmesh` v2 w/ migrator) and full PBR+ext `rmj_material_payload`.
   - Full `scenes`/`nodes`/TRS (w/ negative-scale winding flip), multi-mesh/multi-primitive, `skins`/IBM, `animations`, morph targets, embedded/external images/textures (KTX2).
   - O(1) hash-indexed thread-safe asset registry, job-backed async streaming, DDC disk cache, hot-reload notifications, independent CPU/GPU/sim readiness states.
3. **JSON/Text Reflection Serde, ECS↔Reflection & PIE Rollback**:
   - Complete `rmj_reflect_dump_text` (all 26 types + containers + escaping) + matching parser for human-editable scenes/prefabs.
   - Bind `rmj_comp_desc` to `rmj_type_id`, add `rmj_ecs_cmd_create_entity`, entity UUID/name/tags, prefabs/overrides, `prev_local`/`prev_world` transforms.
   - Upgrade `rmj_runtime` scheduler to real component read/write DAG dispatch on `rt->jobs`, pause/step/time-scale, and deterministic world snapshot/rollback for PIE.
4. **Core / Platform / Jobs Scaling**:
   - `platform`: `mmap` reserve/commit/guard pages, `io_uring`/async file I/O, `inotify` watcher, `dlopen`/`dlsym`, crash handler/stack unwind, `rmj_rwlock`/`rmj_semaphore`/`cond_wait_timeout_ns` (`CLOCK_MONOTONIC`), `sched_getaffinity`.
   - `alloc`: TLSF/slab allocator, VM-backed growable arenas, per-thread scratch stack, per-class budgets, callsite leak tracking, debug poison/redzones.
   - `jobs`: Chase-Lev work-stealing deques, priority lanes, multi-dep DAG fan-in, adaptive spin, per-worker utilization/steal stats, Tracy hooks.
   - `events`: True double-buffered `(phase, event_type)` bucketed queues with arena-backed variable payloads.
   - `log`: Lock-free async MPSC ring buffer, multi-sink, per-category levels, thread ID, dynamic formatting.
   - `math`: Header-inlined fast ops, SIMD (`SSE2`/`AVX2`/`NEON`), `dvec3` LWC, `mat3`/`obb`/`capsule`/PRNG, centripetal splines, `-ffp-contract=off`.
   - `codec`: Slicing-by-8 CRC-32 table, 64-bit sizes, chunked TOC streaming, compression hooks (LZ4/Zstd).
