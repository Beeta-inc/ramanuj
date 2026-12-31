# Ramanuj AN — Phase A Stability Audit & Consolidated Improvement Ledger

Reconciles the 18-section consolidated fixing and improvement list (up to T3.2) against the **actual `main` codebase** (excluding archived `legacy-null` `57f86d5`), produced by 4 parallel line-by-line Phase A audits.

## 0. Codebase Reconciliation (`main` vs Archived `legacy-null`)

| Item in User List | Actual Status on `main` |
|---|---|
| `.rmjmap`, terrain, biomes, procedural world | **Not on `main`** (archived in `legacy-null`). `main` has [`src/world/world_partition.c`](../src/world/world_partition.c) (streaming sectors) and `.rmjscene`/`.rmjproj`/`.rmjcat` in [`src/editor/editor.c`](../src/editor/editor.c). |
| GOAP, factions | **Not on `main`**. `main` has Blackboard, Perception, Threat Memory, iterative Behavior Trees, Utility AI ([`src/ai/ai_core.c`](../src/ai/ai_core.c)), NavMesh, and parallel Jacobi Crowd. |
| Joint types (`DISTANCE`, `BALL_SOCKET`, `HINGE`, `CONE_TWIST`, `FIXED`) | **All 5 exist** on `main` ([`include/ramanuj/physics/physics.h`](../include/ramanuj/physics/physics.h)). |
| Contact warm-starting | **Exists** on `main`, with confirmed feature-ID/matching defects fixed in Phase A Batch 3. |
| Joint warm-starting, joint NGS projection, vehicle RPM/gear/clutch/Ackermann, physics debug viz API | **Truly missing** (Phase B/C). |
| Audio OS device output (PipeWire/ALSA), OGG/FLAC, HRTF | **Truly missing** (`audio.c` is pure pull-model DSP + WAV + `output_fn`, tracked in `ENG-022`). |
| Multi-primitive glTF, KTX2/BC/ASTC, DDC cache, runtime input/UI, material/VFX/anim editors | **Truly missing** (Phase B/C; glTF tracked in `ENG-010`). |

---

## 1. Phase A — Confirmed P0 & P1 Defects (Execution Order)

### Batch 1 — Core, Memory, Concurrency, ECS, Serialize, Assets & Human Import Safety
- `[x]` **PA-001 [P0]** `src/serialize/reflect.c:470-480, 610-620, 761-779, 806-816`: partial OOM invokes `destroy_{enum,type}_owned` before zero-initializing sibling pointer arrays (and `t->methods` never `memset`), freeing uninitialized pointers.
- `[x]` **PA-002 [P0]** `src/assets/assets.c:187-197`: `mgr->id_map` OOM calls `rmj_asset_manager_destroy` before `memset(mgr->slots, 0, ...)`, invoking garbage `destroy_fn` pointers.
- `[x]` **PA-003 [P0]** `src/human/human_import.c:233-259, 354-378, 399-416`: `.usda` `u32` wraparound heap overflow (`tri_count`, `ic`, `cur + cnt`), `bs_tmp` leak + false `RMJ_OK` on OOM, unvalidated blendshape `point_indices`, DNA `desc_off >= 23U` overlap check.
- `[x]` **PA-004 [P1]** `src/core/alloc.c:100-393` & `src/core/log.c:46-157`: concurrent/repeated `init`/`shutdown` races (double-init mutex, mutex destroyed with active callers, double-load `g_log.initialized`).
- `[x]` **PA-005 [P1]** `src/jobs/jobs.c:339, 346, 894-902, 969-976`: own-deque self-deadlock on `rmj_job_wait`/`pump_one` + cross-instance TLS `t_worker_index` corruption.
- `[x]` **PA-006 [P1]** `src/ecs/transform.c:50-68, 258-295, 332-348`: silent OOM corruption in `mark_subtree_dirty_and_depth`, depth saturation hang risk, dropped grandparent transform when intermediate parent lacks `rmj_comp_transform`.
- `[x]` **PA-007 [P1]** `src/serialize/reflect.c:667-709, 1060-1069` & `reflect_serde.c:412-515, 1247-1318`: missing type-size validation (`I8/U8/I16/U16/TYPE_ID/ENTITY`, `STRUCT`, `DYNAMIC_ARRAY`), `scalar_equal` float count, dynamic-array leaks on error, downgrade `on_migrate` on `file_ver > td->version`.

### Batch 2 — Hot-Reload, Sequencer Runtime & Editor Integrity
- `[x]` **PA-008 [P0]** `src/module/module_hotreload.c` + `src/runtime/runtime.c` + `src/serialize/reflect.c`: reorder `cleanup_slot_registrations` before `on_unload`; propagate `cleanup_slot_registrations` errors, verify `rmj_reflect_unregister_module` removed count via `rmj_reflect_module_entry_count`, retain failed tracking entries, and never call `on_unload`/`rmj_dynlib_close` or clear active/API/state (retaining registry memory on `destroy` if any module fails cleanup); reject duplicate system names and track removal only on `RMJ_OK`; check `has_dependents` on reload; drain prior `job_fence` before overwrite; fix foreign-allocator free (`rmj_platform_read_file_all`); safe rollback on failed `old_api->on_load`.
- `[x]` **PA-009 [P0]** `src/sequencer/seq_runtime.c` + `src/vfx/vfx.c`: add `unbind_*`/`unregister_*` APIs and retain/release `rmj_vfx_system_def` refcount to eliminate UAF and slot exhaustion.
- `[x]` **PA-010 [P0]** `src/editor/editor.c`: stage-then-swap / rollback-safe `load_scene_from_text`, `open_project`, `pie_start`/`pie_stop` (fix `pie_snapshot` leak, revert `pie_active` on error, clear events/`should_quit`), `import_glb` (full capacity check, `mkdir_p`, propagate sub-asset errors + cleanup), `new_project`/`save_project` safety.

### Batch 3 — Physics, DBVT, Narrowphase, CCD, Ragdoll & Vehicles
- `[x]` **PA-011 [P0]** `src/physics/bvh.c:176-178, 216-231`: pre-grow DBVT before `dbvt_remove_leaf` so OOM cannot detach proxy and crash.
- `[x]` **PA-012 [P0]** `src/physics/physics.c:2311-2419`: `rmj_physics_character_move` syncs DBVT proxy, wakes overlapping bodies, updates `prev_position`.
- `[x]` **PA-013 [P0]** `src/physics/narrowphase.c:583, 649-662`: guard `best_code < 0 || !isfinite(best_overlap)` against OOB stack read.
- `[x]` **PA-014 [P0]** `src/physics/narrowphase.c` + `src/physics/physics.c`: robust contact warm-starting (persistent feature IDs, distance+normal drift rejection, tangent reprojection, branchless Duff tangent basis) + `fixed_dt` minimum floor + reject dynamic `PLANE`/`HEIGHTFIELD`/`TRI_MESH`.
- `[x]` **PA-015 [P0]** `src/physics/physics.c:1034-1074`: CCD fixes (ignore exiting/back-face hits, symmetric layer filter, conservative stop/rotation scale, check `bodies_joint_disabled` in substeps).
- `[x]` **PA-016 [P0]** `src/anim_physics/ragdoll.c:398-415, 457-481, 506-556, 799-803`: velocity clamp + tiny-`dt`/teleport zeroing, full pose/vel/type rollback + checked `set_type`, zero vel across `KINEMATIC<->DYNAMIC`, `SIMULATED` ignores `bindings[bi].weight`.
- `[x]` **PA-017 [P0]** `src/physics/physics.c:884-992`: vehicle velocity evaluated at `hit.point`, compression-rate damping, smooth bump stop, reject negative brake/engine forces, symmetric ray filter, reaction force on dynamic `hit.body`, skip non-dynamic chassis.

### Batch 4 — High-Impact P1s (World, Assets/glTF, Animation, Digital Human, Sequencer, Audio, AI/Crowd, VFX)
- `[x]` **PA-018 [P1]** `src/world/world_partition.c`: lookahead `Inf*0=NaN` guard, `failed_count` OOM undercount, retry cooldown on submit/fence failure, saturating byte adds, cancel checks dependent pins, budget eviction dependent ordering, `pin_count` overflow check.
- `[x]` **PA-019 [P1]** `src/assets/assets.c` & `src/assets/gltf_import.c`: morph cook bounds/finiteness, truncated v3 pre-alloc check, `decompose_gltf_mat4` double-negation fix, `volatile` `setjmp`/`longjmp` PNG leak fix, `morph_oom` reports `RMJ_ERR_OUT_OF_MEMORY` instead of `CORRUPT_DATA`.
- `[x]` **PA-020 [P1]** `src/animation/*.c` & `src/human/digital_human.c`: `animation_graph` double-blend bind-pose pop, `animation_state` `f64` looping exit-time wrap (note: `animation_events.c` retains documented inclusive `t=0`/`t=dur` loop-boundary contract per `animation_events.h` & `test_animation_exit_demo.c`), `digital_human` groom offset wrap, `renormalize_basis` `isfinite`, secondary sim `ground_y` finiteness.
- `[x]` **PA-021 [P1]** `src/sequencer/*.c` & `editor/SequencerPanel.cpp`: `f64` loop wrap cap & seam dedup (`inc_end=false`), `seek(0.0f)` sets `just_started = true`, `replace_key` saves/restores `old_key` on failure, camera preview restore emitted on both scrub and `onPlayTick` when `!m_hasLastCam`.
- `[x]` **PA-022 [P1]** `src/audio/audio.c`, `src/ai/{navmesh,crowd,ai_core}.c`, `src/vfx/vfx.c`: audio NaN sanitization, limiter clamp, concurrent single-cursor stream rejection, stream `got` clamp; navmesh raycast advances `cur_pt` across portals, crowd non-destructive `set_goal`, perception `score > 0 && isfinite`; VFX sub-emitter cap & ribbon newest-points fix.

---

## 2. Roadmap Mapping (After Phase A)
- **Phase B — Complete Existing Foundations:** Multi-primitive glTF (`ENG-010`), KTX2/BC/ASTC + DDC, terrain/sector-delta payloads (`ENG-004`/`ENG-005`/`ENG-006`), PipeWire/ALSA + OGG/FLAC + HRTF (`ENG-022`), physics/AI debug viz API, joint warm-start/NGS & vehicle drivetrain, runtime input/UI (`CAP-018`), `.usdc`/DNA gen!=2.
- **Phase C — Production Workflows:** Material/VFX/Anim/World/Terrain/Profiler authoring studios (`CAP-019`, `CAP-020`), packaging/crash diagnostics (`CAP-026`).
- **Phase D — Performance & Scale:** Large-world floating origin, island physics, crowd/VFX/human scaling, cross-tier RunPod benchmarking.
- **Separate Track (in progress):** `T3.3-A` remaining items (`dynamicRendering`, async blit present) → `T3.3-B`–`F` ([`T3_3_RENDERING_SPEC.md`](T3_3_RENDERING_SPEC.md)).
