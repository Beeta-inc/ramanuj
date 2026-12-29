# Ramanuj AN — Master Capability Architecture

**Document:** Master Capability Architecture (MCA)  
**Revision:** 0.1 — capability and architecture baseline  
**Prepared:** 29 December 2026  
**Project:** Beeta Technologies — Ramanuj AN  
**Runtime foundation:** C11, Linux-first, Vulkan-first  
**Editor direction:** Separate C++/Qt application using the public C tooling API  
**Status:** Strategic architecture and staged engineering plan; not a claim that every listed feature is implemented.

---

## 0. Executive direction

Ramanuj is intended to become a complete real-time game-development engine and a high-capability simulation platform. It must be able to support small independent games, technically demanding AAA-style productions, cinematic work, large simulated environments and developer-created systems that were not anticipated when the engine was designed.

The target is not a fixed collection of impressive demonstrations. It is an engine whose architecture allows capabilities to be added, combined, profiled, debugged, replaced and scaled without repeatedly redesigning the foundation.

The central product requirement is:

> A developer should be able to create a complex result by composing reusable engine capabilities, while retaining the option to replace or extend any important part with custom code, data, shaders, graphs or plugins.

Ramanuj therefore needs four qualities at the same time:

1. **Breadth:** a wide range of production systems, from geometry and physics to audio, AI, cinematics and tooling.
2. **Depth:** advanced implementations, not superficial feature checkboxes.
3. **Composability:** subsystems communicate through stable contracts and can be combined into larger behaviours.
4. **Usability:** powerful workflows are exposed through clear editors, visual graphs, useful defaults, reusable templates and diagnostics.

No engine can literally implement every possible future feature in advance. The practical route to “unlimited possibilities” is a carefully bounded core with powerful extension points. Ramanuj should ship strong built-in systems and make it possible to build new systems on top of them.

### What “AAA-capable” means

AAA-capable means that Ramanuj provides the runtime technology, scalable rendering, simulation, asset pipeline, developer tools, profiling, debugging and production workflows required to build ambitious games. It does **not** mean that an engine automatically creates AAA-quality art, content, design or production values. Those remain the responsibility of the game and its production team.

---

## 1. Product surfaces

Ramanuj should be treated as one platform with several distinct product surfaces.

| Product surface | Responsibility | Must not become |
|---|---|---|
| **Runtime** | Executes projects, games and simulations; supports interactive, offline and headless modes. | A dependency on the editor or a windowing system. |
| **Developer Studio** | Scene editing, asset authoring, visual graphs, inspection, debugging, profiling and project management. | A tool that directly mutates private runtime memory. |
| **Content Pipeline** | Imports, validates, transforms, cooks, versions and packages content. | A collection of one-off import buttons with inconsistent asset formats. |
| **Engine SDK** | Public C API, documented extension points, plugin interfaces, asset formats and samples. | An unstable collection of private headers. |
| **Build and Deployment Tools** | Builds project targets, cooks platform assets, packages releases and validates dependencies. | A process that requires the editor to run the game. |
| **Headless / Simulation Runtime** | Runs worlds, AI, physics, tests, servers and batch simulations without a GPU. | A reduced or fake runtime with different gameplay rules. |

The runtime and SDK are the product foundation. The editor is a client of that foundation, not the owner of it.

---

## 2. Non-negotiable architectural principles

These principles apply to every new subsystem, including advanced systems added years from now.

### 2.1 Stable, layered foundation

- Keep the engine runtime and public APIs native C11.
- Keep Vulkan and GPU-specific implementation details behind renderer/backend boundaries.
- Keep Qt and C++ editor code outside the runtime dependency graph.
- Keep Linux/OS-specific headers inside platform implementation files.
- Use CMake + Ninja, GCC and Clang, CTest, ASan/UBSan and TSan as the baseline development toolchain.
- Evaluate specialist third-party libraries when they can materially improve production quality; wrap them behind Ramanuj-owned C interfaces. Do not reject a strong library merely to claim every algorithm is homemade.

### 2.2 Explicit ownership and authority

Each domain has one authoritative owner for its live state. Other systems communicate through commands, events, handles, queries or published results.

| Domain | Authoritative owner | Other systems receive |
|---|---|---|
| Entity identity and component relationships | ECS / world model | Validated entity and component access through public APIs. |
| Dynamic rigid-body state | Physics service | Transform snapshots, contacts, query results and events. |
| Animation playback and evaluated poses | Animation service | Immutable pose results or explicitly owned pose buffers. |
| AI intent and decision state | AI services / gameplay model | Intent, targets, navigation requests and events. |
| World-sector lifecycle | World / streaming service | Readiness, residency and load/unload events. |
| CPU asset payload lifecycle | Asset manager | Stable asset IDs, handles and documented borrowed views. |
| GPU resources and execution | Renderer backend | Render-resource handles and completion/retirement state. |
| Audio voices and DSP state | Audio service | Commands, spatial parameters and telemetry. |
| VFX simulation state | VFX service/backend | Effect events, render packets and simulation results. |
| Editor modifications | Editor command/transaction layer | Validated commands, undo records and serialized changes. |

No module silently writes another module's private state.

### 2.3 Headless-first simulation

Gameplay, physics, AI, animation evaluation, world state, serialization and server operation must run without creating a window or initializing Vulkan. Graphics, audio hardware and editor tools are optional runtime services.

### 2.4 Capability-based scalability

Every advanced system must query actual hardware and runtime capabilities. It must have a documented lower-cost path where meaningful. The presence of a high-end feature must not make the whole project fail on an entry-level GPU.

### 2.5 Extension rather than hard-coding

Avoid hard-coded effect presets, character rigs, bone names, gameplay names, material types or project-specific behaviour inside engine libraries. Built-in assets and templates may provide defaults, but the engine APIs must remain data-driven and replaceable.

### 2.6 Observable failure

No silent truncation, dropped work, partial success or hidden fallback. APIs must return explicit result codes and diagnostics. Counters must expose capacity drops, skipped work, budget pressure, failed streaming, fallback selection and quality reductions.

### 2.7 Production evidence

A module is not production-complete merely because it compiles or has unit tests. It must demonstrate its complete workflow, integration with dependent systems, stability under stress, measurable performance and useful editor tooling.

---

## 3. The capability map

This is the intended breadth of the engine. It is a long-term capability inventory, not a promise that every item belongs in the next milestone.

### 3.1 Foundation, runtime and platform

**Purpose:** provide the execution substrate for every other system.

Capabilities:
- Core types, math, transforms, quaternions, matrices, curves, geometry queries and coordinate conventions.
- Memory allocator classes, arenas, pools, per-system budgets, leak tracking and GPU memory accounting.
- Generation-checked handles, stable IDs, reflection, serialization and schema migration.
- Job scheduling, dependency DAGs, worker pools, fences, cancellation, prioritisation and telemetry.
- Event queues, typed messages, subscriptions, delivery phases and overflow accounting.
- Runtime lifecycle, fixed-step simulation, frame scheduling, deterministic test mode and headless execution.
- Platform abstraction for filesystem, clocks, threads, input, controllers, windowing, display and device discovery.
- Runtime configuration, feature flags, quality profiles, crash reporting and structured logging.
- C plugin/module loading, ABI versioning, dependency ordering, safe reload, state migration and shutdown guarantees.
- Development, test, profiling, shipping and dedicated-server configurations.

Future platform backends should be added behind the platform contract. Linux remains the initial first-class target; portability should be designed into the boundaries without delaying a reliable Linux implementation.

### 3.2 World model, scenes and large environments

**Purpose:** make small scenes and enormous streamed worlds use the same core world model.

Capabilities:
- Entity/component world model and transform hierarchies.
- Multiple scenes, sub-scenes, nested levels, reusable prefabs and scene instancing.
- World partitioning, sector/cell streaming, asynchronous load/unload and safe cancellation.
- Independent residency domains for CPU data, physics, AI, audio and GPU resources.
- Multi-anchor streaming around players, cameras, vehicles, spectators and server interest regions.
- Priority streaming, predictive look-ahead, memory-budget eviction and pins for critical content.
- Large-world coordinates, floating-origin/rebasing options and precision-aware local simulation.
- Terrain heightfields, sculptable terrain, erosion, caves, SDF volumes and terrain collision.
- Landscape layers, biomes, procedural roads, rivers, settlements, buildings and foliage.
- Persistent world deltas: opened doors, destroyed structures, harvested resources, changed terrain and NPC state must survive unload/reload when the game requires it.
- World-state versioning, save slots, checkpoints, streaming recovery and partial world restoration.
- Spatial queries for visibility, gameplay, physics, audio, AI and simulation services.

A streamed sector is not just a render mesh. It may contain separate render, collision, navigation, audio, gameplay, vegetation and simulation representations with independent loading requirements.

### 3.3 Asset, content and interchange pipeline

**Purpose:** make real production assets dependable, traceable and easy to use.

Capabilities:
- Import, validate, inspect, transform, optimise, cook, cache, version and package assets.
- Meshes, multi-primitive scenes, skeletons, animation clips, morph targets, materials, textures, audio, VFX, terrain, foliage, physics shapes and UI resources.
- Interchange support for glTF/GLB, USD, FBX and other formats through validated importer modules and licensing review.
- Texture processing: mip generation, normal-map handling, channel packing, HDR formats, KTX2 and platform GPU compression.
- Mesh processing: topology checks, tangents, mesh simplification, meshlets, collision proxy generation, LOD generation and virtualized-geometry cooking.
- Character content: skeletons, inverse bind matrices, animation curves, morph targets, facial rigs, groom data, cloth setup and material metadata.
- Audio import and conversion, sample-rate conversion, metadata and streaming preparation.
- Asset dependency graphs, missing-reference detection, duplicate detection and content validation.
- Cooked runtime formats with versioning, CRC/checksums, bounds checking, endianness policy and migration.
- Incremental cooking, content-addressed caching, reproducible builds and background import jobs.
- Asset registry, preview generation, thumbnails, metadata search, tags and collections.
- DCC round-trip workflows and non-destructive source preservation.

Importing a file is not enough. A production asset pipeline must preserve hierarchy, transforms, multiple primitives, materials, animation data, morph weights, skinning information, metadata and dependencies—or clearly report unsupported elements.

### 3.4 Rendering and image formation

**Purpose:** produce high-quality real-time and offline images while scaling to different hardware.

#### Geometry and visibility
- Traditional indexed mesh rendering and instancing.
- GPU-driven culling, indirect drawing and mesh/task shader paths where supported.
- Meshlets, cluster hierarchies, visibility buffers and virtualized geometry.
- Hierarchical LOD, screen-space error selection and streaming of geometry pages.
- Occlusion culling, frustum culling, instance culling and fine-grained visibility.
- Nanite-like high-detail geometry representation as a target capability, not a required copy of Unreal's implementation.
- Point clouds, impostors, billboards and future geometry representations through extensible render-resource interfaces.

#### Materials and shading
- Physically based material model with layered materials.
- Material graphs, reusable functions, parameter collections and instance overrides.
- Surface, subsurface, hair, eye, skin, fabric, water, foliage, terrain, emissive and translucent shading models.
- Decals, texture arrays, virtual texturing, detail maps, triplanar mapping and procedural textures.
- Shader variants, reflection, pipeline caching, asynchronous compilation and error diagnostics.
- Shader hot reload in development builds.

#### Lighting and global illumination
- Direct lighting, physically meaningful light units and multiple light types.
- Cascaded and virtual shadow maps, contact shadows and soft shadow options.
- Probe-based and SDF-based scalable global illumination.
- Screen-space and temporal lighting techniques.
- Optional hardware ray tracing for reflections, shadows, GI and path-traced modes where supported.
- Light baking and mixed baked/dynamic workflows for appropriate projects.
- Volumetric lighting, fog, participating media and atmospheric scattering.
- Realistic sky, sun, moon, stars, cloud layers and time-of-day lighting.

#### Post-processing and camera
- HDR rendering, exposure, tone mapping and colour management.
- Temporal anti-aliasing, spatial upscaling and optional hardware/vendor upscalers through backend adapters.
- Motion blur, depth of field, bloom, lens distortion, chromatic aberration, film grain and vignette.
- Screen-space reflections, ambient occlusion and contact effects.
- Camera rigs, lens models, focus, aperture, sensor size, shutter, exposure and filmback settings.
- Multi-view, split-screen, render-to-texture and capture pipelines.
- Offline/high-quality cinematic rendering and frame accumulation as a separate render mode.

#### Renderer architecture
- Declarative render graph, resource lifetime analysis, barriers and pass scheduling.
- Render snapshots that isolate GPU consumption from mutable gameplay state.
- Multi-frame-in-flight, timeline synchronization, asynchronous transfers and deferred destruction.
- Capability tiers, VRAM budgets, streaming budgets and detailed GPU telemetry.
- Validation layers, GPU crash diagnostics, renderdoc-friendly markers and deterministic render captures.

### 3.5 Physics, mechanics and physical simulation

**Purpose:** support physically plausible interactions at different fidelity and cost levels.

Capabilities:
- Rigid-body dynamics, broadphase/narrowphase collision, contact manifolds, friction, restitution, sleeping, CCD and triggers.
- Primitive, convex, compound, triangle-mesh, heightfield and signed-distance collision shapes.
- Joint systems: fixed, hinge, slider, cone-twist, ball socket, spring, motors and breakable constraints.
- Character controllers, slopes, steps, moving platforms, swimming and custom locomotion integration.
- Vehicles: wheels, suspension, drivetrain, torque curves, differentials, gears, tire friction, steering, brakes and aerodynamics.
- Ragdolls, physical animation, pose drives and recovery.
- Soft bodies, deformable objects, ropes, chains, cables and procedural constraints.
- Cloth: structural, shear and bend constraints, collision, wind, self-collision options and LOD.
- Hair and fur secondary simulation, strand constraints and body collision.
- Fluids: particle-based, grid-based or hybrid water simulation; buoyancy, splashes, waves, rivers and interaction.
- Destruction: authored fracture, runtime fracture, breakable joints, progressive damage, debris, structural collapse and gameplay damage events.
- Terrain deformation, digging, deformation maps and persistent world changes.
- Physical sensors and queries for gameplay, robotics and simulation use cases.
- Pluggable backend contract for a specialist physics backend where it provides a production advantage.

Not every object should run the same solver. The engine needs selectable simulation models and quality levels, with stable interfaces between them.

### 3.6 Destruction and damage as a connected system

Destruction should not be a single VFX preset. It should be a cross-system capability.

A destruction event may involve:
- Damage accumulation and material/structural thresholds.
- Breakable constraints and authored fracture patterns.
- Runtime fracture or pre-fractured fragment activation.
- Debris rigid bodies and collision proxies.
- Dust, smoke, sparks, fire and other VFX.
- Sound generation and environmental acoustic changes.
- Navigation obstacles and path replanning.
- Gameplay state changes, cover loss and line-of-sight changes.
- Persistent world-state deltas and save/load.
- Render LOD and debris budgets to prevent unbounded cost.

The physics system should report verified physical events. Gameplay decides their meaning. VFX, audio, AI, navigation and rendering react through explicit event/data contracts.

### 3.7 Visual effects and environmental phenomena

**Purpose:** make simple effects easy and complex effects possible without hard-coded engine presets.

#### VFX authoring model
- Node-based effect graphs with parameters, reusable modules, sub-effects and events.
- Emitters with sprite, stretched sprite, ribbon, mesh, decal and volume representations.
- CPU and GPU simulation choices.
- Spawn shapes, bursts, continuous emission, event emission and deterministic seeded random streams.
- Curves, gradients, distributions, colour-over-life, size-over-life and parameter bindings.
- Forces: gravity, wind, drag, attractors, repulsors, vortices, turbulence and custom fields.
- Collision: planes, analytic shapes, depth buffer, distance fields and custom callbacks.
- Collision/death/age/sub-emitter event chains.
- Particle LOD, culling, pooling, budgeting and scalable simulation rates.
- GPU compute dispatch integrated into the render graph and indirect graphics draw integration.
- Reusable VFX functions and user-defined nodes.

#### Built-in effect families
- Fire, flame tongues, embers, sparks and heat shimmer.
- Smoke, steam, dust, ash, fog and volumetric clouds.
- Explosions, flashes, expanding fireballs, debris and environmental aftermath.
- Electricity, arcs, plasma-like effects, energy beams and impact effects.
- Water splashes, spray, foam, bubbles, underwater particles and waterfalls.
- Weather: rain, snow, hail, windblown debris, lightning and storms.
- Magic, fantasy, stylised, science-fiction and abstract effects.
- Surface interactions: bullet/impact marks, footprints, wetness, burn marks, scorch, snow accumulation and material response.
- Destruction aftermath and environmental persistence.

#### Example: a complex explosion

A developer should be able to assemble an explosion from separate reusable modules: flash, emissive light, volumetric fireball, smoke, particles, debris, heat distortion, physical impulses, damage events, sound, camera response and persistent environmental effects. Each module can be replaced, scaled or disabled. The engine must not assume every explosion is identical.

Large-scale or spectacular events should use multi-scale representations and authored/parametric models where a full numerical simulation would be unnecessary or too expensive. A game may choose artistic, plausible-physical or specialised scientific fidelity. The engine must make that choice explicit.

### 3.8 Digital humans, creatures and advanced characters

**Purpose:** support believable humans and non-human characters without baking one particular rig into the engine.

Capabilities:
- Skeleton hierarchies, skinning, retargeting and bind-pose correction.
- GPU skinning, dual-quaternion or matrix skinning options and deformation pipelines.
- Sparse/dense morph targets, blendshapes, corrective shapes and GPU morph evaluation.
- Facial rigs, FACS action units, expression libraries, eye direction, lipsync and procedural micro-motion.
- Skin materials with subsurface approximation and higher-quality diffusion options.
- Eyes, cornea, iris, tearline, teeth, tongue and oral cavity materials.
- Hair cards, curves, groom strands, strand rendering, anisotropic scattering and hair simulation.
- Cloth, garments, layered clothing, accessories and collision.
- Muscle, tendon, soft-tissue and body deformation models as optional advanced systems.
- Motion capture import, cleanup, retargeting and pose correction.
- Creature rigs, procedural appendages, tails, wings, tentacles and non-human anatomy.
- Character LOD for skeleton update, skinning, facial animation, hair, cloth and simulation.
- Character assembly assets, rig validation, material presets and reusable templates.

Support for a file format such as MetaHuman DNA or USD belongs in validated importer/tooling modules. It must not make the engine's runtime dependent on one vendor's proprietary representation.

### 3.9 Animation and motion

Capabilities:
- Skeletal animation clips, curves, animation compression and time sampling.
- State machines, transitions, blend trees/spaces and layered animation.
- Additive animation, masks, pose caches and reference poses.
- Root motion, motion warping and trajectory control.
- Inverse kinematics: two-bone, look-at, FABRIK, foot placement, hand targets and custom solvers.
- Animation events, notifies, gameplay hooks and motion/audio/VFX triggers.
- Motion matching and searchable motion databases.
- Procedural animation, locomotion, secondary motion and physics-driven animation.
- Ragdoll blending, partial ragdolls and physical pose recovery.
- Crowd animation LOD and pose sharing where safe.
- Graph debugging, pose inspection, retargeting preview and in-editor playback.

### 3.10 AI, navigation, crowds and life simulation

Capabilities:
- Perception by sight, hearing, proximity, sensors and custom stimulus types.
- Memory, threat models, blackboards, utility scoring and goal selection.
- Behaviour trees, state trees, planners and custom decision systems.
- Navigation mesh generation, runtime tile updates, links, dynamic obstacles and multi-floor navigation.
- A*, hierarchical pathfinding, path corridors, local steering and collision avoidance.
- Crowd simulation with deterministic and parallel update options.
- AI LOD: full, reduced, macro, dormant and wake-up policies.
- Traffic, pedestrian, animal and flocking systems.
- Schedules, routines, relationships, factions, needs and world simulation.
- Squad coordination, tactical positioning, cover, combat decisions and group perception.
- Animation, physics, audio and gameplay integration through public adapters.
- Debug visualisation for perception cones, memory, blackboards, decisions, nav paths and crowd neighbours.

AI should support many styles of game. A tactical enemy, civilian pedestrian, animal, vehicle agent and background crowd member should not require one monolithic AI implementation.

### 3.11 Audio and acoustics

Capabilities:
- Decoding and streaming for common compressed and uncompressed formats.
- Sample-accurate playback, voices, sound cues, buses, mixers and DSP graphs.
- 2D, 3D, object-based and ambisonic audio paths.
- HRTF/binaural spatialisation, distance attenuation, directional cones and Doppler.
- Occlusion, obstruction, material transmission and portal-aware propagation.
- Reverb zones, convolution reverb, early reflections and environmental acoustics.
- Procedural sound generation and user-authored DSP nodes.
- Dynamic music, interactive layers and state-driven mixing.
- Audio emitters, listeners, snapshots, ducking and voice prioritisation.
- Linux audio device backends, device switching, latency reporting and failure recovery.
- Profiling for voices, CPU time, buffers, underruns and streaming.

### 3.12 Gameplay framework and scripting

Capabilities:
- Reusable gameplay components, actors, prefabs and ability/action systems.
- Input mapping, enhanced actions, rebinding and device profiles.
- Interaction, inventory, equipment, combat, damage, health and status effects.
- Quest/task systems, dialogue, objectives and save-game integration.
- Weapons/tools and project-specific gameplay modules.
- Data-driven gameplay definitions and configurable state machines.
- C plugin modules, stable service vtables and hot reload.
- Visual scripting and gameplay graphs built on the same public runtime command APIs.
- Optional embedded scripting language evaluation behind a sandboxed, versioned bridge; the scripting choice is a separate architecture decision and must not leak into the core ABI.
- Debugging, breakpoints, state inspection, call tracing and hot reload.

Visual scripting is for iteration and accessibility, not a reason to hide performance costs. Developers must be able to profile graph nodes and move hot code into native modules.

### 3.13 Networking and multiplayer

Capabilities:
- Client/server authority models and dedicated servers.
- Replication schemas, relevancy, interest management and prioritisation.
- Snapshot interpolation, prediction, reconciliation and rollback where appropriate.
- Networked physics and deterministic simulation policies.
- RPC/command transport, reliable/unreliable channels and congestion handling.
- Session, lobby, matchmaking and connection lifecycle interfaces.
- Authentication hooks, encryption through vetted libraries and anti-cheat integration points.
- Replay capture, server recording, resimulation and network debugging.
- Large-world streaming and multiplayer persistence.

Networking is a major later programme. It should be anticipated in entity identity, commands, replication metadata and ownership contracts now, but it should not be bolted on by allowing arbitrary remote mutation of runtime memory.

### 3.14 UI, interaction, accessibility and input

Capabilities:
- Runtime UI and HUD rendering, layout, anchors, scaling and responsive design.
- Text shaping, localisation, fonts, vector graphics and rich text.
- Menus, controls, data binding, animation, transitions and accessibility labels.
- Mouse, keyboard, gamepad, touch, pen and future XR input.
- Rebinding, input contexts, focus/navigation and controller glyphs.
- Accessibility support: scalable text, contrast options, remapping, subtitles, captions and assistive UI hooks.
- UI editor, widget library, preview states and runtime profiling.

### 3.15 Cinematics, virtual production and cameras

Capabilities:
- Sequencer timelines for transform, camera, animation, facial, audio, VFX, event and custom tracks.
- Keyframe curves, tangent editing, nested sequences, sub-sequences, markers and shot management.
- Camera rigs, camera cuts, lens data, filmback, focus, aperture and exposure.
- Movie/render queue, high-quality capture, offline sampling and deterministic sequence evaluation.
- Live-link style data adapters for motion capture and external devices.
- Virtual cameras, tracking input, lens calibration and camera metadata.
- Multi-display and LED volume workflows through a future display/cluster architecture.
- Timecode, genlock and synchronisation adapters where the production environment requires them.
- In-editor preview, shot review, take management and render diagnostics.

### 3.16 XR, immersive and sensor-driven simulation

Long-term capability family:
- VR/MR/AR presentation backends and input abstraction.
- Stereo/multiview rendering, foveation and late-latching integration points.
- Hand, controller, gaze and body tracking adapters.
- Spatial interaction, anchors, passthrough and scene understanding adapters.
- Sensor simulation: cameras, depth sensors, lidar-like point output, audio sensors and physical measurement interfaces.
- Robotics/training simulation interfaces for controllable time, repeatable scenarios and data export.

This family should be designed as optional platform/device modules, not a dependency of ordinary desktop games.

### 3.17 Developer tools and production studios

The editor must not be just a viewport and inspector. It should grow into a collection of connected authoring tools.

Core studio tools:
- Project browser, project settings, templates and target profiles.
- Scene/world editor, hierarchy, selection, transform gizmos and multi-object editing.
- Content browser, asset metadata, dependencies, thumbnails and import settings.
- Reflection-driven inspector, details panels, collections and property search.
- Material editor and shader diagnostics.
- VFX graph editor and live simulation preview.
- Animation graph, state-machine editor, blend-space editor, skeleton viewer and retargeting tools.
- Digital-human/facial rig and groom inspection tools.
- Physics constraint editor, collision visualisation and simulation debugger.
- AI behaviour/decision editor, navigation inspector and perception debugging.
- Audio mixer, routing graph and acoustic scene visualiser.
- Sequencer, curve editor, camera tools and render queue.
- Terrain/landscape, foliage, procedural world and destruction authoring tools.
- UI/widget editor.
- Visual scripting and custom graph authoring framework.
- Plugin manager, module inspector and SDK samples.
- Build, cook, package and deploy tools.
- Profiler, memory viewer, CPU/GPU timeline, job graph and streaming monitor.
- Validation dashboard, asset audit, dependency checker and project health report.

### 3.18 Profiling, debugging, validation and observability

Every major subsystem needs tools that reveal what it is doing and why.

- CPU/GPU frame profiler and timing history.
- Job graph, worker utilisation, wait reasons and task dependencies.
- Memory by subsystem, allocator tag, asset, sector and GPU heap.
- Streaming queues, load latency, pin reasons, eviction and failed requests.
- Physics body/contact/joint/constraint visualisation and solver counters.
- Animation pose, bone, IK target, blend weight and LOD visualisation.
- AI perception, memory, decision, path and crowd visualisation.
- VFX particle counts, dispatch time, overdraw, collisions and dropped work.
- Audio voices, bus levels, DSP cost, underruns and spatial queries.
- Render graph, pass timings, barriers, transient lifetimes, draw/dispatch counts and GPU validation.
- Asset dependency and shader compilation diagnostics.
- Network packet, replication, latency and prediction diagnostics when networking exists.
- Capture/replay tools and deterministic regression fixtures.

### 3.19 Build, cook, package and ship

Capabilities:
- Reproducible project builds and deterministic asset cooking where possible.
- Target/platform configuration and feature profiles.
- Dependency pruning and unused asset detection.
- Runtime packaging, dedicated server packaging and optional editor-free deployments.
- Versioned project/asset migration tools.
- Crash logs, minidumps and diagnostic bundles.
- Install/update/patch pipelines and content delivery adapters.
- Licensing, third-party notices and asset provenance reports.

---

## 4. The architecture that makes all of this composable

The feature inventory above is broad. The critical engineering work is to make the systems cooperate without tight coupling.

### 4.1 Conceptual architecture layers

```text
                    PROJECTS / GAMES / SIMULATIONS
                                  |
                 GAMEPLAY FRAMEWORK + USER MODULES
                 C PLUGINS / VISUAL GRAPHS / SDK
                                  |
       -------------------------------------------------------
       WORLD MODEL / ECS / SCENES / PARTITION / SAVE STATE
       -------------------------------------------------------
             |                |                 |
         SIMULATION         SERVICES         PRESENTATION
     physics / animation   jobs / events      render graph
     AI / navigation       assets / reflect   VFX / audio / UI
     cloth / fluids        serialization      cameras / capture
     destruction           modules / tools    GPU resources
             |                |                 |
       ---------------- PUBLIC C API CONTRACTS ----------------
       handles | commands | events | snapshots | descriptors
       ---------------- CORE / MEMORY / PLATFORM ----------------
                 C11 runtime foundation, scheduler
```

This diagram is conceptual. Actual build dependencies must be stricter than the diagram: the renderer must not include private physics or ECS internals; the editor must use public tooling interfaces; platform headers must remain isolated.

### 4.2 Canonical cross-system communication

Use a small set of well-defined communication mechanisms:

1. **Commands:** requests to mutate authoritative state. Commands are validated and executed by the owning subsystem.
2. **Events:** facts that have occurred, such as a joint breaking, an entity spawning, a sector becoming ready or a particle collision event. Events do not become a second copy of world truth.
3. **Immutable snapshots:** stable read-only views for render, audio, capture, tools and other consumers.
4. **Handles and stable IDs:** references that survive API boundaries without exposing long-lived raw pointers.
5. **Jobs and fences:** asynchronous execution with explicit dependencies, ownership, cancellation and completion.
6. **Reflected data and versioned assets:** data-driven configuration with validation, migration and editor metadata.
7. **Service interfaces:** narrow versioned vtables for replaceable implementations.

Avoid introducing a universal mutable “everything bus” that allows any module to change any other module's state. That would recreate the monolithic coupling the architecture is intended to remove.

### 4.3 Standard subsystem contract

Every public subsystem should document:
- Purpose and explicit ownership boundary.
- Public header and build target.
- Dependencies and forbidden dependencies.
- Creation/destruction and shutdown order.
- Thread-safety and calling-thread rules.
- Memory ownership, alignment and allocation budget.
- Handle lifetime and stale-handle behaviour.
- Units, coordinate system, time domain and precision policy.
- Error codes, diagnostics and overflow/drop counters.
- Serialization/versioning requirements.
- Headless behaviour and optional hardware dependencies.
- Capability query and fallback policy.
- Unit, integration, stress and performance tests.
- Editor workflow and debug visualisation.

Use the existing ABI conventions: `rmj_` prefixes, `rmj_result`, `struct_size`/version descriptors, generation-checked handles and documented ownership.

### 4.4 Time and simulation policy

Different systems need different time domains:
- Fixed simulation tick for gameplay-critical physics and deterministic logic.
- Variable presentation frame for rendering and UI.
- Audio sample clock for audio scheduling.
- Sequencer/cinematic time for authored playback and scrubbing.
- Real or scaled world time for day/night, schedules and long-running simulations.

The runtime must define conversion and synchronisation rules. No system should quietly treat a 16 ms editor timer as authoritative simulation time. Pausing, slow motion, time scaling, replay, network authority and offline capture must be explicit.

### 4.5 Units, coordinate conventions and numerical safety

Set engine-wide conventions for world units, handedness, up axis, metres/centimetres, angle units, quaternion order, matrix layout, depth range and colour spaces. Public APIs must state units. Importers must convert source conventions at the boundary. Simulation must validate finite values and guard large-world precision.

### 4.6 Determinism and replay

Do not promise bit-identical results from every GPU or physics backend. Instead define determinism levels:
- Strict deterministic mode for supported gameplay/test subsystems.
- Repeatable fixed-step mode with controlled inputs and seeds.
- Best-effort deterministic GPU simulation where vendor behaviour permits.
- Visual/non-deterministic presentation effects.

Record commands, seed values, versioned configuration and relevant world deltas for replay and regression tests.

### 4.7 Multi-scale simulation and budgets

Ramanuj should not attempt to simulate every entity, particle, fluid cell, hair strand or debris fragment at maximum fidelity all the time.

Each system should support a combination of:
- Spatial LOD and distance-based detail.
- Temporal LOD and reduced update frequency.
- Representation LOD, such as rigid-body clusters, proxy geometry or impostors.
- Importance/visibility-based scheduling.
- Explicit per-world, per-sector and per-effect budgets.
- Predictive activation and graceful degradation.
- Quality tiers that can be changed at runtime.

The goal is not to hide missing features behind low detail. The goal is to make very large scenes feasible while allowing the developer to force maximum quality when required and hardware permits.

---

## 5. Developer experience: power without unnecessary complexity

The editor should make common workflows easy and advanced workflows possible.

### 5.1 Three levels of use

- **Beginner:** choose a template, place assets, use presets, connect simple nodes and press Play.
- **Intermediate:** edit components, materials, animation graphs, VFX, AI, physics and world settings; profile and debug behaviour.
- **Advanced:** write C modules, custom shaders, graph nodes, importers, simulation solvers, render passes and platform backends using the SDK.

All three levels should operate on the same underlying project and public APIs.

### 5.2 Shared graph framework, specialised graph tools

Build reusable graph infrastructure for node definitions, pins, types, validation, compilation, execution, serialisation, versioning and debugging. Then create domain-specific graph editors for:
- Materials and shaders.
- VFX and particle simulation.
- Animation and pose logic.
- AI and behaviour.
- Audio and DSP.
- Gameplay and visual scripting.
- Procedural generation and world rules.

Do not force every domain into one giant universal editor. Share infrastructure, keep workflows specialised.

### 5.3 Useful defaults and progressive disclosure

- A newly created system should have a sensible, working default.
- The simple panel should expose the controls most users need.
- Advanced panels should expose solver, rendering, memory and timing controls.
- Expert APIs should expose custom extensions without requiring a fork.
- Presets are starting points, not hidden hard-coded limitations.
- Warnings should explain the problem and offer a repair path.

### 5.4 A complete workflow is the real feature

For every major tool, verify the full workflow: create or import content, edit it, preview it, integrate it into a real scene, save/reload it, package it and profile it. A graph editor without runtime integration is not a completed VFX tool. A character shader without a skinned character in the renderer is not a completed digital-human workflow.

---

## 6. Quality, capability and hardware tiers

Quality tiers must be capability-driven, not just arbitrary labels.

| Tier | Typical target | Expected behaviour |
|---|---|---|
| **Entry** | Integrated graphics and older Vulkan GPUs | Basic PBR, conventional meshes, reduced effects, conservative memory and simulation budgets. |
| **Mainstream** | Current midrange desktop/mobile GPUs | Higher scene complexity, GPU particles, better shadows, richer materials and more simulation. |
| **High** | High-end GPUs | Advanced geometry, heavier GI, high particle counts, higher-resolution simulation and optional hardware ray tracing. |
| **Cinematic / Offline** | Workstation or cloud rendering | Accumulation, expensive lighting, high-resolution assets, extended simulation and deterministic capture workflows where supported. |

A feature must declare its requirements and fallback. For example, hardware ray tracing can be optional while probe/SDF/screen-space methods remain available. GPU skinning can have a CPU fallback for tools/headless validation. Virtualized geometry should coexist with conventional mesh rendering.

Baseline validation must include modest hardware as well as high-end hardware. Current development hardware can validate entry-level behaviour; high-end performance claims require separate representative hardware measurements. Never claim a high-end result from a software renderer or a low-end GPU test.

---

## 7. Implementation order and dependency roadmap

The capability map is the destination. The roadmap is the safe order in which to build it. The order is determined by dependencies and integration risk, not by how visually impressive a feature is.

### Stage 0 — Architecture contract and project baseline

**Goal:** prevent expansion from recreating a fragile monolith.

Deliverables:
- Approve the core dependency graph, domain ownership table and subsystem contract template.
- Establish global units, coordinate conventions, time domains and determinism levels.
- Define feature maturity labels and what a completed milestone means.
- Maintain the live issue ledger and trace each gap to a subsystem and test.
- Ensure the SDK/public headers remain the only editor/runtime boundary.

Exit gate: all new work has a documented owner, dependency, public contract, error model, test plan and editor/debugging plan.

### Stage 1 — Close and harden the current T3.1/T3.2 work

**Goal:** make the current Sequencer and Digital Human milestones truthful and integrated.

Sequencer priorities:
- Fix observable output capacity and trigger overflow.
- Make binding and selected-entity workflows real, not just UI text updates.
- Connect callbacks to actual animation, facial, audio and VFX runtime paths.
- Complete authoring properties, curve editing and authoring Undo/Redo.
- Add direct viewport camera preview and elapsed-time-correct playback.
- Deliver a rendered cutscene integration demonstration.

Digital-human priorities:
- Fix solver pin/unpin behaviour and add lifecycle tests.
- Validate exact retarget source/destination skeleton identity and remove arbitrary small-bone fallback limits.
- Improve retarget scaling and input validation.
- Complete real glTF morph-target import and multi-primitive scene handling.
- Integrate GPU skinning, GPU morph evaluation and skin/hair/eye draw paths.
- Add groom geometry generation and renderable hair LOD.
- Add a real facial rigging/inspection workflow and supported character interchange importer.
- Deliver a rendered character demonstration using an imported rigged asset, not only tiny unit fixtures.

Exit gate: an imported character plays animation, retargets, changes facial expressions, simulates secondary motion and renders through the real Vulkan pipeline. A saved/reloaded sequence drives that character and the rest of the scene through actual runtime services.

### Stage 2 — Complete the game runtime integration spine

**Goal:** make existing modules operate as one coherent game runtime.

Priorities:
- Finish direct swapchain presentation and per-frame render attachments.
- Integrate world terrain payloads and persistent sector deltas.
- Connect animation, AI, physics and ECS through explicit runtime adapters.
- Complete dynamic NavMesh baking/rebuilding and remaining AI runtime adapters.
- Integrate the VFX indirect graphics pass with render-graph scheduling.
- Add the live audio sink, compressed streaming formats, HRTF and physics-based occlusion bridge.
- Complete plugin file watching, cross-size state migration and dependency reload behaviour.
- Complete editor transform gizmos, scene-driven lighting, import settings and missing content-browser workflows.

Exit gate: a playable streamed sample game runs from the editor and packaged runtime, and the same simulation runs headless. Physics, AI, animation, VFX, audio, world streaming and renderer all interact in one test project.

### Stage 3 — GPU-driven rendering and visual scalability

**Goal:** build the modern renderer capabilities required for very detailed worlds.

Priority sequence:
1. Render backend/swapchain/resource lifetime and graph scheduling hardened.
2. GPU-driven draw submission, indirect commands and GPU culling.
3. Meshlet/cluster asset representation and offline cooking.
4. Hierarchical LOD, cluster visibility and streamed geometry pages.
5. Visibility buffer or suitable material/visibility architecture.
6. Virtualized geometry page cache, prioritisation, eviction and feedback.
7. Scalable GI path: probe/SDF/temporal solutions with optional hardware ray tracing.
8. Volumetric rendering and atmosphere.
9. Water/ocean rendering and simulation integration.
10. GPU profiling, memory budget and regression benchmarks.

Exit gate: real production-scale scenes with detailed meshes demonstrate bounded memory, stable frame time, correct streaming/visibility and quality fallbacks across defined GPU tiers.

### Stage 4 — Complete simulation and environmental breadth

**Goal:** expand from game-object physics into convincing environments.

Programmes:
- Terrain, erosion, caves, SDF and persistent deformation.
- Fluids and water-body simulation with selectable fidelity.
- Advanced cloth, hair, soft bodies and character tissue.
- Structural destruction and debris lifecycle.
- Weather, vegetation interaction, seasons and environmental response.
- Vehicle, aircraft, boat and other specialised simulation models as required.
- Large crowds, animal behaviour, traffic and world routines.

Each programme needs both a useful general-purpose baseline and an extensible specialist interface. Do not create one solver that pretends to solve every physical domain.

### Stage 5 — Production studios and visual development

**Goal:** make the engine genuinely efficient for developers, not only technically capable.

Programmes:
- Material graph and shader authoring.
- VFX graph and simulation preview.
- Animation graph, motion matching and retargeting tools.
- Facial rig, groom and character authoring tools.
- Physics and destruction authoring.
- AI behaviour and navigation editor.
- Audio mixer, DSP graph and acoustic preview.
- Procedural world/terrain/foliage tools.
- Visual scripting and gameplay graph.
- UI editor, localisation and accessibility validation.
- Full profiler, diagnostics dashboard and build/cook UI.

Exit gate: representative developers can complete common workflows without editing engine source, while experts can extend the same tools through the SDK.

### Stage 6 — Multiplayer, XR and advanced simulation

**Goal:** extend the engine into networked and immersive projects without destabilising the core.

Programmes:
- Network authority, replication, prediction, reconciliation and rollback.
- Dedicated server build, replay and network profiling.
- XR render/input backends.
- Virtual production multi-display synchronisation and camera tracking.
- Sensor/robotics/training simulation interfaces where demanded by real projects.

Exit gate: each optional platform or product family has its own reference project, validation matrix and deployment path.

### Stage 7 — Production readiness and SDK maturity

**Goal:** turn the platform into something external teams can depend on.

Deliverables:
- Stable SDK/API versioning and migration tooling.
- Documented supported platforms and hardware tiers.
- Reproducible builds and asset cooking.
- Crash reporting and diagnostic bundles.
- Automated project validation.
- Performance baselines and regression alerts.
- Complete samples covering different game genres and workflows.
- Third-party dependency/licence audit and package provenance.
- Backward-compatible project migration policy.
- Release packaging and update mechanisms.

---

## 8. Definition of done: capability maturity levels

Do not use a single checkbox to imply a system is production-ready. Every capability should carry a maturity level.

| Level | Name | Required evidence |
|---|---|---|
| **M0** | Planned | Purpose, expected workflow, dependencies and risks documented. |
| **M1** | Contracted | Public API, ownership, errors, thread rules, serialization and test plan defined. |
| **M2** | Prototype | Core algorithm/API works with focused unit tests and explicit limitations. |
| **M3** | Integrated | Connected to the real runtime services and downstream consumers. |
| **M4** | Production workflow | Usable editor/tool workflow, real imported assets, save/reload, debugging and end-to-end sample. |
| **M5** | Scaled and hardened | Stress/performance benchmarks, memory budgets, fallback paths, regression tests and representative hardware validation. |

A tracker milestone may be marked complete at the level defined by that milestone, but the maturity level must remain visible. A shader that compiles is not M4. A GPU compute particle simulation without a render-graph graphics pass is not a fully integrated VFX workflow. A facial solver with synthetic arrays is not a production digital-human pipeline.

### Required evidence for all production systems

- API and ownership contract reviewed.
- GCC and Clang builds; strict warnings.
- Unit and integration tests.
- ASan/UBSan and TSan for relevant code.
- Failure, capacity, malformed-input and cancellation tests.
- Save/reload or content-cook tests where applicable.
- Headless path where applicable.
- Profiling and memory telemetry.
- Real asset/sample integration.
- Editor inspection and debugging tools.
- Performance benchmarks on named hardware.
- Explicit limitations and fallback paths.

---

## 9. Current `main` baseline assessment

This section reflects repository state on `main` at checkpoint **`checkpoint-t3.1-t3.2` (`940cf65`)** (29 December 2026), aligned with [`WORK_TRACKER.md`](WORK_TRACKER.md), [`CAPABILITY_REGISTRY.md`](CAPABILITY_REGISTRY.md), and [`ENGINEERING_ISSUES.md`](ENGINEERING_ISSUES.md).

### 9.1 Strong existing foundation

The repository already documents verified implementation work across 6 CMake presets (`headless` **28/28**; `dev`, `clang`, `asan`, `tsan`, `release` **32/32** each):
- C11 core ABI, math, memory allocators, handles, logging and platform layer.
- Job system, event bus, runtime lifecycle and fixed-step scheduler.
- Sparse-set ECS, transforms, reflection, serialization and project/scene formats.
- Asset manager and glTF/GLB import path (incl. skins, animations, `CUBICSPLINE`, ancestor transform baking, **morph targets & `weights` channels, `.rmjmesh` v3**).
- Native physics service with rigid bodies, joints, CCD, vehicles, character controller and destruction events.
- Vulkan render graph compiler, immutable render snapshots, PBR pipeline, cascaded shadows, GPU allocation, deferred resource retirement, and `caps.has_tessellation`.
- Qt6 editor shell using public C tooling APIs (`Outliner`, `Content Browser`, `Inspector`, `Log`, `Viewport`, `SequencerPanel`, `FacialRigPanel`).
- World partition and asynchronous sector streaming.
- Animation skeleton/clip/state-machine/blend-space/layer/IK/root-motion/ragdoll/graph/event systems.
- AI perception, blackboard, behaviour tree, utility AI, navigation, parallel crowd LOD and `rmj_ai_runtime` autonomous bridge.
- GPU compute VFX simulation and particle alive-index compaction.
- Gameplay module ABI v2 and hot-reload foundation.
- Spatial audio/DSP foundation.
- **T3.1 Sequencer (14/14 complete, `M3`):** 8 track types, `BEZIER` tangents, `RSEQ` v2, overflow counters/`RMJ_ERR_CAPACITY`, `rmj_seq_runtime` bridge (anim/FACS/audio/VFX), `Bind Sel`, 64-snapshot Undo/Redo, `CurveEditorWidget`, `Preview Cam` override (`[SEQ CAM]`), `QElapsedTimer`, `cutscene_render.unit`.
- **T3.2 Digital Human Pipeline (20/20 + 9/9 Final Integration Gate complete, `M3`):** bounded PBD pin/unpin, exact retarget identity & `>64` bones, FACS `isfinite()`, `.rmjmesh` v3 & glTF morphs/`weights`, `#usda 1.0` + DNA v2 header + DNA JSON importers, GPU vertex-CSR morph compute (`<1e-4` CPU parity), SSBO skinning, skin SSS, eye refraction, tessellated Marschner hair (`hair_tess=1`), `FacialRigPanel`, `digital_human_integration.unit`.

These are meaningful foundations. They are not a reason to reduce the ambition of the engine.

### 9.2 Confirmed remaining gaps & deferred limits

| Area | Existing foundation | Remaining documented gap |
|---|---|---|
| World streaming | CPU/physics/AI/GPU sector domains and async loading | Terrain/heightfield payload integration, persistent sector-delta save/load, in-flight budget reservation (`ENG-004`–`ENG-006`). |
| Physics | Native rigid-body solver, constraints, CCD, vehicles, ragdoll and destruction events | Coupled constraint solving/warm starting, stress coverage, fault injection (`ENG-001`–`ENG-003`). Runtime fracture/debris remains a consumer of events. |
| Assets | glTF skins, animations, `CUBICSPLINE`, ancestor bake, **morph targets & `weights` channels (`.rmjmesh` v3)** | Multi-primitive scene import (`ENG-010`), KTX2/BC/ASTC compression, meshlet/LOD cooking (`T3.3-B`/`C`), DDC cache, full USD/FBX. |
| Renderer | Render graph compiler, snapshots, PBR, CSM, Vulkan backend, `vk_human` GPU passes | Swapchain presentation via SDL3 / Qt6 `QWindow`+`QVulkanInstance`, per-frame attachments, async queues, TLSF allocator, staging→VBO/IBO barriers, live render-graph execution (`T3.3-A`, `ENG-011`, `ENG-012`), plus `T3.3-B`–`T3.3-F`. |
| Editor | Qt shell, Outliner, Inspector, Content Browser, Viewport, `SequencerPanel`, `FacialRigPanel` | Transform gizmos, scene-driven lighting, JPEG/KTX2 (`ENG-013`), native `QWindow`+`QVulkanInstance` viewport (`T3.3-A`), deeper authoring studios. |
| Navigation/AI | NavMesh, indexed A*, perception, iterative BT/utility AI, parallel crowds and `rmj_ai_runtime` | Geometry/heightfield NavMesh baking, dynamic tile rebuild (`ENG-018`), ECS adapter, reactive BT decorators and advanced ORCA (`ENG-019`). |
| VFX | CPU authoring/runtime model, GPU compute simulation, alive-index compaction and indirect command generation | Main-pass `vkCmdDrawIndirect` graphics integration (`T3.3-A`, `ENG-020`), async render-graph dispatch, depth/SDF collisions and emitter graph UI. |
| Audio | WAV decode, DSP, buses, reverb zones, spatialisation and command ring | Live Linux device sink, OGG/FLAC, HRTF and physics occlusion bridge (`ENG-022`). |
| Hot reload | Versioned module ABI v2, dependency tracking, rollback and state migration | OS `inotify` watcher, cross-size ECS pool migration and cascading dependent reload (`ENG-021`). |
| Sequencer (`M3`) | T3.1 14/14 complete (`rmj_seq_runtime`, `RSEQ` v2, Undo/Redo, Bezier editor, camera preview, `cutscene_render.unit`) | Production workflow polish (`M4`): nested sub-sequences/shots, offline movie/render queue, take management, packaged-project sample. |
| Digital humans (`M3`) | T3.2 20/20 + 9/9 gate complete (GPU morph/skinning, SSS/eye/tessellated hair, `.usda`/DNA v2/JSON, `FacialRigPanel`, `digital_human_integration.unit`) | Production limits (`ENG-024`): binary `.usdc` Crate and MetaHuman DNA gen `!= 2` return `RMJ_ERR_UNSUPPORTED_VERSION`; `rmj_vk_human_render_frame` expects distinct `rmj_vk_human_mesh*` per simultaneous draw; hero multi-10k-tri DCC sample remains for `M4`. |

### 9.3 Important assessment rule

*Never confuse a completed milestone with a completed engine capability.* T3.1 and T3.2 passed their integration gates (`checkpoint-t3.1-t3.2` / `940cf65`, `M3` in [`CAPABILITY_REGISTRY.md`](CAPABILITY_REGISTRY.md)), while remaining `M4`/`M5` gaps and format limits stay transparently tracked in [`ENGINEERING_ISSUES.md`](ENGINEERING_ISSUES.md).

### 9.4 What is not yet represented as a complete production programme

The current plan should explicitly add future programmes for:
- Full material/shader authoring studio.
- Virtualized geometry and GPU-driven rendering at production scale.
- Modern global illumination, ray tracing options, volumetrics, atmosphere and water.
- Broad fluid, terrain, destruction, soft-body and environmental simulation.
- End-to-end advanced character/creature content import and authoring.
- Full procedural world and environment toolset.
- Visual scripting and domain-specific graph editors.
- Runtime UI/editor, accessibility/localisation and broader input workflows.
- Multiplayer/network replication.
- XR and virtual production multi-display workflows.
- Production build/cook/package/deployment system and mature SDK documentation.

These are roadmap programmes, not claims that the existing code has them.

---

## 10. Cross-system reference scenarios

A platform-level architecture must be validated using scenarios that force modules to work together.

### Scenario A — Destruction of a large structure

1. Gameplay applies damage to a structure.
2. The structure's damage model updates authoritative state.
3. Physics evaluates a breakable joint or fracture threshold.
4. A destruction event is published with stable IDs and bounded payloads.
5. Gameplay decides which structure sections become inactive or damaged.
6. Debris bodies are created within a configured budget.
7. VFX spawns dust, fragments, sparks and smoke.
8. Audio triggers impact, collapse and environmental response.
9. Navigation updates affected tiles/links and AI replans.
10. Renderer streams or activates new geometry and materials.
11. World persistence records the changed structure so it remains changed after sector unload/reload.
12. Profiler and debug tools expose event counts, physics cost, debris count, VFX cost, streaming and memory.

### Scenario B — Rainstorm across an open world

1. Weather state controls precipitation, wind, cloud, fog and lighting parameters.
2. World partition activates weather emitters around relevant anchors.
3. VFX renders rain/spray/splashes with distance and screen-space LOD.
4. Surfaces update wetness using material parameters and bounded render data.
5. Physics/vehicle systems can apply wet-surface friction profiles.
6. Audio adjusts rain layers and reverb/occlusion.
7. AI perception can use weather-dependent visibility/hearing rules.
8. Water systems handle runoff/streams where enabled.
9. World streaming preserves the global weather state and local persistent changes.
10. The editor exposes weather controls, preview, profiling and deterministic capture settings.

### Scenario C — Fully animated digital human in a cinematic

1. Import a rigged character, materials, skeleton, animations, morphs and groom.
2. Validate hierarchy, skin weights, material slots, morph names and asset dependencies.
3. Retarget animation and evaluate the animation graph.
4. Sequencer drives camera, body, facial FACS, audio and VFX tracks.
5. GPU skinning and morph compute generate the deformed mesh.
6. Hair/cloth simulation updates with character motion and collisions.
7. Skin, eye, hair and clothing materials render through the same renderer pipeline.
8. Audio and facial timing remain synchronised.
9. Editor previews, scrubs, edits curves, undoes changes and saves/reloads the sequence.
10. Render queue outputs a high-quality sequence with camera/lens metadata.

### Scenario D — High-detail world at multiple hardware tiers

1. Asset cooking generates meshlets/LODs and streaming pages.
2. World partition loads nearby world cells and the right simulation domains.
3. Renderer chooses appropriate geometry, shadow, GI, texture and volumetric paths from device capabilities.
4. Visibility and streaming systems prioritise what is needed on screen.
5. AI and physics run at appropriate spatial/temporal LOD.
6. Memory budgets prevent uncontrolled accumulation.
7. The same world remains playable at entry, mainstream and high-end settings, with documented quality differences.
8. Capture tools compare quality, timing, memory and streaming latency.

### Scenario E — Developer creates a completely new effect

1. Developer registers a custom VFX node or plugin module.
2. Reflection supplies parameter metadata and editor controls.
3. The graph compiler validates typed inputs, dependencies and execution cost.
4. Runtime schedules CPU/GPU work through the job/render graph contracts.
5. The custom effect consumes public inputs and emits render packets/events without modifying unrelated systems.
6. The effect is serialised, versioned, previewable, profiled and reusable in another project.

This scenario is the test of extensibility. Ramanuj should not need a core-engine rewrite for every new effect concept.

---

## 11. What must never happen

- Do not turn the engine into a collection of disconnected demos.
- Do not claim a feature is finished because a shader compiles or a unit test passes.
- Do not make the renderer own gameplay state.
- Do not make the editor mutate private runtime structures.
- Do not make every simulation depend on Vulkan.
- Do not let one asset importer silently discard unsupported content.
- Do not let buffers silently drop animation, VFX, audio or sequence output.
- Do not hide CPU/GPU/memory costs behind graphs or presets.
- Do not force every game to use one physics, animation, AI or rendering model.
- Do not require high-end hardware for the editor and basic runtime to function.
- Do not copy proprietary engine internals or assume a proprietary format is the engine's canonical runtime format.
- Do not delay all playable end-to-end projects until every advanced subsystem exists.
- Do not abandon the long-term capability map merely because implementation must be staged.

---

## 12. Immediate execution plan

Current progress and next practical steps:

1. **Freeze this capability architecture as the target reference.** *(Done — rev 0.1 baseline adopted in `docs/MASTER_CAPABILITY_ARCHITECTURE.md`.)*
2. **Create a subsystem capability registry.** *(Done — [`CAPABILITY_REGISTRY.md`](CAPABILITY_REGISTRY.md).)*
3. **Map every existing source module and issue to the registry.** *(Done — Rev 0.2 audits all 21 CMake targets, tools, and `ENG-001`–`ENG-024`.)*
4. **Finish the T3.1/T3.2 integration gates.** *(Done — preserved at checkpoint tag `checkpoint-t3.1-t3.2` / `940cf65`, `CAP-015` and `CAP-016` at `M3`.)*
5. **Lock T3.3 rendering specification and platform/GPU decisions.** *(Done — [`T3_3_RENDERING_SPEC.md`](T3_3_RENDERING_SPEC.md) and [`T3_3_FINAL_DECISIONS.md`](T3_3_FINAL_DECISIONS.md): SDL3 runtime adapter, Qt6 `QWindow`+`QVulkanInstance`, permanent offscreen path, Tier 1 RX 550 + Tier 2/3 RunPod validation.)*
6. **Execute `T3.3-A` through `T3.3-F` as a staged GPU-driven rendering programme**, starting with `T3.3-A` (surface provider, SDL3 + Qt6 `QWindow`, swapchain, per-frame attachments, TLSF allocator, staging barriers, live Render Graph execution, indirect VFX graphics pass).
7. **Deliver a complete cross-system sample project** proving world streaming, playable character, physics, AI, animation, VFX, audio, save/load, and editor workflow together, and expand simulation/developer-studio/networking/XR programmes in dependency order.

The registry is the engineering source of truth for maturity. This master architecture defines what Ramanuj is intended to become; [`WORK_TRACKER.md`](WORK_TRACKER.md) records verified milestone tasks; [`ENGINEERING_ISSUES.md`](ENGINEERING_ISSUES.md) records defects, limits, and hardening; [`CAPABILITY_REGISTRY.md`](CAPABILITY_REGISTRY.md) links them together.

---

## 13. Companion documents

Implemented / active companion documents:
1. [`CAPABILITY_REGISTRY.md`](CAPABILITY_REGISTRY.md) — audited feature inventory with owner, maturity (`M0`–`M5`), API, dependencies, `ENG-*` links, and evidence.
2. [`T3_3_RENDERING_SPEC.md`](T3_3_RENDERING_SPEC.md) — detailed engineering specification for `T3.3-A` through `T3.3-F`.
3. [`T3_3_FINAL_DECISIONS.md`](T3_3_FINAL_DECISIONS.md) — finalized SDL3, Qt6 `QWindow`+`QVulkanInstance`, offscreen retention, and RX 550/RunPod tier decisions.

Planned companion documents (split out as implementation grows):
4. `SYSTEM_CONTRACTS.md` — standard module contract template and cross-system data flow rules.
5. `SIMULATION_ROADMAP.md` — rigid/soft/fluid/cloth/hair/destruction/terrain/weather systems and fidelity levels.
6. `DEVELOPER_STUDIO_ROADMAP.md` — graph framework and domain-specific editors.
7. `CONTENT_PIPELINE_ROADMAP.md` — importers, DCC interchange, cooking, compression and asset validation.
8. `NETWORKING_XR_ROADMAP.md` — later optional programmes.
9. `PRODUCTION_QUALITY_GATES.md` — maturity criteria, benchmark rules and release evidence.

These companion documents reference this master architecture and must not redefine the core ownership or dependency rules independently.

---

## 14. Closing direction

Ramanuj should aim to be more than a renderer with physics, or a game framework with an editor. It should be a composable creation and simulation platform: one that provides strong built-in systems, gives developers coherent visual tools, exposes native extension points and scales from modest hardware to high-end production systems.

The goal is ambitious, but it must remain engineering-led. We should build the foundations that make extraordinary features possible, integrate every subsystem into real workflows, and measure whether the result is correct, fast, stable and genuinely easier to use.

**Do not reduce the destination. Sequence the work, strengthen the foundations and prove each capability end to end.**
