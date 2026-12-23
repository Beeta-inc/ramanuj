# Module Dependency Graph and Contracts

## Module layers

1. Platform: Linux OS integration, filesystem, clocks, threads, window/input.
2. Foundation: core types, math, memory, containers, logging, profiling.
3. Services: jobs, events, reflection, serialization, asset manager, module registry.
4. Runtime model: ECS, scene, world, streaming.
5. Simulation: physics, collision, animation, AI, navigation, destruction, deformation.
6. Media: renderer/RHI/Vulkan, audio, VFX, UI.
7. Framework: gameplay, scripting, networking.
8. Tools: editor, importers, studios, profiler UI.

## Contracts

| Module | Owns | Must not own |
|---|---|---|
| Core | Fundamental types, diagnostics | Game state |
| Memory | Allocator implementations | Arbitrary object lifetime policy |
| ECS | Entity/component storage | Physics solver internals |
| Jobs | Task execution | Game decisions |
| Events | Queues and delivery | Persistent world truth |
| Assets | Asset IDs, loading, CPU payload lifecycle | GPU device objects |
| Serialization | Encoding/decoding | Application policy |
| Scene/world | World data and sector lifecycle | Vulkan allocations |
| Physics | Active simulation state and contacts | Editor viewport state |
| Animation | Pose evaluation data | GPU command buffers |
| AI | Perception and decision state | Rendering internals |
| Renderer | GPU representations and execution | Gameplay state |
| Audio | Playback and audio resources | Scene ownership |
| Networking | Transport and replication protocol | Unrestricted component mutation |
| Editor | Editing UX and transactions | Runtime private structures |

## Dependency constraints

- `core` depends on no engine subsystem.
- `memory` may depend on core only.
- `ecs` may depend on core, memory and containers.
- `physics` may depend on core/math/memory and its own collision interfaces; it must not include renderer headers.
- `renderer` may consume render snapshots and asset payload interfaces; it must not mutate ECS or physics state.
- `editor` depends on public tooling APIs, not private runtime headers.
- Platform-specific headers remain inside `platform/linux` or backend implementation files.

## Interface rule

A module may expose public headers under `include/ramanuj/<module>/`. Private headers stay under the module's source tree. Cross-module communication uses documented APIs, handles, events or immutable snapshots.
