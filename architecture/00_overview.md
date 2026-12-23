# Ramanuj AN — Architecture Overview

**Status:** Proposed baseline v1.0  
**Engine language:** C11  
**Initial platform:** Linux desktop  
**Graphics backend:** Vulkan-first  
**Editor:** Separate C++ application using the public C API

## Mission

Ramanuj is intended to be a complete real-time game-development engine and a high-capability simulation platform. It must support complete game production, not merely provide a renderer or physics library.

The architecture has three product surfaces:

1. **Runtime:** executes games and simulations, including headless/server operation.
2. **Development tools:** editor, asset pipeline, material/animation/VFX/audio tools and profiler.
3. **Engine SDK:** stable C interfaces, project formats, import pipeline and documented extension points.

## Architectural rules

- Runtime simulation must work without a graphics device.
- The renderer consumes immutable or explicitly synchronized snapshots; it does not own gameplay state.
- Physics owns active dynamic-body simulation state. ECS transforms are synchronized at defined boundaries.
- Editor code is not required by packaged games.
- No subsystem may depend on another subsystem's private implementation.
- All asynchronous work has explicit ownership, cancellation and shutdown semantics.
- Every major feature has independent tests and measurable acceptance criteria.
- Advanced features must have hardware-appropriate fallback paths.

## Initial technology decisions

| Area | Baseline |
|---|---|
| Language | C11 |
| Build | CMake + Ninja |
| Compiler | GCC and Clang |
| Platform | Linux first |
| Window/input | SDL3 candidate; validate dependency/licence before lock |
| Graphics | Vulkan |
| GPU allocation | Evaluate Vulkan Memory Allocator |
| ECS | Sparse-set first |
| Editor | C++/Qt candidate, isolated behind C API |
| Tests | CTest plus dedicated test executables |

These are baseline decisions, not claims that the integrations are already implemented.

## Product-quality definition

"AAA-capable" means the engine supplies the technology, scalability, tools, asset pipeline, debugging, profiling and production workflows needed to build ambitious games. It does not guarantee that every game made with it will have AAA art, content or production values.

## Scope discipline

The first deliverable is a reliable foundation runtime and integrated demonstration. Virtualized geometry, advanced GI, digital humans, fluids and large-scale destruction are later programmes that depend on the foundation.
