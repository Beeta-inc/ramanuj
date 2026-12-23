# Rendering and Vulkan Architecture

## Ownership

Renderer owns GPU resources and command execution. It consumes immutable render snapshots and asset payload interfaces. No gameplay, AI, world or physics module includes Vulkan headers.

## RHI

Expose only engine-required GPU operations: device capabilities, buffers, images, samplers, pipelines, descriptors, command recording, synchronization and presentation. Do not attempt to abstract every possible graphics API feature.

## Vulkan backend

Own instance/device selection, queues, swapchains, command pools, descriptors, pipelines, synchronization, memory allocation, resource retirement and validation integration.

## Render graph

Passes declare resource reads/writes and dependencies. The graph derives execution order, transitions, synchronization and transient resource lifetime. Support multiple pipelines (forward/deferred/hybrid) rather than hard-coding one universal frame.

## Initial frame stages

Visibility/depth, shadows, opaque geometry, lighting, transparency, volumetrics, post-processing, UI and presentation. Actual passes are configuration/pipeline dependent.

## Geometry roadmap

Conventional mesh rendering -> robust LOD -> meshlets -> GPU-driven submission/culling -> streaming -> virtualized geometry research. Virtualized geometry is not a first milestone.

## Lighting roadmap

PBR baseline -> robust shadows -> probes/SSR -> scalable GI -> optional hardware ray tracing and advanced GI. Every expensive feature has a fallback.

## Device capabilities

Query required Vulkan features/extensions at startup. Build quality profiles from capabilities and memory budgets. Never assume SDK availability means hardware support.

## GPU lifetime

Use fences/timeline semaphore values to retire resources safely. Frame resources must not be recycled while the GPU still references them. Validate synchronization with Vulkan validation layers in development.
