# Memory and Ownership Architecture

## Allocator classes

- System allocator: bootstrap and OS-facing allocations.
- Persistent allocator: long-lived engine objects.
- Arena allocator: scoped temporary work.
- Frame allocator: data valid for a frame.
- Simulation scratch allocator: temporary data within a simulation tick.
- Pool allocator: fixed-size high-frequency objects.
- Asset allocator: loaded CPU asset payloads.
- Streaming allocator: bounded temporary loading/decompression.
- GPU allocator: Vulkan device memory, implemented by renderer backend.

## Allocator interface

An allocator supplies allocate, reallocate and deallocate callbacks with size and alignment. Allocation failure is explicit. Zero-size and alignment behaviour are documented.

## Ownership classes

1. Owned: one subsystem is responsible for destruction.
2. Borrowed: valid only for a documented scope.
3. Shared: reference-counted or managed through a resource manager.
4. Transferred: ownership moves at an API boundary.

Raw pointers are not persistent resource identities.

## Frame and GPU lifetime

CPU frame memory may be reset only after all CPU consumers finish. GPU-visible resources may be retired only after the relevant fence/timeline value completes. Use deferred destruction queues for in-flight resources.

## Diagnostics

Track bytes, allocation counts, high-water marks, tags, leaks in development builds, per-subsystem budgets, streaming peaks and GPU allocations.
