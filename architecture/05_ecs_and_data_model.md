# ECS and Runtime Data Model

## Initial storage

Use generation-checked entity IDs and sparse-set component pools. This is intentionally simpler than a full archetype ECS and gives a testable baseline. Cache query metadata where useful. Re-evaluate archetype storage only after benchmarks.

## Entity identity

An entity is `{ index, generation }`. Destroying an entity invalidates the generation before its slot can be reused.

## Component rules

- Components are data-first and preferably trivially movable.
- Components do not own hidden cross-module resources without explicit lifecycle hooks.
- Structural changes during iteration are deferred to command buffers.
- Queries declare component access (read/write).
- Parallel execution requires non-conflicting access or explicit synchronization.

## Transform

Transform contains local position, rotation and scale. World transforms are derived/cached with explicit invalidation. Physics synchronization is a defined boundary, not an implicit side effect of arbitrary transform writes.

## Physics relationship

An ECS physics component stores configuration and a physics-body handle. Physics owns active dynamic simulation state. Static/editor-authored transforms are submitted to physics through explicit commands. Dynamic results are published back at a simulation boundary.

## Render relationship

Rendering consumes immutable render snapshots containing interpolated transforms and render-facing references. Render code does not hold long-lived pointers into mutable ECS arrays.

## Deferred operations

Entity creation/destruction and component add/remove during active queries are queued and applied at a synchronization point.
