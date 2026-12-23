# Architecture Principles

## 1. Dependency direction

Dependencies flow from high-level orchestration toward lower-level services through narrow interfaces. Low-level services never depend on the editor or game-specific logic.

## 2. Ownership

Every allocation, handle, pointer and asynchronous result must have a documented owner and validity period. Persistent cross-module identity uses handles or stable IDs, not raw pointers.

## 3. State authority

Every mutable state domain has one authoritative owner. Other systems consume snapshots or issue commands.

- Physics owns active dynamic-body state.
- ECS owns entity identity and component relationships.
- Asset manager owns asset identity, loading state and CPU-side asset lifetime.
- Renderer owns GPU resource representations.
- Audio runtime owns playback voices and audio-device resources.
- Editor owns editing transactions, not private runtime state.

## 4. Explicit scheduling

System order, read/write access and synchronization points are declared. Accidental call order is not an architectural contract.

## 5. Failure handling

Public functions return explicit results. Partial initialization must unwind safely. Resource failures must not leave unrelated modules corrupted.

## 6. Scalability

Features declare capability requirements and fallback paths. Quality tiers are policy/configuration, not separate incompatible engines.

## 7. Observability

Subsystems expose logs, counters, traces and profiling scopes. Performance claims require repeatable benchmarks with recorded hardware and workloads.

## 8. Compatibility

Public API and file formats are versioned. Internal structures may change; public ABI changes follow an explicit compatibility policy.

## 9. Testability

Core algorithms run without a window or GPU wherever practical. Simulation and serialization have deterministic regression fixtures where possible.

## 10. Avoid premature complexity

Start with sparse-set ECS, a clear job pool and a small render graph. Adopt more complex storage, scheduling or rendering techniques only when profiling or product requirements justify them.
