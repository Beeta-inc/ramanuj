# Ramanuj Game Engine

**Ramanuj** is a C11, Linux-first, Vulkan-first real-time game engine and developer toolkit built around strict modular architecture, data-driven pipelines, and hardware-scalable rendering.

The full architectural specification lives in [`architecture/`](architecture/00_overview.md), including the [Master Capability Architecture](architecture/15_master_capability_architecture.md) and [Capability Registry](architecture/16_capability_registry.md).
The engineering plan and live work tracker live in [`docs/ENGINEERING_PLAN.md`](docs/ENGINEERING_PLAN.md) and [`docs/WORK_TRACKER.md`](docs/WORK_TRACKER.md).

> **Note:** The previous prototype state was archived on branch `legacy-null` (commit `57f86d5`) and is kept only for reference and selective algorithm auditing per [`architecture/13_migration_plan.md`](architecture/13_migration_plan.md).

## Core Principles

- **C11 core + stable C ABI:** `rmj_` prefixes, `rmj_result` error codes, `struct_size`-versioned descriptors, `{index, generation}` handles.
- **Explicit ownership & state authority:** Physics owns dynamic bodies; ECS owns identity and component relationships; Asset Manager owns CPU asset payloads; Renderer owns GPU resources; Editor issues transactional commands.
- **Headless-first simulation:** Runtime simulation runs without a window or GPU.
- **Vulkan-first, capability-tiered:** Declarative Render Graph consuming immutable Render Snapshots (`ADR-007`), scaling from entry-level GPUs to high-end ray-tracing hardware.
- **Pragmatic dependencies:** Core architecture is written natively in C11; vetted third-party libraries (VMA, SDL3, cgltf/KTX2, optional Jolt Physics behind C ABI) are evaluated explicitly before integration.

## Build & Test (CMake + Ninja)

Prerequisites: `cmake >= 3.22`, `ninja`, `gcc` or `clang` (plus `vulkan` / `Qt6` when media and editor modules are enabled).

```bash
# Configure, build, and run tests (GCC debug)
cmake --preset dev
cmake --build --preset dev -j6
ctest --preset dev --output-on-failure

# Sanitizers (ASan + UBSan / TSan)
cmake --preset asan && cmake --build --preset asan -j6 && ctest --preset asan --output-on-failure
cmake --preset tsan && cmake --build --preset tsan -j6 && ctest --preset tsan --output-on-failure

# Clang build
cmake --preset clang && cmake --build --preset clang -j6 && ctest --preset clang --output-on-failure

# Release build
cmake --preset release && cmake --build --preset release -j6 && ctest --preset release --output-on-failure
```

## Layout

```text
architecture/       Authoritative architecture specs (00–16)
docs/               Engineering plan & pure work tracker
include/ramanuj/    Public C11 headers (opaque types, rmj_ API)
src/                Private module implementations
  platform/linux/   OS-specific code isolated here
  core/             Types, results, allocators, arenas, pools, handles, logging
tests/              CTest unit, integration, simulation, and regression suites
```

## License

See [`LICENSE`](LICENSE).
