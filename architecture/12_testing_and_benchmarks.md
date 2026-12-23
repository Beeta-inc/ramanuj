# Testing, Validation and Benchmarks

## Test layers

- Unit: algorithms and data structures.
- Integration: module boundaries and lifecycle.
- Simulation: physics, AI, navigation and world behaviour.
- Rendering: Vulkan correctness, graph dependencies and resource lifetime.
- Serialization: valid, malformed, old-version and round-trip data.
- Stress: high entity counts, streaming and resource churn.
- Performance: repeatable workload benchmarks.
- Regression: previously fixed defects.

## Baseline scenarios

1. Dynamic body falls onto terrain.
2. High-speed collision with CCD enabled.
3. Vehicle crosses uneven terrain.
4. Character traverses slopes and steps.
5. NPC routes around static and moving obstacles.
6. Destruction updates gameplay, collision and visuals.
7. Sector streams while player moves.
8. Asset unload/reload with stale handle validation.
9. Scene save/load round-trip and malformed input.
10. Headless server runs world simulation without Vulkan.

## Benchmark reporting

Record CPU/GPU model, driver, OS, build mode, compiler, scene, workload, warm-up, sample count and percentile timings. Track CPU frame, GPU frame, simulation, job overhead, memory, streaming latency and asset load time.

## CI gates

Every change builds with GCC and Clang where practical, passes unit/integration tests, and runs sanitizer configurations. Vulkan tests may use dedicated hardware or a clearly identified software/CI path; do not misrepresent software rendering as representative GPU performance.
