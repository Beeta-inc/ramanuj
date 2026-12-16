# Ramanuj Engine

A native Linux 3D game & simulation engine written in **native C11 (`gcc`)** with a **Qt6 C++ dev-panels UI (`g++` + `moc`)**, built purely with **GNU `make`** (no CMake).

Licensed under the [GNU General Public License v3.0](LICENSE).

---

## Roadmap, Code Audit & Progress Tracker

Full architectural audit, six-year program to `v1.0`, UE 5.9 feature benchmark, and automated progress tracking live in [`roadmaps_and_progress/`](roadmaps_and_progress/):

- [`roadmaps_and_progress/AUDIT.md`](roadmaps_and_progress/AUDIT.md) — Baseline code audit & capability scorecard
- [`roadmaps_and_progress/ROADMAP.md`](roadmaps_and_progress/ROADMAP.md) — Six-year engineering program (`v0.1` -> `v1.0`)
- [`roadmaps_and_progress/UE5_BENCHMARK.md`](roadmaps_and_progress/UE5_BENCHMARK.md) — UE 5.9 24-volume parity index
- [`roadmaps_and_progress/PROGRESS.md`](roadmaps_and_progress/PROGRESS.md) — Live milestone & Gate verification tracker (`make progress`)

---

## Current Capabilities (Verified against Source)

- **Native Linux Graphics (`Vulkan` Primary + `OpenGL` Fallback)**
  - **Vulkan 1.2+**: Xlib presentation (`VK_KHR_xlib_surface`), offscreen headless rendering + RGBA8 readback, opt-in validation layer, and extension probing/loading for `VK_KHR_acceleration_structure`, `VK_KHR_ray_tracing_pipeline`, and `VK_KHR_ray_query` with GPU BLAS/TLAS construction. *(Note: hardware ray-tracing shaders are not yet implemented; RT/PT rendering currently executes through the CPU SAH-BVH tracer and presents via Vulkan/OpenGL).*
  - **OpenGL 3.3 Core / GLX**: Raster & textured framebuffer presentation fallback (no RT/PT parity yet).
  - **Embedded Shaders**: SPIR-V 1.0 binaries stored in `src/render/spirv_embed.c` (regenerated via `tools/gen_spirv.py`), with reference GLSL in `shaders/`.
- **Multithreaded CPU SAH-BVH Ray & Path Tracer (`src/render/bvh.c`)**
  - Binned SAH BVH with Möller–Trumbore intersection, multi-threaded (`pthreads`) progressive Monte Carlo sampling, Next-Event Estimation, Russian roulette, ACES filmic tonemapping, and linear-to-sRGB output.
- **3D Physics Solver (`src/physics/physics.c`)**
  - Fixed-timestep accumulator with 4 substeps (`240 Hz` internal step @ `60 Hz` tick), sphere/box/capsule/plane colliders, sequential impulse solver with Baumgarte stabilization + Coulomb friction, ball-socket/distance/hinge joints, and raycast / sphere-sweep queries. *(Currently uses pairwise AABB overlap checks and a fixed-size contact buffer; spatial broadphase is scheduled on the roadmap).*
- **World & Binary Map System (`src/world/map.c`)**
  - Terrain heightfield, three navigation layers, PBR material/light/entity/spawn tables, and versioned binary `.rmjmap` serialization (`rmj_map_save` / `rmj_map_load`). *(Geometry currently uses five built-in primitive types prior to Year-2 glTF/asset pipeline work).*
- **Native Multi-Layer NPC Architecture (`src/npc/npc.c`)**
  - **Layer 0 (Simulation LOD)**: Dynamic `LOD0 Full`, `LOD1 Reduced`, and `LOD2 Macro` transitions by viewer distance.
  - **Layer 1 (Character & Physics)**: 7-bone procedural skeleton, per-bone hitbox damage multipliers, armor mitigation, cloth spring sway, and ragdoll physics joint activation on lethal hits.
  - **Layer 2 (Perception & Memory)**: Vision cone with `rmj_physics_raycast` line-of-sight occlusion, sound stimulus propagation, decaying entity memory slots, and a faction relation matrix.
  - **Layer 3 (Cognition & Schedule)**: Utility/GOAP goal evaluation (`PATROL`, `INVESTIGATE`, `ENGAGE`, `FLEE`, `WORK`, `REST`), daily time-of-day schedules, and nav-layer steering.
- **Qt6 Dev Panels UI (`editor/`)**
  - Hand-coded Qt6 C++ interface (`QMainWindow` + four `QDockWidget` panels — no `.ui` files) sharing the `engine.h` C ABI: live viewport with Raster/Raytrace/Path Trace modes, resolution scaling, Map Outliner & Entity Spawner, Multi-Layer NPC Inspector, Physics & Raycast Profiler, and GPU Capabilities Console.

---

## Directory Layout

```text
ramanuj/
├── Makefile                     # Portable GNU Make (gcc/g++ -Werror, debug/release/asan/tsan)
├── .github/workflows/ci.yml     # CI build, Xvfb headless tests, ASan & progress checks
├── roadmaps_and_progress/       # Code audit, 6-year roadmap, UE5 benchmark & progress tracker
├── include/ramanuj/             # Public C11 headers & engine.h C ABI
├── src/                         # C11 engine implementation & CLI runtime
├── editor/                      # Qt6 C++ Dev Panels UI (ViewportWidget, MainWindow)
├── shaders/                     # Reference GLSL shaders
├── tools/                       # gen_spirv.py & progress_tracker.py
└── tests/                       # C11 unit & integration test suite
```

---

## Prerequisites (Linux)

- `gcc`, `g++`, `make`, `pkg-config`, `python3`
- Vulkan headers & loader (`libvulkan-dev`, `mesa-vulkan-drivers`)
- OpenGL & X11 dev libraries (`libgl-dev`, `libx11-dev`)
- Qt6 dev libraries & `moc` (`qt6-base-dev`, `qt6-base-dev-tools`)

On Debian/Ubuntu:

```bash
sudo apt install build-essential pkg-config python3 libvulkan-dev mesa-vulkan-drivers libgl-dev libx11-dev qt6-base-dev qt6-base-dev-tools
```

---

## Building, Sanitizers & Testing

```bash
# Build C11 library, runtime, tests, and Qt6 UI (-Werror enabled)
make -j$(nproc)

# Run C11 test suite + Qt6 offscreen smoke test
make test

# Build optimized release binaries
make -j$(nproc) release

# Build and run AddressSanitizer + UBSan / ThreadSanitizer tests
make -j$(nproc) asan
make -j$(nproc) tsan

# Update & inspect live roadmap progress + automated gate checks
make progress

# Render an 8-spp headless path-traced PPM preview
make run-pt
```

---

## Running

```bash
# Launch Qt6 Dev Panels UI
./build/ramanuj_designer

# Launch standalone runtime (Vulkan primary, or --backend=opengl)
./build/ramanuj_runtime --backend=vulkan --mode=raster

# Headless path tracer export
./build/ramanuj_runtime --headless --mode=pathtrace --width=640 --height=360 --frames=16 --save-ppm=out.ppm
```

### Viewport Controls

| Input | Action |
| :--- | :--- |
| `W` / `A` / `S` / `D` | Move camera forward / left / back / right |
| `Q` / `E` | Move camera down / up |
| `Shift` | Boost camera speed |
| `Right-Mouse + Drag` | Look / orbit camera |
| `1` / `2` / `3` | Switch Raster / Raytrace / Path Trace mode |
| `Escape` | Close standalone runtime window |
