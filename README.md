# Ramanuj Engine

A native Linux 3D game & simulation engine written in **native C11 (`gcc`)** with a **Qt6 Designer / Dev Panels UI (`g++` + `moc`)**, built purely with **GNU `make`** (no CMake).

Licensed under the [GNU General Public License v3.0](LICENSE).

---

## Key Features

- **Native Linux Graphics (`Vulkan` Primary + `OpenGL` Fallback)**
  - **Vulkan 1.2+**: Xlib presentation (`VK_KHR_xlib_surface`), offscreen headless rendering + RGBA8 readback, and automatic probing/loading for `VK_KHR_acceleration_structure`, `VK_KHR_ray_tracing_pipeline`, and `VK_KHR_ray_query` with GPU BLAS/TLAS construction on capable GPUs.
  - **OpenGL 3.3 Core / GLX**: Full fallback raster & textured framebuffer presentation backend.
  - **Zero-dependency Shaders**: Embedded SPIR-V 1.0 shader binaries (`src/render/spirv_embed.c`, generated via `tools/gen_spirv.py`), plus reference GLSL sources in `shaders/`.
- **Ray Tracing & Progressive Monte Carlo Path Tracing**
  - Binned **SAH BVH** (`src/render/bvh.c`) with Moller-Trumbore intersection and multi-threaded (`pthreads`) progressive path tracing.
  - Next-Event Estimation (direct shadows), diffuse/specular importance sampling, emissive materials, Russian roulette, ACES filmic tonemapping, and linear-to-sRGB output.
- **High-Fidelity 3D Physics (`src/physics/physics.c`)**
  - Fixed-timestep accumulator with configurable substeps (default `4` substeps @ 60 Hz = 240 Hz internal solver).
  - Colliders: Sphere, Box (OBB SAT), Capsule, and Plane.
  - Sequential impulse solver with Baumgarte position stabilization, Coulomb friction, and constraints (`RMJ_JOINT_BALL_SOCKET`, `RMJ_JOINT_DISTANCE`, `RMJ_JOINT_HINGE`).
  - Continuous raycast and swept-sphere queries (`rmj_physics_raycast`, `rmj_physics_sphere_sweep`).
- **Full World & Map System (`src/world/map.c`)**
  - Terrain heightfield, multi-layer navigation grids, PBR materials, lights, static/dynamic physics entities, and NPC spawn descriptors.
  - Binary `.rmjmap` serialization (`rmj_map_save` / `rmj_map_load`) and live physics synchronization.
- **Native Multi-Layer NPC Architecture (`src/npc/npc.c`)**
  - **Layer 0 (Simulation LOD)**: Dynamic transitions between `LOD0 Full`, `LOD1 Reduced`, and `LOD2 Macro` by viewer distance.
  - **Layer 1 (Character & Physics)**: 7-bone procedural skeleton, per-bone hitbox damage multipliers (e.g., Head `2.5x`), armor mitigation, cloth spring sway, and ragdoll physics joint activation on lethal hits.
  - **Layer 2 (Perception & Memory)**: Vision cone with `rmj_physics_raycast` line-of-sight occlusion, sound stimulus propagation, decaying entity memory slots, and a faction relation matrix.
  - **Layer 3 (Cognition & Schedule)**: Utility/GOAP goal evaluation (`PATROL`, `INVESTIGATE`, `ENGAGE`, `FLEE`, `WORK`, `REST`), daily time-of-day schedules, and nav-layer steering.
- **Qt6 Designer & Dev Panels (`editor/`)**
  - Live interactive 3D viewport supporting **Raster**, **Raytrace**, and **Path Trace** modes with resolution scaling and camera fly controls.
  - Dockable **Map Builder & Scene Outliner**, **Multi-Layer NPC Inspector**, **High-Fidelity Physics & Raycast Profiler**, and **GPU / RT Capabilities Console**.

---

## Directory Layout

```text
ramanuj/
├── Makefile                    # Pure GNU Make build (gcc + g++ + Qt6 moc, zero CMake)
├── include/ramanuj/
│   ├── core/                   # types.h, arena.h, log.h, platform.h
│   ├── render/                 # rhi.h, vulkan_backend.h, opengl_backend.h, bvh.h, spirv_embed.h
│   ├── physics/                # physics.h
│   ├── world/                  # map.h
│   ├── npc/                    # npc.h
│   └── engine.h                # Top-level C ABI used by runtime & Qt6 designer
├── src/                        # C11 engine implementation & CLI runtime
├── editor/                     # Qt6 Designer UI (ViewportWidget, MainWindow)
├── shaders/                    # Reference GLSL shaders
├── tools/                      # gen_spirv.py SPIR-V binary emitter
└── tests/                      # C11 unit & integration test suite
```

---

## Prerequisites (Linux)

- `gcc`, `g++`, `make`, `pkg-config`
- Vulkan headers & loader (`libvulkan-dev` / `vulkan-headers`)
- OpenGL & X11 dev libraries (`libgl-dev`, `libx11-dev`)
- Qt6 dev libraries & `moc` (`qt6-base-dev`, `qt6-base-dev-tools`)

On Debian/Ubuntu:

```bash
sudo apt install build-essential pkg-config libvulkan-dev libgl-dev libx11-dev qt6-base-dev qt6-base-dev-tools
```

---

## Building & Testing

```bash
# Build C11 static library, standalone runtime, test suite, and Qt6 Designer
make -j4

# Run C11 test suite + Qt6 Designer headless smoke test
make test

# Render an 8-spp headless path-traced PPM preview
make run-pt
```

Build outputs are placed in `build/`:
- `build/libramanuj.a` — C11 static engine library
- `build/ramanuj_runtime` — Standalone native Linux runtime
- `build/ramanuj_designer` — Qt6 Designer & Map Builder IDE
- `build/ramanuj_tests` — C11 unit & integration test binary

---

## Running

### Qt6 Designer (Recommended for Map Building & Inspection)

```bash
./build/ramanuj_designer
# Or open an existing map:
./build/ramanuj_designer --map=world.rmjmap
```

### Standalone Runtime

```bash
# Vulkan (default)
./build/ramanuj_runtime --backend=vulkan --mode=raster

# OpenGL fallback
./build/ramanuj_runtime --backend=opengl --mode=raster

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
