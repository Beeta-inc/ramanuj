# Runtime Lifecycle and Frame Scheduling

## Initialization

1. Parse configuration.
2. Initialize platform and diagnostics.
3. Initialize memory.
4. Initialize job system.
5. Initialize reflection and serialization.
6. Initialize asset manager.
7. Initialize ECS and world services.
8. Initialize simulation services.
9. Initialize renderer if not headless.
10. Initialize audio/VFX/UI as configured.
11. Load project and startup scene.
12. Enter running state.

Initialization must unwind in reverse dependency order on failure.

## Frame phases

1. Poll platform events and collect input.
2. Translate input into commands.
3. Accumulate elapsed time.
4. Execute zero or more fixed simulation ticks.
5. Publish synchronized world state.
6. Build render snapshot using interpolation alpha.
7. Execute render graph if graphics enabled.
8. Update audio and presentation.
9. Publish telemetry and frame statistics.

## Fixed simulation

Use a configurable fixed timestep and bounded catch-up. Do not silently pass arbitrary variable frame delta into physics. Expose dropped/capped simulation time in diagnostics.

## Simulation phases

Gameplay commands -> pre-simulation -> AI/movement intentions -> animation/root-motion coordination -> physics -> post-simulation events -> transform synchronization -> snapshot.

The scheduler supports declared dependencies; character-specific ordering may vary.

## Shutdown

Stop new requests; stop streaming; cancel/drain jobs; stop simulation; unload world; retire GPU resources after completion; destroy renderer/audio; destroy assets and services; stop jobs; release memory; destroy platform.
