# Simulation Architecture

## Physics

Separate broadphase, narrowphase, contact management, constraint solving, integration, queries and vehicle systems. Support sphere, box, capsule, plane, convex hull, triangle mesh, heightfield, compound and trigger representations. Soft bodies and fluids are separate modules.

Physics has a fixed-step API, explicit force/torque lifetime, collision layers/masks, sleeping, CCD where supported, contact persistence, queries and debug output.

## State authority

Physics owns active dynamic-body state. ECS stores configuration and entity identity. Dynamic transforms are published to ECS at defined boundaries. Rendering consumes interpolated snapshots.

## World

World coordinates terrain, sectors, environment, navigation availability and persistence. Terrain source data is separate from render mesh and collision representation. Sampling, visual geometry and collision must use compatible surface definitions.

## Streaming

Track CPU readiness, GPU readiness and simulation readiness independently. Server/headless mode must not require GPU readiness. Sector unload waits for references and in-flight work to retire.

## Animation

Pipeline: inputs -> graph/state evaluation -> blending -> IK/procedural corrections -> root-motion policy -> physical-animation coordination -> final pose -> render snapshot. GPU skinning consumes pose data but does not own animation state.

## AI

Separate perception, memory, decision-making, navigation and movement. AI chooses intentions; navigation computes routes; character movement executes them; physics resolves physical contact.

## Simulation LOD

Full, reduced, macro and dormant tiers. Transitions preserve identity and relevant state (position, velocity, health, goals, schedule, relationships). LOD changes must not reset actors unintentionally.

## Destruction/deformation

Treat persistent world changes as versioned world data. Render fragments, collision updates and gameplay consequences must be coordinated through explicit events and ownership.
