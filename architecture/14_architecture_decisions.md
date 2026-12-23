# Architecture Decision Records

This document records decisions that shape the engine. Change a decision through a written proposal with motivation, alternatives, consequences and migration impact.

## ADR-001: C11 engine core

**Decision:** C11 is the engine implementation and public API baseline.  
**Reason:** Explicit control, portable C ABI, continuity with existing work.  
**Consequence:** Higher-level tools may use C++ but cross the boundary through C interfaces.

## ADR-002: Linux-first platform

**Decision:** Linux desktop is the initial supported platform.  
**Reason:** Focus engineering effort and validate a native workflow.  
**Consequence:** Platform code is isolated so later ports remain possible.

## ADR-003: Vulkan-first rendering

**Decision:** Vulkan is the first and primary graphics backend.  
**Reason:** Explicit GPU control and Linux-native support.  
**Consequence:** Vulkan headers/types stay inside renderer implementation.

## ADR-004: Sparse-set ECS first

**Decision:** Start with generation-checked entities and sparse-set pools.  
**Reason:** Simple, testable baseline.  
**Consequence:** Archetype storage may be evaluated later using benchmarks.

## ADR-005: Physics state authority

**Decision:** Physics owns active dynamic-body state; ECS receives synchronized state at defined boundaries.  
**Reason:** Prevent competing transform authorities.  
**Consequence:** Explicit commands and synchronization phases are required.

## ADR-006: Editor/runtime separation

**Decision:** Editor is a client of public tooling APIs and is not required by packaged runtime.  
**Reason:** Headless/server operation and independent shipping runtime.

## ADR-007: Render snapshots

**Decision:** Renderer consumes immutable or explicitly synchronized snapshots.  
**Reason:** Prevent render thread access to partially updated simulation state.

## ADR-008: CMake build

**Decision:** CMake is the canonical build graph; Ninja is the recommended generator.  
**Reason:** Modular libraries, tests, tools and configurations.
