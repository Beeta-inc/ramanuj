# Job System and Threading

## Baseline

Use one configurable worker pool. Avoid uncontrolled per-subsystem thread pools. The main thread coordinates application lifecycle and frame boundaries. A render submission thread may be introduced when justified by the renderer design.

## Job contract

A job has a function, user data, optional group/fence, declared dependencies and an ownership rule for user data. User data must remain valid until completion or cancellation.

## Scheduling

- Work queues support parallel jobs.
- Job groups/fences support completion.
- Dependency edges are explicit.
- Worker count is configurable.
- Main-thread pumping is supported to reduce idle waits.
- Instrument queue latency, execution time and worker utilization.

## Data safety

Systems declare reads/writes. Parallel jobs may not mutate the same data without synchronization. ECS structural changes are deferred. Events are delivered at declared phases.

## Shutdown

Stop accepting jobs, cancel cancellable work, drain required jobs, release job-owned memory, then destroy workers. No job may outlive the services it accesses.
