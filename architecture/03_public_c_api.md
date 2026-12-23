# Public C API and ABI Policy

## Naming

- Public symbols use `rmj_` prefix.
- Public types use `rmj_` prefix.
- Public headers live under `include/ramanuj/`.
- Private implementation types are opaque wherever practical.

## Result handling

Public functions that can fail return `rmj_result`. Functions returning handles must document the invalid value. Destruction functions accept null where practical and are safe to call once on a valid object.

## Descriptor structures

Extensible public descriptors begin with `struct_size` and, when needed, `version`. Callers zero-initialize descriptors and set `struct_size = sizeof(desc)`. New fields are appended, not inserted into the middle of an established ABI structure.

## Handles

Persistent resources use index + generation handles or stable 64-bit IDs. Handles are validated at use. A stale generation must fail safely.

## Ownership

Every API documents:
- Whether inputs are borrowed or copied.
- Whether outputs are owned by the caller.
- How long returned pointers remain valid.
- Which thread may call the function.
- Whether the function may block.
- Whether it is safe during shutdown.

## ABI policy

The initial project may evolve APIs freely before a stable SDK release. Once declared stable, breaking changes require a major API version and migration notes. Internal structures are not ABI promises.

## Error model

No silent success on failed allocations, file reads, device creation or resource lookup. Diagnostics provide context; return codes provide machine-readable status.
