# Migration Plan

## Strategy

Create a clean redesign branch or separate repository. Preserve the original repository and its Git history. Do not overwrite the only working copy.

## Evaluation labels

- Preserve: implementation is correct, tested and fits the new contract.
- Adapt: algorithm is useful but ownership/API/dependencies need change.
- Replace: implementation or architecture is unsuitable.
- Defer: not required for the foundation milestone.

## Initial assessment

| Existing area | Initial disposition |
|---|---|
| Core math | Audit and preserve suitable algorithms |
| Allocators | Redesign interfaces; retain proven implementations |
| Physics | Rebuild contracts; selectively port solver algorithms |
| Map/world | Replace monolithic ownership with services |
| NPC | Rebuild around ECS and separate AI/navigation |
| Vulkan backend | Audit and port low-level work after validation |
| RHI | Re-evaluate around render graph and snapshot model |
| Mesh processing | Audit and selectively port |
| Shader tooling | Preserve useful independent tools |
| Editor | Redesign engine communication and data model |
| Tests | Preserve valid regression cases and expand |

## Porting gate

No subsystem is ported until:
1. Its new contract is documented.
2. Its dependencies are known.
3. Relevant tests exist.
4. Ownership and lifetime are understood.
5. It builds independently.
6. It passes integration tests.

## Repository safety

Tag the last known-good legacy state. Keep legacy build instructions and test results. Use small commits and maintain a migration ledger.
