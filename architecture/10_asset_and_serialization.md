# Asset Pipeline and Serialization

## Asset identity

Use stable asset IDs independent of file paths and memory addresses. Handles include generation/type validation where needed.

## Asset manager owns

Asset registry, dependency graph, load state, CPU payload lifecycle, streaming requests, import metadata and reload notifications.

## Renderer owns

GPU representations, upload state, descriptor/pipeline associations and GPU retirement.

## Pipeline

Source -> importer -> validation -> normalization -> optimization -> cooked runtime representation -> dependency manifest -> runtime load.

## Initial interchange formats

Evaluate glTF for models/animation, KTX2 for texture delivery, and common audio interchange formats. External dependency licences and feature coverage must be reviewed before adoption.

## Serialization

Separate readable project metadata from cooked runtime data. All formats carry magic, version, size/bounds checks and explicit endianness rules. Reject malformed or oversized input safely.

## Migration

Each format version has a migration path or a clear unsupported-version error. Never silently reinterpret an old file as a new layout.
