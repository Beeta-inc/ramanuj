# Editor Architecture

## Separation

The editor is a client of the engine's public tooling API. C++/Qt is permitted. Runtime and packaged games do not depend on editor libraries.

## Initial process model

Start with an editor process linked to the engine shared library through public C APIs. Consider a separate runtime process later if isolation, crash recovery or collaboration justify it.

## Editing model

All modifications are explicit commands/transactions: create/delete entity, set property, add/remove component, assign asset, save scene. This provides undo/redo, validation and future collaboration.

## Editor systems

World viewport, hierarchy, inspector, asset browser, console, profiler, material graph, animation graph, VFX graph, audio tools and project settings.

## Rules

- Never expose private runtime structures to the editor.
- No direct mutation of physics internals.
- Validate edits before committing.
- Use stable IDs for assets and entities.
- Support play-in-editor without corrupting authoring state.
- Keep editor viewport rendering distinct from game camera/render configuration.
