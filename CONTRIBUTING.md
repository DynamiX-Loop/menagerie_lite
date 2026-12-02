# Contributing to Menagerie Lite

Follow MuJoCo Menagerie's native asset organization: a self-contained top-level
family directory, maintained robot XML, separate scene XML, local `assets/`,
README, changelog, and actual license/provenance notices. Preserve imported
source evidence. Keep robot dynamics, controls, contacts, and keyframes in their
appropriate native XML; scene changes must not silently change the robot.

## Development

```bash
make install
make all
```

`make check` checks family layout, maintained XML style, and `lumo/lumo_mjlab.xml` derivation parity. `make test` loads all
five active native model/scene pairs across three families (`lumo`, `unitree_g1`,
`realsense_d435i`), steps each for 0.1 seconds with deterministic controls, checks
existing keyframe reset, verifies `lumo/lumo_mjlab.xml` derivation parity from
`lumo/lumo.xml`, compares robot physics with retained imports, and loads copied
standalone runtime folders. CI runs `make all` with pinned MuJoCo 3.11.0. No
viewer, display, browser, or rendering backend is needed. An optional
`pre-commit install` enables the native layout/style hook.

See [AGENTS.md](AGENTS.md) for AI agent rules and source-of-truth invariants.

## Editing assets

1. Edit the family-root model or scene XML directly. Scenes include a sibling
   model and supply the environment. Keep dependencies relative and family-local.
   `lumo/lumo.xml` is the self-contained source of truth (reusing
   `lumo/foot_collisions.xml` and `lumo/neck_handle_collisions.xml`): edit
   physical geometry and servos in `lumo/lumo.xml` and regenerate the derived
   unactuated `lumo/lumo_mjlab.xml` via `uv run --extra dev python scripts/build-lumo-mjlab.py`.
2. Maintain native model/preview entries in root `catalog.py`, as upstream does.
   Local experiment XMLs are not automatically cataloged. There is no required
   `family.json` and no generation/sync step.
3. Preserve physical descriptions, imported source files, hashes, and notices.
   Nested `mjcf/` imports are historical snapshots, not native authoring targets.
   Astro conversion/refinement originals are retained under `lumo/provenance/`
   with recorded hashes; edit the maintained family-root XML directly.
4. Run `make all` and record changes in the family's `CHANGELOG.md`.

Maintained XML follows upstream style: two-space indentation, double-quoted
attributes, `<foo/>` empty elements, and 120-column wrapping. Run
`uv run --extra dev python format_xml.py --write <file>` for edited XML.
All maintained native XML follows this formatting. Historical XML under
`provenance/` is kept byte-identical and is outside the style gate.

MJX execution remains deferred. Do not regenerate a refined MJCF from URDF
without first reading its family notes: conversion scripts can overwrite
intentional MJCF-only adjustments.

See [UPSTREAM.md](UPSTREAM.md) for the pinned template and deliberate deviations.
