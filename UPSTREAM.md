# Upstream scaffold

Menagerie Lite follows the native asset organization of
[google-deepmind/mujoco_menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/f3b6013629c7b94f8ee93fd977b161fa8350f9bc),
pinned at `f3b6013629c7b94f8ee93fd977b161fa8350f9bc` (2026-10-23).
The current-repository refactor keeps Menagerie Lite's Git history and existing
assets rather than replacing the repository with an upstream fork.

| Local file | Upstream source and treatment |
| --- | --- |
| `format_xml.py` | Copied unchanged; Apache-2.0 copyright retained. |
| `catalog.py` | Adapted root `MODEL_MAP` and preview overrides, pruned to local native models; independent of the legacy application manifest. |
| `test/model_test.py`, `test/model_dir_test.py` | Adapt upstream native control/no-warning and layout checks to unittest and the retained local inventory. Apache-2.0 headers retained. |
| Family `scene*.xml` | Presentation structure adapted from `unitree_g1/scene.xml`, using local model references, names, and ground heights. Upstream G1 license retained in `LICENSES/MuJoCo-Menagerie-G1.txt`. |
| `unitree_g1/g1.xml`, `unitree_g1/scene.xml` | Exact standard G1 model and scene copied from upstream revision `370c43965323c0944b433b202aac5058b5f907a9`, including position servos, automatic contacts and the `stand` keyframe. Actual notice in `unitree_g1/LICENSE.Menagerie`; hashes in `unitree_g1/provenance/menagerie.json`. The earlier MJX configuration is frozen under `unitree_g1/provenance/retired_variants/`; MJX runtime support remains deferred. |
| `realsense_d435i/` | Complete D435i family copied from upstream revision `370c43965323c0944b433b202aac5058b5f907a9`, with unchanged model, meshes, preview and upstream notices. Upstream has no scene; a local wrapper supplies a light and lowered floor. Local scope in `realsense_d435i/LICENSING.md`; source hashes in `realsense_d435i/provenance/menagerie.json`. |
| `Makefile`, `.pre-commit-config.yaml`, `.github/workflows/build.yml` | Adapt upstream development and native validation patterns; browser compatibility is deferred. |
| Family README/changelog and root docs | Follow upstream organization using local inventory, notices, and provenance. |

Apache-2.0 terms for copied/adapted Python tools remain in
[LICENSES/Apache-2.0.txt](LICENSES/Apache-2.0.txt). Asset-specific notices remain
with each family; see [LICENSING.md](LICENSING.md).

## Native ownership and preservation

- The active collection has five models across three families (`lumo`,
  `unitree_g1`, `realsense_d435i`), classified as Humanoids or Miscellaneous
  using upstream category values. D435i is a fixed, zero-DoF asset without
  simulated camera or IMU definitions.
- Lumo is one family with two cataloged model/scene pairs (position-actuated
  fixed-head 29-joint `lumo/lumo.xml` and unactuated Dex3-1 `lumo/lumo_with_hands.xml`)
  plus the derived unactuated standalone target `lumo/lumo_mjlab.xml`.
  `lumo.xml` is the source of truth: it fuses static torso/head/sensor and hand
  leaf bodies into their moving parents, attaches `foot_collisions.xml` and
  `neck_handle_collisions.xml`, and defines G1-style position servos (`kp=500`,
  `dampratio=1`, implicitfast at `0.002 s`) with Lumo effort limits and symmetric
  `0.037 m` upper-arm/forearm collision capsules. `scripts/build-lumo-mjlab.py`
  derives `lumo_mjlab.xml` by inlining `<attach>` sub-models and stripping
  `<option>`, `<default>`, and `<actuator>`. The separate simplified model is
  retired under `lumo/provenance/retired_simplified/`, outside the active catalog.
- Astro conversion/refinement originals and records are preserved byte-for-byte
  under `lumo/provenance/`. The native Dex model retains its dynamics, finger
  definitions, silver hand visuals, and `fist` keyframe, and stays aligned with
  `lumo.xml` on non-hand colliders and `0.037 m` arm radii.
- G1 offers standard Menagerie `g1.xml` with position servos and the
  ProtoMotions boxfeet model with torque controls. Standard model and scene
  bytes match the pinned upstream receipt. The former hand and MJX models,
  scene contact pairs and saved poses are frozen under
  `unitree_g1/provenance/retired_variants/`; they are outside the active catalog.
- Native MuJoCo loads each copied family without global metadata (with
  `foot_collisions.xml` and `neck_handle_collisions.xml` copied alongside
  `lumo/lumo.xml`).
- Lumo body/unactuated-model material is released under Apache-2.0. Unitree and
  ProtoMotions material retains its own notices.

## Retired and omitted machinery

The archived legacy families (`astro_p1`, `atom_p3`, `soma23`), legacy Astro
generation scripts, and deferred Workbench/CLI/URDF application machinery
(`src/`, `tests/`, `manifest.json`, `scenes/`, `terrains/`, `hatch_build.py`)
have been retired. `pyproject.toml` configures a non-packaged `uv` project
(`package = false`) with pinned MuJoCo `3.11.0` and `lxml`. MJX runtime support
remains deferred. Native `make all` is the acceptance gate.

See the [accepted scope](docs/adr/0011-upstream-asset-structure-first.md),
[Astro consolidation scope](docs/design/astro-p2-variants.md), and
[research report](docs/research/mujoco-upstream-contract.md).
