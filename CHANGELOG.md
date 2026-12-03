# Changelog

## 2026-12-03

- Standardize `lumo/` meshes on a real `lumo/meshes/` directory and remove
  `lumo/assets/`, updating `lumo/lumo.xml` and `lumo/lumo_with_hands.xml` to
  `meshdir="meshes"`.
- Derive `lumo/urdf/lumo.urdf` from `lumo/lumo.xml` via `scripts/build-lumo-urdf.py`,
  paired 1:1 with `lumo/lumo_mjlab.xml` (30 links, 29 revolute joints,
  unactuated, 39 capsules reduced to barrel-length cylinders, velocity limits
  from `lumo/provenance/29dof/astro_p2_29dof.urdf`), and wire `--check` and
  parity tests into `Makefile`, `test/model_dir_test.py`, and
  `test/model_test.py`.
- Prune 50 stale and idle docs under `docs/` (keeping ADRs `0011`–`0015` and
  `docs/robots/{description-conventions,astro-three-finger-hand-research}.md`),
  append follow-up notes to ADRs `0013`–`0015`, and update references in
  `CONTEXT.md`, `UPSTREAM.md`, `lumo/README.md`, and `unitree_g1/README.md`.
- Add BeyondMimic-style Lumo actuator modeling report
  (`docs/robots/lumo-beyondmimic-actuator-report.md`) and reproducible
  calculation script (`scripts/lumo_actuator_model.py`), linked from
  `lumo/README.md`.

## 2026-12-02

- Retire archived legacy families (`astro_p1/`, `atom_p3/`, `soma23/`) and
  remove `LEGACY_MODEL_MAP` from `catalog.py`.
- Prune broken legacy Astro conversion/preview scripts (`scripts/*astro*`) and
  deferred Workbench/CLI/URDF application code (`src/`, `tests/`,
  `manifest.json`, `scenes/`, `terrains/`, `hatch_build.py`), while preserving
  ProtoMotions G1 provenance in `unitree_g1/provenance/protomotions.json` and
  wiring `scripts/build-lumo-mjlab.py --check` into `make check`.
- Add `AGENTS.md` codifying native asset structure, `lumo.xml` ->
  `lumo_mjlab.xml` derivation rules, provenance preservation, and validation
  gates.

## 2026-11-25

- Rename the project to Menagerie Lite, the Python distribution to
  `menagerie_lite`, and the import namespace and CLI to `menagerie_lite`.

## 2026-11-24

- Preserve the unactuated Lumo model as `lumo_mjlab.xml`; make `lumo.xml` the
  position-actuated gallery default, retaining native effort limits and the
  unchanged hands variant.
- Archive Astro P1 and SOMA-23, and rename the active Astro P2 family to Lumo.

## 2026-11-13

- Import MuJoCo Menagerie's Apache-2.0 RealSense D435i family with its original
  model, meshes, preview and notices; record the pinned source hashes and add
  a local viewing scene with a light and lowered floor.
- Group the active README gallery and native catalog into Humanoids and
  Miscellaneous, with D435i in Miscellaneous. Preserve the live viewer links
  and add D435i's published-main scene link. The active collection now has
  six models across four families after integration with the G1 cleanup and
  Atom P3 archive; two legacy Astro P1 models and archived Atom P3 remain retained.
- Extend native validation to cover fixed zero-DoF models and include the
  camera family in source distributions.

## 2026-10-30

- Shrink the alternative Astro hand collider to the compact G1 palm reference.
  Leave extended fingers/thumb outside; retire the full-hand containment target.
  Keep wrist cleanup, non-arm colliders and contact selection unchanged.

- Refine the arm-optimized Astro wrists and hands: remove the redundant small
  wrist-roll proxies and fit rounder hand envelopes to the native Astro mesh,
  using G1's hand shape as a reference. Keep original non-arm colliders intact.

- Revise the Astro collision alternative after visual review: restore all
  original non-arm colliders and their contact parameters, and optimize only
  arm/hand shapes. Preserve independent wrist articulation and the detailed
  feet; replace the earlier whole-body 27-shape target with an arm-focused scope.

- Add a separate simplified Astro P2 configuration with 27 collision primitives
  and an explicit scene contact list. Preserve the existing Astro variants,
  meshes, rigid-body/joint properties and unactuated controls. MJX runtime stays
  deferred. The active native collection now contains eight models.

- Label the articulated Astro variant Astro P2 with hands and render its hand
  meshes in silver. Preserve its dynamics, collisions and source meshes.
- Add MuJoCo Menagerie's G1 primitive configuration as a separate native model:
  27 collision primitives, 49 scene contact pairs, position servos and saved
  poses. Preserve the existing G1 variants; MJX runtime support stays deferred.
  The active collection now has seven models across four families.

- Release Astro P2 body/default-model material under Apache-2.0, retaining
  BSD-3-Clause terms for Unitree Dex3-1 hands. Label the default model simply
  Astro P2 in the gallery, family README, and application metadata.

- Restore Astro's original rubber-hand meshes, fixed transforms, masses, and
  inertias; replace the G1 trial's collision capsules with the original Astro
  envelopes. Keep the refined 29-DoF body and Dex3-1 variant unchanged.

- Prune Astro P2 to one family with a 29-DoF body and two hand configurations:
  fixed G1 rubber hands or 14-DoF Dex3-1 hands (43 total). Retire the three
  30-DoF P2 choices and consolidate the former separate Astro variant folders.
- Mark Astro P1 as legacy, retaining its two models and loading checks until
  later retirement. The active collection is six models across four families.

- Align root and robot READMEs with MuJoCo Menagerie's gallery, overview,
  derivation, changelog, and license sections. Add 11 native scene previews
  and preserve the detailed Dex3-1 build/validation record in `DERIVATION.md`.

- Retire the stale `robots/` compatibility links and remove them from source
  archives. Use top-level family paths; retain the family-local mesh aliases
  required by preserved native conversions and legacy descriptions.

- Complete the simplified native refactor: root model/scene XML is canonical,
  with an explicit upstream-style catalog and no mirror generator.
- Include the existing Astro 29 MJCF and its new scene in the 11-model native
  inventory; preserve the legacy manifest and every existing asset unchanged.
- Gate CI on native layout, load/step, keyframe reset, and standalone family
  checks. Workbench, URDF compatibility, and MJX remain deferred.

### Earlier scaffold work

- Adopt a pruned MuJoCo Menagerie scaffold while preserving Menagerie X's CLI
  and local browser Workbench.
- Move the original seven families and shared scene/terrain descriptions to
  the repository root, with `assets/` mesh storage and compatibility links.
- Add ten native MJCF robot entrypoints/scenes derived from the original
  manifest, preserving 12 logical editions and original source files/hashes.
- Add family documentation, licensing/provenance records, upstream attribution,
  generated-file checks, scene smoke tests, and shared development/CI commands.
- Fix reviewed import and edition workflows: preserve scene-prefixed model
  names, give new families portable mesh paths, and prevent native output
  collisions or overwrites of authoritative sources.
- Refresh collision-editing and contact controls when browser models finish
  loading, and cover the import/rename/default/sync flows with regression tests.
