# Agent instructions

## Scope and catalog

Menagerie Lite is a curated catalog of native MuJoCo robot and sensor models
pinned to MuJoCo `3.11.0` and Python `>=3.12` (managed via `uv`, with
`package = false` in `pyproject.toml`).

- Active families live directly at the repository root: `lumo/`,
  `unitree_g1/`, and `realsense_d435i/`.
- [catalog.py](catalog.py) (`MODEL_MAP`, `PREVIEW_OVERRIDES`) is the canonical
  registry of the five maintained model/scene pairs across those three families.
- Every family must remain self-contained and loadable when copied standalone
  with its mesh/asset directory (`meshes/` for `lumo/`, `assets/` for
  `unitree_g1/` and `realsense_d435i/`, and, for `lumo/lumo.xml`, its sibling
  `foot_collisions.xml` and `neck_handle_collisions.xml`). Keep all XML `file`,
  `meshdir`, `texturedir`, and `assetdir` references relative and family-local;
  never use absolute paths or `..` traversal.

## Lumo source-of-truth and derivation contract

- [lumo/lumo.xml](lumo/lumo.xml) is the self-contained source of truth for the
  29-DoF fixed-head Lumo robot:
  - Fused moving bodies: `torso_link` (fusing `waist_roll_link`, `torso_link`,
    `head_link`, `lidar_link`, and `imu_1_link`), `pelvis` (fusing `imu_2_link`),
    and `{left,right}_wrist_yaw_link` (fusing `{left,right}_hand_link`).
  - Symmetric `0.037 m` upper-arm and forearm collision capsules.
  - 29 position servos (`kp=500`, `dampratio=1`, native effort limits),
    `<option>`, `<default>`, and `<contact>` exclusions.
  - Shared collision sub-models attached via `<attach>`:
    [lumo/foot_collisions.xml](lumo/foot_collisions.xml) (`left_` / `right_`
    prefixes) and
    [lumo/neck_handle_collisions.xml](lumo/neck_handle_collisions.xml).
- **Never make `lumo.xml` depend on `lumo_mjlab.xml` or `urdf/lumo.urdf`.**
- **Never edit [lumo/lumo_mjlab.xml](lumo/lumo_mjlab.xml) or
  [lumo/urdf/lumo.urdf](lumo/urdf/lumo.urdf) by hand.** Regenerate them from
  `lumo/lumo.xml` via:
  - `uv run --locked --extra dev python scripts/build-lumo-mjlab.py` (using
    [scripts/build-lumo-mjlab.py](scripts/build-lumo-mjlab.py), which inlines
    `<attach>` collision sub-models onto `{left,right}_ankle_roll_link` and
    `torso_link`, removes `<asset><model .../>`, and strips `<option>`,
    `<default>`, and `<actuator>`).
  - `uv run --locked --extra dev python scripts/build-lumo-urdf.py` (using
    [scripts/build-lumo-urdf.py](scripts/build-lumo-urdf.py), which derives
    the 30-link, 29-revolute-joint URDF paired with `lumo_mjlab.xml`, reducing
    the 39 capsule colliders to barrel-length cylinders and preserving velocity
    limits from `lumo/provenance/29dof/astro_p2_29dof.urdf`).
- Keep [lumo/lumo_with_hands.xml](lumo/lumo_with_hands.xml) synchronized with
  `lumo.xml` on non-hand colliders and symmetric `0.037 m` arm collision
  radii, while preserving its 14 Dex3-1 hand DoFs, silver visuals, and `fist`
  keyframe.

## Editing, formatting, and provenance rules

- Edit maintained family-root robot and scene XML directly. Format any edited
  maintained XML with
  `uv run --locked --extra dev python format_xml.py --write <file>` using
  [format_xml.py](format_xml.py) (two-space indentation, double-quoted
  attributes, `<foo/>` empty tags, 120-column wrap).
- Keep `scene*.xml` purely for floor, lighting, and environment setup; never
  silently alter robot dynamics, inertia, contacts, joints, or actuators inside a
  scene file.
- Preserve `provenance/` records, retained `mjcf/` and `urdf/` imports,
  `LICENSE*` / `NOTICE*` files, and SHA-256 receipts byte-identical (outside the
  XML style gate). See [LICENSING.md](LICENSING.md) and [UPSTREAM.md](UPSTREAM.md).
- Keep [catalog.py](catalog.py), family `README.md`, family `CHANGELOG.md`, and
  root `CHANGELOG.md` updated whenever models, colliders, or workflows change.
  See [CONTRIBUTING.md](CONTRIBUTING.md) for contributor conventions.

## Verification gate

Before concluding any change in `menagerie_lite`, run both native checks and
report exact commands, observed counts/results, and any unexercised scope:

```bash
uv run --locked --extra dev python scripts/build-lumo-mjlab.py --check
uv run --locked --extra dev python scripts/build-lumo-urdf.py --check
make all
```

- `build-lumo-mjlab.py --check` enforces zero drift between `lumo/lumo.xml` and
  derived `lumo/lumo_mjlab.xml`.
- `build-lumo-urdf.py --check` enforces zero drift between `lumo/lumo.xml` and
  derived `lumo/urdf/lumo.urdf`.
- `make all` runs `make check` (`test/model_dir_test.py`: layout, relative paths,
  and maintained XML formatting, including `lumo_mjlab.xml` and `urdf/lumo.urdf`,
  plus `scripts/build-lumo-mjlab.py --check` and
  `scripts/build-lumo-urdf.py --check`) and `make test`
  (`test/model_test.py`: loading, 0.1 s Halton stepping, standalone copyability,
  `mj_fullM` / body / geom parity, arm symmetry, and upstream hash verification).

## Cross-repo handoff and repository hygiene

- `menagerie_lite` owns robot/sensor model definitions and does not duplicate
  downstream training or deployment code.
- Downstream consumers such as `mimic_portal` consume derived standalone
  targets explicitly (for Lumo, `lumo/lumo_mjlab.xml` compiles to
  `nq=36, nv=35, nu=0, nbody=31, ngeom=89`). When syncing a derived target into
  a downstream consumer, record the `menagerie_lite` commit SHA, variant, and
  path, and verify consumer FK, terrain-contact classification, and
  render/instantiation compatibility separately in that consumer repo.
- Always verify the Git root (`git rev-parse --show-toplevel`) and working tree
  (`git status --short`) before editing, and preserve unrelated user changes.
- Never commit `MUJOCO_LOG.TXT`, datasets, model weights, or credentials. Do
  not push to remotes or publish without explicit user authorization.
