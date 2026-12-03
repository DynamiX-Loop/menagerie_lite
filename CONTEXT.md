# Menagerie Lite context

The domain glossary is maintained in [GLOSSARY.md](GLOSSARY.md) and agent
conventions live in [AGENTS.md](AGENTS.md). Accepted design decisions and
their history are recorded in
[the per-robot decision log](docs/design/per-robot-design-decisions.md).

Canonical native robot/scene XML lives at each top-level family root; root
`catalog.py` curates five active models across three families (`lumo`,
`unitree_g1`, `realsense_d435i`). RealSense D435i is a fixed, zero-DoF asset
in Miscellaneous, without camera or IMU sensor definitions.

Lumo has two cataloged model/scene pairs (`lumo/lumo.xml` + `lumo/scene.xml`,
and `lumo/lumo_with_hands.xml` + `lumo/scene_with_hands.xml`) plus the derived
unactuated standalone targets `lumo/lumo_mjlab.xml` and `lumo/urdf/lumo.urdf`:

- `lumo/lumo.xml` is the self-contained source of truth: fused moving bodies
  (`torso_link`, `pelvis`, `{left,right}_wrist_yaw_link`), symmetric `0.037 m`
  upper-arm/forearm capsules, 29 position servos (`kp=500`, `dampratio=1`,
  `implicitfast` at `0.002 s`), and `<attach>` reuse of
  `lumo/foot_collisions.xml` (`left_` / `right_` prefixes) and
  `lumo/neck_handle_collisions.xml`.
- `lumo/lumo_mjlab.xml` (`nq=36, nv=35, nu=0, nbody=31, ngeom=89`) is derived
  from `lumo/lumo.xml` via `scripts/build-lumo-mjlab.py` (inlining `<attach>`
  collision sub-models and stripping `<option>`, `<default>`, and `<actuator>`).
  `lumo/urdf/lumo.urdf` (30 links, 29 revolute joints, unactuated, 39 capsules
  reduced to barrel-length cylinders) is derived from `lumo/lumo.xml` via
  `scripts/build-lumo-urdf.py` and paired 1:1 with `lumo_mjlab.xml`. Never edit
  `lumo_mjlab.xml` or `urdf/lumo.urdf` by hand or make `lumo.xml` depend on them.
- `lumo/lumo_with_hands.xml` retains the 14-DoF Dex3-1 hand variant, synchronized
  with `lumo.xml` on non-hand colliders and symmetric `0.037 m` arm radii.

G1 offers standard MuJoCo Menagerie `g1.xml` (29 position servos) and
ProtoMotions `unitree_g1_29dof_box_feet.xml` (29 torque motors). Retired legacy
families (`astro_p1`, `atom_p3`, `soma23`) and deferred Workbench/CLI/URDF app
code have been pruned from the repository.

Run `uv run --locked --extra dev python scripts/build-lumo-mjlab.py --check` and
`make all` as the native acceptance gates. See [UPSTREAM.md](UPSTREAM.md) for
upstream scaffold and preservation details.
