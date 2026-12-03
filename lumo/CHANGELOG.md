# Changelog

## 2026-12-03

- Standardize Lumo meshes on a real `meshes/` directory (moving `assets/` to `meshes/`, removing the `meshes -> assets` symlink, and updating `lumo.xml` and `lumo_with_hands.xml` to `meshdir="meshes"`).
- Derive `urdf/lumo.urdf` from `lumo.xml` via `scripts/build-lumo-urdf.py`, paired 1:1 with `lumo_mjlab.xml` (30 links, 29 revolute joints, unactuated, `40.58255359 kg`, 37 visual meshes, 52 collision primitives with the 39 capsules reduced to barrel-length cylinders, and velocity limits from `provenance/29dof/astro_p2_29dof.urdf`).

## 2026-12-02

- Make `lumo.xml` the self-contained source of truth (no longer attaching `lumo_mjlab.xml`), assembling `foot_collisions.xml` and `neck_handle_collisions.xml` via `<attach>`, fusing fixed intermediate/leaf bodies into moving joint-owning parents (`torso_link` ← `waist_roll_link` + `torso_link` + `head_link` + `lidar_link` + `imu_1_link`, `pelvis` ← `imu_2_link`, `{left,right}_wrist_yaw_link` ← `{left,right}_hand_link`, preserving total mass `40.58255359 kg`), and retaining the 29 position servos.
- Derive `lumo_mjlab.xml` from `lumo.xml` via `scripts/build-lumo-mjlab.py` by inlining `<attach>` collision sub-models into `{left,right}_ankle_roll_link` and `torso_link` and stripping `<option>`, `<default>`, and `<actuator>` (`nbody=31`, `nu=0`).
- Symmetrize right upper-arm and forearm capsule radii (`right_upper_arm_capsule_collision` and `right_elbow_link_1_capsule_collision`) from `0.039` to `0.037` m in `lumo.xml` (and derived `lumo_mjlab.xml`) and `lumo_with_hands.xml`.

## 2026-11-24

- Preserve the existing unactuated model byte-for-byte as `lumo_mjlab.xml`.
  Add 29 G1-style position servos in `lumo.xml` using Lumo torque limits; use
  implicitfast at 0.002 s in the default model and scene. Keep the hands variant,
  physical descriptions, assets and reference previews unchanged.
- Rename the active Astro P2 family to Lumo; preserve source snapshots and physical definitions.

## 2026-11-13

- Match the articulated-hand model's 50 non-hand colliders to the approved
  rubber-hand model. Move continuous upper-arm capsules to shoulder-roll, copy
  the wrist-pitch capsules and right forearm radius, and remove eight redundant
  shoulder/wrist geoms. Align the upper pelvis cylinder and both shin capsules.
- Copy the two same-arm forearm/wrist-pitch body exclusions so the enlarged
  wrist capsules retain the default's automatic contact policy without permanent
  reference overlap. Keep zero explicit contact pairs.
- Preserve all 18 articulated hand colliders, 14 finger joints, inertias,
  visual meshes, body frames and `fist` keyframe. The articulated model now has
  68 collision geoms. Verify complete compiled non-hand parity and both variants'
  elbow/knee contact behavior, native loading, stepping and portability.

## 2026-10-31

- Extract the default neck-handle crossbar and two support capsules into
  `neck_handle_collisions.xml`. Attach them directly to `waist_roll_link`,
  preserving geom names, geometry, body ownership and contact settings.
- Extract the default model's symmetric foot colliders into one reusable
  `foot_collisions.xml` model asset. Attach it inside both ankle-roll bodies
  with `left_` / `right_` name prefixes, retaining 22 foot geoms, body frames
  and contact settings. Standardize right-foot sole-row numbering on the left.
- Assemble the default scene through a model asset and attachment to avoid
  MuJoCo duplicating the foot asset directory when loading relative scene paths.
- Accept the maintainer-tuned default collision design, including 0.120 m
  upper-arm centerlines on shoulder-roll. Preserve the approved XML unchanged.
- Retire the separate simplified model/scene from the native catalog and
  gallery. Freeze its XML, previews and derivation record under
  `provenance/retired_simplified/`; retain shared assets and all license notices.
- Run native knee/elbow regressions against the maintained default model.

## 2026-10-30

- Move both upper-arm shafts to shoulder-roll so elbow contacts are automatic.
  Shorten the right shaft to the tuned left length, retain asymmetric radii,
  and remove both elbow pairs and the remaining internal stop sphere.

- Respect the maintainer's shortened left upper arm and pair its actual capsule
  directly with the forearm capsule. Remove the unused left internal stop;
  retain the right stop and all manually edited collider dimensions.

- Add one internal contact-only stop sphere per forearm and two frictionless
  upper-arm pairs. Folded-elbow contact starts at −0.47 rad, before the
  −0.52 rad native limit. Preserve all existing collider envelopes and tuning.

- Consolidate the two axial upper-arm shaft capsules into one per side on the
  default model's shoulder-yaw bodies. Retain transverse shoulder housings,
  left/right tuned radii and all other current manual collider edits.

- Propagate the maintainer-tuned palms, shin capsules, upper pelvis cylinder
  and merged wrist-pitch capsules to the default model. Preserve all other
  colliders, the source collision alternative and the articulated-hand model.
  Retain automatic contacts with two same-arm forearm/wrist overlap exclusions.

- Replace the oversized hand envelope with the G1-style palm capsule: radius
  0.05 m, centerline x=0.05–0.10 m. Fingers/thumb may extend outside. Keep all
  other geometry, the wrist cleanup and 68 contact pairs unchanged.

- Remove the two standalone wrist-roll collision proxies after checking
  neighboring coverage through wrist motion. Fit rounder hand capsules to
  Astro's own mesh using G1 as a shape reference; preserve wrist joints and
  non-arm colliders. The alternative now has 50 colliders and 68 explicit pairs.

- Narrow the collision alternative to arms and hands. Restore the default
  pelvis, legs, feet, torso/neck and head colliders and their automatic contact
  behavior. Use explicit scene pairs only for optimized arms; preserve the
  detailed variants and all body/joint/visual definitions.

- Add Astro P2 with simplified collisions as a separate native model/scene:
  27 Astro-sized primitives and 49 selected contact pairs. Preserve the existing
  default/articulated variants, physical body and visual meshes; keep native
  passive dynamics and defer MJX runtime support.
- Add reference-pose mesh and collision-only previews, and retain the upstream
  BSD notice for the adapted Menagerie G1 scene contact pattern.

- Label the articulated variant Astro P2 with hands and color its 16 hand visual
  meshes silver. Preserve hand geometry, dynamics, collision geoms, and the
  saved `fist` pose; refresh its native reference-pose preview.

- Release Astro P2 body/default-model material under Apache-2.0, retaining
  BSD-3-Clause terms for Unitree Dex3-1 hands. Label the default model simply
  Astro P2 in the gallery, family README, and application metadata.

- Restore Astro's original rubber-hand meshes, fixed transforms, masses, and
  inertias; replace the G1 trial's collision capsules with the original Astro
  envelopes. Keep the refined 29-DoF body and Dex3-1 variant unchanged.

- Consolidate the fixed-head Astro body and Dex3-1 configuration into one family
  with sibling `astro_p2.xml` / `astro_p2_with_hands.xml` models and scenes.
- Maintain only the 29-body-DoF versions; retire all three 30-DoF P2 model choices
  and their active gallery entries. The old history remains in Git.
- Reuse actual Unitree G1 left/right rubber hands, including standalone vendor
  hand masses and inertias, at explicitly documented sample Astro mounts.
- Keep both variants on the same latest refined Astro body. Preserve the Dex3-1
  finger definitions and `fist` keyframe.
- Deduplicate shared assets and preserve the old fixed-head/Dex3-1 sources,
  reports, URDFs, and licenses under `provenance/` with a migration hash receipt.
- Keep Workbench, URDF compatibility, and MJX deferred.
