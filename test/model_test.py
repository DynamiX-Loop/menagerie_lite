# Copyright 2022 DeepMind Technologies Limited
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Native load/step and portability checks adapted from upstream model_test.py."""

from pathlib import Path
import hashlib
import importlib.util
import json
import shutil
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from catalog import model_entries

ROOT = Path(__file__).resolve().parents[1]


def parse_mjcf(path):
    """Inspect the compiled MJCF tree, including attached child models."""
    spec = mujoco.MjSpec.from_file(str(path))
    spec.compile()
    return ET.fromstring(spec.to_xml())


def shared_foot_geom_name(name):
    # The retained articulated model numbers symmetric sole rows in reverse.
    return {"right_foot_2_capsule_collision": "right_foot_4_capsule_collision",
            "right_foot_3_capsule_collision": "right_foot_5_capsule_collision",
            "right_foot_4_capsule_collision": "right_foot_2_capsule_collision",
            "right_foot_5_capsule_collision": "right_foot_3_capsule_collision"}.get(name, name)


def step_scene(model, data):
    # Upstream's deterministic Halton control perturbation, for 0.1 seconds.
    for i in range(int(np.ceil(0.1 / model.opt.timestep))):
        for j in range(model.nu):
            if model.actuator_ctrllimited[j]:
                low, high = model.actuator_ctrlrange[j]
                center, radius = 0.5 * (high + low), 0.5 * (high - low)
            else:
                center, radius = 0.0, 1.0
            data.ctrl[j] = center + radius * (2 * mujoco.mju_Halton(i, j + 2) - 1)
        mujoco.mj_step(model, data)


class ModelTests(unittest.TestCase):
    def test_models_and_scenes_load_and_step(self):
        for entry in model_entries():
            with self.subTest(model=str(entry["model"].relative_to(ROOT))):
                robot = mujoco.MjModel.from_xml_path(str(entry["model"]))
                scene = mujoco.MjModel.from_xml_path(str(entry["scene"]))
                self.assertFalse(np.any(robot.geom_type == mujoco.mjtGeom.mjGEOM_PLANE))
                self.assertEqual(sum(scene.geom_type == mujoco.mjtGeom.mjGEOM_PLANE), 1)
                self.assertEqual((robot.nq, robot.nv, robot.nu, robot.nbody),
                                 (scene.nq, scene.nv, scene.nu, scene.nbody))
                for model in (robot, scene):
                    data = mujoco.MjData(model)
                    step_scene(model, data)
                    self.assertTrue(np.isfinite(data.qpos).all())
                    self.assertTrue(np.isfinite(data.qvel).all())
                    self.assertFalse(np.any(data.warning.number), str(data.warning.number))
                # Model-owned keyframes remain usable without an app pose system.
                for key in range(scene.nkey):
                    data = mujoco.MjData(scene)
                    mujoco.mj_resetDataKeyframe(scene, data, key)
                    mujoco.mj_forward(scene, data)
                    self.assertTrue(np.isfinite(data.qpos).all())
                    self.assertFalse(np.any(data.warning.number))

    def test_family_runtime_is_standalone(self):
        entries = list(model_entries())
        for family in sorted({entry["family"] for entry in entries}):
            with self.subTest(family=family), tempfile.TemporaryDirectory() as temporary:
                bundle = Path(temporary) / family
                bundle.mkdir()
                # Only canonical runtime XML and mesh/asset directories: no legacy manifest,
                # nested MJCF snapshots, other families, or application package.
                for subdir in ("assets", "meshes"):
                    src = ROOT / family / subdir
                    if src.is_symlink():
                        (bundle / subdir).symlink_to(src.readlink(), target_is_directory=True)
                    elif src.is_dir():
                        shutil.copytree(src, bundle / subdir)
                runtime_paths = {entry[k] for entry in entries if entry["family"] == family
                                 for k in ("model", "scene")}
                paths = set(runtime_paths)
                pending = list(paths)
                while pending:
                    path = pending.pop()
                    xml = ET.parse(path).getroot()
                    for include in [*xml.iter("include"), *xml.findall("asset/model")]:
                        dependency = ROOT / family / include.get("file")
                        if dependency not in paths:
                            paths.add(dependency)
                            pending.append(dependency)
                for path in paths:
                    destination = bundle / path.relative_to(ROOT / family)
                    destination.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(path, destination)
                for path in runtime_paths:
                    with self.subTest(path=path.name):
                        model = mujoco.MjModel.from_xml_path(str(bundle / path.name))
                        original = mujoco.MjModel.from_xml_path(str(path))
                        self.assertGreater(model.ngeom, 0)
                        self.assertEqual((model.nq, model.nv, model.nu, model.nbody, model.ngeom, model.nmesh),
                                         (original.nq, original.nv, original.nu, original.nbody,
                                          original.ngeom, original.nmesh))

    def test_robot_physics_matches_retained_imports(self):
        # Retained imports remain evidence, not editable native inputs.
        # Astro variants are checked explicitly below against their common body.
        for entry in model_entries():
            source = entry["model"].parent / "mjcf" / entry["model"].name
            if not source.is_file():
                continue
            with self.subTest(model=str(entry["model"].relative_to(ROOT))):
                source_model = mujoco.MjModel.from_xml_path(str(source))
                model = mujoco.MjModel.from_xml_path(str(entry["model"]))
                self.assertEqual((model.nq, model.nv, model.nu, model.nbody),
                                 (source_model.nq, source_model.nv, source_model.nu, source_model.nbody))
                for attribute in ("body_mass", "body_inertia", "body_pos", "body_quat", "jnt_range",
                                  "dof_damping", "actuator_gear", "qpos0"):
                    np.testing.assert_array_equal(getattr(model, attribute), getattr(source_model, attribute))
                robot_geoms = source_model.geom_type != mujoco.mjtGeom.mjGEOM_PLANE
                for attribute in ("geom_type", "geom_size", "geom_pos", "geom_quat", "geom_friction",
                                  "geom_contype", "geom_conaffinity"):
                    np.testing.assert_array_equal(getattr(model, attribute), getattr(source_model, attribute)[robot_geoms])


class D435iTests(unittest.TestCase):
    def test_imported_bundle_matches_upstream_hashes(self):
        family = ROOT / "realsense_d435i"
        record = json.loads((family / "provenance/menagerie.json").read_text())
        for item in record["files"] + record["assets"]:
            with self.subTest(path=item["file"]):
                self.assertEqual(hashlib.sha256((family / item["file"]).read_bytes()).hexdigest(),
                                 item["sha256"])

    def test_fixed_camera_asset_retains_upstream_geometry(self):
        model = mujoco.MjModel.from_xml_path(str(ROOT / "realsense_d435i/d435i.xml"))
        self.assertEqual((model.nq, model.nv, model.nu, model.ncam, model.nsensor), (0, 0, 0, 0, 0))
        self.assertEqual((model.nmesh, model.ngeom), (9, 10))
        self.assertAlmostEqual(float(model.body("d435i").mass[0]), 0.072)
        self.assertEqual(int((model.geom_group == 2).sum()), 9)
        self.assertEqual(int((model.geom_group == 3).sum()), 1)


class G1StandardTests(unittest.TestCase):
    def test_upstream_sources_and_assets_are_preserved(self):
        family = ROOT / "unitree_g1"
        record = json.loads((family / "provenance/menagerie.json").read_text())
        for item in record["files"] + record["assets"]:
            with self.subTest(path=item["file"]):
                payload = (family / item["file"]).read_bytes()
                self.assertEqual(hashlib.sha256(payload).hexdigest(), item["sha256"])

    def test_protomotions_provenance_imports_are_preserved(self):
        family = ROOT / "unitree_g1"
        record = json.loads((family / "provenance/protomotions.json").read_text())
        for item in record["retained_imports"]:
            with self.subTest(path=item["file"]):
                payload = (family / item["file"]).read_bytes()
                self.assertEqual(hashlib.sha256(payload).hexdigest(), item["packaged_sha256"])

    def test_standard_contacts_controls_and_stand_pose(self):
        robot = mujoco.MjModel.from_xml_path(str(ROOT / "unitree_g1/g1.xml"))
        scene = mujoco.MjModel.from_xml_path(str(ROOT / "unitree_g1/scene.xml"))
        self.assertEqual((robot.nq, robot.nv, robot.nu), (36, 35, 29))
        visuals = robot.geom_group == 2
        colliders = robot.geom_group == 3
        self.assertEqual(int(visuals.sum()), 35)
        self.assertTrue(np.all(robot.geom_type[visuals] == mujoco.mjtGeom.mjGEOM_MESH))
        self.assertEqual(int(colliders.sum()), 36)
        for kind, count in ((mujoco.mjtGeom.mjGEOM_MESH, 24),
                            (mujoco.mjtGeom.mjGEOM_CYLINDER, 4),
                            (mujoco.mjtGeom.mjGEOM_SPHERE, 8)):
            self.assertEqual(int((robot.geom_type[colliders] == kind).sum()), count)
        self.assertTrue(np.all(robot.geom_contype[colliders] == 1))
        self.assertTrue(np.all(robot.geom_conaffinity[colliders] == 1))
        self.assertEqual((robot.npair, scene.npair), (0, 0))
        self.assertAlmostEqual(robot.opt.timestep, 0.002)
        self.assertEqual(robot.opt.integrator, mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
        self.assertEqual([robot.key(i).name for i in range(robot.nkey)], ["stand"])
        self.assertEqual(robot.nsensor, 4)
        self.assertEqual(robot.nlight, 0)
        self.assertEqual(scene.nlight, 1)
        # Standard Menagerie uses angle targets, with upstream force limits.
        self.assertTrue(np.all(robot.actuator_biastype == mujoco.mjtBias.mjBIAS_AFFINE))
        np.testing.assert_array_equal(robot.actuator_gainprm[:, 0], np.full(29, 500.0))
        np.testing.assert_array_equal(robot.actuator_biasprm[:, 1], -robot.actuator_gainprm[:, 0])
        self.assertTrue(np.all(robot.actuator_forcelimited))
        self.assertTrue(np.all(robot.actuator_forcerange[:, 0] < 0))
        self.assertTrue(np.all(robot.actuator_forcerange[:, 1] > 0))
        # Explicitly exercise the upstream pose with matching position targets.
        for model in (robot, scene):
            data = mujoco.MjData(model)
            mujoco.mj_resetDataKeyframe(model, data, model.key("stand").id)
            for _ in range(50):
                mujoco.mj_step(model, data)
            self.assertTrue(np.isfinite(data.qpos).all())
            self.assertTrue(np.isfinite(data.qvel).all())
            self.assertFalse(np.any(data.warning.number))

    def test_boxfeet_keeps_torque_controls_and_foot_boxes(self):
        model = mujoco.MjModel.from_xml_path(str(ROOT / "unitree_g1/unitree_g1_29dof_box_feet.xml"))
        self.assertEqual((model.nq, model.nv, model.nu), (36, 35, 29))
        self.assertTrue(np.all(model.actuator_biastype == mujoco.mjtBias.mjBIAS_NONE))
        np.testing.assert_array_equal(model.actuator_gainprm[:, 0], np.ones(29))
        self.assertEqual(model.nkey, 0)
        self.assertAlmostEqual(model.opt.timestep, 0.002)
        for side in ("left", "right"):
            foot = model.body(f"{side}_ankle_roll_link").id
            boxes = (model.geom_bodyid == foot) & (model.geom_type == mujoco.mjtGeom.mjGEOM_BOX)
            self.assertEqual(int(boxes.sum()), 1)


class LumoActuationTests(unittest.TestCase):
    def test_gallery_default_has_position_servos_for_each_body_joint(self):
        for filename in ("lumo.xml", "scene.xml"):
            with self.subTest(filename=filename):
                model = mujoco.MjModel.from_xml_path(str(ROOT / "lumo" / filename))
                self.assertEqual((model.nq, model.nv, model.nu), (36, 35, 29))
                hinges = np.flatnonzero(model.jnt_type == mujoco.mjtJoint.mjJNT_HINGE)
                np.testing.assert_array_equal(model.actuator_trnid[:, 0], hinges)
                self.assertEqual([model.actuator(i).name for i in range(model.nu)],
                                 [model.joint(int(i)).name for i in hinges])
                np.testing.assert_array_equal(model.actuator_gainprm[:, 0], np.full(29, 500.0))
                np.testing.assert_array_equal(model.actuator_biasprm[:, 1], np.full(29, -500.0))
                self.assertTrue(np.all(model.actuator_biasprm[:, 2] < 0))
                self.assertEqual(model.opt.integrator, mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
                self.assertAlmostEqual(model.opt.timestep, 0.002)

    def test_position_targets_and_effort_caps_use_lumo_joint_limits(self):
        base = mujoco.MjModel.from_xml_path(str(ROOT / "lumo/lumo_mjlab.xml"))
        model = mujoco.MjModel.from_xml_path(str(ROOT / "lumo/lumo.xml"))
        self.assertTrue(np.all(model.actuator_ctrllimited))
        self.assertTrue(np.all(model.actuator_forcelimited))
        for actuator_id in range(model.nu):
            joint_id = int(model.actuator_trnid[actuator_id, 0])
            joint = base.joint(joint_id)
            effort_range = base.jnt_actfrcrange[joint_id]
            with self.subTest(joint=joint.name):
                np.testing.assert_allclose(model.actuator_ctrlrange[actuator_id], joint.range, rtol=0, atol=1e-15)
                np.testing.assert_array_equal(model.actuator_forcerange[actuator_id], effort_range)
                state = mujoco.MjData(model)
                state.ctrl[actuator_id] = 0.01  # radians; 500 * 0.01 = 5 Nm at rest.
                mujoco.mj_forward(model, state)
                self.assertAlmostEqual(state.actuator_force[actuator_id], 5.0)
                self.assertAlmostEqual(state.qfrc_actuator[int(joint.dofadr[0])], 5.0)
                state.qpos[int(joint.qposadr[0])] = float(joint.range.mean())
                for sign, cap in zip((-1, 1), effort_range):
                    state.ctrl[actuator_id] = sign * 1e6
                    mujoco.mj_forward(model, state)
                    self.assertAlmostEqual(state.actuator_force[actuator_id], float(cap))

    def test_actuated_default_preserves_unactuated_geometry_and_passive_physics(self):
        spec = importlib.util.spec_from_file_location("build_lumo_mjlab", ROOT / "scripts/build-lumo-mjlab.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        self.assertEqual((ROOT / "lumo/lumo_mjlab.xml").read_text(encoding="utf-8"),
                         module.derive_lumo_mjlab(ROOT / "lumo"))

        base = mujoco.MjModel.from_xml_path(str(ROOT / "lumo/lumo_mjlab.xml"))
        model = mujoco.MjModel.from_xml_path(str(ROOT / "lumo/lumo.xml"))
        self.assertEqual((base.nq, base.nv, base.nu, base.nkey, base.nbody), (36, 35, 0, 0, 31))
        self.assertTrue(all(base.body_jntnum[b] == 1 for b in range(1, base.nbody)))
        self.assertEqual((model.nq, model.nv, model.nu, model.nbody), (36, 35, 29, 33))
        self.assertEqual(base.opt.integrator, mujoco.mjtIntegrator.mjINT_EULER)
        for attribute in ("jnt_type", "jnt_pos", "jnt_axis", "jnt_range", "jnt_actfrcrange", "dof_armature",
                          "dof_damping", "dof_frictionloss", "mesh_vert", "mesh_face", "qpos0"):
            np.testing.assert_array_equal(getattr(model, attribute), getattr(base, attribute), err_msg=attribute)
        self.assertEqual(
            {tuple(sorted((model.body(int(s >> 16)).name, model.body(int(s & 0xFFFF)).name)))
             for s in model.exclude_signature},
            {tuple(sorted((base.body(int(s >> 16)).name, base.body(int(s & 0xFFFF)).name)))
             for s in base.exclude_signature},
        )
        d_base, d_model = mujoco.MjData(base), mujoco.MjData(model)
        mujoco.mj_forward(base, d_base)
        mujoco.mj_forward(model, d_model)
        m_base, m_model = np.zeros((base.nv, base.nv)), np.zeros((model.nv, model.nv))
        mujoco.mj_fullM(base, d_base, m_base)
        mujoco.mj_fullM(model, d_model, m_model)
        np.testing.assert_allclose(m_model, m_base, rtol=0, atol=1e-10)
        for i in range(1, base.nbody):
            b_base = base.body(i)
            b_model = model.body(b_base.name)
            for attribute in ("mass", "inertia", "ipos", "iquat"):
                np.testing.assert_array_equal(getattr(b_model, attribute), getattr(b_base, attribute),
                                              err_msg=f"{b_base.name}: {attribute}")
            np.testing.assert_allclose(d_model.xpos[b_model.id], d_base.xpos[i], rtol=0, atol=1e-12)
            np.testing.assert_allclose(d_model.xquat[b_model.id], d_base.xquat[i], rtol=0, atol=1e-12)
        self.assertEqual(model.ngeom, base.ngeom)
        for i in range(base.ngeom):
            g_base = base.geom(i)
            g_model = model.geom(g_base.name)
            for attribute in ("type", "size", "contype", "conaffinity", "condim", "friction", "solref", "solimp"):
                np.testing.assert_array_equal(getattr(g_model, attribute), getattr(g_base, attribute),
                                              err_msg=f"{g_base.name}: {attribute}")
            np.testing.assert_allclose(d_model.geom_xpos[g_model.id], d_base.geom_xpos[i], rtol=0, atol=1e-12)
            np.testing.assert_allclose(d_model.geom_xmat[g_model.id], d_base.geom_xmat[i], rtol=0, atol=1e-12)
        state = mujoco.MjData(base)
        step_scene(base, state)
        self.assertTrue(np.isfinite(state.qpos).all())
        self.assertTrue(np.isfinite(state.qvel).all())
        self.assertFalse(np.any(state.warning.number))


class AstroP2CollisionTests(unittest.TestCase):
    def test_relative_scene_paths_resolve_collision_models(self):
        script = """
import mujoco
import sys
for path, ngeom in ((sys.argv[1], 89), (sys.argv[2], 90)):
    model = mujoco.MjModel.from_xml_path(path)
    assert model.ngeom == ngeom
    for side in ('left', 'right'):
        foot = model.body(f'{side}_foot_link')
        assert foot.id > 0
        assert model.body(int(model.body_parentid[foot.id])).name == f'{side}_ankle_roll_link'
    for name in ('waist_roll_link_4_capsule_collision', 'neck_handle_left_support_capsule',
                 'neck_handle_right_support_capsule'):
        assert model.body(int(model.geom(name).bodyid[0])).name == 'torso_link'
"""
        for directory in (ROOT, ROOT.parent, ROOT / "lumo"):
            paths = [str((ROOT / "lumo" / name).relative_to(directory))
                     for name in ("lumo.xml", "scene.xml")]
            with self.subTest(directory=str(directory)):
                result = subprocess.run([sys.executable, "-c", script, *paths], cwd=directory,
                                        capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_shared_foot_model_preserves_attachments_and_geometry(self):
        template = mujoco.MjModel.from_xml_path(str(ROOT / "lumo/foot_collisions.xml"))
        robot = mujoco.MjModel.from_xml_path(str(ROOT / "lumo/lumo.xml"))
        derived = mujoco.MjModel.from_xml_path(str(ROOT / "lumo/lumo_mjlab.xml"))
        self.assertEqual(template.ngeom, 11)
        self.assertEqual(derived.nbody, 31)
        for side in ("left", "right"):
            foot = robot.body(f"{side}_foot_link")
            self.assertEqual(robot.body(int(robot.body_parentid[foot.id])).name, f"{side}_ankle_roll_link")
            self.assertEqual(float(foot.mass[0]), 0)
            self.assertEqual(int((robot.geom_bodyid == foot.id).sum()), template.ngeom)
            self.assertEqual(mujoco.mj_name2id(derived, mujoco.mjtObj.mjOBJ_BODY, f"{side}_foot_link"), -1)
            ankle = derived.body(f"{side}_ankle_roll_link")
            for i in range(template.ngeom):
                source = template.geom(i)
                attached = robot.geom(f"{side}_{source.name}")
                inlined = derived.geom(f"{side}_{source.name}")
                self.assertEqual(int(attached.bodyid[0]), foot.id)
                self.assertEqual(int(inlined.bodyid[0]), ankle.id)
                for attribute in ("type", "size", "pos", "quat", "group", "contype", "conaffinity",
                                  "condim", "friction", "solref", "solimp"):
                    np.testing.assert_array_equal(getattr(attached, attribute), getattr(source, attribute))
                    np.testing.assert_array_equal(getattr(inlined, attribute), getattr(source, attribute))

    @staticmethod
    def _non_arm_colliders(path):
        root = parse_mjcf(path)
        arm_bodies = set()
        for side in ("left", "right"):
            shoulder = root.find(f".//body[@name='{side}_shoulder_pitch_link']")
            arm_bodies.update(body.get("name") for body in shoulder.iter("body"))
        return {geom.get("name"): (body.get("name"), dict(geom.attrib))
                for body in root.iter("body") if body.get("name") not in arm_bodies
                for geom in body.findall("geom") if geom.get("group") == "3"}

    def test_knee_extension_stop_preserves_flexion_contacts(self):
        path = ROOT / "lumo/lumo.xml"
        current = mujoco.MjModel.from_xml_path(str(path))
        # Counterfactual preserves every manual edit except the 3 mm knee stop.
        spec = mujoco.MjSpec.from_file(str(path))
        for side in ("left", "right"):
            spec.geom(f"{side}_knee_link_1_capsule_collision").fromto = [0.015, 0, -0.24, 0.015, 0, 0]
        before = spec.compile()
        for side in ("left", "right"):
            pair = {current.geom(f"{side}_hip_roll_link_1_capsule_collision").id,
                    current.geom(f"{side}_knee_link_1_capsule_collision").id}
            joint = current.joint(f"{side}_knee_joint")
            self.assertTrue(joint.limited[0])
            for angle, expected_contact in ((0, False), (-0.06, False),
                                            (-0.08, True), (-0.09, True)):
                data = mujoco.MjData(current)
                data.qpos[joint.qposadr[0]] = angle
                mujoco.mj_forward(current, data)
                self.assertEqual(any({c.geom1, c.geom2} == pair for c in data.contact),
                                 expected_contact)
            for yaw in (-0.5, 0, 0.5):
                for angle in np.linspace(0, 2.44, 123):
                    records = []
                    for model in (current, before):
                        data = mujoco.MjData(model)
                        data.qpos[model.joint(f"{side}_knee_joint").qposadr[0]] = angle
                        data.qpos[model.joint(f"{side}_hip_yaw_joint").qposadr[0]] = yaw
                        mujoco.mj_forward(model, data)
                        records.append(sorted((min(c.geom1, c.geom2), max(c.geom1, c.geom2),
                                               c.dim, c.dist) for c in data.contact))
                    # Existing deep-flexion contacts must not appear earlier or deepen.
                    self.assertEqual(len(records[0]), len(records[1]))
                    np.testing.assert_allclose(records[0], records[1], rtol=0, atol=1e-10)

    def test_lower_body_ground_contacts_match_original(self):
        retained = set(self._non_arm_colliders(ROOT / "lumo/lumo.xml"))
        retained.add("menagerie_floor")
        for pose in ({}, {"left_knee_joint": 0.45, "left_ankle_pitch_joint": -0.2}):
            records = []
            for filename in ("scene_with_hands.xml", "scene.xml"):
                model = mujoco.MjModel.from_xml_path(str(ROOT / "lumo" / filename))
                data = mujoco.MjData(model)
                data.qpos[2] -= 0.1051
                for name, value in pose.items():
                    data.qpos[model.joint(name).qposadr[0]] = value
                mujoco.mj_forward(model, data)
                contacts = []
                for contact in data.contact:
                    names = tuple(sorted((model.geom(int(contact.geom1)).name,
                                          model.geom(int(contact.geom2)).name)))
                    if filename == "scene_with_hands.xml":
                        names = tuple(sorted(shared_foot_geom_name(name) for name in names))
                    if set(names).issubset(retained):
                        values = np.concatenate(([contact.dist], contact.pos, contact.friction,
                                                 contact.solref, contact.solimp))
                        contacts.append((names, int(contact.dim), values))
                # Canonical endpoint ordering avoids sub-picometer roundoff
                # changing the order of otherwise equivalent capsule contacts.
                records.append(sorted(contacts, key=lambda item: (item[0], tuple(np.round(item[2], 10)))))
            self.assertGreater(len(records[0]), 0)
            self.assertEqual(len(records[0]), len(records[1]))
            for old, new in zip(*records):
                self.assertEqual(old[:2], new[:2])
                np.testing.assert_allclose(old[2], new[2], rtol=0, atol=1e-12)


class AstroP2VariantTests(unittest.TestCase):
    def setUp(self):
        self.rubber = mujoco.MjModel.from_xml_path(str(ROOT / "lumo/lumo_mjlab.xml"))
        self.dex = mujoco.MjModel.from_xml_path(str(ROOT / "lumo/lumo_with_hands.xml"))

    def test_fixed_head_and_hand_dof_inventory(self):
        self.assertEqual((self.rubber.nq, self.rubber.nv, self.rubber.nu), (36, 35, 0))
        self.assertEqual((self.dex.nq, self.dex.nv, self.dex.nu), (50, 49, 0))
        for model in (self.rubber, self.dex):
            self.assertEqual(sum(model.jnt_type == mujoco.mjtJoint.mjJNT_FREE), 1)
            self.assertEqual(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "head_joint"), -1)
        rubber_joints = {self.rubber.joint(i).name for i in range(self.rubber.njnt)}
        dex_joints = {self.dex.joint(i).name for i in range(self.dex.njnt)}
        self.assertTrue(rubber_joints.issubset(dex_joints))
        self.assertEqual(len(dex_joints - rubber_joints), 14)
        self.assertTrue(all("hand" in name for name in dex_joints - rubber_joints))
        self.assertEqual(self.rubber.nkey, 0)
        self.assertGreaterEqual(mujoco.mj_name2id(self.dex, mujoco.mjtObj.mjOBJ_KEY, "fist"), 0)

    def test_both_variants_share_the_refined_body(self):
        rubber, dex = self.rubber, self.dex
        self.assertEqual(rubber.nbody, 31)
        self.assertTrue(all(rubber.body_jntnum[b] == 1 for b in range(1, rubber.nbody)))
        d_rub, d_dex = mujoco.MjData(rubber), mujoco.MjData(dex)
        mujoco.mj_forward(rubber, d_rub)
        mujoco.mj_forward(dex, d_dex)
        fused_bodies = {"pelvis", "torso_link", "left_wrist_yaw_link", "right_wrist_yaw_link"}
        for i in range(1, rubber.nbody):
            body = rubber.body(i)
            other_name = "waist_roll_link" if body.name == "torso_link" else body.name
            other = dex.body(other_name)
            np.testing.assert_allclose(d_rub.xpos[i], d_dex.xpos[other.id], rtol=0, atol=1e-12)
            np.testing.assert_allclose(d_rub.xquat[i], d_dex.xquat[other.id], rtol=0, atol=1e-12)
            if body.name not in fused_bodies:
                attrs = ("quat", "mass", "inertia", "ipos", "iquat")
                if body.name not in {"left_shoulder_pitch_link", "right_shoulder_pitch_link"}:
                    attrs = ("pos",) + attrs
                for attribute in attrs:
                    np.testing.assert_array_equal(getattr(body, attribute), getattr(other, attribute))
        self.assertAlmostEqual(float(rubber.body("pelvis").mass[0]),
                               float(dex.body("pelvis").mass[0] + dex.body("imu_2_link").mass[0]), places=8)
        torso_parts = ("waist_roll_link", "torso_link", "head_link", "lidar_link", "imu_1_link")
        self.assertAlmostEqual(float(rubber.body("torso_link").mass[0]),
                               sum(float(dex.body(n).mass[0]) for n in torso_parts), places=8)
        for i in range(rubber.njnt):
            joint = rubber.joint(i)
            other = dex.joint(joint.name)
            for attribute in ("type", "pos", "axis", "range", "limited", "stiffness"):
                np.testing.assert_array_equal(getattr(joint, attribute), getattr(other, attribute))
            # Map damping/armature by named joint; deleting fingers shifts IDs.
            count = 6 if joint.type[0] == mujoco.mjtJoint.mjJNT_FREE else 1
            for attribute in ("dof_damping", "dof_armature", "dof_frictionloss"):
                a, b = int(joint.dofadr[0]), int(other.dofadr[0])
                np.testing.assert_array_equal(getattr(rubber, attribute)[a:a+count],
                                              getattr(dex, attribute)[b:b+count])
        # Keep visual geometry preservation independent of collision parity.
        for i in range(rubber.ngeom):
            geom = rubber.geom(i)
            if geom.group[0] != 1 or "rubber_hand" in geom.name:
                continue
            other = dex.geom(geom.name)
            np.testing.assert_allclose(d_rub.geom_xpos[i], d_dex.geom_xpos[other.id], rtol=0, atol=1e-11)
            np.testing.assert_allclose(d_rub.geom_xmat[i], d_dex.geom_xmat[other.id], rtol=0, atol=1e-11)
            for attribute in ("type", "size", "friction", "contype", "conaffinity"):
                np.testing.assert_allclose(getattr(geom, attribute), getattr(other, attribute), rtol=0, atol=1e-11)

    def test_non_hand_collision_geometry_matches_default(self):
        d_rub, d_dex = mujoco.MjData(self.rubber), mujoco.MjData(self.dex)
        mujoco.mj_forward(self.rubber, d_rub)
        mujoco.mj_forward(self.dex, d_dex)
        body_map = {
            "waist_roll_link": "torso_link",
            "head_link": "torso_link",
            "left_foot_link": "left_ankle_roll_link",
            "right_foot_link": "right_ankle_roll_link",
        }

        def colliders(model, normalize_names=False):
            result = {}
            for i in range(model.ngeom):
                geom = model.geom(i)
                if geom.name in {"left_rubber_hand_collision", "right_rubber_hand_collision"}:
                    continue
                body_id = int(geom.bodyid[0])
                ancestor = body_id
                while ancestor:
                    if model.body(ancestor).name in {"left_hand_link", "right_hand_link"}:
                        break
                    ancestor = int(model.body_parentid[ancestor])
                if ancestor:
                    continue
                if geom.group[0] != 3 and not (geom.contype[0] or geom.conaffinity[0]):
                    continue
                self.assertEqual(int(geom.group[0]), 3, f"Active non-hand geom {geom.name} must be in group 3")
                name = shared_foot_geom_name(geom.name) if normalize_names else geom.name
                self.assertNotIn(name, result)
                body_name = model.body(body_id).name
                result[name] = (geom, body_map.get(body_name, body_name) if normalize_names else body_name)
            return result

        expected = colliders(self.rubber)
        actual = colliders(self.dex, normalize_names=True)
        self.assertEqual(len(expected), 50)
        self.assertEqual(set(actual), set(expected))
        for name, (geom, body) in expected.items():
            other, other_body = actual[name]
            with self.subTest(geom=name):
                self.assertEqual(body, other_body)
                for attribute in ("type", "size", "group", "contype", "conaffinity", "condim",
                                  "friction", "solref", "solimp", "margin", "gap", "priority", "solmix"):
                    np.testing.assert_allclose(getattr(geom, attribute), getattr(other, attribute),
                                               rtol=0, atol=1e-11, err_msg=f"{name}: {attribute}")
                np.testing.assert_allclose(d_rub.geom_xpos[geom.id], d_dex.geom_xpos[other.id],
                                           rtol=0, atol=1e-11, err_msg=f"{name}: geom_xpos")
                a = d_rub.geom_xmat[geom.id].reshape(3, 3)
                b = d_dex.geom_xmat[other.id].reshape(3, 3)
                if geom.type[0] in (mujoco.mjtGeom.mjGEOM_CAPSULE, mujoco.mjtGeom.mjGEOM_CYLINDER):
                    # Axial primitives are invariant under rotation about or reversal of their axis.
                    axis_a, axis_b = a[:, 2], b[:, 2]
                    sign = 1 if np.dot(axis_a, axis_b) >= 0 else -1
                    np.testing.assert_allclose(axis_a, sign * axis_b, rtol=0, atol=2e-11)
                else:
                    np.testing.assert_allclose(a, b, rtol=0, atol=1e-11)

    def test_articulated_collision_inventory_and_reference(self):
        model = self.dex
        self.assertEqual(int((model.geom_group == 3).sum()), 68)
        self.assertEqual(model.nexclude, 2)
        self.assertEqual(model.npair, 0)
        state = mujoco.MjData(model)
        mujoco.mj_forward(model, state)
        self.assertEqual(state.ncon, 0)

    def test_default_collision_inventory_and_reference(self):
        default = self.rubber
        self.assertEqual(int((default.geom_group == 3).sum()), 52)
        self.assertEqual(default.nexclude, 2)
        self.assertEqual(default.npair, 0)
        self.assertEqual(int((default.geom_group == 1).sum()), 37)
        colliders = default.geom_group == 3
        self.assertTrue(np.all(default.geom_contype[colliders] == 1))
        self.assertTrue(np.all(default.geom_conaffinity[colliders] == 1))
        visuals = default.geom_group == 1
        self.assertTrue(np.all(default.geom_contype[visuals] == 0))
        self.assertTrue(np.all(default.geom_conaffinity[visuals] == 0))
        state = mujoco.MjData(default)
        mujoco.mj_forward(default, state)
        self.assertEqual(state.ncon, 0)
        for scene_name in ("scene.xml", "scene_with_hands.xml"):
            scene = mujoco.MjModel.from_xml_path(str(ROOT / "lumo" / scene_name))
            for side in ("left", "right"):
                for angle, expected_contact in ((0, False), (-0.08, True), (2.3, False), (2.44, True)):
                    state = mujoco.MjData(scene)
                    state.qpos[scene.joint(f"{side}_knee_joint").qposadr[0]] = angle
                    mujoco.mj_forward(scene, state)
                    pair = {scene.geom(f"{side}_hip_roll_link_1_capsule_collision").id,
                            scene.geom(f"{side}_knee_link_1_capsule_collision").id}
                    self.assertEqual(any({c.geom1, c.geom2} == pair for c in state.contact), expected_contact)

    def test_both_variants_upper_arm_shafts_are_continuous_through_yaw(self):
        for label, model in (("default", self.rubber), ("articulated", self.dex)):
            with self.subTest(variant=label):
                self._check_upper_arm_shafts_are_continuous_through_yaw(model)

    def _check_upper_arm_shafts_are_continuous_through_yaw(self, model):
        data = mujoco.MjData(model)
        for side in ("left", "right"):
            radius = 0.037
            shaft = model.geom(f"{side}_upper_arm_capsule_collision")
            self.assertEqual(model.body(int(shaft.bodyid[0])).name, f"{side}_shoulder_roll_link")
            self.assertAlmostEqual(shaft.size[0], radius)
            self.assertEqual(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM,
                                              f"{side}_shoulder_roll_link_1_capsule_collision"), -1)
            # Separate transverse housing remains; axial shaft must be invariant
            # under shoulder yaw, while following shoulder pitch and roll.
            self.assertEqual(model.geom(f"{side}_shoulder_roll_link_2_capsule_collision").type[0],
                             mujoco.mjtGeom.mjGEOM_CAPSULE)
            for pitch, roll in ((0, 0), (-1, 0.2), (1, -0.2)):
                for yaw in np.linspace(-1.92, 1.92, 9):
                    mujoco.mj_resetData(model, data)
                    for role, angle in (("pitch", pitch), ("roll", roll), ("yaw", yaw)):
                        data.qpos[model.joint(f"{side}_shoulder_{role}_joint").qposadr[0]] = angle
                    mujoco.mj_forward(model, data)
                    body = model.body(f"{side}_shoulder_roll_link").id
                    frame = data.xmat[body].reshape(3, 3)
                    half_length = 0.06
                    expected_center = data.xpos[body] + frame @ np.array([0, 0, -half_length])
                    np.testing.assert_allclose(data.geom_xpos[shaft.id], expected_center, atol=1e-12)
                    axis = data.geom_xmat[shaft.id].reshape(3, 3)[:, 2]
                    np.testing.assert_allclose(np.abs(axis @ frame[:, 2]), 1, atol=1e-12)
                    self.assertAlmostEqual(shaft.size[1], half_length)
            joint = model.joint(f"{side}_elbow_joint")
            self.assertTrue(joint.limited[0])
            np.testing.assert_array_equal(joint.range, [-0.52, 1.66])

    def test_both_variants_automatic_elbow_contacts(self):
        for label, model in (("default", self.rubber), ("articulated", self.dex)):
            with self.subTest(variant=label):
                self._check_automatic_elbow_contacts(model)

    def _check_automatic_elbow_contacts(self, model):
        self.assertEqual(model.npair, 0)
        for side in ("left", "right"):
            upper = model.geom(f"{side}_upper_arm_capsule_collision")
            forearm = model.geom(f"{side}_elbow_link_1_capsule_collision")
            joint = model.joint(f"{side}_elbow_joint")
            body = int(forearm.bodyid[0])
            self.assertEqual(model.body_parentid[model.body_parentid[body]], upper.bodyid[0])
            self.assertEqual((upper.contype[0], upper.conaffinity[0]), (1, 1))
            selected = {forearm.id, upper.id}
            self.assertEqual(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM,
                                              f"{side}_elbow_stop_collision"), -1)
            for yaw in (-1.92, 0, 1.92):
                for angle, contact_expected in ((1.66, False), (0, False), (-0.15, False),
                                                 (-0.28, False), (-0.35, False),
                                                 (-0.4, False),
                                                 (-0.48, False), (-0.5, True), (-0.52, True)):
                    data = mujoco.MjData(model)
                    data.qpos[joint.qposadr[0]] = angle
                    data.qpos[model.joint(f"{side}_shoulder_yaw_joint").qposadr[0]] = yaw
                    mujoco.mj_forward(model, data)
                    contacts = [c for c in data.contact if {c.geom1, c.geom2} == selected]
                    self.assertEqual(bool(contacts), contact_expected)
                    self.assertTrue(all(c.dim == 3 for c in contacts))
                    if angle == -0.5:
                        # Native angle limit is not active here: contact must provide resistance.
                        self.assertGreater(data.qfrc_constraint[joint.dofadr[0]], 0)

    def test_both_variants_elbow_stop_resists_folding_motion(self):
        for label, model in (("default", self.rubber), ("articulated", self.dex)):
            with self.subTest(variant=label):
                self._check_elbow_stop_resists_folding_motion(model)

    def _check_elbow_stop_resists_folding_motion(self, model):
        # Diagnostic only: no gravity or controller; native model file is untouched.
        model.opt.gravity[:] = 0
        for side in ("left", "right"):
            joint = model.joint(f"{side}_elbow_joint")
            for speed in (-1, -3):
                data = mujoco.MjData(model)
                data.qpos[joint.qposadr[0]] = -0.3
                data.qvel[joint.dofadr[0]] = speed
                minimum = 0
                contacted = False
                reversed_motion = False
                target = f"{side}_elbow_link_1_capsule_collision"
                selected = {model.geom(target).id,
                            model.geom(f"{side}_upper_arm_capsule_collision").id}
                for _ in range(150):
                    mujoco.mj_forward(model, data)
                    minimum = min(minimum, float(data.qpos[joint.qposadr[0]]))
                    reversed_motion |= data.qvel[joint.dofadr[0]] > 0
                    contacted |= any({c.geom1, c.geom2} == selected for c in data.contact)
                    mujoco.mj_step(model, data)
                self.assertTrue(contacted)
                self.assertGreater(minimum, joint.range[0])
                self.assertTrue(reversed_motion)
                self.assertTrue(np.isfinite(data.qpos).all())
                self.assertTrue(np.isfinite(data.qvel).all())
                self.assertFalse(np.any(data.warning.number))

    def test_left_overlapping_capsules_generate_actual_contact(self):
        model = self.rubber
        data = mujoco.MjData(model)
        joint = model.joint("left_elbow_joint")
        data.qpos[joint.qposadr[0]] = -0.5
        mujoco.mj_forward(model, data)
        upper = model.geom("left_upper_arm_capsule_collision").id
        forearm = model.geom("left_elbow_link_1_capsule_collision").id
        self.assertLess(mujoco.mj_geomDistance(model, data, upper, forearm, 1, None), 0)
        self.assertTrue(any({c.geom1, c.geom2} == {upper, forearm} for c in data.contact))
        self.assertGreater(data.qfrc_constraint[joint.dofadr[0]], 0)
        self.assertEqual(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM,
                                          "left_elbow_stop_collision"), -1)

    def test_native_rubber_meshes_and_inertias_match_astro_sources(self):
        record = json.loads((ROOT / "lumo/provenance/rubber_hands.json").read_text())
        xml = ET.parse(ROOT / "lumo/lumo_mjlab.xml")
        vendor = ROOT / "lumo" / record["source_urdf_local"]
        self.assertEqual(hashlib.sha256(vendor.read_bytes()).hexdigest(), record["source_urdf_sha256"])
        vendor_xml = ET.parse(vendor)
        for side, source in record["hands"].items():
            path = ROOT / "lumo/meshes" / Path(source["mesh"]).name
            self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(), source["mesh_sha256"])
            original = vendor_xml.find(f"link[@name='{side}_hand_link']")
            original_inertial = original.find("inertial")
            self.assertEqual(source["mass_kg"], float(original_inertial.find("mass").get("value")))
            self.assertEqual(source["inertia_hand_frame_kg_m2"],
                             {k: float(v) for k, v in original_inertial.find("inertia").attrib.items()})
            original_mesh = Path(original.find("visual/geometry/mesh").get("filename")).name
            self.assertEqual(path.name, original_mesh)
            self.assertEqual(mujoco.mj_name2id(self.rubber, mujoco.mjtObj.mjOBJ_BODY, f"{side}_hand_link"), -1)
            wrist_yaw = self.rubber.body(f"{side}_wrist_yaw_link")
            self.assertAlmostEqual(float(wrist_yaw.mass[0]), 0.18734799 + source["mass_kg"], places=8)
            capsule = xml.find(f".//geom[@name='{side}_rubber_hand_collision']")
            self.assertEqual(capsule.get("type"), "capsule")
            self.assertEqual(float(capsule.get("size")), source["collision_radius_m"])
            expected_fromto = np.tile(source["astro_mount_xyz_m"], 2) + np.array(source["collision_fromto_hand_frame_m"])
            np.testing.assert_allclose(np.fromstring(capsule.get("fromto"), sep=" "),
                                       expected_fromto, rtol=0, atol=1e-12)
        self.assertAlmostEqual(float(self.rubber.body_mass.sum()), 40.58255359, places=9)
        self.assertAlmostEqual(float(self.dex.body_mass.sum()), 41.69666115, places=9)


class LumoUrdfTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.urdf_path = ROOT / "lumo/urdf/lumo.urdf"
        cls.mjlab_path = ROOT / "lumo/lumo_mjlab.xml"
        cls.base = mujoco.MjModel.from_xml_path(str(cls.mjlab_path))
        cls.urdf_model = mujoco.MjModel.from_xml_path(str(cls.urdf_path))

    @staticmethod
    def _rpy_to_rotmat(rpy):
        r, p, y = rpy
        cr, sr = np.cos(r), np.sin(r)
        cp, sp = np.cos(p), np.sin(p)
        cy, sy = np.cos(y), np.sin(y)
        rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
        ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
        rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
        return rz @ ry @ rx

    @staticmethod
    def _quat_to_rotmat(quat):
        mat = np.zeros(9)
        mujoco.mju_quat2Mat(mat, np.asarray(quat, dtype=float))
        return mat.reshape(3, 3)

    def test_urdf_matches_generator_without_drift(self):
        spec = importlib.util.spec_from_file_location("build_lumo_urdf", ROOT / "scripts/build-lumo-urdf.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        self.assertEqual(self.urdf_path.read_text(encoding="utf-8"), module.derive_lumo_urdf(ROOT / "lumo"))

    def test_urdf_schema_geometry_inventory_and_provenance_velocities(self):
        urdf = ET.parse(self.urdf_path).getroot()
        prov = ET.parse(ROOT / "lumo/provenance/29dof/astro_p2_29dof.urdf").getroot()
        prov_vel = {
            j.get("name"): float(j.find("limit").get("velocity"))
            for j in prov.findall("joint") if j.get("type") == "revolute"
        }

        links = urdf.findall("link")
        joints = urdf.findall("joint")
        self.assertEqual(len(links), 30)
        self.assertEqual(len(joints), 29)
        self.assertTrue(all(j.get("type") == "revolute" for j in joints))
        for j in joints:
            jname = j.get("name")
            self.assertIn(jname, prov_vel)
            self.assertAlmostEqual(float(j.find("limit").get("velocity")), prov_vel[jname], places=12)

        visuals = [v for link in links for v in link.findall("visual")]
        collisions = [c for link in links for c in link.findall("collision")]
        self.assertEqual(len(visuals), 37)
        self.assertEqual(len(collisions), 52)
        self.assertTrue(all(v.find("geometry/mesh") is not None for v in visuals))

        counts = {}
        for col in collisions:
            tag = col.find("geometry")[0].tag
            counts[tag] = counts.get(tag, 0) + 1
        self.assertEqual(counts, {"cylinder": 49, "box": 2, "sphere": 1})

    def test_urdf_is_standalone_copyable_and_loads_in_mujoco(self):
        with tempfile.TemporaryDirectory() as temporary:
            bundle = Path(temporary) / "lumo"
            (bundle / "urdf").mkdir(parents=True)
            shutil.copytree(ROOT / "lumo/meshes", bundle / "meshes")
            shutil.copy2(self.urdf_path, bundle / "urdf/lumo.urdf")
            model = mujoco.MjModel.from_xml_path(str(bundle / "urdf/lumo.urdf"))
            self.assertEqual((model.nbody, model.njnt, model.nu, model.nmesh, model.ngeom),
                             (31, 29, 0, 37, 89))

    def test_urdf_matches_mjlab_kinematics_inertias_and_geoms(self):
        base, urdf_m = self.base, self.urdf_model
        self.assertEqual((urdf_m.nbody, urdf_m.njnt, urdf_m.nu, urdf_m.nmesh, urdf_m.ngeom),
                         (31, 29, 0, 37, 89))
        self.assertAlmostEqual(float(urdf_m.body_mass.sum()), 40.58255359, places=9)
        self.assertAlmostEqual(float(urdf_m.body_mass.sum()), float(base.body_mass.sum()), places=12)

        # Body tree, masses, and inertia tensors in link frames.
        for i in range(1, base.nbody):
            b_base = base.body(i)
            b_urdf = urdf_m.body(b_base.name)
            p_base = base.body(int(base.body_parentid[i])).name
            p_urdf = urdf_m.body(int(urdf_m.body_parentid[b_urdf.id])).name
            self.assertEqual(p_urdf, p_base)
            self.assertAlmostEqual(float(b_urdf.mass[0]), float(b_base.mass[0]), places=12)
            np.testing.assert_allclose(b_urdf.ipos, b_base.ipos, rtol=0, atol=1e-10, err_msg=b_base.name)
            r_base = self._quat_to_rotmat(b_base.iquat)
            r_urdf = self._quat_to_rotmat(b_urdf.iquat)
            i_base = r_base @ np.diag(b_base.inertia) @ r_base.T
            i_urdf = r_urdf @ np.diag(b_urdf.inertia) @ r_urdf.T
            np.testing.assert_allclose(i_urdf, i_base, rtol=0, atol=1e-10, err_msg=b_base.name)

        # 29 hinge joints match in order, axis, range, and effort.
        base_joints = [base.joint(i) for i in range(base.njnt) if base.jnt_type[i] != mujoco.mjtJoint.mjJNT_FREE]
        urdf_joints = [urdf_m.joint(i) for i in range(urdf_m.njnt)]
        self.assertEqual([j.name for j in urdf_joints], [j.name for j in base_joints])
        for jb, ju in zip(base_joints, urdf_joints):
            np.testing.assert_allclose(ju.axis, jb.axis, rtol=0, atol=1e-12, err_msg=jb.name)
            np.testing.assert_allclose(ju.range, jb.range, rtol=0, atol=1e-12, err_msg=jb.name)
            np.testing.assert_allclose(urdf_m.jnt_actfrcrange[ju.id], base.jnt_actfrcrange[jb.id],
                                       rtol=0, atol=1e-12, err_msg=jb.name)

        # FK parity at qpos0 and at a representative non-zero pose, plus zero self-collisions at qpos0.
        test_angles = {
            "left_hip_pitch_joint": -0.35, "left_hip_roll_joint": 0.12, "left_hip_yaw_joint": 0.25,
            "left_knee_joint": 0.65, "left_ankle_pitch_joint": -0.3, "left_ankle_roll_joint": 0.08,
            "right_hip_pitch_joint": -0.25, "right_hip_roll_joint": -0.1, "right_hip_yaw_joint": -0.2,
            "right_knee_joint": 0.55, "right_ankle_pitch_joint": -0.25, "right_ankle_roll_joint": -0.06,
            "waist_yaw_joint": 0.3, "waist_pitch_joint": 0.1, "waist_roll_joint": -0.08,
            "left_shoulder_pitch_joint": 0.4, "left_shoulder_roll_joint": 0.35, "left_shoulder_yaw_joint": -0.3,
            "left_elbow_joint": 0.5, "left_wrist_roll_joint": 0.4, "left_wrist_pitch_joint": -0.2,
            "left_wrist_yaw_joint": 0.15,
            "right_shoulder_pitch_joint": -0.3, "right_shoulder_roll_joint": -0.35, "right_shoulder_yaw_joint": 0.25,
            "right_elbow_joint": 0.6, "right_wrist_roll_joint": -0.4, "right_wrist_pitch_joint": 0.2,
            "right_wrist_yaw_joint": -0.15,
        }
        for use_pose in (False, True):
            d_base, d_urdf = mujoco.MjData(base), mujoco.MjData(urdf_m)
            if use_pose:
                for jname, val in test_angles.items():
                    d_base.qpos[base.joint(jname).qposadr[0]] = val
                    d_urdf.qpos[urdf_m.joint(jname).qposadr[0]] = val
            mujoco.mj_forward(base, d_base)
            mujoco.mj_forward(urdf_m, d_urdf)
            if not use_pose:
                self.assertEqual(d_urdf.ncon, 0)
            for i in range(1, base.nbody):
                b_base = base.body(i)
                b_urdf = urdf_m.body(b_base.name)
                np.testing.assert_allclose(d_urdf.xpos[b_urdf.id], d_base.xpos[b_base.id],
                                           rtol=0, atol=1e-10, err_msg=b_base.name)
                r_base = d_base.xmat[b_base.id].reshape(3, 3)
                r_urdf = d_urdf.xmat[b_urdf.id].reshape(3, 3)
                np.testing.assert_allclose(r_urdf, r_base, rtol=0, atol=1e-10, err_msg=b_base.name)

        # Compare every visual and collision geom in URDF XML + compiled MuJoCo state against lumo_mjlab.xml.
        mj_root = ET.parse(self.mjlab_path).getroot()
        urdf_root = ET.parse(self.urdf_path).getroot()
        urdf_links = {el.get("name"): el for el in urdf_root.findall("link")}
        mj_meshes = {m.get("name"): f"../meshes/{m.get('file')}" for m in mj_root.findall("asset/mesh")}

        d_base, d_urdf = mujoco.MjData(base), mujoco.MjData(urdf_m)
        mujoco.mj_forward(base, d_base)
        mujoco.mj_forward(urdf_m, d_urdf)

        for mj_body in mj_root.iter("body"):
            bname = mj_body.get("name")
            link = urdf_links[bname]
            mj_vis = [g for g in mj_body.findall("geom") if g.get("contype") == "0" and g.get("conaffinity") == "0"]
            mj_col = [g for g in mj_body.findall("geom") if not (g.get("contype") == "0" and g.get("conaffinity") == "0")]
            urdf_vis = {v.get("name"): v for v in link.findall("visual")}
            urdf_col = {c.get("name"): c for c in link.findall("collision")}
            self.assertEqual(set(urdf_vis), {g.get("name") for g in mj_vis})
            self.assertEqual(set(urdf_col), {g.get("name") for g in mj_col})

            for g in mj_vis:
                gname = g.get("name")
                v = urdf_vis[gname]
                self.assertEqual(v.find("geometry/mesh").get("filename"), mj_meshes[g.get("mesh")])
                pos = np.fromstring(g.get("pos", "0 0 0"), sep=" ")
                v_xyz = np.fromstring(v.find("origin").get("xyz"), sep=" ")
                np.testing.assert_allclose(v_xyz, pos, rtol=0, atol=1e-9, err_msg=gname)
                r_mj = self._quat_to_rotmat(np.fromstring(g.get("quat", "1 0 0 0"), sep=" "))
                r_ur = self._rpy_to_rotmat(np.fromstring(v.find("origin").get("rpy"), sep=" "))
                np.testing.assert_allclose(r_ur, r_mj, rtol=0, atol=1e-6, err_msg=gname)

            for g in mj_col:
                gname = g.get("name")
                c = urdf_col[gname]
                g_base = base.geom(gname)
                g_urdf = urdf_m.geom(gname)
                gtype = g.get("type", "sphere")
                geom_el = c.find("geometry")[0]
                c_xyz = np.fromstring(c.find("origin").get("xyz"), sep=" ")
                r_ur_local = self._rpy_to_rotmat(np.fromstring(c.find("origin").get("rpy"), sep=" "))

                np.testing.assert_allclose(d_urdf.geom_xpos[g_urdf.id], d_base.geom_xpos[g_base.id],
                                           rtol=0, atol=1e-9, err_msg=gname)
                if gtype == "capsule":
                    self.assertEqual(geom_el.tag, "cylinder")
                    self.assertEqual(int(g_urdf.type[0]), mujoco.mjtGeom.mjGEOM_CYLINDER)
                    p = np.fromstring(g.get("fromto"), sep=" ")
                    p1, p2 = p[:3], p[3:]
                    seg_len = float(np.linalg.norm(p2 - p1))
                    r = float(g.get("size"))
                    self.assertAlmostEqual(float(geom_el.get("radius")), r, places=9)
                    self.assertAlmostEqual(float(geom_el.get("length")), seg_len, places=9)
                    np.testing.assert_allclose(c_xyz, 0.5 * (p1 + p2), rtol=0, atol=1e-9, err_msg=gname)
                    u_expected = (p2 - p1) / seg_len
                    self.assertAlmostEqual(abs(float(r_ur_local[:, 2] @ u_expected)), 1.0, places=9, msg=gname)
                    z_base = d_base.geom_xmat[g_base.id].reshape(3, 3)[:, 2]
                    z_urdf = d_urdf.geom_xmat[g_urdf.id].reshape(3, 3)[:, 2]
                    self.assertAlmostEqual(abs(float(z_base @ z_urdf)), 1.0, places=9, msg=gname)
                    np.testing.assert_allclose(g_urdf.size[:2], g_base.size[:2], rtol=0, atol=1e-9, err_msg=gname)
                else:
                    self.assertEqual(geom_el.tag, gtype)
                    np.testing.assert_allclose(g_urdf.size, g_base.size, rtol=0, atol=1e-9, err_msg=gname)
                    pos = np.fromstring(g.get("pos", "0 0 0"), sep=" ")
                    np.testing.assert_allclose(c_xyz, pos, rtol=0, atol=1e-9, err_msg=gname)
                    r_mj_local = self._quat_to_rotmat(np.fromstring(g.get("quat", "1 0 0 0"), sep=" "))
                    np.testing.assert_allclose(r_ur_local, r_mj_local, rtol=0, atol=1e-6, err_msg=gname)
                    np.testing.assert_allclose(d_urdf.geom_xmat[g_urdf.id], d_base.geom_xmat[g_base.id],
                                               rtol=0, atol=1e-6, err_msg=gname)
