#!/usr/bin/env python3
"""Derive lumo/urdf/lumo.urdf from lumo/lumo.xml (paired with lumo_mjlab.xml), reducing capsules to cylinders."""

from __future__ import annotations

import argparse
import importlib.util
import math
import pathlib
import sys
from lxml import etree

ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from format_xml import format_xml  # noqa: E402

HEADER_COMMENTS = (
    " SPDX-License-Identifier: Apache-2.0 ",
    " Derived from lumo.xml via scripts/build-lumo-urdf.py (paired with lumo_mjlab.xml); do not edit by hand. ",
)

FLOATING_BASE_COMMENTS = (
    " [CAUTION] uncomment when convert to mujoco ",
    ' <link name="world"/>\n  <joint name="floating_base" type="floating">\n    <parent link="world"/>\n    <child link="pelvis"/>\n  </joint> ',
)

# Joint velocity limits (rad/s) from lumo/provenance/29dof/astro_p2_29dof.urdf (not stored in MJCF).
JOINT_VELOCITY_LIMITS: dict[str, float] = {
    "left_hip_pitch_joint": 23.04,
    "left_hip_roll_joint": 23.04,
    "left_hip_yaw_joint": 23.04,
    "left_knee_joint": 23.04,
    "left_ankle_pitch_joint": 26.18,
    "left_ankle_roll_joint": 26.18,
    "right_hip_pitch_joint": 23.04,
    "right_hip_roll_joint": 23.04,
    "right_hip_yaw_joint": 23.04,
    "right_knee_joint": 23.04,
    "right_ankle_pitch_joint": 26.18,
    "right_ankle_roll_joint": 26.18,
    "waist_yaw_joint": 13.04,
    "waist_pitch_joint": 26.18,
    "waist_roll_joint": 26.18,
    "left_shoulder_pitch_joint": 26.18,
    "left_shoulder_roll_joint": 26.18,
    "left_shoulder_yaw_joint": 26.18,
    "left_elbow_joint": 26.18,
    "left_wrist_roll_joint": 26.18,
    "left_wrist_pitch_joint": 20.94,
    "left_wrist_yaw_joint": 20.94,
    "right_shoulder_pitch_joint": 26.18,
    "right_shoulder_roll_joint": 26.18,
    "right_shoulder_yaw_joint": 26.18,
    "right_elbow_joint": 26.18,
    "right_wrist_roll_joint": 26.18,
    "right_wrist_pitch_joint": 20.94,
    "right_wrist_yaw_joint": 20.94,
}


def _load_derive_lumo_mjlab():
    path = pathlib.Path(__file__).resolve().with_name("build-lumo-mjlab.py")
    spec = importlib.util.spec_from_file_location("build_lumo_mjlab", path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Cannot load {path}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.derive_lumo_mjlab


def _parse_floats(raw: str | None, expected_len: int | None = None) -> list[float]:
    if not raw:
        return []
    vals = [float(tok) for tok in raw.split()]
    if expected_len is not None and len(vals) != expected_len:
        raise ValueError(f"Expected {expected_len} floats, got {len(vals)}: {raw!r}")
    return vals


def _clean_float(value: float) -> float:
    return 0.0 if abs(value) < 1e-11 else value


def _fmt_float(value: float) -> str:
    return f"{_clean_float(value):.12g}"


def _fmt_vec(values: list[float] | tuple[float, ...]) -> str:
    return " ".join(_fmt_float(v) for v in values)


def _quat_to_rotmat(quat_wxyz: list[float]) -> list[list[float]]:
    w, x, y, z = quat_wxyz
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm == 0.0:
        raise ValueError("Zero-norm quaternion")
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    return [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ]


def _rotmat_to_rpy(R: list[list[float]]) -> tuple[float, float, float]:
    """Convert a 3x3 rotation matrix to extrinsic XYZ (roll, pitch, yaw)."""
    r20 = max(-1.0, min(1.0, R[2][0]))
    if abs(r20) < 1.0 - 1e-12:
        pitch = math.asin(-r20)
        roll = math.atan2(R[2][1], R[2][2])
        yaw = math.atan2(R[1][0], R[0][0])
    else:
        pitch = math.pi / 2.0 if r20 < 0.0 else -math.pi / 2.0
        roll = 0.0
        yaw = math.atan2(-R[0][1], R[1][1])
    return (_clean_float(roll), _clean_float(pitch), _clean_float(yaw))


def _quat_attr_to_rpy(geom: etree._Element) -> tuple[float, float, float]:
    for unsupported in ("euler", "axisangle", "xyaxes", "zaxis"):
        if geom.get(unsupported) is not None:
            raise ValueError(f"Unsupported rotation attribute {unsupported!r} on geom {geom.get('name')!r}")
    quat_raw = geom.get("quat")
    if quat_raw is None:
        return (0.0, 0.0, 0.0)
    return _rotmat_to_rpy(_quat_to_rotmat(_parse_floats(quat_raw, 4)))


def _z_axis_to_rpy(u: tuple[float, float, float]) -> tuple[float, float, float]:
    """Return extrinsic XYZ rpy rotating +Z ([0, 0, 1]) onto unit vector u."""
    ux, uy, uz = u
    if uz > 1.0 - 1e-12:
        return (0.0, 0.0, 0.0)
    if uz < -1.0 + 1e-12:
        return (math.pi, 0.0, 0.0)
    # Shortest-arc quaternion from (0, 0, 1) to u: w = 1 + uz, v = (-uy, ux, 0).
    return _rotmat_to_rpy(_quat_to_rotmat([1.0 + uz, -uy, ux, 0.0]))


def _append_origin(parent: etree._Element, xyz: list[float] | tuple[float, ...], rpy: tuple[float, float, float]) -> None:
    etree.SubElement(parent, "origin", xyz=_fmt_vec(xyz), rpy=_fmt_vec(rpy))


def _build_inertial(link: etree._Element, body: etree._Element) -> None:
    mj_inertial = body.find("inertial")
    if mj_inertial is None:
        raise ValueError(f"Body {body.get('name')!r} is missing <inertial>")
    if mj_inertial.get("quat") is not None:
        raise ValueError(f"Body {body.get('name')!r} has non-identity <inertial quat>; unsupported")
    fullinertia = _parse_floats(mj_inertial.get("fullinertia"), 6)
    pos = _parse_floats(mj_inertial.get("pos"), 3) if mj_inertial.get("pos") else [0.0, 0.0, 0.0]
    mass = float(mj_inertial.attrib["mass"])

    urdf_inertial = etree.SubElement(link, "inertial")
    _append_origin(urdf_inertial, pos, (0.0, 0.0, 0.0))
    etree.SubElement(urdf_inertial, "mass", value=_fmt_float(mass))
    # MJCF fullinertia order: ixx iyy izz ixy ixz iyz
    etree.SubElement(
        urdf_inertial,
        "inertia",
        ixx=_fmt_float(fullinertia[0]),
        ixy=_fmt_float(fullinertia[3]),
        ixz=_fmt_float(fullinertia[4]),
        iyy=_fmt_float(fullinertia[1]),
        iyz=_fmt_float(fullinertia[5]),
        izz=_fmt_float(fullinertia[2]),
    )


def _build_visual(link: etree._Element, geom: etree._Element, mesh_files: dict[str, str]) -> None:
    if geom.get("type") != "mesh":
        raise ValueError(f"Visual geom {geom.get('name')!r} has non-mesh type {geom.get('type')!r}")
    mesh_name = geom.get("mesh")
    if not mesh_name or mesh_name not in mesh_files:
        raise ValueError(f"Visual geom {geom.get('name')!r} references unknown mesh {mesh_name!r}")

    pos = _parse_floats(geom.get("pos"), 3) if geom.get("pos") else [0.0, 0.0, 0.0]
    rpy = _quat_attr_to_rpy(geom)

    vis_attrib = {"name": geom.attrib["name"]} if geom.get("name") else {}
    urdf_visual = etree.SubElement(link, "visual", **vis_attrib)
    _append_origin(urdf_visual, pos, rpy)
    geometry = etree.SubElement(urdf_visual, "geometry")
    etree.SubElement(geometry, "mesh", filename=mesh_files[mesh_name])
    rgba = geom.get("rgba")
    if rgba is not None:
        mat_name = f"{geom.attrib['name']}_material" if geom.get("name") else "default_material"
        mat = etree.SubElement(urdf_visual, "material", name=mat_name)
        etree.SubElement(mat, "color", rgba=_fmt_vec(_parse_floats(rgba, 4)))


def _build_collision(link: etree._Element, geom: etree._Element) -> None:
    gtype = geom.get("type", "sphere")
    gname = geom.get("name")
    col_attrib = {"name": gname} if gname else {}
    urdf_col = etree.SubElement(link, "collision", **col_attrib)

    if gtype == "capsule":
        if geom.get("fromto") is None:
            raise ValueError(f"Capsule geom {gname!r} is missing fromto")
        fromto = _parse_floats(geom.get("fromto"), 6)
        size = _parse_floats(geom.get("size"), 1)
        p1 = fromto[:3]
        p2 = fromto[3:]
        dx, dy, dz = p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]
        length = math.sqrt(dx * dx + dy * dy + dz * dz)
        if length <= 0.0:
            raise ValueError(f"Capsule geom {gname!r} has zero length")
        center = (0.5 * (p1[0] + p2[0]), 0.5 * (p1[1] + p2[1]), 0.5 * (p1[2] + p2[2]))
        rpy = _z_axis_to_rpy((dx / length, dy / length, dz / length))
        _append_origin(urdf_col, center, rpy)
        geometry = etree.SubElement(urdf_col, "geometry")
        etree.SubElement(geometry, "cylinder", radius=_fmt_float(size[0]), length=_fmt_float(length))
        return

    pos = _parse_floats(geom.get("pos"), 3) if geom.get("pos") else [0.0, 0.0, 0.0]
    rpy = _quat_attr_to_rpy(geom)
    _append_origin(urdf_col, pos, rpy)
    geometry = etree.SubElement(urdf_col, "geometry")

    if gtype == "cylinder":
        size = _parse_floats(geom.get("size"), 2)
        etree.SubElement(geometry, "cylinder", radius=_fmt_float(size[0]), length=_fmt_float(2.0 * size[1]))
    elif gtype == "box":
        size = _parse_floats(geom.get("size"), 3)
        etree.SubElement(geometry, "box", size=_fmt_vec([2.0 * s for s in size]))
    elif gtype == "sphere":
        size = _parse_floats(geom.get("size"), 1)
        etree.SubElement(geometry, "sphere", radius=_fmt_float(size[0]))
    else:
        raise ValueError(f"Unsupported collision geom type {gtype!r} on {gname!r}")


def _build_joint(robot: etree._Element, parent_name: str, child_body: etree._Element) -> None:
    joints = child_body.findall("joint")
    if len(joints) != 1:
        raise ValueError(f"Body {child_body.get('name')!r} has {len(joints)} joints; expected 1")
    mj_joint = joints[0]
    jtype = mj_joint.get("type", "hinge")
    if jtype != "hinge":
        raise ValueError(f"Joint {mj_joint.get('name')!r} has type {jtype!r}; expected 'hinge'")
    if mj_joint.get("pos") not in (None, "0 0 0"):
        raise ValueError(f"Joint {mj_joint.get('name')!r} has non-zero pos {mj_joint.get('pos')!r}")
    for attr in ("quat", "euler", "axisangle", "xyaxes", "zaxis"):
        if child_body.get(attr) is not None:
            raise ValueError(f"Body {child_body.get('name')!r} has rotation attribute {attr!r}; unsupported")

    jname = mj_joint.attrib["name"]
    if jname not in JOINT_VELOCITY_LIMITS:
        raise ValueError(f"Missing velocity limit for joint {jname!r}")

    pos = _parse_floats(child_body.get("pos"), 3) if child_body.get("pos") else [0.0, 0.0, 0.0]
    axis = _parse_floats(mj_joint.get("axis"), 3)
    jrange = _parse_floats(mj_joint.get("range"), 2)
    frcrange = _parse_floats(mj_joint.get("actuatorfrcrange"), 2)
    effort = max(abs(frcrange[0]), abs(frcrange[1]))

    urdf_joint = etree.SubElement(robot, "joint", name=jname, type="revolute")
    _append_origin(urdf_joint, pos, (0.0, 0.0, 0.0))
    etree.SubElement(urdf_joint, "parent", link=parent_name)
    etree.SubElement(urdf_joint, "child", link=child_body.attrib["name"])
    etree.SubElement(urdf_joint, "axis", xyz=_fmt_vec(axis))
    etree.SubElement(
        urdf_joint,
        "limit",
        lower=_fmt_float(jrange[0]),
        upper=_fmt_float(jrange[1]),
        effort=_fmt_float(effort),
        velocity=_fmt_float(JOINT_VELOCITY_LIMITS[jname]),
    )


def derive_lumo_urdf(lumo_dir: pathlib.Path) -> str:
    """Return formatted URDF XML text derived from lumo_dir/lumo.xml (paired with lumo_mjlab.xml)."""
    derive_lumo_mjlab = _load_derive_lumo_mjlab()
    mjlab_xml = derive_lumo_mjlab(lumo_dir)
    mj_root = etree.fromstring(mjlab_xml.encode("utf-8"))

    compiler = mj_root.find("compiler")
    meshdir = compiler.get("meshdir", "") if compiler is not None else ""

    mesh_files: dict[str, str] = {}
    asset = mj_root.find("asset")
    if asset is not None:
        for mesh in asset.findall("mesh"):
            name = mesh.get("name")
            rel_file = mesh.get("file")
            if not name or not rel_file:
                raise ValueError(f"Invalid <mesh> element in derived lumo_mjlab XML: {etree.tostring(mesh)}")
            mesh_path = f"../{meshdir}/{rel_file}" if meshdir else f"../{rel_file}"
            mesh_files[name] = mesh_path

    worldbody = mj_root.find("worldbody")
    if worldbody is None:
        raise ValueError("Missing <worldbody> in derived lumo_mjlab XML")
    root_bodies = worldbody.findall("body")
    if len(root_bodies) != 1 or root_bodies[0].get("name") != "pelvis":
        raise ValueError("Expected single root body 'pelvis' in derived lumo_mjlab XML")
    pelvis = root_bodies[0]

    robot = etree.Element("robot", name="lumo")
    for text in HEADER_COMMENTS:
        robot.append(etree.Comment(text))

    mj_tag = etree.SubElement(robot, "mujoco")
    etree.SubElement(mj_tag, "compiler", meshdir=".", discardvisual="false", fusestatic="false")

    for text in FLOATING_BASE_COMMENTS:
        robot.append(etree.Comment(text))

    def emit_body(body: etree._Element, parent_name: str | None) -> None:
        link_name = body.attrib["name"]
        link = etree.SubElement(robot, "link", name=link_name)
        _build_inertial(link, body)

        for geom in body.findall("geom"):
            is_visual = geom.get("contype") == "0" and geom.get("conaffinity") == "0"
            if is_visual:
                _build_visual(link, geom, mesh_files)
            else:
                _build_collision(link, geom)

        if parent_name is not None:
            _build_joint(robot, parent_name, body)

        for child in body.findall("body"):
            emit_body(child, link_name)

    emit_body(pelvis, None)

    raw = etree.tostring(robot, encoding="unicode")
    return format_xml(raw)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--lumo-dir", type=pathlib.Path, default=ROOT / "lumo")
    ap.add_argument("--check", action="store_true",
                    help="Exit 1 if urdf/lumo.urdf differs from lumo.xml derivation.")
    args = ap.parse_args()

    derived = derive_lumo_urdf(args.lumo_dir)
    out_path = args.lumo_dir / "urdf" / "lumo.urdf"
    if args.check:
        current = out_path.read_text(encoding="utf-8") if out_path.exists() else ""
        if current != derived:
            print(f"{out_path} is out of date with {args.lumo_dir / 'lumo.xml'}; run scripts/build-lumo-urdf.py",
                  file=sys.stderr)
            return 1
        return 0

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(derived, encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
