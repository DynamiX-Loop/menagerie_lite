#!/usr/bin/env python3
"""Compute BeyondMimic-style actuator parameters (Tables S3, S4, and PD gains) for Lumo."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
MJCF_PATH = ROOT / "lumo" / "lumo_mjlab.xml"
URDF_PATH = ROOT / "lumo" / "urdf" / "lumo.urdf"

# Raw part inertias from Google Sheet `SR小人形关节转子惯量计算` (tab `原始数据`),
# in kg·mm^2 (converted to kg·m^2 via 1e-6). Each entry is part_inertia * quantity.
RAW_ACTUATORS: dict[str, dict[str, object]] = {
    "3907-36": {
        "g1": 6.0,
        "N": 36.0,
        "rotor_kg_mm2": [1.451, 0.141, 0.004, 0.014, 0.13, 0.021, 0.038],
        "stage1_kg_mm2": [0.272 * 3, 0.533, 0.01, 0.0005],
        "stage2_kg_mm2": [0.365 * 3, 0.674, 1.354, 0.0024, 0.011 * 4, 0.034 * 2],
    },
    "5016-25": {
        "g1": 3.636,
        "N": 24.385,
        "rotor_kg_mm2": [13.423, 0.552, 0.148, 0.068, 0.162, 0.095, 0.019],
        "stage1_kg_mm2": [0.124 * 4, 0.446, 0.016, 0.058, 0.179, 0.019],
        "stage2_kg_mm2": [2.328 * 3, 3.885, 24.015, 0.058, 0.11, 0.011 * 3],
    },
    "8513-22": {
        "g1": 4.615,
        "N": 22.318,
        "rotor_kg_mm2": [76.58, 8.513, 0.58, 0.15, 0.381, 0.5, 0.9],
        "stage1_kg_mm2": [2.343 * 3, 2.2668, 1.2294, 0.6, 0.9, 0.6],
        "stage2_kg_mm2": [21.184 * 3, 49.842, 58.31, 0.8 * 6, 19.198],
    },
}

G1_TABLE_S3 = [
    ("5020-16", 3.56, 4.5, 1.390e-05, 1.700e-06, 1.690e-05, 3.558e-03, 3.443e-05, 3.610e-03),
    ("7520-14.3", 4.5, 3.18, 4.890e-05, 9.800e-06, 5.330e-05, 1.003e-02, 9.921e-05, 1.018e-02),
    ("7520-22.5", 4.5, 5.0, 4.890e-05, 1.090e-05, 7.380e-05, 2.476e-02, 2.725e-04, 2.510e-02),
    ("4010-25", 5.0, 5.0, 6.800e-06, 0.0, 0.0, 4.250e-03, 0.0, 4.250e-03),
]

BENT_KNEE_POSE = {
    "left_hip_pitch_joint": -0.312,
    "right_hip_pitch_joint": -0.312,
    "left_knee_joint": 0.669,
    "right_knee_joint": 0.669,
    "left_ankle_pitch_joint": -0.363,
    "right_ankle_pitch_joint": -0.363,
    "left_elbow_joint": 0.2,
    "right_elbow_joint": 0.2,
    "left_shoulder_roll_joint": 0.2,
    "left_shoulder_pitch_joint": 0.2,
    "right_shoulder_roll_joint": -0.2,
    "right_shoulder_pitch_joint": 0.2,
}


def compute_table_s3() -> dict[str, dict[str, float]]:
    """Compute Table S3 reflected actuator inertia quantities in kg·m^2."""
    results: dict[str, dict[str, float]] = {}
    for name, spec in RAW_ACTUATORS.items():
        g1 = float(spec["g1"])  # type: ignore[arg-type]
        n_total = float(spec["N"])  # type: ignore[arg-type]
        g2 = n_total / g1
        j_r = sum(spec["rotor_kg_mm2"]) * 1e-6  # type: ignore[arg-type]
        j_1 = sum(spec["stage1_kg_mm2"]) * 1e-6  # type: ignore[arg-type]
        j_2 = sum(spec["stage2_kg_mm2"]) * 1e-6  # type: ignore[arg-type]
        term_rotor = j_r * (g1 * g2) ** 2
        term_stage1 = j_1 * (g2**2)
        total_j_arm = term_rotor + term_stage1 + j_2
        results[name] = {
            "g1": g1,
            "g2": g2,
            "N": n_total,
            "J_r": j_r,
            "J_1": j_1,
            "J_2": j_2,
            "rotor_reflected": term_rotor,
            "stage1_reflected": term_stage1,
            "Total_J_arm": total_j_arm,
            "rotor_pct": 100.0 * term_rotor / total_j_arm,
        }
    return results


def map_joint_to_actuator(joint_name: str, tau_max: float) -> tuple[str, int]:
    """Infer actuator type and linkage multiplier from joint name and verify torque cap."""
    if any(k in joint_name for k in ("hip", "knee", "waist_yaw")):
        assert abs(tau_max - 130.0) < 1e-6, f"{joint_name}: unexpected tau_max {tau_max}"
        return "8513-22", 1
    if any(k in joint_name for k in ("ankle", "waist_pitch", "waist_roll")):
        expected = {"ankle_pitch": 60.0, "ankle_roll": 45.0, "waist_pitch": 60.0, "waist_roll": 50.0}
        for key, val in expected.items():
            if key in joint_name:
                assert abs(tau_max - val) < 1e-6, f"{joint_name}: unexpected tau_max {tau_max}"
        return "5016-25", 2
    if any(k in joint_name for k in ("wrist_pitch", "wrist_yaw")):
        assert abs(tau_max - 10.0) < 1e-6, f"{joint_name}: unexpected tau_max {tau_max}"
        return "3907-36", 1
    assert abs(tau_max - 30.0) < 1e-6, f"{joint_name}: unexpected tau_max {tau_max}"
    return "5016-25", 1


def parse_urdf_velocity_limits(path: Path) -> dict[str, float]:
    """Read joint velocity limits from the derived URDF."""
    tree = ET.parse(path)
    vel_map: dict[str, float] = {}
    for joint in tree.findall(".//joint"):
        name = joint.get("name", "")
        limit = joint.find("limit")
        if limit is not None and limit.get("velocity") is not None:
            vel_map[name] = float(limit.get("velocity"))  # type: ignore[arg-type]
    return vel_map


def compute_subtree_axis_inertia(
    model: mujoco.MjModel, qpos_overrides: dict[str, float] | None = None
) -> dict[str, tuple[float, float, float]]:
    """Compute explicit subtree inertia about each joint axis and verify against M[dof, dof]."""
    data = mujoco.MjData(model)
    if qpos_overrides:
        for j in range(1, model.njnt):
            jname = model.joint(j).name
            if jname in qpos_overrides:
                data.qpos[model.jnt_qposadr[j]] = qpos_overrides[jname]
    mujoco.mj_forward(model, data)

    full_m = np.zeros((model.nv, model.nv), dtype=np.float64)
    mujoco.mj_fullM(model, data, full_m)

    out: dict[str, tuple[float, float, float]] = {}
    for j in range(1, model.njnt):
        jname = model.joint(j).name
        dof = model.jnt_dofadr[j]
        body_id = model.jnt_bodyid[j]
        axis = data.xaxis[j]
        anchor = data.xanchor[j]

        i_sub = 0.0
        for b in range(model.nbody):
            cur = b
            while cur != 0 and cur != body_id:
                cur = int(model.body_parentid[cur])
            if cur != body_id:
                continue
            rot = data.ximat[b].reshape(3, 3)
            inertia_world = rot @ np.diag(model.body_inertia[b]) @ rot.T
            offset = data.xipos[b] - anchor
            mass = float(model.body_mass[b])
            i_sub += float(axis @ inertia_world @ axis) + mass * float(
                offset @ offset - (offset @ axis) ** 2
            )

        m_diag = float(full_m[dof, dof])
        rel_err = abs(i_sub - m_diag) / max(abs(m_diag), 1e-12)
        assert rel_err < 1e-9, f"{jname}: subtree {i_sub} != M_diag {m_diag} (rel {rel_err})"
        frc_range = model.jnt_actfrcrange[j]
        tau_max = float(max(abs(frc_range[0]), abs(frc_range[1])))
        assert tau_max > 0.0, f"{jname}: missing actuatorfrcrange"
        out[jname] = (i_sub, m_diag, tau_max)
    return out


def main() -> None:
    s3 = compute_table_s3()
    print("### Table S3: Lumo Actuator Reflected Inertia (kg·m²)\n")
    print("| Actuator | g₁ | g₂ | J_r | J₁ | J₂ | J_r(g₁g₂)² | J₁g₂² | Total J_arm | Rotor % |")
    print("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
    for name, row in s3.items():
        print(
            f"| {name} | {row['g1']:.3f} | {row['g2']:.3f} | {row['J_r']:.3e} | "
            f"{row['J_1']:.3e} | {row['J_2']:.3e} | {row['rotor_reflected']:.3e} | "
            f"{row['stage1_reflected']:.3e} | {row['Total_J_arm']:.3e} | {row['rotor_pct']:.1f}% |"
        )

    model = mujoco.MjModel.from_xml_path(str(MJCF_PATH))
    assert float(model.dof_armature.max()) == 0.0, "Expected unactuated lumo_mjlab armature == 0"
    vel_limits = parse_urdf_velocity_limits(URDF_PATH)

    zero_data = compute_subtree_axis_inertia(model)
    bent_data = compute_subtree_axis_inertia(model, BENT_KNEE_POSE)

    print("\n### Table S4: Joint-Axis Inertia (Left Arm, Left Leg, Waist)\n")
    print("| Joint | Actuator | Mult | I_subtree (zero) | I_armature | I_eff (zero) | Armature % (zero) | I_subtree (bent) | Armature % (bent) |")
    print("|---|---|---:|---:|---:|---:|---:|---:|---:|")
    ordered_s4 = [
        "left_shoulder_pitch_joint",
        "left_shoulder_roll_joint",
        "left_shoulder_yaw_joint",
        "left_elbow_joint",
        "left_wrist_roll_joint",
        "left_wrist_pitch_joint",
        "left_wrist_yaw_joint",
        "left_hip_pitch_joint",
        "left_hip_roll_joint",
        "left_hip_yaw_joint",
        "left_knee_joint",
        "left_ankle_pitch_joint",
        "left_ankle_roll_joint",
        "waist_yaw_joint",
        "waist_pitch_joint",
        "waist_roll_joint",
    ]
    for jname in ordered_s4:
        i_sub0, _, tau_max = zero_data[jname]
        i_sub_b, _, _ = bent_data[jname]
        act, mult = map_joint_to_actuator(jname, tau_max)
        i_arm = s3[act]["Total_J_arm"] * mult
        i_eff0 = i_sub0 + i_arm
        i_eff_b = i_sub_b + i_arm
        print(
            f"| {jname} | {act} | {mult}× | {i_sub0:.3e} | {i_arm:.3e} | {i_eff0:.3e} | "
            f"{100.0 * i_arm / i_eff0:.1f}% | {i_sub_b:.3e} | {100.0 * i_arm / i_eff_b:.1f}% |"
        )

    # Check right-side symmetry vs left side
    max_sym_diff = 0.0
    for jname in zero_data:
        if jname.startswith("left_"):
            rname = "right_" + jname[len("left_") :]
            l_val = zero_data[jname][0]
            r_val = zero_data[rname][0]
            diff = abs(l_val - r_val) / max(l_val, r_val)
            max_sym_diff = max(max_sym_diff, diff)
    print(f"\nMax left/right subtree inertia asymmetry at zero pose: {100.0 * max_sym_diff:.4f}%")

    # PD Gains at f = 10 Hz, zeta = 2
    freq_hz = 10.0
    omega = 2.0 * math.pi * freq_hz
    zeta = 2.0
    print("\n### PD Gains (f = 10 Hz, zeta = 2.0)\n")
    print("| Joint Group | Actuator | Mult | I_arm (kg·m²) | k_p (N·m/rad) | k_d (N·m·s/rad) | τ_max (N·m) | α (rad) | v_max (rad/s) |")
    print("|---|---|---:|---:|---:|---:|---:|---:|---:|")
    groups = [
        ("`.*_hip_(pitch\\|roll\\|yaw)_joint`", "left_hip_pitch_joint"),
        ("`.*_knee_joint`", "left_knee_joint"),
        ("`waist_yaw_joint`", "waist_yaw_joint"),
        ("`.*_ankle_pitch_joint`", "left_ankle_pitch_joint"),
        ("`.*_ankle_roll_joint`", "left_ankle_roll_joint"),
        ("`waist_pitch_joint`", "waist_pitch_joint"),
        ("`waist_roll_joint`", "waist_roll_joint"),
        ("`.*_(shoulder_(pitch\\|roll\\|yaw)\\|elbow\\|wrist_roll)_joint`", "left_shoulder_pitch_joint"),
        ("`.*_wrist_(pitch\\|yaw)_joint`", "left_wrist_pitch_joint"),
    ]
    for pattern, rep_joint in groups:
        _, _, tau_max = zero_data[rep_joint]
        act, mult = map_joint_to_actuator(rep_joint, tau_max)
        i_arm = s3[act]["Total_J_arm"] * mult
        kp = i_arm * (omega**2)
        kd = 2.0 * zeta * i_arm * omega
        alpha = 0.25 * tau_max / kp
        vmax = vel_limits.get(rep_joint, float("nan"))
        print(
            f"| {pattern} | {act} | {mult}× | {i_arm:.3e} | {kp:.2f} | {kd:.3f} | "
            f"{tau_max:.0f} | {alpha:.4f} | {vmax:.2f} |"
        )

    print("\n### G1 Reference Gains (f = 10 Hz, zeta = 2.0)\n")
    for act, _, _, _, _, _, _, _, j_arm in G1_TABLE_S3:
        kp = j_arm * (omega**2)
        kd = 2.0 * zeta * j_arm * omega
        print(f"- {act}: J_arm={j_arm:.3e}, kp={kp:.2f}, kd={kd:.3f}")


if __name__ == "__main__":
    main()
