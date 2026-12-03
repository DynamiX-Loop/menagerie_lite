# BeyondMimic-Style Actuator Modeling for the Lumo Humanoid Robot

## 1. Summary

This report derives BeyondMimic-style actuator parameters—reflected rotor/gear armature ($J_{\text{arm}}$), joint-axis inertia breakdowns, and natural-frequency PD controller gains—for the **29-DoF Lumo humanoid** from first-principles CAD part inertias and the MuJoCo rigid-body model.

**Primary sources:**
- **BeyondMimic paper:** Liao et al. (2025), *BeyondMimic: From Motion Tracking to Versatile Humanoid Control via Guided Diffusion* — Supplement S1 (*Armature*, *Heuristically Designed Parameters*, *Extra Ablation on PD Gains*) and Tables S3 & S4.
- **Motor CAD inertia sheet:** Google Sheet `SR小人形关节转子惯量计算` (`doc_id`: `1GjTudNsOyhB-1tMz-0cvhMQXHPgBZ2LqWYwKJEf8zoE`), tab `原始数据 (Original CSV)` and verification tab `BeyondMimic Table S3_S5`.
- **Lumo physical model:** [lumo_mjlab.xml](../../lumo/lumo_mjlab.xml) (unactuated 29-DoF MJCF, total mass `40.58255 kg`, `armature=0`) and derived [lumo.urdf](../../lumo/urdf/lumo.urdf).

**Headline reflected armature values ($J_{\text{arm}}$):**
- **3907-36** (wrist pitch/yaw): $2.384 \times 10^{-3}\text{ kg}\cdot\text{m}^2$ ($k_p = 9.41$, $k_d = 0.599$)
- **5016-25** (arms, single-actuated): $8.692 \times 10^{-3}\text{ kg}\cdot\text{m}^2$ ($k_p = 34.32$, $k_d = 2.185$)
- **2×5016-25** (ankles & waist pitch/roll, dual-actuated linkage): $1.738 \times 10^{-2}\text{ kg}\cdot\text{m}^2$ ($k_p = 68.63$, $k_d = 4.369$)
- **8513-22** (hips, knees, waist yaw): $4.413 \times 10^{-2}\text{ kg}\cdot\text{m}^2$ ($k_p = 174.20$, $k_d = 11.090$)

> [!NOTE]
> The retired `docs/robots/astro.md` note (removed during docs cleanup) was **stale** and is superseded by this report. It referenced an older hip actuator (`8514-25` with armature `0.081431`), a slightly different `5016-25` constant (`0.008811`), and torque-cap ratios (`1.5`, `1.66`) as armature multipliers. None of those stale values are used here.

---

## 2. The BeyondMimic Actuator Model

BeyondMimic models each joint $j$ under built-in simulator PD control (`BUILT_IN_PD`) as a decoupled second-order rotational mass–spring–damper driven only by its reflected actuator inertia $I_j$:

$$
I_j \ddot{\theta}_j = k_{p,j}(\theta_j^{\ast} - \theta_j) - k_{d,j}\dot{\theta}_j
$$

Matching this to the canonical second-order oscillator $\ddot{\theta}_j + 2\zeta\omega\dot{\theta}_j + \omega^2\theta_j = \omega^2\theta_j^{\ast}$, where $\omega_n = \sqrt{k_{p,j} / I_j}$ and $\zeta = k_{d,j} / (2\sqrt{k_{p,j} I_j})$, yields the BeyondMimic gain formulas:

$$
k_{p,j} = I_j \omega^2, \qquad k_{d,j} = 2 \zeta I_j \omega
$$

with $\omega = 2\pi f$. Key design choices from Supplement S1:

1. **Armature-only inertia ($I_j = I_{\text{armature},j}$):** The apparent link-subtree inertia $I_{\text{subtree}}$ varies strongly with robot configuration, whereas the actuator armature is fixed and dominates distal joints. Using $I_j = I_{\text{armature},j}$ avoids pose-dependent gain scheduling while keeping exact precision unnecessary.
2. **Overdamped ratio ($\zeta = 2$):** Because omitting the link-subtree inertia underestimates the true effective inertia $I_{\text{eff}} = I_{\text{subtree}} + I_{\text{armature}}$, choosing $\zeta = 2$ compensates for the unmodeled downstream mass so the closed-loop joint does not under-damp or ring.
3. **Natural frequency ($f = 10\text{ Hz}$, $\omega = 20\pi \approx 62.832\text{ rad/s}$):** Selected via ablation (Supplement Fig. S2). A lower frequency ($5\text{ Hz}$) degrades tracking accuracy, while a higher frequency ($25\text{ Hz}$) produces slightly lower local pose error at the cost of high-frequency oscillations, large torque overshoots, and audible gearbox stress.
4. **Action scale ($\alpha_j$):** Policy outputs $a_j$ are scaled around default joint positions $\theta_{0,j}$ such that unit actions correspond to $25\%$ of maximum torque displacement:
   $$
   \alpha_j = \frac{0.25\,\tau_{j,\max}}{k_{p,j}}
   $$
   This assumes contacts primarily occur near $\theta_0$ and that hardware torque limits scale with expected joint loads.
5. **Physical significance of armature:** BeyondMimic emphasizes that armature is a **real physical inertia contribution**, not a numerical stability knob. Setting armature to zero in simulation causes excessive joint accelerations, overswinging, and self-collisions during dynamic motions on hardware.

---

## 3. How Reflected Armature Is Calculated

In a geared actuator, part of the electromagnetic torque accelerates the motor rotor and intermediate transmission stages themselves before reaching the joint output. Let $N$ be the overall gear ratio defined kinematically as **motor revolutions per joint revolution** ($\dot{\theta}_{\text{motor}} = N\dot{\theta}_{\text{joint}}$).

From Lagrangian mechanics, the rotational kinetic energy of a rotor with inertia $J_r$ spinning at $\dot{\theta}_{\text{motor}} = N\dot{\theta}$ is:

$$
T_r = \frac{1}{2} J_r \dot{\theta}_{\text{motor}}^2 = \frac{1}{2} \left(J_r N^2\right) \dot{\theta}^2
$$

Thus, viewed from the joint output shaft, any inertia spinning at speed ratio $N_k$ contributes $J_k N_k^2$ to the generalized mass matrix $M(q)$. For a **two-stage planetary gearbox** with stage-1 reduction $g_1$ and stage-2 reduction $g_2$ (total reduction $N = g_1 g_2$), BeyondMimic (Table S3) sums three speed-grouped contributions:

$$
J_{\text{arm}} = J_r (g_1 g_2)^2 + J_1 g_2^2 + J_2
$$

where:
- **$J_r$** is the inertia of all parts rotating at full motor speed (rotor, rotor shaft/flange, stage-1 sun gear, encoder hub/ring, high-speed bearing inner races).
- **$J_1$** is the inertia of stage-1 carrier components rotating at intermediate speed $\dot{\theta}_{\text{motor}} / g_1 = g_2 \dot{\theta}$ (stage-1 planet carrier, stage-2 sun gear, intermediate bearing races, and stage-1 planets).
- **$J_2$** is the inertia of stage-2 output components rotating at joint speed $\dot{\theta}$ (stage-2 planet carrier/output flange, output bearing inner race, fasteners, stage-2 planets).

**Dual-actuated linkage joints:** When two identical actuators drive a pair of joints (such as ankle pitch/roll or waist pitch/roll) through a spatial or differential parallel linkage with actuator-to-joint Jacobian $\mathbf{J}_{\text{act}}$ ($\dot{\mathbf{q}}_{\text{act}} = \mathbf{J}_{\text{act}}\dot{\mathbf{q}}_{\text{joint}}$), the reflected joint inertia matrix is:

$$
\mathbf{I}_{\text{arm,joint}} = \mathbf{J}_{\text{act}}^{\top} \operatorname{diag}(J_{\text{arm},1}, J_{\text{arm},2}) \mathbf{J}_{\text{act}}
$$

Following BeyondMimic Supplement S1, when the linkage is effectively $1:1$ in the nominal pose (e.g., $\mathbf{J}_{\text{act}} = \begin{bmatrix} 1 & 1 \\ 1 & -1 \end{bmatrix}$ for a symmetric pushrod differential), each diagonal entry equals $1^2 + 1^2 = 2$, so each joint's effective armature is modeled as **$2 \times J_{\text{arm}}$**.

---

## 4. Mapping Raw Motor Parameters to the BeyondMimic Model

The raw CAD spreadsheet tab (`原始数据 (Original CSV)`) lists part-level rotational inertias in $\text{kg}\cdot\text{mm}^2$ grouped into three speed tiers (`组件`):

| Sheet Tier (`组件`) | BeyondMimic Term | Conversion & Grouping Rule |
|---|---|---|
| `高速端` (High-speed side) | $J_r$ | $\sum (\text{零件惯量} \times \text{数量}) \times 10^{-6}\text{ kg}\cdot\text{m}^2$ |
| `一级减速端` (Stage-1 side) | $J_1$ | $\sum (\text{零件惯量} \times \text{数量}) \times 10^{-6}\text{ kg}\cdot\text{m}^2$ |
| `二级减速端` (Stage-2 / output side) | $J_2$ | $\sum (\text{零件惯量} \times \text{数量}) \times 10^{-6}\text{ kg}\cdot\text{m}^2$ |

The sheet lists cumulative gear ratios in column `C` (`减速比`): $g_1$ is on the `一级减速端` row, and the total ratio $N = g_1 g_2$ is on the `二级减速端` row, so $g_2 = N / g_1$.

> [!WARNING]
> **The $\eta$ (efficiency) pitfall in the raw sheet:**
> The `原始数据` tab computes a motor-side equivalent inertia (`折算电机端惯量`, column `I`) by dividing downstream inertias by column `E` (`系数`), which equals $N^2 \eta$ (using $\eta_1 = 0.95$ and $\eta_2 = 0.90$). For example, for `3907-36`, `E13` $= 36^2 \times 0.90 = 1166.4$ instead of $36^2 = 1296$, yielding a motor-side sum of $1.842\text{ kg}\cdot\text{mm}^2$.
>
> Multiplying that motor-side sum back by $1166.4 \times 10^{-6}$ gives $2.149 \times 10^{-3}\text{ kg}\cdot\text{m}^2$, which **underestimates** the true physical armature ($2.384 \times 10^{-3}\text{ kg}\cdot\text{m}^2$) by **$9.87\%$** ($\approx 1 - \eta_2$).
>
> In Lagrangian dynamics and rigid-body simulators (MuJoCo, IsaacLab, Pinocchio), the mass matrix $M(q)$ derives strictly from kinetic energy $T = \frac{1}{2} J_r (N\dot{q})^2$ and must use **pure kinematic velocity ratios $N^2$ without $\eta$**. Mechanical transmission losses ($\eta < 1$) are dissipative forces and belong in friction/damping models, not in the mass matrix.

**Worked example (`3907-36`, $g_1 = 6$, $N = 36 \implies g_2 = 6$):**
- **High-speed parts ($J_r$):** rotor (`1.451`) + shaft (`0.141`) + stage-1 sun (`0.004`) + encoder gear (`0.014`) + magnet ring (`0.130`) + 6700 inner (`0.021`) + 6800 inner (`0.038`) $= 1.799\text{ kg}\cdot\text{mm}^2 = 1.799 \times 10^{-6}\text{ kg}\cdot\text{m}^2$.
- **Stage-1 parts ($J_1$):** planets ($0.272 \times 3 = 0.816$) + carrier (`0.533`) + stage-2 sun (`0.010`) + 683 inner (`0.0005`) $= 1.3595\text{ kg}\cdot\text{mm}^2 = 1.360 \times 10^{-6}\text{ kg}\cdot\text{m}^2$.
- **Stage-2 parts ($J_2$):** planets ($0.365 \times 3 = 1.095$) + carrier (`0.674`) + 4P6805 inner (`1.354`) + 683 outer (`0.0024`) + screws ($0.011 \times 4 = 0.044$) + pins ($0.034 \times 2 = 0.068$) $= 3.2374\text{ kg}\cdot\text{mm}^2 = 3.237 \times 10^{-6}\text{ kg}\cdot\text{m}^2$.
- **Reflected total:**
  $$
  J_{\text{arm}} = (1.799 \times 10^{-6})(36)^2 + (1.3595 \times 10^{-6})(6)^2 + 3.2374 \times 10^{-6} = 2.3315 \times 10^{-3} + 4.8942 \times 10^{-5} + 3.2374 \times 10^{-6} = 2.384 \times 10^{-3}\text{ kg}\cdot\text{m}^2
  $$

---

## 5. Table S3: Lumo Actuator Reflected Inertia

Total $J_{\text{arm}} = J_r(g_1 g_2)^2 + J_1 g_2^2 + J_2$ in units of $\text{kg}\cdot\text{m}^2$:

| Actuator | $g_1$ | $g_2$ | $J_r$ | $J_1$ | $J_2$ | $J_r(g_1 g_2)^2$ | $J_1 g_2^2$ | **Total $J_{\text{arm}}$** | Rotor Share |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **3907-36** | 6.000 | 6.000 | 1.799e-06 | 1.360e-06 | 3.237e-06 | 2.332e-03 | 4.894e-05 | **2.384e-03** | 97.8% |
| **5016-25** | 3.636 | 6.707 | 1.447e-05 | 1.214e-06 | 3.509e-05 | 8.602e-03 | 5.460e-05 | **8.692e-03** | 99.0% |
| **8513-22** | 4.615 | 4.836 | 8.760e-05 | 1.263e-05 | 1.957e-04 | 4.363e-02 | 2.953e-04 | **4.413e-02** | 98.9% |

Just as in the BeyondMimic G1 analysis, the high-speed rotor reflected term $J_r (g_1 g_2)^2$ dominates ($97.8\%$–$99.0\%$ of total $J_{\text{arm}}$), while intermediate stage and output hardware contribute only $1.0\%$–$2.2\%$.

### Comparison with Unitree G1 (BeyondMimic Paper Table S3)

| G1 Actuator | $g_1$ | $g_2$ | $J_r$ | $J_1$ | $J_2$ | $J_r(g_1 g_2)^2$ | $J_1 g_2^2$ | **Total $J_{\text{arm}}$** |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 5020-16 | 3.56 | 4.50 | 1.390e-05 | 1.700e-06 | 1.690e-05 | 3.558e-03 | 3.443e-05 | **3.610e-03** |
| 7520-14.3 | 4.50 | 3.18 | 4.890e-05 | 9.800e-06 | 5.330e-05 | 1.003e-02 | 9.921e-05 | **1.018e-02** |
| 7520-22.5 | 4.50 | 5.00 | 4.890e-05 | 1.090e-05 | 7.380e-05 | 2.476e-02 | 2.725e-04 | **2.510e-02** |
| 4010-25 | 5.00 | 5.00 | 6.800e-06 | – | – | 4.250e-03 | – | **4.250e-03** |

Lumo's `8513-22` ($4.413 \times 10^{-2}$) has $1.76\times$ the armature of G1's heaviest `7520-22.5` actuator, `5016-25` ($8.692 \times 10^{-3}$) sits just below G1's `7520-14.3`, and `3907-36` ($2.384 \times 10^{-3}$) is lighter than G1's `5020-16` and `4010-25` wrist actuators.

---

## 6. Joint-to-Actuator Mapping (Lumo 29-DoF)

Lumo's 29 revolute joints in [lumo_mjlab.xml](../../lumo/lumo_mjlab.xml) carry `actuatorfrcrange` torque caps that partition cleanly into the three actuator classes and dual-actuated linkage groups:

| Joint Group | DoFs | `actuatorfrcrange` ($\pm\tau_{\max}$, N·m) | Assigned Actuator | Linkage Mult | Joint Armature $I_{\text{arm}}$ ($\text{kg}\cdot\text{m}^2$) |
|---|---:|---:|---|---:|---:|
| Hip pitch / roll / yaw (L & R) | 6 | 130 | `8513-22` | 1× | 4.413e-02 |
| Knee (L & R) | 2 | 130 | `8513-22` | 1× | 4.413e-02 |
| Waist yaw | 1 | 130 | `8513-22` | 1× | 4.413e-02 |
| Ankle pitch (L & R) | 2 | 60 | `5016-25` | 2× (dual linkage) | 1.738e-02 |
| Ankle roll (L & R) | 2 | 45 | `5016-25` | 2× (dual linkage) | 1.738e-02 |
| Waist pitch | 1 | 60 | `5016-25` | 2× (dual linkage) | 1.738e-02 |
| Waist roll | 1 | 50 | `5016-25` | 2× (dual linkage) | 1.738e-02 |
| Shoulder pitch / roll / yaw, elbow, wrist roll (L & R) | 10 | 30 | `5016-25` | 1× | 8.692e-03 |
| Wrist pitch / yaw (L & R) | 4 | 10 | `3907-36` | 1× | 2.384e-03 |

---

## 7. Table S4: Joint-Axis Inertia for Lumo

Subtree inertia $I_{\text{subtree}}^{\text{axis}}$ was computed in MuJoCo 3.11.0 from [lumo_mjlab.xml](../../lumo/lumo_mjlab.xml) by projecting each downstream body's world-frame inertia tensor and parallel-axis offset mass onto the joint axis, and cross-checked against the diagonal of the full joint-space mass matrix $M(q)_{jj}$ (agreement within $< 10^{-9}$ relative error across all 29 joints).

The primary columns evaluate the **zero pose** (`qpos = 0`). Because `lumo_mjlab.xml` has no keyframes, the last two columns also show a **bent-knee default pose** (`hip_pitch = -0.312`, `knee = 0.669`, `ankle_pitch = -0.363`, `elbow = 0.2`, `left_shoulder_{pitch,roll} = 0.2`, `right_shoulder_pitch = 0.2`, `right_shoulder_roll = -0.2` rad) to illustrate configuration dependence.

| Joint | Actuator | $I_{\text{subtree}}^{\text{axis}}$ (zero) | $I_{\text{armature}}$ | $I_{\text{eff}}^{\text{axis}}$ (zero) | Armature % (zero) | $I_{\text{subtree}}^{\text{axis}}$ (bent) | Armature % (bent) |
|---|---|---:|---:|---:|---:|---:|---:|
| **Left Arm** | | | | | | | |
| `left_shoulder_pitch_joint` | 5016-25 | 1.728e-01 | 8.692e-03 | 1.815e-01 | 4.8% | 1.906e-01 | 4.4% |
| `left_shoulder_roll_joint` | 5016-25 | 1.160e-01 | 8.692e-03 | 1.247e-01 | 7.0% | 1.417e-01 | 5.8% |
| `left_shoulder_yaw_joint` | 5016-25 | 5.839e-02 | 8.692e-03 | 6.709e-02 | 13.0% | 5.641e-02 | 13.4% |
| `left_elbow_joint` | 5016-25 | 5.779e-02 | 8.692e-03 | 6.648e-02 | 13.1% | 5.779e-02 | 13.1% |
| `left_wrist_roll_joint` | 5016-25 | 8.397e-04 | 8.692e-03 | 9.532e-03 | **91.2%** | 8.397e-04 | **91.2%** |
| `left_wrist_pitch_joint` | 3907-36 | 6.111e-03 | 2.384e-03 | 8.495e-03 | 28.1% | 6.111e-03 | 28.1% |
| `left_wrist_yaw_joint` | 3907-36 | 2.344e-03 | 2.384e-03 | 4.728e-03 | **50.4%** | 2.344e-03 | **50.4%** |
| **Left Leg** | | | | | | | |
| `left_hip_pitch_joint` | 8513-22 | 9.376e-01 | 4.413e-02 | 9.817e-01 | 4.5% | 9.001e-01 | 4.7% |
| `left_hip_roll_joint` | 8513-22 | 8.881e-01 | 4.413e-02 | 9.323e-01 | 4.7% | 8.080e-01 | 5.2% |
| `left_hip_yaw_joint` | 8513-22 | 9.017e-03 | 4.413e-02 | 5.314e-02 | **83.0%** | 5.324e-02 | **45.3%** |
| `left_knee_joint` | 8513-22 | 1.327e-01 | 4.413e-02 | 1.768e-01 | 25.0% | 1.305e-01 | 25.3% |
| `left_ankle_pitch_joint` | 2×5016-25 | 3.438e-03 | 1.738e-02 | 2.082e-02 | **83.5%** | 3.438e-03 | **83.5%** |
| `left_ankle_roll_joint` | 2×5016-25 | 1.086e-03 | 1.738e-02 | 1.847e-02 | **94.1%** | 1.086e-03 | **94.1%** |
| **Waist** | | | | | | | |
| `waist_yaw_joint` | 8513-22 | 4.320e-01 | 4.413e-02 | 4.762e-01 | 9.3% | 4.849e-01 | 8.3% |
| `waist_pitch_joint` | 2×5016-25 | 7.264e-01 | 1.738e-02 | 7.438e-01 | 2.3% | 6.697e-01 | 2.5% |
| `waist_roll_joint` | 2×5016-25 | 8.871e-01 | 1.738e-02 | 9.045e-01 | 1.9% | 9.843e-01 | 1.7% |

- **Left/right symmetry:** Right arm and right leg subtree inertias match the left side to within **0.108%** at the zero pose.
- **Physical takeaway:** Just like the Unitree G1 in BeyondMimic Table S4, distal joints (`wrist_roll` 91.2%, `wrist_yaw` 50.4%, `ankle_pitch` 83.5%, `ankle_roll` 94.1%) are heavily dominated by reflected actuator armature. Notably, at zero pose (`straight leg`), `left_hip_yaw_joint` is also $83.0\%$ armature because the straight leg lies near the yaw axis; bending the knee to `0.669 rad` swings the shin away from the yaw axis, raising $I_{\text{subtree}}$ from $9.02 \times 10^{-3}$ to $5.32 \times 10^{-2}$ and dropping the armature share to $45.3\%$.

---

## 8. PD Gains at $f = 10\text{ Hz}$ and $\zeta = 2.0$

Using $\omega = 2\pi(10) = 62.83185\text{ rad/s}$ ($\omega^2 = 3947.8418\text{ s}^{-2}$, $2\zeta\omega = 251.3274\text{ s}^{-1}$), $k_p = I_{\text{arm}} \omega^2$, $k_d = 2\zeta I_{\text{arm}} \omega$, and $\alpha = 0.25\,\tau_{\max}/k_p$ (with $\tau_{\max}$ from `lumo_mjlab.xml` and $v_{\max}$ from [lumo.urdf](../../lumo/urdf/lumo.urdf)):

| Joint Pattern | Actuator | Mult | $I_{\text{arm}}$ ($\text{kg}\cdot\text{m}^2$) | $k_p$ ($\text{N}\cdot\text{m}/\text{rad}$) | $k_d$ ($\text{N}\cdot\text{m}\cdot\text{s}/\text{rad}$) | $\tau_{\max}$ ($\text{N}\cdot\text{m}$) | $\alpha$ ($\text{rad}$) | $v_{\max}$ ($\text{rad/s}$) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| `.*_hip_(pitch\|roll\|yaw)_joint` | 8513-22 | 1× | 4.413e-02 | **174.20** | **11.090** | 130 | 0.1866 | 23.04 |
| `.*_knee_joint` | 8513-22 | 1× | 4.413e-02 | **174.20** | **11.090** | 130 | 0.1866 | 23.04 |
| `waist_yaw_joint` | 8513-22 | 1× | 4.413e-02 | **174.20** | **11.090** | 130 | 0.1866 | 13.04 |
| `.*_ankle_pitch_joint` | 5016-25 | 2× | 1.738e-02 | **68.63** | **4.369** | 60 | 0.2186 | 26.18 |
| `.*_ankle_roll_joint` | 5016-25 | 2× | 1.738e-02 | **68.63** | **4.369** | 45 | 0.1639 | 26.18 |
| `waist_pitch_joint` | 5016-25 | 2× | 1.738e-02 | **68.63** | **4.369** | 60 | 0.2186 | 26.18 |
| `waist_roll_joint` | 5016-25 | 2× | 1.738e-02 | **68.63** | **4.369** | 50 | 0.1821 | 26.18 |
| `.*_(shoulder_(pitch\|roll\|yaw)\|elbow\|wrist_roll)_joint` | 5016-25 | 1× | 8.692e-03 | **34.32** | **2.185** | 30 | 0.2186 | 26.18 |
| `.*_wrist_(pitch\|yaw)_joint` | 3907-36 | 1× | 2.384e-03 | **9.41** | **0.599** | 10 | 0.2657 | 20.94 |

### G1 Reference Gains at $f = 10\text{ Hz}$, $\zeta = 2.0$

Computed from BeyondMimic Table S3 $J_{\text{arm}}$ values for direct comparison:
- `5020-16` ($3.610 \times 10^{-3}$): $k_p = 14.25$, $k_d = 0.907$
- `7520-14.3` ($1.018 \times 10^{-2}$): $k_p = 40.19$, $k_d = 2.559$
- `7520-22.5` ($2.510 \times 10^{-2}$): $k_p = 99.09$, $k_d = 6.308$
- `4010-25` ($4.250 \times 10^{-3}$): $k_p = 16.78$, $k_d = 1.068$

### MJCF / mjlab Configuration Snippet

```xml
<!-- Lumo BeyondMimic-style actuator defaults (f = 10 Hz, zeta = 2.0) -->
<default>
  <default class="lumo_8513_22">
    <joint armature="0.044126"/>
    <position kp="174.20" kv="11.090" forcerange="-130 130"/>
  </default>
  <default class="lumo_5016_25_dual">
    <joint armature="0.017384"/>
    <position kp="68.63" kv="4.369"/>
  </default>
  <default class="lumo_5016_25">
    <joint armature="0.008692"/>
    <position kp="34.32" kv="2.185" forcerange="-30 30"/>
  </default>
  <default class="lumo_3907_36">
    <joint armature="0.002384"/>
    <position kp="9.41" kv="0.599" forcerange="-10 10"/>
  </default>
</default>
```

*(Note: place `kd` in only one location—either `<position kv>` or `<joint damping>`, never both—to avoid double-damping. [lumo.xml](../../lumo/lumo.xml) remains on G1-style gallery defaults (`kp=500`, `dampratio=1`); this report targets training and sim-to-real consumers such as [lumo_mjlab.xml](../../lumo/lumo_mjlab.xml).)*

---

## 9. Assumptions and Caveats

1. **Planet gear lumping:** The CAD spreadsheet groups stage-1 and stage-2 planet gears at carrier angular speed using their spin inertia about their own centers, omitting the planet spin-around-own-axis term $(g_{\text{planet}})^2$ and orbital $m r^2$ offset separately. Because the entire $J_1 g_2^2 + J_2$ sum is only $1.0\%$–$2.2\%$ of $J_{\text{arm}}$, any residual correction is minor.
2. **2× linkage assumption:** Ankle pitch/roll and waist pitch/roll use the BeyondMimic $2\times$ rule (two `5016-25` actuators with an effective $1:1$ differential Jacobian in the nominal pose). Because Lumo's `actuatorfrcrange` caps differ between pitch ($60\text{ N}\cdot\text{m}$) and roll ($45$ or $50\text{ N}\cdot\text{m}$), the true pushrod linkage likely has non-unit lever arms; if CAD linkage Jacobians $\mathbf{J}_{\text{act}}$ become available, replace $2\times J_{\text{arm}}$ with the diagonal of $\mathbf{J}_{\text{act}}^{\top} \operatorname{diag}(J_{\text{arm}}, J_{\text{arm}}) \mathbf{J}_{\text{act}}$.
3. **Actuator-to-joint mapping inferred from torque caps:** The mapping from joint names to `8513-22` / `5016-25` / `3907-36` is inferred from the `actuatorfrcrange` caps in `lumo_mjlab.xml` (`130` / `60,50,45` / `30` / `10 N·m`) alongside the earlier Astro structural layout, rather than an explicit BOM in the MJCF.
4. **Unactuated MJCF baseline:** `lumo_mjlab.xml` currently has `dof_armature = 0` on every joint; armature must be populated before training or sim-to-real evaluation.
5. **Configuration dependence of $I_{\text{subtree}}$:** While $I_{\text{armature}}$ is constant, $I_{\text{subtree}}$ varies with pose (especially `hip_yaw` when the knee bends). Under-damped oscillations on proximal joints if $f$ is pushed higher should be checked in bent-knee and dynamic poses, not just zero pose.

---

## 10. Reproducibility

All numbers, assertions, and markdown tables in this report are generated reproducibly by [scripts/lumo_actuator_model.py](../../scripts/lumo_actuator_model.py), which also verifies every explicit subtree-axis inertia against MuJoCo's `mj_fullM` diagonal to $< 10^{-9}$ relative error.

Run from the `menagerie_lite` root:

```bash
uv run --locked --extra dev python scripts/lumo_actuator_model.py
```
