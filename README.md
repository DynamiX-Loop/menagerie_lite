# Menagerie Lite

[![English](https://img.shields.io/badge/Language-English-blue)](README.md) [![简体中文](https://img.shields.io/badge/%E8%AF%AD%E8%A8%80-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-blue)](README.zh-CN.md)

[![Build](https://img.shields.io/github/actions/workflow/status/Dynamicx-Loop/menagerie_lite/build.yml?branch=main)](https://github.com/Dynamicx-Loop/menagerie_lite/actions/workflows/build.yml)

**Menagerie Lite** is a collection of robot and sensor models for the
[MuJoCo](https://github.com/google-deepmind/mujoco) physics engine. Its organization
follows [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie),
with five active native MJCF models across three families, grouped into
Humanoids and Miscellaneous. “Lite” refers to the deliberately small, curated
catalogue.

Each model directory contains the robot description, a scene, local assets,
derivation notes, and licensing records. Source fidelity and available controls
vary by model; the individual READMEs describe those limits.

- [Getting Started](#getting-started)
- [Model Quality and Contributing](#model-quality-and-contributing)
- [Menagerie Models](#menagerie-models)
- [Acknowledgments](#acknowledgments)
- [Changelog](#changelog)
- [License and Disclaimer](#license-and-disclaimer)

## Getting Started

### Prerequisites

The repository pins native MuJoCo **3.11.0** and requires Python 3.12 or later.
The robot READMEs state the tested version; an older minimum version has not
been established for these local models. Install the checkout's dependencies
with [uv](https://docs.astral.sh/uv/):

```bash
git clone https://github.com/Dynamicx-Loop/menagerie_lite.git
cd menagerie_lite
uv sync --locked --extra dev
```

### Overview

All robot families follow the same native organization. For example:

```text
lumo/
├── assets/                     # shared Astro and Unitree hand meshes
├── lumo.xml                    # 29 position-servo gallery default (source of truth)
├── lumo_mjlab.xml              # derived standalone unactuated model (via scripts/build-lumo-mjlab.py)
├── foot_collisions.xml         # shared foot capsule model attached by lumo.xml
├── neck_handle_collisions.xml  # shared neck-handle model attached by lumo.xml
├── lumo.png                    # scene preview
├── scene.xml                   # default scene
├── lumo_with_hands.xml         # same body plus 14 Dex3-1 finger DoFs
├── scene_with_hands.xml        # dexterous-hand scene
├── README.md
├── CHANGELOG.md
├── LICENSE                     # Apache-2.0 for Astro material
├── LICENSING.md
├── LICENSE.Unitree
└── provenance/                 # original source/conversion records
```

Edit family-root model and scene XML directly. For Lumo, `lumo/lumo.xml` (along
with `foot_collisions.xml` and `neck_handle_collisions.xml`) is the source of
truth; run `uv run --locked --extra dev python scripts/build-lumo-mjlab.py` to
regenerate `lumo/lumo_mjlab.xml`. Retained imports and `provenance/` records are
source evidence. Scenes keep each robot's coordinate datum, with lowered floors
for several zero-height models.

A family can be copied and loaded independently of the Python catalog. Keep its
`assets/` directory (and keep `foot_collisions.xml` and
`neck_handle_collisions.xml` alongside `lumo/lumo.xml`). Other retained
descriptions may also use a family-local `meshes -> assets` link.

### Usage

Open a native scene in MuJoCo's interactive viewer:

```bash
uv run python -m mujoco.viewer --mjcf lumo/scene.xml
```

Or load it through the native Python bindings:

```python
import mujoco

model = mujoco.MjModel.from_xml_path("lumo/scene.xml")
data = mujoco.MjData(model)
mujoco.mj_step(model, data)
```

Scenes use native reference initialization. Select named keyframes explicitly;
for example, the Lumo with hands model's `fist` keyframe is not selected by a
normal reset. Standard G1 provides the `stand` keyframe.

MJX compatibility remains deferred. Use top-level family paths for all
maintained robot and sensor descriptions. See [UPSTREAM.md](UPSTREAM.md) for
ownership and migration details.

## Model Quality and Contributing

`make all` checks native layout and XML style, loads and steps all five active
native model/scene pairs across three families, verifies `lumo/lumo_mjlab.xml`
derivation parity from `lumo/lumo.xml`, checks the shared Astro body and hand
sources, checks the standard G1 source hashes and position-servo contract,
checks existing keyframe reset, and loads standalone copied family folders. CI
runs the same native checks. See [CONTRIBUTING.md](CONTRIBUTING.md) and
[AGENTS.md](AGENTS.md) for editing and validation conventions.

These checks cover loading and short simulation; they do not certify a stable
controller, hardware dynamics, or every possible contact configuration. Some
models have no actuators. The Astro Dex3-1 hand mount is an unverified sample.

### Quick contributor setup

```bash
make install
make all
```

## Menagerie Models

The gallery shows one representative for each of three families; the catalog
contains five active models, including variants described in the family READMEs.
DoF counts exclude the floating base. Click a preview to open its
scene in [MuJoCo Live](https://live.mujoco.org/), or a model name for its description.
Viewer links load the latest published `main` branch.
The online viewer may start simulating immediately. Use **Pause**, then **Reset**
for pose inspection; a free humanoid may fall without a balancing controller.

### Humanoids

Humanoid previews are native renders with collision overlays hidden and no
simulation stepping. The standard G1 preview uses its `stand` keyframe; other
humanoid previews use reference initialization. Collision alternatives can
share the same visual appearance.

| Preview | Name | DoFs | License |
| :---: | --- | --- | --- |
| <a href="https://live.mujoco.org/?model=github:Dynamicx-Loop/menagerie_lite/main/lumo/scene.xml"><img src="lumo/lumo.png" alt="Lumo" width="120"></a> | [Lumo](lumo/README.md) | 29 | [Apache-2.0 body; BSD-3-Clause servos](lumo/LICENSING.md) |
| <a href="https://live.mujoco.org/?model=github:Dynamicx-Loop/menagerie_lite/main/unitree_g1/scene.xml"><img src="unitree_g1/g1.png" alt="Unitree G1" width="120"></a> | [Unitree G1](unitree_g1/README.md) | 29 | [BSD-3-Clause](unitree_g1/LICENSE.Menagerie) |

Lumo's 29-DoF gallery model uses position servos with joint-angle controls in
radians. See the [Lumo description](lumo/README.md) for its hand-equipped
variant, collision geometry, and retained sources.

The standard G1 model is imported from MuJoCo Menagerie and uses position
targets in radians. See the [G1 description](unitree_g1/README.md) for its
box-feet variant and control and collision details.

### Miscellaneous

| Preview | Name | DoFs | License |
| :---: | --- | --- | --- |
| <a href="https://live.mujoco.org/?model=github:Dynamicx-Loop/menagerie_lite/main/realsense_d435i/scene.xml"><img src="realsense_d435i/d435i.png" alt="RealSense D435i" width="120"></a> | [RealSense D435i](realsense_d435i/README.md) | 0 | [Apache-2.0](realsense_d435i/LICENSE) |

The D435i model and preview image are imported from MuJoCo Menagerie. It is a
fixed geometry and collision model and does not define camera image streams
or IMU sensors.

## Acknowledgments

This collection retains models and source material from Unitree Robotics,
NVIDIA ProtoMotions, and the existing Astro and Atom bundles. Family source
records identify the available revisions, hashes, modifications, and notices.

MuJoCo Menagerie provides the reference layout, XML formatter, and native
validation conventions. [UPSTREAM.md](UPSTREAM.md) records the pinned upstream
revision and the scope of copied or adapted material. Menagerie Lite is maintained
separately from Google DeepMind's collection.

## Changelog

Repository updates are recorded in [CHANGELOG.md](CHANGELOG.md). Each model
family also has a changelog linked from its README.

## License and Disclaimer

Models and assets retain their individual terms. The gallery links the relevant
license or provenance status for each model; the complete scope is recorded in
[LICENSING.md](LICENSING.md) and each family's licensing notes. The Lumo body
and unactuated base use Apache-2.0; adapted default servos and Unitree hand
material retain BSD-3-Clause terms.

Copied or adapted upstream tooling retains its Apache-2.0 notices and
[license text](LICENSES/Apache-2.0.txt); presentation scenes retain their
[upstream G1 notice](LICENSES/MuJoCo-Menagerie-G1.txt). Model-specific licenses
do not extend to unrelated materials in the repository.
