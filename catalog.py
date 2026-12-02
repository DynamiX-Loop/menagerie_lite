# Copyright 2026 DeepMind Technologies Limited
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

"""Curated native models, following MuJoCo Menagerie's root catalog."""

import enum
from pathlib import Path

ROOT = Path(__file__).resolve().parent


class ModelType(int, enum.Enum):
    HUMANOID = 7
    MISC = 10


MODEL_MAP = {
    "lumo/lumo": ModelType.HUMANOID,
    "lumo/lumo_with_hands": ModelType.HUMANOID,
    "unitree_g1/g1": ModelType.HUMANOID,
    "unitree_g1/unitree_g1_29dof_box_feet": ModelType.HUMANOID,
    "realsense_d435i/d435i": ModelType.MISC,
}

PREVIEW_OVERRIDES = {
    "lumo/lumo_with_hands": "lumo/scene_with_hands.xml",
    "unitree_g1/unitree_g1_29dof_box_feet": "unitree_g1/scene_29dof_box_feet.xml",
}


def preview_path(robot, robot_maker):
    return PREVIEW_OVERRIDES.get(robot, f"{robot_maker}/scene.xml")


def display_name(robot):
    return robot.split("/")[-1].replace("_", " ")


def model_entries(root=ROOT):
    """Yield declared native model and scene pairs."""
    root = Path(root)
    for robot in MODEL_MAP:
        family = robot.split("/")[0]
        yield {
            "family": family,
            "model": root / f"{robot}.xml",
            "scene": root / preview_path(robot, family),
        }
