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

"""Layout and style checks adapted from upstream model_dir_test.py."""

from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

from catalog import MODEL_MAP, PREVIEW_OVERRIDES, ModelType, model_entries
from format_xml import format_xml

ROOT = Path(__file__).resolve().parents[1]
FAMILIES = {"lumo", "unitree_g1", "realsense_d435i"}


class ModelDirectoryTests(unittest.TestCase):
    def test_g1_offers_only_standard_menagerie_and_boxfeet(self):
        entries = [entry for entry in model_entries() if entry["family"] == "unitree_g1"]
        self.assertEqual({entry["model"].name for entry in entries},
                         {"g1.xml", "unitree_g1_29dof_box_feet.xml"})
        self.assertEqual({entry["scene"].name for entry in entries},
                         {"scene.xml", "scene_29dof_box_feet.xml"})

    def test_catalog_and_family_layout(self):
        entries = list(model_entries())
        self.assertEqual({entry["family"] for entry in entries}, FAMILIES)
        self.assertEqual(len(entries), 5)
        self.assertEqual(len(MODEL_MAP), 5)
        self.assertTrue(set(PREVIEW_OVERRIDES).issubset(set(MODEL_MAP)))
        self.assertEqual(len({entry["scene"] for entry in entries}), len(entries))
        self.assertEqual({entry["model"].name for entry in entries if entry["family"] == "lumo"},
                         {"lumo.xml", "lumo_with_hands.xml"})
        for family in FAMILIES:
            for name in ("README.md", "CHANGELOG.md", "LICENSING.md", "scene.xml"):
                self.assertTrue((ROOT / family / name).is_file(), f"{family}/{name}")
            if family == "lumo":
                self.assertTrue((ROOT / "lumo/meshes").is_dir())
                self.assertFalse((ROOT / "lumo/meshes").is_symlink())
                self.assertFalse((ROOT / "lumo/assets").exists())
            else:
                self.assertTrue((ROOT / family / "assets").is_dir())
        for entry in entries:
            for kind in ("model", "scene"):
                self.assertEqual(entry[kind].parent, ROOT / entry["family"])
                self.assertTrue(entry[kind].is_file(), str(entry[kind]))
                for node in ET.parse(entry[kind]).iter():
                    for attribute in ("file", "meshdir", "texturedir", "assetdir"):
                        value = node.get(attribute)
                        if value is not None:
                            self.assertFalse(Path(value).is_absolute(), value)
                            self.assertNotIn("..", Path(value).parts, value)
            scene = ET.parse(entry["scene"]).getroot()
            attachments = scene.findall("worldbody/attach")
            if attachments:
                self.assertFalse(scene.findall("include"))
                assets = scene.findall("asset/model")
                self.assertEqual([node.get("file") for node in assets], [entry["model"].name])
                self.assertEqual([dict(node.attrib) for node in attachments],
                                 [{"model": assets[0].get("name"), "prefix": ""}])
            else:
                self.assertEqual([node.get("file") for node in scene.findall("include")], [entry["model"].name])

    def test_active_models_use_humanoid_and_miscellaneous_categories(self):
        self.assertEqual({kind.name for kind in MODEL_MAP.values()}, {"HUMANOID", "MISC"})
        self.assertEqual({name for name, kind in MODEL_MAP.items() if kind.name == "MISC"},
                         {"realsense_d435i/d435i"})
        self.assertTrue(all(kind == ModelType.HUMANOID for name, kind in MODEL_MAP.items()
                            if not name.startswith("realsense_d435i/")))

    def test_maintained_xml_style(self):
        paths = {ROOT / "lumo/lumo_mjlab.xml", ROOT / "lumo/urdf/lumo.urdf"}
        for entry in model_entries():
            pending = [entry["model"], entry["scene"]]
            while pending:
                path = pending.pop()
                if path in paths:
                    continue
                paths.add(path)
                xml = ET.parse(path).getroot()
                for include in [*xml.iter("include"), *xml.findall("asset/model")]:
                    dependency = Path(include.get("file"))
                    self.assertFalse(dependency.is_absolute())
                    self.assertNotIn("..", dependency.parts)
                    pending.append(ROOT / entry["family"] / dependency)
        for path in paths:
            with self.subTest(path=str(path.relative_to(ROOT))):
                text = path.read_text(encoding="utf-8")
                self.assertEqual(text, format_xml(text))

    def test_lumo_urdf_relative_assets(self):
        lumo_dir = ROOT / "lumo"
        urdf_path = lumo_dir / "urdf/lumo.urdf"
        urdf = ET.parse(urdf_path).getroot()
        lumo_root = lumo_dir.resolve()
        meshes_root = (lumo_dir / "meshes").resolve()
        for node in urdf.iter():
            for attribute in ("filename", "meshdir"):
                value = node.get(attribute)
                if value is None:
                    continue
                rel = Path(value)
                self.assertFalse(rel.is_absolute(), value)
                resolved = (urdf_path.parent / rel).resolve()
                self.assertTrue(resolved.is_relative_to(lumo_root), value)
                if attribute == "filename":
                    self.assertTrue(resolved.is_relative_to(meshes_root), value)
                    self.assertTrue(resolved.is_file(), str(resolved))
