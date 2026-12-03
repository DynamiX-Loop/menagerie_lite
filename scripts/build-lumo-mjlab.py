#!/usr/bin/env python3
"""Derive lumo/lumo_mjlab.xml from lumo/lumo.xml by inlining <attach> sub-models and stripping actuation."""

from __future__ import annotations

import argparse
import copy
import pathlib
import sys
from lxml import etree

ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from format_xml import format_xml  # noqa: E402

HEADER_COMMENTS = (
    " SPDX-License-Identifier: Apache-2.0 ",
    " Derived from lumo.xml via scripts/build-lumo-mjlab.py; do not edit by hand. ",
)


def _parse_xml(path: pathlib.Path) -> etree._Element:
    parser = etree.XMLParser(remove_blank_text=False, remove_comments=False)
    return etree.fromstring(path.read_bytes(), parser=parser)


def _attached_geoms(model_path: pathlib.Path, body_name: str | None, prefix: str) -> list[etree._Element]:
    sub = _parse_xml(model_path)
    container = sub.find(f".//body[@name='{body_name}']") if body_name else sub.find("worldbody")
    if container is None:
        raise ValueError(f"Attachment target {body_name or 'worldbody'!r} not found in {model_path}")
    geoms: list[etree._Element] = []
    for geom in container.findall("geom"):
        cloned = copy.deepcopy(geom)
        if prefix and cloned.get("name"):
            cloned.set("name", f"{prefix}{cloned.get('name')}")
        geoms.append(cloned)
    return geoms


def derive_lumo_mjlab(lumo_dir: pathlib.Path) -> str:
    """Return formatted XML text for lumo_mjlab.xml derived from lumo_dir/lumo.xml."""
    root = _parse_xml(lumo_dir / "lumo.xml")

    # Standardize derived standalone MJCF/URDF mesh paths to `meshes/`.
    compiler = root.find("compiler")
    if compiler is not None:
        compiler.set("meshdir", "meshes")

    # Strip leading comments on <mujoco> so the derived file has its own SPDX/derivation header.
    for child in list(root):
        if isinstance(child, etree._Comment):
            root.remove(child)
        else:
            break

    # Resolve <asset><model .../></asset> mappings and remove them from <asset>.
    model_files: dict[str, pathlib.Path] = {}
    asset = root.find("asset")
    if asset is not None:
        for model_el in list(asset.findall("model")):
            name = model_el.get("name")
            rel_file = model_el.get("file")
            if not name or not rel_file:
                raise ValueError(f"Invalid <model> asset element in {lumo_dir / 'lumo.xml'}")
            model_files[name] = lumo_dir / rel_file
            asset.remove(model_el)

    # Inline every <attach .../> inside <worldbody> directly into its parent body.
    worldbody = root.find("worldbody")
    if worldbody is not None:
        for attach in list(worldbody.iter("attach")):
            parent = attach.getparent()
            if parent is None:
                continue
            model_name = attach.get("model", "")
            if model_name not in model_files:
                raise ValueError(f"<attach model={model_name!r}> has no matching <asset><model>")
            geoms = _attached_geoms(model_files[model_name], attach.get("body"), attach.get("prefix", ""))
            idx = list(parent).index(attach)
            parent.remove(attach)
            for offset, geom in enumerate(geoms):
                parent.insert(idx + offset, geom)

    # Remove gallery simulation options, defaults, and actuators.
    for tag in ("option", "default", "actuator"):
        for el in list(root.findall(tag)):
            root.remove(el)

    for offset, text in enumerate(HEADER_COMMENTS):
        comment = etree.Comment(text)
        comment.tail = "\n  "
        root.insert(offset, comment)

    raw = etree.tostring(root, encoding="unicode")
    return format_xml(raw)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--lumo-dir", type=pathlib.Path, default=ROOT / "lumo")
    ap.add_argument("--check", action="store_true", help="Exit 1 if lumo_mjlab.xml differs from lumo.xml derivation.")
    args = ap.parse_args()

    derived = derive_lumo_mjlab(args.lumo_dir)
    out_path = args.lumo_dir / "lumo_mjlab.xml"
    if args.check:
        current = out_path.read_text(encoding="utf-8") if out_path.exists() else ""
        if current != derived:
            print(f"{out_path} is out of date with {args.lumo_dir / 'lumo.xml'}; run scripts/build-lumo-mjlab.py",
                  file=sys.stderr)
            return 1
        return 0

    out_path.write_text(derived, encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
