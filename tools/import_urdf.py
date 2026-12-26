"""Reads the URDF of the vendor and writes the numbers that the package needs: python tools/import_urdf.py a1x.urdf

The URDF comes from https://github.com/userguide-galaxea/robot_descriptions, file a1x_description/urdf/a1x.urdf, commit
a19269bcff8c7924dbdf205184f2934f835d60b8 (package.xml of that folder: license BSD). Meshes are not copied.
"""

from __future__ import annotations

import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

OUT = Path(__file__).resolve().parent.parent / "src" / "a1x" / "data" / "a1x_model.json"
SOURCE = "github.com/userguide-galaxea/robot_descriptions a1x_description/urdf/a1x.urdf commit a19269bcff8c (BSD)"


def numbers(text: str) -> list[float]:
    return [float(x) for x in text.split()]


def main(path: str) -> None:
    root = ET.parse(path).getroot()
    links, joints = [], []
    for link in root.findall("link"):
        i = link.find("inertial")
        m = i.find("inertia").attrib
        links.append(
            {
                "name": link.get("name"),
                "mass": float(i.find("mass").get("value")),
                "com": numbers(i.find("origin").get("xyz")),
                "inertia": [float(m[k]) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")],
            }
        )
    for joint in root.findall("joint"):
        rpy = numbers(joint.find("origin").get("rpy"))
        if any(rpy):
            raise SystemExit(f"{joint.get('name')} has a rotated origin, the model format has no field for it")
        row = {
            "name": joint.get("name"),
            "type": joint.get("type"),
            "parent": joint.find("parent").get("link"),
            "child": joint.find("child").get("link"),
            "origin": numbers(joint.find("origin").get("xyz")),
            "axis": numbers(joint.find("axis").get("xyz")),
        }
        limit = joint.find("limit")
        if limit is not None:
            row["limit"] = {k: float(limit.get(k)) for k in ("lower", "upper", "effort", "velocity")}
        joints.append(row)
    data = {"source": SOURCE, "links": links, "joints": joints}
    OUT.write_text(json.dumps(data, indent=1) + "\n", encoding="utf-8", newline="\n")
    print(OUT.name, len(links), "links", len(joints), "joints")


if __name__ == "__main__":
    main(sys.argv[1])
