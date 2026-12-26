"""Answers of MuJoCo for the same URDF, stored for the tests: python tools/make_reference.py a1x.urdf

pip install "a1x-mac-driver[reference]". The tests compare forward kinematics, gravity and the mass matrix with them.
"""

from __future__ import annotations

import json
import re
import sys
from pathlib import Path

import mujoco
import numpy as np

OUT = Path(__file__).resolve().parent.parent / "tests" / "data" / "mujoco_reference.json"


def main(path: str) -> None:
    text = Path(path).read_text(encoding="utf-8")
    text = re.sub(r"<(visual|collision)>.*?</\1>", "", text, flags=re.S)  # meshes are not needed
    keep = '<mujoco><compiler fusestatic="false" balanceinertia="false"/></mujoco></robot>'
    model = mujoco.MjModel.from_xml_string(text.replace("</robot>", keep))
    data = mujoco.MjData(model)
    joints = [f"arm_joint{i}" for i in range(1, 7)]
    addr = [model.joint(j).qposadr[0] for j in joints]
    dofs = [model.joint(j).dofadr[0] for j in joints]
    low, high = model.jnt_range[[model.joint(j).id for j in joints]].T
    rng = np.random.default_rng(1)
    rows = []
    for _ in range(40):
        q = rng.uniform(low, high)
        data.qpos[:] = 0
        data.qvel[:] = 0
        data.qpos[addr] = q
        mujoco.mj_forward(model, data)
        full = np.zeros((model.nv, model.nv))
        mujoco.mj_fullM(model, data, full)
        body = data.body("arm_link6")
        rows.append(
            {
                "q": q.round(9).tolist(),
                "position": body.xpos.round(9).tolist(),
                "rotation": body.xmat.round(9).tolist(),
                "gravity": data.qfrc_bias[dofs].round(9).tolist(),
                "mass": full[np.ix_(dofs, dofs)].round(9).tolist(),
            }
        )
    OUT.parent.mkdir(parents=True, exist_ok=True)
    head = {"made_with": f"MuJoCo {mujoco.__version__}", "urdf": "see tools/import_urdf.py"}
    OUT.write_text(json.dumps({**head, "poses": rows}) + "\n", encoding="utf-8", newline="\n")
    print(OUT.name, len(rows))


if __name__ == "__main__":
    main(sys.argv[1])
