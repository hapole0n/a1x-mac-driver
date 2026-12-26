import json
from pathlib import Path

import numpy as np
import pytest

from a1x.limits import SafetyConfig
from a1x.sim import Rig


@pytest.fixture(scope="session")
def reference():
    return json.loads((Path(__file__).parent / "data" / "mujoco_reference.json").read_text(encoding="utf-8"))["poses"]


@pytest.fixture
def rig():
    """An enabled arm in the air, 0.5 rad/s allowed."""
    with Rig(SafetyConfig(max_speed=0.5), q=np.deg2rad([0.0, 40.0, -60.0, 20.0, 0.0, 0.0])) as r:
        r.start()
        yield r
