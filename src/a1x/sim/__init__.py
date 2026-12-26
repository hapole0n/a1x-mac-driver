"""A simulated A1X that talks to the driver over the same frames as the real one."""

from a1x.sim.arm import SimArm, SimConfig
from a1x.sim.rig import Rig

__all__ = ["Rig", "SimArm", "SimConfig"]
