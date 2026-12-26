# Changelog

## 0.1.0, 26.12.2026

First version. Tested against the simulated arm, not yet on the real one.

- Codec for the frames `0x050` to `0x055`, written from public notes, every fact with its source in `docs/PROTOCOL.md`.
- Driver with states, watchdogs, dead man's switch, soft start and soft stop, and a gate that checks every outgoing frame.
- Forward and inverse kinematics from the URDF of the vendor, compared with MuJoCo.
- Simulated arm on a virtual CAN bus: masses from the URDF, lost frames, stuck joint, pulled cable, power loss.
- Command line: `scan`, `monitor`, `sim`, `move`, `pose`, `replay`, `report`.
