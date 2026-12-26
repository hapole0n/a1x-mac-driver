# Changelog

## 0.1.0, 26.12.2026

First version. Tested against the simulated arm, not yet on the real one.

- Codec for the frames `0x050` to `0x055`, written from public notes, every fact with its source in `docs/PROTOCOL.md`.
- Driver with states, watchdogs, dead man's switch, soft start and soft stop, and a gate that checks every outgoing frame.
- Forward and inverse kinematics from the URDF of the vendor, compared with MuJoCo.
- Simulated arm on a virtual CAN bus: masses from the URDF, lost frames, stuck joint, pulled cable, power loss.
- Only believable angles are used: limits, distance to the last frame, end of the frame, ten in agreement before `enable`.
- A released arm is woken at the place where it lies. The gripper needs the dead man's switch like every move.
- Frames that wait in the adapter are thrown away before a start and after a stop, as far as the adapter can do it.
- The space bar counts only when it is pressed after the move was announced, any other key ends. Ctrl+C, Ctrl+Z, `kill` and a closed
  window are a soft stop.
- `stop()` ends the waking of a released arm. After a fault the target follows the arm only while that takes the load off.
- Command line: `scan`, `monitor`, `sim`, `move`, `pose`, `replay`, `report`.
