# What is known about the bus of the A1X, and from where

The vendor sells the A1X with software for Ubuntu and ROS and does not publish the frames on the bus. This page lists every
fact that the driver uses and says how much it can be trusted.

- **V**: written by the vendor.
- **N**: from the public notes of other people who measured it on their own arms. I have not repeated it on a real arm with
  this code yet.
- **A**: my assumption. Only the simulated arm depends on it, or a limit was chosen on the safe side.

## Sources

| | Source | Read on |
|---|---|---|
| V1 | [`a1x.urdf`](https://github.com/userguide-galaxea/robot_descriptions/tree/a19269bcff8c7924dbdf205184f2934f835d60b8/a1x_description), licence field BSD | 26.12.2026 |
| V2 | [Hardware introduction of the A1XY](https://github.com/userguide-galaxea/Product_User_Guide/blob/aca42753cc0399a90790bbc49f671726e960e372/docs/en/Guide/A1XY/A1XY_Hardware_Introduction.md) and Getting Started in the same folder | 26.12.2026 |
| V3 | [SDK of the A1Z](https://github.com/userguide-galaxea/galaxea_a1z), MIT, another arm of the same vendor | 26.12.2026 |
| N1 | Python package `galaxeo` 0.1.0, [PROTOCOL.md, HARDWARE.md, SAFETY.md](https://github.com/machinekind/galaxeo-manipulators/tree/c22459f2ea4bd52fcdd13096a0ea3ac21f0c33b0/docs) | 26.12.2026 |
| P1 | [python-can](https://python-can.readthedocs.io) 4.7.0, source of the interfaces `pcan`, `slcan` and `gs_usb` | 26.12.2026 |

N1 has no licence, so no code was taken from it. The codec here is written from the description. The authors of N1 say that
they read the constants out of the program of the vendor and compared the frames with a live arm.

## Bus

| Fact | Value | |
|---|---|---|
| Kind | CAN FD, 11-bit identifiers, all numbers big-endian int16 | N |
| Bit rates | 1 Mbit/s and 5 Mbit/s for the data, both sampled at 87.5 % | N |
| Supply | 24 V, 5 A, at most 8 A. **Getting Started of the vendor says 48 V.** The data table and N1 say 24 V. Read the label of the arm and of its power supply before you connect anything | V, N |
| Brakes | none, the arm falls when the power goes | V |

## Frames

| Id | From | Bytes | Meaning | |
|---|---|---|---|---|
| `0x050` | computer | 60 | targets of the six joints, five numbers for each | N |
| `0x051` | computer | 10 | target of the gripper, the same five numbers | N |
| `0x052` | arm | 48 | angle, speed, effort of the six joints and the gripper, 200 times a second, then six constant bytes | N |
| `0x053` | computer | 1 | function code | N |
| `0x054` | arm | 16 | status word of each joint and of the gripper, once a second | N |
| `0x055` | arm | 64 | version, once a second. The driver only counts it | N |

CAN FD has no frame of 60 or 10 bytes. On the wire they have 64 and 12, the driver fills them with zeros.

**Five numbers of a target**, each is the value times a scale:

| Field | Scale | Range | What the driver sends |
|---|---|---|---|
| angle, rad | 4700 | -6.5 to 6.5 | the target |
| speed, rad/s | 750 | -40 to 40 | always 0 |
| kp | 60 | 0 to 500 | 20 |
| kd | 150 | 0 to 200 | 1 |
| torque | 600 | -50 to 50 | always 0 |

According to N1 only the angle has an effect, and an arm that gets kp 0 stops listening. The arm is therefore a position
servo: it cannot be made soft, and it does not give way when it hits something.

**Feedback** uses the scales 4700, 750 and 600. The unit of the effort is probably Nm, nobody has confirmed it.

**Function codes.** 2, 3 and 4 switch the motors off, the arm becomes limp and repeats its last `0x052` for ever. 1, 5 and 6 in
this order wake it again, and at 5 the motors let go for a moment. The driver can build only 1, 5 and 6. Targets must be sent
all the time while this happens: N1 reports a swing of 76 degrees when they were not.

**Status bits.** `0x0002` disconnected, `0x0010` no targets arrive (normal at rest), `0x1000` error of the gripper that only
a power cycle clears. The driver uses the second one as proof that the arm takes its targets: it has to go away within
2.5 s, otherwise nothing is moved.

**At rest** the elbow reads about +1.5 degrees, a little outside its limit of 0. The driver lets a joint that starts outside
move only back inside. The gripper reports a meaningless angle until the first `0x051`.

## Arm

| Joint | Limits, deg | Largest speed, rad/s | Largest torque, Nm | |
|---|---|---|---|---|
| J1 | -165 to 165 | 10.5 | 27 | V |
| J2 | 0 to 180 | 12.6 | 50 | V |
| J3 | -190 to 0 | 10.5 | 27 | V |
| J4 | -90 to 90 | 33.0 | 14 | V |
| J5 | -90 to 90 | 33.0 | 14 | V |
| J6 | -165 to 165 | 33.0 | 14 | V |

The driver stays 3 degrees inside these limits, moves at 0.2 rad/s unless it is told otherwise and never plans more than
0.6 rad/s.

Gripper: the angle of its motor goes from about +0.04 rad (closed) to -1.99 rad (open), N. The driver uses -1.95 to +0.04.

## Adapters on macOS

| Adapter | Works for the A1X | |
|---|---|---|
| compatible with PCAN-USB FD | python-can loads the library PCBUSB of the MacCAN project on macOS. N1 used such an adapter with a driver of its own. The way through PCBUSB is not tested with this driver | P |
| serial (slcan) | python-can knows CAN FD at 5 Mbit/s for the firmware of CANable 2.0. Whether it keeps up with 200 frames a second is not tested | P |
| gs_usb, candleLight | no: the Python package `gs_usb` sends only classic CAN | P |

The adapter that comes with the A1Z (V3) speaks classic CAN with other identifiers. That arm has other motors, its frames do
not fit the A1X.

## Assumptions of the simulated arm

Stiffness, damping and friction of the servos, a delay of 5 ms in each direction, 100 ms of silence until the arm keeps its
present pose, 2 degrees between the limit and the hard stop. They are in `SimConfig` and in `sim/arm.py`, marked as assumptions.
Coriolis forces are left out. Masses and centres of mass come from the URDF.
