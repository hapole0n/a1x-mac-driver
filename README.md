**English** | [Polski](README.pl.md)

![A simulated A1X carries a cube, next to it the frames on the bus and the angles of the six joints](docs/assets/banner.gif)

[![CI](https://github.com/hapole0n/a1x-mac-driver/actions/workflows/ci.yml/badge.svg)](https://github.com/hapole0n/a1x-mac-driver/actions/workflows/ci.yml)
[![Licence: MIT](https://img.shields.io/badge/licence-MIT-000080)](LICENSE)
[![Python 3.11+](https://img.shields.io/badge/python-3.11%2B-008080)](pyproject.toml)

> The arm has already been driven from a Mac. This rewritten driver has been tested against the simulated arm so far, the run
> on the real one is next.

The Galaxea A1X is a robot arm with six joints and a gripper. The software of the vendor needs Ubuntu and ROS. This is a driver
in Python for macOS that talks to the arm directly over CAN FD, and a simulated arm on a virtual bus to try it on. When
I pull the cable of the simulated arm in the middle of a move, the driver stops after **55 ms** and sends nothing more, in 60 of 60
runs.

![Pick and place in the simulation: the arm takes a cube on one side and puts it down on the other](docs/assets/pick_and_place.gif)

In the film the driver runs against the simulated arm, all numbers on this page come from there as well. The arm is drawn
from simple boxes and tubes, its joints and masses are those of the vendor. The films as mp4 are in the
[release](https://github.com/hapole0n/a1x-mac-driver/releases/tag/v0.1.0).

## Results

| Measured on the simulated arm | |
|---|---|
| Cable pulled at 60 random moments of a move at 29 deg/s | the driver stops after 55 ms at the latest, the arm moves on by at most 1.06 deg, 0 frames are sent afterwards |
| Space bar released at 29 deg/s | the arm stands after 650 ms, 14 deg further |
| One wrong angle frame, 60 random ones, switch released | all 60 ignored, the arm does not move |
| Waking an arm that was released and fell, 12 runs | it had reported a pose up to 76.2 deg away, while it is woken it moves by at most 0.06 deg at up to 0.7 deg/s |
| Space bar released while the gripper closes | the jaws stand after 260 ms |
| One joint stuck, each of the six in turn | noticed after 125 to 385 ms, then the load is taken off |
| The angle of J2 drifts away while the arm stands still, 14 runs | the driver stops, the arm moves by at most 1.8 deg |
| 40 % of all frames lost in both directions | 12 of 12 moves finished, with 50 % 9 of 12 |
| 100,000 random targets given to the last check before the bus | 23,232 passed, none of them outside the limits |
| Pick and place, 28 s | the arm is never more than 1.4 deg behind its target |
| Forward kinematics and MuJoCo, 40 poses | less than 0.000001 mm apart |
| Inverse kinematics, 300 random poses | 296 solved, error under 0.1 mm |

`python tools/measure.py` makes them again and writes [`results.json`](results.json).

## When the cable is pulled

![The cable is pulled, after 55 ms a window says that no angles come from the arm, after plugging in again nothing moves](docs/assets/pulled_cable.gif)

The arm reports its angles 200 times a second. After 50 ms of silence the driver gives up: it closes the gate, makes the bus
read-only and forgets the move. It looks every 5 ms, hence the 55 ms. When the cable is back, nothing goes on by itself. Somebody has
to call `reset()` and enable the arm again from the pose in which it stands now.

There is one gap that I cannot close from here. The targets of the last 50 ms, up to 10 in the simulation, may still wait in the
adapter and leave when the cable is back. The driver tells the adapter to throw them away, and the simulated one does. Whether a
real adapter does it on macOS is not tested. So with a real arm: end the program and keep away before you plug in again.

![Target and arm for three reasons to stop: space bar released, cable pulled, joint stuck](docs/assets/stops.png)

The picture shows why there are several ways to stop. Letting go of the space bar slows the arm down on its planned line. A
stuck joint must not be pushed, so the driver leads the target back to where the joint really is.
When the joint follows instead, the angle is wrong or something heavy hangs on the arm, and the driver goes quiet. The third run is the row J1 of the
stuck joints in `results.json`.

![Lost frames: up to 40 percent all moves finish, above that the driver stops some of them](docs/assets/lost_frames.png)

## How it works

![Layers of the driver: program, driver, trajectory, codec, gate, transport, and the checks of each](docs/assets/layers.png)

Listening needs no permission and sends nothing. To move, three things have to be true at the same time: somebody has enabled
the arm with `i_understand_the_risk=True`, the arm has confirmed in its status frame that it takes targets, and the dead man's
switch is held down. The gripper needs the switch as well: when it is released, the jaws stop where they are and keep what they
hold.

`a1x move` uses the space bar as this switch. Only a press after the line "hold the space bar to move" counts, for the gripper once
more, so a bar that hangs starts nothing. Any other key ends. Ctrl+C, Ctrl+Z, a closed window and `kill` slow the arm down before the
program ends.

One wrong frame of angles must not move the arm either. The driver ignores a frame that is outside the joint limits or further from
the last one than the arm can have moved, and stops after three in a row. To enable the arm it wants ten frames that agree and
are not copies of each other, because a released arm repeats its last one.
That one is the pose from which the arm fell, so `--recover` first waits for living angles and makes that pose the
target before the motors obey again.

### The gate, one part in depth

The arm cannot be made soft. According to the [public notes of another project](docs/PROTOCOL.md) it ignores the stiffness and
torque in a command and goes to the angle, whatever stands in the way. One wrong number is enough to hurt somebody. So the
last check does not trust the rest of my code. It gets the finished bytes, decodes them again and asks:

1. Is every joint 3 degrees inside its limits, and are the fingertips at least 3 cm above the table?
2. Is the step since the last frame small enough for the allowed speed?
3. Is there a fresh angle of every joint that can be believed, and is the target less than about 10 degrees away from it? Only
   after a fault may it be further away, and then every frame has to bring it nearer.
4. Are speed and torque empty and the gains the usual ones?
5. Is it a function code? Those pass only while a released arm is being woken, once each and in their order.

One "no" and the frame does not leave, the driver stops. Every limit in the configuration has a largest value, so none of them can be switched off. The three function codes that make the arm limp cannot even be
written with the codec, because the arm has no brakes and would fall.

An arm at rest does not fit rule 1: J3 reads 1.5 degrees outside its limit. A joint that starts outside may stay where
it is or move back inside, but not further out.

### Where the protocol comes from

The vendor does not publish the frames. Identifiers and scales come from the public notes of the package
[`galaxeo`](https://github.com/machinekind/galaxeo-manipulators). Its authors write how they got them: they disassembled the library
`libprotocol_modules.so` of the vendor, read the constants out of it, and then compared the frames with a live arm and with the
vendor's own program on the bus. I did neither of the two. The package has no licence, so I took facts and no code.
[`docs/PROTOCOL.md`](docs/PROTOCOL.md) says for every fact whether it comes from the vendor, from the notes or
from me.

## What went wrong and what I changed

| Problem | How it showed | Now |
|---|---|---|
| At 29 deg/s the gate refused a frame before the driver understood that a joint was stuck, so the message was wrong | test with J6 stuck | a stuck joint is noticed at 4.6 deg for 150 ms, and the configuration refuses values with which the gate would be first |
| A stuck joint in the simulation went on with the speed it had | the torque stayed at 50 Nm after the stop | the joint stands at once |
| After waking a released arm the gate refused the first pose: the arm had sunk 0.2 deg below its limit | test of the wake-up sequence | the session begins again at the pose after the sequence |
| Waking a released arm threw it: the driver streamed the pose from before the fall, and at code 6 the arm went there at over 350 deg/s | review, simulated arm that had really fallen | first code 1, then living angles, then this pose as the target |
| One wrong angle frame became the pose to which the driver led the arm after its own stop: 11 to 29 deg with the switch released | review, one false frame in a move | frames are compared with the last one, and the driver follows the present angles, not one sample |
| The gripper moved without the dead man's switch, also after `stop()` | review | it needs the switch, and `stop()` stops it |
| `move` waited for ever when the thread behind it had ended, for example on a full disk | review | it ends with an error, a recording that fails is a stop with a reason |
| A space bar that was let go before the move still moved the arm, by 6.5 deg: the terminal had kept the keys while the driver was waiting for the arm | second review, keys on a pseudo terminal | keys that have waited never count, and the bar has to be up before the move is announced |
| After the space bar was released, `q` was ignored for up to 60 s | second review | any other key ends, also while the arm is being enabled |
| `stop()` while a released arm was being woken did not stop it, the codes that loosen the motors still left | second review | no further code leaves, only after code 5 the code that fastens the motors again |
| When an angle drifted, the driver stopped and then led the arm up to 28.7 deg away after it | second review | it gives up when the arm follows the target |
| The monitor said "ok" for every joint before the first status frame had come | reading the screen of `a1x monitor` | it says "not reported yet" |

## Run it

```bash
git clone https://github.com/hapole0n/a1x-mac-driver && cd a1x-mac-driver
python3 --version            # 3.11 or newer is needed, the python3 that comes with macOS may be older
python3 -m venv .venv && source .venv/bin/activate
pip install -e ".[dev]"
pytest                       # 279 tests, about two minutes
a1x sim                      # pick and place, prints what happens
a1x sim --pull-cable 6       # the same, the cable goes after 6 s
a1x monitor                  # angles of the simulated arm
a1x move J1=20 J2=40         # hold the space bar
a1x pose 0 90 -60 30 0 0     # where the joints and fingertips are
```

From Python:

```python
from a1x.session import Session

with Session("sim") as arm:
    print(arm.listen())  # six angles in degrees
    arm.enable(i_understand_the_risk=True)
    arm.move([20, 40, -60, 20, 0, 0], hold=lambda: True)  # hold is the dead man's switch
    arm.grip(1.0, hold=lambda: True)  # 1 open, 0 closed, the same switch
```

**The real arm.** This program is not a safety device. As long as the arm has power, one person keeps a hand on the power switch
and does nothing else. Read [`docs/FIRST_RUN.md`](docs/FIRST_RUN.md) first. It is a plan for the first hour, from the multimeter
to one joint at 3 deg/s with a second person at the power switch. You need an adapter for CAN FD that is compatible with
PCAN-USB FD, and the PCBUSB library of the MacCAN project. candleLight adapters do not work, their Python package has only
classic CAN.

```bash
a1x monitor --bus pcan:PCAN_USBBUS1                                   # sends nothing
a1x move J1+=5 --speed 0.05 --bus pcan:PCAN_USBBUS1 --i-understand-the-risk
a1x report sessions/2027-01-05_170000 --notes "what I saw"            # one zip with frames and numbers
```

Recordings are in the format of candump. `python tools/films.py` and `python tools/charts.py` draw the pictures again
(`pip install -e ".[assets]"`).

## Structure

```
src/a1x/          protocol, kinematics, trajectory, limits (gate), driver, transport, session, log, report, cli
src/a1x/sim/      simulated arm, common clock, pick and place
tests/            279 tests, reference values from MuJoCo in tests/data
tools/            import of the URDF, measurements, films, charts
docs/             sources of the protocol, plan for the first run
```

## Limitations

- This code has not moved the real arm. The adapters for macOS have not been tried with it either.
- The simulated arm has the masses of the real one, but stiffness, friction, delays and its reaction to silence are my
  assumptions. How far the real arm goes on after the cable is pulled has to be measured.
- Frames that wait in the adapter when the cable is pulled: throwing them away is not tested with a real adapter, and with
  socketcan there is no way to do it, the driver only warns.
- Waking a released arm has been tried in the simulation only. The motors let go for a moment while it happens.
- The place of the jaws is unknown until the first gripper command, which can open them at full speed.
- Wrong angles that look possible, a few degrees away, cannot be told from right ones. If an angle drifts further, the driver stops, and
  taking the load off can still move the arm by about 2 degrees.
- An arm that was released less than 20 ms before `enable` is noticed only afterwards, by its status or its repeated frames.
- The protocol comes from the notes of others. Another firmware may differ. If the end of the angle frame is not the known one,
  the driver shows the angles but does not enable the arm.
- The arm does not know what stands around it. The driver checks the height above the table, not collisions with objects or
  with itself.
- A terminal does not show when a key is released. The space bar counts as held for up to 0.2 s after its last repeat, and
  0.6 s after a single tap. Something that lies on the bar after the move has begun looks like a finger.
- `kill -9` or a computer that crashes ends the targets without a soft stop. The arm then has to notice the silence by itself, as with
  a pulled cable.
- This is software. It does not replace the switch in the power line.

## About

Part of the work for my master's thesis at Lublin University of Technology, a comparison of VLM and VLA control of a robot arm,
together with Dmytro Verheles. Written in December 2026.

The masses, lengths and limits in `src/a1x/data/a1x_model.json` come from the
[URDF of the vendor](https://github.com/userguide-galaxea/robot_descriptions), whose package names the BSD licence. The rest is under
the [MIT licence](LICENSE), the fonts in `tools/style/fonts` under the SIL Open Font License. This project is not connected with Galaxea.

Oleh Kropyva, mail@kropyva.com
