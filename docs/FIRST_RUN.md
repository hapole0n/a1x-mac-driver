# The first hour with the real arm

This driver has not moved a real arm yet. This is the plan for the first time. Two people: one at the keyboard, one with a
hand on the power switch. Go on only when a step gave what is written here. When in doubt, stop, write it down and send the
report.

The arm has **no brakes**. It falls when the power goes: also when you press the switch, when a fuse trips, when somebody
pulls the plug. Falling is better than pushing against a person, so the switch stays the last resort. Know beforehand where the
arm will fall.

## 0. Before the power

- [ ] The base is screwed to the table. Nothing and nobody within 80 cm, no glass, no screen.
- [ ] The label on the arm and on the power supply show the same voltage. The papers of the vendor name 24 V in one place and
      48 V in another ([PROTOCOL.md](PROTOCOL.md)).
- [ ] The arm lies folded, as it was in the box. Something soft lies under the elbow and the gripper.
- [ ] The switch is in the 24 V line, not in the mains line behind the table. Try it with the arm switched off.
- [ ] CAN high to high, low to low. With the power off, a multimeter shows about 60 ohm between them: two resistors of
      120 ohm. 120 ohm means that one is missing. Adapters have switches for it.
- [ ] `a1x sim` runs on this Mac, `pytest` too.

## 1. Listen, 10 minutes

```bash
a1x scan                                  # which adapter is there
a1x scan --bus pcan:PCAN_USBBUS1          # counts frames, sends nothing
a1x monitor --bus pcan:PCAN_USBBUS1
```

- [ ] Arm on. `0x052` comes about 200 times a second, `0x054` and `0x055` once. Other identifiers: stop here and send the report.
- [ ] No line `COMMAND FROM ANOTHER PROGRAM` or `THE PROGRAM OF THE VENDOR IS RUNNING`. The program of the vendor must not run on any computer on this bus.
- [ ] No note about the end of frame `0x052`. If there is one, the firmware is different from the one in the notes, and the
      driver will not enable the arm.
- [ ] No note about impossible angles.
- [ ] J3 shows about +1.5 degrees, the others about 0.

The adapter must confirm frames, so do not switch it to "listen only": with nobody else on the bus the arm would get no
acknowledgement and repeat its frames.

## 2. Compare the angles, 15 minutes

The powered arm holds itself. Press gently with a finger on the forearm: the angle has to change by a few hundredths of a degree
in the right joint.

- [ ] Each joint of the table on the screen belongs to the same joint on the arm.
- [ ] Measure J2 and J3 with a protractor or a phone. More than 2 degrees off: stop.
- [ ] `a1x pose` with the six angles gives the position of the fingertips. Compare the height with a ruler, 1 cm is enough.

## 3. Hold, without a move, 5 minutes

```bash
a1x move J1+=0 --bus pcan:PCAN_USBBUS1 --i-understand-the-risk
```

- [ ] The driver says `ready`. Until then it has sent only the pose in which the arm stands.
- [ ] The arm did not move, no noise. It ends after 10 s or at any key except the space bar, and the
      arm stays where it is.
- [ ] `not ready: the arm does not take commands`: end of the day. Do not use `--recover` in the first hour: the motors let go
      for a moment, and the sequence has only been tried in the simulation.
- [ ] No `--grip` in the first hour. The place of the jaws is unknown until the first command, which can open them at full
      speed ([PROTOCOL.md](PROTOCOL.md)). Later: only with the space bar, fingers away.

## 4. One joint, slowly, 15 minutes

J1 turns around the vertical axis, so gravity does not matter.

```bash
a1x move J1+=5 --speed 0.05 --bus pcan:PCAN_USBBUS1 --i-understand-the-risk
```

- [ ] It moves only while the space bar is held, and to the left when seen from behind the arm.
- [ ] Let go in the middle: it slows down and stands still. At this speed that takes about 2 to 3 degrees and one
      second.
- [ ] Back with `J1-=5`. Then J6 and J5, 5 degrees each. Then J2+=10 (up, away from its limit), J3-=10, J4+=5.
- [ ] After every move the arm stands within 0.3 degrees of the goal.

## 5. The cable, 5 minutes

- [ ] The arm unfolded a little, something soft under it. `J1+=20` at 0.05 rad/s, and in the middle the second person pulls the
      CAN plug, not the power. The arm has to stop by itself and stay. This is the point about which the simulation says
      the least: the time that the real arm needs is not published.
- [ ] **End the program before you plug in again**, and nobody touches the arm or stands near it. Up to ten old targets can
      wait in the adapter and leave when the cable is back. The driver tells the adapter to throw them away, but nobody has
      tested whether the adapter does it. If the arm was moved in the meantime, an old target is a jump.
- [ ] Unplug the adapter from the computer as well. It gets its power from there, so it should forget its frames. Plug it
      in again, then the CAN plug: nothing moves.
- [ ] `a1x scan --bus pcan:PCAN_USBBUS1` right after it shows no `0x050`. Write down if it does.

## 6. The report

```bash
a1x report sessions/2027-01-05_170000 --notes "J1 turned the right way, cable: stopped at once"
```

It packs all frames, the times, the largest angles and efforts and your notes into one zip file, without the name of the
computer or of the user. A real arm is always recorded.

Write down as well: voltage and label of the arm, type of the adapter, the angles from the protractor, how long the arm moved
on after the cable was pulled, every noise and smell.

## Stop at once when

- a joint moves that was not named, or in the wrong direction,
- the arm shakes or hums, a motor is too hot to touch,
- the driver stops for a reason that you do not understand,
- somebody comes closer than 80 cm.
