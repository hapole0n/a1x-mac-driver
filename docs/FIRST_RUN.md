# The first hour with the real arm

**This program is not a safety device. As long as the arm has power, one person keeps a hand on the power switch and does
nothing else.**

This driver has not moved a real arm yet. This is the plan for the first time. Two people: one at the keyboard, one with a
hand on the power switch. Go on only when a step gave what is written here. When in doubt, stop, write it down and send the
report.

The arm has **no brakes**. It falls when the power goes: also when you press the switch, when a fuse trips, when somebody
pulls the plug. Falling is better than pushing against a person, so the switch stays the last resort. Know beforehand where the
arm will fall.

Three ways to stop, in this order:

1. **Let go of the space bar.** The arm slows down and stands.
2. **Any other key**, for example `q`. The arm slows down, the program ends within about three seconds. Ctrl+C, Ctrl+Z and a
   closed window do the same.
3. **The power switch**, if the first two do not help or somebody is touched. The arm falls.

After 1 and 2 the arm stays powered and holds its pose. After 1 the program still waits for the space bar, for a minute, and
a touch on it moves the arm. So end the program with `q` before anybody goes near the arm. Never use `kill -9`: then nobody slows the arm down.

## 0. Before the power

- [ ] The base is screwed to the table. Nothing and nobody within 80 cm, no glass, no screen.
- [ ] The label on the arm and on the power supply show the same voltage. The papers of the vendor name 24 V in one place and
      48 V in another ([PROTOCOL.md](PROTOCOL.md)).
- [ ] The arm lies folded, as it was in the box. Something soft lies under the elbow and the gripper.
- [ ] The switch is in the supply line of the arm, between power supply and arm, not in the mains line behind the table. The
      second person tries it before the arm is connected, and can reach it without leaning over the arm.
- [ ] CAN high to high, low to low. With the power off, a multimeter shows about 60 ohm between them: two resistors of
      120 ohm. 120 ohm means that one is missing. Adapters have switches for it.
- [ ] `a1x sim` runs on this Mac, `pytest` too.
- [ ] The person at the keyboard has done step 4 once without the arm: `a1x move J1+=5 --speed 0.05` moves the simulated one.
      Hold the space bar, let go, press it again, then `q`. If the arm stops and starts again while the bar is held, the
      keyboard waits too long before it repeats a key: change that in the system settings.
- [ ] The program runs on the computer in front of you, not over ssh or a shared screen: keys could arrive late. The computer has
      its power supply, the lid stays open, and `caffeinate -di` runs in a second window, so that it does not fall asleep.
- [ ] Nothing lies on the keyboard. The window of `a1x` is in front, notifications are off. Without the focus it gets no keys, and
      the arm stops.

## 1. Listen, 10 minutes

```bash
a1x scan                                  # which adapter is there
a1x scan --bus pcan:PCAN_USBBUS1          # counts frames, sends nothing
a1x monitor --bus pcan:PCAN_USBBUS1       # angles, sends nothing, Ctrl+C ends it
```

- [ ] Arm on, hands away from it. `0x052` comes about 200 times a second, `0x054` and `0x055` once. Other identifiers: stop here and send the report.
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

From here on the arm uses its full force. Nobody within 80 cm.

- [ ] Hands off the keyboard. After one to two seconds the driver says `ready`. Until then it has sent only the pose in which the
      arm stands.
- [ ] The arm did not move, no noise. It ends after 10 s or at any key except the space bar, and the
      arm stays where it is.
- [ ] `the arm repeats the same frame`: the arm has been released, its motors are off, and it may lie somewhere else than the angles
      say. End of the day. Switch it off, with something soft under it.
- [ ] `the arm is not ready: the arm does not take commands`: end of the day. Do not use `--recover` in the first hour: the motors let go
      for a moment, and the sequence has only been tried in the simulation.
- [ ] No `--grip` in the first hour. The place of the jaws is unknown until the first command, which can open them at full
      speed ([PROTOCOL.md](PROTOCOL.md)). Later: only with the space bar, fingers away.

## 4. One joint, slowly, 15 minutes

J1 turns around the vertical axis, so gravity does not matter.

```bash
a1x move J1+=5 --speed 0.05 --bus pcan:PCAN_USBBUS1 --i-understand-the-risk
```

- [ ] **Touch the space bar only after the line** `the arm moves: hold the space bar to move`. A press from before does not count.
      `let go of the space bar first` means that the bar is down or was down a moment ago.
- [ ] It moves only while the space bar is held. `q` ends the program, also when the bar has been released. Without any key it
      ends by itself a minute after the release.
- [ ] Let go in the middle: it slows down and stands still. At this speed that takes about 2 to 3 degrees and one
      second. Press again: it goes on to the same goal.
- [ ] Then one line of the table after the other, each only if the one before went as written. Left and right are seen from behind
      the arm: the gripper points away from you, the elbow towards you. The numbers come from the simulated arm.

| Command | Elbow (J3) | Fingertips |
|---|---|---|
| `J1+=5` | 26 mm to the **right** | 12 mm to the left |
| `J1-=5` | back | back |
| `J6+=5`, `J6-=5` | stays | turn on the spot, by 5 degrees and back |
| `J5+=5`, `J5-=5` | stays | 16 mm to the left and back |
| `J2+=10` | 52 mm **up** | 25 mm **down**, towards the soft support |
| `J3-=10` | stays | 77 mm up |
| `J4+=5` | stays | 23 mm down |

- [ ] Before `J2+=10`: under the fingertips is room for 25 mm. If they lie on the support, do `J3-=10` first.
- [ ] After every move the arm stands within 0.3 degrees of the goal.

## 5. The cable, 5 minutes

- [ ] Before the move put the adapter next to the keyboard, so that its CAN plug can be reached from there. If it cannot, a third
      person pulls the plug. Without a third person leave step 5 out.
- [ ] The arm as it stands after step 4, something soft under it. `J1+=20` at 0.05 rad/s: the elbow swings 10 cm to the right. The
      person at the keyboard holds the space bar with one hand and in the middle of the move pulls the CAN plug **at the adapter**
      with the other. **The second person does nothing but keep a hand on the power switch.** The program ends with
      `no angles from the arm`, and the arm has to stop by itself and stay. This is the point about which the simulation says the
      least: the time that the real arm needs is not published. If it goes on moving, use the power switch.
- [ ] **End the program before you plug in again**, and nobody touches the arm or stands near it. Up to ten old targets can
      wait in the adapter and leave when the cable is back. The driver tells the adapter to throw them away, but nobody has
      tested whether the adapter does it. If the arm was moved in the meantime, an old target is a jump.
- [ ] Unplug the adapter from the computer as well. It gets its power from there, so it should forget its frames. Plug it
      in again, then the CAN plug: nothing moves.
- [ ] `a1x scan --bus pcan:PCAN_USBBUS1` right after it shows no `0x050`. Write down if it does.
- [ ] If the driver does not enable the arm any more after this, go to the end of step 6.

## 6. Back, and the power off, 5 minutes

Do not switch the power off while the arm is in the air.

- [ ] At 0.05 rad/s with the space bar: `J1=0`, `J4=0`, `J3=-3.5`, `J2=3.5`. This is as close to the folded pose as the driver goes,
      it keeps 3 degrees away from the limits. The elbow then stands about 2 cm above its support.
- [ ] The soft thing lies under the elbow and **under the gripper**, high enough to touch it: without power J4 lets the gripper drop.
- [ ] Program ended, hands and faces away, power off. The arm sinks onto the support. Fold it when it is limp.

**If the driver does not enable the arm any more:** no `--recover`, no second attempt after the same message. The arm holds its
pose, so there is time. End the program. Push the soft support under the elbow and the gripper with something long, not with the
hand. Everybody goes 80 cm away, then power off. The arm falls about 5 cm. Then write the report.

## 7. The report

```bash
a1x report sessions/2027-01-05_170000 --notes "J1 turned the right way, cable: stopped at once"
```

It packs all frames, the times, the largest angles and efforts and your notes into one zip file, without the name of the
computer or of the user. A real arm is always recorded.

Write down as well: voltage and label of the arm, type of the adapter, the angles from the protractor, how long the arm moved
on after the cable was pulled, every noise and smell.

## Stop at once when

- a joint moves that was not named, or in the wrong direction,
- it moves although nobody holds the space bar,
- the arm shakes or hums, a motor is too hot to touch,
- the driver stops for a reason that you do not understand, or does not enable the arm any more (end of step 6),
- somebody comes closer than 80 cm.
