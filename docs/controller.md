# How the controller behaves

What the SDK manual leaves open, and where the controller does something else, see
[the documents of the manufacturers](vendor/README.md). All of it was tried on one arm, an EA66 with version 3.15.3 of the
controller. Another version may do it differently. The numbers come from 23 recordings of 9 November to 12 December 2026,
4.4 h together, and from a day of tests on 25 December 2026.

What matters most:

- The joints and poses in the states are where the arm is told to be, **not a measurement**.
- **The arm goes on when the program dies or the cable is out**, to the end of its path.
- The program that connects first gets the states first, so a recorder is started before the others.
- After an emergency stop the brakes take 4 to 4.5 s to open. The servos cannot be synchronised before.
- The speed that is set on the pendant slows down whatever a program moves, uploaded paths too.

## The states, port 8056

To everybody who connects the controller sends a state of 1024 bytes, about 118 times a second. Table 3.1 names the
fields.

| Field | What it turned out to be |
|---|---|
| `machinePos` | Where the controller wants the joints to be. `get_target_joint` (2.2.2.70) gives the same, and so does `get_joint_pos` (2.2.2.3). While the arm follows an uploaded path they are on it, to 0.0013° rms and 0.014° at most. At rest they stay the same |
| `machineFlangePose` | The flange, seen from the base. The controller computes it from `machinePos` with the lengths in the [arm file](arm-file.md): in 1571 postures at rest both agree to less than 1e-11 mm |
| `rx, ry, rz` of a pose | in rad, and R = Rz(rz) Ry(ry) Rx(rx) |
| `jointSpeed` | Measured by the motors, in steps of 5 turns of the motor a minute: 0.26 °/s for J1 and J2, 0.31 for J3, 0.39 for the others. It has no sign. It follows the command by 21.2 ms in the older recordings and by 22.3 to 22.9 ms on 25 December, all joints alike |
| `timestamp` | A clock of the controller's own. It is hours away from the time of day, and runs 52 to 56 ppm slower than the PC's |

- **Where the arm really is:** `get_actual_joint` (2.2.2.69) asks the motors. They are 22.4 ms behind the command, and at
  rest within 0.0002° of it.
- **Joints and flange of a state** are not always of the same moment. On an uploaded path they are in 96 to 100 % of the
  states, in a joint move in none: up to 1 ms apart, once 1.8 ms, which was 0.18 mm at 99 mm/s. So the joints are the
  better source, and the flange follows from them.
- **The `timestamp` of a state** can be off by 1 ms. On an uploaded path, 24 of 451 states had all their joints 0.9 to
  1.2 ms ahead of or behind it: 0.08 mm at 78 mm/s. All other states were within 0.014 mm of the path.
- **From one state to the next** it takes 8 to 10 ms in 99 of 100 cases, 27 ms at most, and 8.5 ms on average.
- **Sometimes nothing comes** for 0.21 to 0.25 s: 15 times in 76 minutes on 25 December, and once for 0.43 s, but never
  in the 40 minutes before them. Most likely a packet was lost on the way: a Linux kernel waits for 200 ms, and a tick
  or two of 10 ms, before it sends one again. Then all states come at once. Five times 2 to 26 of them were missing.
- **How late a state comes** depends on who else listens. A program alone gets half of the states 0.8 ms after the
  earliest possible moment, and 999 of 1000 within 5 ms. Beside another program some states wait about 9 ms more. For
  the one that connected first it was none in a test of 6 s, and every fourth one in a recording of an hour. For the
  others it was about half, and 1 in 100 came 18 ms late. The `timestamp` in a state tells when it was sent all the
  same. Eight programs at once lost nothing.
- **When a listener takes nothing,** the controller keeps 3 to 27 states for it, as far as seen. Then it cuts one apart
  and drops those that follow. The others notice nothing. `ec::StateDecoder` goes on with the next whole state.

### Out of the ordinary

| What happens | What the states say | What the arm does |
|---|---|---|
| Emergency stop | `emergencyStopState` is 1 and `robotState` is 4, alarm, in the same state. The 2 of the manual never came. After 30 to 38 ms the servos are off, and no longer synchronised | The brakes hold it. The flange sank by 4.5 to 5.2 mm, but **the states go on saying where it was**, until the alarm is cleared. Then J3 reads 360° too much until the servos are synchronised |
| The key leaves remote, at rest | the key at once, the servos off after 58 to 76 ms | It stays |
| The key leaves remote, on the way | the same after 101 to 111 ms | It goes on for about 0.14 s and stands. It does not sink |
| Pause on the pendant | `robotState` is 1 at once | At 1.7 mm/s it stood within one state |
| Collision | not seen yet | |
| Servos off, and on again | at once | The joints change by up to 0.012°, and by up to 0.005° up to 0.15 s after the servos came on |

### A motion

From 129 motions in the recordings, 117 of them along an uploaded path, and those of 25 December. The shortest took 8 ms,
the longest 434 s.

- **The beginning:** the joints change for the first time in the state in which `robotState` becomes 3, moving.
- **The end:** in the first state with 0, stop, the joints are within 0.0016° of where they stay. A joint move ends
  exactly at its goal.
- **122 of them ended where they had begun.** So the place alone does not tell a motion that is over from one that has not
  begun.

## The calls, port 8055

- **One at a time.** The next call goes out when the last one is answered. Points of a path that were sent without
  waiting, twenty every 8 ms, piled up in the controller. After the clean-up and the disconnect both ports refused
  connections until its power was switched off.
- **Eight programs at once** each get their own answers, after 1.2 ms when alone and 2.3 ms for the eighth. The first
  answer of a connection can take 0.1 s.
- **A pause does no harm:** after ten minutes without a call the next one was answered in 1.1 ms.
- **A result is JSON inside a string**: `"result":"\"V3.15.3\""`.
- **`getDH`** answers in mm: index 0 to 7 are the lengths d1 to d8 of figure 12-13 in the user manual, 8 to 11 are 0.

How long the calls that do something take, from the moment they are sent:

| Call | Answer | Effect in the states | n |
|---|---|---|---|
| `set_servo_status`, on | 114 ms | after 110 ms, 35 to 180 | 38 |
| `set_servo_status`, off | 15 ms | after 9 ms, 106 at most | 32 |
| `clearAlarm` | 179 ms | after 156 ms, 144 to 169 | 3 |
| `syncMotorStatus` | 32 ms | after 38 ms | 1 |
| `moveByJoint` | 258 ms, 252 to 268 | moves after 271 ms | 29 |
| `start_trajectory` | 10 ms, and 0.055 ms for each point: 3.3 s for 60,001 points | moves with the answer | 19 |
| `resume_trajectory` | 29 ms | moves after 75 ms | 1 |
| `stop`, `stop_trajectory` | 1 to 12 ms; while `moveByJoint` runs, only after its answer, up to 255 ms | see below | 29 |

### What it refuses

Always with the error -32693, never with a result of `false`:

| When | In its own words |
|---|---|
| The key is not at remote | `Can't operate, robot must be in remote mode.` |
| Servos on or off during an alarm | `Failed to set servo state value, robot is not in stop state.` |
| Servos on before they are synchronised | `Failed to set servo state value, robot is not sync, please sync first.` |
| Synchronising before the brakes are open | `Failed to sync motor status, the brake of robot is not opened.` |
| An upload with the servos off | `Current status not allowed start_push_pos`, and so on for each of its calls |
| A path whose first point is too far away | `current position does not coincide with the track start point` |

### After an emergency stop

`clearAlarm`, then ask `get_servo_brake_off_status` (2.2.11.1) until it says six times 1, then `syncMotorStatus`, then
`set_servo_status 1`. The brakes open one after the other: synchronising was still refused 3.7 and 4.0 s after
`clearAlarm`, and accepted after 4.2 and 4.5 s. The states say nothing about the brakes. When the alarm is cleared on the
pendant, the pendant synchronises too.

## Motions

**A joint move** (`moveByJoint`) turns every joint by its own way, and all arrive together. The percentage is a part of
the top speed of the joint that needs longest. 1 % runs as 2 %.

**An uploaded path** starts when every joint is within about 0.0004° of its first point. That much was accepted 19 times,
0.0046° was refused. `stop_push_pos` says yes to a faulty upload too. Only `check_trajectory` tells: -1 for a missing
point, -3 for a time that goes back. Between two points the arm goes on a smooth curve through them, not on a straight
line. The joints stay within 0.0013° rms of it, the flange within 0.013 mm rms and 0.08 mm at most, at 78 mm/s.

**The speed on the pendant** exists twice: one for teach, and one for play and remote. The second counts for whatever a
program moves. At 50 % a joint move ran at 13.3 instead of 26.6 °/s, and a path of 10 s took 19.9 s. `getSpeed` asks for
it, `setSpeed` changes it.

**A stop** (`stop` for a joint move, `stop_trajectory` for a path) works from any program. The arm goes on at full speed
for about 35 ms, then the speed dies away. Altogether it goes as far as in 0.10 to 0.16 s at its speed: 8 to 10 mm from 51
to 78 mm/s. 99 % of that way is done after 0.22 s, and `robotState` says 0 after 0.32 s. A stop that comes before the arm has
begun is obeyed too (8 of 8).

**When nobody is there any more:** the whole path is in the controller, so the arm follows it to the end when its program
is killed or the cable is out. Only these end it:

- the emergency stop, and the key on the pendant;
- another program, if the network is there: `ec-call ADDRESS stop_trajectory --changes`. After a pause
  `resume_trajectory` lets it go on.

## Tool and user frame

This driver sends joints only, so neither moves its paths, see [the frames file](frames-file.md). For those who send poses
or read other fields, with F the flange seen from the base, T the tool seen from the flange, and U the user frame seen
from the base:

| | |
|---|---|
| `machinePose`, `get_tcp_pose` without numbers | F T |
| `machineUserPose` | U⁻¹ F T |
| `machineFlangePose` | F |
| `machineUserFlangePose` | U⁻¹ F |
| `positiveKinematic`, `inverseKinematic` | the tool in use, not the flange |
| a pose that is uploaded (`pos_type` 1) | the tool for remote, seen from the frame that is sent with it, `ref_frame`. The user frame that is chosen on the pendant does not count |

- There are two tool numbers, one for teach and one for remote. Choosing a tool on the pendant at teach sets both. The
  pendant shows the one of the mode it is in.
- The pendant takes the angles in degrees, in the same order: R = Rz Ry Rx.
- With a user frame on, the joints of an uploaded path were the same as without. With a tool on it was not tried.
- No call takes a tool or a user frame away again. Zeros still count as set. Only *Clear* on the pendant removes them.

## The logs, ports 8058 and 8059

After the line `all`, port 8058 (chapter 4 of the manual) sends the controller's messages, one in a line: the time, the
level (0 for errors, 2 for information), the number, a tab and the text, such as `12/25/26,17:21:17 ErrNo: 2:1000` and
`IP:192.168.1.10 connection`. Whoever connects to port 8055 is in it. Port 8059 (chapter 5) sends the same as fields with
the byte 0x03 between them. The times are those of the controller's clock.
