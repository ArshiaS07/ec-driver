# What the controller says about the arm

To everybody who connects to its TCP port 8056 the controller sends a state of 1024 bytes, about 118 times a second.
Table 3.1 of the SDK manual names the fields, see [the documents of the manufacturers](vendor/README.md). Here is what
the manual leaves open.

All of it was measured on one arm, an EA66 with version 3.15.3 of the controller, in 23 recordings of 4.4 h together,
from 9 November to 12 December 2026. Another version may do it differently.

| Field | What it turned out to be |
|---|---|
| `machinePos`, `machineFlangePose` | Where the controller wants the arm to be, **not a measurement**. While it drives an uploaded path both are on that path, to 0.008 mm rms and 0.11 mm at most (105 paths). At rest they do not flicker: in 256 rests of more than half a second a value changed 94 times, once in a rest at most, by up to 0.0012° |
| the rotation in a pose | `rx, ry, rz` in rad mean R = Rz(rz) Ry(ry) Rx(rx) |
| `jointSpeed` | Measured by the motors, in steps of 5 turns of the motor a minute: 0.26 °/s for J1 and J2, 0.31 for J3, 0.39 for the others. It has no sign. It follows the command by 21.2 ms, the same in all joints (sd 0.1 ms from recording to recording, 1 to 2 ms for J3 and J5) |
| `timestamp` | A clock of the controller's own. It is hours away from the time of day, and runs 54 ppm slower than the PC's (sd 1.4 ppm, 17 recordings) |

- **From one state to the next** it takes 8 to 27 ms, and 8.4 ms on average. Once it took 98 ms.
- **On its way to the PC** half of the states take less than 1 ms longer than the fastest ones around them, but 21 % take
  over 5 ms, 1 % over 10 ms, and one took 202 ms. 12 % come together with the next state. So whoever compares the two
  clocks has to go by the earliest arrivals.
- **Two programs** can listen at the same time: 124 times one recorded while another listened too and moved the arm.
- **Joints and flange of a state** belong to the same moment in 98.9 % of the states. In the others the joints are about
  1 ms older. At rest the two fit together to 0.005 mm.
- **Never seen:** a pause, an alarm, a collision, the emergency stop, and the key anywhere but at remote. What the code
  makes of them is taken from the manual.
