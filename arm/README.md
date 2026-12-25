# arm/

The SO-101 driven from a Mac over USB, with no ROS and no container: the
servo bus, the servos' numbering, limits and calibration, the keep-clear
rules, and the tools that measure the arm. Also the ESP32 firmware of the
3VN Arm 1 (`firmware/esp32/`), whose safety logic `threevn_hardware`'s
tests compile on a laptop. A component of its own
([ADR-0007](../docs/decisions/0007-components.md)); the robot agent of
[ADR-0008](../docs/decisions/0008-robot-access.md), the one door to the
motors, is planned to live here.

**The maintainer reviews every change here.** This code moves the real
arm and decides when it stops ([`.github/CODEOWNERS`](../.github/CODEOWNERS)).

## Test it alone

```bash
make arm-test
```

On the host, in `.venv-host` (the target makes it). Every suite runs on a
simulated servo bus, so it needs no arm and no camera. Run
`make so101-fetch` once first: the keep-clear suite measures upstream's
meshes, and skips that part without them.

## What is here

| File | What |
|---|---|
| `so101_bus.py` | The bus from the Mac: registers, the calibration, every stop, and the kinematics (the ROS stack's own file, loaded by path) |
| `servo_ids.py` | The wire: packets, a link to the bus, finding the port. Numbers a new arm's servos (`make servo-ids`) |
| `servo_limits.py` | The servos' own position limits, in their EEPROM: show, widen, restore |
| `find_zero.py` | The joints' zeros, measured by hand (`make find-zero`) |
| `arm_range.py` | The range map: each joint driven slowly towards each end (`make arm-range`) |
| `gain_test.py` | How far each joint settles from its goal, per P gain (`make gain-test`) |
| `keep_clear.py` | The keep-clear rules: what the arm must not touch. The lab applies the same rule (`lab/lab.js`) |
| `pick_place.py` | Pick what the laptop camera sees and place it (`make pick-place`, `pick-place-trials`). A skill, kept here until the skills split further |
| `by_hand.py` | Small corrections by the person at the arm, before it grips or lets go: asked for, kept small, recorded for the skill to learn from |
| `serial_relay.py` | The arm's USB port served as TCP, for `make robot` in the container (`make serial-relay`) |
| `fake_arm.py` | This arm's bus, simulated: rehearse anything without it (`make fake-arm`) |
| `firmware/esp32/` | The 3VN Arm 1's ESP32 firmware (PlatformIO); [docs/firmware.md](../docs/firmware.md) |
| `test_*.py` | The suites `make arm-test` runs |

What these tools measure is recorded in `datasets/calibration/`, and each
pick and place run in `datasets/trials/`; both are this component's too (the
chess skill's `chess-*.yaml` beside them are its own).

## Interface

What other components may import ([`components.yaml`](../components.yaml)):

- `so101_bus`, `servo_ids`, `keep_clear`, `pick_place`, `by_hand`, `fake_arm`;
- in tests only: `test_pick_place` (the simulated servo bus),
  `test_gain_test` (a clock and a link over `fake_arm`) and
  `test_keep_clear` (whether the meshes are there).

Everything else here may change without notice. The arm uses the lab
(`build_lab`'s URDF reader), vision (`camera_host`, for `pick_place`) and
the ROS stack (`threevn_control`'s kinematics).
