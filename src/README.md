# src/ — the ROS stack

ROS 2 Jazzy packages, built with colcon in the dev container
(`make build`). With `scripts/`, the checks that run in that container,
and `datasets/same_move/`, one component
([ADR-0007](../docs/decisions/0007-components.md)).
`threevn_robot_description` sits here too but is a component of its own
([its README](threevn_robot_description/README.md)).

| Package | What |
|---|---|
| `threevn_bringup` | Launch and controller configuration, whatever runs the robot. Never depends on Gazebo |
| `threevn_sim` | Gazebo; the only package allowed to depend on it |
| `threevn_control` | The robot abstraction and its scenarios, the teleop, the kinematics, the same-move recorder |
| `threevn_hardware` | The ros2_control hardware interfaces and the wire protocol they speak (the SO-101's Feetech bus, the ESP32) |
| `threevn_perception` | Finding things in camera images: pure functions over arrays, then the ROS nodes around them |
| `threevn_dashboard` | The live dashboard and health endpoints |
| `threevn_data`, `threevn_ml`, `threevn_mlops` | Datasets with their provenance, learning, and getting a model onto a robot and off again |
| `threevn_navigation` | Which way the mobile base is pointing |

`../scripts/verify_*.py` are the checks `make grasp`, `make camera`,
`make perception-verify` and others run in the container.

## Test it alone

```bash
make test       # lint and unit tests, no simulator (CI runs the same in the CI image)
make test-ros   # a real ROS graph and controllers, no physics
make test-sim   # Gazebo
```

`threevn_hardware`'s tests compile the ESP32 firmware's safety logic from
`arm/firmware/`, which the dev container mounts read-only.

## Interface

ROS topics, services and actions, and the ros2_control hardware seam
([ADR-0003](../docs/decisions/0003-hardware-seam.md)). To the host tools
([`components.yaml`](../components.yaml)): `threevn_perception`'s
`camera_model`, `frames`, `mount` and `detector`; `threevn_control`'s
`kinematics` and the teleop's `JOG_STEPS`; and `PINCH` from
`scripts/verify_so101_grasp.py`.
