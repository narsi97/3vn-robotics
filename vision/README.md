# vision/

Cameras, on the host: open one, find a checkerboard, calibrate a lens and
send frames to the container; where the wrist camera sits on the arm; and
where a fixed camera stands, measured with the arm as the ruler.
[docs/perception.md](../docs/perception.md) says why the camera is opened
on the host rather than in the container. A component of its own
([ADR-0007](../docs/decisions/0007-components.md)).

## Test it alone

```bash
make vision-test        # the same suites as make camera-host-test
```

On the host, in `.venv-host` (OpenCV, NumPy and PyYAML; the target
installs them). No suite opens a camera.

## What is here

| File | What |
|---|---|
| `camera_host.py` | Open, list, capture, calibrate, send (`make camera-list`, `camera-calibrate`, `camera-send` and the rest) |
| `wrist_camera.py` | The wrist camera: its lens, where it sits on the arm, and what it sees (`make wrist-cam-*`) |
| `camera_mount.py` | A fixed camera's place, with the arm as the ruler (`make camera-mount`; runs in the container) |
| `test_*.py` | The suites `make vision-test` runs |

## Interface

What other components may import ([`components.yaml`](../components.yaml)):
`camera_host` and `wrist_camera`. `camera_mount.py` is run, not imported.

Vision uses the arm (`so101_bus`, `keep_clear`), the lab (`build_lab`'s
URDF reader) and the ROS stack (`threevn_perception`'s camera model, and
`PINCH` from `scripts/verify_so101_grasp.py`).
