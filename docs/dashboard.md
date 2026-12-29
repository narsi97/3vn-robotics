# Dashboard and health

```bash
make sim &        # or: make mock &
make dash         # -> http://localhost:8107/
```

Live joint positions, controller and hardware state, readiness with
reasons, and the version block — served by a ROS node that runs **on the
robot**, not on a remote server. A dashboard that needs the internet to
tell you the arm is fine is a dashboard that lies during an outage.

## Endpoints

| Path | Purpose |
|---|---|
| `/` | The dashboard page |
| `/tokens.css`, `/shell.css` | Its look: the 3VN Robotics colours and type, and the site's header and chips |
| `/healthz` | **Liveness** — is this process able to answer? |
| `/readyz` | **Readiness** — is the *robot* usable? 503 when not |
| `/api/state` | Current snapshot |
| `/api/stream` | Server-Sent Events, ~5 Hz |
| `/api/version` | The deployment version block |

The page and its two stylesheets are all it needs, and the robot serves
all three: no font, script or style comes from the internet. The look is
the course site's, light or dark as the system is set. The stylesheets
are copies (`copies` in `components.yaml`), so change the originals in
`course/builder/` and copy them over; `make boundary-check` says when
that is due.

## Liveness and readiness are not the same question

This is the load-bearing distinction, and it is not bureaucracy.

- **`/healthz`** asks whether this process can respond. It answers 200
  even when the arm has been unplugged for an hour.
- **`/readyz`** asks whether the robot is usable: joint state arriving
  *and* the controllers that move it active. It answers **503 with
  reasons** otherwise.

Conflating them breaks in both directions. A container orchestrator
watching a combined check would restart a perfectly healthy dashboard
every time you switched the arm off. A monitor watching only liveness
would stay green through a total robot outage.

`/readyz` is what a deploy gate, an alert or an operator should watch.

### On a robot whose servos report their own load

The SO-101's bus servos measure their load and temperature, and its
description gives each joint an `effort` state (and, on the real arm, a
`temperature` one). Where those exist, `/readyz` has two more
conditions:

- **No joint straining**: effort at 90% or more of the joint's limit,
  sustained for 0.5 s. The limit is read from `/robot_description`. A
  normal move peaks well under half of it; a joint pressed against the
  bench sits at 100%. The gripper named in the description's semantics
  is exempt, because a gripper holding something is meant to push.
- **No servo hot**: 65 °C or more, five degrees short of the STS3215's
  own 70 °C cut-out. Read from `/dynamic_joint_states`.

Stale effort or temperature never counts against the robot: a robot
whose state has stopped is already not ready for that reason. A joint
with no effort reading, like every joint of the 3VN Arm 1, shows no load
and is never judged; the check is missing, not passed.

This matters because the trajectory controller can report `SUCCEEDED`
for an arm that stopped against an obstacle: the SO-101's accepts any
joint within 0.15 rad of its goal, whatever stopped it there. Further
away it reports `ABORTED`, which says that the arm is late, not which
joint is pushing. Lesson *Alive is not the same as ready* shows both, on
the SO-101 in Gazebo.

## Everything ages out

Two bugs were found by killing a running robot and watching the screen,
and both had the same shape: **the dashboard kept reporting the last
thing it knew as though it were current.**

1. After `ros2_control_node` died, all three controllers still showed
   `active`.
2. After that was fixed, the hardware component still showed `active`.

The cause is worth remembering: **`rclpy`'s `service_is_ready()` keeps
returning `True` after the server is gone.** So the poll keeps firing,
the call never completes, and the previous answer survives indefinitely.
Clearing the list when the service "goes away" does not work, because it
never appears to.

So controller and hardware data carry timestamps and age out after
`CONTROLLER_STALE_AFTER_SECONDS` (6 s, three poll cycles). Stale values
are still shown — the last known state is useful — but flagged as stale
and never counted as active.

Readiness had *appeared* correct through the first bug only because joint
state went stale at the same instant. Relying on that would have been
relying on a coincidence.

## Why Server-Sent Events, not a WebSocket

- A dashboard only needs one direction. Commands are ordinary POSTs.
- SSE is plain HTTP, so it crosses the shared Caddy with no `Upgrade`
  handling and no per-route exception.
- It satisfies the estate-wide `connect-src 'self'` CSP when served under
  the same origin.

That last point matters: the CSP blocker flagged back in Phase 1 mostly
**disappears** rather than needing a `Content-Security-Policy-Report-Only`
rollout across every 3VN product. See [deployment.md](deployment.md).

No web framework either. aiohttp, Flask and FastAPI are all absent from
the ROS image, and adding one to serve five endpoints and a static page
buys a dependency, a licence entry and an attack surface for nothing.

## The version block

```json
{
  "robot_id": "...", "software_version": "0.3.0",
  "git_commit": "974bc9d", "firmware_version": "unknown",
  "robot_model": "so101_follower", "config_profile": "so101_follower",
  "hardware_target": "gz", "deployed_at": "unknown"
}
```

Values come from the environment, injected at build or deploy time — not
read from a local git checkout, because a deployed robot has no checkout
and a value that silently falls back to whatever is on disk is worse than
one that honestly says `unknown`.

`robot_model`, `config_profile` and `hardware_target` are different: the
running robot answers for them, in `/robot_description`. The dashboard is
started apart from the robot, so whoever starts it can only guess, and
the guess was wrong: the SO-101 in Gazebo was shown as a `threevn_arm_v1`
on `mock`. The environment (`THREEVN_ROBOT_MODEL`, `THREEVN_PROFILE`,
`THREEVN_TARGET`) speaks for them only until a description arrives, or
where it does not say: a mobile robot's names no profile. `gz` is the
simulator, and the page's header says so.

Unknown fields are shown in amber on the dashboard and logged as a warning
at startup. A robot that cannot say which commit it is running is a robot
nobody can debug, and the time to notice is before an incident.

`firmware_version` stays `unknown`, which is accurate: the SO-101 has
no firmware of this project's (its servos run Feetech's), and the 3VN
Arm 1's ESP32 has never been flashed.

## House-style deviation

Every other 3VN product uses a Go backend. This one is Python, because
ROS 2 has no official Go client library and the node has to subscribe to
ROS topics and call ROS services directly. Recorded here per the
convention that deviations are documented with a reason.
