# skills/policy/

Open robot models on the real arm: record demonstrations, train ACT or
SmolVLA with LeRobot, and run the trained policy, all from a Mac
(`policy_arm.py`). LeRobot lives in a venv of its own, `.venv-policy`
(Python 3.12, made by `make policy-setup` with uv). A skill: it drives the
arm through the arm's interface ([ADR-0007](../../docs/decisions/0007-components.md)).

## Test it alone

```bash
make policy-test
POLICY_SMOKE=1 make policy-test   # also runs LeRobot itself, for real
```

Without `POLICY_SMOKE` the suite needs no LeRobot run, no arm and no camera.

## What is here

| File | What |
|---|---|
| `policy_arm.py` | `check`, `record`, `watch`, `run`, `train`, `import`, `rezero` (`make policy CMD=...`, `policy-terminal`, `policy-import`, `policy-train`) |
| `test_policy_arm.py` | The suite `make policy-test` runs |

## Interface

Nothing here is imported by another component. It uses the arm
(`so101_bus`, `pick_place`, `keep_clear`) and vision (`camera_host`).
