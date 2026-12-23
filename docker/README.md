# docker/ — build and release

The images everything runs in. With `.github/`, `deploy/`, `monitoring/`,
the `Makefile` and [`components.yaml`](../components.yaml), the build and
release of the whole repository: one component
([ADR-0007](../docs/decisions/0007-components.md)), reviewed by the
maintainer ([`.github/CODEOWNERS`](../.github/CODEOWNERS)).

| Path | What |
|---|---|
| `Dockerfile` | The dev image (`make setup`), the CI target, the robot's runtime image (`make runtime`) and the CAD stage |
| `compose.yml` | The dev container, and what it mounts from the checkout |
| `Dockerfile.site`, `nginx/` | The course site's image; built by CI here, deployed from 3vn-infra |
| `doctor.sh` | `make doctor`: can this machine run the stack |
| `verify_runtime.sh` | `make runtime-verify`: the runtime image is clean, and runs |
| `entrypoint.sh`, `runtime-entrypoint.sh`, `supervisord.conf`, `fastdds-udp-only.xml` | What the images start with |
| `../.github/workflows/` | CI ([docs/cicd.md](../docs/cicd.md)) |
| `../.github/components/` | The boundary check, and which CI jobs a change needs |

## Test it alone

```bash
make boundary-check
```

Every file belongs to one component, no import crosses from one component
into another outside the other's interface, and the files one component
copies from another still match. The workflows are
the rest of this component's tests: a change here runs every component's
CI job.

## Interface

The make targets, the images and the workflows. A component's own CI job
runs when it changes, when a component it uses changes, or when the build
does (`.github/components/changed.py`).
