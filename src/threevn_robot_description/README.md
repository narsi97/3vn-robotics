# threevn_robot_description — the robot description

The robots' profiles (`config/*.yaml`: one YAML holds every physical
number), the URDF/Xacro that reads them, and the meshes. With `cad/` (the
printed parts, generated from the same YAML) and the description's own
scripts in `scripts/` (`check_description.sh`, `profile_entry.py`,
`fetch_so101.sh`), a component of its own
([ADR-0007](../../docs/decisions/0007-components.md)).

## Test it alone

```bash
make description-test
```

In the dev container: this package's tests, every profile through the
C++ URDF parser (`scripts/check_description.sh`), and the CAD checks
(`make cad-test`).

## Interface

- **The profiles**, `config/*.yaml` ([ADR-0005](../../docs/decisions/0005-yaml-single-source.md)).
  Every component reads them. Joint limits and zeros move the real arm:
  the maintainer reviews every change to them.
- **`threevn_robot_description.describe`**: a profile read and expanded,
  for launch files and tests.
- **`scripts/profile_entry.py`**: which xacro a profile belongs to.
- **`vendor/so101/`**: upstream's SO-101 description, fetched by
  `scripts/fetch_so101.sh` (`make so101-fetch`), never committed.
