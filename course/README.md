# course/

The course and its site: the lessons, the docs they teach from
(`docs/`, also this component's) and the builder that renders both into
the static site at 3vnsystems.com/robotics/. A component of its own
([ADR-0007](../docs/decisions/0007-components.md)).

## Test it alone

```bash
make course-check   # the course validated without rendering, and the builder's suites
make site           # everything rendered, lab included, into site/
make terms-check    # every glossary term has a keep-or-translate decision
```

`course-check` and `site` run in a `python:3.12-alpine` container;
nothing on the host but Docker. [docs/course-site.md](../docs/course-site.md)
is how the site is built and what it checks.

## What is here

| Path | What |
|---|---|
| `NN-*.yaml` | The stages, one file each, and their lessons |
| `course.yaml` | The course the site offers, and the robot it is taught on |
| `tags.yaml`, `flow.yaml`, `traces.yaml` | The topic tags, the build-up page, and the code behind each lab action |
| `assembly/` | The arm's parts list and wiring diagram |
| `builder/` | `build_site.py`, the `show:` kinds and their suites; the look: the vendored design tokens, `shell.css` (header, footer, chips) and `mark.svg` |
| `recordings/` | Notes for the recorded videos, and `terms.yaml`: which words stay in English when dubbed |
| `video-script/`, `archive/`, `media/` | The scripts read on camera, the retired track, the pictures |
| `*-plan.md` | Plans for what the course does next |

## Interface

Nothing here is imported by another component: what it gives is the built
site, and the look. The chess app, the fleet view and the robot dashboard
keep copies of `builder/vendor/3vn-design/tokens.css` and
`builder/shell.css`, and carry `builder/mark.svg` in their pages; after a
change to one, `make boundary-check` says what to copy (`copies` in
[`components.yaml`](../components.yaml)). It uses the lab (`build_lab`, `build_flow`), and reads `src/` (the
code the lessons quote and trace) and `datasets/trials/` (the moves the
company pages count).
