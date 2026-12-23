# A fully interactive course: plan

A working note (2026-12-01), not a lesson. Nothing in it is built yet,
apart from the one removal in section 1. It lives in `course/` because
the site builder reads only `*.yaml` from here.

## 1. Done: the simulation block is off the course index

The home page's course card already has the simulation and the six
stages, and every stage and lesson page has its own. The course index
repeated it, so it is gone from there, along with the lab script it
loaded. Everything else is as it was.

## 2. What the course looks like today

Counted from `course/*.yaml` on 2026-12-01:

- **All 46 lessons show the arm.** Most of the lab tasks are not about
  moving it: 43 of 46 are about inspector views, record and replay, or
  reaching a pose.
- **17 lessons' steps are Docker, Git, CI or release commands**, such as
  "Docker, and nothing else", "Images that ship", "CI runs what you run"
  and "Roll back with a pull". The arm there is decoration, and the lab
  task is "swing the shoulder", which has nothing to do with the lesson.
- **Most others teach code or data**: a servo protocol, two parsers, a
  profile as the one source of truth, a test budget, a solver. The idea
  is a flow or a structure, and the arm only sits beside it.
- Only the lessons about motion, contact and the physical arm need the
  robot in view: a handful.

So the robot is the right picture for some lessons and the wrong one
for many. Each lesson should choose its picture.

## 3. Each lesson picks its picture

A lesson names what to show, from a short list of kinds. Each is a data
file or block checked by `course-check`, like the assembly guide, so
adding a lesson needs no new code and another course can reuse the kinds.

| Kind | Shows | Lessons it suits |
|---|---|---|
| `robot` | the simulation, as now | motion, limits, contact, grasp, leader |
| `flow` | one action built up from the model, then rewound to the motor (section 4) | the seam, protocol, hardware interface, ML |
| `graph` | nodes, topics, the tf tree; click to see a message | topics and actions, frames, launch |
| `pipeline` | build, test and release stages as a stepper | CI, images, releases, rollbacks |
| `layers` | what a Docker image or a test layer holds | containers, test layers |
| `edit` | edit a YAML value and see which check fails, live | limits, profile, one source of truth |
| `timeline` | clocks and events on one time axis | two clocks, alive-is-not-ready |
| `terminal` | recorded real output of a command, labelled as recorded | any lesson with `run:` steps |
| `predict` | answer first, then reveal and explain | check-yourself questions, lesson by lesson |

The simulation stays on stage pages and in the lessons that need it.
Where a lesson picks no kind, it shows none and reads as a normal page.

**One rule across all of them:** every widget says what is real. A
recorded output says when and from what. A modelled value says it is
modelled. That is already how the Code panel and the build guide work.

## 4. From the model to the motor: build it up, then rewind

The reference is a 44-second video by embodied.dev (18 October 2026) about
Physical Intelligence's pi0. I looked at a frame every two seconds, and
you sent its narration.

### What the video does

- **One scene throughout.** A humanoid in a room throws a dart at a
  board. The instruction is "throw the dart at the bullseye". The robot
  never leaves: each idea is drawn on top of the scene, and the room fades
  to wireframe while the abstractions are on screen.
- **One sentence per step, "If you..., you get...".** The new term in each
  caption is the only coloured word, in violet. The rest is white on a
  dark scene.
- **Each term gets its own small picture, with a monospace label:**

| Narration | What is drawn |
|---|---|
| target angle, one action | dots on the joints; the arm's target pose as a violet ghost |
| action chunk | a panel of joint targets over time as a curve, and the arm swept through ghost poses along a dotted path |
| runs the first part, reads its joints again | a cursor at the start of the curve; the robot solid again |
| state | a bar chart, one signed bar per joint |
| linear projection, state token | lines fanning from the bars into one horizontal strip of grey cells |
| second, smaller set of weights, action expert | a tall wireframe column beside a larger one, the token feeding in |
| reads the token | the camera picture and the instruction as word chips feeding in |
| a slot per future action, filled with noise, action tokens | a strip of slots, then the same strip as violet noise |
| tokens read each other, the image, the instruction, the state token | lines from each into the strip |
| refinement step, repeats | the curve panel again, noisy, with a row of ten dots filling one per step as the curve smooths |
| next action chunk | the smooth curve; the arm's ghost poses settle onto a clean path |
| rewind, one target angle | a rewind mark; back to the first scene and the first sentence, so it loops |

It stops at the target angle. Nothing below that is shown.

### Ours: the same idea, our arm, all the way down

Not a copy of the video. Its scene, robot and drawings are theirs; we use
it as a reference for structure and pacing, in our own style.

- **Our scene:** the SO-101 at the sorting task already in the lab, with
  the instruction "put the red blocks left and the blue ones right". It
  stays on screen the whole time, as in the video.
- **Our steps:** the eleven sentences, each one press of *Next*, with the
  new term in the topic's colour.
- **Our pictures, from our own data wherever it exists:**
  - the **state** bars are the arm's six joints, live from the model;
  - the **chunk** curve is the scripted plan's joint targets over time;
  - the **refinement** is noise moving step by step along a straight line
    to that plan, the simplest flow-matching path. It is labelled as the
    path a perfectly trained model's steps would take, with no model
    running. pi0's exact path, number of steps and chunk length get
    checked against the paper first; the video shows ten dots, and that
    is not a source.
- **Then further than the video:** after *Rewind* reaches one target angle,
  *Next* carries it down the stack: controller, hardware interface, the
  packet bytes, the servo. That half reuses the code trace and debugger.

**What is honest:** each step carries a tag, *real*, *modelled* or
*illustration*:

| Step | Tag |
|---|---|
| target angle, action | real (the lab's own targets) |
| action chunk | modelled (the scripted plan, labelled scripted) |
| state | real |
| state token, action expert, action tokens, refinement | illustration: the trained policy is a planned lesson |
| controller down to the bus | real code, from the trace |
| servo | explained; untested on a real servo |

## 5. Looks: colour means topic

Decided: **colour follows the topic**. The stage is the sequence, shown by
its number and place in the course, not by colour.

The course's 11 topics fall into four families:

| Family | Topics | Accent | Feel |
|---|---|---|---|
| Physical | hardware, motion, simulation | amber | drawing-board grid |
| Software and build | ROS 2, architecture, testing, DevOps | blue | plain, code-first |
| AI | AI and MLOps | violet | dark, layered, data-first, like the video |
| Operations and safety | RobOps, security, safety | green, with red for warnings | status-first |

A lesson's first tag picks its family, and `course-check` refuses a first
tag with no family. A theme is a few CSS variables per family, checked
for contrast in light and dark. Violet is already the site's highlight
colour, so it moves to AI and the default highlight changes.

## 6. Phases

| Phase | Delivers | Done when |
|---|---|---|
| 1. Kinds, tooling first | the `show:` field, its registry and checks; `pipeline`, `terminal` (recorded) and `layers` on the 17 Docker, Git and CI lessons, which lose the robot | course-check rejects a bad one; the 17 lessons use them |
| 2. Topic colours | the four families, light and dark | contrast checked on every page |
| 3. Build-up and rewind | section 4, ending in the code trace | each step is tagged real, modelled or illustration |
| 4. More kinds | `graph`, `edit`, `timeline`, `predict` on the lessons they suit | each kind on at least two lessons |
| 5. Reuse | a second course using the kinds | no new code needed |

## 7. Questions

Answered on 2026-12-01: the 17 tooling lessons go first; colour means topic.

Still open:

1. **Recorded terminals.** Real output recorded from our runs, labelled
   with when and what, is honest but goes stale. A live sandbox would not,
   but needs a server. Recorded is my suggestion, re-recorded by a make
   target when a lesson's commands change.
2. **Stage pages keep the simulation?** I would keep it there.

## 8. Phase 1 in detail

Written 2026-12-01 to hand to implementers. **Built the same day**: 17
lessons carry `show:` (alive-is-not-ready stays on the robot: its steps
drive the arm into the bench). Not yet committed. Phase 1 gives tooling lessons a
picture that fits them, instead of the robot.

### The lesson field

A lesson may carry `show:`. Without it nothing changes. With `kind: robot`
it is the simulation, as today. Any other kind replaces the lesson's inline
simulation; its `lab:` tasks stay where they are, on the Lab page.

```yaml
show:
  kind: pipeline                    # GitHub Actions, drawn from the file
  workflow: .github/workflows/ci.yml
  focus: build-and-test             # optional: the job opened first
  note: Optional sentence above the picture, in the lesson's words.

show:
  kind: layers                      # Docker stages and layers, from the file
  dockerfile: docker/Dockerfile
  target: ci                        # the stage the lesson is about
  change: [src/, docker/entrypoint.sh]   # optional: files the reader can "edit"

show:
  kind: terminal                    # the lesson's own `steps:`, nothing else
```

### What each kind shows, and what it says about itself

Every picture says where it came from and what it is not, in one line under it.

| Kind | Picture | Interaction | Its honest line |
|---|---|---|---|
| `pipeline` | the workflow's name and triggers; jobs as boxes in columns by `needs:`; a matrix shown as its variants (`build + test (amd64, arm64)`); `permissions:` | choose a job to see its steps; **Fail this job** greys out every job that needs it, directly or not, unless its `if:` says `always()` or `failure()` | "Drawn from `<file>` at this commit. How GitHub runs `needs:`, modelled; not a run." |
| `layers` | the stages as a graph (`FROM x AS y`, `COPY --from`); the target's chain as a stack of layers, one per instruction, `RUN` shown by its first line | pick a file from `change` (or any `COPY` source): the first layer that copies it and everything after it, in its stage and every stage built from it, turns "rebuilt"; earlier layers stay "cached" | "Docker's layer cache, simplified: no .dockerignore, build args or cache mounts." |
| `terminal` | a terminal panel: each step's `run` as prompt lines; under it, the step's `expect` dimmed | Next and Back, one step at a time; without JavaScript every step is visible | "The commands are the lesson's. The text under them is what it says you should see, not a recording." |

### Rules `make course-check` enforces

- `kind` is a registered kind; unknown keys are refused, as in the
  assembly guide.
- Files exist, sit under `.github/workflows/`, `docker/` or `src/`, and are
  copied into the site image.
- `pipeline`: the workflow parses, `focus` is a job, every `needs` names a job.
- `layers`: the Dockerfile parses, `target` is a stage, and every `change`
  path is in the repository or copied by the Dockerfile. (Not "exists": the
  site image does not carry `docker/entrypoint.sh`. Not "copied by the
  target": a lesson may offer a file the target never copies, on purpose,
  to show that nothing rebuilds.)
- `terminal`: the lesson has at least two steps with `run`.
- A planned lesson may not carry a kind other than `robot`.

`course/builder/test_show.py` breaks each rule once and expects the refusal.

### Code layout

Each kind is its own module and script, so they can be built in parallel
and a new kind is new files, not edits:

| File | Holds |
|---|---|
| `course/builder/build_show.py` | the registry, `validate_show()` and `render_show()`; kinds are imported by name when a lesson uses one |
| `course/builder/show_pipeline.py`, `course/builder/show/pipeline.js` | the pipeline kind |
| `course/builder/show_layers.py`, `course/builder/show/layers.js` | the layers kind |
| `course/builder/show_terminal.py`, `course/builder/show/terminal.js` | the terminal kind |
| `course/builder/test_show*.py` | their tests, run by `make course-check` |

A kind module exposes `KEYS`, `validate(spec, lesson, root) -> [errors]`,
`render(spec, lesson, root, esc, inline) -> html` and `STYLE`. Parsing uses
the standard library and PyYAML only, because the check runs in a bare
`python:3.12-alpine`. Scripts are files, loaded only on pages that use them
(the CSP is `script-src 'self'`); everything is readable without them.

### The lessons

Candidates, by first tag and by reading them. Each is confirmed by reading
its body and steps: where the arm really is the subject, it keeps the
simulation.

| Kind | Lessons |
|---|---|
| `layers` | docker-and-nothing-else, inside-the-container, images-that-ship, every-input-is-a-dependency |
| `pipeline` | ci-runs-what-you-run, releases-are-evidence, gate-the-motors, audit-the-gate, roll-back-with-a-pull |
| `terminal` | fast-tests-or-no-tests, symptoms-that-lie, test-layers, tests-that-cannot-lie, the-budget, integration-without-physics, alive-is-not-ready, what-happened-when-you-were-away, who-can-reach-it |

### Also in phase 1

- `docker/Dockerfile.site` and its `.dockerignore` copy `.github/workflows/`
  and `docker/Dockerfile`; `course-site.yml` reruns when they change.
- `docs/course-site.md` documents `show:`.
- Outside this repo, for the owner: `3vn-infra`'s `robotics-course.yml`
  resolves "the newest site change" from a path list that misses
  `lab/build_lab.py`, `lab/`, `src/`, and now the files above. A
  commit touching only those would deploy an older build.

### How it is built

Opus wrote this section. Sonnet agents implement it: three in parallel for
the framework with the terminal kind, the pipeline kind and the layers
kind, then one to wire them up and add `show:` to the lessons. Opus
reviews the result, builds the site image and checks the pages in a
browser, on a phone width as well as a wide one.

## 9. Phase 3 in detail: the build-up page

Written 2026-12-01 to hand to an implementer, after reading pi0's paper.
**Built the same day** as `flow.html`, with the topic colours (phase 2) and
a `graph` kind (part of phase 4) on three lessons. Not yet committed.

### Facts that may go on the page, and where they come from

From **section IV** of the pi0 paper
([arXiv 2410.24164](https://arxiv.org/abs/2410.24164), read on 2026-12-01).
Each is shown with that citation; nothing else about pi0 is stated.

| Fact | Value |
|---|---|
| Actions per chunk | H = 50 |
| Refinement | 10 Euler steps of δ = 0.1, from noise (τ = 0) to the chunk (τ = 1) |
| The path | A^τ = τ·A + (1 − τ)·ε, noise ε ~ N(0, I); the network predicts the velocity A − ε |
| Action expert | separate weights, about 300M parameters, beside a 3B vision-language model |
| State | a linear projection into the same space as the language tokens |
| Attention | the action tokens attend to each other in both directions, and to the image, language and state |

Not used, because only a summary of the appendix said so: how many of the 50
actions run before the next chunk, the noise schedule for τ, the timestep
embedding.

### The page

`<course>/flow.html`, "From the model to the motor", linked from the stage 6
page, the Lab page and the course map. The steps live in
`course/flow.yaml`, so another course can write its own, and
`make course-check` validates it.

```yaml
- say: If you give every joint a target angle,
  get: one action            # the coloured term
  tag: real                  # real | modelled | illustration | explained
  picture: targets           # which drawing (below)
  cite: null                 # or a section of a source in `sources:`
```

Layout: the stage 6 sorting scene (the lab, inline) and a build-up panel
beside it on wide screens, under it on phones. *Next* and *Back* move one
step; *Rewind* plays back to one target angle. Without JavaScript the page
is the list of sentences, each with its tag, its picture's description and
its citation.

| # | Sentence (from the narration) | Picture | Data | Tag |
|---|---|---|---|---|
| 1 | every joint a target angle → one action | the six targets beside the arm, joints highlighted | the lab's targets, live | real |
| 2 | predict the next instants at once → an action chunk | a plot of the six joints over 50 steps | the scripted policy's plan, sampled at 50 points | modelled |
| 3 | run the first part, read the joints → the state | six signed bars | the lab's joint angles, live | real |
| 4 | project it into one vector → a state token | a strip of grey cells, lines fanning in from the bars | a fixed, seeded random projection | illustration |
| 5 | a second, smaller set of weights reads it → an action expert | a narrow column beside a wide one, labelled about 300M and 3B | the paper | illustration, cited |
| 6 | a slot per future action, filled with noise → action tokens | 50 slots of seeded noise | seeded noise | illustration |
| 7 | they read each other, the image, the instruction, the state token → a refinement step | lines into the slots from the camera inset, the prompt and the token | none | illustration, cited |
| 8 | repeat until the noise is gone → the next action chunk | the plot moving from noise to the plan in 10 steps, one dot per step | A^τ = τ·A + (1 − τ)·ε with A the scripted plan: the straight line a perfect velocity field would trace | illustration, cited |
| 9 | rewind → one target angle | the chunk shrinks back to its first action's six targets | live | real |
| 10 | the controller interpolates to it | a 50 Hz tick over the move | the controller config | real |
| 11 | the hardware interface turns radians into counts | each joint's angle → count, with zero and direction | the profile (labelled assumed, as it is) | real |
| 12 | the bus carries one packet | the SYNC WRITE bytes, coloured by field | computed live, the same as the Code panel | real |
| 13 | each servo runs its own loop to the count | explained, with the encoder's 4096 counts per turn | the profile | explained, untested on a real servo |

Step 8's caption says exactly that no model runs: the drawing is the path a
perfectly trained model's steps would take toward this plan, and the plan is
the scripted policy's.

### Code

- `lab/build_flow.py`: loads and validates `course/flow.yaml` (each step
  has `say`, `get`, `tag` from the list, `picture` from the list, `cite`
  naming a source and section); renders the page body and the no-JS list.
- `lab/flow.js`: the build-up panel, as a module beside lab.js.
- lab.js exposes a small read-only API on the lab element once ready
  (targets, joint angles, joint names, the profile's servo calibration, a
  packet for a goal, and the sorting policy's next plan sampled at N
  points), and a way to highlight joints. flow.js uses only that.
- `lab/test_flow.py`: each validation rule refused once; the path at
  τ = 0 is the noise and at τ = 1 the plan; ten steps of δ = 0.1.
