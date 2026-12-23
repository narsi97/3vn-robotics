# Wiring and assembly in the simulator: research and plan

A working note (2026-11-30), not a lesson. **Phase 1 is built**: the data
file (`course/assembly/so101_follower.yaml`), the checker and pages
(`course/builder/build_assembly.py`) and its tests; the rules are in
`docs/course-site.md`. Phases 2 to 5 are not. The guide is linked from the
course map; whether it also becomes a side track is still open. This note
lives in `course/` because the site builder reads only `*.yaml` from here.

**Goal.** Show the arm's wiring in the simulator, and teach assembly step
by step. Make the structure reusable, so another course with another robot
is a new data file and not new code.

## 1. What the research found

### Already in the repo

| Have | Where it comes from |
|---|---|
| A separate mesh for each printed part and each servo, placed per link (13 mesh files, some used more than once) | upstream URDF in `vendor/so101/` |
| Print-ready STL per part, 15 files (covers follower and leader) | `vendor/so101/print/Individual/` |
| Servo ids 1 to 6, base to jaw; zero and direction marked `assumed` | `so101_follower.yaml` |
| The bus: packets, a fake bus, the lab's servo bus view | `feetech*`, `lab.js` |
| A side track kind, for lessons off the numbered path | `STAGE_KINDS` in `build_site.py` |
| Progress saved per lesson and task, now to an account too | `lab.js`, `vps/learner` |

**Missing:** any assembly lesson, and any model of screws, horns, cables,
the driver board or the power supply. The stage 5 project already asks
learners to find what the project has for setting servo ids before
assembly. Today it has nothing: `feetech.py` cannot write, on purpose.

### Upstream sources

- [LeRobot's SO-101 page](https://huggingface.co/docs/lerobot/so101) is the
  reference build. Order: set motor ids, clean parts, then joints 1 to 5
  and the gripper. Each step names its screws (M2x6 and M3x6, with counts)
  and has a short video.
- Ids are written to each servo's EEPROM with `lerobot-setup-motors`, **one
  motor connected at a time**. The page puts this before assembly.
- Wiring: USB and power into the controller board, then a daisy chain from
  motor to motor, starting at id 1. For USB, both board jumpers go to **B**.
- Calibration: `lerobot-calibrate`. Hold the arm mid-range, then sweep
  every joint through its full range.
- The follower uses six 1/345 servos. The leader mixes 1/345, 1/191 and
  1/147, so **parts that look identical are not interchangeable**. This is
  the easiest build mistake to make.
- [The SO-ARM100 repository](https://github.com/TheRobotStudio/SO-ARM100)
  is Apache-2.0. Neither the LeRobot page nor the
  [Waveshare adapter wiki](https://www.waveshare.com/wiki/Bus_Servo_Adapter_(A))
  states a licence for its videos or pictures.

### Not stated anywhere we read

Cable lengths and gauge, the 3-pin pinout, and any electrical safety
warning. Whether the upstream `SO101 Assembly.step` contains servos or
fasteners is unchecked.

### A safety conflict to settle first

| Source | Says |
|---|---|
| SO-ARM100 README | 7.4 V STS3215 followers run from a **5 V** supply; the 12 V variant needs 12 V, 5 A or more |
| Waveshare adapter wiki | input **9 to 12.6 V**, which should match the servo voltage |
| Our profile | 7.4 V servos on 5 V; torque and speed are derated for it |

That the course's board is the one on that wiki page is an inference: no
page we read says so. **No power instruction gets published until this is
settled** from the schematic or datasheet of the board actually bought. A
wrong supply can destroy six servos.

## 2. Design

### One data file per robot, everything else generated

`course/assembly/<robot>.yaml`, validated by `make course-check`:

```yaml
parts:        # id, name, kind (printed | servo | fastener | electronic | cable | tool)
              # qty, mesh (optional), buy or print, notes (such as gear ratio)
ports:        # per electronic part: name, kind (power | data | bus), volts
connections:  # from part.port to part.port, with the cable part used
steps:        # id, title, do, check, parts used (with qty), tools,
              # connections made, motion (per part: from-offset), photo (optional),
              # warnings, source (upstream URL), verified (documented | built)
```

Meshes are optional. A course with no 3D model still gets the parts list,
the wiring diagram and the steps.

### What the checker enforces

- Every part is used, and quantities across the steps equal the parts list.
- No step uses a part or a port that does not exist, or fills a port twice.
- A connection's voltages agree, **so a 5 V and 9 V mismatch fails the build**.
- A bus is one unbroken chain from the controller, with no id used twice,
  and the ids match the robot profile.
- A motor's id is set before the step that fits it.
- A step marked `built` has a photo or a dated build note.

Wiring topology is data, so the archived 3VN arm (ESP32 and parallel PWM
servos, not a daisy chain) is the test that the schema is not SO-101 shaped.

### What the learner sees

1. **Parts and tools:** a checklist generated from the data.
2. **Wiring diagram:** an SVG drawn at build time from `connections`. It
   works without JavaScript and under the site's CSP. Choosing a wire
   highlights both ends.
3. **Assembly mode in the lab:** previous and next, with the new parts moving
   into place, earlier parts dimmed, and the step's text and screw list
   beside the view (the side column we just built).
4. **Wiring view in the lab:** cables drawn over the arm. "Unplug here"
   shows which servos drop off the bus, in the servo bus view too.
5. **Build progress:** each step is a tick, saved like lab tasks.

### What stays honest

- The lab shows **connections, not electricity.** It simulates no voltage,
  current or heat, and the page says so.
- Cable routing is illustrative.
- A step reads **"from the upstream guide, not yet built here"** until
  someone on this project has done it.

### Geometry and media

- **Printed parts and servos:** use the upstream meshes we already fetch.
  Their assembled positions come from the URDF; each step only adds the
  offset a part moves in from. Check first whether horns are fused into the
  servo mesh. If they are, the horn step cannot animate separately.
- **Board, supply and cables:** draw our own simple shapes with labelled ports.
- **Screws:** version 1 lists size and count and highlights the joint.
  Drawing every screw needs hole positions nobody has written down; a
  click-to-record tool can add them later.
- **Video and pictures:** link to upstream and do not copy, since no licence
  is stated for them. Use our own photos from the first build.

## 3. Phases

| Phase | Delivers | Done when |
|---|---|---|
| 0. Facts | Power question settled; parts actually ordered recorded; horn mesh and STEP contents checked | Every value in the data file has a source |
| 1. Data and pages | Schema, checker, SO-101 data, parts list, wiring SVG, step pages. No 3D | `course-check` rejects each broken fixture; pages read well on a phone |
| 2. Wiring in 3D | Cables and board in the lab, unplug-a-link | The servos that drop match the chain in the data, tested |
| 3. Assembly player | Step-by-step 3D with offsets | Every step plays and the last matches the assembled arm |
| 4. Reuse proof | A 3VN Arm data file, diagram only | It passes the checker with no schema or code change; if not, fix the schema |
| 5. Real build | Follow it on the bench, fix steps, add photos, mark `built`, record calibration (this also unblocks `find-zero`) | A second person can build from the pages alone |

Phase 1 is useful on its own. Phase 4 is small, and comes before the real
build so the schema is fixed while it is still cheap. Phase 5 needs the arm.

### Where it sits in the course

**Recommended: a side track, "Build the arm"**, with about eight lessons:
parts and printing; tools and safety; motor ids; base and shoulder; elbow
and forearm; wrist and gripper; wiring and power-on; calibration. Stages 1
to 4 need no hardware, so a track keeps the numbered path as it is, and
other courses can attach their own build track the same way.

### Motor id tool

For version 1, teach `lerobot-setup-motors` and check the result with this
project's read-only bus code. A write path of our own is a separate,
safety-relevant decision.

## 4. Open questions

1. Which servos, driver board and power supply were actually ordered
   (voltage and current as printed on each)? This settles the conflict above.
2. Follower only, or the leader too? The leader adds the mixed gear ratios
   and its own parts.
3. Side track (recommended), or lessons inside stage 5?
