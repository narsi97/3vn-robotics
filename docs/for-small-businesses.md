# Is an open arm right for your task?

This page is for a small-business owner, or the person who looks after
the technical side, deciding whether a low-cost open robot arm can take
on a real job. The rest of the course is written for software
engineers; this page is not. It gives you **yes**, **not yet** or **no**,
and says how to check the answer on your own task before you rely on it.

The arm is the one the course is taught on: TheRobotStudio's **SO-101**,
an open-source arm with five joints and a jaw, about **US$130–140** in
parts. One has been on a bench here, driven from a laptop, since
2026-12-08. That is not long, and this page says plainly what has been
measured on it and what has not.

> **Not measured yet.** The figures a business most needs, such as how
> often a pick succeeds and how long one takes, come from a measured
> 20-trial pick-and-place run on the real arm, planned for December
> 2026. Until it has run, those figures are left blank on this page and
> marked *planned*. None of them is a guess.

## The short answer

| Your task | Answer |
|---|---|
| Moving light, rigid things from one place on a table to another: parts into bins, samples into racks, sorting by colour or type | **Maybe yes.** Test it on your own parts first (below). |
| A demonstration piece, a teaching aid, a trial before buying something bigger | **Yes.** Learning and demonstration are what the arm is most widely used for. |
| The same, but it has to work unattended for hours, or nearly every time | **Not yet.** Nothing here has run unattended, and the success rate is not measured. |
| Anything heavy, fast, or needing sub-millimetre placement | **No.** See [what the arm can and cannot do](#what-the-arm-can-and-cannot-do). |
| Anything where a failure could hurt someone, or that works next to people who are not watching it | **No**, not without guarding and a proper risk assessment. See [safety](#safety-and-responsibility). |
| Food, medicine or anything regulated | **No.** The arm, the course and its code are not certified for any of it. |

## What the arm can and cannot do

The SO-101 is a hobby-grade arm made of 3D-printed plastic and six
small hobby servos (Feetech STS3215). It is good for learning and for
light, forgiving work. It is not an industrial arm, and nothing on this
page should be read as saying it is.

| | What is known | Where it comes from |
|---|---|---|
| **Strength** | Each servo stalls at about 1.9 N·m (19.5 kg·cm). The useful load at the jaw is much less, because the shoulder holds up the whole arm as well. | Servo datasheet (`so101_follower.yaml`) |
| **Payload** | *Blank: planned.* The heaviest object the jaw lifts reliably, measured on the real arm. Until then, think of small parts: a nut, a bolt, a small tool. | Planned measurement |
| **Reach** | *Blank: planned.* The real working area on a table, measured with the clamp fitted. The simulator gives a first idea (`make workspace`). | Planned measurement |
| **How far the base turns** | About ±85° either side of straight ahead, with the table clamp the course uses. The clamp is the stop. | Measured 2026-12-10, `datasets/calibration/` |
| **Speed** | The course's own code moves at most 0.5 rad/s (about 30° a second), and half that on the way down to a grasp. That is a choice, made for a first arm, not the servos' limit. | `scripts/pick_place.py` |
| **Precision** | The servos read their position in 4,096 steps a turn: about 0.46 mm at 30 cm from the base. Real placement is worse than that, by the play in the gears and the flex of printed plastic, which has not been measured yet. | Calculated; play unmeasured |
| **Repeatability** | *Blank: planned.* Where the jaw ends up when sent to the same place many times. | Planned measurement |

What that means in practice:

- **Suits:** light pick-and-place, sorting, kitting (putting the parts
  for one job into one tray), moving small samples between holders,
  demonstrations and teaching. Things that tolerate a few millimetres of
  error and an occasional miss that a person can put right.
- **Does not suit:** anything much heavier than a small hand tool (the
  limit in grams is a planned measurement), anything that must be fast, anything that has to land within a millimetre, work
  that must not fail (safety-critical, medical, anything where a dropped
  part causes damage), and any task in reach of people who are not
  expecting it to move.

## What it really costs

The arm is cheap. Getting it working is not free, and the biggest cost
is time.

| Item | Cost | Notes |
|---|---|---|
| The arm's parts | about US$130–140 (about C$185–200) | Six servos, a servo board and printed parts, plus screws and filament. The designers' own parts list is US$121.94. From `course/course.yaml`. |
| Printing | *Blank: planned* | If you own a 3D printer, the filament is in the figure above. If you use a print service, get a quote for the SO-101's parts and the table clamp. |
| A laptop | Usually one you already have | Everything in the course runs on an ordinary laptop with no graphics card. A Mac was used here. |
| A camera | Often nothing | The laptop's own camera or a phone works. A USB webcam is optional (US$8–15 for a basic one, from [the 3VN Arm's parts list](bom-hardware.md)). |
| Training a learned model (optional) | *Blank: planned* | Only if you go beyond the scripted pick-and-place. The course plans to train one model (ACT) on the laptop; another (SmolVLA) needs a rented graphics card: LeRobot quotes about 4 hours on one A100. |
| Time to build, wire and calibrate | *Blank: planned* | Measured on the course's own build. |
| Upkeep | *Blank: planned* | Hours a month spent re-calibrating, re-tightening and replacing worn parts, once a real arm has run long enough to say. |

A rough allowance of **US$130–200** in money covers the arm, a webcam,
spare parts and shipping in most cases. That is an allowance, not a
quote. The time is the larger cost, and the course's measured numbers
will replace the blanks above.

### What the first week on a real arm taught

These all happened on the course's own arm between 2026-12-08 and
2026-12-10. None was a fault in the arm's design; all of them are the
kind of thing your technical person will meet.

- **Settings left over from a previous setup stopped it moving.** The
  servos keep their own limits on how far they may turn. An earlier
  calibration had stored limits narrower than the arm's real range, so
  the first fold stopped short. They were widened with a script that
  keeps the old values so they can be put back.
- **The clamp that holds it to the table is also a stop.** The printed
  table clamp blocks the base at about ±85°. Studying the clamp's design
  file suggested it would not; turning the real arm showed it did. It
  was found by measuring, not by looking.
- **Zero set by eye was 8–15° out.** The base's "straight ahead" was
  first set by eye, and two readings by eye disagreed by 8°. The stops
  measured against the clamp put it about 15° away from the first. An
  arm that thinks it points 15° to one side picks from the wrong place.
- **The power supply dips.** The servos run from a 5 V supply. During
  the range tests, single readings dropped well below 5 V on most
  sweeps. The cause is not known yet. The course's code stops and
  holds the arm if it sees two low readings in a row.

The lesson for a business: **budget for setup and calibration, and
measure on your own arm.** Numbers from someone else's arm, including
the course's, are a starting point.

## Success rate and cycle time, for your job

Two numbers decide whether the arm earns its place:

- **Success rate**: out of every attempt, how many end with the right
  item in the right place, undamaged. An attempt that drops the part,
  picks two, misses, or puts it in the wrong bin is a failure.
- **Cycle time**: how long one attempt takes, from the arm starting to
  the arm ready for the next. With the success rate it gives **good
  items per hour**: 3,600 ÷ cycle time in seconds × success rate.

Then ask what a failure costs you. A missed nut that a person picks up
later is cheap. A dropped sample, a broken part or a stopped line is
not.

### The course's own numbers

| Measure | Value | Provenance |
|---|---|---|
| Pick-and-place success rate, one object, 20 trials | — | *planned*: from the real 20-trial run |
| Cycle time per pick, median and slowest | — | *planned*: from the same run |
| Placement error, in mm | — | *planned*: from the same run |
| What failed, and how often (missed grasp, dropped, wrong place, stopped itself) | — | *planned*: from the same run |
| Sorting several kinds of object into bowls (Season 1 capstone) | — | *planned*: stages 7 and 8 are not built yet |

The one published sorting figure nearby is not ours: the SmolVLA paper
reports 70% on a sorting task with the SO-100, the SO-101's
predecessor, against 25% for ACT. It is a reason to measure, not a
promise.

### How to measure it on your own task

1. **Use your real parts, bins and table.** Not a cube from the course.
   Lighting, shiny metal and parts lying on top of each other all
   change the result.
2. **Write down what counts as a success** before you start, so a
   borderline result is not argued afterwards.
3. **Run enough attempts.** Twenty is a minimum, and it does not say
   much. Out of 20, the uncertainty is wide:

   | Result | The true rate is likely between |
   |---|---|
   | 20 out of 20 | about 84% and 100% |
   | 18 out of 20 | about 70% and 97% |
   | 14 out of 20 | about 48% and 86% |

   These are worked examples of the arithmetic (95% Wilson intervals),
   not measurements. If you need to know the rate is above 95%, plan on
   well over 100 attempts.
4. **Time every attempt** with a clock, not by estimate, and keep the
   slowest as well as the typical one.
5. **Note every failure and its cause.** Most of what makes an arm
   usable is fixing the two or three causes that account for most
   failures.
6. **Repeat after anything changes**: the arm moved, the lighting
   changed, a new batch of parts.

The course works the same way: every number in it carries its
`provenance`, so you can see whether it was measured, taken from a
datasheet or assumed.

## Safety and responsibility

The SO-101 is light and its servos are small, but it can pinch a
finger, knock things off a table and swing faster than you expect. The
course's own [safety page](safety.md) says it plainly: **software limits
are not a safety system.**

**What the course's layered limits do.** On the course's arm, each
command is checked several times before it reaches a servo: the servos'
own stored limits, the measured range with a margin, a speed cap, and
checks that stop the arm if a joint falls behind, a servo reports a
fault, or the supply sags. On any of these the arm holds where it is.
They catch mistakes in programs and settings.

**What they do not protect against.**

- **A person in the way.** Nothing on the arm senses a hand, a sleeve
  or a face. It does not know anyone is there.
- **A wrong calibration.** If the arm's idea of "straight ahead" is
  wrong (see the zero that was 15° out, above), every limit is applied
  in the wrong place.
- **The laptop crashing.** The servos hold their last position, under
  power, until someone cuts it.
- **Power problems, a stripped gear, a cracked printed part.** No
  software check stops these.
- **No emergency stop.** The arm's parts list has none. Until one is
  fitted, the power switch within reach is the stop.

**When an open arm needs guarding, or should not be used.**

- If anyone other than the person operating it can reach it, put a
  barrier between them and the arm, or keep it in a space only that
  person uses while it runs.
- Fit a switch that cuts servo power, within reach, before using it for
  real work.
- Do not leave it running unattended until you have measured how it
  fails on your task.
- Do not use it where a failure could injure someone, damage something
  valuable, or breach a regulation. Industrial robots are assessed
  against safety standards (such as ISO 10218). This arm, this course
  and its code have not been, and are not offered as meeting any.

Whether a robot is safe in your workplace is your decision and your
responsibility. If in doubt, ask someone qualified in workplace safety
where you are.

## Licensing for commercial use

What follows is what the licences say as recorded in
[`THIRD_PARTY.md`](../THIRD_PARTY.md), checked 2026-12-10. It is a
summary, not legal advice: **check with your own advisor before relying
on it** for a commercial product or service.

| Part | Licence | Commercial use |
|---|---|---|
| This course's code | Apache-2.0 | Allowed, with the licence's notice and attribution terms |
| The SO-101's design (TheRobotStudio) | Apache-2.0 | Allowed, same terms |
| The table clamp (MakerWorld) | Not recorded here | Check its page before building it into a product |
| LeRobot (datasets, training) | Apache-2.0 | Allowed |
| ACT, trained on your own demonstrations | Apache-2.0 code; the trained model is from your data | Allowed, as far as the code goes |
| SmolVLA (`lerobot/smolvla_base`) | Apache-2.0 | Allowed |
| YOLOX object detector (planned for stage 7) | Apache-2.0 | Allowed. Chosen for that reason |
| Ultralytics YOLO (not used) | AGPL-3.0, or a paid licence | AGPL can oblige you to publish your own source code under the same licence; the alternative is their paid licence |
| pi0 / pi0.5, GR00T models (not used) | Gemma terms; NVIDIA licences | Read the terms first; some are non-commercial |

Two more things to check: **datasets** you download each have their own
licence, and a model trained on one may be bound by it; and **other arm
designs** are often non-commercial (EEZYbotARM and the AR4 were both
rejected for this course for that reason).

## The path through the course

The course is long because it is written to make software engineers
into robot software engineers. A business trial needs less of it.

**The owner** can read this page, [the SO-101](so101.md) and
[safety](safety.md), and skip the rest.

**The technical person** has two routes.

*Shortest: a trial of one pick-and-place task.* This runs on a Mac with
no simulator and no Docker, using the course's own script.

1. Build the arm and fit the table clamp (stage 5, *the table clamp*).
2. Set each joint's zero and measure the arm's real range (stage 5,
   *joint calibration* and *the table clamp*'s range test).
3. Read stage 5's *layered joint limits* and *designed failure
   behaviour*, so you know what stops the arm and what does not.
4. Teach and run a pick with the camera: `make pick-place-terminal`.
5. Measure success and cycle time on your own parts, as above.

*Fuller: a setup you can maintain and change.*

| Stage | Needed for a business setup? |
|---|---|
| 1. Development environment | Yes: everything else runs in it |
| 2. Robot description | Partly: *links and joints*, *upstream URDF and the profile overlay*, *joint limits from the datasheet* |
| 3. Simulation and control | Yes: try changes in the simulator before the real arm |
| 4. Testing, CI and delivery | Skip at first. Needed once more than one arm, or more than one person, changes the code |
| 5. Hardware integration | Yes: the hardware, calibration and safety lessons. Rollback, metrics and network access when the arm runs for real |
| 6. Kinematics, perception and learning | Yes for reaching, the grasp and the camera. The learning lessons only if a scripted pick is not enough |
| 7–8. Sorting table and any-table setup | Not written yet. They are the closest to a real kitting job: see the [stages 7 and 8 plan](../course/season-1-stages-7-8-plan.md) |

## How 3VN can help

3VNSYSTEMS wrote this course and its code, and runs the arm it is
taught on. What exists today:

- **The course and its code, free and open.** The course is at
  [3vnsystems.com/robotics](https://3vnsystems.com/robotics/), every
  lesson with the SO-101 simulated beside it in the browser. The code is
  on [GitHub](https://github.com/narsi97/3vn-robotics) under Apache-2.0,
  so your technical person can use it and change it for your task.
- **Measured numbers, as they come in.** The blanks on this page are
  filled in from the course's own arm as each run is done, with the date
  and how it was measured. Nothing is filled in before it is measured.
- **Questions about the course or the code.** Open an issue on
  [GitHub](https://github.com/narsi97/3vn-robotics/issues). Anyone can
  read the answer, so do not put anything private in it.
- **Talking about your own task.** 3VNSYSTEMS builds software for small
    businesses. To ask whether an open arm suits your job, use *Need
    software for your business?* on [3vnsystems.com](https://3vnsystems.com/),
    choose *Something else*, or email info@smallfarm.app, the contact
    address the homepage gives. It helps to say:
    - what the arm would pick up: size, weight, material, and how many
      kinds;
    - where it would put them, and how exactly;
    - how many an hour or a day you need;
    - what a failure costs you: a part on the floor, a broken part, a
      stopped line;
    - who works near where the arm would be.

    We reply by email. A first answer may well be "not yet" or "no", for
    the reasons on this page.
