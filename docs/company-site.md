# The company site: brief

The front page of 3VN Robotics as a company: three businesses, one look.
Written 2026-12-22, the day the user decided that 3VN Robotics is
becoming a company with three linked businesses. It replaces decision 1
of [the front page brief](homepage.md) (the front page is for learners
only, and business content stays off it).

## Where it stands (2026-12-22)

- **The front page is the course's.** `/robotics/` is `home_html` in
  `course/builder/build_site.py`: the h1 "The software that brings a robot to
  life", one course card, the seasons, and "Built in the open". The
  course page `/robotics/robotics-software-engineering/` holds the lab
  and the real arm's dated status. Live build: `0d87a32`, deployed
  2026-12-21.
- **The business page is hidden.** `for-small-businesses.html` ("Is an
  open arm right for your task?") is a reference page, noindex, linked
  only from the reference.
- **The chess player is not on main.** It is a local web app on branch
  `chess/app` that drives the real SO-101. Every move it tries writes a
  record, `datasets/trials/chess-*.yaml`. Another session is merging it
  into main.
- **There are two looks.** The site's colours are its own (`STYLE` and
  `DARK` in `build_site.py`: paper by day, blueprint by night, with the
  three strokes of the 3VN mark as accents). The chess app has its own
  (teal on warm paper, light only). `3vn-design` has no robotics product.
- **What the server allows.** The CSP (`docker/nginx/headers.conf`) has
  `script-src 'self'`, `connect-src 'self'` and `form-action 'self'`.
  So there are no inline scripts and no forms posting anywhere else.
  Styles may be inline.

## Decisions (decided by the user, 2026-12-22)

All ten were recommended and agreed the same day; 10 was changed.

| # | Decision | Decided |
|---|---|---|
| 1 | **The three doors** | **Learn / Robot apps / Solutions.** These are words a visitor already knows. "RaaS" and "marketplace" do not name a door. |
| 2 | **Status** | **Every item carries a dated chip:** *Live*, *In trials* or *Planned* (and *Taking enquiries*, decision 10), each with its date. The chip shows a word and a shape (● ◐ ✉ ○), never colour alone (DESIGN.md rule 7). Live: the course (2026-11-15) and the browser lab (2026-12-01). In trials: the chess player on the real SO-101 (2026-12-21). Planned: remote robot sessions and a marketplace, medical-kit packing, workshops and beginner robots (all decided 2026-12-22), and Season 2 on the XLeRobot (decided 2026-12-07). |
| 3 | **No "marketplace" yet** | The platform is called **Robot apps** until other people's robots or apps are on it. Its planned item reads "open to other people's robots and apps". |
| 4 | **RaaS** | RaaS appears only on Solutions, as the way they are priced: **a pilot, then a monthly fee that keeps the robot running and improving.** No figure is shown until one is set. |
| 5 | **The address** | **It stays `3vnsystems.com/robotics/`.** It gains `learn/`, `apps/` and `solutions/`. The course and the lab keep their URLs. |
| 6 | **Contact** | **By email only:** a `mailto:` link to 3vnsystems@gmail.com, the address the business page already gives. A static site with `form-action 'self'` has no form to offer. |
| 7 | **The look** | **One `robotics` product in `3vn-design`.** It has *Paper* (light, the default) and *Blueprint* (dark), taken from the site's own palette and checked by the contrast gate. Its accent is the 3VN mark's blue, already on every page of the site. The chess app moves from teal to it when it loads the shell. |
| 8 | **The hero line** | **It keeps "The software that brings a robot to life"** (the user's phrase, and on the link preview). A new lede names the three ways in. |
| 9 | **Chess facts before the chess PR** | **The counted figures, confirmed:** the counts from the 35 records on `chess/app` (below). Once those records are on main, the build counts them itself. *They reached main later that day ([PR 59](https://github.com/narsi97/3vn-robotics/pull/59)), and it does. Seven more records from the first hour came on 2026-12-23 ([Corrected](#corrected-2026-12-23)), and 105 newer ones on 2026-12-29 ([Corrected](#corrected-2026-12-29)).* |
| 10 | **Solutions' own chip** | ~~Planned~~ **Taking enquiries, 2026-12-22**: a fourth chip word, true because the email address works. No customer task has been run, and each of the four steps shows what already exists for it. |

## The sitemap

```
3vnsystems.com/robotics/
├── index.html                       the company front page (new)          listed
├── learn/index.html                 courses, seasons, built in the open   listed
│                                    (today's front page, moved)
├── apps/index.html                  the chess player and what is planned  listed
├── solutions/index.html             assess, simulate, trial, run          listed
├── robotics-software-engineering/   the course and its lab (unchanged)    listed
│   ├── index.html                   the course, the lab, the real arm
│   └── lab.html                     the full lab
├── reference.html, <doc>.html       the reference (unchanged)             noindex
├── for-small-businesses.html        the guide, read under Solutions       noindex
├── privacy.html                                                           noindex
└── shell.css                        the shared stylesheet (new)
```

**Every page gets the same header and footer.**

```
┌─────────────────────────────────────────────────────────────────────┐
│ ◆ 3VN Robotics    Learn · Robot apps · Solutions · Lab   ◐ · Sign in│
└─────────────────────────────────────────────────────────────────────┘
  ...
  ◆ Part of 3VN Systems · Open source (GitHub, Apache 2.0) · Privacy ·
    Contact                                   v0.x · <commit> · built <date>
```

- The tab for the page's own door is marked: lessons, the course and the
  reference are under **Learn**, the guide for businesses is under
  **Solutions**, and the lab is under **Lab**.
- **Reference leaves the header.** It is one click away in the course
  map, on Learn and on the course page. **Learn** remembers the page last
  read in that half (`nav.js`, as the Course tab does today).
- The "preview" badge goes. The chips now say what is live and what is
  not, and the course still says it is unfinished.
- On a phone the doors take a second row, as the tabs do today.

## The front page, `/robotics/`

At the site's reading width (880 px). On a phone everything stacks.

```
┌─────────────────────────────────────────────────────────────────────┐
│ 1 HERO                                                              │
│   3VN ROBOTICS                                                      │
│   The software that brings a robot to life          ┌─────────────┐ │
│   We teach it, run it as robot apps, and build it   │ the SO-101  │ │
│   for your task, on open robots and in the open.    │ drawing, or │ │
│   [ Try the arm in your browser → ]  Tell us your   │ the photo / │ │
│   task                                              │ clip later  │ │
│                                                     └─────────────┘ │
├─────────────────────────────────────────────────────────────────────┤
│ 2 THREE DOORS                                                       │
│ ┌ LEARN ──────────────┐ ┌ ROBOT APPS ─────────┐ ┌ SOLUTIONS ──────┐ │
│ │ ● Live  2026-11-15  │ │ ◐ In trials 2026-12-21│ │ ✉ Taking        │ │
│ │                     │ │                       │ │ enquiries 12-22 │ │
│ │ Courses on open     │ │ Skills a robot runs.  │ │ Your task, done │ │
│ │ robots. Robotics    │ │ The chess player:     │ │ with an open    │ │
│ │ Software Engineering│ │ [counted moves, if    │ │ arm: assess,    │ │
│ │ 50 lessons, 6       │ │  confirmed]           │ │ simulate, trial,│ │
│ │ stages, ~37½ h; the │ │                       │ │ run. A pilot,   │ │
│ │ lab: 166 tasks      │ │                       │ │ then monthly.   │ │
│ │ ○ Workshops ○ S2    │ │ ○ Medical kits ○ Remote│ │                 │ │
│ │ Learn →             │ │ Robot apps →          │ │ Solutions →     │ │
│ └─────────────────────┘ └───────────────────────┘ └─────────────────┘ │
├─────────────────────────────────────────────────────────────────────┤
│ 3 ONE LOOP (inline SVG, labels as text)                             │
│                    the open code and the arm                        │
│        LEARN ── apps reuse what the course builds ──▶ ROBOT APPS    │
│          ▲  students learn on the open projects           │         │
│          │                                                 ▼         │
│          └── customers' tasks come back ◀────────── SOLUTIONS       │
│              as new apps and lessons          take them to customers│
├─────────────────────────────────────────────────────────────────────┤
│ 4 PROOF                                                             │
│   [chess clip, when there is one]                                   │
│   ✓ / ✗ dated lines: the chess player's trials, then ARM_STATUS     │
│   The code (Apache 2.0) · The roadmap · The reference               │
├─────────────────────────────────────────────────────────────────────┤
│ 5 CONTACT                                                           │
│   Tell us about your task: 3vnsystems@gmail.com                     │
│   what it picks up · where it goes · how many · what a miss costs · │
│   who works near it.  We reply by email; the answer may be "not yet"│
└─────────────────────────────────────────────────────────────────────┘
```

- **The doors are the page.** Each is a card: its chip, one sentence,
  its counted facts, what is planned (each with its own chip), and the
  way in.
- **The loop** is a small inline SVG coloured by the stylesheet. Every
  arrow carries its words as text, so it reads without colour and to a
  screen reader (a `<title>` and the same sentences as a list).
- **Pictures are optional.** These slots show what is there and
  nothing of what is not. Without a file the hero keeps the SO-101's
  line drawing (marked FIG. 1, which no one takes for a photo), and the
  proof is the dated list alone, with no empty frame.
  - `course/media/home/arm-bench.webp`: a photo of the arm, 4:3,
    ≤ 200 KB. It takes the hero's place and becomes the link preview.
  - `course/media/home/chess-move.mp4`: 10–20 s of the arm making a
    move, muted, ≤ 2 MB. It sits in the proof and on Robot apps, with
    the photo as its poster.
  - `course/media/home/arm-moving.mp4` stays the course page's clip.
- **The link preview** (`link-preview.png`) keeps its h1. Its second
  line moves from courses to the three ways in. It is redrawn the same
  way: the mark card, 1200 x 630.

## Learn, `/robotics/learn/`

Today's front page, moved as it is: the course card and "Built in the
open". The course's seasons are a band inside its card, not a section of
their own, because they are the course's (2026-12-23). Its hero says what Learn is:
courses on open robots, starting in the browser. It also gains:

- **Planned:** workshops (2026-12-22), beginner robots for children
  (2026-12-22), and courses on robots built here (2026-12-22). Each is a
  line with its chip. None is described beyond what has been decided.
- Season 2 keeps its card in the seasons, now with a chip.

## Robot apps, `/robotics/apps/`

- **The chess player (In trials, 2026-12-21).** The SO-101 makes chess
  moves on a real board, one at a time. It finds the board with its wrist
  camera, plans each move and carries the piece, and it writes down every
  try. The page says what the moves it has finished were (up to
  2026-12-29: 28 single pawn moves, 13 king moves and 5 captures of a pawn
  by a pawn), in how many of them a person lined the jaw up first (5), and
  that it has not played a full game. Its facts are counted (below). It
  runs on a laptop beside the arm. It is not online, and the page says so.
  There is a slot for the clip.
- **Planned (2026-12-22):** medical-kit packing; remote robot sessions
  (connect to a real arm from the browser); and a platform open to
  other people's robots and apps.
- **How an app is made:** from what the course builds. The chess player
  is built on the course's own servo-bus code, kinematics, pick and place
  and wrist camera (`chess_mover.py` imports them). Every app keeps a
  record of each try.

## Solutions, `/robotics/solutions/`

This page grows out of the business page. It keeps the honest answers
and links the full guide for the detail. The guide keeps its address and
is read under this door: its header marks Solutions, and the reference
does not list it.

1. **Assess:** yes, not yet or no, for your task. The guide exists:
   *Is an open arm right for your task?*
2. **Simulate:** your task, on the arm in the browser first. The lab is
   kinematic (no physics), and the page says so.
3. **Trial:** a measured run on your own parts, every try recorded the
   way the chess player records its own.
4. **Run:** a pilot, then a monthly fee that keeps the robot running and
   improving. This is RaaS, and it is planned.

Then what the arm cannot do (from the guide: hobby servos, no payload or
repeatability measured yet), safety ("software limits are not a safety
system"), and contact.

## Every claim, and where it comes from

| Page | Claim | Source |
|---|---|---|
| Front, Learn | The course: *Live, since 2026-11-15* | `docs/course-site.md`: "Public since 2026-11-15" |
| Front, Learn | 50 lessons in 6 stages, about 37½ hours, 44 written | Counted at build from `course/*.yaml` (`coverage()`; `make course-check` prints it) |
| Front, Learn | Free for now | `course/*.yaml`: every stage is `price: free` |
| Front, Learn | The lab: *Live, since 2026-12-01* | 3vn-infra Course site run, 2026-12-01 19:43 UTC: `073f346`, the first deployed build with `build_lab.py` (merged 2026-11-29, `d4eb9f9`) |
| Front, Learn | The lab: 166 tasks in 50 lessons | Counted at build (`build_lab.lab_lessons`) |
| Front, apps, guide | The chess player: *In trials, since 2026-12-21* | The first record, `datasets/trials/chess-2026-12-21_124907.yaml` |
| Front, apps, guide | 46 of 146 moves done on the real arm, 2026-12-21 to 2026-12-29, median 84 s per move done | Counted at build from `datasets/trials/chess-*.yaml` (`chess_facts`): 12:49 on 12-21 to 10:27 on 12-29. The other 100 failed, or were stopped by the arm's own checks or by a person. A record with no outcome is a plan that moved nothing, not a try. A move its log calls done and a person saw fail is a try, not a move done: the record's `note` says "Done by the log only" (one, `chess-2026-12-21_173629.yaml`). The guide quotes the figures, and `test_company.py` fails when they, or the ones here, are not what the records say. |
| Front, apps, guide | The moves done: 28 single pawn moves, 13 king moves and 5 captures of a pawn by a pawn (the front page gives the single pawn moves only) | Counted at build from the `plan` in the same records |
| Apps, guide | In 5 of the moves done a person first used the app's buttons to line the jaw up | Counted at build from `by_hand` in the same records, all five on 2026-12-27 and 12-28 |
| Apps | It has not played a full game | The same records: every game in them began with kings and pawns only, and the longest, begun 2026-12-24, stands at a move the arm has not finished (f3 to f2, last tried 2026-12-29) |
| All | Planned items and their dates | The user's decisions of 2026-12-22 (`company-three-businesses`); Season 2 from `course/seasons-plan.md` (2026-12-07) |
| Front, proof | The real arm's dated lines | `ARM_STATUS` in `build_site.py`, as today |
| Guide | A trained model (ACT) picked up a block in 0 of 6 runs | The dated line of 2026-12-13 in `ARM_STATUS`; the repository has no record file for it |
| Footer, proof | Open source, Apache 2.0 | `LICENSE`; `REPO_URL` |
| Solutions | The arm: about US$130–140 in parts | `course/course.yaml` |
| Solutions | What it cannot do, and safety | `docs/for-small-businesses.md`, `docs/safety.md` |
| Solutions | A pilot, then a monthly fee | Decision 4. No figure. |

Nothing on these pages says the course builds a robot "from scratch".
The SO-101's body, CAD and URDF are borrowed, and the course builds the
software. No robot is listed until it runs here: there is no AR4.

## One look

- **Tokens:** `3vn-design/tokens/products/robotics.mjs` holds Paper and
  Blueprint. It fills every house role, plus the site's own: `kicker`
  (eyebrows, numbers, terms: the mark's violet), `story` (the real
  arm's findings: its teal), `term`/`termText` (code, dark in both),
  the four topic families, and the chips (`live`, `trials`, `planned`,
  each with a wash). The gate holds each family and chip at 4.5:1.
- **Vendored, not linked.** `npm run vendor -- robotics
  <this repo>/course/builder/vendor/3vn-design/tokens.css` copies the built
  file here, with the commit it came from. The site builds in Docker
  from this repo alone, as the other products do (3vn-design's README,
  "Distributing it").
- **One shared stylesheet.** `make site` writes `shell.css`: the tokens,
  the header, the footer and the chips, nothing that styles a bare
  element. Every page links it. The course's own rules stay inline, and
  they read the tokens through the site's short names
  (`--ink: var(--3vn-text)` and so on), so the lab, which reads
  `--bg` and `--accent`, keeps working.
- **Three screens that are not the site's wear it too** (2026-12-23):
  the chess app, the fleet view and the robot dashboard. Each has the
  site's header, with its own name where the doors are, and its own
  chips: a dot, a triangle, a square or a ring for fine, needs a look,
  stopped and nothing to say. Light or dark is the system setting; they
  have no switch. Each ships without the rest of this repository and
  runs with no network, so each keeps a copy of `tokens.css` and
  `shell.css`, and `make boundary-check` fails when a copy differs
  from its source (`copies` in `components.yaml`).
- **What stays the same in both looks on those screens.** The chess
  app's Stop is one red, solid while a run is going, ringed in the dark
  so it stands out there as it does on paper. The board is wood, and the
  marks on it are drawn on wood.
- **The theme switch** sets `data-look` (light, dark, or none for Auto),
  which is what `tokens.css` answers to.
- **New parts follow the house rules.** Chips are words and shapes
  (rule 7), the doors are cards with no rules between rows (rule 33),
  and one accent button per screen (rule 9). The course pages keep
  their current layout.

## Built (2026-12-22)

- **The pages.** `company_html` (the front page), `learn_html`,
  `apps_html` and `solutions_html` in `course/builder/build_site.py`. What each
  door offers, and its state and date, is `OFFERS`; a chip is `chip()`.
  The chess figures are `chess_facts()`: counted from
  `datasets/trials/chess-*.yaml` when they are in the checkout, else
  `CHESS_CONFIRMED` (decision 9). The site image copies
  `datasets/trials/` (`Dockerfile.site`), so the deployed site counts
  them too.
- **The shell.** The site's `shell.css` = the vendored tokens +
  `course/builder/shell.css` (header, footer, chips, every rule scoped),
  and the mark is `course/builder/mark.svg`. `PAGE` links it with a
  content hash, so a cached copy is never stale. The doors are
  `doors_html`; `nav.js` makes Learn remember.
- **Rule 33 reached two old parts.** The dated lists (`ul.arm-status`,
  also on the course page) are tinted rows now, not rows between rules.
  The build guide's *on hold* box moved onto the warning tokens: its
  old amber was below 3:1 on Paper.
- **The link preview** keeps its h1; its second line is now "Courses,
  robot apps and solutions, on open robots."
- **Checks.** `course/builder/test_company.py` (chips, offers, chess counts,
  the guide's chess figures and its place under Solutions, the shell's
  scoping, every token named is defined) and
  `course/builder/test_topics.py` (the families, read from the vendored
  tokens), both in `make course-check`.
- **Not done here:** the photo and the chess clip (only the user can
  shoot them; the pages look right without them), and the
  3vnsystems-homepage sitemap, which lists only the course. The chess
  app took `shell.css` on 2026-12-23, with the fleet view and the robot
  dashboard (above).

## Corrected (2026-12-23)

Three things the new pages got wrong, put right before their first
deploy:

- **What the chess player does.** "Plays chess" said too much. It has
  finished single pawn moves and no game, so the pages say it makes chess
  moves, one at a time, and say what it has not done.
- **Seven early records.** Seven from the chess player's first hour, 12:49
  to 13:42 on 2026-12-21, had stayed in the folder the arm was run from.
  Six are tries the arm's own checks refused, and one is a plan that moved
  nothing. With them the count went from 13 of 35 to 13 of 41.
- **The guide for businesses.** It said no success rate or time had been
  measured, beside pages that showed both for chess. It now quotes them,
  says they are for chess moves and not for a customer's part, and says
  the 20-trial pick-and-place run is still to come. It also spoke for a
  course. It speaks for the company now, under Solutions.

## Corrected (2026-12-29)

- **105 newer records.** No chess record after 2026-12-22 had been put in
  git; they were only in the folder the arm is run from. With them the
  moves done are no longer all single pawn moves: there are king moves and
  captures, and the pages name each kind.
- **One move too many.** The count took the log's word for
  `chess-2026-12-21_173629.yaml`, whose note says that the user saw the
  pawn fly out of the jaw before it was put down. It is a try now, not a
  move done, so the first two days were 12 of 41 and not 13. With the
  newer records the count is 46 of 146.
- **Help from a person.** The app can let a person line the jaw up with a
  piece before the arm goes down to it. The pages say in how many of the
  moves done that happened.

## Done means

- The user has agreed this brief.
- `make site` and `make course-check` pass, and the contrast gate in
  3vn-design passes with the robotics product.
- Screenshots at 390 and 1280 px, light and dark, of the four new pages
  and a lesson, in the PRs.
- The page answers in five seconds: what 3VN Robotics is, what is live,
  and where to click.
- Nothing is pushed or deployed without the user's yes.
