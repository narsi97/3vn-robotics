# The front page: brief

The front page of Robotics Software Engineering, the course: who it is
for, what it says, and what it is built from. Written 2026-12-17 (Day 1
of the week of 2026-12-18), built on Day 2, polished and shipped on Day 3.

> **Moved on 2026-12-22.** 3VN Robotics became a company with three
> businesses, and its front page shows all three ([the company site
> brief](company-site.md)). Decision 1 below (learners only) is
> replaced. This page's front page now lives at `learn/` (`learn_html`),
> as it was.

## Where it stood

- **The front page was the course's card.** `site/index.html` is
  rendered by `course/builder/build_site.py` (`home_html`): a hero line, the
  SO-101 course card with the lab in it, "how it works", and a link to
  the reference. It read as a course catalogue, titled "Courses".
- **It is generated.** Edit `build_site.py` and run `make site`, never
  `site/index.html` itself. `make site-serve` shows it on :8109.
- **It is hidden.** Every page carries `noindex, nofollow` and
  `robots.txt` disallows everything (build_site.py's docstring: "Unlisted
  means unlisted").
- **Where it is served** (docs/course-site.md): `3vnsystems.com/robotics/`
  behind the shared Caddy. Every link is relative. The CSP is
  `script-src 'self'`: no inline script, and nothing but the lab needs
  JavaScript.
- **There are no pictures of the real arm.** The site has two Gazebo
  screenshots, and `course/recordings/` holds notes, not video.
- **What it may claim.** The house rule is "counted, not claimed". The
  real arm moves through ROS, carries a calibrated wrist camera, and has
  been driven by an ACT policy: it touched the block, 0 picks in 6 runs.
  The page says no more than that.

## Four decisions (decided 2026-12-17)

| # | Decision | Decided |
|---|---|---|
| 1 | **Who is it for?** | **Learners.** Small businesses get a separate page with their own agenda (today `for-small-businesses.html`, reached from the reference). The front page does not link it. |
| 2 | **What should a visitor do?** | Follows from 1: **Try the arm now** (the lab, no install), then **Start the course**. |
| 3 | **What is the proof?** | **All of it:** the live lab, photos and a clip of the real arm, the dated status of the real arm (failures included), the roadmap, and the open source code. |
| 4 | **Where does it live?** | ~~`index.html` is the front page of the course.~~ **Changed 2026-12-18: `index.html` is 3VN Robotics' front page, broader than one course: a card per course, then the seasons and the roadmap. The course's own front page (`robotics-software-engineering/index.html`) carries the hero, the lab and the real arm's status.** The front page and the course frame it as the software that brings an open robot to life: everything between parts made by others and what the robot does (its description, drivers, control, simulation, tests, perception, learning). They never say the robot is built from scratch: its body is borrowed; a robot built from scratch is a later course. **Indexing, decided on Day 3 (2026-12-17): it drops `noindex`, and so do the course pages and the lab.** The reference, the page for businesses and privacy stay unlisted. |

## The page, as built

Top to bottom, at 880 px (the site's `.wrap`; the course card is wider
on a wide window). On a phone everything stacks.

```
┌───────────────────────────────────────────────────────────────┐
│ 3VN Robotics        Course · Lab · Reference      ◐ theme    │  existing header
├───────────────────────────────────────────────────────────────┤
│ 1 HERO                                                        │
│   ROBOTICS SOFTWARE ENGINEERING · A COURSE BY 3VN ROBOTICS    │
│   Learn robot software on a real arm, starting in your        │
│   browser                                                     │
│   For software engineers who want to work on robots: ROS 2,   │
│   simulation, tests and robot learning, on a ~$130 open arm.  │
│   [ Try the arm now → ]   Start the course                    │
├───────────────────────────────────────────────────────────────┤
│ 2 THE COURSE CARD (id="try")                                  │
│   drawing · Robotics Software Engineering · free for now      │
│   49 lessons in 6 stages, ~37 h, 43 written   (counted)       │
│   the lab, live: type a prompt, the arm sorts the blocks      │
│   six stage buttons · Start the course · the full lab         │
├───────────────────────────────────────────────────────────────┤
│ 3 ON A REAL ARM, TOO                                          │
│   [photo or clip, when there is one]                          │
│   ✓ wrist camera fitted and measured          2026-12-16      │
│   ✗ ACT pick and place: 0 picks in 6          2026-12-13      │
│   ✓ moves through ROS 2 on the real arm       2026-12-12      │
│   ✓ calibrated, driven from a laptop          2026-12-08      │
├───────────────────────────────────────────────────────────────┤
│ 4 ONE COURSE, GROWN IN SEASONS                                │
│   S1 SO-101 on a laptop   S2 XLeRobot, part by part   S3 open │
│   now                     planned                             │
├───────────────────────────────────────────────────────────────┤
│ 5 HOW EVERY LESSON WORKS (existing six tiles)                 │
├───────────────────────────────────────────────────────────────┤
│ 6 BUILT IN THE OPEN                                           │
│   The code (GitHub, Apache 2.0) · The roadmap · The reference │
├───────────────────────────────────────────────────────────────┤
│ FOOTER (existing)                                             │
└───────────────────────────────────────────────────────────────┘
```

- **The lab lives in the course card,** not in a panel of its own: it is
  one WebGL view and loads once. "Try the arm now" scrolls to it.
- **Pictures are optional.** Put `course/media/home/arm-bench.webp`
  and/or `course/media/home/arm-moving.mp4` in place and `make site`
  picks them up (the clip uses the photo as its poster). Without them the
  section is the status list alone, with no empty frame.
- **Everything that changes is data** in `course/builder/build_site.py`:
  `ARM_STATUS` (one dated line per fact, newest first), `SEASONS`, and
  `REPO_URL`. Counts come from `course/*.yaml`.
- **Season 2:** when it opens, its `SEASONS` state becomes `now`, and the
  page shows it the way it shows Season 1 today: its own course card.

## Day 3: polish and ship

- **Pictures:** a photo of the arm on the bench (`arm-bench.webp`,
  ≤ 200 KB, 4:3) and a 10–20 s clip (`arm-moving.mp4`, ≤ 2 MB, muted).
  The page uses `<video>`, so the CSP needs nothing new.
- **Link previews:** an Open Graph image (the photo, at an absolute URL)
  and a favicon from the 3VN mark.
- **Indexing:** decide decision 4's open half. If it opens, build_site.py
  stops emitting `noindex` on `index.html`, the course pages and the lab,
  and `robots.txt` allows those paths and disallows the rest.
- **Checks:** `make site` and `make course-check`, then docker nginx and
  headless Chrome at 390 / 768 / 1280 px, light and dark, with WebGL
  (`--enable-unsafe-swiftshader --use-angle=swiftshader`) and real phone
  emulation (`Emulation.setDeviceMetricsOverride`; a bare
  `--window-size` under ~500 px lays out wider than it shows). Keyboard
  tab order. Contrast of the accents on both themes.

### Shipped on Day 3 (2026-12-17, reworked 2026-12-18)

- **Two pages, not one.** The site's front page is light: no lab, no
  WebGL, a card per course linking into it (to its arm, `#try`, and its
  real arm, `#real-arm`). The course's front page took Day 2's sections
  and kept its own stats, note, stage list and topics; nothing on it
  appears twice.

- **Pictures: none yet.** The real-arm section is the dated list alone.
  When there is a photo, it also replaces the link preview: a 1200 x 630
  JPEG crop in `LINK_PREVIEW` (not the WebP, which not every app reads).
- **Link previews:** `og:url`, `og:image` (today a card: the 3VN mark and
  the course's name, `course/media/home/link-preview.png`), a canonical
  address, all from `SITE_URL`, placed right after `<title>`. Favicon:
  `favicon.svg`, built from `MARK`, and `apple-touch-icon.png`.
- **Indexing:** the front page, the course folder and the lab are listed;
  everything else says noindex in its `<meta>` and in nginx's header.
  `robots.txt` disallows only `api/` (docs/course-site.md says why). Not
  live until 3vn-infra's Caddy drops its own `X-Robots-Tag` on
  `/robotics/`, and the homepage's sitemap lists the course.

## Done means

- The page answers in 5 seconds: what this is, for whom, what to click.
- Every number on it is counted from the repo or dated.
- It works with JavaScript off (except the lab panel, which says so).
- It looks right on a phone and in both themes, with screenshots in the PR.
