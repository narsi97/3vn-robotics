#!/usr/bin/env python3
# Copyright 2026 3VN Systems
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Render the course, and this repository's documentation, as a static site.

    make site            # validate, then render into site/
    make course-check    # validate only

The curriculum is DATA in course/*.yaml. The docs underneath are the
project's own, rendered as the reference the lessons link into -- not a
second copy of the explanation, which would drift from the first within
a week.

The curriculum is VALIDATED before anything is rendered, and a failure
stops the build. A lesson that tells a student to run `make foo` when
the Makefile has no `foo`, or to read a doc that has been renamed, is a
broken lesson that looks finished. Every error is reported at once, not
the first: a curriculum with three problems should be fixed in one pass.

Every lesson carries topic TAGS from the fixed list in course/tags.yaml.
Each tag gets a page (tags/<slug>/index.html) listing every lesson that
carries it, across the whole syllabus, and what to read alongside it.
Those pages are the only ones below the site root; their links are
written as if they were at the root and re-rooted on the way out.

A lesson about something else can also MENTION a topic by quoting the
one passage that touches it. The topic page links straight to that
passage with a URL text fragment, and validation fails if the quote is
no longer in the lesson.

THE COMPANY, THREE DOORS (docs/company-site.md, 2026-12-22). The site
is 3VN Robotics: a front page with three doors, each with its page a
level down -- learn/ (the courses), apps/ (the robot apps, the chess
player first) and solutions/ (a customer's task) -- and the lab. What
each offers, and in what state, is OFFERS; the chess player's figures
are counted from its records (chess_facts). Every page wears the same
header and footer, styled by shell.css: 3vn-design's tokens for the
robotics product, vendored in course/builder/vendor/, then the shell.

ONE COURSE, ONE ROBOT. Learn lists the courses, one for now, and each
course is in its own folder, site/<course id>/. The course and the
robot it is taught on are course/course.yaml; every lesson is written
for that robot.

A lesson whose steps are not written yet carries `planned:`, a sentence
saying what it is waiting for. It still needs its objective and its
reasoning, which are shown; its steps, checks and pitfalls are not
required and not shown, because a half-written step is worse than none.
So the course's coverage is counted, never claimed, the same way stage
durations are summed rather than typed.

It used to be one course on several robots, with a version of each
lesson per robot. That machinery is gone: `flavors`, `scope`, `needs`
and `only` are refused by validation, so a lesson cannot quietly keep a
second robot's text. The 3VN Arm 1's version of the course is in git
(see course/archive/README.md), and the old per-robot folders redirect.

A SIDE TRACK is a course file with `kind: track`: unnumbered, filed
after every stage, shown on its own below the course, and left out of
the count. There are none at the moment; Make your own robot is
archived with the 3VN Arm 1.

Three constraints come from where this is served -- behind the shared
3VNSYSTEMS Caddy, on an unlisted path:

  * Every link is RELATIVE. The site lives under /rc-<something>/ today
    and may live at a bare domain tomorrow, and that move is supposed to
    be a config change rather than a rewrite.
  * Nothing NEEDS JavaScript. The enforced CSP is `script-src 'self'`
    with no 'unsafe-inline', so an inline <script> is dead on arrival.
    Folding (self-check answers, the side map) is <details>; the phone
    Menu is a checkbox. Four same-origin files: nav.js (NAV_JS) makes the
    Learn door remember the page last read under it; with it blocked
    every door is a plain link to its front page. theme.js
    (THEME_JS) runs the header's Auto / Light / Dark switch; with it
    blocked the switch is hidden and the system setting decides.
    account.js (ACCOUNT_JS) shows Sign in with Google, and keeps lab
    progress in the learner's account, only where vps/learner answers at
    api/ on the same origin; blocked or absent, the course is unchanged.
    bonus.js (BONUS_JS) lets a learner mark a lesson's bonus levels
    cleared and fills in a stage's level map; blocked, the levels are
    plain links and every one reads as open.
    Styles are inline because `style-src` does allow 'unsafe-inline'.
    The one page that does need it is the LAB (build_lab.py): a 3D view
    of the robot cannot be drawn without a script. It is a module served
    beside the page, with three.js fetched at build time beside it, so
    the CSP holds; without JavaScript the lab page still lists the
    joints, their ranges and poses, and the lessons that have tasks.
  * Only the front page, Learn, Robot apps, Solutions, the course and
    its lab are LISTED, that is, open to search engines (decided
    2026-12-17, docs/homepage.md, and 2026-12-22). Every
    other page -- the reference, the page for businesses, privacy, the
    old addresses that redirect -- carries noindex, and so does nginx's
    X-Robots-Tag for it (docker/nginx/default.conf). robots.txt
    disallows none of them: a crawler has to fetch a page to read its
    noindex, and a disallowed page that is linked can still be listed,
    by its address alone.
"""

import argparse
import datetime
import hashlib
import html as htmllib
import html.parser as htmlparser
import os
import pathlib
import re
import shutil
import subprocess
import sys
import urllib.parse

import yaml

# The lab's builders are the lab's (lab/): its interface to this one.
sys.path.insert(1, str(pathlib.Path(__file__).resolve().parents[2] / 'lab'))
import build_assembly  # noqa: E402
import build_flow  # noqa: E402
import build_lab  # noqa: E402
import build_show  # noqa: E402

#: The reading order for the reference section. Anything in docs/ not
#: named here is still rendered, under "Everything else" -- so adding a
#: doc never means it silently fails to appear.
CURRICULUM = [
    ('Start here', [
        ('getting-started.md', 'Getting started'),
        ('so101.md', 'The SO-101'),
        ('xlerobot.md', 'The XLeRobot (Season 2, planned)'),
        ('for-small-businesses.md', 'Is an open arm right for your task?'),
        ('learning-path.md', 'Learning it without a robot'),
        ('viewing.md', 'Three ways to watch'),
    ]),
    ('The system', [
        ('architecture.md', 'Architecture'),
        ('ros2.md', 'ROS 2'),
        ('simulation.md', 'Simulation'),
        ('gazebo.md', 'Gazebo'),
        ('manipulation.md', 'Manipulation: what an arm cannot do'),
        ('perception.md', 'Perception'),
    ]),
    ('Engineering practice', [
        ('development.md', 'Development'),
        ('testing.md', 'Testing'),
        ('cicd.md', 'CI/CD'),
        ('docker.md', 'Docker'),
        ('deployment.md', 'Deployment'),
        ('dashboard.md', 'Dashboard and health'),
        ('monitoring.md', 'Monitoring'),
        ('versioning.md', 'Versioning'),
        ('troubleshooting.md', 'Troubleshooting'),
    ]),
    ('Data and models', [
        ('data-pipeline.md', 'Data pipeline'),
        ('machine-learning.md', 'Machine learning'),
        ('mlops.md', 'MLOps'),
    ]),
    ('Hardware', [
        ('safety.md', 'Safety'),
        ('so101-spike.md', 'Spike: the SO-101 under our stack'),
    ]),
    # The robot the project was first built on. Still in the tree and
    # still tested, but not taught: course/archive/README.md.
    ('The 3VN Arm 1, kept but not taught', [
        ('hardware.md', 'Hardware'),
        ('bom-hardware.md', 'Bill of materials'),
        ('cad.md', 'CAD'),
        ('firmware.md', 'Firmware'),
        ('mobile-base.md', 'Mobile base'),
        ('mobile-manipulator.md', 'Mobile manipulator'),
        ('navigation.md', 'Navigation'),
    ]),
]

#: What a stage, lesson and project must carry. A field left out here is
#: a field some page renders as a hole.
STAGE_FIELDS = ('id', 'number', 'kind', 'title', 'price', 'summary',
                'outcomes', 'lessons', 'project')
#: A `stage` and a `tier` are the numbered path. A `track` is a side
#: track: off that path, unnumbered, filed after every stage, and not in
#: a robot's count of lessons written for it.
STAGE_KINDS = ('stage', 'tier', 'track')
LESSON_FIELDS = ('id', 'title', 'tags', 'minutes', 'objective', 'body',
                 'steps', 'checkpoint')
#: A lesson's required path is the fields above: body, steps, checkpoint.
#: What comes after the checkpoint is its BONUS, shown as levels a learner
#: picks in any order (see BONUS_KINDS): `pitfalls`, `concepts`, `quiz`,
#: `exercise`, and `stories`. A STORY is a finding from the real arm,
#: told as it happened, with the numbers it was measured as:
#:
#:   stories:
#:     - title: The arm that stopped short       # required; the level's name
#:       summary: One line, the finding.          # required; under the title
#:       body: |                                  # required; markdown
#:         What was tried, what the arm did, what that showed.
#:       data:                                    # optional; a table
#:         caption: What the rows are.
#:         columns: [Joint, P, Short of target (deg)]
#:         rows: [[shoulder_lift, 16, 5.1], [shoulder_lift, 32, 2.4]]
#:         bar: Short of target (deg)            # optional; drawn as bars
#:       source: datasets/calibration/run.yaml    # optional; must exist
#:       measured: 2026-12-12                     # optional; when
#:       figures: [...]                           # optional; as a lesson's
PROJECT_FIELDS = ('title', 'minutes', 'brief', 'tasks', 'done_when')
TAG_FIELDS = ('slug', 'label', 'description', 'family')
FAMILY_FIELDS = ('name', 'accent', 'meaning')

#: The topic vocabulary, in course/ beside the stages but not one of them.
TAGS_FILE = 'tags.yaml'

#: How many "often studied alongside" lessons a topic page recommends,
#: after every lesson its own lessons build on.
RELATED_PICKS = 4

#: Where this file lives: the `show:` scripts are under it.
SCRIPTS_DIR = pathlib.Path(__file__).resolve().parent

#: The course and its robot, in course/ beside the stages but not one.
COURSE_FILE = 'course.yaml'
COURSE_FIELDS = ('id', 'title', 'tagline', 'summary', 'robot')
#: What the course's robot must carry, for its own page.
ROBOT_FIELDS = ('id', 'name', 'price', 'price_note', 'kind', 'summary',
                'status', 'teaches')
#: What a lesson whose steps are not written yet must still carry: the
#: idea is the course, and is shown.
PLANNED_FIELDS = ('id', 'title', 'tags', 'minutes', 'objective', 'body')
#: Keys from when the course had a version per robot. Refused, so a
#: lesson cannot keep another robot's text without anyone noticing.
RETIRED_KEYS = ('flavors', 'scope', 'needs', 'only')
#: Where the course used to be served: a folder per robot, and before
#: that the site root. Each old address redirects into the course.
OLD_FOLDERS = ('so101', '3vn-arm1')
#: Old pages with no successor of the same name, and where they go now.
RETIRED_PAGES = {
    'lesson-esp32-is-a-driver.html': 'lesson-the-servo-is-the-driver.html',
    'lesson-it-drives.html': 'index.html',
    'lesson-two-wrong-answers.html': 'index.html',
    'lesson-composing-robots.html': 'index.html',
    'lesson-somebody-elses-robot.html': 'index.html',
    'lesson-one-file-three-targets.html': 'index.html',
    'lesson-cad-from-the-same-yaml.html': 'index.html',
    'lesson-decide-with-numbers.html': 'index.html',
    'stage-make-your-own-robot.html': 'index.html',
    'project-make-your-own-robot.html': 'index.html',
}

#: The house design tokens for 3VN Robotics: 3vn-design's
#: dist/robotics/tokens.css, vendored, with the commit it came from in its
#: first line (that repo's README, "Distributing it"). Every colour on every
#: page comes from it: Paper by day, Blueprint by night. To change one,
#: change tokens/products/robotics.mjs there, where the contrast gate
#: measures it, then `npm run vendor -- robotics <this file>`.
TOKENS_CSS = SCRIPTS_DIR / 'vendor' / '3vn-design' / 'tokens.css'

#: The topic families (course/tags.yaml), each with its own colour in the
#: tokens, `family<Name>`. A page with data-family on <body> takes it for
#: both --accent (links, markers, the eyebrow) and --violet (numbers,
#: terms, the lesson's left rule), so the page still reads as this site,
#: in one more colour. A page with no family sets neither. Warnings stay
#: --warn/--bad: red is never a topic colour. The gate in 3vn-design holds
#: each at 4.5:1 on the page, a card and the sunken well, and so does
#: course/builder/test_topics.py, from the vendored file.
FAMILIES = ('physical', 'software', 'ai', 'ops')


def token_looks(text=None):
    """
    Each look's house variables, as the vendored tokens set them:
    {'light': {'background': '#f6f2e8', 'family-ai': ..., ...}, 'dark': {...}},
    named as in CSS without the --3vn- prefix. For what is not CSS: the
    favicon, and the tests that measure the families.
    """
    text = TOKENS_CSS.read_text() if text is None else text
    looks = {}
    for look in ('light', 'dark'):
        block = re.search(r'\[data-look="%s"\] \{(.*?)\n\}' % look, text, re.S)
        if not block:
            raise SystemExit(f'{TOKENS_CSS}: no [data-look="{look}"] block')
        looks[look] = dict(re.findall(r'--3vn-([a-z0-9-]+):\s*([^;]+);', block.group(1)))
    return looks


def family_style():
    """The family rules. The tokens switch with the look, so one set does."""
    return ('/* Topic families: colour follows the topic. */\n'
            + ''.join(f'body[data-family="{name}"] {{ --accent: var(--3vn-family-{name}); '
                      f'--violet: var(--3vn-family-{name}); }}\n' for name in FAMILIES))


STYLE = """
/* The colours are the house tokens' (shell.css, from 3vn-design's
   robotics product): Paper by day, Blueprint by night. The reader's
   system setting chooses, unless they picked one with the header's
   switch (theme.js sets data-look on <html>). The site's short names
   read the tokens, on :root and on anything with a look of its own, so
   nothing below names a colour; nor does the lab, which reads --bg and
   --accent for its 3D scene. The three accents are the strokes of the
   3VN mark: blue, violet, teal. */
:root, [data-look] {
  --bg: var(--3vn-background); --panel: var(--3vn-surface);
  --sunken: var(--3vn-surface-alt); --line: var(--3vn-border);
  --ink: var(--3vn-text); --dim: var(--3vn-subtitle); --accent: var(--3vn-link);
  --violet: var(--3vn-kicker); --teal: var(--3vn-story);
  --warn: var(--3vn-warning); --good: var(--3vn-success); --bad: var(--3vn-error);
  --grid: color-mix(in srgb, var(--3vn-accent) 8%, transparent);
  --term: var(--3vn-term); --term-ink: var(--3vn-term-text);
  --serif: var(--3vn-font-serif); --sans: var(--3vn-font-sans); --mono: var(--3vn-font-mono);
  --gutter: 20px;
  /* The 3VN mark's three strokes, the logo's own colours, so never
     themed (DESIGN.md rule 13): the lab's loading bar and its progress. */
  --thread: linear-gradient(90deg, #2563eb, #7c3aed 50%, #14b8a6);
}
* { box-sizing: border-box; }
html { -webkit-text-size-adjust: 100%; scrollbar-gutter: stable; }
body {
  margin: 0; background: var(--bg); color: var(--ink);
  font: 16.5px/1.7 var(--sans);
}
::selection { background: color-mix(in srgb, var(--accent) 24%, transparent); }
.wrap { max-width: 880px; margin: 0 auto; padding: 0 var(--gutter) 72px; }
a { color: var(--accent); text-decoration-thickness: 1px; text-underline-offset: 3px; }
a:hover { text-decoration-thickness: 2px; }
h1, h2 { font-family: var(--serif); font-weight: 600; letter-spacing: -.005em;
         text-wrap: balance; }
h1 { font-size: 38px; line-height: 1.15; margin: 0 0 16px; }
h2 { font-size: 25px; line-height: 1.25; margin: 48px 0 14px; }
h3 { font: 600 12px/1.4 var(--mono); margin: 28px 0 10px; color: var(--dim);
     text-transform: uppercase; letter-spacing: .12em; }
h4 { font-size: 16px; margin: 22px 0 6px; }
p { text-wrap: pretty; }
p, li { color: var(--ink); }
hr { border: 0; border-top: 1px solid var(--line); margin: 32px 0; }
code {
  background: var(--sunken); border: 1px solid var(--line); border-radius: 5px;
  padding: .08em .38em; font-size: .84em; font-family: var(--mono);
}
/* A long identifier in a sentence breaks rather than widen a phone's page. */
:not(pre) > code { overflow-wrap: anywhere; }
pre {
  background: var(--term); color: var(--term-ink); border-radius: 10px;
  border-left: 3px solid var(--teal); padding: 15px 18px; overflow-x: auto;
}
pre code { background: none; border: 0; padding: 0; font-size: 13.5px;
           line-height: 1.6; color: inherit; }
table { border-collapse: collapse; width: 100%; margin: 18px 0; font-size: 14.5px;
        display: block; overflow-x: auto; }
th, td { border-bottom: 1px solid var(--line); padding: 9px 12px; text-align: left;
         vertical-align: top; }
th { font: 600 11.5px/1.5 var(--mono); text-transform: uppercase; letter-spacing: .08em;
     color: var(--dim); border-bottom: 2px solid var(--line); }
blockquote {
  margin: 18px 0; padding: 2px 18px; border-left: 3px solid var(--violet);
  color: var(--dim); font-family: var(--serif); font-size: 17.5px;
}

/* --- frame (the header and the footer are the shell's: SHELL_CSS) --- */
.back { display: inline-block; margin-bottom: 20px; font-size: 14px; }
.crumbs { font-size: 14px; margin-bottom: 22px; color: var(--dim); }
.crumbs a { color: var(--dim); text-decoration: none; }
.crumbs a:hover { color: var(--accent); text-decoration: underline; }
.eyebrow, .lesson-head {
  font: 600 12px/1.5 var(--mono); letter-spacing: .12em; text-transform: uppercase;
  color: var(--violet); margin-bottom: 10px;
}
.lede { font-size: 18.5px; line-height: 1.6; }

/* folded things: a plus that turns into a cross */
details { border: 1px solid var(--line); border-radius: 10px; margin: 10px 0;
          padding: 0 16px; background: var(--panel); }
details > summary { cursor: pointer; padding: 12px 0 12px 26px; font-weight: 550;
                    list-style: none; position: relative; }
details > summary::-webkit-details-marker { display: none; }
details > summary::before {
  content: "+"; position: absolute; left: 0; top: 11px; width: 18px; height: 18px;
  border-radius: 50%; border: 1px solid var(--line); color: var(--accent);
  font: 600 14px/16px var(--mono); text-align: center; transition: transform .15s;
}
details[open] > summary::before { transform: rotate(45deg); }
details[open] > summary { border-bottom: 1px solid var(--line); margin-bottom: 8px; }
details > div { padding-bottom: 10px; }

.note {
  background: color-mix(in srgb, var(--warn) 8%, var(--panel));
  border: 1px solid color-mix(in srgb, var(--warn) 30%, var(--line));
  border-radius: 10px; padding: 14px 18px; margin: 24px 0; font-size: 15.5px;
}
.note strong { color: var(--warn); }
.group { margin: 26px 0; }
.group ul { list-style: none; padding: 0; margin: 0; border-top: 1px solid var(--line); }
.group li { border-bottom: 1px solid var(--line); }
.group a { display: flex; justify-content: space-between; gap: 12px; padding: 10px 4px;
           color: var(--ink); text-decoration: none; }
.group a::after { content: "\\2192"; color: var(--dim); }
.group a:hover { color: var(--accent); }
.group a:hover::after { color: var(--accent); }

/* --- heroes and drawings --- */
.hero { position: relative; padding: 4px 0 8px; }
.hero::before {
  content: ""; position: absolute; z-index: -1; pointer-events: none;
  top: -40px; bottom: -8px; left: calc(-1 * var(--gutter)); right: calc(-1 * var(--gutter));
  background-image: linear-gradient(var(--grid) 1px, transparent 1px),
                    linear-gradient(90deg, var(--grid) 1px, transparent 1px);
  background-size: 24px 24px;
  -webkit-mask-image: radial-gradient(ellipse at 70% 35%, #000 25%, transparent 72%);
  mask-image: radial-gradient(ellipse at 70% 35%, #000 25%, transparent 72%);
}
.hero h1 { font-size: 46px; line-height: 1.08; }
.hero.split { display: grid; grid-template-columns: minmax(0, 1fr) 230px; gap: 8px 28px;
              align-items: center; }
.hero.split .art { grid-row: 1 / span 3; grid-column: 2; }
.art svg { display: block; width: 100%; height: auto; }
.art .gd { stroke: var(--dim); stroke-width: 1.2; stroke-dasharray: 3 5; fill: none; }
.art .hatch { stroke: var(--dim); stroke-width: 1.2; fill: none; }
.art .ln { stroke: var(--ink); stroke-width: 2.4; fill: var(--panel);
           stroke-linejoin: round; stroke-linecap: round; }
.art .lk { stroke: var(--accent); stroke-width: 9; stroke-linecap: round; fill: none; }
.art .jt { stroke: var(--ink); stroke-width: 2.4; fill: var(--panel); }
.art .hub { fill: var(--ink); }
.art .jaw { stroke: var(--violet); stroke-width: 4; fill: none;
            stroke-linecap: round; stroke-linejoin: round; }
.art .lb { font: 600 9px var(--mono); fill: var(--dim); letter-spacing: .1em; }

.robots { display: grid; grid-template-columns: repeat(auto-fit, minmax(300px, 1fr));
          gap: 18px; margin: 30px 0 8px; }
.robot { border: 1px solid var(--line); border-radius: 14px; background: var(--panel);
         overflow: hidden; display: flex; flex-direction: column; }
.robot .art { display: block; padding: 18px 26px 4px; border-bottom: 1px solid var(--line);
              background-color: var(--bg);
              background-image: linear-gradient(var(--grid) 1px, transparent 1px),
                                linear-gradient(90deg, var(--grid) 1px, transparent 1px);
              background-size: 16px 16px; }
.robot .body { padding: 16px 20px 18px; display: flex; flex-direction: column; flex: 1; }
.robot .eyebrow { margin-bottom: 4px; }
.robot h2 { margin: 0 0 6px; font-size: 26px; }
.robot h2 a { color: var(--ink); text-decoration: none; }
.robot h2 a:hover { color: var(--accent); }
.robot .price { margin: 0 0 10px; align-self: flex-start; }
.robot p { font-size: 15px; margin: 0 0 12px; }
.robot p.go { margin: auto 0 0; padding-top: 14px; font-size: 14.5px; }
/* Home page: one course, the whole width. A small drawing beside the
   facts, the simulation and its stages under them, then the way in. */
.course-card { margin: 26px 0 8px; }
/* On a wide window the course card, the simulation in it, takes more of
   the width than the text column, centred on it. */
@media (min-width: 1100px) {
  .wrap:not(.wide) .course-card.with-lab { width: min(1180px, 100vw - 64px);
                 margin-left: calc(50% - min(590px, 50vw - 32px)); }
}
.course-head { display: grid; grid-template-columns: 170px minmax(0, 1fr); align-items: center;
               border-bottom: 1px solid var(--line); }
.course-head .art { padding: 10px 14px 2px; border-bottom: 0; border-right: 1px solid var(--line);
                    height: 100%; box-sizing: border-box; display: flex; align-items: center; }
.course-head .body { padding: 14px 20px; }
.course-head .stage-facts { margin: 0; }
.course-head .meter { max-width: 320px; margin-top: 6px; }
.course-lab { padding: 4px 20px 0; }
.course-lab .pick { color: var(--dim); font-size: 14px; margin: 14px 0 0; }
.course-card p.go { padding: 16px 20px 18px; margin: 0; }
.course-card p.go a:not(.button) { margin-right: 16px; }
@media (max-width: 599px) {
  .course-head { grid-template-columns: 110px minmax(0, 1fr); }
  .course-head .body { padding: 12px 14px; }
  .course-head h2 { font-size: 21px; }
  .course-lab { padding: 4px 12px 0; }
  .course-card p.go { padding: 14px 12px 16px; }
}
ul.teach { margin: 4px 0 4px; padding: 0 0 0 18px; color: var(--dim); font-size: 14px; }
ul.teach li { color: var(--dim); margin: 3px 0; }
ul.teach li::marker { color: var(--teal); }
.meter { height: 6px; border-radius: 999px; background: var(--sunken);
         overflow: hidden; margin: 2px 0 6px; }
.meter span { display: block; height: 100%; border-radius: 999px;
              background: linear-gradient(90deg, var(--accent), var(--teal)); }
.button { display: inline-block; padding: 8px 15px; border-radius: 999px;
          background: var(--accent); color: var(--bg); font-weight: 600;
          text-decoration: none; margin-right: 10px; }
.button:hover { filter: brightness(1.08); text-decoration: none; }

/* --- the front page, below the course card --- */
.hero.home h1 { max-width: 15em; }
.hero.home .lede { max-width: 36em; }
.cta { display: flex; flex-wrap: wrap; align-items: center; gap: 10px 18px; margin: 22px 0 0; }
.cta .button { margin-right: 4px; padding: 10px 18px; font-size: 16px; }
.real-arm { margin-top: 48px; }
.real-arm.with-shot { display: grid; grid-template-columns: minmax(0, 1fr) minmax(0, 1fr);
                      gap: 0 28px; align-items: start; }
.real-arm.with-shot h2 { grid-column: 1 / -1; }
.arm-shot { margin: 4px 0 0; }
.arm-shot img, .arm-shot video { display: block; width: 100%; height: auto; border-radius: 12px;
                                 border: 1px solid var(--line); background: var(--sunken); }
.arm-shot figcaption { color: var(--dim); font-size: 13.5px; margin-top: 8px; }
.status > p:first-child { margin-top: 0; }
/* Dated lines, each on its own tint: no rules between them (DESIGN.md
   rule 33). */
ul.arm-status { list-style: none; padding: 0; margin: 12px 0; display: grid; gap: 4px; }
ul.arm-status li { display: grid; grid-template-columns: 24px minmax(0, 1fr) auto; gap: 10px;
                   align-items: baseline; padding: 9px 12px 9px 4px; border-radius: 10px;
                   background: var(--panel); font-size: 15px; }
ul.arm-status a { color: var(--ink); text-decoration: none; }
ul.arm-status a:hover { color: var(--accent); text-decoration: underline; }
ul.arm-status .mark { font-weight: 700; text-align: center; }
ul.arm-status .ok .mark { color: var(--good); }
ul.arm-status .no .mark { color: var(--bad); }
ul.arm-status time { font: 12px/1.5 var(--mono); color: var(--dim); white-space: nowrap; }
.real-arm .pick { color: var(--dim); font-size: 14px; }
ol.seasons, .tiles { display: grid; grid-template-columns: repeat(auto-fit, minmax(220px, 1fr));
                     gap: 12px; list-style: none; padding: 0; margin: 14px 0; }
ol.seasons li, .tile { border: 1px solid var(--line); border-radius: 12px; background: var(--panel);
                       padding: 14px 16px; display: flex; flex-direction: column; gap: 4px; }
ol.seasons li.now { border-color: color-mix(in srgb, var(--accent) 45%, var(--line)); }
ol.seasons li .eyebrow, .tile .eyebrow { margin: 0; }
ol.seasons li.planned .eyebrow { color: var(--teal); }
ol.seasons li.open .eyebrow { color: var(--dim); }
ol.seasons b, .tile b { font: 600 19px/1.3 var(--serif); }
ol.seasons b a { color: var(--ink); text-decoration: none; }
ol.seasons b a:hover { color: var(--accent); }
ol.seasons span, .tile span { color: var(--dim); font-size: 14.5px; }
.tile { color: var(--ink); text-decoration: none; transition: border-color .15s; }
.tile:hover { border-color: var(--accent); text-decoration: none; }
.tile:hover b { color: var(--accent); }
@media (max-width: 640px) {
  .real-arm.with-shot { grid-template-columns: 1fr; }
  ul.arm-status li { grid-template-columns: 20px minmax(0, 1fr); }
  ul.arm-status time { grid-column: 2; }
}

/* --- the company's pages: the front page and a page per door
   (docs/company-site.md). Cards and tints, no rules between rows; one
   accent button a screen; every state a chip (shell.css). --- */
.robot .states { display: flex; flex-wrap: wrap; align-items: center; gap: 6px 10px;
                 margin: 0 0 10px; }
.robot .states .price { margin: 0; }
.hero .state-chip { justify-self: start; margin: 0 0 6px; }
.hero.company { grid-template-columns: minmax(0, 1fr) 250px; }
.hero.company .art { grid-row: 1 / span 4; align-self: center; }
.hero.company h1 { max-width: 12em; }
.hero.company .lede { max-width: 30em; }
.hero.company .hero-shot { margin: 0; }
.hero.company .hero-shot img { display: block; width: 100%; height: auto; border-radius: 14px; }
.doors { display: grid; grid-template-columns: repeat(3, minmax(0, 1fr)); gap: 14px;
         margin: 44px 0 8px; }
@media (min-width: 1100px) {
  .wrap:not(.wide) .doors { width: min(1120px, 100vw - 64px);
                            margin-left: calc(50% - min(560px, 50vw - 32px)); }
}
.door { display: flex; flex-direction: column; align-items: flex-start; gap: 10px;
        padding: 18px 20px 16px; border-radius: 14px; background: var(--panel);
        border: 1px solid var(--line); }
.door h2 { margin: 0; font-size: 25px; }
.door .line { margin: 0; font-size: 15.5px; line-height: 1.55; }
.door ul.facts { list-style: none; padding: 0; margin: 0; display: grid; gap: 6px;
                 font-size: 14.5px; line-height: 1.5; }
.door ul.facts li { color: var(--dim); }
.door ul.facts b { color: var(--violet); font-weight: 650; }
.door .next { align-self: stretch; padding: 10px 12px; border-radius: 10px;
              background: var(--sunken); }
.door .next h3 { margin: 0 0 6px; font-size: 11px; }
.door .next ul { list-style: none; margin: 0; padding: 0; display: grid; gap: 5px; }
.door .next li { display: grid; grid-template-columns: 10px minmax(0, 1fr) auto; gap: 8px;
                 align-items: start; font-size: 13.5px; line-height: 1.45; color: var(--ink); }
.door .next svg { width: 10px; height: 10px; margin-top: 5px; color: var(--3vn-planned); }
.door .next time { font: 11.5px/1.7 var(--mono); color: var(--dim); white-space: nowrap; }
.door .go { margin: auto 0 0; padding-top: 6px; font-weight: 600; }
.door .go a { text-decoration: none; }
.door .go a:hover { text-decoration: underline; }
.loop-wrap, .proof, .contact { margin-top: 56px; }
.loop-row { display: grid; grid-template-columns: minmax(0, 420px) minmax(0, 1fr);
            gap: 16px 32px; align-items: center; }
svg.loop { display: block; width: 100%; height: auto; }
svg.loop .node rect { fill: var(--panel); stroke: var(--line); stroke-width: 1.5; }
svg.loop .node text { font: 600 16px var(--serif); fill: var(--ink); text-anchor: middle; }
svg.loop .node text.sub { font: 400 11.5px var(--sans); fill: var(--dim); }
svg.loop .arrow { fill: none; stroke: var(--dim); stroke-width: 1.6; stroke-linejoin: round; }
svg.loop .head { fill: var(--dim); }
svg.loop .say { font: 400 12.5px var(--sans); fill: var(--dim); text-anchor: middle; }
svg.loop .say.end { text-anchor: end; }
svg.loop .say.start { text-anchor: start; }
ol.loop-says { margin: 0; padding: 0 0 0 22px; display: grid; gap: 8px; font-size: 15px; }
ol.loop-says li::marker { color: var(--violet); font: 600 13px var(--mono); }
.proof .open-links { color: var(--dim); font-size: 14.5px; }
.contact { padding: 4px 26px 10px; border-radius: 16px; background: var(--panel);
           border: 1px solid var(--line); }
.contact ul { padding-left: 20px; }
.contact li { margin: 4px 0; }
.contact a[href^="mailto:"] { font-weight: 600; }
ul.offers { list-style: none; padding: 0; margin: 14px 0; display: grid; gap: 6px; }
ul.offers li { display: flex; flex-wrap: wrap; align-items: center; gap: 4px 12px;
               padding: 10px 14px; border-radius: 10px; background: var(--panel); }
ul.offers li b { font-weight: 600; }
ul.offers li > span:not(.state-chip) { flex-basis: 100%; color: var(--dim); font-size: 14.5px; }
.app { margin-top: 34px; }
.app h2 { margin: 0 0 8px; }
.app .stats { margin: 18px 0 8px; }
.stat b.day { font-size: 21px; line-height: 1.5; white-space: nowrap; }
ol.phases { list-style: none; padding: 0; margin: 16px 0; display: grid; gap: 12px;
           grid-template-columns: repeat(2, minmax(0, 1fr)); }
ol.phases li { position: relative; padding: 16px 18px 4px 60px; border-radius: 12px;
              background: var(--panel); border: 1px solid var(--line); }
ol.phases .n { position: absolute; left: 16px; top: 15px; width: 30px; height: 30px;
              border-radius: 50%; display: grid; place-items: center;
              font: 600 14px var(--mono); color: var(--violet); background: var(--sunken); }
ol.phases b { display: block; font: 600 20px/1.3 var(--serif); margin: 0 0 6px; }
ol.phases p { margin: 10px 0; font-size: 15px; }
@media (max-width: 899px) {
  .doors { grid-template-columns: 1fr; }
}
@media (max-width: 760px) {
  .loop-row { grid-template-columns: 1fr; }
  svg.loop { max-width: 420px; }
  ol.phases { grid-template-columns: 1fr; }
  .contact { padding: 2px 18px 8px; }
  /* a name under its chip, every time: beside it only when it fits read
     as two layouts in one list */
  ul.offers li > b { flex-basis: 100%; }
}

/* --- anatomy of a lesson --- */
ol.anatomy { list-style: none; padding: 0; margin: 18px 0;
             display: grid; grid-template-columns: repeat(auto-fit, minmax(240px, 1fr));
             gap: 10px; counter-reset: part; }
ol.anatomy li { counter-increment: part; border: 1px solid var(--line); border-radius: 10px;
                background: var(--panel); padding: 12px 14px 12px 48px; position: relative;
                font-size: 14.5px; color: var(--dim); }
ol.anatomy li::before {
  content: counter(part, decimal-leading-zero); position: absolute; left: 14px; top: 12px;
  font: 600 13px/1.7 var(--mono); color: var(--violet);
}
ol.anatomy b { display: block; color: var(--ink); font: 600 16px/1.4 var(--serif); }
ol.anatomy.six { grid-template-columns: repeat(3, minmax(0, 1fr)); gap: 8px; }
ol.anatomy.six li { font-size: 13.5px; padding: 10px 12px 10px 42px; }
ol.anatomy.six li::before { left: 12px; top: 10px; }
ol.anatomy.six b { font-size: 15px; }
@media (max-width: 599px) { ol.anatomy.six { grid-template-columns: 1fr 1fr; } }

/* --- the ladder --- */
.stats { display: grid; grid-template-columns: repeat(auto-fit, minmax(150px, 1fr));
         gap: 10px; margin: 22px 0 8px; }
.stat { background: var(--panel); border: 1px solid var(--line); border-radius: 10px;
        padding: 12px 15px; }
.stat b { display: block; font: 600 27px/1.15 var(--serif); }
.stat span { color: var(--dim); font-size: 13px; }
.ladder { position: relative; margin: 24px 0 8px; }
.ladder::before {
  content: ""; position: absolute; left: 23px; top: 24px; bottom: 40px; width: 2px;
  background: linear-gradient(var(--accent), var(--violet) 55%, var(--teal)); opacity: .4;
}
.stage { display: grid; grid-template-columns: 48px minmax(0, 1fr); gap: 0 16px;
         margin: 0 0 20px; position: relative; }
.stage .num {
  width: 48px; height: 48px; border-radius: 50%; display: flex; align-items: center;
  justify-content: center; background: var(--bg); border: 2px solid currentColor;
  font: 600 19px/1 var(--serif); color: var(--accent); position: relative;
}
.stage:nth-child(3n+2) .num { color: var(--violet); }
.stage:nth-child(3n) .num { color: var(--teal); }
.stage .card { border: 1px solid var(--line); border-radius: 12px; background: var(--panel);
               overflow: hidden; }
.stage header { display: flex; align-items: baseline; gap: 2px 12px; flex-wrap: wrap;
                padding: 14px 18px 0; }
.stage .n { color: var(--dim); font: 600 11.5px/1.5 var(--mono); letter-spacing: .12em;
            text-transform: uppercase; width: 100%; }
.stage h2 { margin: 0; font-size: 22px; }
.stage h2 a { color: var(--ink); text-decoration: none; }
.stage h2 a:hover { color: var(--accent); }
.price { margin-left: auto; font: 500 12px/1.6 var(--mono); padding: 1px 10px;
         white-space: nowrap; border-radius: 999px; border: 1px solid var(--line);
         color: var(--dim); }
h1 .price { display: inline-block; vertical-align: middle; font-weight: 500;
            margin-left: 6px; }
.price.free { color: var(--good); border-color: color-mix(in srgb, var(--good) 45%, var(--line)); }
.price.paid { color: var(--warn); border-color: color-mix(in srgb, var(--warn) 45%, var(--line)); }
.stage .blurb { padding: 8px 18px 0; color: var(--dim); font-size: 15px; margin: 0; }
.stage .facts { padding: 6px 18px 0; color: var(--dim); font: 12px/1.6 var(--mono); }
.stage ol { margin: 10px 0 0; padding: 10px 18px 14px 44px; border-top: 1px dashed var(--line); }
.stage li { margin: 5px 0; }
.stage ol a { color: var(--ink);
              text-decoration-color: color-mix(in srgb, var(--ink) 25%, transparent); }
.stage ol a:hover { color: var(--accent); text-decoration-color: currentColor; }
.stage ol li::marker { color: var(--dim); font: 12px var(--mono); }
.mins { color: var(--dim); font: 12px var(--mono); margin-left: 8px; white-space: nowrap; }
.stage li.proj { list-style: none; margin-left: -22px; margin-top: 10px; }
.stage li.proj::before { content: "\\25C6  "; color: var(--warn); }
.obj { color: var(--dim); font-size: 13.5px; display: block; }

/* --- a lesson --- */
.dots { display: inline-flex; gap: 4px; margin-left: 10px; vertical-align: 1px; }
.dots i { width: 7px; height: 7px; border-radius: 50%; background: var(--line); }
.dots i.past { background: color-mix(in srgb, var(--violet) 55%, var(--line)); }
.dots i.here { background: var(--violet); box-shadow: 0 0 0 3px color-mix(in srgb, var(--violet) 25%, transparent); }
.objective { font: 20px/1.45 var(--serif); color: var(--ink); margin: 0 0 18px; }
.objective b { display: block; font: 600 11.5px/1.6 var(--mono); color: var(--dim);
               text-transform: uppercase; letter-spacing: .12em; margin-bottom: 2px; }
.check {
  background: color-mix(in srgb, var(--good) 8%, var(--panel));
  border: 1px solid color-mix(in srgb, var(--good) 35%, var(--line));
  border-radius: 10px; padding: 14px 18px 14px 52px; margin: 26px 0;
  font-size: 15.5px; position: relative;
}
.check::before {
  content: "\\2713"; position: absolute; left: 17px; top: 15px; width: 22px; height: 22px;
  border-radius: 50%; background: var(--good); color: var(--bg); text-align: center;
  font: 700 13px/22px var(--sans);
}
.check strong { color: var(--good); }
ol.steps { counter-reset: step; list-style: none; padding: 0; margin: 0; }
ol.steps > li { counter-increment: step; position: relative; padding-left: 46px;
                margin: 0 0 22px; }
ol.steps > li::before {
  content: counter(step); position: absolute; left: 0; top: 0; z-index: 1;
  width: 28px; height: 28px; border-radius: 50%; text-align: center;
  font: 600 13px/28px var(--mono); background: var(--accent); color: var(--bg);
}
ol.steps > li:not(:last-child)::after {
  content: ""; position: absolute; left: 13px; top: 32px; bottom: -18px; width: 2px;
  background: var(--line);
}
ol.steps p { margin: 0 0 8px; }
ol.steps pre { margin: 6px 0 8px; }
.expect { color: var(--dim); font-size: 14.5px; }
.expect b { color: var(--good); font-weight: 600; }
.pitfall { border: 1px solid var(--line); border-left: 3px solid var(--bad);
           border-radius: 10px; margin: 12px 0; padding: 12px 16px; background: var(--panel); }
.pitfall p { margin: 4px 0; font-size: 15px; }
.pitfall .sym { color: var(--bad); font-weight: 600; }
.pitfall b { color: var(--dim); font: 600 11.5px/1.6 var(--mono); text-transform: uppercase;
             letter-spacing: .1em; margin-right: 4px; }
dl.terms { margin: 10px 0; }
dl.terms dt { font: 600 17px/1.4 var(--serif); margin-top: 14px; }
dl.terms dd { margin: 2px 0 0 0; color: var(--dim); font-size: 15px; }
.stretch { border: 1px dashed color-mix(in srgb, var(--violet) 50%, var(--line));
           border-radius: 10px; padding: 12px 18px; }
/* The bonus: stories, "When it goes wrong" to "Stretch", in a panel of
   its own under the lesson, so the lesson's own path visibly ends at its
   checkpoint. Inside, each part is a level: a strip of tiles to pick
   from, and a "Level cleared" toggle at the end of each (bonus.js). */
.bonus, .level-map { --lv: var(--violet); --story: var(--teal); }
.bonus { margin: 52px 0 0; padding: 22px 26px 26px; border-radius: 22px;
         background: color-mix(in srgb, var(--lv) 5%, var(--sunken));
         border: 1px solid color-mix(in srgb, var(--lv) 22%, var(--line)); }
.bonus-head { display: flex; flex-wrap: wrap; align-items: center; gap: 6px 14px; }
.bonus-tag { display: inline-block; margin: 0; padding: 2px 12px; border-radius: 999px;
             font: 600 11.5px/1.7 var(--mono); letter-spacing: .12em; text-transform: uppercase;
             color: var(--lv); background: color-mix(in srgb, var(--lv) 12%, var(--panel));
             border: 1px solid color-mix(in srgb, var(--lv) 30%, var(--line)); }
.bonus-score { margin: 0 0 0 auto; font: 12.5px/1.7 var(--mono); color: var(--dim); }
.bonus-score b { color: var(--lv); font-size: 15px; }
.bonus-lede { margin: 8px 0 0; color: var(--dim); font-size: 14.5px; }
.bonus.all-cleared .bonus-tag::after { content: " \\2713"; }

/* The level-select strip: numbered tiles, an icon, a name, a size. */
ol.levels { list-style: none; margin: 18px 0 6px; padding: 0; display: grid; gap: 10px;
            grid-template-columns: repeat(auto-fill, minmax(124px, 1fr)); }
.level { position: relative; display: flex; flex-direction: column; align-items: flex-start;
         gap: 4px; height: 100%; padding: 16px 12px 12px; border-radius: 14px;
         text-decoration: none; color: var(--ink); background: var(--panel);
         border: 1px solid color-mix(in srgb, var(--lv) 25%, var(--line));
         box-shadow: 0 2px 0 color-mix(in srgb, var(--lv) 22%, var(--line));
         transition: transform .12s, box-shadow .12s, border-color .12s; }
.level:hover { transform: translateY(-2px); border-color: var(--lv);
               box-shadow: 0 4px 0 color-mix(in srgb, var(--lv) 40%, var(--line)); }
.level:focus-visible, .waypoint > a:focus-visible, .clear-btn:focus-visible {
  outline: 3px solid var(--accent); outline-offset: 3px; }
.level .lv-num { position: absolute; top: -9px; left: 12px; min-width: 20px; height: 20px;
                 padding: 0 6px; border-radius: 999px; font: 600 11px/20px var(--mono);
                 text-align: center; color: var(--bg); background: var(--lv); }
.lv-icon { width: 26px; height: 26px; fill: none; stroke: currentColor; stroke-width: 1.8;
           stroke-linecap: round; stroke-linejoin: round; flex: none; }
.level .lv-icon { color: var(--lv); width: 32px; height: 32px; padding: 5px; margin-bottom: 4px;
                  border-radius: 10px; background: color-mix(in srgb, var(--lv) 10%, var(--sunken)); }
.level .lv-name { font-weight: 600; font-size: 14.5px; line-height: 1.3; }
.level .lv-meta { font: 11.5px/1.4 var(--mono); color: var(--dim); }
.level .lv-state { position: absolute; top: 8px; right: 8px; width: 16px; height: 16px;
                   border-radius: 50%; border: 1.5px dashed color-mix(in srgb, var(--lv) 45%, var(--line)); }
.level.is-cleared { border-color: color-mix(in srgb, var(--good) 55%, var(--line));
                    box-shadow: 0 2px 0 color-mix(in srgb, var(--good) 40%, var(--line)); }
.level.is-cleared .lv-state { border: 0; background: var(--good); }
.level.is-cleared .lv-state::after { content: "\\2713"; display: block; text-align: center;
                                     font: 700 11px/16px var(--sans); color: var(--bg); }
ol.levels > li:has(.is-story) { grid-column: span 2; }
.level.is-story { --lv: var(--story);
                  background: color-mix(in srgb, var(--story) 7%, var(--panel)); }

/* Each level, and its "Level cleared" toggle. */
.level-part { scroll-margin-top: 16px; }
.level-part > h2, .bonus > .level-part:first-of-type > h2 { margin-top: 34px; }
.lv-clear { margin: 16px 0 0; }
.clear-btn { display: inline-flex; align-items: center; gap: 8px; min-height: 36px;
             padding: 4px 14px 4px 10px; border-radius: 999px; cursor: pointer;
             font: 600 13px/1.2 var(--sans); color: var(--ink); background: var(--panel);
             border: 1px solid color-mix(in srgb, var(--lv) 35%, var(--line)); }
.clear-btn:hover { border-color: var(--lv); }
.clear-btn .box { width: 18px; height: 18px; border-radius: 5px;
                  border: 1.5px solid color-mix(in srgb, var(--lv) 60%, var(--line)); }
.clear-btn[aria-pressed="true"] { border-color: color-mix(in srgb, var(--good) 60%, var(--line));
                                  background: color-mix(in srgb, var(--good) 10%, var(--panel)); }
.clear-btn[aria-pressed="true"] .box { border-color: var(--good); background: var(--good); }
.clear-btn[aria-pressed="true"] .box::after { content: "\\2713"; display: block; text-align: center;
                                              font: 700 12px/15px var(--sans); color: var(--bg); }

/* A bonus story: a finding from the real arm, with its numbers. */
.level-part.story { --lv: var(--story); margin-top: 26px; padding: 4px 22px 20px;
                    border-radius: 16px; background: var(--panel);
                    border: 1px solid color-mix(in srgb, var(--story) 35%, var(--line));
                    border-top: 4px solid var(--story); }
.story-kicker { margin: 16px 0 0; font: 600 11.5px/1.6 var(--mono); letter-spacing: .12em;
                text-transform: uppercase; color: var(--story); }
.level-part.story > h2 { margin-top: 6px; }
.story-dek { font-family: var(--serif); font-size: 18.5px; line-height: 1.5; color: var(--ink); }
.story-data { margin: 22px 0; }
.story-data table { margin: 0; font-variant-numeric: tabular-nums; }
.story-data figcaption { color: var(--dim); font-size: 14px; margin-top: 8px; }
.story-data td.has-bar { min-width: 150px; }
.story-data .bar { display: inline-block; vertical-align: middle; width: 90px; height: 10px;
                   margin-right: 8px; border-radius: 999px;
                   background: color-mix(in srgb, var(--story) 12%, var(--sunken)); overflow: hidden; }
.story-data .bar i { display: block; height: 100%; border-radius: inherit; background: var(--story); }
.story-source { color: var(--dim); font-size: 14px; }

/* The stage's level map: each lesson a waypoint on a dotted chart,
   its levels as pips, a seal when all are cleared. */
.level-map { margin: 56px 0 0; }
.level-map h2 { margin-top: 12px; }
.level-map .meter { height: 8px; margin: 14px 0 0; border-radius: 999px; overflow: hidden;
                    background: color-mix(in srgb, var(--lv) 12%, var(--sunken)); }
.level-map .meter i { display: block; height: 100%; width: 0; background: var(--lv);
                      border-radius: inherit; transition: width .3s; }
ol.map { list-style: none; margin: 18px 0 0; padding: 22px; border-radius: 22px;
         display: grid; gap: 22px 16px; grid-template-columns: repeat(auto-fill, minmax(190px, 1fr));
         counter-reset: wp; border: 1px solid color-mix(in srgb, var(--lv) 22%, var(--line));
         background-color: color-mix(in srgb, var(--lv) 4%, var(--sunken));
         background-image: radial-gradient(color-mix(in srgb, var(--lv) 28%, transparent) 1px,
                                           transparent 1.4px);
         background-size: 16px 16px; }
.waypoint { position: relative; display: flex; flex-direction: column; border-radius: 16px;
            background: var(--panel); border: 1px solid var(--line);
            box-shadow: 0 3px 0 color-mix(in srgb, var(--lv) 18%, var(--line)); }
.waypoint > a { display: flex; flex-direction: column; gap: 4px; flex: 1;
                padding: 18px 16px 8px; border-radius: 16px 16px 0 0;
                color: var(--ink); text-decoration: none; }
.waypoint > a:hover .wp-title { color: var(--lv); text-decoration: underline;
                                text-decoration-thickness: 1px; text-underline-offset: 3px; }
.wp-num { position: absolute; top: -12px; left: 14px; width: 26px; height: 26px; border-radius: 50%;
          font: 600 12.5px/26px var(--mono); text-align: center; color: var(--bg); background: var(--lv);
          box-shadow: 0 0 0 4px color-mix(in srgb, var(--lv) 4%, var(--sunken)); }
.wp-title { font: 600 16px/1.3 var(--serif); }
.wp-meta { display: flex; align-items: center; gap: 6px; font: 11.5px/1.5 var(--mono); color: var(--dim); }
.wp-story { align-self: flex-start; padding: 0 8px; border-radius: 999px;
            font: 600 10.5px/1.7 var(--mono); letter-spacing: .08em; text-transform: uppercase;
            color: var(--story); border: 1px solid color-mix(in srgb, var(--story) 45%, var(--line)); }
ul.pips { list-style: none; margin: 0; padding: 4px 16px 14px; display: flex; flex-wrap: wrap; gap: 6px; }
.pip { width: 28px; height: 28px; display: grid; place-items: center; border-radius: 9px;
       color: var(--dim); border: 1.5px dashed color-mix(in srgb, var(--lv) 40%, var(--line)); }
.pip .lv-icon { width: 16px; height: 16px; }
.pip.is-story { --lv: var(--story); color: var(--story); }
.pip.is-cleared { border-style: solid; border-color: var(--good); color: var(--bg);
                  background: var(--good); }
.wp-seal { display: none; position: absolute; top: -10px; right: -8px; width: 26px; height: 26px;
           border-radius: 50%; text-align: center; font: 700 13px/26px var(--sans);
           color: var(--bg); background: var(--good); transform: rotate(-8deg);
           box-shadow: 0 0 0 3px var(--panel); }
.waypoint.is-cleared { border-color: color-mix(in srgb, var(--good) 55%, var(--line)); }
.waypoint.is-cleared .wp-seal { display: block; }
.waypoint.is-started .wp-num { background: color-mix(in srgb, var(--good) 70%, var(--lv)); }
.waypoint.is-locked { padding: 18px 16px 14px; gap: 4px; background: transparent; box-shadow: none;
                      border: 1.5px dashed var(--line); color: var(--dim); }
.waypoint.is-locked .wp-num { background: var(--line); color: var(--dim); }
.waypoint.is-locked .wp-title { color: var(--dim); }
.waypoint.is-locked .lv-icon { width: 14px; height: 14px; }
@media (prefers-reduced-motion: reduce) {
  .level, .level-map .meter i { transition: none; }
  .level:hover { transform: none; }
}
@media (max-width: 600px) {
  .bonus { padding: 18px 16px 20px; border-radius: 18px; }
  ol.levels { grid-template-columns: 1fr 1fr; gap: 14px 8px; }
  .level { padding: 14px 10px 10px; }
  .level-part.story { padding: 2px 14px 16px; }
  ol.map { padding: 20px 12px 14px; grid-template-columns: 1fr; gap: 20px; }
  .bonus-score { margin-left: 0; }
}
/* Figures: a file as an editor shows it, a folder as its explorer does,
   or a screenshot. */
.fig { margin: 26px 0; }
.fig figcaption { color: var(--dim); font-size: 14px; margin-top: 8px; }
.fig-shot img { display: block; width: 100%; height: auto; border-radius: 12px;
                border: 1px solid var(--line); background: var(--sunken); }
.fig .panes { display: grid; gap: 12px; grid-template-columns: repeat(auto-fit, minmax(260px, 1fr)); }
.fig .pane { border: 1px solid var(--line); border-radius: 12px; overflow: hidden;
             background: var(--panel); min-width: 0; }
.fig .pane.dark { background: var(--term); border-color: color-mix(in srgb, var(--term) 70%, var(--line)); }
.fig .bar { display: flex; align-items: center; gap: 6px; padding: 8px 12px;
            background: var(--sunken); border-bottom: 1px solid var(--line);
            font: 12px/1.4 var(--mono); color: var(--dim); }
.fig .pane.dark .bar { background: color-mix(in srgb, var(--term) 85%, #fff);
                       border-color: transparent; color: color-mix(in srgb, var(--term-ink) 70%, transparent); }
.fig .bar i { width: 10px; height: 10px; border-radius: 50%; background: var(--line); flex: none; }
.fig .pane.dark .bar i { background: color-mix(in srgb, var(--term-ink) 25%, transparent); }
.fig .bar span { margin-left: 6px; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
pre.listing { margin: 0; border: 0; border-radius: 0; padding: 12px 14px 14px 0;
              counter-reset: ln; }
pre.listing code { font-size: 13px; line-height: 1.6; }
pre.listing .ln { display: block; counter-increment: ln; padding-left: 3.4em; position: relative; min-height: 1.6em;
                  white-space: pre; }
pre.listing .ln::before { content: counter(ln); position: absolute; left: 0; width: 2.4em;
                          text-align: right; color: color-mix(in srgb, var(--term-ink) 35%, transparent);
                          user-select: none; }
pre.listing .c { color: color-mix(in srgb, var(--term-ink) 52%, transparent); font-style: italic; }
pre.listing .k { color: #7dd3fc; font-weight: 600; }
ul.tree { list-style: none; margin: 0; padding: 8px 0 10px; font: 13px/1.5 var(--mono); }
ul.tree li { position: relative; padding: 3px 12px 3px calc(34px + var(--d, 0) * 18px); }
ul.tree li:hover { background: color-mix(in srgb, var(--accent) 6%, transparent); }
ul.tree li::before { content: ""; position: absolute; top: 8px; left: calc(14px + var(--d, 0) * 18px);
                     width: 13px; height: 11px; border-radius: 2px; }
ul.tree li.dir::before { background: color-mix(in srgb, var(--warn) 55%, var(--panel));
                         box-shadow: inset 0 2px 0 color-mix(in srgb, var(--warn) 75%, var(--panel)); }
ul.tree li.file::before { width: 10px; height: 12px; top: 7px; margin-left: 1px;
                          border: 1.5px solid color-mix(in srgb, var(--dim) 70%, transparent); }
ul.tree .nm { color: var(--ink); overflow-wrap: anywhere; margin-right: 6px; }
ul.tree li.dir > .nm { font-weight: 600; }
ul.tree .tag { display: inline-block; font-size: 10.5px; line-height: 1.6; padding: 0 7px; border-radius: 999px;
               border: 1px solid var(--line); color: var(--dim); white-space: nowrap; }
ul.tree .t-bind { color: var(--teal); border-color: color-mix(in srgb, var(--teal) 45%, var(--line)); }
ul.tree .t-volume { color: var(--violet); border-color: color-mix(in srgb, var(--violet) 45%, var(--line)); }
ul.tree .t-image { color: var(--accent); border-color: color-mix(in srgb, var(--accent) 45%, var(--line)); }
ul.tree .t-ignored, ul.tree .t-fetched { color: var(--warn); border-color: color-mix(in srgb, var(--warn) 45%, var(--line)); }
ul.tree .t-link { color: var(--good); border-color: color-mix(in srgb, var(--good) 45%, var(--line)); }
ul.tree .tnote { display: block; color: var(--dim); font: 12.5px/1.45 var(--sans); margin-top: 1px; }
.pager { display: grid; grid-template-columns: 1fr 1fr; gap: 12px; margin-top: 44px; }
.pager a, .pager span { display: block; border: 1px solid var(--line); border-radius: 10px;
                        padding: 12px 16px; text-decoration: none; background: var(--panel);
                        font-weight: 550; }
.pager a:hover { border-color: var(--accent); }
.pager small { display: block; font: 600 11px/1.6 var(--mono); color: var(--dim);
               text-transform: uppercase; letter-spacing: .12em; }
.pager .next { text-align: right; grid-column: 2; }
.pager span { color: var(--dim); background: none; border-style: dashed; }
.pager span:empty { visibility: hidden; }
ul.checklist { list-style: none; padding-left: 0; }
ul.checklist li { padding-left: 30px; position: relative; margin: 9px 0; }
ul.checklist li::before { content: ""; position: absolute; left: 2px; top: 5px;
                          width: 15px; height: 15px; border-radius: 4px;
                          border: 2px solid var(--good); }
table.syllabus td.m { white-space: nowrap; color: var(--dim); font: 12.5px/1.9 var(--mono); }

/* --- topics --- */
ul.tags { list-style: none; display: flex; flex-wrap: wrap; gap: 6px;
          padding: 0; margin: 8px 0 0; }
ul.tags li, .stage ul.tags li { margin: 0; }
.tag { display: inline-block; font-size: 12.5px; line-height: 1.3;
       padding: 3px 10px; border: 1px solid var(--line); border-radius: 999px;
       background: var(--panel); color: var(--accent); text-decoration: none; }
.tag:hover { border-color: var(--accent); }
.tag.on { background: var(--accent); border-color: var(--accent); color: var(--bg); }
.tag .count { color: var(--dim); background: var(--sunken); border-radius: 999px;
              font: 10.5px/1.6 var(--mono); padding: 0 6px; margin-left: 6px; }
.objective + ul.tags { margin: -8px 0 18px; }
.builds { color: var(--dim); font-size: 14.5px; margin: 0 0 18px; }
ul.picks { list-style: none; padding: 0; margin: 0; }
ul.picks > li { border-bottom: 1px solid var(--line); padding: 12px 2px; }
ul.picks > li:last-child { border-bottom: 0; }
ul.picks .title { font-weight: 600; }
.why { color: var(--dim); font-size: 13.5px; display: block; margin-top: 2px; }
.quote { display: block; margin-top: 6px; padding-left: 12px; font: 15.5px/1.5 var(--serif);
         border-left: 3px solid var(--violet); color: var(--ink); }
h2.stage-head { font-size: 20px; }
h2.stage-head a { color: var(--ink); text-decoration: none; }
h2.stage-head a:hover { color: var(--accent); }
h2.stage-head .n { color: var(--dim); font: 600 11.5px var(--mono); letter-spacing: .12em;
                   text-transform: uppercase; margin-right: 8px; }

.soon { font: 500 10.5px/1.6 var(--mono); color: var(--warn); text-transform: uppercase;
        letter-spacing: .06em; border: 1px solid color-mix(in srgb, var(--warn) 45%, var(--line));
        border-radius: 999px; padding: 0 7px; margin-left: 8px; white-space: nowrap; }
button.danger { font: inherit; font-weight: 600; padding: 7px 14px; border-radius: 999px; cursor: pointer;
                border: 1px solid var(--bad); background: transparent; color: var(--bad); }

/* --- the frame: course map, page, outline ---
   Three columns on a wide screen, two on a laptop, one on a phone, where
   the map folds behind the header's Menu button (SHELL_CSS). The button
   is a checkbox's label, because opening a panel without a script takes
   one. */
.wrap.wide { max-width: 1380px; }

.frame { display: grid; grid-template-columns: 236px minmax(0, 1fr); gap: 0 40px;
         align-items: start; }
.frame > main { min-width: 0; max-width: 820px; }
.side, .toc { position: sticky; top: 16px; max-height: calc(100vh - 32px);
              overflow-y: auto; overscroll-behavior: contain; scrollbar-width: thin; }
.side { font-size: 14px; line-height: 1.4; padding: 0 4px 24px 0; }
.side a { color: var(--ink); text-decoration: none; }
.side a:hover { color: var(--accent); }
.side .home { display: block; font: 600 17px/1.3 var(--serif); }
.side .sub { margin: 3px 0 0; color: var(--dim); font: 11.5px/1.5 var(--mono); }
.side .meter { margin: 8px 0 0; height: 4px; }
.side .map-title { margin: 22px 0 6px; font: 600 11px/1.5 var(--mono); color: var(--dim);
                   text-transform: uppercase; letter-spacing: .12em; }
.side details { border: 0; border-radius: 0; background: none; padding: 0; margin: 0; }
.side details > summary { padding: 6px 0 6px 20px; font-weight: 600; font-size: 14px;
                          display: flex; gap: 8px; align-items: baseline; }
.side details > summary::before {
  content: ""; left: 3px; top: 13px; width: 6px; height: 6px; border: 0; border-radius: 0;
  border-right: 2px solid var(--dim); border-bottom: 2px solid var(--dim);
  transform: rotate(-45deg); transition: transform .15s;
}
.side details[open] > summary::before { transform: rotate(45deg); top: 11px; }
.side details[open] > summary { border-bottom: 0; margin-bottom: 0; }
.side summary:hover { color: var(--accent); }
.side summary.here { color: var(--violet); }
.side .sn { flex: none; font: 600 11px/1 var(--mono); color: var(--dim); min-width: 1.2em; }
.side summary.here .sn { color: var(--violet); }
.side ol, .side ul { list-style: none; margin: 2px 0 8px 9px; padding: 0;
                     border-left: 1px solid var(--line); }
.side li a { display: flex; gap: 8px; padding: 4px 6px 4px 12px; margin-left: -1px;
             border-left: 2px solid transparent; border-radius: 0 6px 6px 0; }
.side li a .n { flex: none; min-width: 1.3em; color: var(--dim); font: 11px/1.75 var(--mono); }
.side li a[aria-current] {
  border-left-color: var(--violet); color: var(--violet); font-weight: 600;
  background: color-mix(in srgb, var(--violet) 9%, transparent);
}
.side li a[aria-current] .n { color: var(--violet); }
.side li.planned a { color: color-mix(in srgb, var(--dim) 75%, var(--bg)); }
.side li.planned a[aria-current] { color: var(--violet); }
.side li.proj .n { color: var(--warn); }
.side ul.pick { border-left: 0; margin: 10px 0 0; display: grid; gap: 6px; }
.side ul.pick a { display: block; margin: 0; padding: 9px 12px; border: 1px solid var(--line);
                  border-radius: 10px; background: var(--panel); }
.side ul.pick a:hover { border-color: var(--accent); }
.side ul.pick b { display: block; font: 600 15px/1.3 var(--serif); }
.side ul.pick span { display: block; color: var(--dim); font: 11px/1.5 var(--mono); }
.side ul.pick .meter { margin: 6px 0 0; height: 4px; }
.side ul.pick .meter span { height: 100%; }
.side ul.pick + .sub { margin-top: 10px; }
.side ul.flat { border-left: 0; margin-left: 0; }
.side ul.flat a { padding-left: 0; border-left: 0; }
.side ul.flat a[aria-current] { background: none; }

.toc { display: none; font-size: 13.5px; line-height: 1.4; }
.toc b { display: block; margin: 0 0 8px; font: 600 11px/1.5 var(--mono); color: var(--dim);
         text-transform: uppercase; letter-spacing: .12em; }
.toc ul { list-style: none; margin: 0; padding: 0; border-left: 1px solid var(--line); }
.toc a { display: block; padding: 4px 0 4px 12px; color: var(--dim); text-decoration: none; }
.toc a:hover { color: var(--accent); }
h2[id] { scroll-margin-top: 16px; }

@media (min-width: 1240px) {
  .frame { grid-template-columns: 252px minmax(0, 1fr); gap: 0 52px; }
  .frame.has-toc { grid-template-columns: 252px minmax(0, 1fr) 188px; }
  .toc { display: block; }
}
@media (max-width: 899px) {
  .frame { display: block; }
  .side { display: none; position: static; max-height: none; overflow: visible;
          border: 1px solid var(--line); border-radius: 12px; background: var(--panel);
          padding: 14px 16px 6px; margin: -18px 0 30px; }
  #menu:checked ~ .wrap .side { display: block; }
}

@media (max-width: 640px) {
  :root { --gutter: 16px; }
  body { font-size: 16px; }
  h1 { font-size: 30px; }
  .hero h1 { font-size: 34px; }
  h2 { font-size: 22px; }
  .hero.split { grid-template-columns: 1fr; }
  .hero.split .art { grid-row: auto; grid-column: auto; max-width: 220px; order: -1; }
  .ladder::before { left: 17px; }
  .stage { grid-template-columns: 36px minmax(0, 1fr); gap: 0 10px; }
  .stage .num { width: 36px; height: 36px; font-size: 15px; }
  .stage ol { padding-left: 36px; }
  .pager { grid-template-columns: 1fr; }
  .pager .next { grid-column: 1; }
}
""" + build_lab.CARD_STYLE + family_style()

# The 3VN mark: the logo's three strokes and its dot (brand/3vn-mark.svg
# in the homepage repository), the dot recoloured to follow the theme.
MARK = (
    '<svg viewBox="0 0 260 290" aria-hidden="true">'
    '<g fill="none" stroke-width="23" stroke-linecap="round" stroke-linejoin="round">'
    '<path stroke="#2563eb" d="M23,25 C23.0,28.3 22.3,38.3 23,45 C23.7,51.7 25.3,58.3 27,65 C28.7,71.7 30.3,78.3 33,85 C35.7,91.7 39.2,98.3 43,105 C46.8,111.7 51.3,118.3 56,125 C60.7,131.7 66.0,138.3 71,145 C76.0,151.7 81.3,158.3 86,165 C90.7,171.7 94.8,178.3 99,185 C103.2,191.7 107.7,198.3 111,205 C114.3,211.7 116.7,218.7 119,225 C121.3,231.3 124.0,240.0 125,243"/>'
    '<path stroke="#14b8a6" d="M234,25 C233.8,28.3 233.5,38.3 233,45 C232.5,51.7 232.5,58.3 231,65 C229.5,71.7 226.8,78.3 224,85 C221.2,91.7 217.8,98.3 214,105 C210.2,111.7 205.5,118.3 201,125 C196.5,131.7 192.0,138.3 187,145 C182.0,151.7 175.3,158.3 171,165 C166.7,171.7 164.2,178.3 161,185 C157.8,191.7 155.3,198.3 152,205 C148.7,211.7 144.2,218.7 141,225 C137.8,231.3 134.3,240.0 133,243"/>'
    '<path stroke="#7c3aed" d="M129,15 C128.0,18.3 124.8,28.3 123,35 C121.2,41.7 118.8,48.3 118,55 C117.2,61.7 117.5,68.3 118,75 C118.5,81.7 119.5,88.3 121,95 C122.5,101.7 125.0,108.3 127,115 C129.0,121.7 131.3,128.3 133,135 C134.7,141.7 136.0,148.3 137,155 C138.0,161.7 138.7,168.3 139,175 C139.3,181.7 139.3,188.3 139,195 C138.7,201.7 138.0,208.3 137,215 C136.0,221.7 134.3,229.7 133,235 C131.7,240.3 129.7,245.0 129,247"/>'
    '</g><circle class="mark-dot" cx="128.5" cy="254" r="18.5"/></svg>')


def favicon_svg():
    """
    The tab icon: MARK alone, in a square around its strokes, with its
    dot dark on a light tab strip and light on a dark one. The query is
    the SVG's own style, so it needs no script.
    """
    head = '<svg viewBox="0 0 260 290" aria-hidden="true">'
    if not MARK.startswith(head):
        raise SystemExit('favicon_svg: MARK no longer starts with ' + head)
    looks = token_looks()
    return ('<svg xmlns="http://www.w3.org/2000/svg" viewBox="-10 0 276 276">'
            f'<style>.mark-dot {{ fill: {looks["light"]["text"]}; }} '
            '@media (prefers-color-scheme: dark) '
            f'{{ .mark-dot {{ fill: {looks["dark"]["text"]}; }} }}</style>'
            + MARK[len(head):] + '\n')


#: The shell: what every 3VN Robotics page wears, written beside the pages
#: as shell.css after the vendored tokens. The header (3VN Robotics, its
#: three doors and the lab), the footer, and the status chips. It uses the
#: house variables alone, and every rule is scoped to its own class: nothing
#: here styles a bare element. So a page that is not this site's -- the
#: chess app -- can load the same file beside its own stylesheet, with
#: data-look on <html>, and wear the same header without a clash.
SHELL_CSS = """
/* --- the shell: the header, the footer and the status chips --- */
.vh { position: absolute; width: 1px; height: 1px; margin: -1px; padding: 0;
      overflow: hidden; clip: rect(0 0 0 0); white-space: nowrap; border: 0; }
.mark-dot { fill: var(--3vn-text); }

/* The header: a band of the surface's tint, no rule under it (DESIGN.md
   rule 33). The thread across its top is the 3VN mark's three strokes,
   the logo's own colours, so it is never themed (rule 13). Every
   control in it is --control tall, so it never moves. */
header.site { --control: 34px; margin: 0 0 40px; background: var(--3vn-surface);
              color: var(--3vn-text); font: 16px/1.5 var(--3vn-font-sans); }
header.site::before { content: ""; display: block; height: 3px;
                      background: linear-gradient(90deg, #2563eb, #7c3aed 50%, #14b8a6); }
header.site .shell-row { max-width: 1380px; margin: 0 auto; padding: 14px var(--gutter, 20px) 12px;
                         display: flex; flex-wrap: wrap; align-items: center; gap: 10px 18px; }
header.site .brand { display: flex; align-items: center; min-height: var(--control); }
header.site .brand a { display: flex; align-items: center; gap: 10px; color: var(--3vn-text);
                       text-decoration: none; font: 600 19px/1.2 var(--3vn-font-serif); }
header.site .brand svg { width: 21px; height: 24px; flex: none; }

/* The doors. The one this page is under wears the accent's wash
   (rule 9: the accent marks where you are). */
header.site nav.tabs { display: flex; gap: 2px; }
header.site nav.tabs a { display: block; height: var(--control); line-height: var(--control);
                         padding: 0 12px; border-radius: 999px; color: var(--3vn-subtitle);
                         text-decoration: none; font-size: 14.5px; font-weight: 600;
                         white-space: nowrap; }
header.site nav.tabs a:hover { color: var(--3vn-text); background: var(--3vn-surface-alt); }
header.site nav.tabs a[aria-current] { color: var(--3vn-text); background: var(--3vn-accent-bg); }
header.site a:focus-visible { outline: 2px solid var(--3vn-accent); outline-offset: 2px; }

/* Menu: on a phone, opens the course map (a checkbox's label, because
   opening a panel without a script takes one). */
header.site .menu-btn { display: none; align-items: center; gap: 8px; cursor: pointer;
                        height: var(--control); padding: 0 13px; border-radius: 999px;
                        border: 1px solid var(--3vn-border); background: var(--3vn-surface);
                        color: var(--3vn-text); font-size: 14px; font-weight: 600;
                        user-select: none; }
header.site .menu-btn i, header.site .menu-btn i::before, header.site .menu-btn i::after {
  display: block; width: 14px; height: 2px; background: currentColor; border-radius: 2px; }
header.site .menu-btn i { position: relative; }
header.site .menu-btn i::before, header.site .menu-btn i::after { content: ""; position: absolute;
                                                                  left: 0; }
header.site .menu-btn i::before { top: -5px; }
header.site .menu-btn i::after { top: 5px; }
header.site .menu-btn .shut, #menu:checked ~ header.site .menu-btn .open { display: none; }
#menu:checked ~ header.site .menu-btn .shut { display: inline; }
#menu:focus-visible ~ header.site .menu-btn { outline: 2px solid var(--3vn-accent); outline-offset: 2px; }

/* The theme switch: Auto, Light, Dark. Three radios. Only theme.js can
   keep the choice from page to page, so the switch shows only where it
   ran (it sets data-theme); without it the system setting decides. */
header.site .theme { display: none; margin: 0 0 0 auto; padding: 2px; min-width: 0;
                     border: 1px solid var(--3vn-border); border-radius: 999px;
                     height: var(--control); gap: 2px; background: var(--3vn-surface); }
:root[data-theme] header.site .theme { display: inline-flex; }
header.site .theme legend { position: absolute; width: 1px; height: 1px; overflow: hidden;
                            clip: rect(0 0 0 0); white-space: nowrap; }
header.site .theme label { display: grid; place-items: center; width: calc(var(--control) - 6px);
                           border-radius: 999px; color: var(--3vn-subtitle); cursor: pointer; }
header.site .theme label:hover { color: var(--3vn-text); background: var(--3vn-surface-alt); }
header.site .theme svg { width: 16px; height: 16px; fill: none; stroke: currentColor;
                         stroke-width: 1.8; stroke-linecap: round; }
header.site .theme svg .fill { fill: currentColor; stroke: none; }
header.site .theme input:checked + label { color: var(--3vn-text); background: var(--3vn-surface-alt);
                                           box-shadow: inset 0 0 0 1px var(--3vn-border); }
header.site .theme input:focus-visible + label { outline: 2px solid var(--3vn-accent);
                                                 outline-offset: 1px; }

/* The account: Sign in with Google, or the learner's menu. Shown only by
   account.js, and only where the learner service answers. */
header.site .account[hidden] { display: none; }
header.site .account { position: relative; margin-left: 8px; display: inline-flex; }
header.site .account .signin { display: inline-flex; align-items: center; height: var(--control);
                               padding: 0 14px; border: 1px solid var(--3vn-border);
                               border-radius: 999px; background: var(--3vn-surface);
                               color: var(--3vn-text); font-size: 14px; font-weight: 600;
                               text-decoration: none; white-space: nowrap; }
header.site .account .signin:hover { border-color: var(--3vn-accent); }
header.site .account .signin .short { display: none; }
header.site .account details.acct { border: 0; padding: 0; margin: 0; background: none;
                                    box-shadow: none; }
header.site .account details.acct > summary::before { content: none; }
header.site .account details.acct[open] > summary { margin: 0; }
header.site .account details.acct > div { padding-bottom: 12px; }
header.site .account details.acct > summary {
  list-style: none; cursor: pointer; display: inline-flex; align-items: center; gap: 8px;
  height: var(--control); padding: 0 12px 0 4px; border: 1px solid var(--3vn-border);
  border-radius: 999px; background: var(--3vn-surface); font-size: 14px; color: var(--3vn-text); }
header.site .account details.acct > summary::-webkit-details-marker { display: none; }
header.site .account .avatar { display: grid; place-items: center; width: calc(var(--control) - 10px);
                               height: calc(var(--control) - 10px); border-radius: 50%;
                               background: var(--3vn-accent); color: var(--3vn-accent-text);
                               font-weight: 700; font-size: 13px; }
header.site .account .acct-menu { position: absolute; right: 0; top: calc(100% + 6px); z-index: 20;
                                  width: 260px; padding: 12px 14px; border-radius: 12px;
                                  border: 1px solid var(--3vn-border); background: var(--3vn-surface);
                                  box-shadow: var(--3vn-shadow-overlay); font-size: 14px; }
header.site .account .acct-menu p { margin: 0 0 6px; overflow-wrap: anywhere; }
header.site .account .acct-menu .sub { color: var(--3vn-subtitle); font-size: 13px; }
header.site .account .acct-menu button { font: inherit; font-weight: 600; margin: 6px 12px 0 0;
                                         padding: 5px 12px; border-radius: 999px; cursor: pointer;
                                         border: 1px solid var(--3vn-border);
                                         background: var(--3vn-surface-alt); color: var(--3vn-text); }
header.site .account .acct-menu a { font-size: 13px; color: var(--3vn-link); }

/* On a phone: two fixed rows, whatever the page has -- the brand, the
   theme and Menu, then the doors. A page without Menu leaves its cell
   empty rather than letting the rest move up. */
@media (max-width: 899px) {
  header.site .shell-row { display: grid; gap: 10px 12px; align-items: center;
                           grid-template-columns: auto minmax(0, 1fr) auto auto;
                           grid-template-areas: "brand theme account menu" "tabs tabs tabs tabs"; }
  header.site .brand { grid-area: brand; }
  header.site .theme { grid-area: theme; justify-self: end; }
  header.site .account { grid-area: account; margin-left: 0; }
  header.site .account .signin .long, header.site .account .who { display: none; }
  header.site .account .signin .short { display: inline; }
  header.site .account details.acct > summary { padding: 0 4px; }
  header.site nav.tabs { grid-area: tabs; }
  header.site .menu-btn { grid-area: menu; justify-self: end; display: inline-flex; }
}
@media (max-width: 400px) {
  /* Menu is its icon alone (the word is still read out). */
  header.site .shell-row { column-gap: 8px; }
  header.site .menu-btn { padding: 0 11px; }
  header.site .menu-btn span { position: absolute; width: 1px; height: 1px; overflow: hidden;
                               clip: rect(0 0 0 0); white-space: nowrap; }
  header.site .theme label { width: 26px; }
  header.site nav.tabs a { padding: 0 10px; }
}
@media (max-width: 360px) {
  header.site nav.tabs a { padding: 0 8px; font-size: 14px; }
  header.site .theme label { width: 22px; }
}

/* The footer: who makes it, that it is open, and how to reach us. Set
   apart by its space, not a rule (rule 33). */
footer.site { display: flex; gap: 12px; margin-top: 64px; padding-top: 22px;
              color: var(--3vn-subtitle); font: 13.5px/1.6 var(--3vn-font-sans); }
footer.site > svg { width: 16px; height: 18px; flex: none; margin-top: 3px; }
footer.site p { margin: 0; color: var(--3vn-subtitle); }
footer.site a { color: var(--3vn-link); }
footer.site b { color: var(--3vn-text); font-weight: 600; }
footer.site .meta { margin-top: 4px; font: 12px/1.6 var(--3vn-font-mono); }
@media (max-width: 640px) { footer.site { flex-direction: column; } }

/* A status chip: Live, In trials, Taking enquiries or Planned, and the
   date it took that state. Always its word and its shape (rule 7); the
   colour only reinforces them. */
.state-chip { display: inline-flex; align-items: center; gap: 6px; padding: 1px 10px 1px 8px;
              border-radius: 999px; font: 600 12.5px/1.7 var(--3vn-font-sans);
              white-space: nowrap; vertical-align: middle; align-self: flex-start;
              justify-self: start; }
.state-chip svg { width: 10px; height: 10px; flex: none; }
.state-chip time { font: 500 11.5px/1.7 var(--3vn-font-mono); color: var(--3vn-subtitle); }
.state-chip[data-state="live"] { color: var(--3vn-live); background: var(--3vn-live-bg); }
.state-chip[data-state="trials"] { color: var(--3vn-trials); background: var(--3vn-trials-bg); }
.state-chip[data-state="enquiries"] { color: var(--3vn-enquiries); background: var(--3vn-enquiries-bg); }
.state-chip[data-state="planned"] { color: var(--3vn-planned); background: var(--3vn-planned-bg); }
"""


def shell_css():
    """shell.css: the vendored tokens, then the shell."""
    return TOKENS_CSS.read_text() + SHELL_CSS


#: The doors in every page's header, and the lab: (key, label, where from
#: the site's root). The lab's is the course's, filled in by doors_html.
DOORS = (('learn', 'Learn', 'learn/index.html'), ('apps', 'Robot apps', 'apps/index.html'),
         ('solutions', 'Solutions', 'solutions/index.html'), ('lab', 'Lab', None))


def doors_html(active, root, course_id):
    """
    The header's doors, the one this page is under marked. Learn carries
    `data-tab`: NAV_JS, where it runs, points it back at the page last
    read under Learn. With it blocked, every door goes to its front page.
    """
    out = []
    for key, label, href in DOORS:
        href = href or f'{course_id}/lab.html'
        here = ' aria-current="true"' if key == active else ''
        tab = ' data-tab="learn"' if key == 'learn' else ''
        out.append(f'<a href="{root}{href}"{tab}{here}>{label}</a>')
    return ''.join(out)


#: Where to write to 3VN Robotics: one address, for a course, an app or a
#: task (docs/company-site.md, decision 6). The site is static, and its
#: CSP has form-action 'self', so there is no form.
CONTACT = '3vnsystems@gmail.com'


#: The icon an iPhone puts on its home screen (and Safari beside a
#: bookmark): MARK on the paper colour, 180 x 180, drawn from
#: favicon_svg() in headless Chrome. Copied to the site's root.
TOUCH_ICON = pathlib.Path('course') / 'media' / 'icons' / 'apple-touch-icon.png'


def _hatch(x0, x1, y, step=12, depth=9):
    """Ground hatching under a line, the way a drawing shows a fixed surface."""
    return ''.join(f'M{x},{y} l-{depth},{depth} ' for x in range(x0, x1 + 1, step))


# A line drawing of each robot, in the style of a figure in a manual. Pure
# markup coloured by the stylesheet, so it follows the theme. A robot
# without one simply gets no picture.
ROBOT_ART = {
    '3vn-arm1': (
        '<svg viewBox="0 0 240 170" role="img" aria-label="Line drawing of the '
        '3VN Arm 1 on its mobile base">'
        '<text class="lb" x="8" y="16">FIG. 1</text>'
        '<line class="gd" x1="8" y1="156" x2="232" y2="156"/>'
        '<path class="gd" d="M81.6,93.8 A25,25 0 0 1 112.5,73.8"/>'
        '<rect class="ln" x="42" y="116" width="128" height="26" rx="8"/>'
        '<rect class="ln" x="88" y="102" width="36" height="14" rx="3"/>'
        '<line class="lk" x1="106" y1="98" x2="130" y2="46"/>'
        '<line class="lk" x1="130" y1="46" x2="186" y2="64"/>'
        '<circle class="jt" cx="106" cy="98" r="7.5"/>'
        '<circle class="jt" cx="130" cy="46" r="6.5"/>'
        '<circle class="jt" cx="186" cy="64" r="5.5"/>'
        '<path class="jaw" d="M192,61 L205,56 L215,63"/>'
        '<path class="jaw" d="M192,68 L203,77 L214,77"/>'
        '<circle class="jt" cx="68" cy="144" r="11"/><circle class="hub" cx="68" cy="144" r="2.5"/>'
        '<circle class="jt" cx="144" cy="144" r="11"/><circle class="hub" cx="144" cy="144" r="2.5"/>'
        '</svg>'),
    'so101': (
        '<svg viewBox="0 0 240 170" role="img" aria-label="Line drawing of the '
        'SO-101 arm clamped to the edge of a desk">'
        '<text class="lb" x="8" y="16">FIG. 1</text>'
        f'<path class="hatch" d="{_hatch(20, 128, 146)}"/>'
        '<path class="ln" d="M8,132 H132 V146 H8"/>'
        '<path class="ln" style="fill:none" d="M112,126 H142 V154 H122"/>'
        '<line class="ln" x1="122" y1="154" x2="122" y2="160"/>'
        '<path class="gd" d="M57.4,89.7 A25,25 0 0 1 90.6,70.5"/>'
        '<rect class="ln" x="60" y="112" width="58" height="20" rx="4"/>'
        '<rect class="ln" x="70" y="100" width="26" height="12" rx="3"/>'
        '<line class="lk" x1="82" y1="94" x2="104" y2="40"/>'
        '<line class="lk" x1="104" y1="40" x2="160" y2="58"/>'
        '<line class="lk" x1="160" y1="58" x2="172" y2="62"/>'
        '<circle class="jt" cx="82" cy="94" r="7.5"/>'
        '<circle class="jt" cx="104" cy="40" r="6.5"/>'
        '<circle class="jt" cx="160" cy="58" r="5.5"/>'
        '<rect class="ln" x="171" y="55" width="12" height="15" rx="2.5"/>'
        '<path class="jaw" d="M184,58 L207,56 L212,63"/>'
        '<path class="jaw" d="M184,67 L199,79 L208,79"/>'
        '</svg>'),
}


def robot_art(robot, href=None):
    """The robot's drawing, linked to its course when `href` is given."""
    svg = ROBOT_ART.get(robot['id'])
    if not svg:
        return ''
    if href:
        return f'<a class="art" href="{href}" tabindex="-1">{svg}</a>'
    return f'<div class="art">{svg}</div>'

PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">{robots}
<meta name="color-scheme" content="light dark">
<title>{title} — 3VN Robotics</title>{head_meta}
<link rel="icon" href="{root}favicon.svg" type="image/svg+xml">
<link rel="apple-touch-icon" href="{root}apple-touch-icon.png">
<link rel="stylesheet" href="{root}shell.css?v={shell_v}">
<style>{style}</style>
<script src="{root}theme.js"></script>
<script src="{root}nav.js" defer></script>
<script src="{root}account.js" defer></script>
<script src="{root}bonus.js" defer></script>{module}{head_extra}
</head>
<body{body_class}>
{toggle}<header class="site"><div class="shell-row">
  <div class="brand"><a href="{home}">{mark}3VN Robotics</a></div>
  <nav class="tabs" aria-label="3VN Robotics">{doors}</nav>
  {theme}<div class="account" id="account" data-root="{root}" hidden></div>{menu}
</div></header>
<div class="wrap{wide}">
{body}
<footer class="site">
  {mark}
  <div><p><b>3VN Robotics</b> is part of <a href="https://3vnsystems.com/">3VN Systems</a>.
  Open source: <a href="{repo}">the code</a>, Apache 2.0.
  <a href="{root}privacy.html">Privacy</a> &middot; <a href="mailto:{contact}">Contact</a></p>
  <p class="meta">Generated from the repository's own course, documentation and records,
  including the parts that do not work yet. {meta}</p></div>
</footer>
</div>
</body>
</html>
"""


# --------------------------------------------------------------- utilities

def run(cmd, root):
    """Return trimmed stdout for `cmd`, or '' if it fails."""
    try:
        return subprocess.run(cmd, cwd=root, capture_output=True,
                              text=True, timeout=10).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ''


def render(text):
    """
    Render markdown with the extensions these docs actually use.

    Imported here rather than at module level, so `--check` runs on a
    machine with only PyYAML -- validation should not need the renderer.
    """
    import markdown
    out = markdown.markdown(
        text, extensions=['tables', 'fenced_code', 'toc', 'sane_lists'])
    refuse_active_html(out)
    return out


class _ActiveHTML(htmlparser.HTMLParser):
    """Collects markup in rendered markdown that can act rather than show."""

    #: Tags that run code, load other documents, submit data or rewrite
    #: the page's own rules. None has a use in course prose.
    TAGS = {'script', 'iframe', 'frame', 'frameset', 'object', 'embed',
            'applet', 'form', 'input', 'button', 'textarea', 'select',
            'meta', 'base', 'link', 'style'}
    URL_ATTRS = {'href', 'src', 'action', 'formaction', 'xlink:href'}
    SCHEMES = ('javascript:', 'vbscript:', 'data:')

    def __init__(self):
        super().__init__(convert_charrefs=True)
        self.found = []

    def handle_starttag(self, tag, attrs):
        if tag in self.TAGS:
            self.found.append(f'<{tag}>')
        for name, value in attrs:
            if name.startswith('on'):
                self.found.append(f'{name}= on <{tag}>')
            elif name in self.URL_ATTRS and value and re.sub(
                    r'[\s\x00-\x1f]', '', value).lower().startswith(self.SCHEMES):
                self.found.append(f'{name}="{value[:30]}" on <{tag}>')

    handle_startendtag = handle_starttag


def refuse_active_html(rendered):
    """
    Fail the build if rendered markdown carries active markup.

    Python-Markdown passes raw HTML straight through, and the course and
    docs are open to pull requests. The site's CSP (`script-src 'self'`)
    already blocks inline script, but not a meta refresh, a form posting
    elsewhere, or an element whose id shadows one of the lab's own
    controls -- and the lab can drive a real arm. Prose needs none of
    that, so refusing it at build time costs nothing and turns a review
    miss into a red CI run. Code samples are unaffected: inside a fence
    the markup is escaped text, which the parser never sees as a tag.
    """
    parser = _ActiveHTML()
    parser.feed(rendered)
    parser.close()
    if parser.found:
        raise ValueError('markdown contains active HTML, which the site does '
                         'not render: ' + ', '.join(sorted(set(parser.found))))


def inline(text):
    """Render one short markdown fragment without its wrapping <p>."""
    out = render(str(text).strip())
    if out.startswith('<p>') and out.endswith('</p>') and out.count('<p>') == 1:
        out = out[3:-4]
    return rewrite_links(out)


def esc(text):
    """Escape plain text for HTML."""
    return htmllib.escape(str(text), quote=True)


def rewrite_links(html):
    """
    Point .md links at the generated .html, and keep them relative.

    The docs cross-reference each other as `[x](viewing.md)`, which is
    right for reading them in the repository and wrong once rendered.
    """
    html = re.sub(r'href="([^"#]+?)\.md(#[^"]*)?"', r'href="\1.html\2"', html)
    html = html.replace('href="decisions/', 'href="decisions-')
    # Links up into the repo's code (src/, scripts/, cad/, the components'
    # folders) have no page here.
    html = re.sub(r'<a href="(?:(?:\.\./)?(?:src|scripts|cad|firmware|\.github)'
                  r'|\.\./(?:arm|vision|skills|lab))/[^"]*">'
                  r'(.*?)</a>', r'<code>\1</code>', html)
    # Nor does anything else outside docs/ -- THIRD_PARTY.md, deploy/.
    # Keep the text, drop the link: a dead link is worse than none.
    return re.sub(r'<a href="\.\./[^"]*">(.*?)</a>', r'\1', html)


def rebase(html, prefix):
    """
    Re-root a page's relative links for a page `prefix` deep, e.g. '../../'.

    Pages are written as if they all sat at the site root, so every helper
    can say `lesson-x.html`. The topic pages sit two directories down;
    this is what keeps that true for them without a second set of helpers.
    Absolute URLs, scheme links and in-page anchors are left alone.
    """
    if not prefix:
        return html
    return re.sub(r'(\shref=")(?![a-z][a-z0-9+.-]*:|/|#)', r'\g<1>' + prefix, html)


def doc_page(name):
    """Map a docs-relative path to the page it renders as."""
    path = pathlib.PurePosixPath(name)
    if path.parent.name == 'decisions':
        return f'decisions-{path.stem}.html'
    return f'{path.stem}.html'


def doc_label(name):
    """The human title for a doc, from the curriculum where it has one."""
    for _, items in CURRICULUM:
        for doc, label in items:
            if doc == name:
                return label
    stem = pathlib.PurePosixPath(name).stem
    if stem[:4].isdigit():
        return 'ADR-' + stem[:4] + ': ' + stem[5:].replace('-', ' ')
    return stem.replace('-', ' ').capitalize()


def slug(text):
    """A stable anchor for a glossary term."""
    return re.sub(r'[^a-z0-9]+', '-', str(text).lower()).strip('-')


def hours(minutes):
    """Say a duration the way a person would plan around it."""
    if minutes < 90:
        return f'{minutes} min'
    halves = round(minutes / 30)
    whole, half = divmod(halves, 2)
    return f'about {whole}{"½" if half else ""} hours'


# ---------------------------------------------------------------- loading

def load_course(root):
    """
    Load the curriculum from course/*.yaml, in file order.

    The curriculum is DATA, not markup in this script. Adding a lesson is
    adding a block to a YAML file; nothing here needs to know about it.
    That is the same reason the robot's dimensions live in YAML rather
    than in the xacro.
    """
    course = root / 'course'
    if not course.is_dir():
        return []
    stages = [yaml.safe_load(f.read_text()) for f in sorted(course.glob('*.yaml'))
              if f.name not in (TAGS_FILE, COURSE_FILE, pathlib.Path(build_lab.TRACES).name,
                              pathlib.Path(build_flow.FLOW).name)]
    number = 0
    for stage in stages:
        lessons = stage.get('lessons') or []
        for position, lesson in enumerate(lessons, 1):
            number += 1
            lesson['index'] = number
            lesson['position'] = position
            lesson['stage'] = stage
        if isinstance(stage.get('project'), dict):
            stage['project']['stage'] = stage
        stage['minutes'] = (
            sum(int(le.get('minutes') or 0) for le in lessons)
            + int((stage.get('project') or {}).get('minutes') or 0))
    return stages


def load_tags(root):
    """
    Load the topic vocabulary from course/tags.yaml, in file order.

    Returns None when the file is missing, which validation reports: a
    lesson's tags mean nothing without the list they are checked against.
    """
    path = root / 'course' / TAGS_FILE
    if not path.exists():
        return None
    data = yaml.safe_load(path.read_text()) or {}
    if not isinstance(data, dict):
        return []
    return data.get('tags') or []


def load_families(root):
    """
    The four topic families from course/tags.yaml: {slug: {name, accent, meaning}}.

    Which colour a topic gets is data in that file, not a table here, so a
    new topic is one edit. None when the file or the section is missing.
    """
    path = root / 'course' / TAGS_FILE
    if not path.exists():
        return None
    data = yaml.safe_load(path.read_text()) or {}
    families = data.get('families') if isinstance(data, dict) else None
    return families if isinstance(families, dict) else None


def lesson_family(lesson, vocab):
    """A lesson's family is its FIRST tag's family; None without tags."""
    tags = lesson.get('tags') or []
    return (vocab.get(tags[0]) or {}).get('family') if tags else None


def stage_family(stage, vocab):
    """
    A project's family: the most common among its stage's lessons, the
    earliest lesson's winning a tie (so the answer does not depend on
    dict or set order).
    """
    seen = [f for f in (lesson_family(le, vocab) for le in stage['lessons']) if f]
    return max(dict.fromkeys(seen), key=seen.count) if seen else None


def load_meta(root):
    """
    Load course/course.yaml: the course this site offers, and its robot.

    Returns None when the file is missing, which validation reports.
    """
    path = root / 'course' / COURSE_FILE
    if not path.exists():
        return None
    data = yaml.safe_load(path.read_text())
    return data if isinstance(data, dict) else {}


def course_view(stages, meta):
    """
    The course as a student sees it: every lesson and project marked
    ready, or planned when its steps are not written yet.
    """
    robot = meta['robot']
    view = []
    for stage in stages:
        st = dict(stage, robot=robot)
        lessons = []
        for base in stage.get('lessons') or []:
            lessons.append(dict(base, stage=st,
                                status='planned' if base.get('planned') else 'ready'))
        project = dict(stage['project'], stage=st,
                       status='planned' if stage['project'].get('planned') else 'ready')
        st.update(lessons=lessons, project=project)
        view.append(st)
    return view


def coverage(view):
    """
    (ready, total) lessons on the numbered course. Counted, never
    claimed. A side track is off that path, so it is not in the count.
    """
    lessons = [le for st in view if not is_track(st) for le in st['lessons']]
    return sum(le['status'] == 'ready' for le in lessons), len(lessons)


def make_targets(root):
    """Every target the Makefile declares."""
    makefile = root / 'Makefile'
    if not makefile.exists():
        return None
    return set(re.findall(r'^([A-Za-z0-9_.-]+)\s*:(?!=)', makefile.read_text(), re.M))


def commands_in(text):
    """Yield every `make <target>` invoked in a block of shell."""
    for line in str(text).splitlines():
        line = line.split('#', 1)[0]
        for match in re.finditer(r'(?:^|[;&|(]\s*|\s)make\s+([A-Za-z0-9_.-]+)', line):
            if '=' not in match.group(1):
                yield match.group(1)


def code_in(markdown_text):
    """
    Return only the code in a block of markdown: fenced blocks and `spans`.

    Prose is not shell. "That would make the arm heavier" mentions make;
    it does not run it.
    """
    text = str(markdown_text)
    blocks = re.findall(r'```[^\n]*\n(.*?)```', text, flags=re.S)
    spans = re.findall(r'`([^`\n]+)`', re.sub(r'```.*?```', '', text, flags=re.S))
    return '\n'.join(blocks + spans)


def doc_links(text):
    """Yield every relative .md link in a block of markdown."""
    for target in re.findall(r'\]\(([^)#\s]+\.md)(?:#[^)]*)?\)', str(text)):
        if '://' not in target:
            yield target


def plain(text):
    """
    Markdown reduced to the words a reader sees, whitespace collapsed.

    Good enough to find a quoted passage: drops emphasis and code marks
    and keeps a link's text. Needs no renderer, so `--check` can use it.
    """
    text = re.sub(r'\[([^\]]*)\]\([^)]*\)', r'\1', str(text))
    text = re.sub(r'\*+|`+', '', text)
    return ' '.join(text.split())


def lesson_text(lesson):
    """Everything a lesson page shows in prose, as plain text."""
    parts = [lesson.get('objective'), lesson.get('body'), lesson.get('checkpoint')]
    for step in lesson.get('steps') or []:
        if isinstance(step, dict):
            parts += [step.get('do'), step.get('expect')]
    for pit in lesson.get('pitfalls') or []:
        parts += [pit.get('symptom'), pit.get('cause'), pit.get('fix')]
    for concept in lesson.get('concepts') or []:
        parts += [concept.get('term'), concept.get('meaning')]
    for item in lesson.get('quiz') or []:
        parts += [item.get('q'), item.get('a')]
    exercise = lesson.get('exercise')
    if isinstance(exercise, dict):
        parts += [exercise.get('task'), exercise.get('hint'), exercise.get('answer')]
    for story in lesson.get('stories') or []:
        if isinstance(story, dict):
            parts += [story.get('title'), story.get('summary'), story.get('body')]
    return plain(' '.join(str(part) for part in parts if part))


# ------------------------------------------------------------- validation

def validate(stages, root, tags=None, meta=None, families=None):
    """
    Return every problem with the curriculum, as a list of strings.

    Empty means valid. Checks the shape of each stage, lesson and project,
    and -- more usefully -- that what a lesson points at exists: Make
    targets, docs, topic tags, the lessons it builds on, and the
    uniqueness of ids and glossary terms. A planned lesson is held to
    the same checks for everything it does carry.
    """
    errors = []
    docs = root / 'docs'
    if (docs / 'reference.md').exists():
        errors.append('docs/reference.md: reference.html is the reference\'s own '
                      'index, which would overwrite it -- rename the doc')
    targets = make_targets(root)
    # What a lab task may name: the robot's joints and poses, from its
    # profile. A checkout without the profile skips that part of the check.
    lab_facts = build_lab.lab_facts(root)
    # The code behind the lab's actions: every symbol it names must exist.
    lab_traces = build_lab.load_traces(root)
    errors.extend(build_lab.validate_traces(root, lab_traces, lab_facts))
    # Parts fitted to the real arm (the profile's `fitted:` block): their
    # form, and, with the description fetched, that the lab stops each
    # joint where the real arm stopped.
    errors.extend(build_lab.check_fitted(root, build_lab.load_profile(root)))
    # Each joint's own range, where the profile gives one: inside its servo.
    errors.extend(build_lab.validate_ranges(build_lab.load_profile(root)))
    scene_have = []  # the simulation's features so far, in stage order
    seen_ids, seen_terms = {}, {}
    order = {le.get('id'): le.get('index')
             for st in stages for le in (st.get('lessons') or [])}

    def need(where, data, fields):
        for name in fields:
            value = data.get(name)
            if value is None or value == '' or value == []:
                errors.append(f'{where}: missing `{name}`')

    def check_doc(where, name):
        if not (docs / name).exists():
            errors.append(f'{where}: links to docs/{name}, which does not exist')

    def check_shell(where, text):
        if targets is None:
            return
        for target in commands_in(text):
            if target not in targets:
                errors.append(f'{where}: runs `make {target}`, '
                              f'which the Makefile does not define')

    def check_markdown(where, text):
        for target in doc_links(text):
            name = target[3:] if target.startswith('../') else target
            if name.startswith('docs/'):
                name = name[5:]
            check_doc(where, name)

    def check_lesson_content(lwhere, lesson):
        """Everything a lesson points at."""
        for i, step in enumerate(lesson.get('steps') or [], 1):
            if not isinstance(step, dict) or not step.get('do'):
                errors.append(f'{lwhere}: step {i} has no `do`')
                continue
            check_shell(f'{lwhere} step {i}', step.get('run', ''))
            check_shell(f'{lwhere} step {i}', code_in(step.get('do', '')))
            check_markdown(f'{lwhere} step {i}', step.get('do', ''))

        for field in ('body', 'checkpoint', 'note'):
            check_markdown(lwhere, lesson.get(field, ''))
            check_shell(lwhere, code_in(lesson.get(field, '')))

        for name in lesson.get('read') or []:
            check_doc(lwhere, name)

        errors.extend(check_figures(lwhere, lesson, root))

        for i, pit in enumerate(lesson.get('pitfalls') or [], 1):
            for part in ('symptom', 'cause', 'fix'):
                if not pit.get(part):
                    errors.append(f'{lwhere}: pitfall {i} has no `{part}`')
            check_shell(f'{lwhere} pitfall {i}', code_in(pit.get('fix', '')))

        for i, item in enumerate(lesson.get('quiz') or [], 1):
            if not item.get('q') or not item.get('a'):
                errors.append(f'{lwhere}: quiz {i} needs both `q` and `a`')

        exercise = lesson.get('exercise')
        if exercise is not None and not (isinstance(exercise, dict)
                                         and exercise.get('task')):
            errors.append(f'{lwhere}: `exercise` needs a `task`')

        if str(lesson.get('id', '')).startswith(BONUS_PREFIX):
            errors.append(f'{lwhere}: a lesson id may not start with `{BONUS_PREFIX}`: '
                          f'bonus progress is kept under `{BONUS_PREFIX}<lesson id>`')
        errors.extend(check_stories(lwhere, lesson, root))
        for i, story in enumerate(lesson.get('stories') or [], 1):
            if isinstance(story, dict):
                check_markdown(f'{lwhere} story {i}', story.get('body', ''))
                check_shell(f'{lwhere} story {i}', code_in(story.get('body') or ''))

        if 'minutes' in lesson and (not isinstance(lesson['minutes'], int)
                                    or lesson['minutes'] <= 0):
            errors.append(f'{lwhere}: `minutes` must be a positive integer')

    def check_project_content(pwhere, project):
        for i, task in enumerate(project.get('tasks') or [], 1):
            text = task.get('do') if isinstance(task, dict) else task
            if not text:
                errors.append(f'{pwhere}: task {i} is empty')
            if isinstance(task, dict):
                check_shell(f'{pwhere} task {i}', task.get('run', ''))
            check_shell(f'{pwhere} task {i}', code_in(text or ''))
        for field in ('brief', 'note'):
            check_markdown(pwhere, project.get(field, ''))
        for name in project.get('read') or []:
            check_doc(pwhere, name)

    def check_retired(where, item):
        for key in RETIRED_KEYS:
            if key in item:
                errors.append(f'{where}: `{key}` is from when the course had a '
                              f'version per robot; it has one robot now, so write '
                              f'the lesson for it and remove `{key}`')
        planned = item.get('planned')
        if planned is not None and not (isinstance(planned, str) and planned.strip()):
            errors.append(f'{where}: `planned` says what the lesson is waiting '
                          f'for, as a sentence')

    if not stages:
        return ['course/: no stages found']

    known, used = {}, set()
    if tags is None:
        errors.append(f'course/{TAGS_FILE}: missing -- every lesson needs tags from it')
    if tags is not None and not isinstance(families, dict):
        errors.append(f'course/{TAGS_FILE}: no `families:` -- every topic belongs '
                      f'to one, and the family picks its colour')
        families = {}
    for fslug, fam in (families or {}).items():
        if not isinstance(fam, dict):
            errors.append(f'course/{TAGS_FILE}: family {fslug} is not name/accent/meaning')
            continue
        need(f'family {fslug}', fam, FAMILY_FIELDS)
    for i, tag in enumerate(tags or [], 1):
        if not isinstance(tag, dict):
            errors.append(f'course/{TAGS_FILE}: entry {i} is not a slug/label/description')
            continue
        twhere = f'tag {tag.get("slug", i)}'
        need(twhere, tag, TAG_FIELDS)
        name = str(tag.get('slug', ''))
        if tag.get('family') and tag['family'] not in (families or {}):
            errors.append(f'{twhere}: family {tag["family"]!r} is not one of '
                          f'{", ".join(sorted(families or {})) or "(none defined)"} '
                          f'(course/{TAGS_FILE} `families:`)')
        if name and not re.fullmatch(r'[a-z0-9]+(?:-[a-z0-9]+)*', name):
            errors.append(f'{twhere}: a slug is lower-case letters, digits and hyphens '
                          f'(it is part of a URL)')
        if name in known:
            errors.append(f'{twhere}: listed twice in course/{TAGS_FILE}')
        known[name] = tag

    # ---- the course and its robot
    if meta is None:
        errors.append(f'course/{COURSE_FILE}: missing -- it names the course and '
                      f'its robot')
    else:
        need(f'course/{COURSE_FILE}', meta, COURSE_FIELDS)
        cid = str(meta.get('id', ''))
        if cid and not re.fullmatch(r'[a-z0-9][a-z0-9-]*', cid):
            errors.append(f'course/{COURSE_FILE}: id must be lowercase letters, '
                          f'digits and dashes -- it becomes a directory and a URL')
        if cid in OLD_FOLDERS:
            errors.append(f'course/{COURSE_FILE}: id {cid!r} is an old folder that '
                          f'now redirects; pick another')
        check_markdown(f'course/{COURSE_FILE}', meta.get('summary', ''))
        robot = meta.get('robot')
        if isinstance(robot, dict):
            rwhere = f'course/{COURSE_FILE} robot'
            need(rwhere, robot, ROBOT_FIELDS)
            for field in ('summary', 'status', 'price_note'):
                check_markdown(rwhere, robot.get(field, ''))
            for name in robot.get('read') or []:
                check_doc(rwhere, name)
        elif robot is not None:
            errors.append(f'course/{COURSE_FILE}: `robot` is a mapping, not '
                          f'{type(robot).__name__}')

    # ---- the course
    expected, seen_track = 0, None
    for stage in stages:
        where = f'stage {stage.get("id", expected + 1)}'
        if stage.get('kind') not in STAGE_KINDS:
            errors.append(f'{where}: kind {stage.get("kind")!r} is not one of '
                          f'{", ".join(STAGE_KINDS)}')
        if is_track(stage):
            # Off the numbered path: after every stage, and unnumbered.
            seen_track = stage.get('id')
            need(where, stage, tuple(f for f in STAGE_FIELDS if f != 'number'))
            if 'number' in stage:
                errors.append(f'{where}: a side track is not numbered; '
                              f'remove `number`')
        else:
            expected += 1
            need(where, stage, STAGE_FIELDS)
            if seen_track:
                errors.append(f'{where}: comes after side track {seen_track}; '
                              f'side tracks go after every numbered stage')
            if stage.get('number') != expected:
                errors.append(f'{where}: numbered {stage.get("number")}, '
                              f'but it is stage {expected} in file order')
        # The simulation grows stage by stage: what this stage adds is
        # kept by every lesson after it.
        if stage.get('scene') is not None:
            errors.extend(build_lab.validate_scene(where, stage['scene']))
            adds = stage['scene'].get('adds') if isinstance(stage['scene'], dict) else None
            for name in adds if isinstance(adds, list) else []:
                if name in build_lab.FEATURES and name not in scene_have:
                    scene_have.append(name)
        price = str(stage.get('price', ''))
        if price != 'free' and not re.fullmatch(r'\$\d+', price):
            errors.append(f'{where}: price {price!r} is neither "free" nor "$N"')
        for i, outcome in enumerate(stage.get('outcomes') or []):
            if not isinstance(outcome, str):
                errors.append(f'{where}: outcome {i + 1} is not a sentence')

        for lesson in stage.get('lessons') or []:
            lid = lesson.get('id', '?')
            lwhere = f'lesson {lid}'
            need(lwhere, lesson,
                 PLANNED_FIELDS if lesson.get('planned') else LESSON_FIELDS)
            check_retired(lwhere, lesson)
            lab = lesson.get('lab')
            if lab is not None:
                # A part this lesson fits stays on the arm from here on.
                for name in build_lab.lesson_fits(lesson):
                    if name not in scene_have:
                        scene_have.append(name)
                errors.extend(build_lab.validate_lab(lwhere, lab, lab_facts, scene_have))
                errors.extend(build_lab.validate_code_refs(lwhere, lab, lab_traces, scene_have))
                # Its text is lesson text: a Make target it names must
                # exist and a doc it links must be there, like a step's.
                texts = [lab.get('brief')] if isinstance(lab, dict) else []
                lab_tasks = lab.get('tasks') if isinstance(lab, dict) else None
                for task in lab_tasks if isinstance(lab_tasks, list) else []:
                    if isinstance(task, dict):
                        texts += [task.get('do'), task.get('hint')]
                for text in texts:
                    if isinstance(text, str):
                        check_shell(f'{lwhere} lab', code_in(text))
                        check_markdown(f'{lwhere} lab', text)
            if lid in seen_ids:
                errors.append(f'{lwhere}: id also used in {seen_ids[lid]}')
            seen_ids[lid] = stage.get('id')
            if not isinstance(lesson.get('minutes'), int) or lesson['minutes'] <= 0:
                errors.append(f'{lwhere}: `minutes` must be a positive integer')

            lesson_tags = lesson.get('tags') or []
            if not isinstance(lesson_tags, list):
                errors.append(f'{lwhere}: `tags` must be a list')
                lesson_tags = []
            for tag in lesson_tags:
                if tags is not None and tag not in known:
                    errors.append(f'{lwhere}: tag {tag!r} is not in course/{TAGS_FILE} '
                                  f'(known: {", ".join(known)})')
            if len(set(map(str, lesson_tags))) != len(lesson_tags):
                errors.append(f'{lwhere}: lists the same tag twice')
            used.update(map(str, lesson_tags))

            builds_on = lesson.get('builds_on') or []
            if not isinstance(builds_on, list):
                errors.append(f'{lwhere}: `builds_on` must be a list of lesson ids')
                builds_on = []
            for dep in builds_on:
                if dep not in order:
                    errors.append(f'{lwhere}: builds on {dep!r}, which is not a lesson')
                elif order[dep] >= lesson.get('index', 0):
                    errors.append(f'{lwhere}: builds on {dep!r}, which does not come '
                                  f'before it in the syllabus')

            mentions = lesson.get('mentions') or []
            if not isinstance(mentions, list):
                errors.append(f'{lwhere}: `mentions` must be a list of tag and quote')
                mentions = []
            text = lesson_text(lesson) if mentions else ''
            for i, mention in enumerate(mentions, 1):
                mwhere = f'{lwhere} mention {i}'
                if not isinstance(mention, dict) or not mention.get('tag') \
                        or not mention.get('quote'):
                    errors.append(f'{mwhere}: needs both `tag` and `quote`')
                    continue
                tag, quote = mention['tag'], plain(mention['quote'])
                if tags is not None and tag not in known:
                    errors.append(f'{mwhere}: tag {tag!r} is not in course/{TAGS_FILE}')
                if tag in lesson_tags:
                    errors.append(f'{mwhere}: the lesson is already tagged {tag!r}')
                if len(quote.split()) < 4:
                    errors.append(f'{mwhere}: quote at least four words, so the link '
                                  f'finds the right passage')
                elif quote not in text:
                    errors.append(f'{mwhere}: quote {quote!r} is not in the lesson')

            errors.extend(build_show.validate_show(lwhere, lesson, root))
            check_lesson_content(lwhere, lesson)

            for concept in lesson.get('concepts') or []:
                term = str(concept.get('term', '')).strip()
                if not term or not concept.get('meaning'):
                    errors.append(f'{lwhere}: a concept needs `term` and `meaning`')
                    continue
                key = term.lower()
                if key in seen_terms:
                    errors.append(f'{lwhere}: glossary term {term!r} is already '
                                  f'defined by lesson {seen_terms[key]}')
                seen_terms[key] = lid

        project = stage.get('project')
        if isinstance(project, dict):
            pwhere = f'{where} project'
            need(pwhere, project,
                 ('title', 'minutes', 'brief') if project.get('planned')
                 else PROJECT_FIELDS)
            check_retired(pwhere, project)
            check_project_content(pwhere, project)

    for name in known:
        if name not in used:
            errors.append(f'tag {name}: in course/{TAGS_FILE}, but no lesson carries it')

    return errors


# ---------------------------------------------------------------- pieces

def phase_table(docs):
    """Lift the phase table straight out of roadmap.md, or return ''."""
    roadmap = docs / 'roadmap.md'
    if not roadmap.exists():
        return ''
    rows = [line for line in roadmap.read_text().splitlines()
            if re.match(r'^\|\s*\d+\s*\|', line)]
    if not rows:
        return ''
    header = '| Phase | What | Status |\n|---|---|---|\n'
    return header + '\n'.join(rows)


def stage_word(stage):
    """`kind: tier` marks the stages planned as paid; free or not, they keep the name."""
    if is_track(stage):
        return 'Side track'
    return 'Tier' if stage.get('kind') == 'tier' else 'Stage'


def is_track(stage):
    """A side track: off the numbered path, taken after it or alongside it."""
    return stage.get('kind') == 'track'


def stage_name(stage):
    """How a page names a stage: "Stage 2", "Tier 5", or "Side track"."""
    if is_track(stage):
        return stage_word(stage)
    return f'{stage_word(stage)} {stage["number"]}'


def stage_mark(stage, width=1):
    """The short mark beside a stage in a map or on the ladder: its number, or + for a track."""
    return '+' if is_track(stage) else f'{stage["number"]:0{width}d}'


def price_badge(stage):
    """The price pill shown on every stage header."""
    paid = stage.get('price', 'free') != 'free'
    label = stage['price'] + (' &#128274;' if paid else '')
    return f'<span class="price {"paid" if paid else "free"}">{label}</span>'


def tag_href(name):
    """Where a topic's page lives, from the site root."""
    return f'tags/{name}/index.html'


def tag_chips(names, vocab, current=None, counts=None):
    """
    Render tags as links to their topic pages.

    Always in the vocabulary's order, so a tag sits in the same place on
    every page. `current` marks the topic whose page this is; `counts`
    adds how many lessons carry each tag.
    """
    order = list(vocab)
    items = []
    for name in sorted(names, key=order.index):
        on = name == current
        attrs = ' class="tag on" aria-current="page"' if on else ' class="tag"'
        count = f'<span class="count">{counts[name]}</span>' if counts else ''
        items.append(f'<li><a{attrs} href="{tag_href(name)}">'
                     f'{esc(vocab[name]["label"])}{count}</a></li>')
    return f'<ul class="tags" aria-label="Topics">{"".join(items)}</ul>'


def lesson_link(lesson):
    """A lesson's title as a link."""
    return f'<a href="lesson-{lesson["id"]}.html">{esc(lesson["title"])}</a>'


def passage_href(lesson, quote):
    """
    Link to the passage a quote comes from, as a URL text fragment.

    `#:~:text=` scrolls to and highlights the passage in current Chrome,
    Edge, Safari and Firefox, with no script and no anchor to maintain.
    A browser without it opens the lesson at the top. `-`, `,` and `&`
    mean something inside a text fragment, so they are escaped too.
    """
    words = urllib.parse.quote(plain(quote), safe='').replace('-', '%2D')
    return f'lesson-{lesson["id"]}.html#:~:text={words}'


def mentioning(name, stages):
    """[(lesson, quote)] for every lesson that mentions a topic, in order."""
    return [(le, m['quote']) for st in stages for le in st['lessons']
            for m in le.get('mentions') or [] if m['tag'] == name]


def where(lesson):
    """Where a lesson sits: stage, position, length."""
    stage = lesson['stage']
    return (f'{stage_name(stage)} &middot; lesson '
            f'{lesson["position"]} &middot; {lesson["minutes"]} min')


def said(items):
    """Join a short list the way a sentence would: a, b and c."""
    items = list(items)
    return items[0] if len(items) == 1 else ', '.join(items[:-1]) + ' and ' + items[-1]


def recommend(name, stages, picks=RELATED_PICKS):
    """
    What to read alongside a topic's lessons, none of which carry the tag.

    Two lists, in this order, and the topic page says so:

      1. Every lesson the topic's lessons BUILD ON (their `builds_on`),
         in syllabus order -- the gaps a reader jumping straight to a
         topic would otherwise fall into.
      2. Up to `picks` lessons that share at least TWO topics with this
         topic's lessons -- one shared tag is too weak a link, and on a
         small topic it only ever picks the course's biggest tag. A lesson
         scores, for each of its tags, the number of this topic's lessons
         that also carry it; ties go to the lesson sharing more reference
         reading (`read`) with them, then to the earlier one.

    Lessons that only MENTION the topic are listed separately and never
    recommended as well. Returns [(lesson, [lessons that build on it])]
    and [(lesson, [the tags it shares, most shared first])].
    """
    lessons = [le for st in stages for le in st['lessons']]
    tagged = [le for le in lessons if name in le['tags']]
    inside = {le['id'] for le in tagged}
    # Listed under "Also mentioned in" already; never twice on one page.
    inside |= {le['id'] for le, _ in mentioning(name, stages)}

    needed_by = {}
    for le in tagged:
        for dep in le.get('builds_on') or []:
            if dep not in inside:
                needed_by.setdefault(dep, []).append(le)
    first = [(le, needed_by[le['id']]) for le in lessons if le['id'] in needed_by]

    together = {}
    for le in tagged:
        for tag in le['tags']:
            if tag != name:
                together[tag] = together.get(tag, 0) + 1
    reading = {doc for le in tagged for doc in le.get('read') or []}
    scored = []
    for le in lessons:
        if le['id'] in inside or le['id'] in needed_by:
            continue
        shares = [tag for tag in le['tags'] if tag in together]
        if len(shares) >= 2:
            score = sum(together[tag] for tag in shares)
            overlap = len(reading.intersection(le.get('read') or []))
            scored.append((-score, -overlap, le['index'], le))
    scored.sort(key=lambda item: item[:3])
    alongside = [(le, sorted((t for t in le['tags'] if t in together),
                             key=lambda t: -together[t]))
                 for *_, le in scored[:picks]]
    return first, alongside


def code_block(text):
    """Render a shell snippet as a fenced block."""
    return render('```bash\n' + str(text).strip() + '\n```')


#: Where a lesson's `figures:` images live, and where the site serves them
#: from inside the course's folder.
MEDIA_DIR = pathlib.Path('course') / 'media'
MEDIA_URL = 'media/'

#: A file tree's tags, `@name` after an entry: the words shown in its chip.
#: An unknown tag is shown as written, with its hyphens as spaces.
TREE_TAGS = {
    'bind': 'bind mount', 'volume': 'named volume', 'image': 'in the image',
    'ignored': 'git-ignored', 'fetched': 'fetched', 'link': 'symlink',
}


def tree_html(text):
    """
    Render a `tree:` as an editor's file explorer.

    One entry a line, indented two spaces a level; a name ending in `/`
    is a folder. After the name, two or more spaces, then an optional
    `@tag` and an optional note:

        src/            @bind    the packages you edit
          config/so101_follower.yaml
    """
    rows = []
    for raw in str(text).rstrip().splitlines():
        if not raw.strip():
            continue
        depth = (len(raw) - len(raw.lstrip(' '))) // 2
        name, *rest = re.split(r'\s{2,}', raw.strip(), maxsplit=1)
        rest = rest[0] if rest else ''
        tag = ''
        if rest.startswith('@'):
            tag, _, rest = rest[1:].partition(' ')
        note = rest.strip()
        kind = 'dir' if name.endswith('/') else 'file'
        chip = (f'<span class="tag t-{esc(tag)}">{esc(TREE_TAGS.get(tag, tag.replace("-", " ")))}</span>'
                if tag else '')
        rows.append(f'<li class="{kind}" style="--d:{depth}"><span class="nm">{esc(name)}</span>'
                    f'{chip}{f"<span class=tnote>{inline(note)}</span>" if note else ""}</li>')
    return f'<ul class="tree">{"".join(rows)}</ul>'


def listing_html(text):
    """
    Render a `code:` as an editor shows a file: numbered lines, comments
    dimmed and each line's leading keyword (FROM, RUN, ...) marked.
    """
    lines = []
    for line in str(text).rstrip('\n').splitlines():
        stripped = line.lstrip()
        if stripped.startswith('#'):
            body = f'<span class="c">{esc(line)}</span>'
        else:
            match = re.match(r'^(\s*)([A-Z][A-Z_]+)(\b.*)$', line)
            body = (f'{esc(match.group(1))}<span class="k">{esc(match.group(2))}</span>'
                    f'{esc(match.group(3))}' if match else esc(line))
        lines.append(f'<span class="ln">{body}</span>')
    # Block spans, so no newline between them: it would double every line.
    return f'<pre class="listing"><code>{"".join(lines)}</code></pre>'


def figure_panes(figure):
    """A figure's panes: its `panes:` list, or the figure itself as one."""
    return figure.get('panes') or [figure]


def figures_html(item):
    """
    A lesson's `figures:`: a file as an editor shows it (`code`), a
    folder as its explorer shows it (`tree`), or a screenshot (`image`,
    a file in course/media/). Panes in one figure sit side by side.
    """
    out = []
    for figure in item.get('figures') or []:
        if figure.get('image'):
            inner = (f'<img src="{MEDIA_URL}{esc(figure["image"])}" alt="{esc(figure["alt"])}" '
                     f'loading="lazy" decoding="async">')
            cls = 'fig fig-shot'
        else:
            panes = []
            for pane in figure_panes(figure):
                content = tree_html(pane['tree']) if pane.get('tree') else listing_html(pane['code'])
                panes.append(f'<div class="pane{" dark" if pane.get("code") else ""}">'
                             f'<div class="bar"><i></i><i></i><i></i>'
                             f'<span>{esc(pane.get("label", ""))}</span></div>{content}</div>')
            inner = f'<div class="panes">{"".join(panes)}</div>'
            cls = 'fig fig-panes'
        cap = f'<figcaption>{inline(figure["caption"])}</figcaption>' if figure.get('caption') else ''
        out.append(f'<figure class="{cls}">{inner}{cap}</figure>')
    return ''.join(out)


def check_figures(where, item, root):
    """What is wrong with an item's `figures:`, as a list of strings."""
    errors = []
    figures = item.get('figures')
    if figures is None:
        return errors
    if not isinstance(figures, list):
        return [f'{where}: `figures` must be a list']
    for i, figure in enumerate(figures, 1):
        at = f'{where} figure {i}'
        if not isinstance(figure, dict):
            errors.append(f'{at}: must be a mapping')
            continue
        if not figure.get('caption'):
            errors.append(f'{at}: missing `caption`')
        if figure.get('image'):
            if not figure.get('alt'):
                errors.append(f'{at}: an image needs `alt` text')
            name = str(figure['image'])
            if '/' in name or name.startswith('.'):
                errors.append(f'{at}: `image` is a file name in {MEDIA_DIR}/, not a path')
            elif not (root / MEDIA_DIR / name).is_file():
                errors.append(f'{at}: {MEDIA_DIR}/{name} does not exist')
            continue
        for j, pane in enumerate(figure_panes(figure), 1):
            if not isinstance(pane, dict) or bool(pane.get('tree')) == bool(pane.get('code')):
                errors.append(f'{at} pane {j}: needs exactly one of `tree`, `code` or `image`')
            elif not pane.get('label'):
                errors.append(f'{at} pane {j}: missing `label`')
    return errors


def check_stories(where, lesson, root):
    """What is wrong with a lesson's `stories:` (see STORY_FIELDS), as strings."""
    stories = lesson.get('stories')
    if stories is None:
        return []
    if not isinstance(stories, list) or not stories:
        return [f'{where}: `stories` must be a list of stories']
    if len(stories) > MAX_STORIES:
        return [f'{where}: at most {MAX_STORIES} stories']
    errors, titles = [], set()
    for i, story in enumerate(stories, 1):
        at = f'{where} story {i}'
        if not isinstance(story, dict):
            errors.append(f'{at}: must be a mapping')
            continue
        for name in STORY_FIELDS:
            if not story.get(name):
                errors.append(f'{at}: missing `{name}`')
        unknown = set(story) - set(STORY_FIELDS) - {'data', 'figures', 'source', 'measured'}
        if unknown:
            errors.append(f'{at}: unknown field(s) {", ".join(sorted(unknown))}')
        title = slug(str(story.get('title', '')))
        if title in titles:
            errors.append(f'{at}: two stories in one lesson share a title')
        titles.add(title)
        data = story.get('data')
        if data is not None:
            cols = data.get('columns') if isinstance(data, dict) else None
            rows = data.get('rows') if isinstance(data, dict) else None
            if not (isinstance(cols, list) and cols and isinstance(rows, list) and rows):
                errors.append(f'{at}: `data` needs `columns` and `rows`')
            elif any(not isinstance(r, list) or len(r) != len(cols) for r in rows):
                errors.append(f'{at}: every `data` row needs {len(cols)} cells, one per column')
            elif data.get('bar') is not None and data['bar'] not in cols:
                errors.append(f'{at}: `data.bar` names no column')
        source = story.get('source')
        if source is not None and not (root / str(source)).is_file():
            errors.append(f'{at}: `source` {source} is not a file in the repository')
        errors.extend(check_figures(at, story, root))
    return errors


def read_list(names):
    """Render a list of docs as links to their rendered pages."""
    items = ''.join(f'<li><a href="{doc_page(n)}">{esc(doc_label(n))}</a></li>'
                    for n in names)
    return f'<ul>{items}</ul>'


def pager(sequence, position):
    """Previous/next links through lessons AND projects, in order."""
    def link(item, arrow_left):
        kind, obj = item
        href = (f'lesson-{obj["id"]}.html' if kind == 'lesson'
                else f'project-{obj["stage"]["id"]}.html')
        title = obj['title'] if kind == 'lesson' else f'Project: {obj["title"]}'
        return (f'<a class="prev" href="{href}"><small>&larr; Previous</small>'
                f'{esc(title)}</a>' if arrow_left
                else f'<a class="next" href="{href}"><small>Next &rarr;</small>'
                     f'{esc(title)}</a>')
    prev = link(sequence[position - 1], True) if position else '<span></span>'
    nxt = (link(sequence[position + 1], False) if position + 1 < len(sequence)
           else '<span class="next"><small>That is all</small>'
                'The end of the course</span>')
    return f'<div class="pager">{prev}{nxt}</div>'


def soon(item):
    """The pill on a lesson or project whose steps are not written yet."""
    return '<span class="soon">planned</span>' if item.get('status') == 'planned' else ''


def notes(item):
    """
    A lesson's or project's callouts: its `note`, if it has one, and --
    when its steps are not written yet -- that, and what it waits for.
    """
    out = []
    if item.get('note'):
        out.append(f'<div class="note">{inline(item["note"])}</div>')
    if item.get('status') == 'planned':
        robot = item['stage']['robot']
        out.append(
            f'<div class="note"><strong>Planned: the steps on the '
            f'{esc(robot["name"])} are not written yet.</strong> '
            f'{inline(item["planned"])}</div>')
    return out


def crumbs(stage):
    """Breadcrumb back to the course and the stage."""
    return (f'<div class="crumbs"><a href="index.html">The course</a> / '
            f'<a href="stage-{stage["id"]}.html">{stage_name(stage)}: '
            f'{esc(stage["title"])}</a></div>')


# ------------------------------------------------------------- navigation
#
# The site is 3VN Robotics: a front page and three doors -- Learn, Robot
# apps, Solutions -- with the lab beside them (docs/company-site.md). The
# header names them on every page (doors_html). Under Learn are a course
# you follow in order and the project's reference you look things up in;
# a map down the side shows where a page sits in whichever it belongs
# to, and a long page lists its own sections on the right. All of it is
# links and <details>, so it needs no script.

#: The tabs' script, written beside the pages as nav.js. The CSP
#: allows a same-origin file (`script-src 'self'`), never an inline one.
#: It only improves the doors; with it blocked or storage off, every link
#: still goes where its href says.
NAV_JS = r"""// 3VN Robotics: the Learn door remembers the page last read under it (a
// lesson, the course, the reference), and how far down it, for this
// browser tab (sessionStorage). Coming back to Learn from anywhere else
// lands where the reader left off; on a page under Learn it is the way to
// Learn's own front page. Without this file every door goes to its front
// page.
(function () {
  'use strict';
  var tabs = document.querySelectorAll('nav.tabs a[data-tab]');
  var brand = document.querySelector('.brand a');
  var store;
  try {
    store = window.sessionStorage;
    store.setItem('3vn-probe', '1');
    store.removeItem('3vn-probe');
  } catch (e) {
    return;  // storage off or full: plain links it is
  }
  if (!tabs.length || !brand) return;

  // Keyed by where the site is served, so two copies on one host never mix.
  var root = new URL(brand.getAttribute('href'), location.href).pathname
    .replace(/[^\/]*$/, '');
  var here = null;
  tabs.forEach(function (a) {
    if (a.hasAttribute('aria-current')) here = a.getAttribute('data-tab');
  });
  var path = location.pathname;
  // The header does not follow the page, so a reader scrolls back up to
  // reach the tabs: where the page is when it is left says nothing. What
  // is kept is where the reader last stopped, anywhere below the top.
  var TOP = 300;
  var STOPPED = 700;  // ms without scrolling

  function key(name) { return '3vn-robotics ' + root + ' ' + name; }
  function read(name) {
    try { return JSON.parse(store.getItem(key(name))); } catch (e) { return null; }
  }
  function write(name, value) {
    try { store.setItem(key(name), JSON.stringify(value)); } catch (e) { /* full */ }
  }
  // Going by a door to the page last read there: say so, so that page
  // puts the reader back where they were.
  function arrive(event) {
    if (event.button !== 0 || event.metaKey || event.ctrlKey || event.shiftKey ||
        event.altKey) return;
    var a = event.target.closest && event.target.closest('nav.tabs a[data-tab]');
    if (a && a.getAttribute('data-tab') !== here) {
      write('arrived', new URL(a.href).pathname);
    }
  }
  if (!here) {
    // A page under no remembering door (the front page, Robot apps,
    // Solutions, the lab): nothing to keep, but Learn still leads back.
    point();
    document.addEventListener('click', arrive);
    window.addEventListener('pageshow', function (event) {
      if (event.persisted) point();
    });
    return;
  }

  var last = read(here);
  var y = last && last.path === path && last.y > 0 ? last.y : 0;
  function remember() { write(here, { path: path, y: y }); }
  function point() {
    // The open tab keeps its own front page; the other goes back to
    // whatever was last read there.
    tabs.forEach(function (a) {
      var tab = a.getAttribute('data-tab');
      var last = tab === here ? null : read(tab);
      if (last && typeof last.path === 'string' && last.path.indexOf(root) === 0) {
        a.setAttribute('href', last.path);
      }
    });
  }

  // Arrived by a tab: put the reader back where they were on this page.
  // Back, forward and reload are the browser's to place; they keep the
  // spot. Any other way in is a new visit, which starts at the top.
  var arrived = read('arrived');
  store.removeItem(key('arrived'));
  var how = performance.getEntriesByType ?
    (performance.getEntriesByType('navigation')[0] || {}).type : '';
  if (arrived === path && y > 0) {
    window.scrollTo(0, y);
  } else if (arrived !== path && how !== 'back_forward' && how !== 'reload') {
    y = 0;
  }
  remember();
  point();

  var timer = null;
  window.addEventListener('scroll', function () {
    clearTimeout(timer);
    timer = setTimeout(function () {
      if (window.scrollY > TOP) {
        y = Math.round(window.scrollY);
        remember();
      }
    }, STOPPED);
  }, { passive: true });

  document.addEventListener('click', arrive);
  window.addEventListener('pagehide', remember);
  document.addEventListener('visibilitychange', function () {
    if (document.visibilityState === 'hidden') remember();
  });
  // Back to a page kept in memory (the back button): it is the latest
  // page of its half again, and the other tab may have moved on.
  window.addEventListener('pageshow', function (event) {
    if (event.persisted) { remember(); point(); }
  });
})();
"""


#: The header's theme switch. Hidden unless theme.js ran (see STYLE).
#: autocomplete=off, or Back would restore a stale choice over the one
#: theme.js reads from storage.
THEME_SWITCH = (
    '<fieldset class="theme"><legend>Theme</legend>'
    '<input type="radio" name="theme" id="theme-auto" value="auto" class="vh" autocomplete="off">'
    '<label for="theme-auto" title="Auto: follow the system"><span class="vh">Auto</span>'
    '<svg viewBox="0 0 16 16" aria-hidden="true"><circle cx="8" cy="8" r="6"/>'
    '<path class="fill" d="M8 2a6 6 0 0 1 0 12z"/></svg></label>'
    '<input type="radio" name="theme" id="theme-light" value="light" class="vh" autocomplete="off">'
    '<label for="theme-light" title="Light"><span class="vh">Light</span>'
    '<svg viewBox="0 0 16 16" aria-hidden="true"><circle cx="8" cy="8" r="3"/>'
    '<path d="M8 1v1.5M8 13.5V15M1 8h1.5M13.5 8H15M3 3l1.1 1.1M11.9 11.9 13 13'
    'M3 13l1.1-1.1M11.9 4.1 13 3"/></svg></label>'
    '<input type="radio" name="theme" id="theme-dark" value="dark" class="vh" autocomplete="off">'
    '<label for="theme-dark" title="Dark"><span class="vh">Dark</span>'
    '<svg viewBox="0 0 16 16" aria-hidden="true">'
    '<path d="M13.5 9.6A5.8 5.8 0 0 1 6.4 2.5a5.8 5.8 0 1 0 7.1 7.1z"/></svg></label>'
    '</fieldset>')

#: The theme switch's script, written beside the pages as theme.js. It is
#: loaded in <head> without `defer` so the chosen theme is on <html>
#: before the first paint; a deferred script would flash the other theme.
#: localStorage, so the choice outlasts the browser tab. Without it the
#: switch stays hidden and the system setting decides.
#:
#: The colours follow data-look, as the house tokens do (shell.css): light
#: or dark when the reader picked one, none for Auto, so the system
#: decides. data-theme is the switch's own: it shows the switch, and the
#: lab watches it to redraw its 3D scene in the new colours.
THEME_JS = r"""// 3VN Robotics: the header's Auto / Light / Dark switch. Sets data-look
// on <html>, which the house tokens follow (none for Auto: the system
// decides), and data-theme, which shows the switch. Keeps the choice in
// localStorage. Without this file the system setting decides.
(function () {
  'use strict';
  var root = document.documentElement;
  var KEY = '3vn-robotics theme';
  function stored() {
    var value = null;
    try { value = window.localStorage.getItem(KEY); } catch (e) { /* off */ }
    return value === 'light' || value === 'dark' ? value : 'auto';
  }
  function show(theme) {
    // The look first: whatever watches data-theme then reads the new colours.
    if (theme === 'auto') root.removeAttribute('data-look');
    else root.setAttribute('data-look', theme);
    root.setAttribute('data-theme', theme);
    var input = document.getElementById('theme-' + theme);
    if (input) input.checked = true;
  }
  show(stored());

  document.addEventListener('DOMContentLoaded', function () {
    show(root.getAttribute('data-theme'));
    document.addEventListener('change', function (event) {
      var input = event.target;
      if (input.name !== 'theme') return;
      show(input.value);
      try {
        if (input.value === 'auto') window.localStorage.removeItem(KEY);
        else window.localStorage.setItem(KEY, input.value);
      } catch (e) { /* storage off: this page only */ }
    });
  });
  // Another tab changed it, or Back brought this page from the cache.
  window.addEventListener('storage', function (event) {
    if (event.key === KEY || event.key === null) show(stored());
  });
  window.addEventListener('pageshow', function (event) {
    if (event.persisted) show(stored());
  });
})();
"""


#: The header's account control, written beside the pages as account.js.
#: The course is static and works without an account; this only shows
#: itself when the learner service answers at api/ (deploy/README.md),
#: so a local `make site-serve`, or a deploy without the service, shows
#: no Sign in button at all. Signed in, the lab's progress (3vn-lab:*
#: in localStorage) follows the learner: merged with the account's on
#: each page, and saved when a task is ticked. Every element is built
#: with the DOM, never innerHTML, so nothing the server sends is markup.
ACCOUNT_JS = r"""// 3VN Robotics course site: sign in with Google, and keep lab progress
// in the account. Hidden unless the learner service answers.
(function () {
  'use strict';
  var box = document.getElementById('account');
  if (!box || !window.fetch) return;
  var root = box.getAttribute('data-root') || '';
  var api = root + 'api/';
  var PREFIX = '3vn-lab:';
  var LESSON = /^[a-z0-9][a-z0-9-]{0,63}$/;

  function el(tag, attrs, text) {
    var e = document.createElement(tag);
    for (var k in attrs) if (Object.prototype.hasOwnProperty.call(attrs, k)) e.setAttribute(k, attrs[k]);
    if (text) e.textContent = text;
    return e;
  }
  function call(method, path, body) {
    var opts = { method: method, credentials: 'same-origin', cache: 'no-store',
                 headers: { 'Accept': 'application/json' } };
    if (method !== 'GET') opts.headers['X-3VN-Request'] = '1';
    if (body !== undefined) {
      opts.headers['Content-Type'] = 'application/json';
      opts.body = JSON.stringify(body);
    }
    return fetch(api + path, opts).then(function (r) {
      var type = r.headers.get('Content-Type') || '';
      if (type.indexOf('application/json') !== 0) throw new Error('no learner service');
      return r.json().then(function (data) { return { ok: r.ok, status: r.status, data: data }; });
    });
  }
  var store = (function () {
    try { var s = window.localStorage; s.setItem('3vn-probe', '1'); s.removeItem('3vn-probe'); return s; }
    catch (e) { return null; }
  })();
  function clean(list) {
    var seen = {}, out = [];
    (Array.isArray(list) ? list : []).forEach(function (i) {
      if (Number.isInteger(i) && i >= 0 && i < 64 && !seen[i]) { seen[i] = true; out.push(i); }
    });
    return out.sort(function (a, b) { return a - b; });
  }
  function local() {
    var out = {};
    if (!store) return out;
    for (var i = 0; i < store.length; i++) {
      var key = store.key(i);
      if (key && key.indexOf(PREFIX) === 0 && LESSON.test(key.slice(PREFIX.length))) {
        try { out[key.slice(PREFIX.length)] = clean(JSON.parse(store.getItem(key))); } catch (e) { /* skip */ }
      }
    }
    return out;
  }
  function same(a, b) { return a.length === b.length && a.every(function (v, i) { return v === b[i]; }); }

  // Account and browser, merged: a task done on either counts. What the
  // browser gains is written to it and the lab told; what the account
  // lacks is sent to it.
  function sync() {
    if (!store) return;
    call('GET', 'progress').then(function (res) {
      if (!res.ok) return;
      var remote = (res.data && res.data.lessons) || {};
      var mine = local(), send = {}, changed = false;
      var ids = Object.keys(mine).concat(Object.keys(remote));
      ids.forEach(function (id) {
        if (!LESSON.test(id)) return;
        var have = mine[id] || [], theirs = clean(remote[id]);
        var both = clean(have.concat(theirs));
        if (!same(both, have)) { store.setItem(PREFIX + id, JSON.stringify(both)); changed = true; }
        if (!same(both, theirs)) send[id] = both;
      });
      if (changed) window.dispatchEvent(new CustomEvent('3vn-progress-synced'));
      if (Object.keys(send).length) call('PUT', 'progress', { lessons: send });
    }).catch(function () { /* offline: the browser keeps it */ });
  }
  // A tick or a "start again" in the lab: save that lesson as it now is.
  var pending = {}, timer = null;
  window.addEventListener('3vn-progress', function (e) {
    var id = e.detail && e.detail.lesson;
    if (!id || !LESSON.test(id) || !store) return;
    try { pending[id] = clean(JSON.parse(store.getItem(PREFIX + id) || '[]')); } catch (err) { pending[id] = []; }
    clearTimeout(timer);
    timer = setTimeout(function () {
      var body = { lessons: pending };
      pending = {};
      call('PUT', 'progress', body).catch(function () { /* kept in the browser */ });
    }, 800);
  });

  function signedOut() {
    var back = location.pathname + location.search;
    var a = el('a', { 'class': 'signin', href: api + 'auth/google/start?return=' + encodeURIComponent(back) });
    a.appendChild(el('span', { 'class': 'long' }, 'Sign in with Google'));
    a.appendChild(el('span', { 'class': 'short' }, 'Sign in'));
    a.title = 'Save your lab progress to your account';
    box.replaceChildren(a);
    box.hidden = false;
  }
  function signedIn(me) {
    var name = (me.name || me.email || 'Your account').trim();
    var details = el('details', { 'class': 'acct' });
    var summary = el('summary', { 'aria-label': 'Account: ' + name });
    summary.appendChild(el('span', { 'class': 'avatar', 'aria-hidden': 'true' }, name.charAt(0).toUpperCase()));
    summary.appendChild(el('span', { 'class': 'who' }, name.split(' ')[0]));
    var menu = el('div', { 'class': 'acct-menu' });
    var line = el('p', {}, 'Signed in' + (me.email ? ' as ' : ''));
    if (me.email) line.appendChild(el('b', {}, me.email));
    menu.appendChild(line);
    menu.appendChild(el('p', { 'class': 'sub' }, 'Your lab progress is saved to this account.'));
    var out = el('button', { type: 'button' }, 'Sign out');
    out.addEventListener('click', function () {
      out.disabled = true;
      call('POST', 'auth/signout').then(function () { location.reload(); }, function () { out.disabled = false; });
    });
    menu.appendChild(out);
    menu.appendChild(el('a', { href: root + 'privacy.html' }, 'Privacy and your data'));
    details.appendChild(summary);
    details.appendChild(menu);
    box.replaceChildren(details);
    box.hidden = false;
    document.addEventListener('click', function (e) { if (!details.contains(e.target)) details.open = false; });
    document.addEventListener('keydown', function (e) { if (e.key === 'Escape') details.open = false; });
    sync();
    wireDelete();
  }
  // The privacy page's "delete my account", live only when signed in.
  function wireDelete() {
    var btn = document.getElementById('delete-account');
    if (!btn) return;
    btn.hidden = false;
    btn.addEventListener('click', function () {
      if (!window.confirm('Delete your account and the lab progress saved in it? This cannot be undone. Progress in this browser stays.')) return;
      btn.disabled = true;
      call('DELETE', 'account').then(function (res) {
        if (res.ok) location.reload(); else btn.disabled = false;
      }, function () { btn.disabled = false; });
    });
  }

  call('GET', 'me').then(function (res) {
    if (!res.ok) return;
    if (res.data && res.data.signedIn) signedIn(res.data); else signedOut();
  }).catch(function () { /* no learner service here: stay hidden */ });
})();
"""


#: The bonus levels' script, written beside the pages as bonus.js. On a
#: lesson it shows each level's "Mark level cleared" and keeps the
#: choice; on a stage it fills in the level map. Cleared levels are kept
#: as slot numbers (BONUS_KINDS) under `3vn-lab:bonus-<lesson>`, which
#: account.js syncs like a lab lesson's ticked tasks. Without this file
#: the levels are plain links and every level reads as open.
BONUS_JS = r"""// 3VN Robotics course site: bonus levels, cleared or not.
(function () {
  'use strict';
  var PREFIX = '3vn-lab:';
  var store;
  try {
    store = window.localStorage;
    store.setItem('3vn-probe', '1');
    store.removeItem('3vn-probe');
  } catch (e) {
    return;  // storage off: levels stay plain links
  }
  function read(id) {
    try {
      var list = JSON.parse(store.getItem(PREFIX + id) || '[]');
      return Array.isArray(list) ? list.filter(Number.isInteger) : [];
    } catch (e) { return []; }
  }
  function write(id, list) {
    try { store.setItem(PREFIX + id, JSON.stringify(list.sort(function (a, b) { return a - b; }))); }
    catch (e) { /* full: this page only */ }
    window.dispatchEvent(new CustomEvent('3vn-progress', { detail: { lesson: id } }));
  }
  function mark(el, done) {
    el.classList.toggle('is-cleared', done);
    var said = el.querySelector('[data-state]');
    if (said) said.textContent = done ? ', cleared' : ', not cleared';
  }
  function score(el, n) {
    if (!el) return;
    el.hidden = false;
    el.querySelector('b').textContent = String(n);
  }

  // A lesson: the level-select strip and each level's button.
  function lesson(box) {
    var id = box.getAttribute('data-bonus');
    var done = read(id);
    var slots = [];
    box.querySelectorAll('.levels .level[data-slot]').forEach(function (a) {
      var slot = Number(a.getAttribute('data-slot'));
      slots.push(slot);
      mark(a, done.indexOf(slot) >= 0);
    });
    box.querySelectorAll('.clear-btn[data-slot]').forEach(function (b) {
      var slot = Number(b.getAttribute('data-slot'));
      b.hidden = false;
      b.setAttribute('aria-pressed', done.indexOf(slot) >= 0 ? 'true' : 'false');
      b.closest('.level-part').classList.toggle('is-cleared', done.indexOf(slot) >= 0);
    });
    score(box.querySelector('[data-score]'),
          slots.filter(function (s) { return done.indexOf(s) >= 0; }).length);
    box.classList.toggle('all-cleared', slots.length > 0 &&
          slots.every(function (s) { return done.indexOf(s) >= 0; }));
  }

  // A stage: every lesson's waypoint, and the stage's total.
  function stage(map) {
    var cleared = 0;
    map.querySelectorAll('.waypoint[data-bonus]').forEach(function (wp) {
      var done = read(wp.getAttribute('data-bonus'));
      var total = Number(wp.getAttribute('data-total'));
      var n = 0;
      wp.querySelectorAll('.pip[data-slot]').forEach(function (pip) {
        var on = done.indexOf(Number(pip.getAttribute('data-slot'))) >= 0;
        if (on) n++;
        mark(pip, on);
      });
      cleared += n;
      wp.classList.toggle('is-cleared', n === total);
      wp.classList.toggle('is-started', n > 0 && n < total);
      var count = wp.querySelector('[data-count]');
      if (count) count.textContent = n + ' of ' + total + ' cleared';
    });
    var all = map.querySelector('[data-stage-score]');
    score(all, cleared);
    var meter = map.querySelector('.meter');
    if (meter && all) {
      meter.hidden = false;
      var total = Number(all.getAttribute('data-total')) || 1;
      meter.querySelector('i').style.width = Math.round(cleared / total * 100) + '%';
    }
  }

  function paint() {
    document.querySelectorAll('.bonus[data-bonus]').forEach(lesson);
    document.querySelectorAll('.level-map').forEach(stage);
  }

  document.addEventListener('click', function (event) {
    var b = event.target.closest && event.target.closest('.clear-btn[data-slot]');
    if (!b) return;
    var box = b.closest('.bonus[data-bonus]');
    var id = box.getAttribute('data-bonus');
    var slot = Number(b.getAttribute('data-slot'));
    var done = read(id).filter(function (s) { return s !== slot; });
    if (b.getAttribute('aria-pressed') !== 'true') done.push(slot);
    write(id, done);
    paint();
  });
  paint();
  // Another tab, the account's copy arriving, or Back from the cache.
  window.addEventListener('storage', function (event) {
    if (event.key === null || (event.key && event.key.indexOf(PREFIX) === 0)) paint();
  });
  window.addEventListener('3vn-progress-synced', paint);
  window.addEventListener('pageshow', function (event) { if (event.persisted) paint(); });
})();
"""


def map_link(href, label, current, number='', extra=''):
    """One entry in a side map, marked when it is the page being read."""
    here = ' aria-current="page"' if href == current else ''
    num = f'<span class="n">{number}</span>' if number != '' else ''
    return f'<a href="{href}"{here}>{num}<span>{label}{extra}</span></a>'


def planned_mark(item):
    """In a side map a planned page is greyed; a screen reader is told in words."""
    return '<span class="vh"> (planned)</span>' if item.get('status') == 'planned' else ''


def fold(label, items, here, number=''):
    """A folding group in a side map: open, and marked, if this page is in it."""
    num = f'<span class="sn">{number}</span>' if number != '' else ''
    opened, marked = (' open', ' class="here"') if here else ('', '')
    return (f'<details{opened}><summary{marked}>{num}<span>{label}</span></summary>'
            f'{items}</details>')


def stages_nav(view, current):
    """
    Every stage of the course, folding; the one holding `current` is
    open with that page marked. Lessons not written yet are greyed.
    """
    parts = ['<p class="map-title">Stages</p>']
    for stage in view:
        overview = f'stage-{stage["id"]}.html'
        project = stage['project']
        mine = {overview, f'project-{stage["id"]}.html'}
        items = [f'<li>{map_link(overview, "Overview", current)}</li>']
        for lesson in stage['lessons']:
            href = f'lesson-{lesson["id"]}.html'
            mine.add(href)
            planned = ' class="planned"' if lesson.get('status') == 'planned' else ''
            items.append(f'<li{planned}>' + map_link(
                href, esc(lesson['title']), current, lesson['position'],
                planned_mark(lesson)) + '</li>')
        kind = 'proj planned' if project.get('status') == 'planned' else 'proj'
        items.append(f'<li class="{kind}">' + map_link(
            f'project-{stage["id"]}.html', 'Project: ' + esc(project['title']),
            current, '&#9670;', planned_mark(project)) + '</li>')
        parts.append(fold(esc(stage['title']), '<ol>' + ''.join(items) + '</ol>',
                          current in mine, stage_mark(stage)))
    return ''.join(parts)


def course_nav(meta, view, current, ready_total):
    """
    The course map down the side of every course page.

    Every stage folds; the one this page belongs to is open, with this
    page marked, so a reader always sees where they are and what is
    either side. Lessons not written yet say so.
    """
    robot = meta['robot']
    ready, total = ready_total
    home = ' aria-current="page"' if current == 'index.html' else ''
    parts = [f'<a class="home" href="index.html"{home}>{esc(meta["title"])}</a>']
    if ready < total:
        parts.append(f'<p class="sub">On the {esc(robot["name"])} &middot; {ready} of '
                     f'{total} lessons written</p>'
                     f'<div class="meter" aria-hidden="true"><span style="width:'
                     f'{round(100 * ready / total)}%"></span></div>'
                     f'<p class="sub">Greyed: planned, not written yet</p>')
    else:
        path = sum(not is_track(st) for st in view)
        parts.append(f'<p class="sub">On the {esc(robot["name"])} &middot; {path} '
                     f'stages &middot; {total} lessons</p>')

    parts.append(stages_nav(view, current))

    parts.append('<p class="map-title">Look things up</p><ul class="flat">')
    guide = ((('build.html', f'Build the {esc(robot["name"])}'),)
             if meta.get('has_build') else ())
    flow = ((('flow.html', 'From the model to the motor'),)
            if meta.get('has_flow') else ())
    for href, label in (('lab.html', f'Lab: drive the {esc(robot["name"])}'),
                        *flow, *guide,
                        ('tags/index.html', 'Topics'), ('glossary.html', 'Glossary'),
                        ('robot.html', f'About the {esc(robot["name"])}'),
                        ('../reference.html', 'Reference docs')):
        link = map_link(href, label, current)
        if href.startswith('tags/') and current.startswith('tags/') and current != href:
            link = link.replace('<a ', '<a aria-current="true" ', 1)
        parts.append(f'<li>{link}</li>')
    parts.append('</ul>')
    return ''.join(parts)


def reference_groups(docs, written):
    """
    The reference in reading order, as (heading, [(doc, label)]) groups:
    CURRICULUM's groups, then any doc it does not name -- so adding a doc
    never means it silently fails to appear -- then the decisions.
    """
    listed = {name for _, items in CURRICULUM for name, _ in items}
    groups = [(heading, [(n, label) for n, label in items if n in written])
              for heading, items in CURRICULUM]
    groups.append(('Everything else', [(n, doc_label(n))
                                       for n in sorted(set(written) - listed)]))
    groups.append(('Decisions', [('decisions/' + a.name, doc_label('decisions/' + a.name))
                                 for a in sorted((docs / 'decisions').glob('*.md'))]))
    return [(heading, items) for heading, items in groups if items]


def reference_nav(groups, meta, current):
    """The map down the side of a reference page, and the way back to the course."""
    home = ' aria-current="page"' if current == 'reference.html' else ''
    parts = [f'<a class="home" href="reference.html"{home}>Reference</a>',
             '<p class="sub">The project\'s own documentation</p>',
             '<p class="map-title">Sections</p>']
    for heading, items in groups:
        links = ''.join(f'<li>{map_link(doc_page(n), esc(label), current)}</li>'
                        for n, label in items)
        here = current in {doc_page(n) for n, _ in items}
        parts.append(fold(esc(heading), f'<ul>{links}</ul>', here))
    parts.append('<p class="map-title">The course</p><ul class="flat">'
                 f'<li><a href="{meta["id"]}/index.html">{esc(meta["title"])}</a></li>'
                 '<li><a href="index.html">3VN Robotics</a></li></ul>')
    return ''.join(parts)


def doc_frame(order, position, html):
    """
    A reference page with where it sits above it and its neighbours below,
    in the same reading order as the map, the way a lesson has them.
    """
    name, _, heading = order[position]

    def link(pos, left):
        other, label, _ = order[pos]
        word = '&larr; Previous' if left else 'Next &rarr;'
        return (f'<a class="{"prev" if left else "next"}" href="{doc_page(other)}">'
                f'<small>{word}</small>{esc(label)}</a>')

    prev = link(position - 1, True) if position else '<span></span>'
    nxt = (link(position + 1, False) if position + 1 < len(order)
           else '<a class="next" href="reference.html"><small>That is all</small>'
                'Back to the reference</a>')
    return (f'<div class="crumbs"><a href="reference.html">Reference</a> / '
            f'{esc(heading)}</div>\n{html}\n<div class="pager">{prev}{nxt}</div>')


def text_of(html):
    """The words of an HTML fragment, for a label: tags dropped, spaces kept."""
    text = re.sub(r'<[^>]+>', '', html.replace('</span>', '</span> '))
    return ' '.join(htmllib.unescape(text).split())


def outline(html, least=3):
    """
    Give every <h2> an id, and list them as the page's "On this page".

    Docs arrive with ids from markdown's toc extension; lesson sections
    are written here without, so they get one from their words, never
    one the page already uses. A page with fewer than `least` sections
    gets no outline: it would only repeat the page.
    """
    taken = set(re.findall(r'\sid="([^"]+)"', html))
    found = []

    def mark(match):
        attrs, inner = match.group(1) or '', match.group(2)
        has = re.search(r'\sid="([^"]+)"', attrs)
        if has:
            anchor = has.group(1)
        else:
            base = slug(text_of(inner)) or 'section'
            anchor, n = base, 2
            while anchor in taken:
                anchor, n = f'{base}-{n}', n + 1
            taken.add(anchor)
            attrs += f' id="{anchor}"'
        found.append((anchor, text_of(inner)))
        return f'<h2{attrs}>{inner}</h2>'

    html = re.sub(r'<h2(\s[^>]*)?>(.*?)</h2>', mark, html, flags=re.S)
    if len(found) < least:
        return html, ''
    items = ''.join(f'<li><a href="#{a}">{esc(t)}</a></li>' for a, t in found)
    return html, (f'<nav class="toc" aria-label="On this page"><b>On this page</b>'
                  f'<ul>{items}</ul></nav>')


# ------------------------------------------------------------------ pages

#: A lesson's bonus is a set of LEVELS: optional parts a learner picks in
#: any order and marks cleared. Each kind keeps a fixed slot number, so a
#: cleared level stays cleared when a lesson gains another kind; stories
#: take STORY_SLOT and up, in the order the lesson lists them. Progress
#: is the slots cleared, kept by bonus.js under `3vn-lab:bonus-<lesson>`,
#: the shape account.js already syncs (a list of task numbers under a
#: lesson-like id), so a signed-in learner keeps it too.
BONUS_KINDS = (
    # slot, lesson field, level name, what one of it is called
    (0, 'pitfalls', 'When it goes wrong', ('pitfall', 'pitfalls')),
    (1, 'concepts', 'Terms', ('term', 'terms')),
    (2, 'quiz', 'Check yourself', ('question', 'questions')),
    (3, 'exercise', 'Stretch', None),
)
STORY_SLOT = 8
MAX_STORIES = 64 - STORY_SLOT
BONUS_PREFIX = 'bonus-'
STORY_FIELDS = ('title', 'summary', 'body')

#: The small pictures on level tiles: drawn here, in the page's own
#: colours, so a level reads at a glance without words.
LEVEL_ICONS = {
    'pitfalls': '<path d="M12 3 2.5 20h19z"/><path d="M12 10v4.5M12 17.2v.3"/>',
    'concepts': '<path d="M4 5.5h6a2 2 0 0 1 2 2V20a2 2 0 0 0-2-2H4z"/>'
                '<path d="M20 5.5h-6a2 2 0 0 0-2 2V20a2 2 0 0 1 2-2h6z"/>',
    'quiz': '<circle cx="12" cy="12" r="9"/><path d="M9.6 9.4a2.5 2.5 0 1 1 3.4 2.3'
            'c-.7.3-1 .8-1 1.5v.6M12 16.8v.3"/>',
    'exercise': '<path d="M4 18 10 12l3 3 7-8"/><path d="M15 7h5v5"/>',
    'story': '<path d="M3 13h3l2-6 3 11 3-8 2 3h5"/>',
}


def level_icon(kind):
    return (f'<svg class="lv-icon" viewBox="0 0 24 24" aria-hidden="true">'
            f'{LEVEL_ICONS[kind]}</svg>')


def bonus_levels(lesson):
    """
    A lesson's bonus levels, in page order: stories first (the one kind
    that is not in every lesson), then the fixed kinds it carries. Each
    is a dict: slot, kind, anchor, name, and `meta`, a few words on size.
    A planned lesson has none: its bonus is not written yet.
    """
    if lesson.get('status') == 'planned':
        return []
    levels = []
    for i, story in enumerate(lesson.get('stories') or []):
        levels.append({'slot': STORY_SLOT + i, 'kind': 'story',
                       'anchor': f'story-{slug(story["title"])}',
                       'name': story['title'], 'meta': 'Story from the real arm'})
    for slot, field, name, words in BONUS_KINDS:
        have = lesson.get(field)
        if not have:
            continue
        if words:
            meta = f'{len(have)} {words[0] if len(have) == 1 else words[1]}'
        else:
            meta = 'One exercise'
        levels.append({'slot': slot, 'kind': field, 'anchor': f'bonus-{field}',
                       'name': name, 'meta': meta})
    return levels


def level_tiles(levels, cls='levels'):
    """The level-select strip: one tile per level, linking to it."""
    out = [f'<ol class="{cls}">']
    for n, lv in enumerate(levels, 1):
        story = ' is-story' if lv['kind'] == 'story' else ''
        out.append(
            f'<li><a class="level{story}" href="#{lv["anchor"]}" data-slot="{lv["slot"]}">'
            f'<span class="lv-num" aria-hidden="true">{n}</span>{level_icon(lv["kind"])}'
            f'<span class="lv-name">{esc(lv["name"])}</span>'
            f'<span class="lv-meta">{esc(lv["meta"])}</span>'
            f'<span class="lv-state" aria-hidden="true"></span>'
            f'<span class="vh" data-state>, not cleared</span>'
            f'</a></li>')
    out.append('</ol>')
    return ''.join(out)


def clear_button(slot):
    """A level's "Mark cleared": shown, and kept, only by bonus.js."""
    return (f'<p class="lv-clear"><button type="button" class="clear-btn" '
            f'data-slot="{slot}" aria-pressed="false" hidden>'
            f'<span class="box" aria-hidden="true"></span>Level cleared</button></p>')


def story_data(data):
    """A story's measured numbers, as a table; `bar` draws one column."""
    columns = data['columns']
    bar = data.get('bar')
    at = columns.index(bar) if bar in columns else None
    peak = 0.0
    if at is not None:
        for row in data['rows']:
            try:
                peak = max(peak, abs(float(row[at])))
            except (TypeError, ValueError):
                pass
    head = ''.join(f'<th scope="col">{inline(str(c))}</th>' for c in columns)
    rows = []
    for row in data['rows']:
        cells = []
        for i, value in enumerate(row):
            text = inline(str(value))
            if i == at and peak:
                try:
                    width = abs(float(value)) / peak * 100
                except (TypeError, ValueError):
                    width = None
                if width is not None:
                    text = (f'<span class="bar"><i style="width:{width:.0f}%"></i></span>'
                            f'<span class="v">{text}</span>')
                    cells.append(f'<td class="has-bar">{text}</td>')
                    continue
            cells.append(f'<td>{text}</td>')
        rows.append(f'<tr>{"".join(cells)}</tr>')
    cap = (f'<figcaption>{inline(data["caption"])}</figcaption>'
           if data.get('caption') else '')
    return (f'<figure class="story-data"><table><thead><tr>{head}</tr></thead>'
            f'<tbody>{"".join(rows)}</tbody></table>{cap}</figure>')


def story_html(story, level):
    """
    A bonus story: a finding from the real arm, told as it happened,
    with the numbers it was measured as.
    """
    parts = [f'<div class="level-part story" id="{level["anchor"]}">',
             '<p class="story-kicker">Bonus story &middot; from the real arm</p>',
             f'<h2>{esc(story["title"])}</h2>',
             f'<p class="story-dek">{inline(story["summary"])}</p>',
             rewrite_links(render(story['body']))]
    if story.get('data'):
        parts.append(story_data(story['data']))
    parts.append(figures_html(story))
    if story.get('source'):
        when = f' on {esc(str(story["measured"]))}' if story.get('measured') else ''
        parts.append(f'<p class="story-source">Measured{when}; the data is in '
                     f'<code>{esc(story["source"])}</code> in the repository.</p>')
    parts.append(clear_button(level['slot']))
    parts.append('</div>')
    return ''.join(parts)


def lesson_page(lesson, sequence, position, vocab, by_id, sim=None, shown=''):
    """
    Render one lesson.

    Always in the same order, so a student learns where to look: why it
    matters, what to do, how to tell it worked, what usually goes wrong,
    the words it introduced, whether it stuck, and where to go further.
    """
    stage = lesson['stage']
    count = len(stage['lessons'])
    dots = ''.join('<i class="here"></i>' if n == lesson['position'] else
                   '<i class="past"></i>' if n < lesson['position'] else '<i></i>'
                   for n in range(1, count + 1))
    parts = [
        crumbs(stage),
        f'<div class="lesson-head">{stage_name(stage)} '
        f'&middot; lesson {lesson["position"]} of {count} &middot; '
        f'{hours(lesson["minutes"])}<span class="dots" aria-hidden="true">'
        f'{dots}</span></div>',
        f'<h1>{esc(lesson["title"])}</h1>',
        f'<p class="objective"><b>Objective:</b> {inline(lesson["objective"])}</p>',
        tag_chips(lesson['tags'], vocab),
    ]
    deps = [by_id[dep] for dep in lesson.get('builds_on') or [] if dep in by_id]
    if deps:
        parts.append('<p class="builds">Builds on '
                     + said(lesson_link(dep) for dep in deps) + '.</p>')
    touched = []
    for mention in lesson.get('mentions') or []:
        if mention['tag'] not in touched:
            touched.append(mention['tag'])
    if touched:
        parts.append('<p class="builds">Also touches on '
                     + said(f'<a href="{tag_href(t)}">{esc(vocab[t]["label"])}</a>'
                            for t in touched) + '.</p>')
    parts.append(rewrite_links(render(lesson.get('body', ''))))
    parts.append(figures_html(lesson))
    parts.extend(notes(lesson))

    # The lesson's simulation: its stage's scene, with its tasks if it has
    # them. Without a built lab, a lesson with tasks still lists them.
    block = sim(lesson) if sim else ''
    if shown:
        # A `show:` of another kind stands in for the simulation, and for
        # its task list: those stay on the Lab page.
        block = f'<h2>In the picture</h2>{shown}'
    elif not block and lesson.get('lab') and lesson.get('status') != 'planned':
        block = build_lab.lesson_card(lesson, inline, lambda t: rewrite_links(render(t)))

    if lesson.get('status') == 'planned':
        # The idea is real and shown; the steps, checks and pitfalls do
        # not exist yet, and a half-written step is worse than none.
        if block:
            parts.append(block)
        if lesson.get('concepts'):
            parts.append('<h2>Terms</h2><dl class="terms">')
            parts.extend(f'<dt id="{slug(c["term"])}">{esc(c["term"])}</dt>'
                         f'<dd>{inline(c["meaning"])}</dd>' for c in lesson['concepts'])
            parts.append('</dl>')
        parts.append(pager(sequence, position))
        return '\n'.join(parts)

    if block:
        parts.append(block)

    parts.append('<h2>Do it</h2><ol class="steps">')
    for step in lesson['steps']:
        piece = [f'<li>{rewrite_links(render(step["do"]))}']
        if step.get('run'):
            piece.append(code_block(step['run']))
        if step.get('expect'):
            piece.append(f'<p class="expect"><b>Expect:</b> {inline(step["expect"])}</p>')
        piece.append('</li>')
        parts.append(''.join(piece))
    parts.append('</ol>')

    parts.append(f'<div class="check"><strong>Checkpoint:'
                 f'</strong> {inline(lesson["checkpoint"])}</div>')

    # Everything from here to "Going deeper" is a bonus: worth reading,
    # not needed to finish the lesson. It sits in a panel of its own,
    # under the main content, so the lesson's own path ends at the
    # checkpoint. Inside, each part is a LEVEL: the panel opens on a
    # level-select strip, and each level ends in "Mark level cleared".
    levels = bonus_levels(lesson)
    slot_of = {lv['kind'] if lv['kind'] != 'story' else lv['anchor']: lv for lv in levels}

    def opened(field):
        lv = slot_of[field]
        return f'<div class="level-part" id="{lv["anchor"]}">'

    def closed(field):
        return clear_button(slot_of[field]['slot']) + '</div>'

    bonus = []
    for story, lv in zip(lesson.get('stories') or [], levels):
        bonus.append(story_html(story, lv))

    if lesson.get('pitfalls'):
        bonus.append(opened('pitfalls') + '<h2>When it goes wrong</h2>')
        for pit in lesson['pitfalls']:
            bonus.append(
                f'<div class="pitfall"><p class="sym">{inline(pit["symptom"])}</p>'
                f'<p><b>Why:</b> {inline(pit["cause"])}</p>'
                f'<p><b>Fix:</b> {inline(pit["fix"])}</p></div>')
        bonus.append(closed('pitfalls'))

    if lesson.get('concepts'):
        bonus.append(opened('concepts') + '<h2>Terms</h2><dl class="terms">')
        for concept in lesson['concepts']:
            bonus.append(f'<dt id="{slug(concept["term"])}">{esc(concept["term"])}</dt>'
                         f'<dd>{inline(concept["meaning"])}</dd>')
        bonus.append('</dl><p class="expect">Every term in the course: '
                     '<a href="glossary.html">glossary</a>.</p>' + closed('concepts'))

    if lesson.get('quiz'):
        bonus.append(opened('quiz') + '<h2>Check yourself</h2>')
        bonus.append('<p class="expect">Answer in your head first, then open it.</p>')
        for item in lesson['quiz']:
            bonus.append(f'<details><summary>{inline(item["q"])}</summary>'
                         f'<div>{rewrite_links(render(item["a"]))}</div></details>')
        bonus.append(closed('quiz'))

    exercise = lesson.get('exercise')
    if exercise:
        bonus.append(opened('exercise') + '<h2>Stretch</h2><div class="stretch">')
        bonus.append(rewrite_links(render(exercise['task'])))
        if exercise.get('hint'):
            bonus.append(f'<details><summary>Hint</summary><div>'
                         f'{rewrite_links(render(exercise["hint"]))}</div></details>')
        if exercise.get('answer'):
            bonus.append(f'<details><summary>One way to do it</summary><div>'
                         f'{rewrite_links(render(exercise["answer"]))}</div></details>')
        bonus.append('</div>' + closed('exercise'))

    if levels:
        count = len(levels)
        parts.append(
            f'<section class="bonus" id="bonus" aria-labelledby="bonus-title" '
            f'data-bonus="{BONUS_PREFIX}{lesson["id"]}">'
            f'<div class="bonus-head"><p class="bonus-tag" id="bonus-title">Bonus levels</p>'
            f'<p class="bonus-score" data-score data-total="{count}" hidden>'
            f'<b>0</b> of {count} cleared</p></div>'
            f'<p class="bonus-lede">Optional, and in any order: '
            f'{count} level{"s" if count != 1 else ""} past the checkpoint. '
            f'Not needed to finish the lesson.</p>'
            + level_tiles(levels) + ''.join(bonus) + '</section>')

    if lesson.get('read'):
        parts.append('<h2>Going deeper</h2>' + read_list(lesson['read']))

    parts.append(pager(sequence, position))
    return '\n'.join(parts)


def project_page(stage, sequence, position):
    """Render a stage's closing project: a brief, tasks, and a definition of done."""
    project = stage['project']
    parts = [
        crumbs(stage),
        f'<div class="lesson-head">{stage_name(stage)} '
        f'&middot; project &middot; {hours(project["minutes"])}</div>',
        f'<h1>Project: {esc(project["title"])}</h1>',
        rewrite_links(render(project['brief'])),
    ]
    parts.extend(notes(project))
    if project.get('status') == 'planned':
        parts.append(pager(sequence, position))
        return '\n'.join(parts)
    parts.append('<h2>Tasks</h2><ol class="steps">')
    for task in project['tasks']:
        if isinstance(task, dict):
            piece = f'<li>{rewrite_links(render(task["do"]))}'
            if task.get('run'):
                piece += code_block(task['run'])
            parts.append(piece + '</li>')
        else:
            parts.append(f'<li>{rewrite_links(render(task))}</li>')
    parts.append('</ol>')

    parts.append('<h2>Done when</h2><ul class="checklist">')
    parts.extend(f'<li>{inline(item)}</li>' for item in project['done_when'])
    parts.append('</ul>')

    for hint in project.get('hints') or []:
        parts.append(f'<details><summary>{inline(hint["title"])}</summary>'
                     f'<div>{rewrite_links(render(hint["body"]))}</div></details>')

    if project.get('read'):
        parts.append('<h2>Going deeper</h2>' + read_list(project['read']))
    parts.append(pager(sequence, position))
    return '\n'.join(parts)


def stage_page(stage, sequence, vocab, sim=''):
    """Render a stage overview: outcomes, prerequisites, syllabus, project."""
    lessons = stage['lessons']
    parts = [
        '<div class="crumbs"><a href="index.html">The course</a></div>',
        f'<div class="lesson-head">{stage_name(stage)} '
        f'&middot; {len(lessons)} lessons and a project &middot; '
        f'{hours(stage["minutes"])}</div>',
        f'<h1>{esc(stage["title"])} {price_badge(stage)}</h1>',
        rewrite_links(render(stage['summary'])),
        '<h2>By the end you will be able to</h2><ul>',
    ]
    parts.extend(f'<li>{inline(o)}</li>' for o in stage['outcomes'])
    parts.append('</ul>')
    # The stage as it leaves the arm: its finished scene, free play.
    if sim:
        parts.append(sim)

    if stage.get('prerequisites'):
        parts.append('<h2>Before you start</h2><ul>')
        parts.extend(f'<li>{inline(p)}</li>' for p in stage['prerequisites'])
        parts.append('</ul>')

    parts.append('<h2>Lessons</h2><table class="syllabus"><tr><th>#</th>'
                 '<th>Lesson</th><th>Time</th></tr>')
    for lesson in lessons:
        parts.append(
            f'<tr><td>{lesson["position"]}</td><td><a href="lesson-{lesson["id"]}.html">'
            f'{esc(lesson["title"])}</a>{soon(lesson)}<span class="obj">'
            f'{inline(lesson["objective"])}</span>{tag_chips(lesson["tags"], vocab)}</td>'
            f'<td class="m">{lesson["minutes"]} min</td></tr>')
    project = stage['project']
    parts.append(
        f'<tr><td>&#9670;</td><td><a href="project-{stage["id"]}.html">Project: '
        f'{esc(project["title"])}</a>{soon(project)}</td>'
        f'<td class="m">{project["minutes"]} min</td></tr>')
    parts.append('</table>')

    first = (f'lesson-{lessons[0]["id"]}.html' if lessons
             else f'project-{stage["id"]}.html')
    parts.append(f'<p><a href="{first}">Start with lesson 1 &rarr;</a></p>')
    parts.append(level_map(stage))
    return '\n'.join(parts)


def level_map(stage):
    """
    The stage's bonus levels, as a map of its lessons: each lesson a
    waypoint with its levels as pips, filled as they are cleared (by
    bonus.js; without it, every pip is open). A planned lesson is a
    locked waypoint: its levels are not written yet.
    """
    nodes, total, stories = [], 0, 0
    for lesson in stage['lessons']:
        levels = bonus_levels(lesson)
        total += len(levels)
        stories += sum(lv['kind'] == 'story' for lv in levels)
        num = f'<span class="wp-num" aria-hidden="true">{lesson["position"]}</span>'
        if not levels:
            nodes.append(
                f'<li class="waypoint is-locked">{num}<span class="wp-title">'
                f'<span class="vh">Lesson {lesson["position"]}: </span>{esc(lesson["title"])}'
                f'</span><span class="wp-meta"><svg class="lv-icon" viewBox="0 0 24 24" '
                f'aria-hidden="true"><rect x="5" y="11" width="14" height="9" rx="2"/>'
                f'<path d="M8 11V8a4 4 0 0 1 8 0v3"/></svg>Bonus not written yet</span></li>')
            continue
        pips = ''.join(
            f'<li class="pip{" is-story" if lv["kind"] == "story" else ""}" '
            f'data-slot="{lv["slot"]}" title="{esc(lv["name"])}">{level_icon(lv["kind"])}'
            f'<span class="vh">{esc(lv["name"])}<span data-state>, not cleared</span>'
            f'</span></li>' for lv in levels)
        has_story = any(lv['kind'] == 'story' for lv in levels)
        badge = ('<span class="wp-story">Story</span>' if has_story else '')
        nodes.append(
            f'<li class="waypoint" data-bonus="{BONUS_PREFIX}{lesson["id"]}" '
            f'data-total="{len(levels)}">'
            f'<a href="lesson-{lesson["id"]}.html#bonus">{num}'
            f'<span class="wp-title"><span class="vh">Lesson {lesson["position"]}: </span>'
            f'{esc(lesson["title"])}</span>{badge}'
            f'<span class="wp-meta"><span data-count>{len(levels)} '
            f'level{"s" if len(levels) != 1 else ""}</span></span></a>'
            f'<ul class="pips" aria-label="Levels">{pips}</ul>'
            f'<span class="wp-seal" aria-hidden="true">&#10003;</span></li>')
    if not total:
        return ''
    told = (f' One is a story from the real arm.' if stories == 1 else
            f' {stories} are stories from the real arm.' if stories else '')
    return (f'<section class="level-map" aria-labelledby="levels-title">'
            f'<div class="bonus-head"><p class="bonus-tag">Optional</p>'
            f'<p class="bonus-score" data-stage-score data-total="{total}" hidden>'
            f'<b>0</b> of {total} cleared</p></div>'
            f'<h2 id="levels-title">Bonus levels</h2>'
            f'<p class="bonus-lede">Past each lesson\'s checkpoint: what goes wrong, its '
            f'terms, a self-check, a stretch.{told} Pick any; none is needed to go on. '
            f'Cleared levels fill in here, kept in this browser and, signed in, '
            f'in your account.</p>'
            f'<div class="meter" aria-hidden="true" hidden><i></i></div>'
            f'<ol class="map">{"".join(nodes)}</ol></section>')


def glossary_page(stages):
    """Every term the course introduces, alphabetically, linked to where."""
    entries = []
    for stage in stages:
        for lesson in stage['lessons']:
            for concept in lesson.get('concepts') or []:
                entries.append((concept['term'], concept['meaning'], lesson))
    entries.sort(key=lambda e: e[0].lower())
    parts = ['<div class="crumbs"><a href="index.html">The course</a></div>',
             '<h1>Glossary</h1>',
             render(f'{len(entries)} terms, each linked to the lesson that '
                    'introduces it.'),
             '<dl class="terms">']
    for term, meaning, lesson in entries:
        stage = lesson['stage']
        parts.append(
            f'<dt id="{slug(term)}">{esc(term)}</dt><dd>{inline(meaning)} '
            f'<a href="lesson-{lesson["id"]}.html">{stage_name(stage)}, '
            f'lesson {lesson["position"]}</a></dd>')
    parts.append('</dl>')
    return '\n'.join(parts)


def tag_page(tag, stages, vocab):
    """
    One topic: every lesson that carries it, in syllabus order and grouped
    by stage, then what to read alongside them.
    """
    name = tag['slug']
    tagged = [le for st in stages for le in st['lessons'] if name in le['tags']]
    groups = [(st, [le for le in st['lessons'] if name in le['tags']]) for st in stages]
    groups = [(st, rows) for st, rows in groups if rows]
    minutes = sum(le['minutes'] for le in tagged)
    lessons_word = 'lesson' if len(tagged) == 1 else 'lessons'
    stages_word = 'stage' if len(groups) == 1 else 'stages'
    parts = [
        '<div class="crumbs"><a href="index.html">The course</a> / '
        '<a href="tags/index.html">Topics</a></div>',
        f'<div class="lesson-head">Topic &middot; {len(tagged)} {lessons_word} in '
        f'{len(groups)} {stages_word} &middot; {hours(minutes)}</div>',
        f'<h1>{esc(tag["label"])}</h1>',
        f'<p class="objective">{inline(tag["description"])}</p>',
    ]
    for stage, rows in groups:
        parts.append(
            f'<h2 class="stage-head"><span class="n">{stage_name(stage)}'
            f'</span><a href="stage-{stage["id"]}.html">'
            f'{esc(stage["title"])}</a></h2><ul class="picks">')
        for le in rows:
            parts.append(
                f'<li><span class="title">{lesson_link(le)}</span>'
                f'<span class="mins">lesson {le["position"]} &middot; {le["minutes"]} min</span>'
                f'<span class="obj">{inline(le["objective"])}</span>'
                f'{tag_chips(le["tags"], vocab, current=name)}</li>')
        parts.append('</ul>')

    mentions = mentioning(name, stages)
    if mentions:
        parts.append('<h2>Also mentioned in</h2>')
        parts.append(render(
            f'Lessons about something else that touch on {tag["label"]} in one '
            'passage. Each link opens the lesson at that passage.'))
        parts.append('<ul class="picks">')
        for le, quote in mentions:
            parts.append(
                f'<li><span class="title"><a href="{passage_href(le, quote)}">'
                f'{esc(le["title"])}</a></span><span class="why">{where(le)}</span>'
                f'<span class="quote">&ldquo;{esc(plain(quote))}&rdquo;</span></li>')
        parts.append('</ul>')

    first, alongside = recommend(name, stages)
    if first or alongside:
        parts.append('<h2>Recommended</h2>')
        parts.append(render(
            f'Not tagged {tag["label"]}, but worth reading with it: first the '
            'lessons the ones above **build on**, in syllabus order, then the '
            'lessons whose topics **most often appear alongside** this one.'))
        parts.append('<ul class="picks">')
        for le, needers in first:
            parts.append(
                f'<li><span class="title">{lesson_link(le)}</span>'
                f'<span class="why">{where(le)} &middot; '
                f'{said(esc(n["title"]) for n in needers)} '
                f'build{"s" if len(needers) == 1 else ""} on it</span></li>')
        for le, shared in alongside:
            parts.append(
                f'<li><span class="title">{lesson_link(le)}</span>'
                f'<span class="why">{where(le)} &middot; shares '
                f'{said(esc(vocab[t]["label"]) for t in shared)}</span></li>')
        parts.append('</ul>')

    parts.append('<h2>Every topic</h2>')
    parts.append(tag_chips(list(vocab), vocab, current=name))
    return '\n'.join(parts)


def tags_index(stages, vocab):
    """Every topic, with how many lessons carry it."""
    counts = {name: 0 for name in vocab}
    for st in stages:
        for le in st['lessons']:
            for tag in le['tags']:
                counts[tag] += 1
    parts = ['<div class="crumbs"><a href="index.html">The course</a></div>',
             '<h1>Topics</h1>',
             render(f'Every lesson carries one or more of these {len(vocab)} '
                    'topics. Each topic page lists every lesson that carries it, '
                    'across the whole course, and what to read alongside them.'),
             '<ul class="picks">']
    for name, tag in vocab.items():
        word = 'lesson' if counts[name] == 1 else 'lessons'
        parts.append(
            f'<li><span class="title"><a href="{tag_href(name)}">{esc(tag["label"])}</a>'
            f'</span><span class="mins">{counts[name]} {word}</span>'
            f'<span class="obj">{inline(tag["description"])}</span></li>')
    parts.append('</ul>')
    return '\n'.join(parts)


def ladder_html(stages):
    """Render the stage/tier ladder: what you get, and what it costs."""
    out = []
    for stage in stages:
        items = ''.join(
            f'<li><a href="lesson-{le["id"]}.html">{esc(le["title"])}</a>{soon(le)}'
            f'<span class="mins">{le["minutes"]} min</span></li>'
            for le in stage['lessons'])
        project = stage['project']
        items += (f'<li class="proj"><a href="project-{stage["id"]}.html">Project: '
                  f'{esc(project["title"])}</a>{soon(project)}</li>')
        out.append(
            f'<section class="stage">'
            f'<div class="num" aria-hidden="true">{stage_mark(stage, 2)}</div>'
            f'<div class="card"><header>'
            f'<span class="n">{stage_name(stage)}</span>'
            f'<h2><a href="stage-{stage["id"]}.html">{esc(stage["title"])}</a></h2>'
            f'{price_badge(stage)}</header>'
            f'<p class="blurb">{inline(stage["summary"])}</p>'
            f'<div class="facts">{len(stage["lessons"])} lessons &middot; '
            f'project &middot; {hours(stage["minutes"])}</div>'
            f'<ol>{items}</ol></div></section>')
    return '<div class="ladder">' + '\n'.join(out) + '</div>'


# Every lesson has the same parts in the same order, so a student always
# knows where to look. Shown as tiles on the front pages.
LESSON_PARTS = (
    ('Why', 'Why the thing is built this way, usually through something '
            'that went wrong here first.'),
    ('Do it', 'Numbered steps with the exact command and what you should see.'),
    ('Checkpoint', 'One sign that tells you it worked.'),
    ('When it goes wrong', 'The symptoms that mislead, and what they really mean.'),
    ('Check yourself', 'Questions with the answers folded away.'),
    ('Stretch', 'An exercise that goes past the steps.'),
)

HOW_IT_WORKS = (
    'Every stage ends in a **project** with a definition of done.\n\n'
    'Requirements: Docker, with at least 6 GB of memory allocated to it. '
    'No robot is needed to start. Hardware is one of three interchangeable '
    'backends, and the other two (a mock and a simulator) cover everything '
    'except physical assembly.')


def how_it_works(short=False):
    """
    The shape every lesson shares, then what you need to start. `short`
    is the home page's: the six parts as a grid like the stages', and no
    prose around them.
    """
    tiles = ''.join(f'<li><b>{esc(name)}</b>{esc(line)}</li>'
                    for name, line in LESSON_PARTS)
    if short:
        return (f'<h2>How every lesson works</h2>'
                f'<ol class="anatomy six">{tiles}</ol>')
    return (f'<h2>How every lesson works</h2>'
            f'<p>Every lesson follows the same structure.</p>'
            f'<ol class="anatomy">{tiles}</ol>{render(HOW_IT_WORKS)}')


def index_html(stages, meta, counts, vocab, sim=None, media=()):
    """
    Render the course's front page: the way in, the arm to try, where the
    real arm stands, and how far the course has got. `sim`: the lab's
    block, if there is a lab; `media`: the HOME_MEDIA keys whose files
    exist (docs/homepage.md).
    """
    robot = meta['robot']
    tracks = [st for st in stages if is_track(st)]
    stages = [st for st in stages if not is_track(st)]
    lessons = [le for st in stages for le in st['lessons']]
    total_minutes = sum(st['minutes'] for st in stages)
    free = [st for st in stages if st.get('price') == 'free']
    paid = [st for st in stages if st.get('price') != 'free']
    cost = (f"${sum(int(st['price'].strip('$')) for st in paid)}" if paid else '$0')
    ready, total = counts
    first = f'stage-{stages[0]["id"]}.html' if stages else 'index.html'

    parts = ['<section class="hero home">'
             f'<div class="eyebrow">{esc(meta["title"])} &middot; on the '
             f'{esc(robot["name"])}</div>'
             '<h1>Bring a real arm to life, with software you build</h1>'
             '<p class="lede">For engineers who want to work on robots. The arm\'s parts '
             'and 3D design are open, made by others; everything that makes it act is '
             'built here: its description, checked and completed, the driver for its '
             'servos, ROS 2 control, simulation, tests, perception and robot learning. It '
             'costs about $130 in parts, and it starts in your browser: you need no '
             'hardware to begin.</p>'
             '<p class="cta"><a class="button" href="#try">Try the arm now &rarr;</a>'
             f'<a href="{first}">Start with stage 1</a></p>'
             '</section>',
             course_card(meta, stages, counts, base='', sim=sim, facts=False,
                         go=[(first, 'Start with stage 1 &rarr;'),
                             ('lab.html', 'Open the full lab'),
                             ('robot.html', f'About the {esc(robot["name"])}')]),
             real_arm_html(robot, media, prefix='../')]
    parts.append(f'<p>{inline(meta["summary"])}</p>')
    parts.append(f'<p>{inline(robot["summary"])} <a href="robot.html">About the '
                 f'{esc(robot["name"])} &rarr;</a></p>')

    stats = [
        f'<div class="stat"><b>{len(lessons)}</b><span>lessons</span></div>',
        f'<div class="stat"><b>{len(stages)}</b><span>stages, each ending in a project</span></div>',
        f'<div class="stat"><b>~{round(total_minutes / 60)} h</b><span>of hands-on work</span></div>',
        (f'<div class="stat"><b>{len(free)} free</b><span>then '
         f'{paid[0]["price"]} per tier, {cost} for all</span></div>' if paid else
         f'<div class="stat"><b>Free</b><span>all {len(stages)} stages, '
         f'for now</span></div>'),
    ]
    if ready < total:
        stats.insert(1, f'<div class="stat"><b>{ready} of {total}</b>'
                        f'<span>written so far</span></div>')
    parts.append('<div class="stats">' + ''.join(stats) + '</div>')

    note = ('<div class="note"><strong>This is a live preview of an unfinished '
            'course.</strong> It is generated from the project as it actually '
            'stands, including what does not work yet. Where something is '
            'unproven or failing, the lesson says so.')
    if ready < total:
        note += (f' {total - ready} lessons are marked <em>planned</em>: what '
                 f'they teach is here, their steps on the {esc(robot["name"])} '
                 f'are not written yet.')
    parts.append(note + '</div>')
    # The simulation is in the course card above; every lesson and stage
    # page carries its own, and the Lab is in the course map.
    parts.append(how_it_works())
    parts.append('<h2>The course</h2>')
    parts.append(ladder_html(stages))
    if tracks:
        parts.append('<h2>Side tracks</h2>')
        parts.append(render(
            'Off the numbered path, for when you want to go further in one '
            'direction. Take one after the stage it builds on, or after the '
            'whole course. They are not counted in the lessons above.'))
        parts.append(ladder_html(tracks))

    tag_counts = {name: 0 for name in vocab}
    for le in lessons:
        for tag in le['tags']:
            tag_counts[tag] += 1
    shown = [name for name in vocab if tag_counts[name]]
    parts.append('<h2>Topics</h2>')
    parts.append(render(
        'Every lesson is tagged. Pick a topic to see each lesson that covers '
        'it, wherever it sits in the course, and what to read alongside.'))
    parts.append(tag_chips(shown, vocab, counts=tag_counts))
    parts.append('<p><a href="tags/index.html">Every topic, described &rarr;</a></p>')
    parts.append('<p><a href="glossary.html">Glossary of every term the course '
                 'introduces &rarr;</a></p>')
    parts.append('<p><a href="../reference.html">The project\'s reference '
                 'documentation &rarr;</a></p>')
    return '\n'.join(parts)


def robot_page(meta, stages, counts):
    """The course's robot: what it costs, what it teaches, and where it stands."""
    robot = meta['robot']
    ready, total = counts
    parts = ['<div class="crumbs"><a href="index.html">The course</a></div>',
             f'<section class="hero split">{robot_art(robot)}'
             f'<div class="eyebrow">{esc(robot["kind"])}</div>',
             f'<h1>{esc(robot["name"])} <span class="price">{esc(robot["price"])}</span></h1>'
             f'</section>',
             rewrite_links(render(robot['summary'])),
             '<h2>What it costs</h2>', rewrite_links(render(robot['price_note'])),
             (f'<p><a href="build.html">Parts, wiring and assembly steps &rarr;</a></p>'
              if meta.get('has_build') else ''),
             '<h2>What it teaches</h2><ul>']
    parts.extend(f'<li>{inline(t)}</li>' for t in robot['teaches'])
    parts.append('</ul>')
    parts.append('<h2>Where it stands</h2>' + rewrite_links(render(robot['status'])))

    parts.append('<h2>The course on it</h2><table class="syllabus"><tr>'
                 '<th>Stage</th><th>Ready</th><th>Planned</th></tr>')

    def row(st):
        done = sum(le['status'] == 'ready' for le in st['lessons'])
        return (f'<tr><td><a href="stage-{st["id"]}.html">{stage_name(st)}: '
                f'{esc(st["title"])}</a></td><td class="m">{done}</td>'
                f'<td class="m">{len(st["lessons"]) - done}</td></tr>')

    path = [st for st in stages if not is_track(st)]
    parts.extend(row(st) for st in path)
    parts.append(f'<tr><th>All</th><th>{ready}</th><th>{total - ready}</th></tr>')
    parts.extend(row(st) for st in stages if is_track(st))
    parts.append('</table>')
    if robot.get('read'):
        parts.append('<h2>Going deeper</h2>' + read_list(robot['read']))
    return '\n'.join(parts)


REFERENCE_INTRO = ('The project\'s own documentation, linked from the lessons that '
                   'need it. You do not have to read it in order.')


def reference_list(groups):
    """The reference's groups as lists of links."""
    parts = []
    for heading, items in groups:
        rows = ''.join(f'<li><a href="{doc_page(n)}">{esc(label)}</a></li>'
                       for n, label in items)
        parts.append(f'<div class="group"><h3>{esc(heading)}</h3><ul>{rows}</ul></div>')
    return '\n'.join(parts)


def reference_html(groups):
    """The reference as a section of the front page."""
    return '\n'.join(['<h2 id="reference">Reference</h2>', render(REFERENCE_INTRO),
                      reference_list(groups)])


def reference_page(groups):
    """The reference's own index page, reached from the course map and Learn."""
    count = sum(len(items) for _, items in groups)
    return '\n'.join([
        '<div class="eyebrow">Look it up</div><h1>Reference</h1>',
        render(f'{REFERENCE_INTRO} {count} pages in {len(groups)} sections; '
               'the map at the side follows you through them.'),
        reference_list(groups)])


def privacy_page():
    """
    What signing in keeps, and how to remove it. Written to match what
    vps/learner actually stores: change one, change the other. Google's
    consent screen asks for this page's address.
    """
    return '\n'.join([
        '<div class="eyebrow">Your data</div><h1>Privacy</h1>',
        render(
            'The course works without an account. Lab progress is kept in your browser '
            'first; signing in with Google only adds a copy that follows you to other '
            'devices.\n\n'
            '## What signing in keeps\n\n'
            '- **An identifier** derived from your Google account\'s ID, so the same '
            'account finds the same progress. The file holding it is named by a keyed '
            'hash, not by your name or email.\n'
            '- **Your name and email address**, as Google gives them, to show you which '
            'account you are signed in with. An email Google has not verified is not kept.\n'
            '- **Which lab tasks you have done**, by lesson.\n'
            '- **When the account was created and last signed in.**\n\n'
            'Nothing else. The course asks Google for your basic profile and email only '
            '(the `openid email profile` scopes), never for access to your mail, files or '
            'contacts. There are no analytics or advertising cookies, and nothing is sold '
            'or shared.\n\n'
            '## Cookies\n\n'
            'Two, both only after you press Sign in: a short-lived one that protects the '
            'sign-in itself (gone within ten minutes), and a session cookie that keeps you '
            'signed in for up to 30 days. Both are unreadable by scripts, sent only over '
            'HTTPS, and only to this course. The theme switch remembers your choice in your '
            'browser\'s storage; it never leaves your device.\n\n'
            '## Signing out and deleting\n\n'
            '**Sign out** (in the account menu at the top of every page) ends every '
            'session you have, on every device. **Delete my account** below removes the '
            'record above completely; progress already in this browser stays in this '
            'browser. You can also remove the course\'s access from your Google account at '
            '[myaccount.google.com/permissions](https://myaccount.google.com/permissions).'),
        '<p><button type="button" class="danger" id="delete-account" hidden>Delete my account'
        '</button></p>',
        render('The button appears when you are signed in. Questions: '
               '[3vnsystems.com](https://3vnsystems.com/).'),
    ])


def course_card(meta, view, counts, base, go, sim=None, facts=True, state=''):
    """
    One course in one look: a small drawing, the facts, and the way in.
    With `sim` (the course's own front page) the arm in the simulation sits
    under them, with a button per stage, and the card is #try. `base` is
    the course's folder as seen from the page ('' inside it); `go` is the
    (href, label) links at the foot, inside the folder, the first a button.
    The facts are counted, not claimed. `state`: the course's chip, shown
    beside its price where the course is one offer among others (Learn).
    """
    robot = meta['robot']
    ready, total = counts
    path = [st for st in view if not is_track(st)]
    minutes = sum(st['minutes'] for st in path)
    course = f'{base}index.html'
    paid = [st for st in path if st.get('price') != 'free']
    price = ('Free for now' if not paid else
             f'{sum(st.get("price") == "free" for st in path)} stages free, '
             f'then {paid[0]["price"]} a tier')
    written = (f'<div class="meter" title="{ready} of {total} lessons written">'
               f'<span style="width:{round(100 * ready / total) if total else 0}%">'
               f'</span></div>' if ready < total else '')
    so_far = f', {ready} written so far' if ready < total else ''
    lab = f'<div class="course-lab">{sim}</div>' if sim else ''
    stated = (f'<div class="stage-facts expect">{total} lessons in {len(path)} stages, '
              f'{hours(minutes)}{so_far}.</div>{written}' if facts else '')
    button = ' class="button"'
    links = ''.join(f'<a{button if n == 0 else ""} href="{base}{href}">{label}</a>'
                    for n, (href, label) in enumerate(go))
    card_id = ' id="try"' if sim else ''
    return (f'<article class="robot course-card{" with-lab" if sim else ""}"{card_id}>'
            f'<div class="course-head">{robot_art(robot, course)}<div class="body">'
            f'<div class="eyebrow">On the {esc(robot["name"])} &middot; '
            f'{esc(robot["kind"])}</div>'
            f'<h2><a href="{course}">{esc(meta["title"])}</a></h2>'
            f'<div class="states"><span class="price">{esc(price)}</span>{state}</div>'
            f'{stated}</div></div>'
            f'{lab}<p class="go">{links}</p></article>')


def learn_html(meta, view, counts):
    """
    Learn, learn/index.html: the courses, the seasons they grow in, what
    is planned, and the code, the roadmap and the reference
    (docs/company-site.md, "Learn"). Until 2026-12-22 this was the site's
    front page (docs/homepage.md). A card per course -- one today -- leads
    to the course's own front page, where the arm, the real arm's status
    and the stages are. Written as if at the site's root, and re-rooted
    where it is written.
    """
    robot = meta['robot']
    base = f'{meta["id"]}/'
    state, day = OFFERS['learn'][0][:2]
    parts = [
        '<section class="hero home">'
        '<div class="eyebrow">Learn &middot; courses in robotics software engineering</div>'
        '<h1>Courses on open robots</h1>'
        '<p class="lede">For engineers who want to work on robots. Each course takes an '
        'open robot, its parts and 3D design already made by others, and builds '
        'everything that makes it act: its description, the drivers for its hardware, '
        'control, simulation, tests, perception and learning. It starts in a simulation '
        'in your browser, with no hardware, and is checked on a real robot, with what '
        'works and what does not written down.</p>'
        '<p class="cta"><a class="button" href="#courses">See the courses &rarr;</a>'
        '<a href="roadmap.html">The roadmap</a></p>'
        '</section>',
        '<h2 id="courses">Courses</h2>',
        course_card(meta, view, counts, base, state=chip(state, day),
                    go=[('index.html', 'Open the course &rarr;'),
                        ('index.html#try', 'Try the arm in your browser'),
                        ('index.html#real-arm', f'The real {esc(robot["name"])}, dated')]),
        seasons_html(),
        '<h2>Planned</h2>' + offers_html('learn', 'planned', paged=False, course_id=meta['id'])
        + '<p class="pick">Decided, and not started. Each gets its own page when it runs.</p>',
        in_the_open_html(),
    ]
    return '\n'.join(parts)


#: The pictures of the real arm, in course/media/home/ and served from
#: media/home/. Each is optional: a page shows what is there and says
#: nothing of what is not (docs/company-site.md, "Pictures are
#: optional"). photo: 4:3, at most 200 KB, the front page's picture and
#: the clips' poster. clip: the course page's. chess: 10-20 s of a chess
#: move, muted, at most 2 MB, on the front page and Robot apps.
HOME_MEDIA = {'photo': 'home/arm-bench.webp', 'clip': 'home/arm-moving.mp4',
              'chess': 'home/chess-move.mp4'}

#: Where the site is served. Every link on it stays relative; this is
#: only for what has to be a whole address: a link preview's og:url and
#: og:image, and the listed pages' canonical addresses. Moving the site
#: means changing it here.
SITE_URL = 'https://3vnsystems.com/robotics/'

#: The picture a link to a listed page shows when it is shared
#: (og:image), in course/media/home/ and served from media/home/. 1200 x
#: 630, the shape the apps crop to. PNG or JPEG, not WebP: not every app
#: that draws a link preview reads WebP. Until there is a photo of the
#: real arm it is a card, the 3VN mark and the site's line (PNG, for its
#: flat colour); never a stand-in for the arm.
LINK_PREVIEW = {
    'file': 'home/link-preview.png', 'width': 1200, 'height': 630,
    'alt': 'The 3VN mark beside the words 3VN Robotics: the software that brings a robot '
           'to life. Courses, robot apps and solutions, on open robots.'}

#: What a search result or a shared link says of each company page:
#: {page: (description, og:title, og:description)}. Figures stay out of
#: them: they are counted on the page, and a preview is kept for days.
HEADS = {
    'index.html': (
        'We teach the software that brings a robot to life, run it as robot apps, and put '
        'it to work on your task: on open robots, in the open. Courses start in your '
        'browser, with no hardware. From 3VN Robotics.',
        '3VN Robotics: the software that brings a robot to life',
        'Courses, robot apps and solutions, on open robots. What is live, in trials and '
        'planned, each with its date.'),
    'learn/index.html': (
        'Courses in robotics software engineering: take an open robot and build everything '
        'that makes it act, from its description and drivers to control, simulation, tests '
        'and learning. Starts in your browser with no hardware. From 3VN Robotics.',
        'Learn: courses on open robots, from 3VN Robotics',
        'Courses that start in your browser and are checked on a real robot. First: '
        'Robotics Software Engineering, on the SO-101 arm.'),
    'apps/index.html': (
        'Robot apps from 3VN Robotics: skills a real robot runs, built on what the course '
        'builds. The chess player is in trials on the SO-101 arm, every try recorded.',
        'Robot apps, from 3VN Robotics',
        'The chess player is in trials on a real SO-101 arm. Every try is recorded and '
        'counted.'),
    'solutions/index.html': (
        'Your task, done with an open robot arm: assess, simulate, trial, run. What a '
        'low-cost open arm can and cannot do yet, and how to reach 3VN Robotics.',
        'Solutions: your task, with an open arm',
        'Assess, simulate, trial, run: what exists for each step today, and what does not.'),
}


def head_meta(name, preview):
    """A listed company page's description, canonical address and link preview."""
    description, title, summary = HEADS[name]
    url = SITE_URL + name[:-len('index.html')]
    return '\n'.join(filter(None, [
        f'<meta name="description" content="{esc(description)}">',
        f'<link rel="canonical" href="{url}">',
        f'<meta property="og:title" content="{esc(title)}">',
        f'<meta property="og:description" content="{esc(summary)}">',
        '<meta property="og:type" content="website">',
        '<meta property="og:site_name" content="3VN Robotics">',
        f'<meta property="og:url" content="{url}">',
        link_preview_head() if preview else '']))


def link_preview_head():
    """The og:image, at its whole address, and the card to show it."""
    return (f'<meta property="og:image" content="{SITE_URL}{MEDIA_URL}{LINK_PREVIEW["file"]}">\n'
            f'<meta property="og:image:width" content="{LINK_PREVIEW["width"]}">\n'
            f'<meta property="og:image:height" content="{LINK_PREVIEW["height"]}">\n'
            f'<meta property="og:image:alt" content="{esc(LINK_PREVIEW["alt"])}">\n'
            '<meta name="twitter:card" content="summary_large_image">')


#: The site's robots.txt. Crawlers read it only where the site is served
#: at the root of a domain: under 3vnsystems.com/robotics/ they read the
#: domain's own (3vnsystems-homepage). It disallows only api/, the
#: learner service, which has nothing to find. The unlisted pages are not
#: disallowed: each says noindex itself, and a crawler must fetch a page
#: to read that.
ROBOTS_TXT = """\
# 3VN Robotics. The front page, Learn, Robot apps, Solutions, the course
# and its lab are open to search engines. Every other page says noindex
# itself, so none is disallowed here: a crawler has to fetch a page to
# read its noindex.
User-agent: *
Disallow: /api/
"""

#: Where the real arm stands, newest first: (date, done, what, page). The
#: front page and the course page show it as written, so each line is a
#: fact with its date, and changing it is one line here. done: True
#: works, False not yet.
ARM_STATUS = [
    ('2026-12-16', True, 'Wrist camera fitted, its lens and its place on the arm measured',
     'so101.html'),
    ('2026-12-13', False, 'Pick and place with a trained policy (ACT): it touched the block, '
     'and picked it in 0 of 6 runs', 'so101.html'),
    ('2026-12-12', True, 'Moves through ROS 2 on the real arm, holding its pose under torque',
     'so101.html'),
    ('2026-12-08', True, 'Calibrated, and driven from a laptop over USB', 'so101.html'),
]

#: The course's seasons: (name, robot, line, state, page or None, chip
#: or None). The chip is (state, day) as on every offer (OFFERS). When
#: Season 2 opens, its state becomes 'now' and its chip Live, as Season
#: 1's are today (docs/homepage.md).
SEASONS = [
    ('Season 1', 'The SO-101 on a laptop',
     'One arm, five joints and a jaw. Everything from a dev container to a trained policy.',
     'now', 'so101.html', ('live', '2026-11-15')),
    ('Season 2', 'The XLeRobot, part by part',
     'The same arm on a mobile base, grown one part at a time. A Jetson as a bonus.',
     'planned', 'xlerobot.html', ('planned', '2026-12-07')),
    ('Season 3', 'More than one robot',
     'A fleet, perhaps. Open until Season 2 says what it needs.', 'open', None, None),
]


def status_rows(rows):
    """Dated lines, each marked works or not yet by a shape and a word, not colour alone."""
    return ''.join(
        f'<li class="{"ok" if done else "no"}"><span class="mark" aria-hidden="true">'
        f'{"&#10003;" if done else "&#10007;"}</span><span class="vh">'
        f'{"Works" if done else "Not yet"}: </span><a href="{page}">{esc(what)}</a>'
        f'<time datetime="{day}">{day}</time></li>'
        for day, done, what, page in rows)


def real_arm_html(robot, media, prefix=''):
    """
    The real arm: a photo or a clip if there is one, and where it stands,
    dated. The page claims what ARM_STATUS records, and no more. `prefix`
    leads from the page to the site's root, where media/home/ is.
    """
    name = esc(robot['name'])
    media_url = prefix + MEDIA_URL
    shot = ''
    if 'clip' in media:
        poster = f' poster="{media_url}{HOME_MEDIA["photo"]}"' if 'photo' in media else ''
        shot = (f'<figure class="arm-shot"><video controls muted playsinline preload="none"'
                f'{poster} src="{media_url}{HOME_MEDIA["clip"]}"></video>'
                f'<figcaption>The {name} on the bench, driven by the same code as the '
                'simulation.</figcaption></figure>')
    elif 'photo' in media:
        shot = (f'<figure class="arm-shot"><img src="{media_url}{HOME_MEDIA["photo"]}" '
                f'alt="The {name} arm on a workbench, clamped to the table, with a small '
                'camera on its wrist" loading="lazy" width="800" height="600">'
                f'<figcaption>The {name} on the bench.</figcaption></figure>')
    return (f'<section class="real-arm{" with-shot" if shot else ""}" id="real-arm">'
            f'<h2>On a real arm, too</h2>{shot}'
            f'<div class="status"><p>The course is taught in simulation and checked on a '
            f'real {name}. What works on it, and what does not yet:</p>'
            f'<ul class="arm-status">{status_rows(ARM_STATUS)}</ul>'
            '<p class="pick">Updated as it happens. The failures stay listed.</p></div>'
            '</section>')


def seasons_html():
    """The seasons, side by side: one now, one planned, one open."""
    def title(robot, page):
        return f'<a href="{page}">{esc(robot)}</a>' if page else esc(robot)
    cards = ''.join(
        f'<li class="{state}"><div class="eyebrow">{esc(season)}'
        f'{"" if state_chip else f" &middot; {state}"}</div>'
        f'{chip(*state_chip) if state_chip else ""}'
        f'<b>{title(robot, page)}</b><span>{esc(line)}</span></li>'
        for season, robot, line, state, page, state_chip in SEASONS)
    return f'<h2>One course, grown in seasons</h2><ol class="seasons">{cards}</ol>'


#: The repository every page is generated from. Public, Apache-2.0.
REPO_URL = 'https://github.com/narsi97/3vn-robotics'


def in_the_open_html():
    """
    The proof that is not a picture: the code, the plan, and the reasons,
    each one click away.
    """
    tiles = [
        (REPO_URL, 'The code', 'Apache 2.0',
         'Every lesson, the lab and the arm\'s own drivers, in one public repository. '
         'This page is generated from it.'),
        ('roadmap.html', 'The roadmap', 'where it stands',
         'What is done, what is in progress on the real arm, and what comes next.'),
        ('reference.html', 'The reference', 'and the decisions',
         'How the system is built, and why: the architecture, the tests, and each '
         'decision written down as it was made.'),
    ]
    cards = ''.join(
        f'<a class="tile" href="{href}"><div class="eyebrow">{esc(tag)}</div>'
        f'<b>{esc(name)}</b><span>{esc(line)}</span></a>'
        for href, name, tag, line in tiles)
    return f'<h2>Built in the open</h2><div class="tiles">{cards}</div>'


# ---------------------------------------------------------------- company

#: An offer's state (docs/company-site.md, decision 2): the chip's word,
#: what a screen reader hears before its date, and its shape in a 10 x 10
#: box, so colour is never all it says (DESIGN.md rule 7). The colours
#: are the tokens' (shell.css, .state-chip).
STATES = {
    'live': ('Live', 'since',
             '<circle cx="5" cy="5" r="4.2" fill="currentColor"/>'),
    'trials': ('In trials', 'since',
               '<circle cx="5" cy="5" r="3.7" fill="none" stroke="currentColor" '
               'stroke-width="1.4"/><path d="M5 1.3a3.7 3.7 0 0 0 0 7.4z" fill="currentColor"/>'),
    'enquiries': ('Taking enquiries', 'since',
                  '<rect x="1" y="2.2" width="8" height="5.6" rx="1" fill="none" '
                  'stroke="currentColor" stroke-width="1.3"/><path d="M1.4 2.8 5 5.6l3.6-2.8" '
                  'fill="none" stroke="currentColor" stroke-width="1.3" '
                  'stroke-linejoin="round"/>'),
    'planned': ('Planned', 'decided',
                '<circle cx="5" cy="5" r="3.7" fill="none" stroke="currentColor" '
                'stroke-width="1.4"/>'),
}


def chip(state, day):
    """A status chip: the state's shape and word, and the day it took that state."""
    word, says, shape = STATES[state]
    return (f'<span class="state-chip" data-state="{state}"><svg viewBox="0 0 10 10" '
            f'aria-hidden="true">{shape}</svg>{word}<span class="vh"> {says}</span> '
            f'<time datetime="{day}">{day}</time></span>')


#: What each door offers, live or planned: (state, day, name, page, line).
#: `page` is from the site's root ({course} is the course's folder), or
#: None while there is none; `day` is the day it took that state
#: (docs/company-site.md, "Every claim, and where it comes from"). The
#: first offer's state is its door's. The front page and the doors' own
#: pages read this, so a change of state is one line here.
OFFERS = {
    'learn': [
        ('live', '2026-11-15', 'Robotics Software Engineering', '{course}/index.html',
         'The first course, on the SO-101 arm.'),
        ('live', '2026-12-01', 'The lab', '{course}/lab.html',
         'The arm in your browser, with tasks for the lessons.'),
        ('planned', '2026-12-07', 'Season 2: the XLeRobot', 'xlerobot.html',
         'The same arm on a mobile base, grown part by part.'),
        ('planned', '2026-12-22', 'Workshops', None, ''),
        ('planned', '2026-12-22', 'Beginner robots, for children', None, ''),
        ('planned', '2026-12-22', 'Courses on robots built here', None, ''),
    ],
    'apps': [
        ('trials', '2026-12-21', 'The chess player', 'apps/index.html#chess',
         'The SO-101 plays chess on a real board.'),
        ('planned', '2026-12-22', 'Medical-kit packing', None, ''),
        ('planned', '2026-12-22', 'Remote robot sessions', None,
         'Connect to a real arm from your browser.'),
        ('planned', '2026-12-22', "Open to other people's robots and apps", None, ''),
    ],
    'solutions': [
        ('enquiries', '2026-12-22', 'Your task, with an open arm', 'solutions/index.html', ''),
    ],
}


def offers_html(door, state, paged=True, course_id=''):
    """
    A door's offers in one state, a line each with its chip. paged=False
    keeps only those with no page of their own yet (a planned season has
    its card in the seasons instead).
    """
    items = []
    for st, day, name, page, line in OFFERS[door]:
        if st != state or (page and not paged):
            continue
        label = (f'<a href="{page.format(course=course_id)}">{esc(name)}</a>' if page
                 else esc(name))
        more = f' <span>{esc(line)}</span>' if line else ''
        items.append(f'<li>{chip(st, day)}<b>{label}</b>{more}</li>')
    return f'<ul class="offers">{"".join(items)}</ul>' if items else ''


#: The chess player's trials as the user confirmed them on 2026-12-22,
#: counted from its 35 records on branch chess/app (docs/company-site.md,
#: decision 9). Shown until the records are in this checkout; from then
#: on chess_facts() counts them at every build.
CHESS_CONFIRMED = {'tried': 35, 'done': 13, 'first': '2026-12-21', 'last': '2026-12-22',
                   'median_s': 89}


def chess_facts(root):
    """
    The chess player's trials, counted from its records,
    datasets/trials/chess-*.yaml (one per move it tried), when they are in
    this checkout; else CHESS_CONFIRMED. tried: the records with an
    outcome; done: those whose outcome is 'done'; median_s: the median
    cycle time of the moves done, in whole seconds; first and last: the
    days of the first and the latest record.
    """
    tried, cycles, days = 0, [], []
    for path in sorted((root / 'datasets' / 'trials').glob('chess-*.yaml')):
        record = yaml.safe_load(path.read_text()) or {}
        if not isinstance(record, dict) or not record.get('outcome'):
            continue
        tried += 1
        day = re.match(r'chess-(\d{4}-\d{2}-\d{2})', path.name)
        days.append(str(record.get('date') or (day.group(1) if day else '')))
        if record['outcome'] == 'done' and record.get('cycle_s') is not None:
            cycles.append(float(record['cycle_s']))
    if not tried:
        return dict(CHESS_CONFIRMED)
    cycles.sort()
    middle = len(cycles) // 2
    median = (cycles[middle] if len(cycles) % 2 else
              (cycles[middle - 1] + cycles[middle]) / 2) if cycles else 0
    days = sorted(d for d in days if d)
    return {'tried': tried, 'done': len(cycles), 'first': days[0] if days else '',
            'last': days[-1] if days else '', 'median_s': round(median)}


def course_facts(view, counts):
    """The course's counted facts, as the cards state them."""
    ready, total = counts
    path = [st for st in view if not is_track(st)]
    lab = build_lab.lab_lessons(view)
    return {'total': total, 'ready': ready, 'stages': len(path),
            'hours': hours(sum(st['minutes'] for st in path)),
            'free': all(st.get('price') == 'free' for st in path),
            'lab_lessons': len(lab),
            'lab_tasks': sum(len(le['lab'].get('tasks') or []) for le in lab)}


def chess_clip(media, prefix=''):
    """The chess clip, if there is one, with the photo as its poster."""
    if 'chess' not in media:
        return ''
    url = prefix + MEDIA_URL
    poster = f' poster="{url}{HOME_MEDIA["photo"]}"' if 'photo' in media else ''
    return (f'<figure class="arm-shot"><video controls muted playsinline preload="none"'
            f'{poster} src="{url}{HOME_MEDIA["chess"]}"></video>'
            '<figcaption>The arm making a chess move on a real board.</figcaption></figure>')


def doors_section(meta, view, counts, chess):
    """
    The three doors, a card each: its chip, one sentence, its counted
    facts, what is planned, and the way in (docs/company-site.md).
    """
    robot = esc(meta['robot']['name'])
    course = f'{meta["id"]}/'
    f = course_facts(view, counts)
    written = f', {f["ready"]} written' if f['ready'] < f['total'] else ''
    learn = (f'<li><a href="{course}index.html">{esc(meta["title"])}</a>, on the {robot}: '
             f'<b>{f["total"]}</b> lessons in <b>{f["stages"]}</b> stages, {f["hours"]}'
             f'{written}.{" Free for now." if f["free"] else ""}</li>'
             f'<li><a href="{course}lab.html">The lab</a>: <b>{f["lab_tasks"]}</b> tasks in '
             f'<b>{f["lab_lessons"]}</b> lessons, in your browser.</li>')
    apps = (f'<li><a href="apps/index.html#chess">The chess player</a>, on the real {robot}: '
            f'<b>{chess["done"]}</b> of <b>{chess["tried"]}</b> moves done, {chess["first"]} '
            f'to {chess["last"]}.</li>'
            f'<li>A median of <b>{chess["median_s"]} s</b> for each move done. Every try is '
            'recorded.</li>')
    solutions = ('<li>Assess, simulate, trial, run: each step shows what already exists '
                 'for it.</li>'
                 '<li>A pilot, then a monthly fee that keeps the robot running and '
                 'improving.</li>'
                 '<li>No customer task has been run yet.</li>')

    def planned(door):
        items = ''.join(
            f'<li><svg viewBox="0 0 10 10" aria-hidden="true">{STATES["planned"][2]}</svg>'
            f'<span>{esc(name)}</span> <time datetime="{day}">{day}</time></li>'
            for st, day, name, _, _ in OFFERS[door] if st == 'planned')
        return f'<div class="next"><h3>Planned</h3><ul>{items}</ul></div>' if items else ''

    cards = [
        ('learn', 'Learn', 'Courses on open robots. They start in your browser, with no '
         'hardware, and are checked on a real one.', learn),
        ('apps', 'Robot apps', 'Skills a real robot runs, built on what the course builds.',
         apps),
        ('solutions', 'Solutions', 'Your task, done with an open arm, if it can be: we say '
         'yes, not yet or no.', solutions),
    ]
    out = []
    for door, title, line, facts in cards:
        state, day = OFFERS[door][0][:2]
        href = f'{door}/index.html'
        out.append(f'<article class="door" id="door-{door}"><h2>{title}</h2>{chip(state, day)}'
                   f'<p class="line">{line}</p><ul class="facts">{facts}</ul>{planned(door)}'
                   f'<p class="go"><a href="{href}">{title} &rarr;</a></p></article>')
    return f'<section class="doors" aria-label="Three ways in">{"".join(out)}</section>'


def loop_html():
    """
    How the three feed each other: a small drawing, coloured by the
    stylesheet, every arrow with its words as text; and the same
    sentences as a list, for anyone who does not see it.
    """
    svg = (
        '<svg class="loop" viewBox="0 0 420 300" role="img" aria-labelledby="loop-t">'
        '<title id="loop-t">Learn, Robot apps and Solutions, in a loop</title>'
        '<g class="node"><rect x="12" y="40" width="116" height="52" rx="12"/>'
        '<text x="70" y="63">Learn</text>'
        '<text class="sub" x="70" y="81">on open projects</text></g>'
        '<g class="node"><rect x="292" y="40" width="116" height="52" rx="12"/>'
        '<text x="350" y="63">Robot apps</text>'
        '<text class="sub" x="350" y="81">skills robots run</text></g>'
        '<g class="node"><rect x="152" y="234" width="116" height="52" rx="12"/>'
        '<text x="210" y="257">Solutions</text>'
        '<text class="sub" x="210" y="275">customers&#8217; tasks</text></g>'
        '<path class="arrow" d="M132,66 H280"/><path class="head" d="M288,66 l-9,-5 v10 z"/>'
        '<text class="say" x="210" y="40">apps reuse what</text>'
        '<text class="say" x="210" y="55">the course builds</text>'
        '<path class="arrow" d="M350,96 V260 H280"/><path class="head" d="M272,260 l9,-5 v10 z"/>'
        '<text class="say end" x="340" y="164">Solutions take</text>'
        '<text class="say end" x="340" y="179">them to customers</text>'
        '<path class="arrow" d="M148,260 H70 V104"/><path class="head" d="M70,96 l-5,9 h10 z"/>'
        '<text class="say start" x="82" y="149">their tasks come</text>'
        '<text class="say start" x="82" y="164">back as new apps</text>'
        '<text class="say start" x="82" y="179">and lessons</text>'
        '</svg>')
    says = ('<ol class="loop-says">'
            '<li><b>Learn.</b> Students learn on the open projects: an open arm, and the '
            'course&#8217;s own code, in public.</li>'
            '<li><b>Robot apps</b> reuse what the course builds. The chess player runs on its '
            'servo-bus code, kinematics, pick and place and wrist camera.</li>'
            '<li><b>Solutions</b> take them to customers, a task at a time.</li>'
            '<li><b>Customers&#8217; tasks</b> come back as new apps and lessons.</li></ol>')
    return (f'<section class="loop-wrap"><h2>How the three feed each other</h2>'
            f'<div class="loop-row">{svg}{says}</div></section>')


def contact_html():
    """How to reach 3VN Robotics: one address, and what helps to say (#contact)."""
    return ('<section class="contact" id="contact"><h2>Tell us about your task</h2>'
            f'<p>Write to <a href="mailto:{CONTACT}">{CONTACT}</a>. It helps to say:</p>'
            '<ul><li>what the arm would pick up: size, weight, material, and how many '
            'kinds;</li>'
            '<li>where it would put them, and how exactly;</li>'
            '<li>how many an hour or a day you need;</li>'
            '<li>what a failure costs you: a part on the floor, a broken part, a stopped '
            'line;</li>'
            '<li>who works near where the arm would be.</li></ul>'
            '<p>We reply by email. A first answer may well be &ldquo;not yet&rdquo; or '
            '&ldquo;no&rdquo;, for the reasons in <a href="for-small-businesses.html">the '
            'guide</a>. For a course or a workshop, write to the same address.</p>'
            '</section>')


def company_html(meta, view, counts, chess, media):
    """
    The front page of 3VN Robotics (docs/company-site.md): one line and
    one picture, the three doors with their chips and counted facts, how
    the three feed each other, the proof, dated, and how to reach us.
    Without a photo the hero keeps the arm's line drawing; without a clip
    the proof is the dated list alone.
    """
    robot = meta['robot']
    name = esc(robot['name'])
    course = f'{meta["id"]}/'
    if 'photo' in media:
        picture = (f'<figure class="art hero-shot"><img src="{MEDIA_URL}{HOME_MEDIA["photo"]}" '
                   f'alt="The {name} arm on a workbench, clamped to the table, with a small '
                   'camera on its wrist" width="800" height="600"></figure>')
    else:
        picture = robot_art(robot, f'{course}index.html')
    hero = ('<section class="hero split company">'
            '<div class="eyebrow">3VN Robotics</div>'
            '<h1>The software that brings a robot to life</h1>'
            f'{picture}'
            '<p class="lede">We teach it, run it as robot apps, and put it to work on your '
            'task: on open robots, and in the open.</p>'
            f'<p class="cta"><a class="button" href="{course}index.html#try">Try the arm in '
            'your browser &rarr;</a><a href="#contact">Tell us about your task</a></p>'
            '</section>')
    rows = [(chess['last'], True,
             f'The chess player: {chess["done"]} of {chess["tried"]} moves done on the real '
             f'arm since {chess["first"]}. The others were stopped by its own checks, or by '
             'a person', 'apps/index.html#chess')] + ARM_STATUS
    proof = ('<section class="proof" id="proof"><h2>What runs today, dated</h2>'
             f'{chess_clip(media)}<ul class="arm-status">{status_rows(rows)}</ul>'
             '<p class="pick">Updated as it happens. The failures stay listed.</p>'
             '<p class="open-links">Built in the open: '
             f'<a href="{REPO_URL}">the code</a> (Apache 2.0) &middot; '
             '<a href="roadmap.html">the roadmap</a> &middot; '
             '<a href="reference.html">the reference and its decisions</a></p></section>')
    return '\n'.join([hero, doors_section(meta, view, counts, chess), loop_html(), proof,
                      contact_html()])


def apps_html(meta, chess, media, prefix):
    """
    Robot apps, apps/index.html: the chess player, counted from its
    records, how an app is made, and what is planned. `prefix` leads from
    the page to the site's root, for the clip; links are re-rooted where
    the page is written.
    """
    robot = esc(meta['robot']['name'])
    state, day = OFFERS['apps'][0][:2]
    stopped = chess['tried'] - chess['done']
    return '\n'.join([
        '<section class="hero home">'
        '<div class="eyebrow">Robot apps &middot; 3VN Robotics</div>'
        '<h1>Skills a real robot runs</h1>'
        '<p class="lede">An app is a skill a real robot runs: it looks, plans and moves, and '
        'it writes down every try. Each is built on what the course builds. The first is in '
        f'trials on the {robot}.</p>'
        '</section>',
        f'<section class="app" id="chess"><h2>The chess player</h2>{chip(state, day)}'
        f'<p>The {robot} plays chess on a real board. It finds the board with its wrist '
        'camera, plans each move and carries the piece, and it writes down every try.</p>'
        f'{chess_clip(media, prefix)}'
        '<div class="stats">'
        f'<div class="stat"><b>{chess["done"]} of {chess["tried"]}</b>'
        '<span>moves done on the real arm</span></div>'
        f'<div class="stat"><b>{chess["median_s"]} s</b>'
        '<span>the median time of a move done</span></div>'
        f'<div class="stat"><b class="day">{chess["first"]}</b><span>its first try; the '
        f'latest was {chess["last"]}</span></div></div>'
        f'<p class="pick">Counted from its records, one for every move it tried. The other '
        f'{stopped} were stopped by the arm&#8217;s own checks, such as an empty jaw or a '
        'sagging supply, or by a person at the arm.</p>'
        '<p>It runs on a laptop beside the arm. It is not online: there is no way to play '
        'it from here yet.</p></section>',
        '<h2>How an app is made</h2>'
        f'<p>From what <a href="{meta["id"]}/index.html">the course</a> builds. The chess '
        'player is built on the course&#8217;s own servo-bus code, kinematics, pick and '
        'place and wrist camera. Every app keeps a record of each try, so what this page '
        'says of it is counted, not claimed.</p>',
        '<h2>Planned</h2>' + offers_html('apps', 'planned')
        + '<p class="pick">Decided, and not started. Each gets its place here when it '
        'runs.</p>',
        '<h2>A task for a robot?</h2>'
        '<p><a href="solutions/index.html">Solutions</a> says how a task is taken on, from '
        'the first answer to a robot that runs it, and how to reach us.</p>',
    ])


def solutions_html(meta):
    """
    Solutions, solutions/index.html: a customer's task in four steps,
    each with what already exists for it, then what the arm cannot do
    yet, safety, and contact. It grows out of the guide for businesses
    (docs/for-small-businesses.md), which it links for the detail.
    """
    robot = meta['robot']
    name = esc(robot['name'])
    state, day = OFFERS['solutions'][0][:2]
    price = robot.get('price', '')
    steps = [
        ('Assess', ('live', '2026-12-21'),
         'Yes, not yet or no, for your task, and why. The guide: <a '
         'href="for-small-businesses.html">Is an open arm right for your task?</a>'),
        ('Simulate', ('live', '2026-12-01'),
         f'Your task on the arm in your browser first, in <a href="{meta["id"]}/lab.html">the '
         'lab</a>. The lab is kinematic: it shows where the arm reaches and how it moves, '
         'with no physics, so it cannot say whether a grip holds.'),
        ('Trial', ('trials', '2026-12-21'),
         'A measured run on your own parts, every try recorded, the way <a '
         'href="apps/index.html#chess">the chess player</a> records its own.'),
        ('Run', ('planned', '2026-12-22'),
         'A pilot, then a monthly fee that keeps the robot running and improving: robots '
         'as a service (RaaS). No price is set yet.'),
    ]
    items = ''.join(
        f'<li><span class="n" aria-hidden="true">{n}</span><b>{step}</b>{chip(*st)}'
        f'<p>{text}</p></li>'
        for n, (step, st, text) in enumerate(steps, 1))
    cost = (f', for {esc(price)} in parts, the price of the {name} the course runs on'
            if price else '')
    return '\n'.join([
        '<section class="hero home">'
        '<div class="eyebrow">Solutions &middot; 3VN Robotics</div>'
        '<h1>Your task, done with an open arm</h1>'
        f'{chip(state, day)}'
        '<p class="lede">Some jobs are small, light and repeated: parts into bins, samples '
        f'into racks, kits into trays. An open arm can take some of them on{cost}. We take '
        'a task in four steps, and each shows what already exists for it. No customer task '
        'has been run yet.</p>'
        '<p class="cta"><a class="button" href="#contact">Tell us about your task '
        '&rarr;</a><a href="for-small-businesses.html">Read the guide</a></p>'
        '</section>',
        f'<h2>Four steps</h2><ol class="phases">{items}</ol>',
        '<h2>What the arm cannot do yet</h2>'
        f'<ul><li>The {name} is a hobby-grade arm: 3D-printed plastic and six small hobby '
        'servos. It is not an industrial arm.</li>'
        '<li>Its payload, reach, repeatability and pick success rate are not measured yet. '
        'The guide leaves them blank, marked planned, rather than guess.</li>'
        '<li>Nothing has run unattended.</li>'
        '<li>It is not for anything heavy, fast or needing sub-millimetre placement, for '
        'food, medicine or anything regulated, or where a failure could hurt someone.</li>'
        '</ul>'
        '<p>The full answer, with what is measured and where each figure comes from, is in '
        '<a href="for-small-businesses.html">the guide</a>.</p>',
        '<h2>Safety</h2>'
        '<p>Software limits are not a safety system. Nothing on the arm senses a hand in '
        'its way, and it has no emergency stop until one is fitted. Whether a robot is '
        'safe in your workplace is your decision; <a href="safety.html">the safety '
        'page</a> and <a href="for-small-businesses.html#safety-and-responsibility">the '
        'guide</a> say what the limits do, and what they do not.</p>',
        contact_html(),
    ])


# ------------------------------------------------------------------ build

REDIRECT = """<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="robots" content="noindex, nofollow">
<meta http-equiv="refresh" content="0; url={target}">
<title>Moved — 3VN Robotics</title></head>
<body><p><a href="{target}">This page has moved.</a></p></body></html>
"""


def relink_docs(html, doc_pages):
    """
    Point a robot's pages at the shared docs one directory up.

    Lessons live in site/<robot>/ and link docs as `viewing.html`, which
    is right at the top level and wrong one level down. Only names that
    ARE doc pages move, so lesson-to-lesson links stay where they are.
    """
    def fix(match):
        name, anchor = match.group(1), match.group(2) or ''
        return f'href="../{name}{anchor}"' if name in doc_pages else match.group(0)
    return re.sub(r'href="([^"/:#]+\.html)(#[^"]*)?"', fix, html)


def write_flow(fwrite, flow, root, folder, view, finished, stage_sim, lab_model):
    """
    <course>/flow.html: the build-up page, with the lab's finished sorting
    scene inline (the last stage that has one, as the stage page shows it).
    Without the lab (a checkout that never fetched the meshes) the page is
    still written, as the list of steps alone: its panel stays hidden and
    no script loads, because there would be nothing for it to read.
    """
    scene_stage = next((st for st in reversed(view) if 'sort' in finished[st['id']][0]), None)
    lab_html = stage_sim(scene_stage) if scene_stage and lab_model else ''
    body = build_flow.render_body(flow, lab_html, build_flow.controller_rate(root), esc)
    extra = {}
    if lab_model:
        script = 'lab/flow.js'   # the lab's own (lab/flow.js), served at the same path
        digest = build_show.script_version(root, script)
        shutil.copyfile(root / script, folder / script)
        # After lab.js (the page's module, in <head>), so the lab it reads
        # is already starting; flow.js also waits for the lab's own event.
        body += f'\n<script type="module" src="{script}?v={digest}"></script>'
        extra = {'module': f'lab/lab.js?v={lab_model["version"]}',
                 'head_extra': build_lab.INLINE_NOSCRIPT_STYLE}
    fwrite('flow.html', 'From the model to the motor', body,
           extra_style=(build_lab.LAB_STYLE if lab_model else '') + build_flow.STYLE,
           family='ai', **extra)


def build(root, out, stages, meta, tags):
    """Render the whole site into `out`. Returns the page count."""
    docs = root / 'docs'
    out.mkdir(parents=True, exist_ok=True)
    assembly = build_assembly.load(root, meta['robot']['profile'])
    flow = build_flow.load(root)
    meta = dict(meta, has_build=assembly is not None, has_flow=flow is not None)

    version = (root / 'VERSION').read_text().strip() if (root / 'VERSION').exists() else ''
    # git is absent inside the build image, so the commit is passed in.
    commit = (run(['git', 'rev-parse', '--short', 'HEAD'], root)
              or os.environ.get('THREEVN_GIT_COMMIT', '')[:7])
    stamp = f'v{version} · {commit or "no commit"} · built {datetime.date.today().isoformat()}'

    # shell.css is the same file on every page; its address carries a hash
    # of it, so a page never meets yesterday's copy from a cache.
    shell_v = hashlib.sha256(shell_css().encode()).hexdigest()[:10]

    def page(title, body, home='index.html', door=None, side='', label='', toc='',
             body_class='', extra_style='', module='', head_extra='', family='',
             listed=False, head_meta=''):
        # A page with a side map is framed: map, page, and -- when the page
        # is long enough to have one -- its outline. Without one (the front
        # pages) it is the page alone, at reading width. Only a `listed`
        # page goes without noindex. `door` is the header's door it is
        # under: learn, apps, solutions or lab. `head_meta` goes right
        # after the title, ahead of the style, for link-preview fetchers
        # that read only the start of a page.
        toggle = menu = wide = ''
        if side:
            body = (f'<div class="frame{" has-toc" if toc else ""}">'
                    f'<aside class="side" aria-label="{label}">{side}</aside>'
                    f'<main>{body}</main>{toc}</div>')
            # autocomplete=off: or Back would restore it ticked, the map open.
            toggle = '<input type="checkbox" id="menu" class="vh" autocomplete="off">'
            menu = ('<label class="menu-btn" for="menu"><i aria-hidden="true"></i>'
                    '<span class="open">Menu</span><span class="shut">Close</span></label>')
            wide = ' wide'
        else:
            body = f'<main>{body}</main>'
        # The shared files (shell.css, the scripts, the icons) sit at the
        # site's root, beside the front page `home` names.
        root = home[:-len('index.html')]
        return PAGE.format(root=root, shell_v=shell_v,
                           robots='' if listed else
                           '\n<meta name="robots" content="noindex, nofollow">',
                           head_meta=f'\n{head_meta}' if head_meta else '',
                           title=esc(title), style=STYLE + extra_style, meta=stamp,
                           body=body, home=home, mark=MARK,
                           doors=doors_html(door, root, meta['id']),
                           repo=REPO_URL, contact=CONTACT,
                           toggle=toggle, menu=menu, wide=wide, theme=THEME_SWITCH,
                           body_class=(f' class="{body_class}"' if body_class else '')
                           + (f' data-family="{family}"' if family else ''),
                           module=(f'\n<script type="module" src="{module}"></script>'
                                   if module else ''),
                           head_extra=f'\n{head_extra}' if head_extra else '')

    written = [source.name for source in sorted(docs.glob('*.md'))]
    groups = reference_groups(docs, written)
    order = [(name, label, heading) for heading, items in groups for name, label in items]

    def shared(name, title, body, side=None, door='learn', label='Reference', **extra):
        # The pages at the top level: the reference and its docs (under
        # Learn), privacy, and the front page. side=None is a reference
        # page, with the reference's map; side='' is no map at all, at
        # reading width.
        body, toc = outline(body)
        if side is None:
            side = reference_nav(groups, meta, name)
        (out / name).write_text(page(title, body, door=door, side=side, label=label,
                                     toc=toc, **extra))

    for position, (name, label, _) in enumerate(order):
        html = rewrite_links(render((docs / name).read_text()))
        shared(doc_page(name), label, doc_frame(order, position, html))
    shared('reference.html', 'Reference', reference_page(groups))
    shared('privacy.html', 'Privacy', privacy_page(), side='', door=None)
    doc_pages = {p.name for p in out.glob('*.html')}

    view = course_view(stages, meta)
    counts = coverage(view)
    vocab = {tag['slug']: tag for tag in tags}
    folder = out / meta['id']
    folder.mkdir(exist_ok=True)
    by_id = {le['id']: le for st in view for le in st['lessons']}

    sequence = []
    for stage in view:
        sequence.extend(('lesson', le) for le in stage['lessons'])
        sequence.append(('project', stage['project']))

    names = {'index.html', 'robot.html', 'glossary.html', 'tags/index.html'}
    for stage in view:
        names.add(f'stage-{stage["id"]}.html')
        names.add(f'project-{stage["id"]}.html')
        names.update(f'lesson-{le["id"]}.html' for le in stage['lessons'])
    names.update(tag_href(tag['slug']) for tag in tags)

    def fwrite(name, title, body, **extra):
        # Topic pages sit in tags/<slug>/ inside the course's folder. Doc
        # links are pointed up at the shared docs first, then the whole
        # page is re-rooted for its depth. Every page in the course's
        # folder is listed.
        prefix = '../' * name.count('/')
        body, toc = outline(body)
        html = page(f'{title} · {meta["title"]}',
                    rebase(relink_docs(body, doc_pages), prefix),
                    home=prefix + '../index.html', door='learn',
                    side=rebase(course_nav(meta, view, name, counts), prefix),
                    label='Course map', toc=toc, listed=True, **extra)
        path = folder / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(html)

    # The lab page sits in the course's folder, like a lesson, so its doc
    # links point up a level the same way, and so do those in the task
    # text it writes into lab.json for the script to show. It is built
    # before the lessons, which carry its simulation inline when it is there.
    def lab_page(title, body, body_class='', extra_style='', module='', head_extra=''):
        return page(title, relink_docs(body, doc_pages), home='../index.html', door='lab',
                    body_class=body_class, extra_style=extra_style, module=module,
                    head_extra=head_extra, listed=True)
    lab_inline = lambda t: relink_docs(inline(t), doc_pages)  # noqa: E731
    lab_render = lambda t: relink_docs(rewrite_links(render(t)), doc_pages)  # noqa: E731
    summary, lab_model = build_lab.build_lab(root, folder, view, meta, lab_page, esc,
                                             lab_inline, lab_render,
                                             flow_href='flow.html' if flow else '')
    print('  ' + summary)
    lesson_scenes = build_lab.scenes(view)

    def sim(lesson):
        if lab_model is None:
            return ''
        return build_lab.sim_block(lesson, lesson_scenes[lesson['id']], meta, lab_model,
                                   esc, lab_inline, lab_render)
    sim_page = ({'module': f'lab/lab.js?v={lab_model["version"]}',
                 'extra_style': build_lab.LAB_STYLE,
                 'head_extra': build_lab.INLINE_NOSCRIPT_STYLE} if lab_model else {})

    def front(lab_href, stage_href='', compact=False):
        if lab_model is None:
            return ''
        return build_lab.front_block(view, meta, lab_model, esc, lab_inline, lab_href,
                                     len(build_lab.lab_lessons(view)), stage_name, stage_href,
                                     compact)
    finished = build_lab.stage_scenes(view)

    def stage_sim(stage):
        if lab_model is None:
            return ''
        return ('<h2>In the simulation</h2>'
                + build_lab.stage_sim(stage, finished[stage['id']], meta, lab_model, esc,
                                      lab_inline, stage_name))

    # A lesson whose `show:` is not the robot gets that picture, its CSS
    # and its own script in place of the simulation and lab.js.
    shows_used = set()

    def lesson_extras(lesson):
        kind = build_show.uses(lesson)
        if kind is None:
            return '', sim_page
        html, style, script = build_show.render_show(lesson, root, esc, inline)
        extra = {'extra_style': style}
        if script:
            shows_used.add(script)
            extra['module'] = (f'{script}?v='
                               f'{build_show.script_version(SCRIPTS_DIR, script)}')
        return html, extra

    for position, (kind, obj) in enumerate(sequence):
        if kind == 'lesson':
            shown, extra = lesson_extras(obj)
            fwrite(f'lesson-{obj["id"]}.html', obj['title'],
                   lesson_page(obj, sequence, position, vocab, by_id, sim, shown),
                   family=lesson_family(obj, vocab) or '', **extra)
        else:
            fwrite(f'project-{obj["stage"]["id"]}.html', f'Project: {obj["title"]}',
                   project_page(obj['stage'], sequence, position),
                   family=stage_family(obj['stage'], vocab) or '')
    # The build-up page is about the sorting scene, so it hangs off the
    # stage whose finished scene has one (stage 6), and off the Lab page
    # and the course map.
    def flow_link(stage):
        if not flow or 'sort' not in finished[stage['id']][0]:
            return ''
        return ('<p class="flow-link"><a href="flow.html">From the model to the motor &rarr;</a> '
                'How a model produces one action, built up a step at a time, then followed '
                'down to the servo bus, beside this scene.</p>')
    for stage in view:
        fwrite(f'stage-{stage["id"]}.html', stage['title'],
               stage_page(stage, sequence, vocab, stage_sim(stage) + flow_link(stage)),
               **sim_page)
    if flow:
        write_flow(fwrite, flow, root, folder, view, finished, stage_sim, lab_model)
    for tag in tags:
        fwrite(tag_href(tag['slug']), f'Topic: {tag["label"]}',
               tag_page(tag, view, vocab), family=tag['family'])
    fwrite('tags/index.html', 'Topics', tags_index(view, vocab))
    fwrite('glossary.html', 'Glossary', glossary_page(view))
    if assembly is not None:
        for name, title, body in build_assembly.pages(assembly, lambda t: relink_docs(inline(t), doc_pages)):
            fwrite(name, title, body, extra_style=build_assembly.STYLE, family='physical')
    fwrite('robot.html', meta['robot']['name'], robot_page(meta, view, counts))
    # The course's own front page has the arm and the real arm's status;
    # its pictures sit at the site's root, in media/home/.
    home_media = {key for key, name in HOME_MEDIA.items() if (root / MEDIA_DIR / name).is_file()}
    fwrite('index.html', 'The course',
           index_html(view, meta, counts, vocab, sim=front('lab.html', '', compact=True),
                      media=home_media), **sim_page)


    # Old addresses keep working. The course was once one copy per robot
    # under site/<robot>/, and before that at the top level. A refresh
    # needs no script, so the CSP allows it.
    def redirect(path, target):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(REDIRECT.format(target=target))

    moved = {name: name for name in names} | RETIRED_PAGES
    for old in OLD_FOLDERS:
        for name, target in sorted(moved.items()):
            up = '../' * (name.count('/') + 1)
            redirect(out / old / name, f'{up}{meta["id"]}/{target}')
    for name, target in sorted(moved.items()):
        if name == 'index.html' or name in doc_pages:
            continue
        up = '../' * name.count('/')
        redirect(out / name, f'{up}{meta["id"]}/{target}')

    # The company's pages: the front page at the site's root, and a page
    # per door a level down (docs/company-site.md). PAGE already appends
    # " — 3VN Robotics" to every title.
    preview = (root / MEDIA_DIR / LINK_PREVIEW['file']).is_file()
    for name in ([HOME_MEDIA[key] for key in sorted(home_media)]
                 + ([LINK_PREVIEW['file']] if preview else [])):
        target = out / MEDIA_URL / name
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(root / MEDIA_DIR / name, target)
    chess = chess_facts(root)
    shared('index.html', 'The software that brings a robot to life',
           company_html(meta, view, counts, chess, home_media), side='', door=None,
           listed=True, head_meta=head_meta('index.html', preview))
    for name, door, title, body in [
            ('learn/index.html', 'learn', 'Learn: courses on open robots',
             learn_html(meta, view, counts)),
            ('apps/index.html', 'apps', 'Robot apps', apps_html(meta, chess, home_media, '../')),
            ('solutions/index.html', 'solutions', 'Solutions: your task, with an open arm',
             solutions_html(meta))]:
        body, _ = outline(body)
        (out / name).parent.mkdir(exist_ok=True)
        (out / name).write_text(page(title, rebase(body, '../'), home='../index.html',
                                     door=door, listed=True,
                                     head_meta=head_meta(name, preview)))
    (out / 'robots.txt').write_text(ROBOTS_TXT)
    (out / 'favicon.svg').write_text(favicon_svg())
    if (root / TOUCH_ICON).is_file():
        shutil.copyfile(root / TOUCH_ICON, out / 'apple-touch-icon.png')
    (out / 'shell.css').write_text(shell_css())
    (out / 'nav.js').write_text(NAV_JS)
    (out / 'theme.js').write_text(THEME_JS)
    (out / 'account.js').write_text(ACCOUNT_JS)
    (out / 'bonus.js').write_text(BONUS_JS)
    for script in sorted(shows_used):
        target = folder / script
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(SCRIPTS_DIR / script, target)
    # The screenshots lessons show: only those a lesson names.
    images = {fig['image'] for stage in stages for le in stage['lessons']
              for item in [le] + list(le.get('stories') or [])
              for fig in item.get('figures') or [] if fig.get('image')}
    for name in sorted(images):
        (folder / MEDIA_URL).mkdir(parents=True, exist_ok=True)
        shutil.copyfile(root / MEDIA_DIR / name, folder / MEDIA_URL / name)
    return len(list(out.rglob('*.html')))


def main(argv=None):
    """Validate the curriculum, then build the static course site."""
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--root', default='.', help='repository root')
    parser.add_argument('--out', default='site', help='output directory')
    parser.add_argument('--clean', action='store_true')
    parser.add_argument('--check', action='store_true',
                        help='validate the curriculum and render nothing')
    args = parser.parse_args(argv)

    root = pathlib.Path(args.root).resolve()
    stages = load_course(root)
    tags = load_tags(root)
    meta = load_meta(root)
    errors = validate(stages, root, tags, meta, load_families(root))
    # The build-up page's steps, checked with the course: a picture tagged
    # more honestly than it is drawn fails the same gate.
    flow = build_flow.load(root)
    if flow is not None:
        errors += build_flow.validate(flow)
    # The robot's wiring and assembly guide, when it has one: checked with
    # the course, so a bad parts count or wire fails the same gate.
    assembly = None
    if not errors:
        assembly = build_assembly.load(root, meta['robot']['profile'])
        if assembly is not None:
            errors = build_assembly.validate(assembly, build_lab.load_profile(root))
    if errors:
        print(f'  course/ has {len(errors)} problem(s):', file=sys.stderr)
        for error in errors:
            print(f'    {error}', file=sys.stderr)
        return 1

    path = [st for st in stages if not is_track(st)]
    tracks = [st for st in stages if is_track(st)]
    lessons = sum(len(st['lessons']) for st in path)
    minutes = sum(st['minutes'] for st in path)
    print(f'  course ok: {len(path)} stages, {lessons} lessons, '
          f'{len(path)} projects, {len(tags)} topics, {hours(minutes)}')
    for track in tracks:
        print(f'    side track {track["id"]}: {len(track["lessons"])} lessons '
              f'and a project, {hours(track["minutes"])}')
    ready, total = coverage(course_view(stages, meta))
    print(f'    on the {meta["robot"]["name"]}: {ready} of {total} lessons written, '
          f'{total - ready} planned')
    if assembly is not None:
        held = sum(bool(step.get('hold')) for step in assembly['steps'])
        built = sum(step['verified'] == 'built' for step in assembly['steps'])
        print(f'    build guide: {len(assembly["steps"])} steps, {held} on hold, '
              f'{built} built here')
    if args.check:
        return 0

    out = pathlib.Path(args.out).resolve()
    if args.clean and out.exists():
        shutil.rmtree(out)
    count = build(root, out, stages, meta, tags)
    print(f'  {count} pages -> {out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
