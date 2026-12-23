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
From the model to the motor: the build-up page (flow.html).

The page builds up how a vision-language-action model produces ONE action,
one sentence per press of Next, then rewinds to that action and follows it
down the stack: the controller, the hardware interface, the bytes on the
servo bus, the servo. The steps are DATA, course/flow.yaml, so another
course can write its own; this module loads and validates them and renders
the page's markup. The drawing is scripts/lab/flow.js, which reads the lab
through the small API lab.js exposes (`lab.flowApi`).

Without JavaScript the page is the list of sentences, each with its tag,
a line describing its picture, and its citation. Nothing is lost but the
motion, and the list is written here, not by the script.

HONESTY IS ENFORCED, NOT ADVISED. Each picture may carry only the tags
that are true of it (PICTURES below): a drawing made up to show an idea can
never be tagged `real`. A step that draws a fact about pi0 must cite the
paper, and a source nobody cites is refused. Only the standard library and
PyYAML, because the course check runs in a bare python:3.12-alpine.
"""

import pathlib

import yaml

FLOW = 'course/flow.yaml'
CONTROLLERS = 'src/threevn_bringup/config/so101_controllers.yaml'

TAGS = {
    'real': 'real',
    'modelled': 'modelled',
    'illustration': 'illustration',
    'explained': 'explained',
}
#: What each tag claims, in a sentence, for the page's key.
TAG_MEANING = {
    'real': 'the lab\'s own numbers, live',
    'modelled': 'derived from the lab\'s scripted plan',
    'illustration': 'drawn to show an idea; no model runs',
    'explained': 'told, not shown; not tested on hardware',
}

#: picture -> (the tags it may carry, a line saying what is drawn). The
#: line is what a reader without JavaScript gets, so it says what the
#: drawing is made from, including when that is not a model.
PICTURES = {
    'targets': (('real',),
                'Six target angles, one per joint, beside the arm with those joints '
                'highlighted: the lab\'s own targets, live.'),
    'chunk': (('modelled',),
              'The six joints\' targets over 50 steps, as lines: the sorting policy\'s '
              'next plan, sampled at 50 points. The plan is scripted, not learned.'),
    'state': (('real',),
              'Six signed bars, one per joint: the arm\'s joint angles, live.'),
    'projection': (('illustration',),
                   'The six bars fanned by lines into one strip of grey cells: a fixed, '
                   'seeded random projection, not a trained one.'),
    'experts': (('illustration',),
                'Two columns side by side, labelled about 3B and about 300M parameters: '
                'the vision-language model and the action expert, as the paper gives them.'),
    'noise': (('illustration',),
              'Fifty slots, one per future action, each filled with seeded random noise.'),
    'attention': (('illustration',),
                  'Lines into the slots from the camera picture, the instruction and the '
                  'state token, and between the slots themselves.'),
    'refine': (('illustration',),
               'The plot moving from noise to the plan in ten steps, one dot per step. '
               'No model runs: this is the straight line a perfectly trained model\'s '
               'velocity field would trace toward the scripted plan.'),
    'rewind': (('real',),
               'The chunk shrinking back to its first action: six target angles, live.'),
    'controller': (('real',),
                   'The controller\'s ticks, at the rate in the controller\'s config, over '
                   'the move from the arm\'s angles to those targets.'),
    'counts': (('real',),
               'Each joint\'s angle in radians turned into a servo count, with its zero '
               'and direction from the profile (labelled assumed, as the profile is).'),
    'packet': (('real',),
               'The SYNC WRITE packet\'s bytes, coloured by field, computed live the '
               'same way as the Code panel.'),
    'servo': (('explained',),
              'A servo reading its own encoder, 4096 counts to a turn, and driving '
              'toward its count. Explained; untested on a real servo.'),
}

#: A picture that states a fact about pi0 must cite the paper: the
#: facts allowed on the page all come from it, and nothing else may.
CITED_PICTURES = ('chunk', 'projection', 'experts', 'noise', 'attention', 'refine')

STEP_KEYS = ('say', 'get', 'tag', 'picture', 'cite')
SOURCE_KEYS = ('title', 'url')
TOP_KEYS = ('sources', 'steps')

#: The refinement the paper describes, and the page draws: ten Euler steps
#: of 0.1 from noise (tau = 0) to the chunk (tau = 1). Section IV.
REFINE_STEPS = 10
CHUNK = 50


def load(root):
    """The parsed flow file, or None when the course has none."""
    path = pathlib.Path(root) / FLOW
    if not path.exists():
        return None
    return yaml.safe_load(path.read_text())


def validate(flow, where=FLOW):
    """Every problem with a loaded flow file, as strings; empty when it is fine."""
    if not isinstance(flow, dict):
        return [f'{where}: must be a mapping with `sources` and `steps`']
    errors = []
    for key in sorted(set(flow) - set(TOP_KEYS), key=str):
        errors.append(f'{where}: unknown key {key!r}')
    sources = flow.get('sources')
    if not isinstance(sources, dict) or not sources:
        errors.append(f'{where}: `sources` must name at least one source')
        sources = {}
    for name, source in sources.items():
        here = f'{where}: source {name}'
        if not isinstance(source, dict):
            errors.append(f'{here}: must be a mapping with title and url')
            continue
        for key in SOURCE_KEYS:
            if not (isinstance(source.get(key), str) and source[key].strip()):
                errors.append(f'{here}: needs a {key}')
        for key in sorted(set(source) - set(SOURCE_KEYS)):
            errors.append(f'{here}: unknown key {key!r}')
        if isinstance(source.get('url'), str) and not source['url'].startswith('https://'):
            errors.append(f'{here}: url must be https://')
    steps = flow.get('steps')
    if not isinstance(steps, list) or not steps:
        errors.append(f'{where}: `steps` must be a list of at least one step')
        return errors
    cited = set()
    for n, step in enumerate(steps, 1):
        here = f'{where}: step {n}'
        if not isinstance(step, dict):
            errors.append(f'{here}: must be a mapping')
            continue
        for key in STEP_KEYS:
            if key not in step:
                errors.append(f'{here}: missing {key}')
        for key in sorted(set(step) - set(STEP_KEYS), key=str):
            errors.append(f'{here}: unknown key {key!r}')
        say, get = step.get('say'), step.get('get')
        if 'say' in step and not (isinstance(say, str) and say.strip()):
            errors.append(f'{here}: say must be a sentence')
        elif isinstance(say, str) and not (say.startswith('If ') and say.rstrip().endswith(',')):
            errors.append(f'{here}: say is the "If you..." half and ends in a comma, '
                          f'because the page adds "you get" and the term')
        if 'get' in step and not (isinstance(get, str) and get.strip()):
            errors.append(f'{here}: get must be the new term')
        tag, picture = step.get('tag'), step.get('picture')
        if 'tag' in step and tag not in TAGS:
            errors.append(f'{here}: tag {tag!r} is not one of {", ".join(TAGS)}')
        if 'picture' in step and picture not in PICTURES:
            errors.append(f'{here}: picture {picture!r} is not one of {", ".join(PICTURES)}')
        if tag in TAGS and picture in PICTURES and tag not in PICTURES[picture][0]:
            errors.append(f'{here}: a {picture} picture may be tagged '
                          f'{" or ".join(PICTURES[picture][0])}, not {tag}')
        cite = step.get('cite')
        if 'cite' in step and cite is not None:
            if not isinstance(cite, dict) or set(cite) != {'source', 'section'}:
                errors.append(f'{here}: cite is null or {{source, section}}')
            elif cite['source'] not in sources:
                errors.append(f'{here}: cite names source {cite["source"]!r}, '
                              f'which `sources` does not have')
            elif not (isinstance(cite['section'], str) and cite['section'].strip()):
                errors.append(f'{here}: cite needs a section')
            else:
                cited.add(cite['source'])
        if 'cite' in step and cite is None and picture in CITED_PICTURES:
            errors.append(f'{here}: a {picture} picture states what a source says, '
                          f'so it must cite one')
    for name in sources:
        if name not in cited:
            errors.append(f'{where}: source {name} is never cited by a step')
    return errors


def refine_taus():
    """The refinement's tau values: 0, 0.1, ... 1, ten steps of 0.1."""
    return [i / REFINE_STEPS for i in range(REFINE_STEPS + 1)]


def path_at(plan, noise, tau):
    """
    The chunk at tau: A^tau = tau*A + (1 - tau)*eps, elementwise, with A
    the plan and eps the noise. tau = 0 is the noise, tau = 1 the plan.
    scripts/lab/flow.js draws the same line; keep the two in step.
    """
    return [tau * a + (1 - tau) * e for a, e in zip(plan, noise)]


def controller_rate(root):
    """The controller manager's update rate in Hz, from its config; None if absent."""
    path = pathlib.Path(root) / CONTROLLERS
    if not path.exists():
        return None
    data = yaml.safe_load(path.read_text()) or {}
    rate = (((data.get('controller_manager') or {}).get('ros__parameters') or {})
            .get('update_rate'))
    return int(rate) if isinstance(rate, (int, float)) else None


def citation(step, sources, esc):
    """The step's citation as HTML, or ''."""
    cite = step['cite']
    if not cite:
        return ''
    source = sources[cite['source']]
    return (f'<a href="{esc(source["url"])}">{esc(source["title"])}</a>, '
            f'section {esc(cite["section"])}')


def render_list(flow, esc):
    """The steps as an ordered list: the whole page for a reader without JavaScript."""
    items = []
    for n, step in enumerate(flow['steps'], 1):
        cite = citation(step, flow['sources'], esc)
        items.append(
            f'<li class="flow-item" data-step="{n}" data-picture="{step["picture"]}">'
            f'<p class="flow-say">{esc(step["say"])} you get '
            f'<b class="term">{esc(step["get"])}</b>.</p>'
            f'<p class="flow-meta"><span class="flow-tag tag-{step["tag"]}">'
            f'{TAGS[step["tag"]]}</span> '
            f'<span class="flow-pic">{esc(PICTURES[step["picture"]][1])}</span>'
            + (f' <span class="flow-cite">Source: {cite}.</span>' if cite else '')
            + '</p></li>')
    return '<ol class="flow-list">' + ''.join(items) + '</ol>'


def render_key(esc):
    """What each tag claims, once, under the list's heading."""
    return ('<ul class="flow-key">' + ''.join(
        f'<li><span class="flow-tag tag-{tag}">{TAGS[tag]}</span> {esc(TAG_MEANING[tag])}</li>'
        for tag in TAGS) + '</ul>')


def render_panel(flow, rate_hz, esc):
    """
    The build-up panel's empty frame. flow.js fills it and removes `hidden`;
    the steps it walks through are the list below, not a copy of them, so
    the two cannot differ. The data is written into attributes: the page's
    CSP forbids an inline script.
    """
    return (f'<section class="flow-panel" id="flow-panel" hidden aria-label="Build-up" '
            f'data-hz="{rate_hz if rate_hz else ""}" data-steps="{len(flow["steps"])}"></section>')


INTRO = ('A robot policy turns what it sees, what it was told and where its joints are '
         'into actions. Press Next to see how one action is made, then Rewind to follow it '
         'down to the servo.')


def render_body(flow, lab_html, rate_hz, esc):
    """The page's body: intro, the lab with its sorting scene, the panel, the list."""
    return (
        '<div class="crumbs"><a href="index.html">The course</a></div>'
        '<h1>From the model to the motor</h1>'
        f'<p class="lede">{esc(INTRO)}</p>'
        '<div class="flow-wrap">'
        f'{lab_html}'
        f'{render_panel(flow, rate_hz, esc)}'
        '</div>'
        '<h2>The steps, written out</h2>'
        + render_key(esc)
        + render_list(flow, esc)
        + '<p class="flow-note">The arm above is the lesson\'s sorting scene. The plan in '
          'the plot is its scripted policy\'s, read from the arm\'s own solver. No trained '
          'model runs on this page.</p>')


STYLE = """
.flow-wrap { margin: 10px 0 26px; }
.flow-panel { border: 1px solid var(--line); border-radius: 10px; background: var(--panel);
  padding: 14px 16px 16px; min-width: 0; }
.flow-panel[hidden] { display: none; }
.flow-bar { display: flex; flex-wrap: wrap; gap: 8px; align-items: center; margin-bottom: 10px; }
.flow-bar button { font: inherit; font-size: 14px; min-height: 38px; padding: 0 14px;
  border: 1px solid var(--line); border-radius: 8px; background: var(--sunken);
  color: var(--ink); cursor: pointer; }
.flow-bar button:hover:not(:disabled) { border-color: var(--accent); }
.flow-bar button:disabled { opacity: .45; cursor: default; }
.flow-bar button:focus-visible { outline: 3px solid var(--accent); outline-offset: 2px; }
.flow-bar button.primary { background: var(--accent); border-color: var(--accent); color: var(--bg); }
.flow-pos { margin-left: auto; color: var(--dim); font-size: 13.5px; font-family: var(--mono); }
.flow-say, .flow-sentence { margin: 0 0 6px; font-family: var(--serif); font-size: 19px; line-height: 1.45; }
.flow-sentence b, .flow-say b, .flow-item b.term { color: var(--violet); font-weight: 700; }
.flow-meta { margin: 0 0 10px; font-size: 13.5px; color: var(--dim); }
.flow-tag { display: inline-block; font: 600 11.5px var(--mono); letter-spacing: .02em;
  border: 1px solid currentColor; border-radius: 999px; padding: 1px 9px; }
.flow-tag.tag-real { color: var(--good); }
.flow-tag.tag-modelled { color: var(--accent); }
.flow-tag.tag-illustration { color: var(--warn); }
.flow-tag.tag-explained { color: var(--dim); }
.flow-fig { margin: 0; }
.flow-fig canvas { display: block; width: 100%; height: auto; background: var(--sunken);
  border: 1px solid var(--line); border-radius: 8px; }
.flow-fig figcaption { margin-top: 6px; font-size: 13.5px; color: var(--dim); }
.flow-cite { display: block; margin-top: 8px; font-size: 13px; color: var(--dim); }
.flow-nolab { margin: 0 0 8px; font-size: 13.5px; color: var(--warn); }
.flow-dots { display: flex; gap: 6px; margin-top: 6px; }
.flow-key { list-style: none; padding: 0; margin: 0 0 12px; display: flex; flex-wrap: wrap;
  gap: 6px 16px; font-size: 13.5px; color: var(--dim); }
.flow-list { padding-left: 1.5em; }
.flow-item { margin: 0 0 12px; }
.flow-item .flow-meta { margin: 2px 0 0; }
.flow-item.now { border-left: 3px solid var(--violet); margin-left: -14px; padding-left: 11px; }
.flow-note { color: var(--dim); font-size: 14px; }
.flow-fig [hidden], .flow-panel [hidden] { display: none; }
.flow-extra { display: flex; flex-wrap: wrap; align-items: center; gap: 8px 12px; margin: 0 0 8px; }
.flow-extra:empty { display: none; }
.flow-extra input[type=range] { accent-color: var(--accent); vertical-align: middle; margin-left: 8px; }
.flow-extra button { font: inherit; font-size: 13.5px; min-height: 34px; padding: 0 12px;
  border: 1px solid var(--line); border-radius: 8px; background: var(--sunken); color: var(--ink); cursor: pointer; }
.flow-dom { overflow-x: auto; }
.flow-formula { margin: 0 0 8px; font: 13px var(--mono); color: var(--dim); }
.flow-counts { border-collapse: collapse; width: 100%; font-size: 13.5px; }
.flow-counts th, .flow-counts td { text-align: left; padding: 4px 8px 4px 0; border-bottom: 1px solid var(--line);
  white-space: nowrap; font-variant-numeric: tabular-nums; }
.flow-counts th { color: var(--dim); font-weight: 600; }
.flow-track { display: block; min-width: 56px; height: 8px; background: var(--sunken); border-radius: 4px; overflow: hidden; }
.flow-track i { display: block; height: 100%; }
.flow-bytes, .flow-legend { display: flex; flex-wrap: wrap; gap: 4px; margin: 0 0 8px; }
.byte { font: 600 13px var(--mono); padding: 2px 6px; border-radius: 5px; border: 1px solid currentColor; }
.flow-legend .byte { font-weight: 400; font-size: 12px; }
.byte.f-header { color: var(--dim); }
.byte.f-id { color: var(--warn); }
.byte.f-length { color: var(--teal); }
.byte.f-inst { color: var(--accent); }
.byte.f-reg { color: var(--good); }
.byte.f-reglen { color: var(--teal); }
.byte.f-sid { color: var(--warn); }
.byte.f-lo { color: var(--accent); }
.byte.f-hi { color: var(--good); }
.byte.f-sum { color: var(--dim); border-style: dashed; }
@media (max-width: 480px) { .flow-panel { padding: 12px; } .flow-pos { margin-left: 0; } }
"""
